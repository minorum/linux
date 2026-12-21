// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include "clk-mt8377-ddr.h"

#define MT8377_MIPI_CON0		0x00
#define MT8377_MIPI_CON1		0x04
#define MT8377_MIPI_CON2		0x08
#define MT8377_MIPI_CON3		0x0c
#define MT8377_MIPI_CON6		0x18
#define MT8377_MIPI_CON9		0x24
#define MT8377_MIPI_PLL_EN	BIT(0)
#define MT8377_MIPI_CLKR_EN	BIT(1)
#define MT8377_MIPI_DPI_EN	BIT(5)
#define MT8377_MIPI_LANE_BIAS	(BIT(6) | BIT(2))
#define MT8377_MIPI_DIV1		GENMASK(6, 0)
#define MT8377_MIPI_DIV2		GENMASK(11, 8)
#define MT8377_MIPI_POSDIV	GENMASK(3, 2)
#define MT8377_MIPI_PRDIV	GENMASK(3, 2)
#define MT8377_MIPI_FBSEL	GENMASK(7, 6)
#define MT8377_MIPI_PODIV2	BIT(15)
#define MT8377_MIPI_DPI_DIV1	32
#define MT8377_MIPI_DPI_DIV2	3
#define MT8377_PLL_CON1		0x44
#define MT8377_ANA_26M_EN	BIT(4)
#define MT8377_INFRA_MIPI_CON	0x890
#define MT8377_MIPI_RX_ON	BIT(12)
#define MT8377_MIPI_TX_ON	BIT(8)
#define MT8377_MIPI_ISO		BIT(4)
#define MT8377_MIPI_ENABLE	(MT8377_MIPI_PLL_EN | MT8377_MIPI_CLKR_EN | \
				 MT8377_MIPI_DPI_EN)

struct mt8377_mipi_clk {
	struct clk_hw hw;
	struct clk_hw analog;
	void __iomem *base;
	struct regmap *mmsys;
	struct regmap *apmixed;
	struct regmap *infra;
	u32 div1;
	u32 div2;
	u32 reference;
	bool extra_dividers;
	bool keep_analog;
};

#define to_mt8377_mipi_clk(h) container_of(h, struct mt8377_mipi_clk, hw)
#define to_mt8377_analog(h) container_of(h, struct mt8377_mipi_clk, analog)

/* The DPI rate calculation uses the direct feedback and post-divider path. */
static bool mt8377_mipi_extra_dividers(u32 con2, u32 con3)
{
	return (con2 & MT8377_MIPI_POSDIV) ||
	       (con3 & (MT8377_MIPI_FBSEL | MT8377_MIPI_PODIV2));
}

/* The feedback field encodes N - 1. A zero post-divider bypasses it. */
static unsigned long mt8377_mipi_rate(unsigned long parent_rate, u32 div1, u32 div2)
{
	return div_u64((u64)parent_rate * (div1 + 1), div2 ? 2 * div2 : 1);
}

static unsigned long mt8377_mipi_dpi_rate(unsigned long parent_rate)
{
	return mt8377_mipi_rate(parent_rate, MT8377_MIPI_DPI_DIV1, MT8377_MIPI_DPI_DIV2);
}

static unsigned long mt8377_mipi_recalc_rate(struct clk_hw *hw,
					     unsigned long parent_rate)
{
	struct mt8377_mipi_clk *mipi = to_mt8377_mipi_clk(hw);

	if (mipi->reference || mipi->extra_dividers)
		return 0;

	return mt8377_mipi_rate(parent_rate, mipi->div1, mipi->div2);
}

static int mt8377_mipi_determine_rate(struct clk_hw *hw,
				      struct clk_rate_request *req)
{
	unsigned long rate = mt8377_mipi_dpi_rate(req->best_parent_rate);

	if (to_mt8377_mipi_clk(hw)->extra_dividers)
		return -EOPNOTSUPP;
	if (!rate || rate < req->min_rate || rate > req->max_rate)
		return -EINVAL;

	req->rate = rate;
	return 0;
}

static int mt8377_mipi_set_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long parent_rate)
{
	struct mt8377_mipi_clk *mipi = to_mt8377_mipi_clk(hw);

	if (mipi->extra_dividers)
		return -EOPNOTSUPP;
	if (!rate || rate != mt8377_mipi_dpi_rate(parent_rate))
		return -EINVAL;

	mipi->div1 = MT8377_MIPI_DPI_DIV1;
	mipi->div2 = MT8377_MIPI_DPI_DIV2;
	mipi->reference = 0;
	return 0;
}

static int mt8377_mipi_prepare(struct clk_hw *hw)
{
	struct mt8377_mipi_clk *mipi = to_mt8377_mipi_clk(hw);
	u32 divider, old_mmsys, old_infra;
	u32 old_control, old_divider, old_reference, old_bias;
	u16 old_ldo;
	int ret;

	if (!mipi->div2 || mipi->reference)
		return -EINVAL;
	ret = regmap_read(mipi->infra, MT8377_INFRA_MIPI_CON, &old_infra);
	if (ret)
		return ret;
	if (old_infra & MT8377_MIPI_RX_ON)
		return -EBUSY;
	ret = regmap_read(mipi->mmsys, 0x858, &old_mmsys);
	if (ret)
		return ret;
	old_control = readl(mipi->base + MT8377_MIPI_CON0);
	/* DPI and the PHY byte clock never need the serial lane drivers. */
	if (old_control & MT8377_MIPI_LANE_BIAS)
		return -EBUSY;
	old_divider = readl(mipi->base + MT8377_MIPI_CON1);
	old_reference = readl(mipi->base + MT8377_MIPI_CON3);
	/* MM1 can have lost state since the last rate request. */
	if (mt8377_mipi_extra_dividers(readl(mipi->base + MT8377_MIPI_CON2), old_reference))
		return -EOPNOTSUPP;
	divider = (old_divider & ~(MT8377_MIPI_DIV1 | MT8377_MIPI_DIV2)) |
		  FIELD_PREP(MT8377_MIPI_DIV1, mipi->div1) |
		  FIELD_PREP(MT8377_MIPI_DIV2, mipi->div2);

	/* Never retune a live PLL, including one driving a DSI output. */
	if ((old_control & MT8377_MIPI_PLL_EN) &&
	    (!(old_control & MT8377_MIPI_DPI_EN) || old_divider != divider ||
	     (old_reference & MT8377_MIPI_PRDIV)))
		return -EBUSY;

	old_bias = readl(mipi->base + MT8377_MIPI_CON6);
	old_ldo = readw(mipi->base + MT8377_MIPI_CON9);

	ret = regmap_update_bits(mipi->mmsys, 0x858, GENMASK(15, 0), 0x8000);
	if (ret)
		return ret;
	ret = regmap_clear_bits(mipi->infra, MT8377_INFRA_MIPI_CON, MT8377_MIPI_ISO);
	if (ret)
		goto restore_infra;

	if (!(old_control & MT8377_MIPI_PLL_EN)) {
		writel(old_reference & ~MT8377_MIPI_PRDIV, mipi->base + MT8377_MIPI_CON3);
		writel(divider, mipi->base + MT8377_MIPI_CON1);
		if (readl(mipi->base + MT8377_MIPI_CON1) != divider ||
		    (readl(mipi->base + MT8377_MIPI_CON3) & MT8377_MIPI_PRDIV)) {
			ret = -EIO;
			goto restore_dividers;
		}
	}
	writel(old_control | MT8377_MIPI_ENABLE, mipi->base + MT8377_MIPI_CON0);
	writel(old_bias | GENMASK(1, 0), mipi->base + MT8377_MIPI_CON6);
	writew(0x4008, mipi->base + MT8377_MIPI_CON9);
	ret = regmap_set_bits(mipi->infra, MT8377_INFRA_MIPI_CON, MT8377_MIPI_TX_ON);
	if (ret)
		goto restore_phy;
	usleep_range(1000, 2000);
	if ((readl(mipi->base + MT8377_MIPI_CON0) & MT8377_MIPI_ENABLE) ==
	    MT8377_MIPI_ENABLE) {
		mipi->keep_analog = false;
		return 0;
	}

	ret = -EIO;
restore_phy:
	writel(old_control, mipi->base + MT8377_MIPI_CON0);
	writel(old_bias, mipi->base + MT8377_MIPI_CON6);
	writew(old_ldo, mipi->base + MT8377_MIPI_CON9);
restore_dividers:
	if (!(old_control & MT8377_MIPI_PLL_EN) &&
	    !(readl(mipi->base + MT8377_MIPI_CON0) & MT8377_MIPI_PLL_EN)) {
		writel(old_divider, mipi->base + MT8377_MIPI_CON1);
		writel(old_reference, mipi->base + MT8377_MIPI_CON3);
	}
restore_infra:
	regmap_update_bits(mipi->infra, MT8377_INFRA_MIPI_CON,
			   MT8377_MIPI_ISO | MT8377_MIPI_TX_ON, old_infra);
	regmap_update_bits(mipi->mmsys, 0x858, GENMASK(15, 0), old_mmsys);
	return ret;
}

static void mt8377_mipi_unprepare(struct clk_hw *hw)
{
	struct mt8377_mipi_clk *mipi = to_mt8377_mipi_clk(hw);
	u32 val = readl(mipi->base + MT8377_MIPI_CON0);
	u32 infra, mask = MT8377_MIPI_PLL_EN | MT8377_MIPI_DPI_EN;
	bool rx_active;

	if (val & MT8377_MIPI_LANE_BIAS) {
		mipi->keep_analog = true;
		return;
	}
	rx_active = regmap_read(mipi->infra, MT8377_INFRA_MIPI_CON, &infra) ||
		    (infra & MT8377_MIPI_RX_ON);
	if (!rx_active)
		mask |= MT8377_MIPI_CLKR_EN;
	writel(val & ~mask, mipi->base + MT8377_MIPI_CON0);
	writew(readw(mipi->base + MT8377_MIPI_CON9) & ~BIT(3),
	       mipi->base + MT8377_MIPI_CON9);
	regmap_clear_bits(mipi->infra, MT8377_INFRA_MIPI_CON, MT8377_MIPI_TX_ON);
	if (!rx_active) {
		val = readl(mipi->base + MT8377_MIPI_CON6);
		writel(val & ~GENMASK(1, 0), mipi->base + MT8377_MIPI_CON6);
		regmap_set_bits(mipi->infra, MT8377_INFRA_MIPI_CON, MT8377_MIPI_ISO);
	}
}

/*
 * The analog reference is shared with the receiver and potentially MEMPLL.
 * Do not release a boot vote on a failed TX takeover. Only the observed
 * MAINPLL DDR3 selection allows us to stop this reference.
 */
static int mt8377_analog_prepare(struct clk_hw *hw)
{
	struct mt8377_mipi_clk *mipi = to_mt8377_analog(hw);
	u32 val;
	int ret;

	ret = regmap_read(mipi->apmixed, MT8377_PLL_CON1, &val);
	if (ret)
		return ret;
	mipi->keep_analog = val & MT8377_ANA_26M_EN;
	if (mipi->keep_analog)
		return 0;
	ret = regmap_set_bits(mipi->apmixed, MT8377_PLL_CON1, MT8377_ANA_26M_EN);
	if (ret)
		return ret;
	ret = regmap_read(mipi->apmixed, MT8377_PLL_CON1, &val);
	if (ret)
		return ret;
	return val & MT8377_ANA_26M_EN ? 0 : -EIO;
}

static void mt8377_analog_unprepare(struct clk_hw *hw)
{
	struct mt8377_mipi_clk *mipi = to_mt8377_analog(hw);
	u32 main0, main1, mem0, mem1, val;

	if (mipi->keep_analog ||
	    regmap_read(mipi->infra, MT8377_INFRA_MIPI_CON, &val) ||
	    (val & (MT8377_MIPI_RX_ON | MT8377_MIPI_TX_ON | MT8377_MIPI_ISO)) != MT8377_MIPI_ISO ||
	    regmap_read(mipi->apmixed, MT8377_MAINPLL_CON0, &main0) ||
	    regmap_read(mipi->apmixed, MT8377_MAINPLL_CON1, &main1) ||
	    regmap_read(mipi->apmixed, MT8377_MEMPLL_CON0, &mem0) ||
	    regmap_read(mipi->apmixed, MT8377_MEMPLL_CON1, &mem1) ||
	    !mt8377_ddr3_plls(main0, main1, mem0, mem1))
		return;
	regmap_clear_bits(mipi->apmixed, MT8377_PLL_CON1, MT8377_ANA_26M_EN);
}

static int mt8377_analog_is_prepared(struct clk_hw *hw)
{
	struct mt8377_mipi_clk *mipi = to_mt8377_analog(hw);
	u32 val;

	return !regmap_read(mipi->apmixed, MT8377_PLL_CON1, &val) &&
	       (val & MT8377_ANA_26M_EN);
}

static const struct clk_ops mt8377_analog_ops = {
	.prepare = mt8377_analog_prepare,
	.unprepare = mt8377_analog_unprepare,
	.is_prepared = mt8377_analog_is_prepared,
	.is_enabled = mt8377_analog_is_prepared,
};

static int mt8377_mipi_is_prepared(struct clk_hw *hw)
{
	struct mt8377_mipi_clk *mipi = to_mt8377_mipi_clk(hw);

	return (readl(mipi->base + MT8377_MIPI_CON0) & MT8377_MIPI_ENABLE) ==
		MT8377_MIPI_ENABLE;
}

static const struct clk_ops mt8377_mipi_ops = {
	.recalc_rate = mt8377_mipi_recalc_rate,
	.determine_rate = mt8377_mipi_determine_rate,
	.set_rate = mt8377_mipi_set_rate,
	.prepare = mt8377_mipi_prepare,
	.unprepare = mt8377_mipi_unprepare,
	.is_prepared = mt8377_mipi_is_prepared,
	.is_enabled = mt8377_mipi_is_prepared,
};

static int mt8377_mipi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_parent_data parent = { .index = 0 };
	struct clk_init_data analog = {
		.name = "mt8377_ana26m",
		.ops = &mt8377_analog_ops,
		.parent_data = &parent,
		.num_parents = 1,
		.flags = CLK_IGNORE_UNUSED,
	};
	const struct clk_hw *ref;
	struct clk_hw *phy;
	struct clk_init_data init = {
		.name = "mt8377_mipi_tx",
		.ops = &mt8377_mipi_ops,
		.parent_hws = &ref,
		.num_parents = 1,
		.flags = CLK_SET_RATE_GATE,
	};
	struct mt8377_mipi_clk *mipi;
	u32 val;
	int ret;

	mipi = devm_kzalloc(dev, sizeof(*mipi), GFP_KERNEL);
	if (!mipi)
		return -ENOMEM;

	mipi->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mipi->base))
		return PTR_ERR(mipi->base);

	mipi->mmsys = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,mmsys");
	if (IS_ERR(mipi->mmsys))
		return dev_err_probe(dev, PTR_ERR(mipi->mmsys), "Missing MMSYS\n");

	mipi->apmixed = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,apmixedsys");
	if (IS_ERR(mipi->apmixed))
		return dev_err_probe(dev, PTR_ERR(mipi->apmixed), "Missing APMIXEDSYS\n");
	mipi->infra = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(mipi->infra))
		return dev_err_probe(dev, PTR_ERR(mipi->infra), "Missing INFRACFG\n");
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	val = readl(mipi->base + MT8377_MIPI_CON1);
	mipi->div1 = FIELD_GET(MT8377_MIPI_DIV1, val);
	mipi->div2 = FIELD_GET(MT8377_MIPI_DIV2, val);
	val = readl(mipi->base + MT8377_MIPI_CON3);
	mipi->reference = val & MT8377_MIPI_PRDIV;
	mipi->extra_dividers = mt8377_mipi_extra_dividers(readl(mipi->base + MT8377_MIPI_CON2),
							 val);

	mipi->analog.init = &analog;
	ref = &mipi->analog;
	ret = devm_clk_hw_register(dev, &mipi->analog);
	mipi->hw.init = &init;
	if (!ret)
		ret = devm_clk_hw_register(dev, &mipi->hw);
	if (!ret) {
		/* The PHY byte clock precedes the controller's lane selection. */
		phy = devm_clk_hw_register_fixed_factor_parent_hw(dev, "mt8377_dsi_phy",
								  &mipi->hw, 0, 1, 8);
		ret = PTR_ERR_OR_ZERO(phy);
	}
	if (!ret)
		ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &mipi->hw);
	pm_runtime_put(dev);
	return ret;
}

static const struct of_device_id mt8377_mipi_match[] = {
	{ .compatible = "mediatek,mt8377-mipi-tx" },
	{ .compatible = "mediatek,mt6577-mipi-tx" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_mipi_match);

static struct platform_driver mt8377_mipi_driver = {
	.probe = mt8377_mipi_probe,
	.driver = {
		.name = "mt8377-mipi-clock",
		.of_match_table = mt8377_mipi_match,
	},
};
module_platform_driver(mt8377_mipi_driver);

MODULE_DESCRIPTION("MediaTek MT8377 MIPI TX PLL and DSI PHY clock");
MODULE_LICENSE("GPL");
