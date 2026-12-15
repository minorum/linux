// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/slab.h>

#define MM2_RST_B	BIT(0)
#define MM2_ISO		BIT(1)
#define MM2_ON		BIT(2)
#define MM2_MEM_OFF	BIT(3)
#define MM2_CLK_DIS	BIT(4)
#define MM2_SW_CTRL	BIT(7)
#define MM2_STATUS	BIT(5)

struct mt8377_mm2 {
	struct generic_pm_domain genpd;
	struct device *dev;
	void __iomem *control;
	void __iomem *status;
};

static void mt8377_mm2_update(struct mt8377_mm2 *mm2, u32 mask, u32 value)
{
	writel((readl(mm2->control) & ~mask) | value, mm2->control);
}

static int mt8377_mm2_set_power(struct mt8377_mm2 *mm2, bool on)
{
	u32 status;

	mt8377_mm2_update(mm2, MM2_SW_CTRL, MM2_SW_CTRL);
	if (on) {
		mt8377_mm2_update(mm2, MM2_ON | MM2_MEM_OFF, MM2_ON);
		mt8377_mm2_update(mm2, MM2_CLK_DIS, 0);
		mt8377_mm2_update(mm2, MM2_ISO, 0);
		mt8377_mm2_update(mm2, MM2_RST_B, MM2_RST_B);
	} else {
		mt8377_mm2_update(mm2, MM2_ISO, MM2_ISO);
		mt8377_mm2_update(mm2, MM2_MEM_OFF, MM2_MEM_OFF);
		mt8377_mm2_update(mm2, MM2_RST_B | MM2_CLK_DIS, MM2_CLK_DIS);
		mt8377_mm2_update(mm2, MM2_ON, 0);
	}

	return readl_poll_timeout(mm2->status, status,
				  !!(status & MM2_STATUS) == on, 10, 10000);
}

static int mt8377_mm2_transition(struct generic_pm_domain *genpd, bool on)
{
	struct mt8377_mm2 *mm2 = container_of(genpd, struct mt8377_mm2, genpd);
	int ret;

	ret = mt8377_mm2_set_power(mm2, on);
	if (!ret) {
		if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE))
			dev_info(mm2->dev, "MM2 power %s readback: control %#x status %#x\n",
				 on ? "on" : "off", readl(mm2->control), readl(mm2->status));
		else if (!on)
			dev_dbg(mm2->dev, "MM2 off readback: control %#x status %#x\n",
				readl(mm2->control), readl(mm2->status));
		return 0;
	}

	dev_err(mm2->dev, "MM2 power %s timed out\n", on ? "on" : "off");
	if (mt8377_mm2_set_power(mm2, !on))
		dev_err(mm2->dev, "failed to restore MM2 power state\n");

	return ret;
}

static int mt8377_mm2_power_on(struct generic_pm_domain *genpd)
{
	return mt8377_mm2_transition(genpd, true);
}

static int mt8377_mm2_power_off(struct generic_pm_domain *genpd)
{
	return mt8377_mm2_transition(genpd, false);
}

static int mt8377_mm2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8377_mm2 *mm2;
	struct clk *clk;
	int ret;

	mm2 = devm_kzalloc(dev, sizeof(*mm2), GFP_KERNEL);
	if (!mm2)
		return -ENOMEM;

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to prepare multimedia clock\n");

	mm2->dev = dev;
	mm2->control = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mm2->control))
		return PTR_ERR(mm2->control);

	mm2->status = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(mm2->status))
		return PTR_ERR(mm2->status);

	mm2->genpd.name = "mm2";
	mm2->genpd.power_on = mt8377_mm2_power_on;
	mm2->genpd.power_off = mt8377_mm2_power_off;
	ret = pm_genpd_init(&mm2->genpd, NULL, !(readl(mm2->status) & MM2_STATUS));
	if (ret)
		return ret;

	ret = of_genpd_add_provider_simple(dev->of_node, &mm2->genpd);
	if (ret)
		pm_genpd_remove(&mm2->genpd);

	return ret;
}

static const struct of_device_id mt8377_mm2_of_match[] = {
	{ .compatible = "mediatek,mt8377-mm2-power-controller" },
	{ }
};

static struct platform_driver mt8377_mm2_driver = {
	.probe = mt8377_mm2_probe,
	.driver = {
		.name = "mt8377-mm2",
		.of_match_table = mt8377_mm2_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt8377_mm2_driver);
