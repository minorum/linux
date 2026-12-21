// SPDX-License-Identifier: GPL-2.0-only
#include <dt-bindings/clock/mediatek,mt8377-mmsys.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <soc/mediatek/smi.h>

#define AUDIO_TOP_CON0		0x00
#define AUDIO_PDN_APB		BIT(1)
#define AUDIO_PDN_AFE		BIT(2)
#define AUDIO_PDN_ADC		BIT(5)
#define AUDIO_PDN_I2S		BIT(6)
#define AUDIO_PDN_MASK		(AUDIO_PDN_AFE | AUDIO_PDN_ADC | AUDIO_PDN_I2S)
#define AUDIO_DIV_RST		BIT(16)
#define AFE_DAC_CON0		0x10
#define AFE_I2S_CON		0x18
#define AFE_DAIBT_CON0		0x1c
#define AFE_I2S_CON1		0x34
#define AFE_IRQ_CON		0xa0
#define AFE_DL_SRC2_1		0x108
#define AFE_UL_SRC0		0x114
#define AFE_IRQ_MCU_CON		0x3a0
#define AFE_ON_MASK		(GENMASK(16, 12) | GENMASK(6, 0))

struct mt8377_audsys {
	struct regmap *map;
	struct clk *bus;
	struct clk_hw afe;
	struct clk *divider;
	bool afe_held;
};

struct mt8377_aud_gate {
	struct clk_hw hw;
	u32 mask;
	bool held;
};

static int mt8377_afe_update(struct regmap *map, u32 mask, bool set)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(map, AUDIO_TOP_CON0, mask, set ? mask : 0);
	if (ret)
		return ret;
	ret = regmap_read(map, AUDIO_TOP_CON0, &val);
	if (ret)
		return ret;
	return !!(val & mask) == set ? 0 : -EIO;
}

/* The memory enables do not cover the serial ports, converters or timers. */
static int mt8377_afe_idle(struct regmap *map)
{
	static const struct {
		unsigned int reg;
		unsigned int mask;
	} users[] = {
		{ AFE_DAC_CON0, AFE_ON_MASK },
		{ AFE_I2S_CON, BIT(0) },
		{ AFE_I2S_CON1, BIT(0) },
		{ AFE_DAIBT_CON0, BIT(0) },
		{ AFE_DL_SRC2_1, BIT(0) },
		{ AFE_UL_SRC0, BIT(0) },
		{ AFE_IRQ_CON, GENMASK(2, 0) },
		{ AFE_IRQ_MCU_CON, GENMASK(2, 0) },
	};
	unsigned int val, i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(users); i++) {
		ret = regmap_read(map, users[i].reg, &val);
		if (ret)
			return ret;
		if (val & users[i].mask)
			return -EBUSY;
	}
	return 0;
}

/* The sample divider is shared. Never stop it under a live interface. */
static int mt8377_afe_set(struct regmap *map, bool enable)
{
	u32 mask = AUDIO_PDN_APB | AUDIO_PDN_MASK | AUDIO_DIV_RST;
	u32 expected = AUDIO_PDN_MASK | AUDIO_DIV_RST;
	unsigned int top;
	int ret;

	ret = regmap_read(map, AUDIO_TOP_CON0, &top);
	if (ret)
		return ret;
	if (!enable)
		expected &= ~(AUDIO_PDN_AFE | AUDIO_DIV_RST);
	if ((top & mask) != expected)
		return -EBUSY;
	ret = mt8377_afe_idle(map);
	if (ret)
		return ret;

	/* Establish the input clock before releasing the divider. */
	if (enable) {
		ret = mt8377_afe_update(map, AUDIO_PDN_AFE, false);
		if (!ret)
			ret = mt8377_afe_update(map, AUDIO_DIV_RST, false);
		if (!ret)
			return 0;
		/* A failed readback might have followed a successful write. */
	}
	if (mt8377_afe_update(map, AUDIO_DIV_RST, true) ||
	    mt8377_afe_update(map, AUDIO_PDN_AFE, true))
		return -EIO;
	return ret;
}

static int mt8377_afe_prepare(struct clk_hw *hw)
{
	struct mt8377_audsys *aud = container_of(hw, struct mt8377_audsys, afe);
	unsigned int top;
	int ret;

	if (!aud->afe_held)
		return mt8377_afe_set(aud->map, true);

	/* An earlier request to stop was refused. Do not restart the divider. */
	ret = regmap_read(aud->map, AUDIO_TOP_CON0, &top);
	if (ret)
		return ret;
	if (top & (AUDIO_PDN_APB | AUDIO_PDN_AFE | AUDIO_DIV_RST)) {
		/* Even a failed readback may have left all clocks off. */
		ret = mt8377_afe_set(aud->map, true);
		if (ret)
			return ret;
	}

	aud->afe_held = false;
	return 0;
}

static void mt8377_afe_unprepare(struct clk_hw *hw)
{
	struct mt8377_audsys *aud = container_of(hw, struct mt8377_audsys, afe);
	int ret;

	ret = mt8377_afe_set(aud->map, false);
	aud->afe_held = ret != 0;
	if (ret == -EBUSY)
		dev_dbg(clk_hw_get_dev(hw), "Still using the sample clock\n");
	else if (ret)
		dev_err(clk_hw_get_dev(hw), "Cannot stop audio sample clock: %d\n", ret);
}

static int mt8377_afe_is_on(struct clk_hw *hw)
{
	struct mt8377_audsys *aud = container_of(hw, struct mt8377_audsys, afe);
	unsigned int top;

	if (regmap_read(aud->map, AUDIO_TOP_CON0, &top))
		return 0;
	return !(top & (AUDIO_PDN_AFE | AUDIO_DIV_RST));
}

static const struct clk_ops mt8377_afe_ops = {
	.prepare = mt8377_afe_prepare,
	.unprepare = mt8377_afe_unprepare,
	.is_prepared = mt8377_afe_is_on,
	.is_enabled = mt8377_afe_is_on,
};

static const struct clk_parent_data mt8377_afe_parent = {
	.index = 1,
	/* Single-clock descriptions still acquire the reference via the bus. */
	.name = "mt8377_mm2_f26m",
};

static int mt8377_audsys_resume(struct device *dev)
{
	struct mt8377_audsys *aud = dev_get_drvdata(dev);

	return clk_prepare_enable(aud->bus);
}

static int mt8377_audsys_suspend(struct device *dev)
{
	struct mt8377_audsys *aud = dev_get_drvdata(dev);
	unsigned int top;
	int ret;

	ret = regmap_read(aud->map, AUDIO_TOP_CON0, &top);
	if (ret)
		return ret;
	if ((top & (AUDIO_PDN_APB | AUDIO_PDN_MASK | AUDIO_DIV_RST)) !=
	    (AUDIO_PDN_MASK | AUDIO_DIV_RST))
		return -EBUSY;

	ret = mt8377_afe_idle(aud->map);
	if (ret)
		return ret;

	clk_disable_unprepare(aud->bus);
	return 0;
}

/*
 * Keep the common divider running for as long as either interface can
 * use it. It is not the sample rate of an external serial source.
 */
static int mt8377_aud_idle(struct regmap *map, u32 mask)
{
	unsigned int val;
	int ret;

	ret = regmap_read(map, AFE_DAC_CON0, &val);
	if (ret)
		return ret;
	if (mask == AUDIO_PDN_ADC) {
		if (val & BIT(3))
			return -EBUSY;
		ret = regmap_read(map, AFE_UL_SRC0, &val);
	} else {
		if (val & (BIT(15) | BIT(5)))
			return -EBUSY;
		ret = regmap_read(map, AFE_I2S_CON, &val);
		if (ret || (val & BIT(0)))
			return ret ?: -EBUSY;
		/* The second serial transmitter also supplies output mode. */
		ret = regmap_read(map, AFE_I2S_CON1, &val);
	}

	return ret ?: (val & BIT(0) ? -EBUSY : 0);
}

static int mt8377_aud_gate_on(struct clk_hw *hw)
{
	struct mt8377_aud_gate *gate = container_of(hw, struct mt8377_aud_gate, hw);
	struct mt8377_audsys *aud = dev_get_drvdata(clk_hw_get_dev(hw));
	unsigned int top;
	int ret;

	/* Reuse our vote after an unprepare refused to cut a busy clock. */
	if (!gate->held) {
		ret = clk_prepare_enable(aud->divider);
		if (ret)
			return ret;
	}

	ret = regmap_read(aud->map, AUDIO_TOP_CON0, &top);
	if (ret)
		goto put;
	if ((top & (AUDIO_PDN_APB | AUDIO_PDN_AFE | AUDIO_DIV_RST)) ||
	    (!(top & gate->mask) && !gate->held)) {
		ret = -EBUSY;
		goto put;
	}

	if (!gate->held) {
		ret = mt8377_aud_idle(aud->map, gate->mask);
		if (ret)
			goto put;
	}
	ret = mt8377_afe_update(aud->map, gate->mask, false);
	if (ret && !gate->held) {
		if (mt8377_afe_update(aud->map, gate->mask, true)) {
			gate->held = true;
			return -EIO;
		}
		goto put;
	}
	gate->held = true;
	return ret;
put:
	if (!gate->held)
		clk_disable_unprepare(aud->divider);
	return ret;
}

static void mt8377_aud_gate_off(struct clk_hw *hw)
{
	struct mt8377_aud_gate *gate = container_of(hw, struct mt8377_aud_gate, hw);
	struct mt8377_audsys *aud = dev_get_drvdata(clk_hw_get_dev(hw));
	int ret;

	if (!gate->held)
		return;
	ret = mt8377_aud_idle(aud->map, gate->mask);
	if (!ret)
		ret = mt8377_afe_update(aud->map, gate->mask, true);
	if (ret) {
		dev_err(clk_hw_get_dev(hw), "Cannot stop %s: %d\n", clk_hw_get_name(hw), ret);
		return;
	}
	gate->held = false;
	clk_disable_unprepare(aud->divider);
}

static int mt8377_aud_gate_state(struct clk_hw *hw)
{
	struct mt8377_aud_gate *gate = container_of(hw, struct mt8377_aud_gate, hw);
	struct mt8377_audsys *aud = dev_get_drvdata(clk_hw_get_dev(hw));
	unsigned int top;

	return !regmap_read(aud->map, AUDIO_TOP_CON0, &top) && !(top & gate->mask);
}

static const struct clk_ops mt8377_aud_gate_ops = {
	.prepare = mt8377_aud_gate_on,
	.unprepare = mt8377_aud_gate_off,
	.is_prepared = mt8377_aud_gate_state,
	.is_enabled = mt8377_aud_gate_state,
};

static struct clk_hw *mt8377_aud_gate_register(struct device *dev, const char *name, u32 mask)
{
	struct mt8377_aud_gate *gate;
	struct clk_init_data init = {
		.name = name,
		.ops = &mt8377_aud_gate_ops,
		.flags = CLK_IGNORE_UNUSED,
	};
	int ret;

	gate = devm_kzalloc(dev, sizeof(*gate), GFP_KERNEL);
	if (!gate)
		return ERR_PTR(-ENOMEM);
	gate->mask = mask;
	gate->hw.init = &init;
	ret = devm_clk_hw_register(dev, &gate->hw);
	return ret ? ERR_PTR(ret) : &gate->hw;
}

static int mt8377_audsys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct mt8377_audsys *aud;
	int ret;

	aud = devm_kzalloc(dev, sizeof(*aud), GFP_KERNEL);
	if (!aud)
		return -ENOMEM;
	platform_set_drvdata(pdev, aud);
	aud->map = device_node_to_regmap(dev->of_node);
	if (IS_ERR(aud->map))
		return PTR_ERR(aud->map);
	aud->bus = devm_clk_get(dev, NULL);
	if (IS_ERR(aud->bus))
		return dev_err_probe(dev, PTR_ERR(aud->bus), "Missing audio bus clock\n");

	data = devm_kzalloc(dev, struct_size(data, hws, CLK_MT8377_AUD_NR_CLK), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = CLK_MT8377_AUD_NR_CLK;

	if (!of_property_present(dev->of_node, "mediatek,larb"))
		return -EINVAL;
	ret = mtk_smi_larb_link(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot link audio arbiter\n");
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	aud->afe.init = &(const struct clk_init_data) {
		.name = "mt8377_aud_afe",
		.ops = &mt8377_afe_ops,
		.parent_data = &mt8377_afe_parent,
		.num_parents = 1,
		.flags = CLK_IGNORE_UNUSED,
	};
	ret = devm_clk_hw_register(dev, &aud->afe);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot register AFE sample clock\n");
	data->hws[CLK_MT8377_AUD_AFE] = &aud->afe;
	aud->divider = devm_clk_hw_get_clk(dev, &aud->afe, NULL);
	if (IS_ERR(aud->divider))
		return PTR_ERR(aud->divider);

	data->hws[CLK_MT8377_AUD_ADC] =
		mt8377_aud_gate_register(dev, "mt8377_aud_adc", AUDIO_PDN_ADC);
	if (IS_ERR(data->hws[CLK_MT8377_AUD_ADC]))
		return PTR_ERR(data->hws[CLK_MT8377_AUD_ADC]);

	data->hws[CLK_MT8377_AUD_I2S] =
		mt8377_aud_gate_register(dev, "mt8377_aud_i2s", AUDIO_PDN_I2S);
	if (IS_ERR(data->hws[CLK_MT8377_AUD_I2S]))
		return PTR_ERR(data->hws[CLK_MT8377_AUD_I2S]);

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct dev_pm_ops mt8377_audsys_pm_ops = {
	RUNTIME_PM_OPS(mt8377_audsys_suspend, mt8377_audsys_resume, NULL)
	LATE_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id mt8377_audsys_of_match[] = {
	{ .compatible = "mediatek,mt8377-audsys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_audsys_of_match);

static struct platform_driver mt8377_audsys_driver = {
	.probe = mt8377_audsys_probe,
	.driver = {
		.name = "mt8377-audsys",
		.of_match_table = mt8377_audsys_of_match,
		.pm = pm_ptr(&mt8377_audsys_pm_ops),
	},
};
module_platform_driver(mt8377_audsys_driver);

MODULE_DESCRIPTION("MediaTek MT8377 audio clock gates");
MODULE_LICENSE("GPL");
