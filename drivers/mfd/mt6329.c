// SPDX-License-Identifier: GPL-2.0-only
#include <linux/clk.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/core.h>
#include <linux/mfd/mt6329.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regmap.h>

#include <dt-bindings/interrupt-controller/mediatek,mt6329.h>

#define MT6329_VUSB 0x9b
#define MT6329_VMC  0xa7
#define MT6329_VMCH 0xab
#define MT6329_VGP  0xaf
#define MT6329_VA2  0xc8

static bool mt6329_readable(struct device *dev, unsigned int reg)
{
	return reg == 0 || reg == 1 || reg == MT6329_CHRSTATUS ||
	       reg == MT6329_LDO_STATUS1 || reg == MT6329_OCSTATUS1 ||
	       reg == MT6329_OCSTATUS2 ||
	       (reg >= MT6329_INT_CON0 && reg <= MT6329_INT_STATUS7) ||
	       reg == 0x21 || reg == 0x2e || reg == 0x30 ||
	       reg == 0x33 || reg == 0x34 ||
	       reg == MT6329_VUSB || reg == MT6329_VMC ||
	       reg == MT6329_VMCH || reg == MT6329_VGP ||
	       reg == 0x38 || reg == 0xe8 || reg == 0xe9 ||
	       reg == MT6329_VA2 || reg == 0xdc || reg == 0xdd || reg == 0xe0 || reg == 0xe1;
}

static bool mt6329_writeable(struct device *dev, unsigned int reg)
{
	return (reg >= MT6329_INT_CON0 && reg <= MT6329_INT_STATUS7) ||
	       reg == 0x21 || reg == 0x2e || reg == 0x30 ||
	       reg == 0x33 || reg == 0x34 ||
	       reg == MT6329_VUSB || reg == MT6329_VMC ||
	       reg == MT6329_VGP || reg == 0x38 || reg == MT6329_VA2 ||
	       reg == 0xe8 || reg == 0xe9;
}

static const struct regmap_config mt6329_regmap_config = {
	.name = "power",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xe9,
	.cache_type = REGCACHE_NONE,
	.readable_reg = mt6329_readable,
	.writeable_reg = mt6329_writeable,
};

static bool mt6329_bank1_readable(struct device *dev, unsigned int reg)
{
	return reg == MT6329_BANK1_RST_CON0 || reg == 0x15 ||
	       reg == MT6329_BANK1_INT2_RSV ||
	       (reg >= MT6329_BANK1_SPK_L && reg <= MT6329_BANK1_SPK_OC_L) ||
	       (reg >= MT6329_BANK1_SPK_R && reg <= MT6329_BANK1_SPK_OC_R) ||
	       (reg >= MT6329_BANK1_SPK_TRIM_L && reg <= MT6329_BANK1_SPK_SEL_L) ||
	       (reg >= MT6329_BANK1_SPK_TRIM_R && reg <= MT6329_BANK1_SPK_LIMIT) ||
	       reg == MT6329_BANK1_SPK_AB || reg == MT6329_BANK1_ACCDET ||
	       (reg >= 0x69 && reg <= 0x6e) ||
	       reg == 0x78 || reg == 0x79 || reg == 0x92 || reg == 0x93;
}

static bool mt6329_bank1_writeable(struct device *dev, unsigned int reg)
{
	return reg == 0x15 || reg == MT6329_BANK1_INT2_RSV ||
	       reg == MT6329_BANK1_SPK_L || reg == MT6329_BANK1_SPK_GAIN_L ||
	       reg == MT6329_BANK1_SPK_R || reg == MT6329_BANK1_SPK_GAIN_R ||
	       reg == 0x69 || reg == 0x6a;
}

static const struct regmap_config mt6329_bank1_regmap_config = {
	.name = "bank1",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x93,
	.cache_type = REGCACHE_NONE,
	.readable_reg = mt6329_bank1_readable,
	.writeable_reg = mt6329_bank1_writeable,
};

static const struct regmap_irq mt6329_irqs[] = {
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_WATCHDOG, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_PWRKEY, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_THR_L, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_THR_H, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_VBATON_UNDET, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_BVALID_DET, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_CHRDET, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_OV, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_SPKL_AB_OC, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_SPKR_AB_OC, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_SPKL_D_OC, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_SPKR_D_OC, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_LOW_BAT, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_HIGH_BAT, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_FG_BAT_L, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_FG_BAT_H, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_LDO_OC, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_VPA_OC, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_VRF18_OC, 8),
	REGMAP_IRQ_REG_LINE(MT6329_IRQ_HOMEKEY, 8),
};

static const struct regmap_irq_chip mt6329_irq_chip = {
	.name = "mt6329",
	.status_base = MT6329_INT_STATUS5,
	.ack_base = MT6329_INT_STATUS5,
	.unmask_base = MT6329_INT_CON0,
	.num_regs = 3,
	.irqs = mt6329_irqs,
	.num_irqs = ARRAY_SIZE(mt6329_irqs),
};

static const struct resource mt6329_keys_resources[] = {
	DEFINE_RES_IRQ_NAMED(MT6329_IRQ_PWRKEY, "powerkey"),
	DEFINE_RES_IRQ_NAMED(MT6329_IRQ_HOMEKEY, "homekey"),
};

static const struct mfd_cell mt6329_irq_cells[] = {
	{
		.name = "mt6329-keys",
		.of_compatible = "mediatek,mt6329-keys",
		.resources = mt6329_keys_resources,
		.num_resources = ARRAY_SIZE(mt6329_keys_resources),
	},
};

static const struct mfd_cell mt6329_cells[] = {
	{ .name = "mt6329-regulator" },
	{
		.name = "mt6329-speaker",
		.of_compatible = "mediatek,mt6329-speaker",
	},
	{
		.name = "mt6329-auxadc",
		.of_compatible = "mediatek,mt6329-auxadc",
	},
	{
		.name = "mt6329-fgadc",
		.of_compatible = "mediatek,mt6329-fgadc",
	},
};

static int mt6329_disable_charger(struct regmap *regmap)
{
	static const struct {
		unsigned int reg, mask;
	} fields[] = {
		{ 0x21, BIT(4) | BIT(3) },
		{ 0x2e, BIT(4) },
		{ 0x30, BIT(1) | BIT(0) },
	};
	unsigned int i, value;
	int ret;

	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		ret = regmap_clear_bits(regmap, fields[i].reg, fields[i].mask);
		if (ret)
			return ret;
		ret = regmap_read(regmap, fields[i].reg, &value);
		if (ret)
			return ret;
		if (value & fields[i].mask)
			return -EIO;
	}
	return 0;
}

static int mt6329_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct regmap_irq_chip_data *irq_data;
	struct i2c_client *bank1;
	struct clk *clock;
	struct regmap *regmap, *bank1_map;
	unsigned int low, high;
	int ret;

	regmap = devm_regmap_init_i2c(i2c, &mt6329_regmap_config);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);
	ret = regmap_read(regmap, 0, &low);
	if (ret)
		return ret;
	ret = regmap_read(regmap, 1, &high);
	if (ret)
		return ret;
	if ((high << 8 | low) != 0x1029)
		return -ENODEV;

	if (device_property_read_bool(dev, "mediatek,external-charger")) {
		ret = mt6329_disable_charger(regmap);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to disable internal charger\n");
	}
	clock = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(clock))
		return dev_err_probe(dev, PTR_ERR(clock), "Failed to enable reference clock\n");

	bank1 = devm_i2c_new_dummy_device(dev, i2c->adapter, 0x61);
	if (IS_ERR(bank1))
		return PTR_ERR(bank1);
	bank1_map = devm_regmap_init_i2c(bank1, &mt6329_bank1_regmap_config);
	if (IS_ERR(bank1_map))
		return PTR_ERR(bank1_map);
	ret = regmap_attach_dev(dev, bank1_map, &mt6329_bank1_regmap_config);
	if (ret)
		return ret;

	dev->coherent_dma_mask = 0;
	dev->dma_mask = &dev->coherent_dma_mask;

	if (i2c->irq) {
		ret = devm_regmap_add_irq_chip(dev, regmap, i2c->irq, IRQF_ONESHOT, 0,
					       &mt6329_irq_chip, &irq_data);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to register PMIC interrupts\n");

		ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO, mt6329_irq_cells,
					   ARRAY_SIZE(mt6329_irq_cells), NULL, 0,
					   regmap_irq_get_domain(irq_data));
		if (ret)
			return ret;
	}

	return devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO, mt6329_cells,
				    ARRAY_SIZE(mt6329_cells), NULL, 0, NULL);
}

static const struct of_device_id mt6329_of_match[] = {
	{ .compatible = "mediatek,mt6329" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6329_of_match);

static struct i2c_driver mt6329_driver = {
	.probe = mt6329_probe,
	.driver = {
		.name = "mt6329",
		.of_match_table = mt6329_of_match,
	},
};
module_i2c_driver(mt6329_driver);

MODULE_DESCRIPTION("MediaTek MT6329 PMIC driver");
MODULE_LICENSE("GPL");
