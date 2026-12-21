// SPDX-License-Identifier: GPL-2.0-only
#include <linux/mfd/mt6329.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define MT6329_VUSB 0x9b
#define MT6329_VMC  0xa7
#define MT6329_VMCH 0xab
#define MT6329_VGP  0xaf
#define MT6329_VA2  0xc8

static const unsigned int mt6329_vmc_voltages[] = {
	1300000, 1500000, 1800000, 2500000, 2800000, 3000000, 3300000, 3300000,
};

static const unsigned int mt6329_va2_voltages[] = {
	2500000, 2800000,
};

static int mt6329_check(struct regmap *map)
{
	const unsigned int controls[] = { MT6329_VUSB, MT6329_VMC };
	unsigned int low, high, value, i;
	int ret;

	ret = regmap_read(map, 0, &low);
	if (ret)
		return ret;
	ret = regmap_read(map, 1, &high);
	if (ret)
		return ret;
	if ((high << 8 | low) != 0x1029)
		return -ENODEV;
	for (i = 0; i < ARRAY_SIZE(controls); i++) {
		ret = regmap_read(map, controls[i], &value);
		if (ret)
			return ret;
		if (value & BIT(1))
			return -EOPNOTSUPP;
	}
	return 0;
}

static int mt6329_get_status(struct regulator_dev *rdev)
{
	unsigned int value;
	int ret;

	ret = regmap_read(rdev->regmap, rdev->desc->enable_reg, &value);
	if (ret)
		return ret;
	return value & BIT(7) ? REGULATOR_STATUS_ON : REGULATOR_STATUS_OFF;
}

static const struct regulator_ops mt6329_vusb_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_status = mt6329_get_status,
};

static const struct regulator_ops mt6329_vmc_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_status = mt6329_get_status,
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

static const struct regulator_ops mt6329_va2_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_status = mt6329_get_status,
	.list_voltage = regulator_list_voltage_table,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
};

static int mt6329_slot_is_enabled(struct regulator_dev *rdev)
{
	unsigned int val;
	int ret;

	ret = regmap_read(rdev->regmap, rdev->desc->enable_reg, &val);
	if (ret)
		return ret;
	if (val & BIT(1))
		return -EOPNOTSUPP;
	if (!!(val & BIT(0)) != !!(val & BIT(7)))
		return -EIO;

	return !!(val & BIT(7));
}

static int mt6329_vgp_fault(struct regulator_dev *rdev)
{
	unsigned int oc;
	int ret;

	ret = regmap_read(rdev->regmap, MT6329_OCSTATUS1, &oc);
	if (ret)
		return ret;

	return oc & BIT(3) ? -EIO : 0;
}

/* On MT6329 0x1029 VGP can be on with bit 7 of the control byte low. */
static int mt6329_vgp_is_enabled(struct regulator_dev *rdev)
{
	unsigned int val, status;
	int ret;

	ret = regmap_read(rdev->regmap, MT6329_VGP, &val);
	if (ret)
		return ret;
	if (val & BIT(1))
		return -EOPNOTSUPP;
	ret = regmap_read(rdev->regmap, MT6329_LDO_STATUS1, &status);
	if (ret)
		return ret;
	if (!(status & BIT(3)))
		return val & (BIT(0) | BIT(7)) ? -EIO : 0;
	if (!(val & BIT(0)))
		return -EIO;

	return mt6329_vgp_fault(rdev) ?: 1;
}

static int mt6329_vgp_status(struct regulator_dev *rdev)
{
	int ret = mt6329_vgp_is_enabled(rdev);

	if (ret < 0)
		return ret;

	return ret ? REGULATOR_STATUS_ON : REGULATOR_STATUS_OFF;
}

static int mt6329_vgp_select(struct regulator_dev *rdev, unsigned int sel)
{
	int ret;

	/* Do not change the selector underneath a live I/O bank. */
	ret = mt6329_vgp_is_enabled(rdev);
	if (ret)
		return ret < 0 ? ret : -EBUSY;

	ret = regulator_set_voltage_sel_regmap(rdev, sel);
	if (ret)
		return ret;
	ret = regulator_get_voltage_sel_regmap(rdev);
	if (ret < 0)
		return ret;

	return (unsigned int)ret == sel ? 0 : -EIO;
}

static int mt6329_vgp_disable(struct regulator_dev *rdev)
{
	unsigned int val;
	int ret;

	ret = regulator_disable_regmap(rdev);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(rdev->regmap, MT6329_LDO_STATUS1, val,
				       !(val & BIT(3)), 100, 10000);
	if (ret)
		return ret;
	ret = mt6329_vgp_is_enabled(rdev);

	return ret > 0 ? -EIO : ret;
}

static int mt6329_vgp_enable(struct regulator_dev *rdev)
{
	unsigned int val;
	int ret, off;

	ret = mt6329_vgp_is_enabled(rdev);
	if (ret)
		return ret < 0 ? ret : -EBUSY;
	ret = mt6329_vgp_fault(rdev);
	if (ret)
		return ret;
	ret = regulator_enable_regmap(rdev);
	if (!ret)
		ret = regmap_read_poll_timeout(rdev->regmap, MT6329_LDO_STATUS1, val,
					       val & BIT(3), 100, 10000);
	if (!ret) {
		ret = mt6329_vgp_is_enabled(rdev);
		if (ret == 1)
			return 0;
	}

	off = mt6329_vgp_disable(rdev);
	if (off)
		dev_err(rdev_get_dev(rdev), "VGP enable rollback failed (%d)\n", off);

	return ret ?: -EIO;
}

static const struct regulator_ops mt6329_vmch_ops = {
	.is_enabled = mt6329_slot_is_enabled,
	.get_status = mt6329_get_status,
	.list_voltage = regulator_list_voltage_table,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
};

static const struct regulator_ops mt6329_vgp_ops = {
	.enable = mt6329_vgp_enable,
	.disable = mt6329_vgp_disable,
	.is_enabled = mt6329_vgp_is_enabled,
	.get_status = mt6329_vgp_status,
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = mt6329_vgp_select,
};

static const struct regulator_desc mt6329_regulators[] = {
	{
		.name = "vusb",
		.of_match = "vusb",
		.regulators_node = "regulators",
		.id = 0,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.ops = &mt6329_vusb_ops,
		.n_voltages = 1,
		.fixed_uV = 3300000,
		.enable_reg = MT6329_VUSB,
		.enable_mask = BIT(0),
		.enable_time = 10000,
	}, {
		.name = "vmc",
		.of_match = "vmc",
		.regulators_node = "regulators",
		.id = 1,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.ops = &mt6329_vmc_ops,
		.n_voltages = ARRAY_SIZE(mt6329_vmc_voltages),
		.volt_table = mt6329_vmc_voltages,
		.vsel_reg = MT6329_VMC,
		.vsel_mask = 0x70,
		.enable_reg = MT6329_VMC,
		.enable_mask = BIT(0),
	},
	{
		.name = "va2",
		.of_match = "va2",
		.regulators_node = "regulators",
		.id = 2,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.ops = &mt6329_va2_ops,
		.n_voltages = ARRAY_SIZE(mt6329_va2_voltages),
		.volt_table = mt6329_va2_voltages,
		.vsel_reg = MT6329_VA2,
		.vsel_mask = BIT(4),
		.enable_reg = MT6329_VA2,
		.enable_mask = BIT(0),
	},
	{
		.name = "vmch",
		.of_match = "vmch",
		.regulators_node = "regulators",
		.id = 3,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.ops = &mt6329_vmch_ops,
		.n_voltages = ARRAY_SIZE(mt6329_vmc_voltages),
		.volt_table = mt6329_vmc_voltages,
		.vsel_reg = MT6329_VMCH,
		.vsel_mask = 0x70,
		.enable_reg = MT6329_VMCH,
		.enable_mask = BIT(0),
	},
	{
		.name = "vgp",
		.of_match = "vgp",
		.regulators_node = "regulators",
		.id = 4,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.ops = &mt6329_vgp_ops,
		.n_voltages = ARRAY_SIZE(mt6329_vmc_voltages),
		.volt_table = mt6329_vmc_voltages,
		.vsel_reg = MT6329_VGP,
		.vsel_mask = 0x70,
		.enable_reg = MT6329_VGP,
		.enable_mask = BIT(0),
	},
};

static int mt6329_probe(struct platform_device *pdev)
{
	struct regulator_config config = { .dev = pdev->dev.parent };
	struct fwnode_handle *regulators __free(fwnode_handle) =
		device_get_named_child_node(config.dev, "regulators");
	struct regulator_dev *rdev;
	struct regmap *map;
	unsigned int i;
	int ret;

	if (!regulators)
		return -ENODEV;
	map = dev_get_regmap(pdev->dev.parent, "power");
	if (!map)
		return -ENODEV;
	ret = mt6329_check(map);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Unsupported PMIC identity or control mode\n");
	config.regmap = map;
	for (i = 0; i < ARRAY_SIZE(mt6329_regulators); i++) {
		struct fwnode_handle *node __free(fwnode_handle) =
			fwnode_get_named_child_node(regulators,
						    mt6329_regulators[i].of_match);

		if (!node || !fwnode_device_is_available(node))
			continue;
		if (mt6329_regulators[i].enable_reg == MT6329_VGP) {
			unsigned int val;

			/* Never offer a firmware-owned rail for unused-LDO cleanup. */
			ret = regmap_read(map, MT6329_VGP, &val);
			if (ret || (val & (BIT(7) | BIT(1) | BIT(0))))
				continue;
		}
		rdev = devm_regulator_register(&pdev->dev, &mt6329_regulators[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
					     "Cannot register regulator\n");
	}
	return 0;
}

static const struct platform_device_id mt6329_ids[] = {
	{ "mt6329-regulator" },
	{ }
};
MODULE_DEVICE_TABLE(platform, mt6329_ids);

static struct platform_driver mt6329_driver = {
	.driver = {
		.name = "mt6329-regulator",
	},
	.probe = mt6329_probe,
	.id_table = mt6329_ids,
};
module_platform_driver(mt6329_driver);

MODULE_DESCRIPTION("MediaTek MT6329 regulators");
MODULE_LICENSE("GPL");
