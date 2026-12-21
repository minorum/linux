// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014 MediaTek Inc.
 */

#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "reset.h"

static inline struct mtk_clk_rst_data *to_mtk_clk_rst_data(struct reset_controller_dev *rcdev)
{
	return container_of(rcdev, struct mtk_clk_rst_data, rcdev);
}

/* A local reset must not power up a domain or outlive its clock user. */
static int mtk_reset_power_get(struct mtk_clk_rst_data *data)
{
	int ret;

	if (!data->desc->need_runtime_pm)
		return 0;

	ret = pm_runtime_get_if_in_use(data->rcdev.dev);
	return ret > 0 ? 0 : ret ?: -EHOSTDOWN;
}

static void mtk_reset_power_put(struct mtk_clk_rst_data *data)
{
	if (data->desc->need_runtime_pm)
		pm_runtime_put(data->rcdev.dev);
}

static int mtk_reset_status(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct mtk_clk_rst_data *data = to_mtk_clk_rst_data(rcdev);
	const struct mtk_clk_rst_desc *desc = data->desc;
	const u16 *offsets = desc->rst_status_ofs ?: desc->rst_bank_ofs;
	unsigned int val;
	int ret;

	ret = mtk_reset_power_get(data);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, offsets[id / RST_NR_PER_BANK], &val);
	mtk_reset_power_put(data);
	if (ret)
		return ret;

	return !!(val & BIT(id % RST_NR_PER_BANK));
}

static int mtk_reset_update(struct reset_controller_dev *rcdev,
			    unsigned long id, bool deassert)
{
	struct mtk_clk_rst_data *data = to_mtk_clk_rst_data(rcdev);
	const struct mtk_clk_rst_desc *desc = data->desc;
	unsigned int bank = id / RST_NR_PER_BANK;
	unsigned int offset = desc->rst_bank_ofs[bank];
	unsigned int mask = BIT(id % RST_NR_PER_BANK), val;
	int ret;

	ret = mtk_reset_power_get(data);
	if (ret)
		return ret;

	if (desc->version == MTK_RST_SIMPLE)
		ret = regmap_update_bits(data->regmap, offset, mask, deassert ? 0 : mask);
	else
		ret = regmap_write(data->regmap, offset + (deassert ? 4 : 0), mask);
	if (!ret && desc->rst_status_ofs) {
		ret = regmap_read(data->regmap, desc->rst_status_ofs[bank], &val);
		if (!ret && !!(val & mask) == deassert)
			ret = -EIO;
	}

	mtk_reset_power_put(data);
	return ret;
}

static int mtk_reset_assert(struct reset_controller_dev *rcdev,
			    unsigned long id)
{
	return mtk_reset_update(rcdev, id, false);
}

static int mtk_reset_deassert(struct reset_controller_dev *rcdev,
			      unsigned long id)
{
	return mtk_reset_update(rcdev, id, true);
}

static int mtk_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	int ret;

	ret = mtk_reset_assert(rcdev, id);
	if (ret)
		return ret;

	return mtk_reset_deassert(rcdev, id);
}

static const struct reset_control_ops mtk_reset_ops = {
	.assert = mtk_reset_assert,
	.deassert = mtk_reset_deassert,
	.reset = mtk_reset,
	.status = mtk_reset_status,
};

static const struct reset_control_ops mtk_reset_ops_no_status = {
	.assert = mtk_reset_assert,
	.deassert = mtk_reset_deassert,
	.reset = mtk_reset,
};

static int reset_xlate(struct reset_controller_dev *rcdev,
		       const struct of_phandle_args *reset_spec)
{
	struct mtk_clk_rst_data *data = to_mtk_clk_rst_data(rcdev);

	if (reset_spec->args[0] >= rcdev->nr_resets ||
	    reset_spec->args[0] >= data->desc->rst_idx_map_nr)
		return -EINVAL;

	return data->desc->rst_idx_map[reset_spec->args[0]];
}

int mtk_register_reset_controller_with_dev(struct device *dev,
					   const struct mtk_clk_rst_desc *desc)
{
	struct device_node *np = dev->of_node;
	struct regmap *regmap;
	const struct reset_control_ops *rcops = NULL;
	struct mtk_clk_rst_data *data;
	int ret;

	if (!desc) {
		dev_err(dev, "mtk clock reset desc is NULL\n");
		return -EINVAL;
	}

	switch (desc->version) {
	case MTK_RST_SIMPLE:
		rcops = &mtk_reset_ops;
		break;
	case MTK_RST_SET_CLR:
		rcops = desc->rst_status_ofs ? &mtk_reset_ops : &mtk_reset_ops_no_status;
		break;
	default:
		dev_err(dev, "Unknown reset version %d\n", desc->version);
		return -EINVAL;
	}

	regmap = device_node_to_regmap(np);
	if (IS_ERR(regmap)) {
		dev_err(dev, "Cannot find regmap %pe\n", regmap);
		return PTR_ERR(regmap);
	}

	data = devm_kzalloc_obj(dev, *data);
	if (!data)
		return -ENOMEM;

	data->desc = desc;
	data->regmap = regmap;
	data->rcdev.owner = THIS_MODULE;
	data->rcdev.ops = rcops;
	data->rcdev.of_node = np;
	data->rcdev.dev = dev;

	if (data->desc->rst_idx_map_nr > 0) {
		data->rcdev.of_reset_n_cells = 1;
		data->rcdev.nr_resets = desc->rst_idx_map_nr;
		data->rcdev.of_xlate = reset_xlate;
	} else {
		data->rcdev.nr_resets = desc->rst_bank_nr * RST_NR_PER_BANK;
	}

	ret = devm_reset_controller_register(dev, &data->rcdev);
	if (ret) {
		dev_err(dev, "could not register reset controller: %d\n", ret);
		return ret;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_register_reset_controller_with_dev);

MODULE_LICENSE("GPL");

#ifdef CONFIG_COMMON_CLK_MEDIATEK_RESET_KUNIT_TEST
#include "reset-test.c"
#endif
