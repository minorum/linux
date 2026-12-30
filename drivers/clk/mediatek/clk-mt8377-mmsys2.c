// SPDX-License-Identifier: GPL-2.0-only
#include <dt-bindings/clock/mediatek,mt8377-mmsys.h>
#include <dt-bindings/reset/mediatek,mt8377-resets.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include "clk-gate.h"
#include "clk-mtk.h"
#include "clk-mt8377-dcm.h"
#include "reset.h"

#define MMSYS2_CG_STA		0x300
#define MMSYS2_CG_SET		0x304
#define MMSYS2_CG_CLR		0x308
#define MMSYS2_RST_STA		0x30c
#define MMSYS2_RST_SET		0x310
#define MMSYS2_AXI		0x400
#define MMSYS2_AXI_MFG		BIT(2)
#define MMSYS2_AXI_AUDIO	BIT(3)
#define MMSYS2_MFG_PROTECT	0x404
#define MMSYS2_PROT_REQ		BIT(0)
#define MMSYS2_PROT_IDLE	BIT(16)
#define MMSYS2_PROT_READY	BIT(17)
#define MMSYS2_PROTECTED	(MMSYS2_PROT_REQ | MMSYS2_PROT_IDLE | MMSYS2_PROT_READY)
#define MMSYS2_MFG_CORE_CLK	0x504
#define MMSYS2_MFG_CORE_CLK_MASK	GENMASK(2, 0)
#define MMSYS2_MFG_CORE_DCM	BIT(2)
#define MMSYS2_MFG_CORE_CLK_MEM	0x1
#define MMSYS2_MFG_CORE_CLK_SYS	0x4
#define MMSYS2_MFG_CORE_CLK_G3D	0x6
#define MMSYS2_CG_MFG		BIT(4)
#define MMSYS2_CG_G3D		BIT(14)
#define MMSYS2_CG_MFG_HALF	BIT(19)
#define MMSYS2_CG_GPU		(MMSYS2_CG_G3D | MMSYS2_CG_MFG | MMSYS2_CG_MFG_HALF)
#define MMSYS2_CG_GDC		BIT(2)
#define MMSYS2_CG_GDC_HALF	BIT(16)
#define MMSYS2_CG_GDC_SHARE	(MMSYS2_CG_GDC | MMSYS2_CG_GDC_HALF)
#define MMSYS2_CG_F26M		BIT(15)
#define MMSYS2_CG_AUDIO		BIT(18)

/* The shared APB bridge and reserved lines are not consumer resets. */
static u16 mt8377_mm2_resets[] = {
	[MT8377_MM2_RST_LARB3] = 0,
	[MT8377_MM2_RST_GDC] = 1,
	[MT8377_MM2_RST_G2D] = 2,
	[MT8377_MM2_RST_MFG] = 3,
};

static const struct mtk_clk_rst_desc mt8377_mm2_rst = {
	.version = MTK_RST_SET_CLR,
	.rst_bank_ofs = (u16[]){ MMSYS2_RST_SET },
	.rst_status_ofs = (u16[]){ MMSYS2_RST_STA },
	.rst_bank_nr = 1,
	.rst_idx_map = mt8377_mm2_resets,
	.rst_idx_map_nr = ARRAY_SIZE(mt8377_mm2_resets),
	.need_runtime_pm = true,
};

static const struct mtk_gate_regs mt8377_mm2_regs = {
	.sta_ofs = MMSYS2_CG_STA,
	.set_ofs = MMSYS2_CG_SET,
	.clr_ofs = MMSYS2_CG_CLR,
};

#define GATE_MM2(_id, _name, _parent, _shift, _flags) \
	GATE_MTK_FLAGS(CLK_MT8377_MM2_ ## _id, "mt8377_mm2_" _name, _parent, \
		       &mt8377_mm2_regs, _shift, &mtk_clk_gate_ops_setclr, _flags)

/* The full-speed GDC clock shares the MFG memory input. */
static const struct mtk_gate mt8377_mm2_gates[] = {
	/* LARB3 FULL follows SMI common. HALF belongs to the MM clock domain. */
	GATE_MM2(LARB3, "larb3", "mt8377_axi", 0, 0),
	GATE_MM2(GDC, "gdc", "mt8377_axi", 2, 0),
	GATE_MM2(G2D, "g2d", NULL, 3, 0),
	GATE_MM2(F26M, "f26m", "mt8377_f26m", 15, CLK_IGNORE_UNUSED),
	GATE_MM2(GDC_HALF, "gdc_half", "mt8377_mfg_sys", 16, 0),
	GATE_MM2(LARB3_HALF, "larb3_half", "mt8377_mfg_sys", 17, 0),
};

/* Stock Modecom version page and GDC APB registers for the RAM diagnostic. */

struct mt8377_mmsys2 {
	struct clk_hw hw;
	struct clk_hw audio;
	struct clk *audio_ref;
	struct clk_bulk_data gdc[2];
	bool gate_failed;
	struct regmap *map;
	struct device *dev;
	unsigned int saved_core_clk;
	u8 parent;
};

static int mt8377_gdc_enable(struct mt8377_mmsys2 *mm)
{
	unsigned int status;
	int ret;

	/* Older trees describe the GPU clock alone. */
	if (!mm->gdc[0].clk)
		return 0;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(mm->gdc), mm->gdc);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(mm->map, MMSYS2_CG_STA, status,
				       !(status & MMSYS2_CG_GDC_SHARE), 5, 1000);
	if (ret)
		clk_bulk_disable_unprepare(ARRAY_SIZE(mm->gdc), mm->gdc);

	return ret;
}

/*
 * Roll back a failed prepare or stop a clock group. Disconnect AXI before
 * setting any gate and confirm a full stop before changing the MFG mux.
 * An inherited open way must remain open. If the previous state cannot be
 * verified, block a retry and prevent genpd from cutting power.
 */
static int mt8377_mm2_restore(struct mt8377_mmsys2 *mm, u32 way, u32 gates, u32 axi)
{
	u32 mask = way == MMSYS2_AXI_MFG ? MMSYS2_CG_GPU : MMSYS2_CG_AUDIO;
	u32 status;
	int ret = 0;

	gates &= mask;
	axi &= way;
	if (!axi)
		ret = regmap_clear_bits(mm->map, MMSYS2_AXI, way);
	if (!ret)
		ret = regmap_read_poll_timeout(mm->map, MMSYS2_AXI, status,
					       (status & way) == axi, 5, 1000);
	if (!ret && !axi && gates)
		ret = regmap_write(mm->map, MMSYS2_CG_SET, gates);
	if (!ret)
		ret = regmap_read_poll_timeout(mm->map, MMSYS2_CG_STA, status,
					       (status & mask) == gates, 5, 1000);
	if (!ret && way == MMSYS2_AXI_MFG) {
		u32 saved = mm->saved_core_clk & MMSYS2_MFG_CORE_CLK_MASK;

		if (!axi && gates == mask)
			ret = regmap_update_bits(mm->map, MMSYS2_MFG_CORE_CLK,
						 MMSYS2_MFG_CORE_CLK_MASK, saved);
		if (!ret)
			ret = regmap_read(mm->map, MMSYS2_MFG_CORE_CLK, &status);
		if (!ret && (status & MMSYS2_MFG_CORE_CLK_MASK) != saved)
			ret = -EIO;
	}

	if (ret) {
		WRITE_ONCE(mm->gate_failed, true);
		dev_err(mm->dev, "failed to restore MM2 way %#x: %d\n", way, ret);
	}

	return ret;
}

/* Select the source, then open the gates and the AXI way. */
static int mt8377_mm2_gpu_start(struct mt8377_mmsys2 *mm)
{
	unsigned int source, status, old, axi;
	int ret;

	if (READ_ONCE(mm->gate_failed))
		return -EIO;
	/* Keep SYS and MEM direct. Only G3D has a qualified active DCM rate. */
	switch (mm->parent) {
	case 0:
		source = MMSYS2_MFG_CORE_CLK_G3D;
		break;
	case 1:
		source = MMSYS2_MFG_CORE_CLK_SYS & ~MMSYS2_MFG_CORE_DCM;
		break;
	case 2:
		source = MMSYS2_MFG_CORE_CLK_MEM;
		break;
	default:
		return -EINVAL;
	}
	ret = regmap_read(mm->map, MMSYS2_CG_STA, &old);
	if (ret)
		return ret;

	ret = regmap_read(mm->map, MMSYS2_AXI, &axi);
	if (ret)
		return ret;

	ret = regmap_read(mm->map, MMSYS2_MFG_CORE_CLK, &mm->saved_core_clk);
	if (ret)
		return ret;

	/*
	 * Initial G3D acquisition can inherit open gates. Only select another
	 * input after a complete gate and AXI shutdown.
	 */
	if (source != MMSYS2_MFG_CORE_CLK_G3D &&
	    ((old & MMSYS2_CG_GPU) != MMSYS2_CG_GPU || (axi & MMSYS2_AXI_MFG)))
		return -EBUSY;

	/* Program the source and DCM before opening the GPU gates. */
	ret = regmap_update_bits(mm->map, MMSYS2_MFG_CORE_CLK,
				 MMSYS2_MFG_CORE_CLK_MASK, source);
	if (!ret)
		ret = regmap_read(mm->map, MMSYS2_MFG_CORE_CLK, &status);
	if (!ret && (status & MMSYS2_MFG_CORE_CLK_MASK) != source)
		ret = -EIO;
	if (!ret)
		ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_G3D);
	if (!ret)
		ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_MFG);
	if (!ret)
		ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_MFG_HALF);
	if (!ret)
		ret = regmap_read_poll_timeout(mm->map, MMSYS2_CG_STA, status,
					       !(status & MMSYS2_CG_GPU), 5, 1000);
	if (!ret)
		ret = regmap_set_bits(mm->map, MMSYS2_AXI, MMSYS2_AXI_MFG);
	if (!ret)
		ret = regmap_read_poll_timeout(mm->map, MMSYS2_AXI, status,
					       status & MMSYS2_AXI_MFG, 5, 1000);
	if (ret && mt8377_mm2_restore(mm, MMSYS2_AXI_MFG, old, axi))
		return -EIO;

	return ret;
}

static int mt8377_mmsys2_gpu_prepare(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);
	int ret;

	ret = mt8377_mm2_gpu_start(mm);
	if (ret)
		return ret;
	ret = mt8377_gdc_enable(mm);
	if (ret && mt8377_mm2_restore(mm, MMSYS2_AXI_MFG, MMSYS2_CG_GPU, 0))
		return -EIO;

	return ret;
}

static void mt8377_mmsys2_gpu_unprepare(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);

	if (mm->gdc[0].clk)
		clk_bulk_disable_unprepare(ARRAY_SIZE(mm->gdc), mm->gdc);
	mt8377_mm2_restore(mm, MMSYS2_AXI_MFG, MMSYS2_CG_GPU, 0);
}

static u8 mt8377_mmsys2_gpu_get_parent(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);

	return mm->parent;
}

/* Request or release the bus protection of the GPU's register port. */
static int mt8377_mm2_gpu_protect(struct mt8377_mmsys2 *mm, bool on)
{
	u32 want = on ? MMSYS2_PROTECTED : MMSYS2_PROT_IDLE;
	u32 status;
	int ret;

	ret = regmap_write(mm->map, MMSYS2_MFG_PROTECT, on ? MMSYS2_PROT_REQ : 0);
	if (ret)
		return ret;
	return regmap_read_poll_timeout(mm->map, MMSYS2_MFG_PROTECT, status,
					status == want, 1, 100);
}

/*
 * The mux may only switch with the GPU's gates and AXI way closed. A running
 * clock stops for the switch, so its consumer must have the GPU idle and keep
 * off its registers: a CPU access in between hangs the SoC.
 */
static int mt8377_mmsys2_gpu_set_parent(struct clk_hw *hw, u8 index)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);
	u8 old = mm->parent;
	int ret;

	if (!clk_hw_is_prepared(hw)) {
		/* The next prepare applies it: MM2 may lose state until then. */
		mm->parent = index;
		return 0;
	}

	ret = mt8377_mm2_gpu_protect(mm, true);
	if (ret)
		goto release;
	ret = mt8377_mm2_restore(mm, MMSYS2_AXI_MFG, MMSYS2_CG_GPU, 0);
	if (ret)
		return ret;
	mm->parent = index;
	ret = mt8377_mm2_gpu_start(mm);
	if (ret) {
		mm->parent = old;
		/* Without a clock, leave the port held. */
		if (mt8377_mm2_gpu_start(mm)) {
			WRITE_ONCE(mm->gate_failed, true);
			return -EIO;
		}
	}
release:
	if (mt8377_mm2_gpu_protect(mm, false)) {
		WRITE_ONCE(mm->gate_failed, true);
		return -EIO;
	}
	return ret;
}

static unsigned long mt8377_mmsys2_gpu_rate(struct clk_hw *hw, unsigned long parent)
{
	return parent;
}

/*
 * These clocks switch in prepare and unprepare. The CCF checks runtime
 * power before is_enabled, so read only the MM2 gate and AXI registers.
 */
static int mt8377_mm2_path_enabled(struct mt8377_mmsys2 *mm, u32 gates, u32 way)
{
	unsigned int status, axi;

	if (regmap_read(mm->map, MMSYS2_CG_STA, &status) || (status & gates))
		return 0;
	if (regmap_read(mm->map, MMSYS2_AXI, &axi))
		return 0;
	return !!(axi & way);
}

static int mt8377_mmsys2_gpu_is_enabled(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);

	return mt8377_mm2_path_enabled(mm, MMSYS2_CG_GPU, MMSYS2_AXI_MFG);
}

static int mt8377_audio_is_enabled(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, audio);

	return mt8377_mm2_path_enabled(mm, MMSYS2_CG_AUDIO | MMSYS2_CG_F26M,
					 MMSYS2_AXI_AUDIO);
}

static const struct clk_ops mt8377_mmsys2_gpu_ops = {
	.get_parent = mt8377_mmsys2_gpu_get_parent,
	.set_parent = mt8377_mmsys2_gpu_set_parent,
	.determine_rate = __clk_mux_determine_rate_closest,
	.recalc_rate = mt8377_mmsys2_gpu_rate,
	.prepare = mt8377_mmsys2_gpu_prepare,
	.unprepare = mt8377_mmsys2_gpu_unprepare,
	.is_enabled = mt8377_mmsys2_gpu_is_enabled,
};

static int mt8377_audio_prepare(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, audio);
	unsigned int old, axi, status;
	int ret;

	if (READ_ONCE(mm->gate_failed))
		return -EIO;
	ret = regmap_read(mm->map, MMSYS2_CG_STA, &old);
	if (ret)
		return ret;
	ret = regmap_read(mm->map, MMSYS2_AXI, &axi);
	if (ret)
		return ret;

	/* Do not change clocks under a partially enabled firmware path. */
	if (axi & MMSYS2_AXI_AUDIO) {
		if (old & (MMSYS2_CG_AUDIO | MMSYS2_CG_F26M))
			return -EBUSY;
		return clk_prepare_enable(mm->audio_ref);
	}

	ret = clk_prepare_enable(mm->audio_ref);
	if (ret)
		return ret;
	ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_AUDIO);
	if (!ret)
		ret = regmap_read_poll_timeout(mm->map, MMSYS2_CG_STA, status,
					       !(status & (MMSYS2_CG_AUDIO | MMSYS2_CG_F26M)),
					       5, 1000);
	if (!ret)
		ret = regmap_set_bits(mm->map, MMSYS2_AXI, MMSYS2_AXI_AUDIO);
	if (!ret)
		ret = regmap_read_poll_timeout(mm->map, MMSYS2_AXI, status,
					       status & MMSYS2_AXI_AUDIO, 5, 1000);
	if (!ret)
		return 0;

	if (mt8377_mm2_restore(mm, MMSYS2_AXI_AUDIO, old, axi))
		return -EIO;
	/* Keep an inherited reference running if the handoff failed. */
	if (old & MMSYS2_CG_F26M)
		clk_disable_unprepare(mm->audio_ref);
	else
		WRITE_ONCE(mm->gate_failed, true);

	return ret;
}

static void mt8377_audio_unprepare(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, audio);

	if (!mt8377_mm2_restore(mm, MMSYS2_AXI_AUDIO, MMSYS2_CG_AUDIO, 0))
		clk_disable_unprepare(mm->audio_ref);
}

static const struct clk_ops mt8377_audio_ops = {
	.prepare = mt8377_audio_prepare,
	.unprepare = mt8377_audio_unprepare,
	.is_enabled = mt8377_audio_is_enabled,
};

static void mt8377_mm2_unregister_gates(void *data)
{
	mtk_clk_unregister_gates(mt8377_mm2_gates, ARRAY_SIZE(mt8377_mm2_gates), data);
}

static int mt8377_mmsys2_probe(struct platform_device *pdev)
{
	struct clk_parent_data parents[3] = { [0].index = 0, [2].index = 2 };
	struct clk_init_data init = {
		.name = "mt8377_mmsys2_gpu",
		.ops = &mt8377_mmsys2_gpu_ops,
		.parent_data = parents,
		.num_parents = 1,
	};
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct mt8377_mmsys2 *mm;
	u32 cells;
	int ret, count;

	mm = devm_kzalloc(dev, sizeof(*mm), GFP_KERNEL);
	if (!mm)
		return -ENOMEM;

	mm->dev = dev;
	platform_set_drvdata(pdev, mm);
	mm->map = device_node_to_regmap(dev->of_node);
	if (IS_ERR(mm->map))
		return PTR_ERR(mm->map);

	/* The clock core holds a runtime PM reference while prepared. */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	count = of_clk_get_parent_count(dev->of_node);
	if (count < 1 || count > ARRAY_SIZE(parents))
		return -EINVAL;
	if (count >= 2) {
		parents[1].hw = devm_clk_hw_register_fixed_factor_index(dev, "mt8377_mfg_sys",
								       1, 0, 1, 2);
		if (IS_ERR(parents[1].hw))
			return PTR_ERR(parents[1].hw);
		init.num_parents = count;
	}

	mm->hw.init = &init;
	ret = devm_clk_hw_register(dev, &mm->hw);
	if (ret)
		return ret;

	ret = of_property_read_u32(dev->of_node, "#clock-cells", &cells);
	if (ret)
		return ret;
	if (!cells)
		return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &mm->hw);
	if (cells != 1)
		return -EINVAL;

	data = devm_kzalloc(dev, struct_size(data, hws, CLK_MT8377_MM2_NR_CLK), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = CLK_MT8377_MM2_NR_CLK;
	data->hws[CLK_MT8377_MM2_GPU] = &mm->hw;
	mm->audio.init = &(const struct clk_init_data) {
		.name = "mt8377_mm2_audio",
		.ops = &mt8377_audio_ops,
		.parent_names = (const char *[]){ "mt8377_mfg_sys" },
		.num_parents = 1,
	};
	ret = devm_clk_hw_register(dev, &mm->audio);
	if (ret)
		return ret;
	data->hws[CLK_MT8377_MM2_AUDIO] = &mm->audio;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;
	ret = mtk_clk_register_gates(dev, dev->of_node, mt8377_mm2_gates,
				     ARRAY_SIZE(mt8377_mm2_gates), data);
	if (!ret)
		ret = devm_add_action_or_reset(dev, mt8377_mm2_unregister_gates, data);
	pm_runtime_put(dev);
	if (ret)
		return ret;

	/* MFG uses both sides of the graphics cache while its clocks run. */
	mm->gdc[0].id = "gdc";
	mm->gdc[1].id = "gdc-half";
	mm->gdc[0].clk = devm_clk_hw_get_clk(dev, data->hws[CLK_MT8377_MM2_GDC], "gdc");
	if (IS_ERR(mm->gdc[0].clk))
		return PTR_ERR(mm->gdc[0].clk);
	mm->gdc[1].clk = devm_clk_hw_get_clk(dev, data->hws[CLK_MT8377_MM2_GDC_HALF], "gdc-half");
	if (IS_ERR(mm->gdc[1].clk))
		return PTR_ERR(mm->gdc[1].clk);

	mm->audio_ref = devm_clk_hw_get_clk(dev, data->hws[CLK_MT8377_MM2_F26M], "f26m");
	if (IS_ERR(mm->audio_ref))
		return PTR_ERR(mm->audio_ref);

	if (of_property_present(dev->of_node, "#reset-cells")) {
		ret = mtk_register_reset_controller_with_dev(dev, &mt8377_mm2_rst);
		if (ret)
			return ret;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct of_device_id mt8377_mmsys2_of_match[] = {
	{ .compatible = "mediatek,mt8377-mmsys2" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_mmsys2_of_match);

static int mt8377_mm2_resume(struct device *dev)
{
	struct mt8377_mmsys2 *mm = dev_get_drvdata(dev);

	return mt8377_enable_dcm(mm->map, MT8377_MM2_DCMCTL);
}

static int mt8377_mm2_resume_noirq(struct device *dev)
{
	if (pm_runtime_status_suspended(dev))
		return 0;

	return mt8377_mm2_resume(dev);
}

static int mt8377_mm2_can_suspend(struct device *dev)
{
	struct mt8377_mmsys2 *mm = dev_get_drvdata(dev);

	return READ_ONCE(mm->gate_failed) ? -EBUSY : 0;
}

static const struct dev_pm_ops mt8377_mm2_pm_ops = {
	RUNTIME_PM_OPS(mt8377_mm2_can_suspend, mt8377_mm2_resume, NULL)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(mt8377_mm2_can_suspend, mt8377_mm2_resume_noirq)
};

static struct platform_driver mt8377_mmsys2_driver = {
	.probe = mt8377_mmsys2_probe,
	.driver = {
		.name = "mt8377-mmsys2",
		.pm = pm_ptr(&mt8377_mm2_pm_ops),
		.of_match_table = mt8377_mmsys2_of_match,
		.suppress_bind_attrs = true,
	},
};

module_platform_driver(mt8377_mmsys2_driver);

MODULE_DESCRIPTION("MediaTek MT8377 MMSYS2 GPU clock");
MODULE_LICENSE("GPL");
