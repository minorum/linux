// SPDX-License-Identifier: GPL-2.0-only
#include <dt-bindings/clock/mediatek,mt8377-mmsys.h>
#include <dt-bindings/reset/mediatek,mt8377-resets.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/clk/mt8377.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/wordpart.h>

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
#define MMSYS2_MFG_STATUS	0x518
#define MMSYS2_MFG_IDLE		BIT(0)
#define MMSYS2_CG_MFG		BIT(4)
#define MMSYS2_CG_G3D		BIT(14)
#define MMSYS2_CG_MFG_HALF	BIT(19)
#define MMSYS2_CG_GPU		(MMSYS2_CG_G3D | MMSYS2_CG_MFG | MMSYS2_CG_MFG_HALF)
#define MMSYS2_CG_GDC		BIT(2)
#define MMSYS2_CG_GDC_HALF	BIT(16)
#define MMSYS2_CG_GDC_SHARE	(MMSYS2_CG_GDC | MMSYS2_CG_GDC_HALF)
#define MMSYS2_CG_LARB3		(BIT(0) | BIT(17))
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
#define MT8377_CHIP_VERSION_BASE	0xf8000000
#define MT8377_LARB3_BASE	0xc20c1000
#define MT8377_LARB3_CREDIT	0x70
#define MT8377_LARB3_CREDIT2	0x74
#define MT8377_LARB3_CREDIT_RESET	0x20202020
#define MT8377_LARB3_3D_CREDITS	GENMASK(23, 8)
#define MT8377_LARB3_3D_CREDIT_TEST	0x00010100
#define MT8377_GDC_APB_BASE	0xc20c4000
#define MT8377_GDC_ID		0x1008
#define MT8377_GDC_OP		0x04
#define MT8377_GDC_OP_CLEAR	BIT(0)
#define MT8377_GDC_WAY_EN	0x08
#define MT8377_GDC_SOFT_RESET	0x0c
#define MT8377_GDC_WRAPPER_MODE	0x50
#define MT8377_GDC_SELF_FREE	0x5c
#define MT8377_GDC_WRAPPER_FW_ACCESS	BIT(0)
#define MT8377_CHIP_SUBCODE	0x8b00

static bool mfg_memory_clock;
static bool mfg_system_clock;
static bool mfg_direct_clock;
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_TIMER_RATE_TEST) && \
	!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_MMU_TEST) && \
	!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_IRQ_TEST) && \
	!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED)
module_param(mfg_memory_clock, bool, 0600);
MODULE_PARM_DESC(mfg_memory_clock, "Sample MFG MEM on a timer-only direct clock probe");
module_param(mfg_system_clock, bool, 0600);
MODULE_PARM_DESC(mfg_system_clock, "Select MFG SYS on the next timer-only probe");
module_param(mfg_direct_clock, bool, 0600);
MODULE_PARM_DESC(mfg_direct_clock, "Compare gated source selections with core DCM disabled");
#endif

static bool gdc_clock_test;
static bool gdc_wrapper_test;
static bool larb3_3d_credit_test;
static bool gdc_clear_test;
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EXEC_TEST) || \
	IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_FIRST_PIXELS_RUN)
module_param(gdc_clock_test, bool, 0600);
MODULE_PARM_DESC(gdc_clock_test, "Enable GDC share clocks during the GPU clock test");
module_param(gdc_wrapper_test, bool, 0400);
MODULE_PARM_DESC(gdc_wrapper_test, "Test the stock GDC wrapper mode on Modecom");
module_param(larb3_3d_credit_test, bool, 0400);
MODULE_PARM_DESC(larb3_3d_credit_test, "Test stock 3D port bandwidth credits on Modecom");
module_param(gdc_clear_test, bool, 0400);
MODULE_PARM_DESC(gdc_clear_test, "Pulse the stock GDC clear control before GPU work");
#endif

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_OFF_ACK) || \
	IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST) || \
	IS_ENABLED(CONFIG_DRM_POWERVR_SGX_TIMER_RATE_TEST)
#define MT8377_MFG_IDLE_TEST
#endif

struct mt8377_mmsys2 {
	struct clk_hw hw;
	struct clk_hw audio;
	struct clk *audio_ref;
	struct clk_bulk_data gdc[2];
	bool gate_failed;
	bool protected;
	struct regmap *map;
	struct device *dev;
	unsigned int saved_core_clk;
	u8 parent;
	unsigned int gdc_restore;
	bool gpu_clock_off_verified;
	void __iomem *gdc_wrapper_test_regs;
	void __iomem *larb3_test_regs;
#ifdef MT8377_MFG_IDLE_TEST
	struct mutex idle_lock;
	bool idle_readable;
#endif
};

#ifdef MT8377_MFG_IDLE_TEST
static int mt8377_mmsys2_read_mfg_idle(struct mt8377_mmsys2 *mm,
				    unsigned int *status)
{
	unsigned int axi, gates;
	int ret;

	ret = regmap_read(mm->map, MMSYS2_CG_STA, &gates);
	if (ret)
		return ret;
	ret = regmap_read(mm->map, MMSYS2_AXI, &axi);
	if (ret)
		return ret;
	if ((gates & MMSYS2_CG_GPU) || !(axi & MMSYS2_AXI_MFG))
		return -EAGAIN;
	return regmap_read(mm->map, MMSYS2_MFG_STATUS, status);
}

static int mt8377_mmsys2_sample_mfg_idle(struct mt8377_mmsys2 *mm,
				      unsigned int *status)
{
	int ret = -EAGAIN;

	mutex_lock(&mm->idle_lock);
	if (mm->idle_readable)
		ret = mt8377_mmsys2_read_mfg_idle(mm, status);
	mutex_unlock(&mm->idle_lock);
	return ret;
}

static int mt8377_mmsys2_mfg_idle_show(struct seq_file *s, void *unused)
{
	unsigned int status;
	int ret;

	ret = mt8377_mmsys2_sample_mfg_idle(s->private, &status);
	if (!ret)
		seq_printf(s, "status 0x%08x idle %u\n", status,
			   !!(status & MMSYS2_MFG_IDLE));
	return ret;
}
DEFINE_SHOW_ATTRIBUTE(mt8377_mmsys2_mfg_idle);

static void mt8377_mmsys2_debug_init(struct clk_hw *hw, struct dentry *dentry)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);

	debugfs_create_file("mt8377_mfg_idle", 0400, dentry, mm,
			    &mt8377_mmsys2_mfg_idle_fops);
}

static void mt8377_mmsys2_mfg_idle_prepared(struct mt8377_mmsys2 *mm)
{
	unsigned int status;
	int ret;

	mutex_lock(&mm->idle_lock);
	ret = mt8377_mmsys2_read_mfg_idle(mm, &status);
	mm->idle_readable = true;
	mutex_unlock(&mm->idle_lock);
	if (ret)
		dev_info(mm->dev, "SGX531 MFG idle before GPU probe unavailable: %d\n", ret);
	else
		dev_info(mm->dev, "SGX531 MFG idle before GPU probe: status 0x%08x idle %u\n",
			 status, !!(status & MMSYS2_MFG_IDLE));
}
#endif

static void mt8377_mmsys2_larb_restore(struct mt8377_mmsys2 *mm)
{
	void __iomem *regs = mm->larb3_test_regs;
	u32 credit;

	if (!regs)
		return;
	credit = readl(regs + MT8377_LARB3_CREDIT);
	credit = (credit & ~MT8377_LARB3_3D_CREDITS) |
		 (MT8377_LARB3_CREDIT_RESET & MT8377_LARB3_3D_CREDITS);
	writel(credit, regs + MT8377_LARB3_CREDIT);
	if (readl(regs + MT8377_LARB3_CREDIT) != credit)
		dev_err(mm->dev, "failed to restore LARB3 3D credits\n");
	iounmap(regs);
	mm->larb3_test_regs = NULL;
}

static void mt8377_mmsys2_gdc_wrapper_restore(struct mt8377_mmsys2 *mm)
{
	void __iomem *regs = mm->gdc_wrapper_test_regs;
	u32 mode;

	if (!regs)
		return;
	/* The test only changes a wrapper initially in mode zero. */
	writel(0, regs + MT8377_GDC_WRAPPER_MODE);
	mode = readl(regs + MT8377_GDC_WRAPPER_MODE);
	if (mode)
		dev_err(mm->dev, "GPU diagnostic GDC wrapper restore read %#010x\n", mode);
	else
		dev_info(mm->dev, "GPU diagnostic GDC wrapper restored to zero\n");
	iounmap(regs);
	mm->gdc_wrapper_test_regs = NULL;
}

static int mt8377_mmsys2_larb_snapshot(struct mt8377_mmsys2 *mm, u32 gates)
{
	struct device *dev = mm->dev;
	void __iomem *regs;
	u32 gated = gates & MMSYS2_CG_LARB3;
	u32 credit, credit2, expected, actual;
	int ret = 0;

	if (gated) {
		dev_info(dev, "GPU diagnostic LARB3 clocks gated %#010x\n", gated);
		return larb3_3d_credit_test ? -EBUSY : 0;
	}
	regs = ioremap(MT8377_LARB3_BASE, MT8377_LARB3_CREDIT2 + sizeof(u32));
	if (!regs) {
		dev_warn(dev, "GPU diagnostic could not map LARB3\n");
		return larb3_3d_credit_test ? -ENOMEM : 0;
	}
	credit = readl(regs + MT8377_LARB3_CREDIT);
	credit2 = readl(regs + MT8377_LARB3_CREDIT2);
	dev_info(dev, "GPU diagnostic LARB3 credit %#010x credit2 %#010x\n",
		 credit, credit2);
	if (!larb3_3d_credit_test)
		goto unmap;
	if (credit != MT8377_LARB3_CREDIT_RESET || credit2 != 0x20) {
		ret = -EINVAL;
		goto unmap;
	}

	mm->larb3_test_regs = regs;
	expected = (credit & ~MT8377_LARB3_3D_CREDITS) | MT8377_LARB3_3D_CREDIT_TEST;
	writel(expected, regs + MT8377_LARB3_CREDIT);
	actual = readl(regs + MT8377_LARB3_CREDIT);
	dev_info(dev, "GPU diagnostic LARB3 3D credit test %#010x -> %#010x\n", credit, actual);
	if (actual == expected)
		return 0;
	mt8377_mmsys2_larb_restore(mm);
	return -EIO;

unmap:
	iounmap(regs);
	return ret;
}

static int mt8377_mmsys2_gdc_snapshot(struct mt8377_mmsys2 *mm, u32 gates)
{
	struct device *dev = mm->dev;
	void __iomem *regs;
	u32 code, subcode = 0, hw_version, sw_version;
	u32 id, ways, mode;
	int ret = 0;

	regs = ioremap(MT8377_CHIP_VERSION_BASE, 4 * sizeof(u32));
	if (regs) {
		code = readl(regs);
		subcode = readl(regs + 4);
		hw_version = readl(regs + 8);
		sw_version = readl(regs + 12);
		iounmap(regs);
		dev_info(dev, "GPU diagnostic chip code %#010x subcode %#010x hardware %#010x software %#010x\n",
			 code, subcode, hw_version, sw_version);
	} else {
		dev_warn(dev, "GPU diagnostic could not map the chip version page\n");
	}

	regs = ioremap(MT8377_GDC_APB_BASE, MT8377_GDC_SELF_FREE + sizeof(u32));
	if (!regs) {
		dev_warn(dev, "GPU diagnostic could not map GDC APB\n");
		return gdc_wrapper_test ? -ENOMEM : 0;
	}
	id = readl(regs);
	if (id != MT8377_GDC_ID) {
		dev_warn(dev, "GPU diagnostic unexpected GDC ID %#010x\n", id);
		if (gdc_wrapper_test)
			ret = -ENODEV;
		goto unmap;
	}
	ways = readl(regs + MT8377_GDC_WAY_EN);
	mode = readl(regs + MT8377_GDC_WRAPPER_MODE);
	dev_info(dev, "GPU diagnostic GDC ID %#010x ways %#010x wrapper mode %#010x\n",
		 id, ways, mode);
	dev_info(dev, "GPU diagnostic GDC operation %#010x reset %#010x self-free %#010x\n",
		 readl(regs + MT8377_GDC_OP), readl(regs + MT8377_GDC_SOFT_RESET),
		 readl(regs + MT8377_GDC_SELF_FREE));
	if (gdc_wrapper_test && (lower_16_bits(subcode) != MT8377_CHIP_SUBCODE || mode)) {
		ret = -EINVAL;
		goto unmap;
	}
	if (lower_16_bits(subcode) == MT8377_CHIP_SUBCODE) {
		ret = mt8377_mmsys2_larb_snapshot(mm, gates);
		if (ret)
			goto unmap;
	}
	if (!gdc_wrapper_test)
		goto unmap;

	mm->gdc_wrapper_test_regs = regs;
	writel(MT8377_GDC_WRAPPER_FW_ACCESS, regs + MT8377_GDC_WRAPPER_MODE);
	mode = readl(regs + MT8377_GDC_WRAPPER_MODE);
	dev_info(dev, "GPU diagnostic GDC wrapper test 0 -> %#010x\n", mode);
	if (mode != MT8377_GDC_WRAPPER_FW_ACCESS) {
		ret = -EIO;
		goto restore_wrapper;
	}
	if (gdc_clear_test) {
		u32 op, state;

		if (readl(regs) != MT8377_GDC_ID || ways != 0xff ||
		    readl(regs + MT8377_GDC_OP) ||
		    readl(regs + MT8377_GDC_SOFT_RESET) != 1) {
			ret = -EBUSY;
			goto restore_wrapper;
		}
		writel(MT8377_GDC_OP_CLEAR, regs + MT8377_GDC_OP);
		writel(0, regs + MT8377_GDC_OP);
		op = readl(regs + MT8377_GDC_OP);
		state = readl(regs);
		dev_info(dev, "GPU diagnostic GDC clear pulse issued, operation %#010x state %#010x\n",
			 op, state);
		if (op) {
			ret = -EIO;
			goto restore_wrapper;
		}
	}
	return 0;

restore_wrapper:
	mt8377_mmsys2_gdc_wrapper_restore(mm);
	return ret;

unmap:
	iounmap(regs);
	return ret;
}

static bool mt8377_mmsys2_gpu_clock_receipt(struct mt8377_mmsys2 *mm, bool on)
{
	unsigned int gates, axi;

	if (!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE))
		return false;

	if (regmap_read(mm->map, MMSYS2_CG_STA, &gates) ||
	    regmap_read(mm->map, MMSYS2_AXI, &axi) ||
	    (gates & MMSYS2_CG_GPU) != (on ? 0 : MMSYS2_CG_GPU) ||
	    !!(axi & MMSYS2_AXI_MFG) != on) {
		dev_err(mm->dev, "SGX531 platform clock %s readback failed\n", on ? "on" : "off");
		return false;
	}
	dev_info(mm->dev, "SGX531 platform clock %s readback: gates %#x AXI %#x\n",
		 on ? "on" : "off", gates, axi);
	return true;
}

static void mt8377_gdc_disable(struct mt8377_mmsys2 *mm)
{
	if (mm->gdc[0].clk) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(mm->gdc), mm->gdc);
	} else if (mm->gdc_restore) {
		if (regmap_write(mm->map, MMSYS2_CG_SET, mm->gdc_restore))
			dev_err(mm->dev, "failed to restore GDC clocks\n");
		mm->gdc_restore = 0;
	}
}

static int mt8377_gdc_enable(struct mt8377_mmsys2 *mm, u32 old, bool diagnostic)
{
	unsigned int status;
	int ret;

	if (mm->gdc[0].clk) {
		ret = clk_bulk_prepare_enable(ARRAY_SIZE(mm->gdc), mm->gdc);
		if (ret)
			return ret;
	} else if (diagnostic) {
		/* Legacy single-output trees have no GDC clock handles. */
		mm->gdc_restore = old & MMSYS2_CG_GDC_SHARE;
		ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_GDC);
		if (!ret)
			ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_GDC_HALF);
	} else {
		return 0;
	}

	if (!ret)
		ret = regmap_read_poll_timeout(mm->map, MMSYS2_CG_STA, status,
					       !(status & MMSYS2_CG_GDC_SHARE), 5, 1000);
	if (!ret && diagnostic) {
		dev_info(mm->dev, "GDC share clocks enabled, gate status %#010x -> %#010x\n",
			 old, status);
		ret = mt8377_mmsys2_gdc_snapshot(mm, status);
	}
	if (ret) {
		mt8377_mmsys2_larb_restore(mm);
		mt8377_gdc_disable(mm);
	}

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

static int mt8377_mmsys2_gpu_prepare(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);
	bool enable_gdc = READ_ONCE(gdc_clock_test);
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
	if ((gdc_wrapper_test && !enable_gdc) ||
	    ((larb3_3d_credit_test || gdc_clear_test) && !gdc_wrapper_test))
		return -EINVAL;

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
	 * Initial G3D acquisition can inherit open gates. Only select the
	 * alternate input or disable DCM after a complete gate and AXI shutdown.
	 */
	if (READ_ONCE(mfg_memory_clock)) {
		if (READ_ONCE(mfg_system_clock) || !READ_ONCE(mfg_direct_clock))
			return -EINVAL;
		source = MMSYS2_MFG_CORE_CLK_MEM;
	} else if (READ_ONCE(mfg_system_clock)) {
		source = MMSYS2_MFG_CORE_CLK_SYS;
	}
	if (READ_ONCE(mfg_direct_clock))
		source &= ~MMSYS2_MFG_CORE_DCM;
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_TIMER_RATE_TEST))
		dev_info(mm->dev, "MFG initial gates %#x, AXI %#x, source %#x -> %#x\n",
			 old, axi, mm->saved_core_clk, source);
	if (source != MMSYS2_MFG_CORE_CLK_G3D &&
	    ((old & MMSYS2_CG_GPU) != MMSYS2_CG_GPU || (axi & MMSYS2_AXI_MFG)))
		return -EBUSY;

	if (READ_ONCE(mm->protected)) {
		if ((old & (MMSYS2_CG_GPU | MMSYS2_CG_GDC_SHARE)) != MMSYS2_CG_GPU ||
		    (axi & MMSYS2_AXI_MFG))
			return -EBUSY;
		ret = regmap_read(mm->map, MMSYS2_MFG_PROTECT, &status);
		if (ret || status != MMSYS2_PROTECTED)
			return ret ?: -EUCLEAN;
		if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EVENT_KUNIT_TEST))
			dev_info(mm->dev, "MFG held %#x gates %#x AXI %#x\n", status, old, axi);
	}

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
	if (!ret)
		ret = mt8377_gdc_enable(mm, old, enable_gdc);
	if (ret && mt8377_mm2_restore(mm, MMSYS2_AXI_MFG, old, axi))
		return -EIO;

#ifdef MT8377_MFG_IDLE_TEST
	if (!ret)
		mt8377_mmsys2_mfg_idle_prepared(mm);
#endif
	if (!ret)
		mt8377_mmsys2_gpu_clock_receipt(mm, true);
	return ret;
}

static void mt8377_mmsys2_gpu_unprepare(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);
	int ret;

#ifdef MT8377_MFG_IDLE_TEST
	mutex_lock(&mm->idle_lock);
	mm->idle_readable = false;
	mutex_unlock(&mm->idle_lock);
#endif
	mt8377_mmsys2_gdc_wrapper_restore(mm);
	mt8377_mmsys2_larb_restore(mm);

	mt8377_gdc_disable(mm);
	ret = mt8377_mm2_restore(mm, MMSYS2_AXI_MFG, MMSYS2_CG_GPU, 0);
	if (!ret && mt8377_mmsys2_gpu_clock_receipt(mm, false))
		WRITE_ONCE(mm->gpu_clock_off_verified, true);
}

static u8 mt8377_mmsys2_gpu_get_parent(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);

	return mm->parent;
}

static int mt8377_mmsys2_gpu_set_parent(struct clk_hw *hw, u8 index)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);

	/*
	 * CLK_SET_PARENT_GATE and CLK_SET_RATE_GATE exclude a prepared GPU.
	 * MM2 loses state and unprepare restores the inherited selection.
	 * Apply the new selection on the next prepare before opening gates.
	 */
	mm->parent = index;
	return 0;
}

static unsigned long mt8377_mmsys2_gpu_rate(struct clk_hw *hw, unsigned long parent)
{
	/* A timer-only source override has no established rate. */
	return READ_ONCE(mfg_system_clock) || READ_ONCE(mfg_memory_clock) ? 0 : parent;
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
#ifdef MT8377_MFG_IDLE_TEST
	.debug_init = mt8377_mmsys2_debug_init,
#endif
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
		.flags = CLK_SET_PARENT_GATE | CLK_SET_RATE_GATE,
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
#ifdef MT8377_MFG_IDLE_TEST
	mutex_init(&mm->idle_lock);
#endif
	mm->map = device_node_to_regmap(dev->of_node);
	if (IS_ERR(mm->map))
		return PTR_ERR(mm->map);

	/* The clock core holds a runtime PM reference while prepared. */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_TIMER_RATE_TEST))
		init.flags |= CLK_GET_RATE_NOCACHE;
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

	return READ_ONCE(mm->gate_failed) || READ_ONCE(mm->protected) ? -EBUSY : 0;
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

/*
 * The SGX driver serializes this request with GPU clock changes and PM.
 * Leave the shared cache clocks on between a request and its release.
 * This handshake covers the MFG interface, not downstream DMA retirement.
 */
static int mt8377_mfg_protect(struct mt8377_mmsys2 *mm, bool enable)
{
	u32 val, old;
	int ret;

	if (READ_ONCE(mm->gate_failed))
		return -EIO;
	if (enable == READ_ONCE(mm->protected))
		return -EBUSY;
	ret = regmap_read(mm->map, MMSYS2_CG_STA, &val);
	if (ret || val & (MMSYS2_CG_GPU | MMSYS2_CG_GDC_SHARE))
		return ret ?: -EBUSY;
	ret = regmap_read(mm->map, MMSYS2_AXI, &val);
	if (ret || !(val & MMSYS2_AXI_MFG))
		return ret ?: -EBUSY;
	ret = regmap_read(mm->map, MMSYS2_MFG_PROTECT, &old);
	if (ret)
		return ret;
	if (enable) {
		if (old != MMSYS2_PROT_IDLE)
			return -EBUSY;
		ret = regmap_read(mm->map, MMSYS2_MFG_STATUS, &val);
		if (ret || val != MMSYS2_MFG_IDLE)
			return ret ?: -EBUSY;
		ret = regmap_write(mm->map, MMSYS2_MFG_PROTECT, MMSYS2_PROT_REQ);
		if (!ret)
			ret = regmap_read_poll_timeout(mm->map, MMSYS2_MFG_PROTECT, val,
						       val == MMSYS2_PROTECTED, 1, 100);
		if (!ret) {
			WRITE_ONCE(mm->protected, true);
			return 0;
		}
		/* Even a failed request can have reached the interface. */
	} else if (old != MMSYS2_PROTECTED) {
		return -EUCLEAN;
	}

	if (regmap_write(mm->map, MMSYS2_MFG_PROTECT, 0) ||
	    regmap_read_poll_timeout(mm->map, MMSYS2_MFG_PROTECT, val,
				     val == MMSYS2_PROT_IDLE, 1, 100)) {
		WRITE_ONCE(mm->protected, true);
		return -EUCLEAN;
	}
	WRITE_ONCE(mm->protected, false);
	return ret;
}

/*
 * clk_disable_unprepare() cannot report errors. Before changing the
 * parent, verify that it actually stopped all three clocks and closed
 * the AXI way. The protected interface and cache votes must survive.
 */
static int mt8377_mfg_stopped(struct mt8377_mmsys2 *mm)
{
	u32 gates, axi, port, src;
	int ret;

	if (!READ_ONCE(mm->protected) || READ_ONCE(mm->gate_failed))
		return -EIO;
	ret = regmap_read(mm->map, MMSYS2_CG_STA, &gates) ?:
	      regmap_read(mm->map, MMSYS2_AXI, &axi) ?:
	      regmap_read(mm->map, MMSYS2_MFG_PROTECT, &port) ?:
	      regmap_read(mm->map, MMSYS2_MFG_CORE_CLK, &src);
	if (ret)
		return ret;
	if ((gates & (MMSYS2_CG_GPU | MMSYS2_CG_GDC_SHARE)) != MMSYS2_CG_GPU ||
	    (axi & MMSYS2_AXI_MFG) || port != MMSYS2_PROTECTED ||
	    ((src ^ mm->saved_core_clk) & MMSYS2_MFG_CORE_CLK_MASK))
		return -EIO;

	return 0;
}

static struct mt8377_mmsys2 *mt8377_mfg_provider(struct clk *clk)
{
	struct clk_hw *hw = __clk_get_hw(clk);
	struct mt8377_mmsys2 *mm;
	struct device *dev;

	if (!hw)
		return ERR_PTR(-EINVAL);
	dev = clk_hw_get_dev(hw);
	if (!dev || dev->driver != &mt8377_mmsys2_driver.driver)
		return ERR_PTR(-ENODEV);
	mm = dev_get_drvdata(dev);
	if (!mm)
		return ERR_PTR(-ENODEV);
	if (hw != &mm->hw)
		return ERR_PTR(-EINVAL);

	return mm;
}

int mt8377_mmsys2_gpu_protect(struct clk *clk, bool enable)
{
	struct mt8377_mmsys2 *mm = mt8377_mfg_provider(clk);

	return IS_ERR(mm) ? PTR_ERR(mm) : mt8377_mfg_protect(mm, enable);
}
EXPORT_SYMBOL_GPL(mt8377_mmsys2_gpu_protect);

int mt8377_mmsys2_gpu_stopped(struct clk *clk)
{
	struct mt8377_mmsys2 *mm = mt8377_mfg_provider(clk);

	return IS_ERR(mm) ? PTR_ERR(mm) : mt8377_mfg_stopped(mm);
}
EXPORT_SYMBOL_GPL(mt8377_mmsys2_gpu_stopped);

#if defined(MT8377_MFG_IDLE_TEST) || \
	IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_MFG_PHASES) || \
	IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_MFG_RESTORE)
static struct platform_device *mt8377_mmsys2_lock_gpu_provider(struct device *gpu)
{
	struct platform_device *provider;
	struct device_node *node;

	node = of_parse_phandle(gpu->of_node, "clocks", 0);
	if (!node)
		return NULL;
	provider = of_find_device_by_node(node);
	of_node_put(node);
	if (!provider)
		return NULL;

	device_lock(&provider->dev);
	if (provider->dev.driver == &mt8377_mmsys2_driver.driver)
		return provider;
	device_unlock(&provider->dev);
	put_device(&provider->dev);
	return NULL;
}

static void mt8377_mmsys2_unlock_gpu_provider(struct platform_device *provider)
{
	device_unlock(&provider->dev);
	put_device(&provider->dev);
}

int mt8377_mmsys2_read_gpu_idle(struct device *gpu, unsigned int *status)
{
	struct platform_device *provider = mt8377_mmsys2_lock_gpu_provider(gpu);
	int ret;

	if (!provider)
		return -ENODEV;
	ret = mt8377_mmsys2_sample_mfg_idle(platform_get_drvdata(provider), status);
	mt8377_mmsys2_unlock_gpu_provider(provider);
	return ret;
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE)
int mt8377_mmsys2_gpu_clock_off_receipt(struct device *gpu, bool clear)
{
	struct platform_device *provider = mt8377_mmsys2_lock_gpu_provider(gpu);
	struct mt8377_mmsys2 *mm;
	int ret = 0;

	if (!provider)
		return -ENODEV;
	mm = platform_get_drvdata(provider);
	if (clear)
		WRITE_ONCE(mm->gpu_clock_off_verified, false);
	else if (!READ_ONCE(mm->gpu_clock_off_verified))
		ret = -EIO;
	mt8377_mmsys2_unlock_gpu_provider(provider);
	return ret;
}
#endif
#endif

module_platform_driver(mt8377_mmsys2_driver);

MODULE_DESCRIPTION("MediaTek MT8377 MMSYS2 GPU clock");
MODULE_LICENSE("GPL");
