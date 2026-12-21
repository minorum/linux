// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * An SGX on a device tree SoC (Documentation/devicetree/bindings/gpu/
 * img,powervr-sgx.yaml). The OMAP GPU gets its clocks and power through
 * its ti-sysc parent. For nodes describing their own resources, the
 * platform bus attaches the power domain and the driver owns the clocks.
 */

#include <drm/drm_drv.h>

#include <linux/clk.h>
#include <linux/clk/mt8377.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/property.h>
#include <linux/sizes.h>
#include <soc/mediatek/smi.h>

#include "../powervr-sgx-devfreq.h"

#include "pvrsgx_ccb.h"
#include "pvrsgx_device.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_hw.h"
#include "pvrsgx_pds.h"
#include "pvrsgx_pm.h"
#include "pvrsgx_transfer.h"

#if defined(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_FIRST_PIXELS_RUN) || \
    defined(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_FILL) || \
    defined(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_TA_ENQUEUE) || \
    defined(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_REPEAT) || \
    defined(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST)
static bool sgx531_raster_arm;
module_param_named(sgx531_raster_arm, sgx531_raster_arm, bool, 0400);
MODULE_PARM_DESC(sgx531_raster_arm, "Arm the one-shot SGX531 boot diagnostic");

/* The RAM observer can defer the one-shot trial until USB is established. */
static bool sgx531_raster_defer;
module_param_named(sgx531_raster_defer, sgx531_raster_defer, bool, 0400);
static atomic_t sgx531_draw_gate = ATOMIC_INIT(0);

static int sgx531_raster_release(const char *value, const struct kernel_param *param)
{
	bool release;

	if (system_state != SYSTEM_RUNNING || !sgx531_raster_arm || !sgx531_raster_defer)
		return -EPERM;
	if (kstrtobool(value, &release) || !release)
		return -EINVAL;
	return atomic_cmpxchg(&sgx531_draw_gate, 0, 1) == 0 ? 0 : -EALREADY;
}

static const struct kernel_param_ops sgx531_release_ops = {
	.set = sgx531_raster_release,
};
module_param_cb(sgx531_raster_release, &sgx531_release_ops, NULL, 0200);

static bool sgx531_wait_for_release(void)
{
	return sgx531_raster_defer && atomic_cmpxchg(&sgx531_draw_gate, 1, 2) != 1;
}
#else
static const bool sgx531_raster_arm;
static const bool sgx531_raster_defer;
static inline bool sgx531_wait_for_release(void) { return false; }
#endif

struct pvrsgx_of_match_data {
	unsigned int core;
	bool requires_node_resources;
};

static bool sgx531_recovery_test;
module_param_named(sgx531_recovery_test, sgx531_recovery_test, bool, 0400);
MODULE_PARM_DESC(sgx531_recovery_test, "Enable the isolated LLVM reset/replay diagnostic");

static const struct pvrsgx_of_match_data pvrsgx_omap_data = {
	.core = 530,
};

static const struct pvrsgx_of_match_data pvrsgx_mt8377_data = {
	.core = 531,
	.requires_node_resources = true,
};

#define SGX531_IDLE_BIF_CTRL	0x0000f700
#define SGX531_IDLE_RESET	0x0003fffe
#define SGX531_IDLE_PDS_ENABLE	0x0a58
#define SGX531_IDLE_BIF_FAULT	GENMASK(13, 0)
#define SGX531_IDLE_BIF_READS	GENMASK(7, 0)
#define SGX531_KICK2_PDS_VA	0x0dc00000
#define SGX531_KICK2_USE_VA	0x0e400000
#define SGX531_KICK2_STOP	(BIT(8) | BIT(15))
#define SGX531_KICK2_MARKER	0x5c3
#define SGX531_KICK2_BYTES	(5 * SZ_4K)

static void sgx531_kick2_image(void *cpu, u32 dma)
{
	__le32 *directory = cpu, *pds_table = cpu + SZ_4K;
	__le32 *use_table = cpu + 2 * SZ_4K, *pds = cpu + 3 * SZ_4K;
	__le32 *use = cpu + 4 * SZ_4K;
	u32 words[PVRSGX_PDS_ONE_ROW_BYTES / sizeof(u32)];
	const u32 task[] = {
		(5 << 21) | SGX531_KICK2_MARKER, 0xfc200000, /* limm r5, #0x5c3 */
		0x200142b3, 0xfe290000, /* str #0x2b3, r5 */
		0, 0xf8040140, /* nop [end] */
	};

	directory[SGX531_KICK2_PDS_VA >> 22] = cpu_to_le32((dma + SZ_4K) | SGX_MMU_PDE_VALID);
	directory[SGX531_KICK2_USE_VA >> 22] = cpu_to_le32((dma + 2 * SZ_4K) | SGX_MMU_PDE_VALID);
	pds_table[0] = cpu_to_le32((dma + 3 * SZ_4K) | SGX_MMU_PTE_VALID | SGX_MMU_PTE_READONLY);
	use_table[0] = cpu_to_le32((dma + 4 * SZ_4K) | SGX_MMU_PTE_VALID | SGX_MMU_PTE_READONLY);
	pvrsgx_pds_one_row_entry(words);
	for (unsigned int i = 0; i < ARRAY_SIZE(words); i++)
		pds[i] = cpu_to_le32(words[i]);
	for (unsigned int i = 0; i < ARRAY_SIZE(task); i++)
		use[i] = cpu_to_le32(task[i]);
}

static int sgx531_poll_idle_reads(void __iomem *regs, u32 *value)
{
	return readl_poll_timeout_atomic(regs + SGX_CR_BIF_MEM_REQ_STAT, *value,
					 !(*value & SGX531_IDLE_BIF_READS), 5, 1000);
}

static int sgx531_idle_reads(void __iomem *regs)
{
	u32 value;

	return sgx531_poll_idle_reads(regs, &value);
}

static bool sgx531_idle_root_matches(void __iomem *regs, u32 reset, u32 ctrl, u32 root)
{
	return readl(regs + SGX_CR_SOFT_RESET) == reset &&
	       readl(regs + SGX_CR_BIF_CTRL) == ctrl &&
	       readl(regs + SGX_CR_BIF_DIR_LIST_BASE0) == root &&
	       !readl(regs + SGX531_IDLE_PDS_ENABLE) &&
	       !readl(regs + SGX_CR_EVENT_HOST_ENABLE) &&
	       !readl(regs + SGX_CR_EVENT_TIMER) &&
	       !(readl(regs + SGX_CR_BIF_INT_STAT) & SGX531_IDLE_BIF_FAULT);
}

static bool sgx531_clock_test_idle(void __iomem *regs)
{
	return sgx531_idle_root_matches(regs, 0, SGX531_IDLE_BIF_CTRL, 0) &&
	       !readl(regs + SGX_CR_EVENT_HOST_ENABLE2) &&
	       !readl(regs + SGX_CR_EVENT_STATUS) &&
	       !sgx531_idle_reads(regs);
}

static int sgx531_clock_test_sample(struct pvrsgx_device *sdev, const char *phase,
				   u32 *status)
{
	void __iomem *regs = sdev->regs;
	u32 gate1 = readl(regs + SGX_CR_CLKGATECTL);
	u32 gate2 = readl(regs + SGX_CR_CLKGATECTL2);
	int err = mt8377_mmsys2_read_gpu_idle(sdev->base.dev, status);

	if (!err)
		dev_info(sdev->base.dev, "SGX531 MFG clock test %s: gates %#x/%#x status 0x%08x\n",
			 phase, gate1, gate2, *status);
	return err;
}

static int sgx531_clock_test(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->family->regs;
	void __iomem *regs = sdev->regs;
	u32 baseline, status;
	int err, restore;

	if (readl(regs + cr->core_id) != sdev->family->core_id ||
	    readl(regs + cr->core_revision) != sdev->family->identify_only_rev ||
	    readl(regs + SGX_CR_CLKGATECTL) || readl(regs + SGX_CR_CLKGATECTL2) ||
	    !sgx531_clock_test_idle(regs))
		return -EBUSY;
	err = sgx531_clock_test_sample(sdev, "baseline", &baseline);
	if (err || !(baseline & BIT(0)))
		return err ?: -EIO;

	writel(SGX531_TRANSFER_CLKCTL, regs + SGX_CR_CLKGATECTL);
	err = sgx531_clock_test_sample(sdev, "after gate 1 setup", &status);
	if (!err && readl(regs + SGX_CR_CLKGATECTL) == SGX531_TRANSFER_CLKCTL) {
		writel(SGX531_TRANSFER_CLKCTL2, regs + SGX_CR_CLKGATECTL2);
		err = sgx531_clock_test_sample(sdev, "after gate 2 setup", &status);
		if (!err && readl(regs + SGX_CR_CLKGATECTL2) != SGX531_TRANSFER_CLKCTL2_READBACK)
			err = -EIO;
		writel(0, regs + SGX_CR_CLKGATECTL2);
		restore = sgx531_clock_test_sample(sdev, "after gate 2 restore", &status);
		err = err ?: restore;
	} else {
		err = err ?: -EIO;
	}
	writel(0, regs + SGX_CR_CLKGATECTL);
	restore = sgx531_clock_test_sample(sdev, "after gate 1 restore", &status);
	err = err ?: restore;

	if (readl(regs + SGX_CR_CLKGATECTL) || readl(regs + SGX_CR_CLKGATECTL2) ||
	    !sgx531_clock_test_idle(regs))
		return -EIO;
	restore = sgx531_clock_test_sample(sdev, "restored baseline", &status);
	if (err || restore || status != baseline)
		return err ?: restore ?: -EIO;
	dev_info(sdev->base.dev, "SGX531 MFG clock test verified rootless baseline restored\n");
	return 0;
}

static void sgx531_idle_reset(void __iomem *regs, u32 mask)
{
	writel(mask, regs + SGX_CR_SOFT_RESET);
	readl(regs + SGX_CR_SOFT_RESET);
	udelay(1);
}

static int sgx531_kick2_run(void __iomem *regs, u32 root)
{
	static const struct {
		u32 reg, value;
	} setup[] = {
		{ 0x0ab8, SGX531_KICK2_PDS_VA },
		{ 0x0a68, 0 },
		{ 0x0a6c, 1 },
		{ 0x0a70, 0x00013c01 },
		{ 0x0a74, 0x00208200 },
	};
	u32 saved[ARRAY_SIZE(setup)], value;
	int err = -EIO;

	if (readl(regs + SGX_CR_CLKGATECTL) || readl(regs + SGX_CR_CLKGATECTL2))
		return -EBUSY;
	for (unsigned int i = 0; i < ARRAY_SIZE(setup); i++)
		saved[i] = readl(regs + setup[i].reg);

	sgx531_idle_reset(regs, 0);
	if (!sgx531_idle_root_matches(regs, 0, 0, root))
		return -EIO;
	writel(0x000aaa6a, regs + SGX_CR_CLKGATECTL);
	writel(0x002aaaaa, regs + SGX_CR_CLKGATECTL2);
	if (readl(regs + SGX_CR_CLKGATECTL) != 0x000aaa6a ||
	    readl(regs + SGX_CR_CLKGATECTL2) != 0x00002aaa)
		goto stop;

	/* Slot 15 can stall on CPU read. Drain the posted write via CORE_ID. */
	writel((SGX531_KICK2_USE_VA >> 8) | GENMASK(25, 24), regs + 0x0a48);
	if (readl(regs + 0x0020) != 0x01160000)
		goto stop;
	for (unsigned int i = 0; i < ARRAY_SIZE(setup); i++) {
		writel(setup[i].value, regs + setup[i].reg);
		if (readl(regs + setup[i].reg) != setup[i].value)
			goto stop;
	}
	if (!sgx531_idle_root_matches(regs, 0, 0, root))
		goto stop;
	writel(0x2204f00f, regs + SGX531_IDLE_PDS_ENABLE);
	if (readl(regs + SGX531_IDLE_PDS_ENABLE) != 0x2204b00f)
		goto stop;
	writel(1, regs + 0x0ac0);
	err = readl_poll_timeout(regs + SGX_CR_EVENT_TIMER, value,
				  value == SGX531_KICK2_MARKER, 10, 10000);
stop:
	writel(0, regs + SGX531_IDLE_PDS_ENABLE);
	sgx531_idle_reset(regs, SGX531_KICK2_STOP);
	if (readl(regs + SGX_CR_SOFT_RESET) != SGX531_KICK2_STOP ||
	    readl(regs + SGX531_IDLE_PDS_ENABLE))
		return -EIO;
	writel(0, regs + SGX_CR_EVENT_TIMER);
	for (unsigned int i = ARRAY_SIZE(setup); i-- > 0;) {
		writel(saved[i], regs + setup[i].reg);
		if (readl(regs + setup[i].reg) != saved[i])
			return -EIO;
	}
	writel(0, regs + SGX_CR_CLKGATECTL2);
	writel(0, regs + SGX_CR_CLKGATECTL);
	if (readl(regs + SGX_CR_CLKGATECTL2) || readl(regs + SGX_CR_CLKGATECTL) ||
	    !sgx531_idle_root_matches(regs, SGX531_KICK2_STOP, 0, root))
		return -EIO;
	return err ?: sgx531_idle_reads(regs);
}

void pvrsgx_sgx531_mfg_phase(struct device *dev, const char *phase)
{
	unsigned int status;
	int ret;

	if (!dev || !IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_MFG_PHASES))
		return;

	ret = mt8377_mmsys2_read_gpu_idle(dev, &status);
	if (ret)
		dev_info(dev, "SGX531 PLUS MFG %s unavailable: %d\n", phase, ret);
	else
		dev_info(dev, "SGX531 PLUS MFG %s: status 0x%08x\n", phase, status);
}

/*
 * Powered, exclusive, no work. The caller keeps power and backing after the
 * first write on all paths. Functional reset stays held until DIR0
 * is empty again. The BIF observation covers reads.
 */
static int sgx531_publish_held_root(void __iomem *regs, u32 root, u32 reset_root,
				   bool *touched, struct device *stock_dev)
{
	struct device *mfg_dev = reset_root ? stock_dev : NULL;
	const u32 full = SGX531_IDLE_RESET | SGX_CR_SOFT_RESET_BIF_RESET;
	const u32 inval = SGX_CR_BIF_CTRL_INVALDC;
	int err;

	if (!root || !IS_ALIGNED(root, SZ_4K) || !IS_ALIGNED(reset_root, SZ_4K) ||
	    (reset_root && (!stock_dev || reset_root == root)))
		return -EINVAL;
	if (!sgx531_idle_root_matches(regs, 0, SGX531_IDLE_BIF_CTRL, 0))
		return -EBUSY;
	err = sgx531_idle_reads(regs);
	if (err)
		return err;

	pvrsgx_sgx531_mfg_phase(mfg_dev, "before root clock controls");
	*touched = true;
	if (stock_dev) {
		/* The empty-root startup uses the verified stock clock and MNE setup. */
		if (reset_root ||
		    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CLOCKS_BEFORE_RESET)) {
			u32 gate1, gate2;

			writel(SGX531_TRANSFER_CLKCTL, regs + SGX_CR_CLKGATECTL);
			writel(SGX531_TRANSFER_CLKCTL2, regs + SGX_CR_CLKGATECTL2);
			gate1 = readl(regs + SGX_CR_CLKGATECTL);
			gate2 = readl(regs + SGX_CR_CLKGATECTL2);
			dev_info(stock_dev, "SGX531 transfer clock gates before reset %#x/%#x\n",
				 gate1, gate2);
			if (gate1 != SGX531_TRANSFER_CLKCTL || gate2 != SGX531_TRANSFER_CLKCTL2_READBACK)
				return -EIO;
		}
		pvrsgx_sgx531_mfg_phase(mfg_dev, "after root clock controls");
		writel(0, regs + SGX531_IDLE_PDS_ENABLE);
		writel(0, regs + SGX_CR_EVENT_TIMER);
		pvrsgx_sgx531_mfg_phase(mfg_dev, "after root event disable");
	}
	sgx531_idle_reset(regs, full);
	if (readl(regs + SGX_CR_SOFT_RESET) != full)
		return -EIO;
	pvrsgx_sgx531_mfg_phase(mfg_dev, "after root full reset");
	if (stock_dev && (reset_root ||
			  IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MNE_DURING_RESET))) {
		writel(SGX531_MT6577_MNE_BYPASS, regs + SGX531_MNE_CTRL);
		pvrsgx_sgx531_mfg_phase(mfg_dev, "after root MNE setup");
	}
	writel(0, regs + SGX_CR_BIF_CTRL);
	writel(0, regs + SGX_CR_BIF_DIR_LIST_BASE0);
	if (!sgx531_idle_root_matches(regs, full, 0, 0))
		return -EIO;
	if (reset_root) {
		dma_wmb();
		writel(reset_root, regs + SGX_CR_BIF_DIR_LIST_BASE0);
		if (readl(regs + SGX_CR_BIF_DIR_LIST_BASE0) != reset_root)
			return -EIO;
	}
	pvrsgx_sgx531_mfg_phase(mfg_dev, "after root BIF setup");
	sgx531_idle_reset(regs, SGX531_IDLE_RESET);
	pvrsgx_sgx531_mfg_phase(mfg_dev, "after root BIF reset release");
	if (reset_root) {
		u32 status;

		writel(inval, regs + SGX_CR_BIF_CTRL);
		writel(0, regs + SGX_CR_BIF_CTRL);
		readl(regs + SGX_CR_SOFT_RESET);
		udelay(1);
		err = sgx531_idle_reads(regs);
		status = readl(regs + SGX_CR_BIF_INT_STAT);
		dev_info(stock_dev, "SGX531 empty reset root %#x BIF %#x read drain %d\n",
			 reset_root, status, err);
		if (err || (status & SGX531_IDLE_BIF_FAULT))
			return err ?: -EIO;
	}
	if (!sgx531_idle_root_matches(regs, SGX531_IDLE_RESET, 0, reset_root))
		return -EIO;

	pvrsgx_sgx531_mfg_phase(mfg_dev, "after empty root invalidation");

	dma_wmb();
	writel(root, regs + SGX_CR_BIF_DIR_LIST_BASE0);
	writel(inval, regs + SGX_CR_BIF_CTRL);
	writel(0, regs + SGX_CR_BIF_CTRL);
	readl(regs + SGX_CR_SOFT_RESET);
	udelay(1);
	err = sgx531_idle_reads(regs);
	if (err)
		return err;
	if (!sgx531_idle_root_matches(regs, SGX531_IDLE_RESET, 0, root))
		return -EIO;
	pvrsgx_sgx531_mfg_phase(mfg_dev, "after final root invalidation");
	return 0;
}

int pvrsgx_sgx531_publish_transfer_root(struct pvrsgx_device *sdev, u32 root, u32 reset_root,
				     bool *touched, bool stock_flow)
{
	void __iomem *regs = sdev->regs;
	int err;

	if (readl(regs + SGX_CR_CLKGATECTL) || readl(regs + SGX_CR_CLKGATECTL2) ||
	    readl(regs + SGX_CR_EVENT_STATUS))
		return -EBUSY;
	err = sgx531_publish_held_root(regs, root, reset_root, touched, stock_flow ? sdev->base.dev : NULL);
	if (err)
		return err;
	sgx531_idle_reset(regs, 0);
	if (!sgx531_idle_root_matches(regs, 0, 0, root))
		return -EIO;
	err = sgx531_idle_reads(regs);
	if (!err)
		pvrsgx_sgx531_mfg_phase(stock_flow && reset_root ? sdev->base.dev : NULL, "after final root reset release");
	return err;
}

static int sgx531_detach_held_root(void __iomem *regs, u32 hold)
{
	int err;

	writel(SGX531_IDLE_BIF_CTRL, regs + SGX_CR_BIF_CTRL);
	writel(0, regs + SGX_CR_BIF_DIR_LIST_BASE0);
	writel(SGX531_IDLE_BIF_CTRL | SGX_CR_BIF_CTRL_INVALDC, regs + SGX_CR_BIF_CTRL);
	writel(SGX531_IDLE_BIF_CTRL, regs + SGX_CR_BIF_CTRL);
	err = sgx531_idle_reads(regs);
	if (err)
		return err;
	if (!sgx531_idle_root_matches(regs, hold, SGX531_IDLE_BIF_CTRL, 0))
		return -EIO;
	return 0;
}

/* The stock off acknowledgement must precede this local deinit. */
int pvrsgx_sgx531_hold_and_detach_root(struct pvrsgx_device *sdev)
{
	void __iomem *regs = sdev->regs;
	int err;

	writel(0, regs + SGX_CR_EVENT_HOST_ENABLE);
	writel(0, regs + SGX_CR_EVENT_HOST_ENABLE2);
	writel(0, regs + SGX531_IDLE_PDS_ENABLE);
	sgx531_idle_reset(regs, SGX531_IDLE_RESET);
	if (readl(regs + SGX_CR_SOFT_RESET) != SGX531_IDLE_RESET ||
	    readl(regs + SGX531_IDLE_PDS_ENABLE))
		return -EIO;
	err = sgx531_idle_reads(regs);
	if (err)
		return err;
	return sgx531_detach_held_root(regs, SGX531_IDLE_RESET);
}

int pvrsgx_sgx531_restore_detached_clocks(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;
	void __iomem *regs = sdev->regs;
	u32 status;
	int err;

	if (!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_MFG_RESTORE))
		return 0;

	if (!sgx531_idle_root_matches(regs, SGX531_IDLE_RESET, SGX531_IDLE_BIF_CTRL, 0) ||
	    readl(regs + SGX_CR_EVENT_HOST_ENABLE2) ||
	    readl(regs + SGX_CR_CLKGATECTL) != SGX531_TRANSFER_CLKCTL ||
	    readl(regs + SGX_CR_CLKGATECTL2) != SGX531_TRANSFER_CLKCTL2_READBACK)
		return -EIO;
	err = mt8377_mmsys2_read_gpu_idle(dev, &status);
	if (err)
		return err;
	dev_info(dev, "SGX531 PLUS MFG before detached clock restore: gates 0x%08x/0x%08x status 0x%08x\n",
		 SGX531_TRANSFER_CLKCTL, SGX531_TRANSFER_CLKCTL2_READBACK, status);

	writel(0, regs + SGX_CR_CLKGATECTL2);
	if (readl(regs + SGX_CR_CLKGATECTL2))
		return -EIO;
	writel(0, regs + SGX_CR_CLKGATECTL);
	if (readl(regs + SGX_CR_CLKGATECTL) || readl(regs + SGX_CR_CLKGATECTL2) ||
	    !sgx531_idle_root_matches(regs, SGX531_IDLE_RESET, SGX531_IDLE_BIF_CTRL, 0) ||
	    readl(regs + SGX_CR_EVENT_HOST_ENABLE2))
		return -EIO;
	err = mt8377_mmsys2_read_gpu_idle(dev, &status);
	if (err)
		return err;
	dev_info(dev, "SGX531 PLUS MFG after detached clock restore: gates 0x00000000/0x00000000 status 0x%08x\n",
		 status);
	return 0;
}

int pvrsgx_sgx531_platform_preflight(struct pvrsgx_device *sdev)
{
	void __iomem *regs = sdev->regs;
	u32 status;
	int err;

	if (!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE))
		return -EOPNOTSUPP;
	if (!sdev->sgx531_retained_root || !sdev->clks_enabled ||
	    readl(regs + SGX_CR_CLKGATECTL) || readl(regs + SGX_CR_CLKGATECTL2) ||
	    !sgx531_idle_root_matches(regs, SGX531_IDLE_RESET, SGX531_IDLE_BIF_CTRL, 0) ||
	    readl(regs + SGX_CR_EVENT_HOST_ENABLE2))
		return -EBUSY;
	err = sgx531_idle_reads(regs);
	if (err)
		return err;
	err = mt8377_mmsys2_read_gpu_idle(sdev->base.dev, &status);
	if (err)
		return err;
	return status & BIT(0) ? 0 : -EBUSY;
}

static int sgx531_platform_replay(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;
	void __iomem *regs = sdev->regs;
	u32 reset, bif, bif_status, fault, reads, root;
	u32 pds, host, host2, timer, events, gate1, gate2, mfg = 0;
	int drain, err;

	if (!pm_runtime_active(dev) || !sdev->clks_enabled ||
	    !sdev->sgx531_retained_root || !sdev->sgx531_retained_target) {
		dev_info(dev, "SGX531 PLUS platform replay refused before register snapshot\n");
		return -EBUSY;
	}

	reset = readl(regs + SGX_CR_SOFT_RESET);
	bif = readl(regs + SGX_CR_BIF_CTRL);
	root = readl(regs + SGX_CR_BIF_DIR_LIST_BASE0);
	pds = readl(regs + SGX531_IDLE_PDS_ENABLE);
	host = readl(regs + SGX_CR_EVENT_HOST_ENABLE);
	host2 = readl(regs + SGX_CR_EVENT_HOST_ENABLE2);
	timer = readl(regs + SGX_CR_EVENT_TIMER);
	events = readl(regs + SGX_CR_EVENT_STATUS);
	bif_status = readl(regs + SGX_CR_BIF_INT_STAT);
	fault = readl(regs + SGX_CR_BIF_FAULT);
	drain = sgx531_poll_idle_reads(regs, &reads);
	gate1 = readl(regs + SGX_CR_CLKGATECTL);
	gate2 = readl(regs + SGX_CR_CLKGATECTL2);
	err = mt8377_mmsys2_read_gpu_idle(dev, &mfg);

	dev_info(dev, "SGX531 PLUS platform replay preflight reset %#x BIF control %#x status %#x fault %#x reads %#x drain %d DIR0 %#x\n",
		 reset, bif, bif_status, fault, reads, drain, root);
	dev_info(dev, "SGX531 PLUS platform replay preflight PDS %#x host %#x/%#x timer %#x events %#x gates %#x/%#x MFG %#x result %d\n",
		 pds, host, host2, timer, events, gate1, gate2, mfg, err);
	if (reset || bif != SGX531_IDLE_BIF_CTRL || root || pds || host || host2 ||
	    timer || events || (bif_status & SGX531_IDLE_BIF_FAULT) || drain ||
	    gate1 || gate2)
		return -EBUSY;
	if (err || !(mfg & BIT(0)))
		return err ?: -EBUSY;

	dev_info(dev, "SGX531 PLUS platform replay started, first root %pad retained\n",
		 &sdev->sgx531_retained_dma);
	err = pvrsgx_sgx531_plus_replay(sdev);
	dev_info(dev, "SGX531 PLUS platform replay result %d\n", err);
	return err;
}

static int sgx531_platform_cycle_set(void *data, u64 on)
{
	struct pvrsgx_device *sdev = data;
	struct device *dev = sdev->base.dev;
	const struct pvrsgx_core_regs *cr = sdev->family->regs;
	int err = -EPERM;
	u32 status;

	device_lock(dev);
	switch (READ_ONCE(sdev->sgx531_pm_trial)) {
	case SGX531_PM_TRIAL_READY:
		if (on != 0)
			break;
		WRITE_ONCE(sdev->sgx531_pm_trial, SGX531_PM_TRIAL_SUSPENDING);
		err = pm_runtime_put_sync_suspend(dev);
		if (err < 0) {
			pm_runtime_get_noresume(dev);
			WRITE_ONCE(sdev->sgx531_pm_trial, SGX531_PM_TRIAL_FAILED);
		} else if (!pm_runtime_suspended(dev) || sdev->clks_enabled) {
			pm_runtime_get_noresume(dev);
			WRITE_ONCE(sdev->sgx531_pm_trial, SGX531_PM_TRIAL_FAILED);
			err = -EIO;
		} else {
			WRITE_ONCE(sdev->sgx531_pm_trial, SGX531_PM_TRIAL_SUSPENDED);
			dev_info(dev, "SGX531 PLUS platform runtime suspended, DMA retained\n");
			err = 0;
		}
		break;
	case SGX531_PM_TRIAL_SUSPENDED:
		if (on != 1)
			break;
		WRITE_ONCE(sdev->sgx531_pm_trial, SGX531_PM_TRIAL_RESUMING);
		err = pm_runtime_resume_and_get(dev);
		if (!err && (!sdev->clks_enabled ||
		    readl(sdev->regs + cr->core_id) != sdev->core_id ||
		    readl(sdev->regs + cr->core_revision) != sdev->core_rev))
			err = -EIO;
		if (!err) {
			err = mt8377_mmsys2_read_gpu_idle(dev, &status);
			if (!err)
				dev_info(dev, "SGX531 PLUS platform runtime resumed, DMA retained, MFG 0x%08x\n",
					 status);
		}
		WRITE_ONCE(sdev->sgx531_pm_trial, err ? SGX531_PM_TRIAL_FAILED : SGX531_PM_TRIAL_DONE);
		break;
	case SGX531_PM_TRIAL_DONE:
		if (on != 2 || !IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_REPLAY))
			break;
		/* Consume the request even if preflight refuses the replay. */
		WRITE_ONCE(sdev->sgx531_pm_trial, SGX531_PM_TRIAL_FAILED);
		err = sgx531_platform_replay(sdev);
		if (!err)
			WRITE_ONCE(sdev->sgx531_pm_trial, SGX531_PM_TRIAL_REPLAY_COMPLETE);
		break;
	default:
		break;
	}
	device_unlock(dev);
	return err;
}
DEFINE_DEBUGFS_ATTRIBUTE(sgx531_platform_cycle_fops, NULL, sgx531_platform_cycle_set, "%llu\n");

static void sgx531_remove_platform_cycle(void *data)
{
	debugfs_remove(data);
}

static int sgx531_arm_platform_cycle(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;
	struct dentry *entry;
	int err;

	err = pvrsgx_sgx531_platform_preflight(sdev);
	if (err)
		return err;
	entry = debugfs_create_file("sgx531_platform_cycle", 0200, NULL, sdev,
				    &sgx531_platform_cycle_fops);
	if (IS_ERR(entry))
		return PTR_ERR(entry);
	err = devm_add_action_or_reset(dev, sgx531_remove_platform_cycle, entry);
	if (err)
		return err;
	err = pm_runtime_set_active(dev);
	if (err)
		return err;
	pm_runtime_enable(dev);
	WRITE_ONCE(sdev->sgx531_pm_trial, SGX531_PM_TRIAL_READY);
	dev_info(dev, "SGX531 PLUS platform cycle armed with DMA retained\n");
	return 0;
}

static int sgx531_release_idle_reset(void __iomem *regs)
{
	sgx531_idle_reset(regs, 0);
	if (!sgx531_idle_root_matches(regs, 0, SGX531_IDLE_BIF_CTRL, 0))
		return -EIO;
	return sgx531_idle_reads(regs);
}

static int sgx531_idle_root_cycle(void __iomem *regs, u32 root, bool kick2, bool *touched)
{
	int err = sgx531_publish_held_root(regs, root, 0, touched, NULL);

	if (err)
		return err;
	if (kick2) {
		err = sgx531_kick2_run(regs, root);
		if (err)
			return err;
	}
	err = sgx531_detach_held_root(regs, kick2 ? SGX531_KICK2_STOP : SGX531_IDLE_RESET);
	return err ?: sgx531_release_idle_reset(regs);
}

static int sgx531_idle_root_probe(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;
	const struct pvrsgx_core_regs *cr = sdev->family->regs;
	dma_addr_t dma;
	void *root;
	bool kick2 = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_KICK2_TEST);
	bool touched = false;
	size_t size = kick2 ? SGX531_KICK2_BYTES : SZ_4K;
	u32 id, rev;
	int err;

	id = readl(sdev->regs + cr->core_id);
	rev = readl(sdev->regs + cr->core_revision);
	if (id != sdev->family->core_id || rev != sdev->family->identify_only_rev)
		return -ENODEV;

	root = dma_alloc_coherent(dev, size, &dma, GFP_KERNEL);
	if (!root)
		return -ENOMEM;
	memset(root, 0, size);
	if (!dma || !IS_ALIGNED(dma, SZ_4K) || dma > U32_MAX - (size - 1)) {
		err = -EINVAL;
	} else {
		if (kick2)
			sgx531_kick2_image(root, dma);
		err = sgx531_idle_root_cycle(sdev->regs, dma, kick2, &touched);
	}
	if (!touched) {
		dma_free_coherent(dev, size, root, dma);
		return dev_err_probe(dev, err ?: -EIO, "SGX531 idle root preflight refused\n");
	}

	/* A detached directory does not establish downstream DMA retirement. */
	sdev->sgx531_retained_root = root;
	sdev->sgx531_retained_dma = dma;
	if (err)
		dev_err(dev, "SGX531 root %pad (%zu bytes) verification failed (%d); retaining DMA and power\n",
			&dma, size, err);
	else if (kick2)
		dev_info(dev, "SGX531 KICK2 marker %#x and root detach verified; retaining DMA and power\n",
			 SGX531_KICK2_MARKER);
	else
		dev_info(dev, "SGX531 idle root published and detached with no kick; retaining DMA and power\n");

	/* Bind without registering DRM or enabling runtime PM. */
	return 0;
}

struct sgx531_ccb_irq {
	struct completion done;
	void __iomem *regs;
	struct pvrsgx_fw *fw;
	unsigned int armed_epoch;
	unsigned int seen_epoch;
	u32 status;
	u32 pending;
};

static irqreturn_t sgx531_ccb_irq_handler(int irq, void *data)
{
	struct sgx531_ccb_irq *event = data;
	const __le32 *misc = event->fw->cpu[PVRSGX_FW_MISC];
	const __le32 *ctl = event->fw->cpu[PVRSGX_FW_CCBCTL];
	unsigned int epoch = smp_load_acquire(&event->armed_epoch);
	u32 status, pending;

	if (!epoch || readl(event->regs + SGX_CR_EVENT_HOST_ENABLE) != SGX531_HOSTCTL_SW_IRQ)
		return IRQ_NONE;
	status = readl(event->regs + SGX_CR_EVENT_STATUS);
	if ((status & SGX531_HOSTCTL_SW_IRQ) != SGX531_HOSTCTL_SW_IRQ)
		return IRQ_NONE;
	writel(SGX531_HOSTCTL_SW_IRQ, event->regs + SGX_CR_EVENT_HOST_CLEAR);
	pending = readl(event->regs + SGX_CR_EVENT_STATUS);
	if (epoch > 1) {
		unsigned int sequence = epoch - 1;
		u32 cursor = le32_to_cpu(READ_ONCE(ctl[1]));

		dma_rmb();
		if (cursor != sequence ||
		    le32_to_cpu(READ_ONCE(misc[0])) != sgx531_hostctl_command_cookie(sequence))
			return IRQ_HANDLED;
	}
	if (!event->seen_epoch) {
		event->status = status;
		event->pending = pending;
		event->seen_epoch = epoch;
		complete(&event->done);
	}
	return IRQ_HANDLED;
}

static int sgx531_ccb_epoch(struct pvrsgx_device *sdev, struct sgx531_ccb_irq *event,
			    struct sgx531_hostctl_owner *owner, unsigned int epoch)
{
	struct sgx531_hostctl_observation obs = {};
	void __iomem *regs = event->regs;
	bool mask_clear;
	int err;

	if (readl(regs + SGX_CR_EVENT_HOST_ENABLE) ||
	    readl(regs + SGX_CR_EVENT_STATUS) ||
	    (readl(regs + SGX_CR_BIF_INT_STAT) & SGX531_IDLE_BIF_FAULT))
		return -EIO;
	reinit_completion(&event->done);
	event->seen_epoch = 0;
	event->status = 0;
	event->pending = 0;
	smp_store_release(&event->armed_epoch, epoch);
	writel(SGX531_HOSTCTL_SW_IRQ, regs + SGX_CR_EVENT_HOST_ENABLE);
	if (readl(regs + SGX_CR_EVENT_HOST_ENABLE) != SGX531_HOSTCTL_SW_IRQ ||
	    readl(regs + SGX531_IDLE_PDS_ENABLE) != 0x2204b00f) {
		err = -EIO;
	} else if (epoch == 1) {
		u32 *hostctl = event->fw->cpu[PVRSGX_FW_HOSTCTL];

		dma_wmb();
		writel(1, regs + 0x0ac0); /* SGX531 EVENT_KICK2 */
		err = pvrsgx_poll(sdev, hostctl + HOSTCTL_INIT_STATUS,
				  HOSTCTL_INIT_COMPLETE, HOSTCTL_INIT_COMPLETE, 20000);
	} else {
		static const u32 data[6];

		err = pvrsgx_ccb_send(sdev, PVRSGX_KCMD_PROCESS_QUEUES, data, &obs.command_seq);
		if (!err && sdev->sgx531_recovery)
			obs.command_seq -= sdev->ccb_reset_seq;
	}
	if (!err && !wait_for_completion_timeout(&event->done, msecs_to_jiffies(20)))
		err = -ETIMEDOUT;

	writel(0, regs + SGX_CR_EVENT_HOST_ENABLE);
	mask_clear = !readl(regs + SGX_CR_EVENT_HOST_ENABLE);
	synchronize_irq(sdev->irq);
	WRITE_ONCE(event->armed_epoch, 0);
	obs.wait_result = err ?: (mask_clear ? 0 : -EIO);
	obs.irq_generation = event->seen_epoch;
	obs.irq_status = event->status;
	obs.irq_pending = event->pending;
	obs.bif_status = readl(regs + SGX_CR_BIF_INT_STAT);
	err = pvrsgx_fw_hostctl_receipt(sdev->base.dev, owner, event->fw, &obs);
	dev_info(sdev->base.dev, "SGX531 CCB epoch %u: seq %llu IRQ %#x/%#x BIF %#x result %d\n",
		 epoch, obs.command_seq, obs.irq_status, obs.irq_pending, obs.bif_status, err);
	return err;
}

/* The authored USE probe owns these aligned dwords in its scratch page. */
enum sgx531_lock_word {
	LOCK_GATE = 0x20 / 4, LOCK_HELD, LOCK_ATTEMPT, LOCK_PRE_RELEASE,
	LOCK_INSIDE, LOCK_A_DONE, LOCK_B_DONE,
};

static u32 sgx531_lock_read(const __le32 *scratch, unsigned int word)
{
	return le32_to_cpu(READ_ONCE(scratch[word]));
}

static int sgx531_lock_probe(struct pvrsgx_device *sdev, struct pvrsgx_fw *fw,
			     struct sgx531_hostctl_owner *owner)
{
	__le32 *scratch = owner->cpu + 5 * SZ_4K;
	__le32 *kicker = fw->cpu[PVRSGX_FW_KICKER];
	void __iomem *regs = sdev->regs;
	u32 value;
	bool overlap;
	int err;

	if (readl(regs + SGX531_IDLE_PDS_ENABLE) != 0x2204b00f ||
	    readl(regs + SGX_CR_EVENT_HOST_ENABLE) ||
	    readl(regs + SGX_CR_EVENT_STATUS) || sgx531_idle_reads(regs))
		return -EIO;
	for (unsigned int word = LOCK_GATE; word <= LOCK_B_DONE; word++)
		if (sgx531_lock_read(scratch, word))
			return -EIO;

	dma_wmb();
	writel(1, regs + 0x0ac0);
	err = read_poll_timeout(sgx531_lock_read, value, value == 1, 10, 20000, false,
				scratch, LOCK_HELD);
	if (!err && !sgx531_lock_read(scratch, LOCK_PRE_RELEASE)) {
		WRITE_ONCE(*kicker, cpu_to_le32(1));
		dma_wmb();
		writel(SGX_CR_EVENT_KICK_NOW, regs + SGX_CR_EVENT_KICK);
		err = read_poll_timeout(sgx531_lock_read, value, value == 1, 10, 20000,
					false, scratch, LOCK_ATTEMPT);
	} else {
		err = err ?: -EIO;
	}
	dma_rmb();
	overlap = !err && !sgx531_lock_read(scratch, LOCK_PRE_RELEASE) &&
		  !sgx531_lock_read(scratch, LOCK_INSIDE) &&
		  !sgx531_lock_read(scratch, LOCK_B_DONE);

	/* Release the holder even if no contender reached its attempt marker. */
	WRITE_ONCE(scratch[LOCK_GATE], cpu_to_le32(1));
	dma_wmb();
	if (!err)
		err = read_poll_timeout(sgx531_lock_read, value, value == 1, 10, 20000,
					false, scratch, LOCK_A_DONE);
	if (!err)
		err = read_poll_timeout(sgx531_lock_read, value, value == 1, 10, 20000,
					false, scratch, LOCK_B_DONE);
	dma_rmb();
	dev_info(sdev->base.dev,
		 "SGX531 lock probe: held %u attempt %u release %u inside %u done %u/%u overlap %u wait %d\n",
		 sgx531_lock_read(scratch, LOCK_HELD), sgx531_lock_read(scratch, LOCK_ATTEMPT),
		 sgx531_lock_read(scratch, LOCK_PRE_RELEASE), sgx531_lock_read(scratch, LOCK_INSIDE),
		 sgx531_lock_read(scratch, LOCK_A_DONE), sgx531_lock_read(scratch, LOCK_B_DONE),
		 overlap, err);
	if (err)
		return err;
	if (!overlap || sgx531_lock_read(scratch, LOCK_PRE_RELEASE) != 1 ||
	    sgx531_lock_read(scratch, LOCK_INSIDE) != 1 ||
	    sgx531_lock_read(scratch, 3) != 0xa5c3f17e ||
	    (readl(regs + SGX_CR_BIF_INT_STAT) & SGX531_IDLE_BIF_FAULT))
		return -EIO;
	owner->phase = SGX531_HOSTCTL_COMMAND_COMPLETE;
	return 0;
}

static int sgx531_ccb_run(struct pvrsgx_device *sdev, struct pvrsgx_fw *fw,
			  struct sgx531_hostctl_owner *owner)
{
	static const struct { u32 reg, value; } setup[] = {
		{ 0x0ab8, SGX531_KICK2_PDS_VA }, { 0x0a68, 0 }, { 0x0a6c, 1 },
		{ 0x0a70, 0x00013c01 }, { 0x0a74, 0x00208200 },
	};
	void __iomem *regs = sdev->regs;
	struct sgx531_ccb_irq event = { .regs = regs, .fw = fw };
	bool lock_probe = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_LOCK_PROBE);
	u32 root = lower_32_bits(owner->dma), saved[ARRAY_SIZE(setup)], saved_kicker;
	int err;

	if (readl(regs + SGX_CR_CLKGATECTL) || readl(regs + SGX_CR_CLKGATECTL2) ||
	    readl(regs + SGX_CR_EVENT_STATUS) ||
	    !sgx531_idle_root_matches(regs, 0, SGX531_IDLE_BIF_CTRL, 0))
		return -EBUSY;
	for (unsigned int i = 0; i < ARRAY_SIZE(setup); i++)
		saved[i] = readl(regs + setup[i].reg);
	saved_kicker = readl(regs + SGX_CR_EVENT_KICKER);
	if (!lock_probe) {
		init_completion(&event.done);
		err = request_irq(sdev->irq, sgx531_ccb_irq_handler, IRQF_SHARED,
				  dev_name(sdev->base.dev), &event);
		if (err)
			return err;
	}
	err = sgx531_publish_held_root(regs, root, 0, &owner->published, NULL);
	if (err)
		goto free_irq;

	sgx531_idle_reset(regs, 0);
	if (!sgx531_idle_root_matches(regs, 0, 0, root) || sgx531_idle_reads(regs)) {
		err = -EIO;
		goto stop;
	}
	writel(0x000aaa6a, regs + SGX_CR_CLKGATECTL);
	writel(0x002aaaaa, regs + SGX_CR_CLKGATECTL2);
	if (readl(regs + SGX_CR_CLKGATECTL) != 0x000aaa6a ||
	    readl(regs + SGX_CR_CLKGATECTL2) != 0x00002aaa) {
		err = -EIO;
		goto stop;
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(setup); i++) {
		writel(setup[i].value, regs + setup[i].reg);
		if (readl(regs + setup[i].reg) != setup[i].value) {
			err = -EIO;
			goto stop;
		}
	}
	writel((SGX531_KICK2_USE_VA >> 8) | GENMASK(25, 24), regs + 0x0a48);
	writel(fw->addr[PVRSGX_FW_KICKER], regs + SGX_CR_EVENT_KICKER);
	if (readl(regs + 0x0020) != 0x01160000 ||
	    readl(regs + SGX_CR_EVENT_KICKER) != fw->addr[PVRSGX_FW_KICKER] ||
	    !sgx531_idle_root_matches(regs, 0, 0, root)) {
		err = -EIO;
		goto stop;
	}
	writel(0x2204f00f, regs + SGX531_IDLE_PDS_ENABLE);
	if (lock_probe) {
		err = sgx531_lock_probe(sdev, fw, owner);
		goto stop;
	}
	err = sgx531_ccb_epoch(sdev, &event, owner, 1);
	if (!err) {
		/* No normal IRQ handler or DRM user exists for this private CCB. */
		if (sdev->sgx531_recovery) {
			__le32 *misc = fw->cpu[PVRSGX_FW_MISC];

			sdev->ccb_reset_seq = sdev->ccb_issued;
			if (sdev->sgx531_recovery->inject) {
				WRITE_ONCE(misc[11], cpu_to_le32(0x531da001));
				dma_wmb();
			}
		}
		mutex_init(&sdev->ccb_lock);
		spin_lock_init(&sdev->ccb_spin);
		sdev->fw.cpu[PVRSGX_FW_CCB] = fw->cpu[PVRSGX_FW_CCB];
		sdev->fw.cpu[PVRSGX_FW_CCBCTL] = fw->cpu[PVRSGX_FW_CCBCTL];
		sdev->fw.cpu[PVRSGX_FW_KICKER] = fw->cpu[PVRSGX_FW_KICKER];
		err = sgx531_ccb_epoch(sdev, &event, owner, 2);
		if (!err && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_REPEAT))
			err = sgx531_ccb_epoch(sdev, &event, owner, 3);
		sdev->fw.cpu[PVRSGX_FW_CCB] = NULL;
		sdev->fw.cpu[PVRSGX_FW_CCBCTL] = NULL;
		sdev->fw.cpu[PVRSGX_FW_KICKER] = NULL;
		mutex_destroy(&sdev->ccb_lock);
	}
stop:
	writel(0, regs + SGX_CR_EVENT_HOST_ENABLE);
	readl(regs + SGX_CR_EVENT_HOST_ENABLE);
	if (!lock_probe)
		synchronize_irq(sdev->irq);
	WRITE_ONCE(event.armed_epoch, 0);
	writel(0, regs + SGX531_IDLE_PDS_ENABLE);
	sgx531_idle_reset(regs, SGX531_KICK2_STOP);
	if (sdev->sgx531_recovery && sdev->sgx531_recovery->inject) {
		const __le32 *misc = fw->cpu[PVRSGX_FW_MISC];
		const __le32 *ctl = fw->cpu[PVRSGX_FW_CCBCTL];

		dma_rmb();
		if (err != -ETIMEDOUT || owner->phase != SGX531_HOSTCTL_WAIT_COMMAND ||
		    le32_to_cpu(READ_ONCE(misc[12])) != 0x531da002 ||
		    READ_ONCE(misc[0]) || READ_ONCE(ctl[1])) {
			err = -EIO;
			goto free_irq;
		}
		dev_info(sdev->base.dev, "SGX531 fenced hang entered, command timed out\n");
		err = 0;
	}
	if (err)
		goto free_irq;
	if (!sgx531_idle_root_matches(regs, SGX531_KICK2_STOP, 0, root) ||
	    readl(regs + SGX_CR_EVENT_STATUS) || sgx531_idle_reads(regs)) {
		err = -EIO;
		goto free_irq;
	}
	writel(saved_kicker, regs + SGX_CR_EVENT_KICKER);
	if (readl(regs + SGX_CR_EVENT_KICKER) != saved_kicker) {
		err = -EIO;
		goto free_irq;
	}
	err = sgx531_detach_held_root(regs, SGX531_KICK2_STOP);
	if (err)
		goto free_irq;
	for (unsigned int i = 0; i < ARRAY_SIZE(setup); i++) {
		writel(saved[i], regs + setup[i].reg);
		if (readl(regs + setup[i].reg) != saved[i]) {
			err = -EIO;
			goto free_irq;
		}
	}
	err = sgx531_release_idle_reset(regs);
	writel(0, regs + SGX_CR_CLKGATECTL2);
	writel(0, regs + SGX_CR_CLKGATECTL);
	if (readl(regs + SGX_CR_CLKGATECTL2) || readl(regs + SGX_CR_CLKGATECTL) ||
	    readl(regs + SGX_CR_EVENT_STATUS))
		err = err ?: -EIO;
	if (!err) {
		owner->detach_verified = true;
		if (lock_probe)
			dev_info(sdev->base.dev, "SGX531 lock probe and root detach verified\n");
		else
			dev_info(sdev->base.dev, "SGX531 CCB command and root detach verified\n");
	}
free_irq:
	if (!lock_probe)
		free_irq(sdev->irq, &event);
	return err;
}

static ssize_t sgx531_recovery_submit(struct file *file, const char __user *buf,
				      size_t len, loff_t *offset)
{
	struct pvrsgx_device *sdev = file->private_data;
	struct sgx531_recovery_test *test = sdev->sgx531_recovery;
	char command[16];
	bool hang;
	int err;

	if (!len)
		return 0;
	if (len >= sizeof(command))
		return -EINVAL;
	if (copy_from_user(command, buf, len))
		return -EFAULT;
	if (memchr(command, 0, len))
		return -EINVAL;
	command[len] = 0;
	hang = sysfs_streq(command, "hang");
	if (!hang && !sysfs_streq(command, "run"))
		return -EINVAL;
	mutex_lock(&test->lock);
	if (test->failed || test->count + 1 + hang > ARRAY_SIZE(test->arenas)) {
		err = test->failed ? -EIO : -ENOSPC;
		goto out;
	}
	err = pvrsgx_sgx531_check_quarantine(test);
	if (!err && hang) {
		test->inject = true;
		err = pvrsgx_fw_hostctl_stage_test(sdev, sgx531_ccb_run);
		test->inject = false;
	}
	if (!err)
		err = pvrsgx_fw_hostctl_stage_test(sdev, sgx531_ccb_run);
	if (!err)
		err = pvrsgx_sgx531_check_quarantine(test);
	if (err)
		test->failed = true;
	else if (hang)
		test->cycles++;
	dev_info(sdev->base.dev, "SGX531 recovery %s cycles %u pinned %u result %d\n",
		 hang ? "hang" : "run", test->cycles, test->count, err);
out:
	mutex_unlock(&test->lock);
	return err ?: len;
}

static const struct file_operations sgx531_recovery_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = sgx531_recovery_submit,
};

static int sgx531_recovery_bind(struct pvrsgx_device *sdev)
{
	struct sgx531_recovery_test *test;
	struct dentry *entry;

	test = devm_kzalloc(sdev->base.dev, sizeof(*test), GFP_KERNEL);
	if (!test)
		return -ENOMEM;
	mutex_init(&test->lock);
	test->dir = debugfs_create_dir("sgx531-recovery", NULL);
	if (IS_ERR(test->dir))
		return PTR_ERR(test->dir);
	sdev->sgx531_recovery = test;
	debugfs_create_u32("cycles", 0400, test->dir, &test->cycles);
	debugfs_create_u32("pinned_roots", 0400, test->dir, &test->count);
	entry = debugfs_create_file("submit", 0200, test->dir, sdev, &sgx531_recovery_fops);
	if (IS_ERR(entry)) {
		debugfs_remove_recursive(test->dir);
		sdev->sgx531_recovery = NULL;
		return PTR_ERR(entry);
	}
	return 0;
}

static int pvrsgx_config_clks(struct device *dev, struct opp_table *table,
			      struct dev_pm_opp *opp, void *data, bool down)
{
	struct pvrsgx_device *sdev = dev_get_drvdata(dev);

	guard(mutex)(&sdev->clk_lock);
	/* A retained diagnostic can drop its clock during a PM trial. */
	if (!opp || sdev->clks_enabled || sdev->sgx531_unconfirmed ||
	    pvrsgx_sgx531_retained(sdev))
		return -EBUSY;

	return dev_pm_opp_config_clks_simple(dev, table, opp, data, down);
}

static int pvrsgx_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct pvrsgx_device *sgx = dev_get_drvdata(dev);

	guard(mutex)(&sgx->clk_lock);
	*freq = clk_get_rate(sgx->clks[0].clk);
	return *freq ? 0 : -EIO;
}

static int pvrsgx_get_dev_status(struct device *dev, struct devfreq_dev_status *stat)
{
	struct pvrsgx_device *sdev = dev_get_drvdata(dev);

	guard(mutex)(&sdev->clk_lock);
	if (sdev->sgx531_unconfirmed)
		return -EIO;

	return sgx_load_status(&sdev->sgx531_load, stat, clk_get_rate(sdev->clks[0].clk));
}

static int pvrsgx_of_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct pvrsgx_of_match_data *match = device_get_match_data(dev);
	struct pvrsgx_device *sdev;
	struct resource *res, win;
	bool has_clocks = of_property_present(dev->of_node, "clocks");
	bool has_domain = of_property_present(dev->of_node, "power-domains");
	bool stock_firmware = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_FIRMWARE);
	bool clock_test = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST);
	bool repeat = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_REPEAT);
	bool ta_enqueue = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_TA_ENQUEUE);
	bool raster_diagnostic = stock_firmware ?
		IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_FILL) :
		IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_FIRST_PIXELS_RUN);
	int err, irq;

	if (!match)
		return -ENODEV;
	if (match->core == 531 &&
	    (repeat || clock_test || ta_enqueue ||
	     IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE)) &&
	    (!sgx531_raster_arm || !sgx531_raster_defer))
		return -ENODEV;
	if (match->core == 531 && (repeat || raster_diagnostic || clock_test || ta_enqueue) &&
	    sgx531_wait_for_release())
		return -ENODEV;
	if (match->requires_node_resources && (!has_clocks || !has_domain))
		return dev_err_probe(dev, -EINVAL, "MT8377 GPU requires a clock and power domain\n");
	if (!match->requires_node_resources && of_property_present(dev->of_node, "resets"))
		return dev_err_probe(dev, -ENODEV, "GPU node resets are unsupported\n");
	if (has_domain && !dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "GPU power domain is not attached\n");
	if (!has_clocks && !has_domain &&
	    (!dev->parent || !pm_runtime_enabled(dev->parent)))
		return dev_err_probe(dev, -ENODEV, "no runtime-PM parent to clock the GPU\n");

	if (match->requires_node_resources) {
		err = mtk_smi_larb_link(dev);
		if (err)
			return dev_err_probe(dev, err, "cannot link GPU arbiter\n");
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < PVRSGX_REGS_MIN)
		return -ENODEV;
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return err;
	dma_set_max_seg_size(dev, UINT_MAX);

	if (match->core == 531 && stock_firmware)
		sdev = pvrsgx_sgx531_alloc(dev);
	else
		sdev = pvrsgx_alloc(dev);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	sdev->family = pvrsgx_core_family_get(match->core);
	sdev->irq = irq;
	sdev->of_self_managed = has_clocks || has_domain;
	if (match->requires_node_resources) {
		sdev->rst = devm_reset_control_get_optional_exclusive(dev, NULL);
		if (IS_ERR(sdev->rst))
			return dev_err_probe(dev, PTR_ERR(sdev->rst), "failed to get GPU reset\n");
	}
	mutex_init(&sdev->clk_lock);
	platform_set_drvdata(pdev, sdev);

	if (has_clocks) {
		err = devm_clk_bulk_get_all(dev, &sdev->clks);
		if (err <= 0)
			return dev_err_probe(dev, err ?: -ENODEV, "failed to get GPU clocks\n");
		sdev->num_clks = err;
		if (match->requires_node_resources) {
			struct sgx_devfreq_ops ops = {
				.config_clks = pvrsgx_config_clks,
				.get_cur_freq = pvrsgx_get_cur_freq,
			};

			if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_CLIENT_FILL) ||
			    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_FILL) ||
			    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_SCENE_RUN))
				ops.get_dev_status = pvrsgx_get_dev_status;
			sgx_load_reset(&sdev->sgx531_load);
			err = sgx_devfreq_init(dev, sdev->clks[0].clk, &ops);
			if (err)
				return err;
		}
	}

	/* Map only the registers: nothing past them is named (OMAP3 maps 32 MiB). */
	win = DEFINE_RES_MEM_NAMED(res->start, PVRSGX_REGS_MIN, PVRSGX_DRIVER_NAME);
	sdev->regs = devm_ioremap_resource(dev, &win);
	if (IS_ERR(sdev->regs))
		return PTR_ERR(sdev->regs);

	if (sdev->of_self_managed) {
		/* The platform bus powers the attached domain before probe. */
		err = pvrsgx_clocks_enable(sdev);
		if (err)
			return dev_err_probe(dev, err, "failed to enable GPU clocks\n");

		pm_runtime_get_noresume(dev);
		if (clock_test && match->core == 531) {
			err = sgx531_clock_test(sdev);
			if (err) {
				sdev->sgx531_clock_test_retained = true;
				dev_err(dev, "SGX531 MFG clock test retained power after failure: %d\n", err);
				return 0;
			}
			err = -ENODEV;
		} else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_IDLE_ROOT_TEST) &&
		    match->core == 531) {
			err = sgx531_idle_root_probe(sdev);
			if (!err)
				return 0;
		} else if (match->core == 531 &&
			   (stock_firmware ||
			    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_PREP))) {
			const struct pvrsgx_core_regs *cr = sdev->family->regs;

			sdev->core_id = readl(sdev->regs + cr->core_id);
			sdev->core_rev = readl(sdev->regs + cr->core_revision);
			err = -ENODEV;
			if (sdev->core_id == sdev->family->core_id &&
			    sdev->core_rev == sdev->family->identify_only_rev) {
				if (raster_diagnostic && !sgx531_raster_arm) {
					dev_info(dev, "SGX531 raster boot diagnostic disarmed\n");
					goto release_power;
				}
				if (stock_firmware) {
					err = pvrsgx_sgx531_plus_start(sdev);
					if (!err && !raster_diagnostic) {
						err = drm_dev_register(&sdev->base, 0);
						if (err)
							dev_err(dev, "SGX531 DRM registration failed: %d\n", err);
					}
					/* Keep the binding and DMA while a root has been published. */
					if (sdev->sgx531_retained_root) {
						if (!err && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE)) {
							err = sgx531_arm_platform_cycle(sdev);
							if (err)
								dev_err(dev, "SGX531 PLUS platform cycle refused: %d\n", err);
						}
						return 0;
					}
					goto release_power;
				}
				if (repeat && sgx531_recovery_test && !stock_firmware) {
					err = sgx531_recovery_bind(sdev);
					if (!err)
						return 0;
					goto release_power;
				}
				err = pvrsgx_fw_hostctl_stage_test(sdev,
					IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_RUN) ?
					sgx531_ccb_run : NULL);
				if (!err && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_FIRST_PIXELS_PREP))
					err = pvrsgx_sgx531_prepare_pixels(sdev);
				err = err ?: -ENODEV;
			}
			if (pvrsgx_sgx531_retained(sdev))
				return 0;
		} else {
			err = pvrsgx_probe_common(sdev);
		}
release_power:
		if (err) {
			pvrsgx_clocks_disable(sdev);
			pm_runtime_put_noidle(dev);
		} else {
			pvrsgx_power_put(sdev, 1);
		}
		return err;
	}

	/* The module is clocked only while its parent is awake. */
	err = pm_runtime_resume_and_get(dev->parent);
	if (err)
		return err;
	err = pvrsgx_probe_common(sdev);
	pm_runtime_put(dev->parent);
	return err;
}

static void pvrsgx_of_remove(struct platform_device *pdev)
{
	struct pvrsgx_device *sdev = platform_get_drvdata(pdev);

	if (sdev->sgx531_recovery) {
		debugfs_remove_recursive(sdev->sgx531_recovery->dir);
		sdev->sgx531_recovery->dir = NULL;
		return;
	}
	if (sdev->sgx531_clock_test_retained)
		return;

	if (pvrsgx_sgx531_retained(sdev)) {
		if (sdev->base.registered)
			drm_dev_unplug(&sdev->base);
		dev_err(&pdev->dev, "SGX531 forced detach cannot verify retained root retirement\n");
		return;
	}
	pvrsgx_remove_common(sdev);
}

static void pvrsgx_of_shutdown(struct platform_device *pdev)
{
	struct pvrsgx_device *sdev = platform_get_drvdata(pdev);

	if (sdev->sgx531_recovery) {
		debugfs_remove_recursive(sdev->sgx531_recovery->dir);
		sdev->sgx531_recovery->dir = NULL;
		return;
	}
	if (sdev->sgx531_clock_test_retained)
		return;

	if (pvrsgx_sgx531_retained(sdev)) {
		dev_err(&pdev->dev, "SGX531 shutdown cannot verify retained root retirement\n");
		return;
	}
	pvrsgx_shutdown_common(sdev);
}

static const struct of_device_id pvrsgx_of_ids[] = {
	{ .compatible = "img,powervr-sgx530", .data = &pvrsgx_omap_data },
	{ .compatible = "mediatek,mt8377-gpu", .data = &pvrsgx_mt8377_data },
	{ .compatible = "mediatek,mt8377-sgx531", .data = &pvrsgx_mt8377_data },
	{ }
};
MODULE_DEVICE_TABLE(of, pvrsgx_of_ids);

static struct platform_driver pvrsgx_of_driver = {
	.probe = pvrsgx_of_probe,
	.remove = pvrsgx_of_remove,
	.shutdown = pvrsgx_of_shutdown,
	.driver = {
		.name = PVRSGX_DRIVER_NAME,
		.of_match_table = pvrsgx_of_ids,
		.suppress_bind_attrs = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_IDLE_ROOT_TEST) ||
				       IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_RUN) ||
				       IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_FIRMWARE),
		.pm = pm_ptr(&pvrsgx_pm_ops),
	},
};

int pvrsgx_of_register(void)
{
	return platform_driver_register(&pvrsgx_of_driver);
}

void pvrsgx_of_unregister(void)
{
	platform_driver_unregister(&pvrsgx_of_driver);
}
