// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * An SGX on a device tree SoC (Documentation/devicetree/bindings/gpu/
 * img,powervr-sgx.yaml). On TI parts the GPU node has no clocks or power
 * domain of its own: its ti-sysc parent module enables both, and applies the
 * SGX interrupt quirk, when the GPU device is runtime-resumed. Every register
 * access happens with the parent held awake.
 *
 * On the Allwinner A31 the GPU node has its own clocks, reset and power
 * domain. Its SGX544MP2 runs through the same path as every other core: the
 * open microkernel is loaded and started and the render node registered
 * (sgx544_bringup's default, docs/porting/cores/sgx544-a31.md). With
 * sgx544_bringup=1 it is instead brought up without a microkernel, its clocks,
 * reset and power domain switched with runtime PM, for the tests of the
 * bring-up plan's stages 2 to 4 through debugfs
 * (docs/porting/cores/sgx544-a31-plan.md); with 0 it is powered, identified and
 * refused, as a core this driver cannot run is.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/sizes.h>

#include "pvrsgx_device.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_pm.h"

/*
 * Bring-up (SGX530, default off): start the kernel data heap here instead of
 * the layout's, inside its range, to see whether an address the 3D reads
 * moves with it.
 */
static unsigned int probe_kdata_base;
module_param(probe_kdata_base, uint, 0444);
MODULE_PARM_DESC(probe_kdata_base, "Bring-up (SGX530): kernel data heap base, 64 KiB aligned (default 0: the layout's)");

static void probe_heaps(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_va_range *kd = &sdev->family->heaps->kernel_data;

	if (!probe_kdata_base || sdev->family->core != PVRSGX_CORE_SGX530)
		return;
	if (probe_kdata_base & (SZ_64K - 1) || probe_kdata_base < kd->base ||
	    probe_kdata_base + SZ_1M > kd->end) {
		dev_warn(sdev->base.dev, "probe: kernel data base 0x%08x refused\n",
			 probe_kdata_base);
		return;
	}
	sdev->heaps_probe = *sdev->family->heaps;
	sdev->heaps_probe.kernel_data.base = probe_kdata_base;
	sdev->heaps = &sdev->heaps_probe;
	dev_warn(sdev->base.dev, "probe: kernel data heap at 0x%08x\n", probe_kdata_base);
}

struct pvrsgx_of_soc {
	unsigned int core;
	int (*probe)(struct platform_device *pdev, const struct pvrsgx_of_soc *soc);
};

/*
 * The SGX544MP2's start mode (Allwinner A31). The default is the full path every
 * other core takes: the core is reset, the open microkernel loaded and started
 * and the render node registered. The other two are debug modes: 1 stops before
 * the microkernel, for the no-microkernel bring-up tests through debugfs (the
 * plan's stages 2 to 4), and 0 switches the cores' clocks on, reads each
 * core's ID and refuses the core: a new board's first look.
 */
#define SGX544_BRINGUP_REFUSE			0
#define SGX544_BRINGUP_HW_ONLY			1
#define SGX544_BRINGUP_FULL			2
static unsigned int sgx544_bringup = SGX544_BRINGUP_FULL;
module_param(sgx544_bringup, uint, 0444);
MODULE_PARM_DESC(sgx544_bringup, "Bring-up (Allwinner A31): the SGX544MP2's start mode, 2 by default -- reset, the open microkernel loaded and started, the render node registered; 1 resets it and sets up its BIF and interrupt at every power-up with no microkernel, debugfs only; 0 identifies it and refuses it");

/* The DDK's wait between the power domain coming up and the reset. */
#define SUN6I_GPU_POWER_UP_US			2000
/* The core clock in MHz, for the log. */
#define PVRSGX_HZ_PER_MHZ			1000000

/*
 * Unload (default 1): switch the GPU's clocks off and its reset on at rmmod,
 * after the microkernel has stopped, so the next insmod powers a cold GPU up
 * from the start instead of inheriting the last job's state. A core whose power
 * must stay on is loaded with power_off_on_unload=0.
 */
static unsigned int power_off_on_unload = 1;
module_param(power_off_on_unload, uint, 0444);
MODULE_PARM_DESC(power_off_on_unload, "Switch the GPU's clocks off and its reset on when the module unloads, so the next load starts from a cold GPU (default 1)");

static void sun6i_dramcom_check(struct device *dev, struct pvrsgx_soc_power *p);

/*
 * A GPU node's own clocks and reset (struct pvrsgx_device.soc), after its
 * power domain is up: the settle time, the reset deasserted, the clocks on in
 * their order. Nothing to do without them.
 */
int pvrsgx_of_power_on(struct pvrsgx_device *sdev)
{
	struct pvrsgx_soc_power *p = &sdev->soc;
	int err;

	if (!p->num_clks || p->on)
		return 0;
	fsleep(p->settle_us);
	err = reset_control_deassert(p->rst);
	if (err)
		return err;
	err = clk_bulk_prepare_enable(p->num_clks, p->clks);
	if (err) {
		reset_control_assert(p->rst);
		return err;
	}
	p->on = true;
	sun6i_dramcom_check(sdev->base.dev, p);
	return 0;
}

/*
 * The clocks off, then the reset asserted. The power domain does the rest: on
 * the A31 it cuts the GPU's supply when the device is runtime-suspended, and
 * what sits outside the core's reset -- the SLC above all -- goes with it.
 */
void pvrsgx_of_power_off(struct pvrsgx_device *sdev)
{
	struct pvrsgx_soc_power *p = &sdev->soc;

	if (!p->on)
		return;
	clk_bulk_disable_unprepare(p->num_clks, p->clks);
	reset_control_assert(p->rst);
	p->on = false;
}

/* In the order the A31's DDK enables them; disabled in reverse. */
static const char * const sun6i_gpu_clks[] = { "hyd", "core", "sys", "mem" };

/*
 * The A31's DRAM masters' words, which the display driver sets and the GPU
 * driver only checks.
 *
 * What they are: 8 words in the DRAM controller's COM block (0x01c62000,
 * past the controller proper). They set how the controller arbitrates
 * between the masters that share the DRAM: the CPU, the display engine, the
 * GPU and the rest. Their fields aren't documented, nor which master each
 * word belongs to.
 *
 * Why they matter: mainline u-boot fills them with fixed values copied from
 * an early boot loader. With those, GPU traffic starves the display engine's
 * fetch. A full-screen render makes the panel show a distorted copy of the
 * frame (a ghost frame) once per render, though scanout memory is right.
 * With the values below there is no ghost.
 *
 * Evidence (docs/porting/cores/sgx544-a31.md rounds 41-43): with the board's
 * original stack the words hold these values, and the same still cube shows
 * no ghost. Set on their own, no single word, pair or group of them reliably
 * stops the ghost; only the full set does. The board's original display
 * driver writes them at probe and resume.
 *
 * Who writes them: our display driver (sun4i-drm, linux/patches/0032 in the
 * board repo), at probe and resume. sun4i_drm.sun6i_dram_masters=1 on the
 * boot command line names it, and =0 leaves u-boot's values. The GPU only
 * suffers from the wrong values, so this driver checks the words at probe
 * and at every power-up. Any it finds different get a warning, listed with
 * the expected and actual values.
 */
#define SUN6I_DRAMCOM_BASE			0x01c62000
#define SUN6I_DRAMCOM_SIZE_BYTES		0x90
/*
 * The words, by u-boot's names (rmcr, mmcr, mbagcr: per-master arbitration).
 * Each one reads as three parts, b16-31, b8-15 and b0-7, but what the parts
 * set isn't known, so the values stay whole (_RAW_) until it is. The comments
 * give u-boot's values:
 */
#define SUN6I_DRAMCOM_RMCR0			0x10
/* u-boot 0x00400302: b16-31 doubled */
#define SUN6I_DRAMCOM_RMCR0_RAW_DISPLAY		0x00800302
#define SUN6I_DRAMCOM_RMCR1			0x14
/* u-boot 0x01000307: b16-31 a quarter */
#define SUN6I_DRAMCOM_RMCR1_RAW_DISPLAY		0x00400307
#define SUN6I_DRAMCOM_RMCR2			0x18
#define SUN6I_DRAMCOM_RMCR2_RAW_DISPLAY		0x00800302	/* as rmcr[0] */
#define SUN6I_DRAMCOM_RMCR3			0x1c
#define SUN6I_DRAMCOM_RMCR3_RAW_DISPLAY		0x00400307	/* as rmcr[1] */
#define SUN6I_DRAMCOM_MMCR15			0x6c
#define SUN6I_DRAMCOM_MMCR15_RAW_DISPLAY	0x00000003	/* u-boot 0x00000002: b0 set */
#define SUN6I_DRAMCOM_MBAGCR1			0x74
/* u-boot 0x00400310: b16-31 0x40 -> 1 */
#define SUN6I_DRAMCOM_MBAGCR1_RAW_DISPLAY	0x00010310
#define SUN6I_DRAMCOM_MBAGCR2			0x78
#define SUN6I_DRAMCOM_MBAGCR2_RAW_DISPLAY	0x00010310	/* as mbagcr[1] */
#define SUN6I_DRAMCOM_MBAGCR4			0x80
#define SUN6I_DRAMCOM_MBAGCR4_RAW_DISPLAY	0x00000310	/* u-boot 0x00000317: b0-2 7 -> 0 */
#define SUN6I_DRAMCOM_WORDS			8

static const struct {
	const char *name;
	u32 off;
	u32 raw;
} sun6i_dramcom_display[SUN6I_DRAMCOM_WORDS] = {
	{ "rmcr[0]", SUN6I_DRAMCOM_RMCR0, SUN6I_DRAMCOM_RMCR0_RAW_DISPLAY },
	{ "rmcr[1]", SUN6I_DRAMCOM_RMCR1, SUN6I_DRAMCOM_RMCR1_RAW_DISPLAY },
	{ "rmcr[2]", SUN6I_DRAMCOM_RMCR2, SUN6I_DRAMCOM_RMCR2_RAW_DISPLAY },
	{ "rmcr[3]", SUN6I_DRAMCOM_RMCR3, SUN6I_DRAMCOM_RMCR3_RAW_DISPLAY },
	{ "mmcr[15]", SUN6I_DRAMCOM_MMCR15, SUN6I_DRAMCOM_MMCR15_RAW_DISPLAY },
	{ "mbagcr[1]", SUN6I_DRAMCOM_MBAGCR1, SUN6I_DRAMCOM_MBAGCR1_RAW_DISPLAY },
	{ "mbagcr[2]", SUN6I_DRAMCOM_MBAGCR2, SUN6I_DRAMCOM_MBAGCR2_RAW_DISPLAY },
	{ "mbagcr[4]", SUN6I_DRAMCOM_MBAGCR4, SUN6I_DRAMCOM_MBAGCR4_RAW_DISPLAY },
};

/*
 * Check the words. It warns when the set of wrong words changes, so a
 * power-up after a warning doesn't repeat it.
 */
static void sun6i_dramcom_check(struct device *dev, struct pvrsgx_soc_power *p)
{
	u32 actual[SUN6I_DRAMCOM_WORDS], bad = 0;

	if (!p->dramcom)
		return;
	for (unsigned int i = 0; i < SUN6I_DRAMCOM_WORDS; i++) {
		actual[i] = readl(p->dramcom + sun6i_dramcom_display[i].off);
		if (actual[i] != sun6i_dramcom_display[i].raw)
			bad |= BIT(i);
	}
	if (bad == p->dramcom_bad)
		return;
	p->dramcom_bad = bad;
	if (!bad) {
		dev_info(dev, "DRAM masters: the display's arbitration words are set again\n");
		return;
	}
	dev_warn(dev, "DRAM masters: %u of %u arbitration words are not the display's (sun4i_drm.sun6i_dram_masters); the panel may show ghost frames under GPU load\n",
		 hweight32(bad), SUN6I_DRAMCOM_WORDS);
	for (unsigned int i = 0; i < SUN6I_DRAMCOM_WORDS; i++)
		if (bad & BIT(i))
			dev_warn(dev, "DRAM masters: %s (0x%02x) expected 0x%08x, actual 0x%08x\n",
				 sun6i_dramcom_display[i].name, sun6i_dramcom_display[i].off,
				 sun6i_dramcom_display[i].raw, actual[i]);
}

static int sun6i_dramcom_map(struct device *dev, struct pvrsgx_soc_power *p)
{
	/* The display driver owns the block: mapped, not requested. */
	p->dramcom = devm_ioremap(dev, SUN6I_DRAMCOM_BASE, SUN6I_DRAMCOM_SIZE_BYTES);
	if (!p->dramcom)
		return -ENOMEM;
	sun6i_dramcom_check(dev, p);
	return 0;
}

/* Their places in sun6i_gpu_clks. */
#define SUN6I_GPU_CLK_HYD			0
#define SUN6I_GPU_CLK_CORE			1
#define SUN6I_GPU_CLK_SYS			2
#define SUN6I_GPU_CLK_MEM			3

/*
 * The common probe, which identifies the core, resets it and sets up its BIF
 * and interrupt (struct pvrsgx_device.hw_only), or with sgx544_bringup's full
 * mode also starts the microkernel and stays awake (pvrsgx_power_init()). The
 * platform bus has the power domain on while the device probes; runtime PM then
 * switches it, the clocks and the reset, and every resume redoes the whole
 * power-up order.
 */
static int pvrsgx_of_bringup_sun6i(struct platform_device *pdev,
				   const struct pvrsgx_of_soc *soc, void __iomem *regs,
				   struct clk_bulk_data *clks, struct reset_control *rst)
{
	struct device *dev = &pdev->dev;
	struct pvrsgx_device *sdev;
	int err, irq;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return err;
	dma_set_max_seg_size(dev, UINT_MAX);

	sdev = sgx544_bringup == SGX544_BRINGUP_HW_ONLY ? pvrsgx_alloc_hw_only(dev) :
							pvrsgx_alloc(dev);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	sdev->family = pvrsgx_core_family_get(soc->core);
	sdev->irq = irq;
	sdev->regs = regs;
	sdev->soc.clks = clks;
	sdev->soc.num_clks = ARRAY_SIZE(sun6i_gpu_clks);
	sdev->soc.core_clk = clks[SUN6I_GPU_CLK_CORE].clk;
	sdev->soc.rst = rst;
	sdev->soc.settle_us = SUN6I_GPU_POWER_UP_US;
	platform_set_drvdata(pdev, sdev);

	/* the DRAM masters' words: see the comment above SUN6I_DRAMCOM_BASE */
	err = sun6i_dramcom_map(dev, &sdev->soc);
	if (err)
		return dev_err_probe(dev, err, "mapping the DRAM masters' words\n");

	err = pvrsgx_of_power_on(sdev);
	if (err)
		return dev_err_probe(dev, err, "switching the GPU clocks on\n");
	dev_info(dev, "SGX%u %s, %lu MHz\n", soc->core,
		 sgx544_bringup == SGX544_BRINGUP_HW_ONLY ? "bring-up, no microkernel" :
							    "with the microkernel",
		 clk_get_rate(clks[SUN6I_GPU_CLK_CORE].clk) / PVRSGX_HZ_PER_MHZ);
	dev_info(dev, "GPU clocks: core %lu Hz, hyd %lu Hz, mem %lu Hz, sys %lu Hz\n",
		 clk_get_rate(clks[SUN6I_GPU_CLK_CORE].clk),
		 clk_get_rate(clks[SUN6I_GPU_CLK_HYD].clk),
		 clk_get_rate(clks[SUN6I_GPU_CLK_MEM].clk),
		 clk_get_rate(clks[SUN6I_GPU_CLK_SYS].clk));
	err = pvrsgx_probe_common(sdev);
	if (err)
		pvrsgx_of_power_off(sdev);
	return err;
}

static int pvrsgx_of_probe_sun6i(struct platform_device *pdev,
				 const struct pvrsgx_of_soc *soc)
{
	struct clk_bulk_data *clks;
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct resource *res;
	void __iomem *regs;
	unsigned int i, cores;
	u32 id, rev, cid, crev;
	int err;

	regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	/* The whole MP window, core banks included. */
	if (resource_size(res) < SGX544MP_WINDOW_SIZE)
		return -ENODEV;

	/*
	 * devm: the bulk-put reads this array at unbind or when probe fails,
	 * so it must outlive probe.
	 */
	clks = devm_kcalloc(dev, ARRAY_SIZE(sun6i_gpu_clks), sizeof(*clks), GFP_KERNEL);
	if (!clks)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(sun6i_gpu_clks); i++)
		clks[i].id = sun6i_gpu_clks[i];
	err = devm_clk_bulk_get(dev, ARRAY_SIZE(sun6i_gpu_clks), clks);
	if (err)
		return dev_err_probe(dev, err, "getting the clocks\n");
	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "getting the reset\n");

	if (sgx544_bringup != SGX544_BRINGUP_REFUSE)
		return pvrsgx_of_bringup_sun6i(pdev, soc, regs, clks, rst);

	/* The power domain, which powers the GPU with the device, then runtime PM. */
	err = devm_pm_runtime_enable(dev);
	if (err)
		return err;
	err = pm_runtime_resume_and_get(dev);
	if (err)
		return dev_err_probe(dev, err, "powering the GPU domain\n");
	fsleep(SUN6I_GPU_POWER_UP_US);

	err = reset_control_deassert(rst);
	if (err)
		goto out_power;
	err = clk_bulk_prepare_enable(ARRAY_SIZE(sun6i_gpu_clks), clks);
	if (err)
		goto out_reset;

	/* Only the master bank answers until the cores' clocks are on. */
	id = readl(regs + SGX544_CR_MASTER_CORE_ID);
	rev = readl(regs + SGX544_CR_MASTER_CORE_REVISION);
	cores = FIELD_GET(SGX544_CR_MASTER_CORE_ID_CORES_MASK, id);
	dev_info(dev, "SGX master core id 0x%08x revision 0x%08x (%u cores, %lu MHz)\n",
		 id, rev, cores, clk_get_rate(clks[SUN6I_GPU_CLK_CORE].clk) / PVRSGX_HZ_PER_MHZ);
	if (cores > SGX544MP_MAX_CORES) {
		dev_warn(dev, "%u cores reported; reading the first %u\n",
			 cores, SGX544MP_MAX_CORES);
		cores = SGX544MP_MAX_CORES;
	}

	writel(SGX544_CR_MASTER_CORE_CLOCKS_ON_VAL, regs + SGX544_CR_MASTER_CORE);
	writel(SGX544_CR_MASTER_CLKGATECTL_4020_ON_VAL, regs + SGX544_CR_MASTER_CLKGATECTL_4020);
	writel(SGX544_CR_MASTER_CLKGATECTL_4004_ON_VAL, regs + SGX544_CR_MASTER_CLKGATECTL_4004);

	id = readl(regs + SGX544_CR_CORE_ID);
	rev = readl(regs + SGX544_CR_CORE_REVISION);
	dev_info(dev, "SGX core id 0x%08x revision 0x%08x (SGX%u)\n", id, rev, soc->core);
	for (i = 0; i < cores; i++) {
		cid = readl(regs + SGX544MP_CORE_BANK(i) + SGX544_CR_CORE_ID);
		crev = readl(regs + SGX544MP_CORE_BANK(i) + SGX544_CR_CORE_REVISION);
		dev_info(dev, "SGX core %u id 0x%08x revision 0x%08x\n", i, cid, crev);
		if (cid != id || crev != rev)
			dev_warn(dev, "SGX core %u differs from bank 0\n", i);
	}
	dev_info(dev, "sgx544_bringup=0: SGX%u identified; not touching it further\n",
		 soc->core);

	clk_bulk_disable_unprepare(ARRAY_SIZE(sun6i_gpu_clks), clks);
out_reset:
	reset_control_assert(rst);
out_power:
	pm_runtime_put_sync(dev);
	return err ?: -ENODEV;
}

/* The interrupt, the DMA limits and the device, for a probe to map registers into. */
static struct pvrsgx_device *pvrsgx_of_alloc(struct platform_device *pdev,
					     const struct pvrsgx_of_soc *soc)
{
	struct device *dev = &pdev->dev;
	struct pvrsgx_device *sdev;
	int err, irq;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return ERR_PTR(irq);
	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return ERR_PTR(err);
	dma_set_max_seg_size(dev, UINT_MAX);

	sdev = pvrsgx_alloc(dev);
	if (IS_ERR(sdev))
		return sdev;
	sdev->family = pvrsgx_core_family_get(soc->core);
	sdev->irq = irq;
	platform_set_drvdata(pdev, sdev);
	return sdev;
}

static int pvrsgx_of_probe_ti(struct platform_device *pdev,
			      const struct pvrsgx_of_soc *soc)
{
	struct device *dev = &pdev->dev;
	struct pvrsgx_device *sdev;
	struct resource *res, win;
	int err;

	/* Clocks and resets on the GPU node itself (non-TI parts) aren't handled yet. */
	if (of_property_present(dev->of_node, "clocks") ||
	    of_property_present(dev->of_node, "resets")) {
		dev_err(dev, "GPU node with its own clocks or resets; not touching it\n");
		return -ENODEV;
	}
	if (!dev->parent || !pm_runtime_enabled(dev->parent)) {
		dev_err(dev, "no runtime-PM parent to clock the GPU; not touching it\n");
		return -ENODEV;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < PVRSGX_REGS_MIN)
		return -ENODEV;
	sdev = pvrsgx_of_alloc(pdev, soc);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	if (sdev->family)
		probe_heaps(sdev);

	/* Map only the registers: nothing past them is named (OMAP3 maps 32 MiB). */
	win = DEFINE_RES_MEM_NAMED(res->start, PVRSGX_REGS_MIN,
				   PVRSGX_DRIVER_NAME);
	sdev->regs = devm_ioremap_resource(dev, &win);
	if (IS_ERR(sdev->regs))
		return PTR_ERR(sdev->regs);

	/* The module is clocked only while its parent is awake. */
	err = pm_runtime_resume_and_get(dev->parent);
	if (err)
		return err;
	err = pvrsgx_probe_common(sdev);
	pm_runtime_put(dev->parent);
	return err;
}

/*
 * MediaTek MT8377: the GPU node has its own clocks and power domain, and its
 * fetches cross a local arbiter (mediatek,larb) that has to be up with it. The
 * node's reset is the whole MFG block's: left alone, as nothing here needs it.
 */
static int pvrsgx_of_probe_mt8377(struct platform_device *pdev,
				  const struct pvrsgx_of_soc *soc)
{
	struct device *dev = &pdev->dev;
	struct platform_device *larb;
	struct pvrsgx_device *sdev;
	struct device_node *np;
	struct resource *res;
	int err;

	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "no power domain; not touching the GPU\n");
	np = of_parse_phandle(dev->of_node, "mediatek,larb", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no local arbiter\n");
	larb = of_find_device_by_node(np);
	of_node_put(np);
	if (!larb)
		return -EPROBE_DEFER;
	err = 0;
	if (!device_is_bound(&larb->dev))
		err = -EPROBE_DEFER;
	else if (!device_link_add(dev, &larb->dev, DL_FLAG_AUTOREMOVE_CONSUMER |
				  DL_FLAG_PM_RUNTIME | DL_FLAG_RPM_ACTIVE))
		err = -EINVAL;
	put_device(&larb->dev);
	if (err)
		return dev_err_probe(dev, err, "linking the local arbiter\n");

	sdev = pvrsgx_of_alloc(pdev, soc);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	sdev->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(sdev->regs))
		return PTR_ERR(sdev->regs);
	if (resource_size(res) < PVRSGX_REGS_MIN)
		return -ENODEV;

	err = devm_clk_bulk_get_all(dev, &sdev->soc.clks);
	if (err <= 0)
		return dev_err_probe(dev, err ?: -ENODEV, "getting the clocks\n");
	sdev->soc.num_clks = err;
	for (int i = 0; i < sdev->soc.num_clks; i++)
		if (!strcmp(sdev->soc.clks[i].id, "core"))
			sdev->soc.core_clk = sdev->soc.clks[i].clk;

	err = pvrsgx_of_power_on(sdev);
	if (err)
		return dev_err_probe(dev, err, "switching the GPU clocks on\n");
	err = pvrsgx_probe_common(sdev);
	if (err)
		pvrsgx_of_power_off(sdev);
	return err;
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EMU)
/*
 * An emulated SGX544 (tools/sgxemu, QEMU's sgxemu device on the ARM virt
 * machine): the whole MP window, one interrupt, no clocks, resets or power
 * domain of its own, so power-up is a no-op and the microkernel path is the
 * A31's. Its one-core profiles have no master; the driver takes the MP ones.
 */
static int pvrsgx_of_probe_emu(struct platform_device *pdev,
			       const struct pvrsgx_of_soc *soc)
{
	struct device *dev = &pdev->dev;
	struct pvrsgx_device *sdev;
	struct resource *res;
	void __iomem *regs;
	u32 cores;

	regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	if (resource_size(res) < SGX544MP_WINDOW_SIZE)
		return -ENODEV;
	cores = FIELD_GET(SGX544_CR_MASTER_CORE_ID_CORES_MASK,
			  readl(regs + SGX544_CR_MASTER_CORE_ID));
	if (!cores)
		return dev_err_probe(dev, -ENODEV,
				     "emulated SGX544 with no master: not handled yet\n");
	sdev = pvrsgx_of_alloc(pdev, soc);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	sdev->regs = regs;
	dev_info(dev, "emulated SGX%u\n", soc->core);
	return pvrsgx_probe_common(sdev);
}

static const struct pvrsgx_of_soc pvrsgx_of_emu_sgx544 = {
	.core = PVRSGX_CORE_SGX544,
	.probe = pvrsgx_of_probe_emu,
};
#endif

static int pvrsgx_of_probe(struct platform_device *pdev)
{
	const struct pvrsgx_of_soc *soc = device_get_match_data(&pdev->dev);
	const char *param;
	int err;

	/* A gated core is left alone: no clock, reset or register is touched. */
	if (!pvrsgx_core_enabled(soc->core, &param)) {
		dev_info(&pdev->dev, "SGX%u is experimental and off; powervr_sgx.%s=1 runs it\n",
			 soc->core, param);
		return -ENODEV;
	}
	err = soc->probe(pdev, soc);
	if (err)
		return err;
	/* The GPU runs without it, at the rate it was left at. */
	err = pvrsgx_devfreq_init(platform_get_drvdata(pdev));
	if (err)
		dev_warn(&pdev->dev, "no frequency scaling (%d)\n", err);
	return 0;
}

/*
 * Unload. pvrsgx_remove_common() has stopped the microkernel by now, so the
 * GPU's own clocks go off and its reset on (power_off_on_unload), and the next
 * load powers it up from the start instead of inheriting the last job's state
 * (docs/porting/cores/sgx544-a31.md, "Stale state across jobs").
 */
static void pvrsgx_of_remove(struct platform_device *pdev)
{
	struct pvrsgx_device *sdev = platform_get_drvdata(pdev);

	if (!sdev)
		return;
	pvrsgx_devfreq_fini(sdev);
	pvrsgx_remove_common(sdev);
	if (power_off_on_unload)
		pvrsgx_of_power_off(sdev);
	else
		dev_warn(&pdev->dev,
			 "GPU left clocked at unload (power_off_on_unload=0); the next load inherits its state\n");
}

static void pvrsgx_of_shutdown(struct platform_device *pdev)
{
	struct pvrsgx_device *sdev = platform_get_drvdata(pdev);

	if (sdev)
		pvrsgx_devfreq_fini(sdev);
	pvrsgx_shutdown_common(sdev);
	if (sdev)
		pvrsgx_of_power_off(sdev);
}

/* The GPU node sits in a ti-sysc module, which clocks and powers it. */
static const struct pvrsgx_of_soc pvrsgx_of_ti_sgx530 = {
	.core = PVRSGX_CORE_SGX530,
	.probe = pvrsgx_of_probe_ti,
};

static const struct pvrsgx_of_soc pvrsgx_of_sun6i_a31 = {
	.core = PVRSGX_CORE_SGX544,
	.probe = pvrsgx_of_probe_sun6i,
};

static const struct pvrsgx_of_soc pvrsgx_of_mt8377 = {
	.core = PVRSGX_CORE_SGX531,
	.probe = pvrsgx_of_probe_mt8377,
};

static const struct of_device_id pvrsgx_of_ids[] = {
	{ .compatible = "allwinner,sun6i-a31-gpu", .data = &pvrsgx_of_sun6i_a31 },
	{ .compatible = "img,powervr-sgx530", .data = &pvrsgx_of_ti_sgx530 },
	{ .compatible = "mediatek,mt8377-gpu", .data = &pvrsgx_of_mt8377 },
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EMU)
	{ .compatible = "img,powervr-sgx544-emu", .data = &pvrsgx_of_emu_sgx544 },
#endif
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
