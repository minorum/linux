// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk/mt8377.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/timekeeping.h>
#include <soc/mediatek/smi.h>

#include "powervr-sgx-devfreq.h"
#include "powervr-sgx-load.h"

#define SGX_CORE_ID		0x20
#define SGX_CORE_ID_MODEL	GENMASK(31, 16)
#define SGX_CORE_REVISION	0x24
#define MT8377_SGX_CORE_ID	0x0116
#define MT8377_SGX_REV_110	0x00010100

#define SGX_SOFT_RESET		0x80
#define SGX_SOFT_RESET_BIF	BIT(0)
#define SGX_SOFT_RESET_VDM	BIT(1)
#define SGX_SOFT_RESET_DPM	BIT(2)
#define SGX_SOFT_RESET_TE	BIT(3)
#define SGX_SOFT_RESET_MTE	BIT(4)
#define SGX_SOFT_RESET_PDS	BIT(8)
#define SGX_SOFT_RESET_USE	BIT(15)
#define SGX_SOFT_RESET_TA	BIT(17)
#define SGX531_SOFT_RESET_ALL	GENMASK(17, 0)
#define SGX_IRQ_TEST_RESET	(SGX_SOFT_RESET_BIF | SGX_SOFT_RESET_USE)
#define SGX_EVENT_STATUS	0x12c
#define SGX_EVENT_HOST_ENABLE	0x130
#define SGX_EVENT_HOST_CLEAR	0x134
#define SGX_TIMER_COUNTER	0x144
#define SGX_EVENT_TIMER		0xacc
#define SGX_EVENT_TIMER_ENABLE	BIT(24)
#define SGX_EVENT_MASTER	BIT(31)
#define SGX_EVENT_TIMER_BIT	BIT(29)
#define SGX_EVENT_SW		BIT(14)
#define SGX_EVENT_TA_FINISHED	BIT(13)
#define SGX_EVENT_DPM_STATE_CLEAR	BIT(6)
#define SGX_EVENT_DPM_CONTROL_CLEAR	BIT(9)
#define SGX_EVENT_OTPM_INV	BIT(20)
#define SGX_TA_KICK		0x200
#define SGX_VDM_STREAM_BASE	0x238
#define SGX531_TA_SURFACE_CONFIG	0x23c
#define SGX531_TA_COMMAND_REG_A04	0xa04
#define SGX531_TA_COMMAND_REG_AA0	0xaa0
#define SGX_VDM_STREAM_TERMINATE	0xc0000000
#define SGX_VDM_STATE_PDS	0x40000000
#define SGX_VDM_STATE_PDS_ONE_ROW	0x0400e100
#define SGX_OTPM_INVALIDATE	0x24c
#define SGX_DPM_STATE_TASK	0x694
#define SGX_DPM_CONTROL_TASK	0x698
#define SGX_DPM_TASK_CLEAR	2
#define SGX_EVENT_HOST_ENABLE2	0x110
#define SGX_EVENT_HOST_CLEAR2	0x114
#define SGX_EVENT_STATUS2	0x118
#define SGX_EVENT_DPM_TA_FREE_LOAD BIT(0)
#define SGX_DPM_TA_PAGE_TABLE	0x618
#define SGX_DPM_TA_FREE_LIST	0x61c
#define SGX_DPM_TA_ALLOCATED	0x638
#define SGX_DPM_CONTEXT_ID	0x630
#define SGX_DPM_CONTEXT_TA_SLOT	BIT(0)
#define SGX_DPM_TA_FREE_LIMIT	0x648
#define SGX_DPM_TA_FREE_LOAD	0x684
#define SGX_BIF_TA_REQ_BASE	0xc90
#define SGX_TEST_DPM_PAGES	4
#define SGX_TEST_DPM_POOL_VA	(SGX_TEST_PDS_VA + SZ_1M)
#define SGX_TE_REGION_BASE	0x21c
#define SGX_TE_TAIL_BASE		0x220
#define SGX_TE_CONTROL		0x218
#define SGX531_TA_RENDER_STATE	0x274
#define SGX531_TE_CONTROL_POST_CLEAR BIT(24)
#define SGX_TEST_REGION_VA	(SGX_TEST_DPM_POOL_VA + SZ_64K)
#define SGX_TEST_TAIL_VA		(SGX_TEST_REGION_VA + SZ_4K)
#define SGX_TEST_CONTEXT_VA	(SGX_TEST_TAIL_VA + SZ_4K)

#define SGX_BIF_CTRL		0xc00
#define SGX_BIF_CTRL_PAUSE	BIT(1)
#define SGX_BIF_CTRL_INVAL	BIT(3)
#define SGX_BIF_CTRL_CLEAR_FAULT BIT(4)
#define SGX_BIF_CTRL_BYPASS	(GENMASK(15, 12) | GENMASK(10, 8))
#define SGX_BIF_INT_STATUS	0xc04
#define SGX_BIF_INT_FAULT	GENMASK(13, 0)
#define SGX_BIF_INT_READ_FAULT	BIT(14)
#define SGX_BIF_FAULT		0xc08
#define SGX_BIF_FAULT_ADDR	GENMASK(27, 12)
#define SGX_BIF_DIR_LIST_BASE0	0xc84
#define SGX_BIF_MEM_REQ_STATUS	0xca8
#define SGX_BIF_MEM_REQ_READS	GENMASK(7, 0)
#define SGX_EVENT_PDS_ENABLE	0xa58
#define SGX531_INIT_REG_A00	0xa00
#define SGX531_INIT_A00_VALUE	0x0007c000
#define SGX_USE_CODE_BASE0	0xa0c
#define SGX_USE_CODE_BASE10	0xa34
#define SGX_USE_CODE_BASE15	0xa48
#define SGX_CLKGATECTL		0x0000
#define SGX_CLKGATECTL2		0x0004
#define SGX_CLKGATESTATUS	0x0008
#define SGX_CLKGATECTL_PDS	GENMASK(15, 14)
#define SGX_CLKGATECTL2_USE0	GENMASK(7, 6)
#define SGX_CLKGATE_ON		1
#define SGX_CLKGATE_AUTO	2
#define SGX531_DONOR_CLKGATECTL	0x000aaa6a
#define SGX531_DONOR_CLKGATECTL2	0x002aaaaa
#define SGX531_DONOR_CLKGATECTL2_READBACK	0x00002aaa
#define SGX_EVENT_PDS_BASE	0xa68
#define SGX_EVENT_PDS_ROWS	0xa6c
#define SGX_EVENT_PDS_CONFIG	0xa70
#define SGX_EVENT_PDS_CONTROL	0xa74
#define SGX531_EVENT_PDS_CONTROL_INIT	0x208200
#define SGX_PDS_EXEC_BASE	0xab8
#define SGX531_PDS_INV0		0xad0
#define SGX531_EVENT_KICK3	0xad8
#define SGX531_CACHE_INV_STATUS	0x138
#define SGX531_CACHE_INV_CLEAR	0x140
#define SGX531_PDS_INV_TA_DONE	BIT(1)
#define SGX531_USE_INV_DONE	BIT(2)
#define SGX531_USE_INV		0xa08
#define SGX_EVENT_KICK2		0xac0
#define SGX_EVENT_KICKER	0xac4
#define SGX_EVENT_KICK		0xac8

#define SGX_TEST_PDS_VA		0x0dc00000
#define SGX_TEST_USE_VA		0x0e400000
#define SGX_TEST_PDS_DATA_SIZE	16
#define SGX_TEST_PDS_BRANCH	0x97000004
#define SGX_TEST_PDS_HALT	0xaf000000
#define SGX_TEST_MARKER		0x5c3
#define SGX_TEST_DATA_VA		(SGX_TEST_USE_VA + SZ_4K)
#define SGX_TEST_KICKER_OFFSET	16
#define SGX_TEST_RING_FIRST	32
#define SGX_TEST_RING_STRIDE	16
#define SGX_TEST_DATA_MARKER	0x6b4
#define SGX_TEST_STATE_MARKER	0x5c3
#define SGX_TEST_DATA_INITIAL	0x13579bdf
#define SGX_PTE_VALID		BIT(0)
#define SGX_PTE_READ_ONLY	BIT(2)
#define SGX_PTE_EDM_PROTECT	BIT(4)

enum sgx_exec_test {
	SGX_TEST_DIRECTORY_ONLY,
	SGX_TEST_POPULATED_DIRECTORY,
	SGX_TEST_PDS_READ,
	SGX_TEST_PDS_SETUP,
	SGX_TEST_PDS_KICK,
	SGX_TEST_CLOCK_READ,
	SGX_TEST_CLOCK_AUTO,
	SGX_TEST_CLOCK_ON,
	SGX_TEST_USE_WRITE,
	SGX_TEST_RESET_USE_WRITE,
	SGX_TEST_PDS_FAULT,
	SGX_TEST_USE_FAULT,
	SGX_TEST_PDS_DMA_FAULT,
	SGX_TEST_PDS_BOUNDARY,
	SGX_TEST_PDS_HALT_CONTROL,
	SGX_TEST_PDS_BRANCH_FAULT,
	SGX_TEST_INIT_A00,
	SGX_TEST_GDC_RESET_READ,
	SGX_TEST_DONOR_CLOCKS,
	SGX_TEST_DONOR_USE_READ,
	SGX_TEST_SHADER_IRQ,
	SGX_TEST_DATA_LOAD,
	SGX_TEST_DATA_FAULT,
	SGX_TEST_DATA_STORE,
	SGX_TEST_READ_ONLY_STORE,
	SGX_TEST_VERTEX_LOAD,
	SGX_TEST_VERTEX_PROTECTED,
	SGX_TEST_EDM_PROTECTED,
	SGX_TEST_SUBMIT,
	SGX_TEST_SUBMIT_REV110,
	SGX_TEST_COMMAND_RING,
	SGX_TEST_VDM_FETCH,
	SGX_TEST_VDM_TERMINATE,
	SGX_TEST_VDM_STATE_FAULT,
	SGX_TEST_VDM_STATE_EXEC,
	SGX_TEST_VDM_USE_FAULT,
	SGX_TEST_VDM_TASKCTL_FAULT,
	SGX_TEST_VDM_INDEX_FAULT,
	SGX_TEST_VDM_DRAW_PDS_FAULT,
	SGX_TEST_VDM_VERTEX_LOAD_FAULT,
	SGX_TEST_VDM_VERTEX_LOAD_ALT_FAULT,
	SGX_TEST_VDM_VERTEX_NO_LOAD,
	SGX_TEST_VDM_VERTEX_SLOT10_LOAD,
	SGX_TEST_VDM_VERTEX_CONTROL_LOAD,
	SGX_TEST_VDM_VERTEX_PA_LOAD,
	SGX_TEST_VDM_VERTEX_PA_STORE,
	SGX_TEST_VDM_TERMINATE_PDS_FAULT,
	SGX_TEST_VDM_TERMINATE_PREFIX_FAULT,
	SGX_TEST_VDM_SECOND_STATE_FAULT,
	SGX_TEST_VDM_REPEAT_STATE_FAULT,
	SGX_TEST_VDM_REPEAT_TERM_FAULT,
	SGX_TEST_VDM_TERM_NEUTRAL_FAULT,
	SGX_TEST_VDM_TERM_EXEC,
	SGX_TEST_VDM_TERM_USE_FAULT,
	SGX_TEST_VDM_TERM_OUTPUT,
	SGX_TEST_VDM_TERM_MARKER,
	SGX_TEST_DPM_FREE_LOAD,
	SGX_TEST_VDM_TERM_WITH_DPM,
	SGX_TEST_VDM_TERM_WITH_TARGET,
	SGX_TEST_VDM_TERM_WITH_LAYOUT,
	SGX_TEST_VDM_TERM_WITH_CONTEXT,
	SGX_TEST_VDM_TERM_WITH_TE_CONTROL,
	SGX_TEST_VDM_TERM_FRESH_RENDER,
	SGX_TEST_VDM_TERM_WITH_STATE,
	SGX_TEST_VDM_TERM_WITH_NEUTRAL_STATE,
	SGX_TEST_VDM_TERM_WITH_STATE_MARKER,
	SGX_TEST_VDM_TERM_WITH_STATE_OUTPUT,
	SGX_TEST_VDM_TYPE4_OUTPUT,
	SGX_TEST_VDM_TYPE6_OUTPUT,
	SGX_TEST_VDM_TYPE6_OUTPUT_NO_EMIT,
	SGX_TEST_VDM_TYPE6_DONOR_DESCRIPTOR,
	SGX_TEST_VDM_TYPE6_DONOR_FETCH,
	SGX_TEST_VDM_TYPE6_NEUTRAL_FETCH,
	SGX_TEST_VDM_TYPE6_BIT25_FETCH,
	SGX_TEST_VDM_TYPE6_BIT17_FETCH,
	SGX_TEST_VDM_TYPE6_LOW_FIELDS_FETCH,
	SGX_TEST_VDM_TYPE6_BITS15_14_FETCH,
	SGX_TEST_VDM_TYPE6_BITS9_8_FETCH,
	SGX_TEST_VDM_TYPE6_BIT0_FETCH,
	SGX_TEST_VDM_TYPE6_CLEAR_BIT8_FETCH,
	SGX_TEST_VDM_TYPE6_SET_BIT9_FETCH,
	SGX_TEST_VDM_TYPE6_BIT9_SURFACE_FETCH,
	SGX_TEST_VDM_TYPE6_BIT9_COMMAND_READBACK,
	SGX_TEST_VDM_TYPE6_BIT9_PDS_INVALIDATE,
	SGX_TEST_VDM_TYPE6_BIT9_STEP_CLEARS,
	SGX_TEST_VDM_TYPE6_BIT9_BACKED_CLEARS,
	SGX_TEST_VDM_TYPE6_BIT9_BACKED_NO_INVALIDATE,
	SGX_TEST_VDM_TYPE6_BIT9_BACKED_MAPPED,
	SGX_TEST_VDM_TYPE6_BIT9_BACKED_INV0_ONLY,
	SGX_TEST_VDM_TYPE6_BIT9_BACKED_INV0_MAPPED,
	SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_INV0_MAPPED,
	SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_USE_INV,
	SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_USE_INV_ASYNC,
	SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_POST_EMIT,
};

static unsigned int sgx_exec_test;
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EXEC_TEST)
module_param_named(exec_test, sgx_exec_test, uint, 0600);
MODULE_PARM_DESC(exec_test, "GPU test at bind: 0=empty directory, 1=populated directory, "
		 "2=PDS read, 3=PDS setup, 4=PDS kick, 5=clock read, 6=auto gates, "
		 "7=forced gates, 8=USE base write, 9=reset then USE base write, "
		 "10=PDS fetch fault, 11=USE fetch fault, 12=PDS DMA fault, 13=PDS boundary fault, "
		 "14=PDS HALT, 15=PDS branch fault, 16=init 0xa00 then USE base write, "
		 "17=GDC reset read, 18=donor clocks then USE write, 19=donor clocks then USE read, "
		 "20=shader IRQ, 21=shader data load, 22=shader data fault, "
		 "23=shader data store, 24=shader store to read-only page, "
		 "25=vertex load, 26=vertex protected load, 27=EDM protected load, "
		 "28=shared command via KICK2, 29=shared command via revision 110 KICK, "
		 "30=two-slot command ring, 31=unmapped VDM stream fetch, "
		 "32=VDM terminate stream, 33=VDM state PDS fetch fault, "
		 "34=VDM vertex marker, 35=VDM vertex USE fetch fault, "
		 "36=VDM donor task-control USE fetch fault, "
		 "37=VDM index fetch fault, 38=VDM draw PDS fetch fault, "
		 "39=VDM vertex data load fault, 40=VDM alternate vertex data load fault, "
		 "41=VDM vertex shader without data load, 42=VDM slot 10 data load fault, "
		 "43=VDM slot 10 with donor PDS control, 44=VDM vertex PA load fault, "
		 "45=VDM vertex PA store marker, 46=VDM terminate PDS fetch fault, "
		 "47=VDM prefixed terminate PDS fetch fault, 48=VDM second state PDS fetch fault, "
		 "49=VDM repeated state PDS fetch fault, "
		 "50=VDM terminate fetch after repeated state, "
		 "51=VDM terminate fetch with neutral descriptor, 52=VDM terminate task, "
		 "53=VDM terminate USE fetch fault, 54=VDM terminate with state output, "
		 "55=VDM terminate pre-emit marker, 56=DPM TA free-list load, 57=VDM terminate with DPM free list");
#endif

static bool sgx_test_is_submit(unsigned int mode)
{
	return mode >= SGX_TEST_SUBMIT && mode <= SGX_TEST_COMMAND_RING;
}

static bool sgx_test_is_load(unsigned int mode)
{
	return mode == SGX_TEST_DATA_LOAD || mode == SGX_TEST_DATA_FAULT ||
	       (mode >= SGX_TEST_VERTEX_LOAD && mode <= SGX_TEST_EDM_PROTECTED) ||
	       sgx_test_is_submit(mode);
}

struct sgx_irq_test {
	void __iomem *regs;
	struct completion done;
	u32 status;
};

static irqreturn_t sgx_shader_irq(int irq, void *data)
{
	struct sgx_irq_test *test = data;
	u32 status = readl(test->regs + SGX_EVENT_STATUS);

	if (!(status & SGX_EVENT_SW))
		return IRQ_NONE;

	writel(SGX_EVENT_SW | SGX_EVENT_MASTER, test->regs + SGX_EVENT_HOST_CLEAR);
	readl(test->regs + SGX_EVENT_STATUS);
	test->status = status;
	complete(&test->done);
	return IRQ_HANDLED;
}

static int sgx_test_reset(struct device *dev, void __iomem *regs)
{
	const u32 required = SGX_SOFT_RESET_BIF | SGX_SOFT_RESET_PDS |
			     SGX_SOFT_RESET_USE;
	u32 asserted, bif_released, released;

	if (readl(regs + SGX_SOFT_RESET) ||
	    readl(regs + SGX_BIF_DIR_LIST_BASE0) ||
	    (readl(regs + SGX_BIF_MEM_REQ_STATUS) & SGX_BIF_MEM_REQ_READS))
		return -EBUSY;

	dev_warn(dev, "asserting SGX531 core-local reset\n");
	msleep(20);
	writel(SGX531_SOFT_RESET_ALL, regs + SGX_SOFT_RESET);
	asserted = readl(regs + SGX_SOFT_RESET);
	fsleep(100);
	writel(SGX531_SOFT_RESET_ALL & ~SGX_SOFT_RESET_BIF, regs + SGX_SOFT_RESET);
	bif_released = readl(regs + SGX_SOFT_RESET);
	fsleep(100);
	writel(0, regs + SGX_SOFT_RESET);
	released = readl(regs + SGX_SOFT_RESET);
	fsleep(100);

	dev_warn(dev, "SGX531 reset readback %#010x/%#010x/%#010x\n",
		 asserted, bif_released, released);
	if ((asserted & required) != required ||
	    (bif_released & required) != (required & ~SGX_SOFT_RESET_BIF) ||
	    released)
		return -EIO;

	return 0;
}

static int sgx_test_clock_gates(struct device *dev, void __iomem *regs,
				unsigned int mode)
{
	u32 saved = readl(regs + SGX_CLKGATECTL);
	u32 saved2 = readl(regs + SGX_CLKGATECTL2);
	u32 gate_mode = mode == SGX_TEST_CLOCK_AUTO ? SGX_CLKGATE_AUTO : SGX_CLKGATE_ON;
	bool write_base = mode >= SGX_TEST_USE_WRITE && mode != SGX_TEST_DONOR_USE_READ;
	bool donor_clocks = mode >= SGX_TEST_DONOR_CLOCKS;
	u32 gates, gates2, actual, actual2, saved_a00 = 0;
	bool restore_a00 = false;
	int ret = -EIO;

	if (write_base &&
	    (readl(regs + SGX_EVENT_PDS_ENABLE) ||
	     readl(regs + SGX_EVENT_HOST_ENABLE) || readl(regs + SGX_EVENT_TIMER)))
		return -EBUSY;

	gates = (saved & ~SGX_CLKGATECTL_PDS) |
		FIELD_PREP(SGX_CLKGATECTL_PDS, gate_mode);
	gates2 = (saved2 & ~SGX_CLKGATECTL2_USE0) |
		 FIELD_PREP(SGX_CLKGATECTL2_USE0, gate_mode);
	if (donor_clocks) {
		if (saved || saved2)
			return -EBUSY;
		gates = SGX531_DONOR_CLKGATECTL;
		gates2 = SGX531_DONOR_CLKGATECTL2;
	}

	writel(gates, regs + SGX_CLKGATECTL);
	writel(gates2, regs + SGX_CLKGATECTL2);
	actual = readl(regs + SGX_CLKGATECTL);
	actual2 = readl(regs + SGX_CLKGATECTL2);
	if (donor_clocks)
		dev_warn(dev, "donor clock profile readback %#010x/%#010x, status %#010x\n",
			 actual, actual2, readl(regs + SGX_CLKGATESTATUS));
	if ((actual == gates && actual2 == gates2) ||
	    (donor_clocks &&
	     (actual & SGX_CLKGATECTL_PDS) == (gates & SGX_CLKGATECTL_PDS) &&
	     (actual2 & SGX_CLKGATECTL2_USE0) == (gates2 & SGX_CLKGATECTL2_USE0))) {
		if (!donor_clocks && gate_mode == SGX_CLKGATE_ON)
			dev_warn(dev, "forced clock status %#010x\n",
				 readl(regs + SGX_CLKGATESTATUS));
		if (mode == SGX_TEST_RESET_USE_WRITE) {
			ret = sgx_test_reset(dev, regs);
			if (ret)
				goto restore_gates;
			ret = -EIO;
		}
		if (mode == SGX_TEST_INIT_A00) {
			dev_warn(dev, "reading SGX531 init register 0xa00\n");
			msleep(20);
			saved_a00 = readl(regs + SGX531_INIT_REG_A00);
			dev_warn(dev, "SGX531 init 0xa00 saved %#010x, writing donor value\n",
				 saved_a00);
			msleep(20);
			restore_a00 = true;
			writel(SGX531_INIT_A00_VALUE, regs + SGX531_INIT_REG_A00);
			actual = readl(regs + SGX531_INIT_REG_A00);
			dev_warn(dev, "SGX531 init 0xa00 readback %#010x\n", actual);
			if (actual != SGX531_INIT_A00_VALUE)
				goto restore_gates;
		}
		if (write_base) {
			dev_warn(dev, "writing USE code base 15 with events disabled\n");
			msleep(20);
			writel((SGX_TEST_USE_VA >> 8) | GENMASK(25, 24),
			       regs + SGX_USE_CODE_BASE15);
			/* Drain the write without reading the launch register. */
			actual = readl(regs + SGX_CORE_ID);
			if (FIELD_GET(SGX_CORE_ID_MODEL, actual) == MT8377_SGX_CORE_ID) {
				dev_warn(dev, "USE code base write drained\n");
				ret = 0;
			}
		} else {
			dev_warn(dev, "gates %#010x/%#010x, reading USE code base 15\n",
				 gates, gates2);
			msleep(20);
			dev_warn(dev, "USE code base 15 = %#010x\n",
				 readl(regs + SGX_USE_CODE_BASE15));
			ret = 0;
		}
	} else {
		dev_err(dev, "gates read %#010x/%#010x, expected %#010x/%#010x\n",
			actual, actual2, gates, gates2);
	}

restore_gates:
	if (restore_a00) {
		writel(saved_a00, regs + SGX531_INIT_REG_A00);
		if (readl(regs + SGX531_INIT_REG_A00) != saved_a00)
			ret = -EIO;
	}
	writel(saved2, regs + SGX_CLKGATECTL2);
	writel(saved, regs + SGX_CLKGATECTL);
	actual = readl(regs + SGX_CLKGATECTL);
	actual2 = readl(regs + SGX_CLKGATECTL2);
	if (actual != saved || actual2 != saved2)
		return dev_err_probe(dev, -EIO,
				     "clock restore read %#010x/%#010x, expected %#010x/%#010x\n",
				     actual, actual2, saved, saved2);

	return ret;
}

static void sgx_build_test_directory(void *memory, dma_addr_t addr, unsigned int mode)
{
	__le32 *pd = memory;
	__le32 *pds_pt = memory + SZ_4K;
	__le32 *use_pt = memory + 2 * SZ_4K;
	__le32 *pds = memory + 3 * SZ_4K;
	__le32 *use = memory + 4 * SZ_4K;

	pd[SGX_TEST_PDS_VA >> 22] = cpu_to_le32((addr + SZ_4K) | SGX_PTE_VALID);
	pds_pt[0] = cpu_to_le32((addr + 3 * SZ_4K) | SGX_PTE_VALID | SGX_PTE_READ_ONLY);

	if (mode == SGX_TEST_PDS_BOUNDARY)
		return;

	if (mode == SGX_TEST_PDS_HALT_CONTROL || mode == SGX_TEST_PDS_BRANCH_FAULT) {
		unsigned int instruction = SZ_4K / sizeof(*pds) - 4;

		pds[instruction] = cpu_to_le32(mode == SGX_TEST_PDS_HALT_CONTROL ?
					      SGX_TEST_PDS_HALT : SGX_TEST_PDS_BRANCH);
		pds[instruction + 1] = cpu_to_le32(SGX_TEST_PDS_HALT);
		return;
	}

	pds[0] = cpu_to_le32(BIT(21) | 15);	/* EDM entry at code base 15 */
	pds[1] = cpu_to_le32(BIT(26));
	pds[2] = cpu_to_le32(1);
	pds[4] = cpu_to_le32(0x07000305);	/* DOUTU ds0[0:1], ds1[0] */
	pds[5] = cpu_to_le32(SGX_TEST_PDS_HALT);

	if (mode == SGX_TEST_PDS_DMA_FAULT) {
		pds[0] = cpu_to_le32(SGX_TEST_USE_VA);
		/* SGX531 SrvInit attribute-DMA control, with a test source VA. */
		pds[1] = cpu_to_le32(0x01e0001f);
		pds[2] = 0;
		pds[4] = cpu_to_le32(0x07000203);	/* DOUTD ds0[0:1] */
		return;
	}

	if (mode == SGX_TEST_USE_FAULT)
		return;

	pd[SGX_TEST_USE_VA >> 22] = cpu_to_le32((addr + 2 * SZ_4K) | SGX_PTE_VALID);
	use_pt[0] = cpu_to_le32((addr + 4 * SZ_4K) | SGX_PTE_VALID | SGX_PTE_READ_ONLY);

	if (mode == SGX_TEST_DATA_STORE || mode == SGX_TEST_READ_ONLY_STORE) {
		__le32 *data = memory + 5 * SZ_4K;
		u32 access = mode == SGX_TEST_READ_ONLY_STORE ? SGX_PTE_READ_ONLY : 0;

		data[0] = cpu_to_le32(SGX_TEST_DATA_INITIAL);
		use_pt[1] = cpu_to_le32((addr + 5 * SZ_4K) | SGX_PTE_VALID | access);
		use[0] = cpu_to_le32((5 << 21) | (SGX_TEST_DATA_VA & GENMASK(20, 0)));
		use[1] = cpu_to_le32(0xfc200000 | (((SGX_TEST_DATA_VA >> 21) & 0x1f) << 4) |
				     ((SGX_TEST_DATA_VA >> 26) << 12));
		use[2] = cpu_to_le32((4 << 21) | SGX_TEST_DATA_MARKER); /* limm r4, #0x6b4 */
		use[3] = cpu_to_le32(0xfc200000);
		use[4] = cpu_to_le32(0x80014004); /* st.a.d r5, #0, r4 [moe] */
		use[5] = cpu_to_le32(0xf0220000);
		use[6] = 0; /* idf */
		use[7] = cpu_to_le32(0xf8200000);
		use[8] = 0; /* wdf */
		use[9] = cpu_to_le32(0xf9200000);
		use += 10;
	}

	use[0] = cpu_to_le32((5 << 21) | SGX_TEST_MARKER);	/* limm r5, #marker */
	use[1] = cpu_to_le32(0xfc200000);
	if (sgx_test_is_load(mode)) {
		if (mode == SGX_TEST_COMMAND_RING) {
			__le32 *data = memory + 5 * SZ_4K;
			__le32 *first = data + SGX_TEST_RING_FIRST / sizeof(*data);
			__le32 *second = first + SGX_TEST_RING_STRIDE / sizeof(*data);

			data[0] = cpu_to_le32(SGX_TEST_DATA_VA + SGX_TEST_RING_FIRST);
			first[1] = cpu_to_le32(SGX_TEST_DATA_VA + SGX_TEST_RING_FIRST +
					       SGX_TEST_RING_STRIDE);
			second[1] = data[0];
			use_pt[1] = cpu_to_le32((addr + 5 * SZ_4K) | SGX_PTE_VALID);
		} else if (mode == SGX_TEST_DATA_LOAD || sgx_test_is_submit(mode)) {
			__le32 *data = memory + 5 * SZ_4K;

			if (mode == SGX_TEST_DATA_LOAD)
				data[0] = cpu_to_le32(SGX_TEST_DATA_MARKER);
			use_pt[1] = cpu_to_le32((addr + 5 * SZ_4K) |
					       SGX_PTE_VALID | SGX_PTE_READ_ONLY);
		}
		if (mode >= SGX_TEST_VERTEX_LOAD && mode <= SGX_TEST_EDM_PROTECTED) {
			__le32 *data = memory + 5 * SZ_4K;
			u32 access = mode == SGX_TEST_VERTEX_LOAD ? 0 : SGX_PTE_EDM_PROTECT;

			data[0] = cpu_to_le32(SGX_TEST_DATA_MARKER);
			use_pt[1] = cpu_to_le32((addr + 5 * SZ_4K) |
					       SGX_PTE_VALID | SGX_PTE_READ_ONLY | access);
		}
		use[0] = cpu_to_le32((5 << 21) | (SGX_TEST_DATA_VA & GENMASK(20, 0)));
		use[1] = cpu_to_le32(0xfc200000 | (((SGX_TEST_DATA_VA >> 21) & 0x1f) << 4) |
				     ((SGX_TEST_DATA_VA >> 26) << 12));
		use[2] = cpu_to_le32(0xa0a14000); /* ld.a.d r5, r5, #0 [moe] */
		use[3] = cpu_to_le32(0xe8230000);
		use[4] = 0; /* wdf */
		use[5] = cpu_to_le32(0xf9200000);
		use += 4;
	}
	if (mode == SGX_TEST_COMMAND_RING) {
		use -= 4;
		/* r4 = shared control VA, r5 = consumer pointer. */
		use[0] = cpu_to_le32((4 << 21) | (SGX_TEST_DATA_VA & GENMASK(20, 0)));
		use[2] = cpu_to_le32(0xa0a10000); /* ld.a.d r5, r4, #0 [moe] */
		use[6] = cpu_to_le32(0xa0c14000); /* ld.a.d r6, r5, #0 [moe] */
		use[7] = cpu_to_le32(0xe8230000);
		use[8] = 0; /* wdf */
		use[9] = cpu_to_le32(0xf9200000);
		use[10] = cpu_to_le32(0xa0a14080); /* ld.a.d r5, r5, #1 [moe] */
		use[11] = cpu_to_le32(0xe8230000);
		use[12] = 0; /* wdf */
		use[13] = cpu_to_le32(0xf9200000);
		use[14] = cpu_to_le32(0x80010005); /* st.a.d r4, #0, r5 [moe] */
		use[15] = cpu_to_le32(0xf0220000);
		use[16] = 0; /* idf */
		use[17] = cpu_to_le32(0xf8200000);
		use[18] = 0; /* wdf */
		use[19] = cpu_to_le32(0xf9200000);
		use += 18;
	}
	/* str #0x2b3, r6 (ring) or r5 (other tests), to EVENT_TIMER. */
	use[2] = cpu_to_le32(mode == SGX_TEST_COMMAND_RING ? 0x20014333 : 0x200142b3);
	use[3] = cpu_to_le32(0xfe290000);
	if (mode == SGX_TEST_SHADER_IRQ || sgx_test_is_load(mode) ||
	    mode == SGX_TEST_DATA_STORE || mode == SGX_TEST_READ_ONLY_STORE) {
		use[4] = cpu_to_le32((5 << 21) | SGX_EVENT_SW); /* limm r5, #0x4000 */
		use[5] = cpu_to_le32(0xfc200000);
		use[6] = cpu_to_le32(0x200002cb); /* str #0x4b, r5 (EVENT_STATUS) */
		use[7] = cpu_to_le32(0xfe290000);
		use += 4;
	}
	use[4] = 0;				/* nop [end] */
	use[5] = cpu_to_le32(0xf8040140);
}

/*
 * A single in-flight command in coherent memory. The kernel owns the
 * payload and the translated USE program echoes it before raising SW_EVENT.
 */
static int sgx_test_submit(void __iomem *regs, struct sgx_irq_test *test,
			   __le32 *command, u32 doorbell, u32 value, u32 *marker,
			   unsigned int slot)
{
	int ret = 0;

	reinit_completion(&test->done);
	writel(SGX_EVENT_SW | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_CLEAR);
	writel(SGX_EVENT_SW | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_ENABLE);
	if (command) {
		WRITE_ONCE(command[slot / sizeof(*command)], cpu_to_le32(value));
		if (doorbell == SGX_EVENT_KICK) {
			__le32 *kicker = command + SGX_TEST_KICKER_OFFSET / sizeof(*command);

			WRITE_ONCE(*kicker, cpu_to_le32(le32_to_cpu(READ_ONCE(*kicker)) + 1));
		}
		dma_wmb();
	}
	writel(0x2204f00f, regs + SGX_EVENT_PDS_ENABLE);
	writel(1, regs + doorbell);

	if (!wait_for_completion_timeout(&test->done, msecs_to_jiffies(100)))
		ret = -ETIMEDOUT;
	writel(0, regs + SGX_EVENT_HOST_ENABLE);
	*marker = readl(regs + SGX_EVENT_TIMER);
	if (!ret && (*marker != value || (readl(regs + SGX_EVENT_STATUS) & SGX_EVENT_SW)))
		ret = -EIO;
	writel(SGX_EVENT_SW | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_CLEAR);

	return ret;
}

static int sgx_test_ring_head(struct device *dev, __le32 *command, u32 expected)
{
	u32 head;

	dma_rmb();
	head = le32_to_cpu(READ_ONCE(*command));
	dev_info(dev, "shader ring consumer %#x, expected %#x\n", head, expected);
	return head == expected ? 0 : -EIO;
}

static int sgx_test_exec(struct device *dev, void __iomem *regs, unsigned int mode,
			 bool *stopped, struct sgx_irq_test *irq_test,
			 __le32 *command)
{
	u32 pds_offset = mode == SGX_TEST_PDS_BOUNDARY ? SZ_4K - SGX_TEST_PDS_DATA_SIZE :
			 (mode == SGX_TEST_PDS_HALT_CONTROL || mode == SGX_TEST_PDS_BRANCH_FAULT) ?
			 SZ_4K - 2 * SGX_TEST_PDS_DATA_SIZE : 0;
	const struct {
		u32 offset;
		u32 value;
	} setup[] = {
		{ SGX_PDS_EXEC_BASE, SGX_TEST_PDS_VA },
		{ SGX_EVENT_PDS_BASE, pds_offset },
		{ SGX_EVENT_PDS_ROWS, 1 },
		{ SGX_EVENT_PDS_CONFIG, 0x13c01 },
		{ SGX_EVENT_PDS_CONTROL, SGX531_EVENT_PDS_CONTROL_INIT },
	};
	const u32 stop = SGX_SOFT_RESET_USE | SGX_SOFT_RESET_PDS;
	bool expect_fault = mode >= SGX_TEST_PDS_FAULT && mode <= SGX_TEST_PDS_BRANCH_FAULT;
	bool data_fault = mode == SGX_TEST_DATA_FAULT || mode == SGX_TEST_READ_ONLY_STORE ||
			  mode == SGX_TEST_VERTEX_PROTECTED;
	u32 expected_marker = sgx_test_is_load(mode) ? SGX_TEST_DATA_MARKER : SGX_TEST_MARKER;
	u32 expected_fault_addr = mode == SGX_TEST_PDS_FAULT ? SGX_TEST_PDS_VA :
				  mode == SGX_TEST_PDS_DMA_FAULT ? SGX_TEST_USE_VA :
				  mode >= SGX_TEST_PDS_BOUNDARY ? SGX_TEST_PDS_VA + SZ_4K : 0;
	u32 saved_gate = 0, saved_gate2 = 0, gate, gate2;
	u32 saved[ARRAY_SIZE(setup)], reset, marker, fault, status;
	u32 saved_kicker = 0;
	bool restore_kicker = false;
	unsigned int i;
	int ret = 0;

	if (mode == SGX_TEST_PDS_READ) {
		/* Slot 15 is already known to stall CPU accesses on this core. */
		for (i = 0; i < ARRAY_SIZE(setup); i++) {
			dev_warn(dev, "reading PDS setup register %#x\n", setup[i].offset);
			/* Give the USB console time to send the breadcrumb. */
			msleep(20);
			dev_warn(dev, "PDS setup register %#x = %#x\n",
				 setup[i].offset, readl(regs + setup[i].offset));
		}
		msleep(20);
		dev_warn(dev, "reading USE code base 0\n");
		msleep(20);
		dev_warn(dev, "USE code base 0 = %#010x\n",
			 readl(regs + SGX_USE_CODE_BASE0));
		return 0;
	}

	reset = readl(regs + SGX_SOFT_RESET);
	if (reset || readl(regs + SGX_EVENT_TIMER))
		return -EBUSY;

	saved_gate = readl(regs + SGX_CLKGATECTL);
	saved_gate2 = readl(regs + SGX_CLKGATECTL2);
	i = 0;
	if (expect_fault) {
		if (readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT)
			return -EBUSY;
		gate = (saved_gate & ~SGX_CLKGATECTL_PDS) |
		       FIELD_PREP(SGX_CLKGATECTL_PDS, SGX_CLKGATE_ON);
		gate2 = (saved_gate2 & ~SGX_CLKGATECTL2_USE0) |
			FIELD_PREP(SGX_CLKGATECTL2_USE0, SGX_CLKGATE_ON);
		writel(gate, regs + SGX_CLKGATECTL);
		writel(gate2, regs + SGX_CLKGATECTL2);
		if (readl(regs + SGX_CLKGATECTL) != gate ||
		    readl(regs + SGX_CLKGATECTL2) != gate2) {
			ret = -EIO;
			goto restore_setup;
		}
	} else {
		if (saved_gate || saved_gate2)
			return -EBUSY;
		writel(SGX531_DONOR_CLKGATECTL, regs + SGX_CLKGATECTL);
		writel(SGX531_DONOR_CLKGATECTL2, regs + SGX_CLKGATECTL2);
		if (readl(regs + SGX_CLKGATECTL) != SGX531_DONOR_CLKGATECTL ||
		    readl(regs + SGX_CLKGATECTL2) != SGX531_DONOR_CLKGATECTL2_READBACK) {
			ret = -EIO;
			goto restore_setup;
		}
		dev_warn(dev, "programming USE slot 15 with donor clocks\n");
		msleep(20);
		writel((SGX_TEST_USE_VA >> 8) |
		       (mode == SGX_TEST_VERTEX_LOAD || mode == SGX_TEST_VERTEX_PROTECTED ?
			BIT(24) : GENMASK(25, 24)), regs + SGX_USE_CODE_BASE15);
		if (FIELD_GET(SGX_CORE_ID_MODEL, readl(regs + SGX_CORE_ID)) != MT8377_SGX_CORE_ID) {
			ret = -EIO;
			goto restore_setup;
		}
	}

	for (i = 0; i < ARRAY_SIZE(setup); i++) {
		saved[i] = readl(regs + setup[i].offset);
		writel(setup[i].value, regs + setup[i].offset);
	}

	for (unsigned int reg = 0; reg < ARRAY_SIZE(setup); reg++) {
		u32 value = readl(regs + setup[reg].offset);

		if (value != setup[reg].value) {
			ret = dev_err_probe(dev, -EIO,
					    "PDS setup register %#x read %#x, expected %#x\n",
					    setup[reg].offset, value, setup[reg].value);
			goto restore_setup;
		}
	}
	if (mode != SGX_TEST_PDS_KICK && !expect_fault && !data_fault && !irq_test)
		goto restore_setup;

	if (mode >= SGX_TEST_SUBMIT_REV110) {
		dev_info(dev, "configuring shared event kicker at %#x\n",
			 SGX_TEST_DATA_VA + SGX_TEST_KICKER_OFFSET);
		msleep(20);
		saved_kicker = readl(regs + SGX_EVENT_KICKER);
		restore_kicker = true;
		writel(SGX_TEST_DATA_VA + SGX_TEST_KICKER_OFFSET, regs + SGX_EVENT_KICKER);
		if (readl(regs + SGX_EVENT_KICKER) != SGX_TEST_DATA_VA + SGX_TEST_KICKER_OFFSET) {
			ret = -EIO;
			goto restore_setup;
		}
	}

	dev_warn(dev, "kicking PDS with test VA %#x\n", SGX_TEST_PDS_VA + pds_offset);
	msleep(20);
	*stopped = false;
	if (irq_test) {
		bool ring = mode == SGX_TEST_COMMAND_RING;
		u32 doorbell = mode >= SGX_TEST_SUBMIT_REV110 ? SGX_EVENT_KICK : SGX_EVENT_KICK2;
		unsigned int slot = ring ? SGX_TEST_RING_FIRST : 0;

		ret = sgx_test_submit(regs, irq_test, command, doorbell, expected_marker, &marker, slot);
		dev_info(dev, "shader IRQ seen %#010x, pending %#010x, marker %#x\n",
			 ret ? 0 : irq_test->status, readl(regs + SGX_EVENT_STATUS), marker);
		if (!ret && ring) {
			slot += SGX_TEST_RING_STRIDE;
			ret = sgx_test_ring_head(dev, command, SGX_TEST_DATA_VA + slot);
		}
		if (!ret && command) {
			ret = sgx_test_submit(regs, irq_test, command, doorbell, SGX_TEST_MARKER, &marker, slot);
			if (!ret && ring)
				ret = sgx_test_ring_head(dev, command, SGX_TEST_DATA_VA + SGX_TEST_RING_FIRST);
			dev_info(dev, "second shared command marker %#x, result %d\n", marker, ret);
		}
	} else {
		writel(0x2204f00f, regs + SGX_EVENT_PDS_ENABLE);
		writel(1, regs + SGX_EVENT_KICK2);
		if (expect_fault || data_fault)
			ret = readl_poll_timeout(regs + SGX_BIF_INT_STATUS, status,
						 status & SGX_BIF_INT_FAULT, 10, 10000);
		else
			ret = readl_poll_timeout(regs + SGX_EVENT_TIMER, marker,
						 marker == SGX_TEST_MARKER, 10, 10000);
	}
	fault = readl(regs + SGX_BIF_FAULT);
	status = readl(regs + SGX_BIF_INT_STATUS);
	if (mode == SGX_TEST_VERTEX_PROTECTED)
		dev_info(dev, "protected vertex load: marker %#x, event %#010x\n",
			 readl(regs + SGX_EVENT_TIMER), readl(regs + SGX_EVENT_STATUS));

	writel(0, regs + SGX_EVENT_PDS_ENABLE);
	writel(stop, regs + SGX_SOFT_RESET);
	if ((readl(regs + SGX_SOFT_RESET) & stop) != stop ||
	    readl(regs + SGX_EVENT_PDS_ENABLE))
		return -EIO;

	writel(0, regs + SGX_EVENT_TIMER);
	/* A local stop does not prove that downstream writes have retired. */
	*stopped = true;
	if (expect_fault || data_fault) {
		if (status & SGX_BIF_INT_FAULT) {
			writel(SGX_BIF_CTRL_PAUSE, regs + SGX_BIF_CTRL);
			writel(SGX_BIF_CTRL_PAUSE | SGX_BIF_CTRL_CLEAR_FAULT,
			       regs + SGX_BIF_CTRL);
			writel(0, regs + SGX_BIF_CTRL);
			if (readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT)
				ret = -EIO;
		}
		if (mode == SGX_TEST_PDS_HALT_CONTROL) {
			if (ret == -ETIMEDOUT && !(status & SGX_BIF_INT_FAULT))
				ret = 0;
			else
				ret = -EIO;
		} else if ((fault & SGX_BIF_FAULT_ADDR) !=
			   (data_fault ? SGX_TEST_DATA_VA : expected_fault_addr))
			ret = ret ?: -EIO;
		if (mode == SGX_TEST_READ_ONLY_STORE && (status & SGX_BIF_INT_READ_FAULT))
			ret = -EIO;
		if (mode == SGX_TEST_VERTEX_PROTECTED && !(status & SGX_BIF_INT_READ_FAULT))
			ret = -EIO;
		if (data_fault)
			writel(SGX_EVENT_SW | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_CLEAR);
		dev_info(dev, "GPU fault test %u: BIF status %#x, fault %#x, result %d\n",
			 mode, status, fault, ret);
	} else if (ret || (status & SGX_BIF_INT_FAULT))
		ret = dev_err_probe(dev, ret ?: -EIO,
				    "GPU task marker %#x, BIF status %#x, fault %#x\n",
				    marker, status, fault);
	else
		dev_info(dev, "translated GPU task wrote marker %#x\n", marker);

restore_setup:
	if (restore_kicker)
		writel(saved_kicker, regs + SGX_EVENT_KICKER);
	while (i) {
		i--;
		writel(saved[i], regs + setup[i].offset);
	}
	writel(saved_gate2, regs + SGX_CLKGATECTL2);
	writel(saved_gate, regs + SGX_CLKGATECTL);
	return ret;
}

struct sgx_test_root {
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

struct sgx_device {
	struct clk *clk;
	struct clk_bulk_data cache_clks[2];
	struct reset_control *rst;
	void __iomem *regs;
	void __iomem *gdc;
	struct sgx_test_root *root;
	struct mutex clk_lock;
	bool enabled;
	bool identified;
	bool isolated;
	bool clk_fault;
#ifdef CONFIG_DRM_POWERVR_SGX_EVENT_KUNIT_TEST
	atomic64_t event_request;
	u32 cache_vetoes;
	bool reject_restart;
	unsigned long rejected_rate;
	struct sgx_load load;
#endif
};

static int sgx_bif_set_directory(struct device *dev, void __iomem *regs,
				 struct sgx_test_root *root, u32 ctrl)
{
	struct sgx_device *sgx = dev_get_drvdata(dev);
	u32 base = root ? lower_32_bits(root->dma) : 0;
	u32 status;
	int ret;

	ret = readl_poll_timeout(regs + SGX_BIF_MEM_REQ_STATUS, status,
				 !(status & SGX_BIF_MEM_REQ_READS), 5, 1000);
	if (ret)
		return ret;

	/*
	 * Publish ownership before the first write that could make the
	 * allocation visible. Even a failed readback cannot undo that write.
	 * Only the empty-directory test ever switches back to bypass.
	 */
	if (root)
		WRITE_ONCE(sgx->root, root);
	else
		writel(ctrl, regs + SGX_BIF_CTRL);
	writel(base, regs + SGX_BIF_DIR_LIST_BASE0);
	writel(ctrl | SGX_BIF_CTRL_INVAL, regs + SGX_BIF_CTRL);
	writel(ctrl, regs + SGX_BIF_CTRL);

	ret = readl_poll_timeout(regs + SGX_BIF_MEM_REQ_STATUS, status,
				 !(status & SGX_BIF_MEM_REQ_READS), 5, 1000);
	if (ret)
		return ret;

	if (readl(regs + SGX_BIF_DIR_LIST_BASE0) != base ||
	    readl(regs + SGX_BIF_CTRL) != ctrl)
		return -EIO;

	return 0;
}

/*
 * An unmapped stream must fault at the VDM fetch. Check the donor's
 * pre-kick clears before testing whether a bare TERMINATE finishes TA.
 */
static const u32 sgx_dpm_probe_regs[] = {
	SGX_BIF_TA_REQ_BASE, SGX_DPM_TA_PAGE_TABLE, SGX_DPM_TA_FREE_LIST,
	SGX_DPM_TA_FREE_LIMIT, SGX_DPM_TA_ALLOCATED,
};

static void sgx_dpm_probe_setup(void __iomem *regs, u32 base, u32 *saved)
{
	const u32 values[] = {
		base, base + SGX_TEST_DPM_PAGES * SZ_4K,
		(SGX_TEST_DPM_PAGES - 1) << 16, (SGX_TEST_DPM_PAGES - 2) << 16, 0,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sgx_dpm_probe_regs); i++) {
		saved[i] = readl(regs + sgx_dpm_probe_regs[i]);
		writel(values[i], regs + sgx_dpm_probe_regs[i]);
	}
}

static void sgx_dpm_probe_restore(void __iomem *regs, const u32 *saved)
{
	unsigned int i = ARRAY_SIZE(sgx_dpm_probe_regs);

	while (i) {
		i--;
		writel(saved[i], regs + sgx_dpm_probe_regs[i]);
	}
}

/* A110 single-sample 16x16 target, with four tiles per macrotile axis. */
static const struct {
	u32 reg;
	u32 value;
} sgx_test_ta_layout[] = {
	{ 0x204, 0 },
	{ 0x208, (4 << 22) | (4 << 12) | 4 },
	{ 0x20c, (4 << 22) | (4 << 12) | 4 },
	{ 0x210, 0 },
	{ 0x214, 16 },
	{ 0x240, 0x358637bd },
	{ 0x244, 0x358637bd },
	{ 0x248, (15 << 12) | 15 },
};

/* A110 render-target entry offsets 0x28, 0x2c and 0x30, respectively. */
static const u32 sgx531_context_base_regs[] = { 0x62c, 0x634, 0x234 };

static int sgx_test_ta_step_clears(struct device *dev, void __iomem *regs)
{
	static const struct {
		u32 reg;
		u32 command;
		u32 event;
	} steps[] = {
		{ SGX_DPM_STATE_TASK, SGX_DPM_TASK_CLEAR, SGX_EVENT_DPM_STATE_CLEAR },
		{ SGX_DPM_CONTROL_TASK, SGX_DPM_TASK_CLEAR, SGX_EVENT_DPM_CONTROL_CLEAR },
		{ SGX_OTPM_INVALIDATE, 1, SGX_EVENT_OTPM_INV },
	};
	u32 event, status;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		status = readl(regs + SGX_BIF_INT_STATUS);
		if (status & SGX_BIF_INT_FAULT) {
			dev_info(dev, "TA fault before clear register %#x: BIF status %#x\n",
				 steps[i].reg, status);
			return -EIO;
		}
		writel(steps[i].command, regs + steps[i].reg);
		ret = read_poll_timeout(readl, event,
					event & steps[i].event ||
					readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT,
					10, 10000, false, regs + SGX_EVENT_STATUS);
		status = readl(regs + SGX_BIF_INT_STATUS);
		if (status & SGX_BIF_INT_FAULT)
			ret = -EIO;
		dev_info(dev, "TA clear register %#x: event %#x, BIF status %#x, result %d\n",
			 steps[i].reg, event, status, ret);
		if (ret)
			return ret;
	}

	return 0;
}

static int sgx_test_vdm(struct device *dev, void __iomem *regs, unsigned int mode,
			bool *stopped, __le32 *scratch)
{
	const u32 clear_events = SGX_EVENT_DPM_STATE_CLEAR |
				 SGX_EVENT_DPM_CONTROL_CLEAR | SGX_EVENT_OTPM_INV;
	u32 stop = SGX_SOFT_RESET_TA | SGX_SOFT_RESET_VDM;
	bool execute = mode == SGX_TEST_VDM_STATE_EXEC || mode == SGX_TEST_VDM_VERTEX_PA_STORE;
	bool no_load = mode == SGX_TEST_VDM_VERTEX_NO_LOAD;
	bool donor_control = mode >= SGX_TEST_VDM_VERTEX_CONTROL_LOAD &&
			     mode <= SGX_TEST_VDM_VERTEX_PA_STORE;
	bool fresh_render = mode >= SGX_TEST_VDM_TERM_FRESH_RENDER;
	bool term_te_control = mode == SGX_TEST_VDM_TERM_WITH_TE_CONTROL || fresh_render;
	bool term_context = mode == SGX_TEST_VDM_TERM_WITH_CONTEXT || term_te_control;
	bool term_layout = mode == SGX_TEST_VDM_TERM_WITH_LAYOUT || term_context;
	bool term_target = mode == SGX_TEST_VDM_TERM_WITH_TARGET || term_layout;
	bool term_dpm = mode == SGX_TEST_VDM_TERM_WITH_DPM || term_target;
	bool term_marker = mode == SGX_TEST_VDM_TERM_MARKER || term_dpm;
	bool term_exec = mode == SGX_TEST_VDM_TERM_EXEC || mode == SGX_TEST_VDM_TERM_OUTPUT ||
			 term_marker;
	bool term_use_fault = mode == SGX_TEST_VDM_TERM_USE_FAULT;
	bool second_state = mode == SGX_TEST_VDM_SECOND_STATE_FAULT ||
			    mode == SGX_TEST_VDM_REPEAT_STATE_FAULT;
	bool term_prefix = mode == SGX_TEST_VDM_TERMINATE_PREFIX_FAULT ||
			   mode == SGX_TEST_VDM_REPEAT_TERM_FAULT ||
			   mode == SGX_TEST_VDM_TERM_NEUTRAL_FAULT || term_exec || term_use_fault || second_state;
	bool terminate_pds = mode == SGX_TEST_VDM_TERMINATE_PDS_FAULT || term_prefix;
	bool load_fault = mode >= SGX_TEST_VDM_VERTEX_LOAD_FAULT && !no_load && !execute && !terminate_pds;
	bool use_fault = mode == SGX_TEST_VDM_USE_FAULT || mode == SGX_TEST_VDM_TASKCTL_FAULT;
	bool draw_pds = mode == SGX_TEST_VDM_DRAW_PDS_FAULT;
	bool indexed = mode == SGX_TEST_VDM_INDEX_FAULT || draw_pds;
	bool state = mode == SGX_TEST_VDM_STATE_FAULT || execute || load_fault ||
		     no_load || use_fault || terminate_pds;
	bool mapped = mode != SGX_TEST_VDM_FETCH;
	const char *name = term_use_fault ? "terminate USE fetch" : term_exec ? "terminate task" : second_state ? "second state PDS fetch" : terminate_pds ? "terminate PDS fetch" : execute ? "vertex task" : no_load ? "vertex no-load control" :
			   load_fault ? "vertex data load" :
			   use_fault ? "vertex USE fetch" :
			   draw_pds ? "draw PDS fetch" : indexed ? "index fetch" :
			   state ? "state PDS fetch" :
			   mapped ? "terminate" : "fetch";
	u32 expected_fault = term_use_fault ? SGX_TEST_DATA_VA : load_fault ? SGX_TEST_DATA_VA +
			     (mode == SGX_TEST_VDM_VERTEX_LOAD_ALT_FAULT ? SZ_4K : 0) :
			     use_fault ? SGX_TEST_USE_VA :
			     SGX_TEST_PDS_VA + (mode == SGX_TEST_VDM_INDEX_FAULT ? 2 * SZ_4K :
					   state || draw_pds ? SZ_4K : 0);
	u32 stream, gate, gate2, status, fault, event;
	u32 surface_saved = 0;
	u32 backing_saved[ARRAY_SIZE(sgx531_context_base_regs)];
	unsigned int backing_count = 0;
	u32 pds_base = 0;
	u32 pds_control = 0;
	u32 marker = 0;
	bool kicked = false;
	bool use_inv_pending = false;
	bool restore_pds_control = false, restore_dpm = false;
	u32 dpm_saved[ARRAY_SIZE(sgx_dpm_probe_regs)];
	u32 dpm_event;
	u32 region_saved = 0, tail_saved = 0;
	bool restore_target = false;
	u32 layout_saved[ARRAY_SIZE(sgx_test_ta_layout)];
	unsigned int layout_count = 0;
	u32 context_saved = 0;
	bool restore_context = false;
	u32 te_control_saved = 0;
	u32 render_state_saved = 0;
	int ret;

	if (readl(regs + SGX_SOFT_RESET) ||
	    readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT ||
	    readl(regs + SGX_EVENT_STATUS) &
	    (SGX_EVENT_TA_FINISHED | (mapped ? clear_events : 0)))
		return -EBUSY;

	gate = readl(regs + SGX_CLKGATECTL);
	gate2 = readl(regs + SGX_CLKGATECTL2);
	writel(SGX531_DONOR_CLKGATECTL, regs + SGX_CLKGATECTL);
	writel(SGX531_DONOR_CLKGATECTL2, regs + SGX_CLKGATECTL2);
	if (readl(regs + SGX_CLKGATECTL) != SGX531_DONOR_CLKGATECTL ||
	    readl(regs + SGX_CLKGATECTL2) != SGX531_DONOR_CLKGATECTL2_READBACK) {
		ret = -EIO;
		goto restore_clocks;
	}

	stream = readl(regs + SGX_VDM_STREAM_BASE);
	if (state || indexed) {
		pds_base = readl(regs + SGX_PDS_EXEC_BASE);
		writel(SGX_TEST_PDS_VA, regs + SGX_PDS_EXEC_BASE);
		if (readl(regs + SGX_PDS_EXEC_BASE) != SGX_TEST_PDS_VA) {
			ret = -EIO;
			goto restore_stream;
		}
		stop |= SGX_SOFT_RESET_PDS;
	}
	writel(SGX_TEST_PDS_VA, regs + SGX_VDM_STREAM_BASE);
	if (readl(regs + SGX_VDM_STREAM_BASE) != SGX_TEST_PDS_VA) {
		ret = -EIO;
		goto restore_stream;
	}
	if (donor_control) {
		pds_control = readl(regs + SGX_EVENT_PDS_CONTROL);
		restore_pds_control = true;
		writel(SGX531_EVENT_PDS_CONTROL_INIT, regs + SGX_EVENT_PDS_CONTROL);
		if (readl(regs + SGX_EVENT_PDS_CONTROL) != SGX531_EVENT_PDS_CONTROL_INIT) {
			ret = -EIO;
			goto restore_stream;
		}
	}
	if (execute || load_fault || no_load || use_fault || term_prefix) {
		stop |= SGX_SOFT_RESET_USE | SGX_SOFT_RESET_MTE;
		/* Skip code-base readback, which can stall this core. */
		if (mode >= SGX_TEST_VDM_VERTEX_SLOT10_LOAD)
			writel(SGX_TEST_USE_VA >> 8, regs + SGX_USE_CODE_BASE10);
		else
			writel((SGX_TEST_USE_VA >> 8) | BIT(24), regs + SGX_USE_CODE_BASE15);
	}
	*stopped = false;
	if (mapped) {
		stop |= SGX_SOFT_RESET_DPM | SGX_SOFT_RESET_TE;

		if (mode >= SGX_TEST_VDM_TYPE6_BIT9_PDS_INVALIDATE &&
		    mode != SGX_TEST_VDM_TYPE6_BIT9_BACKED_NO_INVALIDATE) {
			/* A110 tests TA command flag bit 5 before this invalidate. */
			if (readl(regs + SGX531_CACHE_INV_STATUS) & SGX531_PDS_INV_TA_DONE) {
				ret = -EBUSY;
				goto stop_ta;
			}
			writel(1, regs + SGX531_PDS_INV0);
			/* Reproduce the donor event only in the earlier diagnostic modes. */
			if (mode < SGX_TEST_VDM_TYPE6_BIT9_BACKED_INV0_ONLY)
				writel(1, regs + SGX531_EVENT_KICK3);
			ret = readl_poll_timeout(regs + SGX531_CACHE_INV_STATUS, event,
						 event & SGX531_PDS_INV_TA_DONE, 10, 10000);
			status = readl(regs + SGX_BIF_INT_STATUS);
			if (event & SGX531_PDS_INV_TA_DONE)
				writel(SGX531_PDS_INV_TA_DONE, regs + SGX531_CACHE_INV_CLEAR);
			if (status & SGX_BIF_INT_FAULT)
				ret = -EIO;
			dev_info(dev, "TA PDS invalidate: status %#x, BIF status %#x, result %d\n",
				 event, status, ret);
			if (ret)
				goto stop_ta;
		}

		if (mode == SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_USE_INV ||
		    mode == SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_USE_INV_ASYNC) {
			if (readl(regs + SGX531_CACHE_INV_STATUS) & SGX531_USE_INV_DONE) {
				ret = -EBUSY;
				goto stop_ta;
			}
			writel(1, regs + SGX531_USE_INV);
			use_inv_pending = true;
		}
		if (mode == SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_USE_INV) {
			ret = readl_poll_timeout(regs + SGX531_CACHE_INV_STATUS, event,
						 event & SGX531_USE_INV_DONE, 10, 10000);
			status = readl(regs + SGX_BIF_INT_STATUS);
			if (event & SGX531_USE_INV_DONE) {
				writel(SGX531_USE_INV_DONE, regs + SGX531_CACHE_INV_CLEAR);
				use_inv_pending = false;
			}
			if (status & SGX_BIF_INT_FAULT)
				ret = -EIO;
			dev_info(dev, "TA USE invalidate: status %#x, BIF status %#x, result %d\n",
				 event, status, ret);
			if (ret)
				goto stop_ta;
		}

		if (term_context) {
			context_saved = readl(regs + SGX_DPM_CONTEXT_ID);
			restore_context = true;
			writel(context_saved & ~SGX_DPM_CONTEXT_TA_SLOT,
			       regs + SGX_DPM_CONTEXT_ID);
			dev_info(dev, "DPM TA context 0 selected (previous %#x)\n",
				 context_saved);
		}

		if (mode >= SGX_TEST_VDM_TYPE6_BIT9_BACKED_CLEARS) {
			while (backing_count < ARRAY_SIZE(backing_saved)) {
				u32 reg = sgx531_context_base_regs[backing_count];
				u32 base = SGX_TEST_CONTEXT_VA + backing_count * SZ_4K;
				u32 actual;

				backing_saved[backing_count] = readl(regs + reg);
				backing_count++;
				writel(base, regs + reg);
				actual = readl(regs + reg);
				dev_info(dev, "TA backing register %#x: read %#x, expected %#x\n",
					 reg, actual, base);
				if (actual != base) {
					ret = -EIO;
					goto stop_ta;
				}
			}
		}
		if (mode >= SGX_TEST_VDM_TYPE6_BIT9_STEP_CLEARS) {
			ret = sgx_test_ta_step_clears(dev, regs);
			if (ret)
				goto stop_ta;
			goto clear_ta_events;
		}
		/* MT6577 A110 SGX531 pre-kick sequence, offsets 0x9688–0x96a0. */
		writel(SGX_DPM_TASK_CLEAR, regs + SGX_DPM_STATE_TASK);
		writel(SGX_DPM_TASK_CLEAR, regs + SGX_DPM_CONTROL_TASK);
		writel(1, regs + SGX_OTPM_INVALIDATE);
		ret = read_poll_timeout(readl, event,
					(event & clear_events) == clear_events ||
					(readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT),
					10, 10000, false, regs + SGX_EVENT_STATUS);
		status = readl(regs + SGX_BIF_INT_STATUS);
		if (status & SGX_BIF_INT_FAULT)
			ret = -EIO;
		dev_info(dev, "TA pre-kick clears: event %#x, BIF status %#x, result %d\n",
			 event, status, ret);
		if (ret)
			goto stop_ta;

clear_ta_events:
		writel(clear_events, regs + SGX_EVENT_HOST_CLEAR);
	}
	if (term_dpm) {
		if (readl(regs + SGX_EVENT_STATUS2) & SGX_EVENT_DPM_TA_FREE_LOAD) {
			ret = -EBUSY;
			goto stop_ta;
		}
		sgx_dpm_probe_setup(regs, SGX_TEST_DPM_POOL_VA, dpm_saved);
		restore_dpm = true;
		writel(1, regs + SGX_DPM_TA_FREE_LOAD);
		ret = read_poll_timeout(readl, dpm_event,
					dpm_event & SGX_EVENT_DPM_TA_FREE_LOAD ||
					(readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT),
					10, 10000, false, regs + SGX_EVENT_STATUS2);
		status = readl(regs + SGX_BIF_INT_STATUS);
		if (status & SGX_BIF_INT_FAULT)
			ret = -EIO;
		dev_info(dev, "pre-kick DPM TA free-list load: event2 %#x, BIF status %#x, result %d\n",
			 dpm_event, status, ret);
		if (ret)
			goto stop_ta;
		writel(SGX_EVENT_DPM_TA_FREE_LOAD, regs + SGX_EVENT_HOST_CLEAR2);
	}
	if (term_target) {
		region_saved = readl(regs + SGX_TE_REGION_BASE);
		tail_saved = readl(regs + SGX_TE_TAIL_BASE);
		restore_target = true;
		writel(SGX_TEST_REGION_VA, regs + SGX_TE_REGION_BASE);
		writel(SGX_TEST_TAIL_VA, regs + SGX_TE_TAIL_BASE);
		if (readl(regs + SGX_TE_REGION_BASE) != SGX_TEST_REGION_VA ||
		    readl(regs + SGX_TE_TAIL_BASE) != SGX_TEST_TAIL_VA) {
			ret = -EIO;
			goto stop_ta;
		}
	}
	if (term_layout) {
		for (; layout_count < ARRAY_SIZE(sgx_test_ta_layout); layout_count++) {
			u32 reg = sgx_test_ta_layout[layout_count].reg;

			layout_saved[layout_count] = readl(regs + reg);
			writel(sgx_test_ta_layout[layout_count].value, regs + reg);
		}
	}
	if (fresh_render) {
		/* A110 loads render-details +0xdc here, zero on a new render. */
		render_state_saved = readl(regs + SGX531_TA_RENDER_STATE);
		writel(0, regs + SGX531_TA_RENDER_STATE);
		dev_info(dev, "TA fresh render state: previous %#x, current %#x\n",
			 render_state_saved, readl(regs + SGX531_TA_RENDER_STATE));
	}
	if (term_te_control) {
		te_control_saved = readl(regs + SGX_TE_CONTROL);
		writel(te_control_saved | SGX531_TE_CONTROL_POST_CLEAR,
		       regs + SGX_TE_CONTROL);
		dev_info(dev, "TA post-clear TE control: previous %#x, current %#x\n",
			 te_control_saved, readl(regs + SGX_TE_CONTROL));
	}
	if (mode == SGX_TEST_VDM_TYPE6_BIT9_SURFACE_FETCH) {
		surface_saved = readl(regs + SGX531_TA_SURFACE_CONFIG);
		writel(0xa2, regs + SGX531_TA_SURFACE_CONFIG);
		dev_info(dev, "TA surface config: previous %#x, current %#x\n",
			 surface_saved, readl(regs + SGX531_TA_SURFACE_CONFIG));
	}
	if (mode == SGX_TEST_VDM_TYPE6_BIT9_COMMAND_READBACK) {
		dev_info(dev, "TA command register 0xa04 before read\n");
		dev_info(dev, "TA command register 0xa04: %#x\n",
			 readl(regs + SGX531_TA_COMMAND_REG_A04));
		dev_info(dev, "TA command register 0xaa0 before read\n");
		dev_info(dev, "TA command register 0xaa0: %#x\n",
			 readl(regs + SGX531_TA_COMMAND_REG_AA0));
	}
	if (mode == SGX_TEST_VDM_TYPE6_BIT9_BACKED_MAPPED ||
	    mode >= SGX_TEST_VDM_TYPE6_BIT9_BACKED_INV0_MAPPED) {
		dma_rmb();
		dev_info(dev, "TA before kick: type-6 marker %#x, type-4 marker %#x\n",
			 le32_to_cpu(READ_ONCE(scratch[0])),
			 le32_to_cpu(READ_ONCE(scratch[1])));
	}
	dev_info(dev, "kicking TA with %s VDM stream %#x\n",
		 name, SGX_TEST_PDS_VA);
	kicked = true;
	writel(1, regs + SGX_TA_KICK);
	ret = read_poll_timeout(readl, status,
				status & SGX_BIF_INT_FAULT ||
				(execute ? le32_to_cpu(READ_ONCE(*scratch)) == SGX_TEST_DATA_MARKER :
				 readl(regs + SGX_EVENT_STATUS) & SGX_EVENT_TA_FINISHED),
				10, 10000, false, regs + SGX_BIF_INT_STATUS);
stop_ta:
	status = readl(regs + SGX_BIF_INT_STATUS);
	fault = readl(regs + SGX_BIF_FAULT);
	event = readl(regs + SGX_EVENT_STATUS);
	if (use_inv_pending) {
		u32 cache_status = readl(regs + SGX531_CACHE_INV_STATUS);

		dev_info(dev, "TA pending USE invalidate: status %#x\n", cache_status);
		if (cache_status & SGX531_USE_INV_DONE)
			writel(SGX531_USE_INV_DONE, regs + SGX531_CACHE_INV_CLEAR);
	}
	writel(stop, regs + SGX_SOFT_RESET);
	if ((readl(regs + SGX_SOFT_RESET) & stop) != stop)
		return -EIO;
	*stopped = true;
	if (mode == SGX_TEST_VDM_TYPE6_BIT9_SURFACE_FETCH && kicked)
		writel(surface_saved, regs + SGX531_TA_SURFACE_CONFIG);
	if (term_te_control && kicked)
		writel(te_control_saved, regs + SGX_TE_CONTROL);
	if (fresh_render && kicked)
		writel(render_state_saved, regs + SGX531_TA_RENDER_STATE);

	if (status & SGX_BIF_INT_FAULT) {
		writel(SGX_BIF_CTRL_PAUSE, regs + SGX_BIF_CTRL);
		writel(SGX_BIF_CTRL_PAUSE | SGX_BIF_CTRL_CLEAR_FAULT,
		       regs + SGX_BIF_CTRL);
		writel(0, regs + SGX_BIF_CTRL);
		if (readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT)
			ret = -EIO;
	}
	if (event & SGX_EVENT_TA_FINISHED)
		writel(SGX_EVENT_TA_FINISHED | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_CLEAR);
	if (mapped && event & clear_events)
		writel(event & clear_events, regs + SGX_EVENT_HOST_CLEAR);
	if (execute) {
		dma_rmb();
		marker = le32_to_cpu(READ_ONCE(*scratch));
		if (status & SGX_BIF_INT_FAULT || marker != SGX_TEST_DATA_MARKER)
			ret = ret ?: -EIO;
		dev_info(dev, "VDM vertex marker %#x, expected %#x, result %d\n",
			 marker, SGX_TEST_DATA_MARKER, ret);
	} else if (no_load) {
		/* This control measures faults over the same bounded wait. */
		if (status & SGX_BIF_INT_FAULT)
			ret = -EIO;
		else if (kicked && ret == -ETIMEDOUT)
			ret = 0;
	} else if (mode == SGX_TEST_VDM_TERMINATE || term_exec) {
		if (term_marker) {
			dma_rmb();
			marker = le32_to_cpu(READ_ONCE(*scratch));
			dev_info(dev, "VDM terminate %s marker %#x, expected %#x\n",
				 mode == SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_POST_EMIT ?
				 "post-emit" : "pre-emit", marker, SGX_TEST_DATA_MARKER);
			if (mode >= SGX_TEST_VDM_TERM_WITH_STATE_MARKER)
				dev_info(dev, "VDM type-4 pre-emit marker %#x, expected %#x\n",
					 le32_to_cpu(READ_ONCE(scratch[1])),
					 SGX_TEST_STATE_MARKER);
		}
		if (status & SGX_BIF_INT_FAULT || !(event & SGX_EVENT_TA_FINISHED))
			ret = ret ?: -EIO;
	} else if (!(status & SGX_BIF_INT_READ_FAULT) ||
		   (fault & SGX_BIF_FAULT_ADDR) != expected_fault ||
		   (event & SGX_EVENT_TA_FINISHED)) {
		ret = ret ?: -EIO;
	}
	dev_info(dev, "VDM %s: BIF status %#x, fault %#x, event %#x, result %d\n",
		 name, status, fault, event, ret);

restore_stream:
	while (backing_count) {
		backing_count--;
		writel(backing_saved[backing_count],
		       regs + sgx531_context_base_regs[backing_count]);
	}
	while (layout_count) {
		layout_count--;
		writel(layout_saved[layout_count],
		       regs + sgx_test_ta_layout[layout_count].reg);
	}
	if (restore_target) {
		writel(tail_saved, regs + SGX_TE_TAIL_BASE);
		writel(region_saved, regs + SGX_TE_REGION_BASE);
	}
	if (restore_dpm) {
		writel(SGX_EVENT_DPM_TA_FREE_LOAD, regs + SGX_EVENT_HOST_CLEAR2);
		sgx_dpm_probe_restore(regs, dpm_saved);
	}
	if (restore_context)
		writel(context_saved, regs + SGX_DPM_CONTEXT_ID);
	if (restore_pds_control)
		writel(pds_control, regs + SGX_EVENT_PDS_CONTROL);
	writel(stream, regs + SGX_VDM_STREAM_BASE);
	if (state || indexed)
		writel(pds_base, regs + SGX_PDS_EXEC_BASE);
restore_clocks:
	writel(gate2, regs + SGX_CLKGATECTL2);
	writel(gate, regs + SGX_CLKGATECTL);
	return ret;
}

static int sgx_test_dpm_free_load(struct device *dev, void __iomem *regs,
				 bool *stopped)
{
	u32 saved[ARRAY_SIZE(sgx_dpm_probe_regs)];
	u32 gate, gate2, event, status, fault;
	int ret;

	if (readl(regs + SGX_SOFT_RESET) ||
	    readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT ||
	    readl(regs + SGX_EVENT_STATUS2) & SGX_EVENT_DPM_TA_FREE_LOAD)
		return -EBUSY;

	gate = readl(regs + SGX_CLKGATECTL);
	gate2 = readl(regs + SGX_CLKGATECTL2);
	writel(SGX531_DONOR_CLKGATECTL, regs + SGX_CLKGATECTL);
	writel(SGX531_DONOR_CLKGATECTL2, regs + SGX_CLKGATECTL2);
	if (readl(regs + SGX_CLKGATECTL) != SGX531_DONOR_CLKGATECTL ||
	    readl(regs + SGX_CLKGATECTL2) != SGX531_DONOR_CLKGATECTL2_READBACK) {
		ret = -EIO;
		goto restore_clocks;
	}

	sgx_dpm_probe_setup(regs, SGX_TEST_PDS_VA, saved);
	dev_info(dev, "loading DPM TA free list at %#x\n",
		 SGX_TEST_PDS_VA + SGX_TEST_DPM_PAGES * SZ_4K);
	*stopped = false;
	writel(1, regs + SGX_DPM_TA_FREE_LOAD);
	ret = read_poll_timeout(readl, event,
				event & SGX_EVENT_DPM_TA_FREE_LOAD ||
				(readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT),
				10, 10000, false, regs + SGX_EVENT_STATUS2);
	status = readl(regs + SGX_BIF_INT_STATUS);
	fault = readl(regs + SGX_BIF_FAULT);

	writel(SGX_SOFT_RESET_DPM, regs + SGX_SOFT_RESET);
	if (!(readl(regs + SGX_SOFT_RESET) & SGX_SOFT_RESET_DPM))
		return -EIO;
	*stopped = true;

	if (status & SGX_BIF_INT_FAULT) {
		ret = -EIO;
		writel(SGX_BIF_CTRL_PAUSE, regs + SGX_BIF_CTRL);
		writel(SGX_BIF_CTRL_PAUSE | SGX_BIF_CTRL_CLEAR_FAULT,
		       regs + SGX_BIF_CTRL);
		writel(0, regs + SGX_BIF_CTRL);
	}
	if (event & SGX_EVENT_DPM_TA_FREE_LOAD)
		writel(SGX_EVENT_DPM_TA_FREE_LOAD, regs + SGX_EVENT_HOST_CLEAR2);
	sgx_dpm_probe_restore(regs, saved);
	dev_info(dev, "DPM TA free-list load: event2 %#x, BIF status %#x, fault %#x, result %d\n",
		 event, status, fault, ret);

restore_clocks:
	writel(gate2, regs + SGX_CLKGATECTL2);
	writel(gate, regs + SGX_CLKGATECTL);
	return ret;
}

static int sgx_test_gdc_reset_read(struct device *dev)
{
	void __iomem *reset;
	u32 value;

	/* MT6577 donor module's MFG APB GDC reset register. */
	reset = ioremap(0xc20c400c, sizeof(value));
	if (!reset)
		return -ENOMEM;

	dev_warn(dev, "reading GDC reset state\n");
	msleep(20);
	value = readl(reset);
	iounmap(reset);
	dev_warn(dev, "GDC reset state %#010x\n", value);

	return 0;
}

static void sgx_dpm_probe_map(void *directory, dma_addr_t addr, u32 base,
			      unsigned int first)
{
	__le32 *pd = directory;
	__le32 *pt = directory + SZ_4K;
	__le32 *links = directory + (first + SGX_TEST_DPM_PAGES) * SZ_4K;
	unsigned int pte = (base >> 12) & 0x3ff;
	unsigned int i;

	pd[base >> 22] = cpu_to_le32((addr + SZ_4K) | SGX_PTE_VALID);
	for (i = 0; i < SGX_TEST_DPM_PAGES; i++) {
		u32 prev = i ? i - 1 : U16_MAX;
		u32 next = i + 1 < SGX_TEST_DPM_PAGES ? i + 1 : U16_MAX;

		pt[pte + i] = cpu_to_le32((addr + (first + i) * SZ_4K) | SGX_PTE_VALID);
		links[i] = cpu_to_le32((prev << 16) | next);
	}
	pt[pte + i] = cpu_to_le32((addr + (first + i) * SZ_4K) | SGX_PTE_VALID);
}

static int sgx_test_directory(struct platform_device *pdev, void __iomem *regs)
{
	struct device *dev = &pdev->dev;
	struct sgx_device *sgx = dev_get_drvdata(dev);
	struct sgx_test_root *root;
	struct sgx_irq_test shader_irq = { .regs = regs };
	u32 ctrl = readl(regs + SGX_BIF_CTRL);
	unsigned int mode = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EXEC_TEST) ?
			    READ_ONCE(sgx_exec_test) : SGX_TEST_DIRECTORY_ONLY;
	bool term_target = mode == SGX_TEST_VDM_TERM_WITH_TARGET ||
			   mode == SGX_TEST_VDM_TERM_WITH_LAYOUT ||
			   mode == SGX_TEST_VDM_TERM_WITH_CONTEXT ||
			   mode == SGX_TEST_VDM_TERM_WITH_TE_CONTROL ||
			   mode >= SGX_TEST_VDM_TERM_FRESH_RENDER;
	bool term_dpm = mode == SGX_TEST_VDM_TERM_WITH_DPM || term_target;
	bool vdm = (mode >= SGX_TEST_VDM_FETCH && mode <= SGX_TEST_VDM_TERM_MARKER) ||
		   term_dpm;
	bool vdm_mapped = vdm && mode != SGX_TEST_VDM_FETCH;
	bool vertex_program = mode >= SGX_TEST_VDM_VERTEX_LOAD_FAULT &&
			      mode <= SGX_TEST_VDM_VERTEX_PA_STORE;
	bool populated = mode && mode != SGX_TEST_PDS_FAULT && !vdm;
	bool stores = mode == SGX_TEST_DATA_STORE || mode == SGX_TEST_READ_ONLY_STORE;
	size_t size = SZ_4K;
	bool stopped = true;
	dma_addr_t addr;
	void *directory;
	__le32 *scratch = NULL;
	int ret, irq = -1;

	if (mode > SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_POST_EMIT)
		return -EINVAL;

	if (mode == SGX_TEST_GDC_RESET_READ)
		return sgx_test_gdc_reset_read(dev);

	if ((mode >= SGX_TEST_CLOCK_AUTO && mode <= SGX_TEST_RESET_USE_WRITE) ||
	    mode == SGX_TEST_INIT_A00 ||
	    (mode >= SGX_TEST_DONOR_CLOCKS && mode <= SGX_TEST_DONOR_USE_READ))
		return sgx_test_clock_gates(dev, regs, mode);

	if (mode == SGX_TEST_CLOCK_READ) {
		dev_warn(dev, "reading internal clock control 0\n");
		msleep(20);
		dev_warn(dev, "internal clock control 0 = %#010x\n",
			 readl(regs + SGX_CLKGATECTL));
		msleep(20);
		dev_warn(dev, "reading internal clock control 1\n");
		msleep(20);
		dev_warn(dev, "internal clock control 1 = %#010x\n",
			 readl(regs + SGX_CLKGATECTL2));
		return 0;
	}

	if (mode == SGX_TEST_PDS_READ)
		return sgx_test_exec(dev, regs, mode, &stopped, NULL, NULL);

	if (ctrl != SGX_BIF_CTRL_BYPASS || readl(regs + SGX_BIF_DIR_LIST_BASE0) ||
	    readl(regs + SGX_EVENT_PDS_ENABLE) ||
	    readl(regs + SGX_EVENT_HOST_ENABLE))
		return -EBUSY;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	if (mode == SGX_TEST_DPM_FREE_LOAD)
		size = (3 + SGX_TEST_DPM_PAGES) * SZ_4K;
	else if (term_dpm)
		size = (9 + SGX_TEST_DPM_PAGES + (term_target ? 2 : 0)) * SZ_4K;
	else if (mode == SGX_TEST_VDM_TERM_MARKER)
		size = 8 * SZ_4K;
	else if (mode == SGX_TEST_VDM_STATE_EXEC || mode == SGX_TEST_VDM_VERTEX_PA_STORE ||
		 mode >= SGX_TEST_VDM_TERM_EXEC)
		size = 7 * SZ_4K;
	else if (vertex_program || mode == SGX_TEST_VDM_TERMINATE_PREFIX_FAULT ||
		 mode == SGX_TEST_VDM_SECOND_STATE_FAULT || mode == SGX_TEST_VDM_REPEAT_STATE_FAULT ||
		 mode == SGX_TEST_VDM_REPEAT_TERM_FAULT || mode == SGX_TEST_VDM_TERM_NEUTRAL_FAULT)
		size = 6 * SZ_4K;
	else if (mode == SGX_TEST_VDM_USE_FAULT || mode == SGX_TEST_VDM_TASKCTL_FAULT ||
		 mode == SGX_TEST_VDM_DRAW_PDS_FAULT)
		size = 4 * SZ_4K;
	else if (vdm_mapped)
		size = 3 * SZ_4K;
	else if (populated)
		size *= mode == SGX_TEST_DATA_LOAD || stores || mode >= SGX_TEST_VERTEX_LOAD ? 6 : 5;
	if (mode >= SGX_TEST_VDM_TYPE6_BIT9_BACKED_CLEARS)
		size += ARRAY_SIZE(sgx531_context_base_regs) * SZ_4K;
	root = devm_kzalloc(dev, sizeof(*root), GFP_KERNEL);
	if (!root)
		return -ENOMEM;

	directory = dma_alloc_coherent(dev, size, &addr, GFP_KERNEL);
	if (!directory)
		return -ENOMEM;

	if (!addr || !IS_ALIGNED(addr, SZ_4K) || addr > U32_MAX - (size - 1)) {
		ret = -EINVAL;
		goto free_directory;
	}

	memset(directory, 0, size);
	if (mode == SGX_TEST_DPM_FREE_LOAD) {
		sgx_dpm_probe_map(directory, addr, SGX_TEST_PDS_VA, 2);
	} else if (vdm_mapped) {
		__le32 *pd = directory;
		__le32 *pt = directory + SZ_4K;
		__le32 *stream = directory + 2 * SZ_4K;

		pd[SGX_TEST_PDS_VA >> 22] = cpu_to_le32((addr + SZ_4K) | SGX_PTE_VALID);
		pt[0] = cpu_to_le32((addr + 2 * SZ_4K) | SGX_PTE_VALID | SGX_PTE_READ_ONLY);
		if (mode == SGX_TEST_VDM_INDEX_FAULT || mode == SGX_TEST_VDM_DRAW_PDS_FAULT) {
			/* A110 three-index draw with its vertex PDS page unmapped. */
			stream[0] = cpu_to_le32(0x81c00003);
			stream[1] = cpu_to_le32(SGX_TEST_PDS_VA + 2 * SZ_4K);
			stream[2] = cpu_to_le32(0x70000000);
			stream[3] = cpu_to_le32(0x003fffff);
			stream[4] = cpu_to_le32(0x70000000 | (SZ_4K >> 4));
			stream[5] = cpu_to_le32(0x05800201);
			stream[6] = cpu_to_le32(SGX_VDM_STREAM_TERMINATE);
			if (mode == SGX_TEST_VDM_DRAW_PDS_FAULT) {
				__le16 *indices = directory + 3 * SZ_4K;

				pt[2] = cpu_to_le32((addr + 3 * SZ_4K) |
						    SGX_PTE_VALID | SGX_PTE_READ_ONLY);
				indices[0] = cpu_to_le16(0);
				indices[1] = cpu_to_le16(1);
				indices[2] = cpu_to_le16(2);
			}
		} else if (mode == SGX_TEST_VDM_TERMINATE_PREFIX_FAULT ||
			   mode == SGX_TEST_VDM_SECOND_STATE_FAULT ||
			   mode == SGX_TEST_VDM_REPEAT_STATE_FAULT ||
			   mode == SGX_TEST_VDM_REPEAT_TERM_FAULT ||
			   mode == SGX_TEST_VDM_TERM_NEUTRAL_FAULT || mode >= SGX_TEST_VDM_TERM_EXEC) {
			__le32 *pds = directory + 3 * SZ_4K;
			__le32 *use_pt = directory + 4 * SZ_4K;
			__le32 *use = directory + 5 * SZ_4K;

			/* The first state packet runs a kernel-owned NOP/end task. */
			pt[2] = cpu_to_le32((addr + 3 * SZ_4K) |
					    SGX_PTE_VALID | SGX_PTE_READ_ONLY);
			pd[SGX_TEST_USE_VA >> 22] = cpu_to_le32((addr + 4 * SZ_4K) | SGX_PTE_VALID);
			use_pt[0] = cpu_to_le32((addr + 5 * SZ_4K) |
					       SGX_PTE_VALID | SGX_PTE_READ_ONLY);
			pds[0] = cpu_to_le32(10);
			pds[4] = cpu_to_le32(0x07000345);
			pds[5] = cpu_to_le32(SGX_TEST_PDS_HALT);
			use[1] = cpu_to_le32(0xf8040140); /* nop [end] */
			stream[0] = cpu_to_le32(SGX_VDM_STATE_PDS | ((2 * SZ_4K) >> 4));
			stream[1] = cpu_to_le32(SGX_VDM_STATE_PDS_ONE_ROW);
			stream[2] = stream[0];
			stream[3] = cpu_to_le32(0x06024201);
			stream[4] = cpu_to_le32(0x60000000 | (SZ_4K >> 4));
			stream[5] = cpu_to_le32(0x0e022201);
			stream[6] = cpu_to_le32(SGX_VDM_STREAM_TERMINATE);
			if (mode == SGX_TEST_VDM_REPEAT_TERM_FAULT ||
			    mode == SGX_TEST_VDM_TERM_NEUTRAL_FAULT || mode >= SGX_TEST_VDM_TERM_EXEC)
				stream[3] = stream[1];
			if (mode == SGX_TEST_VDM_TERM_NEUTRAL_FAULT || mode >= SGX_TEST_VDM_TERM_EXEC)
				stream[5] = cpu_to_le32(0x0c00e100);
			if (mode == SGX_TEST_VDM_TERM_OUTPUT)
				stream[5] = cpu_to_le32(0x0c00e101);
			if (mode >= SGX_TEST_VDM_TERM_EXEC) {
				__le32 *term_pds = directory + 6 * SZ_4K;

				pt[1] = cpu_to_le32((addr + 6 * SZ_4K) |
						    SGX_PTE_VALID | SGX_PTE_READ_ONLY);
				/* Two MTE state words via PA0/PA1 for one 16x16 tile. */
				term_pds[0] = cpu_to_le32(0x2000);
				term_pds[5] = cpu_to_le32(0x100);
				/* A110 task encoder packs the byte offset starting at bit 4. */
				term_pds[8] = cpu_to_le32(10 |
					((mode == SGX_TEST_VDM_TERM_USE_FAULT ? SZ_4K : 16) << 4));
				term_pds[12] = cpu_to_le32(0x07030346);
				term_pds[13] = cpu_to_le32(0x07070346);
				term_pds[14] = cpu_to_le32(0x07080345);
				term_pds[15] = cpu_to_le32(SGX_TEST_PDS_HALT);
				/* Move two PAs to outputs and emit the terminate state. */
				use[4] = cpu_to_le32(0xa0000000);
				use[5] = cpu_to_le32(0x28a11001);
				use[6] = cpu_to_le32(0xa0200100);
				use[7] = cpu_to_le32(0xfb2f4000);
				if (mode == SGX_TEST_VDM_TERM_MARKER || term_dpm) {
					scratch = directory + 7 * SZ_4K;
					*scratch = cpu_to_le32(SGX_TEST_DATA_INITIAL);
					use_pt[1] = cpu_to_le32((addr + 7 * SZ_4K) | SGX_PTE_VALID);
					stream[5] = cpu_to_le32(0x1400e100);
					term_pds[12] = cpu_to_le32(SGX_TEST_DATA_VA);
					term_pds[13] = cpu_to_le32(0x200);
					term_pds[16] = cpu_to_le32(SGX_TEST_DATA_MARKER);
					term_pds[17] = cpu_to_le32(0x300);
					term_pds[20] = cpu_to_le32(0x07030346);
					term_pds[21] = cpu_to_le32(0x07070346);
					term_pds[22] = cpu_to_le32(0x070c0206); /* DOUTA ds0[6:7], PA2 */
					term_pds[23] = cpu_to_le32(0x07100206); /* DOUTA ds0[8:9], PA3 */
					term_pds[24] = cpu_to_le32(0x07080345);
					term_pds[25] = cpu_to_le32(SGX_TEST_PDS_HALT);
					use[4] = cpu_to_le32(0xa0008003); /* st.a.d pa2, #0, pa3 */
					use[5] = cpu_to_le32(0xf0220004);
					use[7] = cpu_to_le32(0xf8200000); /* idf */
					use[9] = cpu_to_le32(0xf9200000); /* wdf */
					use[11] = cpu_to_le32(0xf8000140); /* nop */
					use[12] = cpu_to_le32(0xa0000000);
					use[13] = cpu_to_le32(0x28a11001);
					use[14] = cpu_to_le32(0xa0200100);
					use[15] = cpu_to_le32(0xfb2f4000);
				}
				if (mode >= SGX_TEST_VDM_TERM_WITH_STATE) {
					__le32 *state_pds = pds + 16;

					/* Type-4 MTE state uses the uninstrumented shader tail. */
					state_pds[0] = cpu_to_le32(0x800);
					state_pds[5] = cpu_to_le32(0x100);
					state_pds[8] = cpu_to_le32(10 | (48 << 4));
					state_pds[12] = cpu_to_le32(0x07030346);
					state_pds[13] = cpu_to_le32(0x07070346);
					state_pds[14] = cpu_to_le32(0x07080345);
					state_pds[15] = cpu_to_le32(SGX_TEST_PDS_HALT);
					stream[2] = cpu_to_le32(SGX_VDM_STATE_PDS |
							       ((2 * SZ_4K + 64) >> 4));
					stream[3] = cpu_to_le32(mode == SGX_TEST_VDM_TERM_WITH_STATE ?
							       0x06024201 : 0x0c00e100);
					if (mode >= SGX_TEST_VDM_TERM_WITH_STATE_MARKER) {
						/* Match the instrumented type-6 task's five rows. */
						memcpy(state_pds, term_pds, 26 * sizeof(*state_pds));
						state_pds[0] = cpu_to_le32(0x800);
						state_pds[12] = cpu_to_le32(SGX_TEST_DATA_VA + sizeof(*scratch));
						state_pds[16] = cpu_to_le32(SGX_TEST_STATE_MARKER);
						scratch[1] = cpu_to_le32(SGX_TEST_DATA_INITIAL);
						stream[3] = cpu_to_le32(0x1400e100);
					}
					if (mode == SGX_TEST_VDM_TERM_WITH_STATE_OUTPUT ||
					    mode == SGX_TEST_VDM_TYPE4_OUTPUT)
						stream[3] |= cpu_to_le32(BIT(0));
					if (mode == SGX_TEST_VDM_TERM_WITH_STATE_OUTPUT ||
					    mode >= SGX_TEST_VDM_TYPE6_OUTPUT)
						stream[5] |= cpu_to_le32(BIT(0));
					if (mode == SGX_TEST_VDM_TYPE6_OUTPUT_NO_EMIT) {
						/* Keep the type-4 shader and change only type-6 emit. */
						memcpy(use + 16, use + 4, 12 * sizeof(*use));
						use[26] = 0;
						use[27] = cpu_to_le32(0xf8040140);
						term_pds[8] = cpu_to_le32(10 | (64 << 4));
					}
					if (mode == SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_POST_EMIT) {
						/* Keep type 4 on its original pre-emit shader. */
						memcpy(use + 16, use + 12, 4 * sizeof(*use));
						use[19] &= cpu_to_le32(~BIT(18));
						memcpy(use + 20, use + 4, 8 * sizeof(*use));
						use[27] |= cpu_to_le32(BIT(18));
						term_pds[8] = cpu_to_le32(10 | (64 << 4));
					}
					if (mode == SGX_TEST_VDM_TYPE6_DONOR_DESCRIPTOR ||
					    mode == SGX_TEST_VDM_TYPE6_DONOR_FETCH)
						stream[5] = cpu_to_le32((5 << 26) | 0x02022201);
					if (mode >= SGX_TEST_VDM_TYPE6_DONOR_FETCH &&
					    mode != SGX_TEST_VDM_TYPE6_BIT9_BACKED_MAPPED &&
					    mode < SGX_TEST_VDM_TYPE6_BIT9_BACKED_INV0_MAPPED)
						pt[1] = 0;
					if (mode >= SGX_TEST_VDM_TYPE6_NEUTRAL_FETCH)
						stream[5] = cpu_to_le32(0x1400e100);
					if (mode == SGX_TEST_VDM_TYPE6_BIT25_FETCH)
						stream[5] |= cpu_to_le32(BIT(25));
					if (mode == SGX_TEST_VDM_TYPE6_BIT17_FETCH)
						stream[5] |= cpu_to_le32(BIT(17));
					if (mode == SGX_TEST_VDM_TYPE6_LOW_FIELDS_FETCH)
						stream[5] = cpu_to_le32(0x14002201);
					if (mode == SGX_TEST_VDM_TYPE6_BITS15_14_FETCH)
						stream[5] &= cpu_to_le32(~GENMASK(15, 14));
					if (mode == SGX_TEST_VDM_TYPE6_BITS9_8_FETCH)
						stream[5] ^= cpu_to_le32(GENMASK(9, 8));
					if (mode == SGX_TEST_VDM_TYPE6_BIT0_FETCH)
						stream[5] |= cpu_to_le32(BIT(0));
					if (mode == SGX_TEST_VDM_TYPE6_CLEAR_BIT8_FETCH)
						stream[5] &= cpu_to_le32(~BIT(8));
					if (mode >= SGX_TEST_VDM_TYPE6_SET_BIT9_FETCH &&
					    mode < SGX_TEST_VDM_TYPE6_NEUTRAL_BACKED_INV0_MAPPED)
						stream[5] |= cpu_to_le32(BIT(9));
				}
			}
			if (mode == SGX_TEST_VDM_SECOND_STATE_FAULT ||
			    mode == SGX_TEST_VDM_REPEAT_STATE_FAULT) {
				stream[2] = cpu_to_le32(SGX_VDM_STATE_PDS | (SZ_4K >> 4));
				if (mode == SGX_TEST_VDM_REPEAT_STATE_FAULT)
					stream[3] = stream[1];
				stream[4] = cpu_to_le32(0x60000000 | ((3 * SZ_4K) >> 4));
			}
		} else if (mode == SGX_TEST_VDM_TERMINATE_PDS_FAULT) {
			/* A110 type-6 terminate state packet, with an unmapped PDS page. */
			stream[0] = cpu_to_le32(0x60000000 | (SZ_4K >> 4));
			stream[1] = cpu_to_le32(0x0e022201);
			stream[2] = cpu_to_le32(SGX_VDM_STREAM_TERMINATE);
		} else if (mode != SGX_TEST_VDM_TERMINATE) {
			/* A110 GLES2 state packet pointing to the next GPU page. */
			stream[0] = cpu_to_le32(SGX_VDM_STATE_PDS | (SZ_4K >> 4));
			stream[1] = cpu_to_le32(SGX_VDM_STATE_PDS_ONE_ROW);
			if (mode == SGX_TEST_VDM_VERTEX_PA_LOAD)
				stream[1] = cpu_to_le32(0x0800e100); /* two 16-byte rows */
			else if (mode == SGX_TEST_VDM_VERTEX_PA_STORE)
				stream[1] = cpu_to_le32(0x0c00e100); /* three rows */
			stream[2] = cpu_to_le32(SGX_VDM_STREAM_TERMINATE);
		} else {
			stream[0] = cpu_to_le32(SGX_VDM_STREAM_TERMINATE);
		}
		if ((mode >= SGX_TEST_VDM_STATE_EXEC && mode <= SGX_TEST_VDM_TASKCTL_FAULT) ||
		    vertex_program) {
			__le32 *pds = directory + 3 * SZ_4K;

			pt[1] = cpu_to_le32((addr + 3 * SZ_4K) |
					    SGX_PTE_VALID | SGX_PTE_READ_ONLY);
			if (mode != SGX_TEST_VDM_USE_FAULT) {
				/* Donor task control with zero entry offset. */
				pds[0] = cpu_to_le32(mode >= SGX_TEST_VDM_VERTEX_SLOT10_LOAD ? 10 : 15);
			} else {
				pds[0] = cpu_to_le32(BIT(21) | 15);
				pds[1] = cpu_to_le32(BIT(26));
				pds[2] = cpu_to_le32(1);
			}
			/* Vertex DOUTU, A110 GLES2 encoder at ELF VA 0x34498. */
			pds[4] = cpu_to_le32(0x07000345);
			pds[5] = cpu_to_le32(SGX_TEST_PDS_HALT);
			if (mode == SGX_TEST_VDM_VERTEX_PA_LOAD) {
				/* DOUTA (address, PA0 control) from the second DS0 row. */
				pds[4] = cpu_to_le32(SGX_TEST_DATA_VA);
				pds[5] = 0;
				pds[8] = cpu_to_le32(0x07040206);
				pds[9] = cpu_to_le32(0x07000345);
				pds[10] = cpu_to_le32(SGX_TEST_PDS_HALT);
			} else if (mode == SGX_TEST_VDM_VERTEX_PA_STORE) {
				pds[4] = cpu_to_le32(SGX_TEST_DATA_VA);
				pds[5] = 0;
				pds[8] = cpu_to_le32(SGX_TEST_DATA_MARKER);
				pds[9] = cpu_to_le32(0x100);
				pds[12] = cpu_to_le32(0x07040206); /* DOUTA ds0[2:3], PA0 */
				pds[13] = cpu_to_le32(0x07080206); /* DOUTA ds0[4:5], PA1 */
				pds[14] = cpu_to_le32(0x07000345);
				pds[15] = cpu_to_le32(SGX_TEST_PDS_HALT);
			}
		}
		if (mode == SGX_TEST_VDM_STATE_EXEC || vertex_program) {
			__le32 *use_pt = directory + 4 * SZ_4K;
			__le32 *use = directory + 5 * SZ_4K;
			u32 data_va = SGX_TEST_DATA_VA;

			if (mode == SGX_TEST_VDM_VERTEX_LOAD_ALT_FAULT)
				data_va += SZ_4K;

			pd[SGX_TEST_USE_VA >> 22] = cpu_to_le32((addr + 4 * SZ_4K) | SGX_PTE_VALID);
			use_pt[0] = cpu_to_le32((addr + 5 * SZ_4K) |
					       SGX_PTE_VALID | SGX_PTE_READ_ONLY);
			use[0] = cpu_to_le32((5 << 21) | (data_va & GENMASK(20, 0)));
			use[1] = cpu_to_le32(0xfc200000 | (((data_va >> 21) & 0x1f) << 4) |
					     ((data_va >> 26) << 12));
			if (mode >= SGX_TEST_VDM_VERTEX_LOAD_FAULT && mode != SGX_TEST_VDM_VERTEX_PA_STORE) {
				if (mode == SGX_TEST_VDM_VERTEX_NO_LOAD) {
					use[3] = cpu_to_le32(0xf8040140); /* nop [end] */
				} else {
					use[2] = cpu_to_le32(0xa0a14000); /* ld.a.d r5, r5, #0 */
					use[3] = cpu_to_le32(0xe8230000);
					if (mode == SGX_TEST_VDM_VERTEX_PA_LOAD) {
						use[2] = cpu_to_le32(0xa0a00000); /* ld.a.d r5, pa0, #0 */
						use[3] = cpu_to_le32(0xe8230004);
					}
					use[5] = cpu_to_le32(0xf9200000); /* wdf */
					use[7] = cpu_to_le32(0xf8040140); /* nop [end] */
				}
			} else {
				scratch = directory + 6 * SZ_4K;
				*scratch = cpu_to_le32(SGX_TEST_DATA_INITIAL);
				use_pt[1] = cpu_to_le32((addr + 6 * SZ_4K) | SGX_PTE_VALID);
				use[2] = cpu_to_le32((4 << 21) | SGX_TEST_DATA_MARKER);
				use[3] = cpu_to_le32(0xfc200000);
				use[4] = cpu_to_le32(0x80014004); /* st.a.d r5, #0, r4 */
				use[5] = cpu_to_le32(0xf0220000);
				if (mode == SGX_TEST_VDM_VERTEX_PA_STORE) {
					use[4] = cpu_to_le32(0xa0000001); /* st.a.d pa0, #0, pa1 */
					use[5] = cpu_to_le32(0xf0220004);
				}
				use[7] = cpu_to_le32(0xf8200000); /* idf */
				use[9] = cpu_to_le32(0xf9200000); /* wdf */
				use[11] = cpu_to_le32(0xf8040140); /* nop [end] */
			}
		}
	} else if (populated) {
		sgx_build_test_directory(directory, addr, mode);
	}
	if (term_dpm)
		sgx_dpm_probe_map(directory, addr, SGX_TEST_DPM_POOL_VA, 8);
	if (term_target) {
		__le32 *pt = directory + SZ_4K;
		dma_addr_t region = addr + (9 + SGX_TEST_DPM_PAGES) * SZ_4K;

		pt[(SGX_TEST_REGION_VA >> 12) & 0x3ff] =
			cpu_to_le32(region | SGX_PTE_VALID);
		pt[(SGX_TEST_TAIL_VA >> 12) & 0x3ff] =
			cpu_to_le32((region + SZ_4K) | SGX_PTE_VALID);
	}
	if (mode >= SGX_TEST_VDM_TYPE6_BIT9_BACKED_CLEARS) {
		__le32 *pt = directory + SZ_4K;
		unsigned int count = ARRAY_SIZE(sgx531_context_base_regs);
		dma_addr_t backing = addr + size - count * SZ_4K;
		unsigned int i;

		for (i = 0; i < count; i++)
			pt[((SGX_TEST_CONTEXT_VA >> 12) + i) & 0x3ff] =
				cpu_to_le32((backing + i * SZ_4K) | SGX_PTE_VALID);
	}
	dma_wmb();
	if (mode == SGX_TEST_SHADER_IRQ || mode == SGX_TEST_DATA_LOAD ||
	    mode == SGX_TEST_VERTEX_LOAD || mode == SGX_TEST_EDM_PROTECTED ||
	    mode == SGX_TEST_DATA_STORE || sgx_test_is_submit(mode)) {
		irq = platform_get_irq(pdev, 0);
		if (irq < 0) {
			ret = irq;
			goto free_directory;
		}
		init_completion(&shader_irq.done);
		ret = request_irq(irq, sgx_shader_irq, 0, dev_name(dev), &shader_irq);
		if (ret)
			goto free_directory;
	}
	root->cpu = directory;
	root->dma = addr;
	root->size = size;
	ret = sgx_bif_set_directory(dev, regs, root, 0);
	if (!ret && mode == SGX_TEST_DPM_FREE_LOAD)
		ret = sgx_test_dpm_free_load(dev, regs, &stopped);
	else if (!ret && vdm)
		ret = sgx_test_vdm(dev, regs, mode, &stopped, scratch);
	else if (!ret && mode >= SGX_TEST_PDS_SETUP)
		ret = sgx_test_exec(dev, regs, mode, &stopped,
				    irq >= 0 ? &shader_irq : NULL,
				    sgx_test_is_submit(mode) ? directory + 5 * SZ_4K : NULL);
	if (irq >= 0)
		free_irq(irq, &shader_irq);
	if (!sgx->root)
		goto free_directory;
	if (ret)
		return ret;
	if (!stopped) {
		dev_err(dev, "GPU task did not stop locally\n");
		return -EBUSY;
	}
	if (mode == SGX_TEST_DIRECTORY_ONLY) {
		ret = sgx_bif_set_directory(dev, regs, NULL, ctrl);
		if (!ret)
			dev_info(dev, "BIF directory programmed and restored\n");
		return ret;
	}
	/* Keep the original root and any asserted local reset in place. */
	if (stores) {
		__le32 *data = directory + 5 * SZ_4K;
		u32 expected = mode == SGX_TEST_DATA_STORE ? SGX_TEST_DATA_MARKER :
							   SGX_TEST_DATA_INITIAL;
		u32 actual;

		dma_rmb();
		actual = le32_to_cpu(READ_ONCE(data[0]));
		if (actual != expected)
			ret = ret ?: -EIO;
		dev_info(dev, "shader store test %u: scratch %#010x, expected %#010x, result %d\n",
			 mode, actual, expected, ret);
	}
	return ret;

free_directory:
	dma_free_coherent(dev, size, directory, addr);
	return ret;
}

static irqreturn_t sgx_timer_irq(int irq, void *data)
{
	struct sgx_irq_test *test = data;
	void __iomem *regs = test->regs;
	u32 status = readl(regs + SGX_EVENT_STATUS);

	if (!(status & SGX_EVENT_TIMER_BIT))
		return IRQ_NONE;

	writel(0, regs + SGX_EVENT_TIMER);
	writel(SGX_EVENT_TIMER_BIT | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_CLEAR);
	readl(regs + SGX_EVENT_STATUS);
	test->status = status;
	complete(&test->done);

	return IRQ_HANDLED;
}

static int sgx_test_timer_irq(struct platform_device *pdev, void __iomem *regs)
{
	struct sgx_irq_test test = { .regs = regs };
	struct device *dev = &pdev->dev;
	u32 reset, status, timer, armed, count_before, count_after, mask;
	int irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	timer = readl(regs + SGX_EVENT_TIMER);
	if (readl(regs + SGX_EVENT_HOST_ENABLE) ||
	    (timer & SGX_EVENT_TIMER_ENABLE))
		return -EBUSY;

	reset = readl(regs + SGX_SOFT_RESET);
	/* Keep the bus interface and shader engine in reset during the test. */
	writel(reset | SGX_IRQ_TEST_RESET, regs + SGX_SOFT_RESET);
	if ((readl(regs + SGX_SOFT_RESET) & SGX_IRQ_TEST_RESET) != SGX_IRQ_TEST_RESET) {
		ret = -EIO;
		goto restore_reset;
	}
	init_completion(&test.done);
	ret = request_irq(irq, sgx_timer_irq, 0, dev_name(dev), &test);
	if (ret)
		goto restore_reset;

	writel(SGX_EVENT_TIMER_BIT | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_CLEAR);
	writel(SGX_EVENT_TIMER_BIT | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_ENABLE);
	count_before = readl(regs + SGX_TIMER_COUNTER);
	writel(SGX_EVENT_TIMER_ENABLE | 0x100000, regs + SGX_EVENT_TIMER);
	armed = readl(regs + SGX_EVENT_TIMER);
	/* The observed free-running counter advances about 8 ticks per us. */
	if (!wait_for_completion_timeout(&test.done, msecs_to_jiffies(250)))
		ret = -ETIMEDOUT;

	disable_irq(irq);
	count_after = readl(regs + SGX_TIMER_COUNTER);
	mask = readl(regs + SGX_EVENT_HOST_ENABLE);
	status = readl(regs + SGX_EVENT_STATUS);
	writel(timer, regs + SGX_EVENT_TIMER);
	writel(0, regs + SGX_EVENT_HOST_ENABLE);
	writel(SGX_EVENT_TIMER_BIT | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_CLEAR);
	readl(regs + SGX_EVENT_STATUS);
	free_irq(irq, &test);

	if (!ret && (status & SGX_EVENT_TIMER_BIT))
		ret = -EIO;
	if (ret) {
		dev_err(dev, "timer IRQ test failed: %d, event status %#010x\n", ret, status);
		dev_err(dev, "timer control %#010x, host mask %#010x, counter %#010x -> %#010x\n",
			armed, mask, count_before, count_after);
	} else {
		dev_info(dev, "timer IRQ %d received and cleared, event status %#010x\n",
			 irq, test.status);
	}

restore_reset:
	writel(reset, regs + SGX_SOFT_RESET);
	return ret;
}

static void sgx_test_timer_rate(struct device *dev, void __iomem *regs, struct clk *clk)
{
	static const unsigned int intervals_us[] = { 2000, 5000, 10000 };
	unsigned long clk_rate = clk_get_rate(clk);
	u64 first_before, first_after, last_before, last_after;
	u32 first, last;

	if (clk_rate)
		dev_info(dev, "timer test CCF rate %lu Hz\n", clk_rate);
	else
		dev_info(dev, "timer test CCF rate unavailable\n");

	for (unsigned int i = 0; i < ARRAY_SIZE(intervals_us); i++) {
		u64 elapsed, ticks_per_sec;
		unsigned int delay = intervals_us[i];

		first_before = ktime_get_raw_ns();
		first = readl(regs + SGX_TIMER_COUNTER);
		first_after = ktime_get_raw_ns();

		usleep_range(delay, delay + 200);

		last_before = ktime_get_raw_ns();
		last = readl(regs + SGX_TIMER_COUNTER);
		last_after = ktime_get_raw_ns();

		elapsed = last_before - first_after +
			  ((first_after - first_before) + (last_after - last_before)) / 2;
		ticks_per_sec = div64_u64((u64)(u32)(last - first) * NSEC_PER_SEC, elapsed);
		dev_info(dev,
			 "timer sample %u: %#010x [%llu,%llu] -> %#010x [%llu,%llu] raw ns, %llu ticks/s\n",
			 i + 1, first, first_before, first_after, last, last_before, last_after,
			 ticks_per_sec);
	}
}

/*
 * The identification driver never schedules work. Refuse to cut the
 * clock if another owner left a directory, a request or an event live.
 * A quiet core is not proof of write completion beyond the GPU.
 */
static bool sgx_core_idle(void __iomem *regs)
{
	return !readl(regs + SGX_SOFT_RESET) &&
	       !readl(regs + SGX_CLKGATECTL) && !readl(regs + SGX_CLKGATECTL2) &&
	       readl(regs + SGX_BIF_CTRL) == SGX_BIF_CTRL_BYPASS &&
	       !readl(regs + SGX_BIF_DIR_LIST_BASE0) &&
	       !(readl(regs + SGX_BIF_MEM_REQ_STATUS) & SGX_BIF_MEM_REQ_READS) &&
	       !(readl(regs + SGX_BIF_INT_STATUS) & SGX_BIF_INT_FAULT) &&
	       !readl(regs + SGX_EVENT_PDS_ENABLE) && !readl(regs + SGX_EVENT_TIMER) &&
	       !readl(regs + SGX_EVENT_HOST_ENABLE) && !readl(regs + SGX_EVENT_HOST_ENABLE2) &&
	       !readl(regs + SGX_EVENT_STATUS) && !readl(regs + SGX_EVENT_STATUS2);
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_TIMER_RATE_TEST) && \
	IS_BUILTIN(CONFIG_COMMON_CLK_MT8377_MMSYS) && \
	!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_MMU_TEST) && \
	!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_IRQ_TEST)
static bool timer_active;
module_param(timer_active, bool, 0600);
MODULE_PARM_DESC(timer_active, "Sample the rootless timer with internal clocks active");

static int sgx_test_active_timer(struct device *dev, void __iomem *regs, struct clk *clk)
{
	u32 baseline, status;
	int ret;

	if (!READ_ONCE(timer_active))
		return 0;
	if (!sgx_core_idle(regs))
		return -EBUSY;
	ret = mt8377_mmsys2_read_gpu_idle(dev, &baseline);
	if (ret || !(baseline & BIT(0)))
		return ret ?: -EBUSY;

	/* The first clock control alone has previously cleared MFG_IDLE. */
	writel(SGX531_DONOR_CLKGATECTL, regs + SGX_CLKGATECTL);
	ret = mt8377_mmsys2_read_gpu_idle(dev, &status);
	if (!ret && (readl(regs + SGX_CLKGATECTL) != SGX531_DONOR_CLKGATECTL ||
		     (status & BIT(0))))
		ret = -EIO;
	if (!ret) {
		dev_info(dev, "rootless timer, MFG status %#x -> %#x\n", baseline, status);
		sgx_test_timer_rate(dev, regs, clk);
	}
	writel(0, regs + SGX_CLKGATECTL);
	if (!sgx_core_idle(regs) || mt8377_mmsys2_read_gpu_idle(dev, &status) ||
	    status != baseline)
		return dev_err_probe(dev, -EIO, "GPU clock test did not restore idle\n");

	dev_info(dev, "rootless timer restored MFG status %#x\n", status);
	return ret;
}
#else
static int sgx_test_active_timer(struct device *dev, void __iomem *regs, struct clk *clk)
{
	return 0;
}
#endif

static void sgx_clock_release(void *data)
{
	struct sgx_device *sgx = data;

	if (sgx->enabled && !sgx->root && !sgx->isolated && !sgx->clk_fault) {
		clk_disable_unprepare(sgx->clk);
		sgx->enabled = false;
	}
}

/*
 * An asserted clear event coexists with MFG_IDLE. Veto a local stop
 * while either wrapper, the cache state machine or an operation is
 * active. None of these bits certifies completion of downstream writes.
 */
#define GDC_STATE	0x00
#define GDC_OP		0x04
#define GDC_ACTIVITY	GENMASK(11, 0)
#define GDC_QUIESCENT	BIT(3)

static bool sgx_gdc_busy(struct sgx_device *sgx)
{
	if (!sgx->enabled || !sgx->gdc)
		return false;

	return readl(sgx->gdc + GDC_OP) ||
	       (readl(sgx->gdc + GDC_STATE) & GDC_ACTIVITY) != GDC_QUIESCENT;
}

static bool sgx_stop_blocked(struct sgx_device *sgx)
{
	lockdep_assert_held(&sgx->clk_lock);
	return (sgx->enabled && sgx->identified && !sgx_core_idle(sgx->regs)) ||
	       sgx_gdc_busy(sgx);
}

static int sgx_runtime_suspend(struct device *dev)
{
	struct sgx_device *sgx = dev_get_drvdata(dev);

	guard(mutex)(&sgx->clk_lock);
	if (READ_ONCE(sgx->root) || sgx->isolated || sgx->clk_fault || sgx_stop_blocked(sgx))
		return -EBUSY;
	sgx_clock_release(sgx);
	return 0;
}

static int sgx_clock_enable(struct device *dev)
{
	struct sgx_device *sgx = dev_get_drvdata(dev);
	void __iomem *regs = sgx->regs;
	bool switching = sgx->isolated;
	u32 id, revision;
	int ret;

	ret = clk_prepare_enable(sgx->clk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable GPU clock\n");
	sgx->enabled = true;
	/* Reconnect the interface before any access to the core. */
	if (switching) {
		ret = mt8377_mmsys2_gpu_protect(sgx->clk, false);
		if (ret) {
			sgx->clk_fault = true;
			return dev_err_probe(dev, ret, "GPU interface did not reopen\n");
		}
		WRITE_ONCE(sgx->isolated, false);
	}
	ret = reset_control_status(sgx->rst);
	if (ret) {
		ret = dev_err_probe(dev, ret < 0 ? ret : -EBUSY, "GPU reset unavailable\n");
		goto release;
	}

	id = readl(regs + SGX_CORE_ID);
	revision = readl(regs + SGX_CORE_REVISION);
	if (FIELD_GET(SGX_CORE_ID_MODEL, id) != MT8377_SGX_CORE_ID) {
		dev_err(dev, "unexpected GPU ID %#010x revision %#010x\n", id, revision);
		ret = -ENODEV;
	} else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_TIMER_RATE_TEST)) {
		if (revision != MT8377_SGX_REV_110)
			ret = -ENODEV;
		else {
			sgx_test_timer_rate(dev, regs, sgx->clk);
			ret = sgx_test_active_timer(dev, regs, sgx->clk);
		}
	}
	if (ret)
		goto release;

#ifdef CONFIG_DRM_POWERVR_SGX_EVENT_KUNIT_TEST
	/* Software-only rejection after a real protected restart and ID check. */
	if (switching && sgx->reject_restart) {
		sgx->reject_restart = false;
		sgx->rejected_rate = clk_get_rate(sgx->clk);
		ret = -ECANCELED;
		goto release;
	}
	/* Exclude the clock stop and diagnostic startup reads from the new OPP. */
	sgx_load_reset(&sgx->load);
#endif
	return 0;

release:
	/*
	 * Restart already reopened the slave port for identification. A
	 * retry at the previous rate needs another protected stop. Consult
	 * only the independent cache and wrapper after an identification
	 * error. If protection fails, keep the clocks and power.
	 */
	if (switching) {
		int err = sgx_gdc_busy(sgx) ? -EBUSY :
			  mt8377_mmsys2_gpu_protect(sgx->clk, true);

		if (err) {
			if (err == -EUCLEAN)
				WRITE_ONCE(sgx->isolated, true);
			sgx->clk_fault = true;
			return dev_err_probe(dev, -EIO, "GPU rollback protection failed: %d\n", err);
		}
	}
	sgx_clock_release(sgx);
	if (switching)
		WRITE_ONCE(sgx->isolated, true);
	return ret;
}

static int sgx_runtime_resume(struct device *dev)
{
	struct sgx_device *sgx = dev_get_drvdata(dev);

	guard(mutex)(&sgx->clk_lock);
	if (sgx->clk_fault)
		return -EIO;
	return sgx_clock_enable(dev);
}

#ifdef CONFIG_DRM_POWERVR_SGX_EVENT_KUNIT_TEST
static int sgx_event_status(struct device *dev, struct devfreq_dev_status *stat);

static bool event_live;
module_param(event_live, bool, 0400);
MODULE_PARM_DESC(event_live, "An SGX event timer interval is in progress");
static atomic64_t event_switch;

static int sgx_event_switch_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%lld\n", atomic64_read(&event_switch));
}

static const struct kernel_param_ops sgx_event_switch_ops = {
	.get = sgx_event_switch_get,
};

module_param_cb(event_switch, &sgx_event_switch_ops, NULL, 0400);
MODULE_PARM_DESC(event_switch, "Monotonic nanoseconds at the last diagnostic clock stop");
#endif

static bool sgx_clock_stopped(struct sgx_device *sgx)
{
	lockdep_assert_held(&sgx->clk_lock);
	if (sgx->enabled)
		return false;

	/* Only the named clock set can hold the cache across a protected stop. */
	return !sgx->cache_clks[0].clk ||
	       (sgx->isolated && !mt8377_mmsys2_gpu_stopped(sgx->clk));
}

/*
 * Runtime PM can hold the identification device on with no work in
 * flight. Keep the domain and LARB references, but stop the coupled
 * GPU clocks before reparenting. The render driver cannot use this
 * contract. Neither can a probe that has published a BIF directory.
 */
static int sgx_config_clks(struct device *dev, struct opp_table *table,
			   struct dev_pm_opp *opp, void *data, bool down)
{
	struct sgx_device *sgx = dev_get_drvdata(dev);
	unsigned long old;
	int ret;

	guard(mutex)(&sgx->clk_lock);
	if (sgx->clk_fault)
		return -EIO;
	if (!opp || READ_ONCE(sgx->root) || (sgx->enabled && !sgx->identified))
		return -EBUSY;
	if (!sgx->enabled)
		return dev_pm_opp_config_clks_simple(dev, table, opp, data, down);

	old = clk_get_rate(sgx->clk);
	if (!old)
		return -EIO;
	if (old == dev_pm_opp_get_freq(opp))
		return 0;
	if (sgx_stop_blocked(sgx)) {
#ifdef CONFIG_DRM_POWERVR_SGX_EVENT_KUNIT_TEST
		sgx->cache_vetoes++;
#endif
		return -EBUSY;
	}

	/*
	 * Keep both shared SRAM clocks running while the MFG gates and
	 * AXI way close for a parent change. The core clock also holds
	 * these gates when prepared. Drop the extra votes only with
	 * the core clock back on. Older descriptions have the core alone.
	 */
	if (sgx->cache_clks[0].clk) {
		ret = clk_bulk_prepare_enable(ARRAY_SIZE(sgx->cache_clks), sgx->cache_clks);
		if (ret)
			return ret;
		ret = mt8377_mmsys2_gpu_protect(sgx->clk, true);
		if (ret) {
			if (ret == -EUCLEAN) {
				WRITE_ONCE(sgx->isolated, true);
				sgx->clk_fault = true;
			}
			goto drop_cache;
		}
	}

#ifdef CONFIG_DRM_POWERVR_SGX_EVENT_KUNIT_TEST
	if (atomic64_xchg(&sgx->event_request, 0))
		atomic64_set(&event_switch, ktime_get_ns());
#endif
	sgx_clock_release(sgx);
	if (sgx->cache_clks[0].clk)
		WRITE_ONCE(sgx->isolated, true);
	if (!sgx_clock_stopped(sgx)) {
		dev_err(dev, "GPU clock stop not confirmed\n");
		sgx->clk_fault = true;
		return -EIO;
	}

	ret = dev_pm_opp_config_clks_simple(dev, table, opp, data, down);
	if (!ret && clk_get_rate(sgx->clk) != dev_pm_opp_get_freq(opp))
		ret = -EIO;
	if (!ret)
		ret = sgx_clock_enable(dev);
	if (ret && !sgx->clk_fault &&
	    (!sgx_clock_stopped(sgx) || clk_set_rate(sgx->clk, old) ||
	     clk_get_rate(sgx->clk) != old || sgx_clock_enable(dev))) {
		dev_err(dev, "Failed to restore GPU clock at %lu Hz\n", old);
		sgx->clk_fault = true;
		ret = -EIO;
	}

drop_cache:
	if (sgx->cache_clks[0].clk && sgx->enabled)
		clk_bulk_disable_unprepare(ARRAY_SIZE(sgx->cache_clks), sgx->cache_clks);

	return ret;
}

static int sgx_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct sgx_device *sgx = dev_get_drvdata(dev);

#ifdef CONFIG_DRM_POWERVR_SGX_EVENT_KUNIT_TEST
	/* devfreq_set_target() samples the old rate before ->target(). */
	if (smp_load_acquire(&event_live))
		atomic64_cmpxchg(&sgx->event_request, 0, ktime_get_ns());
#endif
	guard(mutex)(&sgx->clk_lock);
	if (sgx->clk_fault)
		return -EIO;
	*freq = clk_get_rate(sgx->clk);
	return *freq ? 0 : -EIO;
}

static int sgx_probe(struct platform_device *pdev)
{
	static const struct sgx_devfreq_ops ops = {
		.supports_cooling = !IS_ENABLED(CONFIG_DRM_POWERVR_SGX_MMU_TEST) &&
				    !IS_ENABLED(CONFIG_DRM_POWERVR_SGX_IRQ_TEST),
		.config_clks = sgx_config_clks,
		.get_cur_freq = sgx_get_cur_freq,
#ifdef CONFIG_DRM_POWERVR_SGX_EVENT_KUNIT_TEST
		.get_dev_status = sgx_event_status,
#endif
	};
	struct device *dev = &pdev->dev;
	struct sgx_device *sgx;
	struct resource *res;
	void __iomem *regs;
	u32 revision;
	int ret;

	sgx = devm_kzalloc(dev, sizeof(*sgx), GFP_KERNEL);
	if (!sgx)
		return -ENOMEM;
	mutex_init(&sgx->clk_lock);
	platform_set_drvdata(pdev, sgx);
	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	sgx->regs = regs;

	/* Older trees describe only the core register window. */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		if (resource_size(res) < 0x60)
			return -EINVAL;
		sgx->gdc = devm_ioremap_resource(dev, res);
		if (IS_ERR(sgx->gdc))
			return PTR_ERR(sgx->gdc);
	}

	sgx->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(sgx->clk))
		return dev_err_probe(dev, PTR_ERR(sgx->clk), "failed to get GPU clock\n");

	if (of_property_present(dev->of_node, "clock-names")) {
		sgx->cache_clks[0].id = "gdc";
		sgx->cache_clks[1].id = "gdc-half";
		ret = devm_clk_bulk_get(dev, ARRAY_SIZE(sgx->cache_clks), sgx->cache_clks);
		if (ret)
			return dev_err_probe(dev, ret, "failed to get cache clocks\n");
	}

	sgx->rst = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(sgx->rst))
		return dev_err_probe(dev, PTR_ERR(sgx->rst), "failed to get GPU reset\n");

	ret = mtk_smi_larb_link(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot link GPU arbiter\n");

	/* Balance an active clock even if a user disabled autosuspend. */
	ret = devm_add_action_or_reset(dev, sgx_clock_release, sgx);
	if (ret)
		return ret;
	ret = sgx_devfreq_init(dev, sgx->clk, &ops);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	revision = readl(regs + SGX_CORE_REVISION);
	dev_info(dev, "SGX531 core ID %#010x revision %#010x\n",
		 readl(regs + SGX_CORE_ID), revision);
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_MMU_TEST))
		dev_dbg(dev, "BIF control %08x, status %08x, fault %08x, directory %08x, requests %08x\n",
			readl(regs + SGX_BIF_CTRL), readl(regs + SGX_BIF_INT_STATUS),
			readl(regs + SGX_BIF_FAULT), readl(regs + SGX_BIF_DIR_LIST_BASE0),
			readl(regs + SGX_BIF_MEM_REQ_STATUS));

	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_IRQ_TEST))
		ret = sgx_test_timer_irq(pdev, regs);

	if (!ret && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_MMU_TEST)) {
		if (revision != MT8377_SGX_REV_110)
			ret = -ENODEV;
		else
			ret = sgx_test_directory(pdev, regs);
	}

	/*
	 * Stay bound even on a failed diagnostic. Losing the device would
	 * drop PM and allow a second owner to reuse the GPU address space.
	 */
	if (sgx->root) {
		if (ret)
			dev_err(dev, "GPU diagnostic failed after publication: %d\n", ret);
		dev_warn(dev, "retaining %zu DMA bytes and GPU power until cold recovery\n",
			 sgx->root->size);
		return 0;
	}

	if (!ret) {
		guard(mutex)(&sgx->clk_lock);
		sgx->identified = true;
	}
	pm_runtime_put_sync(dev);
	return ret;
}

static int sgx_prepare(struct device *dev)
{
	struct sgx_device *sgx = dev_get_drvdata(dev);

	guard(mutex)(&sgx->clk_lock);
	return READ_ONCE(sgx->root) || sgx->isolated || sgx->clk_fault ? -EBUSY : 0;
}

static const struct dev_pm_ops sgx_pm_ops = {
	.prepare = sgx_prepare,
	RUNTIME_PM_OPS(sgx_runtime_suspend, sgx_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id sgx_of_match[] = {
	{ .compatible = "mediatek,mt8377-gpu" },
	{ .compatible = "mediatek,mt8377-sgx531" },
	{ }
};

static struct platform_driver sgx_driver = {
	.probe = sgx_probe,
	.driver = {
		.name = "powervr-sgx",
		.of_match_table = sgx_of_match,
		.pm = pm_ptr(&sgx_pm_ops),
		.suppress_bind_attrs = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_MMU_TEST),
	},
};
builtin_platform_driver(sgx_driver);

#ifdef CONFIG_DRM_POWERVR_SGX_KUNIT_TEST
#include "powervr-sgx-test.c"
#endif

#ifdef CONFIG_DRM_POWERVR_SGX_EVENT_KUNIT_TEST
#include "powervr-sgx-event-test.c"
#endif
