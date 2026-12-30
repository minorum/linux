// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * The SGX5xx cores this driver knows. A core that is not listed is refused
 * before any register write: on an unknown core the driver can't tell which
 * register writes are safe.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/sizes.h>

#include "pvrsgx_cmd_defs.h"
#include "pvrsgx_core.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_hw.h"

bool pvrsgx_allow_unisolated;
module_param_named(allow_unisolated, pvrsgx_allow_unisolated, bool, 0444);
MODULE_PARM_DESC(allow_unisolated,
		 "Run a single-context core (SGX530, SGX531), where clients can reach the firmware and each other's commands (default off)");

/*
 * The experimental SGX544 (docs/CORES.md, the gating): off by default, so the
 * driver leaves the core alone, its clocks, reset and registers untouched,
 * unless this asks for it.
 */
static bool pvrsgx_enable_sgx544;
module_param_named(sgx544, pvrsgx_enable_sgx544, bool, 0444);
MODULE_PARM_DESC(sgx544,
		 "Run the experimental SGX544 (Allwinner A31), whose client code is not validated and whose clients are not isolated (default off)");

/* The experimental SGX535 (docs/CORES.md, the gating), as the SGX544. */
static bool pvrsgx_enable_sgx535;
module_param_named(sgx535, pvrsgx_enable_sgx535, bool, 0444);
MODULE_PARM_DESC(sgx535,
		 "Run the experimental SGX535 (Intel CE4100; needs DRM_POWERVR_SGX_SGX535) (default off)");

/* The SGX531 in bring-up (docs/CORES.md, the gating), as the SGX544. */
static bool pvrsgx_enable_sgx531;
module_param_named(sgx531, pvrsgx_enable_sgx531, bool, 0444);
MODULE_PARM_DESC(sgx531,
		 "Run the SGX531 in bring-up (MediaTek MT8377; needs allow_unisolated=1) (default off)");

static const struct pvrsgx_core_regs sgx545_regs = {
	.core_id = SGX_CR_CORE_ID,
	.core_revision = SGX_CR_CORE_REVISION,
	.clkgatectl_units = SGX_CR_CLKGATECTL_UNITS,
	.clkgatectl_dpm = SGX_CR_CLKGATECTL_DPM_CLKG,
	.clkgatectl2 = SGX_CR_CLKGATECTL2,
	.clkgatectl2_units = SGX_CR_CLKGATECTL2_UNITS,
	.clkgatestatus = SGX_CR_CLKGATESTATUS,
	.clkgatestatus_dpm = SGX_CR_CLKGATESTATUS_DPM_CLKS,
	.clkgatectlovr = 0x000c,
	.soft_reset_bif = SGX_CR_SOFT_RESET_BIF_RESET,
	.soft_reset_cores = SGX_CR_SOFT_RESET_DPM_RESET | SGX_CR_SOFT_RESET_TA_RESET |
			    SGX_CR_SOFT_RESET_USE_RESET | SGX_CR_SOFT_RESET_ISP_RESET |
			    SGX_CR_SOFT_RESET_TSP_RESET,
	.event_kick2 = SGX_CR_EVENT_KICK2,
	.event_kick2_now = SGX_CR_EVENT_KICK2_NOW,
	.use_code_base0 = SGX_CR_USE_CODE_BASE_0,
	.pds_exec_base = SGX_CR_PDS_EXEC_BASE,
	.bif_int_stat_fault_req = SGX_CR_BIF_INT_STAT_FAULT_REQ,
	.bif_int_stat_fault_type = SGX_CR_BIF_INT_STAT_FAULT_TYPE,
	.bif_fault_addr = SGX_MMU_ADDR_MASK,
	.bif_bank_set = SGX_CR_BIF_BANK_SET,
	.bif_bank0 = SGX_CR_BIF_BANK0,
	.bif_mem_req_stat = SGX_CR_BIF_MEM_REQ_STAT,
	.use_code_base_dm_shift = 25,
	.use_code_base_addr_shift = 7,
	.cr_b30 = 0x0b30,
	.event_pds_enable = SGX545_CR_EVENT_PDS_ENABLE,
	.event_pds_enable_all = SGX545_CR_EVENT_PDS_ENABLE_ALL,
	.event_pds_base = SGX545_CR_EVENT_PDS_BASE,
	.event_pds_data0 = SGX545_CR_EVENT_PDS_DATA0,
	.event_pds_data1 = SGX545_CR_EVENT_PDS_DATA1,
	.edm_task_reg0 = SGX545_CR_EDM_TASK_REG0,
	.edm_task_reg1 = SGX545_CR_EDM_TASK_REG1,
	.dpm_progress = { SGX545_CR_DPM_TA_HEAD, SGX545_CR_DPM_3D_HEAD,
			  SGX545_CR_DPM_TA_PAGES, SGX545_CR_DPM_GBL_PAGES },
};

/* Each heap runs to the next one's base. */
static const struct pvrsgx_heap_layout sgx545_heaps = {
	.params_3d = { PVRSGX_HEAP_3D_PARAMS, PVRSGX_HEAP_TA_DATA },
	.ta_data = { PVRSGX_HEAP_TA_DATA, PVRSGX_HEAP_SYNC },
	.sync = { PVRSGX_HEAP_SYNC, PVRSGX_HEAP_PDS_PIXEL },
	.pds_pixel = { PVRSGX_HEAP_PDS_PIXEL, PVRSGX_HEAP_KERNEL_CODE },
	.kernel_code = { PVRSGX_HEAP_KERNEL_CODE, PVRSGX_HEAP_PDS_VERTEX },
	.pds_vertex = { PVRSGX_HEAP_PDS_VERTEX, PVRSGX_HEAP_KERNEL_DATA },
	.kernel_data = { PVRSGX_HEAP_KERNEL_DATA, PVRSGX_HEAP_USSE_PIXEL },
	.usse_pixel = { PVRSGX_HEAP_USSE_PIXEL,
			PVRSGX_HEAP_USSE_PIXEL + PVRSGX_HEAP_USSE_PIXEL_SIZE },
	.usse_vertex = { PVRSGX_HEAP_USSE_VERTEX,
			 PVRSGX_HEAP_USSE_VERTEX + PVRSGX_HEAP_USSE_VERTEX_SIZE },
	.general = { PVRSGX_HEAP_GENERAL, PVRSGX_HEAP_TEXTURE },
	.texture = { PVRSGX_HEAP_TEXTURE, SZ_4G },
	.pb_max_pages = 0x8000,
	.usse_window_log2 = PVRSGX_USSE_WINDOW_LOG2,
};

/*
 * Init script part 2, written in this order. Most of these registers have no
 * name in the GPL header.
 */
static const struct pvrsgx_core_init_reg sgx545_init_regs[] = {
	{ 0x818, 0x7ff }, { 0x810, 1 }, { 0x814, 0xffff },
	{ SGX_CR_EVENT_HOST_ENABLE, SGX_CR_EVENT_STATUS_SW_EVENT },
	{ SGX_CR_EVENT_HOST_ENABLE2, 0 },
	{ 0x13c, 0 }, { 0xa7c, 0 }, { 0xa80, 0 }, { 0xa74, 0x208200 }, { 0x4e8, 0x100 },
	{ 0xa78, 0x2c }, { 0xaac, 0x45 }, { 0xabc, 0xe }, { 0x800, 0x30 }, { 0x804, 0xffff },
	{ 0xa00, 0x7c000 },
};

/*
 * SGX530 (TI OMAP3630), from the GPL sgx530defs.h.
 * It has no CLKGATECTL2, EVENT_KICK2 or BIF bank registers. The event PDS
 * registers aren't in the GPL header: the SGX545's offsets, a guess here,
 * checked by reading back before the first kick.
 */
static const struct pvrsgx_core_regs sgx530_regs = {
	.core_id = 0x0010,
	.core_revision = 0x0014,
	/* 2D b0-1, ISP b4-5, TSP b8-9, TA b12-13, DPM b16-17, USE b20-21 */
	.clkgatectl_units = 0x00333333,
	.clkgatectl_dpm = GENMASK(17, 16),
	.clkgatestatus = 0x0004,
	.clkgatestatus_dpm = BIT(16),
	.clkgatectlovr = 0x0008,
	.pds_inv2 = 0x0ad8,
	.pds_inv3 = 0x0adc,
	.soft_reset_bif = BIT(0),
	/* 2D b1, DPM b2, TA b3, USE b4, ISP b5, TSP b6 */
	.soft_reset_cores = GENMASK(6, 1),
	.use_code_base0 = SGX_CR_USE_CODE_BASE_0,
	.pds_exec_base = SGX_CR_PDS_EXEC_BASE,
	/* Named in the GPL header; its debug dump reads it. */
	.pds_pc_base = 0x0b2c,
	.bif_int_stat_fault_req = GENMASK(13, 0),
	.bif_int_stat_fault_type = BIT(14),	/* read or write */
	.bif_fault_addr = GENMASK(27, 12),
	.use_code_base_dm_shift = 24,
	/* 256-byte units: the EDM fetches at field << 8. */
	.use_code_base_addr_shift = 8,
	.event_pds_enable = SGX545_CR_EVENT_PDS_ENABLE,
	.event_pds_enable_all = SGX545_CR_EVENT_PDS_ENABLE_ALL,
	.event_pds_base = SGX545_CR_EVENT_PDS_BASE,
	.event_pds_data0 = SGX545_CR_EVENT_PDS_DATA0,
	.event_pds_data1 = SGX545_CR_EVENT_PDS_DATA1,
};

/* Init script part 2 for the SGX530: the host's interrupt, and one SGX545 write. */
static const struct pvrsgx_core_init_reg sgx530_init_regs[] = {
	{ SGX_CR_EVENT_HOST_ENABLE, SGX_CR_EVENT_STATUS_SW_EVENT },
	{ SGX_CR_EVENT_HOST_ENABLE2, 0 },
	/*
	 * DMS_CTRL: 32 vertex and EDM tasks, 63 pixel tasks. Without it the PDS
	 * fetches nothing; at 32 pixel tasks, frames whose objects hide part of
	 * each other stall (docs/log 2026-12-03-0600).
	 */
	{ 0xa74, 0x2083f0 },
};

/*
 * 256 MiB, every heap on a 4 MiB directory entry. From PDS pixel up, the
 * bases of the GPL SGX530 sgxconfig.h: kernel code above both PDS
 * heaps, within the 64 MiB the EDM reaches past PDS_EXEC_BASE. The texture
 * heap, which that layout lacks, is the top of its general heap.
 */
static const struct pvrsgx_heap_layout sgx530_heaps = {
	.general = { 0x01800000, 0x05000000 },
	.texture = { 0x05000000, 0x08400000 },
	.params_3d = { 0x08400000, 0x0c400000 },
	.ta_data = { 0x0c400000, 0x0d400000 },
	.sync = { 0x0d400000, 0x0d800000 },
	.pds_pixel = { 0x0d800000, 0x0e000000 },
	.pds_vertex = { 0x0e000000, 0x0e800000 },
	.kernel_code = { 0x0ec00000, 0x0f000000 },
	.kernel_data = { 0x0f000000, 0x0f400000 },
	.usse_pixel = { 0x0f400000, 0x0f900000 },
	.usse_vertex = { 0x0fc00000, 0x0fe00000 },
	/* Half the 64 MiB heap, as the SGX545's: the rest holds the free list and VM objects. */
	.pb_max_pages = 0x2000,
	/* 32 KiB: a DOUTU reaches no further on this core (docs/PDS.md, SGX530). */
	.usse_window_log2 = 15,
};

/*
 * SGX531 (MediaTek MT8377), from the GPL sgx531defs.h: the SGX545's clock
 * registers, a soft reset of its own, the SGX530's one directory list and code
 * bases. The event PDS registers were read back, and the clock gating and the
 * event enable were run, on the board (docs/porting/cores/sgx531.md).
 */
static const struct pvrsgx_core_regs sgx531_regs = {
	.core_id = 0x0020,
	.core_revision = 0x0024,
	/* Ten units, b0-19. The one kept on here is the TE (b6-7), not the DPM. */
	.clkgatectl_units = GENMASK(19, 0),
	.clkgatectl_dpm = GENMASK(7, 6),
	.clkgatectl2 = SGX_CR_CLKGATECTL2,
	.clkgatectl2_units = GENMASK(21, 0),
	.clkgatestatus = SGX_CR_CLKGATESTATUS,
	.clkgatestatus_dpm = BIT(3),
	.clkgatectlovr = 0x000c,
	.pds_inv3 = 0x0adc,
	.soft_reset_bif = SGX_CR_SOFT_RESET_BIF_RESET,
	.soft_reset_cores = GENMASK(17, 1),
	.event_kick2 = 0x0ac0,
	.event_kick2_now = SGX_CR_EVENT_KICK2_NOW,
	.use_code_base0 = SGX_CR_USE_CODE_BASE_0,
	.pds_exec_base = SGX_CR_PDS_EXEC_BASE,
	.bif_int_stat_fault_req = GENMASK(13, 0),
	.bif_int_stat_fault_type = BIT(14),	/* read or write */
	.bif_fault_addr = GENMASK(27, 12),
	.bif_mem_req_stat = SGX_CR_BIF_MEM_REQ_STAT,
	.bif_mem_req_stat_reads = GENMASK(7, 0),
	.use_code_base_dm_shift = 24,
	.use_code_base_addr_shift = 8,
	.event_pds_enable = SGX545_CR_EVENT_PDS_ENABLE,
	/* b14 reads back 0. */
	.event_pds_enable_all = SGX545_CR_EVENT_PDS_ENABLE_ALL | BIT(14),
	.event_pds_base = SGX545_CR_EVENT_PDS_BASE,
	.event_pds_data0 = SGX545_CR_EVENT_PDS_DATA0,
	.event_pds_data1 = SGX545_CR_EVENT_PDS_DATA1,
};

/* Init script part 2 for the SGX531: the host's interrupt, and the SGX545's 0xa74. */
static const struct pvrsgx_core_init_reg sgx531_init_regs[] = {
	{ SGX_CR_EVENT_HOST_ENABLE, SGX_CR_EVENT_STATUS_SW_EVENT },
	{ SGX_CR_EVENT_HOST_ENABLE2, 0 },
	{ 0xa74, 0x208200 },
};

/*
 * The SGX535's: the SGX545's addresses with 32 KiB code windows. Its DOUTU
 * reaches no further, as the SGX530's: code 0x7000 bytes in failed on a
 * CE4100 (docs/porting/cores/sgx535.md, 2026-12-26).
 */
static const struct pvrsgx_heap_layout sgx535_heaps = {
	.params_3d = { PVRSGX_HEAP_3D_PARAMS, PVRSGX_HEAP_TA_DATA },
	.ta_data = { PVRSGX_HEAP_TA_DATA, PVRSGX_HEAP_SYNC },
	.sync = { PVRSGX_HEAP_SYNC, PVRSGX_HEAP_PDS_PIXEL },
	.pds_pixel = { PVRSGX_HEAP_PDS_PIXEL, PVRSGX_HEAP_KERNEL_CODE },
	.kernel_code = { PVRSGX_HEAP_KERNEL_CODE, PVRSGX_HEAP_PDS_VERTEX },
	.pds_vertex = { PVRSGX_HEAP_PDS_VERTEX, PVRSGX_HEAP_KERNEL_DATA },
	.kernel_data = { PVRSGX_HEAP_KERNEL_DATA, PVRSGX_HEAP_USSE_PIXEL },
	.usse_pixel = { PVRSGX_HEAP_USSE_PIXEL,
			PVRSGX_HEAP_USSE_PIXEL + PVRSGX_HEAP_USSE_PIXEL_SIZE },
	.usse_vertex = { PVRSGX_HEAP_USSE_VERTEX,
			 PVRSGX_HEAP_USSE_VERTEX + PVRSGX_HEAP_USSE_VERTEX_SIZE },
	.general = { PVRSGX_HEAP_GENERAL, PVRSGX_HEAP_TEXTURE },
	.texture = { PVRSGX_HEAP_TEXTURE, SZ_4G },
	.pb_max_pages = 0x8000,
	.usse_window_log2 = 15,
};

/*
 * SGX535 (Intel CE4100), from the GPL sgx535defs.h: the SGX530's identity,
 * clock and reset registers, the SGX545's BIF with 16 directory lists and
 * banks, one kick. The event PDS registers are the SGX545's, read back before
 * the first kick (docs/porting/cores/sgx535.md).
 */
static const struct pvrsgx_core_regs sgx535_regs = {
	.core_id = 0x0010,
	.core_revision = 0x0014,
	/* 2D b0-1, ISP b4-5, TSP b8-9, TA b12-13, DPM b16-17, USE b20-21 */
	.clkgatectl_units = 0x00333333,
	.clkgatectl_dpm = GENMASK(17, 16),
	.clkgatestatus = 0x0004,
	.clkgatestatus_dpm = BIT(16),
	.clkgatectlovr = 0x0008,
	.pds_inv2 = 0x0ad8,
	.pds_inv3 = 0x0adc,
	.soft_reset_bif = BIT(0),
	/* 2D b1, DPM b2, TA b3, USE b4, ISP b5, TSP b6 */
	.soft_reset_cores = GENMASK(6, 1),
	.use_code_base0 = SGX_CR_USE_CODE_BASE_0,
	.pds_exec_base = SGX_CR_PDS_EXEC_BASE,
	.pds_pc_base = 0x0b2c,
	.bif_int_stat_fault_req = GENMASK(13, 0),
	.bif_int_stat_fault_type = BIT(14),	/* read or write */
	.bif_fault_addr = SGX_MMU_ADDR_MASK,
	.bif_bank_set = SGX_CR_BIF_BANK_SET,
	.bif_bank0 = SGX_CR_BIF_BANK0,
	.bif_mem_req_stat = SGX_CR_BIF_MEM_REQ_STAT,
	.bif_mem_req_stat_reads = SGX535_CR_BIF_MEM_REQ_STAT_READS,
	/* The SGX545's field: address in 128-byte units, data master at b25. */
	.use_code_base_dm_shift = 25,
	.use_code_base_addr_shift = 7,
	.event_pds_enable = SGX545_CR_EVENT_PDS_ENABLE,
	.event_pds_enable_all = SGX545_CR_EVENT_PDS_ENABLE_ALL,
	.event_pds_base = SGX545_CR_EVENT_PDS_BASE,
	.event_pds_data0 = SGX545_CR_EVENT_PDS_DATA0,
	.event_pds_data1 = SGX545_CR_EVENT_PDS_DATA1,
};

/*
 * Init script part 2 for the SGX535: the host's interrupt, then what the
 * vendor stack had left in these registers on a CE4100, read with the core
 * idle (docs/porting/cores/sgx535.md, "The vendor stack's init state"). 0x0804
 * starts a data cache invalidate.
 */
static const struct pvrsgx_core_init_reg sgx535_init_regs[] = {
	{ SGX_CR_EVENT_HOST_ENABLE, SGX_CR_EVENT_STATUS_SW_EVENT },
	{ SGX_CR_EVENT_HOST_ENABLE2, 0 },
	{ 0xca0, 0xc07c }, { 0x13c, 0 }, { 0xa7c, 0 }, { 0xa80, 0 },
	{ 0xa74, 0x093f8200 }, { 0xa78, 0 }, { 0xaac, 0x44 }, { 0xabc, 0x4c },
	{ SGX535_CR_0804, SGX535_CR_0804_INIT | SGX535_CR_0804_DC_INVAL },
	{ 0xa00, 0x7c000 }, { 0x630, 0 },
};

/*
 * SGX544 (the Allwinner A31's SGX544MP2), docs/porting/cores/sgx544-a31-plan.md
 * §1.2. The offsets are each core's, within its 16 KiB bank.
 */
static const struct pvrsgx_core_regs sgx544_regs = {
	.core_id = SGX544_CR_CORE_ID,
	.core_revision = SGX544_CR_CORE_REVISION,
	/*
	 * ISP, ISP2, TSP, TE, MTE, DPM, VDM, PDS, IDXFIFO, TA, BIF core, 2 bits
	 * each: every field automatic is 0x002aaaaa.
	 */
	.clkgatectl_units = GENMASK(21, 0),
	.clkgatectl_dpm = GENMASK(11, 10),
	.clkgatectl2 = SGX_CR_CLKGATECTL2,
	/*
	 * PBE, TCU L2, UCACHE L2, USE0, ITR0, TEX0 in b0-11; USE1, ITR1, TEX1 in
	 * b14-19; DCU L2, DCU1 and DCU0 L0/L1 in b22-27: automatic is 0x0a8a8aaa.
	 */
	.clkgatectl2_units = GENMASK(11, 0) | GENMASK(19, 14) | GENMASK(27, 22),
	.clkgatestatus = SGX_CR_CLKGATESTATUS,
	.clkgatestatus_dpm = SGX_CR_CLKGATESTATUS_DPM_CLKS,
	.clkgatectlovr = 0x000c,
	.pds_inv3 = 0x0adc,
	.soft_reset_bif = SGX_CR_SOFT_RESET_BIF_RESET,
	/* VDM b1 to UCACHEL2 b11, ITR b13 to DCU_L0L1 b19; b12 has no name */
	.soft_reset_cores = GENMASK(11, 1) | GENMASK(19, 13),
	.event_kick2 = 0x0ac0,
	.event_kick2_now = SGX_CR_EVENT_KICK2_NOW,
	/*
	 * EVENT_KICK starts no event task on this core; EVENT_KICK2 in core 0's
	 * bank does every time (sgx544-a31.md, "One event task per reset
	 * without fa440700"), so it is the CCB doorbell too.
	 */
	.host_kick2 = true,
	.use_code_base0 = SGX_CR_USE_CODE_BASE_0,
	/* Not in the SGX544's register set. */
	.pds_exec_base = 0,
	.bif_int_stat_fault_req = GENMASK(13, 0),
	/* Not known on this core: the SGX545's field. */
	.bif_int_stat_fault_type = SGX_CR_BIF_INT_STAT_FAULT_TYPE,
	.bif_fault_addr = SGX_MMU_ADDR_MASK,
	.bif_bank_set = SGX_CR_BIF_BANK_SET,
	/* EDM b0-3, TA b4-7, 3D b12-15, PTLA b16-19 */
	.bif_bank0 = SGX_CR_BIF_BANK0,
	.bif_ctrl_inval = SGX544_CR_BIF_CTRL_INVAL,
	.bif_ctrl_inval_all = SGX544_CR_BIF_CTRL_INVAL_ALL,
	/* Address b0-25, data master b26-27; the address unit is a guess. */
	.use_code_base_dm_shift = 26,
	.use_code_base_addr_shift = 6,
	.cr_b30 = 0x0b30,
	/* The SGX545's event PDS registers: a guess, read back before a kick. */
	.event_pds_enable = SGX545_CR_EVENT_PDS_ENABLE,
	.event_pds_enable_all = SGX545_CR_EVENT_PDS_ENABLE_ALL,
	.event_pds_base = SGX545_CR_EVENT_PDS_BASE,
	.event_pds_data0 = SGX545_CR_EVENT_PDS_DATA0,
	.event_pds_data1 = SGX545_CR_EVENT_PDS_DATA1,
};

/*
 * The SGX544MP2's window: the three master writes that switch the cores'
 * clocks on, then the master soft-reset pulse.
 */
static const struct pvrsgx_core_init_reg sgx544mp_clocks_on[] = {
	{ SGX544_CR_MASTER_CORE, SGX544_CR_MASTER_CORE_CLOCKS_ON_VAL },
	{ SGX544_CR_MASTER_CLKGATECTL_4020, SGX544_CR_MASTER_CLKGATECTL_4020_ON_VAL },
	{ SGX544_CR_MASTER_CLKGATECTL_4004, SGX544_CR_MASTER_CLKGATECTL_4004_ON_VAL },
};

static const struct pvrsgx_core_mp sgx544mp = {
	.window = SGX544MP_WINDOW_SIZE,
	.bank_size = SGX544MP_BANK_SIZE,
	.core0 = SGX544MP_CORE_BANK(0),
	.max_cores = SGX544MP_MAX_CORES,
	.master_core_id = SGX544_CR_MASTER_CORE_ID,
	.master_core_id_cores = SGX544_CR_MASTER_CORE_ID_CORES_MASK,
	.clocks_on = sgx544mp_clocks_on,
	.num_clocks_on = ARRAY_SIZE(sgx544mp_clocks_on),
	.master_soft_reset = SGX544_CR_MASTER_SOFT_RESET,
	.master_soft_reset_all = SGX544_CR_MASTER_SOFT_RESET_ALL_VAL,
	.master_bif_ctrl = SGX544_CR_MASTER_BIF_CTRL,
	/*
	 * The USSE invalidate request enable, set at the reset (sgx544-a31.md,
	 * "The master's bank").
	 */
	.slc_ctrl = SGX544_CR_MASTER_SLC_CTRL,
	.slc_ctrl_init = SGX544_CR_MASTER_SLC_CTRL_INIT,
	/* The bypass beside it: BYP_CC alone, so the CC's requests are cached. */
	.slc_ctrl_bypass = SGX544_CR_MASTER_SLC_CTRL_BYPASS,
	.slc_ctrl_bypass_init = SGX544_CR_MASTER_SLC_CTRL_BYPASS_INIT,
};

/* The SGX545's layout; each USE code base reaches 8 MiB on USSE2 cores (a guess). */
static const struct pvrsgx_heap_layout sgx544_heaps = {
	.params_3d = { PVRSGX_HEAP_3D_PARAMS, PVRSGX_HEAP_TA_DATA },
	.ta_data = { PVRSGX_HEAP_TA_DATA, PVRSGX_HEAP_SYNC },
	.sync = { PVRSGX_HEAP_SYNC, PVRSGX_HEAP_PDS_PIXEL },
	.pds_pixel = { PVRSGX_HEAP_PDS_PIXEL, PVRSGX_HEAP_KERNEL_CODE },
	.kernel_code = { PVRSGX_HEAP_KERNEL_CODE, PVRSGX_HEAP_PDS_VERTEX },
	.pds_vertex = { PVRSGX_HEAP_PDS_VERTEX, PVRSGX_HEAP_KERNEL_DATA },
	.kernel_data = { PVRSGX_HEAP_KERNEL_DATA, PVRSGX_HEAP_USSE_PIXEL },
	.usse_pixel = { PVRSGX_HEAP_USSE_PIXEL,
			PVRSGX_HEAP_USSE_PIXEL + PVRSGX_HEAP_USSE_PIXEL_SIZE },
	.usse_vertex = { PVRSGX_HEAP_USSE_VERTEX,
			 PVRSGX_HEAP_USSE_VERTEX + PVRSGX_HEAP_USSE_VERTEX_SIZE },
	.general = { PVRSGX_HEAP_GENERAL, PVRSGX_HEAP_TEXTURE },
	.texture = { PVRSGX_HEAP_TEXTURE, SZ_4G },
	.pb_max_pages = 0x8000,
	.usse_window_log2 = 23,
};

/*
 * Init script part 2 for the SGX544, written in this order at every start,
 * after the reset (mp_reset()) and before the init kick: the host's interrupt,
 * then the two registers a job runs with that the reset does not set --
 * 0x0a74 at the value the microkernel keeps across a transfer's own field, and
 * 0x0bb4 = 0, which sends the 3D's requests through directory list 0, the
 * running job's VM, instead of BIF_BANK0's 3D index. The rest of the stock
 * script belongs to starting the microkernel.
 */
static const struct pvrsgx_core_init_reg sgx544_init_regs[] = {
	{ SGX_CR_EVENT_HOST_ENABLE, SGX_CR_EVENT_STATUS_SW_EVENT },
	{ SGX_CR_EVENT_HOST_ENABLE2, 0 },
	{ SGX544_CR_0A74, SGX544_CR_0A74_INIT },
	{ SGX544_CR_0BB4, SGX544_CR_0BB4_LIST0 },
};

/*
 * Bring-up's one EDM task on the SGX544 (docs/porting/cores/sgx544-a31.md,
 * "Starting a task" and "The first task ran"): the event PDS values the stock
 * init writes in core 0's bank; the DOUTU words that ran the first task, code
 * base 15 and code offset 0 (the SGX530's word 0 has b21 too, which moved the
 * fetch to window offset 0x102000 here); code base 15 for the EDM's data
 * master 3; the pair the stock lockup check reads for EDM tasks in flight
 * (their XOR; each reads 0x00010000 at idle); and the BIF fault requestors
 * seen so far. Where word 0 takes a nonzero code offset, and in what unit, is
 * still unknown: offset 0 works, and bytes at b4 is a guess.
 */
static const struct pvrsgx_core_edm_task sgx544_edm_task = {
	.event_pds_data0 = 1,
	.event_pds_data1 = 0x00012001,
	.event_pds_enable = 0x2200c000,
	.doutu = { 0x0000000f, 0x04000000, 0x00000001 },
	.doutu_offset_bytes = true,
	.use_code_base_dm = 3,
	.edm_busy = { 0x0b10, 0x0b1c },
	/* From which fetch moved the fault ("The first task ran"). */
	.bif_req_names = { [12] = "usse code", [13] = "pds" },
};

static const struct pvrsgx_core_family families[] = {
	{
		.name = "SGX545",
		.core = PVRSGX_CORE_SGX545,
		.core_id = 0x01150000,
		.regs = &sgx545_regs,
		.features = PVRSGX_FEATURE_MULTIPLE_MEM_CONTEXTS |
			    PVRSGX_FEATURE_MULTI_EVENT_KICK |
			    PVRSGX_FEATURE_PDS_DATA_INTERLEAVE_2DWORDS |
			    PVRSGX_FEATURE_EDM_VERTEX_PDSADDR_FULL_RANGE,
		.isa = PVRSGX_ISA_SGX545,
		.num_dir_lists = 16,
		.va_bits = 32,
		.heaps = &sgx545_heaps,
		.tile_w_log2 = 5,
		.rtds_line = 64,
		.screen_y_shift = 16,
		.te_aa = 0x20000000,
		.vdm_ctl = 0xa2,
		.pixel_event_cfg = 1,
		.xfer_dms_ctl = 0x07c00000,
		.cmds = &pvrsgx_cmd_core_sgx545,
		.init_regs = sgx545_init_regs,
		.num_init_regs = ARRAY_SIZE(sgx545_init_regs),
	},
	{
		/* One memory context, one kick (BRN_22934), 28-bit addresses. */
		.name = "SGX530",
		.core = PVRSGX_CORE_SGX530,
		/* Read on an OMAP3630 board. */
		.core_id = 0x01120000,
		.regs = &sgx530_regs,
		.isa = PVRSGX_ISA_SGX545,
		.features = PVRSGX_FEATURE_DOUTU_OFFSET_BYTES | PVRSGX_FEATURE_PDS_EVENT_OFFSET |
			    PVRSGX_FEATURE_IMPORT_DMA_SYNC,
		.num_dir_lists = 1,
		.va_bits = 28,
		.heaps = &sgx530_heaps,
		/*
		 * Bring-up: its one memory context leaves every client able to
		 * reach the firmware and the others' commands, so it runs only
		 * with @unisolated open, as the old allow_unisolated parameter
		 * had it. Its host-tiled transfer extension and its unmap probe
		 * are bring-up paths behind the same property.
		 */
		.unisolated = true,
		.quirks = PVRSGX_QUIRK_BRN_28889 | PVRSGX_QUIRK_KICKER_SKIP_ZERO,
		/*
		 * Its jobs are transfers of at most 16 tiles, done in milliseconds;
		 * a stalled one waits the whole timeout before its frame is redone.
		 */
		.job_timeout_ms = 100,
		.event_pds_guessed = true,
		/* Its task's stores to EDMPROTECT pages fault. */
		.data_no_edmprotect = true,
		/* With edm_init. */
		.event_pds_data = { SGX530_CR_EVENT_PDS_DATA0_INIT,
				    SGX530_CR_EVENT_PDS_DATA1_INIT },
		/*
		 * The vendor stack's TA command for a 64x64 target on an OMAP3630
		 * board: 4x4 tiles, so 16x16 ones; screen (h-1)<<12 | (w-1); TE AA 0;
		 * VDM control 0x1a2.
		 */
		.tile_w_log2 = 4,
		.screen_y_shift = 12,
		.te_aa = 0,
		.vdm_ctl = 0x1a2,
		.pixel_event_cfg = 0x100ffe,
		.xfer_dms_ctl = 0x06c00000,
		.cmds = &pvrsgx_cmd_core_sgx530,
		.init_regs = sgx530_init_regs,
		.num_init_regs = ARRAY_SIZE(sgx530_init_regs),
	},
	{
		/*
		 * In bring-up: USSE2, for which the validator's table doesn't
		 * exist yet. Only the sun6i glue names it (pvrsgx_of.c). Its
		 * client code is taken unvalidated and its clients are not kept
		 * from the firmware or from each other, so the core runs with
		 * @unisolated open rather than behind a module parameter.
		 */
		.name = "SGX544",
		.core = PVRSGX_CORE_SGX544,
		/* Read on the A31 board: id 0x0119, SLC 1, 2 cores, config multi. */
		.core_id = 0x01191201,
		.regs = &sgx544_regs,
		.features = PVRSGX_FEATURE_MULTIPLE_MEM_CONTEXTS |
			    PVRSGX_FEATURE_MULTI_EVENT_KICK |
			    PVRSGX_FEATURE_EDM_VERTEX_PDSADDR_FULL_RANGE |
			    PVRSGX_FEATURE_IMPORT_DMA_SYNC,
		.isa = PVRSGX_ISA_USSE2,
		.unisolated = true,
		.num_dir_lists = 8,
		.va_bits = 32,
		.heaps = &sgx544_heaps,
		.mp = &sgx544mp,
		.event_pds_guessed = true,
		/*
		 * The 3D's 0xa64: 0x4000, what a transfer of a 64x64 target
		 * completes with on this core (docs/porting/cores/sgx544-a31.md).
		 */
		.pixel_event_cfg = 0x4000,
		.xfer_dms_ctl = 0x02000000,
		/* 32-pixel-wide tiles, as the TA's: what sizes its RT datasets. */
		.tile_w_log2 = 5,
		/* Transfers, and renders run as a transfer with a TA pass (stage 7). */
		.cmds = &pvrsgx_cmd_core_sgx544,
		.init_regs = sgx544_init_regs,
		.num_init_regs = ARRAY_SIZE(sgx544_init_regs),
		.edm_task = &sgx544_edm_task,
	},
	{
		/*
		 * Experimental: gated (sgx535), and only the CE4100's PCI
		 * function names it (DRM_POWERVR_SGX_SGX535). The SGX545's
		 * render commands, the SGX530's transfer.
		 */
		.name = "SGX535",
		.core = PVRSGX_CORE_SGX535,
		/* Read on a CE4100. */
		.core_id = 0x01130000,
		.regs = &sgx535_regs,
		.features = PVRSGX_FEATURE_MULTIPLE_MEM_CONTEXTS |
			    PVRSGX_FEATURE_EDM_VERTEX_PDSADDR_FULL_RANGE |
			    PVRSGX_FEATURE_DOUTU_OFFSET_BYTES,
		.isa = PVRSGX_ISA_SGX545,
		.num_dir_lists = 16,
		.va_bits = 32,
		.heaps = &sgx535_heaps,
		/* BRN_23944 on 1.1.3 and 1.2.1; the others seen on a CE4100. */
		.quirks = PVRSGX_QUIRK_BRN_23944 | PVRSGX_QUIRK_KICKER_SKIP_ZERO |
			  PVRSGX_QUIRK_KICKER_DC_INVAL | PVRSGX_QUIRK_KICKER_INIT_ONE |
			  PVRSGX_QUIRK_CLOCKS_ON,
		.event_pds_guessed = true,
		.edm_launch = true,
		.event_pds_data = { SGX530_CR_EVENT_PDS_DATA0_INIT,
				    SGX530_CR_EVENT_PDS_DATA1_INIT },
		.tile_w_log2 = 5,
		.rtds_line = 64,
		.screen_y_shift = 16,
		.te_aa = 0x20000000,
		.vdm_ctl = 0xa2,
		/*
		 * Attribute size 2, b0 set: with the SGX545's 1 a transfer lost
		 * the left 8 columns of its tile, and with the SGX530's 0x100ffe
		 * multi-tile transfers deadlocked within a few dozen jobs
		 * (docs/porting/cores/sgx535.md, 2026-12-26).
		 */
		.pixel_event_cfg = 0x4fff,
		.xfer_dms_ctl = 0x06c00000,
		.cmds = &pvrsgx_cmd_core_sgx535,
		.init_regs = sgx535_init_regs,
		.num_init_regs = ARRAY_SIZE(sgx535_init_regs),
	},
	{
		/*
		 * In bring-up: gated (sgx531), and behind allow_unisolated as
		 * every single-context core. Its microkernel runs 3D transfers
		 * on the MT8377. TA and native renders are untested.
		 */
		.name = "SGX531",
		.core = PVRSGX_CORE_SGX531,
		/* Read on an MT8377 tablet. */
		.core_id = 0x01160000,
		.regs = &sgx531_regs,
		.features = PVRSGX_FEATURE_MULTI_EVENT_KICK |
			    /* C: every SGX531 PDS program that ran had 16-byte rows. */
			    PVRSGX_FEATURE_PDS_DATA_INTERLEAVE_2DWORDS |
			    PVRSGX_FEATURE_DOUTU_OFFSET_BYTES |
			    PVRSGX_FEATURE_PDS_EVENT_OFFSET |
			    PVRSGX_FEATURE_IMPORT_DMA_SYNC,
		.isa = PVRSGX_ISA_SGX545,
		.num_dir_lists = 1,
		.va_bits = 28,
		.heaps = &sgx530_heaps,
		.unisolated = true,
		/* Checked before every start, as a wrong one starts nothing. */
		.event_pds_guessed = true,
		/* As the SGX530: EDMPROTECT with edm_init only, which the start here ran with. */
		.data_no_edmprotect = true,
		.edm_launch = true,
		.event_pds_data = { 1, 0x00013c01 },
		.tile_w_log2 = 4,
		.screen_y_shift = 12,
		.te_aa = 0,
		.vdm_ctl = 0x1a2,
		/* Attribute size 2, as the SGX535 (sgx535.md, 2026-12-26). */
		.pixel_event_cfg = 0x4ffe,
		.xfer_dms_ctl = 0x06c00000,
		.cmds = &pvrsgx_cmd_core_sgx531,
		.init_regs = sgx531_init_regs,
		.num_init_regs = ARRAY_SIZE(sgx531_init_regs),
	},
};

static const struct pvrsgx_core_info cores[] = {
	{
		/*
		 * The CE5300's and Clover Trail's: the part (struct pvrsgx_part)
		 * names the board and its clock.
		 */
		.family = &families[0],
		.name = "SGX545 1.0.14",
		.core_rev = 0x0001000e,
		.clock_hz = 400000000,
		.fw_name = "powervr_sgx/sgx545.usse",
		.fw_legacy = "powervr_sgx/sgx545_ukernel.bin",
	},
	{
		/*
		 * The same core one revision earlier: same features and instruction set, the same
		 * microkernel. Its clock depends on the part (400 or 640 MHz);
		 * the microkernel's timer only needs the order of magnitude.
		 */
		.family = &families[0],
		.name = "Intel Cedarview (SGX545 1.0.13)",
		.core_rev = 0x0001000d,
		.clock_hz = 400000000,
		.fw_name = "powervr_sgx/sgx545.usse",
		.fw_legacy = "powervr_sgx/sgx545_ukernel.bin",
		/*
		 * A CPU in C4 while the GPU draws underruns the display FIFO
		 * (PIPEBSTAT bit 31; the screen jumps sideways). intel_idle's
		 * Atom states exit in 10 (C1E), 20 (C2), 100 (C4) and 140 us
		 * (C6): 50 us keeps every CPU out of C4 and C6 only.
		 */
		.cpu_latency_us = 50,
	},
	{
		/*
		 * Revision read on our OMAP3630 test board. The microkernel's
		 * timer needs only the clock's order of magnitude.
		 */
		.family = &families[1],
		.name = "TI OMAP3630 (SGX530 1.2.5)",
		.core_rev = 0x00010205,
		.clock_hz = 200000000,
		.fw_name = "powervr_sgx/sgx530.usse",
		.fw_legacy = "powervr_sgx/sgx530_ukernel.bin",
	},
	{
		/*
		 * Revision read on the A31 board. 300 MHz from pll9, as the
		 * A31's DDK sets it. Its microkernel file is a bring-up build
		 * (ukernel/build.py sgx544, with guessed words), so no
		 * MODULE_FIRMWARE().
		 */
		.family = &families[2],
		.name = "Allwinner A31 (SGX544MP2 1.1.5)",
		.core_rev = 0x00010105,
		.clock_hz = 300000000,
		.fw_name = "powervr_sgx/sgx544_ukernel.bin",
	},
	{
		/*
		 * Revision read on a CE4100. The microkernel's timer needs only
		 * the clock's order of magnitude. Experimental, so no
		 * MODULE_FIRMWARE().
		 */
		.family = &families[3],
		.name = "Intel CE4100 (SGX535 1.2.1)",
		.core_rev = 0x00010201,
		.clock_hz = 400000000,
		.fw_name = "powervr_sgx/sgx535.usse",
	},
	{
		/*
		 * Revision read on an MT8377 tablet. The clock is the rate the
		 * microkernel's timer agreed with there. In bring-up, so no
		 * MODULE_FIRMWARE().
		 */
		.family = &families[4],
		.name = "MediaTek MT8377 (SGX531 1.1.0)",
		.core_rev = 0x00010100,
		.clock_hz = 260000000,
		.fw_name = "powervr_sgx/sgx531.usse",
	},
};

MODULE_FIRMWARE("powervr_sgx/sgx545.usse");
MODULE_FIRMWARE("powervr_sgx/sgx530.usse");
/* The deprecated names, until the packages that install them are gone. */
MODULE_FIRMWARE("powervr_sgx/sgx545_ukernel.bin");
MODULE_FIRMWARE("powervr_sgx/sgx530_ukernel.bin");

/*
 * Without EDM_VERTEX_PDSADDR_FULL_RANGE, a heap the EDM runs PDS code from
 * lies within 64 MiB above the PDS pixel heap (the GPL sgxconfig.h).
 */
static bool pds_reach(const struct pvrsgx_core_family *f, const struct pvrsgx_va_range *r)
{
	u64 exec = f->heaps->pds_pixel.base;

	if (f->features & PVRSGX_FEATURE_EDM_VERTEX_PDSADDR_FULL_RANGE)
		return true;
	return r->base >= exec && r->end - exec <= SZ_64M;
}

static bool heaps_fit(const struct pvrsgx_core_family *f)
{
	const struct pvrsgx_heap_layout *h = f->heaps;
	const struct pvrsgx_va_range *r[] = {
		&h->params_3d, &h->ta_data, &h->sync, &h->pds_pixel, &h->kernel_code,
		&h->pds_vertex, &h->kernel_data, &h->usse_pixel, &h->usse_vertex,
		&h->general, &h->texture,
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(r); i++)
		if (r[i]->base >= r[i]->end || r[i]->end > BIT_ULL(f->va_bits))
			return false;
	return pds_reach(f, &h->kernel_code) && pds_reach(f, &h->pds_vertex);
}

/*
 * Whether the driver can run the core, not only identify it: either a
 * directory list per VM, or exactly one; a heap layout within its address
 * space; the event PDS registers that enter the microkernel; and the second
 * kick register exactly when the core has one.
 */
bool pvrsgx_core_family_usable(const struct pvrsgx_core_family *f)
{
	const struct pvrsgx_core_regs *cr = f->regs;
	bool multi = f->features & PVRSGX_FEATURE_MULTIPLE_MEM_CONTEXTS;
	bool kick2 = f->features & PVRSGX_FEATURE_MULTI_EVENT_KICK;

	if (multi ? f->num_dir_lists < 2 || f->num_dir_lists > SGX_BIF_MAX_DIRLISTS :
		    f->num_dir_lists != 1)
		return false;
	if ((f->va_bits != 28 && f->va_bits != 32) || !f->heaps || !heaps_fit(f) || !f->cmds)
		return false;
	return cr->event_pds_enable && cr->event_pds_base && kick2 == !!cr->event_kick2;
}

/*
 * The core the bus says is there (545 for an SGX545), or NULL if the driver
 * doesn't know where its registers are. Whether it can run it is
 * pvrsgx_core_family_usable().
 */
const struct pvrsgx_core_family *pvrsgx_core_family_get(unsigned int core)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(families); i++)
		if (families[i].core == core)
			return &families[i];
	return NULL;
}

/*
 * Whether the module options let the driver touch this core at all. A gated
 * core (docs/CORES.md) is left alone, before its clocks or any register, unless
 * its option is set; @param names that option for the log.
 */
bool pvrsgx_core_enabled(unsigned int core, const char **param)
{
	*param = NULL;
	if (core == PVRSGX_CORE_SGX544) {
		*param = "sgx544";
		return pvrsgx_enable_sgx544;
	}
	if (core == PVRSGX_CORE_SGX531) {
		*param = "sgx531";
		return pvrsgx_enable_sgx531;
	}
	if (core == PVRSGX_CORE_SGX535) {
		*param = "sgx535";
		return pvrsgx_enable_sgx535;
	}
	return true;
}

/* The entry for this part, or NULL if the driver doesn't know it. */
const struct pvrsgx_core_info *pvrsgx_core_lookup(const struct pvrsgx_core_family *family,
						  u32 core_id, u32 core_rev)
{
	if (core_id != family->core_id)
		return NULL;
	/* What a window reads with no core behind it: unpowered, or not there. */
	if (!core_rev || core_rev == ~0u)
		return NULL;
	for (unsigned int i = 0; i < ARRAY_SIZE(cores); i++)
		if (cores[i].family == family && cores[i].core_rev == core_rev)
			return &cores[i];
	return NULL;
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
#include "tests/pvrsgx_core_test.c"
#endif
