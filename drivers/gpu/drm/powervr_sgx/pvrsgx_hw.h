/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_HW_H
#define PVRSGX_HW_H

#include <linux/bits.h>
#include <linux/types.h>

#include "pvrsgx_regs.h"

/* Gating modes of the 2-bit CLKGATECTL/CLKGATECTL2 fields. */
#define SGX_CLKG_ON				1
#define SGX_CLKG_AUTO				2
/* The same mode in every 2-bit field of mask. */
#define SGX_CLKG_ALL(mask, mode)		((mask) / 3 * (mode))

/* BIF request bases: not in the SGX545 header; the offsets of the SGX535 and SGX530 headers. */
#define SGX_CR_BIF_TA_REQ_BASE			0x0c90
#define SGX_CR_BIF_3D_REQ_BASE			0x0cac
#define SGX_CR_BIF_ZLS_REQ_BASE			0x0cb0

/*
 * SGX545 registers not in the GPL header; the names are the driver's, from
 * what the microkernel and the init script do with them. Code reaches them
 * through the core table.
 */
#define SGX545_CR_EVENT_PDS_ENABLE		0x0a58	/* host events start the event program */
#define   SGX545_CR_EVENT_PDS_ENABLE_ALL	0x2204b00f
#define SGX545_CR_EVENT_PDS_BASE		0x0a68	/* the event PDS program, 16-byte aligned */
#define SGX545_CR_EVENT_PDS_DATA0		0x0a6c
#define SGX545_CR_EVENT_PDS_DATA1		0x0a70
#define SGX545_CR_EDM_TASK_REG0			0x0b14	/* where the microkernel is */
#define SGX545_CR_EDM_TASK_REG1			0x0b20
/*
 * The DPM's live page state (docs/UKERNEL.md "Out of memory"): the TA's and
 * the 3D's free-list heads, and the TA's and the global page counts. They move
 * while the TA allocates and the 3D frees.
 */
#define SGX545_CR_DPM_TA_HEAD			0x0700
#define SGX545_CR_DPM_3D_HEAD			0x070c
#define SGX545_CR_DPM_TA_PAGES			0x0724
#define SGX545_CR_DPM_GBL_PAGES			0x072c
/* PDS_EXEC_BASE, reached through the SGX544's cr_b30 control register. */
#define SGX544_CR_0B30				0x0b30	/* unnamed; 0x100 at start */
#define   SGX544_CR_0B30_INIT			0x00000100
/*
 * The perf counter block, sixteen words from 0x0b40 to 0x0b7c. Meaning
 * unknown: pvrsgx_gputime.c reads it for discovery, never writes it.
 */
#define SGX544_CR_0B40				0x0b40
#define SGX544_CR_0B7C				0x0b7c
#define SGX544_CR_0B40_WORDS			16
/* The SGX530's event PDS data words, at the §9 launch (pvrsgx_fw.c, edm_init). */
#define SGX530_CR_EVENT_PDS_DATA0_INIT		0x00000003
#define SGX530_CR_EVENT_PDS_DATA1_INIT		0x00013d01

/*
 * The SGX535's data cache control (0x0804, unnamed): the vendor stack's init
 * value, where b28 starts an invalidate; EVENT_STATUS b26 says it is done.
 */
#define SGX535_CR_0804				0x0804
#define   SGX535_CR_0804_INIT			0x0000ffff
#define   SGX535_CR_0804_DC_INVAL		BIT(28)
#define   SGX535_CR_EVENT_STATUS_DC_INVAL_DONE	BIT(26)
/* BIF_MEM_REQ_STAT's reads field on the SGX535 (sgx535defs.h). */
#define   SGX535_CR_BIF_MEM_REQ_STAT_READS	GENMASK(7, 0)

/* EVENT_TIMER (SGX544): b24 runs it, b0-23 are its period in core clocks. */
#define   SGX_CR_EVENT_TIMER_RUN_SHIFT		24
#define   SGX_CR_EVENT_TIMER_RUN_FLAG		BIT(SGX_CR_EVENT_TIMER_RUN_SHIFT)
#define   SGX_CR_EVENT_TIMER_PERIOD_MASK	GENMASK(23, 0)

/*
 * SGX544MP (docs/porting/cores/sgx544-a31.md): a 64 KiB window of 16 KiB
 * banks. Bank 0 holds the single-core layout, the master's registers start at
 * 0x4000 and core i's bank at (i + 2) * 0x4000.
 */
#define SGX544MP_WINDOW_SIZE			0x10000
#define SGX544MP_BANK_SIZE			0x4000
#define SGX544MP_CORE_BANK(i)			(((i) + 2) * SGX544MP_BANK_SIZE)
#define SGX544MP_MAX_CORES			2
#define SGX544_CR_CORE_ID			0x0020
#define SGX544_CR_CORE_REVISION			0x0024
/*
 * Two unnamed registers of every bank, bank 0 and each core's (sgx544-a31.md,
 * "Ours stuck against the stock, bank by bank"): EUR_CR_POWER, whose b0
 * PIPE_DISABLE reads 1 after the reset, and 0x0040, which the stock holds 0xff
 * and ours 0. Both are written in bank 0 and in every core's bank at init.
 */
#define SGX544_CR_POWER				0x001c
#define SGX544_CR_0040				0x0040
#define   SGX544_CR_0040_INIT			0x000000ff
/*
 * 0x0a74, the pixel/PDS-side configuration (DMS_CTRL): b4-9 the pixel tasks per
 * pipe, b22-25 the 3D's field, which the microkernel replaces per transfer, and
 * b26-27 the TA's. The stock reads 0x0e208200 mid-transfer; the init value with
 * the TA's field set is what a job runs with (sgx544-a31.md).
 */
#define SGX544_CR_0A74				0x0a74
#define   SGX544_CR_0A74_INIT			0x0c208200
/*
 * The SGX544's data cache (DCU), the SGX530's core-side register bank that
 * holds the same kinds of register. The DCU's init script, e.g. 0x0814 =
 * 0xffff, turns the cache whose lines are at 0x0818 and DCU_INVAL's DCU
 * invalidate (0x0810, 1) starts; EVENT_STATUS2's 1 is done.
 */
#define SGX544_CR_0138_RAW			0x0138
#define SGX544_CR_0800				0x0800
#define   SGX544_CR_0800_INIT			0x00000010
#define SGX544_CR_0804				0x0804
#define   SGX544_CR_0804_INIT			0x00000c00
#define SGX544_CR_DCU_INVAL			0x0810
#define SGX544_CR_DCU_INVAL_START		1
#define SGX544_CR_0814				0x0814
#define   SGX544_CR_0814_INIT			0x0000ffff
#define SGX544_CR_0818				0x0818
/*
 * The 3D's registers a transfer's command programs (the SGX545's T3_CMD and
 * T3_CONST), at their offsets in bank 0: ... 0x0400-0x0414 ...
 */
#define SGX544_CR_3D_0400_RAW			0x0400
#define SGX544_CR_3D_0404_RAW			0x0404	/* the render type */
#define SGX544_CR_3D_0408_RAW			0x0408	/* ISP_RGN_BASE */
#define SGX544_CR_3D_040C_RAW			0x040c
#define SGX544_CR_3D_0410_RAW			0x0410
#define SGX544_CR_3D_0414_RAW			0x0414	/* ISP_IPFMISC */
#define SGX544_CR_0428_RAW			0x0428	/* the 3D kick */
#define SGX544_CR_042C_RAW			0x042c
#define SGX544_CR_043C_RAW			0x043c
#define SGX544_CR_EVENT_STATUS2_DCU_INVAL_SHIFT	7
#define SGX544_CR_EVENT_STATUS2_DCU_INVAL_FLAG	BIT(SGX544_CR_EVENT_STATUS2_DCU_INVAL_SHIFT)
/*
 * Which directory list the 3D's requests go through (sgx544-a31.md, "End of
 * tile", thirteenth and fourteenth rounds): 0 sends them through list 0, which
 * holds the running job's VM, 1 through BIF_BANK0's 3D index. The reset leaves
 * 1; a stock draw runs with 0.
 */
#define SGX544_CR_0BB4				0x0bb4
#define   SGX544_CR_0BB4_LIST0			0
/* Directory cache invalidate; SGX544's BIF_CTRL has no INVALDC. */
#define SGX544_CR_BIF_CTRL_INVAL		0x0c34
#define   SGX544_CR_BIF_CTRL_INVAL_ALL		BIT(3)
/* Bits 0-1: enabled cores - 1. Reads 0x3 after power-up. */
#define SGX544_CR_MASTER_CORE			0x4000
#define SGX544_CR_MASTER_CORE_ID		0x4010
#define   SGX544_CR_MASTER_CORE_ID_CORES_MASK	GENMASK(11, 8)
#define SGX544_CR_MASTER_CORE_REVISION		0x4014
/*
 * Master clock-gating controls, 2-bit fields with 2 automatic; which units
 * they gate isn't known. Their status registers follow each.
 */
#define SGX544_CR_MASTER_CLKGATECTL_4004	0x4004
#define SGX544_CR_MASTER_CLKGATESTATUS_4008	0x4008
#define SGX544_CR_MASTER_CLKGATECTL_4020	0x4020
#define SGX544_CR_MASTER_CLKGATESTATUS_4024	0x4024
/*
 * "Core clocks before the first core access": these three writes, in this
 * order, switch the cores' clocks on. Until then any read of bank 0 or a
 * core bank hangs the bus.
 */
#define   SGX544_CR_MASTER_CORE_CLOCKS_ON_VAL	0x00000001
#define   SGX544_CR_MASTER_CLKGATECTL_4020_ON_VAL	0x000002aa
#define   SGX544_CR_MASTER_CLKGATECTL_4004_ON_VAL	0x0000000a
/* BIF, IPF, DPM, VDM, PTLA and the hard reset of cores 0-3. */
#define SGX544_CR_MASTER_SOFT_RESET		0x4080
/* b0-6, b8 and b10: not the SLC (b7) or MCI (b9) */
#define   SGX544_CR_MASTER_SOFT_RESET_ALL_VAL	0x0000057f
/*
 * The master's event-program enable: the master's events start the event
 * program through the cores' 0x0a68 registers (sgx544-a31.md, the working
 * banks; O, the hardware's init writes this value, and its microkernel only
 * clears b0 around a DPM commit).
 */
#define SGX544_CR_MASTER_EVENT_PDS_ENABLE	0x4a58
#define   SGX544_CR_MASTER_EVENT_PDS_ENABLE_RAW	0x0804300f
/* Less pages freed, out of memory, TA_TERMINATE and TA_FINISHED, the host's with HOST_EVENTS. */
#define   SGX544_CR_MASTER_EVENT_PDS_ENABLE_HOST_MASK	(GENMASK(2, 0) | GENMASK(13, 12))
/* The TA's of them: out of memory (b1, b2), TA_TERMINATE (b12), TA_FINISHED (b13). */
#define   SGX544_CR_MASTER_EVENT_PDS_ENABLE_TA_MASK	(GENMASK(2, 1) | GENMASK(13, 12))
#define SGX544_CR_MASTER_BIF_CTRL		0x4c00
/*
 * The master's system-level cache (sgx544-a31.md, "The master's bank"). Ours
 * keeps SLC_CTRL's reset value, so bit 18 -- a USSE invalidate request enable --
 * is clear and the SLC takes no USSE invalidate request; a working set-up sets
 * it at reset, alongside the other SLC_CTRL fields.
 */
#define SGX544_CR_MASTER_SLC_CTRL		0x4d00
#define   SGX544_CR_MASTER_SLC_CTRL_RESET_VAL	0x0000c000	/* the reset value */
#define   SGX544_CR_MASTER_SLC_CTRL_USSE_INVAL_REQ0_SHIFT	18
#define   SGX544_CR_MASTER_SLC_CTRL_USSE_INVAL_REQ0_FLAG \
	BIT(SGX544_CR_MASTER_SLC_CTRL_USSE_INVAL_REQ0_SHIFT)
#define SGX544_CR_MASTER_SLC_CTRL_INIT		(SGX544_CR_MASTER_SLC_CTRL_RESET_VAL | \
						 SGX544_CR_MASTER_SLC_CTRL_USSE_INVAL_REQ0_FLAG)
/*
 * The system-level cache's bypass, next to SLC_CTRL: the reset value 1 leaves
 * every requestor bypassing the cache, so nothing is cached. The stock runs
 * BYP_CC alone, which caches the CC's requests, and the DDK's reset writes it
 * with SLC_CTRL between the soft reset and its release.
 */
#define SGX544_CR_MASTER_SLC_CTRL_BYPASS	0x4d04
#define   SGX544_CR_MASTER_SLC_CTRL_BYPASS_BYP_CC_SHIFT	26
#define   SGX544_CR_MASTER_SLC_CTRL_BYPASS_BYP_CC_FLAG \
	BIT(SGX544_CR_MASTER_SLC_CTRL_BYPASS_BYP_CC_SHIFT)
#define SGX544_CR_MASTER_SLC_CTRL_BYPASS_INIT	SGX544_CR_MASTER_SLC_CTRL_BYPASS_BYP_CC_FLAG

/* Directory lists 1 and up are consecutive; 0 sits apart. */
#define SGX_BIF_MAX_DIRLISTS			16

static inline u32 sgx_cr_bif_dir_list_base(unsigned int n)
{
	return n ? SGX_CR_BIF_DIR_LIST_BASE1 + 4 * (n - 1) : SGX_CR_BIF_DIR_LIST_BASE0;
}

/*
 * MMU: two levels, 4 KiB pages, 32-bit device addresses and entries. The same
 * on every core; its bits keep the SGX stem, as the register names do.
 */
#define SGX_MMU_PAGE_SHIFT			12
#define SGX_MMU_PAGE_SIZE			BIT(SGX_MMU_PAGE_SHIFT)
#define SGX_MMU_PT_SHIFT			10
#define SGX_MMU_PD_ENTRIES			1024
#define SGX_MMU_PT_ENTRIES			1024
#define SGX_MMU_PDE_SPAN			BIT(SGX_MMU_PAGE_SHIFT + SGX_MMU_PT_SHIFT)
#define SGX_MMU_ADDR_MASK			GENMASK(31, 12)
#define SGX_MMU_PDE_VALID			BIT(0)
#define SGX_MMU_PDE_PAGE_SIZE_MASK		GENMASK(1, 0)
#define SGX_MMU_PDE_PAGE_SIZE_4K		0
#define SGX_MMU_PTE_VALID			BIT(0)
#define SGX_MMU_PTE_WRITEONLY			BIT(1)
#define SGX_MMU_PTE_READONLY			BIT(2)
#define SGX_MMU_PTE_CACHECONSISTENT		BIT(3)
#define SGX_MMU_PTE_EDMPROTECT			BIT(4)

#endif /* PVRSGX_HW_H */
