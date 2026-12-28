/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT8377_DDR_SRAM_H
#define __MT8377_DDR_SRAM_H

#include <linux/sizes.h>

/* The trampoline executes at fixed physical addresses with the MMU off. */
#define MT8377_SRAM_BASE	0xf0008000
#define MT8377_SRAM_CODE	SZ_4K
#define MT8377_SRAM_SIZE	SZ_8K
#define MT8377_TRAINED_PD	0x273eff45
#define MT8377_DFS_PD		0x273eff47
#define MT8377_TRFC_BOOT	22
#define MT8377_TRFC_HIGH	30
#define MT8377_PLL_HIGH		((1001 << 16) | 0x4ca0)

/*
 * r1, r2 = MAINPLL in MHz [31:16] | MAINPLL_CON0 [15:0].
 * r3 = tRFC source [4:0], destination [12:8], diagnostic controls [25:24].
 * The first page holds code and exception vectors. The second page holds
 * optional failure data at its base and a descending stack at its end.
 */
#ifndef __ASSEMBLER__
#include <linux/types.h>

extern const u32 mt8377_ddr_sram[], mt8377_ddr_sram_end[];
int mt8377_ddr_idmap(u32 sram, u32 from, u32 to, u32 timing);
#endif

#endif
