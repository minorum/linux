/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CLK_MT8377_DDR_H
#define __CLK_MT8377_DDR_H

#include <linux/types.h>

#define MT8377_MAINPLL_CON0	0x120
#define MT8377_MAINPLL_CON1	0x124
#define MT8377_MEMPLL_CON0	0x200
#define MT8377_MEMPLL_CON1	0x204

/* Only this trained pair permits MIPI to gate the shared analog reference. */
static inline bool mt8377_ddr3_plls(u16 main0, u16 main1, u16 mem0, u16 mem1)
{
	return main0 == 0x4ca0 && main1 == 0x0016 && mem0 == 0x1310 && mem1 == 0x0016;
}

#endif
