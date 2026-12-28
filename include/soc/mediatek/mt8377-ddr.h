/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT8377_DDR_H
#define __SOC_MEDIATEK_MT8377_DDR_H

#include <linux/array_size.h>
#include <linux/types.h>

struct clk;

/*
 * MAINPLL feeds AXI at /6 and CK at /3. Divide before truncating to Hz.
 * TRFC is ceil(300 ns * AXI * 1.000050) - 21 controller cycles.
 * These are the measured pairs on the Modecom DDR3 board.
 */
struct mt8377_ddr_rate {
	unsigned long mainpll;
	u16 con0;
	u8 trfc;
};

static const struct mt8377_ddr_rate mt8377_ddr_rates[] = {
	{ 910000000, 0x2260, 25 },
	{ 923000000, 0x46a0, 26 },
	{ 936000000, 0x2360, 26 },
	{ 949000000, 0x48a0, 27 },
	{ 962000000, 0x2460, 28 },
	{ 975000000, 0x4aa0, 28 },
	{ 988000000, 0x4ba0, 29 },
	{ 1001000000, 0x4ca0, 30 },
};

#define MT8377_DDR_NOMINAL	333666666UL

static inline const struct mt8377_ddr_rate *mt8377_ddr_find_rate(unsigned long rate)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt8377_ddr_rates); i++)
		if (mt8377_ddr_rates[i].mainpll / 3 == rate)
			return &mt8377_ddr_rates[i];

	return NULL;
}

#ifdef CONFIG_MTK_MT8377_DDR_DFS
/* Synchronous and restricted to the exclusive DRAMC consumer. */
int mt8377_mainpll_change(struct clk *clk, unsigned long rate,
			  int (*apply)(void *data), void *data);
#endif

#endif
