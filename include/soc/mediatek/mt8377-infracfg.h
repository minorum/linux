/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT8377_INFRACFG_H
#define __SOC_MEDIATEK_MT8377_INFRACFG_H

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/types.h>

/* Shared between CCF and the final, IRQ-disabled AP sleep sequence. */
#define MT8377_TOP_CKMUXSEL		0x00
#define MT8377_TOP_CKDIV1		0x08
#define MT8377_TOP_MISC			0x14
#define MT8377_CPU_MUX_MASK		(BIT(6) | GENMASK(3, 2))
#define MT8377_CPU_ASYNC_ARMPLL		(BIT(6) | BIT(3))
#define MT8377_CPU_DIV4			0x0b

/* CKDIV1 encodings for 1, 5/6, 3/4, 2/3, 1/2 and 1/4 of ARMPLL. */
static const u8 mt8377_cpu_dividers[] = { 0, 0x19, 0x09, 0x1a, 0x0a, MT8377_CPU_DIV4 };

static inline bool mt8377_cpu_divider_valid(u32 div)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt8377_cpu_dividers); i++)
		if (mt8377_cpu_dividers[i] == div)
			return true;
	return false;
}

#endif
