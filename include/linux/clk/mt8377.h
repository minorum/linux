/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_CLK_MT8377_H
#define _LINUX_CLK_MT8377_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct clk;
struct device;

#if IS_REACHABLE(CONFIG_COMMON_CLK_MT8377_MMSYS)
int mt8377_mmsys2_gpu_protect(struct clk *clk, bool enable);
int mt8377_mmsys2_gpu_stopped(struct clk *clk);
#else
static inline int mt8377_mmsys2_gpu_protect(struct clk *clk, bool enable)
{
	return -EOPNOTSUPP;
}

static inline int mt8377_mmsys2_gpu_stopped(struct clk *clk)
{
	return -EOPNOTSUPP;
}
#endif

int mt8377_mmsys2_read_gpu_idle(struct device *gpu, unsigned int *status);
int mt8377_mmsys2_gpu_clock_off_receipt(struct device *gpu, bool clear);

#endif
