/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_CLK_MT8377_H
#define _LINUX_CLK_MT8377_H

#include <linux/types.h>

struct device;

int mt8377_mmsys2_read_gpu_idle(struct device *gpu, unsigned int *status);
int mt8377_mmsys2_gpu_clock_off_receipt(struct device *gpu, bool clear);

#endif
