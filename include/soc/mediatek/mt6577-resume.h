/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6577_RESUME_H
#define MT6577_RESUME_H

#include <linux/types.h>

/* Local interrupts masked, CPU1 already powered down. */
int mt6577_prepare_cpu0_vector(void);
int mt6577_set_cpu0_resume(bool arm);
void mt6577_cpu0_wfi(void);
bool mt6577_check_cpu0_wfi(bool shutdown);
bool mt6577_cpu0_vector_ready(void);

#endif
