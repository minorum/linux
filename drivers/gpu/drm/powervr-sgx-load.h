/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __POWERVR_SGX_LOAD_H
#define __POWERVR_SGX_LOAD_H

#include <linux/devfreq.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>

/* One job at a time. The caller serializes submission, sampling and OPP changes. */
struct sgx_load {
	u64 sample_ns;
	u64 busy_ns;
};

static inline void sgx_load_reset(struct sgx_load *load)
{
	load->sample_ns = ktime_get_ns();
	load->busy_ns = 0;
}

/* Count only the interval from publication to the matching receipt. */
static inline void sgx_load_account(struct sgx_load *load, u64 start, u64 end)
{
	load->busy_ns += end - start;
}

static inline int sgx_load_status(struct sgx_load *load, struct devfreq_dev_status *stat,
				  unsigned long rate)
{
	u64 now, total;

	if (!rate)
		return -EIO;

	now = ktime_get_ns();
	total = now - load->sample_ns;
	stat->current_frequency = rate;
	/* Use microseconds so a short job and a long idle period both fit. */
	stat->total_time = clamp_t(u64, div_u64(total, NSEC_PER_USEC), 1, U32_MAX);
	stat->busy_time = min_t(u64, div_u64(load->busy_ns, NSEC_PER_USEC),
				stat->total_time);
	load->sample_ns = now;
	load->busy_ns = 0;

	return 0;
}
#endif
