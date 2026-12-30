// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Andrew Haines */

/*
 * Per-job timing, for debugfs: ktime at each phase of a job (submit, queue,
 * run_job, the host-driven TA pass, the kick, completion), and SGX_CR_TIMER
 * over kick to completion. job_timing=1 reads the timer through bank 0 only;
 * job_timing=2 also reads it, and the perf counter block, through each core's
 * bank. Reads only: no register is written and clock gating is left alone.
 * The timer counts at the core clock / 16 (sgx544-a31.md, "The GPU timer and
 * the perf block").
 */

#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>

#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_debugfs.h"
#include "pvrsgx_device.h"
#include "pvrsgx_gputime.h"
#include "pvrsgx_hw.h"
#include "pvrsgx_job.h"
#include "pvrsgx_regs.h"

static unsigned int pvrsgx_job_timing = PVRSGX_GPUTIME_LEVEL_OFF;
module_param_named(job_timing, pvrsgx_job_timing, uint, 0644);
MODULE_PARM_DESC(job_timing,
		 "SGX544: record each job's phases for debugfs pvrsgx_job_times: 1 ktime and bank 0's SGX_CR_TIMER, 2 also the cores' banks and the perf counters (default 0: off)");

static u32 gputime_level(void)
{
	return min_t(u32, READ_ONCE(pvrsgx_job_timing), PVRSGX_GPUTIME_LEVEL_BANKS);
}

/* ktime now when job_timing is on, else 0: a phase with no sample. */
static u64 gputime_now(void)
{
	return gputime_level() != PVRSGX_GPUTIME_LEVEL_OFF ? ktime_get_ns() : 0;
}

static_assert(SGX544_CR_0B7C - SGX544_CR_0B40 ==
	      (SGX544_CR_0B40_WORDS - 1) * sizeof(u32));
static_assert(PVRSGX_GPUTIME_PERF_WORDS == SGX544_CR_0B40_WORDS);

/*
 * SGX_CR_TIMER through bank 0, and at LEVEL_BANKS through core 0's bank and
 * core 1's bank too (0 otherwise).
 */
static void gputime_read_timer(struct pvrsgx_device *sdev, u32 level,
			       u32 out[PVRSGX_GPUTIME_BANKS])
{
	out[PVRSGX_GPUTIME_BANK0] = sgx_rd(sdev, SGX_CR_TIMER);
	if (level < PVRSGX_GPUTIME_LEVEL_BANKS) {
		out[PVRSGX_GPUTIME_CORE0] = 0;
		out[PVRSGX_GPUTIME_CORE1] = 0;
		return;
	}
	if (!sdev->family->mp) {
		out[PVRSGX_GPUTIME_CORE0] = out[PVRSGX_GPUTIME_BANK0];
		out[PVRSGX_GPUTIME_CORE1] = 0;
		return;
	}
	out[PVRSGX_GPUTIME_CORE0] = sgx_rd_core(sdev, 0, SGX_CR_TIMER);
	out[PVRSGX_GPUTIME_CORE1] = sdev->num_cores > 1 ?
		sgx_rd_core(sdev, 1, SGX_CR_TIMER) : 0;
}

static void gputime_read_perf_bank(struct pvrsgx_device *sdev, u32 base,
				   u32 out[PVRSGX_GPUTIME_PERF_WORDS])
{
	for (unsigned int i = 0; i < PVRSGX_GPUTIME_PERF_WORDS; i++)
		out[i] = sgx_rd(sdev, base + SGX544_CR_0B40 + i * sizeof(u32));
}

/* The SGX544's read-only perf counter block through bank 0, core 0's bank and core 1's bank. */
static void gputime_read_perf(struct pvrsgx_device *sdev,
			      u32 out[PVRSGX_GPUTIME_BANKS][PVRSGX_GPUTIME_PERF_WORDS])
{
	memset(out, 0, sizeof(*out) * PVRSGX_GPUTIME_BANKS);
	/* The block is the SGX544's; the other cores' words read as 0. */
	if (sdev->family->core != PVRSGX_CORE_SGX544)
		return;
	gputime_read_perf_bank(sdev, 0, out[PVRSGX_GPUTIME_BANK0]);
	if (!sdev->family->mp) {
		memcpy(out[PVRSGX_GPUTIME_CORE0], out[PVRSGX_GPUTIME_BANK0],
		       sizeof(out[PVRSGX_GPUTIME_BANK0]));
		return;
	}
	gputime_read_perf_bank(sdev, pvrsgx_core_bank(sdev, 0),
			       out[PVRSGX_GPUTIME_CORE0]);
	if (sdev->num_cores > 1)
		gputime_read_perf_bank(sdev, pvrsgx_core_bank(sdev, 1),
				       out[PVRSGX_GPUTIME_CORE1]);
}

int pvrsgx_gputime_init(struct pvrsgx_device *sdev)
{
	struct pvrsgx_gputime_ring *ring = &sdev->gputime;

	spin_lock_init(&ring->lock);
	/* The SGX544's for now: with no ring, the other cores record nothing. */
	if (sdev->family->core != PVRSGX_CORE_SGX544)
		return 0;
	ring->entries = kvcalloc(PVRSGX_GPUTIME_RING_ENTRIES, sizeof(*ring->entries),
				 GFP_KERNEL);
	if (!ring->entries)
		return -ENOMEM;
	ring->next = 0;
	ring->count = 0;
	return 0;
}

void pvrsgx_gputime_fini(struct pvrsgx_device *sdev)
{
	kvfree(sdev->gputime.entries);
	sdev->gputime.entries = NULL;
	sdev->gputime.next = 0;
	sdev->gputime.count = 0;
}

/*
 * The job as its client submitted it. Always recorded, since an SGX544
 * render is a transfer from its init on (pvrsgx_transfer_sgx544_render_init())
 * and the ring labels it by what was submitted.
 */
void pvrsgx_gputime_job_created(struct pvrsgx_job *job, u32 submit_type, u64 client_id)
{
	job->gputime.submit_type = submit_type;
	job->gputime.client_id = client_id;
	job->gputime.submit_ns = gputime_now();
}

/* Its type's init done: for a render, the TA objects made and mapped. */
void pvrsgx_gputime_job_inited(struct pvrsgx_job *job)
{
	job->gputime.init_ns = gputime_now();
}

/* Pushed to its context's scheduler queue: from here it waits for its dependencies. */
void pvrsgx_gputime_job_queued(struct pvrsgx_job *job)
{
	job->gputime.queued_ns = gputime_now();
}

/* Taken by run_job: the scheduler had a credit for it. */
void pvrsgx_gputime_job_run(struct pvrsgx_job *job)
{
	job->gputime.run_ns = gputime_now();
	job->gputime.ta_start_ns = 0;
	job->gputime.ta_end_ns = 0;
}

/* Around the host-driven TA pass in run_job (pvrsgx_ta_setup()). */
void pvrsgx_gputime_ta_start(struct pvrsgx_job *job)
{
	if (!job->transfer.ta)
		return;
	job->gputime.ta_start_ns = gputime_now();
}

void pvrsgx_gputime_ta_end(struct pvrsgx_job *job)
{
	if (!job->transfer.ta)
		return;
	job->gputime.ta_end_ns = gputime_now();
}

void pvrsgx_gputime_job_start(struct pvrsgx_device *sdev, struct pvrsgx_job *job)
{
	u32 level = gputime_level();

	if (level == PVRSGX_GPUTIME_LEVEL_OFF || !sdev->gputime.entries)
		return;
	job->gputime.level = level;
	job->gputime.id = job->hw_fence ? job->hw_fence->seqno : 0;
	job->gputime.start_ns = job->start_ns;
	gputime_read_timer(sdev, level, job->gputime.start_timer);
	if (level >= PVRSGX_GPUTIME_LEVEL_BANKS)
		gputime_read_perf(sdev, job->gputime.start_perf);
	job->gputime.valid = true;
}

static u32 gputime_kind(const struct pvrsgx_job *job)
{
	switch (job->gputime.submit_type) {
	case DRM_POWERVR_SGX_JOB_TYPE_RENDER:
		/* An SGX544 render's scene; other cores' renders are TA jobs too. */
		if (job->type == DRM_POWERVR_SGX_JOB_TYPE_TRANSFER && !job->transfer.scene.nkicks)
			return PVRSGX_GPUTIME_KIND_RENDER_3D;
		return PVRSGX_GPUTIME_KIND_RENDER;
	case DRM_POWERVR_SGX_JOB_TYPE_TRANSFER:
		return PVRSGX_GPUTIME_KIND_TRANSFER;
	case DRM_POWERVR_SGX_JOB_TYPE_NULL:
		return PVRSGX_GPUTIME_KIND_NULL;
	default:
		return PVRSGX_GPUTIME_KIND_UNKNOWN;
	}
}

static void gputime_job_end(struct pvrsgx_device *sdev, struct pvrsgx_job *job, u64 end_ns)
{
	struct pvrsgx_gputime_entry entry = {};
	struct pvrsgx_gputime_ring *ring = &sdev->gputime;
	u32 end_perf[PVRSGX_GPUTIME_BANKS][PVRSGX_GPUTIME_PERF_WORDS];
	const struct pvrsgx_gputime_job *g = &job->gputime;
	unsigned long flags;

	if (!job->gputime.valid)
		return;
	job->gputime.valid = false;

	entry.id = g->id;
	entry.client_id = g->client_id;
	entry.submit_ns = g->submit_ns;
	entry.init_ns = g->init_ns;
	entry.queued_ns = g->queued_ns;
	entry.run_ns = g->run_ns;
	entry.ta_start_ns = g->ta_start_ns;
	entry.ta_end_ns = g->ta_end_ns;
	entry.start_ns = g->start_ns;
	entry.end_ns = end_ns;
	entry.delta_ns = end_ns >= entry.start_ns ? end_ns - entry.start_ns : 0;
	entry.kind = gputime_kind(job);
	entry.level = g->level;
	entry.cores = sdev->num_cores;
	if (job->type == DRM_POWERVR_SGX_JOB_TYPE_TRANSFER) {
		const struct drm_powervr_sgx_cmd_transfer *t = &job->transfer.xfer.base;

		entry.tiles_x = t->last_tile_x - t->first_tile_x + 1;
		entry.tiles_y = t->last_tile_y - t->first_tile_y + 1;
		entry.ta_kicks = job->transfer.scene.nkicks;
	}
	memcpy(entry.start_timer, g->start_timer, sizeof(entry.start_timer));
	gputime_read_timer(sdev, g->level, entry.end_timer);
	if (g->level >= PVRSGX_GPUTIME_LEVEL_BANKS) {
		gputime_read_perf(sdev, end_perf);
		for (unsigned int b = 0; b < PVRSGX_GPUTIME_BANKS; b++)
			for (unsigned int i = 0; i < PVRSGX_GPUTIME_PERF_WORDS; i++)
				entry.perf_delta[b][i] = end_perf[b][i] - g->start_perf[b][i];
	}

	spin_lock_irqsave(&ring->lock, flags);
	ring->entries[ring->next] = entry;
	job->gputime.slot = ring->next;
	job->gputime.in_ring = true;
	ring->next = (ring->next + 1) % PVRSGX_GPUTIME_RING_ENTRIES;
	if (ring->count < PVRSGX_GPUTIME_RING_ENTRIES)
		ring->count++;
	spin_unlock_irqrestore(&ring->lock, flags);
}

/*
 * Called with reset_lock held and @finished off the active list, before their
 * fences signal: the hardware is awake and still ours to read.
 */
void pvrsgx_gputime_jobs_done(struct pvrsgx_device *sdev, struct list_head *finished)
{
	struct pvrsgx_job *job;

	/* Every job with a kick sample, even if job_timing went off since. */
	if (!sdev->gputime.entries || !READ_ONCE(sdev->powered))
		return;
	list_for_each_entry(job, finished, node)
		gputime_job_end(sdev, job, ktime_get_ns());
}

/*
 * Its hardware fence signaled (the completion path, after the SLC write-back
 * and the import flushes): the time goes into the sample the job left, if the
 * ring hasn't wrapped over it since.
 */
void pvrsgx_gputime_job_signaled(struct pvrsgx_device *sdev, struct pvrsgx_job *job, u64 now_ns)
{
	struct pvrsgx_gputime_ring *ring = &sdev->gputime;
	struct pvrsgx_gputime_entry *e;
	unsigned long flags;

	if (!job->gputime.in_ring || !ring->entries)
		return;
	job->gputime.in_ring = false;
	spin_lock_irqsave(&ring->lock, flags);
	e = &ring->entries[job->gputime.slot];
	if (e->id == job->gputime.id && e->run_ns == job->gputime.run_ns)
		e->signal_ns = now_ns;
	spin_unlock_irqrestore(&ring->lock, flags);
}

#if IS_ENABLED(CONFIG_DEBUG_FS)

static const char *const gputime_bank_names[PVRSGX_GPUTIME_BANKS] = {
	[PVRSGX_GPUTIME_BANK0] = "bank0",
	[PVRSGX_GPUTIME_CORE0] = "core0",
	[PVRSGX_GPUTIME_CORE1] = "core1",
};

static const char *const gputime_kind_names[] = {
	[PVRSGX_GPUTIME_KIND_RENDER] = "render",
	[PVRSGX_GPUTIME_KIND_RENDER_3D] = "render3d",
	[PVRSGX_GPUTIME_KIND_TRANSFER] = "transfer",
	[PVRSGX_GPUTIME_KIND_NULL] = "null",
	[PVRSGX_GPUTIME_KIND_UNKNOWN] = "unknown",
};

static const char *gputime_kind_name(u32 kind)
{
	return kind < ARRAY_SIZE(gputime_kind_names) ? gputime_kind_names[kind] : "unknown";
}

static void gputime_copy_ring(struct pvrsgx_gputime_ring *ring,
			      struct pvrsgx_gputime_entry *snap, unsigned int *out_count)
{
	unsigned int count, start, i;
	unsigned long flags;

	*out_count = 0;
	if (!ring->entries)
		return;
	spin_lock_irqsave(&ring->lock, flags);
	count = ring->count;
	start = (ring->next + PVRSGX_GPUTIME_RING_ENTRIES - count) %
		PVRSGX_GPUTIME_RING_ENTRIES;
	for (i = 0; i < count; i++)
		snap[i] = ring->entries[(start + i) % PVRSGX_GPUTIME_RING_ENTRIES];
	spin_unlock_irqrestore(&ring->lock, flags);
	*out_count = count;
}

static struct pvrsgx_gputime_entry *gputime_alloc_snapshot(void)
{
	return kvcalloc(PVRSGX_GPUTIME_RING_ENTRIES,
			sizeof(struct pvrsgx_gputime_entry), GFP_KERNEL);
}

int pvrsgx_gputime_job_times_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pvrsgx_device *sdev = to_pvrsgx_device(entry->dev);
	struct pvrsgx_gputime_entry *snap;
	unsigned int count, i;
	int idx;

	snap = gputime_alloc_snapshot();
	if (!snap)
		return -ENOMEM;
	if (!drm_dev_enter(entry->dev, &idx)) {
		kvfree(snap);
		return -ENODEV;
	}
	gputime_copy_ring(&sdev->gputime, snap, &count);
	drm_dev_exit(idx);

	seq_printf(m, "# pvrsgx job times: %u of %u jobs, job_timing=%u\n",
		   count, PVRSGX_GPUTIME_RING_ENTRIES, READ_ONCE(pvrsgx_job_timing));
	seq_puts(m, "# kind: what was submitted (render: a TA scene; render3d: no TA kick)\n");
	seq_puts(m, "# *_ns: ktime at submit, push to the queue, run_job, TA start, TA end (0: no TA), kick, completion\n");
	seq_puts(m, "# ticks_*: (u32)(end - start) of SGX_CR_TIMER over kick to completion; core banks only at job_timing=2\n");
	seq_puts(m, "# init_ns: ktime when submit had made the job's objects; signal_ns: when its fence signaled (0: not seen)\n");
	seq_puts(m, "# id kind client cores tiles_x tiles_y ta_kicks submit_ns queued_ns run_ns ta_start_ns ta_end_ns kick_ns end_ns ticks_bank0 ticks_core0 ticks_core1 init_ns signal_ns\n");
	for (i = 0; i < count; i++) {
		const struct pvrsgx_gputime_entry *e = &snap[i];

		seq_printf(m, "%llu %s %llu %u %u %u %u %llu %llu %llu %llu %llu %llu %llu %u %u %u %llu %llu\n",
			   (unsigned long long)e->id, gputime_kind_name(e->kind),
			   (unsigned long long)e->client_id, e->cores,
			   e->tiles_x, e->tiles_y, e->ta_kicks,
			   (unsigned long long)e->submit_ns,
			   (unsigned long long)e->queued_ns,
			   (unsigned long long)e->run_ns,
			   (unsigned long long)e->ta_start_ns,
			   (unsigned long long)e->ta_end_ns,
			   (unsigned long long)e->start_ns,
			   (unsigned long long)e->end_ns,
			   (u32)(e->end_timer[PVRSGX_GPUTIME_BANK0] -
				 e->start_timer[PVRSGX_GPUTIME_BANK0]),
			   (u32)(e->end_timer[PVRSGX_GPUTIME_CORE0] -
				 e->start_timer[PVRSGX_GPUTIME_CORE0]),
			   (u32)(e->end_timer[PVRSGX_GPUTIME_CORE1] -
				 e->start_timer[PVRSGX_GPUTIME_CORE1]),
			   (unsigned long long)e->init_ns,
			   (unsigned long long)e->signal_ns);
	}
	kvfree(snap);
	return 0;
}

/* Read on demand: two SGX_CR_TIMER samples, PVRSGX_GPUTIME_CAL_MS apart. */
int pvrsgx_gputime_timer_cal_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pvrsgx_device *sdev = to_pvrsgx_device(entry->dev);
	u32 t0[PVRSGX_GPUTIME_BANKS], t1[PVRSGX_GPUTIME_BANKS];
	u64 k0, k1, elapsed_ns;
	int idx, err;

	err = pvrsgx_debugfs_hw_get(sdev, &idx);
	if (err)
		return err;
	k0 = ktime_get_ns();
	gputime_read_timer(sdev, PVRSGX_GPUTIME_LEVEL_BANKS, t0);
	msleep(PVRSGX_GPUTIME_CAL_MS);
	k1 = ktime_get_ns();
	gputime_read_timer(sdev, PVRSGX_GPUTIME_LEVEL_BANKS, t1);
	pvrsgx_debugfs_hw_put(sdev, idx);

	elapsed_ns = k1 >= k0 ? k1 - k0 : 0;
	seq_printf(m, "GPU clock %u Hz, ktime delta %llu ns\n",
		   pvrsgx_clock_hz(sdev), (unsigned long long)elapsed_ns);
	for (unsigned int b = 0; b < PVRSGX_GPUTIME_BANKS; b++) {
		u32 delta = t1[b] - t0[b];
		s32 sdelta = (s32)delta;
		u32 magnitude = sdelta < 0 ? 0u - delta : delta;
		u64 ticks_per_s = elapsed_ns ?
			div64_u64((u64)magnitude * NSEC_PER_SEC, elapsed_ns) : 0;

		seq_printf(m, "%-5s start 0x%08x end 0x%08x delta %u (signed %d) ticks/s %llu\n",
			   gputime_bank_names[b], t0[b], t1[b], delta, sdelta,
			   (unsigned long long)ticks_per_s);
	}
	return 0;
}

int pvrsgx_gputime_perf_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pvrsgx_device *sdev = to_pvrsgx_device(entry->dev);
	u32 cur[PVRSGX_GPUTIME_BANKS][PVRSGX_GPUTIME_PERF_WORDS];
	struct pvrsgx_gputime_entry *snap;
	unsigned int count, i, b, w;
	int idx, err;

	err = pvrsgx_debugfs_hw_get(sdev, &idx);
	if (err)
		return err;
	gputime_read_perf(sdev, cur);
	pvrsgx_debugfs_hw_put(sdev, idx);

	seq_puts(m, "# perf counters 0x0b40-0x0b7c, read only\n");
	seq_puts(m, "# offset bank0 core0 core1\n");
	for (w = 0; w < PVRSGX_GPUTIME_PERF_WORDS; w++)
		seq_printf(m, "0x%04x 0x%08x 0x%08x 0x%08x\n",
			   (u32)(SGX544_CR_0B40 + w * sizeof(u32)),
			   cur[PVRSGX_GPUTIME_BANK0][w], cur[PVRSGX_GPUTIME_CORE0][w],
			   cur[PVRSGX_GPUTIME_CORE1][w]);

	snap = gputime_alloc_snapshot();
	if (!snap)
		return -ENOMEM;
	if (!drm_dev_enter(entry->dev, &idx)) {
		kvfree(snap);
		return -ENODEV;
	}
	gputime_copy_ring(&sdev->gputime, snap, &count);
	drm_dev_exit(idx);

	seq_printf(m, "# job perf deltas: %u jobs, job_timing=%u\n",
		   count, READ_ONCE(pvrsgx_job_timing));
	for (i = 0; i < count; i++) {
		const struct pvrsgx_gputime_entry *e = &snap[i];

		seq_printf(m, "job %llu %s cores %u\n", (unsigned long long)e->id,
			   gputime_kind_name(e->kind), e->cores);
		for (b = 0; b < PVRSGX_GPUTIME_BANKS; b++) {
			seq_printf(m, "  %s", gputime_bank_names[b]);
			for (w = 0; w < PVRSGX_GPUTIME_PERF_WORDS; w++)
				seq_printf(m, " 0x%08x", e->perf_delta[b][w]);
			seq_puts(m, "\n");
		}
	}
	kvfree(snap);
	return 0;
}

#endif /* CONFIG_DEBUG_FS */
