/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Andrew Haines */

#ifndef PVRSGX_GPUTIME_H
#define PVRSGX_GPUTIME_H

#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/types.h>

struct pvrsgx_device;
struct pvrsgx_job;
struct seq_file;

/* The register banks a job's timing sample is read through. */
enum pvrsgx_gputime_bank {
	PVRSGX_GPUTIME_BANK0 = 0,
	PVRSGX_GPUTIME_CORE0,
	PVRSGX_GPUTIME_CORE1,
	PVRSGX_GPUTIME_BANKS,
};

/*
 * What job_timing samples. LEVEL_TIMER takes ktime around each phase and
 * SGX_CR_TIMER through bank 0 only, the bank the interrupt handler reads
 * anyway; LEVEL_BANKS also reads the cores' banks and the perf block.
 */
enum pvrsgx_gputime_level {
	PVRSGX_GPUTIME_LEVEL_OFF = 0,
	PVRSGX_GPUTIME_LEVEL_TIMER,
	PVRSGX_GPUTIME_LEVEL_BANKS,
};

/* What a job was submitted as, for the ring's label (an SGX544 render runs as a transfer). */
enum pvrsgx_gputime_kind {
	PVRSGX_GPUTIME_KIND_RENDER = 0,	/* a render with a TA scene */
	PVRSGX_GPUTIME_KIND_RENDER_3D,	/* a render with no TA kick: the 3D alone */
	PVRSGX_GPUTIME_KIND_TRANSFER,
	PVRSGX_GPUTIME_KIND_NULL,
	PVRSGX_GPUTIME_KIND_UNKNOWN,
};

/* Completed jobs kept for debugfs: a few seconds of two clients at 60 frames a second. */
#define PVRSGX_GPUTIME_RING_ENTRIES	1024
/* Words in the read-only perf counter block, 0x0b40-0x0b7c. */
#define PVRSGX_GPUTIME_PERF_WORDS	16
/* The two calibration samples are this far apart. */
#define PVRSGX_GPUTIME_CAL_MS		100

/**
 * struct pvrsgx_gputime_job - A job's timing state from kick to completion
 */
struct pvrsgx_gputime_job {
	/** @valid: The kick sample was taken with job_timing on. */
	bool valid;
	/** @level: enum pvrsgx_gputime_level at the kick. */
	u32 level;
	/** @submit_type: enum drm_powervr_sgx_job_type as submitted, before any conversion. */
	u32 submit_type;
	/** @client_id: The submitting file's drm_file.client_id. */
	u64 client_id;
	/** @id: The job's fence sequence number. */
	u64 id;
	/** @submit_ns: ktime when the submit ioctl created the job (0 with job_timing off). */
	u64 submit_ns;
	/** @init_ns: ktime when its type's init (an SGX544 render's TA objects) had finished. */
	u64 init_ns;
	/** @queued_ns: ktime when it was pushed to its scheduler queue. */
	u64 queued_ns;
	/** @run_ns: ktime when run_job took it. */
	u64 run_ns;
	/** @ta_start_ns: ktime when the host-driven TA pass started, 0 for none. */
	u64 ta_start_ns;
	/** @ta_end_ns: ktime when the TA pass returned. */
	u64 ta_end_ns;
	/** @start_ns: ktime at the kick. */
	u64 start_ns;
	/** @start_timer: SGX_CR_TIMER through bank 0, core 0 and core 1. */
	u32 start_timer[PVRSGX_GPUTIME_BANKS];
	/** @start_perf: The perf counter block through each bank at the kick. */
	u32 start_perf[PVRSGX_GPUTIME_BANKS][PVRSGX_GPUTIME_PERF_WORDS];
	/** @in_ring: Its sample is in the ring at @slot, for the signal time. */
	bool in_ring;
	/** @slot: The ring slot of its sample. */
	unsigned int slot;
};

/**
 * struct pvrsgx_gputime_entry - One completed job's timing sample
 */
struct pvrsgx_gputime_entry {
	/** @id: The job's fence sequence number. */
	u64 id;
	/** @client_id: The submitting file's drm_file.client_id. */
	u64 client_id;
	/** @submit_ns: ktime at the submit ioctl's job creation. */
	u64 submit_ns;
	/** @queued_ns: ktime at the push to the scheduler. */
	u64 queued_ns;
	/** @run_ns: ktime at run_job. */
	u64 run_ns;
	/** @ta_start_ns: ktime at the TA pass's start, 0 for none. */
	u64 ta_start_ns;
	/** @ta_end_ns: ktime at the TA pass's end. */
	u64 ta_end_ns;
	/** @start_ns: ktime at the kick. */
	u64 start_ns;
	/** @end_ns: ktime when the job was found complete. */
	u64 end_ns;
	/** @init_ns: ktime when its type's init had finished (in submit). */
	u64 init_ns;
	/** @signal_ns: ktime when its hardware fence was signaled, 0 if not seen. */
	u64 signal_ns;
	/** @delta_ns: @end_ns - @start_ns. */
	u64 delta_ns;
	/** @kind: enum pvrsgx_gputime_kind. */
	u32 kind;
	/** @level: enum pvrsgx_gputime_level the sample was taken at. */
	u32 level;
	/** @cores: pvrsgx_device.num_cores when the job ran. */
	u32 cores;
	/** @tiles_x: The render's or transfer's tile columns, 0 when not known. */
	u32 tiles_x;
	/** @tiles_y: Its tile rows. */
	u32 tiles_y;
	/** @ta_kicks: The TA scene's kicks, 0 for a job with none. */
	u32 ta_kicks;
	/** @start_timer: SGX_CR_TIMER through bank 0, core 0 and core 1 at the kick. */
	u32 start_timer[PVRSGX_GPUTIME_BANKS];
	/** @end_timer: The same at completion. */
	u32 end_timer[PVRSGX_GPUTIME_BANKS];
	/** @perf_delta: (end - start) of each perf counter, per bank. */
	u32 perf_delta[PVRSGX_GPUTIME_BANKS][PVRSGX_GPUTIME_PERF_WORDS];
};

/**
 * struct pvrsgx_gputime_ring - A device's completed job samples
 */
struct pvrsgx_gputime_ring {
	/** @lock: Protects @entries, @next and @count. */
	spinlock_t lock;
	/** @entries: The ring, or NULL on a hw-only device. */
	struct pvrsgx_gputime_entry *entries;
	/** @next: Slot the next sample goes to. */
	unsigned int next;
	/** @count: Samples in the ring, at most %PVRSGX_GPUTIME_RING_ENTRIES. */
	unsigned int count;
};

int pvrsgx_gputime_init(struct pvrsgx_device *sdev);
void pvrsgx_gputime_fini(struct pvrsgx_device *sdev);
void pvrsgx_gputime_job_created(struct pvrsgx_job *job, u32 submit_type, u64 client_id);
void pvrsgx_gputime_job_inited(struct pvrsgx_job *job);
void pvrsgx_gputime_job_queued(struct pvrsgx_job *job);
void pvrsgx_gputime_job_run(struct pvrsgx_job *job);
void pvrsgx_gputime_ta_start(struct pvrsgx_job *job);
void pvrsgx_gputime_ta_end(struct pvrsgx_job *job);
void pvrsgx_gputime_job_start(struct pvrsgx_device *sdev, struct pvrsgx_job *job);
void pvrsgx_gputime_jobs_done(struct pvrsgx_device *sdev, struct list_head *finished);
void pvrsgx_gputime_job_signaled(struct pvrsgx_device *sdev, struct pvrsgx_job *job, u64 now_ns);

#if IS_ENABLED(CONFIG_DEBUG_FS)
int pvrsgx_gputime_job_times_show(struct seq_file *m, void *unused);
int pvrsgx_gputime_timer_cal_show(struct seq_file *m, void *unused);
int pvrsgx_gputime_perf_show(struct seq_file *m, void *unused);
#endif

#endif /* PVRSGX_GPUTIME_H */
