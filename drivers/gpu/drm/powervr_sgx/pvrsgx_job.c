// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * Contexts, jobs and the scheduler. One drm_sched scheduler with a credit limit
 * of one: a single job on the GPU at a time. Each job becomes one kernel CCB
 * command and is complete when the microkernel has finished it. A microkernel
 * that counts finished jobs (PVRSGX_UKFW_DONE_SEQ) interrupts for each one, and
 * a slow poll is only a backstop; with an older one, completion is also polled
 * every jiffy while jobs are out.
 */

#include <drm/drm_auth.h>
#include <drm/drm_drv.h>
#include <drm/drm_exec.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_syncobj.h>

#include <linux/bitfield.h>
#include <linux/capability.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/dma-fence-chain.h>
#include <linux/dma-resv.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/pm_qos.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_ccb.h"
#include "pvrsgx_device.h"
#include "pvrsgx_pm.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_dump.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_gputime.h"
#include "pvrsgx_job.h"
#include "pvrsgx_prime.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_trace.h"
#include "pvrsgx_ta.h"
#include "pvrsgx_tskip.h"
#include "pvrsgx_validate.h"
#include "pvrsgx_vm.h"

#define PVRSGX_MAX_JOBS		64
#define PVRSGX_MAX_SYNC_OPS	64
#define PVRSGX_JOB_TIMEOUT_MS	2000

/*
 * SLC (System Level Cache) registers and invalidation bits (sgx544-a31.md, "Cache units").
 * The SLC caches the USSE's requests; without invalidation, stale data from a previous
 * job persists across rmmod/insmod. SLC_CTRL_FLUSH_INV flushes and invalidates in one write.
 */
#define SGX_CR_MASTER_SLC_CTRL_FLUSH_INV	0x4d34	/* flush + invalidate register */
/* SLC_CTRL_FLUSH_INV's b4 whole, b5 vertex, b6 pixel, b7 event: all at once. */
#define SLC_FLUSH_INV_ALL_SHIFT			4
#define SLC_FLUSH_INV_ALL_FLAG			BIT(SLC_FLUSH_INV_ALL_SHIFT)
/* The vertex and pixel sides' shaders, and the event PDS: the bits above it. */
#define SLC_FLUSH_INV_VERTEX_SHIFT		5
#define SLC_FLUSH_INV_PIXEL_SHIFT		6
#define SLC_FLUSH_INV_EVENT_SHIFT		7
#define SLC_FLUSH_INV_VERTEX_FLAG		BIT(SLC_FLUSH_INV_VERTEX_SHIFT)
#define SLC_FLUSH_INV_PIXEL_FLAG		BIT(SLC_FLUSH_INV_PIXEL_SHIFT)
#define SLC_FLUSH_INV_EVENT_FLAG		BIT(SLC_FLUSH_INV_EVENT_SHIFT)

/*
 * Invalidate every cache a job's USSE code and data are fetched through, before
 * the job runs (sgx544-a31.md, "Cache units" and "The master's bank"): the
 * system level cache's, and each core's PDS data-store and constant caches.
 *
 * A job uploads its end-of-tile tasks to the same GPU addresses as the job
 * before it, and this core is never powered off between jobs, so a cache that
 * is not invalidated serves the previous job's code. The microkernel invalidates
 * its own core's PDS caches from inside a job (ukernel.py, invalidate()); these
 * are the ones no job asks for, and they run before the kick, so they cover
 * every transfer and every render.
 */
static void pvrsgx_cache_invalidate(struct pvrsgx_device *sdev)
{
	if (sdev->family->mp)
		sgx_wr(sdev, SGX_CR_MASTER_SLC_CTRL_FLUSH_INV, SLC_FLUSH_INV_ALL_FLAG |
		       SLC_FLUSH_INV_VERTEX_FLAG | SLC_FLUSH_INV_PIXEL_FLAG |
		       SLC_FLUSH_INV_EVENT_FLAG);
	for (u32 c = 0; c < sdev->num_cores; c++) {
		u32 bank = pvrsgx_core_bank(sdev, c);

		sgx_wr(sdev, bank + SGX_CR_PDS_INV0, SGX_CR_PDS_INV_REQ_FLAG);
		sgx_wr(sdev, bank + SGX_CR_PDS_INV1, SGX_CR_PDS_INV_REQ_FLAG);
		sgx_wr(sdev, bank + SGX_CR_PDS_INV3, SGX_CR_PDS_INV_REQ_FLAG);
		sgx_wr(sdev, bank + SGX_CR_PDS_INV_CSC, SGX_CR_PDS_INV_REQ_FLAG);
	}
}

/*
 * The TA's side alone, for a TA stage that starts beside another job's 3D
 * (sgx544_ovl_ta_inval=0): the SLC's vertex requests and each core's TA-side
 * PDS cache (PDS_INV0; PDS_INV1 is the 3D's, ukernel/cores/sgx544.py). The
 * scene's first clear then invalidates the TA's caches as always, and the 3D
 * stage the whole set (docs/porting/ta-3d-overlap.md, "Caches").
 */
static void pvrsgx_cache_invalidate_ta(struct pvrsgx_device *sdev)
{
	if (sdev->family->mp)
		sgx_wr(sdev, SGX_CR_MASTER_SLC_CTRL_FLUSH_INV, SLC_FLUSH_INV_VERTEX_FLAG);
	for (u32 c = 0; c < sdev->num_cores; c++)
		sgx_wr(sdev, pvrsgx_core_bank(sdev, c) + SGX_CR_PDS_INV0, SGX_CR_PDS_INV_REQ_FLAG);
}

/*
 * TA/3D overlap on the SGX544 (docs/porting/ta-3d-overlap.md). Read when the
 * scheduler is made, so a change needs a reload:
 *  0 (PVRSGX_OVL_OFF): the serial path as before, untouched;
 *  1 (PVRSGX_OVL_SPLIT): a render's run in two stages, the TA stage (all but
 *    the hand-over) and the 3D stage (hand-over, 3D set-up, kick), still one
 *    job at a time;
 *  2 (PVRSGX_OVL_SAME_VM): the scheduler takes two jobs; a render's TA stage
 *    may run while the previous render's 3D does, when both are in one VM. Its
 *    3D stage then waits in the completion path for that 3D to end;
 *  3 (PVRSGX_OVL_ANY_VM): 2, and across VMs: the 3D is routed to its own
 *    directory list in every bank and the TA to list 0.
 * 2 and 3 need sgx544_pb_halves=1 or sgx544_ovl_one_list=1 (else they act as
 * 1). The halves hang a TA beside a 3D now and then (the page count, §12 of
 * docs/porting/ta-3d-overlap.md), and 3's cross-VM routing hung a 3D once
 * under Weston (§11).
 *
 * The default, PVRSGX_OVL_AUTO (-1), picks by the microkernel image: 2 on the
 * one free list when the image leaves the 3D's pages for the host to return
 * and the TA's and the DPM's events to the host (PVRSGX_UKFW_FOR_ONE_LIST,
 * docs/porting/ta-3d-single-list.md §10-12), the form that has run without a
 * hang or a wrong frame; 0 with any other image.
 */
#define PVRSGX_OVL_AUTO			(-1)
#define PVRSGX_OVL_OFF			0u
#define PVRSGX_OVL_SPLIT		1u
#define PVRSGX_OVL_SAME_VM		2u
#define PVRSGX_OVL_ANY_VM		3u
static int sgx544_overlap = PVRSGX_OVL_AUTO;
module_param(sgx544_overlap, int, 0444);
MODULE_PARM_DESC(sgx544_overlap, "SGX544: TA/3D overlap: -1 by the microkernel image (default: 2 on the one free list with an image whose features return the 3D's pages by the host and give it the TA's events, else 0), 0 off, 1 TA and 3D stages run apart but serially, 2 a render's TA beside the previous render's 3D in the same VM, 3 in any VM (2 and 3 need sgx544_pb_halves=1 or sgx544_ovl_one_list=1)");
static unsigned int sgx544_ovl_ta_inval = 1;
module_param(sgx544_ovl_ta_inval, uint, 0644);
MODULE_PARM_DESC(sgx544_ovl_ta_inval, "SGX544 overlap: before a TA stage that a 3D runs beside, invalidate every cache as a serial job does (1, default) or the TA's side alone (0)");
static unsigned int sgx544_ovl_3d_inval = 1;
module_param(sgx544_ovl_3d_inval, uint, 0644);
MODULE_PARM_DESC(sgx544_ovl_3d_inval, "SGX544 overlap: invalidate every cache again at a 3D stage the completion path runs (default 1)");
/*
 * 0x063c = 3 at a split render's 3D set-up, the 3D's page release
 * (pvrsgx_transfer_sgx544_setup()), when the PB has halves: 1 as a serial
 * render has it; 0 leaves it out, the scene's half then returned by the next
 * load of its free list rather than by the 3D (unknown U1's A/B).
 */
static unsigned int sgx544_ovl_dealloc = 1;
module_param(sgx544_ovl_dealloc, uint, 0644);
MODULE_PARM_DESC(sgx544_ovl_dealloc, "SGX544 overlap: with sgx544_pb_halves, the 3D returns its pages at its end (0x063c = 3) as a serial render's does (default 1; 0 leaves it out)");
static unsigned int sgx544_ovl_log;
module_param(sgx544_ovl_log, uint, 0644);
MODULE_PARM_DESC(sgx544_ovl_log, "SGX544 overlap: b0 log the overlap counts every 256 TA stages (default 0: off)");
#define PVRSGX_OVL_LOG_COUNTS_FLAG	BIT(0)
#define PVRSGX_OVL_LOG_EVERY		256u
/* The scheduler's credits: one job at a time, or a TA stage beside a 3D. */
#define PVRSGX_SCHED_CREDITS_SERIAL	1u
#define PVRSGX_SCHED_CREDITS_OVERLAP	2u
/* A job that may overlap takes one credit; every other job takes them all. */
#define PVRSGX_JOB_CREDITS_OVERLAP	1u
/*
 * The directory list the render form's 3D translates through (ukernel.py,
 * k_render3d: DIR_LIST_BASE1 and BIF_BANK0's 3D index 1); with
 * PVRSGX_OVL_ANY_VM the host routes the 3D there in every bank too.
 */
#define PVRSGX_OVL_3D_DIR_LIST		1u
/*
 * The SLC holds what USSE tasks store until something writes it back: the
 * flush and invalidate above runs only before a kick, so a job's stores sat in
 * the cache after its fence signaled and the CPU read the old memory (found
 * by the register-spilling probes). SLC_CTRL_FLUSH (0x4d2c) b4 writes
 * the whole cache back; written after jobs finish, before their fences signal.
 * No done bit is known for it (the bits read back as written): the read-back
 * below only orders the write.
 */
#define SGX_CR_MASTER_SLC_CTRL_FLUSH		0x4d2c
#define SLC_FLUSH_ALL_SHIFT			4
#define SLC_FLUSH_ALL_FLAG			BIT(SLC_FLUSH_ALL_SHIFT)

static void pvrsgx_slc_flush(struct pvrsgx_device *sdev)
{
	if (!sdev->family->mp || !sdev->family->mp->slc_ctrl)
		return;
	sgx_wr(sdev, SGX_CR_MASTER_SLC_CTRL_FLUSH, SLC_FLUSH_ALL_FLAG);
	sgx_rd(sdev, SGX_CR_MASTER_SLC_CTRL_FLUSH);
}

static int job_timeout_ms = -1;
module_param(job_timeout_ms, int, 0444);
MODULE_PARM_DESC(job_timeout_ms,
		 "How long a job may run before the GPU is reset, in ms (-1, the default: the core's own, 100 on the SGX530, 2000 elsewhere)");

static unsigned int pvrsgx_job_timeout_ms(const struct pvrsgx_device *sdev)
{
	if (job_timeout_ms >= 0)
		return job_timeout_ms;
	return sdev->family->job_timeout_ms ?: PVRSGX_JOB_TIMEOUT_MS;
}

/*
 * A render bigger than the parameter buffer is drawn in pieces: the TA runs
 * out of pages, the microkernel renders what is binned to free them, and the
 * TA goes on (docs/UKERNEL.md "Out of memory"). Such a frame can take longer
 * than one timeout and still be working. A job whose GPU has moved since the
 * last look gets another timeout, up to PVRSGX_JOB_MAX_TIMEOUTS in all. The
 * state is read only at a timeout, never on the kick path, so the first look
 * compares with zero and a render's first timeout gets a second.
 */
#define PVRSGX_JOB_MAX_TIMEOUTS	5

static_assert(sizeof_field(struct pvrsgx_job, progress) ==
	      (PVRSGX_DPM_PROGRESS_REGS + 1) * sizeof(u32));

/*
 * What moves while the GPU works on a render: the DPM's page state, as the TA
 * allocates and the 3D frees, and the kicks the microkernel has taken.
 */
static void pvrsgx_job_progress(struct pvrsgx_device *sdev, u32 *p)
{
	const u32 *regs = sdev->cr->dpm_progress;

	for (unsigned int i = 0; i < PVRSGX_DPM_PROGRESS_REGS; i++)
		p[i] = regs[i] ? sgx_rd(sdev, regs[i]) : 0;
	p[PVRSGX_DPM_PROGRESS_REGS] = pvrsgx_ccb_consumed(sdev);
}

/* Has @job's GPU moved since the last look, within the job's longest time? */
static bool pvrsgx_job_progressed(struct pvrsgx_device *sdev, struct pvrsgx_job *job)
{
	u32 now[ARRAY_SIZE(job->progress)];
	u64 ran = ktime_get_ns() - job->start_ns;

	if (job->type != DRM_POWERVR_SGX_JOB_TYPE_RENDER || !sdev->cr->dpm_progress[0] ||
	    job->sent_in_part || sdev->faulted || !READ_ONCE(sdev->powered) ||
	    ran >= (u64)PVRSGX_JOB_MAX_TIMEOUTS * pvrsgx_job_timeout_ms(sdev) * NSEC_PER_MSEC)
		return false;
	/* A page fault stalls the TA while the microkernel goes on: never more time. */
	if (sgx_rd(sdev, SGX_CR_BIF_INT_STAT) & sdev->cr->bif_int_stat_fault_req) {
		WRITE_ONCE(sdev->faulted, true);
		return false;
	}
	pvrsgx_job_progress(sdev, now);
	if (!memcmp(now, job->progress, sizeof(now)))
		return false;
	memcpy(job->progress, now, sizeof(now));
	drm_dbg_driver(&sdev->base, "render still drawing after %llu ms\n",
		       div_u64(ran, NSEC_PER_MSEC));
	return true;
}

/*
 * The scheduler's work (free_job, then run_job for the next job) on an ordered
 * high-priority queue of the driver's own instead of drm_sched's ordinary
 * one. A completion reaches the next run_job through two work hops; on the
 * ordinary queue each waits behind whatever the busy client's CPU runs
 * (docs/porting/ta-3d-overlap.md, "Queue efficiency"). On by default: on the
 * tablet the ready gaps went from 121 to 101 us with nothing else changed.
 */

static int cpu_latency_us = -1;
module_param(cpu_latency_us, int, 0444);
MODULE_PARM_DESC(cpu_latency_us,
		 "CPU latency limit while jobs are in flight, in us (-1, the default: the core's own, 50 on Cedarview, none elsewhere; 0: none)");

/*
 * Bring-up, SGX530 with allow_unisolated only (off unless probe_unmap_size is
 * set): clear the job VM's page-table entries for [probe_unmap_va, +size) just
 * before each job is pushed, so that a GPU read there faults (BIF_FAULT gives
 * the address) instead of stalling unseen. The VM's own ranges only: the
 * firmware heaps, whose tables are the kernel directory's, are left alone.
 */
static unsigned int probe_unmap_va, probe_unmap_size;
module_param(probe_unmap_va, uint, 0444);
MODULE_PARM_DESC(probe_unmap_va, "Bring-up (SGX530): GPU address to unmap before each job");
module_param(probe_unmap_size, uint, 0444);
MODULE_PARM_DESC(probe_unmap_size, "Bring-up (SGX530): bytes to unmap at probe_unmap_va (default 0, off)");

/*
 * SGX544: directory list 0 -- the list TA, 3D and host requests go through, under
 * 0x0bb4 = 0, which routes them here and not through BIF_BANK0's index
 * (sgx544-a31.md, "End of tile", thirteenth and fourteenth rounds) -- holds the
 * running job's VM. pvrsgx_run_job() puts it there before every job's first
 * register write or kick, copies and renders alike; the idle directory goes back
 * when no job is left, and a reset writes that too.
 */
static bool dir_list0_live;
/*
 * Set while run_job has list 0 on a job that isn't on the active list yet (its TA
 * pass and register writes run there): the done path then leaves list 0 alone, so
 * a job retiring meanwhile can't put the idle directory back under it.
 */
static bool dir_list0_hold;
/*
 * Orders the writes of list 0 and the hold flag between run_job and the done path.
 * run_job sets the hold and writes the job's directory under it, and clears the
 * hold under it once the job is on the active list. The done path looks at the
 * active list and the hold under it, and writes the idle directory before letting
 * go: it either sees a job (held or active) or writes before run_job does.
 * Without it the done path could find the active list empty, the run_job of the
 * next job then write its directory, put the job on the list and clear the hold,
 * and the done path, seeing no hold, put the idle directory under the running
 * job: its first read through list 0 a page fault (glmark2's scene changes, with
 * the scheduler's work on its high-priority queue). Taken under done_lock and
 * reset_lock, never the other way round.
 */
static DEFINE_MUTEX(dir_list0_lock);

/*
 * The idle directory's return to list 0 when the last job finishes, against
 * what the GPU may still do after the job's done signal (docs/porting/
 * ta-3d-overlap.md, "Page faults with list 0 idle"): two job page faults in a
 * full glmark2 run, requestor b8 (the region walk), with list 0 already idle.
 * sgx544_idle_dir (default 0: as before, the idle directory at once, before the
 * SLC write-back):
 *  b0 restore it after the SLC write-back (0x4d2c), not before;
 *  b1 first wait, up to sgx544_idle_dir_wait_us, for the pixel pipe's clocks
 *     (CLKGATESTATUS ISP, ISP2, TSP, PBE) off in every bank and no BIF read
 *     outstanding, logging what was still busy if the wait runs out;
 *  b2 first write the 3D's walk enable (0x051c) to 0 in every bank;
 *  b3 leave the finished job's directory in list 0 (the next job writes its own),
 *     the idle one going back only when the GPU is idle for good (suspend,
 *     reset) -- the finished job's VM must then outlive it (U).
 */
#define PVRSGX_IDLE_DIR_AFTER_SLC_FLAG		BIT(0)
#define PVRSGX_IDLE_DIR_WAIT_FLAG		BIT(1)
#define PVRSGX_IDLE_DIR_WALK_OFF_FLAG		BIT(2)
#define PVRSGX_IDLE_DIR_LAZY_FLAG		BIT(3)
#define PVRSGX_IDLE_DIR_WAIT_US_DEFAULT		200
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int sgx544_idle_dir;
module_param(sgx544_idle_dir, uint, 0644);
MODULE_PARM_DESC(sgx544_idle_dir, "SGX544: the idle directory's return to list 0 after the last job: b0 after the SLC write-back, b1 wait for the pixel pipe and BIF reads first, b2 walk enable 0x051c = 0 first, b3 not at all until suspend or reset (default 0: at once)");
static unsigned int sgx544_idle_dir_wait_us = PVRSGX_IDLE_DIR_WAIT_US_DEFAULT;
module_param(sgx544_idle_dir_wait_us, uint, 0644);
MODULE_PARM_DESC(sgx544_idle_dir_wait_us, "SGX544: sgx544_idle_dir b1's longest wait, in us (default 200)");
#else
static const unsigned int sgx544_idle_dir;
static const unsigned int sgx544_idle_dir_wait_us = PVRSGX_IDLE_DIR_WAIT_US_DEFAULT;
#endif
/* CLKGATESTATUS's pixel pipe (sgx544-a31.md): ISP b0, ISP2 b1, TSP b2, PBE b8. */
#define SGX544_CLKGATESTATUS_PIXEL_PIPE_MASK	(BIT(0) | BIT(1) | BIT(2) | BIT(8))
#define SGX544_IDLE_DIR_POLL_US			2
#define SGX544_CR_WALK_CTL			0x051c	/* the 3D's walk enable */
#define SGX544_CR_WALK_CTL_OFF_VAL		0
/* For a page fault's report: when list 0 last went idle, after which job's VM. */
static u64 idle_dir_ns;
static u32 idle_dir_after_pd;

/* Bank 0's and each core's pixel-pipe clocks, and the BIF's outstanding reads. */
#define SGX544_IDLE_DIR_BANKS		(1 + PVRSGX_SGX544_MAX_CORES)
static bool sgx544_idle_dir_busy(struct pvrsgx_device *sdev, u32 clk[SGX544_IDLE_DIR_BANKS],
				 u32 *reads)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	bool busy;

	clk[0] = sgx_rd(sdev, cr->clkgatestatus) & SGX544_CLKGATESTATUS_PIXEL_PIPE_MASK;
	busy = clk[0];
	for (u32 c = 0; c < sdev->num_cores && c + 1 < SGX544_IDLE_DIR_BANKS; c++) {
		clk[c + 1] = sgx_rd_core(sdev, c,
					 cr->clkgatestatus) & SGX544_CLKGATESTATUS_PIXEL_PIPE_MASK;
		busy |= clk[c + 1];
	}
	*reads = cr->bif_mem_req_stat ?
		 sgx_rd(sdev, cr->bif_mem_req_stat) & SGX_CR_BIF_MEM_REQ_STAT_READS : 0;
	return busy || *reads;
}

/* What sgx544_idle_dir asks for before the idle directory goes back. */
static void sgx544_idle_dir_prepare(struct pvrsgx_device *sdev)
{
	unsigned int mode = PVRSGX_PROBE(sgx544_idle_dir);
	u32 clk[SGX544_IDLE_DIR_BANKS] = {}, reads = 0, waited = 0;
	u32 max = PVRSGX_PROBE(sgx544_idle_dir_wait_us);
	bool busy;

	if (sdev->family->core != PVRSGX_CORE_SGX544)
		return;
	if (mode & PVRSGX_IDLE_DIR_WALK_OFF_FLAG)
		for (u32 c = 0; c < sdev->num_cores; c++)
			sgx_wr_core(sdev, c, SGX544_CR_WALK_CTL, SGX544_CR_WALK_CTL_OFF_VAL);
	if (!(mode & PVRSGX_IDLE_DIR_WAIT_FLAG))
		return;
	while ((busy = sgx544_idle_dir_busy(sdev, clk, &reads)) && waited < max) {
		udelay(SGX544_IDLE_DIR_POLL_US);
		waited += SGX544_IDLE_DIR_POLL_US;
	}
	if (busy)
		dev_info_ratelimited(sdev->base.dev,
				     "idle directory: still busy after %u us (pixel clocks bank 0 0x%03x, cores 0x%03x 0x%03x; BIF reads %u)\n",
				     waited, clk[0], clk[1], clk[2], reads);
	else if (waited)
		dev_dbg_ratelimited(sdev->base.dev, "idle directory: the pixel pipe went idle after %u us\n",
				    waited);
}

static void job_idle_dir(struct pvrsgx_device *sdev)
{
	idle_dir_after_pd = sgx_rd(sdev, sgx_cr_bif_dir_list_base(0));
	sgx544_idle_dir_prepare(sdev);
	pvrsgx_bif_dir_list0(sdev, pvrsgx_mmu_pd_addr(pvrsgx_idle_mmu(sdev)));
	idle_dir_ns = ktime_get_ns();
	WRITE_ONCE(dir_list0_live, false);
}

/*
 * The done path's idle directory: only with no job on the active list, none that
 * run_job holds list 0 for and no 3D stage waiting, all looked at under
 * dir_list0_lock. Caller holds done_lock (ovl.pending's).
 */
static void job_idle_dir_if_idle(struct pvrsgx_device *sdev)
{
	unsigned long flags;
	bool busy;

	mutex_lock(&dir_list0_lock);
	spin_lock_irqsave(&sdev->fence_lock, flags);
	busy = !list_empty(&sdev->active);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	if (!busy && !sdev->ovl.pending && dir_list0_live && !dir_list0_hold &&
	    READ_ONCE(sdev->powered))
		job_idle_dir(sdev);
	mutex_unlock(&dir_list0_lock);
}

/* run_job: list 0 on @pd, held for the job until dir_list0_release(). */
static void dir_list0_take(struct pvrsgx_device *sdev, u32 pd)
{
	mutex_lock(&dir_list0_lock);
	WRITE_ONCE(dir_list0_hold, true);
	pvrsgx_bif_dir_list0(sdev, pd);
	WRITE_ONCE(dir_list0_live, true);
	mutex_unlock(&dir_list0_lock);
}

/* run_job: the job is on the active list, or never will be: the done path may idle list 0. */
static void dir_list0_release(void)
{
	mutex_lock(&dir_list0_lock);
	WRITE_ONCE(dir_list0_hold, false);
	mutex_unlock(&dir_list0_lock);
}

/*
 * Bring-up, SGX544 (default 0, off): while a transfer runs, directory list n
 * (bits 0-3, 1 up to the EDM's list less one) = the transfer's VM in every bank
 * and BIF_BANK0's 3D index = n in the cores' banks, bit 4 in bank 0's too, the
 * EDM's index kept: a stock transfer's cores read BIF_BANK0 0x4007 with list 4
 * (end) or 2 (busy) the context's directory (sgx544-a31.md, "End of tile").
 * Undone when no job is left; a reset undoes it too. Writable between jobs.
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int probe_list_3d;
module_param(probe_list_3d, uint, 0644);
MODULE_PARM_DESC(probe_list_3d, "Bring-up (SGX544): b0-3 list n = the transfer's VM, the cores' BIF_BANK0 3D index n; b4 bank 0's too (default 0, off)");
#else
static const unsigned int probe_list_3d;
#endif
static unsigned int probe_list_3d_live;
/* probe_list_3d: b0-3 the list, b4 also bank 0. */
#define PROBE_LIST_3D_LIST_MASK		GENMASK(3, 0)
#define PROBE_LIST_3D_BANK0_SHIFT	4
#define PROBE_LIST_3D_BANK0_FLAG	BIT(PROBE_LIST_3D_BANK0_SHIFT)

/*
 * Bring-up, SGX544 (default none): reg,value pairs (up to 128) written just
 * before each transfer is sent, after the directory list 0 set-up, to replay a
 * stock transfer's registers. Writable between jobs. The microkernel's own writes
 * to a register (the transfer command's) come after and win.
 *
 * Two pseudo-registers wait, for a load sequence (the DPM's free-list and
 * state loads, sgx544-a31.md "DPM set-up"): 0x10118,m waits up to 10 ms for
 * every bit of m in EVENT_STATUS2 and then clears them through
 * EVENT_HOST_CLEAR2; 0x1012c,m the same with EVENT_STATUS and
 * EVENT_HOST_CLEAR. Each logs what it read.
 *
 * For a host-driven TA pass before the 3D (sgx544-a31.md, "A TA pass"):
 * 0x10200,base hands the TA's live free-list state to the 3D as the SGX545's
 * 3D start does (0x0600 = base, or 0x0618 when 0; 0x0604 = 0x0700, 0x064c =
 * 0x0710 << 16, 0x0660 = 0x0724 >> 16 | (0x072c >> 16) << 16; 0x0664 = 5,
 * 0x0680 = 1, then EVENT_STATUS2 b1 waited for and cleared), logging each
 * value; 0x2RRRR,n logs n (at most 64) registers from RRRR, a word apart.
 *
 * Behind DRM_POWERVR_SGX_BRINGUP_PROBES: a normal build has none.
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
/* A reg,value pair is two words; the parameter takes 256 of them, 128 pairs. */
#define PROBE_PAIR_WORDS		2
#define PROBE_XFER_REGS_WORDS		256
/* A register is a 16-bit, word-aligned offset; the pseudo-registers sit above it. */
#define PROBE_REG_MASK			GENMASK(15, 0)
#define PROBE_REG_ALIGN_MASK		GENMASK(1, 0)
#define PROBE_REG_OFFSET_MAX		(PROBE_REG_MASK + 1)
/* The log reads at most 64 registers, eight words at a time. */
#define PROBE_LOG_REGS_MAX		64u
#define PROBE_LOG_REGS_BATCH		8u
#define PROBE_WORD_BYTES		4

static unsigned int probe_xfer_regs[PROBE_XFER_REGS_WORDS];
static int probe_xfer_regs_n;
module_param_array(probe_xfer_regs, uint, &probe_xfer_regs_n, 0644);
MODULE_PARM_DESC(probe_xfer_regs, "Bring-up (SGX544): reg,value pairs written before each transfer is sent; 0x10118,m / 0x1012c,m wait for bits m in EVENT_STATUS2 / EVENT_STATUS and clear them; 0x10200,b the 3D free list from the TA's; 0x10300,0 list 0 = the job's directory again, invalidated; 0x2RRRR,n log n registers (default none)");

#define PROBE_WAIT		0x10000
#define PROBE_HANDOVER		0x10200
#define PROBE_HANDOVER_DONE	BIT(1)	/* EVENT_STATUS2: the 3D took the free list */
#define PROBE_LIST0		0x10300
#define PROBE_LOG		0x20000

/* The log's own limits: at most 64 registers, read eight words at a time. */
#define PROBE_LOG_REGS_MAX		64u
#define PROBE_LOG_REGS_BATCH		8u
#define PROBE_WORD_BYTES		4

static void probe_xfer_regs_log(struct pvrsgx_device *sdev, u32 reg, u32 n)
{
	u32 v[PROBE_LOG_REGS_BATCH];

	n = min(n, PROBE_LOG_REGS_MAX);
	for (u32 i = 0; i < n; i += PROBE_LOG_REGS_BATCH) {
		u32 k = min(n - i, PROBE_LOG_REGS_BATCH);

		for (u32 j = 0; j < k; j++)
			v[j] = sgx_rd(sdev, reg + PROBE_WORD_BYTES * (i + j));
		drm_warn(&sdev->base, "probe: 0x%04x: %*ph\n", reg + PROBE_WORD_BYTES * i,
			 (int)(PROBE_WORD_BYTES * k), v);
	}
}

static void probe_xfer_regs_handover(struct pvrsgx_device *sdev, u32 base)
{
	u32 head = sgx_rd(sdev, SGX544_TA_DPM_HEAD), prev = sgx_rd(sdev, SGX544_TA_DPM_PREV);
	u32 taken = sgx_rd(sdev, SGX544_TA_DPM_TAKEN), taken2 = sgx_rd(sdev, SGX544_TA_DPM_TAKEN2);
	u32 start = taken >> SGX544_TA_PAGE_SHIFT |
		    (taken2 >> SGX544_TA_PAGE_SHIFT) << SGX544_TA_PAGE_SHIFT;

	if (!base)
		base = sgx_rd(sdev, SGX544_TA_DPM_FREE_LIST);
	drm_warn(&sdev->base,
		 "probe: hand-over 0x0700 0x%08x 0x0710 0x%08x 0x0724 0x%08x 0x072c 0x%08x: 0x0600 0x%08x 0x0604 0x%08x 0x064c 0x%08x 0x0660 0x%08x\n",
		 head, prev, taken, taken2, base, head, prev << SGX544_TA_PAGE_SHIFT, start);
	pvrsgx_ta_handover(sdev, base);
}

/* True when every bit arrived; false when the wait timed out. */
static bool probe_xfer_regs_wait(struct pvrsgx_device *sdev, u32 reg, u32 mask)
{
	u32 st = pvrsgx_ta_wait(sdev, reg, mask);
	bool ok = (st & mask) == mask;

	drm_warn(&sdev->base, "probe: wait 0x%04x & 0x%08x: 0x%08x%s\n", reg, mask, st,
		 ok ? "" : " (timed out)");
	return ok;
}

static void probe_xfer_regs_write(struct pvrsgx_device *sdev, u32 job_pd)
{
	int n = READ_ONCE(probe_xfer_regs_n);

	for (int i = 0; i + PROBE_PAIR_WORDS <= n && i + PROBE_PAIR_WORDS <= PROBE_XFER_REGS_WORDS;
	     i += PROBE_PAIR_WORDS) {
		u32 reg = probe_xfer_regs[i], v = probe_xfer_regs[i + 1];

		/*
		 * A timed-out wait ends the list here: what follows it, the
		 * hand-over above all, would run on a free list the load never
		 * finished, and the 3D writing through that hangs the SoC.
		 */
		if (reg == (PROBE_WAIT | SGX_CR_EVENT_STATUS2) ||
		    reg == (PROBE_WAIT | SGX_CR_EVENT_STATUS)) {
			if (!probe_xfer_regs_wait(sdev, reg & ~PROBE_WAIT, v))
				break;
		} else if (reg == PROBE_HANDOVER) {
			probe_xfer_regs_handover(sdev, v);
			if (!probe_xfer_regs_wait(sdev, SGX_CR_EVENT_STATUS2, PROBE_HANDOVER_DONE))
				break;
		} else if (reg == PROBE_LIST0) {
			pvrsgx_bif_dir_list0(sdev, job_pd);
			drm_warn(&sdev->base, "probe: directory list 0 = 0x%08x (the job's VM), invalidated\n",
				 job_pd);
		} else if ((reg & ~PROBE_REG_MASK) == PROBE_LOG && !(reg & PROBE_REG_ALIGN_MASK)) {
			probe_xfer_regs_log(sdev, reg & PROBE_REG_MASK, v);
		} else if (reg < PROBE_REG_OFFSET_MAX && !(reg & PROBE_REG_ALIGN_MASK)) {
			sgx_wr(sdev, reg, v);
		}
	}
}
#endif /* DRM_POWERVR_SGX_BRINGUP_PROBES */

static void probe_unmap(struct pvrsgx_job *job)
{
	struct pvrsgx_vm *vm = job->ctx->vm;

	if (!probe_unmap_size || vm->sdev->family->core != PVRSGX_CORE_SGX530 ||
	    !pvrsgx_allow_unisolated)
		return;
	drm_warn(&vm->sdev->base, "probe: unmapping 0x%08x +0x%x for job type %u\n",
		 probe_unmap_va, probe_unmap_size, job->type);
	pvrsgx_mmu_unmap(vm->mmu, probe_unmap_va & ~(SGX_MMU_PAGE_SIZE - 1), probe_unmap_size);
}

/*
 * Two jobs on the GPU at once, so one render's TA runs while another's 3D
 * finishes. Off until proven: it needs the microkernel to take a TA while a 3D
 * is in flight. A reset then cancels both, and both contexts are refused.
 */

static struct pvrsgx_job *to_pvrsgx_job(struct drm_sched_job *sched_job)
{
	return container_of(sched_job, struct pvrsgx_job, base);
}

static const char *fence_driver_name(struct dma_fence *fence)
{
	return "powervr_sgx";
}

static const char *fence_timeline_name(struct dma_fence *fence)
{
	return "sgx";
}

static const struct dma_fence_ops pvrsgx_fence_ops = {
	.get_driver_name = fence_driver_name,
	.get_timeline_name = fence_timeline_name,
};

struct pvrsgx_usage *pvrsgx_usage_new(void)
{
	struct pvrsgx_usage *u = kzalloc_obj(*u);

	if (u)
		kref_init(&u->ref);
	return u;
}

struct pvrsgx_usage *pvrsgx_usage_get(struct pvrsgx_usage *u)
{
	kref_get(&u->ref);
	return u;
}

static void usage_release(struct kref *ref)
{
	kfree(container_of(ref, struct pvrsgx_usage, ref));
}

void pvrsgx_usage_put(struct pvrsgx_usage *u)
{
	if (u)
		kref_put(&u->ref, usage_release);
}

static void context_release(struct kref *ref)
{
	struct pvrsgx_context *ctx = container_of(ref, struct pvrsgx_context, ref);
	struct pvrsgx_device *sdev = ctx->sdev;

	pvrsgx_render_ctx_fini(sdev, ctx);
	pvrsgx_transfer_ctx_fini(sdev, ctx);
	/*
	 * The next command flushes the GPU's data caches, or a later client at
	 * the same addresses reads this one's.
	 */
	mutex_lock(&sdev->ccb_lock);
	sdev->fw.cache_control |= PVRSGX_CC_INVAL_DATA;
	mutex_unlock(&sdev->ccb_lock);
	pvrsgx_vm_put(ctx->vm);
	pvrsgx_usage_put(ctx->usage);
	kfree(ctx);
	atomic_dec(&sdev->live.contexts);
}

void pvrsgx_context_put(struct pvrsgx_context *ctx)
{
	kref_put(&ctx->ref, context_release);
}

static void context_put(struct pvrsgx_context *ctx)
{
	pvrsgx_context_put(ctx);
}

/*
 * How many completions the microkernel reports beyond those accounted, when it
 * counts them (PVRSGX_UKFW_DONE_SEQ); otherwise -1. It counts jobs, in order,
 * and the no-ops the kernel sends that are not jobs (job_completions()); not
 * POWER.
 */
static s64 jobs_finished(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_fw_ta3d_ctl *t = sdev->fw.cpu[PVRSGX_FW_TA3DCTL];

	if (!(sdev->fw.features & PVRSGX_UKFW_DONE_SEQ))
		return -1;
	return (u32)(READ_ONCE(t->done_seq) - sdev->done_seq);
}

/*
 * The completions a counting microkernel reports before @job's: one per no-op
 * the kernel sent ahead of it since the last job signaled, and its own.
 */
static u32 job_completions(struct pvrsgx_device *sdev, struct pvrsgx_job *job)
{
	return job->noops_before - sdev->noops_seen + 1;
}

/* A job off the GPU, done or ended by a reset: its time on it, for fdinfo. */
static void job_account(struct pvrsgx_job *job, u64 now)
{
	if (job->type == DRM_POWERVR_SGX_JOB_TYPE_NULL || now < job->start_ns)
		return;
	atomic64_add(now - job->start_ns, &job->ctx->usage->busy_ns);
}

static bool job_done(struct pvrsgx_job *job, u64 consumed)
{
	if (job->done_cpu)
		return (s32)(READ_ONCE(*job->done_cpu) - job->done_val) >= 0;
	return job->ccb_seq <= consumed;
}

/* Whether the oldest job on the GPU is done; for the hard IRQ handler. */
bool pvrsgx_job_oldest_done(struct pvrsgx_device *sdev)
{
	struct pvrsgx_job *job;
	unsigned long flags;
	bool done;

	spin_lock_irqsave(&sdev->fence_lock, flags);
	job = list_first_entry_or_null(&sdev->active, struct pvrsgx_job, node);
	done = job && (sdev->fw.features & PVRSGX_UKFW_DONE_SEQ ?
		       jobs_finished(sdev) >= job_completions(sdev, job) :
		       job_done(job, pvrsgx_ccb_consumed(sdev)));
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	return done;
}

/*
 * A page fault stalls the faulting requestor, and the SGX545 raises no host
 * event for it: the done check reads the BIF. Caller holds the reset lock, so
 * no reset is gating the clocks or clearing the fault.
 */
static bool pvrsgx_job_bif_fault(struct pvrsgx_device *sdev)
{
	bool fault = false;
	int idx;

	if (sdev->faulted)
		return true;
	if (!sdev->lost && READ_ONCE(sdev->powered) && drm_dev_enter(&sdev->base, &idx)) {
		fault = sgx_rd(sdev, SGX_CR_BIF_INT_STAT) & sdev->cr->bif_int_stat_fault_req;
		drm_dev_exit(idx);
	}
	return fault;
}

static bool job_kick_pending(struct pvrsgx_device *sdev);

/* Signal every job the firmware has finished. Runs in the IRQ thread and the poll work. */
void pvrsgx_job_process_done(struct pvrsgx_device *sdev)
{
	struct pvrsgx_job *job, *tmp;
	unsigned long flags;
	bool more, reap = false, locked, held, fault = false, fault_pending = false, idle;
	LIST_HEAD(finished);
	bool cookie;
	u64 consumed;
	s64 n;

	mutex_lock(&sdev->done_lock);
	/* A reset under way: no BIF to read, so nothing signals until the next look. */
	locked = mutex_trylock(&sdev->reset_lock);
	/* Under the lock a reset fails the old jobs under: no count from before it. */
	consumed = pvrsgx_ccb_consumed(sdev);
	cookie = dma_fence_begin_signalling();
	spin_lock_irqsave(&sdev->fence_lock, flags);
	n = jobs_finished(sdev);
	/*
	 * Read after the done counts: a render that faulted and still finished
	 * shows both. Then none signals as done; the reset fails them all, the
	 * oldest with -EFAULT and its context guilty.
	 */
	held = !locked || pvrsgx_job_bif_fault(sdev);
	list_for_each_entry_safe(job, tmp, &sdev->active, node) {
		/* A TA pass that never finished: the reset that follows fails it. */
		if (job->ta_failed)
			continue;
		if (held)
			break;
		if (n >= 0) {
			u32 need = job_completions(sdev, job);

			if (n < need)
				break;
			n -= need;
			sdev->done_seq += need;
			sdev->noops_seen = job->noops_before;
		} else if (!job_done(job, consumed)) {
			break;
		}
		list_move_tail(&job->node, &finished);
		if (job->type == DRM_POWERVR_SGX_JOB_TYPE_RENDER) {
			sdev->renders_done++;
			reap = true;
		} else if (job->type == DRM_POWERVR_SGX_JOB_TYPE_TRANSFER) {
			sdev->transfers_done++;
			reap = true;
		}
	}
	more = !list_empty(&sdev->active);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	if (locked && held && more && !sdev->faulted) {
		WRITE_ONCE(sdev->faulted, true);
		fault = true;
	}
	/*
	 * (a 3D stage waiting below goes on in this VM: the lists stay as they are).
	 * A first look; the next job's run_job may start once the fence lock is let
	 * go, so job_idle_dir_if_idle() looks again under dir_list0_lock.
	 */
	idle = !more && !sdev->ovl.pending && READ_ONCE(dir_list0_live) &&
	       !READ_ONCE(dir_list0_hold) &&
	       READ_ONCE(sdev->powered) &&
	       !(PVRSGX_PROBE(sgx544_idle_dir) & PVRSGX_IDLE_DIR_LAZY_FLAG);
	if (idle && !(PVRSGX_PROBE(sgx544_idle_dir) & PVRSGX_IDLE_DIR_AFTER_SLC_FLAG)) {
		job_idle_dir_if_idle(sdev);
		idle = false;
	}
	if (!more && !sdev->ovl.pending && READ_ONCE(probe_list_3d_live) &&
	    READ_ONCE(sdev->powered)) {
		pvrsgx_probe_list3d(sdev, READ_ONCE(probe_list_3d_live), 0, true);
		WRITE_ONCE(probe_list_3d_live, 0);
	}
	/* The timing sample first, so the cache write-back below is not in it. */
	if (locked && !list_empty(&finished)) {
		sdev->ovl.done_ns = ktime_get_ns();
		pvrsgx_gputime_jobs_done(sdev, &finished);
	}
	/* Bring-up: the TA's DPM counters after a serial render (no TA stage beside it). */
	if (locked && !list_empty(&finished) && !more && !sdev->ovl.pending &&
	    sdev->ovl.mode < PVRSGX_OVL_SAME_VM && READ_ONCE(sdev->powered))
		pvrsgx_ta_render_end(sdev);
	/* Before the fences signal: what the jobs stored reaches memory first. */
	if (locked && !list_empty(&finished) && READ_ONCE(sdev->powered))
		pvrsgx_slc_flush(sdev);
	/* sgx544_idle_dir b0: list 0 idle only once the write-back is under way */
	if (idle)
		job_idle_dir_if_idle(sdev);
	/*
	 * The 3D whose end a waiting 3D stage needed has ended (sgx544_overlap >= 2):
	 * that stage now, before the finished jobs signal, so the scheduler, which
	 * a signal frees a credit of, can't start another TA stage first
	 * (docs/porting/ta-3d-overlap.md, "Ordering").
	 */
	if (sdev->ovl.pending && !more) {
		if (!locked || !READ_ONCE(sdev->powered)) {
			more = true;			/* look again */
		} else if (held) {
			/* a fault with nothing on the GPU: the reset fails the waiting job */
			if (!sdev->faulted) {
				WRITE_ONCE(sdev->faulted, true);
				fault = true;
			}
		} else if (job_kick_pending(sdev)) {
			more = true;
		} else {
			fault_pending = true;
		}
	}
	if (locked)
		mutex_unlock(&sdev->reset_lock);

	list_for_each_entry(job, &finished, node) {
		pvrsgx_prime_flush(job, true);
		pvrsgx_render_job_done(job);
	}
	spin_lock_irqsave(&sdev->fence_lock, flags);
	list_for_each_entry_safe(job, tmp, &finished, node) {
		u64 now = ktime_get_ns();

		list_del_init(&job->node);
		job_account(job, now);
		pvrsgx_gputime_job_signaled(sdev, job, now);
		trace_pvrsgx_job_done(job->type, job->hw_fence->seqno);
		dma_fence_signal_locked(job->hw_fence);
	}
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	dma_fence_end_signalling(cookie);
	/* Queued under the lock, so a waiter that takes it can flush it. */
	if (reap || !list_empty_careful(&sdev->inval_waits))
		queue_work(sdev->free_wq, &sdev->reap_work);
	mutex_unlock(&sdev->done_lock);

	/* End the jobs at once rather than at their timeout. */
	if (fault || fault_pending) {
		drm_sched_fault(&sdev->sched);
		return;
	}
	/* With a count the interrupt does it, and the poll is only a backstop. */
	if (more)
		mod_delayed_work(sdev->wq, &sdev->poll_work,
				 sdev->fw.features & PVRSGX_UKFW_DONE_SEQ && locked ? HZ / 10 : 1);
}

static void reap_work_fn(struct work_struct *work)
{
	struct pvrsgx_device *sdev = container_of(work, struct pvrsgx_device, reap_work);
	unsigned long flags;
	u64 done, xdone;

	spin_lock_irqsave(&sdev->fence_lock, flags);
	done = sdev->renders_done;
	xdone = sdev->transfers_done;
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	/* Lost, the GPU is stopped for good: everything can go. */
	if (READ_ONCE(sdev->lost)) {
		done = U64_MAX;
		xdone = U64_MAX;
	}
	pvrsgx_kobj_reap(sdev, done, xdone);
	pvrsgx_ccb_inval_reap(sdev, false);
}

static void poll_work_fn(struct work_struct *work)
{
	struct pvrsgx_device *sdev = container_of(to_delayed_work(work), struct pvrsgx_device,
						  poll_work);

	pvrsgx_job_process_done(sdev);
}

/*
 * SGX530 and SGX535: how long the USE reset below waits, spinning: for the
 * ISP's and the 2D's clocks to go off (or the BIF's reads to drain), a look
 * every 1 us for 2 ms at most; and each half of the reset pulse, 5 us.
 */
#define SGX530_USE_RESET_CLOCKS_POLL_US		1
#define SGX530_USE_RESET_CLOCKS_TIMEOUT_US	2000
#define SGX530_USE_RESET_PULSE_US		5
/* The SGX530's and SGX535's USE reset: bit 3 is their TA's (sgx530.md) */
#define SGX530_CR_SOFT_RESET_USE_RESET		BIT(4)

/*
 * SGX530 and SGX535: a transfer leaves the USE holding a resource; reset until
 * the missing free is found. Only when idle: no job, and the ISP's (b4) and
 * 2D's (b0) clocks off. The USE's, TSP's and TA's stay on with no job
 * (idle, after a copy, after a TA timeout). The USE reset is bit 4. With
 * every clock forced on (PVRSGX_QUIRK_CLOCKS_ON), the BIF's reads drained
 * instead: on the SGX535 a transfer after a completed one rendered nothing
 * without this reset.
 *
 * A host-tiled frame is a transfer per 16 tiles, so this runs before each:
 * it spins rather than sleeps, as each sleep cost more than the transfer.
 */
static void sgx530_use_reset(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 busy = BIT(4) | BIT(0), reg = cr->clkgatestatus;
	unsigned long flags;
	bool idle;
	u32 gate;

	if (sdev->family->core != PVRSGX_CORE_SGX530 &&
	    sdev->family->core != PVRSGX_CORE_SGX535)
		return;
	if (sdev->family->quirks & PVRSGX_QUIRK_CLOCKS_ON) {
		reg = cr->bif_mem_req_stat;
		busy = cr->bif_mem_req_stat_reads;
	}
	spin_lock_irqsave(&sdev->fence_lock, flags);
	idle = list_empty(&sdev->active);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	if (!idle)
		return;
	if (read_poll_timeout_atomic(sgx_rd, gate, !(gate & busy), SGX530_USE_RESET_CLOCKS_POLL_US,
				     SGX530_USE_RESET_CLOCKS_TIMEOUT_US, false,
				     sdev, reg)) {
		drm_dbg_ratelimited(&sdev->base, "%s USE reset skipped: 0x%04x 0x%08x\n",
				    sdev->family->name, reg, gate);
		return;
	}
	sgx_wr(sdev, SGX_CR_SOFT_RESET, SGX530_CR_SOFT_RESET_USE_RESET);
	sgx_rd(sdev, SGX_CR_SOFT_RESET);
	udelay(SGX530_USE_RESET_PULSE_US);
	sgx_wr(sdev, SGX_CR_SOFT_RESET, 0);
	sgx_rd(sdev, SGX_CR_SOFT_RESET);
	udelay(SGX530_USE_RESET_PULSE_US);
}

/* Whether @job's TA and 3D run as two stages (sgx544_overlap >= 1). */
static bool job_split(const struct pvrsgx_job *job)
{
	const struct pvrsgx_device *sdev = job->ctx->sdev;

	return sdev->ovl.mode >= PVRSGX_OVL_SPLIT && sdev->family->core == PVRSGX_CORE_SGX544 &&
	       job->type == DRM_POWERVR_SGX_JOB_TYPE_TRANSFER && job->transfer.ta &&
	       job->transfer.scene.nkicks && job->transfer.render_3d;
}

/*
 * Whether @job's TA stage may run beside another job's 3D: a split render
 * whose scene is per-core (no MASTER_CORE write) on a PB with halves.
 */
static bool job_may_overlap(const struct pvrsgx_job *job)
{
	return job->ctx->sdev->ovl.mode >= PVRSGX_OVL_SAME_VM && job_split(job) &&
	       pvrsgx_ta_scene_per_core(job) &&
	       (job->transfer.ta->pb->halves || job->transfer.ta->pb->one_list);
}

bool pvrsgx_job_gpu_busy(struct pvrsgx_device *sdev)
{
	unsigned long flags;
	bool busy;

	spin_lock_irqsave(&sdev->fence_lock, flags);
	busy = !list_empty(&sdev->active);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	return busy;
}

/*
 * Before a TA beside a 3D: until the microkernel has taken that 3D's kick. Its kick and the
 * scene's start invalidate the same caches and clear the same done bits, so one could take the
 * other's. A kick not taken in time is the job time-out's to find.
 */
#define PVRSGX_OVL_KICK_TAKEN_POLL_US	5
#define PVRSGX_OVL_KICK_TAKEN_WAIT_US	10000
static void ovl_kick_taken(struct pvrsgx_device *sdev)
{
	u64 sent = READ_ONCE(sdev->ccb_issued), taken;

	if (read_poll_timeout(pvrsgx_ccb_consumed, taken, taken >= sent,
			      PVRSGX_OVL_KICK_TAKEN_POLL_US,
			      PVRSGX_OVL_KICK_TAKEN_WAIT_US, false, sdev))
		dev_warn_ratelimited(sdev->base.dev, "overlap: the 3D's kick not taken yet\n");
}

/*
 * PVRSGX_OVL_ANY_VM: the 3D on its own directory list (PVRSGX_OVL_3D_DIR_LIST)
 * in every bank, BIF_BANK0's TA index 0 in every bank, so the TA beside it
 * translates through list 0 and its job's directory.
 */
static void ovl_route_3d(struct pvrsgx_device *sdev, u32 pd)
{
	pvrsgx_probe_list3d(sdev, PVRSGX_OVL_3D_DIR_LIST, pd, true);
	WRITE_ONCE(probe_list_3d_live, PVRSGX_OVL_3D_DIR_LIST);
	sdev->ovl.pd_3d = pd;
}

/* A job that reached the GPU: its timing, its place on the active list. */
static void job_kicked(struct pvrsgx_device *sdev, struct pvrsgx_job *job)
{
	unsigned long flags;

	job->start_ns = ktime_get_ns();
	sdev->ovl.kick_3d_ns = job->start_ns;
	pvrsgx_gputime_job_start(sdev, job);
	/* After the send, so every no-op ahead of it counts; one just after only delays it. */
	job->noops_before = READ_ONCE(sdev->noops_sent);
	trace_pvrsgx_kick(job->type, job->ccb_seq, job->hw_fence->seqno);
	spin_lock_irqsave(&sdev->fence_lock, flags);
	list_add_tail(&job->node, &sdev->active);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
}

/*
 * A job whose TA or 3D stage failed: nothing of it reached the microkernel. It
 * goes on the active list for the reset to fail, through the path a page fault
 * takes, so the next job starts on a clean core. The caller faults the scheduler.
 */
static void job_stage_failed(struct pvrsgx_device *sdev, struct pvrsgx_job *job)
{
	unsigned long flags;

	mutex_lock(&sdev->kobj_lock);
	sdev->transfers_submitted--;
	mutex_unlock(&sdev->kobj_lock);
	job->ta_failed = true;
	/* Never sent: the reset's accounting starts here, not at zero. */
	job->start_ns = ktime_get_ns();
	spin_lock_irqsave(&sdev->fence_lock, flags);
	list_add_tail(&job->node, &sdev->active);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
}

/*
 * A split render's 3D stage: the hand-over, the 3D's set-up, the kick. With no
 * other 3D on the GPU and no TA running: from run_job when the GPU is idle, or
 * from the completion path, under done_lock and reset_lock, once the 3D before
 * it has ended. Nothing in it sleeps longer than the TA's waits.
 */
static int job_stage_3d(struct pvrsgx_device *sdev, struct pvrsgx_job *job, bool deferred)
{
	u32 pd = pvrsgx_mmu_pd_addr(job->ctx->vm->mmu);
	u32 data[6] = {};
	int err;

	/* A deferred stage: the caches as a job's start has them (sgx544_ovl_3d_inval) */
	if (deferred && READ_ONCE(sgx544_ovl_3d_inval))
		pvrsgx_cache_invalidate(sdev);
	if (!READ_ONCE(sgx544_ovl_dealloc) &&
	    (job->transfer.ta->pb->halves || job->transfer.ta->pb->one_list))
		job->transfer.dpm_committed = true;
	err = pvrsgx_ta_setup_3d(job);
	if (err) {
		drm_err_ratelimited(&sdev->base, "TA hand-over failed (%d); resetting\n", err);
		return err;
	}
	pvrsgx_transfer_sgx544_setup(job);
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
	probe_xfer_regs_write(sdev, pd);
#endif
	/* List 0 on the job's VM again: a retiring job may have put idle back. */
	mutex_lock(&dir_list0_lock);
	pvrsgx_bif_dir_list0(sdev, pd);
	WRITE_ONCE(dir_list0_live, true);
	mutex_unlock(&dir_list0_lock);
	if (sdev->ovl.mode >= PVRSGX_OVL_ANY_VM)
		ovl_route_3d(sdev, pd);
	pvrsgx_transfer_job_build(job, data);
	err = pvrsgx_ccb_send(sdev, PVRSGX_KCMD_RENDER_3D, data, &job->ccb_seq);
	if (err)
		drm_err_ratelimited(&sdev->base,
				    "3D not sent to the microkernel (%d); resetting\n", err);
	return err;
}

/*
 * The completion path's half (pvrsgx_job_process_done()): the waiting job's 3D
 * stage, the 3D before it ended. Under done_lock and reset_lock. False when the
 * stage failed, the job then on the active list for the reset to fail.
 */
static bool job_kick_pending(struct pvrsgx_device *sdev)
{
	struct pvrsgx_job *job = sdev->ovl.pending;
	int idx, err = -ENODEV;

	sdev->ovl.pending = NULL;
	if (drm_dev_enter(&sdev->base, &idx)) {
		err = job_stage_3d(sdev, job, true);
		drm_dev_exit(idx);
	}
	if (err) {
		job_stage_failed(sdev, job);
		return false;
	}
	job_kicked(sdev, job);
	return true;
}

/*
 * run_job for a split render (sgx544_overlap >= 1): the TA stage, then, under
 * done_lock, the 3D stage at once if the GPU is idle, else the job waits in
 * ovl.pending for the completion path. Its fence goes back to the scheduler
 * either way. @live: a 3D was on the GPU as the stage began.
 */
static struct dma_fence *run_job_split(struct pvrsgx_job *job, struct dma_fence *fence,
				       int idx, bool live)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	bool failed = false;
	int err;

	job->transfer.ta->live_3d = live;
	if (live) {
		sdev->ovl.overlapped++;
		/* the TA beside another VM's 3D: list 0 for the TA in every bank */
		if (sdev->ovl.mode >= PVRSGX_OVL_ANY_VM && sdev->ovl.pd_3d)
			ovl_route_3d(sdev, sdev->ovl.pd_3d);
	}
	pvrsgx_gputime_ta_start(job);
	err = pvrsgx_ta_setup_ta(job);
	pvrsgx_gputime_ta_end(job);
	if (err)
		drm_err_ratelimited(&sdev->base, "TA pass failed (%d); resetting\n", err);

	mutex_lock(&sdev->done_lock);
	dma_fence_put(sdev->last_fence);
	sdev->last_fence = dma_fence_get(fence);
	sdev->ovl.last_vm = job->ctx->vm;
	if (err) {
		job_stage_failed(sdev, job);
		failed = true;
	} else if (pvrsgx_job_gpu_busy(sdev)) {
		/* never signaled before its kick: the accounting of a reset starts here */
		job->start_ns = ktime_get_ns();
		sdev->ovl.pending = job;
		sdev->ovl.deferred++;
	} else if (job_stage_3d(sdev, job, false)) {
		job_stage_failed(sdev, job);
		failed = true;
	} else {
		job_kicked(sdev, job);
	}
	mutex_unlock(&sdev->done_lock);
	dir_list0_release();
	/* the tile-skip measurement, when on: only queued here, with list 0 released */
	if (!err)
		pvrsgx_tskip_after_ta(job);
	if ((READ_ONCE(sgx544_ovl_log) & PVRSGX_OVL_LOG_COUNTS_FLAG) &&
	    !(sdev->ovl.overlapped % PVRSGX_OVL_LOG_EVERY) && live)
		drm_info(&sdev->base, "overlap: %llu TA stages beside a 3D, %llu 3D stages deferred, %llu jobs held\n",
			 sdev->ovl.overlapped, sdev->ovl.deferred, sdev->ovl.held);
	if (failed)
		drm_sched_fault(&sdev->sched);
	else
		mod_delayed_work(sdev->wq, &sdev->poll_work, 0);
	drm_dev_exit(idx);
	return fence;
}

/*
 * The turn a held job has (@ovl.turn, its scheduled fence): what the job whose
 * scheduled fence is @own must wait for, or NULL when there is none or it is
 * its own. A turn that was taken, or whose job was killed, has signaled and is
 * dropped. By context, as the scheduler ignores a wait on the entity's own jobs.
 */
static struct dma_fence *ovl_turn_wait(struct pvrsgx_overlap *ovl, const struct dma_fence *own)
{
	if (!ovl->turn)
		return NULL;
	if (dma_fence_is_signaled(ovl->turn)) {
		dma_fence_put(ovl->turn);
		ovl->turn = NULL;
		return NULL;
	}
	return ovl->turn->context == own->context ? NULL : ovl->turn;
}

/*
 * PVRSGX_OVL_SAME_VM: a job that may overlap waits for the job before it when
 * that one is still running in another VM. Called in the run_job work, just
 * before run_job, so @last_fence and @ovl.last_vm are run_job's own.
 *
 * A job so held is the next to run (@ovl.turn): every other job, one that takes
 * all the credits too, waits until it is scheduled. Without that the running
 * VM's jobs kept passing it, each a new @last_fence to wait for. It can't
 * deadlock: the scheduler calls this only once the job's own dependencies have
 * signaled, so a held job waits for nothing but @last_fence, a job already on
 * the GPU, which ends or is reset; the jobs that wait for the turn wait for
 * that one job alone; and a killed job's scheduled fence signals as well.
 */
static struct dma_fence *pvrsgx_prepare_job(struct drm_sched_job *sched_job,
					    struct drm_sched_entity *entity)
{
	struct pvrsgx_job *job = to_pvrsgx_job(sched_job);
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct dma_fence *own = &sched_job->s_fence->scheduled, *turn;

	if (sdev->ovl.mode != PVRSGX_OVL_SAME_VM)
		return NULL;
	turn = ovl_turn_wait(&sdev->ovl, own);
	if (turn)
		return dma_fence_get(turn);
	if (sched_job->credits != PVRSGX_JOB_CREDITS_OVERLAP)
		return NULL;
	/* The one free list is due a load as new: the GPU has to be idle for it. */
	if (READ_ONCE(sdev->ovl.list_drain) && sdev->last_fence &&
	    !dma_fence_is_signaled(sdev->last_fence))
		return dma_fence_get(sdev->last_fence);
	if (!sdev->last_fence || dma_fence_is_signaled(sdev->last_fence) ||
	    sdev->ovl.last_vm == job->ctx->vm)
		return NULL;
	sdev->ovl.held++;
	if (!sdev->ovl.turn)
		sdev->ovl.turn = dma_fence_get(own);
	return dma_fence_get(sdev->last_fence);
}

static struct dma_fence *pvrsgx_run_job(struct drm_sched_job *sched_job)
{
	struct pvrsgx_job *job = to_pvrsgx_job(sched_job);
	struct pvrsgx_device *sdev = job->ctx->sdev;
	u32 data[6] = {};
	struct dma_fence *fence;
	unsigned long flags;
	u32 sent = 0;
	bool cookie, split, live;
	int err, idx;

	if (sched_job->s_fence->finished.error)
		return NULL;
	pvrsgx_gputime_job_run(job);
	/* A reset context's queued jobs build on work that never finished. */
	if (READ_ONCE(job->ctx->state) != DRM_POWERVR_SGX_CONTEXT_STATE_OK)
		return ERR_PTR(-ECANCELED);

	/* Allocated at submit: nothing here may wait for memory (dma-fence signaling). */
	fence = job->hw_fence_mem;
	job->hw_fence_mem = NULL;
	spin_lock_irqsave(&sdev->fence_lock, flags);
	dma_fence_init(fence, &pvrsgx_fence_ops, &sdev->fence_lock, sdev->fence_context,
		       ++sdev->fence_seqno, 0);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	job->hw_fence = dma_fence_get(fence);

	/* After unbind the doorbell is gone (pvrsgx_job_unplug). */
	if (!drm_dev_enter(&sdev->base, &idx)) {
		err = -ENODEV;
		goto fail;
	}
	/* The job's runtime-PM reference, taken at submit, keeps the GPU up. */
	if (sdev->lost) {
		err = -EIO;
		goto fail_exit;
	}

	pvrsgx_probe_init_late(sdev);
	pvrsgx_prime_flush(job, false);
	WRITE_ONCE(job->ctx->vm->ran_gen, sdev->fw_gen + 1);
	/*
	 * SGX544: invalidate the caches before any job, so no stale state from a
	 * previous job is read; beside a running 3D, with sgx544_ovl_ta_inval=0,
	 * the TA's side alone. The other cores' microkernels invalidate their own.
	 */
	split = job_split(job);
	live = split && pvrsgx_job_gpu_busy(sdev);
	if (live)
		ovl_kick_taken(sdev);
	if (live && !READ_ONCE(sgx544_ovl_ta_inval))
		pvrsgx_cache_invalidate_ta(sdev);
	else if (sdev->family->core == PVRSGX_CORE_SGX544)
		pvrsgx_cache_invalidate(sdev);
	/*
	 * Directory list 0 on the job's VM before any register write or kick, and with
	 * the directory cache invalidated as pvrsgx_bif_dir_list0() does: the job's own
	 * BIF invalidate rides its CCB command, which the microkernel takes only once
	 * the job has run. Every job on this core needs it -- a copy's 3D side and a
	 * render's TA pass read and write through list 0 (sgx544-a31.md, "End of tile").
	 */
	if (sdev->family->core == PVRSGX_CORE_SGX544)
		dir_list0_take(sdev, pvrsgx_mmu_pd_addr(job->ctx->vm->mmu));
	if (job->type == DRM_POWERVR_SGX_JOB_TYPE_RENDER) {
		mutex_lock(&sdev->kobj_lock);
		sdev->renders_submitted++;
		mutex_unlock(&sdev->kobj_lock);
		err = 0;
		for (u32 k = 0; k < job->render.nkicks && !err; k++) {
			pvrsgx_render_job_build(job, k, data);
			err = pvrsgx_ccb_send(sdev, PVRSGX_KCMD_TA, data, &job->ccb_seq);
			if (!err)
				sent++;
		}
		if (err && !sent) {
			mutex_lock(&sdev->kobj_lock);
			sdev->renders_submitted--;
			mutex_unlock(&sdev->kobj_lock);
		}
	} else if (job->type == DRM_POWERVR_SGX_JOB_TYPE_TRANSFER) {
		mutex_lock(&sdev->kobj_lock);
		sdev->transfers_submitted++;
		mutex_unlock(&sdev->kobj_lock);
		sgx530_use_reset(sdev);
		if ((PVRSGX_PROBE(probe_list_3d) & PROBE_LIST_3D_LIST_MASK) &&
		    sdev->family->core == PVRSGX_CORE_SGX544) {
			u32 l3 = PVRSGX_PROBE(probe_list_3d);

			pvrsgx_probe_list3d(sdev, l3 & PROBE_LIST_3D_LIST_MASK,
					    pvrsgx_mmu_pd_addr(job->ctx->vm->mmu),
					    l3 & PROBE_LIST_3D_BANK0_FLAG);
			WRITE_ONCE(probe_list_3d_live, l3 & PROBE_LIST_3D_LIST_MASK);
		}
		if (split)
			return run_job_split(job, fence, idx, live);
		if (sdev->family->core == PVRSGX_CORE_SGX544) {
			/*
			 * The TA's pass first, then the kernel's own 3D set-up;
			 * probe_xfer_regs still overrides both.
			 */
			pvrsgx_gputime_ta_start(job);
			err = pvrsgx_ta_setup(job);
			pvrsgx_gputime_ta_end(job);
			if (err) {
				/*
				 * The TA never finished: its free list is half-made and the
				 * 3D would write through it. Nothing of this job reaches the
				 * microkernel, so it goes on the active list for the reset to
				 * fail, and the core is reset through the path a page fault
				 * takes, so the next job starts from a clean one.
				 */
				drm_err_ratelimited(&sdev->base, "TA pass failed (%d); resetting\n",
						    err);
				mutex_lock(&sdev->kobj_lock);
				sdev->transfers_submitted--;
				mutex_unlock(&sdev->kobj_lock);
				job->ta_failed = true;
				/* Never sent: the reset's accounting starts here, not at zero. */
				job->start_ns = ktime_get_ns();
				spin_lock_irqsave(&sdev->fence_lock, flags);
				list_add_tail(&job->node, &sdev->active);
				spin_unlock_irqrestore(&sdev->fence_lock, flags);
				drm_sched_fault(&sdev->sched);
				dir_list0_release();
				drm_dev_exit(idx);
				return fence;
			}
			pvrsgx_transfer_sgx544_setup(job);
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
			probe_xfer_regs_write(sdev, pvrsgx_mmu_pd_addr(job->ctx->vm->mmu));
#endif
		}
		/* Again after the register writes: a retiring job may have put idle back. */
		if (READ_ONCE(dir_list0_hold)) {
			pvrsgx_bif_dir_list0(sdev, pvrsgx_mmu_pd_addr(job->ctx->vm->mmu));
			WRITE_ONCE(dir_list0_live, true);
		}
		pvrsgx_transfer_job_build(job, data);
		err = pvrsgx_ccb_send(sdev, job->transfer.render_3d ? PVRSGX_KCMD_RENDER_3D :
				      PVRSGX_KCMD_TRANSFER, data, &job->ccb_seq);
		if (err) {
			mutex_lock(&sdev->kobj_lock);
			sdev->transfers_submitted--;
			mutex_unlock(&sdev->kobj_lock);
		}
	} else {
		/* A NULL job is a no-op command: done when the microkernel has taken it. */
		err = pvrsgx_ccb_send(sdev, PVRSGX_KCMD_PROCESS_QUEUES, data, &job->ccb_seq);
	}
	if (err && !sent) {
		drm_err_ratelimited(&sdev->base, "job not sent to the microkernel (%d)\n", err);
		goto fail_exit;
	}

	job->start_ns = ktime_get_ns();
	pvrsgx_gputime_job_start(sdev, job);
	/* After the send, so every no-op ahead of it counts; one just after only delays it. */
	job->noops_before = READ_ONCE(sdev->noops_sent);
	trace_pvrsgx_kick(job->type, job->ccb_seq, fence->seqno);
	dma_fence_put(sdev->last_fence);
	sdev->last_fence = dma_fence_get(fence);
	spin_lock_irqsave(&sdev->fence_lock, flags);
	list_add_tail(&job->node, &sdev->active);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	dir_list0_release();
	if (err) {
		/*
		 * Part of the render is on the GPU and the rest never will be: it
		 * ends at its reset, now, not at a fence that would free its memory
		 * under the kicks that run.
		 */
		drm_err_ratelimited(&sdev->base, "render sent in part (%u of %u kicks, %d); resetting\n",
				    sent, job->render.nkicks, err);
		job->sent_in_part = true;
		drm_sched_fault(&sdev->sched);
	} else {
		mod_delayed_work(sdev->wq, &sdev->poll_work, 0);
	}
	drm_dev_exit(idx);
	return fence;

fail_exit:
	dir_list0_release();
	drm_dev_exit(idx);
fail:
	cookie = dma_fence_begin_signalling();
	dma_fence_set_error(fence, err);
	dma_fence_signal(fence);
	dma_fence_end_signalling(cookie);
	return fence;
}

/*
 * A job ran too long. Blame its context, fail what was on the GPU, and start
 * the microkernel again from a clean control block and an empty CCB, rather
 * than rescan the old one.
 */
static enum drm_gpu_sched_stat pvrsgx_timedout_job(struct drm_sched_job *sched_job)
{
	struct pvrsgx_job *bad = to_pvrsgx_job(sched_job), *job, *tmp;
	struct pvrsgx_device *sdev = bad->ctx->sdev;
	bool fault, lost, cookie, wedged = false;
	unsigned long flags;
	int idx;

	mutex_lock(&sdev->reset_lock);
	/* Finished but not yet freed, or held by system sleep: not a hang. */
	if (sdev->quiesced || (bad->hw_fence && dma_fence_is_signaled(bad->hw_fence))) {
		mutex_unlock(&sdev->reset_lock);
		return DRM_GPU_SCHED_STAT_NO_HANG;
	}
	/* Still working, in pieces: not a hang yet. */
	if (!sdev->lost && drm_dev_enter(&sdev->base, &idx)) {
		bool moving = pvrsgx_job_progressed(sdev, bad);

		drm_dev_exit(idx);
		if (moving) {
			mutex_unlock(&sdev->reset_lock);
			return DRM_GPU_SCHED_STAT_NO_HANG;
		}
	}
	drm_sched_wqueue_stop(&sdev->sched);
	fault = sdev->faulted;
	/* Every fence on the GPU and in the queue waits on what follows. */
	cookie = dma_fence_begin_signalling();
	/* After unbind (pvrsgx_job_unplug) the hardware is gone: fail, touch nothing. */
	lost = sdev->lost || !drm_dev_enter(&sdev->base, &idx);
	if (lost)
		goto fail;
	if (fault) {
		drm_err(&sdev->base, "job page fault at 0x%08x (BIF status 0x%08x); resetting\n",
			sgx_rd(sdev, SGX_CR_BIF_FAULT) & sdev->cr->bif_fault_addr,
			sgx_rd(sdev, SGX_CR_BIF_INT_STAT));
		pvrsgx_bif_fault_log(sdev, pvrsgx_mmu_pd_addr(bad->ctx->vm->mmu));
		if (idle_dir_ns)
			drm_err(&sdev->base,
				"BIF: list 0 last went idle %llu us ago, after a job in directory 0x%08x\n",
				div_u64(ktime_get_ns() - idle_dir_ns, NSEC_PER_USEC),
				idle_dir_after_pd);
		pvrsgx_ta_fault_owner(sdev);
	} else {	/* the done word: did the firmware ever finish it? */
		drm_err(&sdev->base,
			"job timed out (ccb %llu, consumed %llu, done word 0x%x for 0x%x, events 0x%08x/0x%08x); resetting\n",
			bad->ccb_seq, pvrsgx_ccb_consumed(sdev),
			bad->done_cpu ? READ_ONCE(*bad->done_cpu) : 0, bad->done_val,
			sgx_rd(sdev, SGX_CR_EVENT_STATUS), sgx_rd(sdev, SGX_CR_EVENT_STATUS2));
	}
	/* An MP part: each core's own copies, which the line above may not show. */
	if (!lost && !fault && sdev->family->mp)
		for (u32 c = 0; c < sdev->num_cores; c++)
			drm_err(&sdev->base, "job timed out: core %u events 0x%08x/0x%08x\n", c,
				sgx_rd_core(sdev, c, SGX_CR_EVENT_STATUS),
				sgx_rd_core(sdev, c, SGX_CR_EVENT_STATUS2));
	/* (a TA pass that stopped logged it as it did) */
	if (!fault && !bad->ta_failed)
		pvrsgx_ta_hang_log(sdev);
	WRITE_ONCE(bad->ctx->state, DRM_POWERVR_SGX_CONTEXT_STATE_GUILTY);
	/* Counted before any fence says so: a client woken by one sees the reset. */
	WRITE_ONCE(sdev->reset_count, sdev->reset_count + 1);
	pvrsgx_coredump(sdev, bad);
	/* Stopped before any fence signals: userspace may free the jobs' memory then. */
	pvrsgx_fw_halt(sdev);

fail:
	mutex_lock(&sdev->done_lock);
	spin_lock_irqsave(&sdev->fence_lock, flags);
	list_for_each_entry_safe(job, tmp, &sdev->active, node) {
		list_del_init(&job->node);
		job_account(job, ktime_get_ns());
		if (job->ctx != bad->ctx)
			WRITE_ONCE(job->ctx->state, DRM_POWERVR_SGX_CONTEXT_STATE_INNOCENT);
		dma_fence_set_error(job->hw_fence, lost ? -ENODEV : job != bad ? -ECANCELED :
				    fault ? -EFAULT : -ETIME);
		dma_fence_signal_locked(job->hw_fence);
	}
	/* A job between its TA and its 3D stage (sgx544_overlap >= 2): never kicked. */
	job = sdev->ovl.pending;
	sdev->ovl.pending = NULL;
	if (job) {
		job_account(job, ktime_get_ns());
		if (job->ctx != bad->ctx)
			WRITE_ONCE(job->ctx->state, DRM_POWERVR_SGX_CONTEXT_STATE_INNOCENT);
		dma_fence_set_error(job->hw_fence, lost ? -ENODEV : job != bad ? -ECANCELED :
				    -ETIME);
		dma_fence_signal_locked(job->hw_fence);
	}
	sdev->ovl.pd_3d = 0;
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	mutex_unlock(&sdev->done_lock);
	dma_fence_end_signalling(cookie);
	/*
	 * Their callbacks still attached, the jobs' finished fences carry these
	 * errors; the scheduler, stopped after, only takes the jobs off its list.
	 */
	drm_sched_stop(&sdev->sched, sched_job);
	if (lost)
		goto out;

	/*
	 * No power-off handshake with a hung microkernel, which cannot answer:
	 * straight into the full start (clocks, scripts, a reset that drains
	 * pending faults, the first kick).
	 */
	cookie = dma_fence_begin_signalling();
	WRITE_ONCE(sdev->fw_running, false);
	/* The restart's reset clears the BIF's fault state. */
	WRITE_ONCE(sdev->faulted, false);
	if (pvrsgx_fw_restart(sdev)) {
		drm_err(&sdev->base, "microkernel did not restart: device lost\n");
		/* Lost: the cores stay in reset, and run_job fails every job. */
		pvrsgx_fw_halt(sdev);
		WRITE_ONCE(sdev->lost, true);
		wedged = true;
	}
	/* The restart's reset writes the idle directory to list 0 on its own; make sure. */
	mutex_lock(&dir_list0_lock);
	if (!wedged && READ_ONCE(dir_list0_live)) {
		pvrsgx_bif_dir_list0(sdev, pvrsgx_mmu_pd_addr(pvrsgx_idle_mmu(sdev)));
		WRITE_ONCE(dir_list0_live, false);
	}
	mutex_unlock(&dir_list0_lock);
	WRITE_ONCE(probe_list_3d_live, 0);
	dma_fence_end_signalling(cookie);
	drm_dev_exit(idx);
out:
	drm_sched_start(&sdev->sched, 0);
	mutex_unlock(&sdev->reset_lock);
	/* DMA is off and the fences are signaled: tell userspace to rebind. It allocates. */
	if (wedged)
		drm_dev_wedged_event(&sdev->base, DRM_WEDGE_RECOVERY_REBIND, NULL);
	return DRM_GPU_SCHED_STAT_RESET;
}

/* The puts that can reach a VM's release, which takes reservations. */
/*
 * A CPU latency limit, for a core whose display needs one while the GPU works
 * (pvrsgx_core_info): taken at a job's submit, released CPU_LATENCY_RELEASE_MS
 * after the last job in flight is freed, so an idle desktop gets the deep
 * C-states back between frames. Independent of runtime PM.
 */
#define CPU_LATENCY_RELEASE_MS	100

static void cpu_latency_release(struct work_struct *work)
{
	struct pvrsgx_cpu_latency *cl = container_of(to_delayed_work(work),
						     struct pvrsgx_cpu_latency, release);

	mutex_lock(&cl->lock);
	if (!atomic_read(&cl->jobs) && cpu_latency_qos_request_active(&cl->req))
		cpu_latency_qos_remove_request(&cl->req);
	mutex_unlock(&cl->lock);
}

static void cpu_latency_init(struct pvrsgx_cpu_latency *cl, u32 us)
{
	cl->us = us;
	atomic_set(&cl->jobs, 0);
	mutex_init(&cl->lock);
	INIT_DELAYED_WORK(&cl->release, cpu_latency_release);
}

/* At submit, where sleeping is allowed. */
static void cpu_latency_get(struct pvrsgx_cpu_latency *cl)
{
	if (!cl->us)
		return;
	atomic_inc(&cl->jobs);
	mutex_lock(&cl->lock);
	if (!cpu_latency_qos_request_active(&cl->req))
		cpu_latency_qos_add_request(&cl->req, cl->us);
	mutex_unlock(&cl->lock);
}

/* From free_job or a failed submit: n jobs gone. */
static void cpu_latency_put(struct pvrsgx_cpu_latency *cl, u32 n)
{
	if (cl->us && n && atomic_sub_and_test(n, &cl->jobs))
		mod_delayed_work(system_dfl_wq, &cl->release,
				 msecs_to_jiffies(CPU_LATENCY_RELEASE_MS));
}

/* With every job freed. */
static void cpu_latency_fini(struct pvrsgx_cpu_latency *cl)
{
	cancel_delayed_work_sync(&cl->release);
	if (cpu_latency_qos_request_active(&cl->req))
		cpu_latency_qos_remove_request(&cl->req);
	mutex_destroy(&cl->lock);
}

/* What a job holds from submit to free_job: runtime PM and the latency limit. */
static int job_hold(struct pvrsgx_device *sdev)
{
	int err = pvrsgx_power_get(sdev);

	if (!err)
		cpu_latency_get(&sdev->cpu_latency);
	return err;
}

static void job_unhold(struct pvrsgx_device *sdev, u32 n)
{
	cpu_latency_put(&sdev->cpu_latency, n);
	pvrsgx_power_put(sdev, n);
}

static void free_job_work(struct work_struct *work)
{
	struct pvrsgx_job *job = container_of(work, struct pvrsgx_job, free_work);

	pvrsgx_prime_put(job);
	pvrsgx_render_job_fini(job);
	pvrsgx_ta_job_fini(job);
	atomic_dec(&job->ctx->sdev->live.jobs);
	context_put(job->ctx);
	kfree(job);
}

static void pvrsgx_free_job(struct drm_sched_job *sched_job)
{
	struct pvrsgx_job *job = to_pvrsgx_job(sched_job);
	struct pvrsgx_device *sdev = job->ctx->sdev;

	/* Taken at submit, for this job: the GPU may suspend once none are left. */
	job_unhold(sdev, 1);

	drm_sched_job_cleanup(sched_job);
	dma_fence_put(job->hw_fence);
	kfree(job->hw_fence_mem);	/* never run */
	INIT_WORK(&job->free_work, free_job_work);
	queue_work(sdev->free_wq, &job->free_work);
}

static const struct drm_sched_backend_ops pvrsgx_sched_ops = {
	.prepare_job = pvrsgx_prepare_job,
	.run_job = pvrsgx_run_job,
	.timedout_job = pvrsgx_timedout_job,
	.free_job = pvrsgx_free_job,
};

/*
 * Teach lockdep that the locks run_job, the completion and the timeout take
 * are taken while fences are pending, which reclaim can wait for: an
 * allocation that can reclaim, made under any of them, is then reported at
 * once instead of when memory runs low.
 */
static void lockdep_prime(struct pvrsgx_device *sdev)
{
	if (!IS_ENABLED(CONFIG_LOCKDEP))
		return;
	fs_reclaim_acquire(GFP_KERNEL);
	might_lock(&sdev->reset_lock);
	might_lock(&sdev->done_lock);
	might_lock(&sdev->ccb_lock);
	might_lock(&sdev->kobj_lock);
	might_lock(&dir_list0_lock);
	fs_reclaim_release(GFP_KERNEL);
}

int pvrsgx_job_init(struct pvrsgx_device *sdev)
{
	struct drm_sched_init_args args = {
		.ops = &pvrsgx_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		.credit_limit = PVRSGX_SCHED_CREDITS_SERIAL,
		.timeout = msecs_to_jiffies(pvrsgx_job_timeout_ms(sdev)),
		.name = "powervr_sgx",
		.dev = sdev->base.dev,
	};

	bool safe;
	int err, ovl;

	/*
	 * TA/3D overlap: the SGX544's host-driven TA only (docs/porting/ta-3d-overlap.md).
	 * pvrsgx_fw_init() has read the image's features by now.
	 */
	ovl = READ_ONCE(sgx544_overlap);
	safe = (sdev->fw.features & PVRSGX_UKFW_FOR_ONE_LIST) == PVRSGX_UKFW_FOR_ONE_LIST;
	if (sdev->family->core != PVRSGX_CORE_SGX544)
		sdev->ovl.mode = PVRSGX_OVL_OFF;
	else if (ovl < 0)
		sdev->ovl.mode = safe ? PVRSGX_OVL_SAME_VM : PVRSGX_OVL_OFF;
	else
		sdev->ovl.mode = min_t(u32, ovl, PVRSGX_OVL_ANY_VM);
	sdev->ovl.one_list = ovl < 0 && sdev->ovl.mode == PVRSGX_OVL_SAME_VM;
	if (sdev->ovl.mode >= PVRSGX_OVL_SAME_VM)
		args.credit_limit = PVRSGX_SCHED_CREDITS_OVERLAP;
	if (sdev->ovl.mode)
		drm_info(&sdev->base, "TA/3D overlap mode %u%s\n", sdev->ovl.mode,
			 sdev->ovl.one_list ? ", one free list, by the image's features" : "");

	spin_lock_init(&sdev->fence_lock);
	mutex_init(&sdev->reset_lock);
	INIT_LIST_HEAD(&sdev->active);
	cpu_latency_init(&sdev->cpu_latency,
			 cpu_latency_us < 0 ? sdev->core->cpu_latency_us : cpu_latency_us);
	INIT_DELAYED_WORK(&sdev->poll_work, poll_work_fn);
	INIT_WORK(&sdev->reap_work, reap_work_fn);
	err = pvrsgx_gputime_init(sdev);
	if (err)
		return err;
	sdev->wq = alloc_workqueue("powervr_sgx", WQ_MEM_RECLAIM | WQ_UNBOUND | WQ_HIGHPRI, 0);
	if (!sdev->wq) {
		pvrsgx_gputime_fini(sdev);
		return -ENOMEM;
	}
	sdev->free_wq = alloc_workqueue("powervr_sgx_free", WQ_UNBOUND, 0);
	if (!sdev->free_wq) {
		destroy_workqueue(sdev->wq);
		pvrsgx_gputime_fini(sdev);
		return -ENOMEM;
	}
	sdev->sched_wq = alloc_ordered_workqueue("powervr_sgx_sched", WQ_MEM_RECLAIM | WQ_HIGHPRI);
	if (!sdev->sched_wq) {
		destroy_workqueue(sdev->free_wq);
		destroy_workqueue(sdev->wq);
		pvrsgx_gputime_fini(sdev);
		return -ENOMEM;
	}
	args.submit_wq = sdev->sched_wq;
	lockdep_prime(sdev);
	pvrsgx_coredump_init(sdev);
	sdev->fence_context = dma_fence_context_alloc(1);
	err = drm_sched_init(&sdev->sched, &args);
	if (err) {
		pvrsgx_coredump_fini(sdev);
		if (sdev->sched_wq)
			destroy_workqueue(sdev->sched_wq);
		sdev->sched_wq = NULL;
		destroy_workqueue(sdev->free_wq);
		destroy_workqueue(sdev->wq);
		pvrsgx_gputime_fini(sdev);
	}
	return err;
}

/*
 * Unbind. Nothing reaches the GPU again: the firmware stops, the jobs on it
 * fail with -ENODEV, and run_job fails the queued ones (-EIO, @lost) without
 * touching the hardware.
 */
void pvrsgx_job_unplug(struct pvrsgx_device *sdev)
{
	struct pvrsgx_job *job, *tmp;
	unsigned long flags;
	bool cookie;

	/* A reset under way finishes first, scheduler restart included; one after sees @lost. */
	mutex_lock(&sdev->reset_lock);
	drm_sched_wqueue_stop(&sdev->sched);
	WRITE_ONCE(sdev->lost, true);
	pvrsgx_fw_stop(sdev);

	mutex_lock(&sdev->done_lock);
	cookie = dma_fence_begin_signalling();
	spin_lock_irqsave(&sdev->fence_lock, flags);
	list_for_each_entry_safe(job, tmp, &sdev->active, node) {
		list_del_init(&job->node);
		job_account(job, ktime_get_ns());
		dma_fence_set_error(job->hw_fence, -ENODEV);
		dma_fence_signal_locked(job->hw_fence);
	}
	job = sdev->ovl.pending;
	sdev->ovl.pending = NULL;
	if (job) {
		job_account(job, ktime_get_ns());
		dma_fence_set_error(job->hw_fence, -ENODEV);
		dma_fence_signal_locked(job->hw_fence);
	}
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	dma_fence_end_signalling(cookie);
	mutex_unlock(&sdev->done_lock);
	/* Nothing on the GPU now: a done check after this finds none and stays off. */
	cancel_delayed_work_sync(&sdev->poll_work);
	drm_sched_wqueue_start(&sdev->sched);
	mutex_unlock(&sdev->reset_lock);

	/*
	 * Stopped: nothing translates any more, so unmapped memory can go, and
	 * every kernel object in the graveyard, whose VMs hold the DRM device.
	 */
	pvrsgx_ccb_inval_reap(sdev, true);
	pvrsgx_kobj_reap(sdev, U64_MAX, U64_MAX);
}

/*
 * System sleep: no new job reaches the GPU, and the jobs on it finish, or the
 * timeout's reset ends them, within a job timeout. -EBUSY aborts the suspend.
 */
int pvrsgx_job_quiesce(struct pvrsgx_device *sdev)
{
	long left = msecs_to_jiffies(pvrsgx_job_timeout_ms(sdev)) + HZ;

	/* A reset restarts submission; stop it again after one. */
	for (int i = 0; i < 2; i++) {
		struct dma_fence *last;

		/* Between resets: none is under way, and none restarts the scheduler after. */
		mutex_lock(&sdev->reset_lock);
		drm_sched_wqueue_stop(&sdev->sched);
		/* Set only by run_job, which is stopped. Jobs finish in order. */
		last = dma_fence_get(sdev->last_fence);
		if (!last || dma_fence_is_signaled(last)) {
			sdev->quiesced = true;
			mutex_unlock(&sdev->reset_lock);
			dma_fence_put(last);
			/* The done check that signaled it has queued its reap. */
			mutex_lock(&sdev->done_lock);
			mutex_unlock(&sdev->done_lock);
			flush_work(&sdev->reap_work);
			return 0;
		}
		mutex_unlock(&sdev->reset_lock);
		left = dma_fence_wait_timeout(last, false, left);
		dma_fence_put(last);
		if (left <= 0)
			break;
	}
	drm_err(&sdev->base, "GPU still busy: not suspending\n");
	drm_sched_wqueue_start(&sdev->sched);
	return -EBUSY;
}

void pvrsgx_job_unquiesce(struct pvrsgx_device *sdev)
{
	mutex_lock(&sdev->reset_lock);
	sdev->quiesced = false;
	drm_sched_wqueue_start(&sdev->sched);
	mutex_unlock(&sdev->reset_lock);
}

void pvrsgx_job_fini(struct pvrsgx_device *sdev)
{
	drm_sched_fini(&sdev->sched);
	/* drm_sched_fini leaves a queue it was given alone */
	if (sdev->sched_wq)
		destroy_workqueue(sdev->sched_wq);
	sdev->sched_wq = NULL;
	cancel_delayed_work_sync(&sdev->poll_work);
	cancel_work_sync(&sdev->reap_work);
	/* Drains the jobs' final puts, which drm_sched_fini may have queued. */
	destroy_workqueue(sdev->free_wq);
	sdev->free_wq = NULL;
	destroy_workqueue(sdev->wq);
	pvrsgx_gputime_fini(sdev);
	pvrsgx_coredump_fini(sdev);
	dma_fence_put(sdev->last_fence);
	sdev->last_fence = NULL;
	dma_fence_put(sdev->ovl.turn);
	sdev->ovl.turn = NULL;
	cpu_latency_fini(&sdev->cpu_latency);
}

static enum drm_sched_priority sched_priority(s32 p)
{
	switch (p) {
	case DRM_POWERVR_SGX_CTX_PRIORITY_LOW:
		return DRM_SCHED_PRIORITY_LOW;
	case DRM_POWERVR_SGX_CTX_PRIORITY_HIGH:
		return DRM_SCHED_PRIORITY_HIGH;
	default:
		return DRM_SCHED_PRIORITY_NORMAL;
	}
}

int pvrsgx_ioctl_create_context(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_create_context_args *args = data;
	struct pvrsgx_device *sdev = to_pvrsgx_device(drm);
	struct pvrsgx_file *sfile = to_pvrsgx_file(file);
	struct drm_gpu_scheduler *sched = &sdev->sched;
	struct pvrsgx_context *ctx;
	int err;

	if (args->flags)
		return -EINVAL;
	if (args->type != DRM_POWERVR_SGX_CTX_TYPE_RENDER &&
	    args->type != DRM_POWERVR_SGX_CTX_TYPE_TRANSFER)
		return -EINVAL;
	if (args->priority != DRM_POWERVR_SGX_CTX_PRIORITY_LOW &&
	    args->priority != DRM_POWERVR_SGX_CTX_PRIORITY_NORMAL &&
	    args->priority != DRM_POWERVR_SGX_CTX_PRIORITY_HIGH)
		return -EINVAL;
	if (args->priority == DRM_POWERVR_SGX_CTX_PRIORITY_HIGH &&
	    !capable(CAP_SYS_NICE) && !drm_is_current_master(file))
		return -EACCES;
	if (args->type == DRM_POWERVR_SGX_CTX_TYPE_TRANSFER && args->param_buffer_pages)
		return -EINVAL;
	if (args->param_buffer_pages &&
	    (args->param_buffer_pages < PVRSGX_PB_MIN_PAGES ||
	     args->param_buffer_pages > pvrsgx_heaps(to_pvrsgx_device(drm))->pb_max_pages))
		return -EINVAL;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->vm = pvrsgx_vm_lookup_user(sfile, args->vm_context_handle);
	if (!ctx->vm) {
		kfree(ctx);
		return -ENOENT;
	}
	atomic_inc(&sdev->live.contexts);
	ctx->sdev = sdev;
	ctx->type = args->type;
	ctx->usage = pvrsgx_usage_get(sfile->usage);
	kref_init(&ctx->ref);
	err = ctx->type == DRM_POWERVR_SGX_CTX_TYPE_RENDER ?
	      pvrsgx_render_ctx_init(sdev, ctx, args->param_buffer_pages) :
	      pvrsgx_transfer_ctx_init(sdev, ctx);
	/* An SGX544 render runs its 3D as the microkernel's transfer (pvrsgx_transfer.c). */
	if (!err && ctx->type == DRM_POWERVR_SGX_CTX_TYPE_RENDER &&
	    sdev->family->core == PVRSGX_CORE_SGX544)
		err = pvrsgx_transfer_ctx_init(sdev, ctx);
	if (err)
		goto err_put;
	err = drm_sched_entity_init(&ctx->entity, sched_priority(args->priority), &sched, 1, NULL);
	if (err)
		goto err_put;
	err = xa_alloc(&sfile->contexts, &args->handle, ctx,
		       XA_LIMIT(1, PVRSGX_MAX_FILE_CONTEXTS), GFP_KERNEL);
	if (err) {
		err = err == -EBUSY ? -ENOSPC : err;
		goto err_entity;
	}
	return 0;

err_entity:
	drm_sched_entity_destroy(&ctx->entity);
err_put:
	pvrsgx_vm_user_put(ctx->vm);
	context_put(ctx);
	return err;
}

static void context_destroy(struct pvrsgx_context *ctx)
{
	/* Its queued jobs are on the GPU or canceled before its VM's mappings may go. */
	drm_sched_entity_destroy(&ctx->entity);
	pvrsgx_vm_user_put(ctx->vm);
	context_put(ctx);
}

void pvrsgx_context_destroy_all(struct pvrsgx_file *sfile)
{
	struct pvrsgx_context *ctx;
	unsigned long handle;

	xa_for_each(&sfile->contexts, handle, ctx) {
		xa_erase(&sfile->contexts, handle);
		context_destroy(ctx);
	}
}

int pvrsgx_ioctl_destroy_context(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_destroy_context_args *args = data;
	struct pvrsgx_file *sfile = to_pvrsgx_file(file);
	struct pvrsgx_context *ctx;

	if (args->_padding_4)
		return -EINVAL;
	/* A submit that found it has pushed its jobs before the entity goes. */
	down_write(&sfile->submit_lock);
	ctx = xa_erase(&sfile->contexts, args->handle);
	up_write(&sfile->submit_lock);
	if (!ctx)
		return -ENOENT;
	context_destroy(ctx);
	return 0;
}

struct pvrsgx_context *pvrsgx_context_lookup(struct pvrsgx_file *sfile, u32 handle)
{
	struct pvrsgx_context *ctx;

	xa_lock(&sfile->contexts);
	ctx = xa_load(&sfile->contexts, handle);
	if (ctx)
		kref_get(&ctx->ref);
	xa_unlock(&sfile->contexts);
	return ctx;
}

int pvrsgx_ioctl_get_context_state(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_get_context_state_args *args = data;
	struct pvrsgx_context *ctx;

	if (args->_padding_c)
		return -EINVAL;
	ctx = pvrsgx_context_lookup(to_pvrsgx_file(file), args->handle);
	if (!ctx)
		return -ENOENT;
	args->state = READ_ONCE(ctx->state);
	args->reset_count = to_pvrsgx_device(drm)->reset_count;
	context_put(ctx);
	return 0;
}

/* What one job needs from its submission, held until it is pushed. */
struct job_args {
	struct pvrsgx_job *job;
	struct pvrsgx_signal *signals;
	u32 nsignals;
	/* Earlier jobs of this submit whose signals this job waits on. */
	u32 *intra;
	u32 nintra;
	bool inited;
	/* Once pushed: the job's finished fence, for later jobs' waits. */
	struct dma_fence *done;
};

static void job_args_fini(struct job_args *ja)
{
	for (u32 i = 0; i < ja->nsignals; i++) {
		if (ja->signals[i].syncobj)
			drm_syncobj_put(ja->signals[i].syncobj);
		dma_fence_chain_free(ja->signals[i].chain);
	}
	kvfree(ja->signals);
	kvfree(ja->intra);
	dma_fence_put(ja->done);
	if (ja->job) {
		if (ja->inited)
			drm_sched_job_cleanup(&ja->job->base);
		pvrsgx_prime_put(ja->job);
		pvrsgx_render_job_fini(ja->job);
		/*
		 * Never sent: the TA pass's state and tail are freed now. Left
		 * behind, they would hold the VM, and so the DRM device, for good.
		 */
		pvrsgx_ta_job_fini(ja->job);
		atomic_dec(&ja->job->ctx->sdev->live.jobs);
		context_put(ja->job->ctx);
		kfree(ja->job->hw_fence_mem);
		kfree(ja->job);
	}
}

/* The latest earlier job of this submit that signals handle at point, or -1. */
/*
 * Whether earlier jobs of this submit signal @handle at @point or past it
 * (point 0: at all); if so, every one of them that signals @handle joins the
 * job's waits. That waits for more than a timeline point needs, never less.
 */
static bool intra_waits(struct job_args *ja, const struct job_args *prev, u32 nprev,
			u32 handle, u64 point)
{
	bool covered = false;

	for (u32 k = 0; k < nprev; k++) {
		for (u32 s = 0; s < prev[k].nsignals; s++) {
			if (prev[k].signals[s].handle == handle &&
			    (!point || prev[k].signals[s].point >= point))
				covered = true;
		}
	}
	if (!covered)
		return false;
	for (u32 k = 0; k < nprev; k++) {
		bool signals = false, listed = false;

		for (u32 s = 0; s < prev[k].nsignals; s++)
			signals |= prev[k].signals[s].handle == handle;
		for (u32 d = 0; d < ja->nintra; d++)
			listed |= ja->intra[d] == k;
		if (signals && !listed)
			ja->intra[ja->nintra++] = k;
	}
	return true;
}

static int job_sync_ops(struct drm_file *file, struct job_args *ja,
			const struct drm_powervr_sgx_obj_array *arr,
			const struct job_args *prev, u32 nprev)
{
	struct drm_powervr_sgx_sync_op *ops;
	int err = 0;

	ops = pvrsgx_obj_array_get(arr, sizeof(*ops), PVRSGX_MAX_SYNC_OPS);
	if (IS_ERR_OR_NULL(ops))
		return PTR_ERR_OR_ZERO(ops);

	ja->signals = kvcalloc(arr->count, sizeof(*ja->signals), GFP_KERNEL);
	ja->intra = kvcalloc(max(nprev, 1u), sizeof(*ja->intra), GFP_KERNEL);
	if (!ja->signals || !ja->intra) {
		err = -ENOMEM;
		goto out;
	}
	for (u32 i = 0; i < arr->count && !err; i++) {
		u32 type = ops[i].flags & DRM_POWERVR_SGX_SYNC_OP_FLAG_HANDLE_TYPE_MASK;
		bool timeline = type == DRM_POWERVR_SGX_SYNC_OP_FLAG_HANDLE_TYPE_TIMELINE_SYNCOBJ;
		struct dma_fence *fence;

		if ((ops[i].flags & ~PVRSGX_SYNC_OP_FLAGS_MASK) ||
		    (type != DRM_POWERVR_SGX_SYNC_OP_FLAG_HANDLE_TYPE_SYNCOBJ && !timeline) ||
		    (!timeline && ops[i].value)) {
			err = -EINVAL;
			break;
		}

		if (!(ops[i].flags & DRM_POWERVR_SGX_SYNC_OP_FLAG_SIGNAL)) {
			/* Their fences exist once those jobs are armed: added then. */
			if (intra_waits(ja, prev, nprev, ops[i].handle, ops[i].value)) {
				/* And whatever the syncobj holds already, earlier points. */
				if (drm_syncobj_find_fence(file, ops[i].handle, 0, 0, &fence))
					continue;
				err = drm_sched_job_add_dependency(&ja->job->base, fence);
				continue;
			}
			err = drm_syncobj_find_fence(file, ops[i].handle, ops[i].value, 0, &fence);
			if (!err)
				err = drm_sched_job_add_dependency(&ja->job->base, fence);
			continue;
		}

		ja->signals[ja->nsignals].syncobj = drm_syncobj_find(file, ops[i].handle);
		if (!ja->signals[ja->nsignals].syncobj) {
			err = -ENOENT;
			break;
		}
		ja->signals[ja->nsignals].handle = ops[i].handle;
		ja->signals[ja->nsignals].point = ops[i].value;
		if (timeline) {
			ja->signals[ja->nsignals].chain = dma_fence_chain_alloc();
			if (!ja->signals[ja->nsignals].chain)
				err = -ENOMEM;
		}
		ja->nsignals++;
	}
out:
	kvfree(ops);
	return err;
}

static int job_create(struct drm_file *file, const struct drm_powervr_sgx_job *in,
		      struct job_args *ja, const struct job_args *prev, u32 nprev)
{
	struct pvrsgx_file *sfile = to_pvrsgx_file(file);
	struct pvrsgx_device *sdev = sfile->sdev;
	struct pvrsgx_context *ctx;
	struct pvrsgx_job *job;
	int err;

	if (in->_padding_c || in->_padding_4c)
		return -EINVAL;

	switch (in->type) {
	case DRM_POWERVR_SGX_JOB_TYPE_NULL:
		if (in->flags || in->cmd || in->ta_kicks.count ||
		    in->rt_dataset_handle)
			return -EINVAL;
		break;
	case DRM_POWERVR_SGX_JOB_TYPE_RENDER:
	case DRM_POWERVR_SGX_JOB_TYPE_TRANSFER:
		break;
	default:
		return -EINVAL;
	}

	ctx = pvrsgx_context_lookup(sfile, in->context_handle);
	if (!ctx)
		return -ENOENT;
	if (READ_ONCE(ctx->state) != DRM_POWERVR_SGX_CONTEXT_STATE_OK) {
		context_put(ctx);
		return -ECANCELED;
	}
	if (sdev->lost) {
		context_put(ctx);
		return -EIO;
	}

	job = kzalloc_obj(*job);
	if (!job) {
		context_put(ctx);
		return -ENOMEM;
	}
	job->ctx = ctx;
	job->type = in->type;
	pvrsgx_gputime_job_created(job, in->type, file->client_id);
	INIT_LIST_HEAD(&job->node);
	ja->job = job;
	atomic_inc(&sdev->live.jobs);
	job->hw_fence_mem = kzalloc_obj(*job->hw_fence_mem);
	if (!job->hw_fence_mem)
		return -ENOMEM;

	err = drm_sched_job_init(&job->base, &ctx->entity, 1, sfile, file->client_id);
	if (err)
		return err;
	ja->inited = true;

	if (job->type == DRM_POWERVR_SGX_JOB_TYPE_RENDER) {
		if (ctx->type != DRM_POWERVR_SGX_CTX_TYPE_RENDER)
			return -EINVAL;
		err = sdev->family->core == PVRSGX_CORE_SGX544 ?
		      pvrsgx_transfer_sgx544_render_init(file, job, in) :
		      pvrsgx_render_job_init(file, job, in);
		if (err)
			return err;
	} else if (job->type == DRM_POWERVR_SGX_JOB_TYPE_TRANSFER) {
		if (ctx->type != DRM_POWERVR_SGX_CTX_TYPE_TRANSFER)
			return -EINVAL;
		err = pvrsgx_transfer_job_init(file, job, in);
		if (err)
			return err;
	}
	pvrsgx_gputime_job_inited(job);

	err = job_sync_ops(file, ja, &in->sync_ops, prev, nprev);
	if (err)
		return err;
	err = pvrsgx_prime_ranges(file, &in->cache_ranges, job);
	if (err)
		return err;
	/*
	 * sgx544_overlap >= 2: a render that may overlap takes one of the
	 * scheduler's two credits, so its TA stage can start while the 3D of the
	 * one before runs; every other job takes both and runs alone.
	 */
	if (sdev->ovl.mode >= PVRSGX_OVL_SAME_VM)
		job->base.credits = job_may_overlap(job) ? PVRSGX_JOB_CREDITS_OVERLAP :
				    PVRSGX_SCHED_CREDITS_OVERLAP;
	return pvrsgx_validate_job(sdev, job);
}

int pvrsgx_ioctl_submit_jobs(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_submit_jobs_args *args = data;
	struct pvrsgx_file *sfile = to_pvrsgx_file(file);
	struct drm_powervr_sgx_job *in;
	struct job_args *ja;
	struct drm_exec exec;
	u32 n = args->jobs.count;
	u32 pushed = 0;
	int err = 0;

	args->failed_index = ~0u;
	if (args->_padding_14 || !n)
		return -EINVAL;
	if (drm_dev_is_unplugged(drm))
		return -ENODEV;

	in = pvrsgx_obj_array_get(&args->jobs, sizeof(*in), PVRSGX_MAX_JOBS);
	if (IS_ERR(in))
		return PTR_ERR(in);
	ja = kvcalloc(n, sizeof(*ja), GFP_KERNEL);
	if (!ja) {
		kvfree(in);
		return -ENOMEM;
	}

	err = down_read_interruptible(&sfile->submit_lock);
	if (err)
		goto out_free;
	for (u32 i = 0; i < n; i++) {
		err = job_create(file, &in[i], &ja[i], ja, i);
		if (err) {
			args->failed_index = i;
			goto out;
		}
	}

	/*
	 * One runtime-PM reference per job, from here, where resuming may sleep and
	 * no reservation is held, to free_job; never in run_job, which signals fences.
	 */
	for (u32 i = 0; i < n; i++) {
		err = job_hold(to_pvrsgx_device(drm));
		if (err) {
			job_unhold(to_pvrsgx_device(drm), i);
			goto out;
		}
	}

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT | DRM_EXEC_IGNORE_DUPLICATES, 0);
	drm_exec_until_all_locked(&exec) {
		for (u32 i = 0; i < n; i++) {
			struct drm_gpuvm *gpuvm = &ja[i].job->ctx->vm->gpuvm;

			err = drm_exec_prepare_obj(&exec, drm_gpuvm_resv_obj(gpuvm), n);
			drm_exec_retry_on_contention(&exec);
			if (err)
				goto out_exec;
		}
	}

	/*
	 * All or nothing. First each job's waits on earlier jobs of the submit,
	 * then arm it; a wait that can't be added fails the call, and the armed
	 * jobs, never published, are cleaned up unpushed (job_args_fini). Then
	 * publish and push every job, which can't fail. The VM's reservation,
	 * held throughout, keeps the order.
	 */
	for (u32 i = 0; i < n; i++) {
		struct pvrsgx_job *job = ja[i].job;

		for (u32 d = 0; d < ja[i].nintra; d++) {
			err = drm_sched_job_add_dependency(&job->base,
							   dma_fence_get(ja[ja[i].intra[d]].done));
			if (err) {
				args->failed_index = i;
				goto out_exec;
			}
		}
		drm_sched_job_arm(&job->base);
		ja[i].done = dma_fence_get(&job->base.s_fence->finished);
	}

	for (u32 i = 0; i < n; i++) {
		struct pvrsgx_job *job = ja[i].job;
		struct dma_fence *done = ja[i].done;

		dma_resv_add_fence(drm_gpuvm_resv(&job->ctx->vm->gpuvm), done,
				   DMA_RESV_USAGE_BOOKKEEP);
		for (u32 s = 0; s < ja[i].nsignals; s++) {
			struct pvrsgx_signal *sig = &ja[i].signals[s];

			if (sig->chain) {
				drm_syncobj_add_point(sig->syncobj, sig->chain, done, sig->point);
				sig->chain = NULL;
			} else {
				drm_syncobj_replace_fence(sig->syncobj, done);
			}
		}
		probe_unmap(job);
		pvrsgx_gputime_job_queued(job);
		drm_sched_entity_push_job(&job->base);
		ja[i].job = NULL;	/* the scheduler owns it now */
		pushed++;
	}

out_exec:
	drm_exec_fini(&exec);
	/* The references of the jobs not pushed. */
	job_unhold(to_pvrsgx_device(drm), n - pushed);
out:
	/* Armed jobs not pushed are cleaned up while their entity still exists. */
	for (u32 i = 0; i < n; i++)
		job_args_fini(&ja[i]);
	up_read(&sfile->submit_lock);
out_free:
	kvfree(ja);
	kvfree(in);
	return err;
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
#include "tests/pvrsgx_job_test.c"
#endif
