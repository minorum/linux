/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Andrew Haines */

#ifndef PVRSGX_TA_H
#define PVRSGX_TA_H

#include <linux/iosys-map.h>
#include <linux/types.h>

struct pvrsgx_device;
struct pvrsgx_job;
struct pvrsgx_kobj;
struct pvrsgx_pb;
struct pvrsgx_tskip_job;

/*
 * A transfer job's TA pass (sgx544-a31.md, "Driver integration plan", step 4b):
 * every structure the TA writes and the 3D reads after it that the kernel owns,
 * sized from the command's tile range. The client supplies its VDM control
 * stream and the region array the TA marks and the 3D walks. NULL on a job that
 * named no TA extension.
 */

struct pvrsgx_ta_ctx {
	/** @pb: The device's parameter buffer, the TA's PB and free list. */
	struct pvrsgx_pb *pb;
	/** @first, @last: The PB's free-list page indices, for the DPM's load. */
	u32 first, last;
	/** @state: The DPM state page, 0x062c. */
	struct pvrsgx_kobj *state;
	/**
	 * @tail: The tail pointers, 0x0220: each TA core's @tail_core_bytes, in
	 * core order, then on a scene with per-core arrays the 3D's per-frame
	 * buffer at @frame_off.
	 */
	struct pvrsgx_kobj *tail;
	/** @tail_core_bytes: One core's tail pointers. */
	u32 tail_core_bytes;
	/** @frame_off: The 3D's per-frame buffer (each core's 0x050c) in @tail, or 0 for none. */
	u32 frame_off;
	/**
	 * @bg: A copy of the client's background block in the 3D-params heap, so
	 * that the 3D's request base can be the PB's (sgx544_ta_bg_in_pb), or NULL.
	 */
	struct pvrsgx_kobj *bg;
	/**
	 * @tail_obj, @tail_map, @tail_off: Bring-up (sgx544_ta_dump_words with
	 * the client's tail pointers): their BO, mapped, to log them during the pass.
	 */
	struct drm_gem_object *tail_obj;
	struct iosys_map tail_map;
	u64 tail_off;
	/**
	 * @areas: A render scene's store and load areas and the master's scene
	 * buffer (pvrsgx_ta.c, SGX544_TA_SCENE_*), or NULL for a transfer's pass.
	 */
	struct pvrsgx_kobj *areas;
	/**
	 * @buf_04c0: Bring-up (sgx544_ta_render_dpm b5): a zeroed page each 3D
	 * core's 0x04c0 names for the render, logged after the job, or NULL.
	 */
	struct pvrsgx_kobj *buf_04c0;
	/** @sent: The job reached the GPU: its objects wait for it, not for now. */
	bool sent;
	/**
	 * @live_3d: Another job's 3D was on the GPU when this scene's TA stage
	 * began (docs/porting/ta-3d-overlap.md); set by run_job.
	 */
	bool live_3d;
	/** @slot: The DPM state slot its TA runs on is slot 1 (sgx544_ovl_slots 2). */
	bool slot;
	/**
	 * @handover_pending: The TA stage ran (pvrsgx_ta_setup_ta()) and the
	 * hand-over to the 3D is still to come (pvrsgx_ta_setup_3d()).
	 */
	bool handover_pending;
	/**
	 * @begin_late: The scene's start-up writes are left to the 3D stage
	 * (sgx544_ovl_begin_late).
	 */
	bool begin_late;
	/** @half: The PB half this scene's TA was given (0 without sgx544_pb_halves). */
	u32 half;
	/** @tskip: The tile-skip measurement's mapped client buffers (pvrsgx_tskip.c), or NULL. */
	struct pvrsgx_tskip_job *tskip;
};

/* At submit: the TA's context, or -EOPNOTSUPP when the core has no TA pass. */
int pvrsgx_ta_job_init(struct pvrsgx_job *job);
/* At the job's release: the TA's objects, after the job has finished. */
void pvrsgx_ta_job_fini(struct pvrsgx_job *job);
/*
 * The DPM's free-list counters, which the TA's pass and the bring-up probe's
 * hand-over (probe_xfer_regs 0x10200) both read.
 */
#define SGX544_TA_DPM_FREE_LIST		0x0618	/* the free list's address */
#define SGX544_TA_DPM_HEAD		0x0700	/* the free list's head page */
#define SGX544_TA_DPM_PREV		0x0710	/* the page before it, low half */
#define SGX544_TA_DPM_TAKEN		0x0724	/* pages taken, high half */
#define SGX544_TA_DPM_TAKEN2		0x072c	/* pages taken, low half */
/*
 * A page number's field in those words: the low page at b0-15, the one above
 * it at b16-31 (the free list's first and last, the free list's last and its
 * predecessor, the pages taken).
 */
#define SGX544_TA_PAGE_LOW_MASK		GENMASK(15, 0)
#define SGX544_TA_PAGE_HIGH_MASK	GENMASK(31, 16)
#define SGX544_TA_PAGE_HIGH_BIT		16
#define SGX544_TA_PAGE_SHIFT		16	/* a page number's shift in those */
#define SGX544_TA_TAKEN_LOW_SHIFT	16	/* the high half of the pages taken, unshifted */

/*
 * 0x0248's two sides: pixels minus one, the width at b0 up and the height above.
 * Where the width's field ends is not known, so it is ORed in, not filled.
 */
#define SGX544_TA_SCREEN_WIDTH_SHIFT	0	/* pixels minus one */
#define SGX544_TA_SCREEN_HEIGHT_SHIFT	12

/* The TA's registers, its kick and waits, then the hand-over to the 3D. */
/*
 * -ETIMEDOUT when a wait never arrived: nothing after it runs, so the 3D never
 * starts on a half-made free list. The caller fails the job and resets.
 */
int pvrsgx_ta_setup(struct pvrsgx_job *job);
/*
 * The same pass in two stages (sgx544_overlap >= 1, docs/porting/
 * ta-3d-overlap.md): the TA stage, every step of a render scene but the
 * hand-over, which a 3D still running may overlap; then the 3D stage, the
 * hand-over (the DPM's move to the 3D and the 3D's free-list load), with no
 * other 3D and no TA running. A job without a render scene runs its whole pass
 * in the TA stage and nothing in the 3D stage. Same errors as pvrsgx_ta_setup().
 */
/* At a time-out: the DPM, the microkernel's render state and the last scenes' times (SGX544). */
void pvrsgx_ta_hang_log(struct pvrsgx_device *sdev);
int pvrsgx_ta_setup_ta(struct pvrsgx_job *job);
int pvrsgx_ta_setup_3d(struct pvrsgx_job *job);
/* Whether the job's TA runs a render scene on every core (no MASTER_CORE write). */
bool pvrsgx_ta_scene_per_core(const struct pvrsgx_job *job);
/*
 * The 3D's free list from the TA's live counters, as the SGX545's 3D start does:
 * @base is the free list's head, or 0 to read 0x0618. The probe's hand-over and
 * the TA pass share it.
 */
void pvrsgx_ta_handover(struct pvrsgx_device *sdev, u32 base);
/*
 * Wait up to 10 ms, sleeping between reads, for every bit of @mask in @reg,
 * then clear them through the register's own host clear. Returns what was
 * read; the caller logs it. Callers run in process context (the scheduler's
 * run_job work).
 */
u32 pvrsgx_ta_wait(struct pvrsgx_device *sdev, u32 reg, u32 mask);
/* Which recent render scene's TA objects hold the BIF's fault page, logged. */
void pvrsgx_ta_render_end(struct pvrsgx_device *sdev);
u32 pvrsgx_ta_pb_req_pages(const struct pvrsgx_device *sdev);
void pvrsgx_ta_fault_owner(struct pvrsgx_device *sdev);

#endif /* PVRSGX_TA_H */
