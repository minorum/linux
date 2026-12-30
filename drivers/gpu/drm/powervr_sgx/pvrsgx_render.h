/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_RENDER_H
#define PVRSGX_RENDER_H

#include <linux/iosys-map.h>
#include <linux/kref.h>
#include <linux/types.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_cmd_defs.h"

struct drm_device;
struct drm_gem_object;
struct drm_file;
struct pvrsgx_context;
struct pvrsgx_device;
struct pvrsgx_file;
struct pvrsgx_job;
struct pvrsgx_kobj;
struct pvrsgx_vm;

/* The firmware half of a render context. */
/* A VM's parameter buffer, shared by its render contexts (pvrsgx_render.c). */
struct pvrsgx_pb {
	struct kref ref;
	struct pvrsgx_device *sdev;
	struct pvrsgx_kobj *buf, *freelist, *desc, *blocks;
	u32 pages;
	/** @base: The 3D request base, PB & 0xfff00000. */
	u32 base;
	/**
	 * @first, @last: The free list's page indices, counted from the 3D-params
	 * heap's base, which is where the DPM counts them from too.
	 */
	u32 first, last;
	/**
	 * @ta_pages, @zls_pages: The DPM's TA and ZLS/PDS thresholds, in pages:
	 * what the TA and the ZLS may take before they ask for more.
	 */
	u32 ta_pages, zls_pages;
	/** @fw_gen: The microkernel run (pvrsgx_device.fw_gen) it was last set up for. */
	u32 fw_gen;
	/** @used: A context has had it, so the GPU may have used it. */
	bool used;
	/**
	 * @req_pages: The size the first context asked for (0: the default),
	 * which later requests are checked against. With @halves or @one_list the PB holds
	 * twice that.
	 */
	u32 req_pages;
	/**
	 * @halves: The SGX544's PB is two halves, each the size asked for, that
	 * alternate between render scenes (sgx544_pb_halves), so that one
	 * scene's TA never takes a page the scene before it is still rendering
	 * from (docs/porting/ta-3d-overlap.md).
	 */
	bool halves;
	/**
	 * @one_list: SGX544 (sgx544_ovl_one_list): a scene beside a 3D goes on with
	 * the free list as it is, the 3D's returned pages at its end; only a scene
	 * with the GPU idle loads it as new (docs/porting/ta-3d-single-list.md).
	 */
	bool one_list;
	/** @seen: One bit a page, for sgx544_ovl_list_check (the SGX544's), or NULL. */
	unsigned long *seen;
	/** @order: The same check's: the free list as a scene's start found it. */
	u16 *order;
	/** @order_pages: The pages in @order. */
	u32 order_pages;
};

/**
 * struct pvrsgx_pb_range - The pages and DPM thresholds one scene's TA is given.
 * @first: The free list's first page index.
 * @last: Its last page index.
 * @ta_pages: The TA's threshold.
 * @zls_pages: The ZLS's threshold.
 * @pds_pages: The PDS threshold (0x0614 at the load).
 */
struct pvrsgx_pb_range {
	u32 first, last;
	u32 ta_pages, zls_pages, pds_pages;
};

struct pvrsgx_render_ctx {
	struct pvrsgx_kobj *hwctx, *ccb, *ccbctl, *scratch, *sync3d;
	struct pvrsgx_pb *pb;
	u32 ccb_woff;
	/* A command for it was built: its objects may be the GPU's. */
	bool sent;
};

/*
 * The parameter buffer's own tables, in pages: the TA's thresholds the pages
 * beyond the request, the PB descriptor's page list a 0x10 ahead, and the PDS
 * threshold a 0x100 below the ZLS's.
 */
#define PVRSGX_PB_TA_EXTRA_PAGES	0x10
#define PVRSGX_PB_PDS_HEADROOM_PAGES	0x100

/* The largest render target, in pixels: LIMITS_GET's rt_max_width and height. */
#define PVRSGX_RT_MAX_DIM	2048

/* 16 MiB: the device's one PB holds every client's scenes (pvrsgx_render.c). */
#define PVRSGX_PB_DEFAULT_PAGES	0x1000
/* The smallest PB a context may ask for; also LIMITS_GET's pb_min_pages. */
#define PVRSGX_PB_MIN_PAGES	0x100

/*
 * Pages the PB holds beyond what a context asks for: the DPM's thresholds count
 * them, so a caller that knows the size it wants subtracts this (pvrsgx_ta.c).
 */
#define PB_EXTRA_PAGES		0x22
/* A free-list link to no page: the first page's prev, the last page's next */
#define PB_FREELIST_END_VAL	0xffffu

/* The PB a context gets without asking: the default, or the core's largest. */
#define pvrsgx_pb_default_pages(sdev) \
	min_t(u32, PVRSGX_PB_DEFAULT_PAGES, pvrsgx_heaps(sdev)->pb_max_pages)

void pvrsgx_pb_put(struct pvrsgx_pb *pb);
void pvrsgx_pb_unmap(struct pvrsgx_vm *vm);
/* The device's PB, created by the first context that asks; the device keeps one reference. */
struct pvrsgx_pb *pvrsgx_pb_get(struct pvrsgx_device *sdev, u32 req_pages);
/* The PB and its free list into the VM, at their device addresses; once per VM. */
int pvrsgx_pb_map(struct pvrsgx_vm *vm, struct pvrsgx_pb *pb);
/* The PB's free list in memory as new (pages first to last, linked in order) */
void pvrsgx_pb_freelist_reset(struct pvrsgx_pb *pb);
/* The same for the pages of @r alone; the other entries are not touched. */
void pvrsgx_pb_freelist_reset_range(struct pvrsgx_pb *pb, const struct pvrsgx_pb_range *r);
/* The number of halves of an SGX544 PB: 2 with sgx544_pb_halves, else 1. */
#define PVRSGX_PB_HALVES		2
#define PVRSGX_PB_WHOLE			1
/*
 * A scene may start beside a 3D on the one free list (sgx544_ovl_one_list) only while the pages in
 * use at the last hand-over and a reserve for the new scene, 1 in PVRSGX_OVL_LIST_RESERVE_DIV of
 * the list (the size asked for: the list is twice that), fit in the list. Else it waits for an
 * idle GPU, and the list is loaded as new; so too after PVRSGX_OVL_LIST_SCENES_MAX scenes, for
 * pages lost that the count does not show. A scene that outgrows the reserve waits for the 3D's
 * pages (scene_oom_wait()).
 */
#define PVRSGX_OVL_LIST_RESERVE_DIV	2u
#define PVRSGX_OVL_LIST_SCENES_MAX	256u
bool pvrsgx_pb_list_due(u32 pages, u32 used, u32 scenes);

/**
 * struct pvrsgx_pb_list - A free list to check (pvrsgx_pb_list_check()).
 * @links: The list in memory, by page.
 * @first: The PB's first page.
 * @last: Its last page.
 * @head: The list's head, the DPM's (0x0700).
 * @tail: The list's tail.
 * @used: The pages the DPM counts in use.
 * @order: The list as the scene just binned found it.
 * @order_pages: The pages in @order, or 0.
 * @seen: One bit a page, to work in.
 * @page: Out: where the check ended.
 * @pages: Out: the pages it found free.
 */
struct pvrsgx_pb_list {
	const u32 *links;
	u32 first, last, head, tail, used;
	const u16 *order;
	u32 order_pages;
	unsigned long *seen;
	u32 page, pages;
};

/*
 * What is wrong with the list, or NULL. It must reach its end with no page twice and none outside
 * the PB; the pages not on it must be as many as @used; it may not have a page the scene
 * just binned took, and no others may be in use. A release of the wrong scene's pages breaks
 * only the third of these, one that returns too few only the last.
 */
const char *pvrsgx_pb_list_check(struct pvrsgx_pb_list *l);

/**
 * struct pvrsgx_pb_release_ops - The DPM's steps of a page release.
 * @store: The DPM's scene state to this page.
 * @clear: The DPM's scene state cleared.
 * @load: The DPM's scene state from this page.
 * @release: The pages of the scene whose state the DPM has, to the list's end.
 */
struct pvrsgx_pb_release_ops {
	int (*store)(void *priv, u32 page);
	int (*clear)(void *priv);
	int (*load)(void *priv, u32 page);
	int (*release)(void *priv);
};

/*
 * Return the pages of an ended scene, whose state is in page @ended. The DPM releases the pages
 * of the scene whose state it has. After another scene's TA that is the TA's, so it goes to page
 * @ta and comes back after; @ta is 0 when no TA has run since.
 */
int pvrsgx_pb_release_run(const struct pvrsgx_pb_release_ops *ops, void *priv, u32 ended, u32 ta);

/*
 * The state page of the scene whose 3D was last set up, for its release: the free list's last
 * page, past the links of any PB that fits the heap. It lives as long as the PB and is in every
 * VM that has the PB; a scene's own state page may be gone by then.
 */
u32 pvrsgx_pb_state_va(const struct pvrsgx_pb *pb);
u32 *pvrsgx_pb_state_cpu(const struct pvrsgx_pb *pb);
/* The pages and thresholds of half @half of @pb (the whole PB when it has no halves). */
void pvrsgx_pb_range(const struct pvrsgx_pb *pb, u32 half, struct pvrsgx_pb_range *r);

/* A render target's tiling numbers. */
struct pvrsgx_rt_numbers {
	u32 xt, yt, mx, my, padx, pady, zls_xt;
	u32 mtile1, mtile2, te_screen, mt_tiles, rt_mt_tiles, region_bytes, tailptr_bytes;
	u32 te_aa, rt_flags;
};

/* A dataset's slices of its packs (pvrsgx_rtds_create()). */
#define PVRSGX_RTDS_SLICES	17

struct pvrsgx_rt_dataset {
	struct kref ref;
	struct pvrsgx_context *ctx;
	u32 w, h, samples;
	struct pvrsgx_rt_numbers n;
	/*
	 * Per RT-data entry, which alternates by frame parity, so one frame's TA
	 * can be built while the other's 3D still reads its own: render details,
	 * their words, the dependency block and its syncs, and the background
	 * object, which the 3D fetches per tile.
	 */
	struct pvrsgx_kobj *rd[2], *rd_w8[2], *rd_w4[2], *hwsync[2];
	struct pvrsgx_kobj *rd_sync[2], *hwsync_access[2], *bgblock[2];
	struct pvrsgx_kobj *rtword, *rtdata, *entword[2], *done;
	struct pvrsgx_kobj *tailptr, *ta40, *ta50, *rgn[2], *ta88[2];
	/**
	 * @packs: What only the microkernel reads, small: slices of one object
	 * a range where the core packs them (its rtds_line), else of an object
	 * each (#36). @npacks of them.
	 */
	struct pvrsgx_kobj *packs[PVRSGX_RTDS_SLICES];
	/** @npacks: Objects in @packs. */
	u32 npacks;
	/** @slices: PVRSGX_RTDS_SLICES of them, in one allocation. */
	struct pvrsgx_kobj *slices;
	/**
	 * @vis: Occlusion-query result blocks, PVRSGX_VIS_SLOTS of 32 bytes,
	 * taken in turn by the renders that ask for one.
	 */
	struct pvrsgx_kobj *vis;
	/** @vis_next: The next block @vis gives out. */
	u32 vis_next;
	/** @frames: Renders into this dataset so far. */
	u32 frames;
	/** @sent: A kick into it was built: its objects may be the GPU's. */
	bool sent;
};

/* Each context's command ring. */
#define CCB_RING		0x10000

/* A firmware sync object: pending and complete counts for writes and reads. */
#define SYNC_WRITE_PENDING	0
#define SYNC_WRITE_COMPLETE	1
#define SYNC_READ_PENDING	2
#define SYNC_READ_COMPLETE	3
#define SYNC_DATA_BYTES		0x18

#define PVRSGX_MAX_TA_KICKS	2

/* What a render job carries from SUBMIT_JOBS to run_job. */
struct pvrsgx_render_job {
	struct pvrsgx_rt_dataset *rtds;
	struct pvrsgx_cmd_render_all render;
	struct pvrsgx_cmd_ta_kick_all kick[PVRSGX_MAX_TA_KICKS];
	u32 nkicks;
	/** @cmd_off: Where the last kick's TA command went in the context's ring. */
	u32 cmd_off;
	/** @entry: The RT-data entry (frame parity) the render used. */
	u32 entry;
	/**
	 * @vis_obj: The buffer the visibility counters go to at completion
	 * (DRM_POWERVR_SGX_EXT_VIS_RESULTS), mapped at @vis_map, or NULL.
	 */
	struct drm_gem_object *vis_obj;
	struct iosys_map vis_map;
	/** @vis_off: Their offset in @vis_obj. */
	u32 vis_off;
	/** @vis_slot: The rtds' result block the microkernel adds them into. */
	u32 vis_slot;
};

#define PVRSGX_VIS_SLOTS	16
/* The counters a render has, 32-bit each (DRM_POWERVR_SGX_EXT_VIS_RESULTS). */
#define PVRSGX_VIS_COUNTERS	8

void pvrsgx_render_job_done(struct pvrsgx_job *job);
/*
 * The job's occlusion-query results buffer (DRM_POWERVR_SGX_EXT_VIS_RESULTS), taken and mapped, if
 * the command names one; pvrsgx_render_job_fini() lets it go.
 */
int pvrsgx_render_vis_init(struct drm_file *file, struct pvrsgx_job *job);
/* The most samples a pixel an RT dataset may have on this device. */
u32 pvrsgx_rt_max_samples(const struct pvrsgx_device *sdev);

int pvrsgx_render_ctx_init(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx, u32 pb_pages);
u32 pvrsgx_pb_prewarm(struct pvrsgx_device *sdev);
void pvrsgx_render_ctx_fini(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx);

struct pvrsgx_rt_dataset *pvrsgx_rtds_create(struct pvrsgx_context *ctx, u32 w, u32 h, u32 samples);
void pvrsgx_rtds_put(struct pvrsgx_rt_dataset *rtds);
void pvrsgx_rtds_destroy_all(struct pvrsgx_file *sfile);
int pvrsgx_ioctl_create_rt_dataset(struct drm_device *drm, void *data, struct drm_file *file);
int pvrsgx_ioctl_destroy_rt_dataset(struct drm_device *drm, void *data, struct drm_file *file);

int pvrsgx_render_job_init(struct drm_file *file, struct pvrsgx_job *job,
			   const struct drm_powervr_sgx_job *in);
void pvrsgx_render_job_fini(struct pvrsgx_job *job);

int pvrsgx_render_job_build(struct pvrsgx_job *job, u32 k, u32 data[6]);
struct seq_buf;
void pvrsgx_job_dump(struct seq_buf *sb, struct pvrsgx_job *job);
#if IS_ENABLED(CONFIG_DEBUG_FS)
void pvrsgx_render_dump_last(struct seq_buf *sb, struct pvrsgx_device *sdev);
void pvrsgx_render_dbg_fini(struct pvrsgx_device *sdev);
#else
static inline void pvrsgx_render_dbg_fini(struct pvrsgx_device *sdev) { }
#endif

/* Command checks shared with transfer jobs. */
bool pvrsgx_cmd_mapped(const void *priv, u64 addr, u64 size);
const struct pvrsgx_cmd_def *pvrsgx_cmd_def(struct pvrsgx_device *sdev, enum pvrsgx_cmd_type type);
int pvrsgx_cmd_take(struct pvrsgx_device *sdev, const struct pvrsgx_cmd_def *def,
		    const struct pvrsgx_cmd_ctx *ctx, struct pvrsgx_vm *vm, const void *all,
		    u64 present);

#endif /* PVRSGX_RENDER_H */
