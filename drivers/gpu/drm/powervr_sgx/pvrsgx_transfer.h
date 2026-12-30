/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_TRANSFER_H
#define PVRSGX_TRANSFER_H

#include <linux/types.h>

#include "pvrsgx_cmd_defs.h"

struct drm_file;
struct drm_powervr_sgx_cmd_ta_kick;
struct drm_powervr_sgx_job;
struct pvrsgx_context;
struct pvrsgx_device;
struct pvrsgx_job;
struct pvrsgx_kobj;
struct pvrsgx_ta_ctx;
struct seq_buf;

/* A transfer context's firmware half: HW transfer context, command ring, completion sync. */
struct pvrsgx_transfer_ctx {
	struct pvrsgx_kobj *hwctx, *ccb, *ccbctl, *done;
	u32 ccb_woff;
	/* A command for it was built: its objects may be the GPU's. */
	bool sent;
	/*
	 * SGX544: an empty region array in the context's VM, core 1's walk on a
	 * render with one array (pvrsgx_transfer_sgx544_setup()), so that only
	 * core 0 walks the render's tiles. NULL on other cores.
	 */
	struct pvrsgx_kobj *empty_rgn;
	/*
	 * SGX544: occlusion-query results, PVRSGX_SGX544_VIS_PAGES pages in the
	 * context's VM, a render's each in turn (@vis_next), a 32-bit word per
	 * query index in it, or NULL (sgx544_vis=0, other cores).
	 */
	struct pvrsgx_kobj *vis;
	u32 vis_next;
};

/*
 * A render's result words are read at its completion, when the next one may have started: more
 * pages than renders in flight. A whole page each, as the hardware's smallest alignment is not
 * known.
 */
#define PVRSGX_SGX544_VIS_PAGES		8
#define PVRSGX_SGX544_VIS_PAGE_BYTES	0x1000

/*
 * An SGX544 render's TA scene (sgx544-a31-plan.md, stage 7, "The SGX544 render
 * job"): its draw kicks, then its closing kick, and the steps that run them.
 * Up to three draw kicks and the closing kick: what DEV_QUERY's max_ta_kicks
 * reports on this core.
 */
#define PVRSGX_SGX544_MAX_TA_KICKS	4
/*
 * The most cores a scene's per-core arrays are laid out for, an SGX544MP4; the
 * TA runs on @ncores of them, the part's own count (an MP2 on the A31).
 */
#define PVRSGX_SGX544_MAX_CORES		4
/*
 * A scene with one region array (a core stride of 0): the TA runs on core 0
 * alone. With a stride, every core runs it and marks its own array.
 */
#define PVRSGX_SGX544_TA_CORES		1
/* A region-array entry: 12 bytes per 32-pixel tile. */
#define PVRSGX_SGX544_REGION_ENTRY_BYTES	12
/* Each core's array starts on this boundary, as the region headers' address does. */
#define PVRSGX_SGX544_REGION_CORE_ALIGN		16
/*
 * 0x0218 as a kick writes it: b24 on every kick (the register reads it back
 * so), b22 on the closing kick alone. A draw kick is 0x01000000, a closing one
 * 0x01400000 (sgx544-a31.md, "Sixth round").
 */
#define SGX544_TA_KICK_FLAGS_CLOSE_SHIFT	22
#define SGX544_TA_KICK_FLAGS_CLOSE_FLAG		BIT(SGX544_TA_KICK_FLAGS_CLOSE_SHIFT)
#define SGX544_TA_KICK_FLAGS_KICK_SHIFT		24
#define SGX544_TA_KICK_FLAGS_KICK_FLAG		BIT(SGX544_TA_KICK_FLAGS_KICK_SHIFT)
/* The terminate's region bound: the last tile column at b16 up, the last row below. */
#define SGX544_TA_REGION_BOUND_X_MASK		GENMASK(31, 16)
#define SGX544_TA_REGION_BOUND_Y_MASK		GENMASK(15, 0)

/*
 * The tiling (sgx544-a31.md, rounds 15, 17 and 32): the target's 32-pixel
 * tiles split into a grid of macrotiles, 2 x 2 below
 * PVRSGX_SGX544_MT_GRID_LARGE_MIN_TILES tiles and 4 x 4 from there, each a
 * multiple of 4 tiles a side. The region array holds an entry for every tile
 * of the grid, past the target's edge too, so a client lays it out from the
 * same rule (docs/UAPI.md). The TA's macrotile registers (0x0208, 0x020c,
 * 0x0214) and the 3D's copies (0x0520, 0x0524, 0x0528) come from it.
 */
#define PVRSGX_SGX544_MT_GRID_SMALL		2
#define PVRSGX_SGX544_MT_GRID_LARGE		4
#define PVRSGX_SGX544_MT_GRID_LARGE_MIN_TILES	300	/* 640 x 480 pixels */
#define PVRSGX_SGX544_MT_SIDE_ALIGN		4
/*
 * A macrotile boundary register (0x0208 for x, 0x020c for y): three
 * boundaries in tiles, the first macrotile's end at b22, the second's at b12,
 * the third's at b0; in the 2 x 2 grid all three are the one boundary. b31
 * of the x register selects the 4 x 4 grid.
 */
#define PVRSGX_SGX544_MTILE_FIRST_MASK		GENMASK(30, 22)
#define PVRSGX_SGX544_MTILE_SECOND_MASK		GENMASK(21, 12)
#define PVRSGX_SGX544_MTILE_THIRD_MASK		GENMASK(11, 0)
#define PVRSGX_SGX544_MTILE_GRID_LARGE_SHIFT	31
#define PVRSGX_SGX544_MTILE_GRID_LARGE_FLAG	BIT(PVRSGX_SGX544_MTILE_GRID_LARGE_SHIFT)

/*
 * 4x (sgx544-a31.md, "Multisampling (4x)"): a tile covers 16 x 16 pixels, so each 32-pixel unit
 * has PVRSGX_SGX544_MS_SPLIT region entries a side. The registers stay in 32-pixel units, where a
 * macrotile's side is then a multiple of 2. Seen at 64 x 64 and 256 x 256. Not seen, a guess: that
 * the 4 x 4 grid starts at the same target size as at 1x.
 */
#define PVRSGX_SGX544_MS_SAMPLES		4
#define PVRSGX_SGX544_MS_SPLIT			2
#define PVRSGX_SGX544_MT_SIDE_ALIGN_MS		2

/* The sample positions, a byte a sample (x b0-3, y b4-7, sixteenths of a pixel): 0x0250, 0x04c8 */
#define PVRSGX_SGX544_SAMPLE_POS_1X_VAL		0x88
#define PVRSGX_SGX544_SAMPLE_POS_4X_VAL		0xeaa26e26

struct pvrsgx_sgx544_tiling {
	/** @grid: Macrotiles a side, 2 or 4. */
	u32 grid;
	/** @split: Region entries a side for each 32-pixel unit: 1, or 2 at 4x. */
	u32 split;
	/** @mt_x: A macrotile's 32-pixel units across. */
	u32 mt_x;
	/** @mt_y: A macrotile's 32-pixel units down. */
	u32 mt_y;
	/** @entries: The region array's, one a tile of the grid. */
	u32 entries;
	/** @mtile_x: 0x0208 and 0x0520. */
	u32 mtile_x;
	/** @mtile_y: 0x020c and 0x0524. */
	u32 mtile_y;
	/** @mt_tiles: 0x0214 and 0x0528, the 32-pixel units of a macrotile. */
	u32 mt_tiles;
};

/* The tiling of a target of @tiles_x x @tiles_y 32-pixel units, both at least 1. */
void pvrsgx_sgx544_tiling(u32 tiles_x, u32 tiles_y, u32 samples, struct pvrsgx_sgx544_tiling *t);

/* A scene's steps, in the order pvrsgx_sgx544_ta_run() takes them. */
enum pvrsgx_sgx544_ta_step_op {
	/* The free list's load, the state page, the TA's request base, the tiling set. */
	PVRSGX_SGX544_TA_STEP_BEGIN,
	/* The first kick's invalidates, SLC step, DPM clear and master handshake. */
	PVRSGX_SGX544_TA_STEP_FIRST_CLEAR,
	/* The DPM state and control loaded back, before every kick but the first. */
	PVRSGX_SGX544_TA_STEP_LOAD,
	/* 0x0238 and 0x0218, the kick, the wait for TA_FINISHED. */
	PVRSGX_SGX544_TA_STEP_KICK,
	/* The DPM state and control stored, after every kick but the closing one. */
	PVRSGX_SGX544_TA_STEP_STORE,
	/* The 3D's free list from the TA's counters. */
	PVRSGX_SGX544_TA_STEP_HANDOVER,
};

/* Begin, clear and hand-over once, and a load, kick and store per kick at most. */
#define PVRSGX_SGX544_TA_ONCE_STEPS	3
#define PVRSGX_SGX544_TA_KICK_STEPS	3
#define PVRSGX_SGX544_TA_MAX_STEPS	\
	(PVRSGX_SGX544_TA_ONCE_STEPS + PVRSGX_SGX544_TA_KICK_STEPS * PVRSGX_SGX544_MAX_TA_KICKS)

struct pvrsgx_sgx544_ta_kick {
	/** @vdm: The kick's VDM control stream, 0x0238. */
	u32 vdm;
	/** @ta_flags: 0x0218 at the kick: SGX544_TA_KICK_FLAGS_*. */
	u32 ta_flags;
};

struct pvrsgx_sgx544_ta_step {
	/** @op: An &enum pvrsgx_sgx544_ta_step_op. */
	u8 op;
	/** @kick: The kick a load, kick or store is for. */
	u8 kick;
};

struct pvrsgx_sgx544_ta_scene {
	/** @nkicks: Its kicks; 0 for a render with no TA (the 3D alone). */
	u32 nkicks;
	struct pvrsgx_sgx544_ta_kick kick[PVRSGX_SGX544_MAX_TA_KICKS];
	u32 nsteps;
	struct pvrsgx_sgx544_ta_step step[PVRSGX_SGX544_TA_MAX_STEPS];
	/** @ncores: The cores the TA runs on, each with its own arrays. */
	u32 ncores;
	/** @region_headers: Each core's region headers, 0x021c in its bank. */
	u32 region_headers[PVRSGX_SGX544_MAX_CORES];
	/** @region_bound: What the closing kick's terminate carries: last x << 16 | last y. */
	u32 region_bound;
	/** @tiling: The target's tiling, which sizes each core's array. */
	struct pvrsgx_sgx544_tiling tiling;
};

/*
 * The step functions, the TA's register sequences (pvrsgx_ta.c). Each returns
 * 0 or the error that ends the scene; @k is the kick a load, kick or store is for.
 */
struct pvrsgx_sgx544_ta_ops {
	int (*begin)(void *priv, const struct pvrsgx_sgx544_ta_scene *s);
	int (*first_clear)(void *priv, const struct pvrsgx_sgx544_ta_scene *s);
	int (*load)(void *priv, const struct pvrsgx_sgx544_ta_scene *s, u32 k);
	int (*kick)(void *priv, const struct pvrsgx_sgx544_ta_scene *s, u32 k);
	int (*store)(void *priv, const struct pvrsgx_sgx544_ta_scene *s, u32 k);
	int (*handover)(void *priv, const struct pvrsgx_sgx544_ta_scene *s);
};

/*
 * The scene's plan from its kicks' streams (@vdm, @nkicks of them, the last
 * the closing kick), the region headers' address and per-core stride, and
 * the target's tiles. A stride of 0 is one array, on core 0; otherwise each of
 * the part's @cores cores has its own, @core_stride bytes after the last.
 * -EINVAL for no kick or too many, or a stride that is misaligned or overlaps;
 * -EOPNOTSUPP for a stride on a part with one core or more than
 * PVRSGX_SGX544_MAX_CORES.
 */
int pvrsgx_sgx544_ta_plan(struct pvrsgx_sgx544_ta_scene *s, u32 cores, const u64 *vdm,
			  u32 nkicks, u64 region_headers, u32 core_stride, u32 tiles_x,
			  u32 tiles_y, u32 samples);
/* Run @s's steps through @ops in order, stopping at the first that fails. */
int pvrsgx_sgx544_ta_run(const struct pvrsgx_sgx544_ta_scene *s,
			 const struct pvrsgx_sgx544_ta_ops *ops, void *priv);

struct pvrsgx_transfer_job {
	struct pvrsgx_cmd_transfer_all xfer;
	bool dst_twiddled;
	u32 cmd_off;
	/* The job's TA pass, or NULL when it named no TA extension (pvrsgx_ta.c). */
	struct pvrsgx_ta_ctx *ta;
	/* An SGX544 render's TA scene; nkicks 0 for a transfer or a 3D-only render. */
	struct pvrsgx_sgx544_ta_scene scene;
	/* Sent as PVRSGX_KCMD_RENDER_3D: a render job with a TA scene, on an image that has it. */
	bool render_3d;
	/* The TA pass committed 0x063c = 2 for the render: the 3D set-up leaves it alone. */
	bool dpm_committed;
	/*
	 * An SGX544 render's depth and stencil buffers (DRM_POWERVR_SGX_EXT_SGX544_ZLS),
	 * stored at its end and, with zls_load, loaded first; zls_depth 0: none
	 * (pvrsgx_transfer_sgx544_setup()).
	 */
	u64 zls_depth, zls_stencil;
	bool zls_load;
	/* An SGX544 render's samples a pixel, 1 or 4; 0 for a transfer. */
	u32 samples;
	/* An SGX544 render's page of the context's occlusion-query results. */
	u32 vis_page;
};

int pvrsgx_transfer_ctx_init(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx);
void pvrsgx_transfer_ctx_fini(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx);
int pvrsgx_transfer_job_init(struct drm_file *file, struct pvrsgx_job *job,
			     const struct drm_powervr_sgx_job *in);
/*
 * An SGX544 render job, checked and turned into the transfer that runs it
 * (DRM_POWERVR_SGX_EXT_SGX544_TRANSFER_REGIONS, and SGX544_TA for a TA kick):
 * the job is a transfer job from then on.
 */
int pvrsgx_transfer_sgx544_render_init(struct drm_file *file, struct pvrsgx_job *job,
				       const struct drm_powervr_sgx_job *in);
/*
 * That transfer from the render command (@r_present its extensions), its TA
 * kick or NULL, and the RT dataset's size. -EINVAL without the SGX544 render
 * extension, or for depth or stencil without the other with the ZLS extension;
 * -EOPNOTSUPP for depth or stencil without the ZLS extension, or a depth bias.
 */
int pvrsgx_transfer_sgx544_from_render(const struct pvrsgx_cmd_render_all *r, u64 r_present,
				       const struct drm_powervr_sgx_cmd_ta_kick *kick,
				       u32 width, u32 height,
				       struct pvrsgx_cmd_transfer_all *x, u64 *x_present);
/* SGX544: the module's sgx544_zls: DRM_POWERVR_SGX_EXT_SGX544_ZLS is offered and taken. */
bool pvrsgx_transfer_sgx544_zls(void);
/* SGX544: the most samples a render may have: 4 with the module's sgx544_msaa, else 1. */
u32 pvrsgx_transfer_sgx544_max_samples(void);
/* SGX544: the module's sgx544_vis: DRM_POWERVR_SGX_EXT_VIS_RESULTS is offered and taken. */
bool pvrsgx_transfer_sgx544_vis(void);
/* A finished SGX544 render's first PVRSGX_VIS_COUNTERS occlusion-query result words. */
void pvrsgx_transfer_sgx544_vis_read(const struct pvrsgx_job *job, u32 *counts);
/* The SGX544's own 3D registers, before a 3D-only render on that core. */
void pvrsgx_transfer_sgx544_setup(struct pvrsgx_job *job);
void pvrsgx_transfer_job_build(struct pvrsgx_job *job, u32 data[6]);
void pvrsgx_transfer_dump(struct seq_buf *sb, struct pvrsgx_job *job);

#endif /* PVRSGX_TRANSFER_H */
