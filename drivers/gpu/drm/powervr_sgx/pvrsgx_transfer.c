// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

#include <drm/drm_file.h>
#include <drm/drm_print.h>

#include <linux/bitfield.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/seq_buf.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/xarray.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_cmd.h"
#include "pvrsgx_cmd_checks.h"
#include "pvrsgx_device.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_fwif.h"
#include "pvrsgx_job.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_render.h"
#include "pvrsgx_ta.h"
#include "pvrsgx_transfer.h"
#include "pvrsgx_vm.h"

/*
 * Depth and stencil kept across renders (ZLS) on the SGX544 (sgx544-a31.md, "Spec answers", Q1;
 * probable: the SGX545's registers and fields, the stock render kick's words). The host writes
 * them before each render's 3D, as 0x048c and 0x0490: the render form's microkernel writes none
 * of them, and a copy transfer writes 0x0480 = 0. The planes' addresses are offsets from
 * BIF_ZLS_REQ_BASE, 1 MiB aligned; the stencil words keep b0, as the stock's always do.
 */
#define SGX544_CR_ZLS_CTL			0x0480
#define SGX544_CR_ZLS_DEPTH_LOAD		0x0484
#define SGX544_CR_ZLS_DEPTH_STORE		0x0488
#define SGX544_CR_ZLS_STENCIL_LOAD		0x048c
#define SGX544_CR_ZLS_STENCIL_STORE		0x0490
#define SGX544_ZLS_BASE_MASK			GENMASK(31, 20)
/* in every stock stencil word; meaning unknown */
#define SGX544_ZLS_STENCIL_B0_SHIFT		0
#define SGX544_ZLS_STENCIL_B0_FLAG		BIT(SGX544_ZLS_STENCIL_B0_SHIFT)
#define SGX544_ZLS_CTL_FORCE_LOAD_SHIFT		1
#define SGX544_ZLS_CTL_FORCE_LOAD_FLAG		BIT(SGX544_ZLS_CTL_FORCE_LOAD_SHIFT)
#define SGX544_ZLS_CTL_FORCE_STORE_SHIFT	2
#define SGX544_ZLS_CTL_FORCE_STORE_FLAG		BIT(SGX544_ZLS_CTL_FORCE_STORE_SHIFT)
/* 32-pixel tiles across, less one */
#define SGX544_ZLS_CTL_STRIDE_MASK		GENMASK(8, 3)
#define SGX544_ZLS_CTL_TILED_A_SHIFT		12
#define SGX544_ZLS_CTL_TILED_A_FLAG		BIT(SGX544_ZLS_CTL_TILED_A_SHIFT)
#define SGX544_ZLS_CTL_STENCIL_LOAD_SHIFT	13
#define SGX544_ZLS_CTL_STENCIL_LOAD_FLAG	BIT(SGX544_ZLS_CTL_STENCIL_LOAD_SHIFT)
#define SGX544_ZLS_CTL_DEPTH_LOAD_SHIFT		14
#define SGX544_ZLS_CTL_DEPTH_LOAD_FLAG		BIT(SGX544_ZLS_CTL_DEPTH_LOAD_SHIFT)
#define SGX544_ZLS_CTL_TILED_B_SHIFT		16
#define SGX544_ZLS_CTL_TILED_B_FLAG		BIT(SGX544_ZLS_CTL_TILED_B_SHIFT)
#define SGX544_ZLS_CTL_STENCIL_STORE_SHIFT	17
#define SGX544_ZLS_CTL_STENCIL_STORE_FLAG	BIT(SGX544_ZLS_CTL_STENCIL_STORE_SHIFT)
#define SGX544_ZLS_CTL_DEPTH_STORE_SHIFT	18
#define SGX544_ZLS_CTL_DEPTH_STORE_FLAG		BIT(SGX544_ZLS_CTL_DEPTH_STORE_SHIFT)
#define SGX544_ZLS_CTL_B20_SHIFT		20	/* in every stock word; meaning unknown */
#define SGX544_ZLS_CTL_B20_FLAG			BIT(SGX544_ZLS_CTL_B20_SHIFT)
/* No ZLS: control 0 (as a copy transfer writes it), the stencil words the stock's 1. */
#define SGX544_ZLS_CTL_OFF_VAL			0
#define SGX544_ZLS_CTL_FIXED_MASK		(SGX544_ZLS_CTL_TILED_A_FLAG | \
						 SGX544_ZLS_CTL_TILED_B_FLAG | \
						 SGX544_ZLS_CTL_B20_FLAG)
#define SGX544_ZLS_CTL_STORE_MASK		(SGX544_ZLS_CTL_FORCE_STORE_FLAG | \
						 SGX544_ZLS_CTL_STENCIL_STORE_FLAG | \
						 SGX544_ZLS_CTL_DEPTH_STORE_FLAG)
#define SGX544_ZLS_CTL_LOAD_MASK		(SGX544_ZLS_CTL_FORCE_LOAD_FLAG | \
						 SGX544_ZLS_CTL_STENCIL_LOAD_FLAG | \
						 SGX544_ZLS_CTL_DEPTH_LOAD_FLAG)

/*
 * A transfer is a 3D-only render: the background object covers the
 * destination, its pixel program samples the source and its end-of-tile
 * program writes the destination, all client memory. The
 * kernel owns the HW transfer context, its command ring and the completion
 * sync, and writes the command from the client's CMD_TRANSFER stream.
 */
#define XFER_CCB_BYTES		0x104c8	/* 0x10000 ring + slack for a command that wraps */
#define XFER_TILES_X_MAX	127	/* 4096 pixels; the real limit is not known */
#define XFER_TILES_Y_MAX	255
/* The write and read offsets of a ring, two words. */
#define XFER_CCBCTL_BYTES	8
/* The kick's argument words (pvrsgx_transfer_job_build's data). */
#define PVRSGX_TRANSFER_KICK_WORDS	6
/* The transfer command's 0x38, whose meaning is unknown. */
#define XFER_CMD_38_UNK_VAL	0x80

/*
 * Word 1, the 3D's 0x04bc: 0x300 turns the background object on (ISP_BGOBJ,
 * sgx530-host-tiling.md), which is what makes the TSP run an object's pixel
 * program; 0x200 is a plain transfer's.
 */
#define XFER_BG_OBJECT_ON_VAL	0x300
#define XFER_BG_OBJECT_OFF_VAL	0x200
/*
 * Word 5, ISP_IPFMISC (the 3D's 0x0414): b8 processes empty tiles, and b16-19
 * the pass an object starts in. Pass 15 is the last, as the stock's renders use
 * (sgx544-a31-plan.md); at 0, partly hidden objects stall.
 */
#define XFER_IPFMISC_PROCESS_EMPTY_SHIFT	8
#define XFER_IPFMISC_PROCESS_EMPTY_FLAG	BIT(XFER_IPFMISC_PROCESS_EMPTY_SHIFT)
#define XFER_IPFMISC_PASS_MASK		GENMASK(19, 16)
#define XFER_IPFMISC_PASS_SHIFT		16
#define XFER_IPFMISC_PASS_VAL_LAST	0xf
#define XFER_IPFMISC_PASS15_VAL		\
		FIELD_PREP(XFER_IPFMISC_PASS_MASK, XFER_IPFMISC_PASS_VAL_LAST)
/*
 * Word 3, the 3D's 0x0404: the render type. 3 walks the background object alone
 * (a transfer); 0 reads region headers instead (sgx544-a31.md, "render type").
 */
#define XFER_RENDER_TYPE_VAL_TRANSFER	3
#define XFER_RENDER_TYPE_VAL_REGIONS	0

/*
 * An empty SGX544 region array: one entry, outside the target (no tile, no
 * stream), marked first and last (sgx544-a31.md: the TA marks a one-tile
 * array's entry 0 with both, b26 and b31|b28; b9 is an entry past the
 * target's edge, which the 3D skips).
 */
#define SGX544_RGN_W0_OUTSIDE_FLAG		BIT(9)
#define SGX544_RGN_W0_FIRST_FLAG		BIT(26)
#define SGX544_RGN_W0_B28_FLAG			BIT(28)
#define SGX544_RGN_W0_B31_FLAG			BIT(31)
#define SGX544_RGN_W0_LAST_FLAGS		(SGX544_RGN_W0_B31_FLAG | SGX544_RGN_W0_B28_FLAG)
#define SGX544_RGN_EMPTY_W0			(SGX544_RGN_W0_OUTSIDE_FLAG | \
						 SGX544_RGN_W0_FIRST_FLAG | \
						 SGX544_RGN_W0_LAST_FLAGS)
#define SGX544_RGN_EMPTY_BYTES			PVRSGX_SGX544_REGION_ENTRY_BYTES

int pvrsgx_transfer_ctx_init(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx)
{
	struct pvrsgx_transfer_ctx *x = kzalloc_obj(*x);
	struct pvrsgx_fw_hw_transfer_ctx *hw;
	int err;

	if (!x)
		return -ENOMEM;
	ctx->transfer = x;

	err = pvrsgx_kobj_new(sdev, &x->ccb, PVRSGX_KRANGE_KDATA, XFER_CCB_BYTES, 0, NULL);
	err = err ?: pvrsgx_kobj_new(sdev, &x->ccbctl, PVRSGX_KRANGE_KDATA, XFER_CCBCTL_BYTES, 0,
				     NULL);
	err = err ?: pvrsgx_kobj_new(sdev, &x->done, PVRSGX_KRANGE_SYNC, SYNC_DATA_BYTES, 0, NULL);
	err = err ?: pvrsgx_kobj_new(sdev, &x->hwctx, PVRSGX_KRANGE_KCODE,
				     sizeof(struct pvrsgx_fw_hw_transfer_ctx), 0, NULL);
	if (err)
		goto fail;
	/* Freed after a transfer, not a render, has finished. */
	x->ccb->transfer = true;
	x->ccbctl->transfer = true;
	x->done->transfer = true;
	x->hwctx->transfer = true;
	if (sdev->family->core == PVRSGX_CORE_SGX544) {
		u32 *e;

		err = pvrsgx_kobj_new(sdev, &x->empty_rgn, PVRSGX_KRANGE_TADATA,
				      SGX544_RGN_EMPTY_BYTES, 0, ctx->vm);
		if (err)
			goto fail;
		x->empty_rgn->transfer = true;
		e = kobj_cpu(x->empty_rgn);
		memset(e, 0, SGX544_RGN_EMPTY_BYTES);
		e[0] = SGX544_RGN_EMPTY_W0;
		if (pvrsgx_transfer_sgx544_vis()) {
			err = pvrsgx_kobj_new(sdev, &x->vis, PVRSGX_KRANGE_TADATA,
					      PVRSGX_SGX544_VIS_PAGES *
					      PVRSGX_SGX544_VIS_PAGE_BYTES, 0, ctx->vm);
			if (err)
				goto fail;
			x->vis->transfer = true;
			memset(kobj_cpu(x->vis), 0,
			       PVRSGX_SGX544_VIS_PAGES * PVRSGX_SGX544_VIS_PAGE_BYTES);
		}
	}

	/* The words a transfer context needs; the rest stays zero. */
	hw = (void *)kobj_cpu(x->hwctx);
	hw->flags = PVRSGX_HW_TRANSFER_CTX_VAL;
	hw->page_dir = pvrsgx_vm_pd_word(ctx->vm);
	hw->ccb = kobj_va(x->ccb);
	hw->ccb_ctl = kobj_va(x->ccbctl);
	hw->pid = task_tgid_nr(current);
	return 0;

fail:
	pvrsgx_transfer_ctx_fini(sdev, ctx);
	return err;
}

void pvrsgx_transfer_ctx_fini(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx)
{
	struct pvrsgx_transfer_ctx *x = ctx->transfer;
	bool sent;

	if (!x)
		return;
	sent = READ_ONCE(x->sent);
	if (x->empty_rgn)
		pvrsgx_kobj_drop_sent(sdev, &x->empty_rgn, sent);
	if (x->vis)
		pvrsgx_kobj_drop_sent(sdev, &x->vis, sent);
	pvrsgx_kobj_drop_sent(sdev, &x->hwctx, sent);
	pvrsgx_kobj_drop_sent(sdev, &x->done, sent);
	pvrsgx_kobj_drop_sent(sdev, &x->ccbctl, sent);
	pvrsgx_kobj_drop_sent(sdev, &x->ccb, sent);
	kfree(x);
	ctx->transfer = NULL;
}

int pvrsgx_transfer_job_init(struct drm_file *file, struct pvrsgx_job *job,
			     const struct drm_powervr_sgx_job *in)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	const struct pvrsgx_cmd_def *def = pvrsgx_cmd_def(sdev, PVRSGX_CMD_TRANSFER);
	struct pvrsgx_transfer_job *tj = &job->transfer;
	struct pvrsgx_vm *vm = job->ctx->vm;
	struct pvrsgx_cmd_ctx cctx = {};
	u64 present;
	int err;

	if (in->flags & ~DRM_POWERVR_SGX_SUBMIT_JOB_TRANSFER_FLAGS_MASK)
		return -EINVAL;
	if (!job->ctx->transfer || in->ta_kicks.count || in->rt_dataset_handle)
		return -EINVAL;
	tj->dst_twiddled = in->flags & DRM_POWERVR_SGX_SUBMIT_JOB_TRANSFER_DST_TWIDDLED;

	if (!def)
		return -EOPNOTSUPP;
	cctx.heaps[PVRSGX_CMD_HEAP_PDS_PIXEL].base = pvrsgx_heaps(sdev)->pds_pixel.base;
	cctx.heaps[PVRSGX_CMD_HEAP_PDS_PIXEL].size =
		pvrsgx_heaps(sdev)->pds_pixel.end - pvrsgx_heaps(sdev)->pds_pixel.base;
	cctx.limits[PVRSGX_CMD_LIMIT_TILES_X] = XFER_TILES_X_MAX;
	cctx.limits[PVRSGX_CMD_LIMIT_TILES_Y] = XFER_TILES_Y_MAX;
	cctx.mapped = pvrsgx_cmd_mapped;
	cctx.priv = vm;

	err = pvrsgx_cmd_copy(def, in->cmd, &tj->xfer, &present);
	/*
	 * Host tiling: on a single-context core only while client isolation is
	 * open; a core with a directory per client takes it.
	 */
	if (!err && (present & BIT_ULL(DRM_POWERVR_SGX_EXT_SGX530_TRANSFER)) &&
	    pvrsgx_core_single_context(sdev->family) && !pvrsgx_allow_unisolated)
		err = -EOPNOTSUPP;
	/* ZLS needs a microkernel that programs it. */
	if (!err && (present & BIT_ULL(DRM_POWERVR_SGX_EXT_SGX530_ZLS)) &&
	    !(sdev->fw.features & PVRSGX_UKFW_SGX530_ZLS))
		err = -EOPNOTSUPP;
	err = err ?: pvrsgx_cmd_take(sdev, def, &cctx, vm, &tj->xfer, present);
	if (err)
		return err;
	err = pvrsgx_check_transfer(sdev->family->cmds, &tj->xfer);
	/* The TA's context, sized from the tile range; NULL when the job named none. */
	return err ?: pvrsgx_ta_job_init(job);
}

/*
 * The SGX544's render job (sgx544-a31-plan.md, stage 7, "The SGX544 render
 * job"): a render context, an RT dataset, the render command with
 * DRM_POWERVR_SGX_EXT_SGX544_RENDER, and a scene of TA kicks (draw kicks, then
 * the closing kick) or none. The core's proven render is the transfer with
 * DRM_POWERVR_SGX_EXT_SGX544_TRANSFER_REGIONS and DRM_POWERVR_SGX_EXT_SGX544_TA,
 * so the render becomes that transfer: the kernel's TA scene, then the 3D over
 * the region headers.
 */
#define SGX544_RENDER_TILE_LOG2		5	/* 32-pixel tiles, as the TA's */

static void ta_step(struct pvrsgx_sgx544_ta_scene *s, enum pvrsgx_sgx544_ta_step_op op, u32 k)
{
	s->step[s->nsteps].op = op;
	s->step[s->nsteps].kick = k;
	s->nsteps++;
}

/* A macrotile's side in tiles, for @tiles in a grid of @grid. */
static u32 sgx544_mt_side(u32 tiles, u32 grid, u32 align)
{
	return round_up(DIV_ROUND_UP(tiles, grid), align);
}

/* A boundary register: the 2 x 2 grid's one boundary three times, or the 4 x 4's three. */
static u32 sgx544_mtile(u32 side, u32 grid)
{
	u32 second = grid == PVRSGX_SGX544_MT_GRID_LARGE ? 2 * side : side;
	u32 third = grid == PVRSGX_SGX544_MT_GRID_LARGE ? 3 * side : side;

	return FIELD_PREP(PVRSGX_SGX544_MTILE_FIRST_MASK, side) |
	       FIELD_PREP(PVRSGX_SGX544_MTILE_SECOND_MASK, second) |
	       FIELD_PREP(PVRSGX_SGX544_MTILE_THIRD_MASK, third);
}

void pvrsgx_sgx544_tiling(u32 tiles_x, u32 tiles_y, u32 samples, struct pvrsgx_sgx544_tiling *t)
{
	u32 align = samples > 1 ? PVRSGX_SGX544_MT_SIDE_ALIGN_MS : PVRSGX_SGX544_MT_SIDE_ALIGN;

	t->split = samples > 1 ? PVRSGX_SGX544_MS_SPLIT : 1;
	t->grid = tiles_x * tiles_y >= PVRSGX_SGX544_MT_GRID_LARGE_MIN_TILES ?
		  PVRSGX_SGX544_MT_GRID_LARGE : PVRSGX_SGX544_MT_GRID_SMALL;
	t->mt_x = sgx544_mt_side(tiles_x, t->grid, align);
	t->mt_y = sgx544_mt_side(tiles_y, t->grid, align);
	t->entries = t->grid * t->mt_x * t->split * t->grid * t->mt_y * t->split;
	t->mtile_x = sgx544_mtile(t->mt_x, t->grid) |
		     (t->grid == PVRSGX_SGX544_MT_GRID_LARGE ?
		      PVRSGX_SGX544_MTILE_GRID_LARGE_FLAG : 0);
	t->mtile_y = sgx544_mtile(t->mt_y, t->grid);
	t->mt_tiles = t->mt_x * t->mt_y;
}

int pvrsgx_sgx544_ta_plan(struct pvrsgx_sgx544_ta_scene *s, u32 cores, const u64 *vdm,
			  u32 nkicks, u64 region_headers, u32 core_stride, u32 tiles_x,
			  u32 tiles_y, u32 samples)
{
	memset(s, 0, sizeof(*s));
	if (!nkicks || nkicks > PVRSGX_SGX544_MAX_TA_KICKS || !tiles_x || !tiles_y)
		return -EINVAL;
	pvrsgx_sgx544_tiling(tiles_x, tiles_y, samples, &s->tiling);
	/*
	 * Each core's array apart from the last's, every tile of the macrotile
	 * grid in each (sgx544-a31.md, "Twenty-seventh round", round 32).
	 */
	if (core_stride && (core_stride % PVRSGX_SGX544_REGION_CORE_ALIGN ||
			    core_stride < s->tiling.entries * PVRSGX_SGX544_REGION_ENTRY_BYTES))
		return -EINVAL;
	/* A stride names a second core's array: a one-core part has none. */
	if (core_stride && (cores <= PVRSGX_SGX544_TA_CORES || cores > PVRSGX_SGX544_MAX_CORES))
		return -EOPNOTSUPP;

	s->ncores = core_stride ? cores : PVRSGX_SGX544_TA_CORES;
	for (u32 c = 0; c < s->ncores; c++)
		s->region_headers[c] = (u32)(region_headers + (u64)c * core_stride);
	s->region_bound = FIELD_PREP(SGX544_TA_REGION_BOUND_X_MASK, tiles_x - 1) |
			  FIELD_PREP(SGX544_TA_REGION_BOUND_Y_MASK, tiles_y - 1);
	s->nkicks = nkicks;
	for (u32 k = 0; k < nkicks; k++) {
		s->kick[k].vdm = (u32)vdm[k];
		s->kick[k].ta_flags = SGX544_TA_KICK_FLAGS_KICK_FLAG |
				      (k == nkicks - 1 ? SGX544_TA_KICK_FLAGS_CLOSE_FLAG : 0);
	}

	/*
	 * The hardware's order (sgx544-a31.md, "Eighth round" to "Tenth round"):
	 * the tiling set, the first kick's clear, then each kick, a store after
	 * a draw kick and a load before the next, then the hand-over.
	 */
	ta_step(s, PVRSGX_SGX544_TA_STEP_BEGIN, 0);
	ta_step(s, PVRSGX_SGX544_TA_STEP_FIRST_CLEAR, 0);
	for (u32 k = 0; k < nkicks; k++) {
		if (k)
			ta_step(s, PVRSGX_SGX544_TA_STEP_LOAD, k);
		ta_step(s, PVRSGX_SGX544_TA_STEP_KICK, k);
		if (k != nkicks - 1)
			ta_step(s, PVRSGX_SGX544_TA_STEP_STORE, k);
	}
	ta_step(s, PVRSGX_SGX544_TA_STEP_HANDOVER, 0);
	return 0;
}

int pvrsgx_sgx544_ta_run(const struct pvrsgx_sgx544_ta_scene *s,
			 const struct pvrsgx_sgx544_ta_ops *ops, void *priv)
{
	int err = 0;

	for (u32 i = 0; i < s->nsteps && !err; i++) {
		u32 k = s->step[i].kick;

		switch (s->step[i].op) {
		case PVRSGX_SGX544_TA_STEP_BEGIN:
			err = ops->begin(priv, s);
			break;
		case PVRSGX_SGX544_TA_STEP_FIRST_CLEAR:
			err = ops->first_clear(priv, s);
			break;
		case PVRSGX_SGX544_TA_STEP_LOAD:
			err = ops->load(priv, s, k);
			break;
		case PVRSGX_SGX544_TA_STEP_KICK:
			err = ops->kick(priv, s, k);
			break;
		case PVRSGX_SGX544_TA_STEP_STORE:
			err = ops->store(priv, s, k);
			break;
		case PVRSGX_SGX544_TA_STEP_HANDOVER:
			err = ops->handover(priv, s);
			break;
		default:
			err = -EINVAL;
		}
	}
	return err;
}

int pvrsgx_transfer_sgx544_from_render(const struct pvrsgx_cmd_render_all *r, u64 r_present,
				       const struct drm_powervr_sgx_cmd_ta_kick *kick,
				       u32 width, u32 height,
				       struct pvrsgx_cmd_transfer_all *x, u64 *x_present)
{
	const struct drm_powervr_sgx_ext_sgx544_render *e = &r->sgx544_render;

	if (!(r_present & BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_RENDER)) || !width || !height)
		return -EINVAL;
	/* No depth bias is programmed on this core yet. */
	if (r->base.depth_bias_units || r->base.depth_bias_factor_f32)
		return -EOPNOTSUPP;
	/*
	 * Depth and stencil only with the ZLS extension, and then both: its stencil
	 * words must point into a buffer before any ZLS bit is set (sgx544-a31.md,
	 * "Spec answers", Q1).
	 */
	if (!(r_present & BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_ZLS)) &&
	    (r->base.depth_addr || r->base.stencil_addr))
		return -EOPNOTSUPP;
	if ((r_present & BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_ZLS)) &&
	    (!r->base.depth_addr || !r->base.stencil_addr))
		return -EINVAL;

	memset(x, 0, sizeof(*x));
	x->base.head.size = sizeof(x->base);
	x->base.bg_block_addr = e->bg_block_addr;
	x->base.pixel_event_pds_addr = r->base.pixel_event_pds_addr;
	x->base.pixel_event_pds_rows = r->base.pixel_event_pds_rows;
	/* The whole target, from tile (0, 0). */
	x->base.last_tile_x = DIV_ROUND_UP(width, BIT(SGX544_RENDER_TILE_LOG2)) - 1;
	x->base.last_tile_y = DIV_ROUND_UP(height, BIT(SGX544_RENDER_TILE_LOG2)) - 1;
	x->base.bg_depth_f32 = r->base.bg_depth_f32;

	x->sgx544_transfer_regions.base.name = DRM_POWERVR_SGX_EXT_SGX544_TRANSFER_REGIONS;
	x->sgx544_transfer_regions.region_headers_addr = e->region_headers_addr;
	*x_present = BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_TRANSFER_REGIONS);
	if (kick) {
		x->sgx544_ta.base.name = DRM_POWERVR_SGX_EXT_SGX544_TA;
		x->sgx544_ta.vdm_addr = kick->vdm_base;
		x->sgx544_ta.width = width;
		x->sgx544_ta.height = height;
		*x_present |= BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_TA);
	}
	return 0;
}

/*
 * SGX544 (default 0 until it has run on the tablet): 4x multisampled renders. 0 reports one sample
 * a pixel, and a 4x RT dataset is refused.
 */
static bool pvrsgx_sgx544_msaa;
module_param_named(sgx544_msaa, pvrsgx_sgx544_msaa, bool, 0444);
MODULE_PARM_DESC(sgx544_msaa, "SGX544: 4x multisampled renders (default 0: one sample a pixel)");

u32 pvrsgx_transfer_sgx544_max_samples(void)
{
	return READ_ONCE(pvrsgx_sgx544_msaa) ? PVRSGX_SGX544_MS_SAMPLES : 1;
}

/* The RT dataset's size and samples: all an SGX544 render takes from it. */
static int sgx544_render_rtds_size(struct drm_file *file, struct pvrsgx_job *job, u32 handle,
				   u32 *width, u32 *height, u32 *samples)
{
	struct xarray *xa = &to_pvrsgx_file(file)->rtds;
	struct pvrsgx_rt_dataset *s;
	int err = 0;

	/* Destroying it erases it under this lock first, so it lives while held. */
	xa_lock(xa);
	s = xa_load(xa, handle);
	if (!s)
		err = -ENOENT;
	else if (s->ctx != job->ctx)
		err = -EINVAL;
	else if (s->samples > pvrsgx_transfer_sgx544_max_samples())
		err = -EOPNOTSUPP;
	if (!err) {
		*width = s->w;
		*height = s->h;
		*samples = s->samples;
	}
	xa_unlock(xa);
	return err;
}

int pvrsgx_transfer_sgx544_render_init(struct drm_file *file, struct pvrsgx_job *job,
				       const struct drm_powervr_sgx_job *in)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	const struct pvrsgx_cmd_def *rdef = pvrsgx_cmd_def(sdev, PVRSGX_CMD_RENDER);
	const struct pvrsgx_cmd_def *kdef = pvrsgx_cmd_def(sdev, PVRSGX_CMD_TA_KICK);
	const struct pvrsgx_cmd_def *tdef = pvrsgx_cmd_def(sdev, PVRSGX_CMD_TRANSFER);
	struct pvrsgx_render_job *rj = &job->render;
	struct pvrsgx_transfer_job *tj = &job->transfer;
	struct drm_powervr_sgx_cmd_ta_kick *kicks;
	u64 vdm[PVRSGX_SGX544_MAX_TA_KICKS] = {};
	struct pvrsgx_cmd_ta_kick_all kick;
	struct pvrsgx_vm *vm = job->ctx->vm;
	struct pvrsgx_cmd_ctx cctx = {};
	u64 present, kick_present;
	u32 width, height;
	int err;

	if (in->flags & ~DRM_POWERVR_SGX_SUBMIT_JOB_RENDER_FLAGS_MASK)
		return -EINVAL;
	/* A render context on this core also has a transfer's ring (pvrsgx_job.c). */
	if (!job->ctx->render || !job->ctx->transfer)
		return -EINVAL;
	if (in->ta_kicks.count > PVRSGX_SGX544_MAX_TA_KICKS)
		return -EINVAL;
	if (!rdef || !kdef || !tdef)
		return -EOPNOTSUPP;
	err = sgx544_render_rtds_size(file, job, in->rt_dataset_handle, &width, &height,
				      &tj->samples);
	if (err)
		return err;

	cctx.heaps[PVRSGX_CMD_HEAP_PDS_PIXEL].base = pvrsgx_heaps(sdev)->pds_pixel.base;
	cctx.heaps[PVRSGX_CMD_HEAP_PDS_PIXEL].size =
		pvrsgx_heaps(sdev)->pds_pixel.end - pvrsgx_heaps(sdev)->pds_pixel.base;
	cctx.limits[PVRSGX_CMD_LIMIT_TILES_X] = XFER_TILES_X_MAX;
	cctx.limits[PVRSGX_CMD_LIMIT_TILES_Y] = XFER_TILES_Y_MAX;
	cctx.rt_pad_width = round_up(width, BIT(SGX544_RENDER_TILE_LOG2));
	cctx.rt_pad_height = round_up(height, BIT(SGX544_RENDER_TILE_LOG2));
	cctx.rt_samples = tj->samples;
	cctx.mapped = pvrsgx_cmd_mapped;
	cctx.priv = vm;

	err = pvrsgx_cmd_copy(rdef, in->cmd, &rj->render, &present);
	err = err ?: pvrsgx_cmd_take(sdev, rdef, &cctx, vm, &rj->render, present);
	if (err)
		return err;

	/* The scene's kicks, in order: the draw kicks, then the closing kick. */
	kicks = pvrsgx_obj_array_get(&in->ta_kicks, sizeof(*kicks), PVRSGX_SGX544_MAX_TA_KICKS);
	if (IS_ERR(kicks))
		return PTR_ERR(kicks);
	for (u32 k = 0; kicks && k < in->ta_kicks.count && !err; k++) {
		err = pvrsgx_cmd_take_elem(kdef, &kicks[k], in->ta_kicks.stride, &kick,
					   &kick_present);
		err = err ?: pvrsgx_cmd_take(sdev, kdef, &cctx, vm, &kick, kick_present);
		vdm[k] = kick.base.vdm_base;
	}
	kvfree(kicks);
	if (err)
		return err;
	if (in->ta_kicks.count) {
		err = pvrsgx_sgx544_ta_plan(&tj->scene, sdev->num_cores, vdm, in->ta_kicks.count,
					    rj->render.sgx544_render.region_headers_addr,
					    rj->render.sgx544_render.region_headers_core_stride,
					    DIV_ROUND_UP(width, BIT(SGX544_RENDER_TILE_LOG2)),
					    DIV_ROUND_UP(height, BIT(SGX544_RENDER_TILE_LOG2)),
					    tj->samples);
		if (err)
			return err;
		/*
		 * Every core's array mapped in the client's VM, on a part with that
		 * many cores: an entry for every tile of the macrotile grid, which
		 * reaches past the target's own tiles that the transfer's table checks.
		 */
		if (tj->scene.ncores > sdev->num_cores)
			return -EOPNOTSUPP;
		for (u32 c = 0; c < tj->scene.ncores; c++)
			if (!pvrsgx_cmd_mapped(vm, tj->scene.region_headers[c],
					       (u64)PVRSGX_SGX544_REGION_ENTRY_BYTES *
					       tj->scene.tiling.entries))
				return -EINVAL;
		/* The first kick's stream is the one ext 7's pass names (pvrsgx_ta.c). */
		rj->kick[0].base.vdm_base = vdm[0];
		rj->nkicks = 1;
	} else {
		/* The 3D alone walks one array, every tile of the grid. */
		struct pvrsgx_sgx544_tiling t;

		pvrsgx_sgx544_tiling(DIV_ROUND_UP(width, BIT(SGX544_RENDER_TILE_LOG2)),
				     DIV_ROUND_UP(height, BIT(SGX544_RENDER_TILE_LOG2)),
				     tj->samples, &t);
		if (!pvrsgx_cmd_mapped(vm, rj->render.sgx544_render.region_headers_addr,
				       (u64)PVRSGX_SGX544_REGION_ENTRY_BYTES * t.entries))
			return -EINVAL;
	}

	/* Occlusion queries: the client's buffer, when there are results to give it. */
	if (present & BIT_ULL(DRM_POWERVR_SGX_EXT_VIS_RESULTS)) {
		if (!job->ctx->transfer->vis)
			return -EOPNOTSUPP;
		err = pvrsgx_render_vis_init(file, job);
		if (err)
			return err;
	}
	/*
	 * Depth and stencil kept (ZLS): the buffers a 1 MiB base reaches, the stride field holding
	 * the target's tiles across; a 4x buffer is twice as wide and high
	 */
	if (present & BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_ZLS)) {
		if (!pvrsgx_transfer_sgx544_zls())
			return -EOPNOTSUPP;
		if (!FIELD_FIT(SGX544_ZLS_CTL_STRIDE_MASK,
			       DIV_ROUND_UP(width, BIT(SGX544_RENDER_TILE_LOG2)) *
			       (tj->samples > 1 ? PVRSGX_SGX544_MS_SPLIT : 1) - 1))
			return -EINVAL;
		err = pvrsgx_check_render(sdev->family->cmds, &rj->render, 1);
		if (err)
			return err;
		tj->zls_depth = rj->render.base.depth_addr;
		tj->zls_stencil = rj->render.base.stencil_addr;
		tj->zls_load = rj->render.sgx544_zls.flags &
			       DRM_POWERVR_SGX_EXT_SGX544_ZLS_LOAD_FLAG;
	}
	/* The transfer the blit sends, checked by the transfer's own tables. */
	err = pvrsgx_transfer_sgx544_from_render(&rj->render, present,
						 rj->nkicks ? &rj->kick[0].base : NULL,
						 width, height, &tj->xfer, &present);
	err = err ?: pvrsgx_cmd_take(sdev, tdef, &cctx, vm, &tj->xfer, present);
	err = err ?: pvrsgx_check_transfer(sdev->family->cmds, &tj->xfer);
	err = err ?: pvrsgx_ta_job_init(job);
	if (err)
		return err;
	/*
	 * From here a transfer: run_job's TA pass and 3D set-up, the transfer
	 * ring, its completion, reset and dump. The trace and fdinfo count it so.
	 */
	job->type = DRM_POWERVR_SGX_JOB_TYPE_TRANSFER;
	/*
	 * A render job with a TA scene goes to the microkernel as
	 * PVRSGX_KCMD_RENDER_3D when its image has the render form, else as a
	 * plain transfer.
	 */
	tj->render_3d = rj->nkicks &&
			(sdev->fw.features & PVRSGX_UKFW_RENDER_3D);
	return 0;
}

/*
 * Bring-up (SGX530, SGX531 and SGX544, default off): idx,value pairs that
 * replace words 0-16 of every transfer command, the ones the microkernel
 * programs into the 3D, word 101 (+0x194), the partition bits it ORs into 0xa74, or words 43 and
 * 44 (+0xac, +0xb0), values to test on the SGX544 that no microkernel reads yet.
 * Words 43 and 44 are the SGX544's only, word 101 the SGX531's and SGX544's.
 */
/* A reg,value pair is two words; the parameter takes 32 of them, 16 pairs. */
#define PROBE_XFER_PAIR_WORDS		2
#define PROBE_XFER_WORDS			32
/* Words 0-16 are the 3D's own; 17 is the first the probe may not touch. */
#define PROBE_XFER_WORDS_3D			17

static unsigned int probe_xfer[PROBE_XFER_WORDS];
static int probe_xfer_n;
module_param_array(probe_xfer, uint, &probe_xfer_n, 0444);
MODULE_PARM_DESC(probe_xfer, "Bring-up (SGX530, SGX531, SGX544): idx,value pairs for transfer command words 0-16, 43, 44 and 101 (default none)");

#define PROBE_XFER_DMS	(offsetof(struct pvrsgx_fw_transfer_cmd, unk_194) / sizeof(u32))
#define PROBE_XFER_AC	(offsetof(struct pvrsgx_fw_transfer_cmd, pad_ac) / sizeof(u32))
static_assert(PROBE_XFER_AC == 43);	/* the header's +0xac word */

static void probe_xfer_words(struct pvrsgx_device *sdev, struct pvrsgx_fw_transfer_cmd *cmd)
{
	u32 core = sdev->family->core;
	int n = READ_ONCE(probe_xfer_n);

	if (core != PVRSGX_CORE_SGX530 && core != PVRSGX_CORE_SGX531 &&
	    core != PVRSGX_CORE_SGX544)
		return;

	for (int i = 0; i + PROBE_XFER_PAIR_WORDS <= n; i += PROBE_XFER_PAIR_WORDS) {
		u32 w = probe_xfer[i];

		if (w < PROBE_XFER_WORDS_3D ||
		    (w == PROBE_XFER_DMS && core != PVRSGX_CORE_SGX530) ||
		    (core == PVRSGX_CORE_SGX544 &&
		     (w == PROBE_XFER_AC || w == PROBE_XFER_AC + 1)))
			((u32 *)cmd)[w] = probe_xfer[i + 1];
	}
}

/*
 * Bring-up (SGX544, default off): the pixel-event PDS address (0xa5c) as an
 * offset from the PDS pixel heap, as on the SGX530, not a device address. A
 * microkernel built with UK_XFER_PDS_EXEC_BASE=1 programs that base (0xab8).
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static bool probe_pds_event_offset;
module_param(probe_pds_event_offset, bool, 0444);
MODULE_PARM_DESC(probe_pds_event_offset, "Bring-up (SGX544): the transfer's pixel-event PDS address as an offset from the PDS pixel heap (default 0: a device address)");
#else
static const bool probe_pds_event_offset;
#endif

/* ISP_ZLSCTL on the SGX530, as the stock driver's renders set it (O, 2026-12-08). */
#define ZLSCTL_LOADTILED	BIT(0)
#define ZLSCTL_SLOADEN		BIT(1)
#define ZLSCTL_ZLOADEN		BIT(2)
#define ZLSCTL_STORETILED	BIT(3)
#define ZLSCTL_ZSTOREEN		BIT(4)
#define ZLSCTL_FORCEZLOAD	BIT(5)
#define ZLSCTL_FORCEZSTORE	BIT(6)
#define ZLSCTL_SSTOREEN		BIT(7)
#define ZLSCTL_EXTENT_SHIFT	8	/* the last tile column, 16-pixel tiles */
#define ZLS_STENCIL_ON		BIT(31)
/* A ZLS base's address, below the stencil flag. */
#define ZLS_ADDR_MASK			GENMASK(25, 4)

/*
 * SGX530 host tiling: depth and stencil loaded and stored, from the checked
 * addresses (pvrsgx_check_transfer). Userspace never sets the registers.
 */
static void transfer_zls(struct pvrsgx_fw_transfer_cmd *cmd,
			 const struct pvrsgx_cmd_transfer_all *t)
{
	const struct drm_powervr_sgx_ext_sgx530_zls *z = &t->sgx530_zls;
	bool load = z->flags & DRM_POWERVR_SGX_EXT_SGX530_ZLS_LOAD;
	u32 base, ctl;

	if (!z->depth_addr && !z->stencil_addr)
		return;
	base = pvrsgx_zls530_base(z);
	ctl = ZLSCTL_LOADTILED | ZLSCTL_STORETILED | t->base.last_tile_x << ZLSCTL_EXTENT_SHIFT;
	if (z->depth_addr) {
		ctl |= ZLSCTL_ZSTOREEN | ZLSCTL_FORCEZSTORE;
		if (load)
			ctl |= ZLSCTL_ZLOADEN | ZLSCTL_FORCEZLOAD;
		cmd->zload_base = (z->depth_addr - base) & ZLS_ADDR_MASK;
		cmd->zstore_base = cmd->zload_base;
	}
	if (z->stencil_addr) {
		ctl |= ZLSCTL_SSTOREEN;
		if (load)
			ctl |= ZLSCTL_SLOADEN;
		cmd->sload_base = ZLS_STENCIL_ON | ((z->stencil_addr - base) & ZLS_ADDR_MASK);
		cmd->sstore_base = cmd->sload_base;
	}
	cmd->zls_ctl = ctl;
	cmd->zls_req_base = base;
}

/*
 * A transfer is a 3D-only render over region headers when the client named
 * DRM_POWERVR_SGX_EXT_SGX544_TRANSFER_REGIONS. pvrsgx_cmd_check() refuses that
 * extension without a nonzero region_headers_addr, so the address alone says
 * whether it came; without it the transfer is a copy and keeps its own words.
 */
static bool pvrsgx_transfer_sgx544_render(const struct pvrsgx_job *job)
{
	return job->ctx->sdev->family->core == PVRSGX_CORE_SGX544 &&
	       job->transfer.xfer.sgx544_transfer_regions.region_headers_addr;
}

/*
 * The SGX544's transfer set-up (sgx544-a31.md, "Driver integration plan", step
 * 3): the 3D's registers a render on this core needs, which the blit's r3d line
 * wrote through probe_xfer_regs. The kernel writes them before a 3D-only
 * render, at the values the A31's render was found to need, and not before a
 * copy: 0x051c's walk enable makes the 3D walk region headers a copy has none
 * of, which faulted it at GPU address 0.
 *
 * Bank 0 holds the single-core layout, so these go at their offsets with no
 * core bank. What each one does is not known beyond the walk enable, the
 * deallocate and the region array; the others hold values found to work on
 * the hardware, with fields not yet known.
 *
 * Not here: MASTER_CORE (0x4000) and the TA's free-list hand-over (0x10200),
 * neither of which a 3D-only render needs (sgx544-a31.md, "Driver integration
 * plan" step 4a). The copy needs MASTER_CORE at its reset value of both cores
 * to split its tiles ("the single-core mode (0) isn't a configuration the PBE
 * finishes in"), so writing it here would break the copy. The TA's own
 * registers come with a real TA pass, step 4b.
 */
#define SGX544_XFER_WALK_CTL			0x051c	/* the 3D's walk enable */
#define   SGX544_XFER_WALK_ON_VAL		0xcc
#define SGX544_XFER_DEALLOC_3D			0x063c	/* the 3D's deallocate */
#define   SGX544_XFER_DEALLOC_DONE_VAL		3
#define SGX544_CR_ISP_RGN_BASE			0x0408	/* the region headers */
#define SGX544_CR_RGN_ARRAY			0x050c	/* the region array */
/* Each 3D core's: the occlusion-query results' device address, the same for all (sgx544-a31.md) */
#define SGX544_CR_VIS_RESULTS_BASE		0x04c0
#define SGX544_CR_RGN_WALK			0x0510	/* the region array the core walks */
/*
 * Per-core region arrays (O, the hardware's two-core render; sgx544-a31.md,
 * "Twenty-seventh round"): core 0's 3D walks 0x0408, core 1's the master's
 * 0x4510 (which unbanked 0x0510 reads back), 0x451c holds the arrays' stride,
 * and each core's 0x050c names one per-frame buffer, not an array.
 */
#define SGX544_MASTER_RGN_CORE1			0x4510
#define SGX544_MASTER_RGN_STRIDE		0x451c
#define SGX544_XFER_REG_04CC			0x04cc
/*
 * 0x04dc, written at every render kick (O, the stock render details' +0x7c;
 * docs/porting/cores/sgx544-observed.md 7). Meaning unknown (U): stock gives 0x400 (b10)
 * when no pixel program of the render uses temporaries, 0x200 (b9, the reset
 * value) otherwise, and 0x008 (b3) to the system UI's renders.
 */
#define SGX544_CR_04DC				0x04dc
#define SGX544_CR_04DC_B3_SHIFT			3	/* the system UI's renders */
#define SGX544_CR_04DC_B3_FLAG			BIT(SGX544_CR_04DC_B3_SHIFT)
/* reset value; temporaries in a pixel program */
#define SGX544_CR_04DC_B9_SHIFT			9
#define SGX544_CR_04DC_B9_FLAG			BIT(SGX544_CR_04DC_B9_SHIFT)
#define SGX544_CR_04DC_B10_SHIFT		10	/* no temporaries in any pixel program */
#define SGX544_CR_04DC_B10_FLAG			BIT(SGX544_CR_04DC_B10_SHIFT)
#define SGX544_CR_04DC_4X_VAL			SGX544_CR_04DC_B3_FLAG	/* every 4x render seen */
/* The render's sample positions (PVRSGX_SGX544_SAMPLE_POS_*) */
#define SGX544_CR_SAMPLE_POS			0x04c8
/* 0x042c, which the microkernel writes from the command's word 7 (rt_ctl): b1 for a 4x render */
#define SGX544_CR_042C_4X_SHIFT			1
#define SGX544_CR_042C_4X_FLAG			BIT(SGX544_CR_042C_4X_SHIFT)
/* The 3D's copies of the TA's macrotile registers (pvrsgx_sgx544_tiling()). */
#define SGX544_XFER_MTILE_X			0x0520
#define SGX544_XFER_MTILE_Y			0x0524
#define SGX544_XFER_MT_TILES			0x0528
#define SGX544_XFER_ZLS_STENCIL_OFF_VAL		1	/* 0x048c and 0x0490 with ZLS off */
#define SGX544_XFER_04CC_VAL			0x188	/* found to work; fields unknown */

/*
 * 0x04dc at every render: b9, the reset value, as stock gives a render whose pixel programs
 * use temporaries. On the tablet (2026-12-19) sm_jelly's jellyfish took 3D
 * 37.8-38.7 ms with it against 42.9-43.4 ms with b10 (0x400, the value before), the same
 * pixels; b3 (0x008) was slower still.
 */
#define SGX544_CR_04DC_DEFAULT_VAL		SGX544_CR_04DC_B9_FLAG

/*
 * Bring-up (SGX544): the value 0x04dc gets at every render; 0 keeps
 * SGX544_CR_04DC_DEFAULT_VAL (an A/B run). Behind
 * DRM_POWERVR_SGX_BRINGUP_PROBES: a normal build writes the default.
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int probe_04dc;
module_param(probe_04dc, uint, 0644);
MODULE_PARM_DESC(probe_04dc, "Bring-up (SGX544): 0x04dc's value at every render, e.g. 0x200 or 0x008 (default 0: 0x200; 0x400 as before)");
#else
static const unsigned int probe_04dc;
#endif

/*
 * SGX544: the size of a polygon-offset unit (ISPB b16-20 counts them), a power of two in a signed
 * byte, relative to the depth's own: a unit is 2^(value + 23) float32 steps at that depth. 0xe9
 * (-23, the stock driver's), 0xea, 0xeb and 0xf1 gave 1, 2, 4 and 256 steps (tablet 2026-12-20,
 * sgx_gl21_544 pounits). Ours is 8 steps, a 24-bit buffer's step down to a depth of 1/16: dEQP's
 * polygon_offset.*_displacement_with_units fail at 1 and 2 steps and pass at 4 and 8. probe_0424
 * (bring-up builds only) writes another.
 */
#define SGX544_CR_DEPTH_BIAS			0x0424
#define SGX544_DEPTH_BIAS_LOG2_MASK		GENMASK(7, 0)
#define SGX544_DEPTH_BIAS_LOG2_VAL_STEP		(-23)	/* one float32 step */
#define SGX544_DEPTH_BIAS_LOG2_VAL_OURS		(SGX544_DEPTH_BIAS_LOG2_VAL_STEP + 3)
#define SGX544_DEPTH_BIAS_OURS			(SGX544_DEPTH_BIAS_LOG2_VAL_OURS & \
						 SGX544_DEPTH_BIAS_LOG2_MASK)
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static int probe_0424 = SGX544_DEPTH_BIAS_OURS;
module_param(probe_0424, int, 0644);
MODULE_PARM_DESC(probe_0424, "Bring-up (SGX544): 0x0424's value at every render, the size of a polygon-offset unit (default 236, 8 float32 steps; each 1 more doubles it)");
#else
static const int probe_0424 = SGX544_DEPTH_BIAS_OURS;
#endif

/*
 * SGX544 (default 1): a render's depth and stencil kept across renders
 * (DRM_POWERVR_SGX_EXT_SGX544_ZLS). 0 offers no such extension, and a
 * render that sends it is refused.
 */
static bool pvrsgx_sgx544_zls = true;
module_param_named(sgx544_zls, pvrsgx_sgx544_zls, bool, 0444);
MODULE_PARM_DESC(sgx544_zls, "SGX544: depth and stencil kept across renders (ZLS, default 1; 0: not offered)");

bool pvrsgx_transfer_sgx544_zls(void)
{
	return READ_ONCE(pvrsgx_sgx544_zls);
}

/* The ZLS registers for the render (pvrsgx_transfer_job.zls_depth), or ZLS off. */
static void sgx544_zls_setup(struct pvrsgx_device *sdev, const struct pvrsgx_transfer_job *tj,
			     u32 tiles_x)
{
	u32 base, ctl;

	if (!tj->zls_depth) {
		sgx_wr(sdev, SGX544_CR_ZLS_CTL, SGX544_ZLS_CTL_OFF_VAL);
		sgx_wr(sdev, SGX544_CR_ZLS_STENCIL_LOAD, SGX544_XFER_ZLS_STENCIL_OFF_VAL);
		sgx_wr(sdev, SGX544_CR_ZLS_STENCIL_STORE, SGX544_XFER_ZLS_STENCIL_OFF_VAL);
		return;
	}
	base = (u32)min(tj->zls_depth, tj->zls_stencil) & SGX544_ZLS_BASE_MASK;
	ctl = SGX544_ZLS_CTL_FIXED_MASK | SGX544_ZLS_CTL_STORE_MASK |
	      FIELD_PREP(SGX544_ZLS_CTL_STRIDE_MASK, tiles_x - 1);
	if (tj->zls_load)
		ctl |= SGX544_ZLS_CTL_LOAD_MASK;
	/* the addresses first, the stencil words inside the buffer, then the control */
	sgx_wr(sdev, SGX_CR_BIF_ZLS_REQ_BASE, base);
	sgx_wr(sdev, SGX544_CR_ZLS_DEPTH_LOAD, (u32)tj->zls_depth - base);
	sgx_wr(sdev, SGX544_CR_ZLS_DEPTH_STORE, (u32)tj->zls_depth - base);
	sgx_wr(sdev, SGX544_CR_ZLS_STENCIL_LOAD,
	       ((u32)tj->zls_stencil - base) | SGX544_ZLS_STENCIL_B0_FLAG);
	sgx_wr(sdev, SGX544_CR_ZLS_STENCIL_STORE,
	       ((u32)tj->zls_stencil - base) | SGX544_ZLS_STENCIL_B0_FLAG);
	sgx_wr(sdev, SGX544_CR_ZLS_CTL, ctl);
}

/*
 * SGX544 (default 1): each render's occlusion-query results, DRM_POWERVR_SGX_EXT_VIS_RESULTS. 0
 * offers no such extension and leaves 0x04c0 alone.
 */
static bool pvrsgx_sgx544_vis = true;
module_param_named(sgx544_vis, pvrsgx_sgx544_vis, bool, 0444);
MODULE_PARM_DESC(sgx544_vis, "SGX544: occlusion-query results (default 1; 0: not offered, and their register left alone)");

bool pvrsgx_transfer_sgx544_vis(void)
{
	return READ_ONCE(pvrsgx_sgx544_vis);
}

/*
 * Bring-up (SGX544): with probe_vis_log every render takes all of the context's result pages as one
 * buffer, filled with a guard pattern, and the words that changed are logged after it, for a draw
 * that names an index past the ones seen (Mesa's SGX544_PROBE_VIS_INDEX). The clients' results
 * mean nothing then. One render at a time (sgx544_overlap=0).
 */
#define SGX544_VIS_PROBE_WORDS	(PVRSGX_SGX544_VIS_PAGES * PVRSGX_SGX544_VIS_PAGE_BYTES / \
				 sizeof(u32))
#define SGX544_VIS_PROBE_GUARD_VAL	0xa5a5a5a5u
#define SGX544_VIS_PROBE_LOG_WORDS	16u
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static bool probe_vis_log;
module_param(probe_vis_log, bool, 0444);
MODULE_PARM_DESC(probe_vis_log, "Bring-up (SGX544): fill the occlusion-query results with a guard pattern before each render and log the words it changed (default 0)");
#else
static const bool probe_vis_log;
#endif

static void sgx544_vis_probe_log(const struct pvrsgx_job *job)
{
	const u32 *w = kobj_cpu(job->ctx->transfer->vis);
	u32 changed = 0;

	for (u32 i = 0; i < SGX544_VIS_PROBE_WORDS; i++) {
		if (w[i] == SGX544_VIS_PROBE_GUARD_VAL)
			continue;
		if (changed++ < SGX544_VIS_PROBE_LOG_WORDS)
			drm_info(&job->ctx->sdev->base, "vis probe: word %u = 0x%08x\n", i, w[i]);
	}
	drm_info(&job->ctx->sdev->base, "vis probe: %u of %u words changed\n", changed,
		 (u32)SGX544_VIS_PROBE_WORDS);
}

static u32 *sgx544_vis_page(const struct pvrsgx_job *job)
{
	return (u32 *)kobj_cpu(job->ctx->transfer->vis) +
	       job->transfer.vis_page * (PVRSGX_SGX544_VIS_PAGE_BYTES / sizeof(u32));
}

/*
 * The render's page of results, cleared, to both cores: a draw of a query (its ISP A word) writes 1
 * to its index's word when a sample passes, and neither core writes a 0 over that. Every render has
 * one, with a query or not, as 0x04c0 would otherwise name an earlier render's page.
 */
static void sgx544_vis_setup(struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_transfer_ctx *x = job->ctx->transfer;
	u32 va;

	if (!x->vis)
		return;
	if (probe_vis_log) {
		job->transfer.vis_page = 0;
		memset32(kobj_cpu(x->vis), SGX544_VIS_PROBE_GUARD_VAL, SGX544_VIS_PROBE_WORDS);
	} else {
		job->transfer.vis_page = x->vis_next++ % PVRSGX_SGX544_VIS_PAGES;
		memset(sgx544_vis_page(job), 0, PVRSGX_SGX544_VIS_PAGE_BYTES);
	}
	/* Cleared in memory before the render that writes it starts. */
	wmb();
	va = kobj_va(x->vis) + job->transfer.vis_page * PVRSGX_SGX544_VIS_PAGE_BYTES;
	for (u32 c = 0; c < sdev->num_cores; c++)
		sgx_wr_core(sdev, c, SGX544_CR_VIS_RESULTS_BASE, va);
}

void pvrsgx_transfer_sgx544_vis_read(const struct pvrsgx_job *job, u32 *counts)
{
	if (probe_vis_log)
		sgx544_vis_probe_log(job);
	memcpy(counts, sgx544_vis_page(job), PVRSGX_VIS_COUNTERS * sizeof(*counts));
}

/* A render with per-core arrays: its per-frame buffer for each core's 0x050c, else 0. */
static u32 sgx544_frame_3d(const struct pvrsgx_job *job)
{
	const struct pvrsgx_ta_ctx *ta = job->transfer.ta;

	return ta && ta->frame_off ? kobj_va(ta->tail) + ta->frame_off : 0;
}

/* In the order the blit's r3d line wrote them, for a 3D-only render only. */
void pvrsgx_transfer_sgx544_setup(struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	const struct drm_powervr_sgx_cmd_transfer *t = &job->transfer.xfer.base;
	struct pvrsgx_sgx544_tiling tiling;
	bool ms = job->transfer.samples > 1;
	u32 rgn;

	if (!pvrsgx_transfer_sgx544_render(job))
		return;
	pvrsgx_sgx544_tiling(t->last_tile_x - t->first_tile_x + 1,
			     t->last_tile_y - t->first_tile_y + 1,
			     job->transfer.samples, &tiling);
	/* The region headers and the array the core walks, all at the headers. */
	rgn = (u32)job->transfer.xfer.sgx544_transfer_regions.region_headers_addr;

	sgx544_vis_setup(job);
	sgx_wr(sdev, SGX544_CR_ISP_RGN_BASE, rgn);
	if (!sgx544_frame_3d(job)) {
		/*
		 * One array: core 0 walks it (0x0408). Unbanked 0x0510 is master
		 * 0x4510, core 1's walk: at the same array, every tile would be
		 * shaded by both cores (a blend applied twice, the cores racing on
		 * the tile), so core 1 walks the context's empty array.
		 */
		sgx_wr(sdev, SGX544_CR_RGN_ARRAY, rgn);
		/* One core: 0x0510 is its own, not a second core's. */
		sgx_wr(sdev, SGX544_CR_RGN_WALK, sdev->family->mp ?
		       kobj_va(job->ctx->transfer->empty_rgn) : rgn);
	}
	sgx_wr(sdev, SGX544_XFER_WALK_CTL, SGX544_XFER_WALK_ON_VAL);
	if (sgx544_frame_3d(job)) {
		const struct pvrsgx_sgx544_ta_scene *sc = &job->transfer.scene;

		/*
		 * Core 1's array in the master's 0x4510 and the arrays' stride in
		 * 0x451c. Whether a third core's comes from the stride is for an
		 * MP3 to show.
		 */
		sgx_wr(sdev, SGX544_MASTER_RGN_CORE1, sc->region_headers[1]);
		sgx_wr(sdev, SGX544_MASTER_RGN_STRIDE,
		       sc->region_headers[1] - sc->region_headers[0]);
		for (u32 c = 0; c < sc->ncores; c++)
			sgx_wr_core(sdev, c, SGX544_CR_RGN_ARRAY, sgx544_frame_3d(job));
		drm_dbg(&sdev->base,
			"3d: per-core arrays: 0x0408 0x%08x 0x0510 0x%08x 0x4510 0x%08x 0x051c 0x%08x 0x451c 0x%08x 0x850c 0x%08x 0xc50c 0x%08x\n",
			 sgx_rd(sdev, SGX544_CR_ISP_RGN_BASE), sgx_rd(sdev, SGX544_CR_RGN_WALK),
			 sgx_rd(sdev, SGX544_MASTER_RGN_CORE1), sgx_rd(sdev, SGX544_XFER_WALK_CTL),
			 sgx_rd(sdev, SGX544_MASTER_RGN_STRIDE),
			 sgx_rd_core(sdev, 0, SGX544_CR_RGN_ARRAY),
			 sgx_rd_core(sdev, 1, SGX544_CR_RGN_ARRAY));
	}
	if (!job->transfer.dpm_committed)
		sgx_wr(sdev, SGX544_XFER_DEALLOC_3D, SGX544_XFER_DEALLOC_DONE_VAL);
	sgx544_zls_setup(sdev, &job->transfer,
			 (t->last_tile_x - t->first_tile_x + 1) * tiling.split);
	sgx_wr(sdev, SGX544_XFER_REG_04CC, SGX544_XFER_04CC_VAL);
	sgx_wr(sdev, SGX544_CR_04DC, probe_04dc ? probe_04dc :
	       ms ? SGX544_CR_04DC_4X_VAL : SGX544_CR_04DC_DEFAULT_VAL);
	sgx_wr(sdev, SGX544_CR_SAMPLE_POS,
	       ms ? PVRSGX_SGX544_SAMPLE_POS_4X_VAL : PVRSGX_SGX544_SAMPLE_POS_1X_VAL);
	sgx_wr(sdev, SGX544_CR_DEPTH_BIAS, (u32)READ_ONCE(probe_0424));
	sgx_wr(sdev, SGX544_XFER_MTILE_X, tiling.mtile_x);
	sgx_wr(sdev, SGX544_XFER_MTILE_Y, tiling.mtile_y);
	sgx_wr(sdev, SGX544_XFER_MT_TILES, tiling.mt_tiles);
}

/* Write the 0x1c0-byte transfer command into the context's ring. */
void pvrsgx_transfer_job_build(struct pvrsgx_job *job, u32 data[6])
{
	struct pvrsgx_transfer_ctx *x = job->ctx->transfer;
	const struct drm_powervr_sgx_cmd_transfer *in = &job->transfer.xfer.base;
	const struct drm_powervr_sgx_ext_sgx530_transfer *ht = &job->transfer.xfer.sgx530_transfer;
	u32 woff = x->ccb_woff, base = (u32)in->bg_block_addr & 0xfff00000;
	struct pvrsgx_fw_transfer_cmd *cmd = (void *)((u8 *)kobj_cpu(x->ccb) + woff);
	u32 *done = kobj_cpu(x->done);
	u32 bg = (u32)in->bg_block_addr;

	WRITE_ONCE(x->sent, true);
	job->transfer.cmd_off = woff;
	memset(cmd, 0, sizeof(*cmd));
	/* A TA pass with sgx544_ta_bg_in_pb: the PB's base, and the block's copy in its reach. */
	if (job->transfer.ta && job->transfer.ta->bg) {
		base = job->transfer.ta->pb->base;
		bg = kobj_va(job->transfer.ta->bg);
	}
	cmd->bg_object = XTR_BG_OBJECT_MARK_MASK | ((bg - base) >> XTR_BG_OBJECT_BLOCK_SHIFT);
	cmd->bgobj_ctl = XFER_BG_OBJECT_OFF_VAL;
	cmd->bg_depth = in->bg_depth_f32;
	cmd->render_type = XFER_RENDER_TYPE_VAL_TRANSFER;
	cmd->ipfmisc = XFER_IPFMISC_PROCESS_EMPTY_FLAG;
	cmd->req_base_3d = base;
	cmd->rt_ctl = PVRSGX_RT_CTL_ON_FLAG;
	cmd->rt_flags = PVRSGX_RT_FLAGS_VAL;
	cmd->pixel_event_pds = pvrsgx_pds_event_addr(job->ctx->sdev, in->pixel_event_pds_addr);
	if (PVRSGX_PROBE(probe_pds_event_offset) &&
	    job->ctx->sdev->family->core == PVRSGX_CORE_SGX544)
		cmd->pixel_event_pds = (u32)(in->pixel_event_pds_addr -
					     pvrsgx_heaps(job->ctx->sdev)->pds_pixel.base);
	cmd->pixel_event_rows = in->pixel_event_pds_rows;
	cmd->unk_2c = job->ctx->sdev->family->pixel_event_cfg;
	cmd->first_tile = in->first_tile_x << XTR_TILE_X_SHIFT |
			  in->first_tile_y << XTR_TILE_Y_SHIFT;
	cmd->last_tile = in->last_tile_x << XTR_TILE_X_SHIFT |
			 in->last_tile_y << XTR_TILE_Y_SHIFT;
	cmd->unk_38 = XFER_CMD_38_UNK_VAL;
	/* Never the client's. */
	cmd->pds_exec_base = pvrsgx_heaps(job->ctx->sdev)->pds_pixel.base;
	/*
	 * SGX544 3D-only render: the words the probe_xfer used to set (sgx544-a31.md,
	 * "Driver integration plan" step 2), and only for a transfer that names
	 * DRM_POWERVR_SGX_EXT_SGX544_TRANSFER_REGIONS, so a copy keeps the words above.
	 * Word 4 is the extension's region headers, which probe_xfer=4 still overrides.
	 */
	if (pvrsgx_transfer_sgx544_render(job)) {
		cmd->bgobj_ctl = XFER_BG_OBJECT_ON_VAL;
		cmd->render_type = XFER_RENDER_TYPE_VAL_REGIONS;
		/*
		 * Word 5: pass start 15, and empty tiles processed: a tile the
		 * TA put no object in still gets the background object (the
		 * clear) and its end-of-tile store. Without it those tiles are
		 * never written (sgx544-a31.md round 29).
		 */
		cmd->ipfmisc = XFER_IPFMISC_PASS15_VAL | XFER_IPFMISC_PROCESS_EMPTY_FLAG;
		cmd->rgn_base = job->transfer.xfer.sgx544_transfer_regions.region_headers_addr;
		/* word 7, 0x042c: no bit 31 */
		cmd->rt_ctl = job->transfer.samples > 1 ? SGX544_CR_042C_4X_FLAG : 0;
		/* word 8, 0x88 at 1x: the sample positions, as 0x04c8 (inferred) */
		if (job->transfer.samples > 1)
			cmd->rt_flags = PVRSGX_SGX544_SAMPLE_POS_4X_VAL;
		cmd->first_tile = 0;		/* word 12: tile range (0,0) */
		cmd->last_tile = 0;		/* word 13: tile range (0,0) */
		cmd->frame_3d = sgx544_frame_3d(job);
	}
	/* SGX530 host tiling: the CPU's region headers and streams, not the tile range. */
	if (ht->flags & DRM_POWERVR_SGX_EXT_SGX530_TRANSFER_HOST_TILED) {
		cmd->bgobj_ctl = XFER_BG_OBJECT_ON_VAL;
		cmd->render_type = XFER_RENDER_TYPE_VAL_REGIONS;
		cmd->rgn_base = ht->region_headers_addr;
		/* Pass start 15, as stock renders; at 0, partly hidden objects stall. */
		cmd->ipfmisc = XFER_IPFMISC_PASS15_VAL | XFER_IPFMISC_PROCESS_EMPTY_FLAG;
		transfer_zls(cmd, &job->transfer.xfer);
	}
	cmd->size = sizeof(*cmd);
	cmd->flags = job->transfer.dst_twiddled ? PVRSGX_TRANSFER_DST_TWIDDLED : 0;
	cmd->unk_194 = job->ctx->sdev->family->xfer_dms_ctl;
	probe_xfer_words(job->ctx->sdev, cmd);

	/* No source syncs; one destination, the kernel's completion sync. */
	cmd->num_dst = XTR_DST_SYNC_COUNT_VAL;
	cmd->dst_read_pending = done[SYNC_READ_PENDING];
	cmd->dst_read_complete = kobj_va(x->done) + SYNC_READ_COMPLETE * sizeof(u32);
	cmd->dst_write_pending = done[SYNC_WRITE_PENDING]++;
	cmd->dst_write_complete = kobj_va(x->done) + SYNC_WRITE_COMPLETE * sizeof(u32);
	/* The microkernel sets write-complete to the pending value plus one. */
	job->done_cpu = &done[SYNC_WRITE_COMPLETE];
	job->done_val = cmd->dst_write_pending + 1;

	x->ccb_woff = (woff + sizeof(*cmd)) & (CCB_RING - 1);
	/* The command is in memory before the write offset that hands it over. */
	wmb();
	kobj_cpu(x->ccbctl)[0] = x->ccb_woff;

	memset(data, 0, PVRSGX_TRANSFER_KICK_WORDS * sizeof(u32));
	data[1] = kobj_va(x->hwctx);
}

/* The transfer command and the structures it names, for a devcoredump. */
void pvrsgx_transfer_dump(struct seq_buf *sb, struct pvrsgx_job *job)
{
	struct pvrsgx_transfer_ctx *x = job->ctx->transfer;

	if (!x)
		return;
	pvrsgx_kobj_dump(sb, "xfer_hwctx", x->hwctx, 0, sizeof(struct pvrsgx_fw_hw_transfer_ctx));
	pvrsgx_kobj_dump(sb, "xfer_ccbctl", x->ccbctl, 0, XFER_CCBCTL_BYTES);
	pvrsgx_kobj_dump(sb, "xfer_cmd", x->ccb, job->transfer.cmd_off,
			 sizeof(struct pvrsgx_fw_transfer_cmd));
	pvrsgx_kobj_dump(sb, "xfer_done", x->done, 0, SYNC_DATA_BYTES);
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
#include "tests/pvrsgx_transfer_test.c"
#endif
