// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * Render contexts, RT datasets and render jobs: everything the microkernel
 * needs for a TA kick and the 3D after it, built by the kernel from the
 * client's CMD_RENDER and CMD_TA_KICK streams.
 *
 * A render job is one scene of one TA kick, which starts the scene and the 3D
 * (TA flags 0x63). Scenes of several kicks need the middle-kick flags, which
 * are not known yet.
 */

#include <drm/drm_file.h>
#include <drm/drm_gpuvm.h>
#include <drm/drm_print.h>

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/seq_buf.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_cmd.h"
#include "pvrsgx_cmd_checks.h"
#include "pvrsgx_ccb.h"
#include "pvrsgx_device.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_fwif.h"
#include "pvrsgx_job.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_pm.h"
#include "pvrsgx_render.h"
#include "pvrsgx_ta.h"
#include "pvrsgx_trace.h"
#include "pvrsgx_transfer.h"
#include "pvrsgx_vm.h"

#define FREELIST_BYTES		0x40000	/* one word per page of the 256 MiB range */
#define PB_LINK_NEXT_MASK	GENMASK(15, 0)	/* a link's next page; the one before it above */
#define CCB_BYTES		0x10420
/* The background object's middle PDS word, a constant. */
#define BG_PDS_MIDDLE		0x00030001
/* Constant TA command words. */
#define TA_CTL			0x50000000
/* 2x in X and in Y, ORed with the core's te_aa */
#define TE_AA_4X		(BIT(31) | BIT(30))
/* Tiles are 16 pixels high; a macrotile is 2 x 2 tiles a page, or 4 x 4. */
#define SGX544_TA_TILE_H_LOG2	4
#define PVRSGX_MT_TILES_SHIFT_2	1
#define PVRSGX_MT_TILES_SHIFT_4	2
#define PVRSGX_MT_LINE_SHIFT_LOG2	4	/* macrotiles a line of 4 pages */
/* A macrotile's rows at b22-31, its columns at b12-21, the first at b0-11. */
#define PVRSGX_MT_ROWS_MASK	GENMASK(31, 22)
#define PVRSGX_MT_COLS_MASK	GENMASK(21, 12)
#define PVRSGX_MT_CELL_MASK	GENMASK(11, 0)	/* the macrotile's first */
#define PVRSGX_MTILE_4X_SHIFT	31
#define PVRSGX_MTILE_4X_FLAG	BIT(PVRSGX_MTILE_4X_SHIFT)
/*
 * A PDS triple's word: rows at b26-31 (ORed in, their field's end unknown), the address in
 * 16-byte units below them.
 */
#define PDS_STREAM_ROWS_SHIFT	26
#define PDS_STREAM_UNIT_SHIFT	4
/* ZLSCTL's extent, the last tile column, from b3 (ORed in, its field's end unknown). */
#define PVRSGX_ZLSCTL_EXTENT_SHIFT	3
/* The background block's word 18: the screen x at b8-31, its fixed part at b4. */
#define PVRSGX_BG_SCREEN_X_MASK	GENMASK(31, 8)
#define PVRSGX_BG_WORD18_FIXED	0x10
/* pvrsgx_ta_revert's bits: the tile width 32, the screen size's shift, TE AA, VDM control. */
#define PVRSGX_TA_REVERT_TILE32_SHIFT	0
#define PVRSGX_TA_REVERT_TILE32_FLAG	BIT(PVRSGX_TA_REVERT_TILE32_SHIFT)
#define PVRSGX_TA_REVERT_SCREEN_SHIFT_SHIFT	1
#define PVRSGX_TA_REVERT_SCREEN_SHIFT_FLAG	BIT(PVRSGX_TA_REVERT_SCREEN_SHIFT_SHIFT)
#define PVRSGX_TA_REVERT_TE_AA_SHIFT	2
#define PVRSGX_TA_REVERT_TE_AA_FLAG	BIT(PVRSGX_TA_REVERT_TE_AA_SHIFT)
#define PVRSGX_TA_REVERT_VDM_CTL_SHIFT	3
#define PVRSGX_TA_REVERT_VDM_CTL_FLAG	BIT(PVRSGX_TA_REVERT_VDM_CTL_SHIFT)

#define F32_1E_6		0x358637bd

static u32 f32_one(void)
{
	return 0x3f800000;
}

/* ---------------------------------------------------------------- render context */

/*
 * Bring-up probe (SGX530): start the free list this many pages into the PB, so the
 * first page the DPM hands out isn't page index 0 (is a fault at absolute 0 that
 * page, taken without the TA request base?). 0, the default, changes nothing.
 */
static unsigned int pvrsgx_probe_pb_skip;
module_param_named(probe_pb_skip, pvrsgx_probe_pb_skip, uint, 0444);
MODULE_PARM_DESC(probe_pb_skip, "Bring-up (SGX530): free-list pages to skip at the PB's start (default 0)");

/*
 * The PB's free list in memory as new: every page linked to the next, first to
 * last. The DPM rewrites these links as the 3D frees pages back, in the order
 * it frees them, while a TA scene loads the list's registers as new (first,
 * last, the tail); the two then disagree, and a scene that takes more pages
 * than the last one follows a stale link off the list (sgx544-a31.md round
 * 39). Each SGX544 scene sets the memory to match, with nothing in flight.
 */
static void pb_freelist_link(struct pvrsgx_pb *pb, u32 first, u32 last)
{
	u32 *fl = kobj_cpu(pb->freelist);

	for (u32 i = first; i <= last; i++)
		fl[i] = (i == first ? PB_FREELIST_END_VAL : i - 1) << SGX544_TA_PAGE_HIGH_BIT |
			(i == last ? PB_FREELIST_END_VAL : i + 1);
	/* The links are in memory before a scene loads the list's registers. */
	wmb();
}

void pvrsgx_pb_freelist_reset(struct pvrsgx_pb *pb)
{
	pb_freelist_link(pb, pb->first, pb->last);
}

/*
 * One half's pages only: the 3D may still be returning the other half's pages
 * through their entries (docs/porting/ta-3d-overlap.md, "Parameter buffer").
 */
void pvrsgx_pb_freelist_reset_range(struct pvrsgx_pb *pb, const struct pvrsgx_pb_range *r)
{
	pb_freelist_link(pb, r->first, r->last);
}

/*
 * The DPM thresholds of a free list of @pages: the ZLS's the pages beyond the
 * extra ones, the TA's past the end, the PDS's a headroom below the lower.
 */
static void pb_thresholds(u32 pages, struct pvrsgx_pb_range *r)
{
	u32 pds;

	r->zls_pages = pages - PB_EXTRA_PAGES;
	r->ta_pages = pages + PVRSGX_PB_TA_EXTRA_PAGES;
	pds = min(r->zls_pages, r->ta_pages);
	r->pds_pages = pds > PVRSGX_PB_PDS_HEADROOM_PAGES ? pds - PVRSGX_PB_PDS_HEADROOM_PAGES : 0;
}

void pvrsgx_pb_range(const struct pvrsgx_pb *pb, u32 half, struct pvrsgx_pb_range *r)
{
	u32 n;

	if (!pb->halves) {
		r->first = pb->first;
		r->last = pb->last;
		r->ta_pages = pb->ta_pages;
		r->zls_pages = pb->zls_pages;
		r->pds_pages = ((struct pvrsgx_fw_pb_desc *)kobj_cpu(pb->desc))->pds_threshold;
		return;
	}
	n = (pb->last - pb->first + 1) / PVRSGX_PB_HALVES;
	r->first = pb->first + (half % PVRSGX_PB_HALVES) * n;
	r->last = r->first + n - 1;
	pb_thresholds(n, r);
}

bool pvrsgx_pb_list_due(u32 pages, u32 used, u32 scenes)
{
	return used + pages / PVRSGX_OVL_LIST_RESERVE_DIV > pages ||
	       scenes >= PVRSGX_OVL_LIST_SCENES_MAX;
}

const char *pvrsgx_pb_list_check(struct pvrsgx_pb_list *l)
{
	u32 total = l->last - l->first + 1, k;

	bitmap_zero(l->seen, total);
	l->page = l->head;
	l->pages = 0;
	for (;;) {
		if (l->page < l->first || l->page > l->last)
			return "leaves the PB";
		if (__test_and_set_bit(l->page - l->first, l->seen))
			return "has a page twice";
		l->pages++;
		if (l->page == l->tail)
			break;
		l->page = READ_ONCE(l->links[l->page]) & PB_LINK_NEXT_MASK;
	}
	if (total - l->pages != l->used)
		return "and the count disagree";
	/* the scene took the pages up to the head */
	for (k = 0; k < l->order_pages && l->order[k] != l->head; k++) {
		l->page = l->order[k];
		if (test_bit(l->page - l->first, l->seen))
			return "has a page of the scene just binned";
	}
	/* (it can take more than the list had, when a release comes in the middle) */
	if (k < l->order_pages && l->used != k)
		return "lacks pages of an ended scene";
	return NULL;
}

int pvrsgx_pb_release_run(const struct pvrsgx_pb_release_ops *ops, void *priv, u32 ended, u32 ta)
{
	int err = 0;

	if (ta)
		err = ops->store(priv, ta) ?: ops->clear(priv) ?: ops->load(priv, ended);
	err = err ?: ops->release(priv);
	if (ta)
		err = err ?: ops->clear(priv) ?: ops->load(priv, ta);
	return err;
}

u32 pvrsgx_pb_state_va(const struct pvrsgx_pb *pb)
{
	return kobj_va(pb->freelist) + FREELIST_BYTES - PAGE_SIZE;
}

u32 *pvrsgx_pb_state_cpu(const struct pvrsgx_pb *pb)
{
	return (u32 *)kobj_cpu(pb->freelist) + (FREELIST_BYTES - PAGE_SIZE) / sizeof(u32);
}

/* The PB's free list and descriptor as new: at creation, and after a reset (pb_rearm). */
static void pb_init(struct pvrsgx_pb *pb)
{
	u32 pages = pb->pages, first, last, zls, ta, pds;
	struct pvrsgx_fw_pb_desc *pd;

	/* Free list: prev<<16 | next per page, indexed from the range's base. */
	first = (kobj_va(pb->buf) - pvrsgx_heaps(pb->sdev)->params_3d.base) >> PAGE_SHIFT;
	last = first + pages - 1;
	if (pb->sdev->family->core == PVRSGX_CORE_SGX530 && pvrsgx_probe_pb_skip < pages / 2)
		first += pvrsgx_probe_pb_skip;
	pb->first = first;
	pb->last = last;
	pvrsgx_pb_freelist_reset(pb);

	kobj_cpu(pb->blocks)[0] = pages;
	kobj_cpu(pb->blocks)[1] = first | last << SGX544_TA_PAGE_HIGH_BIT;
	kobj_cpu(pb->blocks)[2] = kobj_va(pb->desc);

	zls = pages - PB_EXTRA_PAGES;
	ta = pages + PVRSGX_PB_TA_EXTRA_PAGES;
	pds = min(zls, ta);
	pb->ta_pages = ta;
	pb->zls_pages = zls;
	pd = (struct pvrsgx_fw_pb_desc *)kobj_cpu(pb->desc);
	memset(pd, 0, sizeof(*pd));
	pd->pages = pages;
	pd->free_head = last << SGX544_TA_PAGE_HIGH_BIT | first;
	pd->free_tail = (last - 1) << SGX544_TA_PAGE_HIGH_BIT;
	pd->free_list = kobj_va(pb->freelist);
	pd->free_head_copy = pd->free_head;
	pd->free_tail_copy = pd->free_tail;
	pd->ta_threshold = ta;
	pd->zls_threshold = zls;
	pd->global_threshold = zls;
	pd->pds_threshold = pds > PVRSGX_PB_PDS_HEADROOM_PAGES ?
			    pds - PVRSGX_PB_PDS_HEADROOM_PAGES : 0;
	pd->blocks = kobj_va(pb->blocks);
}

/*
 * The device's parameter buffer: PB, free list, PB descriptor and block list,
 * shared by every render context of every client. The DPM's free-list state is
 * one set of registers that the microkernel doesn't switch between PBs, so two
 * PBs would run each other's lists off their ends. The DPM numbers PB pages from
 * the 3D-params heap base, so the PB starts there, at the same address in every
 * VM (pvrsgx_pb_map). The first context sets the size; later requests for
 * another size are refused.
 */
/*
 * SGX544 (default 0, read at the PB's creation; 1 with sgx544_overlap 2 or 3,
 * which are opt-in): the PB twice the size asked
 * for, its pages in two halves that render scenes take in turn, so that the
 * TA of one scene can run while the 3D of the scene before it still reads its
 * own half (docs/porting/ta-3d-overlap.md, stage a). Each scene's free-list
 * load names its half's pages and thresholds; the DPM's registers are the
 * same ones either way.
 */
/* one PB: the overlap modes that need halves are opt-in */
#define PVRSGX_PB_HALVES_DEFAULT	0u
static unsigned int pvrsgx_sgx544_pb_halves = PVRSGX_PB_HALVES_DEFAULT;
module_param_named(sgx544_pb_halves, pvrsgx_sgx544_pb_halves, uint, 0444);
MODULE_PARM_DESC(sgx544_pb_halves, "SGX544: the parameter buffer twice the size, in two halves that render scenes alternate between (default 0: one PB, every scene the whole of it; 1 is what sgx544_overlap 2 and 3 need without the one list, opt-in: its scenes share one page count, which hangs a TA beside a 3D now and then)");

/*
 * SGX544 overlap (read at the PB's creation; used by sgx544_overlap=2): one free
 * list for the TA and the 3D, loaded only while the GPU is idle, in place of
 * sgx544_pb_halves (docs/porting/ta-3d-single-list.md, "The small form"). The
 * default, PVRSGX_ONE_LIST_AUTO (-1), follows sgx544_overlap's own default: the
 * one list when the image's features made it pick overlap (sdev->ovl.one_list).
 */
#define PVRSGX_ONE_LIST_AUTO		(-1)
static int pvrsgx_sgx544_ovl_one_list = PVRSGX_ONE_LIST_AUTO;
module_param_named(sgx544_ovl_one_list, pvrsgx_sgx544_ovl_one_list, int, 0444);
MODULE_PARM_DESC(sgx544_ovl_one_list, "SGX544 overlap: a TA beside a running 3D takes its pages from the live free list, which is loaded as new only when the GPU is idle; replaces sgx544_pb_halves (default -1: as sgx544_overlap's default picked by the image; 0 off, 1 on, which needs an image with the host's release and events)");

/* Never given to a context, so never the GPU's: freed now, so the next PB gets the heap's base. */
static void pb_free_unused(struct pvrsgx_device *sdev, struct pvrsgx_pb *pb)
{
	pvrsgx_kobj_free_unused(sdev, &pb->blocks);
	pvrsgx_kobj_free_unused(sdev, &pb->desc);
	pvrsgx_kobj_free_unused(sdev, &pb->freelist);
	pvrsgx_kobj_free_unused(sdev, &pb->buf);
	bitmap_free(pb->seen);
	kvfree(pb->order);
	kfree(pb);
}

static struct pvrsgx_pb *pb_create(struct pvrsgx_device *sdev, u32 req_pages)
{
	struct pvrsgx_pb *pb = kzalloc_obj(*pb);
	u32 pages = (req_pages ?: pvrsgx_pb_default_pages(sdev)) + PB_EXTRA_PAGES;
	bool one_list = pvrsgx_sgx544_ovl_one_list == PVRSGX_ONE_LIST_AUTO ?
			sdev->ovl.one_list : pvrsgx_sgx544_ovl_one_list > 0;
	int err;

	if (!pb)
		return ERR_PTR(-ENOMEM);
	kref_init(&pb->ref);
	pb->sdev = sdev;
	pb->req_pages = req_pages;
	/*
	 * Twice the size asked for, when the 3D-params heap has room: two halves, or
	 * one list that a scene finds at least half free (pvrsgx_pb_list_due()).
	 */
	if (sdev->family->core == PVRSGX_CORE_SGX544 &&
	    (one_list || READ_ONCE(pvrsgx_sgx544_pb_halves))) {
		if (one_list && (sdev->fw.features & PVRSGX_UKFW_FOR_ONE_LIST) !=
		    PVRSGX_UKFW_FOR_ONE_LIST)
			drm_warn_once(&sdev->base,
				      "sgx544_ovl_one_list: the image's features 0x%x lack 0x%lx: a TA beside a 3D may break the list\n",
				      sdev->fw.features, PVRSGX_UKFW_FOR_ONE_LIST);
		if (pages * PVRSGX_PB_HALVES <= pvrsgx_heaps(sdev)->pb_max_pages + PB_EXTRA_PAGES) {
			pages *= PVRSGX_PB_HALVES;
			pb->one_list = one_list;
			pb->halves = !pb->one_list;
		} else {
			drm_warn(&sdev->base, "sgx544_pb_halves: %#x pages twice is past the heap's %#x; one PB\n",
				 pages, pvrsgx_heaps(sdev)->pb_max_pages);
		}
	}

	/* The PB, and what is addressed from its 1 MiB-aligned base, in the VM. */
	err = pvrsgx_kobj_new(sdev, &pb->buf, PVRSGX_KRANGE_3DPARAMS, pages << PAGE_SHIFT, 0, NULL);
	if (err)
		goto fail;
	/* The DPM numbers PB pages from the heap's base: anywhere else hangs it. */
	if (kobj_va(pb->buf) != pvrsgx_heaps(sdev)->params_3d.base) {
		err = -EBUSY;
		goto fail;
	}
	pb->base = kobj_va(pb->buf) & 0xfff00000;
	err = pvrsgx_kobj_new(sdev, &pb->freelist, PVRSGX_KRANGE_3DPARAMS, FREELIST_BYTES, pb->base,
			      NULL);
	err = err ?: pvrsgx_kobj_new(sdev, &pb->desc, PVRSGX_KRANGE_KDATA,
				     sizeof(struct pvrsgx_fw_pb_desc), 0, NULL);
	if (pb->desc)
		pb->desc->until_restart = true;
	err = err ?: pvrsgx_kobj_new(sdev, &pb->blocks, PVRSGX_KRANGE_KDATA, 0x10, 0, NULL);
	if (err)
		goto fail;

	if (sdev->family->core == PVRSGX_CORE_SGX544) {
		pb->seen = bitmap_zalloc(pages, GFP_KERNEL);
		pb->order = kvcalloc(pages, sizeof(*pb->order), GFP_KERNEL);
		/* (its last page has no links: pvrsgx_pb_state_va()) */
		if (WARN_ON(pb->one_list && pages >= (FREELIST_BYTES - PAGE_SIZE) / sizeof(u32))) {
			err = -E2BIG;
			goto fail;
		}
		if (!pb->seen || !pb->order) {
			err = -ENOMEM;
			goto fail;
		}
	}
	pb->pages = pages;
	pb_init(pb);
	pb->fw_gen = sdev->fw_gen;
	return pb;

fail:
	pb_free_unused(sdev, pb);
	return ERR_PTR(err);
}

static void pb_release(struct kref *ref)
{
	struct pvrsgx_pb *pb = container_of(ref, struct pvrsgx_pb, ref);
	struct pvrsgx_device *sdev = pb->sdev;

	pvrsgx_kobj_drop(sdev, &pb->blocks);
	pvrsgx_kobj_drop(sdev, &pb->desc);
	pvrsgx_kobj_drop(sdev, &pb->freelist);
	pvrsgx_kobj_drop(sdev, &pb->buf);
	bitmap_free(pb->seen);
	kvfree(pb->order);
	kfree(pb);
}

void pvrsgx_pb_put(struct pvrsgx_pb *pb)
{
	if (pb)
		kref_put(&pb->ref, pb_release);
}

/* The device's PB, created by the first render context; the device keeps one reference. */
struct pvrsgx_pb *pvrsgx_pb_get(struct pvrsgx_device *sdev, u32 req_pages)
{
	struct pvrsgx_pb *pb;
	u32 cap = sdev->family->core == PVRSGX_CORE_SGX544 ? pvrsgx_ta_pb_req_pages(sdev) : 0;

	if (cap)	/* bring-up: sgx544_ta_pb_pages, for every context */
		req_pages = cap;

	mutex_lock(&sdev->pb_lock);
	/* Made ahead at the default size, and no context has had it: made again at this one. */
	if (sdev->pb && !sdev->pb->used && req_pages &&
	    req_pages != (sdev->pb->req_pages ?: pvrsgx_pb_default_pages(sdev))) {
		pb_free_unused(sdev, sdev->pb);
		sdev->pb = NULL;
	}
	if (!sdev->pb) {
		pb = pb_create(sdev, req_pages);
		if (IS_ERR(pb)) {
			mutex_unlock(&sdev->pb_lock);
			return pb;
		}
		sdev->pb = pb;
		drm_info(&sdev->base, "parameter buffer: %#x pages%s\n", pb->pages,
			 pb->halves ? ", two halves" : pb->one_list ? ", one list" : "");
	} else if (req_pages && req_pages != (sdev->pb->req_pages ?:
					      pvrsgx_pb_default_pages(sdev))) {
		/* A size the live buffer doesn't have is refused, not ignored. */
		mutex_unlock(&sdev->pb_lock);
		return ERR_PTR(-EINVAL);
	}
	pb = sdev->pb;
	pb->used = true;
	kref_get(&pb->ref);
	mutex_unlock(&sdev->pb_lock);
	return pb;
}

/*
 * The device's PB at the default size, ahead of the first context: making it
 * (16 MiB written and switched to write-combined) was most of that context's
 * creation after a boot. Its size in pages, or 0 if there was one already or
 * it couldn't be made.
 */
u32 pvrsgx_pb_prewarm(struct pvrsgx_device *sdev)
{
	struct pvrsgx_pb *pb;
	u32 pages = 0;

	mutex_lock(&sdev->pb_lock);
	if (!sdev->pb) {
		pb = pb_create(sdev, 0);
		if (!IS_ERR(pb)) {
			sdev->pb = pb;
			pages = pb->pages;
		}
	}
	mutex_unlock(&sdev->pb_lock);
	return pages;
}

static struct pvrsgx_kobj *pb_mapped(struct pvrsgx_pb *pb, int i)
{
	return i ? pb->freelist : pb->buf;
}

/* The PB and its free list into the VM, at their device addresses; once per VM. */
int pvrsgx_pb_map(struct pvrsgx_vm *vm, struct pvrsgx_pb *pb)
{
	struct pvrsgx_device *sdev = vm->sdev;
	int err = 0, i;

	mutex_lock(&vm->lock);
	if (vm->pb)
		goto out;
	for (i = 0; i < ARRAY_SIZE(vm->pb_nodes); i++) {
		struct pvrsgx_kobj *o = pb_mapped(pb, i);

		vm->pb_nodes[i].start = kobj_va(o);
		vm->pb_nodes[i].size = o->km.size;
		mutex_lock(&sdev->kobj_lock);
		err = drm_mm_reserve_node(&vm->params, &vm->pb_nodes[i]);
		mutex_unlock(&sdev->kobj_lock);
		if (err)
			goto unwind;
		err = pvrsgx_mmu_map_pages(vm->mmu, kobj_va(o), o->km.pages, o->km.npages, 0);
		if (err) {
			i++;
			goto unwind;
		}
	}
	kref_get(&pb->ref);
	vm->pb = pb;
	mutex_lock(&sdev->ccb_lock);
	sdev->fw.cache_control |= PVRSGX_CC_INVAL_BIF_PT | PVRSGX_CC_INVAL_BIF_PD;
	mutex_unlock(&sdev->ccb_lock);
out:
	mutex_unlock(&vm->lock);
	return err;

unwind:
	while (i--) {
		pvrsgx_mmu_unmap(vm->mmu, vm->pb_nodes[i].start, vm->pb_nodes[i].size);
		mutex_lock(&sdev->kobj_lock);
		drm_mm_remove_node(&vm->pb_nodes[i]);
		mutex_unlock(&sdev->kobj_lock);
	}
	mutex_unlock(&vm->lock);
	return err;
}

/* At the VM's release: nothing on the GPU uses it any more. */
void pvrsgx_pb_unmap(struct pvrsgx_vm *vm)
{
	struct pvrsgx_device *sdev = vm->sdev;

	for (int i = 0; i < ARRAY_SIZE(vm->pb_nodes); i++) {
		pvrsgx_mmu_unmap(vm->mmu, vm->pb_nodes[i].start, vm->pb_nodes[i].size);
		mutex_lock(&sdev->kobj_lock);
		drm_mm_remove_node(&vm->pb_nodes[i]);
		mutex_unlock(&sdev->kobj_lock);
	}
	pvrsgx_pb_put(vm->pb);
	vm->pb = NULL;
}

int pvrsgx_render_ctx_init(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx, u32 req_pages)
{
	struct pvrsgx_render_ctx *r = kzalloc_obj(*r);
	struct pvrsgx_vm *vm = ctx->vm;
	struct pvrsgx_fw_hw_render_ctx *hw;
	int err = -ENOMEM;

	if (!r)
		return -ENOMEM;
	ctx->render = r;

	r->pb = pvrsgx_pb_get(sdev, req_pages);
	if (IS_ERR(r->pb)) {
		err = PTR_ERR(r->pb);
		r->pb = NULL;
		goto fail;
	}
	err = pvrsgx_pb_map(vm, r->pb);
	if (err)
		goto fail;

	err = pvrsgx_kobj_new(sdev, &r->scratch, PVRSGX_KRANGE_3DPARAMS, 0x40, r->pb->base, vm);
	err = err ?: pvrsgx_kobj_new(sdev, &r->ccb, PVRSGX_KRANGE_KDATA, CCB_BYTES, 0, NULL);
	err = err ?: pvrsgx_kobj_new(sdev, &r->ccbctl, PVRSGX_KRANGE_KDATA, 8, 0, NULL);
	err = err ?: pvrsgx_kobj_new(sdev, &r->sync3d, PVRSGX_KRANGE_SYNC, SYNC_DATA_BYTES, 0,
				     NULL);
	err = err ?: pvrsgx_kobj_new(sdev, &r->hwctx, PVRSGX_KRANGE_KCODE,
				     sizeof(struct pvrsgx_fw_hw_render_ctx), 0, NULL);
	if (err)
		goto fail;

	/* HW render context: the microkernel points list 0 at word 2's directory. */
	hw = (void *)kobj_cpu(r->hwctx);
	hw->flags = PVRSGX_HW_RENDER_CTX_VALID | PVRSGX_HW_RENDER_CTX_OWN_PB;
	hw->page_dir = pvrsgx_vm_pd_word(vm);
	hw->ccb = kobj_va(r->ccb);
	hw->ccb_ctl = kobj_va(r->ccbctl);
	hw->pb_desc = kobj_va(r->pb->desc);
	hw->scratch = kobj_va(r->scratch);
	hw->pid = task_tgid_nr(current);
	return 0;

fail:
	pvrsgx_render_ctx_fini(sdev, ctx);
	return err;
}

void pvrsgx_render_ctx_fini(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx)
{
	struct pvrsgx_render_ctx *r = ctx->render;
	bool sent;

	if (!r)
		return;
	sent = READ_ONCE(r->sent);
	pvrsgx_kobj_drop_sent(sdev, &r->hwctx, sent);
	pvrsgx_kobj_drop_sent(sdev, &r->sync3d, sent);
	pvrsgx_kobj_drop_sent(sdev, &r->ccbctl, sent);
	pvrsgx_kobj_drop_sent(sdev, &r->ccb, sent);
	pvrsgx_kobj_drop_sent(sdev, &r->scratch, sent);
	pvrsgx_pb_put(r->pb);
	kfree(r);
	ctx->render = NULL;
}

/* ---------------------------------------------------------------- RT datasets */

/*
 * At 4x (2x2 samples) the TE tiles samples: twice the tiles in X and in Y,
 * and the region and tail pointer arrays follow. Its macrotile registers
 * stay in pixel tiles, as does the screen.
 */
/*
 * Bring-up: ta_revert puts the SGX545's TA command values back on another core,
 * one bit each, to bisect: b0 tile width, b1 screen size packing, b2 TE AA, b3
 * VDM control. 0 (the default) uses the core's own.
 */
static unsigned int pvrsgx_ta_revert;
module_param_named(ta_revert, pvrsgx_ta_revert, uint, 0444);
MODULE_PARM_DESC(ta_revert, "Bring-up: use the SGX545's TA command values (b0 tiles, b1 screen, b2 TE AA, b3 VDM ctl; default 0)");

/* Bring-up: a VDM control word (the TA command's, written to 0x23c) in place of the core's. */
static unsigned int pvrsgx_probe_vdm_ctl;
module_param_named(probe_vdm_ctl, pvrsgx_probe_vdm_ctl, uint, 0444);
MODULE_PARM_DESC(probe_vdm_ctl, "Bring-up: VDM control word for every TA kick instead of the core's (default 0, off)");

static u32 core_tile_w_log2(const struct pvrsgx_core_family *f)
{
	return pvrsgx_ta_revert & PVRSGX_TA_REVERT_TILE32_FLAG ? 5 : f->tile_w_log2;
}

static void rt_numbers(struct pvrsgx_rt_numbers *r, u32 w, u32 h, u32 samples, u32 tile_w_log2)
{
	u32 aa = samples == 4 ? 2 : 1, xt, yt, mx, my, n, big, m;

	r->xt = (w + BIT(tile_w_log2) - 1) >> tile_w_log2;
	r->yt = (h + (BIT(SGX544_TA_TILE_H_LOG2) - 0x1)) >> SGX544_TA_TILE_H_LOG2;
	xt = r->xt * aa;
	yt = r->yt * aa;
	if (w * h * samples < 0x4b000) {
		/* Macrotiles of 2 x 2 tiles, one page each, to a 4-page line. */
		mx = (((xt + 0x1) >> PVRSGX_MT_TILES_SHIFT_2) + 0x3) & ~0x3u;
		my = (((yt + 0x1) >> PVRSGX_MT_TILES_SHIFT_2) + 0x3) & ~0x3u;
		n = 2;
	} else {
		/* 4 x 4 tiles a macrotile. */
		mx = (((xt + 0x3) >> PVRSGX_MT_TILES_SHIFT_4) + 0x3) & ~0x3u;
		my = (((yt + 0x3) >> PVRSGX_MT_TILES_SHIFT_4) + 0x3) & ~0x3u;
		n = 4;
	}
	r->mx = mx / aa;
	r->my = my / aa;
	if (n == 2) {
		r->mtile1 = FIELD_PREP(PVRSGX_MT_ROWS_MASK, r->mx) |
			    FIELD_PREP(PVRSGX_MT_COLS_MASK, r->mx) | r->mx;
		r->mtile2 = FIELD_PREP(PVRSGX_MT_ROWS_MASK, r->my) |
			    FIELD_PREP(PVRSGX_MT_COLS_MASK, r->my) | r->my;
	} else {
		r->mtile1 = PVRSGX_MTILE_4X_FLAG | FIELD_PREP(PVRSGX_MT_ROWS_MASK, r->mx) |
			    FIELD_PREP(PVRSGX_MT_COLS_MASK, 2 * r->mx) |
			    FIELD_PREP(PVRSGX_MT_CELL_MASK, 3 * r->mx);
		r->mtile2 = FIELD_PREP(PVRSGX_MT_ROWS_MASK, r->my) |
			    FIELD_PREP(PVRSGX_MT_COLS_MASK, 2 * r->my) |
			    FIELD_PREP(PVRSGX_MT_CELL_MASK, 3 * r->my);
	}
	r->zls_xt = xt;
	r->padx = mx * n;
	r->pady = my * n;
	r->te_screen = ((r->yt - 0x1) << SGX544_TA_SCREEN_HEIGHT_SHIFT) |
		       ((r->xt - 0x1) << SGX544_TA_SCREEN_WIDTH_SHIFT);
	r->mt_tiles = r->mx * r->my;
	r->rt_mt_tiles = mx * my;
	r->region_bytes = r->padx * r->pady * 12;
	m = max(r->padx, r->pady) - 1;
	for (big = 1; m; m >>= 1)
		big <<= 1;
	r->tailptr_bytes = big * big * 4;
	r->te_aa = aa == 2 ? TE_AA_4X : 0;	/* | the core's te_aa, at the kick */
	r->rt_flags = aa == 2 ? PVRSGX_RT_FLAGS_4X_VAL : PVRSGX_RT_FLAGS_VAL;
}

static void rtds_release(struct kref *ref)
{
	struct pvrsgx_rt_dataset *s = container_of(ref, struct pvrsgx_rt_dataset, ref);
	struct pvrsgx_device *sdev = s->ctx->sdev;
	bool sent = READ_ONCE(s->sent);

	/* The slices' memory goes with them. */
	for (u32 i = 0; i < s->npacks; i++)
		pvrsgx_kobj_drop_sent(sdev, &s->packs[i], sent);
	kfree(s->slices);
	pvrsgx_kobj_drop_sent(sdev, &s->tailptr, sent);
	pvrsgx_kobj_drop_sent(sdev, &s->ta40, sent);
	pvrsgx_kobj_drop_sent(sdev, &s->ta50, sent);
	if (s->vis)
		pvrsgx_kobj_drop_sent(sdev, &s->vis, sent);
	for (int i = 0; i < 2; i++) {
		pvrsgx_kobj_drop_sent(sdev, &s->bgblock[i], sent);
		pvrsgx_kobj_drop_sent(sdev, &s->rgn[i], sent);
		pvrsgx_kobj_drop_sent(sdev, &s->ta88[i], sent);
	}
	pvrsgx_context_put(s->ctx);
	kfree(s);
}

void pvrsgx_rtds_put(struct pvrsgx_rt_dataset *rtds)
{
	if (rtds)
		kref_put(&rtds->ref, rtds_release);
}

/* The dataset's structures as new, frame count 0. */
/* One RT-data entry's render details and dependency block, as new. */
static void rtds_init_entry(struct pvrsgx_rt_dataset *s, int i)
{
	struct pvrsgx_render_ctx *r = s->ctx->render;
	struct pvrsgx_fw_render_details *rd = (void *)kobj_cpu(s->rd[i]);

	memset(rd, 0, sizeof(*rd));
	/* Render details; the per-render words are written at each job. */
	rd->req_base_3d = r->pb->base;
	rd->unk_08 = 0x80;
	rd->unk_0c = 0x000f0000;
	rd->rt_ctl = PVRSGX_RT_CTL_ON_FLAG |
		     (s->samples == 4 ? PVRSGX_RT_CTL_4X_FLAG : 0);
	rd->stencil[0] = PVRSGX_STENCIL_ON_FLAG;
	rd->stencil[1] = PVRSGX_STENCIL_ON_FLAG;
	rd->bg_depth = f32_one();
	rd->unk_44 = 0x300;
	rd->bg_object = XTR_BG_OBJECT_MARK_MASK |
			(((kobj_va(s->bgblock[i]) - r->pb->base) >> XTR_BG_OBJECT_BLOCK_SHIFT) &
			 XTR_BG_OBJECT_BLOCK_MASK);
	rd->rt_flags = s->n.rt_flags;
	rd->unk_58 = 0x30;
	rd->unk_64 = s->ctx->sdev->family->pixel_event_cfg;
	rd->unk_68 = 1;
	rd->unk_cc = 0x100;
	rd->sync = kobj_va(s->rd_sync[i]);
	rd->rt_data = kobj_va(s->rtdata);
	rd->unk_104 = 1;
	rd->word8 = kobj_va(s->rd_w8[i]);
	rd->bg_pds_word = kobj_va(s->rd_w4[i]);
	rd->unk_13c = 0x07c00000;
	kobj_cpu(s->rd_sync[i])[0] = 1;
	kobj_cpu(s->hwsync[i])[0] = kobj_va(s->hwsync_access[i]);
	kobj_cpu(s->hwsync_access[i])[0] = 1;
}

static void rtds_init(struct pvrsgx_rt_dataset *s)
{
	struct pvrsgx_render_ctx *r = s->ctx->render;
	struct pvrsgx_fw_rt_data *rt = (void *)kobj_cpu(s->rtdata);
	u32 w = s->w, h = s->h, *b;

	memset(rt, 0, sizeof(*rt));
	for (int i = 0; i < 2; i++) {
		memset(kobj_cpu(s->bgblock[i]), 0, 0x60);
		kobj_cpu(s->entword[i])[0] = 0;
	}
	s->frames = 0;

	kobj_cpu(s->rtword)[0] = 1;
	rt->rt_word = kobj_va(s->rtword);
	rt->padded_tiles_x = s->n.padx;
	rt->num_entries = ARRAY_SIZE(rt->entry);
	for (int i = 0; i < ARRAY_SIZE(rt->entry); i++) {
		struct pvrsgx_fw_rt_entry *e = &rt->entry[i];

		e->hw_render_ctx = kobj_va(r->hwctx);
		e->mt_units = s->n.rt_mt_tiles >> PVRSGX_MT_LINE_SHIFT_LOG2;
		e->mt_bytes = s->n.rt_mt_tiles * 0xc;
		e->bg_block = kobj_va(s->bgblock[i]);
		e->ta_data[0] = kobj_va(s->ta88[i]);
		e->ta_data[1] = kobj_va(s->ta40);
		e->ta_data[2] = kobj_va(s->ta50);
		e->tail_pointers = kobj_va(s->tailptr);
		e->tail_pointers_size = s->n.tailptr_bytes;
		e->num_rts = 1;
		e->entry_word = kobj_va(s->entword[i]);
		e->unk_34 = 0x10;
	}

	for (int i = 0; i < 2; i++) {
		/* Background object: screen-space vertices, fixed point offset by 0x1000. */
		b = kobj_cpu(s->bgblock[i]);
		b[5] = f32_one();
		b[8] = f32_one();
		b[10] = 0x202;
		b[15] = 0x100000;
		b[16] = 0x1000;
		b[17] = 0x3f80;
		b[18] = FIELD_PREP(PVRSGX_BG_SCREEN_X_MASK, (w + 0x1000) * 0x100) |
			PVRSGX_BG_WORD18_FIXED;
		b[19] = f32_one();
		b[20] = (h + 0x1000) * 0x100;
		b[21] = 0x1000;
		b[22] = 0x3f80;
		rtds_init_entry(s, i);
	}
}

struct rtds_slice {
	struct pvrsgx_kobj **dst;
	u32 size;
};

/*
 * The slices @sl in objects of @range, in @s->slices from *@next: one object
 * for all, each slice on its own line, where the core packs them; else an
 * object each.
 */
static int rtds_pack(struct pvrsgx_rt_dataset *s, enum pvrsgx_krange range,
		     const struct rtds_slice *sl, int n, int *next)
{
	u32 line = s->ctx->sdev->family->rtds_line;

	if (WARN_ON(*next + n > PVRSGX_RTDS_SLICES))
		return -EINVAL;
	for (int i = 0, k; i < n; i += k) {
		struct pvrsgx_kobj **pack = &s->packs[s->npacks];
		u32 size = 0, off = 0;
		int err;

		k = line ? n : 1;
		for (int j = i; j < i + k; j++)
			size += line ? ALIGN(sl[j].size, line) : sl[j].size;
		err = pvrsgx_kobj_new(s->ctx->sdev, pack, range, size, 0, NULL);
		if (err)
			return err;
		s->npacks++;
		for (int j = i; j < i + k; j++) {
			struct pvrsgx_kobj *o = &s->slices[(*next)++];

			o->pack = *pack;
			o->off = off;
			*sl[j].dst = o;
			off += line ? ALIGN(sl[j].size, line) : 0;
		}
	}
	return 0;
}

static int rtds_pack_all(struct pvrsgx_rt_dataset *s)
{
	const struct rtds_slice kdata[] = {
		{ &s->rtword, 4 },
		{ &s->rtdata, sizeof(struct pvrsgx_fw_rt_data) },
		{ &s->entword[0], 4 },
		{ &s->entword[1], 4 },
		{ &s->rd[0], sizeof(struct pvrsgx_fw_render_details) },
		{ &s->rd[1], sizeof(struct pvrsgx_fw_render_details) },
		{ &s->rd_w8[0], 8 },
		{ &s->rd_w8[1], 8 },
		{ &s->rd_w4[0], 4 },
		{ &s->rd_w4[1], 4 },
		{ &s->hwsync[0], sizeof(struct pvrsgx_fw_rt_deps) },
		{ &s->hwsync[1], sizeof(struct pvrsgx_fw_rt_deps) },
	};
	const struct rtds_slice sync[] = {
		{ &s->done, SYNC_DATA_BYTES },
		{ &s->rd_sync[0], 8 },
		{ &s->rd_sync[1], 8 },
		{ &s->hwsync_access[0], 8 },
		{ &s->hwsync_access[1], 8 },
	};
	int next = 0, err;

	s->slices = kcalloc(PVRSGX_RTDS_SLICES, sizeof(*s->slices), GFP_KERNEL);
	if (!s->slices)
		return -ENOMEM;
	err = rtds_pack(s, PVRSGX_KRANGE_KDATA, kdata, ARRAY_SIZE(kdata), &next);
	return err ?: rtds_pack(s, PVRSGX_KRANGE_SYNC, sync, ARRAY_SIZE(sync), &next);
}

struct pvrsgx_rt_dataset *pvrsgx_rtds_create(struct pvrsgx_context *ctx, u32 w, u32 h, u32 samples)
{
	struct pvrsgx_device *sdev = ctx->sdev;
	struct pvrsgx_render_ctx *r = ctx->render;
	struct pvrsgx_vm *vm = ctx->vm;
	struct pvrsgx_rt_dataset *s = kzalloc_obj(*s);
	int err;

	if (!s)
		return ERR_PTR(-ENOMEM);
	kref_init(&s->ref);
	kref_get(&ctx->ref);
	s->ctx = ctx;
	s->w = w;
	s->h = h;
	s->samples = samples;
	rt_numbers(&s->n, w, h, samples, core_tile_w_log2(sdev->family));

	err = rtds_pack_all(s);
	/* What the TA writes and the 3D reads, under the VM's directory too. */
	err = err ?: pvrsgx_kobj_new(sdev, &s->tailptr, PVRSGX_KRANGE_TADATA,
				     s->n.tailptr_bytes, 0, vm);
	err = err ?: pvrsgx_kobj_new(sdev, &s->ta40, PVRSGX_KRANGE_TADATA, 0x40, 0, vm);
	err = err ?: pvrsgx_kobj_new(sdev, &s->ta50, PVRSGX_KRANGE_TADATA, 0x50, 0, vm);
	/* Occlusion-query result blocks, which the microkernel writes. */
	if (sdev->fw.features & PVRSGX_UKFW_VIS_RESULTS)
		err = err ?: pvrsgx_kobj_new(sdev, &s->vis, PVRSGX_KRANGE_KDATA,
					     PVRSGX_VIS_SLOTS * 32, 0, NULL);
	for (int i = 0; i < 2; i++) {
		err = err ?: pvrsgx_kobj_new(sdev, &s->bgblock[i], PVRSGX_KRANGE_3DPARAMS, 0x200,
					     r->pb->base, vm);
		err = err ?: pvrsgx_kobj_new(sdev, &s->rgn[i], PVRSGX_KRANGE_TADATA,
					     s->n.region_bytes, 0, vm);
		err = err ?: pvrsgx_kobj_new(sdev, &s->ta88[i], PVRSGX_KRANGE_TADATA, 0x88, 0, vm);
	}
	if (err)
		goto fail;

	rtds_init(s);
	return s;

fail:
	pvrsgx_rtds_put(s);
	return ERR_PTR(err);
}

static struct pvrsgx_rt_dataset *rtds_lookup(struct pvrsgx_file *sfile, u32 handle)
{
	struct pvrsgx_rt_dataset *s;

	xa_lock(&sfile->rtds);
	s = xa_load(&sfile->rtds, handle);
	if (s)
		kref_get(&s->ref);
	xa_unlock(&sfile->rtds);
	return s;
}

void pvrsgx_rtds_destroy_all(struct pvrsgx_file *sfile)
{
	struct pvrsgx_rt_dataset *s;
	unsigned long handle;

	xa_for_each(&sfile->rtds, handle, s) {
		xa_erase(&sfile->rtds, handle);
		pvrsgx_rtds_put(s);
	}
}

u32 pvrsgx_rt_max_samples(const struct pvrsgx_device *sdev)
{
	u32 n = sdev->family->cmds->max_samples;

	return sdev->family->core == PVRSGX_CORE_SGX544 ?
	       min(n, pvrsgx_transfer_sgx544_max_samples()) : n;
}

int pvrsgx_ioctl_create_rt_dataset(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_create_rt_dataset_args *args = data;
	struct pvrsgx_file *sfile = to_pvrsgx_file(file);
	struct pvrsgx_rt_dataset *s;
	struct pvrsgx_context *ctx;
	int err;

	if (args->flags || (args->samples > 1 && args->samples != 4) || !args->width ||
	    !args->height ||
	    args->width > PVRSGX_RT_MAX_DIM || args->height > PVRSGX_RT_MAX_DIM)
		return -EINVAL;
	if (args->samples > pvrsgx_rt_max_samples(to_pvrsgx_device(drm)))
		return -EOPNOTSUPP;
	ctx = pvrsgx_context_lookup(sfile, args->context_handle);
	if (!ctx)
		return -ENOENT;
	if (!ctx->render) {
		pvrsgx_context_put(ctx);
		return -EINVAL;
	}
	s = pvrsgx_rtds_create(ctx, args->width, args->height, args->samples ?: 1);
	pvrsgx_context_put(ctx);
	if (IS_ERR(s))
		return PTR_ERR(s);
	err = xa_alloc(&sfile->rtds, &args->handle, s, XA_LIMIT(1, PVRSGX_MAX_FILE_RTDS),
		       GFP_KERNEL);
	if (err) {
		pvrsgx_rtds_put(s);
		return err == -EBUSY ? -ENOSPC : err;
	}
	return 0;
}

int pvrsgx_ioctl_destroy_rt_dataset(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_destroy_rt_dataset_args *args = data;
	struct pvrsgx_rt_dataset *s;

	if (args->_padding_4)
		return -EINVAL;
	s = xa_erase(&to_pvrsgx_file(file)->rtds, args->handle);
	if (!s)
		return -ENOENT;
	pvrsgx_rtds_put(s);
	return 0;
}

/* ---------------------------------------------------------------- streams */

bool pvrsgx_cmd_mapped(const void *priv, u64 addr, u64 size)
{
	struct pvrsgx_vm *vm = (struct pvrsgx_vm *)priv;
	u64 cur = addr, end = addr + size;
	struct drm_gpuva *va;

	if (end < addr)
		return false;
	drm_gpuvm_for_each_va_range(va, &vm->gpuvm, addr, end) {
		if (va->va.addr > cur)
			return false;
		cur = va->va.addr + va->va.range;
		if (cur >= end)
			return true;
	}
	return cur >= end;
}

/* The core's command of @type: what a client's command is checked against. */
const struct pvrsgx_cmd_def *pvrsgx_cmd_def(struct pvrsgx_device *sdev, enum pvrsgx_cmd_type type)
{
	return sdev->family->cmds->cmds[type];
}

/* A copied command, field by field, then against the VM (under its lock). */
int pvrsgx_cmd_take(struct pvrsgx_device *sdev, const struct pvrsgx_cmd_def *def,
		    const struct pvrsgx_cmd_ctx *ctx, struct pvrsgx_vm *vm, const void *all,
		    u64 present)
{
	const struct pvrsgx_cmd_core *core = sdev->family->cmds;
	int err = pvrsgx_cmd_check(core, def, ctx, all, present);

	if (err)
		return err;
	mutex_lock(&vm->lock);
	err = pvrsgx_cmd_check_mapped(core, def, ctx, all, present);
	mutex_unlock(&vm->lock);
	return err;
}

#if IS_ENABLED(CONFIG_DEBUG_FS)
/*
 * debugfs "render" keeps the last render submitted: a reference, swapped in
 * the ioctl, so the old one is put outside fence signaling. A new dataset
 * forgets the last kick, so a freed dataset's address can't match it.
 */
static struct pvrsgx_rt_dataset *dbg_track(struct pvrsgx_render_dbg *d,
					   struct pvrsgx_rt_dataset *s)
{
	struct pvrsgx_rt_dataset *old;

	kref_get(&s->ref);
	spin_lock(&d->lock);
	old = d->rtds;
	d->rtds = s;
	if (old != s)
		d->kicked = NULL;
	spin_unlock(&d->lock);
	return old;
}

/* From run_job: no reference taken or dropped. */
static void dbg_kicked(struct pvrsgx_render_dbg *d, struct pvrsgx_rt_dataset *s, u32 off,
		       u32 p)
{
	spin_lock(&d->lock);
	d->kicked = s;
	d->cmd_off = off;
	d->entry = p;
	spin_unlock(&d->lock);
}
#endif

int pvrsgx_render_job_init(struct drm_file *file, struct pvrsgx_job *job,
			   const struct drm_powervr_sgx_job *in)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	const struct pvrsgx_cmd_def *rdef = pvrsgx_cmd_def(sdev, PVRSGX_CMD_RENDER);
	const struct pvrsgx_cmd_def *kdef = pvrsgx_cmd_def(sdev, PVRSGX_CMD_TA_KICK);
	struct pvrsgx_render_job *rj = &job->render;
	struct drm_powervr_sgx_cmd_ta_kick *kicks;
	struct pvrsgx_vm *vm = job->ctx->vm;
	struct pvrsgx_cmd_ctx cctx = {};
	u64 present;
	int err;

	if (in->flags & ~DRM_POWERVR_SGX_SUBMIT_JOB_RENDER_FLAGS_MASK)
		return -EINVAL;
	if (!job->ctx->render)
		return -EINVAL;
	rj->rtds = rtds_lookup(to_pvrsgx_file(file), in->rt_dataset_handle);
	if (!rj->rtds)
		return -ENOENT;
	if (rj->rtds->ctx != job->ctx)
		return -EINVAL;
	if (!in->ta_kicks.count)
		return -EINVAL;
	/* Scenes of more than two kicks need the middle-kick flags, not known yet. */
	if (in->ta_kicks.count > PVRSGX_MAX_TA_KICKS)
		return -EINVAL;

	if (!rdef || !kdef)
		return -EOPNOTSUPP;

	cctx.heaps[PVRSGX_CMD_HEAP_PDS_PIXEL].base = pvrsgx_heaps(sdev)->pds_pixel.base;
	cctx.heaps[PVRSGX_CMD_HEAP_PDS_PIXEL].size =
		pvrsgx_heaps(sdev)->pds_pixel.end - pvrsgx_heaps(sdev)->pds_pixel.base;
	cctx.limits[PVRSGX_CMD_LIMIT_TILES_X] = rj->rtds->n.xt - 1;
	cctx.limits[PVRSGX_CMD_LIMIT_TILES_Y] = rj->rtds->n.yt - 1;
	cctx.rt_pad_width = rj->rtds->n.xt << core_tile_w_log2(sdev->family);
	cctx.rt_pad_height = rj->rtds->n.yt * 16;
	cctx.rt_samples = rj->rtds->samples;
	cctx.mapped = pvrsgx_cmd_mapped;
	cctx.priv = vm;

	err = pvrsgx_cmd_copy(rdef, in->cmd, &rj->render, &present);
	err = err ?: pvrsgx_cmd_take(sdev, rdef, &cctx, vm, &rj->render, present);
	err = err ?: pvrsgx_check_render(sdev->family->cmds, &rj->render, rj->rtds->samples);
	if (err)
		return err;

	kicks = pvrsgx_obj_array_get(&in->ta_kicks, sizeof(*kicks), PVRSGX_MAX_TA_KICKS);
	if (IS_ERR(kicks))
		return PTR_ERR(kicks);
	rj->nkicks = in->ta_kicks.count;
	for (u32 k = 0; k < rj->nkicks && !err; k++) {
		err = pvrsgx_cmd_take_elem(kdef, &kicks[k], in->ta_kicks.stride, &rj->kick[k],
					   &present);
		err = err ?: pvrsgx_cmd_take(sdev, kdef, &cctx, vm, &rj->kick[k], present);
	}
	kvfree(kicks);
	if (!err && rj->render.vis_results.results_handle && !rj->rtds->vis)
		err = -EOPNOTSUPP;
	err = err ?: pvrsgx_render_vis_init(file, job);
#if IS_ENABLED(CONFIG_DEBUG_FS)
	if (!err)
		pvrsgx_rtds_put(dbg_track(&sdev->dbg_render, rj->rtds));
#endif
	return err;
}

void pvrsgx_render_job_fini(struct pvrsgx_job *job)
{
	struct pvrsgx_render_job *rj = &job->render;

	if (rj->vis_obj) {
		drm_gem_vunmap(rj->vis_obj, &rj->vis_map);
		drm_gem_object_put(rj->vis_obj);
		rj->vis_obj = NULL;
	}
	pvrsgx_rtds_put(rj->rtds);
	rj->rtds = NULL;
}

/*
 * Where the render's visibility counters go (DRM_POWERVR_SGX_EXT_VIS_RESULTS):
 * the buffer is mapped here, at submit, as completion runs in the fence
 * signaling path, where a mapping can't be taken.
 */
int pvrsgx_render_vis_init(struct drm_file *file, struct pvrsgx_job *job)
{
	struct pvrsgx_render_job *rj = &job->render;
	const struct drm_powervr_sgx_ext_vis_results *v = &rj->render.vis_results;
	struct drm_gem_object *obj;
	int err;

	if (!v->results_handle)
		return 0;
	obj = drm_gem_object_lookup(file, v->results_handle);
	if (!obj)
		return -ENOENT;
	if ((u64)v->results_offset + 32 > obj->size) {
		drm_gem_object_put(obj);
		return -EINVAL;
	}
	err = drm_gem_vmap(obj, &rj->vis_map);
	if (err) {
		drm_gem_object_put(obj);
		return err;
	}
	rj->vis_obj = obj;
	rj->vis_off = v->results_offset;
	return 0;
}

/*
 * A render done: its counters, which the microkernel summed into the
 * dataset's result block, to the client's buffer. In the fence signaling
 * path: no allocation, no lock that waits.
 */
void pvrsgx_render_job_done(struct pvrsgx_job *job)
{
	struct pvrsgx_render_job *rj = &job->render;
	u32 counts[PVRSGX_VIS_COUNTERS];

	if (!rj->vis_obj)
		return;
	/* An SGX544 render runs as a transfer, and its ISP wrote the words itself. */
	if (job->type == DRM_POWERVR_SGX_JOB_TYPE_TRANSFER)
		pvrsgx_transfer_sgx544_vis_read(job, counts);
	else
		memcpy(counts, kobj_cpu(rj->rtds->vis) + 8 * rj->vis_slot, sizeof(counts));
	iosys_map_memcpy_to(&rj->vis_map, rj->vis_off, counts, sizeof(counts));
	/*
	 * The client's counters are in its buffer before a later render's
	 * completion can write over them.
	 */
	wmb();
}

static u32 pds_word(u64 pds, u64 addr, u32 rows)
{
	return (rows << PDS_STREAM_ROWS_SHIFT) | (u32)(addr - pds) >> PDS_STREAM_UNIT_SHIFT;
}

/*
 * Write the TA command for kick k of the job's scene (and, at the first, the
 * render details), and say where the microkernel will report the scene done.
 * Runs in run_job: one job on the GPU at a time, so the context's CCB and the
 * dataset are ours.
 *
 * One kick both starts the scene and renders it (TA flags 0x63, the form Mesa
 * uses). A single-draw frame can also take two kicks: 0x71 runs the stream,
 * 0x62 runs the terminate words and starts the 3D.
 */
/*
 * A restart (a reset, or a runtime resume) starts a fresh microkernel, but a
 * VM's PB lives through it. After a hang the pages the TA took are still off
 * its free list: the next render on any of the VM's contexts hangs, and the
 * next restart fails. The PB's first job after a restart sets it up as new.
 * Nothing else needs it: the HW contexts and RT datasets
 * carry on as they are.
 */
static void pb_rearm(struct pvrsgx_device *sdev, struct pvrsgx_pb *pb)
{
	if (pb->fw_gen != sdev->fw_gen) {
		pb_init(pb);
		pb->fw_gen = sdev->fw_gen;
	}
}

int pvrsgx_render_job_build(struct pvrsgx_job *job, u32 k, u32 data[6])
{
	struct pvrsgx_render_job *rj = &job->render;
	struct pvrsgx_render_ctx *r = job->ctx->render;
	struct pvrsgx_rt_dataset *s = rj->rtds;
	const struct drm_powervr_sgx_cmd_render *in = &rj->render.base;
	const struct drm_powervr_sgx_ext_sgx545_render *x545 = &rj->render.sgx545_render;
	const struct pvrsgx_core_family *fam = job->ctx->sdev->family;
	bool first = k == 0, last = k == rj->nkicks - 1;
	struct pvrsgx_fw_ta_cmd *cmd;
	struct pvrsgx_fw_rt_deps *deps;
	struct pvrsgx_fw_render_details *rd;
	u32 f, odd, p, rgn_this, rgn_next, entry, *s3d, *done, *b;
	u32 woff = r->ccb_woff, zls_base = 0;
	u64 pds = pvrsgx_heaps(job->ctx->sdev)->pds_pixel.base;

	if (first)
		pb_rearm(job->ctx->sdev, r->pb);
	WRITE_ONCE(r->sent, true);
	WRITE_ONCE(s->sent, true);
	f = s->frames;
	odd = f & 1;
	/* This frame's RT-data entry and everything that goes with it. */
	p = odd ? 0 : 1;
	rgn_this = kobj_va(s->rgn[p]);
	rgn_next = kobj_va(s->rgn[!p]);
	entry = kobj_va(s->rtdata) + 0x18 + 0x38 * p;
	rd = (struct pvrsgx_fw_render_details *)kobj_cpu(s->rd[p]);
	if (first) {
		/* Render details. */
		if (in->depth_addr || in->stencil_addr) {
			u64 lo = in->depth_addr ?: in->stencil_addr;

			if (in->depth_addr && in->stencil_addr)
				lo = min(in->depth_addr, in->stencil_addr);

			zls_base = (u32)lo & 0xfff00000;
		}
		rd->zls_base = zls_base;
		rd->depth_bias_units = in->depth_bias_units;
		rd->depth_bias_factor = in->depth_bias_factor_f32;
		rd->region_headers = rgn_this;
		rd->region_headers_next = rgn_next;
		rd->zls_ctl = x545->zls_control ? x545->zls_control |
			      (s->n.zls_xt - 1) << PVRSGX_ZLSCTL_EXTENT_SHIFT : 0;
		rd->depth[0] = in->depth_addr ? (u32)in->depth_addr - zls_base : 0;
		rd->depth[1] = rd->depth[0];
		rd->stencil[0] = PVRSGX_STENCIL_ON_FLAG |
				 (in->stencil_addr ? (u32)in->stencil_addr - zls_base : 0);
		rd->stencil[1] = rd->stencil[0];
		rd->bg_depth = in->bg_depth_f32;
		rd->pixel_event_pds = pvrsgx_pds_event_addr(job->ctx->sdev,
							    in->pixel_event_pds_addr);
		rd->pixel_event_rows = in->pixel_event_pds_rows;
		rd->rt_data_entry = entry;
		/* A fresh result block for the counters, or none */
		rd->vis_results = 0;
		if (rj->vis_obj) {
			rj->vis_slot = s->vis_next++ % PVRSGX_VIS_SLOTS;
			memset(kobj_cpu(s->vis) + 8 * rj->vis_slot, 0, 32);
			/*
			 * The cleared block is in memory before the render
			 * details that name it are given to the microkernel.
			 */
			wmb();
			rd->vis_results = kobj_va(s->vis) + 32 * rj->vis_slot;
		}
		kobj_cpu(s->rd_w4[p])[0] = pds_word(pds, in->bg_pds_primary_addr,
						    in->bg_pds_primary_rows);

		/*
		 * The background object's PDS words (secondary, middle, primary),
		 * written by the host so the microkernel never runs on the job's
		 * directory.
		 */
		b = kobj_cpu(s->bgblock[p]);
		b[0] = pds_word(pds, in->bg_pds_secondary_addr, in->bg_pds_secondary_rows);
		b[1] = BG_PDS_MIDDLE;
		b[2] = kobj_cpu(s->rd_w4[p])[0];

		/* What the microkernel clears and the client sets before a scene. */
		kobj_cpu(s->rtword)[0] = f + 1;
		kobj_cpu(s->rd_sync[p])[0] = 1;
		kobj_cpu(s->hwsync_access[p])[0] = 1;
	}

	/* The TA command, in the context's ring. */
	cmd = (struct pvrsgx_fw_ta_cmd *)((u8 *)kobj_cpu(r->ccb) + woff);
	memset(cmd, 0, sizeof(*cmd));
	cmd->size = sizeof(*cmd);
	cmd->ta_flags = PVRSGX_TA_FLAGS_BASE | (first ? PVRSGX_TA_FIRST_KICK : 0) |
			(last ? PVRSGX_TA_LAST_KICK : 0) |
			(first && !f ? PVRSGX_TA_INVAL_USE : 0);
	cmd->bg_pds[0] = pds_word(pds, in->bg_pds_secondary_addr, in->bg_pds_secondary_rows);
	cmd->bg_pds[1] = BG_PDS_MIDDLE;
	cmd->bg_pds[2] = pds_word(pds, in->bg_pds_primary_addr, in->bg_pds_primary_rows);
	cmd->ta_ctl[0] = TA_CTL;
	cmd->ta_ctl[1] = TA_CTL;
	if (last)
		cmd->flags_3d = x545->flags_3d | PVRSGX_3D_RENDER | f << PVRSGX_3D_FRAME_SHIFT;
	cmd->frame = f;
	cmd->pb_desc = kobj_va(r->pb->desc);
	cmd->render_details = kobj_va(s->rd[p]);
	cmd->rt_deps = kobj_va(s->hwsync[p]);
	cmd->rt_data = kobj_va(s->rtdata);
	cmd->rt_data_entry = entry;

	/* Ready; the 3D sync on the last kick; the completion word on the first. */
	cmd->ready = 1;
	if (last) {
		s3d = kobj_cpu(r->sync3d);
		cmd->sync3d_write_pending = s3d[SYNC_WRITE_PENDING];
		cmd->sync3d_write_complete = kobj_va(r->sync3d) + SYNC_WRITE_COMPLETE * 4;
		cmd->sync3d_read_pending = s3d[SYNC_READ_PENDING]++;
		cmd->sync3d_read_complete = kobj_va(r->sync3d) + SYNC_READ_COMPLETE * 4;
	}
	if (first) {
		done = kobj_cpu(s->done);
		deps = (struct pvrsgx_fw_rt_deps *)kobj_cpu(s->hwsync[p]);
		deps->num_dst = 1;
		deps->read_pending = done[SYNC_READ_PENDING];
		deps->read_complete = kobj_va(s->done) + SYNC_READ_COMPLETE * 4;
		deps->write_pending = done[SYNC_WRITE_PENDING]++;
		deps->write_complete = kobj_va(s->done) + SYNC_WRITE_COMPLETE * 4;
		/* The microkernel sets write-complete to the pending value plus one. */
		job->done_cpu = &done[SYNC_WRITE_COMPLETE];
		job->done_val = deps->write_pending + 1;
	}

	cmd->te_aa = s->n.te_aa |
		     (pvrsgx_ta_revert & PVRSGX_TA_REVERT_TE_AA_FLAG ? 0x20000000 : fam->te_aa);
	cmd->te_mtile[0] = s->n.mtile1;
	cmd->te_mtile[1] = s->n.mtile2;
	cmd->te_screen = s->n.te_screen;
	cmd->mt_tiles = s->n.mt_tiles;
	cmd->ta_flags2 = rj->kick[k].sgx545_ta_kick.ta_flags2 | (last ? PVRSGX_TA2_RENDER : 0);
	cmd->vdm_base = (u32)rj->kick[k].base.vdm_base;
	cmd->vdm_ctl = pvrsgx_probe_vdm_ctl ?:
		       pvrsgx_ta_revert & PVRSGX_TA_REVERT_VDM_CTL_FLAG ? 0xa2 : fam->vdm_ctl;
	cmd->region_headers = rgn_this;
	cmd->tail_pointers = kobj_va(s->tailptr);
	cmd->eps[0] = F32_1E_6;
	cmd->eps[1] = F32_1E_6;
	cmd->screen_size = (s->h - 1) << (pvrsgx_ta_revert & PVRSGX_TA_REVERT_SCREEN_SHIFT_FLAG ?
					 16 : fam->screen_y_shift) |
			   (s->w - 1);
	cmd->params_base = r->pb->base;
	cmd->rt_flags = s->n.rt_flags;

	r->ccb_woff = (woff + sizeof(*cmd)) & (CCB_RING - 1);
	/* The command is in memory before the write offset that hands it over. */
	wmb();
	kobj_cpu(r->ccbctl)[0] = r->ccb_woff;
	if (last) {
		rj->cmd_off = woff;
		rj->entry = p;
#if IS_ENABLED(CONFIG_DEBUG_FS)
		dbg_kicked(&job->ctx->sdev->dbg_render, s, woff, p);
#endif
		trace_pvrsgx_render_kick(cmd, s->w, s->h, rgn_next, woff);
		s->frames++;
	}

	memset(data, 0, 6 * sizeof(u32));
	data[1] = kobj_va(r->hwctx);
	return 0;
}

/* ---------------------------------------------------------------- transfers */

/* The structures of a render, word by word. */
static void render_dump(struct seq_buf *sb, struct pvrsgx_device *sdev, struct pvrsgx_rt_dataset *s,
			u32 cmd_off, u32 p)
{
	struct pvrsgx_render_ctx *r = s->ctx->render;

	seq_buf_printf(sb, "PB 0x%08x pages 0x%x base 0x%08x; free list 0x%08x; scratch 0x%08x\n",
		       kobj_va(r->pb->buf), r->pb->pages, r->pb->base, kobj_va(r->pb->freelist),
		       kobj_va(r->scratch));
	pvrsgx_kobj_dump(sb, "hwctx", r->hwctx, 0, sizeof(struct pvrsgx_fw_hw_render_ctx));
	pvrsgx_kobj_dump(sb, "ccbctl", r->ccbctl, 0, 8);
	pvrsgx_kobj_dump(sb, "pbdesc", r->pb->desc, 0, sizeof(struct pvrsgx_fw_pb_desc));
	pvrsgx_kobj_dump(sb, "pbblocks", r->pb->blocks, 0, 0x10);
	pvrsgx_kobj_dump(sb, "freelist[first..]", r->pb->freelist,
			 ((kobj_va(r->pb->buf) - pvrsgx_heaps(sdev)->params_3d.base) >>
			  PAGE_SHIFT) * 4, 0x20);
	pvrsgx_kobj_dump(sb, "scratch", r->scratch, 0, 0x40);
	pvrsgx_kobj_dump(sb, "sync3d", r->sync3d, 0, SYNC_DATA_BYTES);
	pvrsgx_kobj_dump(sb, "ta_cmd", r->ccb, cmd_off, sizeof(struct pvrsgx_fw_ta_cmd));
	seq_buf_printf(sb, "rt-data entry %u\n", p);
	pvrsgx_kobj_dump(sb, "render_details", s->rd[p], 0,
			 sizeof(struct pvrsgx_fw_render_details));
	pvrsgx_kobj_dump(sb, "rd_w4", s->rd_w4[p], 0, 4);
	pvrsgx_kobj_dump(sb, "rd_w8", s->rd_w8[p], 0, 8);
	pvrsgx_kobj_dump(sb, "rd_sync", s->rd_sync[p], 0, 4);
	pvrsgx_kobj_dump(sb, "rtdata", s->rtdata, 0, sizeof(struct pvrsgx_fw_rt_data));
	pvrsgx_kobj_dump(sb, "rtword", s->rtword, 0, 4);
	pvrsgx_kobj_dump(sb, "entword0", s->entword[0], 0, 4);
	pvrsgx_kobj_dump(sb, "entword1", s->entword[1], 0, 4);
	pvrsgx_kobj_dump(sb, "hwsync", s->hwsync[p], 0, sizeof(struct pvrsgx_fw_rt_deps));
	pvrsgx_kobj_dump(sb, "hwsync_access", s->hwsync_access[p], 0, 4);
	pvrsgx_kobj_dump(sb, "done", s->done, 0, SYNC_DATA_BYTES);
	pvrsgx_kobj_dump(sb, "bgblock", s->bgblock[p], 0, 0x60);
	/* what the TA wrote for the 3D */
	pvrsgx_kobj_dump(sb, "rgn0", s->rgn[0], 0, 0x60);
	pvrsgx_kobj_dump(sb, "rgn1", s->rgn[1], 0, 0x60);
	pvrsgx_kobj_dump(sb, "tailptr", s->tailptr, 0, 0x40);
	pvrsgx_kobj_dump(sb, "ta40", s->ta40, 0, 0x40);
	pvrsgx_kobj_dump(sb, "ta50", s->ta50, 0, 0x50);
	pvrsgx_kobj_dump(sb, "ta88[0]", s->ta88[0], 0, 0x88);
	pvrsgx_kobj_dump(sb, "ta88[1]", s->ta88[1], 0, 0x88);
	seq_buf_printf(sb, "rgn 0x%08x 0x%08x tailptr 0x%08x ta40 0x%08x ta50 0x%08x\n",
		       kobj_va(s->rgn[0]), kobj_va(s->rgn[1]), kobj_va(s->tailptr),
		       kobj_va(s->ta40), kobj_va(s->ta50));
	seq_buf_printf(sb, "ta88 0x%08x 0x%08x\n", kobj_va(s->ta88[0]), kobj_va(s->ta88[1]));
	pvrsgx_fw_dump(sb, sdev, PVRSGX_FW_TA3DCTL, "ta3dctl");
}

/* A job's command and the structures it names, for a devcoredump. */
void pvrsgx_job_dump(struct seq_buf *sb, struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;

	seq_buf_printf(sb, "job ccb %llu done word 0x%x for 0x%x, sent %llu ns ago\n", job->ccb_seq,
		       job->done_cpu ? READ_ONCE(*job->done_cpu) : 0, job->done_val,
		       ktime_get_ns() - job->start_ns);
	if (job->type == DRM_POWERVR_SGX_JOB_TYPE_RENDER && job->render.rtds)
		render_dump(sb, sdev, job->render.rtds, job->render.cmd_off, job->render.entry);
	else if (job->type == DRM_POWERVR_SGX_JOB_TYPE_TRANSFER)
		pvrsgx_transfer_dump(sb, job);
}

#if IS_ENABLED(CONFIG_DEBUG_FS)
/* The last render submitted, read from memory only: never the registers, never the GPU. */
void pvrsgx_render_dump_last(struct seq_buf *sb, struct pvrsgx_device *sdev)
{
	struct pvrsgx_render_dbg *d = &sdev->dbg_render;
	struct pvrsgx_rt_dataset *s;
	bool kicked;
	u32 off, p;

	spin_lock(&d->lock);
	s = d->rtds;
	if (s)
		kref_get(&s->ref);
	kicked = s && d->kicked == s;
	off = d->cmd_off;
	p = d->entry;
	spin_unlock(&d->lock);
	if (!s) {
		seq_buf_puts(sb, "no render submitted\n");
		return;
	}
	seq_buf_printf(sb, "dataset %ux%u, %u frames (read live, not a snapshot)\n", s->w, s->h,
		       READ_ONCE(s->frames));
	if (kicked)
		render_dump(sb, sdev, s, off, p);
	else
		seq_buf_puts(sb, "its kick is not written yet\n");
	pvrsgx_rtds_put(s);
}

/*
 * At unbind: the dataset holds its context, VM and so the DRM device, whose
 * release would otherwise wait for it. No submit runs after the unplug.
 */
void pvrsgx_render_dbg_fini(struct pvrsgx_device *sdev)
{
	struct pvrsgx_render_dbg *d = &sdev->dbg_render;
	struct pvrsgx_rt_dataset *s;

	spin_lock(&d->lock);
	s = d->rtds;
	d->rtds = NULL;
	d->kicked = NULL;
	spin_unlock(&d->lock);
	pvrsgx_rtds_put(s);
}
#endif

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
#include "tests/pvrsgx_kobj_test.c"
#include "tests/pvrsgx_rt_test.c"
#endif
