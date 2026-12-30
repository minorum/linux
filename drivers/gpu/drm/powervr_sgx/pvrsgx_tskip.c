// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Andrew Haines */

/*
 * SGX544 tile-skip measurement (pvrsgx_tskip.h). Off by default. It only reads: the region
 * arrays and the client's trailer through their BOs' kernel mappings, the tail pointers and
 * the PB through the kernel's own, after the TA stage and before the 3D's set-up.
 */

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_gpuvm.h>
#include <drm/drm_print.h>
#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/iosys-map.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include "pvrsgx_device.h"
#include "pvrsgx_job.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_render.h"
#include "pvrsgx_ta.h"
#include "pvrsgx_transfer.h"
#include "pvrsgx_tskip.h"
#include "pvrsgx_tskip_walk.h"
#include "pvrsgx_vm.h"

static unsigned int pvrsgx_sgx544_tskip;
module_param_named(sgx544_tskip, pvrsgx_sgx544_tskip, uint, 0644);
MODULE_PARM_DESC(sgx544_tskip, "SGX544 measurement: after each render's TA stage, walk the region headers and tile streams and log what a tile skip would skip, timed, in debugfs pvrsgx_tskip (default 0: off; nothing rendered changes)");

static unsigned int pvrsgx_sgx544_tskip_cap;
module_param_named(sgx544_tskip_cap, pvrsgx_sgx544_tskip_cap, uint, 0444);
MODULE_PARM_DESC(sgx544_tskip_cap, "SGX544 measurement: capture this many render scenes' TA output for debugfs pvrsgx_tskip_capture (default 0: none)");

static unsigned int pvrsgx_sgx544_tskip_cap_skip;
module_param_named(sgx544_tskip_cap_skip, pvrsgx_sgx544_tskip_cap_skip, uint, 0444);
MODULE_PARM_DESC(sgx544_tskip_cap_skip, "SGX544 measurement: render scenes passed over before the capture starts (default 0)");

#define PVRSGX_TSKIP_CAP_PAGES_DEFAULT	1024u
static unsigned int pvrsgx_sgx544_tskip_cap_pages = PVRSGX_TSKIP_CAP_PAGES_DEFAULT;
module_param_named(sgx544_tskip_cap_pages, pvrsgx_sgx544_tskip_cap_pages, uint, 0444);
MODULE_PARM_DESC(sgx544_tskip_cap_pages, "SGX544 measurement: the PB pages captured from the scene's half's first (default 1024)");

static int pvrsgx_sgx544_tskip_mark = PVRSGX_TSKIP_MARK_SEARCH_DEFAULT;
module_param_named(sgx544_tskip_mark, pvrsgx_sgx544_tskip_mark, int, 0644);
MODULE_PARM_DESC(sgx544_tskip_mark, "SGX544 measurement: the words searched, from an object pointer, for its draw's three PDS words (default 64; 2147483647: no search, every object counts as every draw's)");

/* the captures at most, whatever sgx544_tskip_cap asks */
#define PVRSGX_TSKIP_CAP_SCENES_MAX	16u
/* the trailer's words read at most */
#define PVRSGX_TSKIP_TRAILER_WORDS_MAX	PVRSGX_TSKIP_TR_WORDS_FOR(PVRSGX_TSKIP_DRAWS_MAX)
/* the measurement ring's lines */
#define PVRSGX_TSKIP_RING_ENTRIES	8192u

/* A job's client buffers, mapped at submit */
struct pvrsgx_tskip_job {
	struct drm_gem_object *rgn_obj[PVRSGX_SGX544_MAX_CORES];
	struct iosys_map rgn_map[PVRSGX_SGX544_MAX_CORES];
	u64 rgn_off[PVRSGX_SGX544_MAX_CORES];
	u32 rgn_bytes;
	/* the closing kick's stream to its BO's end, where the trailer follows the end word */
	struct drm_gem_object *tr_obj;
	struct iosys_map tr_map;
	u64 tr_off;
	u32 tr_bytes;
	/* the walk, queued off the job path (tskip_walk_work), with what it reads kept here */
	struct work_struct work;
	struct pvrsgx_pb *pb;	/* a reference: the window stays mapped */
	const u8 *win;
	u32 win_va, win_bytes, pb_base, tiles_x, tiles_y, entries, ncores, scene;
	u64 vm_key;
};

static struct {
	u32 scenes;
	/* the captures: records back to back */
	u8 *cap;
	size_t cap_used, cap_size;
	u32 cap_taken;
	/* the measurement */
	struct pvrsgx_tskip_line *ring;
	u32 ring_head, ring_count;
	struct pvrsgx_tskip_hist hist;
	/* the trailer read, under tskip_lock */
	u32 tr[PVRSGX_TSKIP_TRAILER_WORDS_MAX];
} tskip;

static DEFINE_MUTEX(tskip_lock);
/* the walks, in scene order, off the job path */
static struct workqueue_struct *tskip_wq;

static bool tskip_wanted(void)
{
	return READ_ONCE(pvrsgx_sgx544_tskip) || pvrsgx_sgx544_tskip_cap;
}

/*
 * The BO (referenced) and offset that hold [addr, addr + bytes) in the VM, or NULL; *avail
 * gets the bytes the mapping holds from addr on.
 */
static struct drm_gem_object *tskip_client_bo(struct pvrsgx_vm *vm, u64 addr, u64 bytes, u64 *off,
					      u64 *avail)
{
	struct drm_gem_object *obj = NULL;
	struct drm_gpuva *va;

	mutex_lock(&vm->lock);
	va = drm_gpuva_find_first(&vm->gpuvm, addr, bytes);
	if (va && va->va.addr <= addr && addr + bytes <= va->va.addr + va->va.range &&
	    va->gem.obj) {
		obj = va->gem.obj;
		*off = va->gem.offset + (addr - va->va.addr);
		*avail = va->va.addr + va->va.range - addr;
		drm_gem_object_get(obj);
	}
	mutex_unlock(&vm->lock);
	return obj;
}

static void tskip_put_map(struct drm_gem_object **obj, struct iosys_map *map)
{
	if (!*obj)
		return;
	if (!iosys_map_is_null(map))
		drm_gem_vunmap(*obj, map);
	drm_gem_object_put(*obj);
	*obj = NULL;
	iosys_map_clear(map);
}

static int tskip_map(struct pvrsgx_vm *vm, u64 addr, u64 bytes, struct drm_gem_object **obj,
		     struct iosys_map *map, u64 *off, u64 *avail)
{
	int err;

	*obj = tskip_client_bo(vm, addr, bytes, off, avail);
	if (!*obj)
		return -EINVAL;
	err = drm_gem_vmap(*obj, map);
	if (err) {
		drm_gem_object_put(*obj);
		*obj = NULL;
	}
	return err;
}

int pvrsgx_tskip_job_init(struct pvrsgx_job *job)
{
	const struct pvrsgx_sgx544_ta_scene *s = &job->transfer.scene;
	struct pvrsgx_vm *vm = job->ctx->vm;
	struct pvrsgx_tskip_job *tj;
	u64 avail;
	int err = 0;

	if (!tskip_wanted() || !job->transfer.ta || !s->nkicks)
		return 0;
	tj = kzalloc_obj(*tj, GFP_KERNEL);
	if (!tj)
		return -ENOMEM;
	tj->rgn_bytes = s->tiling.entries * PVRSGX_SGX544_REGION_ENTRY_BYTES;
	for (u32 c = 0; c < s->ncores && !err; c++)
		err = tskip_map(vm, s->region_headers[c], tj->rgn_bytes, &tj->rgn_obj[c],
				&tj->rgn_map[c], &tj->rgn_off[c], &avail);
	/* the trailer: past the closing kick's stream (its terminate frame and end word) */
	if (!err && !tskip_map(vm, s->kick[s->nkicks - 1].vdm, sizeof(u32), &tj->tr_obj,
			       &tj->tr_map, &tj->tr_off, &avail))
		tj->tr_bytes = min_t(u64, avail,
				     (PVRSGX_TSKIP_TRAILER_SEARCH_WORDS +
				      PVRSGX_TSKIP_TRAILER_WORDS_MAX) * sizeof(u32));
	job->transfer.ta->tskip = tj;
	if (err)
		pvrsgx_tskip_job_fini(job);
	/* a measurement that can't map its buffers measures nothing; the render goes on */
	return 0;
}

void pvrsgx_tskip_job_fini(struct pvrsgx_job *job)
{
	struct pvrsgx_tskip_job *tj = job->transfer.ta ? job->transfer.ta->tskip : NULL;

	if (!tj)
		return;
	for (u32 c = 0; c < PVRSGX_SGX544_MAX_CORES; c++)
		tskip_put_map(&tj->rgn_obj[c], &tj->rgn_map[c]);
	tskip_put_map(&tj->tr_obj, &tj->tr_map);
	kfree(tj);
	job->transfer.ta->tskip = NULL;
}

/* The trailer's words into @w (at most @max), or 0 when there is none */
static u32 tskip_trailer(struct pvrsgx_tskip_job *tj, u32 *w, u32 max)
{
	u32 n = tj->tr_bytes / sizeof(u32), words;

	if (!tj->tr_obj || n < PVRSGX_TSKIP_TR_HEADER_WORDS)
		return 0;
	n = min(n, max + PVRSGX_TSKIP_TRAILER_SEARCH_WORDS);
	for (u32 i = 0; i + PVRSGX_TSKIP_TR_HEADER_WORDS <= n &&
	     i < PVRSGX_TSKIP_TRAILER_SEARCH_WORDS; i++) {
		u32 m[2];

		iosys_map_memcpy_from(m, &tj->tr_map, tj->tr_off + i * sizeof(u32), sizeof(m));
		if (m[0] != PVRSGX_TSKIP_MAGIC0_RAW || m[1] != PVRSGX_TSKIP_MAGIC1_RAW)
			continue;
		iosys_map_memcpy_from(&words, &tj->tr_map,
				      tj->tr_off + (i + PVRSGX_TSKIP_TR_WORDS) * sizeof(u32),
				      sizeof(words));
		if (words < PVRSGX_TSKIP_TR_HEADER_WORDS || words > max || i + words > n)
			return 0;
		iosys_map_memcpy_from(w, &tj->tr_map, tj->tr_off + i * sizeof(u32),
				      words * sizeof(u32));
		return words;
	}
	return 0;
}

/*
 * The PB pages of the scene's half, from its first, as a CPU pointer, device address and
 * the bytes there are.
 */
static const u8 *tskip_pb_window(const struct pvrsgx_ta_ctx *ta, u32 *va, u32 *bytes)
{
	struct pvrsgx_pb *pb = ta->pb;
	u32 pages = pb->last - pb->first + 1, first = 0;

	if (pb->halves) {
		pages /= PVRSGX_PB_HALVES;
		first = (ta->half % PVRSGX_PB_HALVES) * pages;
	}
	*va = kobj_va(pb->buf) + first * PAGE_SIZE;
	*bytes = pages * PAGE_SIZE;
	return (const u8 *)kobj_cpu(pb->buf) + (size_t)first * PAGE_SIZE;
}

static void tskip_capture(struct pvrsgx_job *job, struct pvrsgx_tskip_job *tj, u32 scene)
{
	const struct pvrsgx_sgx544_ta_scene *s = &job->transfer.scene;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;
	u32 tail_bytes = ta->tail_core_bytes * s->ncores, win_va, win_bytes, *h;
	u32 *tr = tskip.tr, tr_words;
	const u8 *win = tskip_pb_window(ta, &win_va, &win_bytes);
	size_t rec, max_rec;
	u8 *p;
	u64 t0;

	win_bytes = min_t(u32, win_bytes, pvrsgx_sgx544_tskip_cap_pages * PAGE_SIZE);
	tr_words = tskip_trailer(tj, tr, ARRAY_SIZE(tskip.tr));
	rec = PVRSGX_TSKIP_CAP_HEADER_WORDS * sizeof(u32) + s->ncores * tj->rgn_bytes + tail_bytes +
	      tr_words * sizeof(u32) + win_bytes;
	if (!tskip.cap) {
		/* room for every capture at the largest size this one has */
		u32 n = min(pvrsgx_sgx544_tskip_cap, PVRSGX_TSKIP_CAP_SCENES_MAX);

		max_rec = PVRSGX_TSKIP_CAP_HEADER_WORDS * sizeof(u32) +
			  PVRSGX_SGX544_MAX_CORES * tj->rgn_bytes + tail_bytes +
			  sizeof(tskip.tr) + (size_t)pvrsgx_sgx544_tskip_cap_pages * PAGE_SIZE;
		tskip.cap = vzalloc(n * max_rec);
		tskip.cap_size = tskip.cap ? n * max_rec : 0;
	}
	if (!tskip.cap || tskip.cap_used + rec > tskip.cap_size)
		return;
	p = tskip.cap + tskip.cap_used;
	h = (u32 *)p;
	memset(h, 0, PVRSGX_TSKIP_CAP_HEADER_WORDS * sizeof(u32));
	h[PVRSGX_TSKIP_CAP_MAGIC] = PVRSGX_TSKIP_CAP_MAGIC_RAW;
	h[PVRSGX_TSKIP_CAP_VERSION] = PVRSGX_TSKIP_CAP_VERSION_VAL;
	h[PVRSGX_TSKIP_CAP_BYTES] = rec;
	h[PVRSGX_TSKIP_CAP_SCENE] = scene;
	h[PVRSGX_TSKIP_CAP_TILES_X] = FIELD_GET(SGX544_TA_REGION_BOUND_X_MASK, s->region_bound) + 1;
	h[PVRSGX_TSKIP_CAP_TILES_Y] = FIELD_GET(SGX544_TA_REGION_BOUND_Y_MASK, s->region_bound) + 1;
	h[PVRSGX_TSKIP_CAP_GRID] = s->tiling.grid;
	h[PVRSGX_TSKIP_CAP_MT_X] = s->tiling.mt_x;
	h[PVRSGX_TSKIP_CAP_MT_Y] = s->tiling.mt_y;
	h[PVRSGX_TSKIP_CAP_ENTRIES] = s->tiling.entries;
	h[PVRSGX_TSKIP_CAP_NCORES] = s->ncores;
	h[PVRSGX_TSKIP_CAP_RGN0] = s->region_headers[0];
	h[PVRSGX_TSKIP_CAP_RGN1] = s->ncores > 1 ? s->region_headers[1] : 0;
	h[PVRSGX_TSKIP_CAP_PB_BASE] = ta->pb->base;
	h[PVRSGX_TSKIP_CAP_PB_VA] = kobj_va(ta->pb->buf);
	h[PVRSGX_TSKIP_CAP_PB_HALF] = ta->half;
	h[PVRSGX_TSKIP_CAP_PB_WINDOW_VA] = win_va;
	h[PVRSGX_TSKIP_CAP_PB_BYTES] = win_bytes;
	h[PVRSGX_TSKIP_CAP_TAIL_VA] = kobj_va(ta->tail);
	h[PVRSGX_TSKIP_CAP_TAIL_CORE_BYTES] = ta->tail_core_bytes;
	h[PVRSGX_TSKIP_CAP_TRAILER_WORDS] = tr_words;
	h[PVRSGX_TSKIP_CAP_BG_BLOCK] = (u32)job->transfer.xfer.base.bg_block_addr;
	h[PVRSGX_TSKIP_CAP_BG_COPY] = ta->bg ? kobj_va(ta->bg) : 0;
	p += PVRSGX_TSKIP_CAP_HEADER_WORDS * sizeof(u32);
	t0 = ktime_get_ns();
	for (u32 c = 0; c < s->ncores; c++) {
		iosys_map_memcpy_from(p, &tj->rgn_map[c], tj->rgn_off[c], tj->rgn_bytes);
		p += tj->rgn_bytes;
	}
	h[PVRSGX_TSKIP_CAP_RGN_NS] = ktime_get_ns() - t0;
	t0 = ktime_get_ns();
	memcpy(p, kobj_cpu(ta->tail), tail_bytes);
	p += tail_bytes;
	h[PVRSGX_TSKIP_CAP_TAIL_NS] = ktime_get_ns() - t0;
	memcpy(p, tr, tr_words * sizeof(u32));
	p += tr_words * sizeof(u32);
	t0 = ktime_get_ns();
	memcpy(p, win, win_bytes);
	h[PVRSGX_TSKIP_CAP_PB_NS] = ktime_get_ns() - t0;
	tskip.cap_used += rec;
	tskip.cap_taken++;
}

static void tskip_job_free(struct pvrsgx_tskip_job *tj)
{
	for (u32 c = 0; c < PVRSGX_SGX544_MAX_CORES; c++)
		tskip_put_map(&tj->rgn_obj[c], &tj->rgn_map[c]);
	tskip_put_map(&tj->tr_obj, &tj->tr_map);
	pvrsgx_pb_put(tj->pb);
	kfree(tj);
}

/* The walk and its line (pvrsgx_tskip_walk.h), under tskip_lock */
static void tskip_measure(struct pvrsgx_tskip_job *tj)
{
	struct pvrsgx_tskip_line *l;
	struct pvrsgx_tskip_scene ws = {};
	u32 *tr = tskip.tr;
	u64 t0 = ktime_get_ns(), t1;

	if (!tskip.ring) {
		tskip.ring = vzalloc(PVRSGX_TSKIP_RING_ENTRIES * sizeof(*tskip.ring));
		if (!tskip.ring)
			return;
	}
	l = &tskip.ring[tskip.ring_head];
	memset(l, 0, sizeof(*l));
	ws.trailer = tr;
	ws.trailer_words = tskip_trailer(tj, tr, ARRAY_SIZE(tskip.tr));
	ws.tiles_x = tj->tiles_x;
	ws.tiles_y = tj->tiles_y;
	ws.entries = tj->entries;
	ws.ncores = tj->ncores;
	ws.pb_base = tj->pb_base;
	ws.pb = tj->win;
	ws.pb_va = tj->win_va;
	ws.pb_bytes = tj->win_bytes;
	ws.vm_key = tj->vm_key;
	ws.marker_search = READ_ONCE(pvrsgx_sgx544_tskip_mark);
	for (u32 c = 0; c < tj->ncores; c++) {
		ws.rgn_map[c].map = tj->rgn_map[c];
		ws.rgn_off[c] = tj->rgn_off[c];
	}
	/* render scenes begun since this one's TA stage: from 2 on, its PB half may be reused */
	l->late = tskip.scenes - tj->scene;
	t1 = pvrsgx_tskip_walk(&ws, &tskip.hist, l);
	l->scene = tj->scene;
	l->walk_ns = t1 - t0;
	l->total_ns = ktime_get_ns() - t0;
	tskip.ring_head = (tskip.ring_head + 1) % PVRSGX_TSKIP_RING_ENTRIES;
	tskip.ring_count = min(tskip.ring_count + 1, PVRSGX_TSKIP_RING_ENTRIES);
}

static void tskip_walk_work(struct work_struct *work)
{
	struct pvrsgx_tskip_job *tj = container_of(work, struct pvrsgx_tskip_job, work);

	mutex_lock(&tskip_lock);
	tskip_measure(tj);
	mutex_unlock(&tskip_lock);
	tskip_job_free(tj);
}

/*
 * After the TA stage, once the 3D stage is kicked or queued and run_job holds nothing: the
 * capture, when asked for, here; the walk queued to tskip_wq, which takes the job's buffers
 * over (references to its BOs and the PB), so it never holds up the job path. The walk reads
 * only; the 3D only reads the TA's output too.
 */
void pvrsgx_tskip_after_ta(struct pvrsgx_job *job)
{
	const struct pvrsgx_sgx544_ta_scene *s = &job->transfer.scene;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;
	struct pvrsgx_tskip_job *tj = ta ? ta->tskip : NULL;
	u32 scene;

	if (!tj)
		return;
	mutex_lock(&tskip_lock);
	scene = ++tskip.scenes;
	if (pvrsgx_sgx544_tskip_cap && scene > pvrsgx_sgx544_tskip_cap_skip &&
	    tskip.cap_taken < min(pvrsgx_sgx544_tskip_cap, PVRSGX_TSKIP_CAP_SCENES_MAX))
		tskip_capture(job, tj, scene);
	mutex_unlock(&tskip_lock);
	if (!READ_ONCE(pvrsgx_sgx544_tskip) || !tskip_wq)
		return;
	tj->scene = scene;
	tj->tiles_x = FIELD_GET(SGX544_TA_REGION_BOUND_X_MASK, s->region_bound) + 1;
	tj->tiles_y = FIELD_GET(SGX544_TA_REGION_BOUND_Y_MASK, s->region_bound) + 1;
	tj->entries = s->tiling.entries;
	tj->ncores = s->ncores;
	tj->pb_base = ta->pb->base;
	tj->win = tskip_pb_window(ta, &tj->win_va, &tj->win_bytes);
	tj->vm_key = (uintptr_t)job->ctx->vm;
	kref_get(&ta->pb->ref);
	tj->pb = ta->pb;
	ta->tskip = NULL;
	INIT_WORK(&tj->work, tskip_walk_work);
	queue_work(tskip_wq, &tj->work);
}

static ssize_t tskip_cap_read(struct file *f, char __user *buf, size_t len, loff_t *pos)
{
	ssize_t n;

	mutex_lock(&tskip_lock);
	n = simple_read_from_buffer(buf, len, pos, tskip.cap, tskip.cap ? tskip.cap_used : 0);
	mutex_unlock(&tskip_lock);
	return n;
}

static const struct file_operations tskip_cap_fops = {
	.owner = THIS_MODULE,
	.read = tskip_cap_read,
	.llseek = default_llseek,
};

static int tskip_show(struct seq_file *m, void *unused)
{
	char line[PVRSGX_TSKIP_LINE_CHARS];

	mutex_lock(&tskip_lock);
	seq_printf(m, "# pvrsgx tile-skip measurement: %u of %u scenes (sgx544_tskip=%u)\n",
		   tskip.ring_count, tskip.scenes, READ_ONCE(pvrsgx_sgx544_tskip));
	seq_puts(m, "# " PVRSGX_TSKIP_LINE_HEADER "\n");
	for (u32 i = 0; i < tskip.ring_count; i++) {
		u32 k = (tskip.ring_head + PVRSGX_TSKIP_RING_ENTRIES - tskip.ring_count + i) %
			PVRSGX_TSKIP_RING_ENTRIES;
		const struct pvrsgx_tskip_line *l = &tskip.ring[k];

		pvrsgx_tskip_line_print(line, sizeof(line), l);
		seq_printf(m, "%s\n", line);
	}
	mutex_unlock(&tskip_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tskip);

void pvrsgx_tskip_debugfs_init(struct pvrsgx_device *sdev, struct dentry *root)
{
	debugfs_create_file("pvrsgx_tskip_capture", 0400, root, sdev, &tskip_cap_fops);
	debugfs_create_file("pvrsgx_tskip", 0400, root, sdev, &tskip_fops);
	if (!tskip_wq)
		tskip_wq = alloc_ordered_workqueue("powervr_sgx_tskip", 0);
}

void pvrsgx_tskip_flush(void)
{
	if (tskip_wq)
		flush_workqueue(tskip_wq);
}

void pvrsgx_tskip_fini(void)
{
	if (tskip_wq) {
		destroy_workqueue(tskip_wq);
		tskip_wq = NULL;
	}
	vfree(tskip.cap);
	vfree(tskip.ring);
	pvrsgx_tskip_hist_free(&tskip.hist);
	memset(&tskip, 0, sizeof(tskip));
}
