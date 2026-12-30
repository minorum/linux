// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * Kernel-owned objects at device-wide addresses: render contexts' and RT
 * datasets' firmware structures, parameter buffers, free lists, region headers.
 * The 3D parameters range (PB, free list, scratch, background block) is per VM
 * instead: the DPM numbers PB pages from the heap base, so a second context's PB
 * at a higher device-wide address hangs the GPU.
 *
 * Releasing one does not free it at once: a render already handed to the
 * microkernel may still read it. Released objects are freed once every render
 * submitted before the release has completed. A PB descriptor waits for the
 * next restart instead: the microkernel remembers the last PB's address to
 * skip reloading its free list, so a new PB at a freed one's address must not
 * appear while it runs.
 *
 * Unmapping is not the end either: the BIF may hold a translation of the
 * object's pages until it is invalidated, and the microkernel invalidates only
 * for the cache control word of a command it takes, before it moves the read
 * offset on. So a reaped object is unmapped, the invalidate is queued for the
 * next command, and its pages and address are freed once the kernel CCB has
 * consumed that command. A hardware unit's late write then faults instead of
 * landing in a page the kernel has handed out again.
 */

#include <drm/drm_print.h>

#include <linux/mm.h>
#include <linux/seq_buf.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "pvrsgx_ccb.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_vm.h"

struct krange {
	u32 start, end, pte;
};

/* Each range in the core's layout (pvrsgx_core.c). */
static struct krange krange(const struct pvrsgx_device *sdev, enum pvrsgx_krange r)
{
	const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);

	switch (r) {
	case PVRSGX_KRANGE_KDATA:	/* past the firmware's own arenas (pvrsgx_fw.c) */
		/* The same EDM-protection rule as the firmware's data arena. */
		return (struct krange){ h->kernel_data.base + 0x10000, h->kernel_data.end,
					SGX_MMU_PTE_CACHECONSISTENT |
					(pvrsgx_data_edmprotect(sdev->family) ?
					 SGX_MMU_PTE_EDMPROTECT : 0) };
	case PVRSGX_KRANGE_KCODE:
		return (struct krange){ h->kernel_code.base + 0x10000, h->kernel_code.end,
					SGX_MMU_PTE_CACHECONSISTENT };
	case PVRSGX_KRANGE_SYNC:
		return (struct krange){ h->sync.base, h->sync.end, SGX_MMU_PTE_CACHECONSISTENT };
	case PVRSGX_KRANGE_3DPARAMS:
		return (struct krange){ h->params_3d.base, h->params_3d.end, 0 };
	case PVRSGX_KRANGE_TADATA:
	default:
		return (struct krange){ h->ta_data.base, h->ta_data.end, 0 };
	}
}

int pvrsgx_kobj_init(struct pvrsgx_device *sdev)
{
	mutex_init(&sdev->kobj_lock);
	mutex_init(&sdev->reap_lock);
	INIT_LIST_HEAD(&sdev->graveyard);
	INIT_LIST_HEAD(&sdev->kobj_unmapped);
	/* The VMs the kernel objects map into, listed for the unload's report. */
	spin_lock_init(&sdev->vm_list_lock);
	INIT_LIST_HEAD(&sdev->vm_list);
	for (int r = 0; r < PVRSGX_KRANGE_COUNT; r++) {
		struct krange kr = krange(sdev, r);

		drm_mm_init(&sdev->krange[r], kr.start, kr.end - kr.start);
	}
	return 0;
}

struct pvrsgx_kobj *pvrsgx_kobj_create(struct pvrsgx_device *sdev, enum pvrsgx_krange range,
				       u32 size, u32 min_addr, struct pvrsgx_vm *vm)
{
	struct pvrsgx_kobj *o;
	struct krange kr = krange(sdev, range);
	u32 start = max(min_addr, kr.start);
	/* A 3D-params object without a VM is the device's: the PB (pvrsgx_render.c). */
	bool per_vm = range == PVRSGX_KRANGE_3DPARAMS && vm;
	int err;

	/* Clients' ioctls create these: charge them to the caller. */
	o = kzalloc_obj(*o, GFP_KERNEL_ACCOUNT);
	if (!o)
		return ERR_PTR(-ENOMEM);
	/* Empty until released: the unload's report tells a live one by it. */
	INIT_LIST_HEAD(&o->grave);
	o->range = range;
	o->creator = _RET_IP_;
	o->mm = per_vm ? &vm->params : &sdev->krange[range];
	mutex_lock(&sdev->kobj_lock);
	err = drm_mm_insert_node_in_range(o->mm, &o->node, PAGE_ALIGN(size), PAGE_SIZE,
					  0, start, kr.end, DRM_MM_INSERT_LOW);
	if (!err && !per_vm)
		sdev->krange_top[range] = max_t(u32, sdev->krange_top[range],
						o->node.start + o->node.size);
	mutex_unlock(&sdev->kobj_lock);
	if (err)
		goto err_free;

	if (per_vm)
		o->km.mmu = vm->mmu;
	err = pvrsgx_kmem_alloc(sdev, &o->km, o->node.start, size, kr.pte,
				__GFP_ACCOUNT);
	if (err)
		goto err_node;

	if (vm && !per_vm) {
		err = pvrsgx_mmu_map_pages(vm->mmu, o->node.start, o->km.pages, o->km.npages, 0);
		if (err)
			goto err_kmem;
	}
	if (vm) {
		o->vm = pvrsgx_vm_get(vm);
		atomic_inc(&vm->kobjs);
	}
	mutex_lock(&sdev->ccb_lock);
	sdev->fw.cache_control |= PVRSGX_CC_INVAL_BIF_PT | PVRSGX_CC_INVAL_BIF_PD;
	mutex_unlock(&sdev->ccb_lock);
	return o;

err_kmem:
	pvrsgx_kmem_free(sdev, &o->km);
err_node:
	mutex_lock(&sdev->kobj_lock);
	drm_mm_remove_node(&o->node);
	mutex_unlock(&sdev->kobj_lock);
err_free:
	kfree(o);
	return ERR_PTR(err);
}

/* Remember it for a fault's dump: a fault in it after this is a late use. */
static void kobj_gone(struct pvrsgx_device *sdev, struct pvrsgx_kobj *o)
{
	struct pvrsgx_kobj_gone *g;

	mutex_lock(&sdev->kobj_lock);
	g = &sdev->kobj_gone[sdev->kobj_gone_next++ % ARRAY_SIZE(sdev->kobj_gone)];
	*g = (struct pvrsgx_kobj_gone){
		.start = kobj_va(o), .size = o->km.size, .creator = o->creator,
		.ccb_issued = READ_ONCE(sdev->ccb_issued), .range = o->range,
		.transfer = o->transfer,
	};
	mutex_unlock(&sdev->kobj_lock);
}

static void kobj_unmap(struct pvrsgx_kobj *o)
{
	struct pvrsgx_vm *vm = o->vm;

	if (vm && o->km.mmu != vm->mmu)
		pvrsgx_mmu_unmap(vm->mmu, kobj_va(o), o->km.size);
	pvrsgx_mmu_unmap(o->km.mmu, o->km.dev_addr, o->km.size);
}

/* An unmapped object, after the invalidate: nothing can reach it now. */
static void kobj_free(struct pvrsgx_device *sdev, struct pvrsgx_kobj *o)
{
	struct pvrsgx_vm *vm = o->vm;

	pvrsgx_kmem_release(sdev, &o->km);
	mutex_lock(&sdev->kobj_lock);
	drm_mm_remove_node(&o->node);
	mutex_unlock(&sdev->kobj_lock);
	kfree(o);
	/* Last: the node may belong to the VM's own allocator. */
	if (vm)
		atomic_dec(&vm->kobjs);
	pvrsgx_vm_put(vm);
}

/*
 * An object no command has named: the GPU never walked to it, so it goes now,
 * without the graveyard's wait for a render and an invalidate.
 */
void pvrsgx_kobj_free_unused(struct pvrsgx_device *sdev, struct pvrsgx_kobj **o)
{
	if (IS_ERR_OR_NULL(*o) || WARN_ON((*o)->pack))
		return;
	kobj_gone(sdev, *o);
	kobj_unmap(*o);
	kobj_free(sdev, *o);
	*o = NULL;
}

void pvrsgx_kobj_release(struct pvrsgx_device *sdev, struct pvrsgx_kobj *o)
{
	if (IS_ERR_OR_NULL(o) || WARN_ON(o->pack))
		return;
	mutex_lock(&sdev->kobj_lock);
	o->grave_seq = o->transfer ? sdev->transfers_submitted : sdev->renders_submitted;
	o->grave_restarts = READ_ONCE(sdev->restarts);
	list_add_tail(&o->grave, &sdev->graveyard);
	mutex_unlock(&sdev->kobj_lock);
	/*
	 * No render will finish to free it (unbind, or a device lost): free it
	 * now. Once the device's release has drained its queues, the release's
	 * own kobj_fini() does it.
	 */
	if (READ_ONCE(sdev->lost) && sdev->free_wq)
		queue_work(sdev->free_wq, &sdev->reap_work);
}

/*
 * Unmap what was released before a render that has now finished, and free
 * what was unmapped before a command the microkernel has since taken.
 * renders_done U64_MAX (unbind, the GPU stopped) frees everything at once.
 */
void pvrsgx_kobj_reap(struct pvrsgx_device *sdev, u64 renders_done, u64 transfers_done)
{
	struct pvrsgx_kobj *o, *tmp;
	bool all = renders_done == U64_MAX;
	u32 restarts = READ_ONCE(sdev->restarts);
	u64 seq = 0, consumed;
	LIST_HEAD(dead);

	/*
	 * Between the two kobj_lock sections @dead is ours alone: a full reap
	 * running then would miss it, and what it holds would wait for a command
	 * that never comes, keeping its VM and so the DRM device past unbind.
	 */
	mutex_lock(&sdev->reap_lock);
	mutex_lock(&sdev->kobj_lock);
	list_for_each_entry_safe(o, tmp, &sdev->graveyard, grave) {
		/* A restart forgets everything the old run pointed at. */
		if (all || o->grave_restarts != restarts ||
		    (o->grave_seq < (o->transfer ? transfers_done : renders_done) &&
		     !o->until_restart))
			list_move_tail(&o->grave, &dead);
	}
	mutex_unlock(&sdev->kobj_lock);

	if (!list_empty(&dead)) {
		list_for_each_entry(o, &dead, grave) {
			kobj_gone(sdev, o);
			kobj_unmap(o);
		}
		/* The next command carries the invalidate. */
		mutex_lock(&sdev->ccb_lock);
		sdev->fw.cache_control |= PVRSGX_CC_INVAL_BIF_PT | PVRSGX_CC_INVAL_BIF_PD;
		seq = sdev->ccb_issued + 1;
		mutex_unlock(&sdev->ccb_lock);
	}

	mutex_lock(&sdev->kobj_lock);
	list_for_each_entry(o, &dead, grave)
		o->flush_seq = seq;
	list_splice_tail_init(&dead, &sdev->kobj_unmapped);
	/*
	 * After a restart the ring starts over empty, so everything sent before it
	 * counts as consumed: the GPU was reset, and the first command after the
	 * microkernel's start carries an invalidate of its own.
	 */
	consumed = all ? U64_MAX : pvrsgx_ccb_consumed(sdev);
	list_for_each_entry_safe(o, tmp, &sdev->kobj_unmapped, grave) {
		if (o->flush_seq <= consumed)
			list_move_tail(&o->grave, &dead);
	}
	mutex_unlock(&sdev->kobj_lock);
	list_for_each_entry_safe(o, tmp, &dead, grave)
		kobj_free(sdev, o);
	mutex_unlock(&sdev->reap_lock);
}

void pvrsgx_kobj_fini(struct pvrsgx_device *sdev)
{
	/*
	 * Freeing can release more: a VM's last object frees the VM, which
	 * drops its PB reference, and the PB's objects join the graveyard.
	 */
	for (;;) {
		bool empty;

		mutex_lock(&sdev->kobj_lock);
		empty = list_empty(&sdev->graveyard) && list_empty(&sdev->kobj_unmapped);
		mutex_unlock(&sdev->kobj_lock);
		if (empty)
			break;
		pvrsgx_kobj_reap(sdev, U64_MAX, U64_MAX);
	}
	for (int r = 0; r < PVRSGX_KRANGE_COUNT; r++)
		drm_mm_takedown(&sdev->krange[r]);
	mutex_destroy(&sdev->reap_lock);
	mutex_destroy(&sdev->kobj_lock);
}

/* The unload's report names at most this many kernel objects that hold a VM. */
#define PVRSGX_KOBJ_REPORT_MAX		32

static const char *kobj_state(struct pvrsgx_device *sdev, struct pvrsgx_kobj *o)
{
	struct pvrsgx_kobj *u;

	if (list_empty(&o->grave))
		return "live";
	list_for_each_entry(u, &sdev->kobj_unmapped, grave)
		if (u == o)
			return "unmapped";
	return "graveyard";
}

/*
 * For the unload's report: every kernel object at a device-wide address that
 * still holds a VM, and so the DRM device, with the function that made it.
 * "live" was never released: its owner (a context, dataset or job) leaked.
 * Never waits for the lock.
 */
void pvrsgx_kobj_report(struct pvrsgx_device *sdev)
{
	struct pvrsgx_kobj_counts c;
	u32 n = 0;

	if (pvrsgx_kobj_pending(sdev, &c))
		drm_warn(&sdev->base, "kobjs: graveyard %u, unmapped %u (restarts %u, renders %llu/%llu, transfers %llu/%llu)\n",
			 c.graveyard, c.unmapped, READ_ONCE(sdev->restarts),
			 sdev->renders_done, sdev->renders_submitted,
			 sdev->transfers_done, sdev->transfers_submitted);
	if (!mutex_trylock(&sdev->kobj_lock)) {
		drm_warn(&sdev->base, "kobjs: lock busy, not listed\n");
		return;
	}
	for (int r = 0; r < PVRSGX_KRANGE_COUNT; r++) {
		struct drm_mm_node *node;

		drm_mm_for_each_node(node, &sdev->krange[r]) {
			struct pvrsgx_kobj *o = container_of(node, struct pvrsgx_kobj, node);

			if (!o->vm || n++ >= PVRSGX_KOBJ_REPORT_MAX)
				continue;
			drm_warn(&sdev->base, "kobj 0x%08llx +0x%llx from %ps holds vm %p: %s (seq %llu flush %llu restarts %u%s)\n",
				 node->start, node->size, (void *)o->caller, o->vm,
				 kobj_state(sdev, o), o->grave_seq, o->flush_seq,
				 o->grave_restarts, o->transfer ? ", transfer" : "");
		}
	}
	mutex_unlock(&sdev->kobj_lock);
	if (n > PVRSGX_KOBJ_REPORT_MAX)
		drm_warn(&sdev->base, "kobjs: %u more holding a VM not listed\n",
			 n - PVRSGX_KOBJ_REPORT_MAX);
}

/* For status dumps: what waits to be freed. Never sleeps: false if busy. */
bool pvrsgx_kobj_pending(struct pvrsgx_device *sdev, struct pvrsgx_kobj_counts *c)
{
	struct pvrsgx_kobj *o;

	if (!mutex_trylock(&sdev->kobj_lock))
		return false;
	memset(c, 0, sizeof(*c));
	list_for_each_entry(o, &sdev->graveyard, grave) {
		c->graveyard++;
		c->graveyard_pages += o->km.npages;
	}
	list_for_each_entry(o, &sdev->kobj_unmapped, grave) {
		c->unmapped++;
		c->unmapped_pages += o->km.npages;
	}
	mutex_unlock(&sdev->kobj_lock);
	return true;
}

/*
 * For a fault's dump: the range addr is in and how far its objects have
 * reached, the live kernel object at addr, and the unmapped ones that held
 * it, newest first. Never sleeps: nothing if busy.
 */
void pvrsgx_kobj_dump_owner(struct seq_buf *sb, struct pvrsgx_device *sdev, u32 addr)
{
	unsigned int n = ARRAY_SIZE(sdev->kobj_gone);
	struct drm_mm_node *node;

	if (!mutex_trylock(&sdev->kobj_lock)) {
		seq_buf_puts(sb, "  kernel objects: busy\n");
		return;
	}
	for (int r = 0; r < PVRSGX_KRANGE_COUNT; r++) {
		struct krange kr = krange(sdev, r);

		if (addr >= kr.start && addr < kr.end)
			seq_buf_printf(sb, "  range %d: 0x%08x-0x%08x, objects up to 0x%08x\n", r,
				       kr.start, kr.end, sdev->krange_top[r]);
		drm_mm_for_each_node(node, &sdev->krange[r]) {
			struct pvrsgx_kobj *o = container_of(node, struct pvrsgx_kobj, node);

			if (addr - node->start < node->size)
				seq_buf_printf(sb, "  live: 0x%08llx+0x%llx range %d%s by %ps\n",
					       node->start, node->size, r,
					       o->transfer ? " transfer" : "", (void *)o->creator);
		}
	}
	for (unsigned int i = 1; i <= min(sdev->kobj_gone_next, n); i++) {
		const struct pvrsgx_kobj_gone *g =
			&sdev->kobj_gone[(sdev->kobj_gone_next - i) % n];

		if (addr - g->start < g->size)
			seq_buf_printf(sb, "  gone: 0x%08x+0x%x range %u%s by %ps, ccb %llu\n",
				       g->start, g->size, g->range,
				       g->transfer ? " transfer" : "", (void *)g->creator,
				       g->ccb_issued);
	}
	mutex_unlock(&sdev->kobj_lock);
}

void pvrsgx_kobj_drop(struct pvrsgx_device *sdev, struct pvrsgx_kobj **o)
{
	pvrsgx_kobj_release(sdev, *o);
	*o = NULL;
}

/* Dropped if a command may have named it, freed now if none did. */
void pvrsgx_kobj_drop_sent(struct pvrsgx_device *sdev, struct pvrsgx_kobj **o, bool sent)
{
	if (sent)
		pvrsgx_kobj_drop(sdev, o);
	else
		pvrsgx_kobj_free_unused(sdev, o);
}

/* A kernel object into *dst, which stays NULL on failure. */
int pvrsgx_kobj_new(struct pvrsgx_device *sdev, struct pvrsgx_kobj **dst,
		    enum pvrsgx_krange range, u32 size, u32 min, struct pvrsgx_vm *vm)
{
	struct pvrsgx_kobj *o = pvrsgx_kobj_create(sdev, range, size, min, vm);

	if (IS_ERR(o))
		return PTR_ERR(o);
	o->caller = _RET_IP_;
	o->creator = _RET_IP_;
	*dst = o;
	return 0;
}

/*
 * For debugfs fwmap: every kernel object at a device-wide address (the 3D
 * parameters range's per-VM objects are in their VMs), with the function that
 * made it.
 */
void pvrsgx_kobj_show(struct pvrsgx_device *sdev, struct seq_file *m)
{
	static const char *const names[PVRSGX_KRANGE_COUNT] = {
		[PVRSGX_KRANGE_KDATA] = "kernel data", [PVRSGX_KRANGE_KCODE] = "kernel code",
		[PVRSGX_KRANGE_SYNC] = "sync", [PVRSGX_KRANGE_3DPARAMS] = "3D parameters",
		[PVRSGX_KRANGE_TADATA] = "TA data",
	};

	mutex_lock(&sdev->kobj_lock);
	for (int r = 0; r < PVRSGX_KRANGE_COUNT; r++) {
		struct drm_mm_node *n;

		drm_mm_for_each_node(n, &sdev->krange[r]) {
			struct pvrsgx_kobj *o = container_of(n, struct pvrsgx_kobj, node);

			seq_printf(m, "  0x%08llx-0x%08llx %-13s %ps%s\n", n->start, n->start +
				   n->size - 1,
				   names[r], (void *)o->caller,
				   o->grave_seq || o->flush_seq ? " (released)" : "");
		}
	}
	mutex_unlock(&sdev->kobj_lock);
}

void pvrsgx_kobj_dump(struct seq_buf *sb, const char *name, struct pvrsgx_kobj *o, u32 off,
		      u32 bytes)
{
	const u32 *w = (const u32 *)((const u8 *)kobj_cpu(o) + off);

	seq_buf_printf(sb, "%s @ 0x%08x:", name, kobj_va(o) + off);
	for (u32 i = 0; i < bytes / 4; i++)
		seq_buf_printf(sb, "%s%08x", i % 8 ? " " : "\n  ", READ_ONCE(w[i]));
	seq_buf_puts(sb, "\n");
}

