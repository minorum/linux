// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

#include <drm/drm_device.h>
#include <drm/drm_gem.h>
#include <drm/drm_prime.h>
#include <drm/drm_print.h>
#include <drm/drm_vma_manager.h>

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/pagemap.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_cache.h"
#include "pvrsgx_device.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_gem.h"

/* The GPU has 32-bit physical addresses and a 4 GiB address space. */
#define PVRSGX_BO_MAX_SIZE	SZ_1G

/* The scatterlist hands out one page at a time, so one page is cleaned at a time. */
#define PVRSGX_BO_ZERO_BATCH	1

/*
 * Clear an object's pages before a client gets it.
 *
 * A code object's contents arrive only through UPLOAD_CODE, one range at a
 * time (pvrsgx_validate.c), and it cannot be mmap'd, so a client has no way to
 * write the rest of it: every byte past the ranges it uploaded is whatever the
 * pages held from the object that had them before. A job whose program or task
 * reaches past what the client wrote then reads that (sgx544-a31.md, "Stale
 * state across jobs"). shmem zeroes its pages too; this is the clear the driver
 * owns, next to the allocation that made them.
 *
 * The clear goes through the pages' linear map, which stays cacheable on ARM
 * (pvrsgx_cache.h), so every page's lines are dirty when the clear ends and the
 * GPU, which does not snoop the CPU caches, would read the page's old contents.
 * Each page is written back and invalidated once after the clear, as
 * pvrsgx_kmem_alloc() does for the pages it allocates. Without that the zeros
 * never reach memory, and the lines' write-back lands whenever the page is
 * reclaimed, after the client has written its own code and data through the
 * write-combined mapping, which it then puts the zeros over.
 */
static int pvrsgx_bo_zero(struct device *dev, struct sg_table *sgt)
{
	struct sg_page_iter piter;
	struct page *page;
	int err;

	for_each_sg_page(sgt->sgl, &piter, sgt->orig_nents, 0) {
		page = sg_page_iter_page(&piter);
		memset(page_address(page), 0, PAGE_SIZE);
		err = pvrsgx_pages_wc(dev, &page, PVRSGX_BO_ZERO_BATCH);
		if (err)
			return err;
	}
	return 0;
}

/*
 * A contiguous object (%DRM_POWERVR_SGX_BO_CONTIGUOUS): its memory from the
 * contiguous memory area through the DMA API, zeroed there, with its caches
 * written back by the allocation. The shmem object gets that memory's pages and
 * sg table now and holds them until the free (pvrsgx_bo_contiguous_free()): the
 * pages' use count starts at one that no unpin or unmap drops, so the shmem
 * helpers never ask the object's shmem file for pages. Everything else, the
 * GPU's mapping (the sg table), the CPU's write-combined mappings and PRIME,
 * goes through the helpers as for any object. A display controller importing
 * the dma-buf sees one contiguous range.
 */
static int pvrsgx_bo_contiguous(struct drm_device *drm, struct drm_gem_shmem_object *shmem)
{
	struct pvrsgx_bo *bo = to_pvrsgx_bo(&shmem->base);
	size_t size = shmem->base.size;
	unsigned int n = size >> PAGE_SHIFT;
	struct sg_table one, *sgt;
	struct page **pages, *first;
	int err;

	bo->contig_cpu = dma_alloc_wc(drm->dev, size, &bo->contig_dma, GFP_KERNEL | __GFP_NOWARN);
	if (!bo->contig_cpu)
		return -ENOMEM;
	/* The memory's first page: one entry of the allocation's own sg table. */
	err = dma_get_sgtable(drm->dev, &one, bo->contig_cpu, bo->contig_dma, size);
	if (err)
		goto err_free;
	first = sg_page(one.sgl);
	sg_free_table(&one);

	pages = kvmalloc_array(n, sizeof(*pages), GFP_KERNEL);
	if (!pages) {
		err = -ENOMEM;
		goto err_free;
	}
	for (unsigned int i = 0; i < n; i++)
		pages[i] = first + i;

	sgt = drm_prime_pages_to_sg(drm, pages, n);
	if (IS_ERR(sgt)) {
		err = PTR_ERR(sgt);
		goto err_pages;
	}
	err = dma_map_sgtable(drm->dev, sgt, DMA_BIDIRECTIONAL, 0);
	if (err)
		goto err_sgt;

	dma_resv_lock(shmem->base.resv, NULL);
	shmem->pages = pages;
	refcount_set(&shmem->pages_use_count, 1);
	shmem->sgt = sgt;
	dma_resv_unlock(shmem->base.resv);
	return 0;

err_sgt:
	sg_free_table(sgt);
	kfree(sgt);
err_pages:
	kvfree(pages);
err_free:
	dma_free_wc(drm->dev, size, bo->contig_cpu, bo->contig_dma);
	bo->contig_cpu = NULL;
	return err;
}

/*
 * A contiguous object's memory goes back before the shmem helpers' free, which
 * then finds no pages or sg table of its own to release.
 */
static void pvrsgx_bo_contiguous_free(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);
	struct pvrsgx_bo *bo = to_pvrsgx_bo(obj);

	dma_resv_lock(obj->resv, NULL);
	/* Only the creation's use is left: every pin, vmap and mmap has gone. */
	drm_WARN_ON(obj->dev, refcount_read(&shmem->pages_use_count) != 1);
	dma_unmap_sgtable(obj->dev->dev, shmem->sgt, DMA_BIDIRECTIONAL, 0);
	sg_free_table(shmem->sgt);
	kfree(shmem->sgt);
	shmem->sgt = NULL;
	kvfree(shmem->pages);
	shmem->pages = NULL;
	refcount_set(&shmem->pages_use_count, 0);
	dma_resv_unlock(obj->resv);
	dma_free_wc(obj->dev->dev, obj->size, bo->contig_cpu, bo->contig_dma);
	bo->contig_cpu = NULL;
}

/* A code object's contents are validated: no other way to reach them. */
static struct dma_buf *pvrsgx_gem_export(struct drm_gem_object *obj, int flags)
{
	if (to_pvrsgx_bo(obj)->flags & DRM_POWERVR_SGX_BO_CODE)
		return ERR_PTR(-EPERM);
	return drm_gem_prime_export(obj, flags);
}

/* Most pages a CPU fault maps at once. */
#define PVRSGX_PREFAULT_MAX	(SZ_1M >> PAGE_SHIFT)

/*
 * The shmem helper's fault maps one page, and its write-notify takes a second
 * fault on the first write to each: about 12 us a page on a CE5300, more than
 * zeroing it. Map pages writable, and like readahead, map more after the
 * faulting one while the faults run on: a fault on the page after the last
 * one mapped doubles the pages, to 1 MB; any other maps one. A writer that
 * goes through a buffer takes a few faults per megabyte, a sparse one no more
 * mapping than before. The pages are pinned while mapped, and marked dirty
 * when they go back (pvrsgx_gem_mmap).
 */
static vm_fault_t pvrsgx_gem_fault(struct vm_fault *vmf)
{
	struct vm_area_struct *vma = vmf->vma;
	struct drm_gem_object *obj = vma->vm_private_data;
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);
	struct pvrsgx_bo *bo = to_pvrsgx_bo(obj);
	pgoff_t first = vmf->pgoff - vma->vm_pgoff, n = obj->size >> PAGE_SHIFT;
	unsigned long addr = vmf->address & PAGE_MASK;
	vm_fault_t ret = VM_FAULT_SIGBUS;
	pgoff_t i, last;

	dma_resv_lock(obj->resv, NULL);
	if (first >= n || drm_WARN_ON_ONCE(obj->dev, !shmem->pages))
		goto out;
	if (first == bo->fault_next && bo->fault_pages)
		bo->fault_pages = min_t(unsigned int, 2 * bo->fault_pages, PVRSGX_PREFAULT_MAX);
	else
		bo->fault_pages = 1;
	last = min3(n, first + bo->fault_pages,
		    first + ((vma->vm_end - addr) >> PAGE_SHIFT));
	ret = vmf_insert_pfn(vma, addr, page_to_pfn(shmem->pages[first]));
	/* The rest only while they map: an error is the faulting page's. */
	for (i = first + 1; i < last && ret == VM_FAULT_NOPAGE; i++) {
		addr += PAGE_SIZE;
		if (vmf_insert_pfn(vma, addr, page_to_pfn(shmem->pages[i])) != VM_FAULT_NOPAGE)
			break;
	}
	bo->fault_next = i;
out:
	dma_resv_unlock(obj->resv);
	return ret;
}

static void pvrsgx_gem_vm_open(struct vm_area_struct *vma)
{
	drm_gem_shmem_vm_ops.open(vma);
}

static void pvrsgx_gem_vm_close(struct vm_area_struct *vma)
{
	drm_gem_shmem_vm_ops.close(vma);
}

/* No pfn_mkwrite: without it, the mapping's pages are writable from the start. */
static const struct vm_operations_struct pvrsgx_gem_vm_ops = {
	.fault = pvrsgx_gem_fault,
	.open = pvrsgx_gem_vm_open,
	.close = pvrsgx_gem_vm_close,
};

/* Every CPU mapping, the dma-buf's included, needs ALLOW_CPU_ACCESS. */
static int pvrsgx_gem_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);
	int err;

	if (!(to_pvrsgx_bo(obj)->flags & DRM_POWERVR_SGX_BO_ALLOW_CPU_ACCESS))
		return -EINVAL;
	err = drm_gem_shmem_object_mmap(obj, vma);
	if (err || drm_gem_is_imported(obj))
		return err;
	/* Writes through it aren't tracked a page at a time: all are dirty. */
	dma_resv_lock(obj->resv, NULL);
	shmem->pages_mark_dirty_on_put = true;
	dma_resv_unlock(obj->resv);
	return 0;
}

static void pvrsgx_gem_free(struct drm_gem_object *obj)
{
	struct pvrsgx_bo *bo = to_pvrsgx_bo(obj);

	if (drm_gem_is_imported(obj) && !iosys_map_is_null(&bo->import_map))
		dma_buf_vunmap_unlocked(obj->import_attach->dmabuf, &bo->import_map);
	if (bo->contig_cpu)
		pvrsgx_bo_contiguous_free(obj);
	drm_gem_shmem_object_free(obj);
}

/*
 * For fdinfo's memory stats: resident once it has pages (an import, its
 * exporter's). Nothing is purgeable: the uAPI has no madvise. Active, the core
 * reads from the reservation, where jobs' fences are only bookkeeping.
 */
static enum drm_gem_object_status pvrsgx_gem_status(struct drm_gem_object *obj)
{
	if (drm_gem_is_imported(obj) || READ_ONCE(to_drm_gem_shmem_obj(obj)->pages))
		return DRM_GEM_OBJECT_RESIDENT;
	return 0;
}

static size_t pvrsgx_gem_rss(struct drm_gem_object *obj)
{
	return pvrsgx_gem_status(obj) & DRM_GEM_OBJECT_RESIDENT ? obj->size : 0;
}

static const struct drm_gem_object_funcs pvrsgx_gem_funcs = {
	.free = pvrsgx_gem_free,
	.export = pvrsgx_gem_export,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = pvrsgx_gem_mmap,
	.status = pvrsgx_gem_status,
	.rss = pvrsgx_gem_rss,
	.vm_ops = &pvrsgx_gem_vm_ops,
};

/*
 * A pooled object (the bo_pool_mb parameter, x86): its pages come from the
 * device's pool of write-combined pages and go back to it when the object is
 * freed, instead of from a shmem file whose pages are switched to
 * write-combined and back for each object. The pages are allocated at the
 * first CPU or GPU mapping, kept until the object is freed, and never swapped:
 * a shmem object's pages are pinned for as long as it is mapped or bound too.
 * The object keeps its pages, sg table and kernel mapping in the shmem
 * object's fields, but none of the shmem helpers is ever called on it.
 */

/* Pages the GPU can address. A pooled page's linear map is write-combined. */
#define PVRSGX_BO_GFP	(GFP_USER | __GFP_DMA32 | __GFP_ZERO | __GFP_RETRY_MAYFAIL | \
			 __GFP_NOWARN | __GFP_ACCOUNT)

static const struct drm_gem_object_funcs pvrsgx_pool_funcs;

static bool pvrsgx_gem_is_pooled(struct drm_gem_object *obj)
{
	return obj->funcs == &pvrsgx_pool_funcs;
}

/* The object's pages, from the pool first; the pool's come back dirty, so zero them. */
static int pool_get_pages(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);
	struct pvrsgx_device *sdev = to_pvrsgx_device(obj->dev);
	unsigned int i, pooled, n = obj->size >> PAGE_SHIFT;
	struct page **pages;

	dma_resv_assert_held(obj->resv);
	if (shmem->pages)
		return 0;
	pages = kvmalloc_array(n, sizeof(*pages), GFP_KERNEL_ACCOUNT);
	if (!pages)
		return -ENOMEM;
	pooled = pvrsgx_pool_take(sdev, pages, n);
	for (i = 0; i < pooled; i++)
		clear_page(page_address(pages[i]));
	for (; i < n; i++) {
		pages[i] = alloc_page(PVRSGX_BO_GFP);
		if (!pages[i])
			goto err;
	}
	if (pvrsgx_pages_wc(obj->dev->dev, pages + pooled, n - pooled))
		goto err;
	shmem->pages = pages;
	return 0;

err:
	/* Only the pooled pages are surely write-combined: the new ones go back write-back. */
	while (i-- > pooled)
		__free_page(pages[i]);
	pvrsgx_pool_give(sdev, pages, pooled);
	kvfree(pages);
	return -ENOMEM;
}

static void pool_free(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);

	drm_WARN_ON(obj->dev, shmem->vaddr);
	if (shmem->sgt) {
		dma_unmap_sgtable(obj->dev->dev, shmem->sgt, DMA_BIDIRECTIONAL, 0);
		sg_free_table(shmem->sgt);
		kfree(shmem->sgt);
	}
	if (shmem->pages) {
		pvrsgx_pool_give(to_pvrsgx_device(obj->dev), shmem->pages,
				 obj->size >> PAGE_SHIFT);
		kvfree(shmem->pages);
	}
	drm_gem_object_release(obj);
	kfree(to_pvrsgx_bo(obj));
}

/* An exporter's pin, before the importer's sg table: the pages stay until the free. */
static int pool_pin(struct drm_gem_object *obj)
{
	return pool_get_pages(obj);
}

static void pool_unpin(struct drm_gem_object *obj) { }

static struct sg_table *pool_get_sg_table(struct drm_gem_object *obj)
{
	return drm_prime_pages_to_sg(obj->dev, to_drm_gem_shmem_obj(obj)->pages,
				     obj->size >> PAGE_SHIFT);
}

static int pool_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);
	struct pvrsgx_bo *bo = to_pvrsgx_bo(obj);
	int err;

	dma_resv_assert_held(obj->resv);
	if (!bo->vmaps) {
		err = pool_get_pages(obj);
		if (err)
			return err;
		shmem->vaddr = vmap(shmem->pages, obj->size >> PAGE_SHIFT, VM_MAP,
				    pgprot_writecombine(PAGE_KERNEL));
		if (!shmem->vaddr)
			return -ENOMEM;
	}
	bo->vmaps++;
	iosys_map_set_vaddr(map, shmem->vaddr);
	return 0;
}

static void pool_vunmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);
	struct pvrsgx_bo *bo = to_pvrsgx_bo(obj);

	dma_resv_assert_held(obj->resv);
	if (drm_WARN_ON_ONCE(obj->dev, !bo->vmaps) || --bo->vmaps)
		return;
	vunmap(shmem->vaddr);
	shmem->vaddr = NULL;
}

static int pool_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	int err;

	/* No private writable (copy-on-write) mappings, as the shmem helper refuses them. */
	if (!(to_pvrsgx_bo(obj)->flags & DRM_POWERVR_SGX_BO_ALLOW_CPU_ACCESS) ||
	    (vma->vm_flags & (VM_SHARED | VM_MAYWRITE)) == VM_MAYWRITE)
		return -EINVAL;
	dma_resv_lock(obj->resv, NULL);
	err = pool_get_pages(obj);
	dma_resv_unlock(obj->resv);
	if (err)
		return err;
	vm_flags_set(vma, VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_page_prot = pgprot_writecombine(vm_get_page_prot(vma->vm_flags));
	return 0;
}

static const struct vm_operations_struct pvrsgx_pool_vm_ops = {
	.fault = pvrsgx_gem_fault,
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

static void pool_print_info(struct drm_printer *p, unsigned int indent,
			    const struct drm_gem_object *obj)
{
	const struct pvrsgx_bo *bo = container_of_const(obj, struct pvrsgx_bo, base.base);

	drm_printf_indent(p, indent, "pooled, pages %s, vmaps %u\n",
			  bo->base.pages ? "in" : "not yet", bo->vmaps);
}

static const struct drm_gem_object_funcs pvrsgx_pool_funcs = {
	.free = pool_free,
	.export = pvrsgx_gem_export,
	.print_info = pool_print_info,
	.pin = pool_pin,
	.unpin = pool_unpin,
	.get_sg_table = pool_get_sg_table,
	.vmap = pool_vmap,
	.vunmap = pool_vunmap,
	.mmap = pool_mmap,
	.status = pvrsgx_gem_status,
	.rss = pvrsgx_gem_rss,
	.vm_ops = &pvrsgx_pool_vm_ops,
};

static struct drm_gem_object *pool_create(struct drm_device *drm, size_t size)
{
	struct pvrsgx_bo *bo = kzalloc_obj(*bo);

	if (!bo)
		return ERR_PTR(-ENOMEM);
	drm_gem_private_object_init(drm, &bo->base.base, size);
	bo->base.base.funcs = &pvrsgx_pool_funcs;
	bo->base.map_wc = true;
	return &bo->base.base;
}

/* A kernel mapping of the object, with its reservation held. */
int pvrsgx_gem_vmap_locked(struct drm_gem_object *obj, struct iosys_map *map)
{
	if (pvrsgx_gem_is_pooled(obj))
		return pool_vmap(obj, map);
	return drm_gem_shmem_vmap_locked(to_drm_gem_shmem_obj(obj), map);
}

void pvrsgx_gem_vunmap_locked(struct drm_gem_object *obj, struct iosys_map *map)
{
	if (pvrsgx_gem_is_pooled(obj))
		pool_vunmap(obj, map);
	else
		drm_gem_shmem_vunmap_locked(to_drm_gem_shmem_obj(obj), map);
}

/* The pages' sg table, mapped for the GPU; it stays with the object. */
struct sg_table *pvrsgx_gem_get_pages_sgt(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);
	struct sg_table *sgt;
	int err;

	if (!pvrsgx_gem_is_pooled(obj))
		return drm_gem_shmem_get_pages_sgt(shmem);
	err = dma_resv_lock_interruptible(obj->resv, NULL);
	if (err)
		return ERR_PTR(err);
	if (shmem->sgt)
		goto out;
	err = pool_get_pages(obj);
	if (err)
		goto out;
	sgt = pool_get_sg_table(obj);
	if (IS_ERR(sgt)) {
		err = PTR_ERR(sgt);
		goto out;
	}
	err = dma_map_sgtable(obj->dev->dev, sgt, DMA_BIDIRECTIONAL, 0);
	if (err) {
		sg_free_table(sgt);
		kfree(sgt);
		goto out;
	}
	shmem->sgt = sgt;
out:
	dma_resv_unlock(obj->resv);
	return err ? ERR_PTR(err) : shmem->sgt;
}

struct drm_gem_object *pvrsgx_gem_create_object(struct drm_device *drm, size_t size)
{
	struct pvrsgx_bo *bo = kzalloc_obj(*bo);

	if (!bo)
		return ERR_PTR(-ENOMEM);
	bo->base.base.funcs = &pvrsgx_gem_funcs;
	/* The GPU doesn't snoop the CPU caches. */
	bo->base.map_wc = true;
	return &bo->base.base;
}

int pvrsgx_ioctl_create_bo(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_create_bo_args *args = data;
	struct drm_gem_shmem_object *shmem;
	struct address_space *m;
	int err;

	if (args->_padding_c || (args->flags & ~PVRSGX_BO_FLAGS_MASK) ||
	    !args->size || !PAGE_ALIGNED(args->size) || args->size > PVRSGX_BO_MAX_SIZE)
		return -EINVAL;
	if ((args->flags & DRM_POWERVR_SGX_BO_CODE) &&
	    (args->flags & DRM_POWERVR_SGX_BO_ALLOW_CPU_ACCESS))
		return -EINVAL;
	if ((args->flags & DRM_POWERVR_SGX_BO_CODE) &&
	    (args->flags & DRM_POWERVR_SGX_BO_CONTIGUOUS))
		return -EINVAL;

	if (pvrsgx_bo_pooled()) {
		struct drm_gem_object *obj = pool_create(drm, args->size);

		if (IS_ERR(obj))
			return PTR_ERR(obj);
		to_pvrsgx_bo(obj)->flags = args->flags;
		err = drm_gem_handle_create(file, obj, &args->handle);
		drm_gem_object_put(obj);
		return err;
	}

	shmem = drm_gem_shmem_create(drm, args->size);
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);
	to_pvrsgx_bo(&shmem->base)->flags = args->flags;
	if (args->flags & DRM_POWERVR_SGX_BO_CONTIGUOUS) {
		err = pvrsgx_bo_contiguous(drm, shmem);
		if (!err)
			goto handle;
		/* A request, not a reason to fail: the object is shmem, not scanned out. */
		dev_warn_ratelimited(drm->dev, "no contiguous memory for a %zu KiB buffer (%d): shmem, which the display can't scan out\n",
				     shmem->base.size / SZ_1K, err);
		to_pvrsgx_bo(&shmem->base)->flags &= ~DRM_POWERVR_SGX_BO_CONTIGUOUS;
	}
	/* Pages the GPU can address; shmem's RETRY_MAYFAIL and NOWARN stay. */
	m = shmem->base.filp->f_mapping;
	mapping_set_gfp_mask(m, (mapping_gfp_mask(m) & ~__GFP_HIGHMEM) | __GFP_DMA32);
	/*
	 * Without x86's write-combined linear map the zeroing's lines stay dirty:
	 * clean them now, before any write through a write-combined mapping.
	 */
	if (!IS_ENABLED(CONFIG_X86)) {
		struct sg_table *sgt = drm_gem_shmem_get_pages_sgt(shmem);

		if (IS_ERR(sgt)) {
			drm_gem_object_put(&shmem->base);
			return PTR_ERR(sgt);
		}
		/* The pages exist now: clear them before any job can read them. */
		err = pvrsgx_bo_zero(drm->dev, sgt);
		if (err) {
			drm_gem_object_put(&shmem->base);
			return err;
		}
	}

handle:
	err = drm_gem_handle_create(file, &shmem->base, &args->handle);
	drm_gem_object_put(&shmem->base);
	return err;
}

int pvrsgx_ioctl_get_bo_mmap_offset(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_get_bo_mmap_offset_args *args = data;
	struct drm_gem_object *obj;
	int err;

	if (args->_padding_4)
		return -EINVAL;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;
	if (!(to_pvrsgx_bo(obj)->flags & DRM_POWERVR_SGX_BO_ALLOW_CPU_ACCESS)) {
		err = -EINVAL;
		goto out;
	}
	err = drm_gem_create_mmap_offset(obj);
	if (!err)
		args->offset = drm_vma_node_offset_addr(&obj->vma_node);
out:
	drm_gem_object_put(obj);
	return err;
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
#include "tests/pvrsgx_gem_test.c"
#endif
