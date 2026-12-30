/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_GEM_H
#define PVRSGX_GEM_H

#include <drm/drm_gem_shmem_helper.h>

#include <linux/atomic.h>
#include <linux/iosys-map.h>
#include <linux/types.h>

struct drm_device;
struct drm_file;

struct pvrsgx_bo {
	struct drm_gem_shmem_object base;
	u64 flags;
	/** @code_end: A code object's end of the furthest upload (under the resv lock). */
	u64 code_end;
	/**
	 * @code_abs: The code has absolute targets, checked for the object's start
	 * at @code_place instructions from its USSE heap's base (resv lock).
	 */
	bool code_abs;
	s64 code_place;
	/**
	 * @code_unmapping: A code object's mappings that are unmapped but that the
	 * GPU may still fetch from: the jobs before the unmap or the BIF invalidate
	 * after it are not done. UPLOAD_CODE treats them as live mappings.
	 */
	atomic_t code_unmapping;
	/** @import_map: An import's CPU mapping, from its exporter, for the cache flushes. */
	struct iosys_map import_map;
	/**
	 * @import_uncached: The exporter maps the import write-combined or
	 * uncached, so no CPU cache holds its bytes and the flushes around a
	 * job are skipped (pvrsgx_prime.c).
	 */
	bool import_uncached;
	/**
	 * @import_dma_sync: The flushes around a job are DMA syncs of the
	 * import's attachment mapping (%PVRSGX_FEATURE_IMPORT_DMA_SYNC); there is
	 * no @import_map.
	 */
	bool import_dma_sync;
	/**
	 * @contig_cpu: A contiguous object's memory (%DRM_POWERVR_SGX_BO_CONTIGUOUS),
	 * from dma_alloc_wc(): its kernel mapping, NULL for a shmem object. The
	 * object's pages and sg table are this memory's, set at creation and held
	 * until the free (pvrsgx_gem.c).
	 */
	void *contig_cpu;
	/** @contig_dma: The contiguous memory's device address, for its free. */
	dma_addr_t contig_dma;
	/**
	 * @fault_next: The page after the last a CPU fault mapped (resv lock).
	 * A fault there doubles @fault_pages, any other starts it over.
	 */
	pgoff_t fault_next;
	/** @fault_pages: Pages the last CPU fault mapped (resv lock). */
	unsigned int fault_pages;
	/**
	 * @vmaps: A pooled object's kernel mappings (resv lock). A pooled object
	 * keeps its pages, sg table and mapping in @base's fields, but no shmem
	 * helper ever sees it (pvrsgx_gem.c).
	 */
	unsigned int vmaps;
};

static inline struct pvrsgx_bo *to_pvrsgx_bo(struct drm_gem_object *obj)
{
	return container_of(to_drm_gem_shmem_obj(obj), struct pvrsgx_bo, base);
}

struct drm_gem_object *pvrsgx_gem_create_object(struct drm_device *drm, size_t size);
int pvrsgx_ioctl_create_bo(struct drm_device *drm, void *data, struct drm_file *file);
int pvrsgx_ioctl_get_bo_mmap_offset(struct drm_device *drm, void *data, struct drm_file *file);
struct sg_table *pvrsgx_gem_get_pages_sgt(struct drm_gem_object *obj);
int pvrsgx_gem_vmap_locked(struct drm_gem_object *obj, struct iosys_map *map);
void pvrsgx_gem_vunmap_locked(struct drm_gem_object *obj, struct iosys_map *map);

#endif /* PVRSGX_GEM_H */
