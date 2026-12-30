// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_GMA500)
#include <drm/gma500_sgx.h>
#endif

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/shrinker.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include "pvrsgx_ccb.h"
#include "pvrsgx_core.h"
#include "pvrsgx_device.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_job.h"
#include "pvrsgx_trace.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_render.h"

/* How long a poll that sleeps between reads waits: at least 20 us, at most 50. */
#define PVRSGX_POLL_SLEEP_MIN_US	20
#define PVRSGX_POLL_SLEEP_MAX_US	50

int pvrsgx_poll(struct pvrsgx_device *sdev, const u32 *addr, u32 mask, u32 val,
		unsigned int timeout_us)
{
	ktime_t end = ktime_add_us(ktime_get(), timeout_us);

	for (;;) {
		if ((READ_ONCE(*addr) & mask) == val)
			return 0;
		if (ktime_after(ktime_get(), end))
			return (READ_ONCE(*addr) & mask) == val ? 0 : -ETIMEDOUT;
		usleep_range(PVRSGX_POLL_SLEEP_MIN_US, PVRSGX_POLL_SLEEP_MAX_US);
	}
}

/*
 * Pages whose caching changed stay write-combined in a pool for the next kmem
 * or object: changing a page's caching on x86 purges every lazy vmap and
 * flushes every CPU's TLB, and a render target's dataset comes and goes with
 * the target (X's pixmaps, #36). A pooled page stays charged to the cgroup
 * that first allocated it.
 */
#define PVRSGX_POOL_MAX 2048 /* pages: 8 MiB */

/* Until pvrsgx_bo_pool_default(): the default, if the module wasn't given one. */
#define PVRSGX_BO_POOL_AUTO UINT_MAX
static unsigned int pvrsgx_bo_pool_mb = PVRSGX_BO_POOL_AUTO;
/* Every device's pool, so a smaller bo_pool_mb can trim them all at once. */
static LIST_HEAD(pvrsgx_pools);
static DEFINE_MUTEX(pvrsgx_pools_lock);

/* At module load: 1/32 of RAM, at most 64 MiB (32 MiB on a 1 GiB board), on x86 only. */
void pvrsgx_bo_pool_default(void)
{
	unsigned long mb = totalram_pages() >> (25 - PAGE_SHIFT);

	if (READ_ONCE(pvrsgx_bo_pool_mb) == PVRSGX_BO_POOL_AUTO)
		WRITE_ONCE(pvrsgx_bo_pool_mb, IS_ENABLED(CONFIG_X86) ? min(mb, 64UL) : 0);
}

bool pvrsgx_bo_pooled(void)
{
	return IS_ENABLED(CONFIG_X86) && READ_ONCE(pvrsgx_bo_pool_mb);
}

static unsigned long pool_max(void)
{
	if (!IS_ENABLED(CONFIG_X86))
		return PVRSGX_POOL_MAX;
	return PVRSGX_POOL_MAX + ((unsigned long)READ_ONCE(pvrsgx_bo_pool_mb) << (20 - PAGE_SHIFT));
}

/* Pages taken or given at once, so the lock is never held long. */
#define PVRSGX_POOL_BATCH 512U

/* Up to n pages from the pool into pages; how many. */
unsigned int pvrsgx_pool_take(struct pvrsgx_device *sdev, struct page **pages, unsigned int n)
{
	unsigned int i = 0, end;

	do {
		end = i + min(n - i, PVRSGX_POOL_BATCH);
		spin_lock(&sdev->pool.lock);
		for (; i < end && sdev->pool.count; i++) {
			pages[i] = list_first_entry(&sdev->pool.pages, struct page, lru);
			list_del(&pages[i]->lru);
			sdev->pool.count--;
		}
		spin_unlock(&sdev->pool.lock);
	} while (i == end && i < n);
	return i;
}

/* Write-combined pages back into the pool, the ones past its size to the system. */
void pvrsgx_pool_give(struct pvrsgx_device *sdev, struct page **pages, unsigned int n)
{
	unsigned long max = pool_max();
	unsigned int i = 0, end;

	do {
		end = i + min(n - i, PVRSGX_POOL_BATCH);
		spin_lock(&sdev->pool.lock);
		for (; i < end && sdev->pool.count < max; i++) {
			list_add(&pages[i]->lru, &sdev->pool.pages);
			sdev->pool.count++;
		}
		spin_unlock(&sdev->pool.lock);
	} while (i == end && i < n);
	if (i == n)
		return;
	pvrsgx_pages_wb(pages + i, n - i);
	for (; i < n; i++)
		__free_page(pages[i]);
}

/* Up to n pooled pages back to the system, write-back again; how many. */
static unsigned long pool_drain(struct pvrsgx_device *sdev, unsigned long n)
{
	struct page *batch[64];
	unsigned long done = 0;

	while (done < n) {
		unsigned int m = min_t(unsigned long, n - done, ARRAY_SIZE(batch));
		unsigned int k = pvrsgx_pool_take(sdev, batch, m);

		if (!k)
			break;
		pvrsgx_pages_wb(batch, k);
		for (unsigned int i = 0; i < k; i++)
			__free_page(batch[i]);
		done += k;
	}
	return done;
}

/* A smaller size gives the pages past it back now, not at the next memory pressure. */
static int bo_pool_mb_set(const char *val, const struct kernel_param *kp)
{
	struct pvrsgx_device *sdev;
	int err = param_set_uint(val, kp);

	if (err)
		return err;
	mutex_lock(&pvrsgx_pools_lock);
	list_for_each_entry(sdev, &pvrsgx_pools, pool.node) {
		unsigned long n = READ_ONCE(sdev->pool.count), max = pool_max();

		if (n > max)
			pool_drain(sdev, n - max);
	}
	mutex_unlock(&pvrsgx_pools_lock);
	return 0;
}

static const struct kernel_param_ops bo_pool_mb_ops = {
	.set = bo_pool_mb_set,
	.get = param_get_uint,
};
module_param_cb(bo_pool_mb, &bo_pool_mb_ops, &pvrsgx_bo_pool_mb, 0644);
MODULE_PARM_DESC(bo_pool_mb,
		 "Back new objects with pooled write-combined pages, keeping up to this many MiB more between them (x86; default 1/32 of RAM, at most 64; 0: shmem)");

static bool pvrsgx_prewarm = true;
module_param_named(prewarm, pvrsgx_prewarm, bool, 0444);
MODULE_PARM_DESC(prewarm,
		 "After probe, make the parameter buffer and fill the page pool in the background, for the first contexts (x86 with 512 MiB of RAM or more; default on)");

#define PVRSGX_POOL_PREWARM (16UL << (20 - PAGE_SHIFT)) /* pages: 16 MiB */
/* (a nominal 512 MiB board, less what firmware and the kernel reserve) */
#define PVRSGX_PREWARM_MIN_RAM (448UL << (20 - PAGE_SHIFT))

/*
 * The pool filled to 16 MiB, or its size if smaller (8 MiB and bo_pool_mb), so
 * the first contexts' objects aren't each switched to write-combined: a
 * context's are about 5 MiB, and a process's freed pages only come back after
 * the next one's first command.
 */
static void pool_fill(struct pvrsgx_device *sdev)
{
	const gfp_t gfp = GFP_KERNEL | __GFP_DMA32 | __GFP_NORETRY | __GFP_NOWARN;
	unsigned long want = min(pool_max(), PVRSGX_POOL_PREWARM);
	struct page *batch[64];

	while (READ_ONCE(sdev->pool.count) < want) {
		unsigned int n = min_t(unsigned long, want - READ_ONCE(sdev->pool.count),
				       ARRAY_SIZE(batch));
		unsigned int i;

		for (i = 0; i < n; i++) {
			batch[i] = alloc_page(gfp);
			if (!batch[i])
				break;
		}
		if (i && pvrsgx_pages_wc(sdev->base.dev, batch, i)) {
			/* Some may have changed: all go back write-back. */
			pvrsgx_pages_wb(batch, i);
			while (i--)
				__free_page(batch[i]);
			return;
		}
		pvrsgx_pool_give(sdev, batch, i);
		if (i < n)
			return;
	}
}

static void prewarm_work_fn(struct work_struct *work)
{
	struct pvrsgx_device *sdev = container_of(work, struct pvrsgx_device, prewarm_work);
	ktime_t t = ktime_get();
	u32 pb = pvrsgx_pb_prewarm(sdev);

	pool_fill(sdev);
	drm_info(&sdev->base, "made ahead in %lld ms: parameter buffer %#x pages, pool %lu pages\n",
		 ktime_ms_delta(ktime_get(), t), pb, READ_ONCE(sdev->pool.count));
}

/*
 * Once the device is registered, off the probe's path. Only where switching
 * pages to write-combined is a page-attribute change (x86), and only with RAM
 * to spare for the 16 MiB buffer and the pool from boot.
 */
void pvrsgx_device_prewarm(struct pvrsgx_device *sdev)
{
	if (pvrsgx_prewarm && IS_ENABLED(CONFIG_X86) && totalram_pages() >= PVRSGX_PREWARM_MIN_RAM)
		queue_work(system_dfl_wq, &sdev->prewarm_work);
}

static unsigned long pool_count(struct shrinker *s, struct shrink_control *sc)
{
	struct pvrsgx_device *sdev = s->private_data;

	return READ_ONCE(sdev->pool.count) ?: SHRINK_EMPTY;
}

static unsigned long pool_scan(struct shrinker *s, struct shrink_control *sc)
{
	unsigned long n = pool_drain(s->private_data, sc->nr_to_scan);

	return n ?: SHRINK_STOP;
}

int pvrsgx_kmem_pool_init(struct pvrsgx_device *sdev)
{
	spin_lock_init(&sdev->pool.lock);
	INIT_LIST_HEAD(&sdev->pool.pages);
	sdev->pool.shrinker = shrinker_alloc(0, "drm-powervr_sgx-pool");
	if (!sdev->pool.shrinker)
		return -ENOMEM;
	sdev->pool.shrinker->count_objects = pool_count;
	sdev->pool.shrinker->scan_objects = pool_scan;
	sdev->pool.shrinker->private_data = sdev;
	shrinker_register(sdev->pool.shrinker);
	mutex_lock(&pvrsgx_pools_lock);
	list_add(&sdev->pool.node, &pvrsgx_pools);
	mutex_unlock(&pvrsgx_pools_lock);
	return 0;
}

/* After the last kmem is released. */
void pvrsgx_kmem_pool_fini(struct pvrsgx_device *sdev)
{
	mutex_lock(&pvrsgx_pools_lock);
	list_del(&sdev->pool.node);
	mutex_unlock(&pvrsgx_pools_lock);
	shrinker_free(sdev->pool.shrinker);
	pool_drain(sdev, ULONG_MAX);
}

/*
 * One page needs no mapping of its own: on x86 its linear map is already
 * write-combined. A render target's dataset is mostly one-page objects
 * (#36), and every vmap's vunmap adds to the lazy purges.
 */
static void *kmem_map(struct pvrsgx_kmem *km)
{
	if (km->npages == 1)
		return pvrsgx_table_map(km->pages[0]);
	return vmap(km->pages, km->npages, VM_MAP, pgprot_writecombine(PAGE_KERNEL));
}

static void kmem_unmap(struct pvrsgx_kmem *km)
{
	if (km->npages == 1)
		pvrsgx_table_unmap(km->cpu);
	else
		vunmap(km->cpu);
}

/*
 * Kernel-owned memory at a fixed device address, mapped in the firmware's
 * directory, zeroed. Pages below 4 GiB, write-combined in every CPU mapping,
 * from the pool first. gfp adds to GFP_KERNEL: __GFP_ACCOUNT for what a
 * client's ioctl allocates.
 */
int pvrsgx_kmem_alloc(struct pvrsgx_device *sdev, struct pvrsgx_kmem *km,
		      u32 dev_addr, u32 size, u32 pte_flags, gfp_t gfp)
{
	unsigned int i, pooled;
	int err = -ENOMEM;

	km->dev_addr = dev_addr;
	km->size = PAGE_ALIGN(size);
	km->npages = km->size >> PAGE_SHIFT;
	km->pages = kvcalloc(km->npages, sizeof(*km->pages), GFP_KERNEL | gfp);
	if (!km->pages)
		return -ENOMEM;
	pooled = pvrsgx_pool_take(sdev, km->pages, km->npages);
	for (i = pooled; i < km->npages; i++) {
		km->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO | __GFP_DMA32 | gfp);
		if (!km->pages[i])
			goto err_free;
	}
	if (pvrsgx_pages_wc(sdev->base.dev, km->pages + pooled, km->npages - pooled))
		goto err_free;
	km->cpu = kmem_map(km);
	if (!km->cpu)
		goto err_give;
	/* (the new pages came zeroed) */
	memset(km->cpu, 0, (size_t)pooled << PAGE_SHIFT);
	if (!km->mmu)
		km->mmu = sdev->kernel_mmu;
	err = pvrsgx_mmu_map_pages(km->mmu, dev_addr, km->pages, km->npages, pte_flags);
	if (err)
		goto err_unmap;
	return 0;

err_unmap:
	kmem_unmap(km);
err_give:
	pvrsgx_pool_give(sdev, km->pages, km->npages);
	goto err_out;
err_free:
	/* Only the pooled pages are surely write-combined: the new ones go back write-back. */
	if (i > pooled)
		pvrsgx_pages_wb(km->pages + pooled, i - pooled);
	while (i-- > pooled)
		__free_page(km->pages[i]);
	pvrsgx_pool_give(sdev, km->pages, pooled);
err_out:
	kvfree(km->pages);
	km->pages = NULL;
	return err;
}

void pvrsgx_kmem_free(struct pvrsgx_device *sdev, struct pvrsgx_kmem *km)
{
	if (!km->pages)
		return;
	pvrsgx_mmu_unmap(km->mmu, km->dev_addr, km->size);
	pvrsgx_kmem_release(sdev, km);
}

/* The memory of kmem the caller has already unmapped from the GPU, to the pool. */
void pvrsgx_kmem_release(struct pvrsgx_device *sdev, struct pvrsgx_kmem *km)
{
	if (!km->pages)
		return;
	kmem_unmap(km);
	pvrsgx_pool_give(sdev, km->pages, km->npages);
	kvfree(km->pages);
	km->pages = NULL;
}

/* A few core clocks for a register write to take effect. */
#define PVRSGX_RESET_SETTLE_US		1

static void reset_sleep(struct pvrsgx_device *sdev)
{
	sgx_rd(sdev, SGX_CR_SOFT_RESET);
	udelay(PVRSGX_RESET_SETTLE_US);
}

static void soft_reset(struct pvrsgx_device *sdev, bool bif)
{
	sgx_wr(sdev, SGX_CR_SOFT_RESET,
	       sdev->cr->soft_reset_cores | (bif ? sdev->cr->soft_reset_bif : 0));
}

/*
 * The banks per-core BIF state is written through: bank 0, then on an MP part
 * each core's own. Bank 0's writes also set the master's copy.
 */
static u32 bif_banks(const struct pvrsgx_device *sdev)
{
	return sdev->family->mp ? 1 + sdev->num_cores : 1;
}

static u32 bif_bank(const struct pvrsgx_device *sdev, u32 n)
{
	return n ? pvrsgx_core_bank(sdev, n - 1) : 0;
}

/*
 * BIF_CTRL is 0 whenever the microkernel runs: its invalidates pulse a bit, then
 * write 0. A core with a register of its own for it (SGX544) pulses that.
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static bool probe_bif_inval_hold;
module_param(probe_bif_inval_hold, bool, 0644);
MODULE_PARM_DESC(probe_bif_inval_hold, "Bring-up (SGX544): leave BIF_CTRL_INVAL at ALL after a directory cache invalidate, as the DDK's reset does, not 0 (default off)");
#else
static const bool probe_bif_inval_hold;
#endif

static void inval_dc(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;

	if (!cr->bif_ctrl_inval) {
		sgx_wr(sdev, SGX_CR_BIF_CTRL, SGX_CR_BIF_CTRL_INVALDC);
		sgx_wr(sdev, SGX_CR_BIF_CTRL, 0);
	} else {
		for (u32 n = 0; n < bif_banks(sdev); n++) {
			u32 reg = bif_bank(sdev, n) + cr->bif_ctrl_inval;

			sgx_wr(sdev, reg, cr->bif_ctrl_inval_all);
			if (!PVRSGX_PROBE(probe_bif_inval_hold))
				sgx_wr(sdev, reg, 0);
		}
	}
	reset_sleep(sdev);
}

/*
 * Directory list 0 -- the list TA, 3D and host requests go through
 * (pvrsgx_device.h, pvrsgx_dirlist_edm) -- = @pd in every bank, then the
 * directory cache invalidated, so the new mappings are fetched rather than the
 * old ones served. pvrsgx_job.c's run_job() puts the job's directory here before
 * every job's first register write or kick, and the idle one back when no job is
 * left: a job's PB, free list, state page, tail pointers and client memory are
 * mapped in its VM, and the job's own invalidate rides its CCB command, which the
 * microkernel takes only once the job has run.
 */
void pvrsgx_bif_dir_list0(struct pvrsgx_device *sdev, u32 pd)
{
	for (u32 n = 0; n < bif_banks(sdev); n++)
		sgx_wr(sdev, bif_bank(sdev, n) + sgx_cr_bif_dir_list_base(0), pd);
	inval_dc(sdev);
}

/*
 * Bring-up (pvrsgx_job.c's probe_list_3d): directory list @list = @pd in every
 * bank, and BIF_BANK0's 3D index = @list in the cores' banks (and bank 0's with
 * @bank0), the EDM's index kept. @pd 0 puts back what the reset leaves: the list
 * empty, BIF_BANK0 the EDM's index alone. Then the directory cache invalidated.
 */
void pvrsgx_probe_list3d(struct pvrsgx_device *sdev, u32 list, u32 pd, bool bank0)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 edm = pvrsgx_dirlist_edm(sdev);
	u32 bank = FIELD_PREP(SGX_CR_BIF_BANK0_INDEX_EDM, edm);

	if (!list || list >= edm)
		return;
	if (pd)
		bank |= FIELD_PREP(SGX_CR_BIF_BANK0_INDEX_3D, list);
	for (u32 n = 0; n < bif_banks(sdev); n++) {
		sgx_wr(sdev, bif_bank(sdev, n) + sgx_cr_bif_dir_list_base(list), pd);
		if (n || bank0 || !pd)
			sgx_wr(sdev, bif_bank(sdev, n) + cr->bif_bank0, bank);
	}
	inval_dc(sdev);
}

/*
 * An MP part's cores answer only once the master has switched their clocks
 * on; before that a read of bank 0 or a core bank hangs the bus. Needed after
 * every power-up, before anything else.
 */
static void mp_clocks_on(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_mp *mp = sdev->family->mp;

	for (unsigned int i = 0; i < mp->num_clocks_on; i++)
		sgx_wr(sdev, mp->clocks_on[i].reg, mp->clocks_on[i].val);
}

/* A few core clocks for a master reset write to take effect. */
static void mp_reset_sleep(struct pvrsgx_device *sdev)
{
	sgx_rd(sdev, sdev->family->mp->master_soft_reset);
	udelay(PVRSGX_RESET_SETTLE_US);
}

/*
 * The reset sequence of an MP part, in the order the board needs
 * (docs/porting/cores/sgx544-a31.md, "Reset, unit clocks and the interrupt"):
 * the cores' clocks, the master soft-reset pulse, then the units' clock gating
 * through bank 0, which reaches every core; without it nothing runs. Then, in
 * bank 0 and in each core's own bank: BIF_CTRL to 0, since the reset leaves
 * the units' MMU bypass bits set there (0x000ef600) and nothing kicked would
 * go through the MMU ("The first task ran"); the directory lists and
 * BIF_BANK0, as pvrsgx_reset() leaves them. Then a directory cache invalidate.
 *
 * Fault draining after a hang is the single-core path's, which runs with a
 * microkernel; this one only resets.
 */
static void mp_reset(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_mp *mp = sdev->family->mp;
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 edm = pvrsgx_dirlist_edm(sdev);

	mp_clocks_on(sdev);
	sgx_wr(sdev, mp->master_soft_reset, mp->master_soft_reset_all);
	mp_reset_sleep(sdev);
	sgx_wr(sdev, mp->master_bif_ctrl, 0);
	sgx_wr(sdev, mp->master_soft_reset, 0);
	mp_reset_sleep(sdev);
	/*
	 * The system cache's USSE invalidate request enable and its bypass, set
	 * with the reset (pvrsgx_core.c, sgx544mp): without the enable the SLC
	 * takes no USSE invalidate request, so a job's invalidate cannot reach the
	 * cache its code and data are fetched through, and without the bypass every
	 * requestor stays out of it.
	 */
	if (mp->slc_ctrl)
		sgx_wr(sdev, mp->slc_ctrl, mp->slc_ctrl_init);
	if (mp->slc_ctrl_bypass)
		sgx_wr(sdev, mp->slc_ctrl_bypass, mp->slc_ctrl_bypass_init);

	sgx_wr(sdev, SGX_CR_CLKGATECTL, SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_AUTO));
	sgx_wr(sdev, cr->clkgatectl2, SGX_CLKG_ALL(cr->clkgatectl2_units, SGX_CLKG_AUTO));

	for (u32 n = 0; n < bif_banks(sdev); n++) {
		u32 b = bif_bank(sdev, n);

		sgx_wr(sdev, b + SGX_CR_BIF_CTRL, 0);
		sgx_wr(sdev, b + cr->bif_bank_set, 0);
		for (u32 i = 0; i < sdev->family->num_dir_lists; i++)
			sgx_wr(sdev, b + sgx_cr_bif_dir_list_base(i), 0);
		sgx_wr(sdev, b + sgx_cr_bif_dir_list_base(edm),
		       pvrsgx_mmu_pd_addr(sdev->kernel_mmu));
		sgx_wr(sdev, b + sgx_cr_bif_dir_list_base(0),
		       pvrsgx_mmu_pd_addr(pvrsgx_idle_mmu(sdev)));
		sgx_wr(sdev, b + cr->bif_bank0, FIELD_PREP(SGX_CR_BIF_BANK0_INDEX_EDM, edm));
	}
	inval_dc(sdev);
}

/* BRN_23944: the BIF paused, and a pending fault cleared, before a soft reset. */
static void bif_pause(struct pvrsgx_device *sdev)
{
	sgx_wr(sdev, SGX_CR_BIF_CTRL, SGX_CR_BIF_CTRL_PAUSE);
	reset_sleep(sdev);
	if (!(sgx_rd(sdev, SGX_CR_BIF_INT_STAT) & sdev->cr->bif_int_stat_fault_req))
		return;
	sgx_wr(sdev, SGX_CR_BIF_CTRL, SGX_CR_BIF_CTRL_PAUSE | SGX_CR_BIF_CTRL_CLEAR_FAULT);
	reset_sleep(sdev);
	sgx_wr(sdev, SGX_CR_BIF_CTRL, SGX_CR_BIF_CTRL_PAUSE);
	reset_sleep(sdev);
}

/*
 * What the BIF of each bank holds after the reset: directory list i, or
 * BIF_BANK0 for i = num_dir_lists. For the bring-up check in debugfs.
 */
u32 pvrsgx_reset_bif_value(struct pvrsgx_device *sdev, u32 i)
{
	if (i == sdev->family->num_dir_lists)
		return FIELD_PREP(SGX_CR_BIF_BANK0_INDEX_EDM, pvrsgx_dirlist_edm(sdev));
	if (i == pvrsgx_dirlist_edm(sdev))
		return pvrsgx_mmu_pd_addr(sdev->kernel_mmu);
	if (!i)
		return pvrsgx_mmu_pd_addr(pvrsgx_idle_mmu(sdev));
	return 0;
}

/*
 * The reset sequence for a single-core SGX5xx: reset everything, clear the directory
 * lists, take the cores out of reset with list 0 on a scratch directory that
 * absorbs faults left over from before, then give the microkernel its own
 * directory on the last list (list 15 on the SGX545).
 */
void pvrsgx_reset(struct pvrsgx_device *sdev, bool recovery)
{
	if (sdev->family->mp) {
		mp_reset(sdev);
		return;
	}
	if (sdev->family->quirks & PVRSGX_QUIRK_BRN_23944)
		bif_pause(sdev);
	soft_reset(sdev, true);
	reset_sleep(sdev);

	sgx_wr(sdev, SGX_CR_BIF_CTRL, 0);
	sgx_wr_opt(sdev, sdev->cr->bif_bank_set, 0);
	sgx_wr_opt(sdev, sdev->cr->bif_bank0, 0);
	for (unsigned int i = 0; i < sdev->family->num_dir_lists; i++)
		sgx_wr(sdev, sgx_cr_bif_dir_list_base(i), 0);

	if (recovery) {
		sgx_wr(sdev, sgx_cr_bif_dir_list_base(0), pvrsgx_mmu_pd_addr(sdev->reset_mmu));
		reset_sleep(sdev);
		soft_reset(sdev, false);
		reset_sleep(sdev);
		inval_dc(sdev);

		/* Each faulting request completes on the scratch page every address maps. */
		for (int n = 0; n < 32; n++) {
			u32 stat = sgx_rd(sdev, SGX_CR_BIF_INT_STAT), addr;

			if (!(stat & sdev->cr->bif_int_stat_fault_req))
				break;
			addr = sgx_rd(sdev, SGX_CR_BIF_FAULT) & sdev->cr->bif_fault_addr;
			drm_warn(&sdev->base, "reset: page fault 0x%x at 0x%08x\n", stat, addr);
			soft_reset(sdev, true);
			sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, sgx_rd(sdev, SGX_CR_EVENT_STATUS));
			sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR2, sgx_rd(sdev, SGX_CR_EVENT_STATUS2));
			reset_sleep(sdev);
			soft_reset(sdev, false);
			reset_sleep(sdev);
			inval_dc(sdev);
		}
	} else {
		soft_reset(sdev, false);
		reset_sleep(sdev);
	}

	sgx_wr_opt(sdev, sdev->cr->bif_bank0,
		   FIELD_PREP(SGX_CR_BIF_BANK0_INDEX_EDM, pvrsgx_dirlist_edm(sdev)));
	/* With one directory list the EDM's is list 0, set below. */
	if (pvrsgx_dirlist_edm(sdev))
		sgx_wr(sdev, sgx_cr_bif_dir_list_base(pvrsgx_dirlist_edm(sdev)),
		       pvrsgx_mmu_pd_addr(sdev->kernel_mmu));
	sgx_wr(sdev, sgx_cr_bif_dir_list_base(0),
	       pvrsgx_mmu_pd_addr(pvrsgx_idle_mmu(sdev)));
	inval_dc(sdev);

	sgx_wr(sdev, SGX_CR_SOFT_RESET, 0);
	reset_sleep(sdev);
}

/*
 * Behind the display engine (Clover Trail) the SGX's request is latched in the
 * display's IDENTITY register, and the MSI is sent on that latch's edge: a bit
 * left set blocks every later MSI.
 */
static void vdc_ack(struct pvrsgx_device *sdev)
{
	if (sdev->vdc)
		writel(PVRSGX_VDC_IRQ_SGX, sdev->vdc + PVRSGX_VDC_INT_IDENTITY);
}

/* Lets the SGX's bit through the display's mask and enable, or stops it. */
static void vdc_irq_enable(struct pvrsgx_device *sdev, bool on)
{
	void __iomem *vdc = sdev->vdc;
	u32 mask = readl(vdc + PVRSGX_VDC_INT_MASK);
	u32 enable = readl(vdc + PVRSGX_VDC_INT_ENABLE);

	if (on) {
		vdc_ack(sdev);
		writel(mask & ~PVRSGX_VDC_IRQ_SGX, vdc + PVRSGX_VDC_INT_MASK);
		writel(enable | PVRSGX_VDC_IRQ_SGX, vdc + PVRSGX_VDC_INT_ENABLE);
	} else {
		writel(enable & ~PVRSGX_VDC_IRQ_SGX, vdc + PVRSGX_VDC_INT_ENABLE);
		writel(mask | PVRSGX_VDC_IRQ_SGX, vdc + PVRSGX_VDC_INT_MASK);
		vdc_ack(sdev);
	}
}

/* The host's event timer off, and its event no longer reaching the host. */
static void event_timer_off(struct pvrsgx_device *sdev)
{
	sgx_wr(sdev, SGX_CR_EVENT_TIMER, 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_ENABLE,
	       sgx_rd(sdev, SGX_CR_EVENT_HOST_ENABLE) & ~SGX_CR_EVENT_STATUS_TIMER);
}

/*
 * The host's event timer, which only debugfs runs, on a bring-up core: count
 * it and clear it through bank 0, and stop it at the count asked for, so an
 * event that doesn't clear can't hold the line up.
 */
static bool irq_timer(struct pvrsgx_device *sdev)
{
	struct pvrsgx_event_timer *t = &sdev->timer;
	u32 status;

	if (atomic_read(&t->left) <= 0)
		return false;
	status = sgx_rd(sdev, SGX_CR_EVENT_STATUS);
	if (!(status & SGX_CR_EVENT_STATUS_TIMER))
		return false;
	cmpxchg(&t->status, 0, status);
	atomic_inc(&t->count);
	if (!atomic_dec_if_positive(&t->left))
		event_timer_off(sdev);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR,
	       SGX_CR_EVENT_STATUS_TIMER | SGX_CR_EVENT_HOST_CLEAR_MASTER_INTERRUPT);
	return true;
}

/* The microkernel raises SW_EVENT when it wants the host. */
static irqreturn_t pvrsgx_irq(int irq, void *arg)
{
	struct pvrsgx_device *sdev = arg;
	unsigned int events = 0;
	bool timer;
	u32 status;

	if (!READ_ONCE(sdev->powered)) {
		vdc_ack(sdev);
		return IRQ_NONE;
	}
	timer = irq_timer(sdev);
	for (;;) {
		status = sgx_rd(sdev, SGX_CR_EVENT_STATUS) &
			 sgx_rd(sdev, SGX_CR_EVENT_HOST_ENABLE);
		if (!(status & SGX_CR_EVENT_STATUS_SW_EVENT)) {
			vdc_ack(sdev);
			break;
		}
		trace_pvrsgx_irq(status);
		sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR,
		       SGX_CR_EVENT_HOST_CLEAR_SW_EVENT | SGX_CR_EVENT_HOST_CLEAR_MASTER_INTERRUPT);
		/* The display latches the SGX's line: clear it after the source. */
		vdc_ack(sdev);
		atomic_inc(&sdev->irq_count);
		/* Counted before the test below, which ends the loop without a latch. */
		if (events++)
			atomic_inc(&sdev->irq_late);
		/*
		 * An event between the two clears found the latch still set and
		 * sent no MSI of its own: look again behind the display, a few
		 * times at most.
		 */
		if (!sdev->vdc || events == 4)
			break;
	}
	if (!events)
		return timer ? IRQ_HANDLED : IRQ_NONE;
	if (!READ_ONCE(sdev->fw_running))
		return IRQ_HANDLED;
	/*
	 * The microkernel may interrupt at TA and 3D completion too: wake the
	 * thread only for a finished job, an idle notice not yet acknowledged, or
	 * a lockup not yet reported.
	 */
	if (pvrsgx_job_oldest_done(sdev) ||
	    (pvrsgx_fw_hostctl(sdev, HOSTCTL_INTERRUPT_FLAGS) &
	     ~pvrsgx_fw_hostctl(sdev, HOSTCTL_INTERRUPT_CLEAR) & HOSTCTL_INTERRUPT_ACTIVE_POWER) ||
	    pvrsgx_fw_hostctl(sdev, HOSTCTL_UK_LOCKUPS) != READ_ONCE(sdev->uk_lockups))
		return IRQ_WAKE_THREAD;
	return IRQ_HANDLED;
}

static irqreturn_t pvrsgx_irq_thread(int irq, void *arg)
{
	struct pvrsgx_device *sdev = arg;
	u32 flags, clear, lockups;

	if (!READ_ONCE(sdev->fw_running))
		return IRQ_HANDLED;

	flags = pvrsgx_fw_hostctl(sdev, HOSTCTL_INTERRUPT_FLAGS);
	clear = pvrsgx_fw_hostctl(sdev, HOSTCTL_INTERRUPT_CLEAR);
	/* Reported once per count; the job's timeout does the recovery. */
	lockups = pvrsgx_fw_hostctl(sdev, HOSTCTL_UK_LOCKUPS);
	if (lockups != READ_ONCE(sdev->uk_lockups)) {
		WRITE_ONCE(sdev->uk_lockups, lockups);
		drm_err_ratelimited(&sdev->base, "microkernel reports a lockup (%u)\n", lockups);
	}
	/*
	 * The microkernel's idle notice: acknowledge it in the interrupt clear word.
	 * Powering down is runtime PM's business, so nothing else happens here.
	 */
	if ((flags & ~clear) & HOSTCTL_INTERRUPT_ACTIVE_POWER)
		pvrsgx_fw_hostctl_set(sdev, HOSTCTL_INTERRUPT_CLEAR,
				      clear | HOSTCTL_INTERRUPT_ACTIVE_POWER);

	pvrsgx_job_process_done(sdev);
	return IRQ_HANDLED;
}

/*
 * Read the core clock's rate (struct pvrsgx_device.clock_rate_hz), which the
 * microkernel's timer word and the GPU timer's calibration follow. At probe
 * and before every microkernel start, so a rate changed while the GPU was off
 * reaches the next start. Without a clock to read, or when it reads 0 or more
 * than a u32 holds, the part's or the core's table value stands in.
 */
void pvrsgx_clock_read(struct pvrsgx_device *sdev)
{
	unsigned long rate = sdev->soc.core_clk ? clk_get_rate(sdev->soc.core_clk) : 0;
	u32 old = sdev->clock_rate_hz;

	if (!rate || rate > U32_MAX)
		rate = 0;
	sdev->clock_rate_hz = rate;
	if (old && rate != old)
		drm_info(&sdev->base, "core clock now %lu Hz (was %u Hz)\n", rate, old);
	else if (!rate && sdev->soc.core_clk && sdev->core)
		drm_warn_once(&sdev->base, "core clock rate unreadable; using the table's %u Hz\n",
			      pvrsgx_clock_table_hz(sdev));
}

/*
 * Which core this is (pvrsgx_core.c). Anything else is refused before the
 * driver writes a register: its errata, clocks and microkernel are unknown.
 */
static int identify(struct pvrsgx_device *sdev)
{
	const char *param;

	if (!sdev->family) {
		drm_err(&sdev->base, "not an SGX core this driver knows; not touching it\n");
		return -ENODEV;
	}
	if (!pvrsgx_core_enabled(sdev->family->core, &param)) {
		drm_info(&sdev->base, "%s is experimental and off; powervr_sgx.%s=1 runs it\n",
			 sdev->family->name, param);
		return -ENODEV;
	}
	sdev->cr = sdev->family->regs;

	/* An MP part: the cores' clocks first, and how many cores the master has. */
	sdev->num_cores = 1;
	if (sdev->family->mp) {
		const struct pvrsgx_core_mp *mp = sdev->family->mp;

		mp_clocks_on(sdev);
		sdev->num_cores = clamp(field_get(mp->master_core_id_cores,
						  sgx_rd(sdev, mp->master_core_id)),
					1u, mp->max_cores);
	}

	/* Safe on a core in any state (an MP part's once its clocks are on). */
	sdev->core_id = sgx_rd(sdev, sdev->cr->core_id);
	sdev->core_rev = sgx_rd(sdev, sdev->cr->core_revision);

	if (!pvrsgx_core_family_usable(sdev->family)) {
		drm_info(&sdev->base,
			 "%s core id 0x%08x revision 0x%08x: this driver can't run an %s yet; not touching it further\n",
			 sdev->family->name, sdev->core_id, sdev->core_rev, sdev->family->name);
		return -ENODEV;
	}
	if (pvrsgx_core_single_context(sdev->family)) {
		if (!pvrsgx_allow_unisolated) {
			drm_err(&sdev->base,
				"%s has one memory context: every client could reach the firmware and the other clients' commands. Not running it; powervr_sgx.allow_unisolated=1 runs it anyway.\n",
				sdev->family->name);
			return -ENODEV;
		}
		drm_warn(&sdev->base,
			 "%s has one memory context: clients are not isolated from the firmware or from each other (allow_unisolated=1)\n",
			 sdev->family->name);
	} else if (sdev->family->unisolated) {
		/* A gated core, which its own module option let through (pvrsgx_core_enabled()). */
		drm_warn(&sdev->base,
			 "%s runs with client isolation open: clients can reach the firmware and each other, and its client code is not validated\n",
			 sdev->family->name);
	}

	sdev->core = pvrsgx_core_lookup(sdev->family, sdev->core_id, sdev->core_rev);
	if (!sdev->core) {
		drm_err(&sdev->base,
			"%s core id 0x%08x revision 0x%08x is not one this driver knows; not touching it. Please report these two values.\n",
			sdev->family->name, sdev->core_id, sdev->core_rev);
		return -ENODEV;
	}
	pvrsgx_clock_read(sdev);
	if (sdev->part)
		drm_info(&sdev->base, "SGX core id 0x%08x revision 0x%08x: %s (%s, %u MHz)\n",
			 sdev->core_id, sdev->core_rev, sdev->part->name, sdev->core->name,
			 pvrsgx_clock_hz(sdev) / 1000000);
	else
		drm_info(&sdev->base, "SGX core id 0x%08x revision 0x%08x: %s\n",
			 sdev->core_id, sdev->core_rev, sdev->core->name);
	return 0;
}

/*
 * On a single-context core the microkernel runs on the job's directory, so
 * every VM maps the firmware heaps. They get their page tables now, so the
 * directory entries every VM copies never change.
 */
static int share_fw_heaps_init(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);
	const struct pvrsgx_va_range *r[] = { &h->kernel_code, &h->kernel_data, &h->sync };
	int err = 0;

	if (!pvrsgx_core_single_context(sdev->family))
		return 0;
	for (unsigned int i = 0; i < ARRAY_SIZE(r) && !err; i++)
		err = pvrsgx_mmu_prealloc(sdev->kernel_mmu, r[i]->base, r[i]->end);
	return err;
}

/* Point a VM's directory at the firmware heaps' page tables, on a single-context core. */
void pvrsgx_share_fw_heaps(struct pvrsgx_device *sdev, struct pvrsgx_mmu *mmu)
{
	const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);

	if (!pvrsgx_core_single_context(sdev->family))
		return;
	pvrsgx_mmu_share(mmu, sdev->kernel_mmu, h->kernel_code.base, h->kernel_code.end);
	pvrsgx_mmu_share(mmu, sdev->kernel_mmu, h->kernel_data.base, h->kernel_data.end);
	pvrsgx_mmu_share(mmu, sdev->kernel_mmu, h->sync.base, h->sync.end);
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_GMA500)
/* Behind gma500 the hard handler runs from gma500's; its thread is a work item. */
static irqreturn_t pvrsgx_gma_irq(void *data)
{
	struct pvrsgx_device *sdev = data;
	irqreturn_t ret = pvrsgx_irq(sdev->irq, sdev);

	if (ret == IRQ_WAKE_THREAD) {
		/* Reclaim-safe: it signals fences. */
		queue_work(sdev->wq, &sdev->irq_work);
		return IRQ_HANDLED;
	}
	return ret;
}

static void pvrsgx_gma_irq_work(struct work_struct *work)
{
	struct pvrsgx_device *sdev = container_of(work, struct pvrsgx_device, irq_work);

	pvrsgx_irq_thread(sdev->irq, sdev);
}
#endif

/* No interrupt handler still running once this returns, bottom half included. */
void pvrsgx_irq_sync(struct pvrsgx_device *sdev)
{
	synchronize_irq(sdev->irq);
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_GMA500)
	if (sdev->gma_sgx)
		flush_work(&sdev->irq_work);
#endif
}

static int irq_setup(struct pvrsgx_device *sdev)
{
	int err;

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_GMA500)
	if (sdev->gma_sgx) {
		INIT_WORK(&sdev->irq_work, pvrsgx_gma_irq_work);
		return sdev->gma_sgx->set_irq_handler(sdev->gma_sgx, pvrsgx_gma_irq, sdev);
	}
#endif
	err = request_threaded_irq(sdev->irq, pvrsgx_irq, pvrsgx_irq_thread, IRQF_SHARED,
				   "powervr_sgx", sdev);
	/* Only with the handler in place. */
	if (!err && sdev->vdc)
		vdc_irq_enable(sdev, true);
	return err;
}

static void irq_teardown(struct pvrsgx_device *sdev)
{
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_GMA500)
	if (sdev->gma_sgx) {
		sdev->gma_sgx->set_irq_handler(sdev->gma_sgx, NULL, NULL);
		cancel_work_sync(&sdev->irq_work);
		return;
	}
#endif
	if (sdev->vdc)
		vdc_irq_enable(sdev, false);
	free_irq(sdev->irq, sdev);
}

/*
 * A @hw_only core's reset (an MP part's whole power-up order: its clocks, the
 * master pulse, the units' clock gating, the BIF), then the event timer
 * stopped, every event cleared and the init script, which enables the host's
 * events (on the SGX544 nothing else yet). At every power-up, and from
 * debugfs edm_task between its runs. Under the reset lock, or in probe.
 */
void pvrsgx_hw_reset(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_family *fam = sdev->family;

	pvrsgx_reset(sdev, false);
	sgx_wr(sdev, SGX_CR_EVENT_TIMER, 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_ENABLE, 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, ~0u);
	for (u32 i = 0; i < fam->num_init_regs; i++)
		sgx_wr(sdev, fam->init_regs[i].reg, fam->init_regs[i].val);
	pvrsgx_probe_init_regs(sdev);
}

/*
 * Bring-up (default off): scratch pages at probe_list_page_addr in directories
 * other than a client VM's, every word probe_list_page_fill, so that an access
 * through those lists doesn't fault: bit 0 of probe_list_page the idle
 * directory (list 0 while no job, or a requestor with no BIF_BANK0 index,
 * runs), bit 1 the firmware's (the EDM's list). The words the GPU changed are
 * logged when the device goes.
 */
/* probe_list_page's bit 0: every word of the page filled, not only those a job could name. */
#define PROBE_LIST_PAGE_EVERY_WORD_SHIFT	0
#define PROBE_LIST_PAGE_EVERY_WORD_FLAG		BIT(PROBE_LIST_PAGE_EVERY_WORD_SHIFT)
#define PROBE_LIST_PAGE_PAGES_DEFAULT		1
#define PROBE_LIST_PAGE_FILL_DEFAULT		0x5a5a5a5a
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int probe_list_page;
module_param(probe_list_page, uint, 0444);
MODULE_PARM_DESC(probe_list_page, "Bring-up: map scratch pages at probe_list_page_addr in these directories: b0 the idle one (list 0), b1 the firmware's (default 0: off)");
static unsigned int probe_list_page_addr[PVRSGX_PROBE_LIST_ADDRS];
static int probe_list_page_addr_n;
module_param_array(probe_list_page_addr, uint, &probe_list_page_addr_n, 0444);
MODULE_PARM_DESC(probe_list_page_addr, "Bring-up: the device addresses probe_list_page maps, up to 4, comma-separated (default 0)");
static unsigned int probe_list_page_pages = PROBE_LIST_PAGE_PAGES_DEFAULT;
module_param(probe_list_page_pages, uint, 0444);
MODULE_PARM_DESC(probe_list_page_pages, "Bring-up: how many pages probe_list_page maps, at most 1024 (default 1)");
static unsigned int probe_list_page_fill = PROBE_LIST_PAGE_FILL_DEFAULT;
module_param(probe_list_page_fill, uint, 0444);
MODULE_PARM_DESC(probe_list_page_fill, "Bring-up: the word probe_list_page's pages are filled with (default 0x5a5a5a5a)");
#else
static const unsigned int probe_list_page;
static const unsigned int probe_list_page_addr[PVRSGX_PROBE_LIST_ADDRS];
static const int probe_list_page_addr_n;
static const unsigned int probe_list_page_pages = PROBE_LIST_PAGE_PAGES_DEFAULT;
static const unsigned int probe_list_page_fill = PROBE_LIST_PAGE_FILL_DEFAULT;
#endif

static const char *const probe_list_name[] = { "idle", "firmware" };

static void probe_list_map(struct pvrsgx_device *sdev)
{
	u32 bytes = clamp(probe_list_page_pages, 1U, 1024U) * PAGE_SIZE;
	int naddr = max(probe_list_page_addr_n, 1);

	for (int k = 0; k < ARRAY_SIZE(sdev->probe_list); k++) {
		int i = k / PVRSGX_PROBE_LIST_ADDRS, j = k % PVRSGX_PROBE_LIST_ADDRS;
		struct pvrsgx_mmu *mmu = i ? sdev->kernel_mmu : pvrsgx_idle_mmu(sdev);
		u32 addr = probe_list_page_addr[j] & PAGE_MASK;
		struct pvrsgx_kmem *km;
		u32 *p;

		if (!(probe_list_page & BIT(i)) || j >= naddr)
			continue;
		if (i && mmu == pvrsgx_idle_mmu(sdev) &&
		    probe_list_page & PROBE_LIST_PAGE_EVERY_WORD_FLAG) {
			drm_warn(&sdev->base, "probe_list_page: the idle directory is the firmware's\n");
			continue;
		}
		if ((u64)addr + bytes > SZ_4G || !pvrsgx_mmu_range_empty(mmu, addr, bytes)) {
			drm_warn(&sdev->base, "probe_list_page: 0x%08x +0x%x is taken in the %s directory\n",
				 addr, bytes, probe_list_name[i]);
			continue;
		}
		km = kzalloc_obj(*km);
		if (!km)
			continue;
		km->mmu = mmu;
		if (pvrsgx_kmem_alloc(sdev, km, addr, bytes, 0, 0)) {
			drm_warn(&sdev->base, "probe_list_page: no pages\n");
			kfree(km);
			continue;
		}
		p = km->cpu;
		for (u32 w = 0; w < bytes / 4; w++)
			p[w] = probe_list_page_fill;
		/* The pattern is in memory before the GPU can read it. */
		wmb();
		sdev->probe_list[k] = km;
		drm_warn(&sdev->base, "probe_list_page: 0x%08x +0x%x mapped in the %s directory, filled with 0x%08x\n",
			 addr, bytes, probe_list_name[i], probe_list_page_fill);
	}
}

/* Before the directories go: what the GPU changed in the scratch pages, then the pages. */
static void probe_list_unmap(struct pvrsgx_device *sdev)
{
	for (int k = 0; k < ARRAY_SIZE(sdev->probe_list); k++) {
		struct pvrsgx_kmem *km = sdev->probe_list[k];
		int i = k / PVRSGX_PROBE_LIST_ADDRS;
		u32 changed = 0, first = 0;
		u32 *p;

		if (!km)
			continue;
		p = km->cpu;
		for (u32 w = 0; w < km->size / 4; w++) {
			if (p[w] == probe_list_page_fill)
				continue;
			if (!changed++)
				first = w;
		}
		/* The page tables have no accessed bit: a read leaves no trace here. */
		if (changed)
			drm_info(&sdev->base,
				 "probe_list_page (%s, 0x%08x): %u words changed, the first at 0x%08x: 0x%08x\n",
				 probe_list_name[i], km->dev_addr, changed,
				 km->dev_addr + first * 4, p[first]);
		else
			drm_info(&sdev->base, "probe_list_page (%s, 0x%08x): no word changed\n",
				 probe_list_name[i], km->dev_addr);
		pvrsgx_kmem_free(sdev, km);
		kfree(km);
		sdev->probe_list[k] = NULL;
	}
}

/*
 * A page fault's BIF state: BIF_INT_STAT, BIF_FAULT whole (CID b0-3, SB b4-8,
 * the page b12-31; docs/UKERNEL.md, the register table), BIF_BANK0, BIF_BANK_SET
 * and every directory list base that is set, named when it is one of the
 * driver's directories or @client_pd (the faulting job's VM, 0 for none).
 */
void pvrsgx_bif_fault_log(struct pvrsgx_device *sdev, u32 client_pd)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 stat = sgx_rd(sdev, SGX_CR_BIF_INT_STAT), fault = sgx_rd(sdev, SGX_CR_BIF_FAULT);

	drm_err(&sdev->base,
		"BIF: int stat 0x%08x (requestors 0x%x, type %u), fault 0x%08x (page 0x%08x, CID %u, SB %u), bank0 0x%08x, bank set 0x%08x\n",
		stat, stat & cr->bif_int_stat_fault_req,
		(stat & cr->bif_int_stat_fault_type) >> __ffs(cr->bif_int_stat_fault_type),
		fault, fault & cr->bif_fault_addr,
		(u32)FIELD_GET(PVRSGX_BIF_FAULT_CID_MASK, fault),
		(u32)FIELD_GET(PVRSGX_BIF_FAULT_SB_MASK, fault),
		cr->bif_bank0 ? sgx_rd(sdev, cr->bif_bank0) : 0,
		cr->bif_bank_set ? sgx_rd(sdev, cr->bif_bank_set) : 0);
	if (client_pd)
		drm_err(&sdev->base, "BIF: the job's directory is 0x%08x\n", client_pd);
	for (u32 i = 0; i < sdev->family->num_dir_lists; i++) {
		u32 v = sgx_rd(sdev, sgx_cr_bif_dir_list_base(i));
		const char *what = "";

		if (!v)
			continue;
		if (v == pvrsgx_mmu_pd_addr(sdev->kernel_mmu))
			what = " (the firmware's)";
		else if (sdev->idle_mmu && v == pvrsgx_mmu_pd_addr(sdev->idle_mmu))
			what = " (idle)";
		else if (v == pvrsgx_mmu_pd_addr(sdev->reset_mmu))
			what = " (reset scratch)";
		else if (client_pd && v == client_pd)
			what = " (the job's VM)";
		drm_err(&sdev->base, "BIF: directory list %u = 0x%08x%s\n", i, v, what);
	}
}

/* Bring-up of a core with no microkernel (@hw_only), after every power-up. */
void pvrsgx_hw_start(struct pvrsgx_device *sdev)
{
	pvrsgx_hw_reset(sdev);
	sdev->power_ups++;
	WRITE_ONCE(sdev->powered, true);
}

/*
 * Before a @hw_only core powers off: the host's events off and cleared while
 * the handler can still take one, then the units' clocks gated.
 */
void pvrsgx_hw_stop(struct pvrsgx_device *sdev)
{
	if (!READ_ONCE(sdev->powered))
		return;
	sgx_wr(sdev, SGX_CR_EVENT_TIMER, 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_ENABLE, 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_ENABLE2, 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, ~0u);
	WRITE_ONCE(sdev->powered, false);
	pvrsgx_irq_sync(sdev);
	sgx_wr(sdev, SGX_CR_CLKGATECTL, 0);
	sgx_wr_opt(sdev, sdev->cr->clkgatectl2, 0);
}

/* Unbind or shutdown of a @hw_only core: stopped, and not started again. */
void pvrsgx_hw_unplug(struct pvrsgx_device *sdev)
{
	mutex_lock(&sdev->reset_lock);
	WRITE_ONCE(sdev->lost, true);
	pvrsgx_hw_stop(sdev);
	mutex_unlock(&sdev->reset_lock);
}

/*
 * Bring-up (debugfs "event_timer", @hw_only): run the host's event timer, with
 * its event enabled in bank 0, until it has interrupted n times or a second
 * has passed, then stop it and keep what happened in @timer. Awake, under the
 * reset lock.
 */
void pvrsgx_event_timer_run(struct pvrsgx_device *sdev, u32 period, u32 n)
{
	struct pvrsgx_event_timer *t = &sdev->timer;
	u32 start = atomic_read(&t->count);
	ktime_t t0;
	int left;

	t->period = period;
	t->wanted = n;
	t->status = 0;
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR,
	       SGX_CR_EVENT_STATUS_TIMER | SGX_CR_EVENT_HOST_CLEAR_MASTER_INTERRUPT);
	atomic_set(&t->left, n);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_ENABLE,
	       sgx_rd(sdev, SGX_CR_EVENT_HOST_ENABLE) | SGX_CR_EVENT_STATUS_TIMER);
	t0 = ktime_get();
	sgx_wr(sdev, SGX_CR_EVENT_TIMER, SGX_CR_EVENT_TIMER_RUN_FLAG |
	       FIELD_PREP(SGX_CR_EVENT_TIMER_PERIOD_MASK, period));
	read_poll_timeout(atomic_read, left, left <= 0, 1000, USEC_PER_SEC, false, &t->left);

	event_timer_off(sdev);
	atomic_set(&t->left, 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR,
	       SGX_CR_EVENT_STATUS_TIMER | SGX_CR_EVENT_HOST_CLEAR_MASTER_INTERRUPT);
	pvrsgx_irq_sync(sdev);
	t->us = ktime_us_delta(ktime_get(), t0);
	t->got = atomic_read(&t->count) - start;
	t->status_after = sgx_rd(sdev, SGX_CR_EVENT_STATUS);
}

/*
 * The software state, at the DRM device's release: after unbind, and after the
 * last file is closed, so nothing a file can reach goes before the file does.
 */
static void pvrsgx_device_release(struct drm_device *drm, void *arg)
{
	struct pvrsgx_device *sdev = arg;

	/* Unbind dropped it already; a device that never bound may still hold one. */
	pvrsgx_render_dbg_fini(sdev);
	pvrsgx_job_fini(sdev);
	pvrsgx_ccb_inval_reap(sdev, true);
	pvrsgx_pb_put(sdev->pb);
	mutex_destroy(&sdev->pb_lock);
	pvrsgx_kobj_fini(sdev);
	pvrsgx_fw_fini(sdev);
	probe_list_unmap(sdev);
	__free_page(sdev->reset_page);
	/* The reset directory still names the scratch page's tables, never the page. */
	pvrsgx_mmu_destroy(sdev->reset_mmu);
	pvrsgx_mmu_destroy(sdev->idle_mmu);
	pvrsgx_mmu_destroy(sdev->kernel_mmu);
	pvrsgx_kmem_pool_fini(sdev);
	pvrsgx_live_put(sdev);
}

/* A @hw_only device's release: it has no firmware, jobs or kernel objects. */
static void hw_only_release(struct drm_device *drm, void *arg)
{
	struct pvrsgx_device *sdev = arg;

	probe_list_unmap(sdev);
	__free_page(sdev->reset_page);
	pvrsgx_mmu_destroy(sdev->reset_mmu);
	pvrsgx_mmu_destroy(sdev->idle_mmu);
	pvrsgx_mmu_destroy(sdev->kernel_mmu);
	pvrsgx_kmem_pool_fini(sdev);
	mutex_destroy(&sdev->reset_lock);
	pvrsgx_live_put(sdev);
}

/*
 * A @hw_only core: the interrupt and the power-up, and nothing that needs a
 * microkernel. Its empty directories are what the BIF is given.
 */
static int hw_only_init(struct pvrsgx_device *sdev)
{
	int err;

	mutex_init(&sdev->reset_lock);
	pvrsgx_live_get(sdev);
	err = drmm_add_action_or_reset(&sdev->base, hw_only_release, sdev);
	if (err)
		return err;
	probe_list_map(sdev);
	err = irq_setup(sdev);
	if (err)
		return err;
	pvrsgx_hw_start(sdev);
	drm_info(&sdev->base, "%u cores reset, BIF and interrupt set up; no microkernel (bring-up)\n",
		 sdev->num_cores);
	return 0;
}

int pvrsgx_device_init(struct pvrsgx_device *sdev)
{
	int err;

	mutex_init(&sdev->ccb_lock);
	mutex_init(&sdev->done_lock);
#if IS_ENABLED(CONFIG_DEBUG_FS)
	spin_lock_init(&sdev->dbg_render.lock);
#endif
	spin_lock_init(&sdev->ccb_spin);
	spin_lock_init(&sdev->inval_lock);
	INIT_LIST_HEAD(&sdev->inval_waits);
	INIT_WORK(&sdev->prewarm_work, prewarm_work_fn);
	err = pvrsgx_kmem_pool_init(sdev);
	if (err)
		return err;

	sdev->kernel_mmu = pvrsgx_mmu_create(sdev);
	sdev->idle_mmu = pvrsgx_mmu_create(sdev);
	sdev->reset_mmu = pvrsgx_mmu_create(sdev);
	sdev->reset_page = alloc_page(GFP_KERNEL | __GFP_ZERO | __GFP_DMA32);
	if (IS_ERR(sdev->kernel_mmu) || IS_ERR(sdev->idle_mmu) ||
	    IS_ERR(sdev->reset_mmu) || !sdev->reset_page) {
		err = -ENOMEM;
		goto err_mmu;
	}
	/* A reset, in the fence-signaling path, then maps nothing. */
	err = pvrsgx_mmu_fill(sdev->reset_mmu, sdev->reset_page, 0);
	if (err)
		goto err_mmu;

	err = identify(sdev);
	if (err)
		goto err_mmu;
	if (sdev->hw_only)
		return hw_only_init(sdev);
	err = share_fw_heaps_init(sdev);
	if (err)
		goto err_mmu;

	pvrsgx_kobj_init(sdev);
	mutex_init(&sdev->pb_lock);
	err = pvrsgx_fw_init(sdev);
	if (err)
		goto err_fw;

	err = pvrsgx_job_init(sdev);
	if (err)
		goto err_fw;

	/* From here the release frees the software state, on success or failure. */
	pvrsgx_live_get(sdev);
	err = drmm_add_action_or_reset(&sdev->base, pvrsgx_device_release, sdev);
	if (err)
		return err;
	probe_list_map(sdev);

	err = irq_setup(sdev);
	if (err)
		return err;

	err = pvrsgx_fw_start(sdev);
	if (err) {
		pvrsgx_fw_stop(sdev);
		irq_teardown(sdev);
	}
	return err;

err_fw:
	pvrsgx_fw_fini(sdev);
	pvrsgx_kobj_fini(sdev);
err_mmu:
	if (sdev->reset_page)
		__free_page(sdev->reset_page);
	pvrsgx_mmu_destroy(sdev->reset_mmu);
	pvrsgx_mmu_destroy(sdev->idle_mmu);
	pvrsgx_mmu_destroy(sdev->kernel_mmu);
	pvrsgx_kmem_pool_fini(sdev);
	return err;
}

/*
 * The hardware, at unbind or when registration fails: no job reaches the GPU
 * again, the firmware stops, the interrupt goes. Open files keep working
 * against the software state until they close.
 */
void pvrsgx_device_unplug(struct pvrsgx_device *sdev)
{
	if (sdev->hw_only)
		pvrsgx_hw_unplug(sdev);
	else
		pvrsgx_job_unplug(sdev);
	irq_teardown(sdev);
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
#include "tests/pvrsgx_device_test.c"
#endif
