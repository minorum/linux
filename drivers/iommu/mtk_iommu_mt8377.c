// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8377 M4U. Each SMI local arbiter has its own table and TLBs.
 * SMI routes each port independently. A client must stop its DMA before
 * switching domains or removing mappings. The first generation has no
 * per-page permission bits or requester ID in the fault registers.
 */
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <soc/mediatek/mt8377-bus.h>
#include <soc/mediatek/smi.h>

#include <dt-bindings/memory/mediatek,mt8377-larb-port.h>

#define M4U_PT_BASE			0x000
#define M4U_PT_BASE_MASK		GENMASK(31, 16)
#define M4U_PROG_EN			0x010
#define M4U_PROG_VA			0x014
#define M4U_PROG_DSC			0x018
#define M4U_TAG(n)			(0x100 + 4 * (n))
#define M4U_TAG_VALID			BIT(10)
#define M4U_TAG_VA			GENMASK(31, 12)
#define M4U_PRE_TAG(n)			(0x180 + 4 * (n))
#define M4U_PRE_VALID			GENMASK(12, 11)
#define M4U_PRE_VA			GENMASK(31, 13)
#define M4U_CTRL			0x210
#define M4U_CTRL_TF_REPLACE		BIT(6)
#define M4U_IVRP			0x214
#define M4U_IVRP_MASK			GENMASK(31, 7)
#define M4U_INT_CONTROL			0x220
#define M4U_INT_FAULTS			GENMASK(6, 0)
#define M4U_INT_CLEAR			BIT(12)
#define M4U_STATUS			0x224
#define M4U_TRANSLATION_FAULT		BIT(0)
#define M4U_FAULT_VA			0x228
#define M4U_FAULT_VA_MASK		GENMASK(31, 12)
#define M4U_INVALID_PA			0x22c

/* Both the page walker and the translated EMI path use 30-bit addresses. */
#define M4U_APERTURE			SZ_1G
#define M4U_PA_SIZE			SZ_1G
#define M4U_PTE_SHIFT			12
#define M4U_PTE_SIZE			BIT(M4U_PTE_SHIFT)
#define M4U_PTE_VALID			BIT(1)
#define M4U_PTE_PA			GENMASK(31, 12)
#define M4U_PT_BYTES			((M4U_APERTURE >> M4U_PTE_SHIFT) * sizeof(u32))

struct mt8377_m4u {
	struct iommu_device iommu;
	struct mt8377_pmu *pmu;
	struct iommu_group *group;
	struct device *dev;
	struct device *larb;
	void __iomem *base;
	unsigned int tags;
	unsigned int ports;
	int irq;
	bool armed;
	bool irq_masked;

	/* One context per LARB. Lifetime is independent of the client. */
	struct mutex alloc_lock;
	spinlock_t lock;
	u32 *pt;
	dma_addr_t pt_dma;
	void *sink;
	dma_addr_t sink_dma;
	u32 saved_ivrp;
	u32 routes;
	struct iommu_domain *domain;
	bool published;
	bool running;
	bool broken;
};

struct mt8377_m4u_domain {
	struct iommu_domain domain;
	struct mt8377_m4u *m4u;
	unsigned int mapped;
};

/* The four local TLBs share one command port in SMI common. */
static DEFINE_SPINLOCK(mt8377_inv_lock);

static bool mt8377_m4u_cached(struct mt8377_m4u *m4u, u32 start, u32 end)
{
	unsigned int i;
	u32 val, va;

	for (i = 0; i < m4u->tags; i++) {
		val = readl(m4u->base + M4U_TAG(i));
		va = val & M4U_TAG_VA;
		if ((val & M4U_TAG_VALID) && va >= (start & M4U_TAG_VA) && va <= end)
			return true;

		/* A prefetch tag caches a pair of adjacent descriptors. */
		val = readl(m4u->base + M4U_PRE_TAG(i));
		va = val & M4U_PRE_VA;
		if ((val & M4U_PRE_VALID) && va >= (start & M4U_PRE_VA) && va <= end)
			return true;
	}

	return false;
}

static int mt8377_m4u_invalidate(struct mt8377_m4u *m4u, u32 start, u32 end)
{
	unsigned long flags;
	bool cached;
	int ret;

	spin_lock_irqsave(&mt8377_inv_lock, flags);
	ret = mt8377_smi_invalidate(m4u->larb, start, end);
	if (!ret)
		ret = read_poll_timeout_atomic(mt8377_m4u_cached, cached, !cached,
					       1, 1000, false, m4u, start, end);
	spin_unlock_irqrestore(&mt8377_inv_lock, flags);
	return ret;
}

#ifdef CONFIG_MTK_IOMMU_MT8377_SELFTEST
static int mt8377_m4u_insert(struct mt8377_m4u *m4u, u32 va)
{
	/*
	 * Keep the descriptor pointed at dedicated, permanently owned RAM.
	 * The MMUEN registers remain zero. No page walk or data DMA is
	 * requested and the M4U cannot receive a translated transaction.
	 */
	static u8 page[SZ_4K] __aligned(SZ_4K);
	phys_addr_t pa = __pa_symbol(page);
	bool cached;

	if (pa > M4U_PA_SIZE - sizeof(page))
		return -ERANGE;

	writel(va, m4u->base + M4U_PROG_VA);
	writel(lower_32_bits(pa), m4u->base + M4U_PROG_DSC);
	writel(1, m4u->base + M4U_PROG_EN);
	return read_poll_timeout(mt8377_m4u_cached, cached, cached, 1, 1000, false,
				 m4u, va, va);
}

static int mt8377_m4u_test(struct mt8377_m4u *m4u)
{
	void __iomem *base = m4u->base;
	int ret, flush;

	/* Reject any prior owner, even one whose ports are currently off. */
	if (!m4u->armed || readl(base + M4U_PROG_VA) || readl(base + M4U_PROG_DSC) ||
	    mt8377_m4u_cached(m4u, 0, U32_MAX))
		return -EBUSY;

	ret = mt8377_m4u_insert(m4u, SZ_16K);
	if (!ret)
		ret = mt8377_m4u_insert(m4u, SZ_32K);
	if (!ret && !mt8377_m4u_cached(m4u, SZ_16K, SZ_16K))
		ret = -ENOENT;
	if (!ret)
		ret = mt8377_m4u_invalidate(m4u, SZ_16K, SZ_16K);
	if (!ret && !mt8377_m4u_cached(m4u, SZ_32K, SZ_32K))
		ret = -ENODATA;

	flush = mt8377_m4u_invalidate(m4u, 0, U32_MAX);
	writel(0, base + M4U_PROG_VA);
	writel(0, base + M4U_PROG_DSC);
	if (readl(base + M4U_PROG_VA) || readl(base + M4U_PROG_DSC) ||
	    readl(base + M4U_STATUS) || m4u->irq_masked)
		return -EIO;
	if (!ret && !flush)
		dev_info(m4u->dev, "TLB test passed, %u tags, range and full invalidate\n",
			 m4u->tags);
	else
		dev_err(m4u->dev, "TLB test failed, range %d, full %d\n", ret, flush);
	return flush ?: ret;
}
#else
static int mt8377_m4u_test(struct mt8377_m4u *m4u)
{
	return 0;
}
#endif

static struct mt8377_m4u_domain *to_m4u_domain(struct iommu_domain *domain)
{
	return container_of(domain, struct mt8377_m4u_domain, domain);
}

/*
 * There is one page table base per arbiter. The table and the fault target
 * belong to the M4U. Do not return them to the allocator after publication,
 * even when a client detaches. The same context can be leased again after
 * the owner has stopped DMA, disabled all routes and flushed both TLBs.
 */
static void mt8377_m4u_free_storage(struct mt8377_m4u *m4u)
{
	if (m4u->published)
		return;

	if (m4u->sink)
		dma_free_coherent(m4u->dev, SZ_4K, m4u->sink, m4u->sink_dma);
	if (m4u->pt)
		dma_free_coherent(m4u->dev, M4U_PT_BYTES, m4u->pt, m4u->pt_dma);
	m4u->sink = NULL;
	m4u->pt = NULL;
}

static struct iommu_domain *mt8377_m4u_alloc(struct mt8377_m4u *m4u)
{
	struct mt8377_m4u_domain *dom;
	int ret = -ENOMEM;

	guard(mutex)(&m4u->alloc_lock);
	if (m4u->domain || m4u->broken)
		return ERR_PTR(-EBUSY);

	dom = kzalloc_obj(*dom);
	if (!dom)
		return ERR_PTR(-ENOMEM);
	if (!m4u->pt) {
		m4u->pt = dma_alloc_coherent(m4u->dev, M4U_PT_BYTES, &m4u->pt_dma,
					     GFP_KERNEL);
		if (!m4u->pt)
			goto fail;
		m4u->sink = dma_alloc_coherent(m4u->dev, SZ_4K, &m4u->sink_dma, GFP_KERNEL);
		if (!m4u->sink)
			goto fail;
		if (!IS_ALIGNED(m4u->pt_dma, SZ_64K) || !IS_ALIGNED(m4u->sink_dma, 128) ||
		    m4u->pt_dma > M4U_PA_SIZE - M4U_PT_BYTES ||
		    m4u->sink_dma > M4U_PA_SIZE - SZ_4K ||
		    !m4u->pt_dma) {
			ret = -ERANGE;
			goto fail;
		}
	}
	memset(m4u->pt, 0, M4U_PT_BYTES);
	memset(m4u->sink, 0, SZ_4K);
	dom->m4u = m4u;
	dom->domain.pgsize_bitmap = M4U_PTE_SIZE;
	dom->domain.geometry.aperture_end = M4U_APERTURE - 1;
	dom->domain.geometry.force_aperture = true;
	m4u->domain = &dom->domain;
	return &dom->domain;

fail:
	mt8377_m4u_free_storage(m4u);
	kfree(dom);
	return ERR_PTR(ret);
}

static struct iommu_domain *mt8377_m4u_alloc_paging(struct device *dev)
{
	return mt8377_m4u_alloc(dev_iommu_priv_get(dev));
}

static void mt8377_m4u_free(struct iommu_domain *domain)
{
	struct mt8377_m4u_domain *dom = to_m4u_domain(domain);
	struct mt8377_m4u *m4u = dom->m4u;

	guard(mutex)(&m4u->alloc_lock);
	scoped_guard(spinlock_irqsave, &m4u->lock) {
		if (WARN_ON(m4u->routes || m4u->running))
			m4u->broken = true;
		m4u->domain = NULL;
	}
	/* An IRQ may have taken a reference before the last route closed. */
	synchronize_irq(m4u->irq);
	mt8377_m4u_free_storage(m4u);
	kfree(dom);
}

/* Invalidation also covers the other half of a prefetched descriptor pair. */
static int mt8377_m4u_sync(struct mt8377_m4u *m4u, u32 start, u32 end)
{
	int ret;

	if (!m4u->running)
		return 0;

	dma_wmb();
	ret = mt8377_m4u_invalidate(m4u, start & M4U_PRE_VA, end | ~M4U_PRE_VA);
	if (ret)
		ret = mt8377_m4u_invalidate(m4u, 0, U32_MAX);
	if (ret) {
		m4u->broken = true;
		dev_err_ratelimited(m4u->dev, "TLB invalidation failed: %d\n", ret);
	}
	return ret;
}

static void mt8377_m4u_flush_all(struct iommu_domain *domain)
{
	struct mt8377_m4u *m4u = to_m4u_domain(domain)->m4u;

	guard(spinlock_irqsave)(&m4u->lock);
	mt8377_m4u_sync(m4u, 0, U32_MAX);
}

static bool mt8377_m4u_valid_range(unsigned long iova, size_t pgsize, size_t pgcount)
{
	return pgsize == M4U_PTE_SIZE && pgcount && IS_ALIGNED(iova, pgsize) &&
	       iova < M4U_APERTURE && pgcount <= (M4U_APERTURE - iova) >> M4U_PTE_SHIFT;
}

static int mt8377_m4u_map(struct iommu_domain *domain, unsigned long iova,
			  phys_addr_t paddr, size_t pgsize, size_t pgcount,
			  int prot, gfp_t gfp, size_t *mapped)
{
	struct mt8377_m4u_domain *dom = to_m4u_domain(domain);
	struct mt8377_m4u *m4u = dom->m4u;
	size_t i, size = pgcount << M4U_PTE_SHIFT;
	u32 *pte;
	int ret;

	*mapped = 0;
	if (!mt8377_m4u_valid_range(iova, pgsize, pgcount) ||
	    !IS_ALIGNED(paddr, pgsize) || paddr > M4U_PA_SIZE - size ||
	    !(prot & (IOMMU_READ | IOMMU_WRITE)))
		return -EINVAL;

	guard(spinlock_irqsave)(&m4u->lock);
	if (m4u->broken)
		return -EIO;

	pte = m4u->pt + (iova >> M4U_PTE_SHIFT);
	for (i = 0; i < pgcount; i++)
		if (pte[i])
			return -EEXIST;
	for (i = 0; i < pgcount; i++) {
		WRITE_ONCE(pte[i], lower_32_bits(paddr) | M4U_PTE_VALID);
		paddr += pgsize;
	}
	ret = mt8377_m4u_sync(m4u, iova, iova + size - 1);
	if (ret) {
		/*
		 * Prevent further walks of a mapping the caller never got.
		 * The context stays quarantined for any stale translations.
		 */
		for (i = 0; i < pgcount; i++)
			WRITE_ONCE(pte[i], 0);
		dma_wmb();
		return ret;
	}

	dom->mapped += pgcount;
	*mapped = size;
	return 0;
}

static size_t mt8377_m4u_unmap(struct iommu_domain *domain, unsigned long iova,
			       size_t pgsize, size_t pgcount,
			       struct iommu_iotlb_gather *gather)
{
	struct mt8377_m4u_domain *dom = to_m4u_domain(domain);
	struct mt8377_m4u *m4u = dom->m4u;
	size_t i, size;
	u32 *pte;

	if (!mt8377_m4u_valid_range(iova, pgsize, pgcount))
		return 0;

	guard(spinlock_irqsave)(&m4u->lock);
	if (m4u->broken)
		return 0;

	pte = m4u->pt + (iova >> M4U_PTE_SHIFT);
	for (i = 0; i < pgcount && pte[i]; i++)
		WRITE_ONCE(pte[i], 0);
	size = i << M4U_PTE_SHIFT;
	if (!size || mt8377_m4u_sync(m4u, iova, iova + size - 1))
		return 0;

	dom->mapped -= i;
	return size;
}

static phys_addr_t mt8377_m4u_iova_to_phys(struct iommu_domain *domain, dma_addr_t iova)
{
	struct mt8377_m4u *m4u = to_m4u_domain(domain)->m4u;
	u32 pte;

	if (iova >= M4U_APERTURE)
		return 0;
	pte = READ_ONCE(m4u->pt[iova >> M4U_PTE_SHIFT]);
	if (!(pte & M4U_PTE_VALID))
		return 0;
	return (pte & M4U_PTE_PA) | (iova & (M4U_PTE_SIZE - 1));
}

/* Call with the local lock and LARB power held. No port may be active. */
static int mt8377_m4u_clear_root(struct mt8377_m4u *m4u)
{
	void __iomem *base = m4u->base;
	int ret;

	ret = mt8377_m4u_invalidate(m4u, 0, U32_MAX);
	if (ret)
		goto failed;
	writel(0, base + M4U_PT_BASE);
	writel(0, base + M4U_CTRL);
	writel(m4u->saved_ivrp, base + M4U_IVRP);
	if ((readl(base + M4U_PT_BASE) & M4U_PT_BASE_MASK) || readl(base + M4U_CTRL) ||
	    (readl(base + M4U_IVRP) & M4U_IVRP_MASK) != m4u->saved_ivrp) {
		ret = -EIO;
		goto failed;
	}
	m4u->running = false;
	return 0;

failed:
	m4u->broken = true;
	return ret;
}

static int mt8377_m4u_start(struct mt8377_m4u *m4u, u32 ports)
{
	void __iomem *base = m4u->base;
	int ret;

	if (!m4u->armed || READ_ONCE(m4u->irq_masked) || m4u->broken || !ports)
		return -EIO;
	if (readl(base + M4U_CTRL) || (readl(base + M4U_PT_BASE) & M4U_PT_BASE_MASK) ||
	    readl(base + M4U_STATUS))
		return -EBUSY;
	ret = mt8377_smi_set_mmu(m4u->larb, 0, 0);
	if (ret)
		return ret;

	m4u->saved_ivrp = readl(base + M4U_IVRP) & M4U_IVRP_MASK;
	/* Route faults to dedicated, aligned memory before enabling MMUEN. */
	dma_wmb();
	m4u->published = true;
	writel(m4u->sink_dma, base + M4U_IVRP);
	writel(M4U_CTRL_TF_REPLACE, base + M4U_CTRL);
	writel(m4u->pt_dma, base + M4U_PT_BASE);
	if ((readl(base + M4U_IVRP) & M4U_IVRP_MASK) != m4u->sink_dma ||
	    readl(base + M4U_CTRL) != M4U_CTRL_TF_REPLACE ||
	    (readl(base + M4U_PT_BASE) & M4U_PT_BASE_MASK) != m4u->pt_dma) {
		ret = -EIO;
		goto undo;
	}

	ret = mt8377_m4u_invalidate(m4u, 0, U32_MAX);
	if (ret)
		goto undo;
	ret = mt8377_smi_set_mmu(m4u->larb, 0, ports);
	if (!ret) {
		m4u->running = true;
		return 0;
	}
	if (ret == -EUCLEAN) {
		m4u->broken = true;
		return ret;
	}

undo:
	mt8377_m4u_clear_root(m4u);
	return ret;
}

static int mt8377_m4u_stop(struct mt8377_m4u *m4u)
{
	int ret;

	ret = mt8377_smi_set_mmu(m4u->larb, m4u->routes, 0);
	if (ret) {
		if (ret == -EUCLEAN)
			m4u->broken = true;
		return ret;
	}
	return mt8377_m4u_clear_root(m4u);
}

static u32 mt8377_m4u_ports(struct device *dev)
{
	struct iommu_fwspec *spec = dev_iommu_fwspec_get(dev);
	u32 ports = 0;
	unsigned int i;

	for (i = 0; i < spec->num_ids; i++)
		ports |= BIT(spec->ids[i]);
	return ports;
}

static void mt8377_m4u_resume_pmu(struct mt8377_m4u *m4u)
{
	/* A monitor error must not undo a successful domain handoff. */
	if (m4u->armed && !m4u->broken && mt8377_pmu_resume(m4u->pmu))
		dev_warn_ratelimited(m4u->dev, "failed to restart M4U counters\n");
}

static int mt8377_m4u_route(struct mt8377_m4u *m4u, u32 ports)
{
	int ret;

	if (m4u->broken)
		return -EIO;
	if (!m4u->routes || !ports) {
		/* The first and last port change MMU_CTRL under the PMU. */
		mt8377_pmu_suspend(m4u->pmu);
		ret = !m4u->routes ? mt8377_m4u_start(m4u, ports) : mt8377_m4u_stop(m4u);
		mt8377_m4u_resume_pmu(m4u);
	} else if ((ports & ~m4u->routes) &&
		 (!m4u->running || !m4u->armed || READ_ONCE(m4u->irq_masked) ||
		  readl(m4u->base + M4U_STATUS)))
		/* Do not admit a new master while the first fault is latched. */
		ret = -EIO;
	else
		ret = mt8377_smi_set_mmu(m4u->larb, m4u->routes, ports);
	if (!ret)
		m4u->routes = ports;
	else if (ret == -EUCLEAN)
		m4u->broken = true;
	return ret;
}

static int mt8377_m4u_attach(struct iommu_domain *domain, struct device *dev,
			     struct iommu_domain *old)
{
	struct mt8377_m4u_domain *dom = to_m4u_domain(domain);
	struct mt8377_m4u *m4u = dev_iommu_priv_get(dev);
	u32 ports = mt8377_m4u_ports(dev);
	bool dma = iommu_is_dma_domain(domain);
	int ret;

	if (dom->m4u != m4u || !ports ||
	    (!dma && domain->type != IOMMU_DOMAIN_UNMANAGED))
		return -EINVAL;
	ret = pm_runtime_resume_and_get(m4u->dev);
	if (ret < 0)
		return ret;

	scoped_guard(spinlock_irqsave, &m4u->lock) {
		/*
		 * DMA clients can complete deferred attachment after stopping
		 * inherited DMA in probe. For explicit handoff require a
		 * populated table and reject the legacy ARM 4 GiB auto-attach.
		 */
		if ((!dma && !dom->mapped) || (m4u->routes & ports))
			ret = -EBUSY;
		else
			ret = mt8377_m4u_route(m4u, m4u->routes | ports);
#ifdef CONFIG_MTK_IOMMU_MT8377_SELFTEST
		if (!ret && dma)
			dev_info(dev, "DMA domain attached on ports %#x, root %#x, mapped %u pages\n",
				 ports, readl(m4u->base + M4U_PT_BASE), dom->mapped);
#endif
	}
	/* DMA clients hold the supplier through the runtime PM link. */
	if ((dma || ret) && !m4u->broken)
		pm_runtime_put(m4u->dev);
	return ret;
}

static const struct iommu_domain_ops mt8377_m4u_domain_ops = {
	.attach_dev = mt8377_m4u_attach,
	.map_pages = mt8377_m4u_map,
	.unmap_pages = mt8377_m4u_unmap,
	.iova_to_phys = mt8377_m4u_iova_to_phys,
	.flush_iotlb_all = mt8377_m4u_flush_all,
	.free = mt8377_m4u_free,
};

#ifdef CONFIG_MTK_IOMMU_MT8377_SELFTEST
/* Exercise the actual IOMMU core with a private, never-published table. */
static int mt8377_m4u_test_table(struct mt8377_m4u *m4u)
{
	struct iommu_domain *domain;
	dma_addr_t pa;
	int ret = -EIO;

	domain = mt8377_m4u_alloc(m4u);
	if (IS_ERR(domain))
		return PTR_ERR(domain);
	domain->type = IOMMU_DOMAIN_UNMANAGED;
	domain->ops = &mt8377_m4u_domain_ops;
	pa = m4u->sink_dma;
	if (iommu_map(domain, SZ_16K, pa, SZ_4K, IOMMU_READ, GFP_KERNEL) ||
	    iommu_iova_to_phys(domain, SZ_16K + 37) != pa + 37 ||
	    iommu_map(domain, SZ_16K, pa, SZ_4K, IOMMU_WRITE, GFP_KERNEL) != -EEXIST ||
	    iommu_map(domain, M4U_APERTURE, pa, SZ_4K, IOMMU_READ, GFP_KERNEL) != -EINVAL ||
	    iommu_map(domain, SZ_4K, M4U_PA_SIZE, SZ_4K, IOMMU_READ, GFP_KERNEL) != -EINVAL ||
	    iommu_map(domain, M4U_APERTURE - SZ_4K, pa, SZ_4K, IOMMU_WRITE, GFP_KERNEL) ||
	    iommu_iova_to_phys(domain, M4U_APERTURE - 1) != pa + SZ_4K - 1 ||
	    iommu_unmap(domain, SZ_16K, SZ_8K) != SZ_4K ||
	    iommu_iova_to_phys(domain, SZ_16K + 1) ||
	    iommu_unmap(domain, M4U_APERTURE - SZ_4K, SZ_4K) != SZ_4K ||
	    to_m4u_domain(domain)->mapped || m4u->published)
		goto out;

	dev_info(m4u->dev, "unpublished 4K page table test passed\n");
	ret = 0;
out:
	iommu_domain_free(domain);
	return ret;
}
#else
static int mt8377_m4u_test_table(struct mt8377_m4u *m4u)
{
	return 0;
}
#endif

static irqreturn_t mt8377_m4u_fault(int irq, void *data)
{
	struct mt8377_m4u *m4u = data;
	struct iommu_domain *domain = NULL;
	void __iomem *base = m4u->base;
	u32 status = readl(base + M4U_STATUS);
	u32 iova, pa;
	bool handled = false;

	/* Mask before clearing. A streaming master can fault repeatedly. */
	disable_irq_nosync(irq);
	WRITE_ONCE(m4u->irq_masked, true);
	if (!(status & M4U_INT_FAULTS)) {
		dev_warn_ratelimited(m4u->dev, "IRQ without M4U fault, masking\n");
		return IRQ_HANDLED;
	}

	iova = readl(base + M4U_FAULT_VA) & M4U_FAULT_VA_MASK;
	pa = readl(base + M4U_INVALID_PA);
	writel(M4U_INT_CLEAR, base + M4U_INT_CONTROL);
	readl(base + M4U_STATUS);

	/*
	 * This M4U records the first faulting page, without a port ID or a
	 * direction. Like mtk_iommu_v1, use the provider and the legacy
	 * interface's zero flags. Callbacks can take the page-table lock.
	 */
	if (status & M4U_TRANSLATION_FAULT) {
		scoped_guard(spinlock_irqsave, &m4u->lock) {
			if (m4u->running)
				domain = m4u->domain;
		}
		if (domain)
			handled = !report_iommu_fault(domain, m4u->dev, iova,
						      IOMMU_FAULT_READ);
	}
	if (!handled || status != M4U_TRANSLATION_FAULT)
		dev_err_ratelimited(m4u->dev, "fault %#x, VA %#x, invalid PA %#x\n",
				    status, iova, pa);
	return IRQ_HANDLED;
}

static int mt8377_m4u_runtime_resume(struct device *dev)
{
	struct mt8377_m4u *m4u = dev_get_drvdata(dev);
	void __iomem *base = m4u->base;
	bool pending;
	int ret;

	/*
	 * LARB resume has checked both banks of port enables before we can
	 * get here. Reject a pre-existing table or interrupt owner as well.
	 * Preserve any latched fault for its owner.
	 */
	if ((readl(base + M4U_PT_BASE) & M4U_PT_BASE_MASK) ||
	    readl(base + M4U_INT_CONTROL) || readl(base + M4U_STATUS)) {
		dev_err(dev, "M4U already configured or fault pending\n");
		return -EBUSY;
	}

	/* A powered-off LARB may leave a stale level in the GIC. */
	ret = irq_set_irqchip_state(m4u->irq, IRQCHIP_STATE_PENDING, false);
	if (ret)
		return ret;
	ret = irq_get_irqchip_state(m4u->irq, IRQCHIP_STATE_PENDING, &pending);
	if (ret)
		return ret;
	if (pending) {
		if (m4u->routes)
			return -EIO;
		mt8377_pmu_suspend(m4u->pmu);
		dev_warn_once(dev, "interrupt asserted with monitor disabled, keeping masked\n");
		return 0;
	}

	writel(M4U_INT_FAULTS, base + M4U_INT_CONTROL);
	if (readl(base + M4U_INT_CONTROL) != M4U_INT_FAULTS) {
		writel(0, base + M4U_INT_CONTROL);
		readl(base + M4U_INT_CONTROL);
		return -EIO;
	}

	m4u->armed = true;
	if (m4u->routes) {
		scoped_guard(spinlock_irqsave, &m4u->lock)
			ret = mt8377_m4u_start(m4u, m4u->routes);
		if (ret) {
			m4u->armed = false;
			writel(0, base + M4U_INT_CONTROL);
			readl(base + M4U_INT_CONTROL);
			return ret;
		}
	}
	enable_irq(m4u->irq);
	mt8377_m4u_resume_pmu(m4u);
	return 0;
}

static int mt8377_m4u_runtime_suspend(struct device *dev)
{
	struct mt8377_m4u *m4u = dev_get_drvdata(dev);

	if (!m4u->armed)
		return 0;
	if (m4u->broken)
		return -EIO;
	mt8377_pmu_suspend(m4u->pmu);
	if (m4u->running) {
		int ret;

		scoped_guard(spinlock_irqsave, &m4u->lock)
			ret = mt8377_m4u_stop(m4u);
		if (ret) {
			mt8377_m4u_resume_pmu(m4u);
			return ret;
		}
	}

	disable_irq(m4u->irq);
	if (m4u->irq_masked) {
		/*
		 * No port is routed and disable_irq() waited for the handler.
		 * Clear any further faults from the same stream before the
		 * next resume, then balance the handler's extra disable.
		 */
		writel(M4U_INT_CLEAR, m4u->base + M4U_INT_CONTROL);
		readl(m4u->base + M4U_STATUS);
		enable_irq(m4u->irq);
		m4u->irq_masked = false;
	}
	writel(0, m4u->base + M4U_INT_CONTROL);
	readl(m4u->base + M4U_INT_CONTROL);
	m4u->armed = false;
	return 0;
}

static int mt8377_m4u_identity_attach(struct iommu_domain *domain, struct device *dev,
				      struct iommu_domain *old)
{
	struct mt8377_m4u *m4u = dev_iommu_priv_get(dev);
	u32 ports = mt8377_m4u_ports(dev);
	bool detach = old && old != domain;
	int ret;

	if (!detach || iommu_is_dma_domain(old)) {
		ret = pm_runtime_resume_and_get(m4u->dev);
		if (ret < 0)
			return ret;
	}

	scoped_guard(spinlock_irqsave, &m4u->lock) {
		if (detach && (m4u->routes & ports) == ports)
			ret = mt8377_m4u_route(m4u, m4u->routes & ~ports);
		else if (detach || (m4u->routes & ports) || m4u->broken)
			ret = -EBUSY;
		else
			ret = mt8377_smi_set_mmu(m4u->larb, m4u->routes, m4u->routes);
	}
	/* No callback for this stream may outlive the client detaching it. */
	if (detach && !ret)
		synchronize_irq(m4u->irq);
	if (!detach || !ret || (iommu_is_dma_domain(old) && !m4u->broken))
		pm_runtime_put(m4u->dev);
	return ret;
}

static const struct iommu_domain_ops mt8377_m4u_identity_ops = {
	.attach_dev = mt8377_m4u_identity_attach,
};

static struct iommu_domain mt8377_m4u_identity = {
	.type = IOMMU_DOMAIN_IDENTITY,
	.ops = &mt8377_m4u_identity_ops,
};

static int mt8377_m4u_def_domain_type(struct device *dev)
{
	if (IS_ENABLED(CONFIG_MTK_IOMMU_MT8377_DMA) && !iommu_default_passthrough())
		return IOMMU_DOMAIN_DMA;
	return IOMMU_DOMAIN_IDENTITY;
}

static bool mt8377_m4u_defer(struct device *dev)
{
	/* A firmware display may still be fetching physical addresses. */
	return mt8377_m4u_def_domain_type(dev) == IOMMU_DOMAIN_DMA;
}

static int mt8377_m4u_of_xlate(struct device *dev, const struct of_phandle_args *spec)
{
	struct mt8377_m4u *m4u;
	struct platform_device *pdev;

	if (spec->args_count != 1)
		return -EINVAL;
	pdev = of_find_device_by_node(spec->np);
	if (!pdev)
		return -EPROBE_DEFER;
	m4u = platform_get_drvdata(pdev);
	put_device(&pdev->dev);
	if (!m4u)
		return -EPROBE_DEFER;
	if (spec->args[0] >= m4u->ports ||
	    (dev_iommu_priv_get(dev) && dev_iommu_priv_get(dev) != m4u))
		return -EINVAL;

	dev_iommu_priv_set(dev, m4u);
	return iommu_fwspec_add_ids(dev, spec->args, 1);
}

static struct iommu_device *mt8377_m4u_probe_device(struct device *dev)
{
	struct mt8377_m4u *m4u = dev_iommu_priv_get(dev);

	if (!m4u)
		return ERR_PTR(-ENODEV);

	if (!device_link_add(dev, m4u->dev, DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME))
		return ERR_PTR(-EINVAL);

	return &m4u->iommu;
}

static void mt8377_m4u_release_device(struct device *dev)
{
	struct mt8377_m4u *m4u = dev_iommu_priv_get(dev);

	device_link_remove(dev, m4u->dev);
}

static struct iommu_group *mt8377_m4u_group(struct device *dev)
{
	struct mt8377_m4u *m4u = dev_iommu_priv_get(dev);

	/* All ports in an arbiter share one translation context. */
	return iommu_group_ref_get(m4u->group);
}

static const struct iommu_ops mt8377_m4u_ops = {
	.probe_device = mt8377_m4u_probe_device,
	.release_device = mt8377_m4u_release_device,
	.device_group = mt8377_m4u_group,
	.of_xlate = mt8377_m4u_of_xlate,
	.def_domain_type = mt8377_m4u_def_domain_type,
	.is_attach_deferred = mt8377_m4u_defer,
	.identity_domain = &mt8377_m4u_identity,
	.release_domain = &mt8377_m4u_identity,
	.domain_alloc_paging = mt8377_m4u_alloc_paging,
	.default_domain_ops = &mt8377_m4u_domain_ops,
};

static int mt8377_m4u_probe(struct platform_device *pdev)
{
	/* Local port numbers are independent of the width of MMUEN0. */
	static const u8 nr_ports[] = {
		M4U_PORT_L0_PCA + 1,
		M4U_PORT_L1_SPI + 1,
		M4U_PORT_L2_VDEC_POST0 + 1,
		M4U_PORT_L3_AUDIO + 1,
	};
	struct device *dev = &pdev->dev;
	struct mt8377_m4u *m4u;
	struct device_node *larb;
	u32 id;
	int ret;

	larb = of_parse_phandle(dev->of_node, "mediatek,larb", 0);
	if (!larb)
		return -EINVAL;
	ret = of_property_read_u32(larb, "mediatek,larb-id", &id);
	of_node_put(larb);
	if (ret || id >= ARRAY_SIZE(nr_ports))
		return -EINVAL;

	m4u = devm_kzalloc(dev, sizeof(*m4u), GFP_KERNEL);
	if (!m4u)
		return -ENOMEM;
	ret = dma_set_mask_and_coherent(dev, M4U_PA_SIZE - 1);
	if (ret)
		return ret;
	mutex_init(&m4u->alloc_lock);
	spin_lock_init(&m4u->lock);
	m4u->dev = dev;
	m4u->ports = nr_ports[id];
	m4u->tags = id < 2 ? 32 : 16;
	m4u->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(m4u->base))
		return PTR_ERR(m4u->base);

	m4u->irq = platform_get_irq(pdev, 0);
	if (m4u->irq < 0)
		return m4u->irq;
	ret = devm_request_irq(dev, m4u->irq, mt8377_m4u_fault, IRQF_NO_AUTOEN,
			       dev_name(dev), m4u);
	if (ret)
		return ret;

	m4u->larb = mtk_smi_larb_get(dev);
	if (IS_ERR_OR_NULL(m4u->larb))
		return dev_err_probe(dev, m4u->larb ? PTR_ERR(m4u->larb) : -ENODEV,
				     "SMI arbiter unavailable\n");
	platform_set_drvdata(pdev, m4u);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return dev_err_probe(dev, ret, "cannot verify M4U bypass\n");
	if (IS_ENABLED(CONFIG_MTK_IOMMU_MT8377_SELFTEST)) {
		ret = mt8377_m4u_test(m4u);
		if (!ret)
			ret = mt8377_m4u_test_table(m4u);
		if (ret) {
			pm_runtime_put_sync_suspend(dev);
			return dev_err_probe(dev, ret, "M4U self-test failed\n");
		}
	}
	pm_runtime_put_sync_suspend(dev);

	m4u->group = iommu_group_alloc();
	if (IS_ERR(m4u->group))
		return PTR_ERR(m4u->group);
	ret = iommu_device_sysfs_add(&m4u->iommu, dev, NULL, "mt8377-m4u%u", id);
	if (ret)
		goto put_group;
	m4u->pmu = mt8377_m4u_pmu_register(dev, m4u->base, id);
	if (IS_ERR(m4u->pmu)) {
		dev_warn(dev, "M4U monitor unavailable: %pe\n", m4u->pmu);
		m4u->pmu = NULL;
	}

	ret = iommu_device_register(&m4u->iommu, &mt8377_m4u_ops, dev);
	if (!ret)
		return 0;

	mt8377_pmu_unregister(m4u->pmu);
	iommu_device_sysfs_remove(&m4u->iommu);
put_group:
	iommu_group_put(m4u->group);
	return ret;
}

static const struct dev_pm_ops mt8377_m4u_pm_ops = {
	RUNTIME_PM_OPS(mt8377_m4u_runtime_suspend, mt8377_m4u_runtime_resume, NULL)
	LATE_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id mt8377_m4u_of_match[] = {
	{ .compatible = "mediatek,mt8377-m4u" },
	{}
};

static struct platform_driver mt8377_m4u_driver = {
	.probe = mt8377_m4u_probe,
	.driver = {
		.name = "mt8377-m4u",
		.of_match_table = mt8377_m4u_of_match,
		.suppress_bind_attrs = true,
		.pm = pm_ptr(&mt8377_m4u_pm_ops),
	},
};
builtin_platform_driver(mt8377_m4u_driver);
