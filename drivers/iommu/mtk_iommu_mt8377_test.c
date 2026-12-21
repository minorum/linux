// SPDX-License-Identifier: GPL-2.0-only
/* Manual DMA API checks on a quiesced MT8377 translation context. */
#include <kunit/test.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/iommu.h>
#include <linux/mm.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#define TEST_SIZE	(PAGE_SIZE + 128)

/* Check both sides of the page boundary and the final partial page. */
static bool mt8377_test_range(struct iommu_domain *dom, dma_addr_t addr,
			      phys_addr_t phys)
{
	unsigned int i;

	for (i = 0; i < TEST_SIZE; i += 64)
		if (iommu_iova_to_phys(dom, addr + i) != phys + i)
			return false;
	return iommu_iova_to_phys(dom, addr + TEST_SIZE - 1) == phys + TEST_SIZE - 1;
}

static bool mt8377_test_unmapped(struct iommu_domain *dom, dma_addr_t addr)
{
	return !iommu_iova_to_phys(dom, addr + 1) &&
	       !iommu_iova_to_phys(dom, addr + TEST_SIZE - 1);
}

static int mt8377_test_alloc(struct kunit *test, struct device *dev, struct iommu_domain *dom,
			      gfp_t gfp, unsigned long attrs, phys_addr_t *backing)
{
	struct sg_table sgt;
	dma_addr_t addr;
	void *ptr;
	int ret;

	if (gfpflags_allow_blocking(gfp)) {
		ptr = dma_alloc_attrs(dev, TEST_SIZE, &addr, gfp, attrs);
	} else {
		guard(irqsave)();
		ptr = dma_alloc_attrs(dev, TEST_SIZE, &addr, gfp, attrs);
	}
	if (!ptr)
		return -ENOMEM;

	ret = dma_get_sgtable_attrs(dev, &sgt, ptr, addr, TEST_SIZE, attrs);
	if (!ret) {
		*backing = sg_phys(sgt.sgl);
		if (sgt.orig_nents != 1 || sgt.sgl->length < TEST_SIZE ||
		    !IS_ALIGNED(addr, PAGE_SIZE) || !IS_ALIGNED(*backing, PAGE_SIZE) ||
		    !mt8377_test_range(dom, addr, *backing) ||
		    memchr_inv(ptr, 0, TEST_SIZE))
			ret = -EIO;
		sg_free_table(&sgt);
	}
	/* Leave nonzero contents for the next allocation from the pool. */
	memset(ptr, 0x5a, TEST_SIZE);
	dma_free_attrs(dev, TEST_SIZE, ptr, addr, attrs);
	if (!mt8377_test_unmapped(dom, addr))
		ret = -EIO;
	kunit_info(test, "coherent atomic=%d contiguous=%d size=%lu iova=%pad result=%d\n",
		   !gfpflags_allow_blocking(gfp), !!(attrs & DMA_ATTR_FORCE_CONTIGUOUS),
		   TEST_SIZE, &addr, ret);
	return ret;
}

static int mt8377_test_stream(struct kunit *test, struct device *dev,
			      struct iommu_domain *dom, gfp_t gfp)
{
	const unsigned int offset = 128;
	const unsigned int first = PAGE_SIZE - offset;
	struct page *page;
	dma_addr_t addr;
	int ret = 0;

	page = alloc_pages(gfp | __GFP_ZERO, 1);
	if (!page)
		return -ENOMEM;
	addr = dma_map_page(dev, page, offset, TEST_SIZE, DMA_TO_DEVICE);
	if (dma_mapping_error(dev, addr)) {
		ret = -ENOMEM;
		goto out;
	}
	if (offset_in_page(addr) != offset ||
	    !mt8377_test_range(dom, addr, page_to_phys(page) + offset))
		ret = -EIO;
	dma_sync_single_for_cpu(dev, addr, TEST_SIZE, DMA_TO_DEVICE);
	/* Contiguous PFNs need not have contiguous kernel mappings. */
	memset_page(page, offset, 0xa5, first);
	memset_page(page + 1, 0, 0xa5, TEST_SIZE - first);
	dma_sync_single_for_device(dev, addr, TEST_SIZE, DMA_TO_DEVICE);
	dma_unmap_page(dev, addr, TEST_SIZE, DMA_TO_DEVICE);
	if (!mt8377_test_unmapped(dom, addr))
		ret = -EIO;
out:
	if (!ret && !!PageHighMem(page) != !!(gfp & __GFP_HIGHMEM))
		ret = -ENOSPC;
	kunit_info(test, "streaming offset=%u size=%lu iova=%pad result=%d highmem=%d pfn=%lx\n",
		   offset, TEST_SIZE, &addr, ret, !!PageHighMem(page), page_to_pfn(page));
	__free_pages(page, 1);
	return ret;
}

/*
 * The KMS fixture stops the only engine on this arbiter. The tests never
 * program a DMA address in a master. Block runtime resume while temporary
 * translations exist, leaving the previously attached table inaccessible.
 */
static int mt8377_test_dma(struct kunit *test, struct device *dev, struct device *m4u)
{
	struct iommu_domain *dom;
	phys_addr_t first, second, contig;
	int ret = -EBUSY;

	guard(device)(dev);
	if (!dev->driver || !dev->iommu || dev->iommu->attach_deferred ||
	    !pm_runtime_suspended(dev) || !pm_runtime_suspended(m4u))
		return -EBUSY;
	dom = iommu_get_domain_for_dev(dev);
	if (!dom || dom->type != IOMMU_DOMAIN_DMA)
		return -ENODEV;

	pm_runtime_disable(dev);
	pm_runtime_disable(m4u);
	if (!pm_runtime_status_suspended(dev) || !pm_runtime_status_suspended(m4u))
		goto enable;

	ret = mt8377_test_alloc(test, dev, dom, GFP_ATOMIC, 0, &first);
	if (ret)
		goto enable;
	ret = mt8377_test_alloc(test, dev, dom, GFP_ATOMIC, 0, &second);
	if (ret)
		goto enable;
	kunit_info(test, "pool reuse=%d\n", first == second);
	ret = mt8377_test_alloc(test, dev, dom, GFP_KERNEL, DMA_ATTR_FORCE_CONTIGUOUS, &contig);
	if (!ret)
		ret = mt8377_test_stream(test, dev, dom, GFP_KERNEL);
	if (!ret && totalhigh_pages())
		ret = mt8377_test_stream(test, dev, dom, GFP_HIGHUSER);
enable:
	pm_runtime_enable(m4u);
	pm_runtime_enable(dev);
	return ret;
}

static int mt8377_test_client(struct kunit *test)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "mediatek,mt8377-dpi");
	struct platform_device *client __free(platform_device_put) =
		np ? of_find_device_by_node(np) : NULL;
	struct device_node *provider __free(device_node) =
		np ? of_parse_phandle(np, "iommus", 0) : NULL;
	struct platform_device *m4u __free(platform_device_put) =
		provider ? of_find_device_by_node(provider) : NULL;

	if (!client || !m4u || !of_device_is_compatible(provider, "mediatek,mt8377-m4u"))
		return -ENODEV;
	return mt8377_test_dma(test, &client->dev, &m4u->dev);
}

static void mt8377_dma_api_test(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, mt8377_test_client(test), 0);
}

static struct kunit_case mt8377_dma_cases[] = {
	KUNIT_CASE(mt8377_dma_api_test),
	{}
};

static struct kunit_suite mt8377_dma_suite = {
	.name = "mt8377-dma",
	.test_cases = mt8377_dma_cases,
};
kunit_test_suite(mt8377_dma_suite);

MODULE_LICENSE("GPL");
