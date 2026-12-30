// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Andrew Haines */

/*
 * KUnit tests of the page tables' addresses, included from pvrsgx_mmu.c: the
 * directory, the PDEs and the PTEs hold the device's bus address of each page,
 * the physical address with no DMA offset (PCI, OMAP) and less it with one
 * (A31: docs/porting/cores/sgx544-a31.md, "The first task ran").
 */

#include <drm/drm_kunit_helpers.h>
#include <kunit/test.h>
#include <linux/sizes.h>

/* Any offset works for the test; a positive one keeps x86's low pages in range. */
#define MMU_TEST_OFFSET	SZ_256M

static struct pvrsgx_device *mmu_test_sdev(struct kunit *test, s64 offset)
{
	struct pvrsgx_device *sdev;
	struct device *dev;

	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	if (offset) {
		/* As dma_direct_set_offset() leaves it; freed with the device. */
		struct bus_dma_region *map = kzalloc_objs(*map, 2);

		KUNIT_ASSERT_NOT_NULL(test, map);
		map[0].cpu_start = 0;
		map[0].dma_start = offset;
		map[0].size = SZ_4G - offset;
		dev->dma_range_map = map;
	}
	sdev = drm_kunit_helper_alloc_drm_device(test, dev, struct pvrsgx_device, base, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sdev);
	return sdev;
}

static void mmu_test_addrs(struct kunit *test, s64 offset)
{
	struct pvrsgx_device *sdev = mmu_test_sdev(test, offset);
	const u32 va = 0x12345000, flags = SGX_MMU_PTE_READONLY;
	struct pvrsgx_mmu *mmu, *fill;
	struct pvrsgx_mmu_pt *pt;
	struct page *page;
	u32 pde, pte;

	page = alloc_page(GFP_KERNEL | __GFP_DMA32);
	KUNIT_ASSERT_NOT_NULL(test, page);
	mmu = pvrsgx_mmu_create(sdev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, mmu);

	KUNIT_EXPECT_EQ(test, pvrsgx_mmu_pd_addr(mmu),
			(u32)(page_to_phys(mmu->pd_page) + offset));

	KUNIT_ASSERT_EQ(test, pvrsgx_mmu_map_pages(mmu, va, &page, 1, flags), 0);
	KUNIT_ASSERT_TRUE(test, pvrsgx_mmu_lookup(mmu, va, &pde, &pte));
	pt = mmu->pt[va >> (SGX_MMU_PAGE_SHIFT + SGX_MMU_PT_SHIFT)];
	KUNIT_ASSERT_NOT_NULL(test, pt);
	KUNIT_EXPECT_EQ(test, pde, (u32)(page_to_phys(pt->page) + offset) | SGX_MMU_PDE_VALID);
	KUNIT_EXPECT_EQ(test, pte, (u32)(page_to_phys(page) + offset) | flags | SGX_MMU_PTE_VALID);
	pvrsgx_mmu_unmap(mmu, va, SGX_MMU_PAGE_SIZE);
	pvrsgx_mmu_destroy(mmu);

	fill = pvrsgx_mmu_create(sdev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, fill);
	KUNIT_ASSERT_EQ(test, pvrsgx_mmu_fill(fill, page, flags), 0);
	/* Every directory entry names the one table, held through entry 0. */
	KUNIT_ASSERT_TRUE(test, pvrsgx_mmu_lookup(fill, va, &pde, &pte));
	KUNIT_EXPECT_EQ(test, pde,
			(u32)(page_to_phys(fill->pt[0]->page) + offset) | SGX_MMU_PDE_VALID);
	pte = fill->pt[0]->cpu[(va >> SGX_MMU_PAGE_SHIFT) & (SGX_MMU_PT_ENTRIES - 1)];
	KUNIT_EXPECT_EQ(test, pte, (u32)(page_to_phys(page) + offset) | flags | SGX_MMU_PTE_VALID);
	pvrsgx_mmu_destroy(fill);
	__free_page(page);
}

/* No offset: the physical address, as before there was one. */
static void mmu_test_phys(struct kunit *test)
{
	mmu_test_addrs(test, 0);
}

static void mmu_test_offset(struct kunit *test)
{
	mmu_test_addrs(test, MMU_TEST_OFFSET);
}

static struct kunit_case pvrsgx_mmu_test_cases[] = {
	KUNIT_CASE(mmu_test_phys),
	KUNIT_CASE(mmu_test_offset),
	{}
};

static struct kunit_suite pvrsgx_mmu_test_suite = {
	.name = "powervr_sgx_mmu",
	.test_cases = pvrsgx_mmu_test_cases,
};

kunit_test_suite(pvrsgx_mmu_test_suite);
