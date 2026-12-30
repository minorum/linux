// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Andrew Haines */

/* KUnit tests of an MP part's reset, included from pvrsgx_device.c. */

#include <drm/drm_kunit_helpers.h>
#include <kunit/test.h>
#include <linux/sizes.h>

#define MP_TEST_MAX_WR	128

static struct {
	u32 n;
	u32 reg[MP_TEST_MAX_WR];
	u32 val[MP_TEST_MAX_WR];
} mp_test_wr_log;

static void mp_test_wr(struct pvrsgx_device *sdev, u32 reg, u32 val)
{
	u32 n = mp_test_wr_log.n++;

	if (n < MP_TEST_MAX_WR) {
		mp_test_wr_log.reg[n] = reg;
		mp_test_wr_log.val[n] = val;
	}
}

/* The index of the first write of val to reg at or after from, or -1. */
static int mp_test_find(u32 from, u32 reg, u32 val)
{
	for (u32 i = from; i < min(mp_test_wr_log.n, MP_TEST_MAX_WR); i++)
		if (mp_test_wr_log.reg[i] == reg && mp_test_wr_log.val[i] == val)
			return i;
	return -1;
}

/*
 * The SGX544MP2's reset, on a window of plain memory: the master's clock
 * writes, the soft-reset pulse, the units' clock gating through bank 0, then
 * BIF_CTRL cleared (its reset value bypasses the MMU), the same directory
 * lists and BIF_BANK0 through bank 0 and both cores' banks, and the
 * invalidate through BIF_CTRL_INVAL. Nothing goes through the single-core
 * SOFT_RESET, and BIF_CTRL is written only with 0.
 */
static void mp_test_reset(struct kunit *test)
{
	static const struct {
		u32 reg, val;
	} order[] = {
		{ 0x4000, 0x00000001 }, { 0x4020, 0x000002aa }, { 0x4004, 0x0000000a },
		{ 0x4080, 0x0000057f }, { 0x4c00, 0 }, { 0x4080, 0 },
		{ 0x0000, 0x002aaaaa }, { 0x0004, 0x0a8a8aaa },
		{ 0x0c00, 0 }, { 0x8c00, 0 }, { 0xcc00, 0 },
	};
	static const u32 banks[] = { 0x0000, 0x8000, 0xc000 };
	struct pvrsgx_device *sdev;
	struct device *dev;
	u32 *regs;
	int at = 0;

	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sdev = drm_kunit_helper_alloc_drm_device(test, dev, struct pvrsgx_device, base, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sdev);
	regs = kunit_kzalloc(test, SZ_64K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	sdev->regs = (void __iomem __force *)regs;
	sdev->family = pvrsgx_core_family_get(544);
	KUNIT_ASSERT_NOT_NULL(test, sdev->family);
	KUNIT_ASSERT_NOT_NULL(test, sdev->family->mp);
	KUNIT_EXPECT_EQ(test, sdev->family->mp->window, SZ_64K);
	sdev->cr = sdev->family->regs;
	sdev->num_cores = 2;
	KUNIT_EXPECT_EQ(test, pvrsgx_core_bank(sdev, 0), 0x8000);
	KUNIT_EXPECT_EQ(test, pvrsgx_core_bank(sdev, 1), 0xc000);

	KUNIT_ASSERT_EQ(test, pvrsgx_kmem_pool_init(sdev), 0);
	sdev->kernel_mmu = pvrsgx_mmu_create(sdev);
	sdev->idle_mmu = pvrsgx_mmu_create(sdev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sdev->kernel_mmu);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sdev->idle_mmu);

	memset(&mp_test_wr_log, 0, sizeof(mp_test_wr_log));
	sdev->test_wr = mp_test_wr;
	pvrsgx_reset(sdev, false);
	sdev->test_wr = NULL;
	KUNIT_EXPECT_LE(test, mp_test_wr_log.n, MP_TEST_MAX_WR);

	for (int i = 0; i < ARRAY_SIZE(order); i++) {
		at = mp_test_find(at, order[i].reg, order[i].val);
		KUNIT_ASSERT_GE_MSG(test, at, 0, "write %d (0x%04x = 0x%08x) missing or late",
				    i, order[i].reg, order[i].val);
		at++;
	}
	/* In bank 0 and the core banks; the master's own reset and BIF are at 0x4xxx. */
	for (u32 i = 0; i < min(mp_test_wr_log.n, MP_TEST_MAX_WR); i++) {
		u32 r = mp_test_wr_log.reg[i] & (SGX544MP_BANK_SIZE - 1);

		if ((mp_test_wr_log.reg[i] & ~(SGX544MP_BANK_SIZE - 1)) == SGX544MP_BANK_SIZE)
			continue;
		KUNIT_EXPECT_NE(test, r, SGX_CR_SOFT_RESET);
		if (r == SGX_CR_BIF_CTRL)
			KUNIT_EXPECT_EQ(test, mp_test_wr_log.val[i], 0);
	}
	for (int b = 0; b < ARRAY_SIZE(banks); b++) {
		for (u32 i = 0; i < 8; i++)
			KUNIT_EXPECT_EQ(test, regs[(banks[b] + sgx_cr_bif_dir_list_base(i)) / 4],
					pvrsgx_reset_bif_value(sdev, i));
		KUNIT_EXPECT_EQ(test, regs[(banks[b] + SGX_CR_BIF_BANK0) / 4], 7);
		/* Before the bank's directory lists. */
		KUNIT_EXPECT_LT(test, mp_test_find(0, banks[b] + SGX_CR_BIF_CTRL, 0),
				mp_test_find(0, banks[b] + sgx_cr_bif_dir_list_base(0),
					     pvrsgx_reset_bif_value(sdev, 0)));
		/* Pulsed: set, then back to 0. */
		KUNIT_EXPECT_GE(test, mp_test_find(at, banks[b] + 0x0c34, 0x8), at);
		KUNIT_EXPECT_EQ(test, regs[(banks[b] + 0x0c34) / 4], 0);
	}
	KUNIT_EXPECT_EQ(test, pvrsgx_reset_bif_value(sdev, 7),
			pvrsgx_mmu_pd_addr(sdev->kernel_mmu));
	KUNIT_EXPECT_EQ(test, pvrsgx_reset_bif_value(sdev, 0),
			pvrsgx_mmu_pd_addr(sdev->idle_mmu));
	KUNIT_EXPECT_EQ(test, pvrsgx_reset_bif_value(sdev, 3), 0);

	pvrsgx_mmu_destroy(sdev->idle_mmu);
	pvrsgx_mmu_destroy(sdev->kernel_mmu);
	pvrsgx_kmem_pool_fini(sdev);
}

static struct kunit_case pvrsgx_mp_test_cases[] = {
	KUNIT_CASE(mp_test_reset),
	{}
};

static struct kunit_suite pvrsgx_mp_test_suite = {
	.name = "powervr_sgx_mp",
	.test_cases = pvrsgx_mp_test_cases,
};

kunit_test_suite(pvrsgx_mp_test_suite);
