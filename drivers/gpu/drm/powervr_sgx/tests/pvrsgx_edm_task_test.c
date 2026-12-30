// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Andrew Haines */

/*
 * KUnit tests of the bring-up EDM task (debugfs edm_task), included from
 * pvrsgx_edm_task.c: its parameter line, and a run on an SGX544MP2 window of
 * plain memory.
 */

#include <drm/drm_kunit_helpers.h>
#include <kunit/test.h>
#include <linux/sizes.h>

#define EDM_TEST_MAX_WR	256

static struct {
	u32 n;
	u32 reg[EDM_TEST_MAX_WR];
	u32 val[EDM_TEST_MAX_WR];
} edm_test_log;

static void edm_test_wr(struct pvrsgx_device *sdev, u32 reg, u32 val)
{
	u32 n = edm_test_log.n++;

	if (n < EDM_TEST_MAX_WR) {
		edm_test_log.reg[n] = reg;
		edm_test_log.val[n] = val;
	}
}

static int edm_test_find(u32 from, u32 reg, u32 val)
{
	for (u32 i = from; i < min(edm_test_log.n, EDM_TEST_MAX_WR); i++)
		if (edm_test_log.reg[i] == reg && edm_test_log.val[i] == val)
			return i;
	return -1;
}

struct edm_test_ctx {
	struct pvrsgx_device *sdev;
	struct pvrsgx_edm_task *t;
	u32 *regs;
};

static int edm_test_init(struct kunit *test)
{
	struct edm_test_ctx *c = kunit_kzalloc(test, sizeof(*c), GFP_KERNEL);
	struct pvrsgx_device *sdev;
	struct device *dev;

	KUNIT_ASSERT_NOT_NULL(test, c);
	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sdev = drm_kunit_helper_alloc_drm_device(test, dev, struct pvrsgx_device, base, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sdev);
	c->regs = kunit_kzalloc(test, SZ_64K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, c->regs);
	sdev->regs = (void __iomem __force *)c->regs;
	sdev->family = pvrsgx_core_family_get(544);
	KUNIT_ASSERT_NOT_NULL(test, sdev->family);
	KUNIT_ASSERT_NOT_NULL(test, sdev->family->edm_task);
	sdev->cr = sdev->family->regs;
	sdev->num_cores = 2;
	sdev->hw_only = true;
	KUNIT_ASSERT_EQ(test, pvrsgx_kmem_pool_init(sdev), 0);
	sdev->kernel_mmu = pvrsgx_mmu_create(sdev);
	sdev->idle_mmu = pvrsgx_mmu_create(sdev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sdev->kernel_mmu);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sdev->idle_mmu);
	c->t = edm_create(sdev);
	KUNIT_ASSERT_NOT_NULL(test, c->t);
	c->sdev = sdev;
	test->priv = c;
	return 0;
}

static void edm_test_exit(struct kunit *test)
{
	struct edm_test_ctx *c = test->priv;

	if (!c)
		return;
	c->sdev->test_wr = NULL;
	edm_destroy(c->t);
	pvrsgx_mmu_destroy(c->sdev->idle_mmu);
	pvrsgx_mmu_destroy(c->sdev->kernel_mmu);
	pvrsgx_kmem_pool_fini(c->sdev);
}

/* Parse a copy of s (strsep writes into it). */
static int edm_test_parse(struct kunit *test, struct pvrsgx_edm_task *t, const char *s,
			  unsigned int *act)
{
	char *buf = kunit_kstrdup(test, s, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, buf);
	return edm_parse(t, buf, act);
}

/*
 * The defaults are the core entry's and the fact sheet's; a line sets all of
 * its keys or none.
 */
static void edm_test_parse_line(struct kunit *test)
{
	struct edm_test_ctx *c = test->priv;
	struct pvrsgx_edm_task *t = c->t;
	struct edm_layout l;
	unsigned int act;
	int err;

	KUNIT_EXPECT_EQ(test, t->p.data0, 1);
	KUNIT_EXPECT_EQ(test, t->p.data1, 0x00012001);
	KUNIT_EXPECT_EQ(test, t->p.enable, 0x2200c000);
	KUNIT_EXPECT_EQ(test, t->p.pds_data, 12);
	KUNIT_EXPECT_EQ(test, t->p.wait_ms, 100);
	KUNIT_EXPECT_EQ(test, t->p.fill, 0x5a5a5a5a);
	KUNIT_EXPECT_TRUE(test, t->p.unit_bytes);
	KUNIT_EXPECT_FALSE(test, t->p.bank0);

	edm_layout(c->sdev, &t->p, &l);
	KUNIT_EXPECT_EQ(test, l.page, 0x30000000);
	KUNIT_EXPECT_EQ(test, l.probe, 0x32000000);
	KUNIT_EXPECT_EQ(test, l.event_pds_base, 0x30000800);
	/* 64-byte units, data master 3 at b26. */
	KUNIT_EXPECT_EQ(test, l.cb15, 0x0cc00000);
	/* The words that ran the first task: code base 15, offset 0, no b21. */
	KUNIT_EXPECT_EQ(test, l.doutu[0], 0x0000000f);
	KUNIT_EXPECT_EQ(test, l.doutu[1], 0x04000000);
	KUNIT_EXPECT_EQ(test, l.doutu[2], 1);

	err = edm_test_parse(test, t,
			     "code=00000000,F8040140 code_off=0x100 data1=5 bank=bank0 run\n",
			     &act);
	KUNIT_EXPECT_EQ(test, err, 0);
	KUNIT_EXPECT_EQ(test, act, EDM_ACT_RUN_FLAG);
	KUNIT_EXPECT_EQ(test, t->ncode, 2);
	KUNIT_EXPECT_EQ(test, t->code[1], 0xf8040140);
	KUNIT_EXPECT_EQ(test, t->p.data1, 5);
	KUNIT_EXPECT_TRUE(test, t->p.bank0);
	edm_layout(c->sdev, &t->p, &l);
	KUNIT_EXPECT_EQ(test, l.doutu[0], 0x0000100f);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "unit=instr", &act), 0);
	edm_layout(c->sdev, &t->p, &l);
	KUNIT_EXPECT_EQ(test, l.doutu[0], 0x0000020f);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "doutu0=0x1234 cb15=7 reset", &act), 0);
	KUNIT_EXPECT_EQ(test, act, EDM_ACT_RESET_FLAG);
	edm_layout(c->sdev, &t->p, &l);
	KUNIT_EXPECT_EQ(test, l.doutu[0], 0x1234);
	KUNIT_EXPECT_EQ(test, l.cb15, 7);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "doutu0=auto cb15=auto", &act), 0);
	edm_layout(c->sdev, &t->p, &l);
	KUNIT_EXPECT_EQ(test, l.doutu[0], 0x0000020f);
	KUNIT_EXPECT_EQ(test, l.cb15, 0x0cc00000);

	/* Refused, and nothing of the line taken. */
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 code=1", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 pds_off=8", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 pds_data=8", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 code_off=0x800", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 code_off=0x1ffc", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 pds_off=0x1fd0", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 wait_ms=0", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 bank=core1", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 pte=0x20", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "data0=9 jump", &act), -EINVAL);
	KUNIT_EXPECT_EQ(test, t->p.data0, 1);
	KUNIT_EXPECT_EQ(test, t->ncode, 2);

	/* The area is two pages: the code and the PDS program on pages of their own. */
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "code_off=0x1ff8 pds_off=0", &act), 0);
	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "code_off=0 pds_off=0x1000", &act), 0);
	edm_layout(c->sdev, &t->p, &l);
	KUNIT_EXPECT_EQ(test, l.event_pds_base, 0x30001000);

	KUNIT_EXPECT_EQ(test, edm_test_parse(test, t, "defaults", &act), 0);
	KUNIT_EXPECT_EQ(test, t->p.pds_off, 0x800);
	KUNIT_EXPECT_FALSE(test, t->p.bank0);
	KUNIT_EXPECT_EQ(test, t->p.data1, 0x00012001);
	KUNIT_EXPECT_EQ(test, t->ncode, 2);
}

/*
 * A run on plain memory: a latched fault cleared first, the program's area as
 * the fact sheet's event PDS wants it, the registers in order through core 0's
 * bank, the enable cleared after, and nothing written to core 1's bank. The
 * idle values (edm_busy pair equal and nonzero, FLUSH_COMPLETE) aren't a
 * wedge; a BIF fault left in core 0 is, and makes the next run reset first.
 */
static void edm_test_run(struct kunit *test)
{
	struct edm_test_ctx *c = test->priv;
	struct pvrsgx_edm_task *t = c->t;
	const u32 core0 = 0x8000;
	unsigned int act;
	u32 *page;
	int at, err;

	err = edm_test_parse(test, t,
			     "code=0f800000,fc200000,00000000,f8040140 wait_ms=1 prereset=never",
			     &act);
	KUNIT_ASSERT_EQ(test, err, 0);
	/* At idle (the fact sheet). */
	for (int i = 0; i < 3; i++) {
		u32 b = edm_bank(c->sdev, i);

		c->regs[(b + 0x0b10) / 4] = 0x00010000;
		c->regs[(b + 0x0b1c) / 4] = 0x00010000;
		c->regs[(b + SGX_CR_BIF_INT_STAT) / 4] = SGX_CR_BIF_INT_STAT_FLUSH_COMPLETE;
	}
	memset(&edm_test_log, 0, sizeof(edm_test_log));
	c->sdev->test_wr = edm_test_wr;
	KUNIT_ASSERT_EQ(test, edm_run(t), 0);
	c->sdev->test_wr = NULL;
	KUNIT_EXPECT_LE(test, edm_test_log.n, EDM_TEST_MAX_WR);

	/* CLEAR_FAULT pulsed in bank 0 and core 0 before the kick, BIF_CTRL left 0. */
	at = edm_test_find(0, 0x0c00, 0x10);
	KUNIT_EXPECT_GE(test, at, 0);
	KUNIT_EXPECT_GE(test, edm_test_find(at, 0x0c00, 0), 0);
	at = edm_test_find(0, core0 + 0x0c00, 0x10);
	KUNIT_EXPECT_GE(test, at, 0);
	KUNIT_EXPECT_GE(test, edm_test_find(at, core0 + 0x0c00, 0), 0);
	KUNIT_EXPECT_GT(test, edm_test_find(0, core0 + 0x0ac0, 1), at);
	KUNIT_EXPECT_EQ(test, c->regs[0x0c00 / 4], 0);
	KUNIT_EXPECT_EQ(test, c->regs[(core0 + 0x0c00) / 4], 0);

	page = t->code_mem.cpu;
	KUNIT_EXPECT_EQ(test, t->code_mem.dev_addr, 0x30000000);
	KUNIT_EXPECT_EQ(test, t->probe_mem.dev_addr, 0x32000000);
	KUNIT_EXPECT_EQ(test, page[0], 0x0f800000);
	KUNIT_EXPECT_EQ(test, page[3], 0xf8040140);
	/* 8-word blocks: DS0[0], DS0[1], then DS1[0] at word 8; code from word 12. */
	KUNIT_EXPECT_EQ(test, page[0x200], 0x0000000f);
	KUNIT_EXPECT_EQ(test, page[0x201], 0x04000000);
	KUNIT_EXPECT_EQ(test, page[0x208], 1);
	KUNIT_EXPECT_EQ(test, page[0x20c], 0x07000305);
	KUNIT_EXPECT_EQ(test, page[0x20d], 0xaf000000);
	KUNIT_EXPECT_EQ(test, ((u32 *)t->probe_mem.cpu)[0], 0x5a5a5a5a);
	KUNIT_EXPECT_EQ(test, t->snap[1023], 0x5a5a5a5a);

	at = edm_test_find(0, 0x0a48, 0x0cc00000);
	KUNIT_EXPECT_GE(test, at, 0);
	KUNIT_EXPECT_GE(test, edm_test_find(0, core0 + 0x0a48, 0x0cc00000), 0);
	at = edm_test_find(at, core0 + 0x0a68, 0x30000800);
	KUNIT_EXPECT_GE(test, at, 0);
	KUNIT_EXPECT_GE(test, edm_test_find(at, core0 + 0x0a6c, 1), 0);
	KUNIT_EXPECT_GE(test, edm_test_find(at, core0 + 0x0a70, 0x00012001), 0);
	at = edm_test_find(at, core0 + 0x0a58, 0x2200c000);
	KUNIT_EXPECT_GE(test, at, 0);
	at = edm_test_find(at, core0 + 0x0ac0, 1);
	KUNIT_EXPECT_GE(test, at, 0);
	KUNIT_EXPECT_GE(test, edm_test_find(at, core0 + 0x0a58, 0), 0);
	KUNIT_EXPECT_EQ(test, c->regs[(core0 + 0x0a58) / 4], 0);
	/* No reset (prereset=never), and core 1's bank untouched. */
	KUNIT_EXPECT_LT(test, edm_test_find(0, 0x4080, 0x57f), 0);
	for (u32 i = 0; i < min(edm_test_log.n, EDM_TEST_MAX_WR); i++)
		KUNIT_EXPECT_LT(test, edm_test_log.reg[i], 0xc000);
	KUNIT_EXPECT_TRUE(test, t->res.valid);
	KUNIT_EXPECT_TRUE(test, t->res.kicked);
	KUNIT_EXPECT_TRUE(test, t->res.stale_map);
	KUNIT_EXPECT_FALSE(test, t->res.wedged);
	KUNIT_EXPECT_EQ(test, t->res.nbanks, 3);

	/* The edm_busy pair apart: a task in flight. */
	c->regs[(core0 + 0x0b1c) / 4] = 0x00010001;
	KUNIT_ASSERT_EQ(test, edm_run(t), 0);
	KUNIT_EXPECT_TRUE(test, t->res.wedged);
	KUNIT_EXPECT_STREQ(test, t->res.wedged_why, "edm_busy pair differs in core 0");
	c->regs[(core0 + 0x0b1c) / 4] = 0x00010000;

	/* A fault left in core 0 (requestor b13): wedged, and the next run (auto) resets first. */
	c->regs[(core0 + SGX_CR_BIF_INT_STAT) / 4] = 0x00092000;
	KUNIT_ASSERT_EQ(test, edm_test_parse(test, t, "prereset=auto bank=bank0", &act), 0);
	KUNIT_ASSERT_EQ(test, edm_run(t), 0);
	KUNIT_EXPECT_TRUE(test, t->res.wedged);
	KUNIT_EXPECT_TRUE(test, t->wedged);
	KUNIT_EXPECT_STREQ(test, t->res.wedged_why, "BIF fault in core 0");
	c->regs[(core0 + SGX_CR_BIF_INT_STAT) / 4] = 0;
	memset(&edm_test_log, 0, sizeof(edm_test_log));
	c->sdev->test_wr = edm_test_wr;
	KUNIT_ASSERT_EQ(test, edm_run(t), 0);
	c->sdev->test_wr = NULL;
	KUNIT_EXPECT_STREQ(test, t->res.reset_why, "the last run looked wedged");
	at = edm_test_find(0, 0x4080, 0x57f);
	KUNIT_EXPECT_GE(test, at, 0);
	/* bank=bank0: the event PDS and the kick through bank 0 only. */
	KUNIT_EXPECT_GE(test, edm_test_find(at, 0x0a68, 0x30000800), 0);
	KUNIT_EXPECT_GE(test, edm_test_find(at, 0x0ac0, 1), 0);
	KUNIT_EXPECT_LT(test, edm_test_find(at, core0 + 0x0ac0, 1), 0);
	KUNIT_EXPECT_FALSE(test, t->res.wedged);
	KUNIT_EXPECT_EQ(test, t->res.run, 4);

	/* No code, no run. */
	t->ncode = 0;
	KUNIT_EXPECT_EQ(test, edm_run(t), -ENODATA);
}

static struct kunit_case pvrsgx_edm_task_test_cases[] = {
	KUNIT_CASE(edm_test_parse_line),
	KUNIT_CASE(edm_test_run),
	{}
};

static struct kunit_suite pvrsgx_edm_task_test_suite = {
	.name = "powervr_sgx_edm_task",
	.init = edm_test_init,
	.exit = edm_test_exit,
	.test_cases = pvrsgx_edm_task_test_cases,
};

kunit_test_suite(pvrsgx_edm_task_test_suite);
