// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * KUnit tests of a render target's tiling numbers, included from
 * pvrsgx_render.c: 720x480 at 1 and 4 samples, against the numbers that
 * render that window correctly.
 */

#include <kunit/test.h>

static void rt_test_720x480_1x(struct kunit *test)
{
	struct pvrsgx_rt_numbers n;

	rt_numbers(&n, 720, 480, 1, 5);
	KUNIT_EXPECT_EQ(test, n.te_aa, 0);	/* the SGX545 ORs in its 0x20000000 at the kick */
	KUNIT_EXPECT_EQ(test, n.mtile1, 0x82010018);
	KUNIT_EXPECT_EQ(test, n.mtile2, 0x02010018);
	KUNIT_EXPECT_EQ(test, n.te_screen, 0x0001d016);
	KUNIT_EXPECT_EQ(test, n.mt_tiles, 0x40);
	KUNIT_EXPECT_EQ(test, n.rt_flags, 0x88);
	KUNIT_EXPECT_EQ(test, n.padx, 0x20);
	KUNIT_EXPECT_EQ(test, n.rt_mt_tiles >> 4, 4);
	KUNIT_EXPECT_EQ(test, n.rt_mt_tiles * 0xc, 0x300);
	KUNIT_EXPECT_EQ(test, n.region_bytes, 0x3000);
	KUNIT_EXPECT_EQ(test, n.tailptr_bytes, 0x1000);
	/* ZLS control 0x001710b4 with the client's bits 0x00171004 */
	KUNIT_EXPECT_EQ(test, (n.zls_xt - 1) << 3, 0xb0);
}

/* The SGX530's 16x16 tiles: the vendor stack's 64x64 TA command on an OMAP3630 board. */
static void rt_test_sgx530_64x64(struct kunit *test)
{
	struct pvrsgx_rt_numbers n;

	rt_numbers(&n, 64, 64, 1, 4);
	KUNIT_EXPECT_EQ(test, n.te_screen, 0x00003003);
	KUNIT_EXPECT_EQ(test, n.mtile1, 0x01004004);
	KUNIT_EXPECT_EQ(test, n.mtile2, 0x01004004);
	KUNIT_EXPECT_EQ(test, n.mt_tiles, 0x10);
}

static void rt_test_720x480_4x(struct kunit *test)
{
	struct pvrsgx_rt_numbers n;

	rt_numbers(&n, 720, 480, 4, 5);
	KUNIT_EXPECT_EQ(test, n.te_aa | 0x20000000, 0xe0000000);
	KUNIT_EXPECT_EQ(test, n.mtile1, 0x8180c012);
	KUNIT_EXPECT_EQ(test, n.mtile2, 0x02010018);
	KUNIT_EXPECT_EQ(test, n.te_screen, 0x0001d016);
	KUNIT_EXPECT_EQ(test, n.mt_tiles, 0x30);
	KUNIT_EXPECT_EQ(test, n.rt_flags, 0xeaa26e26);
	KUNIT_EXPECT_EQ(test, n.padx, 0x30);
	KUNIT_EXPECT_EQ(test, n.rt_mt_tiles >> 4, 0xc);
	KUNIT_EXPECT_EQ(test, n.rt_mt_tiles * 0xc, 0x900);
	KUNIT_EXPECT_EQ(test, n.region_bytes, 0x9000);
	KUNIT_EXPECT_EQ(test, n.tailptr_bytes, 0x4000);
	/* ZLS control 0x0017116c */
	KUNIT_EXPECT_EQ(test, (n.zls_xt - 1) << 3, 0x168);
}

#if IS_ENABLED(CONFIG_DEBUG_FS)
/* debugfs tracking: a swap takes a reference and hands the old one back to be put. */
static void rt_test_dbg_track(struct kunit *test)
{
	struct pvrsgx_rt_dataset *a = kunit_kzalloc(test, sizeof(*a), GFP_KERNEL);
	struct pvrsgx_rt_dataset *b = kunit_kzalloc(test, sizeof(*b), GFP_KERNEL);
	struct pvrsgx_render_dbg d = {};

	KUNIT_ASSERT_NOT_NULL(test, a);
	KUNIT_ASSERT_NOT_NULL(test, b);
	spin_lock_init(&d.lock);
	kref_init(&a->ref);
	kref_init(&b->ref);
	KUNIT_EXPECT_NULL(test, dbg_track(&d, a));
	KUNIT_EXPECT_EQ(test, kref_read(&a->ref), 2);
	dbg_kicked(&d, a, 0x2c0, 1);
	KUNIT_EXPECT_PTR_EQ(test, d.kicked, (const void *)a);
	/* the same dataset again: one more reference, its kick kept */
	KUNIT_EXPECT_PTR_EQ(test, dbg_track(&d, a), a);
	KUNIT_EXPECT_EQ(test, kref_read(&a->ref), 3);
	KUNIT_EXPECT_PTR_EQ(test, d.kicked, (const void *)a);
	/* another dataset: the old one comes back, the kick is forgotten */
	KUNIT_EXPECT_PTR_EQ(test, dbg_track(&d, b), a);
	KUNIT_EXPECT_EQ(test, kref_read(&b->ref), 2);
	KUNIT_EXPECT_NULL(test, d.kicked);
	KUNIT_EXPECT_PTR_EQ(test, d.rtds, b);
}
#endif

/*
 * When the one free list is loaded as new: the pages in use and the reserve
 * don't fit, or enough scenes.
 */
static void rt_test_pb_list_due(struct kunit *test)
{
	const u32 pages = 0x1022, room = pages - pages / PVRSGX_OVL_LIST_RESERVE_DIV;

	KUNIT_EXPECT_FALSE(test, pvrsgx_pb_list_due(pages, 0, 0));
	KUNIT_EXPECT_FALSE(test, pvrsgx_pb_list_due(pages, room, PVRSGX_OVL_LIST_SCENES_MAX - 1));
	KUNIT_EXPECT_TRUE(test, pvrsgx_pb_list_due(pages, room + 1, 1));
	KUNIT_EXPECT_TRUE(test, pvrsgx_pb_list_due(pages, 1, PVRSGX_OVL_LIST_SCENES_MAX));
	/* a count below 0, as 16 bits: never trusted */
	KUNIT_EXPECT_TRUE(test, pvrsgx_pb_list_due(pages, 0xffff, 1));
	/* the smallest buffer the tests use: 400 pages, 200 of them the reserve */
	KUNIT_EXPECT_FALSE(test, pvrsgx_pb_list_due(400, 200, 1));
	KUNIT_EXPECT_TRUE(test, pvrsgx_pb_list_due(400, 201, 1));
}

/*
 * A DPM that knows whose each page is: scenes take pages from the list's head, and a release
 * returns the pages of the scene whose state it has, as the SGX544's does.
 */
#define OWN_FIRST	0x10u
#define OWN_PAGES	40u
#define OWN_SCENE	15u	/* two scenes and not a third: pages are used again at once */
#define OWN_PB_STATE	0x1000u	/* the ended scene's state page */
#define OWN_TA_STATE	0x2000u	/* the TA's */
#define OWN_NONE	0u
#define OWN_LINK(prev, next)	((u32)(prev) << 16 | (next))

struct own_dpm {
	struct kunit *test;
	u32 links[OWN_FIRST + OWN_PAGES];
	u16 taken[16][OWN_SCENE], order[OWN_PAGES];
	u32 owner[OWN_FIRST + OWN_PAGES];	/* the scene that has the page, or OWN_NONE */
	u32 head, tail, used, order_pages;
	u32 state, pb_state, ta_state;		/* the scene whose state is where */
};

static u32 *own_page(struct own_dpm *d, u32 page)
{
	return page == OWN_PB_STATE ? &d->pb_state : &d->ta_state;
}

static int own_store(void *priv, u32 page)
{
	struct own_dpm *d = priv;

	*own_page(d, page) = d->state;
	return 0;
}

static int own_clear(void *priv)
{
	((struct own_dpm *)priv)->state = OWN_NONE;
	return 0;
}

static int own_load(void *priv, u32 page)
{
	struct own_dpm *d = priv;

	d->state = *own_page(d, page);
	return 0;
}

static int own_release(void *priv)
{
	struct own_dpm *d = priv;

	if (d->state == OWN_NONE)
		return 0;
	for (u32 i = 0; i < OWN_SCENE; i++) {
		u32 p = d->taken[d->state][i];

		d->links[d->tail] = OWN_LINK(d->links[d->tail] >> 16, p);
		d->links[p] = OWN_LINK(d->tail, 0xffff);
		d->owner[p] = OWN_NONE;
		d->tail = p;
		d->used--;
	}
	return 0;
}

static const struct pvrsgx_pb_release_ops own_ops = {
	.store = own_store, .clear = own_clear, .load = own_load, .release = own_release,
};

static struct own_dpm *own_new(struct kunit *test)
{
	struct own_dpm *d = kunit_kzalloc(test, sizeof(*d), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, d);
	d->test = test;
	d->head = OWN_FIRST;
	d->tail = OWN_FIRST + OWN_PAGES - 1;
	for (u32 p = d->head; p <= d->tail; p++)
		d->links[p] = OWN_LINK(p - 1, p + 1);
	return d;
}

/* Scene @s's TA. The number of pages it was given that another scene still has. */
static u32 own_ta(struct own_dpm *d, u32 s)
{
	u32 p = d->head, wrong = 0;

	for (d->order_pages = 0; ; p = d->links[p] & 0xffff) {
		d->order[d->order_pages++] = p;
		if (p == d->tail)
			break;
	}
	for (u32 i = 0; i < OWN_SCENE; i++) {
		p = d->head;
		wrong += d->owner[p] != OWN_NONE;
		d->owner[p] = s;
		d->taken[s][i] = p;
		d->head = d->links[p] & 0xffff;
		d->used++;
	}
	d->state = s;
	return wrong;
}

static const char *own_check(struct own_dpm *d)
{
	struct pvrsgx_pb_list l = {
		.links = d->links, .first = OWN_FIRST, .last = OWN_FIRST + OWN_PAGES - 1,
		.head = d->head, .tail = d->tail, .used = d->used,
		.order = d->order, .order_pages = d->order_pages,
		.seen = kunit_kcalloc(d->test, BITS_TO_LONGS(OWN_PAGES), sizeof(long), GFP_KERNEL),
	};

	KUNIT_ASSERT_NOT_NULL(d->test, l.seen);
	return pvrsgx_pb_list_check(&l);
}

/* Scenes that each bin beside the 3D of the one before: every release is of the ended scene. */
static void rt_test_pb_release(struct kunit *test)
{
	struct own_dpm *d = own_new(test);

	for (u32 s = 1; s < ARRAY_SIZE(d->taken); s++) {
		KUNIT_EXPECT_EQ_MSG(test, own_ta(d, s), 0, "scene %u was given pages in use", s);
		if (s > 1)
			KUNIT_EXPECT_EQ(test, pvrsgx_pb_release_run(&own_ops, d, OWN_PB_STATE,
								    OWN_TA_STATE), 0);
		KUNIT_EXPECT_NULL(test, own_check(d));
		KUNIT_EXPECT_EQ(test, d->used, OWN_SCENE);
		/* the TA's state is the DPM's again; the hand-over moves it to the PB's page */
		KUNIT_EXPECT_EQ(test, d->state, s);
		own_store(d, OWN_PB_STATE);
	}
}

/* A release of the state as it is, after a later TA: the check names it, the next TA meets it. */
static void rt_test_pb_release_wrong(struct kunit *test)
{
	struct own_dpm *d = own_new(test);

	KUNIT_EXPECT_EQ(test, own_ta(d, 1), 0);
	own_store(d, OWN_PB_STATE);
	KUNIT_EXPECT_EQ(test, own_ta(d, 2), 0);
	KUNIT_EXPECT_EQ(test, pvrsgx_pb_release_run(&own_ops, d, OWN_PB_STATE, 0), 0);
	KUNIT_EXPECT_STREQ(test, own_check(d), "has a page of the scene just binned");
	/* links and count alone are right */
	d->order_pages = 0;
	KUNIT_EXPECT_NULL(test, own_check(d));
}

/* A release that returns nothing, as with a state that isn't whole: links and count are right. */
static void rt_test_pb_release_none(struct kunit *test)
{
	struct own_dpm *d = own_new(test);

	KUNIT_EXPECT_EQ(test, own_ta(d, 1), 0);
	d->pb_state = OWN_NONE;
	KUNIT_EXPECT_EQ(test, own_ta(d, 2), 0);
	KUNIT_EXPECT_EQ(test, pvrsgx_pb_release_run(&own_ops, d, OWN_PB_STATE, OWN_TA_STATE), 0);
	KUNIT_EXPECT_STREQ(test, own_check(d), "lacks pages of an ended scene");
}

/* The other faults of a list. */
static void rt_test_pb_list_check(struct kunit *test)
{
	struct own_dpm *d = own_new(test);

	KUNIT_EXPECT_NULL(test, own_check(d));
	d->used = 1;
	KUNIT_EXPECT_STREQ(test, own_check(d), "and the count disagree");
	d->used = 0;
	d->links[OWN_FIRST + 5] = OWN_LINK(OWN_FIRST + 4, OWN_FIRST + 2);
	KUNIT_EXPECT_STREQ(test, own_check(d), "has a page twice");
	d->links[OWN_FIRST + 5] = OWN_LINK(OWN_FIRST + 4, OWN_FIRST + OWN_PAGES);
	KUNIT_EXPECT_STREQ(test, own_check(d), "leaves the PB");
}

static struct kunit_case pvrsgx_rt_test_cases[] = {
	KUNIT_CASE(rt_test_pb_release),
	KUNIT_CASE(rt_test_pb_release_wrong),
	KUNIT_CASE(rt_test_pb_release_none),
	KUNIT_CASE(rt_test_pb_list_check),
	KUNIT_CASE(rt_test_720x480_1x),
	KUNIT_CASE(rt_test_720x480_4x),
	KUNIT_CASE(rt_test_sgx530_64x64),
	KUNIT_CASE(rt_test_pb_list_due),
#if IS_ENABLED(CONFIG_DEBUG_FS)
	KUNIT_CASE(rt_test_dbg_track),
#endif
	{}
};

static struct kunit_suite pvrsgx_rt_test_suite = {
	.name = "powervr_sgx_rt",
	.test_cases = pvrsgx_rt_test_cases,
};

kunit_test_suite(pvrsgx_rt_test_suite);
