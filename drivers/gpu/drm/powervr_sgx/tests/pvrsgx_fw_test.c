// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * KUnit tests of the microkernel file's checks,
 * included from pvrsgx_fw.c so they reach its static functions.
 */

#include <kunit/test.h>

#define T_IMAGE		256
#define T_ENTRIES	2
#define T_PATCHES	2
#define T_SIZE		(UKFW_HEADER_MIN + 8 * (T_ENTRIES + T_PATCHES) + T_IMAGE)

struct ukfw_test_file {
	struct ukfw_header h;
	struct ukfw_pair entries[T_ENTRIES];
	struct ukfw_pair patches[T_PATCHES];
	u8 image[T_IMAGE];
};

static_assert(sizeof(struct ukfw_header) == UKFW_HEADER_MIN);
static_assert(sizeof(struct ukfw_test_file) == T_SIZE);

/* A good file: event entry at 0, two patches, the image a counting pattern. */
static struct ukfw_test_file *ukfw_good(struct kunit *test)
{
	struct ukfw_test_file *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	for (u32 i = 0; i < T_IMAGE; i++)
		t->image[i] = i;
	t->h.magic[0] = cpu_to_le32(UKFW_MAGIC0);
	t->h.magic[1] = cpu_to_le32(UKFW_MAGIC1);
	t->h.header_size = cpu_to_le32(offsetof(struct ukfw_test_file, image));
	t->h.interface = cpu_to_le32(1 << 16);
	t->h.features = cpu_to_le32(PVRSGX_UKFW_CLEANUP_V2);
	t->h.image_size = cpu_to_le32(T_IMAGE);
	t->h.n_entries = cpu_to_le32(T_ENTRIES);
	t->h.entries_off = cpu_to_le32(offsetof(struct ukfw_test_file, entries));
	t->h.n_patches = cpu_to_le32(T_PATCHES);
	t->h.patches_off = cpu_to_le32(offsetof(struct ukfw_test_file, patches));
	t->h.format = cpu_to_le32(1 << 16);
	t->h.isa = cpu_to_le32(UKFW_ISA_USSE1);
	t->entries[0] = (struct ukfw_pair){ cpu_to_le32(0), cpu_to_le32(0) };
	t->entries[1] = (struct ukfw_pair){ cpu_to_le32(2), cpu_to_le32(0x40) };
	t->patches[0] = (struct ukfw_pair){ cpu_to_le32(8), cpu_to_le32(UKFW_TA3DCTL) };
	t->patches[1] = (struct ukfw_pair){ cpu_to_le32(0x48), cpu_to_le32(UKFW_HOSTCTL) };
	return t;
}

static void ukfw_seal(struct ukfw_test_file *t)
{
	t->h.image_crc32 = cpu_to_le32(~crc32_le(~0, t->image, T_IMAGE));
}

static int ukfw_try(struct kunit *test, struct ukfw_test_file *t, size_t size)
{
	struct pvrsgx_fw f = {};
	const char *why = "";
	int err = ukfw_parse((const u8 *)t, size, &f, &why);

	kunit_info(test, "%d %s\n", err, err == -EINVAL ? why : "");
	if (!err) {
		KUNIT_EXPECT_EQ(test, f.image_size, T_IMAGE);
		KUNIT_EXPECT_EQ(test, f.features, PVRSGX_UKFW_CLEANUP_V2);
		KUNIT_EXPECT_EQ(test, f.n_entries, T_ENTRIES);
		KUNIT_EXPECT_EQ(test, f.entries[1][0], 2);
		KUNIT_EXPECT_EQ(test, f.entries[1][1], 0x40);
		KUNIT_EXPECT_EQ(test, f.patches[1][1], UKFW_HOSTCTL);
		KUNIT_EXPECT_MEMEQ(test, f.image, t->image, T_IMAGE);
	}
	kfree(f.entries);
	kfree(f.patches);
	kfree(f.image);
	return err;
}

static void ukfw_test_good(struct kunit *test)
{
	struct ukfw_test_file *t = ukfw_good(test);

	ukfw_seal(t);
	KUNIT_EXPECT_EQ(test, ukfw_try(test, t, T_SIZE), 0);
}

static void ukfw_test_not_ours(struct kunit *test)
{
	struct ukfw_test_file *t = ukfw_good(test);

	ukfw_seal(t);
	t->h.magic[1] = 0;
	KUNIT_EXPECT_EQ(test, ukfw_try(test, t, T_SIZE), -ENOENT);
	KUNIT_EXPECT_EQ(test, ukfw_try(test, t, UKFW_HEADER_MIN - 1), -ENOENT);
}

static void ukfw_test_crc(struct kunit *test)
{
	struct ukfw_test_file *t = ukfw_good(test);

	ukfw_seal(t);
	t->image[100] ^= 1;
	KUNIT_EXPECT_EQ(test, ukfw_try(test, t, T_SIZE), -EINVAL);
}

/* Format 0 (older files) and any 1.x load; another major doesn't. */
static void ukfw_test_format(struct kunit *test)
{
	static const struct { u32 format; int err; } cases[] = {
		{ 0, 0 }, { 1 << 16 | 3, 0 }, { 2 << 16, -EINVAL }, { 3, -EINVAL },
	};

	for (u32 i = 0; i < ARRAY_SIZE(cases); i++) {
		struct ukfw_test_file *t = ukfw_good(test);

		t->h.format = cpu_to_le32(cases[i].format);
		ukfw_seal(t);
		KUNIT_EXPECT_EQ_MSG(test, ukfw_try(test, t, T_SIZE), cases[i].err, "case %u", i);
	}
}

/* isa 0 (older files) and 1 load; 2 parses but is not a USSE1 core's; 3 doesn't. */
static void ukfw_test_isa(struct kunit *test)
{
	static const struct { u32 isa; int err; bool usse1; } cases[] = {
		{ 0, 0, true }, { 1, 0, true }, { 2, 0, false }, { 3, -EINVAL, false },
	};

	for (u32 i = 0; i < ARRAY_SIZE(cases); i++) {
		struct ukfw_test_file *t = ukfw_good(test);

		t->h.isa = cpu_to_le32(cases[i].isa);
		ukfw_seal(t);
		KUNIT_EXPECT_EQ_MSG(test, ukfw_try(test, t, T_SIZE), cases[i].err, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, ukfw_isa_ok(PVRSGX_ISA_SGX545, cases[i].isa),
				    cases[i].usse1, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, ukfw_isa_ok(PVRSGX_ISA_USSE2, cases[i].isa),
				    cases[i].isa == UKFW_ISA_USSE2, "case %u", i);
	}
}

/*
 * The master's events for the event program: all, or with the TA's left to
 * the host none of those.
 */
static void ukfw_test_master_events(struct kunit *test)
{
	u32 v = pvrsgx_fw_master_events(PVRSGX_UKFW_HOST_TA_EVENTS);

	KUNIT_EXPECT_EQ(test, pvrsgx_fw_master_events(0), SGX544_CR_MASTER_EVENT_PDS_ENABLE_RAW);
	KUNIT_EXPECT_EQ(test, v & SGX544_CR_MASTER_EVENT_PDS_ENABLE_TA_MASK, 0);
	/* pages freed (b0) and the render's end (b18) stay the microkernel's */
	KUNIT_EXPECT_EQ(test, v & (BIT(0) | BIT(18)), BIT(0) | BIT(18));
	/* with the DPM's events the host's too, b0 as well */
	v = pvrsgx_fw_master_events(PVRSGX_UKFW_HOST_EVENTS);
	KUNIT_EXPECT_EQ(test, v & SGX544_CR_MASTER_EVENT_PDS_ENABLE_HOST_MASK, 0);
	KUNIT_EXPECT_EQ(test, v & BIT(18), BIT(18));
}

static void ukfw_test_header(struct kunit *test)
{
	static const struct { u32 off, val; } bad[] = {
		{ offsetof(struct ukfw_header, interface), 2 << 16 },	/* unknown major */
		{ offsetof(struct ukfw_header, features),
		  PVRSGX_UKFW_HOST_EVENTS << 1 },	/* past the known features */
		{ offsetof(struct ukfw_header, header_size), 0x58 },	/* below the minimum */
		{ offsetof(struct ukfw_header, header_size), 0x84 },	/* not 8-aligned */
		{ offsetof(struct ukfw_header, image_size), 0 },
		{ offsetof(struct ukfw_header, image_size), T_IMAGE + 8 },	/* past the end */
		{ offsetof(struct ukfw_header, image_size), 0x1001 },	/* not 8-aligned */
		{ offsetof(struct ukfw_header, n_entries), 0 },		/* no event entry */
		{ offsetof(struct ukfw_header, n_entries), 65 },
		{ offsetof(struct ukfw_header, entries_off), T_SIZE - 8 },	/* past the end */
		{ offsetof(struct ukfw_header, patches_off), 2 },	/* misaligned table */
	};

	for (u32 i = 0; i < ARRAY_SIZE(bad); i++) {
		struct ukfw_test_file *t = ukfw_good(test);

		*(__le32 *)((u8 *)&t->h + bad[i].off) = cpu_to_le32(bad[i].val);
		ukfw_seal(t);
		KUNIT_EXPECT_EQ_MSG(test, ukfw_try(test, t, T_SIZE), -EINVAL, "case %u", i);
	}
}

static void ukfw_test_tables(struct kunit *test)
{
	static const struct { bool entry; u32 idx, a, b; } bad[] = {
		{ true, 0, 1, 0 },		/* no program 0 left */
		{ true, 1, UKFW_PROG_WORKER + 1, 0x40 },	/* program out of range */
		{ true, 1, 2, T_IMAGE },	/* entry past the image */
		{ true, 1, 2, 0x44 },		/* entry not on an instruction */
		{ false, 0, T_IMAGE - 4, UKFW_TA3DCTL },	/* patch past the image */
		{ false, 0, 0xc, UKFW_TA3DCTL },	/* patch not on an instruction */
		{ false, 1, 0x48, 0 },		/* value 0 */
		{ false, 1, 0x48, UKFW_EMITPDS + 1 },	/* unknown value */
	};

	for (u32 i = 0; i < ARRAY_SIZE(bad); i++) {
		struct ukfw_test_file *t = ukfw_good(test);
		struct ukfw_pair *p = bad[i].entry ? &t->entries[bad[i].idx] :
						     &t->patches[bad[i].idx];

		*p = (struct ukfw_pair){ cpu_to_le32(bad[i].a), cpu_to_le32(bad[i].b) };
		ukfw_seal(t);
		KUNIT_EXPECT_EQ_MSG(test, ukfw_try(test, t, T_SIZE), -EINVAL, "case %u", i);
	}
}

/* The SGX544's: a worker entry (program 5) and the emitted program's patch. */
static void ukfw_test_worker(struct kunit *test)
{
	struct ukfw_test_file *t = ukfw_good(test);
	struct pvrsgx_fw f = {};
	const char *why = "";

	t->entries[1] = (struct ukfw_pair){ cpu_to_le32(UKFW_PROG_WORKER), cpu_to_le32(0x28) };
	t->patches[1] = (struct ukfw_pair){ cpu_to_le32(0x48), cpu_to_le32(UKFW_EMITPDS) };
	ukfw_seal(t);
	KUNIT_EXPECT_EQ(test, ukfw_parse((const u8 *)t, T_SIZE, &f, &why), 0);
	KUNIT_EXPECT_EQ(test, f.entries[1][0], UKFW_PROG_WORKER);
	KUNIT_EXPECT_EQ(test, f.entries[1][1], 0x28);
	KUNIT_EXPECT_EQ(test, f.patches[1][1], UKFW_EMITPDS);
	kfree(f.entries);
	kfree(f.patches);
	kfree(f.image);
}

static struct kunit_case pvrsgx_fw_test_cases[] = {
	KUNIT_CASE(ukfw_test_good),
	KUNIT_CASE(ukfw_test_not_ours),
	KUNIT_CASE(ukfw_test_crc),
	KUNIT_CASE(ukfw_test_format),
	KUNIT_CASE(ukfw_test_isa),
	KUNIT_CASE(ukfw_test_header),
	KUNIT_CASE(ukfw_test_master_events),
	KUNIT_CASE(ukfw_test_tables),
	KUNIT_CASE(ukfw_test_worker),
	{}
};

static struct kunit_suite pvrsgx_fw_test_suite = {
	.name = "powervr_sgx_fw",
	.test_cases = pvrsgx_fw_test_cases,
};

kunit_test_suite(pvrsgx_fw_test_suite);
