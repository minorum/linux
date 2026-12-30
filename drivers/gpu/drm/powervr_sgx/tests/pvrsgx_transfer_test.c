// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Andrew Haines */

/*
 * KUnit tests of the SGX544 render job's translation, included from
 * pvrsgx_transfer.c: the transfer with the region and TA extensions that the
 * render command, its kick and the RT dataset's size become.
 */

#include <kunit/test.h>

#define T_BG_BLOCK		0x3e000200ULL
#define T_REGIONS		0x3e001000ULL
#define T_VDM			0x3e002000ULL
#define T_PIXEL_EVENT		0x2e000100ULL
#define T_PIXEL_EVENT_ROWS	4
#define T_BG_DEPTH_F32		0x3f800000	/* 1.0 */
#define T_WIDTH_PX		100	/* 4 tiles of 32, the last partly covered */
#define T_HEIGHT_PX		64	/* 2 tiles of 32 */
#define T_LAST_TILE_X		3
#define T_LAST_TILE_Y		1

static void good_render(struct pvrsgx_cmd_render_all *r, u64 *present)
{
	memset(r, 0, sizeof(*r));
	r->base.pixel_event_pds_addr = T_PIXEL_EVENT;
	r->base.pixel_event_pds_rows = T_PIXEL_EVENT_ROWS;
	r->base.bg_depth_f32 = T_BG_DEPTH_F32;
	r->sgx544_render.bg_block_addr = T_BG_BLOCK;
	r->sgx544_render.region_headers_addr = T_REGIONS;
	*present = BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_RENDER);
}

/* With a TA kick: the transfer with both extensions, over the whole target. */
static void transfer_test_render_ta(struct kunit *test)
{
	struct drm_powervr_sgx_cmd_ta_kick kick = { .vdm_base = T_VDM };
	struct pvrsgx_cmd_transfer_all *x = kunit_kzalloc(test, sizeof(*x), GFP_KERNEL);
	struct pvrsgx_cmd_render_all *r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	u64 rp, xp;

	KUNIT_ASSERT_NOT_NULL(test, x);
	KUNIT_ASSERT_NOT_NULL(test, r);
	good_render(r, &rp);
	KUNIT_ASSERT_EQ(test, pvrsgx_transfer_sgx544_from_render(r, rp, &kick, T_WIDTH_PX,
								 T_HEIGHT_PX, x, &xp), 0);
	KUNIT_EXPECT_EQ(test, xp, BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_TRANSFER_REGIONS) |
				  BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_TA));
	KUNIT_EXPECT_EQ(test, x->base.bg_block_addr, T_BG_BLOCK);
	KUNIT_EXPECT_EQ(test, x->base.pixel_event_pds_addr, T_PIXEL_EVENT);
	KUNIT_EXPECT_EQ(test, x->base.pixel_event_pds_rows, T_PIXEL_EVENT_ROWS);
	KUNIT_EXPECT_EQ(test, x->base.bg_depth_f32, T_BG_DEPTH_F32);
	KUNIT_EXPECT_EQ(test, x->base.first_tile_x, 0);
	KUNIT_EXPECT_EQ(test, x->base.first_tile_y, 0);
	KUNIT_EXPECT_EQ(test, x->base.last_tile_x, T_LAST_TILE_X);
	KUNIT_EXPECT_EQ(test, x->base.last_tile_y, T_LAST_TILE_Y);
	KUNIT_EXPECT_EQ(test, x->sgx544_transfer_regions.region_headers_addr, T_REGIONS);
	KUNIT_EXPECT_EQ(test, x->sgx544_ta.vdm_addr, T_VDM);
	KUNIT_EXPECT_EQ(test, x->sgx544_ta.width, T_WIDTH_PX);
	KUNIT_EXPECT_EQ(test, x->sgx544_ta.height, T_HEIGHT_PX);
	/* What the transfer's own cross-field checks say of it. */
	KUNIT_EXPECT_EQ(test, pvrsgx_check_transfer(&pvrsgx_cmd_core_sgx544, x), 0);
}

/* No TA kick: a 3D-only render, the region extension alone. */
static void transfer_test_render_3d_only(struct kunit *test)
{
	struct pvrsgx_cmd_transfer_all *x = kunit_kzalloc(test, sizeof(*x), GFP_KERNEL);
	struct pvrsgx_cmd_render_all *r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	u64 rp, xp;

	KUNIT_ASSERT_NOT_NULL(test, x);
	KUNIT_ASSERT_NOT_NULL(test, r);
	good_render(r, &rp);
	KUNIT_ASSERT_EQ(test, pvrsgx_transfer_sgx544_from_render(r, rp, NULL, T_WIDTH_PX,
								 T_HEIGHT_PX, x, &xp), 0);
	KUNIT_EXPECT_EQ(test, xp, BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_TRANSFER_REGIONS));
	KUNIT_EXPECT_EQ(test, x->sgx544_ta.vdm_addr, 0);
	KUNIT_EXPECT_EQ(test, x->sgx544_transfer_regions.region_headers_addr, T_REGIONS);
	KUNIT_EXPECT_EQ(test, pvrsgx_check_transfer(&pvrsgx_cmd_core_sgx544, x), 0);
}

/* What the core cannot run yet, and a render without its extension. */
static void transfer_test_render_refused(struct kunit *test)
{
	struct pvrsgx_cmd_transfer_all *x = kunit_kzalloc(test, sizeof(*x), GFP_KERNEL);
	struct pvrsgx_cmd_render_all *r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	u64 rp, xp;

	KUNIT_ASSERT_NOT_NULL(test, x);
	KUNIT_ASSERT_NOT_NULL(test, r);
	good_render(r, &rp);
	KUNIT_EXPECT_EQ(test, pvrsgx_transfer_sgx544_from_render(r, 0, NULL, T_WIDTH_PX,
								 T_HEIGHT_PX, x, &xp), -EINVAL);
	KUNIT_EXPECT_EQ(test, pvrsgx_transfer_sgx544_from_render(r, rp, NULL, 0, T_HEIGHT_PX,
								 x, &xp), -EINVAL);
	r->base.depth_addr = T_BG_BLOCK;
	KUNIT_EXPECT_EQ(test, pvrsgx_transfer_sgx544_from_render(r, rp, NULL, T_WIDTH_PX,
								 T_HEIGHT_PX, x, &xp), -EOPNOTSUPP);
	r->base.depth_addr = 0;
	r->base.stencil_addr = T_BG_BLOCK;
	KUNIT_EXPECT_EQ(test, pvrsgx_transfer_sgx544_from_render(r, rp, NULL, T_WIDTH_PX,
								 T_HEIGHT_PX, x, &xp), -EOPNOTSUPP);
	r->base.stencil_addr = 0;
	r->base.depth_bias_units = 1;
	KUNIT_EXPECT_EQ(test, pvrsgx_transfer_sgx544_from_render(r, rp, NULL, T_WIDTH_PX,
								 T_HEIGHT_PX, x, &xp), -EOPNOTSUPP);
}

/* The scene's plan: the TA's 0x0218 per kick, and the steps in the hardware's order. */
#define T_VDM_STEP		0x100
#define T_TILES_X		4
#define T_TILES_Y		2
#define T_REGION_BOUND		0x00030001	/* (4 - 1) << 16 | (2 - 1) */
#define T_TA_FLAGS_DRAW		0x01000000	/* the working draw kick's, read back */
#define T_TA_FLAGS_CLOSE	0x01400000	/* the working closing kick's */
#define T_CORE_STRIDE		0x300
#define T_CORES			2	/* the A31's SGX544MP2 */
#define T_CORES_ONE		1
#define T_CORE_STRIDE_MISALIGNED	(T_CORE_STRIDE + 8)
/* Under one array's T_TILES_X * T_TILES_Y * 12 bytes, though aligned. */
#define T_CORE_STRIDE_OVERLAP	0x50
/* T_TILES_X * T_TILES_Y entries, aligned: short of the 4 x 4 macrotiles' 64 */
#define T_CORE_STRIDE_UNPADDED	0x60

static void t_vdms(u64 *vdm)
{
	for (u32 k = 0; k < PVRSGX_SGX544_MAX_TA_KICKS; k++)
		vdm[k] = T_VDM + k * T_VDM_STEP;
}

/* The steps as letters: B begin, C clear, L load, K kick, S store, H hand-over. */
static const char t_step_letter[] = {
	[PVRSGX_SGX544_TA_STEP_BEGIN] = 'B',
	[PVRSGX_SGX544_TA_STEP_FIRST_CLEAR] = 'C',
	[PVRSGX_SGX544_TA_STEP_LOAD] = 'L',
	[PVRSGX_SGX544_TA_STEP_KICK] = 'K',
	[PVRSGX_SGX544_TA_STEP_STORE] = 'S',
	[PVRSGX_SGX544_TA_STEP_HANDOVER] = 'H',
};

#define T_STEPS_MAX	(2 * PVRSGX_SGX544_TA_MAX_STEPS + 1)

static void t_plan_steps(const struct pvrsgx_sgx544_ta_scene *s, char *out)
{
	u32 n = 0;

	for (u32 i = 0; i < s->nsteps; i++) {
		out[n++] = t_step_letter[s->step[i].op];
		out[n++] = '0' + s->step[i].kick;
	}
	out[n] = 0;
}

static void transfer_test_scene_plan(struct kunit *test)
{
	struct pvrsgx_sgx544_ta_scene *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	u64 vdm[PVRSGX_SGX544_MAX_TA_KICKS];
	char steps[T_STEPS_MAX];

	KUNIT_ASSERT_NOT_NULL(test, s);
	t_vdms(vdm);

	/* A closing kick alone: the clear, then the kick, no store or load. */
	KUNIT_ASSERT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, 1, T_REGIONS, 0, T_TILES_X,
						    T_TILES_Y, 1), 0);
	t_plan_steps(s, steps);
	KUNIT_EXPECT_STREQ(test, steps, "B0C0K0H0");
	KUNIT_EXPECT_EQ(test, s->kick[0].ta_flags, T_TA_FLAGS_CLOSE);
	KUNIT_EXPECT_EQ(test, s->kick[0].vdm, (u32)T_VDM);
	KUNIT_EXPECT_EQ(test, s->region_bound, T_REGION_BOUND);
	KUNIT_EXPECT_EQ(test, s->ncores, PVRSGX_SGX544_TA_CORES);
	KUNIT_EXPECT_EQ(test, s->region_headers[0], (u32)T_REGIONS);

	/* The working scene: a draw kick, its store, the load, the closing kick. */
	KUNIT_ASSERT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, 2, T_REGIONS, 0, T_TILES_X,
						    T_TILES_Y, 1), 0);
	t_plan_steps(s, steps);
	KUNIT_EXPECT_STREQ(test, steps, "B0C0K0S0L1K1H0");
	KUNIT_EXPECT_EQ(test, s->kick[0].ta_flags, T_TA_FLAGS_DRAW);
	KUNIT_EXPECT_EQ(test, s->kick[1].ta_flags, T_TA_FLAGS_CLOSE);
	KUNIT_EXPECT_EQ(test, s->kick[1].vdm, (u32)(T_VDM + T_VDM_STEP));

	/* The most: three draws, each stored and loaded back, then the close. */
	KUNIT_ASSERT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, PVRSGX_SGX544_MAX_TA_KICKS,
						    T_REGIONS,
						    0, T_TILES_X, T_TILES_Y, 1), 0);
	t_plan_steps(s, steps);
	KUNIT_EXPECT_STREQ(test, steps, "B0C0K0S0L1K1S1L2K2S2L3K3H0");
	for (u32 k = 0; k + 1 < PVRSGX_SGX544_MAX_TA_KICKS; k++)
		KUNIT_EXPECT_EQ(test, s->kick[k].ta_flags, T_TA_FLAGS_DRAW);
	KUNIT_EXPECT_EQ(test, s->kick[PVRSGX_SGX544_MAX_TA_KICKS - 1].ta_flags, T_TA_FLAGS_CLOSE);

	/* Per-core arrays: every core's, a stride apart. */
	KUNIT_ASSERT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, 1, T_REGIONS, T_CORE_STRIDE,
						    T_TILES_X, T_TILES_Y, 1), 0);
	KUNIT_EXPECT_EQ(test, s->ncores, T_CORES);
	KUNIT_EXPECT_EQ(test, s->region_headers[0], (u32)T_REGIONS);
	KUNIT_EXPECT_EQ(test, s->region_headers[1], (u32)(T_REGIONS + T_CORE_STRIDE));

	/* No kick, too many, an empty target, a stride misaligned or overlapping. */
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, 0, T_REGIONS, 0, T_TILES_X,
						    T_TILES_Y, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, s->nsteps, 0);
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm,
						    PVRSGX_SGX544_MAX_TA_KICKS + 1, T_REGIONS, 0,
						    T_TILES_X, T_TILES_Y, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, 1, T_REGIONS, 0, 0,
						    T_TILES_Y, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, 1, T_REGIONS,
						    T_CORE_STRIDE_MISALIGNED,
						    T_TILES_X, T_TILES_Y, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, 1, T_REGIONS,
						    T_CORE_STRIDE_OVERLAP,
						    T_TILES_X, T_TILES_Y, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, 1, T_REGIONS,
						    T_CORE_STRIDE_UNPADDED,
						    T_TILES_X, T_TILES_Y, 1), -EINVAL);

	/* A stride on a one-core part, or one past the most cores laid out. */
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES_ONE, vdm, 1, T_REGIONS,
						    T_CORE_STRIDE,
						    T_TILES_X, T_TILES_Y, 1), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_plan(s, PVRSGX_SGX544_MAX_CORES + 1, vdm, 1,
						    T_REGIONS, T_CORE_STRIDE, T_TILES_X,
						    T_TILES_Y, 1), -EOPNOTSUPP);
	/* One array on a one-core part. */
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES_ONE, vdm, 1, T_REGIONS, 0,
						    T_TILES_X, T_TILES_Y, 1), 0);
}

/*
 * The tiling: the 2 x 2 grid of 4-tile macrotiles at 64 x 64 and 256 x 256
 * (the values the TA worked with first), 512 x 512's, and the 4 x 4 grid from
 * 640 x 480 up to the panel's 2048 x 1536 (sgx544-a31.md, round 32).
 */
static void transfer_test_tiling(struct kunit *test)
{
	static const struct {
		u32 tiles_x, tiles_y, grid, mt_x, mt_y, entries, mtile_x, mtile_y, samples;
	} cases[] = {
		{ 2, 2, 2, 4, 4, 64, 0x01004004, 0x01004004, 1 },
		{ 8, 8, 2, 4, 4, 64, 0x01004004, 0x01004004, 1 },
		{ 16, 16, 2, 8, 8, 256, 0x02008008, 0x02008008, 1 },
		{ 16, 8, 2, 8, 4, 128, 0x02008008, 0x01004004, 1 },
		{ 20, 15, 4, 8, 4, 512, 0x82010018, 0x0100800c, 1 },
		{ 64, 48, 4, 16, 12, 3072, 0x84020030, 0x03018024, 1 },
		/* 4x: a side of 2 units at 64 x 64; 256 entries at 256 x 256 */
		{ 2, 2, 2, 2, 2, 64, 0x00802002, 0x00802002, PVRSGX_SGX544_MS_SAMPLES },
		{ 8, 8, 2, 4, 4, 256, 0x01004004, 0x01004004, PVRSGX_SGX544_MS_SAMPLES },
	};
	struct pvrsgx_sgx544_tiling t;

	for (u32 i = 0; i < ARRAY_SIZE(cases); i++) {
		pvrsgx_sgx544_tiling(cases[i].tiles_x, cases[i].tiles_y, cases[i].samples, &t);
		KUNIT_EXPECT_EQ(test, t.grid, cases[i].grid);
		KUNIT_EXPECT_EQ(test, t.mt_x, cases[i].mt_x);
		KUNIT_EXPECT_EQ(test, t.mt_y, cases[i].mt_y);
		KUNIT_EXPECT_EQ(test, t.entries, cases[i].entries);
		KUNIT_EXPECT_EQ(test, t.mtile_x, cases[i].mtile_x);
		KUNIT_EXPECT_EQ(test, t.mtile_y, cases[i].mtile_y);
		KUNIT_EXPECT_EQ(test, t.mt_tiles, cases[i].mt_x * cases[i].mt_y);
	}
}

/* A recording of the steps the runner calls, and the one made to fail. */
struct t_run {
	char log[T_STEPS_MAX];
	u32 n;
	char fail;	/* the step letter that returns -ETIMEDOUT, or 0 */
};

static int t_rec(void *priv, char c, u32 k)
{
	struct t_run *r = priv;

	r->log[r->n++] = c;
	r->log[r->n++] = '0' + k;
	r->log[r->n] = 0;
	return c == r->fail ? -ETIMEDOUT : 0;
}

static int t_begin(void *p, const struct pvrsgx_sgx544_ta_scene *s)
{
	return t_rec(p, 'B', 0);
}

static int t_clear(void *p, const struct pvrsgx_sgx544_ta_scene *s)
{
	return t_rec(p, 'C', 0);
}

static int t_load(void *p, const struct pvrsgx_sgx544_ta_scene *s, u32 k)
{
	return t_rec(p, 'L', k);
}

static int t_kick(void *p, const struct pvrsgx_sgx544_ta_scene *s, u32 k)
{
	return t_rec(p, 'K', k);
}

static int t_store(void *p, const struct pvrsgx_sgx544_ta_scene *s, u32 k)
{
	return t_rec(p, 'S', k);
}

static int t_handover(void *p, const struct pvrsgx_sgx544_ta_scene *s)
{
	return t_rec(p, 'H', 0);
}

static const struct pvrsgx_sgx544_ta_ops t_ops = {
	.begin = t_begin,
	.first_clear = t_clear,
	.load = t_load,
	.kick = t_kick,
	.store = t_store,
	.handover = t_handover,
};

/* The runner calls each step in the plan's order, and stops at the first that fails. */
static void transfer_test_scene_run(struct kunit *test)
{
	struct pvrsgx_sgx544_ta_scene *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	struct t_run *r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	u64 vdm[PVRSGX_SGX544_MAX_TA_KICKS];

	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_NULL(test, r);
	t_vdms(vdm);
	KUNIT_ASSERT_EQ(test, pvrsgx_sgx544_ta_plan(s, T_CORES, vdm, 3, T_REGIONS, 0, T_TILES_X,
						    T_TILES_Y, 1), 0);
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_run(s, &t_ops, r), 0);
	KUNIT_EXPECT_STREQ(test, r->log, "B0C0K0S0L1K1S1L2K2H0");

	/* A wait that never arrives: nothing after it, above all no hand-over. */
	memset(r, 0, sizeof(*r));
	r->fail = 'S';
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_run(s, &t_ops, r), -ETIMEDOUT);
	KUNIT_EXPECT_STREQ(test, r->log, "B0C0K0S0");
	memset(r, 0, sizeof(*r));
	r->fail = 'C';
	KUNIT_EXPECT_EQ(test, pvrsgx_sgx544_ta_run(s, &t_ops, r), -ETIMEDOUT);
	KUNIT_EXPECT_STREQ(test, r->log, "B0C0");
}

static struct kunit_case pvrsgx_transfer_test_cases[] = {
	KUNIT_CASE(transfer_test_render_ta),
	KUNIT_CASE(transfer_test_render_3d_only),
	KUNIT_CASE(transfer_test_render_refused),
	KUNIT_CASE(transfer_test_scene_plan),
	KUNIT_CASE(transfer_test_tiling),
	KUNIT_CASE(transfer_test_scene_run),
	{}
};

static struct kunit_suite pvrsgx_transfer_test_suite = {
	.name = "powervr_sgx_transfer",
	.test_cases = pvrsgx_transfer_test_cases,
};

kunit_test_suite(pvrsgx_transfer_test_suite);
