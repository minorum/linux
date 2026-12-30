// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/* KUnit tests of the core table, included from pvrsgx_core.c. */

#include <linux/bitfield.h>

#include <kunit/test.h>

static void core_test_lookup(struct kunit *test)
{
	const struct pvrsgx_core_family *f = pvrsgx_core_family_get(545);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_EXPECT_STREQ(test, pvrsgx_core_lookup(f, 0x01150000, 0x0001000e)->name,
			   "SGX545 1.0.14");
	KUNIT_EXPECT_STREQ(test, pvrsgx_core_lookup(f, 0x01150000, 0x0001000d)->name,
			   "Intel Cedarview (SGX545 1.0.13)");
	KUNIT_EXPECT_NULL(test, pvrsgx_core_lookup(f, 0x01150000, 0x0001000c));
	KUNIT_EXPECT_NULL(test, pvrsgx_core_lookup(f, 0x01120000, 0x0001000e));
}

/*
 * A window with no core behind it reads 0 or ~0, and CORE_ID is compared whole:
 * neither may be taken for a part.
 */
static void core_test_empty_window(struct kunit *test)
{
	const struct pvrsgx_core_family *f = pvrsgx_core_family_get(545);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_EXPECT_NULL(test, pvrsgx_core_lookup(f, 0x01150002, 0x0001000e));
	KUNIT_EXPECT_NULL(test, pvrsgx_core_lookup(f, 0x01150000, 0xffffffff));
	KUNIT_EXPECT_NULL(test, pvrsgx_core_lookup(f, 0x01150000, 0));
}

static void core_test_unknown(struct kunit *test)
{
	KUNIT_EXPECT_NULL(test, pvrsgx_core_family_get(0));
	KUNIT_EXPECT_NULL(test, pvrsgx_core_family_get(520));
	KUNIT_EXPECT_NULL(test, pvrsgx_core_family_get(540));
}

/* Every entry is one the driver can drive, with the registers it reads first. */
static void core_test_table(struct kunit *test)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(families); i++) {
		const struct pvrsgx_core_family *f = &families[i];

		KUNIT_EXPECT_TRUE(test, pvrsgx_core_family_usable(f));
		KUNIT_EXPECT_NE(test, f->regs->core_id, 0);
		KUNIT_EXPECT_NE(test, f->regs->core_revision, 0);
		KUNIT_EXPECT_EQ(test, !!(f->features & PVRSGX_FEATURE_MULTI_EVENT_KICK),
				!!f->regs->event_kick2);
		KUNIT_EXPECT_NE(test, f->regs->use_code_base0, 0);
		KUNIT_EXPECT_GT(test, f->num_init_regs, 0);
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(cores); i++) {
		KUNIT_EXPECT_NOT_NULL(test, cores[i].family);
		KUNIT_EXPECT_NOT_NULL(test, cores[i].fw_name);
		KUNIT_EXPECT_GT(test, cores[i].clock_hz, 0);
	}
}

/*
 * The SGX545's table holds what the driver used before the table had it:
 * the heap constants, the shifts and the registers.
 */
static void core_test_sgx545_values(struct kunit *test)
{
	const struct pvrsgx_core_family *f = pvrsgx_core_family_get(545);
	const struct pvrsgx_heap_layout *h;

	KUNIT_ASSERT_NOT_NULL(test, f);
	h = f->heaps;
	KUNIT_ASSERT_NOT_NULL(test, h);
	KUNIT_EXPECT_EQ(test, h->params_3d.base, PVRSGX_HEAP_3D_PARAMS);
	KUNIT_EXPECT_EQ(test, h->ta_data.base, PVRSGX_HEAP_TA_DATA);
	KUNIT_EXPECT_EQ(test, h->sync.base, PVRSGX_HEAP_SYNC);
	KUNIT_EXPECT_EQ(test, h->pds_pixel.base, PVRSGX_HEAP_PDS_PIXEL);
	KUNIT_EXPECT_EQ(test, h->kernel_code.base, PVRSGX_HEAP_KERNEL_CODE);
	KUNIT_EXPECT_EQ(test, h->pds_vertex.base, PVRSGX_HEAP_PDS_VERTEX);
	KUNIT_EXPECT_EQ(test, h->kernel_data.base, PVRSGX_HEAP_KERNEL_DATA);
	KUNIT_EXPECT_EQ(test, h->usse_pixel.base, PVRSGX_HEAP_USSE_PIXEL);
	KUNIT_EXPECT_EQ(test, h->usse_pixel.end - h->usse_pixel.base, PVRSGX_HEAP_USSE_PIXEL_SIZE);
	KUNIT_EXPECT_EQ(test, h->usse_vertex.base, PVRSGX_HEAP_USSE_VERTEX);
	KUNIT_EXPECT_EQ(test, h->usse_vertex.end - h->usse_vertex.base,
			PVRSGX_HEAP_USSE_VERTEX_SIZE);
	KUNIT_EXPECT_EQ(test, h->general.base, PVRSGX_HEAP_GENERAL);
	KUNIT_EXPECT_EQ(test, h->texture.base, PVRSGX_HEAP_TEXTURE);
	KUNIT_EXPECT_EQ(test, h->texture.end, SZ_4G);
	KUNIT_EXPECT_EQ(test, h->pb_max_pages, 0x8000);
	KUNIT_EXPECT_EQ(test, f->quirks, 0);
	KUNIT_EXPECT_EQ(test, f->regs->bif_fault_addr, SGX_MMU_ADDR_MASK);
	KUNIT_EXPECT_EQ(test, f->regs->bif_bank_set, SGX_CR_BIF_BANK_SET);
	KUNIT_EXPECT_EQ(test, f->regs->bif_bank0, SGX_CR_BIF_BANK0);
	KUNIT_EXPECT_EQ(test, f->regs->use_code_base_addr_shift, 7);
	KUNIT_EXPECT_EQ(test, f->regs->use_code_base_dm_shift, 25);
	KUNIT_EXPECT_EQ(test, f->regs->cr_b30, 0x0b30);
}

/*
 * The SGX530: one directory list, 28 bits, BRN_28889 and the kicker count that
 * skips 0, imports synced through the DMA API, a 100 ms job timeout, a layout
 * the EDM reaches. Only the SGX535 shares the kicker quirk, and no other
 * family has a timeout of its own; the SGX545 (x86, coherent) doesn't sync
 * imports through the DMA API.
 */
static void core_test_sgx530(struct kunit *test)
{
	const struct pvrsgx_core_family *f = pvrsgx_core_family_get(530);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_EXPECT_TRUE(test, pvrsgx_core_single_context(f));
	KUNIT_EXPECT_EQ(test, f->num_dir_lists, 1);
	KUNIT_EXPECT_EQ(test, f->va_bits, 28);
	KUNIT_EXPECT_EQ(test, f->quirks,
			PVRSGX_QUIRK_BRN_28889 | PVRSGX_QUIRK_KICKER_SKIP_ZERO);
	KUNIT_EXPECT_TRUE(test, f->features & PVRSGX_FEATURE_IMPORT_DMA_SYNC);
	KUNIT_EXPECT_EQ(test, f->job_timeout_ms, 100);
	for (unsigned int i = 0; i < ARRAY_SIZE(families); i++) {
		if (families[i].core == 530)
			continue;
		KUNIT_EXPECT_EQ(test, !!(families[i].quirks & PVRSGX_QUIRK_KICKER_SKIP_ZERO),
				families[i].core == PVRSGX_CORE_SGX535);
		KUNIT_EXPECT_EQ(test, families[i].job_timeout_ms, 0);
	}
	KUNIT_EXPECT_FALSE(test, pvrsgx_core_family_get(545)->features &
			   PVRSGX_FEATURE_IMPORT_DMA_SYNC);
	KUNIT_EXPECT_EQ(test, f->regs->event_kick2, 0);
	KUNIT_EXPECT_EQ(test, f->regs->bif_bank0, 0);
	KUNIT_EXPECT_EQ(test, f->regs->clkgatectl2, 0);
	KUNIT_EXPECT_TRUE(test, pvrsgx_core_family_usable(f));
	KUNIT_EXPECT_FALSE(test, pvrsgx_core_single_context(pvrsgx_core_family_get(545)));
	KUNIT_EXPECT_STREQ(test, pvrsgx_core_lookup(f, 0x01120000, 0x00010205)->name,
			   "TI OMAP3630 (SGX530 1.2.5)");
}

/*
 * The SGX544 (A31 SGX544MP2): the registers that moved from the SGX545, 8
 * directory lists, USSE2, imports synced through the DMA API (non-coherent
 * ARM), the unit clock values that run its event timer, and the part.
 */
static void core_test_sgx544(struct kunit *test)
{
	const struct pvrsgx_core_family *f = pvrsgx_core_family_get(544);
	const struct pvrsgx_core_regs *cr;

	KUNIT_ASSERT_NOT_NULL(test, f);
	cr = f->regs;
	KUNIT_EXPECT_STREQ(test, f->name, "SGX544");
	KUNIT_EXPECT_TRUE(test, pvrsgx_core_family_usable(f));
	KUNIT_EXPECT_FALSE(test, pvrsgx_core_single_context(f));
	KUNIT_EXPECT_EQ(test, f->num_dir_lists, 8);
	KUNIT_EXPECT_EQ(test, f->va_bits, 32);
	KUNIT_EXPECT_EQ(test, f->isa, PVRSGX_ISA_USSE2);
	KUNIT_EXPECT_TRUE(test, f->features & PVRSGX_FEATURE_IMPORT_DMA_SYNC);
	KUNIT_EXPECT_FALSE(test, f->features & PVRSGX_FEATURE_PDS_DATA_INTERLEAVE_2DWORDS);
	KUNIT_EXPECT_TRUE(test, f->event_pds_guessed);
	KUNIT_EXPECT_EQ(test, f->heaps->usse_window_log2, 23);
	KUNIT_EXPECT_EQ(test, cr->core_id, 0x0020);
	KUNIT_EXPECT_EQ(test, cr->core_revision, 0x0024);
	KUNIT_EXPECT_EQ(test, cr->event_kick2, 0x0ac0);
	KUNIT_EXPECT_TRUE(test, cr->host_kick2);
	/* Transfers, and renders run as a transfer with a TA pass (stage 7). */
	KUNIT_EXPECT_PTR_EQ(test, f->cmds, &pvrsgx_cmd_core_sgx544);
	KUNIT_EXPECT_TRUE(test, f->cmds->cmds[PVRSGX_CMD_TRANSFER]->supported);
	KUNIT_EXPECT_TRUE(test, f->cmds->cmds[PVRSGX_CMD_RENDER]->supported);
	KUNIT_EXPECT_TRUE(test, f->cmds->cmds[PVRSGX_CMD_TA_KICK]->supported);
	KUNIT_EXPECT_EQ(test, pvrsgx_cmd_ext_mask(f->cmds->cmds[PVRSGX_CMD_RENDER]),
			BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_RENDER) |
			BIT_ULL(DRM_POWERVR_SGX_EXT_VIS_RESULTS) |
			BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_ZLS));
	/* The RT dataset's tiles: 32 pixels wide, as the TA's. */
	KUNIT_EXPECT_EQ(test, f->tile_w_log2, 5);
	KUNIT_EXPECT_EQ(test, cr->pds_inv3, 0x0adc);
	KUNIT_EXPECT_EQ(test, cr->pds_exec_base, 0);
	KUNIT_EXPECT_EQ(test, cr->use_code_base_dm_shift, 26);
	KUNIT_EXPECT_EQ(test, cr->bif_int_stat_fault_req, GENMASK(13, 0));
	KUNIT_EXPECT_EQ(test, cr->soft_reset_bif | cr->soft_reset_cores, 0x000fefff);
	KUNIT_EXPECT_EQ(test, SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_AUTO), 0x002aaaaa);
	KUNIT_EXPECT_EQ(test, SGX_CLKG_ALL(cr->clkgatectl2_units, SGX_CLKG_AUTO), 0x0a8a8aaa);
	KUNIT_EXPECT_EQ(test, SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_ON), 0x00155555);
	KUNIT_EXPECT_EQ(test, SGX_CLKG_ALL(cr->clkgatectl2_units, SGX_CLKG_ON), 0x05454555);
	KUNIT_EXPECT_STREQ(test, pvrsgx_core_lookup(f, 0x01191201, 0x00010105)->name,
			   "Allwinner A31 (SGX544MP2 1.1.5)");
	KUNIT_EXPECT_NULL(test, pvrsgx_core_lookup(f, 0x01191201, 0x0001000e));
	KUNIT_EXPECT_NULL(test, pvrsgx_core_lookup(pvrsgx_core_family_get(545), 0x01191201,
						   0x00010105));
	for (unsigned int i = 0; i < ARRAY_SIZE(families); i++) {
		if (families[i].core == 544)
			continue;
		KUNIT_EXPECT_EQ(test, families[i].isa, PVRSGX_ISA_SGX545);
		KUNIT_EXPECT_NULL(test, families[i].mp);
		KUNIT_EXPECT_EQ(test, families[i].regs->bif_ctrl_inval, 0);
	}
}

/*
 * The SGX544MP2's window: four 16 KiB banks, core i at (i + 2) * 16 KiB; the
 * three master writes that switch the cores' clocks on, in their order; the
 * master soft-reset pulse; BIF_CTRL_INVAL for the directory cache.
 */
static void core_test_sgx544_mp(struct kunit *test)
{
	const struct pvrsgx_core_family *f = pvrsgx_core_family_get(544);
	const struct pvrsgx_core_mp *mp;

	KUNIT_ASSERT_NOT_NULL(test, f);
	mp = f->mp;
	KUNIT_ASSERT_NOT_NULL(test, mp);
	KUNIT_EXPECT_EQ(test, mp->window, 0x10000);
	KUNIT_EXPECT_EQ(test, mp->bank_size, 0x4000);
	KUNIT_EXPECT_EQ(test, mp->core0, 0x8000);
	KUNIT_EXPECT_EQ(test, mp->core0 + (mp->max_cores - 1) * mp->bank_size + mp->bank_size,
			mp->window);
	KUNIT_EXPECT_EQ(test, mp->master_core_id, 0x4010);
	KUNIT_EXPECT_EQ(test, mp->master_core_id_cores, GENMASK(11, 8));
	KUNIT_ASSERT_EQ(test, mp->num_clocks_on, 3);
	KUNIT_EXPECT_EQ(test, mp->clocks_on[0].reg, 0x4000);
	KUNIT_EXPECT_EQ(test, mp->clocks_on[0].val, 0x1);
	KUNIT_EXPECT_EQ(test, mp->clocks_on[1].reg, 0x4020);
	KUNIT_EXPECT_EQ(test, mp->clocks_on[1].val, 0x2aa);
	KUNIT_EXPECT_EQ(test, mp->clocks_on[2].reg, 0x4004);
	KUNIT_EXPECT_EQ(test, mp->clocks_on[2].val, 0xa);
	KUNIT_EXPECT_EQ(test, mp->master_soft_reset, 0x4080);
	KUNIT_EXPECT_EQ(test, mp->master_soft_reset_all, 0x57f);
	KUNIT_EXPECT_EQ(test, mp->master_bif_ctrl, 0x4c00);
	KUNIT_EXPECT_EQ(test, f->regs->bif_ctrl_inval, 0x0c34);
	KUNIT_EXPECT_EQ(test, f->regs->bif_ctrl_inval_all, BIT(3));
}

/*
 * The SGX535 (CE4100): the SGX530's identity, clock and reset registers, the
 * SGX545's BIF with one kick, its quirks and no others', the SGX545's render
 * extensions and the SGX530's host-tiled transfer, gated off by default.
 */
static void core_test_sgx535(struct kunit *test)
{
	const u32 only535 = PVRSGX_QUIRK_BRN_23944 | PVRSGX_QUIRK_KICKER_DC_INVAL |
			    PVRSGX_QUIRK_KICKER_INIT_ONE | PVRSGX_QUIRK_CLOCKS_ON;
	const struct pvrsgx_core_family *f = pvrsgx_core_family_get(535);
	const struct pvrsgx_core_regs *cr;
	struct pvrsgx_heap_layout h;
	const char *param;

	KUNIT_ASSERT_NOT_NULL(test, f);
	cr = f->regs;
	KUNIT_EXPECT_STREQ(test, f->name, "SGX535");
	KUNIT_EXPECT_TRUE(test, pvrsgx_core_family_usable(f));
	KUNIT_EXPECT_FALSE(test, pvrsgx_core_single_context(f));
	KUNIT_EXPECT_FALSE(test, f->unisolated);
	KUNIT_EXPECT_EQ(test, f->num_dir_lists, 16);
	KUNIT_EXPECT_EQ(test, f->va_bits, 32);
	KUNIT_EXPECT_EQ(test, f->isa, PVRSGX_ISA_SGX545);
	/* The SGX545's layout but for the code window: 32 KiB, as far as a DOUTU reaches. */
	KUNIT_ASSERT_NOT_NULL(test, f->heaps);
	memcpy(&h, f->heaps, sizeof(h));
	KUNIT_EXPECT_EQ(test, h.usse_window_log2, 15);
	h.usse_window_log2 = PVRSGX_USSE_WINDOW_LOG2;
	KUNIT_EXPECT_EQ(test, memcmp(&h, pvrsgx_core_family_get(545)->heaps, sizeof(h)), 0);
	KUNIT_EXPECT_TRUE(test, f->event_pds_guessed);
	KUNIT_EXPECT_TRUE(test, f->features & PVRSGX_FEATURE_DOUTU_OFFSET_BYTES);
	KUNIT_EXPECT_FALSE(test, f->features & PVRSGX_FEATURE_MULTI_EVENT_KICK);
	KUNIT_EXPECT_EQ(test, f->quirks, only535 | PVRSGX_QUIRK_KICKER_SKIP_ZERO);
	KUNIT_EXPECT_EQ(test, f->pixel_event_cfg, 0x4fff);
	KUNIT_EXPECT_EQ(test, cr->core_id, 0x0010);
	KUNIT_EXPECT_EQ(test, cr->core_revision, 0x0014);
	KUNIT_EXPECT_EQ(test, cr->clkgatestatus, 0x0004);
	KUNIT_EXPECT_EQ(test, cr->clkgatectl2, 0);
	KUNIT_EXPECT_EQ(test, cr->event_kick2, 0);
	KUNIT_EXPECT_EQ(test, cr->bif_bank0, SGX_CR_BIF_BANK0);
	KUNIT_EXPECT_EQ(test, cr->bif_fault_addr, SGX_MMU_ADDR_MASK);
	KUNIT_EXPECT_EQ(test, cr->bif_int_stat_fault_req, GENMASK(13, 0));
	KUNIT_EXPECT_EQ(test, cr->bif_mem_req_stat_reads, GENMASK(7, 0));
	KUNIT_EXPECT_EQ(test, cr->use_code_base_addr_shift, 7);
	KUNIT_EXPECT_EQ(test, SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_ON), 0x00111111);
	KUNIT_EXPECT_PTR_EQ(test, f->cmds, &pvrsgx_cmd_core_sgx535);
	KUNIT_EXPECT_EQ(test, pvrsgx_cmd_ext_mask(f->cmds->cmds[PVRSGX_CMD_RENDER]),
			BIT_ULL(DRM_POWERVR_SGX_EXT_SGX545_RENDER));
	KUNIT_EXPECT_EQ(test, pvrsgx_cmd_ext_mask(f->cmds->cmds[PVRSGX_CMD_TA_KICK]),
			BIT_ULL(DRM_POWERVR_SGX_EXT_SGX545_TA_KICK));
	KUNIT_EXPECT_EQ(test, pvrsgx_cmd_ext_mask(f->cmds->cmds[PVRSGX_CMD_TRANSFER]),
			BIT_ULL(DRM_POWERVR_SGX_EXT_SGX530_TRANSFER) |
			BIT_ULL(DRM_POWERVR_SGX_EXT_SGX530_ZLS));
	KUNIT_EXPECT_STREQ(test, pvrsgx_core_lookup(f, 0x01130000, 0x00010201)->name,
			   "Intel CE4100 (SGX535 1.2.1)");
	KUNIT_EXPECT_STREQ(test, pvrsgx_core_lookup(f, 0x01130000, 0x00010201)->fw_name,
			   "powervr_sgx/sgx535.usse");
	KUNIT_EXPECT_NULL(test, pvrsgx_core_lookup(f, 0x01130000, 0x00010103));
	KUNIT_EXPECT_FALSE(test, pvrsgx_core_enabled(PVRSGX_CORE_SGX535, &param));
	KUNIT_EXPECT_STREQ(test, param, "sgx535");
	for (unsigned int i = 0; i < ARRAY_SIZE(families); i++)
		if (families[i].core != PVRSGX_CORE_SGX535)
			KUNIT_EXPECT_EQ(test, families[i].quirks & only535, 0);
}

/*
 * The SGX531 (MT8377): its own identity and reset registers, one directory
 * list, the clock gates and the event program its board ran, gated off.
 */
static void core_test_sgx531(struct kunit *test)
{
	const struct pvrsgx_core_family *f = pvrsgx_core_family_get(531);
	const struct pvrsgx_core_regs *cr;
	const char *param;

	KUNIT_ASSERT_NOT_NULL(test, f);
	cr = f->regs;
	KUNIT_EXPECT_TRUE(test, pvrsgx_core_family_usable(f));
	KUNIT_EXPECT_TRUE(test, pvrsgx_core_single_context(f));
	KUNIT_EXPECT_TRUE(test, f->unisolated);
	KUNIT_EXPECT_EQ(test, f->quirks, 0);
	KUNIT_EXPECT_EQ(test, cr->soft_reset_bif | cr->soft_reset_cores, 0x0003ffff);
	KUNIT_EXPECT_EQ(test, (SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_AUTO) &
			       ~cr->clkgatectl_dpm) | field_prep(cr->clkgatectl_dpm, SGX_CLKG_ON),
			0x000aaa6a);
	KUNIT_EXPECT_EQ(test, SGX_CLKG_ALL(cr->clkgatectl2_units, SGX_CLKG_AUTO), 0x002aaaaa);
	KUNIT_EXPECT_EQ(test, cr->event_pds_enable_all, 0x2204f00f);
	KUNIT_EXPECT_EQ(test, f->event_pds_data[0], 1);
	KUNIT_EXPECT_EQ(test, f->event_pds_data[1], 0x00013c01);
	KUNIT_EXPECT_STREQ(test, pvrsgx_core_lookup(f, 0x01160000, 0x00010100)->fw_name,
			   "powervr_sgx/sgx531.usse");
	KUNIT_EXPECT_FALSE(test, pvrsgx_core_enabled(PVRSGX_CORE_SGX531, &param));
	KUNIT_EXPECT_STREQ(test, param, "sgx531");
}

/*
 * The EDM launch: on the SGX530 with edm_init, as before; always on the
 * SGX531 and the SGX535; never on the SGX545 or the SGX544.
 */
static void core_test_edm_launch(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, pvrsgx_core_edm_launch(pvrsgx_core_family_get(530)),
			pvrsgx_edm_init);
	KUNIT_EXPECT_TRUE(test, pvrsgx_core_edm_launch(pvrsgx_core_family_get(531)));
	KUNIT_EXPECT_TRUE(test, pvrsgx_core_edm_launch(pvrsgx_core_family_get(535)));
	KUNIT_EXPECT_FALSE(test, pvrsgx_core_edm_launch(pvrsgx_core_family_get(545)));
	KUNIT_EXPECT_FALSE(test, pvrsgx_core_edm_launch(pvrsgx_core_family_get(544)));
}

/*
 * Only Cedarview limits the CPU's wake-up latency, below its C4 exit (100 us)
 * and above C2's (20 us); the CE5300 shares the family but not the limit.
 */
static void core_test_cpu_latency(struct kunit *test)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(cores); i++) {
		u32 us = cores[i].cpu_latency_us;

		if (cores[i].family == &families[0] && cores[i].core_rev == 0x0001000d) {
			KUNIT_EXPECT_GT(test, us, 20);
			KUNIT_EXPECT_LT(test, us, 100);
		} else {
			KUNIT_EXPECT_EQ(test, us, 0);
		}
	}
}

static struct kunit_case pvrsgx_core_test_cases[] = {
	KUNIT_CASE(core_test_lookup),
	KUNIT_CASE(core_test_empty_window),
	KUNIT_CASE(core_test_unknown),
	KUNIT_CASE(core_test_table),
	KUNIT_CASE(core_test_sgx545_values),
	KUNIT_CASE(core_test_sgx530),
	KUNIT_CASE(core_test_sgx544),
	KUNIT_CASE(core_test_sgx544_mp),
	KUNIT_CASE(core_test_sgx531),
	KUNIT_CASE(core_test_sgx535),
	KUNIT_CASE(core_test_edm_launch),
	KUNIT_CASE(core_test_cpu_latency),
	{}
};

static struct kunit_suite pvrsgx_core_test_suite = {
	.name = "powervr_sgx_core",
	.test_cases = pvrsgx_core_test_cases,
};

kunit_test_suite(pvrsgx_core_test_suite);
