// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Andrew Haines */

/*
 * Bring-up: one EDM task on core 0, started from debugfs with no microkernel,
 * for the bring-up plan's stage 4 (docs/porting/cores/sgx544-a31-plan.md; the
 * values are the fact sheet's, docs/porting/cores/sgx544-a31.md, "Starting a
 * task"). Only a hw_only core whose family has edm_task defaults (struct
 * pvrsgx_core_edm_task: the SGX544) has the two files, in its DRM debugfs
 * directory.
 *
 * The program sits in a two-page area at the kernel code heap's base, the
 * window of USE_CODE_BASE_15: the USSE code at code_off, the event PDS program
 * (a bare DOUTU, as the SGX530's EDM launch) at pds_off, anywhere in the area
 * apart. A probe area of eight pages at the kernel data heap's base is filled with a pattern
 * before each run, for the task to store into. Both are mapped in the
 * firmware's directory, the EDM's.
 *
 * edm_task: reading shows the parameters, the addresses the program needs and
 * the last run's report. Writing takes one line of space-separated keys: the
 * parameters are set first (all or none), then "reset" and "run" act, in that
 * order.
 *
 *   code=W0,W1,...   the USSE words, hex, low word first: an even number, at
 *                    most 512 (edm_code takes them as sgx2-asm prints them)
 *   code_off=N       the code's byte offset in the area, a multiple of 8
 *                    (default 0: the window's base, where the DOUTU's code
 *                    offset is 0 whatever its unit, the one offset known to
 *                    work)
 *   pds_off=N        the event PDS program's byte offset in the area, a
 *                    multiple of 16 (default 0x800)
 *   pds_data=N       its data segment in words, a multiple of 4 (default the
 *                    smallest that holds the DOUTU's words: 12 with 8-word
 *                    blocks)
 *   data0=V data1=V enable=V  EVENT_PDS_DATA0, _DATA1, _ENABLE (defaults
 *                    from the core entry)
 *   doutu0=V doutu1=V doutu2=V  the DOUTU's words, or "auto": the core
 *                    entry's, word 0 ORed with the code offset
 *   unit=bytes|instr the offset in word 0: code_off << 4, or code_off / 8 << 4
 *                    (default from the core entry; on the SGX544 where word
 *                    0 takes a nonzero offset, and in what unit, is unknown)
 *   cb15=V|auto      USE_CODE_BASE_15 (auto: the page's address in the core's
 *                    unit | the EDM's data master)
 *   bank=core0|bank0 where the event PDS registers and EVENT_KICK2 are written
 *                    (default core0). USE_CODE_BASE_15 goes to bank 0 always,
 *                    and with core0 to core 0's bank too
 *   wait_ms=N        how long the task gets, 1-5000 (default 100)
 *   fill=V           the probe page's pattern (default 0x5a5a5a5a)
 *   pte=V            the probe page's PTE flags, b1-4 (default 0)
 *   prereset=auto|always|never  the reset before a run; auto (the default)
 *                    resets after a run that looked wedged, after a page was
 *                    mapped, and when the program's area changed
 *   defaults         every parameter back to its default (not the code)
 *   reset            the reset now (the power-up order: pvrsgx_hw_reset())
 *   run              one run
 *
 * Numbers take C syntax (0x for hex); code words are always hex.
 *
 * edm_code: writing replaces the code with the hex words written, separated
 * by spaces, commas or newlines (sgx2-asm's output as it is); the words are
 * taken when the file is closed. Reading shows the code the same way.
 *
 * A run: the GPU awake, the reset if one is due, a BIF fault left latched
 * cleared (BIF_CTRL's CLEAR_FAULT pulsed in bank 0 and core 0, BIF_CTRL left
 * 0), the area and the probe pattern written and fenced, USE_CODE_BASE_15,
 * EVENT_PDS_BASE, _DATA0 and _DATA1 written; then, only if EVENT_PDS_BASE
 * reads back, _ENABLE and EVENT_KICK2 = NOW. After wait_ms: the registers and
 * the probe page are read, _ENABLE is cleared and so are the events of bank 0
 * and core 0. Core 1's bank is only read. A run looks wedged when bank 0 or
 * core 0 shows a BIF fault (BIF_INT_STAT's requestor field; FLUSH_COMPLETE is
 * set at idle) or the edm_busy pair differs (either alone reads 0x00010000 at
 * idle). The report decodes each bank's fault: requestor bits (named where
 * the fact sheet knows them), type and address.
 */

#include <drm/drm_managed.h>
#include <drm/drm_print.h>

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "pvrsgx_debugfs.h"
#include "pvrsgx_device.h"
#include "pvrsgx_edm_task.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_pds.h"
#include "pvrsgx_pds_interleave.h"

#define EDM_PAGE		SGX_MMU_PAGE_SIZE
/* The program's area: room for the code and the PDS program on pages of their own. */
#define EDM_AREA		(2 * EDM_PAGE)
/* The probe area: the page the report lists, and room after it for a unit that needs more. */
#define EDM_PROBE		(8 * EDM_PAGE)
#define EDM_MAX_WORDS		512
#define EDM_MAX_WAIT_MS		5000
#define EDM_MAX_PDS_DATA	64
#define EDM_DEFAULT_PDS_OFF	0x800
#define EDM_DEFAULT_WAIT_MS	100
#define EDM_DEFAULT_FILL	0x5a5a5a5a
#define EDM_LINE_MAX		SZ_8K
#define EDM_HEAD_WORDS		16
#define EDM_MAX_CHANGED		64
/* Bank 0, then each core's bank: core 0, core 1. */
#define EDM_BANKS		(1 + SGX544MP_MAX_CORES)
#define EDM_PTE_FLAGS		(SGX_MMU_PTE_WRITEONLY | SGX_MMU_PTE_READONLY | \
				 SGX_MMU_PTE_CACHECONSISTENT | SGX_MMU_PTE_EDMPROTECT)

/* The data master at b0-1 of code base 15's value (the register puts it higher). */
#define EDM_CB15_DM_MASK	GENMASK(1, 0)
#define EDM_ACT_RESET_SHIFT	0
#define EDM_ACT_RESET_FLAG	BIT(EDM_ACT_RESET_SHIFT)
#define EDM_ACT_RUN_SHIFT	1
#define EDM_ACT_RUN_FLAG	BIT(EDM_ACT_RUN_SHIFT)

enum edm_prereset {
	EDM_PRERESET_AUTO,
	EDM_PRERESET_ALWAYS,
	EDM_PRERESET_NEVER,
};

static const char *const edm_prereset_names[] = { "auto", "always", "never" };

struct edm_params {
	u32 data0;
	u32 data1;
	u32 enable;
	u32 doutu[3];
	bool doutu_auto[3];
	u32 cb15;
	bool cb15_auto;
	/* The event PDS registers and the kick through bank 0, not core 0's. */
	bool bank0;
	bool unit_bytes;
	u32 code_off;
	u32 pds_off;
	u32 pds_data;
	u32 wait_ms;
	u32 fill;
	u32 pte;
	enum edm_prereset prereset;
};

/* Device addresses and register values a run uses, from the parameters. */
struct edm_layout {
	u32 page;
	u32 probe;
	u32 usse;
	u32 pds;
	u32 event_pds_base;
	u32 cb15;
	u32 off_field;
	u32 doutu[3];
};

/* What a run reads, before and after, in every bank. */
enum {
	EDM_R_EVENT_STATUS,
	EDM_R_EVENT_STATUS2,
	EDM_R_BIF_INT_STAT,
	EDM_R_BIF_FAULT,
	EDM_R_BIF_CTRL,
	EDM_R_BUSY0,
	EDM_R_BUSY1,
	EDM_R_CLKGATESTATUS,
	EDM_R_EVENT_KICK2,
	EDM_R_CB15,
	EDM_R_PDS_ENABLE,
	EDM_R_PDS_BASE,
	EDM_R_PDS_DATA0,
	EDM_R_PDS_DATA1,
	EDM_R_N
};

static const char *const edm_reg_names[EDM_R_N] = {
	[EDM_R_EVENT_STATUS] = "EVENT_STATUS",
	[EDM_R_EVENT_STATUS2] = "EVENT_STATUS2",
	[EDM_R_BIF_INT_STAT] = "BIF_INT_STAT",
	[EDM_R_BIF_FAULT] = "BIF_FAULT",
	[EDM_R_BIF_CTRL] = "BIF_CTRL",
	[EDM_R_BUSY0] = "edm_busy[0]",
	[EDM_R_BUSY1] = "edm_busy[1]",
	[EDM_R_CLKGATESTATUS] = "CLKGATESTATUS",
	[EDM_R_EVENT_KICK2] = "EVENT_KICK2",
	[EDM_R_CB15] = "USE_CODE_BASE_15",
	[EDM_R_PDS_ENABLE] = "EVENT_PDS_ENABLE",
	[EDM_R_PDS_BASE] = "EVENT_PDS_BASE",
	[EDM_R_PDS_DATA0] = "EVENT_PDS_DATA0",
	[EDM_R_PDS_DATA1] = "EVENT_PDS_DATA1",
};

struct edm_result {
	bool valid;
	bool kicked;
	unsigned int run;
	u64 at_ns;
	s64 us;
	/* Why the run reset first, or NULL. */
	const char *reset_why;
	/* A page was mapped since the last reset and none was done. */
	bool stale_map;
	struct edm_params p;
	struct edm_layout l;
	unsigned int ncode;
	unsigned int nbanks;
	u32 base_rb;
	u32 before[EDM_BANKS][EDM_R_N];
	u32 after[EDM_BANKS][EDM_R_N];
	u32 cleared[EDM_BANKS];
	bool wedged;
	char wedged_why[128];
};

struct pvrsgx_edm_task {
	struct pvrsgx_device *sdev;
	/* Everything below, and the runs. */
	struct mutex lock;
	struct edm_params p;
	u32 code[EDM_MAX_WORDS];
	unsigned int ncode;
	/* The last edm_code write that wasn't taken, or 0. */
	int code_err;
	/* The program's area (GPU read-only) and the probe page. */
	struct pvrsgx_kmem code_mem;
	struct pvrsgx_kmem probe_mem;
	u32 probe_pte;
	/* A page was mapped since the last reset: the BIF may hold stale entries. */
	bool remapped;
	/* The last run looked wedged. */
	bool wedged;
	unsigned int runs;
	/* The program's area as the next run writes it. */
	u32 *img;
	/* The probe page after the last run. */
	u32 *snap;
	struct edm_result res;
};

static u32 edm_bank(const struct pvrsgx_device *sdev, unsigned int b)
{
	return b ? pvrsgx_core_bank(sdev, b - 1) : 0;
}

/* Bank 0 and each core's bank, as many as the MP window has. */
static unsigned int edm_nbanks(const struct pvrsgx_device *sdev)
{
	return sdev->family->mp ? 1 + min_t(u32, sdev->num_cores, EDM_BANKS - 1) : 1;
}

static const char *edm_bank_name(unsigned int b)
{
	static const char *const n[] = { "bank 0", "core 0", "core 1" };

	static_assert(ARRAY_SIZE(n) == EDM_BANKS);

	return n[b];
}

static void edm_defaults(const struct pvrsgx_device *sdev, struct edm_params *p)
{
	const struct pvrsgx_core_edm_task *d = sdev->family->edm_task;

	*p = (struct edm_params){
		.data0 = d->event_pds_data0,
		.data1 = d->event_pds_data1,
		.enable = d->event_pds_enable,
		.doutu_auto = { true, true, true },
		.cb15_auto = true,
		.unit_bytes = d->doutu_offset_bytes,
		.pds_off = EDM_DEFAULT_PDS_OFF,
		.pds_data = pvrsgx_pds_doutu_data(sdev),
		.wait_ms = EDM_DEFAULT_WAIT_MS,
		.fill = EDM_DEFAULT_FILL,
		.prereset = EDM_PRERESET_AUTO,
	};
}

static void edm_layout(const struct pvrsgx_device *sdev, const struct edm_params *p,
		       struct edm_layout *l)
{
	const struct pvrsgx_core_edm_task *d = sdev->family->edm_task;
	const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);
	const struct pvrsgx_core_regs *cr = sdev->family->regs;

	l->page = (u32)h->kernel_code.base;
	l->probe = (u32)h->kernel_data.base;
	l->usse = l->page + p->code_off;
	l->pds = l->page + p->pds_off;
	l->event_pds_base = l->pds;
	/* Without the full range, an offset from PDS_EXEC_BASE (pvrsgx_fw.c). */
	if (!(sdev->family->features & PVRSGX_FEATURE_EDM_VERTEX_PDSADDR_FULL_RANGE))
		l->event_pds_base -= (u32)h->pds_pixel.base;
	l->cb15 = p->cb15_auto ? (l->page >> cr->use_code_base_addr_shift) |
				 d->use_code_base_dm << cr->use_code_base_dm_shift : p->cb15;
	l->off_field = (p->unit_bytes ? p->code_off : p->code_off / PDS_BYTES_PER_INSN) <<
		       PDS_DOUTU_CODE_OFF_BIT;
	for (int i = 0; i < 3; i++)
		l->doutu[i] = p->doutu_auto[i] ? d->doutu[i] | (i ? 0 : l->off_field) :
						 p->doutu[i];
}

/* Whether the program fits the area: the code and the PDS program apart, aligned. */
static int edm_check(const struct pvrsgx_device *sdev, const struct edm_params *p,
		     unsigned int ncode)
{
	u32 code_end = p->code_off + ncode * 4;
	u32 pds_end = p->pds_off + (p->pds_data + 2) * 4;

	if (ncode % 2 || ncode > EDM_MAX_WORDS)
		return -EINVAL;
	if (p->code_off % 8 || p->pds_off % 16 || p->pds_data % 4 ||
	    p->pds_data < pvrsgx_pds_doutu_data(sdev) || p->pds_data > EDM_MAX_PDS_DATA)
		return -EINVAL;
	if (code_end > EDM_AREA || pds_end > EDM_AREA)
		return -EINVAL;
	if (p->code_off < pds_end && p->pds_off < code_end)
		return -EINVAL;
	if (!p->wait_ms || p->wait_ms > EDM_MAX_WAIT_MS || p->pte & ~EDM_PTE_FLAGS)
		return -EINVAL;
	return 0;
}

static int edm_u32(const char *s, u32 *v)
{
	return kstrtou32(s, 0, v);
}

/* A value, or "auto" for the default. */
static int edm_u32_auto(const char *s, u32 *v, bool *is_auto)
{
	if (!strcmp(s, "auto")) {
		*is_auto = true;
		return 0;
	}
	*is_auto = false;
	return edm_u32(s, v);
}

static int edm_choice(const char *s, const char *const *names, unsigned int n,
		      unsigned int *v)
{
	for (unsigned int i = 0; i < n; i++) {
		if (!strcmp(s, names[i])) {
			*v = i;
			return 0;
		}
	}
	return -EINVAL;
}

/* code=W0,W1,...: hex words. */
static int edm_code_list(char *s, u32 *w, unsigned int *n)
{
	char *tok;

	*n = 0;
	while ((tok = strsep(&s, ","))) {
		if (!*tok)
			return -EINVAL;
		if (*n == EDM_MAX_WORDS)
			return -EFBIG;
		if (kstrtou32(tok, 16, &w[(*n)++]))
			return -EINVAL;
	}
	return 0;
}

/*
 * One edm_task line: the parameters into @t, all of them or none, and the
 * actions asked for into @act.
 */
static int edm_parse(struct pvrsgx_edm_task *t, char *line, unsigned int *act)
{
	static const char *const units[] = { "instr", "bytes" };
	static const char *const banks[] = { "core0", "bank0" };
	struct edm_params p = t->p;
	unsigned int ncode = t->ncode, v = 0;
	u32 *code = NULL;
	char *tok;
	int err = 0;

	*act = 0;
	while (!err && (tok = strsep(&line, " \t\n"))) {
		char *val = strchr(tok, '=');

		if (!*tok)
			continue;
		if (!val) {
			if (!strcmp(tok, "run"))
				*act |= EDM_ACT_RUN_FLAG;
			else if (!strcmp(tok, "reset"))
				*act |= EDM_ACT_RESET_FLAG;
			else if (!strcmp(tok, "defaults"))
				edm_defaults(t->sdev, &p);
			else
				err = -EINVAL;
			continue;
		}
		*val++ = '\0';
		if (!strcmp(tok, "code")) {
			if (!code)
				code = kmalloc_array(EDM_MAX_WORDS, sizeof(*code), GFP_KERNEL);
			err = code ? edm_code_list(val, code, &ncode) : -ENOMEM;
		} else if (!strcmp(tok, "code_off")) {
			err = edm_u32(val, &p.code_off);
		} else if (!strcmp(tok, "pds_off")) {
			err = edm_u32(val, &p.pds_off);
		} else if (!strcmp(tok, "pds_data")) {
			err = edm_u32(val, &p.pds_data);
		} else if (!strcmp(tok, "data0")) {
			err = edm_u32(val, &p.data0);
		} else if (!strcmp(tok, "data1")) {
			err = edm_u32(val, &p.data1);
		} else if (!strcmp(tok, "enable")) {
			err = edm_u32(val, &p.enable);
		} else if (!strcmp(tok, "doutu0")) {
			err = edm_u32_auto(val, &p.doutu[0], &p.doutu_auto[0]);
		} else if (!strcmp(tok, "doutu1")) {
			err = edm_u32_auto(val, &p.doutu[1], &p.doutu_auto[1]);
		} else if (!strcmp(tok, "doutu2")) {
			err = edm_u32_auto(val, &p.doutu[2], &p.doutu_auto[2]);
		} else if (!strcmp(tok, "cb15")) {
			err = edm_u32_auto(val, &p.cb15, &p.cb15_auto);
		} else if (!strcmp(tok, "unit")) {
			err = edm_choice(val, units, ARRAY_SIZE(units), &v);
			p.unit_bytes = v;
		} else if (!strcmp(tok, "bank")) {
			err = edm_choice(val, banks, ARRAY_SIZE(banks), &v);
			p.bank0 = v;
		} else if (!strcmp(tok, "prereset")) {
			err = edm_choice(val, edm_prereset_names,
					 ARRAY_SIZE(edm_prereset_names), &v);
			p.prereset = v;
		} else if (!strcmp(tok, "wait_ms")) {
			err = edm_u32(val, &p.wait_ms);
		} else if (!strcmp(tok, "fill")) {
			err = edm_u32(val, &p.fill);
		} else if (!strcmp(tok, "pte")) {
			err = edm_u32(val, &p.pte);
		} else {
			err = -EINVAL;
		}
	}
	err = err ?: edm_check(t->sdev, &p, ncode);
	if (!err) {
		t->p = p;
		if (code) {
			memcpy(t->code, code, ncode * sizeof(*code));
			t->ncode = ncode;
			t->code_err = 0;
		}
	}
	kfree(code);
	return err;
}

/* The pages, mapped on first use; the probe page again when its flags change. */
static int edm_mem(struct pvrsgx_edm_task *t)
{
	struct pvrsgx_device *sdev = t->sdev;
	const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);
	int err;

	if (!t->code_mem.pages) {
		err = pvrsgx_kmem_alloc(sdev, &t->code_mem, (u32)h->kernel_code.base, EDM_AREA,
					SGX_MMU_PTE_READONLY, 0);
		if (err)
			return err;
		t->remapped = true;
	}
	if (t->probe_mem.pages && t->probe_pte != t->p.pte)
		pvrsgx_kmem_free(sdev, &t->probe_mem);
	if (!t->probe_mem.pages) {
		err = pvrsgx_kmem_alloc(sdev, &t->probe_mem, (u32)h->kernel_data.base, EDM_PROBE,
					t->p.pte, 0);
		if (err)
			return err;
		t->probe_pte = t->p.pte;
		t->remapped = true;
	}
	return 0;
}

/* The program's area: the code, and the event PDS program, one DOUTU and HALT. */
static void edm_image(struct pvrsgx_edm_task *t, const struct edm_layout *l)
{
	const struct edm_params *p = &t->p;
	bool il = pvrsgx_pds_interleave(t->sdev);
	struct pvrsgx_pds pds = { t->img + p->pds_off / 4, p->pds_data, 0 };

	memset(t->img, 0, EDM_AREA);
	memcpy(t->img + p->code_off / 4, t->code, t->ncode * sizeof(u32));
	pds.w[pvrsgx_pds_ds_word(PDS_D0(0), il)] = l->doutu[0];
	pds.w[pvrsgx_pds_ds_word(PDS_D0(1), il)] = l->doutu[1];
	pds.w[pvrsgx_pds_ds_word(PDS_D1(0), il)] = l->doutu[2];
	pvrsgx_pds_movs(&pds, PDS_DOUTU, PDS_D0(0), PDS_D0(1), PDS_D1(0), PDS_D0(0));
	pvrsgx_pds_halt(&pds);
}

static void edm_reg_offsets(const struct pvrsgx_device *sdev, u32 off[EDM_R_N])
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	const struct pvrsgx_core_edm_task *d = sdev->family->edm_task;

	off[EDM_R_EVENT_STATUS] = SGX_CR_EVENT_STATUS;
	off[EDM_R_EVENT_STATUS2] = SGX_CR_EVENT_STATUS2;
	off[EDM_R_BIF_INT_STAT] = SGX_CR_BIF_INT_STAT;
	off[EDM_R_BIF_FAULT] = SGX_CR_BIF_FAULT;
	off[EDM_R_BIF_CTRL] = SGX_CR_BIF_CTRL;
	off[EDM_R_BUSY0] = d->edm_busy[0];
	off[EDM_R_BUSY1] = d->edm_busy[1];
	off[EDM_R_CLKGATESTATUS] = cr->clkgatestatus;
	off[EDM_R_EVENT_KICK2] = cr->event_kick2;
	off[EDM_R_CB15] = cr->use_code_base0 + 4 * PVRSGX_USSE_UKERNEL_BASE_INDEX;
	off[EDM_R_PDS_ENABLE] = cr->event_pds_enable;
	off[EDM_R_PDS_BASE] = cr->event_pds_base;
	off[EDM_R_PDS_DATA0] = cr->event_pds_data0;
	off[EDM_R_PDS_DATA1] = cr->event_pds_data1;
}

static void edm_read_regs(struct pvrsgx_device *sdev, const u32 off[EDM_R_N],
			  unsigned int nbanks, u32 v[EDM_BANKS][EDM_R_N])
{
	for (unsigned int b = 0; b < nbanks; b++)
		for (unsigned int r = 0; r < EDM_R_N; r++)
			v[b][r] = off[r] ? sgx_rd(sdev, edm_bank(sdev, b) + off[r]) : 0;
}

/* The reset between runs: the power-up order, as a resume does it. */
static void edm_reset(struct pvrsgx_edm_task *t)
{
	pvrsgx_hw_reset(t->sdev);
	t->wedged = false;
	t->remapped = false;
}

/*
 * A BIF fault, or a task still counted in flight (the edm_busy pair differs),
 * in bank 0 or core 0.
 */
static bool edm_wedged(struct pvrsgx_edm_task *t, struct edm_result *r)
{
	u32 req = t->sdev->cr->bif_int_stat_fault_req;
	int n = 0;

	r->wedged_why[0] = '\0';
	for (unsigned int b = 0; b < min(r->nbanks, 2u); b++) {
		if (r->after[b][EDM_R_BIF_INT_STAT] & req)
			n += scnprintf(r->wedged_why + n, sizeof(r->wedged_why) - n,
				       "%sBIF fault in %s", n ? ", " : "", edm_bank_name(b));
		if (r->after[b][EDM_R_BUSY0] ^ r->after[b][EDM_R_BUSY1])
			n += scnprintf(r->wedged_why + n, sizeof(r->wedged_why) - n,
				       "%sedm_busy pair differs in %s", n ? ", " : "",
				       edm_bank_name(b));
	}
	return n;
}

/*
 * A fault the last run or the reset left latched: CLEAR_FAULT pulsed in bank 0
 * and core 0, BIF_CTRL left 0 (its reset value bypasses the MMU).
 */
static void edm_clear_fault(struct pvrsgx_edm_task *t)
{
	for (unsigned int b = 0; b < min(edm_nbanks(t->sdev), 2u); b++) {
		u32 reg = edm_bank(t->sdev, b) + SGX_CR_BIF_CTRL;

		sgx_wr(t->sdev, reg, SGX_CR_BIF_CTRL_CLEAR_FAULT);
		sgx_wr(t->sdev, reg, 0);
	}
}

/* One run, with the GPU awake and the reset lock held. */
static int edm_run(struct pvrsgx_edm_task *t)
{
	struct pvrsgx_device *sdev = t->sdev;
	const struct pvrsgx_core_regs *cr = sdev->cr;
	const struct edm_params *p = &t->p;
	struct edm_result *r = &t->res;
	u32 off[EDM_R_N], ev, core0 = pvrsgx_core_bank(sdev, 0);
	bool changed;
	ktime_t t0;
	int err;

	if (!t->ncode)
		return -ENODATA;
	err = edm_check(sdev, p, t->ncode);
	err = err ?: edm_mem(t);
	if (err)
		return err;

	memset(r, 0, sizeof(*r));
	r->p = *p;
	r->ncode = t->ncode;
	r->nbanks = edm_nbanks(sdev);
	edm_layout(sdev, p, &r->l);
	edm_image(t, &r->l);
	changed = memcmp(t->img, t->code_mem.cpu, EDM_AREA);

	if (p->prereset == EDM_PRERESET_ALWAYS)
		r->reset_why = "prereset=always";
	else if (p->prereset == EDM_PRERESET_AUTO && t->wedged)
		r->reset_why = "the last run looked wedged";
	else if (p->prereset == EDM_PRERESET_AUTO && t->remapped)
		r->reset_why = "a page was mapped";
	else if (p->prereset == EDM_PRERESET_AUTO && changed)
		r->reset_why = "the program's area changed";
	if (r->reset_why)
		edm_reset(t);
	r->stale_map = t->remapped;
	edm_clear_fault(t);

	memcpy(t->code_mem.cpu, t->img, EDM_AREA);
	memset32(t->probe_mem.cpu, p->fill, EDM_PROBE / 4);
	/* In memory, out of the write-combining buffers, before the GPU is told. */
	wmb();

	edm_reg_offsets(sdev, off);
	ev = p->bank0 ? 0 : core0;
	edm_read_regs(sdev, off, r->nbanks, r->before);
	sgx_wr(sdev, off[EDM_R_CB15], r->l.cb15);
	if (!p->bank0)
		sgx_wr(sdev, core0 + off[EDM_R_CB15], r->l.cb15);
	sgx_wr(sdev, ev + cr->event_pds_base, r->l.event_pds_base);
	sgx_wr(sdev, ev + cr->event_pds_data0, p->data0);
	sgx_wr(sdev, ev + cr->event_pds_data1, p->data1);
	/* The register is a guess on this core: nothing starts if it doesn't hold. */
	r->base_rb = sgx_rd(sdev, ev + cr->event_pds_base);
	if (r->base_rb == r->l.event_pds_base) {
		sgx_wr(sdev, ev + cr->event_pds_enable, p->enable);
		t0 = ktime_get();
		sgx_wr(sdev, ev + cr->event_kick2, cr->event_kick2_now);
		msleep(p->wait_ms);
		r->us = ktime_us_delta(ktime_get(), t0);
		r->kicked = true;
	}
	/* What the GPU stored, as memory holds it now. */
	rmb();
	edm_read_regs(sdev, off, r->nbanks, r->after);
	memcpy(t->snap, t->probe_mem.cpu, EDM_PROBE);

	sgx_wr(sdev, ev + cr->event_pds_enable, 0);
	for (unsigned int b = 0; b < min(r->nbanks, 2u); b++) {
		sgx_wr(sdev, edm_bank(sdev, b) + SGX_CR_EVENT_HOST_CLEAR, ~0u);
		sgx_wr(sdev, edm_bank(sdev, b) + SGX_CR_EVENT_HOST_CLEAR2, ~0u);
	}
	for (unsigned int b = 0; b < r->nbanks; b++)
		r->cleared[b] = sgx_rd(sdev, edm_bank(sdev, b) + SGX_CR_EVENT_STATUS);

	r->wedged = edm_wedged(t, r);
	t->wedged = r->wedged;
	r->run = ++t->runs;
	r->at_ns = ktime_get_ns();
	r->valid = true;
	return 0;
}

static const char *edm_src(bool is_auto)
{
	return is_auto ? "auto" : "set";
}

static void edm_show_params(struct seq_file *m, const struct pvrsgx_device *sdev,
			    const struct edm_params *p, const struct edm_layout *l,
			    unsigned int ncode)
{
	const struct pvrsgx_core_edm_task *d = sdev->family->edm_task;

	seq_printf(m, "probe page      0x%08x  fill 0x%08x  pte 0x%x (limm the probe address)\n",
		   l->probe, p->fill, p->pte);
	seq_printf(m, "program area    0x%08x  %u bytes at the kernel code heap's base\n",
		   l->page, (u32)EDM_AREA);
	seq_printf(m, "usse code       0x%08x  code_off 0x%x from USE_CODE_BASE_15's window base 0x%08x, %u words\n",
		   l->usse, p->code_off, l->page, ncode);
	seq_printf(m, "event pds       0x%08x  pds_off 0x%x, %u data words (%s), EVENT_PDS_BASE 0x%08x\n",
		   l->pds, p->pds_off, p->pds_data,
		   pvrsgx_pds_interleave(sdev) ? "2-dword interleave" : "8-word blocks",
		   l->event_pds_base);
	seq_printf(m, "doutu           0x%08x 0x%08x 0x%08x  (%s %s %s; core entry 0x%08x 0x%08x 0x%08x)\n",
		   l->doutu[0], l->doutu[1], l->doutu[2], edm_src(p->doutu_auto[0]),
		   edm_src(p->doutu_auto[1]), edm_src(p->doutu_auto[2]),
		   d->doutu[0], d->doutu[1], d->doutu[2]);
	seq_printf(m, "                code offset field 0x%x: unit=%s (code_off %s << 4; only offset 0 is known to work)\n",
		   l->off_field, p->unit_bytes ? "bytes" : "instr",
		   p->unit_bytes ? "in bytes" : "/ 8");
	seq_printf(m, "cb15            0x%08x  (%s; auto: address >> %u | data master %u << %u)\n",
		   l->cb15, edm_src(p->cb15_auto), sdev->cr->use_code_base_addr_shift,
		   d->use_code_base_dm, sdev->cr->use_code_base_dm_shift);
	seq_printf(m, "event pds regs  data0 0x%08x data1 0x%08x enable 0x%08x\n",
		   p->data0, p->data1, p->enable);
	seq_printf(m, "bank            %s: event PDS and EVENT_KICK2; USE_CODE_BASE_15 to %s\n",
		   p->bank0 ? "bank0" : "core0", p->bank0 ? "bank 0" : "bank 0 and core 0");
	seq_printf(m, "wait_ms %u, prereset %s\n", p->wait_ms, edm_prereset_names[p->prereset]);
}

/* Each bank's fault: the requestor bits, named where known, the type and the address. */
static void edm_show_faults(struct seq_file *m, const struct pvrsgx_device *sdev,
			    const struct edm_result *r)
{
	const struct pvrsgx_core_edm_task *d = sdev->family->edm_task;
	const struct pvrsgx_core_regs *cr = sdev->cr;

	for (unsigned int b = 0; b < r->nbanks; b++) {
		u32 stat = r->after[b][EDM_R_BIF_INT_STAT], fault = r->after[b][EDM_R_BIF_FAULT];
		u32 req = field_get(cr->bif_int_stat_fault_req, stat);
		unsigned long bits = req;
		unsigned int bit;
		bool first = true;

		if (!req)
			continue;
		seq_printf(m, "BIF fault in %s: requestor 0x%04x (", edm_bank_name(b), req);
		for_each_set_bit(bit, &bits, BITS_PER_TYPE(req)) {
			const char *name = bit < ARRAY_SIZE(d->bif_req_names) ?
					   d->bif_req_names[bit] : NULL;

			if (name)
				seq_printf(m, "%s%s", first ? "" : " ", name);
			else
				seq_printf(m, "%sb%u", first ? "" : " ", bit);
			first = false;
		}
		seq_printf(m, ") type %u, address 0x%08x (BIF_FAULT 0x%08x)\n",
			   field_get(cr->bif_int_stat_fault_type, stat),
			   fault & cr->bif_fault_addr, fault);
	}
}

static void edm_show_result(struct seq_file *m, struct pvrsgx_edm_task *t)
{
	const struct edm_result *r = &t->res;
	u32 off[EDM_R_N], fill = r->p.fill;
	unsigned int changed = 0;

	edm_reg_offsets(t->sdev, off);
	seq_printf(m, "\nrun %u at %llu ns\n", r->run, r->at_ns);
	seq_printf(m, "reset first: %s%s\n", r->reset_why ?: "no",
		   r->stale_map ? " (a page was mapped since the last reset)" : "");
	edm_show_params(m, t->sdev, &r->p, &r->l, r->ncode);
	if (r->kicked)
		seq_printf(m, "kicked: EVENT_KICK2 through %s, waited %lld us\n",
			   r->p.bank0 ? "bank 0" : "core 0", r->us);
	else
		seq_printf(m, "not kicked: EVENT_PDS_BASE read 0x%08x after 0x%08x was written\n",
			   r->base_rb, r->l.event_pds_base);

	seq_printf(m, "%-17s %6s", "register", "");
	for (unsigned int b = 0; b < r->nbanks; b++)
		seq_printf(m, "  %-6s before      after", edm_bank_name(b));
	seq_puts(m, "\n");
	for (unsigned int i = 0; i < EDM_R_N; i++) {
		seq_printf(m, "%-17s 0x%04x", edm_reg_names[i], off[i]);
		for (unsigned int b = 0; b < r->nbanks; b++)
			seq_printf(m, "  0x%08x%c0x%08x", r->before[b][i],
				   r->before[b][i] != r->after[b][i] ? '>' : ' ', r->after[b][i]);
		seq_puts(m, "\n");
	}
	seq_printf(m, "%-24s", "EVENT_STATUS cleared");
	for (unsigned int b = 0; b < r->nbanks; b++)
		seq_printf(m, "  %s 0x%08x", edm_bank_name(b), r->cleared[b]);
	seq_printf(m, "\n%-24s", "edm_busy xor");
	for (unsigned int b = 0; b < r->nbanks; b++)
		seq_printf(m, "  %s 0x%08x", edm_bank_name(b),
			   r->after[b][EDM_R_BUSY0] ^ r->after[b][EDM_R_BUSY1]);
	seq_puts(m, "\n");

	seq_printf(m, "probe 0x%08x, words 0-%u:\n", r->l.probe, EDM_HEAD_WORDS - 1);
	for (unsigned int i = 0; i < EDM_HEAD_WORDS; i++)
		seq_printf(m, "%s0x%08x%s", i % 8 ? " " : "  ", t->snap[i],
			   i % 8 == 7 ? "\n" : "");
	for (unsigned int i = 0; i < EDM_PROBE / 4; i++) {
		if (t->snap[i] == fill)
			continue;
		if (changed++ < EDM_MAX_CHANGED)
			seq_printf(m, "  +0x%04x 0x%08x\n", i * 4, t->snap[i]);
	}
	seq_printf(m, "%u words differ from 0x%08x%s\n", changed, fill,
		   changed > EDM_MAX_CHANGED ? " (the first 64 listed)" : "");
	edm_show_faults(m, t->sdev, r);
	if (r->wedged)
		seq_printf(m, "looks wedged: %s\n", r->wedged_why);
	else
		seq_puts(m, "no fault, nothing in flight\n");
}

static int edm_task_show(struct seq_file *m, void *unused)
{
	struct pvrsgx_edm_task *t = m->private;
	struct edm_layout l;

	mutex_lock(&t->lock);
	edm_layout(t->sdev, &t->p, &l);
	seq_puts(m, "write \"key=value ... [reset] [run]\": code= code_off= pds_off= pds_data= data0= data1= enable= doutu0-2= unit= cb15= bank= wait_ms= fill= pte= prereset= defaults\n");
	edm_show_params(m, t->sdev, &t->p, &l, t->ncode);
	if (t->code_err)
		seq_printf(m, "the last edm_code write wasn't taken (%d)\n", t->code_err);
	if (t->wedged || t->remapped)
		seq_printf(m, "the next run resets first with prereset=auto (%s)\n",
			   t->wedged ? "the last run looked wedged" : "a page was mapped");
	if (t->res.valid)
		edm_show_result(m, t);
	mutex_unlock(&t->lock);
	return 0;
}

static int edm_task_open(struct inode *inode, struct file *file)
{
	return single_open(file, edm_task_show, inode->i_private);
}

static ssize_t edm_task_write(struct file *file, const char __user *ubuf, size_t len,
			      loff_t *pos)
{
	struct pvrsgx_edm_task *t = ((struct seq_file *)file->private_data)->private;
	struct pvrsgx_device *sdev = t->sdev;
	unsigned int act;
	char *buf;
	int err, idx;

	if (len > EDM_LINE_MAX)
		return -E2BIG;
	buf = memdup_user_nul(ubuf, len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	mutex_lock(&t->lock);
	err = edm_parse(t, buf, &act);
	if (!err && act) {
		err = pvrsgx_debugfs_hw_get(sdev, &idx);
		if (!err) {
			if (act & EDM_ACT_RESET_FLAG)
				edm_reset(t);
			if (act & EDM_ACT_RUN_FLAG)
				err = edm_run(t);
			pvrsgx_debugfs_hw_put(sdev, idx);
		}
	}
	mutex_unlock(&t->lock);
	kfree(buf);
	return err ?: len;
}

static const struct file_operations edm_task_fops = {
	.owner = THIS_MODULE,
	.open = edm_task_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = edm_task_write,
};

/* An edm_code writer: words as they come, a word split across writes kept. */
struct edm_code_writer {
	struct pvrsgx_edm_task *t;
	u32 w[EDM_MAX_WORDS];
	unsigned int n;
	char part[12];
	unsigned int plen;
	int err;
};

static int edm_code_flush(struct edm_code_writer *cw)
{
	if (!cw->plen)
		return 0;
	cw->part[cw->plen] = '\0';
	cw->plen = 0;
	if (cw->n == EDM_MAX_WORDS)
		return -EFBIG;
	return kstrtou32(cw->part, 16, &cw->w[cw->n++]);
}

static int edm_code_show(struct seq_file *m, void *unused)
{
	struct pvrsgx_edm_task *t = m->private;

	mutex_lock(&t->lock);
	for (unsigned int i = 0; i + 1 < t->ncode; i += 2)
		seq_printf(m, "%08x %08x\n", t->code[i], t->code[i + 1]);
	mutex_unlock(&t->lock);
	return 0;
}

static int edm_code_open(struct inode *inode, struct file *file)
{
	struct edm_code_writer *cw;

	if (!(file->f_mode & FMODE_WRITE))
		return single_open(file, edm_code_show, inode->i_private);
	cw = kzalloc_obj(*cw);
	if (!cw)
		return -ENOMEM;
	cw->t = inode->i_private;
	file->private_data = cw;
	return 0;
}

static ssize_t edm_code_read(struct file *file, char __user *ubuf, size_t len, loff_t *pos)
{
	if (file->f_mode & FMODE_WRITE)
		return -EINVAL;
	return seq_read(file, ubuf, len, pos);
}

static ssize_t edm_code_write(struct file *file, const char __user *ubuf, size_t len,
			      loff_t *pos)
{
	struct edm_code_writer *cw = file->private_data;
	char chunk[256];
	size_t done = 0;

	while (!cw->err && done < len) {
		size_t k = min(len - done, sizeof(chunk));

		if (copy_from_user(chunk, ubuf + done, k)) {
			cw->err = -EFAULT;
			break;
		}
		for (size_t i = 0; i < k && !cw->err; i++) {
			char c = chunk[i];

			if (c == ' ' || c == ',' || c == '\n' || c == '\t' || c == '\r')
				cw->err = edm_code_flush(cw);
			else if (cw->plen == sizeof(cw->part) - 1)
				cw->err = -EINVAL;
			else
				cw->part[cw->plen++] = c;
		}
		done += k;
	}
	return cw->err ?: len;
}

/* The words written, taken now if they are well formed and fit. */
static int edm_code_release(struct inode *inode, struct file *file)
{
	struct edm_code_writer *cw;
	struct pvrsgx_edm_task *t;
	int err;

	if (!(file->f_mode & FMODE_WRITE))
		return single_release(inode, file);
	cw = file->private_data;
	t = cw->t;
	err = cw->err ?: edm_code_flush(cw);
	mutex_lock(&t->lock);
	err = err ?: edm_check(t->sdev, &t->p, cw->n);
	if (!err && !cw->n)
		err = -ENODATA;
	if (!err) {
		memcpy(t->code, cw->w, cw->n * sizeof(u32));
		t->ncode = cw->n;
	} else {
		drm_warn(&t->sdev->base, "edm_code: %u words not taken (%d)\n", cw->n, err);
	}
	t->code_err = err;
	mutex_unlock(&t->lock);
	kfree(cw);
	return 0;
}

static const struct file_operations edm_code_fops = {
	.owner = THIS_MODULE,
	.open = edm_code_open,
	.read = edm_code_read,
	.llseek = seq_lseek,
	.release = edm_code_release,
	.write = edm_code_write,
};

static struct pvrsgx_edm_task *edm_create(struct pvrsgx_device *sdev)
{
	struct pvrsgx_edm_task *t = kzalloc_obj(*t);

	if (!t)
		return NULL;
	t->img = kzalloc(EDM_AREA, GFP_KERNEL);
	t->snap = kzalloc(EDM_PROBE, GFP_KERNEL);
	if (!t->img || !t->snap) {
		kfree(t->img);
		kfree(t->snap);
		kfree(t);
		return NULL;
	}
	t->sdev = sdev;
	mutex_init(&t->lock);
	edm_defaults(sdev, &t->p);
	return t;
}

/* Before the firmware's directory goes: the pages are mapped in it. */
static void edm_destroy(struct pvrsgx_edm_task *t)
{
	pvrsgx_kmem_free(t->sdev, &t->probe_mem);
	pvrsgx_kmem_free(t->sdev, &t->code_mem);
	mutex_destroy(&t->lock);
	kfree(t->img);
	kfree(t->snap);
	kfree(t);
}

static void edm_release(struct drm_device *drm, void *arg)
{
	edm_destroy(arg);
}

/*
 * The files, on a bring-up core. Its release runs before the device's own
 * (managed actions run last added, first done), while the directory is there.
 */
void pvrsgx_edm_task_debugfs_init(struct pvrsgx_device *sdev, struct dentry *root)
{
	struct pvrsgx_edm_task *t;

	if (!sdev->hw_only || !sdev->family->edm_task)
		return;
	t = edm_create(sdev);
	if (!t || drmm_add_action_or_reset(&sdev->base, edm_release, t))
		return;
	debugfs_create_file("edm_task", 0600, root, t, &edm_task_fops);
	debugfs_create_file("edm_code", 0600, root, t, &edm_code_fops);
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
#include "tests/pvrsgx_edm_task_test.c"
#endif
