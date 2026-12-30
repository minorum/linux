// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * The PDS programs that enter the microkernel, assembled at load.
 */

#include <linux/bitfield.h>
#include <linux/moduleparam.h>

#include "pvrsgx_fw.h"
#include "pvrsgx_pds.h"
#include "pvrsgx_pds_interleave.h"

/* DOUTU word 0's bit 27, set on every microkernel entry (docs/PDS.md). */
#define PDS_DOUTU_MICROKERNEL_ENTRY_SHIFT	27
#define PDS_DOUTU_MICROKERNEL_ENTRY_MASK	BIT(PDS_DOUTU_MICROKERNEL_ENTRY_SHIFT)

/*
 * DOUTU word 0 for microkernel code at device address a: code base 15 plus the
 * window, then the offset in the window: in 8-byte instructions << 4, or on a
 * core with PVRSGX_FEATURE_DOUTU_OFFSET_BYTES in bytes << 4.
 */
u32 pvrsgx_doutu(const struct pvrsgx_device *sdev, u32 kcode, u32 a)
{
	u32 log2 = pvrsgx_heaps(sdev)->usse_window_log2;
	u32 off = a - kcode, seg = off >> log2, in = off - (seg << log2);
	u32 w0 = ((seg + 15) & 15) | PDS_DOUTU_MICROKERNEL_ENTRY_MASK;

	if (sdev->family->features & PVRSGX_FEATURE_DOUTU_OFFSET_BYTES)
		return w0 | ((in << PDS_DOUTU_CODE_OFF_BIT) &
			     GENMASK(PDS_DOUTU_BYTES_OFF_TOP(log2), PDS_DOUTU_CODE_OFF_BIT));
	return w0 | ((in * 2) & PDS_DOUTU_CODE_OFF_MASK);
}

/* The driver programs only the microkernel-entry PDS, all on 2-dword cores. */
void pvrsgx_pds_ds(struct pvrsgx_pds *p, unsigned int r, u32 v)
{
	p->w[pvrsgx_pds_ds_word(r, 1)] = v;
}

static void pds_emit(struct pvrsgx_pds *p, u32 i)
{
	p->w[p->data + p->pc++] = i;
}

/* A DS0 operand's word: inputs (from 0x80) read DS0 from 0x40 on. */
static unsigned int ds0w(unsigned int r)
{
	return r >= PDS_INPUT_BASE ? r - PDS_DS1_BASE : r;
}

/* MOVS: four words from one DS0 pair and one DS1 pair to a DOUT destination. */
void pvrsgx_pds_movs(struct pvrsgx_pds *p, unsigned int dest, unsigned int a,
		     unsigned int b, unsigned int c, unsigned int d)
{
	unsigned int src[4] = { a, b, c, d }, r1 = 0, r2 = 0, sel = 0;
	u32 w;

	for (int i = 0; i < 4; i++) {
		unsigned int s;

		if (src[i] >= PDS_DS1_BASE && src[i] < PDS_INPUT_BASE) {
			r2 = (src[i] - PDS_DS1_BASE) >> PDS_DS1_PAIR_LOG2;
			s = PDS_MOVS_SWIZZLE_SRC2_LO + (src[i] & 1);
		} else {
			r1 = ds0w(src[i]) >> PDS_DS1_PAIR_LOG2;
			s = ds0w(src[i]) & 1;
		}
		sel |= s << PDS_MOVS_SEL_SHIFT(i);
	}
	/* dest is a DOUT destination below 8, so it ORs straight in. */
	w = FIELD_PREP(PDS_DOUT_CC_MASK, PDS_CC_ALWAYS) |
	    r1 << PDS_MOVS_SRC1_ROW_BIT | r2 << PDS_MOVS_SRC2_ROW_BIT |
	    sel | dest;
	pds_emit(p, w);
}

void pvrsgx_pds_halt(struct pvrsgx_pds *p)
{
	pds_emit(p, PDS_INSN_HALT);
}

struct pvrsgx_pds pvrsgx_pds_prog(struct pvrsgx_device *sdev, enum pvrsgx_fw_buf b,
				  unsigned int data)
{
	return (struct pvrsgx_pds){ sdev->fw.cpu[b], data, 0 };
}

/* Bring-up probe (SGX530, edm_init): the EDM launch's three DOUTU words (0 = the default). */
static unsigned int probe_edm_doutu[3];
static int probe_edm_doutu_n;
module_param_array(probe_edm_doutu, uint, &probe_edm_doutu_n, 0444);
MODULE_PARM_DESC(probe_edm_doutu, "Bring-up (SGX530, edm_init): EDM launch DOUTU words 0-2, 0 keeps the default (default none)");

/*
 * The EDM launch's DOUTU words: code base 15 | bit 21 (data-master 3, the EDM
 * requestor) and offset 0; word 1; word 2.
 */
#define PDS_EDM_LAUNCH_DOUTU0_VAL	0x0020000f
#define PDS_EDM_LAUNCH_DOUTU1_VAL	0x04000000
#define PDS_EDM_LAUNCH_DOUTU2_VAL	0x00000001
/* A DOUTU word 1 of 2: microkernel tasks (docs/PDS.md, "DOUT word layouts"). */
#define PDS_DOUTU_WORD1_TASK		2

bool pvrsgx_pds_interleave(const struct pvrsgx_device *sdev)
{
	return sdev->family->features & PVRSGX_FEATURE_PDS_DATA_INTERLEAVE_2DWORDS;
}

/*
 * The smallest data segment, in words, that holds a DOUTU's (DS0[0], DS0[1],
 * DS1[0]), in whole 16-byte rows.
 */
unsigned int pvrsgx_pds_doutu_data(const struct pvrsgx_device *sdev)
{
	bool il = pvrsgx_pds_interleave(sdev);

	return ALIGN(max(pvrsgx_pds_ds_word(PDS_D0(1), il),
			 pvrsgx_pds_ds_word(PDS_D1(0), il)) + 1, 4);
}

/* Start the microkernel at offset e: DOUTU with word 1 = 2. */
void pvrsgx_pds_entry(struct pvrsgx_device *sdev, enum pvrsgx_fw_buf b, u32 e)
{
	struct pvrsgx_pds p = pvrsgx_pds_prog(sdev, b, 4);
	u32 doutu = pvrsgx_doutu(sdev, pvrsgx_heaps(sdev)->kernel_code.base,
				 sdev->fw.addr[PVRSGX_FW_UKERNEL] + e);
	bool il = pvrsgx_pds_interleave(sdev);

	if (b == PVRSGX_FW_PDS0 && pvrsgx_core_edm_launch(sdev->family)) {
		/*
		 * EDM launch (edm-path.md §2): the §9 bare-DOUTU event program — the
		 * three fixed DOUTU words in the core's data interleave (code base 15 |
		 * bit 21, so the task runs with data-master 3 as the EDM requestor;
		 * offset 0), one MOVS->DOUTU, HALT. This is the launch that makes the
		 * microkernel's stores commit under EDMPROTECT; it starts the
		 * init/event entry at offset 0.
		 */
		p = pvrsgx_pds_prog(sdev, b, pvrsgx_pds_doutu_data(sdev));
		/* DS1[0] lands at word 8, or at word 2 on a 2-dword core. */
		p.w[pvrsgx_pds_ds_word(PDS_D0(0), il)] = PDS_EDM_LAUNCH_DOUTU0_VAL;
		p.w[pvrsgx_pds_ds_word(PDS_D0(1), il)] = PDS_EDM_LAUNCH_DOUTU1_VAL;
		p.w[pvrsgx_pds_ds_word(PDS_D1(0), il)] = PDS_EDM_LAUNCH_DOUTU2_VAL;
		for (int i = 0; sdev->family->core == PVRSGX_CORE_SGX530 &&
		     i < probe_edm_doutu_n; i++) {
			static const unsigned int r[3] = { PDS_D0(0), PDS_D0(1), PDS_D1(0) };

			if (probe_edm_doutu[i])
				p.w[pvrsgx_pds_ds_word(r[i], il)] = probe_edm_doutu[i];
		}
		pvrsgx_pds_movs(&p, PDS_DOUTU, PDS_D0(0), PDS_D0(1), PDS_D1(0), PDS_D0(0));
		pvrsgx_pds_halt(&p);
		return;
	}

	if (il) {
		pvrsgx_pds_ds(&p, PDS_D0(0), doutu);
		pvrsgx_pds_ds(&p, PDS_D0(1), PDS_DOUTU_WORD1_TASK);
		pvrsgx_pds_movs(&p, PDS_DOUTU, PDS_D0(0), PDS_D0(1), PDS_D1(0), PDS_D0(0));
	} else {
		/*
		 * Whether the data store interleaves one word at a time is unknown:
		 * the memory row [doutu, 0, 0, 2] gives DOUTU (doutu, 2, 0)
		 * under either layout.
		 */
		pvrsgx_pds_ds(&p, PDS_D0(0), doutu);
		pvrsgx_pds_ds(&p, PDS_D0(1), 0);
		pvrsgx_pds_ds(&p, PDS_D1(0), 0);
		pvrsgx_pds_ds(&p, PDS_D1(1), PDS_DOUTU_WORD1_TASK);
		pvrsgx_pds_movs(&p, PDS_DOUTU, PDS_D0(0), PDS_D1(1), PDS_D0(1), PDS_D0(0));
	}
	pvrsgx_pds_halt(&p);
}

