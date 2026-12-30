/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_PDS_H
#define PVRSGX_PDS_H

#include <linux/types.h>

#include "pvrsgx_device.h"

/*
 * PDS assembly. A program is its data segment in 16-byte rows of
 * DS0 DS0 DS1 DS1, then code. Operands are unified register numbers: DS0 words
 * 0x00-0x3f, DS1 words 0x40-0x7f, inputs from 0x80 (DS0 words 0x40 on).
 */
/* The operands' unified register numbers: DS1's first word, and where inputs start. */
#define PDS_DS1_BASE		0x40
#define PDS_INPUT_BASE		0x80
#define PDS_D0(n)		(n)
#define PDS_D1(n)		(PDS_DS1_BASE + (n))
/* MOVS's DOUT destination (bits 0-4) and condition (bits 24-26); docs/PDS.md. */
#define PDS_DOUT_DEST_MASK	GENMASK(4, 0)
#define PDS_DOUTU		5
#define PDS_DOUT_CC_MASK	GENMASK(26, 24)
#define PDS_CC_ALWAYS	7
/* MOVS's source rows (bits 18-23, 13-17) and its four 2-bit swizzle selects. */
#define PDS_MOVS_SRC1_ROW_BIT	18
#define PDS_MOVS_SRC2_ROW_BIT	13
#define PDS_MOVS_SWIZZLE_SRC1_LO	0
#define PDS_MOVS_SWIZZLE_SRC1_HI	1
#define PDS_MOVS_SWIZZLE_SRC2_LO	2
#define PDS_MOVS_SWIZZLE_SRC2_HI	3
/* The 2-bit selects: out0 at bits 11-12, out1 9-10, out2 7-8, out3 5-6. */
/* The swizzle's top bit is 11; out0's selects sit there, out3's at b5. */
/* A DS1 operand's row is its word's pair: word / 2. */
#define PDS_DS1_PAIR_LOG2		1
#define PDS_MOVS_SWIZZLE_TOP_BIT	11
#define PDS_MOVS_SEL_SHIFT(i)	(PDS_MOVS_SWIZZLE_TOP_BIT - 2 * (i))
/* A PDS and USSE instruction is 8 bytes. */
#define PDS_BYTES_PER_INSN		8
/*
 * DOUTU word 0: the code base at b0-3, the code offset (in instructions) at
 * b4-21. Where the offset's field ends on a byte-offset core is not known, so
 * there it is ORed in, not filled.
 */
#define PDS_DOUTU_CODE_BASE_MASK	GENMASK(3, 0)
#define PDS_DOUTU_CODE_OFF_BIT		4	/* its field rises from here */
#define PDS_DOUTU_CODE_OFF_MASK		GENMASK(21, 4)
/* On a byte-offset core its field's end is the window's: log2 bytes, then 3 bits. */
#define PDS_DOUTU_BYTES_OFF_TOP(log2)	((log2) + 3)
/* HALT: opcode a with s = 0 (docs/ISA.md, "HALT"). */
#define PDS_INSN_HALT		0xaf000000u

/* A PDS program being assembled into a firmware buffer. */
struct pvrsgx_pds {
	u32 *w;
	unsigned int data;	/* data segment words */
	unsigned int pc;
};

u32 pvrsgx_doutu(const struct pvrsgx_device *sdev, u32 kcode, u32 addr);
void pvrsgx_pds_ds(struct pvrsgx_pds *p, unsigned int r, u32 v);
void pvrsgx_pds_movs(struct pvrsgx_pds *p, unsigned int dest, unsigned int a,
		     unsigned int b, unsigned int c, unsigned int d);
void pvrsgx_pds_halt(struct pvrsgx_pds *p);
bool pvrsgx_pds_interleave(const struct pvrsgx_device *sdev);
unsigned int pvrsgx_pds_doutu_data(const struct pvrsgx_device *sdev);
struct pvrsgx_pds pvrsgx_pds_prog(struct pvrsgx_device *sdev, enum pvrsgx_fw_buf b,
				  unsigned int data);
void pvrsgx_pds_entry(struct pvrsgx_device *sdev, enum pvrsgx_fw_buf b, u32 e);

#endif /* PVRSGX_PDS_H */
