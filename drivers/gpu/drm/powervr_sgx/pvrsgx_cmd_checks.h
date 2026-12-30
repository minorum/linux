/* SPDX-License-Identifier: MIT */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_CMD_CHECKS_H
#define PVRSGX_CMD_CHECKS_H

#include "pvrsgx_cmd_defs.h"

int pvrsgx_check_render(const struct pvrsgx_cmd_core *core, const struct pvrsgx_cmd_render_all *r,
			u32 samples);
int pvrsgx_check_transfer(const struct pvrsgx_cmd_core *core,
			  const struct pvrsgx_cmd_transfer_all *t);

/*
 * Host-tiled ZLS: BIF_ZLS_REQ_BASE holds a 1 MiB-aligned base (bits 27:20 on
 * the SGX530, 31:20 on the SGX535), and the load and store bases are 26-bit
 * offsets from it. The checker refuses an address past the core's virtual addresses.
 */
#define PVRSGX_ZLS530_BASE_MASK		0xfff00000U
#define PVRSGX_ZLS530_OFFSET_LIMIT	BIT_ULL(26)

/* The BIF_ZLS_REQ_BASE for a checked transfer's ZLS addresses (0: none). */
static inline u32 pvrsgx_zls530_base(const struct drm_powervr_sgx_ext_sgx530_zls *z)
{
	u64 base;

	if (z->depth_addr && z->stencil_addr)
		base = z->depth_addr < z->stencil_addr ? z->depth_addr : z->stencil_addr;
	else
		base = z->depth_addr ? z->depth_addr : z->stencil_addr;
	return base & PVRSGX_ZLS530_BASE_MASK;
}

#endif /* PVRSGX_CMD_CHECKS_H */
