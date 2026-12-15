/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_TRANSFER_H
#define PVRSGX_TRANSFER_H

#define SGX531_MNE_CTRL 0x0d00
#define SGX531_MNE_BYPASS_FIELDS (BIT(15) | GENMASK(9, 5))
/* MT6577 revision 110 uses BYP_CC, BRN34028 and the platform GDC bit. */
#define SGX531_MT6577_MNE_BYPASS (BIT(15) | BIT(8) | BIT(7))

#define SGX531_TRANSFER_CLKCTL 0x000aaa6a
#define SGX531_TRANSFER_CLKCTL2 0x002aaaaa
#define SGX531_TRANSFER_CLKCTL2_READBACK 0x00002aaa

struct device;
struct pvrsgx_device;
void pvrsgx_sgx531_mfg_phase(struct device *dev, const char *phase);
int pvrsgx_sgx531_plus_start(struct pvrsgx_device *sdev);
int pvrsgx_sgx531_plus_replay(struct pvrsgx_device *sdev);
int pvrsgx_sgx531_hold_and_detach_root(struct pvrsgx_device *sdev);
int pvrsgx_sgx531_restore_detached_clocks(struct pvrsgx_device *sdev);
int pvrsgx_sgx531_platform_preflight(struct pvrsgx_device *sdev);
int pvrsgx_sgx531_prepare_pixels(struct pvrsgx_device *sdev);
int pvrsgx_sgx531_publish_transfer_root(struct pvrsgx_device *sdev, u32 root, u32 reset_root,
				     bool *touched, bool stock_flow);

#include <linux/types.h>

#include "pvrsgx_cmd_defs.h"

struct drm_device;
struct drm_file;
int pvrsgx_sgx531_ioctl_fill(struct drm_device *drm, void *data, struct drm_file *file);
struct drm_powervr_sgx_job;
struct pvrsgx_context;
struct pvrsgx_device;
struct pvrsgx_job;
struct pvrsgx_kobj;
struct seq_buf;

/* A transfer context's firmware half: HW transfer context, command ring, completion sync. */
struct pvrsgx_transfer_ctx {
	struct pvrsgx_kobj *hwctx, *ccb, *ccbctl, *done;
	u32 ccb_woff;
	/* A command for it was built: its objects may be the GPU's. */
	bool sent;
};

struct pvrsgx_transfer_job {
	struct pvrsgx_cmd_transfer_all xfer;
	bool dst_twiddled;
	u32 cmd_off;
};

int pvrsgx_transfer_ctx_init(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx);
void pvrsgx_transfer_ctx_fini(struct pvrsgx_device *sdev, struct pvrsgx_context *ctx);
int pvrsgx_transfer_job_init(struct drm_file *file, struct pvrsgx_job *job,
			     const struct drm_powervr_sgx_job *in);
void pvrsgx_transfer_job_build(struct pvrsgx_job *job, u32 data[6]);
void pvrsgx_transfer_dump(struct seq_buf *sb, struct pvrsgx_job *job);

#endif /* PVRSGX_TRANSFER_H */
