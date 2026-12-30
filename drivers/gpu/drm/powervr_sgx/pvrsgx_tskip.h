/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Andrew Haines */

/*
 * SGX544 tile-skip measurement (off by default; nothing it does changes a render): after a
 * render's TA stage, the TA's output read back on the CPU.
 *
 * - sgx544_tskip_cap=N: the region arrays, tail pointers, the client's trailer (Mesa's
 *   SGX_TSKIP, per-draw change flags and markers) and the first pages of the scene's PB half,
 *   for N scenes after sgx544_tskip_cap_skip, read from debugfs pvrsgx_tskip_capture
 *   (records of struct pvrsgx_tskip_cap_hdr), to study on the PC.
 * - sgx544_tskip=1: the tile walk (pvrsgx_tskip_walk.h), timed, one line a scene in debugfs
 *   pvrsgx_tskip.
 */
#ifndef PVRSGX_TSKIP_H
#define PVRSGX_TSKIP_H

#include <linux/types.h>

struct dentry;
struct pvrsgx_device;
struct pvrsgx_job;

/* debugfs files, under the DRM minor's directory */
void pvrsgx_tskip_debugfs_init(struct pvrsgx_device *sdev, struct dentry *root);
/* At submit (pvrsgx_ta_job_init): the client buffers the walk reads, mapped, when on */
int pvrsgx_tskip_job_init(struct pvrsgx_job *job);
/* After the TA stage, before the 3D: the capture and the walk */
void pvrsgx_tskip_after_ta(struct pvrsgx_job *job);
void pvrsgx_tskip_job_fini(struct pvrsgx_job *job);
/* Waits for the queued walks (before the device goes) */
void pvrsgx_tskip_flush(void);
/* At module unload */
void pvrsgx_tskip_fini(void);

#endif
