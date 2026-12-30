/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Andrew Haines */

#ifndef PVRSGX_EDM_TASK_H
#define PVRSGX_EDM_TASK_H

struct dentry;
struct pvrsgx_device;

#if defined(CONFIG_DEBUG_FS)
void pvrsgx_edm_task_debugfs_init(struct pvrsgx_device *sdev, struct dentry *root);
#endif

#endif /* PVRSGX_EDM_TASK_H */
