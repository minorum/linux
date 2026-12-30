/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_DEBUGFS_H
#define PVRSGX_DEBUGFS_H

struct drm_minor;
struct pvrsgx_device;

#if defined(CONFIG_DEBUG_FS)
void pvrsgx_debugfs_init(struct drm_minor *minor);
int pvrsgx_debugfs_hw_get(struct pvrsgx_device *sdev, int *idx);
void pvrsgx_debugfs_hw_put(struct pvrsgx_device *sdev, int idx);
#endif

#endif /* PVRSGX_DEBUGFS_H */
