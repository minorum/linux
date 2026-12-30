/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_FW_H
#define PVRSGX_FW_H

#include <linux/bits.h>
#include <linux/types.h>

struct pvrsgx_device;
struct seq_buf;

/* Fixed device-virtual layout. */
#define PVRSGX_HEAP_3D_PARAMS		0x10000000u
#define PVRSGX_HEAP_TA_DATA		0x20000000u
#define PVRSGX_HEAP_SYNC		0x2d000000u
#define PVRSGX_HEAP_PDS_PIXEL		0x2e000000u
#define PVRSGX_HEAP_KERNEL_CODE		0x30000000u
#define PVRSGX_HEAP_PDS_VERTEX		0x30400000u
#define PVRSGX_HEAP_KERNEL_DATA		0x32000000u
#define PVRSGX_HEAP_USSE_PIXEL		0x37000000u
#define PVRSGX_HEAP_USSE_PIXEL_SIZE	0x00500000u
#define PVRSGX_HEAP_USSE_VERTEX		0x3c000000u
#define PVRSGX_HEAP_USSE_VERTEX_SIZE	0x00200000u
#define PVRSGX_HEAP_GENERAL		0x3e000000u
#define PVRSGX_HEAP_TEXTURE		0xf0000000u

/* Each USE code base register covers a 512 KiB window. */
#define PVRSGX_USSE_WINDOW_LOG2		19
#define PVRSGX_USSE_PIXEL_BASE_INDEX	0
#define PVRSGX_USSE_PIXEL_BASES		10	/* code bases 0-9 reach it */
#define PVRSGX_USSE_VERTEX_BASE_INDEX	10
#define PVRSGX_USSE_VERTEX_BASES	4	/* code bases 10-13 reach it */
#define PVRSGX_USSE_SPARE_BASE_INDEX	14
#define PVRSGX_USSE_UKERNEL_BASE_INDEX	15

/* Host control block words. */
#define HOSTCTL_INIT_STATUS		0
#define HOSTCTL_POWER_STATUS		1
#define HOSTCTL_UK_LOCKUPS		3
#define HOSTCTL_UK_TIMER_CLOCK		6
#define HOSTCTL_INTERRUPT_FLAGS		8
#define HOSTCTL_INTERRUPT_CLEAR		9
#define HOSTCTL_ASSERT_FAIL		14

#define HOSTCTL_FLAGS			15

/* HOSTCTL_FLAGS: the host writes the background object's PDS words. */
#define HOSTCTL_HOST_BGBLOCK		BIT(0)

/* Feature bits of the microkernel file's header. */
#define PVRSGX_UKFW_CLEANUP_V2		BIT(0)	/* accepted, unused */
#define PVRSGX_UKFW_SECURE		BIT(1)
/* It counts finished jobs in pvrsgx_fw_ta3d_ctl.done_seq, then interrupts. */
#define PVRSGX_UKFW_DONE_SEQ		BIT(2)
/*
 * Runs on list 0 with the jobs, directories from the PD table, the firmware
 * directory back on list 0 before any completion (single-context cores).
 */
#define PVRSGX_UKFW_SINGLE_CONTEXT	BIT(3)
/*
 * At a render's completion (partial ones too), adds the ISP's eight
 * visibility counters into the 8 words render_details.vis_results names.
 */
#define PVRSGX_UKFW_VIS_RESULTS		BIT(4)
/*
 * SGX530: transfer command words 17-22 are ISP_ZLSCTL, the depth and stencil
 * load and store bases and BIF_ZLS_REQ_BASE (struct pvrsgx_fw_transfer_cmd).
 */
#define PVRSGX_UKFW_SGX530_ZLS		BIT(5)
/*
 * It invalidates the data cache itself: at the start of every event task and
 * before each transfer's 3D kick. An image without it (built UK_DCU_INVAL=0)
 * leaves the host to invalidate the cache once at init, before the init kick.
 */
#define PVRSGX_UKFW_DCU_INVAL		BIT(6)
/*
 * It runs PVRSGX_KCMD_RENDER_3D: a render job's 3D kicked in a render's order
 * (0x043c's handshake after the invalidates), completed on both the end of
 * render and the DPM's memory free, with the end-of-render 0x063c commit.
 */
#define PVRSGX_UKFW_RENDER_3D		BIT(7)
/*
 * SGX544 (UK_HOST_TA_EVENTS): the events of the TA, which the host runs, are the host's alone:
 * TA_FINISHED, out of memory, TA_TERMINATE. The microkernel neither handles nor acknowledges
 * them, and the driver keeps them from starting it. A driver that didn't would have the event
 * program started without end, so the bit is one of those an older driver refuses.
 */
#define PVRSGX_UKFW_HOST_TA_EVENTS	BIT(8)
/*
 * A build variant (UK_XR_RELEASE_BY_HOST, sgx544_ovl_one_list): a render's 3D completes at its
 * end and keeps its pages; pvrsgx_ta.c's scene_release() returns them.
 */
#define PVRSGX_UKFW_RELEASE_BY_HOST	BIT(9)
/*
 * With it (UK_HOST_EVENTS): the TA's and the DPM's events are the host's alone. The microkernel
 * neither handles nor acknowledges them, and the driver keeps them from starting it.
 */
#define PVRSGX_UKFW_HOST_EVENTS	BIT(10)
/*
 * What a TA beside a 3D on the one free list needs of the image: the host returns the 3D's
 * pages between the two, and no event of theirs is the microkernel's
 * (docs/porting/ta-3d-single-list.md §10-12). Without both the list breaks or an end is lost.
 */
#define PVRSGX_UKFW_FOR_ONE_LIST	(PVRSGX_UKFW_RELEASE_BY_HOST | PVRSGX_UKFW_HOST_EVENTS)

#define HOSTCTL_INIT_COMPLETE		BIT(0)
#define HOSTCTL_POWMAN_POWEROFF_COMPLETE BIT(3)
#define HOSTCTL_INTERRUPT_HWR		BIT(0)
#define HOSTCTL_INTERRUPT_ACTIVE_POWER	BIT(1)

/* 0x4a58 for an SGX544 image with these features. */
u32 pvrsgx_fw_master_events(u32 features);

int pvrsgx_fw_init(struct pvrsgx_device *sdev);
int pvrsgx_fw_pd_slot_get(struct pvrsgx_device *sdev, u32 pd);
void pvrsgx_fw_pd_slot_put(struct pvrsgx_device *sdev, int slot);
void pvrsgx_fw_fini(struct pvrsgx_device *sdev);
int pvrsgx_fw_start(struct pvrsgx_device *sdev);
void pvrsgx_fw_kick_inval(struct pvrsgx_device *sdev);
void pvrsgx_probe_init_regs(struct pvrsgx_device *sdev);
void pvrsgx_probe_init_late(struct pvrsgx_device *sdev);
struct seq_file;
void pvrsgx_fw_show_map(struct seq_file *m, struct pvrsgx_device *sdev);
int pvrsgx_fw_restart(struct pvrsgx_device *sdev);
int pvrsgx_fw_pause(struct pvrsgx_device *sdev);
void pvrsgx_fw_unpause(struct pvrsgx_device *sdev);
void pvrsgx_fw_stop(struct pvrsgx_device *sdev);
void pvrsgx_fw_halt(struct pvrsgx_device *sdev);
u32 pvrsgx_fw_hostctl(struct pvrsgx_device *sdev, unsigned int word);
void pvrsgx_fw_hostctl_set(struct pvrsgx_device *sdev, unsigned int word, u32 v);
void pvrsgx_fw_dump(struct seq_buf *sb, struct pvrsgx_device *sdev, unsigned int b,
		    const char *name);

/* Word i of the probe_kpage page: an address in the hole below the kernel code heap. */
#define PROBE_KPAGE_WORD(i)	(0x0e900000u + (i) * 0x100)

#endif /* PVRSGX_FW_H */
