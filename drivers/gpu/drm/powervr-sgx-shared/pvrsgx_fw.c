// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * Loading and starting the microkernel: the buffers, constants, PDS programs
 * and init scripts it needs.
 *
 * The host interface is version 1 of the microkernel's own
 * (DRM_POWERVR_SGX_FW_IF_V1). The microkernel file's header lists its entry
 * points and patch sites.
 */

#include <crypto/sha2.h>
#include <drm/drm_print.h>

#include <linux/bitfield.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/seq_buf.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_ccb.h"
#include "pvrsgx_core.h"
#include "pvrsgx_device.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_fwif.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_pds.h"

/* The microkernel file's header. */
#define UKFW_MAGIC0		0x35584753	/* "SGX5" */
#define UKFW_MAGIC1		0x4e524b55	/* "UKRN" */
#define UKFW_HEADER_MIN		0x60
#define UKFW_IF_MAJOR		1
#define UKFW_FEATURES		(PVRSGX_UKFW_CLEANUP_V2 | PVRSGX_UKFW_SECURE | \
				 PVRSGX_UKFW_DONE_SEQ | PVRSGX_UKFW_SINGLE_CONTEXT)
/* Bits 16-31: the microkernel's own build variants, nothing the host must know. */
#define UKFW_FEATURES_PRIVATE	GENMASK(31, 16)
#define UKFW_MAX_IMAGE		(CODE_ARENA_SIZE - PDS_BYTES - 0x10)

struct ukfw_header {
	__le32 magic[2];
	__le32 header_size;
	__le32 interface;
	__le32 features;
	__le32 image_size;
	__le32 image_crc32;
	__le32 n_entries;
	__le32 entries_off;
	__le32 n_patches;
	__le32 patches_off;
	__le32 core_rev;
	__le32 reserved[4];
	char build_id[32];
};

struct ukfw_pair {
	__le32 a, b;
};

enum ukfw_patch_value {
	UKFW_TA3DCTL = 1,
	UKFW_HOSTCTL,
	UKFW_CCBCTL,
	UKFW_CCB,
	UKFW_MISC,
	UKFW_PDTABLE,	/* single-context cores only */
};

/* The POWER command: data word 1. */
#define POWER_OFF			1

/* The microkernel's timer runs at 1 kHz. */
#define UKERNEL_TIMER_HZ	1000

/*
 * Where each buffer lives: its offset in the kernel data or code arena, and
 * its size.
 */
static const struct {
	bool code;
	u32 offset, size;
} layout[PVRSGX_FW_NBUF] = {
	[PVRSGX_FW_CCB] = { false, 0x0000, 0x2000 },
	[PVRSGX_FW_CCBCTL] = { false, 0x2000, 0x8 },
	[PVRSGX_FW_KICKER] = { false, 0x2010, 0x4 },
	[PVRSGX_FW_TA3DCTL] = { false, 0x3000, sizeof(struct pvrsgx_fw_ta3d_ctl) },
	/* Right after the control block, which fills 0x3000-0x30ff. */
	[PVRSGX_FW_HOSTCTL] = { false, 0x3100, 0x44 },
	[PVRSGX_FW_MISC] = { false, 0x3160, 0x54 },
	/* The image at 0, then the PDS programs from its end. */
	[PVRSGX_FW_UKERNEL] = { true, 0x0000, 0 },
	[PVRSGX_FW_PDS0] = { true, 0x000, PVRSGX_PDS_ONE_ROW_BYTES },
	[PVRSGX_FW_PDS1] = { true, 0x020, 0x38 },
	[PVRSGX_FW_PDS2] = { true, 0x060, 0x18 },
	[PVRSGX_FW_PDS3] = { true, 0x090, 0x100 },
	[PVRSGX_FW_PDS4] = { true, 0x190, 0x68 },
};

static_assert(0x3000 + sizeof(struct pvrsgx_fw_ta3d_ctl) <= 0x3100);

#define PDS_BYTES	0x200

#define DATA_ARENA_SIZE	0xe000
#define CODE_ARENA_SIZE	0xe000

/*
 * Real EDM init (docs/porting/cores/sgx530-edm-path.md): start the open
 * microkernel on a single-context core (the SGX530) through the §9 bare-DOUTU
 * launch folded into the real init. The §9 launch writes the task's code base
 * 15 with data-master 3, which makes it the EDM requestor, so EDMPROTECT admits
 * its stores (confirmed on hardware: the control block commits under EDMPROTECT).
 * The microkernel owns its own state; the host owns ui32InitStatus and does not
 * wait on it. Off by default; only a single-context core acts on it, so the
 * SGX545 path is unaffected.
 */
bool pvrsgx_edm_init;
module_param_named(edm_init, pvrsgx_edm_init, bool, 0444);
MODULE_PARM_DESC(edm_init, "Start the open microkernel via the §9 launch folded into real init (single-context cores)");

static u32 *fw_words(struct pvrsgx_device *sdev, enum pvrsgx_fw_buf b)
{
	return sdev->fw.cpu[b];
}

/* The TA3D control block as the microkernel left it (in-flight slot, PB state). */
void pvrsgx_fw_dump(struct seq_buf *sb, struct pvrsgx_device *sdev, unsigned int b,
		    const char *name)
{
	const u32 *w = fw_words(sdev, b);

	seq_buf_printf(sb, "%s @ 0x%08x:", name, sdev->fw.addr[b]);
	for (u32 i = 0; i < layout[b].size / 4; i++)
		seq_buf_printf(sb, "%s%08x", i % 8 ? " " : "\n  ", READ_ONCE(w[i]));
	seq_buf_puts(sb, "\n");
}

u32 pvrsgx_fw_hostctl(struct pvrsgx_device *sdev, unsigned int word)
{
	return READ_ONCE(fw_words(sdev, PVRSGX_FW_HOSTCTL)[word]);
}

void pvrsgx_fw_hostctl_set(struct pvrsgx_device *sdev, unsigned int word, u32 v)
{
	WRITE_ONCE(fw_words(sdev, PVRSGX_FW_HOSTCTL)[word], v);
}

/*
 * Fill one of the microkernel's limm placeholders (word 0 0x?dbeef, the value
 * bits of word 1 clear): bits 0-20 to word 0, 21-25 to word 1 bits 4-8, 26-31
 * to word 1 bits 12-17.
 */
static int fw_limm(struct pvrsgx_device *sdev, const struct pvrsgx_fw *f, u32 off, u32 v)
{
	u32 *i;

	if (off > f->image_size - 8)
		return -EINVAL;
	i = (u32 *)((u8 *)f->cpu[PVRSGX_FW_UKERNEL] + off);
	if ((i[0] & 0x1fffff) != 0xdbeef || (i[1] & 0x0003f1f0)) {
		drm_err(&sdev->base, "%s: no patch placeholder at +0x%x\n", f->name, off);
		return -EINVAL;
	}
	i[0] = (i[0] & 0xffe00000) | (v & 0x1fffff);
	i[1] = (i[1] & 0xfffc0e0f) | ((v >> 17) & 0x1f0) | ((v >> 26) << 12);
	return 0;
}

/*
 * The microkernel's control block, rebuilt at every start: after a reset it
 * must not find the previous run's render in flight.
 */
static void ta3dctl_fill(struct pvrsgx_device *sdev)
{
	struct pvrsgx_fw_ta3d_ctl *t = sdev->fw.cpu[PVRSGX_FW_TA3DCTL];
	struct pvrsgx_fw *f = &sdev->fw;

	memset(t, 0, sizeof(*t));
	t->self = f->addr[PVRSGX_FW_TA3DCTL];
	t->host_ctl = f->addr[PVRSGX_FW_HOSTCTL];
	t->ccb_ctl = f->addr[PVRSGX_FW_CCBCTL];
	t->ccb = f->addr[PVRSGX_FW_CCB];
	t->kernel_pd = pvrsgx_mmu_pd_addr(sdev->kernel_mmu);
	/* A fresh microkernel counts finished jobs from 0, and no earlier no-op. */
	WRITE_ONCE(sdev->done_seq, 0);
	WRITE_ONCE(sdev->noops_seen, READ_ONCE(sdev->noops_sent));
}

static int fw_apply_patches(struct pvrsgx_device *sdev, const struct pvrsgx_fw *f)
{
	static const enum pvrsgx_fw_buf value_buf[] = {
		[UKFW_TA3DCTL] = PVRSGX_FW_TA3DCTL,
		[UKFW_HOSTCTL] = PVRSGX_FW_HOSTCTL,
		[UKFW_CCBCTL] = PVRSGX_FW_CCBCTL,
		[UKFW_CCB] = PVRSGX_FW_CCB,
		[UKFW_MISC] = PVRSGX_FW_MISC,
	};
	int err;

	for (u32 i = 0; i < f->n_patches; i++) {
		u32 v = f->patches[i][1];

		if (v == UKFW_PDTABLE && !f->pdtable.pages) {
			drm_err(&sdev->base, "%s: a PD table patch on a multi-context core\n",
				f->name);
			return -EINVAL;
		}
		err = fw_limm(sdev, f, f->patches[i][0],
			      v == UKFW_PDTABLE ? f->pdtable.dev_addr : f->addr[value_buf[v]]);
		if (err)
			return err;
	}
	return 0;
}

/*
 * The open microkernel's entry programs and patches, from its file header.
 * A PDS program it doesn't list enters where program 0 does: its event entry
 * dispatches every event itself.
 */
static int fw_build_open(struct pvrsgx_device *sdev)
{
	struct pvrsgx_fw *f = &sdev->fw;
	u32 entry[5];
	int err;

	if (sdev->family->event_pds_one_row) {
		const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);
		u32 offset;

		if (f->addr[PVRSGX_FW_UKERNEL] != h->kernel_code.base)
			return -EINVAL;
		err = pvrsgx_pds_one_row_offset(h->pds_pixel.base,
					       f->addr[PVRSGX_FW_PDS0], &offset);
		if (err)
			return err;
		pvrsgx_pds_one_row_entry(f->cpu[PVRSGX_FW_PDS0]);
	} else {
		/* The header check guarantees program 0 is listed. */
		for (u32 i = 0; i < f->n_entries; i++)
			if (!f->entries[i][0])
				memset32(entry, f->entries[i][1], ARRAY_SIZE(entry));
		for (u32 i = 0; i < f->n_entries; i++)
			entry[f->entries[i][0]] = f->entries[i][1];
		for (u32 p = 0; p < ARRAY_SIZE(entry); p++)
			pvrsgx_pds_entry(sdev, PVRSGX_FW_PDS0 + p, entry[p]);
	}

	return fw_apply_patches(sdev, f);
}

/* Upload and patch the microkernel and assemble its entry programs. */
static int fw_build(struct pvrsgx_device *sdev, const u8 *image)
{
	struct pvrsgx_fw *f = &sdev->fw;

	memcpy(f->cpu[PVRSGX_FW_UKERNEL], image, f->image_size);

	return fw_build_open(sdev);
}

/* Copy n pairs at off of the file, or NULL if they run past its end. */
static u32 (*ukfw_table(const u8 *data, size_t size, u32 off, u32 n))[2]
{
	const struct ukfw_pair *src = (const void *)(data + off);
	u32 (*t)[2];

	if (!n || n > 64 || off > size || n * sizeof(*src) > size - off || !IS_ALIGNED(off, 4))
		return NULL;
	t = kmalloc_array(n, sizeof(*t), GFP_KERNEL);
	if (!t)
		return NULL;
	for (u32 i = 0; i < n; i++) {
		t[i][0] = le32_to_cpu(src[i].a);
		t[i][1] = le32_to_cpu(src[i].b);
	}
	return t;
}

/*
 * The microkernel file: check the header and take
 * its image and tables into f. -ENOENT if data is not one; on -EINVAL, *why
 * says what is wrong. f's tables and image are the caller's to free either way.
 */
static int ukfw_parse(const u8 *data, size_t size, struct pvrsgx_fw *f, const char **why)
{
	const struct ukfw_header *h = (const void *)data;
	u32 hsize, isize, iface;
	bool entry0 = false;

	if (size < UKFW_HEADER_MIN || le32_to_cpu(h->magic[0]) != UKFW_MAGIC0 ||
	    le32_to_cpu(h->magic[1]) != UKFW_MAGIC1)
		return -ENOENT;
	hsize = le32_to_cpu(h->header_size);
	isize = le32_to_cpu(h->image_size);
	iface = le32_to_cpu(h->interface);
	f->features = le32_to_cpu(h->features);
	*why = "bad sizes";
	if (hsize < UKFW_HEADER_MIN || !IS_ALIGNED(hsize, 8) || hsize > size ||
	    !isize || !IS_ALIGNED(isize, 8) || isize > size - hsize || isize > UKFW_MAX_IMAGE)
		return -EINVAL;
	*why = "interface or features not supported";
	if (iface >> 16 != UKFW_IF_MAJOR ||
	    (f->features & ~(UKFW_FEATURES | UKFW_FEATURES_PRIVATE)))
		return -EINVAL;
	*why = "image CRC mismatch";
	if (crc32_le(~0, data + hsize, isize) != ~le32_to_cpu(h->image_crc32))
		return -EINVAL;

	*why = "bad entry or patch table";
	f->n_entries = le32_to_cpu(h->n_entries);
	f->n_patches = le32_to_cpu(h->n_patches);
	f->entries = ukfw_table(data, size, le32_to_cpu(h->entries_off), f->n_entries);
	if (f->n_patches)
		f->patches = ukfw_table(data, size, le32_to_cpu(h->patches_off), f->n_patches);
	if (!f->entries || (f->n_patches && !f->patches))
		return -EINVAL;
	for (u32 i = 0; i < f->n_entries; i++) {
		if (f->entries[i][0] > 4 || f->entries[i][1] >= isize ||
		    !IS_ALIGNED(f->entries[i][1], 8))
			return -EINVAL;
		entry0 |= !f->entries[i][0];
	}
	for (u32 i = 0; i < f->n_patches; i++) {
		if (f->patches[i][0] > isize - 8 || !IS_ALIGNED(f->patches[i][0], 8) ||
		    f->patches[i][1] < UKFW_TA3DCTL || f->patches[i][1] > UKFW_PDTABLE)
			return -EINVAL;
	}
	if (!entry0)
		return -EINVAL;

	f->image_size = isize;
	f->image = kmemdup(data + hsize, isize, GFP_KERNEL);
	return f->image ? 0 : -ENOMEM;
}

/* The one-row Host Control checkpoint owns only these four relocations. */
static bool ukfw_one_row_hostctl(const struct pvrsgx_fw *f, u32 image_rev, u32 core_rev)
{
	const u32 required = BIT(UKFW_HOSTCTL) | BIT(UKFW_CCBCTL) |
			     BIT(UKFW_CCB) | BIT(UKFW_MISC);
	u32 present = 0;

	if (f->features != PVRSGX_UKFW_SINGLE_CONTEXT ||
	    !image_rev || image_rev != core_rev || f->n_entries != 1 ||
	    f->entries[0][0] || f->entries[0][1])
		return false;

	/* ukfw_parse() has already validated the range of every patch kind. */
	for (u32 i = 0; i < f->n_patches; i++)
		present |= BIT(f->patches[i][1]);

	return present == required;
}

static int ukfw_load(struct pvrsgx_device *sdev, const struct firmware *fw)
{
	const struct ukfw_header *h = (const void *)fw->data;
	struct pvrsgx_fw *f = &sdev->fw;
	const char *why = "";
	u32 iface;
	int err;

	err = ukfw_parse(fw->data, fw->size, f, &why);
	if (err == -EINVAL)
		drm_err(&sdev->base, "%s: %s\n", f->name, why);
	if (err)
		return err;
	if (sdev->family->event_pds_one_row &&
	    !ukfw_one_row_hostctl(f, le32_to_cpu(h->core_rev), sdev->core_rev)) {
		drm_err(&sdev->base, "%s: not a matching one-row Host Control image\n", f->name);
		return -EINVAL;
	}
	/*
	 * Secure mode keeps the firmware out of every client directory, which a
	 * single-context core can't do: there the image must not claim it.
	 */
	if (pvrsgx_core_single_context(sdev->family)) {
		if ((f->features & (PVRSGX_UKFW_SECURE | PVRSGX_UKFW_SINGLE_CONTEXT)) !=
		    PVRSGX_UKFW_SINGLE_CONTEXT) {
			drm_err(&sdev->base, "%s: not an image for a single-context core\n",
				f->name);
			return -EINVAL;
		}
	} else if (f->features & PVRSGX_UKFW_SINGLE_CONTEXT) {
		drm_err(&sdev->base, "%s: an image for a single-context core\n", f->name);
		return -EINVAL;
	} else if (!(f->features & PVRSGX_UKFW_SECURE)) {
		drm_err(&sdev->base, "%s: not a secure-mode image; clients would reach the firmware\n",
			f->name);
		return -EINVAL;
	}
	iface = le32_to_cpu(h->interface);
	if (h->core_rev && le32_to_cpu(h->core_rev) != sdev->core_rev)
		drm_warn(&sdev->base, "%s: validated on core revision 0x%x, this is 0x%x\n",
			 f->name, le32_to_cpu(h->core_rev), sdev->core_rev);
	drm_info(&sdev->base, "%s: open microkernel %.32s, interface %u.%u, features 0x%x\n",
		 f->name, h->build_id, iface >> 16, iface & 0xffff, f->features);
	return 0;
}

/* The #238/#245 checkpoint addresses, shared with its V1 relocations. */
#define SGX531_HOSTCTL_PDS_VA	0x0dc00000
#define SGX531_HOSTCTL_USE_VA	0x0e400000
#define SGX531_HOSTCTL_SCRATCH_VA	0x0e401000
#define SGX531_HOSTCTL_CCB_VA	0x0e402000
#define SGX531_HOSTCTL_SCRATCH_GUARD	0xa5c3f17e

enum sgx531_hostctl_page {
	SGX531_HOSTCTL_DIR,
	SGX531_HOSTCTL_PDS_PT,
	SGX531_HOSTCTL_USE_PT,
	SGX531_HOSTCTL_PDS,
	SGX531_HOSTCTL_USE,
	SGX531_HOSTCTL_SCRATCH,
	SGX531_HOSTCTL_DATA,
	SGX531_HOSTCTL_PAGES = SGX531_HOSTCTL_DATA + 4,
};

#define SGX531_HOSTCTL_BYTES	(SGX531_HOSTCTL_PAGES * SZ_4K)

/*
 * Command completion is a workload witness. A published arena also needs
 * this owner's independently verified stop and root detachment.
 */
static bool sgx531_hostctl_releasable(const struct sgx531_hostctl_owner *owner)
{
	return !owner->published ||
	       (owner->phase == SGX531_HOSTCTL_COMMAND_COMPLETE && owner->detach_verified);
}

#define SGX531_TRACE_FIRST_WORD	3
#define SGX531_TRACE_COUNT	7
#define SGX531_TRACE_GUARD	0xa5c3f17e
#define SGX531_TRACE_PHASE_BASE	0x531c1000

static int sgx531_hostctl_trace(struct device *dev, const __le32 *misc,
			      unsigned int count)
{
	__le32 phases[SGX531_TRACE_COUNT];
	u32 before, after;
	int err = 0;

	before = le32_to_cpu(READ_ONCE(misc[SGX531_TRACE_FIRST_WORD - 1]));
	after = le32_to_cpu(READ_ONCE(misc[SGX531_TRACE_FIRST_WORD + SGX531_TRACE_COUNT]));
	if (before != SGX531_TRACE_GUARD || after != SGX531_TRACE_GUARD)
		err = -EIO;
	for (unsigned int i = 0; i < ARRAY_SIZE(phases); i++) {
		u32 expected = i < count ? SGX531_TRACE_PHASE_BASE + i + 1 : 0;

		phases[i] = READ_ONCE(misc[SGX531_TRACE_FIRST_WORD + i]);
		if (le32_to_cpu(phases[i]) != expected)
			err = -EIO;
	}
	dev_info(dev, "SGX531 CCB trace expected %u phases, LE bytes %*phN guards %#x/%#x result %d\n",
		 count, (int)sizeof(phases), phases, before, after, err);
	return err;
}

int pvrsgx_fw_hostctl_receipt(struct device *dev, struct sgx531_hostctl_owner *owner,
			     const struct pvrsgx_fw *f,
			     const struct sgx531_hostctl_observation *obs)
{
	const __le32 *hostctl = f->cpu[PVRSGX_FW_HOSTCTL];
	const __le32 *ctl = f->cpu[PVRSGX_FW_CCBCTL];
	const __le32 *kicker = f->cpu[PVRSGX_FW_KICKER];
	const __le32 *misc = f->cpu[PVRSGX_FW_MISC];
	const __le32 *scratch = owner->cpu + SGX531_HOSTCTL_SCRATCH * SZ_4K;
	unsigned int sequence = owner->phase == SGX531_HOSTCTL_WAIT_SECOND_COMMAND ? 2 : 1;
	u32 init, cursor, producer, ready, receipt, kicks;

	if (owner->phase == SGX531_HOSTCTL_COMMAND_COMPLETE)
		return -EALREADY;
	if (owner->phase != SGX531_HOSTCTL_UNCHECKED) {
		unsigned int generation = owner->phase == SGX531_HOSTCTL_WAIT_READY ? 1 : sequence + 1;

		if (!owner->published || !obs)
			return -EINVAL;
		if (obs->wait_result) {
			if (owner->phase_trace) {
				dma_rmb();
				sgx531_hostctl_trace(dev, misc, 1 + 3 * (generation - 1));
			}
			return obs->wait_result;
		}
		if (obs->irq_generation != generation ||
		    obs->irq_status != SGX531_HOSTCTL_SW_IRQ || obs->irq_pending ||
		    (obs->bif_status & GENMASK(13, 0)))
			return -EIO;
	} else if (owner->published || obs) {
		return -EINVAL;
	}

	/* The firmware fences MISC before publishing init and the read cursor. */
	init = le32_to_cpu(READ_ONCE(hostctl[HOSTCTL_INIT_STATUS]));
	cursor = le32_to_cpu(READ_ONCE(ctl[1]));
	dma_rmb();
	producer = le32_to_cpu(READ_ONCE(ctl[0]));
	ready = le32_to_cpu(READ_ONCE(misc[1]));
	receipt = le32_to_cpu(READ_ONCE(misc[0]));
	kicks = le32_to_cpu(READ_ONCE(*kicker));
	if (le32_to_cpu(READ_ONCE(scratch[3])) != SGX531_HOSTCTL_SCRATCH_GUARD)
		return -EIO;
	if (owner->phase_trace) {
		unsigned int count = 0;

		if (owner->phase == SGX531_HOSTCTL_WAIT_READY)
			count = 1;
		else if (owner->phase != SGX531_HOSTCTL_UNCHECKED)
			count = 1 + 3 * sequence;
		if (sgx531_hostctl_trace(dev, misc, count))
			return -EIO;
	}

	switch (owner->phase) {
	case SGX531_HOSTCTL_UNCHECKED:
		if (init || cursor || producer || ready || receipt || kicks)
			return -EIO;
		owner->phase = SGX531_HOSTCTL_WAIT_READY;
		return 0;
	case SGX531_HOSTCTL_WAIT_READY:
		if (init != HOSTCTL_INIT_COMPLETE || ready != SGX531_HOSTCTL_READY ||
		    cursor || producer || receipt || kicks || obs->command_seq)
			return -EIO;
		owner->phase = SGX531_HOSTCTL_WAIT_COMMAND;
		return 0;
	case SGX531_HOSTCTL_WAIT_COMMAND:
	case SGX531_HOSTCTL_WAIT_SECOND_COMMAND:
		if (init != HOSTCTL_INIT_COMPLETE || ready != SGX531_HOSTCTL_READY ||
		    cursor != sequence || producer != sequence || kicks != sequence ||
		    receipt != sgx531_hostctl_command_cookie(sequence) ||
		    obs->command_seq != sequence)
			return -EIO;
		if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_REPEAT) && sequence == 1)
			owner->phase = SGX531_HOSTCTL_WAIT_SECOND_COMMAND;
		else
			owner->phase = SGX531_HOSTCTL_COMMAND_COMPLETE;
		return 0;
	default:
		return -EINVAL;
	}
}

/* Build only the qualified leaves in zeroed, still-unpublished backing. */
static int sgx531_hostctl_tables(void *cpu, dma_addr_t dma)
{
	__le32 *directory = cpu;
	__le32 *pds = cpu + SGX531_HOSTCTL_PDS_PT * SZ_4K;
	__le32 *use = cpu + SGX531_HOSTCTL_USE_PT * SZ_4K;
	__le32 *scratch = cpu + SGX531_HOSTCTL_SCRATCH * SZ_4K;
	const u32 ro = SGX_MMU_PTE_VALID | SGX_MMU_PTE_READONLY;

	static_assert(SGX531_HOSTCTL_USE_VA >> 22 != SGX531_HOSTCTL_PDS_VA >> 22);
	static_assert(SGX531_HOSTCTL_SCRATCH_VA == SGX531_HOSTCTL_USE_VA + SZ_4K);
	static_assert(SGX531_HOSTCTL_CCB_VA == SGX531_HOSTCTL_USE_VA + SZ_8K);
	static_assert(SGX531_HOSTCTL_USE_VA >> 22 == (SGX531_HOSTCTL_CCB_VA + SZ_16K - 1) >> 22);
	if (!dma || !IS_ALIGNED(dma, SZ_4K) || dma > U32_MAX - (SGX531_HOSTCTL_BYTES - 1))
		return -ERANGE;

	directory[SGX531_HOSTCTL_PDS_VA >> 22] =
		cpu_to_le32((dma + SGX531_HOSTCTL_PDS_PT * SZ_4K) | SGX_MMU_PDE_VALID);
	directory[SGX531_HOSTCTL_USE_VA >> 22] =
		cpu_to_le32((dma + SGX531_HOSTCTL_USE_PT * SZ_4K) | SGX_MMU_PDE_VALID);
	pds[0] = cpu_to_le32((dma + SGX531_HOSTCTL_PDS * SZ_4K) | ro);
	use[0] = cpu_to_le32((dma + SGX531_HOSTCTL_USE * SZ_4K) | ro);
	use[1] = cpu_to_le32((dma + SGX531_HOSTCTL_SCRATCH * SZ_4K) | SGX_MMU_PTE_VALID);
	for (unsigned int i = 0; i < 4; i++)
		use[2 + i] = cpu_to_le32((dma + (SGX531_HOSTCTL_DATA + i) * SZ_4K) |
					(i < 2 ? ro : SGX_MMU_PTE_VALID));
	scratch[3] = cpu_to_le32(SGX531_HOSTCTL_SCRATCH_GUARD);
	return 0;
}

/*
 * Build into caller-owned, unpublished buffers. The caller discards the
 * buffers on failure. This function neither maps nor publishes GPU memory.
 */
static int fw_stage_hostctl(struct pvrsgx_device *sdev, struct pvrsgx_fw *f,
			    const struct firmware *blob, const struct pvrsgx_kmem *pds)
{
	const struct ukfw_header *h = (const void *)blob->data;
	const char *why;
	u32 offset;
	int err;

	err = ukfw_parse(blob->data, blob->size, f, &why);
	if (err)
		return err;
	if (!ukfw_one_row_hostctl(f, le32_to_cpu(h->core_rev), sdev->core_rev) ||
	    f->image_size > f->code.size || pds->size < PVRSGX_PDS_ONE_ROW_BYTES ||
	    f->code.dev_addr != SGX531_HOSTCTL_USE_VA ||
	    f->data.dev_addr != SGX531_HOSTCTL_CCB_VA ||
	    pds->dev_addr != SGX531_HOSTCTL_PDS_VA)
		return -EINVAL;
	err = pvrsgx_pds_one_row_offset(SGX531_HOSTCTL_PDS_VA, pds->dev_addr, &offset);
	if (err)
		return err;

	for (unsigned int b = PVRSGX_FW_CCB; b < PVRSGX_FW_UKERNEL; b++) {
		u32 off = layout[b].offset;

		if (off > f->data.size || layout[b].size > f->data.size - off)
			return -EINVAL;
		f->cpu[b] = f->data.cpu + off;
		f->addr[b] = f->data.dev_addr + off;
	}
	f->cpu[PVRSGX_FW_UKERNEL] = f->code.cpu;
	f->addr[PVRSGX_FW_UKERNEL] = f->code.dev_addr;
	f->cpu[PVRSGX_FW_PDS0] = pds->cpu;
	f->addr[PVRSGX_FW_PDS0] = pds->dev_addr;
	memcpy(f->code.cpu, f->image, f->image_size);
	err = fw_apply_patches(sdev, f);
	if (!err)
		pvrsgx_pds_one_row_entry(pds->cpu);
	return err;
}

static bool sgx531_hostctl_known_image(const struct firmware *blob, bool *phase_trace)
{
	static const u8 expected[SHA256_DIGEST_SIZE] = {
		0x6f, 0xc1, 0xfd, 0x4f, 0x74, 0x17, 0x51, 0x23,
		0x41, 0x8a, 0x91, 0x4d, 0xef, 0x64, 0xa5, 0x29,
		0x1a, 0x2b, 0x60, 0xa4, 0xe6, 0x99, 0xfc, 0x61,
		0x91, 0x32, 0xe0, 0xc8, 0x70, 0x21, 0x7b, 0x73,
	};
	static const u8 expected_repeat[SHA256_DIGEST_SIZE] = {
		0xa7, 0xfc, 0xcb, 0x69, 0xe1, 0x61, 0x51, 0xa1,
		0x6f, 0xe8, 0x19, 0xd2, 0x49, 0x4f, 0xb2, 0x29,
		0xf3, 0x15, 0x7e, 0x03, 0x5c, 0x89, 0xf7, 0xf4,
		0x5f, 0xa2, 0x27, 0x2a, 0x99, 0x2d, 0x5c, 0x33,
	};
	/* tools/build_sgx531_open_ukernel.py uses a distinct build ID. */
	static const u8 expected_llvm_repeat[SHA256_DIGEST_SIZE] = {
		0x9a, 0x32, 0x66, 0x66, 0x16, 0x5e, 0x44, 0x97,
		0xc7, 0xac, 0x18, 0xc7, 0xf8, 0xb6, 0xa1, 0xbb,
		0x3b, 0x19, 0x6d, 0xd5, 0xfe, 0xad, 0x60, 0x9c,
		0x72, 0xf7, 0x59, 0x89, 0xfd, 0x2e, 0xfd, 0xd8,
	};
	static const u8 expected_trace[SHA256_DIGEST_SIZE] = {
		0xd4, 0xdc, 0xec, 0x6d, 0x9c, 0x95, 0x01, 0xd7,
		0x89, 0x2c, 0x68, 0xae, 0x1b, 0x69, 0xf2, 0x40,
		0x5d, 0xb4, 0x7d, 0x07, 0x02, 0xa0, 0xd0, 0x1b,
		0xb3, 0x51, 0xb6, 0xe7, 0x25, 0xe3, 0x80, 0xb9,
	};
	bool repeat = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_REPEAT);
	u8 digest[SHA256_DIGEST_SIZE];

	if (repeat && blob->size == 2760) {
		sha256(blob->data, blob->size, digest);
		*phase_trace = !memcmp(digest, expected_trace, sizeof(digest));
		return *phase_trace;
	}
	if (blob->size != (repeat ? 2424 : 1464))
		return false;
	sha256(blob->data, blob->size, digest);
	if (!repeat)
		return !memcmp(digest, expected, sizeof(digest));

	return !memcmp(digest, expected_repeat, sizeof(digest)) ||
	       !memcmp(digest, expected_llvm_repeat, sizeof(digest));
}

static int sgx531_hostctl_lock_image(struct pvrsgx_device *sdev, struct pvrsgx_fw *f)
{
	static const u8 expected[SHA256_DIGEST_SIZE] = {
		0xc3, 0x9a, 0x07, 0x3c, 0xdf, 0x96, 0x2c, 0x0b,
		0x92, 0xb0, 0xac, 0x0f, 0x34, 0x33, 0xa5, 0x84,
		0x1a, 0xbd, 0xd5, 0x83, 0x47, 0x2e, 0x34, 0x31,
		0x73, 0x61, 0x7c, 0x71, 0xf3, 0xc3, 0x06, 0xc7,
	};
	const struct firmware *blob;
	u8 digest[SHA256_DIGEST_SIZE];
	int err;

	err = request_firmware_direct(&blob, "powervr_sgx/sgx531_lock_probe.use", sdev->base.dev);
	if (err)
		return err;
	err = -EINVAL;
	if (blob->size == 424 && blob->size <= f->code.size) {
		sha256(blob->data, blob->size, digest);
		if (!memcmp(digest, expected, sizeof(expected))) {
			memset(f->code.cpu, 0, f->code.size);
			memcpy(f->code.cpu, blob->data, blob->size);
			f->image_size = blob->size;
			err = 0;
		}
	}
	release_firmware(blob);
	return err;
}

int pvrsgx_sgx531_check_quarantine(struct sgx531_recovery_test *test)
{
	u8 digest[SHA256_DIGEST_SIZE];

	dma_rmb();
	for (unsigned int i = 0; i < test->count; i++) {
		sha256(test->arenas[i].cpu, SGX531_HOSTCTL_BYTES, digest);
		if (memcmp(digest, test->arenas[i].digest, sizeof(digest)))
			return -EUCLEAN;
	}
	return 0;
}

int pvrsgx_fw_hostctl_stage_test(struct pvrsgx_device *sdev, sgx531_hostctl_run run)
{
	const struct firmware *blob;
	struct pvrsgx_fw f = {
		.name = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_REPEAT) ?
			"powervr_sgx/sgx531_hostctl_repeat.ukfw" :
			"powervr_sgx/sgx531_hostctl_checkpoint.ukfw",
	};
	struct pvrsgx_kmem pds = { .dev_addr = SGX531_HOSTCTL_PDS_VA, .size = SZ_4K };
	struct device *dev = sdev->base.dev;
	struct sgx531_hostctl_owner owner = {};
	int err;

	struct sgx531_recovery_test *test = sdev->sgx531_recovery;
	static const u8 recovery_digest[SHA256_DIGEST_SIZE] = {
		0x67, 0x4f, 0x54, 0x2f, 0x05, 0x68, 0x21, 0x48,
		0x9a, 0xf9, 0x83, 0x7f, 0x08, 0xfe, 0xbd, 0x2c,
		0x83, 0x54, 0xe6, 0x59, 0x55, 0x05, 0xc1, 0xc3,
		0x83, 0xae, 0x59, 0xe5, 0xc6, 0x03, 0x58, 0xae,
	};
	u8 digest[SHA256_DIGEST_SIZE];

	if (test && test->count == ARRAY_SIZE(test->arenas))
		return -ENOSPC;
	if (test && test->inject)
		f.name = "powervr_sgx/sgx531_recovery.ukfw";

	err = request_firmware_direct(&blob, f.name, dev);
	if (err)
		return err;
	if (test && test->inject) {
		sha256(blob->data, blob->size, digest);
		if (memcmp(digest, recovery_digest, sizeof(digest))) {
			err = -EINVAL;
			goto release;
		}
	} else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CCB_RUN) &&
	    run && !sgx531_hostctl_known_image(blob, &owner.phase_trace)) {
		err = -EINVAL;
		goto release;
	}
	owner.cpu = dma_alloc_coherent(dev, SGX531_HOSTCTL_BYTES, &owner.dma, GFP_KERNEL);
	if (!owner.cpu) {
		err = -ENOMEM;
		goto release;
	}
	memset(owner.cpu, 0, SGX531_HOSTCTL_BYTES);
	err = sgx531_hostctl_tables(owner.cpu, owner.dma);
	if (err)
		goto free;
	f.data = (struct pvrsgx_kmem) {
		.cpu = owner.cpu + SGX531_HOSTCTL_DATA * SZ_4K,
		.dev_addr = SGX531_HOSTCTL_CCB_VA, .size = SZ_16K,
	};
	f.code = (struct pvrsgx_kmem) {
		.cpu = owner.cpu + SGX531_HOSTCTL_USE * SZ_4K,
		.dev_addr = SGX531_HOSTCTL_USE_VA, .size = SZ_4K,
	};
	pds.cpu = owner.cpu + SGX531_HOSTCTL_PDS * SZ_4K;
	err = fw_stage_hostctl(sdev, &f, blob, &pds);
	if (!err && owner.phase_trace) {
		__le32 *misc = f.cpu[PVRSGX_FW_MISC];

		misc[SGX531_TRACE_FIRST_WORD - 1] = cpu_to_le32(SGX531_TRACE_GUARD);
		misc[SGX531_TRACE_FIRST_WORD + SGX531_TRACE_COUNT] = cpu_to_le32(SGX531_TRACE_GUARD);
	}
	if (!err)
		err = pvrsgx_fw_hostctl_receipt(dev, &owner, &f, NULL);
	if (!err && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_LOCK_PROBE))
		err = sgx531_hostctl_lock_image(sdev, &f);
	if (!err)
		dev_info(dev, "SGX531 Host Control staged %u USE bytes and seven leaves in unpublished root %pad\n",
			 f.image_size, &owner.dma);
	kfree(f.entries);
	kfree(f.patches);
	kfree(f.image);
	if (!err && run)
		err = run(sdev, &f, &owner);
free:
	if (test && owner.published) {
		unsigned int n = test->count++;

		test->arenas[n].cpu = owner.cpu;
		test->arenas[n].dma = owner.dma;
		dma_rmb();
		sha256(owner.cpu, SGX531_HOSTCTL_BYTES, test->arenas[n].digest);
		dev_info(dev, "SGX531 recovery arena %u root %pad retained detach %u result %d\n",
			 n, &owner.dma, owner.detach_verified, err);
	} else if (sgx531_hostctl_releasable(&owner))
		dma_free_coherent(dev, SGX531_HOSTCTL_BYTES, owner.cpu, owner.dma);
	else {
		sdev->sgx531_retained_root = owner.cpu;
		sdev->sgx531_retained_dma = owner.dma;
		dev_err(dev, "SGX531 CCB root %pad verification failed (%d); retaining DMA and power\n",
			&owner.dma, err);
	}
release:
	release_firmware(blob);
	return err;
}

/*
 * Single-context cores: the microkernel loads list 0 from this table, by the
 * slot a HW context names, so no directory address it loads is GPU-writable.
 * Read-only on the GPU, between the code arena and the kernel code objects.
 * Every slot no VM holds names the firmware's directory.
 */
#define PDTABLE_OFFSET	0xf000
#define PDTABLE_SLOTS	(SGX_MMU_PAGE_SIZE / sizeof(u32))

/* The PD table sits past the code arena, inside the kernel code heap's first 64 KiB. */
static_assert(PDTABLE_OFFSET >= CODE_ARENA_SIZE);
static_assert(SZ_64K - SGX_MMU_PAGE_SIZE >= PDTABLE_OFFSET);

static int pdtable_init(struct pvrsgx_device *sdev)
{
	struct pvrsgx_fw *f = &sdev->fw;
	int err;

	if (!pvrsgx_core_single_context(sdev->family))
		return 0;
	err = pvrsgx_kmem_alloc(sdev, &f->pdtable,
				pvrsgx_heaps(sdev)->kernel_code.base + PDTABLE_OFFSET,
				SGX_MMU_PAGE_SIZE, SGX_MMU_PTE_READONLY, 0);
	if (err)
		return err;
	memset32(f->pdtable.cpu, pvrsgx_mmu_pd_addr(sdev->kernel_mmu), PDTABLE_SLOTS);
	return 0;
}

/* A slot naming directory pd, for a new VM; its HW contexts carry the slot. */
int pvrsgx_fw_pd_slot_get(struct pvrsgx_device *sdev, u32 pd)
{
	int slot = ida_alloc_range(&sdev->fw.pd_slots, 1, PDTABLE_SLOTS - 1, GFP_KERNEL);

	if (slot < 0)
		return slot;
	WRITE_ONCE(((u32 *)sdev->fw.pdtable.cpu)[slot], pd);
	/* In memory before any command names the slot. */
	wmb();
	/* And not a stale line in the GPU's data cache, should the table be read through it. */
	mutex_lock(&sdev->ccb_lock);
	sdev->fw.cache_control |= PVRSGX_CC_INVAL_DATA;
	mutex_unlock(&sdev->ccb_lock);
	return slot;
}

/* The VM is gone: its slot names the firmware's directory again. */
void pvrsgx_fw_pd_slot_put(struct pvrsgx_device *sdev, int slot)
{
	WRITE_ONCE(((u32 *)sdev->fw.pdtable.cpu)[slot], pvrsgx_mmu_pd_addr(sdev->kernel_mmu));
	/* The slot names the firmware's directory before another VM can take it. */
	wmb();
	ida_free(&sdev->fw.pd_slots, slot);
}

/* The arenas and the built image, once the file is loaded. */
static int fw_arenas(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);
	struct pvrsgx_fw *f = &sdev->fw;
	u32 pds_base;
	int err;

	f->interface = DRM_POWERVR_SGX_FW_IF_V1;

	/*
	 * The PTE flags: data read-write and EDM-protected where the core allows
	 * it, code read-only.
	 */
	err = pvrsgx_kmem_alloc(sdev, &f->data, h->kernel_data.base, DATA_ARENA_SIZE,
				SGX_MMU_PTE_CACHECONSISTENT |
				(pvrsgx_data_edmprotect(sdev->family) ?
				 SGX_MMU_PTE_EDMPROTECT : 0), 0);
	if (err)
		return err;
	err = pvrsgx_kmem_alloc(sdev, &f->code, h->kernel_code.base, CODE_ARENA_SIZE,
				SGX_MMU_PTE_READONLY, 0);
	if (err)
		return err;
	err = pdtable_init(sdev);
	if (err)
		return err;

	pds_base = ALIGN(f->image_size, 0x10);
	for (int b = 0; b < PVRSGX_FW_NBUF; b++) {
		struct pvrsgx_kmem *km = layout[b].code ? &f->code : &f->data;
		u32 off = layout[b].offset;

		if (b >= PVRSGX_FW_PDS0 && b <= PVRSGX_FW_PDS4)
			off += pds_base;
		f->addr[b] = km->dev_addr + off;
		f->cpu[b] = (u8 *)km->cpu + off;
	}
	return fw_build(sdev, f->image);
}

int pvrsgx_fw_init(struct pvrsgx_device *sdev)
{
	struct pvrsgx_fw *f = &sdev->fw;
	const struct firmware *fw;
	int err;

	ida_init(&f->pd_slots);
	f->name = sdev->core->fw_name;
	err = request_firmware(&fw, f->name, sdev->base.dev);
	if (err) {
		drm_err(&sdev->base, "no microkernel: %s (%d)\n", f->name, err);
		return err;
	}
	err = ukfw_load(sdev, fw);
	if (err == -ENOENT)
		drm_err(&sdev->base, "%s: not a microkernel file\n", f->name);
	release_firmware(fw);
	if (err)
		return err;
	return fw_arenas(sdev);
}

void pvrsgx_fw_fini(struct pvrsgx_device *sdev)
{
	kfree(sdev->fw.entries);
	kfree(sdev->fw.patches);
	sdev->fw.entries = NULL;
	sdev->fw.patches = NULL;
	kfree(sdev->fw.image);
	sdev->fw.image = NULL;
	pvrsgx_kmem_free(sdev, &sdev->fw.pdtable);
	pvrsgx_kmem_free(sdev, &sdev->fw.code);
	pvrsgx_kmem_free(sdev, &sdev->fw.data);
	ida_destroy(&sdev->fw.pd_slots);
}

/* USE_CODE_BASE's data master for the pixel windows and for the microkernel's. */
#define USE_CODE_BASE_DM_PIXEL		1
#define USE_CODE_BASE_DM_UKERNEL	3

static u32 use_code_base(struct pvrsgx_device *sdev, u32 n)
{
	return sdev->cr->use_code_base0 + 4 * n;
}

/* A code base's value: the address in the core's unit, and the data master. */
static u32 use_code_base_val(struct pvrsgx_device *sdev, u64 addr, u32 dm)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;

	return (u32)(addr >> cr->use_code_base_addr_shift) | dm << cr->use_code_base_dm_shift;
}

/*
 * The event program's address as the event PDS base register takes it. A core
 * without EDM_VERTEX_PDSADDR_FULL_RANGE holds 26 bits there, the 64 MiB above
 * PDS_EXEC_BASE that PDS code may lie in: taken as an offset from that base,
 * which is an assumption.
 */
static u32 event_pds_addr(struct pvrsgx_device *sdev)
{
	u32 a = sdev->fw.addr[PVRSGX_FW_PDS0] & ~0xfu;

	if (!(sdev->family->features & PVRSGX_FEATURE_EDM_VERTEX_PDSADDR_FULL_RANGE))
		a -= pvrsgx_heaps(sdev)->pds_pixel.base;
	return a;
}

/* Where the event PDS registers are a guess, the address must read back before any kick. */
static int check_event_pds(struct pvrsgx_device *sdev, u32 want)
{
	u32 got;

	if (!sdev->family->event_pds_guessed)
		return 0;
	got = sgx_rd(sdev, sdev->cr->event_pds_base);
	if (got != want) {
		drm_err(&sdev->base,
			"event PDS base 0x%04x reads 0x%08x, not 0x%08x; not starting the microkernel\n",
			sdev->cr->event_pds_base, got, want);
		return -EIO;
	}
	return 0;
}

/* Init script part 2: the core's script, then the bases. */
static int init_script_part2(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_family *fam = sdev->family;
	const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);
	const struct pvrsgx_core_regs *cr = sdev->cr;
	struct pvrsgx_fw *f = &sdev->fw;
	u32 event_addr;
	int err;

	if (fam->event_pds_one_row) {
		err = pvrsgx_pds_one_row_offset(h->pds_pixel.base,
					       f->addr[PVRSGX_FW_PDS0], &event_addr);
		if (err)
			return err;
	} else {
		event_addr = event_pds_addr(sdev);
	}

	for (u32 i = 0; i < fam->num_init_regs; i++)
		sgx_wr(sdev, fam->init_regs[i].reg, fam->init_regs[i].val);
	/*
	 * Code bases 0-9 the pixel shader heap, 10-13 the vertex shader heap, 15
	 * ours. A client's PDS program can name any of them, so 14 is a second
	 * name for 0 rather than whatever it held.
	 */
	for (u32 i = 0; i < 10; i++)
		sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_PIXEL_BASE_INDEX + i),
		       use_code_base_val(sdev, h->usse_pixel.base + (i << PVRSGX_USSE_WINDOW_LOG2),
					 USE_CODE_BASE_DM_PIXEL));
	sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_SPARE_BASE_INDEX),
	       use_code_base_val(sdev, h->usse_pixel.base, USE_CODE_BASE_DM_PIXEL));
	for (u32 i = 0; i < 4; i++)
		sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_VERTEX_BASE_INDEX + i),
		       use_code_base_val(sdev, h->usse_vertex.base + (i << PVRSGX_USSE_WINDOW_LOG2),
					 0));
	sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_UKERNEL_BASE_INDEX),
	       use_code_base_val(sdev, h->kernel_code.base, USE_CODE_BASE_DM_UKERNEL));
	sgx_wr(sdev, cr->pds_exec_base, h->pds_pixel.base);
	sgx_wr_opt(sdev, cr->cr_b30, 0x100);	/* unnamed; its start value */
	sgx_wr(sdev, SGX_CR_EVENT_KICKER, f->addr[PVRSGX_FW_KICKER]);
	sgx_wr(sdev, cr->event_pds_base, event_addr);
	if (fam->event_pds_data[0]) {
		sgx_wr(sdev, cr->event_pds_data0, fam->event_pds_data[0]);
		sgx_wr(sdev, cr->event_pds_data1, fam->event_pds_data[1]);
	} else if (pvrsgx_edm_init && pvrsgx_core_single_context(fam)) {
		/* §9 event-control words for the EDM launch (edm-path.md §2). */
		sgx_wr(sdev, cr->event_pds_data0, 3);
		sgx_wr(sdev, cr->event_pds_data1, 0x00013d01);
	} else {
		sgx_wr(sdev, cr->event_pds_data0, 1);
		sgx_wr(sdev, cr->event_pds_data1, 6);
	}
	/* Before the events are enabled, so a wrong guess starts nothing. */
	err = check_event_pds(sdev, event_addr);
	if (err)
		return err;
	sgx_wr(sdev, cr->event_pds_enable, cr->event_pds_enable_all);
	return 0;
}

static void deinit_script(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;

	sgx_wr(sdev, cr->event_pds_enable, 0);
	sgx_wr(sdev, cr->event_pds_base, 0);
	sgx_wr(sdev, cr->event_pds_data0, 0);
	sgx_wr(sdev, cr->event_pds_data1, 0);
	sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_UKERNEL_BASE_INDEX), 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_ENABLE, 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_ENABLE2, 0);
	sgx_wr(sdev, SGX_CR_CLKGATECTL, 0);
	sgx_wr_opt(sdev, cr->clkgatectl2, 0);
}

/*
 * Start: clocks, init script part 1, reset, part 2, then the first event kick,
 * and the microkernel's init entry sets INIT_COMPLETE.
 */
int pvrsgx_fw_start(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 *hc;
	bool first = !sdev->fw_started, was_powered = READ_ONCE(sdev->powered);
	int err;

	/*
	 * Probe, runtime resume and restart all enter here. A staged image
	 * does not supply an owner which can retain the root and power on a
	 * failed launch. Refuse before publishing or touching firmware state.
	 */
	if (sdev->family->identify_only_rev)
		return -EOPNOTSUPP;

	hc = fw_words(sdev, PVRSGX_FW_HOSTCTL);
	WRITE_ONCE(sdev->powered, true);

	/*
	 * A restart starts from a fresh image and empty arenas: the microkernel
	 * changes both as it runs, and a module reload (which recovers) is
	 * exactly this.
	 */
	if (!first) {
		sdev->fw_gen++;
		/*
		 * After a hang the clocks are on and the cores may be busy. After a
		 * clean stop (runtime suspend) they are gated and quiet already, and
		 * a register read there can hang the SoC.
		 */
		if (was_powered) {
			/* What an unload and reload (which recovers) does in between. */
			deinit_script(sdev);
			sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_bif | cr->soft_reset_cores);
			sgx_rd(sdev, SGX_CR_SOFT_RESET);
			/* Behind gma500 bus mastering is the display's too: leave it. */
			if (sdev->pdev)
				pci_clear_master(sdev->pdev);
			fsleep(10000);
			if (sdev->pdev)
				pci_set_master(sdev->pdev);
		}
		memset(sdev->fw.data.cpu, 0, sdev->fw.data.size);
		memset(sdev->fw.code.cpu, 0, sdev->fw.code.size);
		err = fw_build(sdev, sdev->fw.image);
		if (err)
			return err;
		/*
		 * Nothing the old run pointed at matters any more. Freeing can take
		 * locks a fence waiter holds, so the reap work does it, not a reset.
		 */
		WRITE_ONCE(sdev->restarts, sdev->restarts + 1);
		queue_work(sdev->free_wq, &sdev->reap_work);
	}
	memset(hc, 0, layout[PVRSGX_FW_HOSTCTL].size);
	hc[HOSTCTL_UK_TIMER_CLOCK] = pvrsgx_clock_hz(sdev) / UKERNEL_TIMER_HZ;
	hc[HOSTCTL_FLAGS] = HOSTCTL_HOST_BGBLOCK;
	/* The power status starts clear at every start. */
	hc[HOSTCTL_POWER_STATUS] = 0;
	pvrsgx_ccb_reset(sdev);
	ta3dctl_fill(sdev);
	/* The first command invalidates the directory cache, keeping what a reap queued. */
	mutex_lock(&sdev->ccb_lock);
	sdev->fw.cache_control |= PVRSGX_CC_INVAL_BIF_PD;
	mutex_unlock(&sdev->ccb_lock);

	/* Every unit's clock gated automatically, but the DPM's: it stays on. */
	sgx_wr(sdev, SGX_CR_CLKGATECTL,
	       (SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_AUTO) & ~cr->clkgatectl_dpm) |
	       field_prep(cr->clkgatectl_dpm, SGX_CLKG_ON));
	sgx_wr_opt(sdev, cr->clkgatectl2, SGX_CLKG_ALL(cr->clkgatectl2_units, SGX_CLKG_AUTO));
	sgx_wr(sdev, cr->event_pds_enable, 0);
	sgx_wr(sdev, SGX_CR_EVENT_TIMER, 0);

	pvrsgx_reset(sdev, true);

	*(u32 *)sdev->fw.cpu[PVRSGX_FW_KICKER] = 0;
	err = init_script_part2(sdev);
	if (err)
		return err;

	hc[HOSTCTL_INIT_STATUS] = 0;
	/* The image and the host control block are in memory before the kick. */
	wmb();
	/* The init kick; a core with one kick register (BRN_22934) takes it there. */
	if (cr->event_kick2)
		sgx_wr(sdev, cr->event_kick2, cr->event_kick2_now);
	else
		sgx_wr(sdev, SGX_CR_EVENT_KICK, SGX_CR_EVENT_KICK_NOW);

	if (pvrsgx_edm_init && pvrsgx_core_single_context(sdev->family)) {
		/*
		 * EDM real init (edm-path.md §2/§6): the init task runs under the §9
		 * launch, does its init, and ends. The one event entry dispatches on
		 * ui32InitStatus (0 = run init, non-zero = handlers); the microkernel
		 * normally sets it, but the host owns it here, so give the init task
		 * time to run, then the host writes INIT_COMPLETE and does NOT wait
		 * (the wait could never complete under the open model).
		 */
		msleep(20);
		if (sgx_rd(sdev, SGX_CR_BIF_INT_STAT) & cr->bif_int_stat_fault_req) {
			drm_err(&sdev->base,
				"microkernel did not start (EDM launch faulted: BIF int 0x%x fault 0x%x, event status 0x%x)\n",
				sgx_rd(sdev, SGX_CR_BIF_INT_STAT), sgx_rd(sdev, SGX_CR_BIF_FAULT),
				sgx_rd(sdev, SGX_CR_EVENT_STATUS));
			return -EIO;
		}
		WRITE_ONCE(hc[HOSTCTL_INIT_STATUS], HOSTCTL_INIT_COMPLETE);
		/* The flag is in memory before the next event dispatches on it. */
		wmb();
		drm_info(&sdev->base,
			 "EDM init: event status 0x%08x, BIF int 0x%x, timer 0x%08x\n",
			 sgx_rd(sdev, SGX_CR_EVENT_STATUS), sgx_rd(sdev, SGX_CR_BIF_INT_STAT),
			 sgx_rd(sdev, SGX_CR_EVENT_TIMER));
	} else {
		err = pvrsgx_poll(sdev, &hc[HOSTCTL_INIT_STATUS], HOSTCTL_INIT_COMPLETE,
				  HOSTCTL_INIT_COMPLETE, 500000);
		if (err) {
			drm_err(&sdev->base,
				"microkernel did not start (init status 0x%x, event status 0x%x; BIF int 0x%x fault 0x%x req 0x%x)\n",
				hc[HOSTCTL_INIT_STATUS], sgx_rd(sdev, SGX_CR_EVENT_STATUS),
				sgx_rd(sdev, SGX_CR_BIF_INT_STAT), sgx_rd(sdev, SGX_CR_BIF_FAULT),
				sgx_rd(sdev, SGX_CR_BIF_MEM_REQ_STAT));
			return err;
		}
	}
	WRITE_ONCE(sdev->uk_lockups, 0);
	WRITE_ONCE(sdev->fw_running, true);
	sdev->fw_started = true;
	if (first || sdev->reset_count != sdev->reset_logged) {
		drm_info(&sdev->base, "microkernel started%s\n", first ? "" : " again");
		sdev->reset_logged = sdev->reset_count;
	}
	return 0;
}

/*
 * Every unit and the BIF held in reset, at once and without the microkernel:
 * no GPU memory access after this returns. For a hang, before the jobs' memory
 * can go, and when the device is lost.
 */
void pvrsgx_fw_halt(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;

	sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_bif | cr->soft_reset_cores);
	sgx_rd(sdev, SGX_CR_SOFT_RESET);
	if (sdev->pdev)
		pci_clear_master(sdev->pdev);
}

/* Ask the microkernel to power off, then hold the cores in reset. */
void pvrsgx_fw_stop(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 *hc;
	u32 data[6] = { 0, POWER_OFF };

	/* A rejected identification-only start has nothing to retire. */
	if (sdev->family->identify_only_rev)
		return;

	hc = fw_words(sdev, PVRSGX_FW_HOSTCTL);
	if (sdev->fw_running) {
		if (pvrsgx_edm_init && pvrsgx_core_single_context(sdev->family)) {
			/*
			 * EDM bring-up stop. The DDK power-off (KCMD_POWER + the
			 * POWER_STATUS poll) completes on the 530 — the microkernel is the
			 * EDM requestor, so k_power's store commits — but it then gates the
			 * clocks, and deinit_script's register writes on the gated OMAP3
			 * ti-sysc target-module bus-error (the same idle-SGX fault that
			 * blocks a cold probe), wedging the unload. So stop host-side with
			 * the clocks still up: drop power, drain the IRQ, run deinit_script,
			 * then soft-reset. (A clean power-off that re-enables the clocks
			 * before deinit_script can replace this once validated.)
			 */
			WRITE_ONCE(sdev->powered, false);
			pvrsgx_irq_sync(sdev);
			deinit_script(sdev);
			WRITE_ONCE(sdev->fw_running, false);
			sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_bif | cr->soft_reset_cores);
			sgx_rd(sdev, SGX_CR_SOFT_RESET);
			return;
		}
		if (pvrsgx_ccb_send(sdev, PVRSGX_KCMD_POWER, data, NULL) ||
		    pvrsgx_poll(sdev, &hc[HOSTCTL_POWER_STATUS], HOSTCTL_POWMAN_POWEROFF_COMPLETE,
				HOSTCTL_POWMAN_POWEROFF_COMPLETE, 500000))
			drm_warn(&sdev->base, "microkernel did not power off\n");
		/* Wait for the clocks to gate; the DPM's stays on. */
		for (int i = 0; i < 500; i++) {
			if (!(sgx_rd(sdev, cr->clkgatestatus) & ~cr->clkgatestatus_dpm))
				break;
			usleep_range(100, 200);
		}
		WRITE_ONCE(sdev->powered, false);
		pvrsgx_irq_sync(sdev);
		deinit_script(sdev);
		WRITE_ONCE(sdev->fw_running, false);
		sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_bif | cr->soft_reset_cores);
		sgx_rd(sdev, SGX_CR_SOFT_RESET);
	} else if (READ_ONCE(sdev->powered)) {
		/* A failed start: the clocks are on, the microkernel isn't. */
		WRITE_ONCE(sdev->powered, false);
		pvrsgx_irq_sync(sdev);
		deinit_script(sdev);
		sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_bif | cr->soft_reset_cores);
		sgx_rd(sdev, SGX_CR_SOFT_RESET);
	}
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_KUNIT_TEST)
#include "tests/pvrsgx_fw_test.c"
#include "tests/pvrsgx_equiv_test.c"
#endif
