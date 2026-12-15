// SPDX-License-Identifier: GPL-2.0-only

#include <crypto/sha2.h>
#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#include "pvrsgx_device.h"
#include "pvrsgx_hw.h"
#include "pvrsgx_pds.h"
#include "pvrsgx_transfer.h"

#define TRANSFER_FIXTURE "powervr_sgx/sgx531_transfer_checkpoint.bin"
#define TRANSFER_GPU_FIXTURE "powervr_sgx/sgx531_transfer_gpu_start.bin"
#define TRANSFER_RECORD_WORDS 16
#define TRANSFER_HEAP 0x0e000000
#define TRANSFER_PDS_HEAP 0x0dc00000
#define TRANSFER_COMPLETION_VA 0x0e403000
#define TRANSFER_KICKER_OFFSET 0xd0
#define TRANSFER_REGION_BEGIN 0xe0
#define TRANSFER_REGION_VALUE 0xe4
#define TRANSFER_REGION_DONE 0xe8
#define TRANSFER_REGION_BEGIN_TOKEN 0x52474e42
#define TRANSFER_REGION_DONE_TOKEN 0x52474e44
#define TRANSFER_BOOTSTRAP_RECEIPT 0xf0
#define TRANSFER_QUEUE_WRITE 0xf4
#define TRANSFER_QUEUE_READ 0xf8
#define TRANSFER_QUEUE_ACTIVE 0xfc
#define TRANSFER_COMMAND_OFFSET 0x100
#define TRANSFER_ISOLATED_REGION_OFFSET 0x6000
#define TRANSFER_COMMAND_FIELD 0x1a0
#define TRANSFER_COMMAND_ROOT 0x1b0
#define TRANSFER_BOOTSTRAP_PDS 0x7100
#define TRANSFER_BOOTSTRAP_USE 0xf00
#define TRANSFER_BOOTSTRAP_ENTRY 0x114
#define TRANSFER_BOOTSTRAP_ENTRY_COOKIE 0x4253454e
#define TRANSFER_TRIGGER_BEFORE 0x120
#define TRANSFER_TRIGGER_AFTER 0x124
#define TRANSFER_TRIGGER_DONE 0x128
#define TRANSFER_TRIGGER_COOKIE 0x54524733
#define TRANSFER_STEADY_PDS 0x7000
#define TRANSFER_SLOT15_TEST_PDS (TRANSFER_BOOTSTRAP_PDS + 0x20)
#define TRANSFER_SLOT15_TEST_DOUTU 0x00201e0f
#define TRANSFER_SLOT15_GUARD_BEFORE 0x100
#define TRANSFER_SLOT15_CONTROL 0x104
#define TRANSFER_SLOT15_RESULT 0x108
#define TRANSFER_SLOT15_GUARD_AFTER 0x10c
#define TRANSFER_SLOT15_CONTROL_COOKIE 0x53475a30
#define TRANSFER_SLOT15_LOW_COOKIE 0x53473145
#define TRANSFER_SLOT15_HIGH_COOKIE 0x53474630
#define TRANSFER_EVENT_CONFIG 0x00013c01
#define TRANSFER_EVENT_ENABLE 0x2204f00f
#define TRANSFER_EVENT_ENABLE_READBACK 0x2204b00f
#define TRANSFER_PIXEL_OFFSET 64
#define TRANSFER_PIXEL_BYTES SZ_1K
#define TRANSFER_PBE BIT(18)
#define TRANSFER_ISP_END_TILE BIT(23)
#define TRANSFER_TPC_FLUSH_EVENT BIT(10)
#define SGX531_TPC_CONTROL 0x0224
#define SGX531_TPC_FLUSH BIT(30)
#define TRANSFER_BIF_FAULT GENMASK(13, 0)
#define TRANSFER_ISSUED 0x5e720531
#define TRANSFER_CPU_READY 0x43505552
#define TRANSFER_MADD_ACK 0x4d414444
#define TRANSFER_USE_ACK 0x55534543
#define SGX531_USE_CTRL 0x0a74
#define TRANSFER_USE_CTRL_COMMON 0x00208200
#define TRANSFER_USE_CTRL_PRELOADED 0x01a08200
#define TRANSFER_ISP_CLKG GENMASK(1, 0)
#define TRANSFER_ISP2_CLKG GENMASK(3, 2)
#define SGX531_BIF_3D_REQ_BASE 0x0cac
#define SGX531_BIF_3D_REQ_BASE_ADDR GENMASK(27, 20)

enum transfer_page {
	TRANSFER_EVENT, TRANSFER_STREAM, TRANSFER_SOURCE, TRANSFER_DESTINATION,
	TRANSFER_PIXEL_USE, TRANSFER_COMPLETION, TRANSFER_SPECIAL, TRANSFER_KERNEL_PDS,
	TRANSFER_KERNEL_USE, TRANSFER_PAGES,
};

static const struct {
	u32 va;
	unsigned int table;
	bool writable;
} transfer_leaves[] = {
	[TRANSFER_EVENT] = { 0x0dc06000, 1 },
	[TRANSFER_STREAM] = { 0x0e004000, 2 },
	[TRANSFER_SOURCE] = { 0x0e400000, 3 },
	[TRANSFER_DESTINATION] = { 0x0e401000, 3, true },
	[TRANSFER_PIXEL_USE] = { 0x0e402000, 3 },
	[TRANSFER_COMPLETION] = { TRANSFER_COMPLETION_VA, 3, true },
	[TRANSFER_SPECIAL] = { 0x0e005000, 2, true },
	[TRANSFER_KERNEL_PDS] = { 0x0dc07000, 1 },
	[TRANSFER_KERNEL_USE] = { 0x0e405000, 3 },
};

#define TRANSFER_TABLES 4
#define TRANSFER_ARENA_BYTES ((TRANSFER_TABLES + TRANSFER_PAGES) * SZ_4K)
#define TRANSFER_BYTES (TRANSFER_ARENA_BYTES + \
	IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_EMPTY_RESET_ROOT) * SZ_4K)
#define TRANSFER_BLOB_BYTES (TRANSFER_RECORD_WORDS * sizeof(__le32) + TRANSFER_PAGES * SZ_4K)

/* Private client directory, cloned table, two distinct tag backing pages. */
#define TRANSFER_CLIENT_PAGES 4
#define TRANSFER_CLIENT_TAG_VA 0x0e406000
#define TRANSFER_CLIENT_RECEIPT 0x184
#define TRANSFER_CLIENT_COOKIE 0x524f4f54

struct transfer_owner {
	size_t bytes;
	void *cpu;
	dma_addr_t dma;
	bool published;
	bool output_verified;
	bool stop_verified;
};

struct transfer_observation {
	u32 issued;
	bool same_task, use_status, gpu_sys, gpu_loader, eot_entry, cpu_start;
	bool normal_kick, stock_flow;
	u32 pbe_before, pbe_seen, pbe_pending;
	u32 bif, fault_address;
};

static void *transfer_page(const struct transfer_owner *owner, unsigned int page)
{
	return owner->cpu + (TRANSFER_TABLES + page) * SZ_4K;
}

static const u8 *transfer_initial(const struct firmware *blob, unsigned int page)
{
	return blob->data + TRANSFER_RECORD_WORDS * sizeof(__le32) + page * SZ_4K;
}

#define TRANSFER_STREAM_GUARD 0x140
#define TRANSFER_STREAM_VALUES 0x144
#define TRANSFER_STREAM_COOKIE 0x160
#define TRANSFER_STREAM_END 0x164
#define TRANSFER_PRIMARY_COOKIE 0x174
#define TRANSFER_PRIMARY_GUARD 0x82941ace

static bool transfer_primary_probe(const struct firmware *blob)
{
	const u8 *initial = transfer_initial(blob, TRANSFER_COMPLETION);

	return get_unaligned_le32(initial + TRANSFER_PRIMARY_COOKIE - 4) == TRANSFER_PRIMARY_GUARD;
}

static bool transfer_stream_probe(const struct firmware *blob)
{
	const u8 *initial = transfer_initial(blob, TRANSFER_COMPLETION);

	return get_unaligned_le32(initial + TRANSFER_STREAM_GUARD) == 0xad483109;
}

static bool transfer_stream_matches(const struct firmware *blob, const __le32 *completion)
{
	const u8 *stream = transfer_initial(blob, TRANSFER_STREAM);
	const unsigned int first = TRANSFER_STREAM_VALUES / 4;
	u32 cookie = le32_to_cpu(READ_ONCE(completion[TRANSFER_STREAM_COOKIE / 4]));

	dma_rmb();
	return cookie == 0x52474444 &&
	       le32_to_cpu(READ_ONCE(completion[TRANSFER_STREAM_GUARD / 4])) == 0xad483109 &&
	       !memcmp(completion + first, stream, 16) &&
	       le32_to_cpu(READ_ONCE(completion[first + 4])) == 0x0e00406c &&
	       !memcmp(completion + first + 5, stream + 0x6c, 8) &&
	       le32_to_cpu(READ_ONCE(completion[TRANSFER_STREAM_END / 4])) == 0x7d2cf3ae;
}

#define TRANSFER_FILL_ABGR 0xff332211
static bool transfer_is_solid_fill(const struct firmware *blob)
{
	return get_unaligned_le32(blob->data + 3 * sizeof(__le32)) == 3;
}

static bool transfer_client_probe(const struct firmware *blob)
{
	return get_unaligned_le32(transfer_initial(blob, TRANSFER_COMPLETION) + 0x180) == 0x84a39d1f;
}

static bool transfer_client_cold(const struct firmware *blob)
{
	return get_unaligned_le32(transfer_initial(blob, TRANSFER_COMPLETION) + 0x1a0) == 0x7382dc31;
}

static bool transfer_cold_matches(const __le32 *record)
{
	return le32_to_cpu(READ_ONCE(record[7])) == 0x7382dc31 &&
	       le32_to_cpu(READ_ONCE(record[8])) == 0x531b0004 &&
	       le32_to_cpu(READ_ONCE(record[9])) == 0x6ad4289f;
}

static bool transfer_client_fill(const struct firmware *blob)
{
	return get_unaligned_le32(transfer_initial(blob, TRANSFER_COMPLETION) + 0x1b0) == 0x4346494c;
}

static void transfer_split_render_leaves(struct transfer_owner *owner)
{
	__le32 *root = owner->cpu;
	__le32 *client = owner->cpu + TRANSFER_BYTES;
	u32 client_dma = lower_32_bits(owner->dma + TRANSFER_BYTES);
	static const unsigned int render[] = {
		TRANSFER_EVENT, TRANSFER_PIXEL_USE, TRANSFER_SPECIAL,
		TRANSFER_SOURCE, TRANSFER_DESTINATION,
	};
	__le32 *warm_a = owner->cpu + 3 * SZ_4K;
	__le32 *warm_b = (void *)client + SZ_4K;
	__le32 kernel_pds = cpu_to_le32((owner->dma + (TRANSFER_TABLES + TRANSFER_KERNEL_PDS) *
				       SZ_4K) | SGX_MMU_PTE_VALID | SGX_MMU_PTE_READONLY);

	/* Code at slot-15 +0x2800 uses the spare part of the kernel PDS page. */
	warm_a[7] = kernel_pds;
	warm_b[7] = kernel_pds;
	for (unsigned int i = 0; i < 2; i++) {
		unsigned int leaf = i ? TRANSFER_SPECIAL : TRANSFER_EVENT;
		unsigned int table = transfer_leaves[leaf].table;
		unsigned int slot = transfer_leaves[leaf].va >> 22;
		unsigned int page = 8 + i;

		memcpy((u8 *)client + page * SZ_4K, (u8 *)root + table * SZ_4K, SZ_4K);
		client[slot] = cpu_to_le32((client_dma + page * SZ_4K) | SGX_MMU_PDE_VALID);
	}
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_SPECIAL_FETCH)) {
		__le32 *special_table = (void *)client + 9 * SZ_4K;
		u32 va = transfer_leaves[TRANSFER_SPECIAL].va;

		special_table[(va >> 12) & 0x3ff] = 0;
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(render); i++) {
		unsigned int leaf = render[i];
		__le32 *pt = owner->cpu + transfer_leaves[leaf].table * SZ_4K;

		pt[(transfer_leaves[leaf].va >> 12) & 0x3ff] = 0;
	}
}

static int transfer_stage_client(struct transfer_owner *owner, bool cold)
{
	__le32 *root = owner->cpu;
	__le32 *client = owner->cpu + TRANSFER_BYTES;
	u32 client_dma = lower_32_bits(owner->dma + TRANSFER_BYTES);
	unsigned int pde = TRANSFER_CLIENT_TAG_VA >> 22;
	unsigned int pte = (TRANSFER_CLIENT_TAG_VA >> 12) & 0x3ff;
	unsigned int table = transfer_leaves[TRANSFER_COMPLETION].table;
	__le32 *a = owner->cpu + table * SZ_4K;
	__le32 *b = (void *)client + SZ_4K;
	u32 attr = SGX_MMU_PTE_VALID | SGX_MMU_PTE_READONLY;

	if (root[pde] != cpu_to_le32((owner->dma + table * SZ_4K) | SGX_MMU_PDE_VALID) || a[pte])
		return -EINVAL;
	memcpy(client, root, SZ_4K);
	memcpy(b, a, SZ_4K);
	client[pde] = cpu_to_le32((client_dma + SZ_4K) | SGX_MMU_PDE_VALID);
	a[pte] = cpu_to_le32((client_dma + 2 * SZ_4K) | attr);
	b[pte] = cpu_to_le32((client_dma + 3 * SZ_4K) | attr);
	put_unaligned_le32(0x531a0001, (u8 *)client + 2 * SZ_4K);
	put_unaligned_le32(0x531b0002, (u8 *)client + 3 * SZ_4K);
	for (unsigned int i = 0; i < SZ_4K / sizeof(__le32); i++) {
		if ((i != pde && client[i] != root[i]) || (i != pte && a[i] != b[i]))
			return -EINVAL;
	}
	if (cold) {
		unsigned int slot = 0x0e800000 >> 22;
		__le32 *table_a = (void *)client + 4 * SZ_4K;
		__le32 *table_b = (void *)client + 5 * SZ_4K;

		if (root[slot] || client[slot])
			return -EINVAL;
		root[slot] = cpu_to_le32((client_dma + 4 * SZ_4K) | SGX_MMU_PDE_VALID);
		client[slot] = cpu_to_le32((client_dma + 5 * SZ_4K) | SGX_MMU_PDE_VALID);
		table_a[0] = cpu_to_le32((client_dma + 6 * SZ_4K) | attr);
		table_b[0] = cpu_to_le32((client_dma + 7 * SZ_4K) | attr);
		put_unaligned_le32(0x531a0003, (u8 *)client + 6 * SZ_4K);
		put_unaligned_le32(0x531b0004, (u8 *)client + 7 * SZ_4K);
	}
	return 0;
}

static bool transfer_event_group(const struct firmware *blob)
{
	return get_unaligned_le32(transfer_initial(blob, TRANSFER_COMPLETION) + 0x1c0) == 0xacd1253e;
}

static bool transfer_activity_pair(const struct firmware *blob)
{
	return get_unaligned_le32(transfer_initial(blob, TRANSFER_COMPLETION) + 0x1d0) == 0xae5c1479;
}

static bool transfer_use_triangle(const struct firmware *blob)
{
	return get_unaligned_le32(transfer_initial(blob, TRANSFER_COMPLETION) + 0x200) == 0xba7e05d1;
}

static bool transfer_can_release(const struct transfer_owner *owner)
{
	return !owner->published || (owner->output_verified && owner->stop_verified);
}

/* Output and the independent PBE/token witnesses are never a stop receipt. */
static int transfer_check_output(struct transfer_owner *owner, const struct firmware *blob,
				 const struct transfer_observation *obs)
{
	const u8 *source = transfer_page(owner, TRANSFER_SOURCE);
	const u8 *dest = transfer_page(owner, TRANSFER_DESTINATION);
	const __le32 *receipt = transfer_page(owner, TRANSFER_COMPLETION);
	const u8 *source_initial = transfer_initial(blob, TRANSFER_SOURCE);
	const u8 *dest_initial = transfer_initial(blob, TRANSFER_DESTINATION);
	const u8 *receipt_initial = transfer_initial(blob, TRANSFER_COMPLETION);
	const unsigned int end = TRANSFER_PIXEL_OFFSET + TRANSFER_PIXEL_BYTES;
	u32 token = le32_to_cpu(READ_ONCE(receipt[0x2c / 4]));
	u32 dispatch = obs && obs->cpu_start ? TRANSFER_CPU_READY : TRANSFER_ISSUED;
	bool solid = transfer_is_solid_fill(blob);

	if (!obs) {
		if (owner->published || memcmp(source, source_initial, SZ_4K) ||
		    memcmp(dest, dest_initial, SZ_4K) ||
		    memcmp(receipt, receipt_initial, SZ_4K))
			return -EIO;
		return 0;
	}
	if (!owner->published || owner->output_verified)
		return -EINVAL;
	if (obs->issued != dispatch || (obs->pbe_before & TRANSFER_PBE) ||
	    (obs->bif & TRANSFER_BIF_FAULT))
		return -EIO;
	if (!(obs->pbe_seen & TRANSFER_PBE) || token != 0x541bc9a2 ||
	    (obs->pbe_pending & TRANSFER_PBE))
		return -EAGAIN;
	dma_rmb();
	if (le32_to_cpu(READ_ONCE(receipt[0x44 / 4])) != 0x0e403044 ||
	    le32_to_cpu(READ_ONCE(receipt[0x5c / 4])) != dispatch ||
	    (obs->normal_kick && le32_to_cpu(READ_ONCE(receipt[TRANSFER_KICKER_OFFSET / 4])) != 1) ||
	    memcmp(source, source_initial, SZ_4K) ||
	    memcmp(dest, dest_initial, TRANSFER_PIXEL_OFFSET) ||
	    memcmp(dest + end, dest_initial + end, SZ_4K - end))
		return -EIO;
	if (solid) {
		for (unsigned int offset = TRANSFER_PIXEL_OFFSET; offset < end; offset += 4)
			if (get_unaligned_le32(dest + offset) != TRANSFER_FILL_ABGR)
				return -EIO;
	} else if (memcmp(dest + TRANSFER_PIXEL_OFFSET, source + TRANSFER_PIXEL_OFFSET,
			  TRANSFER_PIXEL_BYTES))
		return -EIO;
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_REGION_READBACK) &&
	    (le32_to_cpu(READ_ONCE(receipt[TRANSFER_REGION_BEGIN / 4])) != TRANSFER_REGION_BEGIN_TOKEN ||
	     le32_to_cpu(READ_ONCE(receipt[TRANSFER_REGION_DONE / 4])) != TRANSFER_REGION_DONE_TOKEN))
		return -EIO;
	if (obs->stock_flow &&
	    (le32_to_cpu(READ_ONCE(receipt[TRANSFER_BOOTSTRAP_RECEIPT / 4])) != 1 ||
	     le32_to_cpu(READ_ONCE(receipt[TRANSFER_BOOTSTRAP_ENTRY / 4])) !=
	     TRANSFER_BOOTSTRAP_ENTRY_COOKIE ||
	     le32_to_cpu(READ_ONCE(receipt[TRANSFER_QUEUE_WRITE / 4])) != 1 ||
	     le32_to_cpu(READ_ONCE(receipt[TRANSFER_QUEUE_READ / 4])) != 1 ||
	     le32_to_cpu(READ_ONCE(receipt[TRANSFER_QUEUE_ACTIVE / 4])) != 0))
		return -EIO;
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_TRIGGER_PROBE) &&
	    le32_to_cpu(READ_ONCE(receipt[TRANSFER_TRIGGER_DONE / 4])) !=
	    TRANSFER_TRIGGER_COOKIE)
		return -EIO;
	if (transfer_stream_probe(blob) && !transfer_stream_matches(blob, receipt))
		return -EIO;
	if (transfer_primary_probe(blob) &&
	    le32_to_cpu(READ_ONCE(receipt[TRANSFER_PRIMARY_COOKIE / 4])) !=
	    TRANSFER_COMPLETION_VA + TRANSFER_PRIMARY_COOKIE)
		return -EIO;
	if (transfer_client_fill(blob)) {
		const __le32 *record = receipt + TRANSFER_CLIENT_RECEIPT / 4;

		if (le32_to_cpu(READ_ONCE(record[0])) != lower_32_bits(owner->dma) ||
		    le32_to_cpu(READ_ONCE(record[1])) != 0x531a0001 ||
		    le32_to_cpu(READ_ONCE(record[2])) != lower_32_bits(owner->dma + TRANSFER_BYTES) ||
		    le32_to_cpu(READ_ONCE(record[4])) != TRANSFER_CLIENT_COOKIE ||
		    !transfer_cold_matches(record))
			return -EIO;
	}
	for (unsigned int off = 0; off < SZ_4K; off += sizeof(__le32)) {
		if ((transfer_activity_pair(blob) && off >= 0x1d4 && off <= 0x1e8) ||
		    (transfer_event_group(blob) && (off == 0x1c4 || off == 0x1c8)) ||
		    (transfer_client_fill(blob) && ((off >= 0x184 && off <= 0x194) || off == 0x1a4)) ||
		    (transfer_primary_probe(blob) && off == TRANSFER_PRIMARY_COOKIE) ||
		    (transfer_stream_probe(blob) && off >= TRANSFER_STREAM_VALUES &&
		     off <= TRANSFER_STREAM_COOKIE) || off == 0x2c || off == 0x44 || off == 0x5c || off == 0x68 ||
		    (obs->same_task && (off == 0x74 || off == 0x80)) ||
		    (obs->use_status && (off == 0x8c || off == 0x98)) ||
		    (obs->gpu_sys && (off == 0xa4 || off == 0xb0)) ||
		    (obs->gpu_loader && off == 0xbc) ||
		    (obs->eot_entry && off == 0xc8) ||
		    (obs->normal_kick && off == TRANSFER_KICKER_OFFSET) ||
		    (obs->stock_flow && (off == TRANSFER_BOOTSTRAP_ENTRY ||
		     (off >= TRANSFER_BOOTSTRAP_RECEIPT && off <= TRANSFER_QUEUE_ACTIVE))) ||
		    (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_TRIGGER_PROBE) &&
		     off >= TRANSFER_TRIGGER_BEFORE && off <= TRANSFER_TRIGGER_DONE) ||
		    (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_REGION_READBACK) &&
		     off >= TRANSFER_REGION_BEGIN && off <= TRANSFER_REGION_DONE))
			continue;
		if (memcmp(receipt + off / 4, receipt_initial + off, sizeof(__le32)))
			return -EIO;
	}
	owner->output_verified = true;
	return 0;
}

static int transfer_check_record(const struct firmware *blob)
{
	u32 words[TRANSFER_RECORD_WORDS] = {
		0x02000000 | ((transfer_leaves[TRANSFER_SPECIAL].va - TRANSFER_HEAP) >> 4),
		0x300, 0x3f800000, 2,
		transfer_leaves[TRANSFER_STREAM].va - TRANSFER_HEAP, 0x100, TRANSFER_HEAP, 0,
		0x88, transfer_leaves[TRANSFER_EVENT].va - TRANSFER_PDS_HEAP, 4, 0x4cfe,
		0, 0, 0x80, TRANSFER_PDS_HEAP,
	};

	if (transfer_is_solid_fill(blob)) {
		words[0] = (transfer_leaves[TRANSFER_SPECIAL].va - TRANSFER_HEAP) >> 4;
		words[1] = 0x200;
		words[3] = 3;
		words[4] = 0;
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(words); i++)
		if (get_unaligned_le32(blob->data + i * sizeof(__le32)) != words[i])
			return -EINVAL;
	return 0;
}

static int transfer_stage(struct transfer_owner *owner, const struct firmware *blob)
{
	__le32 *directory = owner->cpu;

	if (owner->published)
		return -EBUSY;
	if (!owner->dma || !IS_ALIGNED(owner->dma, SZ_4K) ||
	    owner->dma > U32_MAX - (owner->bytes - 1))
		return -ERANGE;
	for (unsigned int i = 0; i < ARRAY_SIZE(transfer_leaves); i++) {
		u32 va = transfer_leaves[i].va;
		unsigned int slot = transfer_leaves[i].table;
		__le32 *table = owner->cpu + slot * SZ_4K;
		u32 pde = (owner->dma + slot * SZ_4K) | SGX_MMU_PDE_VALID;
		u32 leaf = (va >> 12) & 0x3ff;
		u32 pte = (owner->dma + (TRANSFER_TABLES + i) * SZ_4K) | SGX_MMU_PTE_VALID;

		if ((directory[va >> 22] && directory[va >> 22] != cpu_to_le32(pde)) || table[leaf])
			return -EINVAL;
		directory[va >> 22] = cpu_to_le32(pde);
		if (!transfer_leaves[i].writable)
			pte |= SGX_MMU_PTE_READONLY;
		/* Mode-3 Special Objects and the ISP stream come from the same ring. */
		if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_STREAM_CACHE_CONSISTENT) &&
		    (i == TRANSFER_STREAM || (i == TRANSFER_SPECIAL && transfer_is_solid_fill(blob))))
			pte |= SGX_MMU_PTE_READONLY | SGX_MMU_PTE_CACHECONSISTENT;
		if (!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_ISP_FETCH_FAULT) ||
		    i != TRANSFER_STREAM)
			table[leaf] = cpu_to_le32(pte);
		memcpy(transfer_page(owner, i), transfer_initial(blob, i), SZ_4K);
	}
	if (transfer_client_probe(blob)) {
		int err = transfer_stage_client(owner, transfer_client_cold(blob));

		if (err)
			return err;
		if (transfer_client_fill(blob))
			transfer_split_render_leaves(owner);
	}
	return transfer_check_output(owner, blob, NULL);
}

struct transfer_snapshot {
	unsigned int changed, matching, guards_changed;
};

static struct transfer_snapshot transfer_snapshot_destination(const struct transfer_owner *owner,
							       const struct firmware *blob)
{
	const __le32 *dest = transfer_page(owner, TRANSFER_DESTINATION);
	const u8 *seed = transfer_initial(blob, TRANSFER_DESTINATION);
	const u8 *source = transfer_initial(blob, TRANSFER_SOURCE);
	struct transfer_snapshot snapshot = {};
	bool solid = transfer_is_solid_fill(blob);
	bool triangle = transfer_use_triangle(blob);

	/* Each dword is sampled once. The GPU may still be writing this page. */
	for (unsigned int off = 0; off < SZ_4K; off += sizeof(*dest)) {
		u32 value = le32_to_cpu(READ_ONCE(dest[off / sizeof(*dest)]));
		bool changed = value != get_unaligned_le32(seed + off);

		if (off >= TRANSFER_PIXEL_OFFSET &&
		    off < TRANSFER_PIXEL_OFFSET + TRANSFER_PIXEL_BYTES) {
			u32 expected = solid ? TRANSFER_FILL_ABGR : get_unaligned_le32(source + off);

			if (triangle) {
				unsigned int pixel = (off - TRANSFER_PIXEL_OFFSET) / 4;

				expected = pixel % 16 <= pixel / 16 ? 0x00ffd040 : 0x00163261;
			}
			snapshot.changed += changed;
			snapshot.matching += value == expected;
		} else {
			snapshot.guards_changed += changed;
		}
	}

	return snapshot;
}

struct transfer_retained_view {
	struct transfer_owner owner;
	const struct firmware *blob;
	struct dentry *directory;
	struct debugfs_blob_wrapper triangle;
	int result;
};

static int transfer_retained_show(struct seq_file *seq, void *unused)
{
	const struct transfer_retained_view *view = seq->private;
	const __le32 *completion = transfer_page(&view->owner, TRANSFER_COMPLETION);
	struct transfer_snapshot pixels;
	u32 before, after, pbe, issued, entry, producer, consumer, active;

	before = le32_to_cpu(READ_ONCE(completion[0x2c / 4]));
	dma_rmb();
	issued = le32_to_cpu(READ_ONCE(completion[0x5c / 4]));
	pbe = le32_to_cpu(READ_ONCE(completion[0x68 / 4]));
	entry = le32_to_cpu(READ_ONCE(completion[0x44 / 4]));
	producer = le32_to_cpu(READ_ONCE(completion[TRANSFER_QUEUE_WRITE / 4]));
	consumer = le32_to_cpu(READ_ONCE(completion[TRANSFER_QUEUE_READ / 4]));
	active = le32_to_cpu(READ_ONCE(completion[TRANSFER_QUEUE_ACTIVE / 4]));
	pixels = transfer_snapshot_destination(&view->owner, view->blob);
	dma_rmb();
	after = le32_to_cpu(READ_ONCE(completion[0x2c / 4]));

	seq_printf(seq, "initial_result %d\ninitial_output_verified %u\n",
		   view->result, view->owner.output_verified);
	seq_printf(seq, "receipt_before %#x\nreceipt_after %#x\nissued %#x\npbe_sample %#x\npbe_entry %#x\n",
		   before, after, issued, pbe, entry);
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_STOCK_FLOW))
		seq_printf(seq, "producer %u\nconsumer %u\nactive %u\n", producer, consumer, active);
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_STOCK_FLOW) &&
	    !IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_SLOT15_PROBE))
		seq_printf(seq, "bootstrap_entry %#x\nbootstrap_init %#x\n",
			   le32_to_cpu(READ_ONCE(completion[TRANSFER_BOOTSTRAP_ENTRY / 4])),
			   le32_to_cpu(READ_ONCE(completion[TRANSFER_BOOTSTRAP_RECEIPT / 4])));
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_SLOT15_PROBE))
		seq_printf(seq, "slot15_control %#x\nslot15_result %#x\nslot15_guards %#x %#x\n",
			   le32_to_cpu(READ_ONCE(completion[TRANSFER_SLOT15_CONTROL / 4])),
			   le32_to_cpu(READ_ONCE(completion[TRANSFER_SLOT15_RESULT / 4])),
			   le32_to_cpu(READ_ONCE(completion[TRANSFER_SLOT15_GUARD_BEFORE / 4])),
			   le32_to_cpu(READ_ONCE(completion[TRANSFER_SLOT15_GUARD_AFTER / 4])));
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_TRIGGER_PROBE)) {
		u32 done = le32_to_cpu(READ_ONCE(completion[TRANSFER_TRIGGER_DONE / 4]));

		dma_rmb();
		seq_printf(seq, "trigger_done %#x\ntrigger_status2_before %#x\n"
			   "trigger_status2_after %#x\ntrigger_guards %#x %#x\n",
			   done,
			   le32_to_cpu(READ_ONCE(completion[TRANSFER_TRIGGER_BEFORE / 4])),
			   le32_to_cpu(READ_ONCE(completion[TRANSFER_TRIGGER_AFTER / 4])),
			   le32_to_cpu(READ_ONCE(completion[(TRANSFER_TRIGGER_BEFORE - 4) / 4])),
			   le32_to_cpu(READ_ONCE(completion[(TRANSFER_TRIGGER_DONE + 4) / 4])));
	}
	if (transfer_client_probe(view->blob)) {
		const __le32 *record = completion + TRANSFER_CLIENT_RECEIPT / 4;
		u32 cookie = le32_to_cpu(READ_ONCE(record[4]));

		dma_rmb();
		seq_printf(seq, "root_cookie %#x\n", cookie);
		seq_printf(seq, "root_a %#x tag_a %#x root_b %#x tag_b %#x\n",
			   le32_to_cpu(READ_ONCE(record[0])), le32_to_cpu(READ_ONCE(record[1])),
			   le32_to_cpu(READ_ONCE(record[2])), le32_to_cpu(READ_ONCE(record[3])));
		if (transfer_client_cold(view->blob))
			seq_printf(seq, "root_cold %#x cold_guards %#x %#x\n",
				   le32_to_cpu(READ_ONCE(record[8])), le32_to_cpu(READ_ONCE(record[7])),
				   le32_to_cpu(READ_ONCE(record[9])));
		seq_printf(seq, "root_guards %#x %#x\n",
			   le32_to_cpu(READ_ONCE(record[-1])), le32_to_cpu(READ_ONCE(record[5])));
	}
	if (transfer_event_group(view->blob)) {
		u32 done = le32_to_cpu(READ_ONCE(completion[0x1c8 / 4]));

		dma_rmb();
		seq_printf(seq, "isp_0414_cookie %#x raw %#x guards %#x %#x\n", done,
			   le32_to_cpu(READ_ONCE(completion[0x1c4 / 4])),
			   le32_to_cpu(READ_ONCE(completion[0x1c0 / 4])),
			   le32_to_cpu(READ_ONCE(completion[0x1cc / 4])));
	}
	if (transfer_use_triangle(view->blob))
		seq_printf(seq, "triangle_cookie %#x guards %#x %#x\n",
			   le32_to_cpu(READ_ONCE(completion[0x204 / 4])),
			   le32_to_cpu(READ_ONCE(completion[0x200 / 4])),
			   le32_to_cpu(READ_ONCE(completion[0x208 / 4])));
	if (transfer_activity_pair(view->blob)) {
		u32 before = le32_to_cpu(READ_ONCE(completion[0x1dc / 4]));
		u32 after = le32_to_cpu(READ_ONCE(completion[0x1e8 / 4]));

		dma_rmb();
		seq_printf(seq, "signature_before %#x %#x cookie %#x\n",
			   le32_to_cpu(READ_ONCE(completion[0x1d4 / 4])),
			   le32_to_cpu(READ_ONCE(completion[0x1d8 / 4])), before);
		seq_printf(seq, "signature_after %#x %#x cookie %#x guards %#x %#x\n",
			   le32_to_cpu(READ_ONCE(completion[0x1e0 / 4])),
			   le32_to_cpu(READ_ONCE(completion[0x1e4 / 4])), after,
			   le32_to_cpu(READ_ONCE(completion[0x1d0 / 4])),
			   le32_to_cpu(READ_ONCE(completion[0x1ec / 4])));
	}
	if (transfer_is_solid_fill(view->blob)) {
		const __le32 *dest = transfer_page(&view->owner, TRANSFER_DESTINATION);

		seq_printf(seq, "fill_first %#x\nfill_last %#x\n",
			   le32_to_cpu(READ_ONCE(dest[TRANSFER_PIXEL_OFFSET / 4])),
			   le32_to_cpu(READ_ONCE(dest[(TRANSFER_PIXEL_OFFSET + TRANSFER_PIXEL_BYTES) / 4 - 1])));
	}
	if (transfer_primary_probe(view->blob)) {
		unsigned int index = TRANSFER_PRIMARY_COOKIE / 4;
		u32 cookie = le32_to_cpu(READ_ONCE(completion[index]));

		dma_rmb();
		seq_printf(seq, "primary_cookie %#x\nprimary_guards %#x %#x\n",
			   cookie, le32_to_cpu(READ_ONCE(completion[index - 1])),
			   le32_to_cpu(READ_ONCE(completion[index + 1])));
	}
	if (transfer_stream_probe(view->blob)) {
		bool match = transfer_stream_matches(view->blob, completion);

		seq_printf(seq, "stream_match %u\n", match);
		for (unsigned int off = TRANSFER_STREAM_GUARD; off <= TRANSFER_STREAM_END; off += 4)
			seq_printf(seq, "stream_%03x %#x\n", off,
				   le32_to_cpu(READ_ONCE(completion[off / 4])));
	}
	seq_printf(seq, "destination_dwords_changed %u\ndestination_dwords_matching %u\n",
		   pixels.changed, pixels.matching);
	seq_printf(seq, "guard_dwords_changed %u\n", pixels.guards_changed);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(transfer_retained);

static void transfer_retained_remove(void *data)
{
	const struct transfer_retained_view *view = data;

	debugfs_remove(view->directory);
	release_firmware(view->blob);
}

/* Observe late coherent updates without touching the GPU or freeing its arena. */
static bool transfer_retained_create(struct device *dev, const struct transfer_owner *owner,
				     const struct firmware *blob, int result)
{
	struct transfer_retained_view *view;
	struct dentry *file;
	const char *name;

	if (!debugfs_initialized())
		return false;

	name = devm_kasprintf(dev, GFP_KERNEL, "sgx531-transfer-%s", dev_name(dev));
	view = devm_kzalloc(dev, sizeof(*view), GFP_KERNEL);
	if (!name || !view)
		return false;

	view->owner = *owner;
	view->blob = blob;
	view->result = result;
	view->directory = debugfs_create_dir(name, NULL);
	if (IS_ERR(view->directory))
		return false;

	file = debugfs_create_file("retained", 0400, view->directory, view,
				   &transfer_retained_fops);
	if (IS_ERR(file) || devm_add_action(dev, transfer_retained_remove, view)) {
		debugfs_remove(view->directory);
		return false;
	}

	if (owner->output_verified && transfer_use_triangle(blob)) {
		view->triangle.data = transfer_page(owner, TRANSFER_DESTINATION) + TRANSFER_PIXEL_OFFSET;
		view->triangle.size = TRANSFER_PIXEL_BYTES;
		debugfs_create_blob("triangle", 0400, view->directory, &view->triangle);
	}

	return true;
}

/* Keep the first fault and its adjacent address read through later polling. */
static void transfer_sample_bif(void __iomem *regs, struct transfer_observation *obs)
{
	if (obs->bif & TRANSFER_BIF_FAULT)
		return;
	obs->bif = readl(regs + SGX_CR_BIF_INT_STAT);
	if (obs->bif & TRANSFER_BIF_FAULT)
		obs->fault_address = readl(regs + SGX_CR_BIF_FAULT);
}

static u32 transfer_read_status(void __iomem *regs, u32 reg, u32 *trigger)
{
	u32 value = readl(regs + reg);

	if (trigger)
		*trigger |= readl(regs + 0x0118) & BIT(3);

	return value;
}

static int transfer_wait_status(void __iomem *regs, u32 reg, u32 bit, u32 clear,
				u32 *trigger)
{
	u32 value;
	int err = read_poll_timeout(transfer_read_status, value, value & bit,
				    10, 20000, false, regs, reg, trigger);

	if (err)
		return err;
	writel(bit, regs + clear);
	return readl(regs + reg) & bit ? -EIO : 0;
}

static void transfer_stage_stock_command(struct transfer_owner *owner, const struct firmware *blob)
{
	u8 *command = transfer_page(owner, TRANSFER_STREAM) + TRANSFER_COMMAND_OFFSET;
	__le32 *pds = transfer_page(owner, TRANSFER_KERNEL_PDS) +
		      TRANSFER_BOOTSTRAP_PDS - TRANSFER_STEADY_PDS;
	u32 words[PVRSGX_PDS_ONE_ROW_BYTES / sizeof(u32)];

	memset(command, 0, TRANSFER_COMMAND_ROOT + sizeof(__le32));
	memcpy(command, blob->data, TRANSFER_RECORD_WORDS * sizeof(__le32));
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_ISOLATED_REGION))
		put_unaligned_le32(TRANSFER_ISOLATED_REGION_OFFSET, command + 4 * sizeof(__le32));
	put_unaligned_le32(0x01800000, command + TRANSFER_COMMAND_FIELD);
	put_unaligned_le32(lower_32_bits(owner->dma), command + TRANSFER_COMMAND_ROOT);
	if (transfer_client_probe(blob))
		put_unaligned_le32(lower_32_bits(owner->dma + TRANSFER_BYTES), command + TRANSFER_COMMAND_ROOT + 4);
	pvrsgx_pds_one_row_entry(words);
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_SLOT15_PROBE)) {
		for (unsigned int i = 0; i < ARRAY_SIZE(words); i++)
			pds[i] = cpu_to_le32(words[i]);
		pds += (TRANSFER_SLOT15_TEST_PDS - TRANSFER_BOOTSTRAP_PDS) / sizeof(*pds);
		words[0] = TRANSFER_SLOT15_TEST_DOUTU;
	} else {
		/* On SGX531, slot-15 DOUTU carries the byte offset above the slot. */
		words[0] |= TRANSFER_BOOTSTRAP_USE << 4;
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(words); i++)
		pds[i] = cpu_to_le32(words[i]);
}

static bool transfer_slot15_guards(const __le32 *page)
{
	return le32_to_cpu(READ_ONCE(page[TRANSFER_SLOT15_GUARD_BEFORE / 4])) == 0x4135c7e2 &&
	       le32_to_cpu(READ_ONCE(page[TRANSFER_SLOT15_GUARD_AFTER / 4])) == 0xb69520fd;
}

static int transfer_slot15_probe(struct pvrsgx_device *sdev, const struct transfer_owner *owner)
{
	void __iomem *regs = sdev->regs;
	const __le32 *page = transfer_page(owner, TRANSFER_COMPLETION);
	const __le32 *control = page + TRANSFER_SLOT15_CONTROL / 4;
	const __le32 *result = page + TRANSFER_SLOT15_RESULT / 4;
	u32 zero_cookie = 0, offset_cookie = 0, bif;
	int err;

	if (READ_ONCE(*control) || READ_ONCE(*result) || !transfer_slot15_guards(page))
		return -EIO;

	writel(1, regs + 0x0ac0);
	err = read_poll_timeout(le32_to_cpu, zero_cookie, zero_cookie, 10, 20000, false,
				READ_ONCE(*control));
	dma_rmb();
	bif = readl(regs + SGX_CR_BIF_INT_STAT);
	if (err || zero_cookie != TRANSFER_SLOT15_CONTROL_COOKIE || READ_ONCE(*result) ||
	    !transfer_slot15_guards(page) || (bif & TRANSFER_BIF_FAULT)) {
		err = err ?: -EIO;
		goto report;
	}

	/* The next launch selects a second, already coherent PDS program. */
	writel(TRANSFER_SLOT15_TEST_PDS, regs + 0x0a68);
	if (readl(regs + 0x0a68) != TRANSFER_SLOT15_TEST_PDS) {
		err = -EIO;
		goto report;
	}
	writel(1, regs + 0x0ac0);
	err = read_poll_timeout(le32_to_cpu, offset_cookie, offset_cookie, 10, 20000, false,
				READ_ONCE(*result));
	dma_rmb();
	bif = readl(regs + SGX_CR_BIF_INT_STAT);
	if ((!err && offset_cookie != TRANSFER_SLOT15_LOW_COOKIE &&
	     offset_cookie != TRANSFER_SLOT15_HIGH_COOKIE) ||
	    le32_to_cpu(READ_ONCE(*control)) != TRANSFER_SLOT15_CONTROL_COOKIE ||
	    !transfer_slot15_guards(page) || (bif & TRANSFER_BIF_FAULT))
		err = -EIO;
report:
	dev_info(sdev->base.dev,
		 "SGX531 slot-15 DOUTU probe zero %#x offset %#x guards %u BIF %#x result %d\n",
		 zero_cookie, offset_cookie, transfer_slot15_guards(page), bif, err);
	return err;
}

static bool transfer_bootstrap_entry_guards(const __le32 *page)
{
	return le32_to_cpu(READ_ONCE(page[(TRANSFER_BOOTSTRAP_ENTRY - 4) / 4])) == 0x2c0681bf &&
	       le32_to_cpu(READ_ONCE(page[(TRANSFER_BOOTSTRAP_ENTRY + 4) / 4])) == 0x65af47d8;
}

static int transfer_stock_bootstrap(struct pvrsgx_device *sdev, const struct transfer_owner *owner)
{
	static const struct {
		u16 reg;
		u32 value;
	} startup[] = {
		{ SGX_CR_EVENT_HOST_ENABLE, SGX_CR_EVENT_STATUS_SW_EVENT },
		{ SGX_CR_EVENT_HOST_ENABLE2, 0 },
		{ 0x013c, 0 },
		{ 0x0a7c, 0 },
		{ 0x0a80, 0 },
		{ SGX531_USE_CTRL, TRANSFER_USE_CTRL_COMMON },
		{ 0x04e8, 0x100 },
		{ 0x0a78, 0 },
		{ 0x0abc, 0x40 },
		{ 0x0804, 0xffff },
		{ 0x0a00, 0x0007c000 },
		/* Program the two slots backed by the private transfer mappings. */
		{ SGX_CR_USE_CODE_BASE_0, 0x010e4020 },
		{ 0x0a48, 0x030e4050 },
		{ SGX_CR_PDS_EXEC_BASE, TRANSFER_PDS_HEAP },
		{ 0x0b30, 0x100 },
		{ SGX_CR_EVENT_KICKER, TRANSFER_COMPLETION_VA + TRANSFER_KICKER_OFFSET },
		{ 0x0a68, TRANSFER_BOOTSTRAP_PDS },
		{ 0x0a6c, 1 },
		{ 0x0a70, TRANSFER_EVENT_CONFIG },
	};
	void __iomem *regs = sdev->regs;
	const __le32 *completion = transfer_page(owner, TRANSFER_COMPLETION);
	u32 init, entry;
	int err;

	for (unsigned int i = 0; i < ARRAY_SIZE(startup); i++)
		writel(startup[i].value, regs + startup[i].reg);
	if (readl(regs + 0x0020) != 0x01160000 ||
	    readl(regs + SGX531_USE_CTRL) != TRANSFER_USE_CTRL_COMMON ||
	    readl(regs + SGX_CR_PDS_EXEC_BASE) != TRANSFER_PDS_HEAP ||
	    readl(regs + SGX_CR_EVENT_KICKER) != TRANSFER_COMPLETION_VA + TRANSFER_KICKER_OFFSET ||
	    readl(regs + 0x0a68) != TRANSFER_BOOTSTRAP_PDS ||
	    readl(regs + 0x0a6c) != 1 || readl(regs + 0x0a70) != TRANSFER_EVENT_CONFIG ||
	    readl(regs + SGX_CR_BIF_DIR_LIST_BASE0) != lower_32_bits(owner->dma))
		return -EIO;
	if (READ_ONCE(completion[TRANSFER_BOOTSTRAP_RECEIPT / 4]) ||
	    READ_ONCE(completion[TRANSFER_QUEUE_WRITE / 4]) ||
	    READ_ONCE(completion[TRANSFER_QUEUE_READ / 4]) ||
	    READ_ONCE(completion[TRANSFER_QUEUE_ACTIVE / 4]) ||
	    READ_ONCE(completion[TRANSFER_KICKER_OFFSET / 4]) ||
	    readl(regs + SGX_CR_EVENT_STATUS))
		return -EBUSY;
	dma_wmb();
	writel(TRANSFER_EVENT_ENABLE, regs + 0x0a58);
	if (readl(regs + 0x0a58) != TRANSFER_EVENT_ENABLE_READBACK)
		return -EIO;
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_SLOT15_PROBE))
		return transfer_slot15_probe(sdev, owner);
	if (READ_ONCE(completion[TRANSFER_BOOTSTRAP_ENTRY / 4]) ||
	    !transfer_bootstrap_entry_guards(completion))
		return -EIO;
	writel(1, regs + 0x0ac0);
	err = read_poll_timeout(le32_to_cpu, init, init == 1,
				10, 20000, false,
				READ_ONCE(completion[TRANSFER_BOOTSTRAP_RECEIPT / 4]));
	dma_rmb();
	entry = le32_to_cpu(READ_ONCE(completion[TRANSFER_BOOTSTRAP_ENTRY / 4]));
	dev_info(sdev->base.dev, "SGX531 stock-flow bootstrap entry %#x init %#x guards %u\n",
		 entry, init, transfer_bootstrap_entry_guards(completion));
	if (!transfer_bootstrap_entry_guards(completion) ||
	    (entry && entry != TRANSFER_BOOTSTRAP_ENTRY_COOKIE))
		return -EIO;
	if (err)
		return err;
	if (readl(regs + 0x0a68) != TRANSFER_STEADY_PDS || readl(regs + 0x0a6c) != 2 ||
	    entry != TRANSFER_BOOTSTRAP_ENTRY_COOKIE ||
	    readl(regs + SGX_CR_BIF_DIR_LIST_BASE0) != lower_32_bits(owner->dma) ||
	    readl(regs + 0x0c04) & TRANSFER_BIF_FAULT ||
	    READ_ONCE(completion[TRANSFER_QUEUE_WRITE / 4]) ||
	    READ_ONCE(completion[TRANSFER_QUEUE_READ / 4]) ||
	    READ_ONCE(completion[TRANSFER_QUEUE_ACTIVE / 4]) ||
	    READ_ONCE(completion[TRANSFER_KICKER_OFFSET / 4]))
		return -EIO;
	dev_info(sdev->base.dev, "SGX531 stock-flow bootstrap switched to steady PDS\n");
	return 0;
}

/* Every published result stays retained, including exact pixels. */
static int transfer_run_once(struct pvrsgx_device *sdev, struct transfer_owner *owner,
			     const struct firmware *blob)
{
	static const u16 loader[] = {
		0x04c4, 0x04bc, 0x04b8, 0x0404, 0x0408, 0x0414,
		SGX531_BIF_3D_REQ_BASE, 0x042c,
		0x04c8, 0x0a5c, 0x0a60, 0x0a64, 0x040c, 0x0410, 0x0400, 0x0ab8,
	};
	void __iomem *regs = sdev->regs;
	__le32 *completion = transfer_page(owner, TRANSFER_COMPLETION);
	struct transfer_observation obs = {
		.same_task = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_SAME_TASK),
		.use_status = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_USE_STATUS),
		.gpu_sys = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_GPU_SYS),
		.gpu_loader = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_GPU_LOADER),
		.eot_entry = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_EOT_ENTRY) &&
			     get_unaligned_le32(transfer_initial(blob, TRANSFER_EVENT)) == 0x2800,
		.cpu_start = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_CPU_START),
		.normal_kick = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_NORMAL_KICK),
		.stock_flow = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_STOCK_FLOW),
	};
	u32 dispatch = obs.cpu_start ? TRANSFER_CPU_READY : TRANSFER_ISSUED;
	const char *phase = "publish";
	u32 madd_ack = 0, use_ack = 0;
	u32 main_seen = 0, sys_request = 0, sys_ack = 0;
	u32 raw, trigger_seen = 0, trigger_madd = 0, trigger_use = 0;
	u32 clocks_before = 0, clocks_at_issue = 0;
	bool capture_clocks = false;
	bool sample_region_fault = false;
	bool special_fetch = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_SPECIAL_FETCH) &&
			     transfer_client_fill(blob);
	u32 region_status_before = 0, region_addr_before = 0;
	bool isp_forced = !obs.stock_flow &&
			  IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_ISP_CLOCK_ON);
	u32 clkctl = SGX531_TRANSFER_CLKCTL;
	u32 reset_root = 0;
	u32 use_ctrl = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_GPU_STOCK_FIELD) ?
		       TRANSFER_USE_CTRL_COMMON : TRANSFER_USE_CTRL_PRELOADED;
	int err;

	if (transfer_use_triangle(blob))
		dev_info(sdev->base.dev, "SGX531 triangle stage transfer-root setup\n");
	if (readl(regs + 0x0d14) & 1)
		return -EBUSY;
	if (obs.stock_flow)
		transfer_stage_stock_command(owner, blob);
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_EMPTY_RESET_ROOT))
		reset_root = lower_32_bits(owner->dma + TRANSFER_ARENA_BYTES);
	err = pvrsgx_sgx531_publish_transfer_root(sdev, lower_32_bits(owner->dma), reset_root,
						&owner->published, obs.stock_flow);
	if (err)
		goto report;
	phase = "clocks";
	if (isp_forced)
		clkctl = (clkctl & ~TRANSFER_ISP_CLKG) | SGX_CLKG_ON;
	if (!obs.stock_flow && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_ISP2_CLOCK_ON))
		clkctl = (clkctl & ~TRANSFER_ISP2_CLKG) |
			 FIELD_PREP(TRANSFER_ISP2_CLKG, SGX_CLKG_ON);
	if (obs.stock_flow && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_CLOCKS_BEFORE_RESET)) {
		u32 gate1 = readl(regs + SGX_CR_CLKGATECTL);
		u32 gate2 = readl(regs + SGX_CR_CLKGATECTL2);

		dev_info(sdev->base.dev, "SGX531 transfer clock gates after reset %#x/%#x\n",
			 gate1, gate2);
	} else {
		writel(clkctl, regs + SGX_CR_CLKGATECTL);
		writel(SGX531_TRANSFER_CLKCTL2, regs + SGX_CR_CLKGATECTL2);
	}
	if (readl(regs) != clkctl || readl(regs + SGX_CR_CLKGATECTL2) != SGX531_TRANSFER_CLKCTL2_READBACK) {
		err = -EIO;
		goto report;
	}
	if (obs.stock_flow && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MNE_DURING_RESET)) {
		phase = "mne-reset";
		raw = readl(regs + SGX531_MNE_CTRL);
		dev_info(sdev->base.dev, "SGX531 MNE after reset %#x\n", raw);
		if (raw != SGX531_MT6577_MNE_BYPASS) {
			err = -EIO;
			goto report;
		}
	} else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_MNE_BYPASS)) {
		u32 before = readl(regs + SGX531_MNE_CTRL);
		u32 expected = (before & ~SGX531_MNE_BYPASS_FIELDS) |
			       SGX531_MT6577_MNE_BYPASS;

		phase = "mne-bypass";
		writel(expected, regs + SGX531_MNE_CTRL);
		raw = readl(regs + SGX531_MNE_CTRL);
		dev_info(sdev->base.dev, "SGX531 MNE control before %#x after %#x\n",
			 before, raw);
		if (raw != expected) {
			err = -EIO;
			goto report;
		}
	}
	if (obs.stock_flow) {
		phase = "stock-bootstrap";
		if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_SLOT15_PROBE))
			phase = "slot15-probe";
		err = transfer_stock_bootstrap(sdev, owner);
		if (err || IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_SLOT15_PROBE))
			goto report;
		goto arm;
	}
	phase = "route";
	/* KICK2 needs the global PDS base before it can run the loader. */
	if (obs.gpu_loader) {
		writel(TRANSFER_PDS_HEAP, regs + 0x0ab8);
		if (readl(regs + 0x0ab8) != TRANSFER_PDS_HEAP) {
			err = -EIO;
			goto report;
		}
	}
	writel(0x7000, regs + 0x0a68);
	writel(2, regs + 0x0a6c);
	writel(0x00013c01, regs + 0x0a70);
	writel(use_ctrl, regs + SGX531_USE_CTRL);
	writel(0x030e4050, regs + 0x0a48);
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MADD_STARTUP))
		writel(0x0000ffff, regs + 0x0804);
	writel(0x0007c000, regs + 0x0a00);
	writel(0x010e4020, regs + 0x0a0c);
	if (readl(regs + 0x0020) != 0x01160000 ||
	    readl(regs + 0x0a68) != 0x7000 || readl(regs + 0x0a6c) != 2 ||
	    readl(regs + 0x0a70) != 0x00013c01 || readl(regs + SGX531_USE_CTRL) != use_ctrl) {
		err = -EIO;
		goto report;
	}
	if (!obs.gpu_loader) {
		writel(0, regs + 0x063c);
		writel(0, regs + 0x0480);
		for (unsigned int i = 0; i < ARRAY_SIZE(loader); i++)
			writel(get_unaligned_le32(blob->data + i * sizeof(__le32)), regs + loader[i]);
	}
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_TPC_FLUSH)) {
		phase = "tpc-flush";
		if (readl(regs + SGX_CR_EVENT_STATUS) & TRANSFER_TPC_FLUSH_EVENT) {
			err = -EBUSY;
			goto report;
		}
		writel(SGX531_TPC_FLUSH, regs + SGX531_TPC_CONTROL);
		err = transfer_wait_status(regs, SGX_CR_EVENT_STATUS,
					   TRANSFER_TPC_FLUSH_EVENT, SGX_CR_EVENT_HOST_CLEAR,
					   NULL);
		if (err)
			goto report;
		dev_info(sdev->base.dev, "SGX531 pre-raster TPC flush completed and acknowledged\n");
	}
	if (!obs.gpu_sys) {
		phase = "sys-cache";
		writel(1, regs + 0x0d20);
		err = transfer_wait_status(regs, 0x0d14, 1, 0x0d18, NULL);
		if (err)
			goto report;
	}
arm:
	phase = "arm";
	if (special_fetch) {
		region_status_before = readl(regs + SGX_CR_BIF_INT_STAT);
		region_addr_before = readl(regs + SGX_CR_BIF_FAULT);
		sample_region_fault = true;
		if (region_status_before & TRANSFER_BIF_FAULT) {
			err = -EBUSY;
			goto report;
		}
	}
	obs.pbe_before = readl(regs + 0x012c);
	if (obs.pbe_before || (readl(regs + 0x0118) & BIT(3)) ||
	    (readl(regs + 0x0138) & BIT(2)) || readl(regs + 0x0c00) ||
	    readl(regs + SGX_CR_EVENT_HOST_ENABLE) !=
	    (obs.stock_flow ? SGX_CR_EVENT_STATUS_SW_EVENT : 0) ||
	    readl(regs + SGX_CR_EVENT_TIMER) ||
	    (readl(regs + 0x0c04) & TRANSFER_BIF_FAULT)) {
		err = -EBUSY;
		goto report;
	}
	if (obs.stock_flow) {
		if (readl(regs + SGX_CR_BIF_DIR_LIST_BASE0) != lower_32_bits(owner->dma)) {
			err = -EIO;
			goto report;
		}
		WRITE_ONCE(completion[TRANSFER_QUEUE_WRITE / 4], cpu_to_le32(1));
		WRITE_ONCE(completion[TRANSFER_KICKER_OFFSET / 4], cpu_to_le32(1));
	} else if (obs.normal_kick) {
		u32 kicker = TRANSFER_COMPLETION_VA + TRANSFER_KICKER_OFFSET;

		writel(kicker, regs + SGX_CR_EVENT_KICKER);
		if (readl(regs + SGX_CR_EVENT_KICKER) != kicker) {
			err = -EIO;
			goto report;
		}
		WRITE_ONCE(completion[TRANSFER_KICKER_OFFSET / 4], cpu_to_le32(1));
	}
	WRITE_ONCE(completion[0x38 / 4], cpu_to_le32(0xc513ea24));
	WRITE_ONCE(completion[0x50 / 4], cpu_to_le32(0x766e531b));
	dma_wmb();
	if (!obs.stock_flow)
		writel(TRANSFER_EVENT_ENABLE, regs + 0x0a58);
	if (readl(regs + 0x0a58) != TRANSFER_EVENT_ENABLE_READBACK) {
		err = -EIO;
		goto report;
	}
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_ISOLATED_REGION)) {
		region_status_before = readl(regs + SGX_CR_BIF_INT_STAT);
		region_addr_before = readl(regs + SGX_CR_BIF_FAULT);
		sample_region_fault = true;
		if (region_status_before & TRANSFER_BIF_FAULT) {
			err = -EBUSY;
			goto report;
		}
	}
	phase = "gpu-issue";
	if (obs.same_task) {
		clocks_before = readl(regs + 0x0008);
		capture_clocks = true;
	}
	if (transfer_use_triangle(blob))
		dev_info(sdev->base.dev, "SGX531 triangle stage doorbell publish\n");
	if (obs.normal_kick)
		writel(SGX_CR_EVENT_KICK_NOW, regs + SGX_CR_EVENT_KICK);
	else
		writel(1, regs + 0x0ac0);
	if (transfer_use_triangle(blob)) {
		struct transfer_snapshot pixels;
		u32 done;

		dev_info(sdev->base.dev, "SGX531 triangle stage doorbell returned, awaiting DMA cookie\n");
		err = read_poll_timeout(le32_to_cpu, done, done == 0x54524931, 10, 100000,
					false, READ_ONCE(completion[0x204 / 4]));
		dma_rmb();
		dev_info(sdev->base.dev, "SGX531 triangle stage DMA cookie %#x poll %d, checking pixels\n",
			 done, err);
		pixels = transfer_snapshot_destination(owner, blob);
		if (!err)
			transfer_sample_bif(regs, &obs);
		if (!err && ((obs.bif & TRANSFER_BIF_FAULT) || pixels.changed != 256 ||
		    pixels.matching != 256 || pixels.guards_changed ||
		    le32_to_cpu(READ_ONCE(completion[0x200 / 4])) != 0xba7e05d1 ||
		    le32_to_cpu(READ_ONCE(completion[0x208 / 4])) != 0x6ce36872 ||
		    le32_to_cpu(READ_ONCE(completion[TRANSFER_QUEUE_READ / 4])) != 1))
			err = -EIO;
		owner->output_verified = !err;
		dev_info(sdev->base.dev, "SGX531 USE triangle cookie %#x changed %u matching %u guards changed %u result %d\n",
			 done, pixels.changed, pixels.matching, pixels.guards_changed, err);
		return err;
	}
	if (transfer_client_probe(blob) && !transfer_client_fill(blob)) {
		const __le32 *record = completion + TRANSFER_CLIENT_RECEIPT / 4;
		u32 a = lower_32_bits(owner->dma);
		u32 b = lower_32_bits(owner->dma + TRANSFER_BYTES);
		u32 cookie = 0;

		phase = "client-root";
		err = -ETIMEDOUT;
		for (unsigned int i = 0; i < 2000; i++) {
			transfer_sample_bif(regs, &obs);
			cookie = le32_to_cpu(READ_ONCE(record[4]));
			if (cookie || (obs.bif & TRANSFER_BIF_FAULT))
				break;
			usleep_range(10, 20);
		}
		dma_rmb();
		if (cookie || (obs.bif & TRANSFER_BIF_FAULT))
			err = cookie == TRANSFER_CLIENT_COOKIE && !(obs.bif & TRANSFER_BIF_FAULT) &&
			      le32_to_cpu(READ_ONCE(record[-1])) == 0x84a39d1f &&
			      le32_to_cpu(READ_ONCE(record[0])) == a &&
			      le32_to_cpu(READ_ONCE(record[1])) == 0x531a0001 &&
			      le32_to_cpu(READ_ONCE(record[2])) == b &&
			      le32_to_cpu(READ_ONCE(record[3])) == 0x531b0002 &&
			      le32_to_cpu(READ_ONCE(record[5])) == 0xf9a4c32d &&
			      (!transfer_client_cold(blob) || transfer_cold_matches(record)) &&
			      readl(regs + SGX_CR_BIF_DIR_LIST_BASE0) == b ? 0 : -EIO;
		dev_info(sdev->base.dev, "SGX531 client root A %#x B %#x live %#x cookie %#x BIF %#x result %d\n",
			 a, b, readl(regs + SGX_CR_BIF_DIR_LIST_BASE0), cookie, obs.bif, err);
		goto report;
	}
	for (unsigned int i = 0; i < 2000; i++) {
		trigger_seen |= readl(regs + 0x0118) & BIT(3);
		/* The launching task can acknowledge events before its issue receipt. */
		if (obs.same_task)
			main_seen |= readl(regs + 0x012c);
		obs.issued = le32_to_cpu(READ_ONCE(completion[0x5c / 4]));
		transfer_sample_bif(regs, &obs);
		if (obs.issued == dispatch || (obs.bif & TRANSFER_BIF_FAULT))
			break;
		usleep_range(10, 20);
	}
	/* A GPU-issued raster can finish before its later USE issue receipt. */
	if (obs.same_task && !obs.cpu_start)
		obs.pbe_seen |= main_seen;
	if (capture_clocks)
		clocks_at_issue = readl(regs + 0x0008);
	if ((obs.bif & TRANSFER_BIF_FAULT) || obs.issued != dispatch) {
		err = obs.bif & TRANSFER_BIF_FAULT ? -EIO : -ETIMEDOUT;
		goto report;
	}
	if (obs.gpu_sys) {
		dma_rmb();
		sys_request = le32_to_cpu(READ_ONCE(completion[0xa4 / 4]));
		sys_ack = le32_to_cpu(READ_ONCE(completion[0xb0 / 4]));
		if (sys_request != 0x53595343 || sys_ack != 0x53594341) {
			err = -EIO;
			goto report;
		}
	}
	if (obs.cpu_start) {
		phase = "cpu-isp-start";
		raw = readl(regs + SGX531_BIF_3D_REQ_BASE);
		if ((raw & SGX531_BIF_3D_REQ_BASE_ADDR) != TRANSFER_HEAP) {
			err = -EIO;
			goto report;
		}
		obs.pbe_before |= main_seen | readl(regs + 0x012c);
		if (obs.pbe_before & TRANSFER_PBE) {
			err = -EBUSY;
			goto report;
		}
		writel(1, regs + 0x043c);
		trigger_seen |= readl(regs + 0x0118) & BIT(3);
		main_seen |= readl(regs + 0x012c);
		obs.pbe_seen |= main_seen;
	}
	if (obs.same_task && !obs.cpu_start) {
		phase = "gpu-maintenance";
		for (unsigned int i = 0; i < 2000; i++) {
			trigger_seen |= readl(regs + 0x0118) & BIT(3);
			raw = readl(regs + 0x012c);
			main_seen |= raw;
			obs.pbe_seen |= raw;
			transfer_sample_bif(regs, &obs);
			use_ack = le32_to_cpu(READ_ONCE(completion[0x80 / 4]));
			if ((obs.bif & TRANSFER_BIF_FAULT) || use_ack == TRANSFER_USE_ACK)
				break;
			usleep_range(10, 20);
		}
		dma_rmb();
		madd_ack = le32_to_cpu(READ_ONCE(completion[0x74 / 4]));
		if (obs.bif & TRANSFER_BIF_FAULT || (use_ack == TRANSFER_USE_ACK &&
		    madd_ack != TRANSFER_MADD_ACK)) {
			err = -EIO;
			goto report;
		}
		if (use_ack != TRANSFER_USE_ACK) {
			err = -ETIMEDOUT;
			goto report;
		}
	} else {
		phase = "madd";
		writel(readl(regs + 0x0804) | BIT(28), regs + 0x0804);
		err = transfer_wait_status(regs, 0x012c, BIT(26), 0x0134, &trigger_madd);
		if (err)
			goto report;
		phase = "use-cache";
		writel(1, regs + 0x0a08);
		err = transfer_wait_status(regs, 0x0138, BIT(2), 0x0140, &trigger_use);
		if (err)
			goto report;
	}
	phase = "pixels";
	for (unsigned int i = 0; i < 2000; i++) {
		raw = readl(regs + 0x012c);
		main_seen |= raw;
		obs.pbe_seen |= raw | le32_to_cpu(READ_ONCE(completion[0x68 / 4]));
		obs.pbe_pending = raw;
		transfer_sample_bif(regs, &obs);
		trigger_seen |= readl(regs + 0x0118) & BIT(3);
		err = transfer_check_output(owner, blob, &obs);
		if (err != -EAGAIN)
			break;
		usleep_range(10, 20);
	}
	if (err == -EAGAIN)
		err = -ETIMEDOUT;
report:
	if (capture_clocks)
		dev_info(sdev->base.dev,
			 "SGX531 clock status before %s %#x at issue exit %#x at report %#x\n",
			 obs.normal_kick ? "KICK" : "KICK2", clocks_before,
			 clocks_at_issue, readl(regs + 0x0008));
	if (clkctl != SGX531_TRANSFER_CLKCTL) {
		writel(SGX531_TRANSFER_CLKCTL, regs);
		if (readl(regs) != SGX531_TRANSFER_CLKCTL) {
			dev_err(sdev->base.dev, "SGX531 failed to restore raster clock gating\n");
			if (!err)
				err = -EIO;
		}
	}
	if (sample_region_fault) {
		u32 status = readl(regs + SGX_CR_BIF_INT_STAT);
		u32 address = readl(regs + SGX_CR_BIF_FAULT);

		if (special_fetch && !(obs.bif & TRANSFER_BIF_FAULT) &&
		    (status & TRANSFER_BIF_FAULT)) {
			obs.bif = status;
			obs.fault_address = address;
		}
		dev_info(sdev->base.dev, "SGX531 region %#x BIF status/address before %#x/%#x after %#x/%#x\n",
			 special_fetch ? transfer_leaves[TRANSFER_SPECIAL].va :
			 TRANSFER_HEAP + TRANSFER_ISOLATED_REGION_OFFSET,
			 region_status_before, region_addr_before, status, address);
	}
	if (obs.bif & TRANSFER_BIF_FAULT)
		dev_info(sdev->base.dev, "SGX531 GPU transfer first BIF status %#x fault address raw %#x page %#x sideband %#x\n",
			 obs.bif, obs.fault_address, (u32)(obs.fault_address & GENMASK(27, 12)),
			 (u32)FIELD_GET(GENMASK(8, 4), obs.fault_address));
	if (obs.gpu_sys && owner->published) {
		sys_ack = le32_to_cpu(READ_ONCE(completion[0xb0 / 4]));
		dma_rmb();
		sys_request = le32_to_cpu(READ_ONCE(completion[0xa4 / 4]));
		dev_info(sdev->base.dev, "SGX531 GPU SYS-cache request %#x ACK stage %#x\n",
			 sys_request, sys_ack);
	}
	if (obs.same_task)
		dev_info(sdev->base.dev, "SGX531 raster main status seen %#x ISP_END_TILE %#x\n",
			 main_seen, (u32)(main_seen & TRANSFER_ISP_END_TILE));
	dev_info(sdev->base.dev, "SGX531 GPU transfer phase %s issued %#x trig %#x PBE %#x result %d (MADD trig %#x USE-cache trig %#x)\n",
		 phase, obs.issued, trigger_seen | trigger_madd | trigger_use,
		 (u32)(obs.pbe_seen & TRANSFER_PBE), err, trigger_madd, trigger_use);
	if (obs.same_task && !obs.cpu_start)
		dev_info(sdev->base.dev, "SGX531 GPU maintenance MADD ACK %#x USE-cache ACK stage %#x\n",
			 madd_ack, use_ack);
	if (obs.gpu_loader && obs.issued == TRANSFER_ISSUED) {
		dma_rmb();
		raw = le32_to_cpu(READ_ONCE(completion[0xbc / 4]));
		dev_info(sdev->base.dev, "SGX531 GPU MADD result %u raw status %#x\n",
			 madd_ack != TRANSFER_MADD_ACK ? 1U : (raw & BIT(26) ? 3U : 2U),
			 raw);
	}
	if (obs.gpu_loader && obs.issued == dispatch) {
		raw = readl(regs + SGX531_BIF_3D_REQ_BASE);
		dev_info(sdev->base.dev, "SGX531 BIF 3D request base raw %#x expected address %#x\n",
			 raw, (u32)(TRANSFER_HEAP & SGX531_BIF_3D_REQ_BASE_ADDR));
	}
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_REGION_READBACK) &&
	    owner->published) {
		u32 done = le32_to_cpu(READ_ONCE(completion[TRANSFER_REGION_DONE / 4]));
		u32 begin, value;

		dma_rmb();
		begin = le32_to_cpu(READ_ONCE(completion[TRANSFER_REGION_BEGIN / 4]));
		value = le32_to_cpu(READ_ONCE(completion[TRANSFER_REGION_VALUE / 4]));
		dev_info(sdev->base.dev, "SGX531 region readback begin %#x done %#x raw %#x guards intact %u\n",
			 begin, done, value,
			 le32_to_cpu(READ_ONCE(completion[0xdc / 4])) == 0xa5c3f17e &&
			 le32_to_cpu(READ_ONCE(completion[0xec / 4])) == 0xa5c3f17e);
	}
	if (obs.use_status && madd_ack == TRANSFER_MADD_ACK) {
		u32 outcome = le32_to_cpu(READ_ONCE(completion[0x8c / 4]));

		if (outcome) {
			dma_rmb();
			raw = le32_to_cpu(READ_ONCE(completion[0x98 / 4]));
			dev_info(sdev->base.dev, "SGX531 GPU USE-cache outcome %u raw status %#x\n",
				 outcome, raw);
		}
	}
	if (obs.eot_entry && owner->published) {
		u32 marker = le32_to_cpu(READ_ONCE(completion[0xc8 / 4]));

		dma_rmb();
		dev_info(sdev->base.dev, "SGX531 pixel EOT entry %#x guards intact %u\n", marker,
			 le32_to_cpu(READ_ONCE(completion[0xc4 / 4])) == 0xa5c3f17e &&
			 le32_to_cpu(READ_ONCE(completion[0xcc / 4])) == 0xa5c3f17e);
	}
	if (obs.same_task && owner->published && err == -ETIMEDOUT) {
		struct transfer_snapshot snapshot = transfer_snapshot_destination(owner, blob);

		dev_info(sdev->base.dev,
			 "SGX531 unfenced timeout destination: changed %u/256 expected %u/256 guard dwords changed %u\n",
			 snapshot.changed, snapshot.matching, snapshot.guards_changed);
	}
	return err;
}

int pvrsgx_sgx531_prepare_pixels(struct pvrsgx_device *sdev)
{
	static const u8 trigger_digests[][SHA256_DIGEST_SIZE] = {
		{ /* Original probe */
			0x62, 0x9d, 0x6f, 0xfb, 0x02, 0x0e, 0x0d, 0x36,
			0xd4, 0xb0, 0xbb, 0x99, 0xf6, 0x6a, 0xbf, 0x1e,
			0x3f, 0x1e, 0xdc, 0x5b, 0x97, 0x6b, 0xde, 0xa5,
			0x00, 0xa7, 0x5d, 0x32, 0x55, 0xab, 0x57, 0x1d,
		},
		{ /* Immediate KICK3 selector after preload */
			0xd5, 0x75, 0x70, 0xab, 0x9b, 0xf8, 0x2b, 0x16,
			0xc9, 0x22, 0x10, 0xab, 0x19, 0x61, 0x8e, 0xc9,
			0x20, 0xc9, 0x78, 0xc9, 0x0d, 0xe7, 0x45, 0xba,
			0x47, 0x29, 0x7b, 0x3e, 0x80, 0xef, 0x41, 0x38,
		},
		{ /* Register KICK3 selector */
			0x58, 0x51, 0xea, 0xa7, 0xdc, 0xe8, 0x92, 0xc0,
			0xf9, 0xca, 0x44, 0xae, 0x84, 0x39, 0x45, 0x6b,
			0x73, 0x7e, 0x57, 0x68, 0xf6, 0xa3, 0x72, 0xda,
			0x78, 0x8e, 0xb4, 0xab, 0xe6, 0x7d, 0x93, 0x8f,
		},
		{ /* Register KICK3 selector and immediate launch data */
			0x23, 0xce, 0x80, 0xc4, 0x35, 0x08, 0x6a, 0xcf,
			0xb5, 0x83, 0x96, 0x30, 0xdb, 0x52, 0x62, 0x7a,
			0x68, 0x8e, 0x53, 0x6f, 0xbd, 0xfd, 0x97, 0xa4,
			0xa8, 0xd2, 0xb5, 0x1a, 0x44, 0xe9, 0x5a, 0xb3,
		},
		{ /* Mapped stream and primitive readback */
			0xf1, 0x8a, 0xbd, 0x9e, 0xa5, 0x97, 0xba, 0x2c,
			0x7c, 0x79, 0x4d, 0xae, 0x41, 0xe9, 0x38, 0xf6,
			0x3d, 0x52, 0x97, 0x8d, 0x67, 0x8f, 0xc3, 0xd5,
			0xe1, 0x96, 0xc2, 0x6c, 0xf8, 0x17, 0x35, 0xfc,
		},
		{ /* Source primary pixel USE witness */
			0x01, 0x00, 0x58, 0x32, 0xb4, 0xac, 0x41, 0x00,
			0xb7, 0x9c, 0x77, 0xcf, 0xd5, 0x7a, 0x96, 0x6a,
			0x2d, 0x95, 0x8d, 0x29, 0xfb, 0xaf, 0xf7, 0x26,
			0xb7, 0x3b, 0x3e, 0x73, 0x68, 0xda, 0xa6, 0xf0,
		},
		{ /* Mode-3 zero-texture solid fill */
			0x83, 0x96, 0xe3, 0xbd, 0x23, 0xe5, 0xa0, 0x6a,
			0x46, 0x41, 0x72, 0x97, 0x8b, 0xa5, 0x7c, 0xf6,
			0xe5, 0x3e, 0x33, 0x93, 0x97, 0xbb, 0xae, 0x5c,
			0x6e, 0xb5, 0x63, 0x75, 0xe8, 0x30, 0x4d, 0x35,
		},
		{ /* Running USE client directory switch, no raster */
			0xe0, 0x23, 0xd0, 0x54, 0xd7, 0x70, 0xfb, 0xe4,
			0xac, 0xa7, 0x8d, 0xbb, 0xcf, 0x81, 0xbd, 0xc8,
			0xf7, 0x9e, 0xff, 0xb1, 0x53, 0xaf, 0xff, 0xd8,
			0xa4, 0x47, 0x2d, 0xee, 0x0a, 0xb2, 0x7f, 0x27,
		},
		{ /* Warm and previously unread client mappings */
			0x78, 0x0e, 0x20, 0x54, 0x76, 0x2a, 0x8c, 0xe5,
			0x6d, 0x3e, 0x3d, 0x25, 0x7a, 0x62, 0x01, 0xcb,
			0x12, 0xea, 0x39, 0xe2, 0x68, 0x19, 0x74, 0xd7,
			0x9d, 0x41, 0xff, 0x84, 0x5c, 0x41, 0x90, 0x88,
		},
		{ /* Client-only mode-3 solid fill */
			0x3a, 0x6d, 0x70, 0x2d, 0x42, 0x0f, 0x2a, 0x60,
			0x84, 0x32, 0x87, 0xf3, 0x17, 0x21, 0xbd, 0x2c,
			0x4e, 0x9f, 0x68, 0x9d, 0x70, 0x9c, 0xd5, 0x88,
			0x20, 0x31, 0xeb, 0xf8, 0x4c, 0x51, 0xab, 0xd5,
		},
		{ /* Client fill with the native EOT program */
			0x97, 0xf1, 0x89, 0xa6, 0xce, 0xab, 0x8f, 0x7c,
			0x6b, 0x26, 0x11, 0x97, 0xa4, 0xbb, 0x11, 0xa8,
			0xd2, 0xd2, 0xae, 0x06, 0x98, 0x0b, 0x0d, 0xfb,
			0x7c, 0x78, 0x88, 0xd8, 0x1a, 0x67, 0xb8, 0x8c,
		},
		{ /* Consecutive pixel-event register writes and ISP readback */
			0x69, 0xe0, 0x0f, 0xae, 0x57, 0x33, 0x37, 0x8c,
			0x48, 0x46, 0x34, 0xfe, 0x8f, 0xcd, 0x64, 0x2b,
			0x66, 0x28, 0xc9, 0x9e, 0xb5, 0x97, 0x77, 0x11,
			0xf3, 0x85, 0x9f, 0x34, 0x82, 0x77, 0xe7, 0x09,
		},
		{ /* Prefetch record words 6 through 11 together */
			0xf8, 0xe0, 0xaf, 0xb7, 0x6b, 0x3b, 0xdd, 0x66,
			0x74, 0x49, 0xcc, 0x02, 0x49, 0x17, 0x43, 0x63,
			0x1d, 0x57, 0x93, 0x7c, 0x0f, 0xb4, 0xe0, 0x3d,
			0xe7, 0xfd, 0xbc, 0x8d, 0x14, 0x7f, 0x67, 0xec,
		},
		{ /* GPU-local signature pair around the ISP launch */
			0xdf, 0xbd, 0x3d, 0xdc, 0xa3, 0x7e, 0x47, 0xd9,
			0x62, 0x93, 0xe5, 0x53, 0x70, 0x04, 0xa6, 0x1b,
			0x5a, 0x67, 0x83, 0x9b, 0x3d, 0x65, 0xeb, 0xa2,
			0x06, 0x3e, 0x33, 0xfb, 0x4d, 0xd6, 0xd5, 0xa1,
		},
		{ /* Right-triangle rasterization by a USE task */
			0xba, 0x47, 0x9f, 0x63, 0x7b, 0x44, 0xda, 0x63,
			0x02, 0xf1, 0xcb, 0xc5, 0x19, 0x03, 0x98, 0x0b,
			0xf8, 0xd5, 0xb9, 0xbd, 0x31, 0x2c, 0x30, 0x29,
			0x4e, 0x6c, 0xcb, 0x07, 0x67, 0xb6, 0x72, 0xf0,
		},
	};
	static const u8 slot_probe_expected[SHA256_DIGEST_SIZE] = {
		0x77, 0x86, 0xfe, 0xd0, 0x3b, 0x77, 0xbc, 0x2f,
		0xa9, 0xe8, 0x9c, 0x2b, 0xee, 0xf1, 0x6a, 0xf7,
		0x06, 0x32, 0xa6, 0xc5, 0xc6, 0x1c, 0xb0, 0x07,
		0xf6, 0x8d, 0x60, 0x3e, 0xf9, 0x0d, 0x89, 0x2c,
	};
	static const u8 stock_flow_expected[SHA256_DIGEST_SIZE] = {
		0x35, 0x07, 0x7b, 0xbc, 0x0e, 0x7a, 0xf5, 0x44,
		0xcc, 0x92, 0xac, 0x7a, 0xf5, 0xb2, 0x35, 0x59,
		0xe5, 0x1a, 0x56, 0x31, 0x40, 0x87, 0x2b, 0x49,
		0x51, 0xa8, 0xab, 0x05, 0x8b, 0xc2, 0xd8, 0x40,
	};
	static const u8 gpu_stock_field_expected[SHA256_DIGEST_SIZE] = {
		0x2a, 0x45, 0x68, 0x7c, 0x74, 0x0e, 0xd3, 0x39,
		0x6d, 0xe8, 0xb4, 0xb4, 0xb3, 0x55, 0x06, 0xae,
		0x02, 0xe8, 0xd3, 0x09, 0x02, 0xd8, 0xa8, 0xf1,
		0x7d, 0x03, 0xec, 0x42, 0xf3, 0x84, 0x54, 0x9c,
	};
	static const u8 region_readback_expected[SHA256_DIGEST_SIZE] = {
		0x4b, 0x49, 0x77, 0x21, 0x43, 0x1f, 0xc5, 0xf1,
		0xbb, 0x51, 0x46, 0xca, 0x30, 0xd8, 0x0e, 0x1c,
		0x22, 0x21, 0x19, 0x32, 0xde, 0x1b, 0x87, 0xa2,
		0x11, 0x15, 0x10, 0x39, 0x6b, 0x69, 0x88, 0x3e,
	};
	static const u8 normal_kick_expected[SHA256_DIGEST_SIZE] = {
		0x9d, 0x4c, 0x86, 0xad, 0x6a, 0x56, 0x44, 0xe1,
		0x2f, 0x29, 0x05, 0x5a, 0x93, 0xe7, 0xf9, 0x08,
		0x6b, 0x7f, 0xea, 0x64, 0x56, 0xec, 0xa4, 0xc1,
		0xb3, 0x8d, 0x38, 0x27, 0xe9, 0xa7, 0xc5, 0x45,
	};
	static const u8 cpu_start_expected[SHA256_DIGEST_SIZE] = {
		0x39, 0x1c, 0xbb, 0x54, 0xe8, 0xec, 0x48, 0x33,
		0x82, 0x6a, 0x1d, 0x7d, 0x42, 0x99, 0x97, 0x4b,
		0x21, 0xce, 0x7f, 0x41, 0xf2, 0xc0, 0xcf, 0x36,
		0x4f, 0x2a, 0xef, 0xb6, 0x20, 0xdc, 0x3c, 0xf1,
	};
	static const u8 eot_entry_expected[SHA256_DIGEST_SIZE] = {
		0x2a, 0x01, 0x34, 0x1e, 0xff, 0x25, 0x5b, 0xd1,
		0xcc, 0xe5, 0x7b, 0x17, 0x05, 0x7e, 0xe5, 0xcb,
		0x59, 0x5b, 0xbd, 0xf7, 0x20, 0x6a, 0x68, 0x37,
		0x46, 0x23, 0x47, 0x58, 0x79, 0x70, 0x3f, 0x1b,
	};
	static const u8 gpu_loader_expected[SHA256_DIGEST_SIZE] = {
		0xbd, 0x6b, 0x2a, 0x47, 0x59, 0x34, 0x0c, 0xb2,
		0x03, 0x2e, 0x5b, 0xa0, 0x75, 0x99, 0x17, 0x4c,
		0x6a, 0x2c, 0x6b, 0x6d, 0x79, 0x78, 0x7a, 0xc0,
		0x5a, 0xb2, 0xa2, 0x7f, 0x8f, 0xca, 0x4e, 0xb5,
	};
	static const u8 gpu_sys_expected[SHA256_DIGEST_SIZE] = {
		0x25, 0x2d, 0x51, 0xf1, 0xe9, 0xc6, 0xd0, 0x3c,
		0xf3, 0xb4, 0xce, 0xf7, 0xee, 0x53, 0x30, 0x0c,
		0x18, 0x4d, 0x4e, 0x61, 0xb9, 0xc5, 0xf9, 0x8f,
		0xd1, 0xf2, 0xe3, 0x4e, 0xce, 0x5b, 0xf9, 0xd7,
	};
	static const u8 use_ack_observe_expected[SHA256_DIGEST_SIZE] = {
		0x00, 0x5a, 0xf9, 0xe7, 0x06, 0xc0, 0x0f, 0xd7,
		0xa2, 0x08, 0x08, 0xe9, 0xf1, 0xa1, 0xa1, 0x9c,
		0x50, 0xda, 0x24, 0x3c, 0x96, 0xcb, 0x23, 0x7e,
		0x44, 0x9b, 0x11, 0xbc, 0x12, 0x89, 0xd2, 0x94,
	};
	static const u8 use_status_expected[SHA256_DIGEST_SIZE] = {
		0x82, 0xc6, 0x6b, 0xa7, 0xe5, 0x81, 0x1d, 0x9f,
		0x4f, 0x83, 0x11, 0x27, 0xdc, 0x44, 0xfd, 0x7b,
		0x40, 0x18, 0xa4, 0xc8, 0x69, 0x1c, 0xbb, 0xb8,
		0x43, 0xbe, 0x9d, 0x78, 0x1d, 0xd8, 0x43, 0x8b,
	};
	static const u8 same_task_expected[SHA256_DIGEST_SIZE] = {
		0x2b, 0x86, 0x58, 0x52, 0x6b, 0x94, 0x6b, 0x6c,
		0x0f, 0x34, 0x06, 0x8c, 0xa1, 0xd2, 0xdc, 0xc9,
		0x16, 0xdd, 0xe1, 0x2d, 0x84, 0xc0, 0x74, 0x4e,
		0x21, 0x5e, 0x80, 0xf8, 0x30, 0x92, 0xed, 0x21,
	};
	static const u8 gpu_expected[SHA256_DIGEST_SIZE] = {
		0xed, 0x58, 0x99, 0xb5, 0xb8, 0xb8, 0xbc, 0x62,
		0xcc, 0x96, 0x79, 0xca, 0xf3, 0xb5, 0xa3, 0x0e,
		0x39, 0xde, 0x3e, 0x87, 0xba, 0x5b, 0x1f, 0xe4,
		0x46, 0xe8, 0x66, 0x27, 0xcf, 0x05, 0xa7, 0xb1,
	};
	static const u8 expected[SHA256_DIGEST_SIZE] = {
		0xa7, 0x5f, 0x19, 0x8f, 0xed, 0x3d, 0x60, 0xfc,
		0xf4, 0xdc, 0x89, 0x53, 0x26, 0xa8, 0xcc, 0x14,
		0xfa, 0x24, 0x26, 0x0f, 0x1f, 0xf9, 0x71, 0x90,
		0x48, 0xf1, 0xe0, 0x8e, 0xa1, 0x6f, 0xa1, 0xdf,
	};
	struct device *dev = sdev->base.dev;
	const struct firmware *blob;
	struct transfer_owner owner = {};
	u8 digest[SHA256_DIGEST_SIZE];
	const u8 *expected_digest = expected;
	bool launch = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_FIRST_PIXELS_RUN);
	int err;

	err = request_firmware_direct(&blob, launch ? TRANSFER_GPU_FIXTURE : TRANSFER_FIXTURE, dev);
	if (err)
		return err;
	err = -EINVAL;
	if (blob->size != TRANSFER_BLOB_BYTES)
		goto release;
	sha256(blob->data, blob->size, digest);
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_SLOT15_PROBE))
		expected_digest = slot_probe_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_TRIGGER_PROBE)) {
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(trigger_digests); i++)
			if (!memcmp(digest, trigger_digests[i], sizeof(digest)))
				break;
		if (i == ARRAY_SIZE(trigger_digests))
			goto release;
		expected_digest = trigger_digests[i];
	} else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_STOCK_FLOW))
		expected_digest = stock_flow_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_GPU_STOCK_FIELD))
		expected_digest = gpu_stock_field_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_REGION_READBACK))
		expected_digest = region_readback_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_NORMAL_KICK))
		expected_digest = normal_kick_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_CPU_START))
		expected_digest = cpu_start_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_EOT_ENTRY))
		expected_digest = eot_entry_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_GPU_LOADER))
		expected_digest = gpu_loader_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_GPU_SYS))
		expected_digest = gpu_sys_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_USE_ACK_OBSERVE))
		expected_digest = use_ack_observe_expected;
	else if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_USE_STATUS))
		expected_digest = use_status_expected;
	else if (launch)
		expected_digest = IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_RASTER_SAME_TASK) ?
				  same_task_expected : gpu_expected;
	if (memcmp(digest, expected_digest, sizeof(expected)))
		goto release;
	if (transfer_use_triangle(blob))
		dev_info(dev, "SGX531 triangle stage pinned transfer SHA256 %*phN\n",
			 SHA256_DIGEST_SIZE, digest);
	err = transfer_check_record(blob);
	if (err)
		goto release;
	owner.bytes = TRANSFER_BYTES + (transfer_client_probe(blob) ? TRANSFER_CLIENT_PAGES * SZ_4K : 0);
	if (transfer_client_cold(blob))
		owner.bytes += 4 * SZ_4K;
	if (transfer_client_fill(blob))
		owner.bytes += 2 * SZ_4K;
	owner.cpu = dma_alloc_coherent(dev, owner.bytes, &owner.dma, GFP_KERNEL);
	if (!owner.cpu) {
		err = -ENOMEM;
		goto release;
	}
	memset(owner.cpu, 0, owner.bytes);
	err = transfer_stage(&owner, blob);
	if (!err && launch)
		err = transfer_run_once(sdev, &owner, blob);
	else if (!err)
		dev_info(dev, "SGX531 16x16 transfer record and nine leaves staged; root unpublished\n");
	if (transfer_can_release(&owner))
		dma_free_coherent(dev, owner.bytes, owner.cpu, owner.dma);
	else {
		sdev->sgx531_retained_root = owner.cpu;
		sdev->sgx531_retained_dma = owner.dma;
		dev_info(dev, "SGX531 transfer root %pad retains DMA and power (result %d)\n",
			 &owner.dma, err);
		if (transfer_retained_create(dev, &owner, blob, err))
			return err;
	}
release:
	release_firmware(blob);
	return err;
}
