// SPDX-License-Identifier: GPL-2.0-only
/* Boot-matched PLUS_GSM firmware for MT8377. */
#include <crypto/sha2.h>
#include <drm/drm_drv.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_syncobj.h>
#include <uapi/drm/powervr_sgx_drm.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/dma-fence.h>
#include <linux/dma-resv.h>
#include <linux/firmware.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/moduleparam.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "pvrsgx_device.h"
#include "pvrsgx_hw.h"
#include "pvrsgx_transfer.h"

#define PLUS_CODE	0x0e400000
#define PLUS_DATA	0x0f000000
#define PLUS_PDS_BASE	0x0dc00000
#define PLUS_PIXEL_USE	0x0f400000
#define PLUS_VERTEX_USE	0x0fc00000
#define PLUS_BOOT	(PLUS_CODE + 0x1f280)
#define PLUS_EVENT	(PLUS_CODE + 0x1f300)

#define PLUS_TRANSFERS (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_FILL) || \
			IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_CLIENT_FILL))
#define PLUS_TA_ENQUEUE IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_TA_ENQUEUE)
#define PLUS_SCENE_RUN IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_SCENE_RUN)

enum plus_data {
	CCB = 0x0000, CCB_CTL = 0x2000, TA3D = 0x3000, HOST_CTL = 0x4000,
	KICKER = 0x5000, MISC = 0x6000, TRACE = 0x7000, HWPERF = 0xa000,
	TA_SIG = 0x11000, RASTER_SIG = 0x12000, HWCTX = 0x14000,
	CURSOR = 0x15000, FENCE = 0x16000, RING = 0x17000,
	DATA_SIZE = PLUS_TRANSFERS ? 0x28000 : PLUS_TA_ENQUEUE ? 0x18000 :
		    PLUS_SCENE_RUN ? FENCE + SZ_4K : 0x14000,
};

/* Directory, code/data page tables, empty reset root, code arena, data arena. */
#define PLUS_CODE_OFFSET (4 * SZ_4K)
#define PLUS_CODE_SIZE SZ_128K
#define PLUS_DATA_OFFSET (PLUS_CODE_OFFSET + PLUS_CODE_SIZE)
#define PLUS_FILL_OFFSET (PLUS_DATA_OFFSET + DATA_SIZE)
enum fill_page {
	GENERAL_PT, PARAM_PT, PDS_PT, PIXEL_PT, SPECIAL_PAGE, PDS_PAGE,
	USE_PAGE, USE_AUX_PAGE, FILL_PAGES
};
#define PLUS_SCENE_STAGE IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_SCENE_STAGE)
#define PLUS_SCENE_DEPENDENCY IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_SCENE_DEPENDENCY)
#define SCENE_PAGES	(PLUS_SCENE_RUN ? 1048 : 1034)
#define SCENE_TABLES	5
#define SCENE_CTX	0x0dd17000
#define SCENE_RING	0x0dd16000
#define SCENE_DEPENDENCIES	0x300
#define SCENE_TRIG_TA	BIT(4)
#define SCENE_SCRATCH	0x02000000
#define SCENE_DEST	0x02001000
#define SCENE_RETIRE	0x0dd19000
#define SCENE_REGION	0x0dd10000
#define SCENE_REGION_ALIAS	0x0dd11000
#define SCENE_RENDER_REGION	0x0dd14018
#define SCENE_PB_BASE	0x0e000000
#define SCENE_SPECIAL	0x0e3ed000
#define SCENE_TARGET	0x0dd15018
#define SCENE_GUARD	0xa5c3f17e
#define SCENE_TRIANGLE	0xff4c3218
#define SCENE_BACKGROUND 0xff713b26
#define PLUS_CLIENT_OFFSET (PLUS_FILL_OFFSET + PLUS_TRANSFERS * FILL_PAGES * SZ_4K + \
			    PLUS_SCENE_STAGE * (SCENE_PAGES + SCENE_TABLES) * SZ_4K)
#define PLUS_BYTES (PLUS_CLIENT_OFFSET + \
		    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_CLIENT_FILL) * SZ_8K)
#define FILL_DEST	0x02001000
#define FILL_SPECIAL	0x08805000
#define FILL_PDS	0x0dc06000
#define FILL_RING	(PLUS_DATA + RING)
#define FILL_CURSOR	(PLUS_DATA + CURSOR)
#define FILL_FENCE	(PLUS_DATA + FENCE)
#define EOT_MARKER_OFFSET 0x100
#define SCENE_BG_MARKER_OFFSET 0x110
#define BG_MARKER_VALUE 0x42475347
#define FILL_EOT_MARKER 0x454f5431
#define PLUS_EOT_MARKER IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_EOT_MARKER)
#define PLUS_REMAP IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_REMAP)
#define PLUS_IDLE IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_IDLE)
#define PLUS_OFF_ACK IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_OFF_ACK)
#define PLUS_CCB_BIF_FLUSH BIT(0)
#define PLUS_BIF_FAULT_REQ GENMASK(13, 0)
#define PLUS_PBE_END	BIT(18)
#define FILL_TOKEN	0x46504c53
#define FILL_SEED	0x5a5a5a5a
#define FILL_COLOR	0xff332211

struct plus_image { const char *name; u32 offset, size; };
static const struct plus_image plus_images[] = {
	{ "kernel", 0, 0x6230 }, { "ta", 0x8000, 0x5f20 }, { "spm", 0x10000, 0x5570 },
	{ "raster", 0x18000, 0x7280 }, { "pds_boot", 0x1f280, 24 },
	{ "pds_init2", 0x1f2a0, 56 }, { "pds_init3", 0x1f2e0, 24 },
	{ "pds_event", 0x1f300, 796 }, { "pds_loopback", 0x1f620, 104 },
};

static int plus_load(struct device *dev, void *cpu, u32 dma)
{
	static const u8 expected[SHA256_DIGEST_SIZE] = {
		0x56, 0xeb, 0x20, 0x05, 0xc1, 0x95, 0xcf, 0x6a,
		0x98, 0x60, 0x7a, 0xa8, 0xab, 0x27, 0x99, 0x84,
		0xd3, 0x0a, 0x53, 0xf1, 0x09, 0x40, 0x41, 0xd0,
		0xf4, 0xa4, 0x63, 0x6d, 0x55, 0x30, 0xf1, 0x66,
	};
	__le32 *root = cpu, *code_pt = cpu + SZ_4K, *data_pt = cpu + 2 * SZ_4K;
	u8 digest[SHA256_DIGEST_SIZE];
	struct sha256_ctx hash;
	int err;

	root[PLUS_CODE >> 22] = cpu_to_le32((dma + SZ_4K) | SGX_MMU_PDE_VALID);
	root[PLUS_DATA >> 22] = cpu_to_le32((dma + 2 * SZ_4K) | SGX_MMU_PDE_VALID);
	sha256_init(&hash);
	for (unsigned int i = 0; i < ARRAY_SIZE(plus_images); i++) {
		const struct plus_image *obj = &plus_images[i];
		const struct firmware *fw;
		char path[80];

		snprintf(path, sizeof(path), "powervr_sgx/sgx531-plus/%s.bin", obj->name);
		err = request_firmware_direct(&fw, path, dev);
		if (err)
			return dev_err_probe(dev, err, "SGX531 PLUS missing %s\n", path);
		if (fw->size != obj->size) {
			release_firmware(fw);
			return -EINVAL;
		}
		memcpy(cpu + PLUS_CODE_OFFSET + obj->offset, fw->data, fw->size);
		sha256_update(&hash, fw->data, fw->size);
		release_firmware(fw);
		for (unsigned int off = round_down(obj->offset, SZ_4K); off < obj->offset + obj->size; off += SZ_4K)
			code_pt[off / SZ_4K] = cpu_to_le32((dma + PLUS_CODE_OFFSET + off) |
							SGX_MMU_PTE_VALID | SGX_MMU_PTE_READONLY);
	}
	sha256_final(&hash, digest);
	if (memcmp(digest, expected, sizeof(digest)))
		return -EBADMSG;
	for (unsigned int off = 0; off < DATA_SIZE; off += SZ_4K)
		data_pt[off / SZ_4K] = cpu_to_le32((dma + PLUS_DATA_OFFSET + off) |
					      SGX_MMU_PTE_VALID | SGX_MMU_PTE_CACHECONSISTENT);
	dev_info(dev, "SGX531 PLUS nine relocated objects SHA256 %*phN\n", SHA256_DIGEST_SIZE, digest);
	return 0;
}

static void plus_controls(void *data, u32 dma)
{
	static const u32 ta_sig[] = { 6, 0, 772, 620, 624, 672, 676, 888 };
	static const u32 raster_sig[] = {
		17, 0, 1080, 1228, 1232, 1236, 1240, 2140, 2144, 2124, 2128, 2132, 2136,
		2148, 2152, 2156, 2160, 776, 780,
	};
	static const struct { u16 offset; u32 value; } words[] = {
		{ 0, PLUS_DATA + TA3D }, { 4, PLUS_DATA + HOST_CTL }, { 8, PLUS_DATA + CCB_CTL },
		{ 0x14, 2 }, { 0x7c, PLUS_DATA + TRACE }, { 0x84, 0x1120f },
		{ 0x94, PLUS_DATA + CCB }, { 0xdc, PLUS_DATA + HWPERF },
		{ 0xe0, PLUS_DATA + TA_SIG }, { 0xe4, PLUS_DATA + RASTER_SIG },
	};
	for (unsigned int i = 0; i < ARRAY_SIZE(words); i++)
		put_unaligned_le32(words[i].value, data + TA3D + words[i].offset);
	put_unaligned_le32(dma, data + TA3D + 0x98);
	/* Include the full PBE event mask and the transfer trace category. */
	if (PLUS_TRANSFERS)
		put_unaligned_le32(0x1120f | 0x21 | 0x40, data + TA3D + 0x84);
	if (PLUS_SCENE_RUN)
		put_unaligned_le32(0x1120f | 0x38, data + TA3D + 0x84);
	for (unsigned int i = 0; i < ARRAY_SIZE(ta_sig); i++)
		put_unaligned_le32(ta_sig[i], data + TA_SIG + i * 4);
	for (unsigned int i = 0; i < ARRAY_SIZE(raster_sig); i++)
		put_unaligned_le32(raster_sig[i], data + RASTER_SIG + i * 4);
	put_unaligned_le32(10, data + HOST_CTL + 0x14);
	put_unaligned_le32(260000, data + HOST_CTL + 0x18);
	put_unaligned_le32(101, data + HOST_CTL + 0x1c);
}

static int plus_boot(struct pvrsgx_device *sdev, void *data, u32 dma)
{
	static const struct { u16 offset; u32 value; } part2[] = {
		{ SGX_CR_EVENT_HOST_ENABLE, SGX_CR_EVENT_STATUS_SW_EVENT },
		{ SGX_CR_EVENT_HOST_ENABLE2, 0 }, { 0x013c, 0 }, { 0x0a7c, 0 }, { 0x0a80, 0 },
		{ 0x0a74, 0x00208200 }, { 0x04e8, 0x100 }, { 0x0a78, 0 },
		{ 0x0abc, 0x40 }, { 0x0804, 0xffff }, { 0x0a00, 0x0007c000 },
	};
	void __iomem *regs = sdev->regs;
	__le32 *host = data + HOST_CTL, *cc = data + CCB_CTL;
	u32 init, pds, rows;
	int err;

	for (unsigned int i = 0; i < ARRAY_SIZE(part2); i++)
		writel(part2[i].value, regs + part2[i].offset);
	for (unsigned int i = 0; i < 10; i++)
		writel(0x01000000 | ((PLUS_PIXEL_USE + i * SZ_512K) >> 8),
		       regs + SGX_CR_USE_CODE_BASE_0 + i * 4);
	for (unsigned int i = 0; i < 4; i++)
		writel((PLUS_VERTEX_USE + i * SZ_512K) >> 8, regs + 0x0a34 + i * 4);
	writel(0x03000000 | (PLUS_CODE >> 8), regs + 0x0a48);
	writel(PLUS_PDS_BASE, regs + SGX_CR_PDS_EXEC_BASE);
	writel(0x100, regs + 0x0b30);
	writel(PLUS_DATA + KICKER, regs + SGX_CR_EVENT_KICKER);
	writel(PLUS_BOOT - PLUS_PDS_BASE, regs + 0x0a68);
	writel(1, regs + 0x0a6c);
	writel(0x13c01, regs + 0x0a70);
	writel(0x2204f00f, regs + 0x0a58);
	if (readl(regs + 0x0a68) != PLUS_BOOT - PLUS_PDS_BASE ||
	    readl(regs + 0x0a6c) != 1 || readl(regs + 0x0a70) != 0x13c01 ||
	    readl(regs + SGX_CR_EVENT_KICKER) != PLUS_DATA + KICKER ||
	    readl(regs + SGX_CR_BIF_DIR_LIST_BASE0) != dma ||
	    readl(regs + 0x0a58) != 0x2204b00f || READ_ONCE(host[0]))
		return -EIO;
	WRITE_ONCE(host[0x34/4], cpu_to_le32((u32)ktime_to_us(ktime_get())));
	pvrsgx_sgx531_mfg_phase(sdev->base.dev, "before firmware KICK2");
	dma_wmb();
	dev_info(sdev->base.dev, "SGX531 PLUS KICK2 bootstrap PDS %#x\n", PLUS_BOOT);
	writel(1, regs + 0x0ac0);
	err = read_poll_timeout(le32_to_cpu, init, init & 1, 20, 100000, false, READ_ONCE(host[0]));
	dma_rmb();
	pds = readl(regs + 0x0a68);
	rows = readl(regs + 0x0a6c);
	dev_info(sdev->base.dev, "SGX531 PLUS init %#x event %#x rows %u cursors %u/%u result %d\n",
		 init, pds, rows, le32_to_cpu(READ_ONCE(cc[0])), le32_to_cpu(READ_ONCE(cc[1])), err);
	return err ?: (pds != PLUS_EVENT - PLUS_PDS_BASE || rows != 7 ||
		       READ_ONCE(cc[0]) || READ_ONCE(cc[1]) ? -EIO : 0);
}

/* The caller owns the idle queue and has staged any referenced data. */
static void plus_kick(struct pvrsgx_device *sdev, void *data, u32 slot,
		      u32 service, u32 cache_control, u32 payload)
{
	__le32 *ctl = data + CCB_CTL;
	__le32 *command = data + CCB + 32 * slot;

	memset(command, 0, 32);
	WRITE_ONCE(command[0], cpu_to_le32(service));
	WRITE_ONCE(command[1], cpu_to_le32(cache_control));
	WRITE_ONCE(command[3], cpu_to_le32(payload));
	dma_wmb();
	WRITE_ONCE(ctl[0], cpu_to_le32(slot + 1));
	put_unaligned_le32(slot + 1, data + KICKER);
	dma_wmb();
	writel(1, sdev->regs + SGX_CR_EVENT_KICK);
}

static int plus_info(struct pvrsgx_device *sdev, void *data)
{
	static const u32 reply[] = {
		0x00010100, 0x01160000, 0x00010812, 0x002049ab, 0x213, 0x00010100, 0x0036a01c,
	};
	__le32 *misc = data + MISC, *ctl = data + CCB_CTL;
	u32 ready;
	int err;

	WRITE_ONCE(misc[0], cpu_to_le32(2));
	plus_kick(sdev, data, 0, 947, 0, PLUS_DATA + MISC);
	err = read_poll_timeout(le32_to_cpu, ready, ready & 1, 20, 100000, false, READ_ONCE(misc[0]));
	dma_rmb();
	dev_info(sdev->base.dev, "SGX531 PLUS info flags %#x cursors %u/%u version %#x build %#x result %d\n",
		 ready, le32_to_cpu(READ_ONCE(ctl[0])), le32_to_cpu(READ_ONCE(ctl[1])),
		 le32_to_cpu(READ_ONCE(misc[3])), le32_to_cpu(READ_ONCE(misc[4])), err);
	if (err || ready != 3 || le32_to_cpu(READ_ONCE(ctl[1])) != 1)
		return err ?: -EIO;
	for (unsigned int i = 0; i < ARRAY_SIZE(reply); i++)
		if (le32_to_cpu(READ_ONCE(misc[i + 1])) != reply[i])
			return -EIO;
	return 0;
}

struct plus_scene_stage {
	__le32 *context;
	__le32 *ready;
	__le32 *retire;
	const __le32 *dest;
	const __le32 *region;
	const __le32 *pb_sample[2];
	const __le32 *scratch;
	const __le32 *target;
	const __le32 *special;
};

static int plus_stage_scene(struct device *dev, void *cpu, u32 dma,
			    struct plus_scene_stage *stage)
{
	static const u8 expected[SHA256_DIGEST_SIZE] = {
		0x64, 0xac, 0xd4, 0x3d, 0x97, 0xf4, 0xae, 0x77,
		0x93, 0xfb, 0x63, 0xa4, 0xd7, 0xcb, 0x91, 0x3a,
		0x01, 0x55, 0x99, 0x48, 0x9a, 0xc4, 0x4c, 0x14,
		0xdb, 0x17, 0x55, 0x08, 0x01, 0x7f, 0x91, 0x10,
	};
	static const u8 launch_digest[SHA256_DIGEST_SIZE] = {
		0x27, 0x96, 0x4a, 0x32, 0x74, 0xca, 0xef, 0x83,
		0xc9, 0xa3, 0xab, 0x4b, 0xd5, 0xd3, 0x5e, 0x4b,
		0x13, 0x35, 0x46, 0x61, 0x5f, 0x00, 0x21, 0x01,
		0x26, 0x51, 0xd9, 0xee, 0x98, 0xcd, 0x22, 0x04,
	};
	const char *path = PLUS_SCENE_RUN ? "powervr_sgx/sgx531-plus-scene-launch-bggeom.bin" :
					  "powervr_sgx/sgx531-plus-scene-stage.bin";
	const struct firmware *fw;
	const u8 *record;
	__le32 *root = cpu, *table = NULL;
	__le32 *region_pte = NULL, *alias_pte = NULL, *render_region = NULL;
	u32 page_offset = PLUS_FILL_OFFSET + SCENE_TABLES * SZ_4K;
	u32 previous_va = 0, tables = 0;
	u8 digest[SHA256_DIGEST_SIZE];
	int err;

	err = request_firmware_direct(&fw, path, dev);
	if (err)
		return err;
	err = -EBADMSG;
	if (fw->size != SCENE_PAGES * (8 + SZ_4K))
		goto out;
	sha256(fw->data, fw->size, digest);
	if (memcmp(digest, PLUS_SCENE_RUN ? launch_digest : expected, sizeof(digest)))
		goto out;

	record = fw->data;
	for (u32 i = 0; i < SCENE_PAGES; i++, record += 8 + SZ_4K) {
		u32 va = get_unaligned_le32(record);
		u32 attr = get_unaligned_le32(record + 4);
		u32 directory = va >> 22;
		u32 offset = page_offset + i * SZ_4K;
		void *page = cpu + offset;

		if (va <= previous_va || !IS_ALIGNED(va, SZ_4K) ||
		    (attr != 1 && attr != 5 && attr != 9 && attr != 0xd))
			goto out;
		if (!table || directory != previous_va >> 22) {
			u32 table_offset = PLUS_FILL_OFFSET + tables * SZ_4K;

			if (tables == SCENE_TABLES || root[directory])
				goto out;
			table = cpu + table_offset;
			root[directory] = cpu_to_le32((dma + table_offset) | SGX_MMU_PDE_VALID);
			tables++;
		}
		memcpy(page, record + 8, SZ_4K);
		table[(va >> 12) & 1023] = cpu_to_le32((dma + offset) | attr);
		if (va == SCENE_CTX)
			stage->context = page;
		if (va == SCENE_RING)
			stage->ready = page + 0x50;
		if (va == SCENE_RETIRE)
			stage->retire = page;
		if (va == SCENE_DEST)
			stage->dest = page;
		if (va == SCENE_REGION) {
			stage->region = page;
			region_pte = &table[(va >> 12) & 1023];
			alias_pte = region_pte + 1;
		}
		if (va == round_down(SCENE_RENDER_REGION, SZ_4K))
			render_region = page + offset_in_page(SCENE_RENDER_REGION);
		if (va >= SCENE_PB_BASE && va < SCENE_PB_BASE + 2 * SZ_4K)
			stage->pb_sample[(va - SCENE_PB_BASE) / SZ_4K] = page;
		if (va == SCENE_SCRATCH)
			stage->scratch = page;
		if (va == SCENE_SPECIAL)
			stage->special = page;
		if (va == round_down(SCENE_TARGET, SZ_4K))
			stage->target = page + offset_in_page(SCENE_TARGET);
		previous_va = va;
	}
	if (tables != SCENE_TABLES || !stage->context || !stage->ready ||
	    (*stage->ready & cpu_to_le32(1)))
		goto out;
	if (PLUS_SCENE_RUN && (!stage->retire || !stage->dest || !stage->region ||
			       !stage->scratch || !stage->target || !stage->special ||
			       !stage->pb_sample[0] || !stage->pb_sample[1]))
		goto out;
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_SCENE_REGION_ALIAS)) {
		if (!alias_pte || *alias_pte || !render_region ||
		    *render_region != cpu_to_le32(SCENE_REGION))
			goto out;
		*alias_pte = *region_pte;
		*render_region = cpu_to_le32(SCENE_REGION_ALIAS);
		dev_info(dev, "SGX531 PLUS scene ISP region alias %#x to %#x\n",
			 SCENE_REGION_ALIAS, SCENE_REGION);
	}
	stage->context[0x08 / 4] = cpu_to_le32(dma);
	dev_info(dev, "SGX531 PLUS staged %u indexed scene pages in %u tables\n",
		 SCENE_PAGES, tables);
	err = 0;
out:
	release_firmware(fw);
	return err;
}

static int plus_ta_enqueue(struct pvrsgx_device *sdev, void *data, u32 dir0,
			   const struct plus_scene_stage *stage)
{
	__le32 *ctx = data + HWCTX;
	__le32 *ctl = data + CCB_CTL;
	__le32 *ready = data + RING + 0x50;
	u32 outstanding, consumer, scene_ready, status2 = 0;
	__le32 *deps = NULL;
	int err;

	/* The fresh cursor selects command offset zero. */
	if (PLUS_SCENE_STAGE) {
		ctx = stage->context;
		ready = stage->ready;
	} else {
		ctx[0x08 / 4] = cpu_to_le32(dir0);
		ctx[0x0c / 4] = cpu_to_le32(PLUS_DATA + RING);
		ctx[0x10 / 4] = cpu_to_le32(PLUS_DATA + CURSOR);
	}
	if (PLUS_SCENE_DEPENDENCY) {
		__le32 *command = ready - 0x50 / 4;

		if (readl(sdev->regs + SGX_CR_EVENT_STATUS2) & SCENE_TRIG_TA)
			return -EIO;
		deps = command + SCENE_DEPENDENCIES / 4;
		deps[0] = cpu_to_le32(0x531d0000);
		deps[1] = cpu_to_le32(0x531d0001);
		command[0x58 / 4] = cpu_to_le32(0x531d0002);
		command[0x5c / 4] = cpu_to_le32(SCENE_RING + SCENE_DEPENDENCIES);
		command[0x60 / 4] = deps[1];
		command[0x64 / 4] = cpu_to_le32(SCENE_RING + SCENE_DEPENDENCIES + 4);
		WRITE_ONCE(*ready, cpu_to_le32(1));
	}
	plus_kick(sdev, data, 1, 420, 0, PLUS_SCENE_STAGE ? SCENE_CTX : PLUS_DATA + HWCTX);
	err = read_poll_timeout(le32_to_cpu, outstanding, outstanding != 0,
				20, 100000, false, READ_ONCE(ctx[0x14 / 4]));
	dma_rmb();
	consumer = le32_to_cpu(READ_ONCE(ctl[1]));
	scene_ready = le32_to_cpu(READ_ONCE(*ready));
	dev_info(sdev->base.dev,
		 "SGX531 PLUS TA enqueue consumer %u outstanding %u ready %#x wait %d\n",
		 consumer, outstanding, scene_ready, err);
	if (err)
		return err;
	if (consumer != 2 || outstanding != 1 || scene_ready != PLUS_SCENE_DEPENDENCY)
		return -EIO;
	if (PLUS_SCENE_DEPENDENCY) {
		err = read_poll_timeout(readl, status2, status2 & SCENE_TRIG_TA,
					20, 10000, false, sdev->regs + SGX_CR_EVENT_STATUS2);
		dma_rmb();
		outstanding = le32_to_cpu(READ_ONCE(ctx[0x14 / 4]));
		dev_info(sdev->base.dev, "SGX531 PLUS dependency control events2 %#x outstanding %u\n",
			 status2, outstanding);
		if (err != -ETIMEDOUT || outstanding != 1 ||
		    READ_ONCE(deps[0]) != cpu_to_le32(0x531d0000) ||
		    READ_ONCE(deps[1]) != cpu_to_le32(0x531d0001))
			return -EIO;
	}
	return 0;
}

static void *fill_page(void *cpu, enum fill_page page)
{
	return cpu + PLUS_FILL_OFFSET + page * SZ_4K;
}

/* The caller owns the DMA page and serializes page-table changes. */
static int plus_map_fill_page(void *cpu, u32 arena, enum fill_page table,
			      u32 va, dma_addr_t page_dma, u32 attr)
{
	__le32 *root = cpu;
	__le32 *pt = fill_page(cpu, table);
	u32 pde = (arena + table * SZ_4K) | SGX_MMU_PDE_VALID;
	unsigned int dir = va >> 22;
	unsigned int leaf = (va >> 12) & 1023;

	if (!IS_ALIGNED(va, SZ_4K) || !IS_ALIGNED(page_dma, SZ_4K) ||
	    upper_32_bits(page_dma))
		return -EINVAL;
	if ((root[dir] && root[dir] != cpu_to_le32(pde)) || pt[leaf])
		return -EINVAL;

	if (!root[dir])
		root[dir] = cpu_to_le32(pde);
	WRITE_ONCE(pt[leaf], cpu_to_le32(lower_32_bits(page_dma) | attr));
	return 0;
}

/* Stage both private outputs before publishing the root. */
static int plus_fill_outputs(void *cpu, u32 dma, dma_addr_t dest_a, dma_addr_t dest_b)
{
	u32 arena = dma + PLUS_FILL_OFFSET;
	int err;

	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_CLIENT_FILL)) {
		memset(cpu + PLUS_CLIENT_OFFSET, 0x5a, SZ_4K);
		memset(cpu + PLUS_CLIENT_OFFSET + SZ_4K, 0xc3, SZ_4K);
		dest_a = dma + PLUS_CLIENT_OFFSET;
		dest_b = dest_a + SZ_4K;
	}

	err = plus_map_fill_page(cpu, arena, GENERAL_PT, FILL_DEST, dest_a, SGX_MMU_PTE_VALID);
	if (err || IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_LIVE_LEAF))
		return err;

	return plus_map_fill_page(cpu, arena, GENERAL_PT, FILL_DEST + SZ_4K, dest_b,
				  SGX_MMU_PTE_VALID);
}

static int plus_fill_stage(struct device *dev, void *cpu, u32 dma,
			   dma_addr_t dest_a, dma_addr_t dest_b)
{
	static const struct {
		u32 va;
		enum fill_page pt, page;
		u32 attr;
	} maps[] = {
		{ FILL_SPECIAL, PARAM_PT, SPECIAL_PAGE, 0x0d },
		{ FILL_PDS, PDS_PT, PDS_PAGE, 0x0d },
		{ PLUS_PIXEL_USE, PIXEL_PT, USE_PAGE, 0x0d },
		{ PLUS_PIXEL_USE + SZ_4K, PIXEL_PT, USE_AUX_PAGE, 0x01 },
	};
	static const struct {
		const char *name;
		enum fill_page page;
		u32 len;
	} assets[] = {
		{ "record", FILL_PAGES, 64 }, { "record_b", FILL_PAGES, 64 },
		{ "special", SPECIAL_PAGE, SZ_4K },
		{ "pds", PDS_PAGE, SZ_4K }, { "use", USE_PAGE, SZ_4K },
		{ "use_aux", USE_AUX_PAGE, SZ_4K },
	};
	static const u8 expected[32] = {
		0x6d, 0x9c, 0xe4, 0x89, 0x35, 0x23, 0x5a, 0x24,
		0x53, 0x70, 0x3c, 0x1b, 0x79, 0x94, 0xac, 0xc9,
		0xb9, 0x87, 0x1e, 0xde, 0xa0, 0x33, 0xc2, 0xc5,
		0xac, 0x19, 0x3e, 0xe5, 0xbc, 0x68, 0xf7, 0x07,
	};
	static const u8 eot_expected[32] = {
		0x9c, 0xd0, 0x8e, 0xb1, 0x30, 0xc6, 0x54, 0x41,
		0xf8, 0x70, 0x41, 0x35, 0x2b, 0xa7, 0xdb, 0xff,
		0x9b, 0x23, 0x18, 0xfb, 0xbb, 0xe9, 0xa1, 0x82,
		0xaf, 0x0a, 0x6c, 0x0c, 0xf2, 0x61, 0x18, 0x65,
	};
	u32 arena = dma + PLUS_FILL_OFFSET;
	u8 digest[SHA256_DIGEST_SIZE];
	struct sha256_ctx hash;
	void *cmd = cpu + PLUS_DATA_OFFSET + RING;
	void *ctx = cpu + PLUS_DATA_OFFSET + HWCTX;
	int err;

	sha256_init(&hash);
	for (unsigned int i = 0; i < ARRAY_SIZE(assets); i++) {
		const struct firmware *fw;
		char path[80];

		snprintf(path, sizeof(path), "powervr_sgx/sgx531-plus-fill/%s%s.bin", assets[i].name,
			 PLUS_EOT_MARKER && (assets[i].page == PDS_PAGE || assets[i].page == USE_PAGE) ?
			 "-markers" : "");
		err = request_firmware_direct(&fw, path, dev);
		if (err)
			return err;
		if (fw->size != assets[i].len) {
			release_firmware(fw);
			return -EINVAL;
		}
		memcpy(assets[i].page == FILL_PAGES ? cmd + i * 0x1c0 : fill_page(cpu, assets[i].page),
		       fw->data, fw->size);
		sha256_update(&hash, fw->data, fw->size);
		release_firmware(fw);
	}
	sha256_final(&hash, digest);
	if (memcmp(digest, PLUS_EOT_MARKER ? eot_expected : expected, sizeof(digest)))
		return -EBADMSG;
	for (unsigned int i = 0; i < ARRAY_SIZE(maps); i++) {
		err = plus_map_fill_page(cpu, arena, maps[i].pt, maps[i].va,
					 arena + maps[i].page * SZ_4K, maps[i].attr);
		if (err)
			return err;
	}
	err = plus_fill_outputs(cpu, dma, dest_a, dest_b);
	if (err)
		return err;
	put_unaligned_le32(1, ctx);
	put_unaligned_le32(1, ctx + 4);
	put_unaligned_le32(dma, ctx + 8);
	put_unaligned_le32(FILL_RING, ctx + 12);
	put_unaligned_le32(FILL_CURSOR, ctx + 16);
	if (PLUS_REMAP)
		memcpy(cmd + 2 * 0x1c0, cmd, 0x1c0);
	for (unsigned int i = 0; i < 2 + PLUS_REMAP; i++, cmd += 0x1c0) {
		void *fence = cpu + PLUS_DATA_OFFSET + FENCE + 16 * i;

		put_unaligned_le32(0x1c0, cmd + 0x70);
		put_unaligned_le32(1, cmd + 0x178);
		put_unaligned_le32(FILL_FENCE + 16 * i + 4, cmd + 0x17c);
		put_unaligned_le32(FILL_TOKEN + i, cmd + 0x180);
		put_unaligned_le32(0x01800000, cmd + 0x1a0);
		put_unaligned_le32(0xd634159f, fence);
		put_unaligned_le32(0xc2be8361, fence + 8);
	}
	dev_info(dev, "SGX531 PLUS fill assets SHA256 %*phN\n", SHA256_DIGEST_SIZE, digest);
	return 0;
}

static void plus_pixels_remove(void *directory)
{
	debugfs_remove(directory);
}

static void plus_color_report(struct device *dev, unsigned int job, const __le32 *pixels)
{
	u32 bits_and = ~0U, bits_or = 0;

	for (unsigned int i = 0; i < 256; i++) {
		u32 v = le32_to_cpu(READ_ONCE(pixels[i]));

		bits_and &= v;
		bits_or |= v;
	}
	dev_info(dev, "SGX531 PLUS job %u raw first %#x middle %#x last %#x and %#x or %#x\n",
		 job, le32_to_cpu(READ_ONCE(pixels[0])), le32_to_cpu(READ_ONCE(pixels[128])),
		 le32_to_cpu(READ_ONCE(pixels[255])), bits_and, bits_or);
	for (unsigned int c = 0; c < 4; c++) {
		u16 histogram[256] = {};
		unsigned int peak = 0, distinct = 0;

		for (unsigned int i = 0; i < 256; i++)
			histogram[(le32_to_cpu(READ_ONCE(pixels[i])) >> (8 * c)) & 255]++;
		for (unsigned int i = 0; i < ARRAY_SIZE(histogram); i++) {
			distinct += histogram[i] != 0;
			if (histogram[i] > histogram[peak])
				peak = i;
		}
		dev_info(dev, "SGX531 PLUS job %u channel %c distinct %u peak %#x count %u\n",
			 job, "RGBA"[c], distinct, peak, histogram[peak]);
	}
	for (unsigned int y = 0; y < 16; y++)
		dev_info(dev, "SGX531 PLUS job %u row %u %64phN\n", job, y, &pixels[16 * y]);
}

/*
 * A firmware cursor can also move on a recovery path. Keep the clock and
 * the DMA mappings even after a verified render. An ambiguous job must
 * never become an idle sample or permit a second dispatch.
 */
static int plus_render_ready(struct pvrsgx_device *sdev)
{
	lockdep_assert_held(&sdev->clk_lock);

	if (!sdev->clks_enabled || sdev->sgx531_unconfirmed ||
	    (readl(sdev->regs + SGX_CR_EVENT_STATUS) & PLUS_PBE_END))
		return -EBUSY;
	if ((readl(sdev->regs + SGX_CR_BIF_INT_STAT) & PLUS_BIF_FAULT_REQ) ||
	    readl(sdev->regs + SGX_CR_BIF_FAULT))
		return -EIO;

	return 0;
}

static void plus_render_confirm(struct pvrsgx_device *sdev, u64 start, u64 end)
{
	lockdep_assert_held(&sdev->clk_lock);
	sgx_load_account(&sdev->sgx531_load, start, end);
	sdev->sgx531_unconfirmed = false;
}

static bool plus_scene_completed(struct pvrsgx_device *sdev,
				 const struct plus_scene_stage *stage,
				 u32 *events, u32 *events2,
				 u32 *first_bif, u32 *first_fault)
{
	*events |= readl(sdev->regs + SGX_CR_EVENT_STATUS);
	*events2 |= readl(sdev->regs + SGX_CR_EVENT_STATUS2);
	if (!(*first_bif & PLUS_BIF_FAULT_REQ)) {
		*first_bif = readl(sdev->regs + SGX_CR_BIF_INT_STAT);
		if (*first_bif & PLUS_BIF_FAULT_REQ)
			*first_fault = readl(sdev->regs + SGX_CR_BIF_FAULT);
	}
	return READ_ONCE(stage->retire[1]) == cpu_to_le32(1) &&
	       READ_ONCE(stage->retire[5]) == 0;
}

static void plus_scene_report(struct pvrsgx_device *sdev,
			      const struct plus_scene_stage *stage,
			      const __le32 *trace, u32 trace_before,
			      unsigned int region_changes)
{
	struct device *dev = sdev->base.dev;
	u32 trace_after = le32_to_cpu(READ_ONCE(trace[1])) & 511;
	u32 count = (trace_after - trace_before) & 511;

	dev_info(dev, "SGX531 PLUS scene snapshot outstanding %u target render/status %#x/%#x PB link %#x VDM %#x TE %#x markers %#x/%#x/%#x region changed %u\n",
		 le32_to_cpu(READ_ONCE(stage->context[0x14 / 4])),
		 le32_to_cpu(READ_ONCE(stage->target[0x04 / 4])),
		 le32_to_cpu(READ_ONCE(stage->target[0x44 / 4])),
		 readl(sdev->regs + 0x0618), readl(sdev->regs + 0x0238),
		 readl(sdev->regs + 0x0218),
		 le32_to_cpu(READ_ONCE(stage->scratch[11])),
		 le32_to_cpu(READ_ONCE(stage->scratch[8])),
		 le32_to_cpu(READ_ONCE(stage->scratch[5])), region_changes);
	dev_info(dev, "SGX531 PLUS scene ISP Special Objects selector %#x control %#x PDS base %#x header %#x/%#x/%#x\n",
		 readl(sdev->regs + 0x04c4), readl(sdev->regs + 0x04bc),
		 readl(sdev->regs + SGX_CR_PDS_EXEC_BASE),
		 le32_to_cpu(READ_ONCE(stage->special[0])),
		 le32_to_cpu(READ_ONCE(stage->special[1])),
		 le32_to_cpu(READ_ONCE(stage->special[2])));
	dev_info(dev, "SGX531 PLUS scene trace cursors %u/%u\n", trace_before, trace_after);
	for (u32 i = count > 32 ? count - 32 : 0; i < count; i++) {
		u32 slot = (trace_before + i) & 511;

		dev_info(dev, "SGX531 PLUS scene trace slot %u tag %#x detail %#x\n",
			 slot, le32_to_cpu(READ_ONCE(trace[2 + 4 * slot])),
			 le32_to_cpu(READ_ONCE(trace[3 + 4 * slot])));
	}
}

static int plus_scene_run(struct pvrsgx_device *sdev, void *data,
			  const struct plus_scene_stage *stage)
{
	struct device *dev = sdev->base.dev;
	__le32 *ctl = data + CCB_CTL;
	const __le32 *trace = data + TRACE;
	const __le32 *eot = data + FENCE + EOT_MARKER_OFFSET;
	const __le32 *background = data + FENCE + SCENE_BG_MARKER_OFFSET;
	u32 trace_before;
	u32 events = 0, events2 = 0, consumer, bif, fault;
	u32 first_bif = 0, first_fault = 0;
	unsigned int region_changes = 0, matched = 0, guard_changes = 0;
	bool complete, retirement_guards;
	u64 start, end;
	int err;

	guard(mutex)(&sdev->clk_lock);
	err = plus_render_ready(sdev);
	if (err)
		return err;
	if (READ_ONCE(*stage->ready) || READ_ONCE(stage->retire[1]) ||
	    READ_ONCE(stage->retire[5]) != cpu_to_le32(1) ||
	    eot[0] != cpu_to_le32(SCENE_GUARD) || eot[1] ||
	    eot[2] != cpu_to_le32(SCENE_GUARD))
		return -EIO;
	trace_before = le32_to_cpu(READ_ONCE(trace[1])) & 511;
	bif = readl(sdev->regs + SGX_CR_BIF_INT_STAT);
	dev_info(dev, "SGX531 PLUS scene pre-kick BIF %#x/%#x\n",
		 bif, readl(sdev->regs + SGX_CR_BIF_FAULT));
	if (bif & PLUS_BIF_FAULT_REQ)
		return -EIO;
	sdev->sgx531_unconfirmed = true;
	start = ktime_get_ns();
	WRITE_ONCE(*stage->ready, cpu_to_le32(1));
	plus_kick(sdev, data, 1, 420, 0, SCENE_CTX);
	err = read_poll_timeout(plus_scene_completed, complete, complete, 20, 100000,
				false, sdev, stage, &events, &events2, &first_bif, &first_fault);
	end = ktime_get_ns();
	events |= readl(sdev->regs + SGX_CR_EVENT_STATUS);
	dma_rmb();
	consumer = le32_to_cpu(READ_ONCE(ctl[1]));
	bif = readl(sdev->regs + SGX_CR_BIF_INT_STAT);
	fault = readl(sdev->regs + SGX_CR_BIF_FAULT);
	dev_info(dev, "SGX531 PLUS scene ISP region %#x first sampled BIF %#x/%#x\n",
		 readl(sdev->regs + 0x0408), first_bif, first_fault);
	dev_info(dev, "SGX531 PLUS scene consumer %u retirement %#x/%#x events %#x/%#x BIF %#x/%#x wait %d\n",
		 consumer, le32_to_cpu(READ_ONCE(stage->retire[1])),
		 le32_to_cpu(READ_ONCE(stage->retire[5])), events, events2, bif, fault, err);
	dev_info(dev, "SGX531 PLUS scene EOT marker %#x guards intact %u\n",
		 le32_to_cpu(READ_ONCE(eot[1])),
		 READ_ONCE(eot[0]) == cpu_to_le32(SCENE_GUARD) &&
		 READ_ONCE(eot[2]) == cpu_to_le32(SCENE_GUARD));
	dev_info(dev, "SGX531 PLUS scene background marker %#x guards intact %u\n",
		 le32_to_cpu(READ_ONCE(background[1])),
		 READ_ONCE(background[0]) == cpu_to_le32(SCENE_GUARD) &&
		 READ_ONCE(background[2]) == cpu_to_le32(SCENE_GUARD));
	for (unsigned int i = 0; i < 768 / sizeof(__le32); i++)
		region_changes += READ_ONCE(stage->region[i]) != 0;
	if (err) {
		unsigned int pixels_changed = 0;

		/* The raster may still own the destination. Sample it without writing. */
		for (unsigned int i = 16; i < 16 + 256; i++)
			pixels_changed += READ_ONCE(stage->dest[i]) !=
					  cpu_to_le32(SCENE_BACKGROUND);
		dev_info(dev, "SGX531 PLUS scene timeout sample changed %u pixels\n",
			 pixels_changed);
		dev_info(dev, "SGX531 PLUS scene timeout region TA %#x ISP %#x alternate %#x gate %#x\n",
			 readl(sdev->regs + 0x021c), readl(sdev->regs + 0x0408),
			 readl(sdev->regs + 0x050c), readl(sdev->regs + 0x063c));
		dev_info(dev, "SGX531 PLUS scene timeout request base TA %#x 3D %#x\n",
			 readl(sdev->regs + 0x0c90), readl(sdev->regs + 0x0cac));
		dev_info(dev, "SGX531 PLUS scene timeout ISP activity %#x/%#x pixel event %#x/%#x/%#x\n",
			 readl(sdev->regs + 0x04d4), readl(sdev->regs + 0x04d8),
			 readl(sdev->regs + 0x0a5c), readl(sdev->regs + 0x0a60),
			 readl(sdev->regs + 0x0a64));
		dev_info(dev, "SGX531 PLUS scene timeout PDS control %#x ZLS control %#x\n",
			 readl(sdev->regs + 0x0a74), readl(sdev->regs + 0x0480));
		for (unsigned int i = 0, logged = 0;
		     i < 768 / sizeof(__le32) && logged < 8; i++) {
			u32 word = le32_to_cpu(READ_ONCE(stage->region[i]));

			if (!word)
				continue;
			dev_info(dev, "SGX531 PLUS scene timeout region word %u %#x\n",
				 i, word);
			logged++;
		}
		for (unsigned int p = 0; p < ARRAY_SIZE(stage->pb_sample); p++) {
			unsigned int nonzero = 0;
			__le32 prefix[16];

			for (unsigned int i = 0; i < ARRAY_SIZE(prefix); i++)
				prefix[i] = READ_ONCE(stage->pb_sample[p][i]);
			for (unsigned int i = 0; i < SZ_4K / sizeof(__le32); i++)
				nonzero += READ_ONCE(stage->pb_sample[p][i]) != 0;
			dev_info(dev, "SGX531 PLUS scene timeout PB page %#x nonzero %u prefix %64phN\n",
				 SCENE_PB_BASE + p * SZ_4K, nonzero, prefix);
		}
		plus_scene_report(sdev, stage, trace, trace_before, region_changes);
		return err;
	}

	retirement_guards = READ_ONCE(stage->retire[0]) == cpu_to_le32(SCENE_GUARD) &&
			    READ_ONCE(stage->retire[2]) == cpu_to_le32(SCENE_GUARD) &&
			    READ_ONCE(stage->retire[4]) == cpu_to_le32(SCENE_GUARD) &&
			    READ_ONCE(stage->retire[6]) == cpu_to_le32(SCENE_GUARD) &&
			    READ_ONCE(eot[0]) == cpu_to_le32(SCENE_GUARD) &&
			    READ_ONCE(eot[2]) == cpu_to_le32(SCENE_GUARD) &&
			    READ_ONCE(background[0]) == cpu_to_le32(SCENE_GUARD) &&
			    READ_ONCE(background[2]) == cpu_to_le32(SCENE_GUARD);
	for (unsigned int i = 0; i < SZ_4K / sizeof(__le32); i++) {
		u32 word = le32_to_cpu(READ_ONCE(stage->dest[i]));

		if (i >= 16 && i < 16 + 256) {
			unsigned int pixel = i - 16;
			u32 expected = pixel / 16 + pixel % 16 < 15 ?
				       SCENE_TRIANGLE : SCENE_BACKGROUND;

			matched += word == expected;
		} else {
			guard_changes += word != FILL_SEED;
		}
	}
	dev_info(dev, "SGX531 PLUS indexed scene region changed %u pixels matched %u destination guards changed %u retirement guards %u\n",
		 region_changes, matched, guard_changes, retirement_guards);
	plus_color_report(dev, 0, &stage->dest[16]);
	if (!(events & PLUS_PBE_END) || consumer != 2 ||
	    ((bif | first_bif) & PLUS_BIF_FAULT_REQ) || fault ||
	    !region_changes || matched != 256 ||
	    guard_changes || !retirement_guards) {
		plus_scene_report(sdev, stage, trace, trace_before, region_changes);
		return -EIO;
	}
	plus_render_confirm(sdev, start, end);
	return 0;
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_CLIENT_FILL)
static bool sgx531_test_timeout;
module_param_named(sgx531_test_timeout, sgx531_test_timeout, bool, 0400);
MODULE_PARM_DESC(sgx531_test_timeout, "Exercise SGX531 timeout by ignoring the first fill receipt");
#else
static const bool sgx531_test_timeout;
#endif

struct plus_transfer_receipt {
	u32 token;
	u32 ring_read;
	u32 ccb_read;
	u32 bif;
	bool pbe_seen;
};

static bool plus_transfer_done(struct pvrsgx_device *sdev, const __le32 *status,
			       const __le32 *ring_read, const __le32 *ccb_read,
			       u32 token, u32 end, u32 next,
			       struct plus_transfer_receipt *receipt)
{
	/* The firmware services events independently, so a poll can miss PBE. */
	receipt->pbe_seen |= !!(readl(sdev->regs + SGX_CR_EVENT_STATUS) & PLUS_PBE_END);
	receipt->bif |= readl(sdev->regs + SGX_CR_BIF_INT_STAT) & PLUS_BIF_FAULT_REQ;
	receipt->token = le32_to_cpu(READ_ONCE(*status));
	receipt->ring_read = le32_to_cpu(READ_ONCE(*ring_read));
	receipt->ccb_read = le32_to_cpu(READ_ONCE(*ccb_read));
	return receipt->token == token && receipt->ring_read == end &&
	       receipt->ccb_read == next;
}

static int plus_fill_one(struct pvrsgx_device *sdev, void *cpu, __le32 *dest,
			 unsigned int job, unsigned int slot, __le32 *snapshot)
{
	struct device *dev = sdev->base.dev;
	__le32 *ctl = cpu + PLUS_DATA_OFFSET + CCB_CTL;
	__le32 *cursor = cpu + PLUS_DATA_OFFSET + CURSOR, *fence = cpu + PLUS_DATA_OFFSET + FENCE + 16 * job;
	u32 seed = job == 1 ? 0xc3c3c3c3 : FILL_SEED;
	u32 color = job == 1 ? 0xe253a72c : FILL_COLOR;
	u32 end = (job + 1) * 0x1c0;
	__le32 *trace = cpu + PLUS_DATA_OFFSET + TRACE;
	__le32 *marker = cpu + PLUS_DATA_OFFSET + FENCE + EOT_MARKER_OFFSET;
	__le32 *fragment = cpu + PLUS_DATA_OFFSET + FENCE + SCENE_BG_MARKER_OFFSET;
	struct plus_transfer_receipt receipt = {};
	u32 before, after, event_before, event_after, fault;
	u32 changed = 0, matching = 0, damaged = 0;
	u64 start, done;
	bool completed;
	int err;
	bool pbe = false, ordinary = false, status = false, dummy = false;

	guard(mutex)(&sdev->clk_lock);
	err = plus_render_ready(sdev);
	if (err)
		return err;
	event_before = readl(sdev->regs + SGX_CR_EVENT_STATUS);
	if (le32_to_cpu(READ_ONCE(ctl[0])) != slot || le32_to_cpu(READ_ONCE(ctl[1])) != slot ||
	    le32_to_cpu(READ_ONCE(cursor[0])) != 0x1c0 * job ||
	    le32_to_cpu(READ_ONCE(cursor[1])) != 0x1c0 * job || READ_ONCE(fence[1]) ||
	    (event_before & PLUS_PBE_END))
		return -EBUSY;
	before = le32_to_cpu(READ_ONCE(trace[1])) & 511;
	if (PLUS_EOT_MARKER && !job) {
		WRITE_ONCE(marker[0], cpu_to_le32(SCENE_GUARD));
		WRITE_ONCE(marker[1], 0);
		WRITE_ONCE(marker[2], cpu_to_le32(SCENE_GUARD));
		WRITE_ONCE(fragment[0], cpu_to_le32(SCENE_GUARD));
		WRITE_ONCE(fragment[1], 0);
		WRITE_ONCE(fragment[2], cpu_to_le32(SCENE_GUARD));
	}
	dev_info(dev, "SGX531 PLUS submitting 16x16 mode-3 job %u color %#x seed %#x\n", job, color, seed);
	sdev->sgx531_unconfirmed = true;
	start = ktime_get_ns();
	WRITE_ONCE(cursor[0], cpu_to_le32(end));
	plus_kick(sdev, cpu + PLUS_DATA_OFFSET, slot, 389,
		  job == 2 ? PLUS_CCB_BIF_FLUSH : 0, PLUS_DATA + HWCTX);
	err = read_poll_timeout(plus_transfer_done, completed,
				completed && !(sgx531_test_timeout && !job), 20, 100000, false,
				sdev, &fence[1], &cursor[1], &ctl[1], FILL_TOKEN + job,
				end, slot + 1, &receipt);
	done = ktime_get_ns();
	event_after = readl(sdev->regs + SGX_CR_EVENT_STATUS);
	receipt.pbe_seen |= !!(event_after & PLUS_PBE_END);
	receipt.bif |= readl(sdev->regs + SGX_CR_BIF_INT_STAT) & PLUS_BIF_FAULT_REQ;
	fault = readl(sdev->regs + SGX_CR_BIF_FAULT);
	dma_rmb();
	after = le32_to_cpu(READ_ONCE(trace[1])) & 511;
	dma_rmb();
	for (unsigned int pos = before; pos != after; pos = (pos + 1) & 511) {
		u32 tag = le32_to_cpu(READ_ONCE(trace[2 + pos * 4]));

		pbe |= tag == 0xad000181;
		ordinary |= tag == 0xad000508;
		status |= tag == 0xad00050a || tag == 0xad00050b;
		dummy |= tag == 0xad002403;
	}
	dev_info(dev, "SGX531 PLUS trace %u->%u latest %#x PBE %u ordinary %u status %u dummy %u\n",
		 before, after, le32_to_cpu(READ_ONCE(trace[0])), pbe, ordinary, status, dummy);
	dev_info(dev, "SGX531 PLUS PBE host sample job %u: before %#x seen %u after %#x BIF %#x/%#x\n",
		 job, event_before, receipt.pbe_seen, event_after, receipt.bif, fault);
	for (unsigned int i = 0; i < SZ_4K / 4; i++) {
		__le32 sample = READ_ONCE(dest[i]);
		u32 word = le32_to_cpu(sample);

		if (snapshot)
			snapshot[i] = sample;
		if (i >= 16 && i < 272) {
			changed += word != seed;
			matching += word == color;
		} else {
			damaged += word != seed;
		}
	}
	dev_info(dev, "SGX531 PLUS fill fence %#x ring %#x/%#x KCCB %u/%u changed %u matching %u guards changed %u\n",
		 receipt.token, le32_to_cpu(READ_ONCE(cursor[0])), receipt.ring_read,
		 le32_to_cpu(READ_ONCE(ctl[0])), receipt.ccb_read, changed, matching, damaged);
	if (PLUS_EOT_MARKER && !job) {
		u32 value = le32_to_cpu(READ_ONCE(marker[1]));
		u32 fragment_value = le32_to_cpu(READ_ONCE(fragment[1]));
		bool guards = READ_ONCE(marker[0]) == cpu_to_le32(SCENE_GUARD) &&
			      READ_ONCE(marker[2]) == cpu_to_le32(SCENE_GUARD);
		bool fragment_guards = READ_ONCE(fragment[0]) == cpu_to_le32(SCENE_GUARD) &&
				       READ_ONCE(fragment[2]) == cpu_to_le32(SCENE_GUARD);

		dev_info(dev, "SGX531 PLUS fill EOT marker %#x guards intact %u\n", value, guards);
		dev_info(dev, "SGX531 PLUS fill fragment marker %#x guards intact %u\n",
			 fragment_value, fragment_guards);
		if (!err && (value != FILL_EOT_MARKER || !guards ||
		             fragment_value != BG_MARKER_VALUE || !fragment_guards))
			return -EIO;
	}
	if (err) {
		unsigned int count = min_t(u32, (after - before) & 511, 16);

		dev_info(dev, "SGX531 PLUS fill timeout BIF %#x/%#x\n",
			 readl(sdev->regs + SGX_CR_BIF_INT_STAT),
			 readl(sdev->regs + SGX_CR_BIF_FAULT));
		for (unsigned int i = 0; i < count; i++) {
			unsigned int pos = (after - count + i) & 511;

			dev_info(dev, "SGX531 PLUS trace slot %u tag %#x status %#x timer %#x clocks %#x\n",
				 pos, le32_to_cpu(READ_ONCE(trace[2 + 4*pos])),
				 le32_to_cpu(READ_ONCE(trace[3 + 4*pos])),
				 le32_to_cpu(READ_ONCE(trace[4 + 4*pos])),
				 le32_to_cpu(READ_ONCE(trace[5 + 4*pos])));
		}
		return err;
	}
	plus_color_report(dev, job, (snapshot ?: dest) + 16);

	if (damaged || dummy || !receipt.pbe_seen || receipt.bif || fault ||
	    le32_to_cpu(READ_ONCE(fence[0])) != 0xd634159f ||
	    le32_to_cpu(READ_ONCE(fence[2])) != 0xc2be8361)
		return -EIO;
	if (changed != 256 || matching != 256)
		return -EIO;
	plus_render_confirm(sdev, start, done);
	return 0;
}

struct plus_fill_fence {
	struct dma_fence base;
	spinlock_t lock;
};

static const char *plus_fence_driver_name(struct dma_fence *fence)
{
	return "powervr_sgx";
}

static const char *plus_fence_timeline_name(struct dma_fence *fence)
{
	return "sgx531-transfer";
}

static const struct dma_fence_ops plus_fence_ops = {
	.get_driver_name = plus_fence_driver_name,
	.get_timeline_name = plus_fence_timeline_name,
};

static struct dma_fence *plus_fill_add_fence(struct drm_gem_dma_object *target)
{
	struct dma_resv *resv = target->base.resv;
	struct plus_fill_fence *fence;
	int err;

	fence = kzalloc_obj(*fence);
	if (!fence)
		return ERR_PTR(-ENOMEM);
	spin_lock_init(&fence->lock);
	dma_fence_init(&fence->base, &plus_fence_ops, &fence->lock,
		       dma_fence_context_alloc(1), 1, 0);

	err = dma_resv_lock(resv, NULL);
	if (!err) {
		err = dma_resv_test_signaled(resv, DMA_RESV_USAGE_READ) ?
			dma_resv_reserve_fences(resv, 1) : -EBUSY;
		if (!err)
			dma_resv_add_fence(resv, &fence->base, DMA_RESV_USAGE_WRITE);
		dma_resv_unlock(resv);
	}
	if (err) {
		dma_fence_put(&fence->base);
		return ERR_PTR(err);
	}
	return &fence->base;
}

static int plus_fill_pair(struct pvrsgx_device *sdev, void *cpu, u32 dma,
			  struct drm_gem_dma_object *target)
{
	struct device *dev = sdev->base.dev;
	int err;

	err = plus_fill_one(sdev, cpu, target->vaddr, 0, 1, NULL);
	if (err)
		return err;
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_LIVE_LEAF)) {
		/* The first command never referenced the second target VA. */
		err = plus_map_fill_page(cpu, dma + PLUS_FILL_OFFSET, GENERAL_PT,
					 FILL_DEST + SZ_4K, target->dma_addr + SZ_4K,
					 SGX_MMU_PTE_VALID);
		if (err)
			return err;
		dma_wmb();
		dev_info(dev, "SGX531 PLUS published fresh GEM leaf for second fill\n");
	}
	return plus_fill_one(sdev, cpu, target->vaddr + SZ_4K, 1, 2, NULL);
}

/* Stock selector 298 accepts off (1), idle (2) and resume (3) in word 3. */
static int plus_power_ack(struct pvrsgx_device *sdev, void *data, u32 slot, bool off)
{
	__le32 *ctl = data + CCB_CTL;
	__le32 *host = data + HOST_CTL;
	u32 mask = off ? BIT(3) : BIT(2);
	u32 state, clocks = 0;
	int err;

	if (READ_ONCE(ctl[0]) != cpu_to_le32(slot) ||
	    READ_ONCE(ctl[1]) != cpu_to_le32(slot) ||
	    (le32_to_cpu(READ_ONCE(host[1])) & mask))
		return -EBUSY;

	plus_kick(sdev, data, slot, 298, 0, off ? 1 : 2);
	err = read_poll_timeout(le32_to_cpu, state, state & mask, 20, 100000,
				false, READ_ONCE(host[1]));
	dma_rmb();
	if (!err && READ_ONCE(ctl[1]) != cpu_to_le32(slot + 1))
		err = -EIO;
	/* The stock host masks out clock states outside the idle check. */
	if (!err)
		err = readl_poll_timeout(sdev->regs + 0x0008, clocks,
					 !(clocks & 0xffefffd7), 20, 100000);
	dev_info(sdev->base.dev, "SGX531 PLUS %s state %#x clocks %#x result %d\n",
		 off ? "off" : "idle", state, clocks, err);
	return err;
}

static int plus_idle_resume(struct pvrsgx_device *sdev, void *data)
{
	__le32 *ctl = data + CCB_CTL;
	u32 cursor;
	int err;

	err = plus_power_ack(sdev, data, 3, false);
	if (err)
		return err;
	plus_kick(sdev, data, 4, 298, 0, 3);
	err = read_poll_timeout(le32_to_cpu, cursor, cursor == 5, 20, 100000,
				false, READ_ONCE(ctl[1]));
	dma_rmb();
	dev_info(sdev->base.dev, "SGX531 PLUS resume intake cursor %u result %d\n",
		 cursor, err);
	return err;
}

static int plus_fill(struct pvrsgx_device *sdev, void *cpu, u32 dma,
		     struct drm_gem_dma_object *target, bool replay)
{
	struct device *dev = sdev->base.dev;
	struct debugfs_blob_wrapper *pixels;
	struct dentry *dir, *file;
	struct dma_fence *fence;
	int err;

	fence = plus_fill_add_fence(target);
	if (IS_ERR(fence))
		return PTR_ERR(fence);
	err = plus_fill_pair(sdev, cpu, dma, target);
	if (!err && PLUS_IDLE)
		err = plus_idle_resume(sdev, cpu + PLUS_DATA_OFFSET);
	if (!err && PLUS_REMAP) {
		__le32 *pt = fill_page(cpu, GENERAL_PT);
		unsigned int leaf = (FILL_DEST >> 12) & 1023;
		dma_addr_t new_dma = target->dma_addr + 2 * SZ_4K;

		/* Poison the old target while it is still privately owned. */
		memset(target->vaddr, 0xa7, SZ_4K);
		WRITE_ONCE(pt[leaf], cpu_to_le32(lower_32_bits(new_dma) | SGX_MMU_PTE_VALID));
		dma_wmb();
		dev_info(dev, "SGX531 PLUS replaced first fill leaf and requested stock BIF flush\n");
		err = plus_fill_one(sdev, cpu, target->vaddr + 2 * SZ_4K, 2,
				    PLUS_IDLE ? 5 : 3, NULL);
		if (!err) {
			bool old_unchanged = !memchr_inv(target->vaddr, 0xa7, SZ_4K);

			dev_info(dev, "SGX531 PLUS original target canary intact %u\n", old_unchanged);
			if (!old_unchanged)
				err = -EIO;
		}
	}
	if (!err && PLUS_OFF_ACK) {
		pvrsgx_sgx531_mfg_phase(dev, "before firmware off");
		err = plus_power_ack(sdev, cpu + PLUS_DATA_OFFSET, 6, true);
		if (!err)
			pvrsgx_sgx531_mfg_phase(dev, "after firmware off");
	}
	if (!err && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_DETACH)) {
		err = pvrsgx_sgx531_hold_and_detach_root(sdev);
		dev_info(dev, "SGX531 PLUS local root detach result %d\n", err);
		if (!err && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_MFG_RESTORE)) {
			err = pvrsgx_sgx531_restore_detached_clocks(sdev);
			dev_info(dev, "SGX531 PLUS detached clock restore result %d\n", err);
		}
	}
	if (err)
		dma_fence_set_error(fence, err);
	/* The published target stays pinned regardless of the fence result. */
	dma_fence_signal(fence);
	dev_info(dev, "SGX531 PLUS GEM write fence status %d\n", dma_fence_get_status(fence));
	dma_fence_put(fence);
	if (err)
		return err;
	pixels = devm_kzalloc(dev, sizeof(*pixels), GFP_KERNEL);
	if (!pixels)
		return -ENOMEM;
	pixels->data = target->vaddr + 64 + (PLUS_REMAP ? 2 * SZ_4K : 0);
	pixels->size = SZ_1K;
	dir = debugfs_create_dir(replay ? "sgx531-plus-replay" : "sgx531-plus", NULL);
	if (IS_ERR(dir))
		return PTR_ERR(dir);
	file = debugfs_create_blob("pixels", 0400, dir, pixels);
	if (IS_ERR(file)) {
		debugfs_remove(dir);
		return PTR_ERR(file);
	}
	return devm_add_action_or_reset(dev, plus_pixels_remove, dir);
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_CLIENT_FILL)
struct plus_client_job {
	struct work_struct work;
	struct pvrsgx_device *sdev;
	struct drm_gem_dma_object *target;
	struct dma_fence *fence;
	unsigned int first, count;
	__le32 snapshot[][SZ_4K / sizeof(__le32)] __counted_by(count);
};

static bool plus_client_mappings_valid(void *cpu, u32 dma)
{
	const __le32 *root = cpu, *pt = fill_page(cpu, GENERAL_PT);
	u32 table = dma + PLUS_FILL_OFFSET + GENERAL_PT * SZ_4K;
	u32 leaf = (FILL_DEST >> 12) & 1023;
	u32 dest = dma + PLUS_CLIENT_OFFSET;

	return READ_ONCE(root[FILL_DEST >> 22]) == cpu_to_le32(table | SGX_MMU_PDE_VALID) &&
	       READ_ONCE(pt[leaf]) == cpu_to_le32(dest | SGX_MMU_PTE_VALID) &&
	       READ_ONCE(pt[leaf + 1]) == cpu_to_le32((dest + SZ_4K) | SGX_MMU_PTE_VALID);
}

/*
 * The GPU only ever sees one-shot pages in the retained arena. Its write
 * responses cannot be used to retire a client BO. Deliver the exact words
 * inspected by the CPU, and only if every fill in the batch passed.
 */
static int plus_client_execute(struct plus_client_job *job)
{
	struct pvrsgx_device *sdev = job->sdev;
	void *cpu = sdev->sgx531_retained_root;
	u32 dma = sdev->sgx531_retained_dma;
	unsigned int i;
	int err;

	if (!cpu || !dma)
		return -ENODEV;

	for (i = 0; i < job->count; i++) {
		unsigned int index = job->first + i;
		u32 offset = PLUS_CLIENT_OFFSET + index * SZ_4K;
		__le32 *dest = cpu + offset;

		/* Do not overwrite any evidence of an unexpected writer. */
		dma_rmb();
		if (!plus_client_mappings_valid(cpu, dma) ||
		    memchr_inv(dest, index ? 0xc3 : 0x5a, SZ_4K)) {
			guard(mutex)(&sdev->clk_lock);
			sdev->sgx531_unconfirmed = true;
			return -EIO;
		}
		err = plus_fill_one(sdev, cpu, dest, index, 1 + index, job->snapshot[i]);
		if (err)
			return err;
	}

	memcpy(job->target->vaddr, job->snapshot, job->count * SZ_4K);
	dma_wmb();
	return 0;
}

static void plus_client_fill_work(struct work_struct *work)
{
	struct plus_client_job *job = container_of(work, struct plus_client_job, work);
	struct pvrsgx_device *sdev = job->sdev;
	bool cookie = dma_fence_begin_signalling();
	int idx, err = -ENODEV;

	if (drm_dev_enter(&sdev->base, &idx)) {
		err = plus_client_execute(job);
		drm_dev_exit(idx);
	}
	if (!err && !job->first && job->count == 1)
		smp_store_release(&sdev->sgx531_first_fill_done, true);
	if (err)
		dma_fence_set_error(job->fence, err);
	dma_fence_signal(job->fence);
	dma_fence_end_signalling(cookie);
	dma_fence_put(job->fence);
	drm_gem_object_put(&job->target->base);
	drm_dev_put(&sdev->base);
	kfree(job);
}

int pvrsgx_sgx531_ioctl_fill(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_sgx531_fill_args *args = data;
	struct pvrsgx_device *sdev = to_pvrsgx_device(drm);
	struct drm_gem_object *obj;
	struct drm_gem_dma_object *target;
	struct drm_syncobj *syncobj;
	struct plus_client_job *job;
	struct dma_fence *fence;
	unsigned int first = args->first;
	unsigned int count = args->count ?: 2;
	u8 slots;
	int idx, err;

	if (args->count > 1 || first > 1 || (first && count != 1))
		return -EINVAL;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;
	target = to_drm_gem_dma_obj(obj);
	err = -EINVAL;
	if (obj->size != count * SZ_4K || !target->vaddr || obj->import_attach)
		goto put_obj;
	syncobj = drm_syncobj_find(file, args->syncobj);
	if (!syncobj) {
		err = -ENOENT;
		goto put_obj;
	}

	if (!drm_dev_enter(drm, &idx)) {
		err = -ENODEV;
		goto put_syncobj;
	}
	mutex_lock(&sdev->sgx531_submit_lock);
	slots = count == 2 ? GENMASK(1, 0) : BIT(first);
	if ((sdev->sgx531_fill_slots & slots) ||
	    (first && !smp_load_acquire(&sdev->sgx531_first_fill_done))) {
		err = -EBUSY;
		goto unlock;
	}
	job = kzalloc(struct_size(job, snapshot, count), GFP_KERNEL);
	if (!job) {
		err = -ENOMEM;
		goto unlock;
	}
	fence = plus_fill_add_fence(target);
	if (IS_ERR(fence)) {
		err = PTR_ERR(fence);
		kfree(job);
		goto unlock;
	}
	drm_syncobj_replace_fence(syncobj, fence);

	/* Consume private slots even on failure. Only the worker needs the BO. */
	sdev->sgx531_fill_slots |= slots;
	drm_gem_object_get(obj);
	drm_dev_get(drm);
	INIT_WORK(&job->work, plus_client_fill_work);
	job->sdev = sdev;
	job->target = target;
	job->fence = fence;
	job->first = first;
	job->count = count;
	queue_work(system_dfl_wq, &job->work);
	err = 0;
unlock:
	mutex_unlock(&sdev->sgx531_submit_lock);
	drm_dev_exit(idx);
put_syncobj:
	drm_syncobj_put(syncobj);
put_obj:
	drm_gem_object_put(obj);
	return err;
}
#endif

static int plus_start(struct pvrsgx_device *sdev, bool replay)
{
	struct device *dev = sdev->base.dev;
	struct plus_scene_stage stage = {};
	struct drm_gem_dma_object *target = NULL;
	bool published = false;
	dma_addr_t dma;
	void *cpu, *data;
	int err;

	cpu = dma_alloc_coherent(dev, PLUS_BYTES, &dma, GFP_KERNEL);
	if (!cpu)
		return -ENOMEM;
	if (!dma || !IS_ALIGNED(dma, SZ_4K) || dma > U32_MAX - (PLUS_BYTES - 1)) {
		err = -ERANGE;
		goto free;
	}
	memset(cpu, 0, PLUS_BYTES);
	data = cpu + PLUS_DATA_OFFSET;
	err = plus_load(dev, cpu, dma);
	if (err)
		goto free;
	if (PLUS_SCENE_STAGE) {
		err = plus_stage_scene(dev, cpu, dma, &stage);
		if (err)
			goto free;
	}
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_FILL)) {
		size_t bytes = (2 + PLUS_REMAP) * SZ_4K;

		target = drm_gem_dma_create(&sdev->base, bytes);
		if (IS_ERR(target)) {
			err = PTR_ERR(target);
			goto free;
		}
		/* Cover the live leaf and optional replacement before publication. */
		if (!IS_ALIGNED(target->dma_addr, SZ_4K) ||
		    target->dma_addr > U32_MAX - (bytes - 1)) {
			err = -ERANGE;
			goto put_target;
		}
		err = plus_fill_stage(dev, cpu, dma, target->dma_addr, target->dma_addr + SZ_4K);
		if (err)
			goto put_target;
		memset(target->vaddr, 0x5a, SZ_4K);
		memset(target->vaddr + SZ_4K, 0xc3, SZ_4K);
		if (PLUS_REMAP)
			memset(target->vaddr + 2 * SZ_4K, 0x5a, SZ_4K);
	}
	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_CLIENT_FILL)) {
		err = plus_fill_stage(dev, cpu, dma, 0, 0);
		if (err)
			goto free;
		mutex_init(&sdev->sgx531_submit_lock);
	}
	plus_controls(data, dma);
	if (PLUS_SCENE_RUN) {
		__le32 *eot = data + FENCE + EOT_MARKER_OFFSET;
		__le32 *background = data + FENCE + SCENE_BG_MARKER_OFFSET;

		eot[0] = cpu_to_le32(SCENE_GUARD);
		eot[2] = cpu_to_le32(SCENE_GUARD);
		background[0] = cpu_to_le32(SCENE_GUARD);
		background[2] = cpu_to_le32(SCENE_GUARD);
	}
	pvrsgx_sgx531_mfg_phase(dev, "before firmware root publication");
	dma_wmb();
	err = pvrsgx_sgx531_publish_transfer_root(sdev, dma, dma + 3 * SZ_4K, &published, true);
	if (!err) {
		pvrsgx_sgx531_mfg_phase(dev, "after firmware root publication");
		err = plus_boot(sdev, data, dma);
	}
	if (!err) {
		pvrsgx_sgx531_mfg_phase(dev, "after firmware bootstrap");
		err = plus_info(sdev, data);
	}
	if (!err) {
		dev_info(dev, "SGX531 PLUS firmware ready and compatible\n");
		pvrsgx_sgx531_mfg_phase(dev, "after firmware compatibility");
		if (PLUS_SCENE_RUN)
			err = plus_scene_run(sdev, data, &stage);
		else if (PLUS_TA_ENQUEUE)
			err = plus_ta_enqueue(sdev, data, dma, &stage);
		else if (target)
			err = plus_fill(sdev, cpu, dma, target, replay);
	}
	if (published) {
		if (target || IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_CLIENT_FILL))
			drm_dev_get(&sdev->base);
		if (replay) {
			sdev->sgx531_replay_root = cpu;
			sdev->sgx531_replay_dma = dma;
			sdev->sgx531_replay_target = target;
			dev_info(dev, "SGX531 PLUS retained replay firmware, root %pad result %d\n",
				 &dma, err);
		} else {
			sdev->sgx531_retained_root = cpu;
			sdev->sgx531_retained_dma = dma;
			if (target)
				sdev->sgx531_retained_target = target;
			dev_info(dev, "SGX531 PLUS retained stock firmware, root %pad result %d\n",
				 &dma, err);
		}
		return err;
	}
put_target:
	if (target)
		drm_gem_object_put(&target->base);
free:
	dma_free_coherent(dev, PLUS_BYTES, cpu, dma);
	return err;
}

int pvrsgx_sgx531_plus_start(struct pvrsgx_device *sdev)
{
	return plus_start(sdev, false);
}

int pvrsgx_sgx531_plus_replay(struct pvrsgx_device *sdev)
{
	return plus_start(sdev, true);
}
