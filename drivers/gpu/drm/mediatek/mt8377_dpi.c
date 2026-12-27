// SPDX-License-Identifier: GPL-2.0-only
#include <linux/clk.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/media-bus-format.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <soc/mediatek/smi.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_module.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#define MMSYS_DPI_CK_SRC	0x920
#define  DPI_CK_FROM_HDMI	BIT(0)

#define DPI_EN			0x00
#define DPI_CNTL		0x04
#define  DPI_CNTL_RGB888	BIT(4)
#define DPI_INT_ENABLE		0x08
#define DPI_INT_STATUS		0x0c
#define DPI_SIZE		0x10
#define DPI_CLK_CNTL		0x14
#define DPI_FB_ADDR		0x30
#define DPI_FB_PITCH		0x34
#define DPI_FIFO_TH		0x60
#define DPI_FIFO_STEP		0x64
#define DPI_REQ_TH		0x68
#define DPI_HCNTL		0x70
#define DPI_VCNTL		0x74
#define DPI_CURSOR_CNTL		0x80
#define DPI_GMC_CNTL		0x90
#define DPI_TMODE		0x94
#define DPI_STATUS		0xa0
#define  DPI_STATUS_BUSY	(BIT(5) | GENMASK(3, 0))
#define DPI_ERR_COUNTER		0xa4
#define DPI_MON_0		0xa8
#define DPI_CKSUM		0xac
#define DPI_FIFO_SIZE		0xb4
#define DPI_INT_VSYNC		BIT(8)

struct mt8377_dpi {
	struct drm_device drm;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_bridge *bridge;
	void __iomem *regs;
	struct regmap *mmsys;
	struct clk_bulk_data clocks[3];
	unsigned int num_clocks;
	struct clk *pll;
	struct clk *pixel;
	struct icc_path *memory;
	struct drm_gem_object *scanout;
	int irq;
	bool enabled;
#ifdef CONFIG_DRM_MEDIATEK_MT8377_M4U_TEST
	struct drm_framebuffer *test_fb;
#ifdef CONFIG_MTK_IOMMU_MT8377_DMA
	struct dma_iova_state test_iova;
#endif
	struct iommu_domain *test_domain;
	struct iommu_domain *bypass;
	dma_addr_t test_addr;
#endif
};

#define to_mt8377_dpi(d) container_of(d, struct mt8377_dpi, drm)

struct mt8377_crtc_state {
	struct drm_crtc_state base;
	u32 bus_flags;
};

#define to_mt8377_crtc_state(s) container_of(s, struct mt8377_crtc_state, base)

static void mt8377_dpi_destroy_crtc_state(struct drm_crtc *crtc,
					  struct drm_crtc_state *crtc_state)
{
	struct mt8377_crtc_state *state = to_mt8377_crtc_state(crtc_state);

	__drm_atomic_helper_crtc_destroy_state(crtc_state);
	kfree(state);
}

static struct drm_crtc_state *mt8377_dpi_create_crtc_state(struct drm_crtc *crtc)
{
	struct mt8377_crtc_state *state;

	state = kzalloc_obj(*state);
	if (!state)
		return ERR_PTR(-ENOMEM);
	__drm_atomic_helper_crtc_state_init(&state->base, crtc);

	return &state->base;
}

static struct drm_crtc_state *
mt8377_dpi_duplicate_crtc_state(struct drm_crtc *crtc)
{
	struct mt8377_crtc_state *state;

	if (!crtc->state)
		return NULL;
	state = kmemdup(to_mt8377_crtc_state(crtc->state), sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;
	__drm_atomic_helper_crtc_duplicate_state(crtc, &state->base);
	return &state->base;
}

static int mt8377_dpi_clock(struct mt8377_dpi *dpi, unsigned long rate,
			    unsigned long *pll_rate)
{
	unsigned long best_error = ULONG_MAX;
	unsigned int div, best_div = 0;
	long rounded;

	if (!rate || rate > ULONG_MAX / 32)
		return -EINVAL;

	for (div = 2; div <= 32; div++) {
		unsigned long actual, error;

		rounded = clk_round_rate(dpi->pll, rate * div);
		if (rounded <= 0)
			continue;
		actual = rounded / div;
		error = actual > rate ? actual - rate : rate - actual;
		if (error < best_error) {
			best_error = error;
			best_div = div;
			*pll_rate = rounded;
		}
	}

	if (!best_div || best_error > rate / 100)
		return -EINVAL;

	return best_div;
}

static enum drm_mode_status mt8377_dpi_mode_valid(struct drm_crtc *crtc,
						  const struct drm_display_mode *mode)
{
	unsigned long pll_rate;
	int hfp = mode->hsync_start - mode->hdisplay;
	int hpw = mode->hsync_end - mode->hsync_start;
	int hbp = mode->htotal - mode->hsync_end;
	int vfp = mode->vsync_start - mode->vdisplay;
	int vpw = mode->vsync_end - mode->vsync_start;
	int vbp = mode->vtotal - mode->vsync_end;

	if (mode->flags & ~(DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_NHSYNC |
			    DRM_MODE_FLAG_PVSYNC | DRM_MODE_FLAG_NVSYNC) ||
	    mode->vscan > 1)
		return MODE_BAD;
	if (mode->hdisplay < 1 || mode->hdisplay > U16_MAX ||
	    hfp < 1 || hfp > 256 || hpw < 1 || hpw > 256 || hbp < 1 || hbp > 256)
		return MODE_BAD_HVALUE;
	if (mode->vdisplay < 1 || mode->vdisplay > U16_MAX ||
	    vfp < 1 || vfp > 256 || vpw < 1 || vpw > 256 || vbp < 1 || vbp > 256)
		return MODE_BAD_VVALUE;
	if (mode->clock <= 0 || mode->clock > ULONG_MAX / 32000)
		return MODE_CLOCK_RANGE;
	if (mt8377_dpi_clock(to_mt8377_dpi(crtc->dev), mode->clock * 1000UL, &pll_rate) < 0)
		return MODE_NOCLOCK;
	return MODE_OK;
}

/*
 * DPI fetches RGB565 or packed BGR bytes. A four-byte source needs its
 * own packed RGB888 scanout, kept alive until the following flip.
 */
struct mt8377_plane_state {
	struct drm_shadow_plane_state shadow;
	struct drm_gem_dma_object *front;
	struct drm_gem_dma_object *spare;
	unsigned int pitch;
};

#define to_mt8377_plane_state(s) container_of(s, struct mt8377_plane_state, shadow.base)

static u32 mt8377_dpi_format(const struct drm_framebuffer *fb)
{
	/* Four-byte formats use a packed RGB888 shadow. */
	return fb->format->format == DRM_FORMAT_RGB565 ? 0 : DPI_CNTL_RGB888;
}

static void mt8377_dpi_cleanup_fb(struct drm_plane *primary,
				  struct drm_plane_state *plane)
{
	struct mt8377_plane_state *state = to_mt8377_plane_state(plane);

	if (state->front) {
		drm_gem_object_put(&state->front->base);
		state->front = NULL;
	}
	if (state->spare) {
		drm_gem_object_put(&state->spare->base);
		state->spare = NULL;
	}
}

static void mt8377_dpi_destroy_plane_state(struct drm_plane *primary,
					   struct drm_plane_state *plane)
{
	struct mt8377_plane_state *state = to_mt8377_plane_state(plane);

	mt8377_dpi_cleanup_fb(primary, plane);
	__drm_gem_destroy_shadow_plane_state(&state->shadow);
	kfree(state);
}

static struct drm_plane_state *mt8377_dpi_create_plane_state(struct drm_plane *plane)
{
	struct mt8377_plane_state *state;

	state = kzalloc_obj(*state);
	if (!state)
		return ERR_PTR(-ENOMEM);
	__drm_gem_shadow_plane_state_init(plane, &state->shadow);

	return &state->shadow.base;
}

static struct drm_plane_state *
mt8377_dpi_duplicate_plane_state(struct drm_plane *primary)
{
	struct mt8377_plane_state *state;

	if (!primary->state)
		return NULL;
	state = kzalloc_obj(*state);
	if (!state)
		return NULL;
	__drm_gem_duplicate_shadow_plane_state(primary, &state->shadow);
	return &state->shadow.base;
}

static int mt8377_dpi_prepare_fb(struct drm_plane *primary,
				 struct drm_plane_state *plane)
{
	struct mt8377_plane_state *state = to_mt8377_plane_state(plane);
	struct mt8377_plane_state *old = to_mt8377_plane_state(primary->state);
	struct drm_gem_dma_object *front;
	size_t size;
	int ret;

	ret = drm_gem_plane_helper_prepare_fb(primary, plane);
	if (ret || !plane->fb || !plane->visible || plane->fb->format->cpp[0] != 4)
		return ret;

	state->pitch = ALIGN(plane->crtc_w * 3, 8);
	size = size_mul(state->pitch, plane->crtc_h);
	if (!size || state->pitch > U16_MAX || size > SIZE_MAX - (PAGE_SIZE - 1))
		return -EINVAL;
	/* One source row for each half of the conversion. */
	if (!drm_format_conv_state_reserve(&state->shadow.fmtcnv_state,
					   2 * plane->crtc_w * 4, GFP_KERNEL))
		return -ENOMEM;

	/*
	 * Keep the old front untouched. The atomic helpers wait for the
	 * previous flip before the commit tail writes the old spare.
	 */
	front = old->spare;
	if (front && front->base.size >= size) {
		drm_gem_object_get(&front->base);
	} else {
		front = drm_gem_dma_create(primary->dev, size);
		if (IS_ERR(front))
			return PTR_ERR(front);
	}
	state->front = front;
	state->spare = old->front;
	if (state->spare)
		drm_gem_object_get(&state->spare->base);
	return 0;
}

static void mt8377_dpi_end_fb_access(struct drm_plane *primary,
				     struct drm_plane_state *plane)
{
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(plane);
	struct drm_gem_object *obj;

	if (iosys_map_is_null(shadow->map))
		return;
	obj = drm_gem_fb_get_obj(plane->fb, 0);
	if (drm_gem_is_imported(obj))
		dma_buf_vunmap_unlocked(obj->import_attach->dmabuf, shadow->map);
	else
		drm_gem_end_shadow_fb_access(primary, plane);
	iosys_map_clear(shadow->map);
}

static int mt8377_dpi_begin_fb_access(struct drm_plane *primary,
				      struct drm_plane_state *plane)
{
	struct mt8377_plane_state *state = to_mt8377_plane_state(plane);
	struct drm_shadow_plane_state *shadow = &state->shadow;
	struct drm_gem_object *obj;
	int ret;

	if (!state->front)
		return 0;
	obj = drm_gem_fb_get_obj(plane->fb, 0);
	/* Direct scanout must still accept imports without a CPU mapping. */
	if (drm_gem_is_imported(obj)) {
		ret = dma_buf_vmap_unlocked(obj->import_attach->dmabuf, shadow->map);
		if (ret)
			return ret;
		if (!iosys_map_is_null(shadow->map)) {
			shadow->data[0] = shadow->map[0];
			iosys_map_incr(shadow->data, plane->fb->offsets[0]);
		}
	} else {
		ret = drm_gem_begin_shadow_fb_access(primary, plane);
		if (ret)
			return ret;
	}
	if (iosys_map_is_null(shadow->map) || shadow->map[0].is_iomem) {
		mt8377_dpi_end_fb_access(primary, plane);
		return -EOPNOTSUPP;
	}
	return 0;
}

struct mt8377_pack {
	struct work_struct work;
	const struct iosys_map *src;
	const struct drm_framebuffer *fb;
	struct drm_format_conv_state conv;
	struct drm_rect clip;
	void *dst;
	u32 pitch;
};

static void mt8377_dpi_pack(struct work_struct *work)
{
	struct mt8377_pack *pack = container_of(work, struct mt8377_pack, work);
	struct iosys_map dst = IOSYS_MAP_INIT_VADDR(pack->dst);

	/* For XBGR/ABGR input swap R and B as well as dropping X/A. */
	if (pack->fb->format->format == DRM_FORMAT_XBGR8888 ||
	    pack->fb->format->format == DRM_FORMAT_ABGR8888)
		drm_fb_xrgb8888_to_bgr888(&dst, &pack->pitch, pack->src,
					  pack->fb, &pack->clip, &pack->conv);
	else
		drm_fb_xrgb8888_to_rgb888(&dst, &pack->pitch, pack->src,
					  pack->fb, &pack->clip, &pack->conv);
}

static int mt8377_dpi_scanout(struct drm_plane_state *plane,
			      dma_addr_t *addr, u32 *pitch)
{
	struct mt8377_plane_state *state = to_mt8377_plane_state(plane);
	struct drm_shadow_plane_state *shadow = &state->shadow;
	struct drm_framebuffer *fb = plane->fb;
	struct mt8377_pack top, bottom;
	struct drm_rect clip;
	unsigned int half, row;
	void *rows;
	ktime_t start;
	int ret;

	if (!state->front) {
		*addr = drm_fb_dma_get_gem_addr(fb, plane, 0);
		*pitch = fb->pitches[0];
		return 0;
	}

	start = ktime_get();
	ret = drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	drm_rect_fp_to_int(&clip, &plane->src);
	/* Uncached reads dominate, so let a second CPU take half of the rows. */
	half = drm_rect_height(&clip) / 2;
	row = drm_rect_width(&clip) * 4;
	rows = shadow->fmtcnv_state.tmp.mem;
	top = (struct mt8377_pack) {
		.src = shadow->data,
		.fb = fb,
		.conv = DRM_FORMAT_CONV_STATE_INIT_PREALLOCATED(rows, row),
		.clip = clip,
		.dst = state->front->vaddr,
		.pitch = state->pitch,
	};
	bottom = top;
	bottom.conv.tmp.mem = rows + row;
	bottom.dst += half * state->pitch;
	top.clip.y2 = clip.y1 + half;
	bottom.clip.y1 = clip.y1 + half;
	INIT_WORK_ONSTACK(&bottom.work, mt8377_dpi_pack);
	queue_work(system_dfl_wq, &bottom.work);
	mt8377_dpi_pack(&top.work);
	flush_work(&bottom.work);
	destroy_work_on_stack(&bottom.work);
	drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
	dma_wmb();
	dev_dbg(plane->plane->dev->dev, "packed %ux%u in %lld us\n",
		drm_rect_width(&clip), drm_rect_height(&clip),
		ktime_us_delta(ktime_get(), start));
	*addr = state->front->dma_addr;
	*pitch = state->pitch;
	return 0;
}

static int mt8377_dpi_crtc_check(struct drm_crtc *crtc, struct drm_atomic_commit *commit)
{
	struct drm_crtc_state *state = drm_atomic_get_new_crtc_state(commit, crtc);
	int ret;

	if (state->enable) {
		ret = drm_atomic_helper_check_crtc_primary_plane(state);
		if (ret)
			return ret;
	}

	return drm_atomic_add_affected_planes(commit, crtc);
}

static int mt8377_dpi_plane_check(struct drm_plane *primary, struct drm_atomic_commit *commit)
{
	struct drm_plane_state *plane = drm_atomic_get_new_plane_state(commit, primary);
	struct mt8377_dpi *dpi = to_mt8377_dpi(primary->dev);
	struct drm_crtc_state *crtc = NULL;
	struct mt8377_crtc_state *state;
	struct drm_bridge_state *bridge;
	int ret;

	if (plane->crtc) {
		crtc = drm_atomic_get_crtc_state(commit, plane->crtc);
		if (IS_ERR(crtc))
			return PTR_ERR(crtc);
	}

	ret = drm_atomic_helper_check_plane_state(plane, crtc, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, false, false);
	if (ret || !plane->visible)
		return ret;

	if (!crtc->active)
		return 0;
	if (mt8377_dpi_mode_valid(plane->crtc, &crtc->adjusted_mode) != MODE_OK)
		return -EINVAL;
	state = to_mt8377_crtc_state(crtc);
	bridge = drm_atomic_get_new_bridge_state(commit, dpi->bridge);
	if (bridge && bridge->input_bus_cfg.format != MEDIA_BUS_FMT_RGB888_1X24 &&
	    bridge->input_bus_cfg.format != MEDIA_BUS_FMT_FIXED)
		return -EINVAL;
	if (bridge)
		state->bus_flags = bridge->input_bus_cfg.flags;
	else if (dpi->bridge->timings)
		state->bus_flags = dpi->bridge->timings->input_bus_flags;
	if (!plane->fb)
		return 0;
	if (plane->fb->format->cpp[0] == 4)
		return ALIGN(plane->crtc_w * 3, 8) <= U16_MAX ? 0 : -EINVAL;
	if (plane->fb->pitches[0] > U16_MAX || plane->fb->pitches[0] % 8 ||
	    drm_fb_dma_get_gem_addr(plane->fb, plane, 0) % 8)
		return -EINVAL;
	return 0;
}

static void mt8377_dpi_complete_event(struct drm_crtc *crtc)
{
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void mt8377_dpi_arm_event(struct drm_crtc *crtc)
{
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (crtc->state->event) {
		if (drm_crtc_vblank_get(crtc) == 0)
			drm_crtc_arm_vblank_event(crtc, crtc->state->event);
		else
			drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

#ifdef CONFIG_DRM_MEDIATEK_MT8377_M4U_TEST
static bool test_rgb888_peak;
module_param(test_rgb888_peak, bool, 0600);
MODULE_PARM_DESC(test_rgb888_peak, "Reserve the RGB888 peak on the next RGB565 modeset");
#endif

static int mt8377_dpi_bandwidth(struct mt8377_dpi *dpi,
				const struct drm_display_mode *mode,
				const struct drm_framebuffer *fb,
				unsigned long pll, unsigned int div)
{
	/* A 32-bit framebuffer is converted before the 24-bit DMA fetch. */
	unsigned int cpp = mt8377_dpi_format(fb) ? 3 : 2;
	u32 peak = DIV_ROUND_UP_ULL((u64)pll * cpp, div * 1000);
	u64 total = (u64)mode->htotal * mode->vtotal;
	u64 active = (u64)mode->hdisplay * mode->vdisplay;
	u32 avg = div64_u64(active * peak + total - 1, total);

#ifdef CONFIG_DRM_MEDIATEK_MT8377_M4U_TEST
	/* Compare two grants without changing the fetches or the average. */
	if (cpp == 2 && READ_ONCE(test_rgb888_peak))
		peak = DIV_ROUND_UP_ULL((u64)pll * 3, div * 1000);
#endif
	return icc_set_bw(dpi->memory, avg, peak);
}

static bool mt8377_dpi_idle(struct mt8377_dpi *dpi)
{
	return !readl(dpi->regs + DPI_EN) &&
	       !(readl(dpi->regs + DPI_STATUS) & DPI_STATUS_BUSY) &&
	       (readl(dpi->regs + DPI_MON_0) & BIT(30)) &&
	       !readl(dpi->regs + DPI_FIFO_SIZE);
}

#ifdef CONFIG_DRM_MEDIATEK_MT8377_M4U_TEST
static bool m4u_active;
module_param(m4u_active, bool, 0400);
MODULE_PARM_DESC(m4u_active, "A DPI test route may still be active");

#ifdef CONFIG_MTK_IOMMU_MT8377_DMA
static bool m4u_guard;
module_param(m4u_guard, bool, 0600);
MODULE_PARM_DESC(m4u_guard, "Leave the final page of a separate scanout IOVA unmapped once");

/*
 * Use a private IOVA reservation. Never unmap any part of the framebuffer
 * allocated by the DMA API. The final page is reserved but has no PTE.
 * The M4U supplies its zero-filled fault page for these read transactions.
 */
static int mt8377_dpi_guard_start(struct mt8377_dpi *dpi, struct drm_framebuffer *fb,
				 dma_addr_t addr, u32 pitch)
{
	struct device *dev = dpi->drm.dev;
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	struct dma_iova_state *iova = &dpi->test_iova;
	struct drm_gem_dma_object *obj;
	struct sg_table *sgt;
	struct scatterlist *sg;
	size_t size, mapped = 0, end;
	unsigned int i;
	int ret;

	WRITE_ONCE(m4u_guard, false);

	obj = drm_fb_dma_get_gem_obj(fb, 0);
	if (!dev_dma_iommu(dev) || !dom || !iommu_is_dma_domain(dom) ||
	    !obj || drm_gem_is_imported(&obj->base) || obj->dma_addr != addr ||
	    fb->format->format != DRM_FORMAT_RGB565 || !IS_ALIGNED(addr, PAGE_SIZE) ||
	    check_mul_overflow((size_t)pitch, (size_t)fb->height, &size) ||
	    size < 2 * PAGE_SIZE || !IS_ALIGNED(size, PAGE_SIZE) ||
	    size != obj->base.size || !mt8377_dpi_idle(dpi))
		return -EINVAL;

	sgt = drm_gem_dma_get_sg_table(obj);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);
	if (!dma_iova_try_alloc(dev, iova, sg_phys(sgt->sgl), size)) {
		ret = -ENOMEM;
		goto free_sgt;
	}

	end = size - PAGE_SIZE;
	for_each_sgtable_sg(sgt, sg, i) {
		size_t len = min_t(size_t, end - mapped, sg->length);

		if (!len)
			break;
		ret = dma_iova_link(dev, iova, sg_phys(sg), mapped, len,
				    DMA_TO_DEVICE, DMA_ATTR_SKIP_CPU_SYNC);
		if (ret)
			goto destroy;
		mapped += len;
	}
	/* An aligned lookup cannot distinguish a hole from physical page zero. */
	if (mapped != end || iommu_iova_to_phys(dom, iova->addr + end + 1)) {
		ret = -EIO;
		goto destroy;
	}

	ret = dma_iova_sync(dev, iova, 0, mapped);
	if (ret)
		goto destroy;
	for (i = 0; i < mapped; i += PAGE_SIZE) {
		phys_addr_t phys = iommu_iova_to_phys(dom, addr + i + 1);

		if (!phys || iommu_iova_to_phys(dom, iova->addr + i + 1) != phys) {
			ret = -EIO;
			goto destroy;
		}
	}

	drm_framebuffer_get(fb);
	dpi->test_fb = fb;
	WRITE_ONCE(m4u_active, true);
	writel(iova->addr, dpi->regs + DPI_FB_ADDR);
	dev_info(dev, "DPI test IOVA %pad, %zu bytes mapped, guard %#x\n",
		 &iova->addr, mapped, (u32)(iova->addr + end));
	goto free_sgt;

destroy:
	dma_iova_destroy(dev, iova, mapped, DMA_TO_DEVICE, DMA_ATTR_SKIP_CPU_SYNC);
free_sgt:
	sg_free_table(sgt);
	kfree(sgt);
	return ret;
}

static int mt8377_dpi_guard_stop(struct mt8377_dpi *dpi)
{
	struct dma_iova_state *iova = &dpi->test_iova;

	if (!dpi->test_fb)
		return 0;
	if (!mt8377_dpi_idle(dpi))
		return -EBUSY;

	dma_iova_destroy(dpi->drm.dev, iova, dma_iova_size(iova) - PAGE_SIZE,
			 DMA_TO_DEVICE, DMA_ATTR_SKIP_CPU_SYNC);
	drm_framebuffer_put(dpi->test_fb);
	dpi->test_fb = NULL;
	WRITE_ONCE(m4u_active, false);
	return 0;
}
#endif

static bool m4u_alias;
module_param(m4u_alias, bool, 0600);
MODULE_PARM_DESC(m4u_alias, "Read the first framebuffer page twice on the next modeset");

static int mt8377_dpi_alias_start(struct mt8377_dpi *dpi, struct drm_framebuffer *fb,
				 dma_addr_t addr, u32 pitch)
{
	struct device *dev = dpi->drm.dev;
	struct drm_gem_dma_object *obj;
	struct iommu_domain *dom;
	struct sg_table *sgt;
	size_t size;
	int ret;

	if (!READ_ONCE(m4u_alias))
		return 0;
	if (dev_dma_iommu(dev))
		return -EINVAL;

	/*
	 * Keep all possible fetches within the same GEM allocation, even if
	 * the arbiter unexpectedly bypasses translation. Import, shadow and
	 * sub-buffer scanout are excluded from this test.
	 */
	obj = drm_fb_dma_get_gem_obj(fb, 0);
	if (!obj || obj->base.import_attach || obj->dma_addr != addr ||
	    fb->format->format != DRM_FORMAT_RGB565 || !IS_ALIGNED(addr, SZ_4K) ||
	    check_mul_overflow((size_t)pitch, (size_t)fb->height, &size) ||
	    size < SZ_16K || !IS_ALIGNED(size, SZ_4K) || size != obj->base.size ||
	    (u64)addr + size > SZ_1G || !mt8377_dpi_idle(dpi))
		return -EINVAL;
	sgt = drm_gem_dma_get_sg_table(obj);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);
	ret = sgt->orig_nents == 1 && sg_phys(sgt->sgl) == addr &&
	      sgt->sgl->length == size ? 0 : -EINVAL;
	sg_free_table(sgt);
	kfree(sgt);
	if (ret)
		return ret;

	dpi->bypass = iommu_get_domain_for_dev(dev);
	if (!dpi->bypass || dpi->bypass->type != IOMMU_DOMAIN_IDENTITY)
		return -ENODEV;

	dom = iommu_paging_domain_alloc(dev);
	if (IS_ERR(dom))
		return PTR_ERR(dom);
	ret = iommu_map(dom, addr, addr, SZ_4K, IOMMU_READ, GFP_KERNEL);
	if (!ret)
		ret = iommu_map(dom, addr + SZ_4K, addr, SZ_4K, IOMMU_READ, GFP_KERNEL);
	if (!ret)
		ret = iommu_map(dom, addr + SZ_8K, addr + SZ_8K, size - SZ_8K,
				IOMMU_READ, GFP_KERNEL);
	if (ret) {
		iommu_domain_free(dom);
		return ret;
	}

	drm_framebuffer_get(fb);
	dpi->test_fb = fb;
	dpi->test_domain = dom;
	dpi->test_addr = addr;
	WRITE_ONCE(m4u_active, true);
	ret = iommu_attach_device(dom, dev);
	if (ret) {
		/* Do not release potentially visible backing on handoff error. */
		dev_err(dev, "M4U handoff failed, retaining test context: %d\n", ret);
		return ret;
	}
	dev_info(dev, "M4U scanout %zu bytes, second page aliases first\n", size);
	return 0;
}

static int mt8377_dpi_alias_stop(struct mt8377_dpi *dpi)
{
	struct device *dev = dpi->drm.dev;
	struct iommu_domain *dom = dpi->test_domain;
	size_t size;

	if (!dom)
		return 0;
	if (!mt8377_dpi_idle(dpi) || iommu_get_domain_for_dev(dev) != dom)
		return -EBUSY;
	iommu_detach_device(dom, dev);
	if (iommu_get_domain_for_dev(dev) != dpi->bypass)
		return -EIO;

	size = drm_fb_dma_get_gem_obj(dpi->test_fb, 0)->base.size;
	if (iommu_unmap(dom, dpi->test_addr, size) != size)
		return -EIO;
	iommu_domain_free(dom);
	drm_framebuffer_put(dpi->test_fb);
	dpi->test_fb = NULL;
	dpi->test_domain = NULL;
	WRITE_ONCE(m4u_active, false);
	dev_info(dev, "M4U physical scanout restored\n");
	return 0;
}

static int mt8377_dpi_test_start(struct mt8377_dpi *dpi, struct drm_framebuffer *fb,
				 dma_addr_t addr, u32 pitch)
{
	if (dpi->test_fb)
		return -EBUSY;
#ifdef CONFIG_MTK_IOMMU_MT8377_DMA
	if (READ_ONCE(m4u_guard)) {
		if (READ_ONCE(m4u_alias))
			return -EINVAL;
		return mt8377_dpi_guard_start(dpi, fb, addr, pitch);
	}
#endif
	return mt8377_dpi_alias_start(dpi, fb, addr, pitch);
}

static int mt8377_dpi_test_stop(struct mt8377_dpi *dpi)
{
	/* Teardown follows the published mapping even if the request changed. */
#ifdef CONFIG_MTK_IOMMU_MT8377_DMA
	if (!dpi->test_domain)
		return mt8377_dpi_guard_stop(dpi);
#endif
	return mt8377_dpi_alias_stop(dpi);
}
#else
static int mt8377_dpi_test_start(struct mt8377_dpi *dpi, struct drm_framebuffer *fb,
				 dma_addr_t addr, u32 pitch)
{
	return 0;
}

static int mt8377_dpi_test_stop(struct mt8377_dpi *dpi)
{
	return 0;
}
#endif

static struct drm_gem_dma_object *mt8377_dpi_buffer(struct drm_plane_state *plane)
{
	struct mt8377_plane_state *state = to_mt8377_plane_state(plane);

	return state->front ?: drm_fb_dma_get_gem_obj(plane->fb, 0);
}

/* Retain the actual fetch target even if a disable cannot drain the FIFO. */
static void mt8377_dpi_set_buffer(struct mt8377_dpi *dpi, struct drm_plane_state *plane)
{
	struct drm_gem_object *next = plane ? &mt8377_dpi_buffer(plane)->base : NULL;

	if (dpi->scanout == next)
		return;
	if (next)
		drm_gem_object_get(next);
	/* DRM also holds the previous plane through flip completion. */
	drm_gem_object_put(dpi->scanout);
	dpi->scanout = next;
}

#if defined(CONFIG_MTK_IOMMU_MT8377_DMA) && defined(CONFIG_MTK_IOMMU_MT8377_SELFTEST)
/* Compare the CPU allocation with every IOVA before starting fetch. */
static int mt8377_dpi_check_mapping(struct device *dev, struct drm_gem_dma_object *obj)
{
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	struct sg_page_iter iter;
	struct sg_table *sgt;
	unsigned int count = 0;
	int ret = 0;

	if (!dev_dma_iommu(dev) || drm_gem_is_imported(&obj->base))
		return 0;
	if (!dom || !iommu_is_dma_domain(dom))
		return -ENODEV;
	sgt = drm_gem_dma_get_sg_table(obj);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);
	for_each_sgtable_page(sgt, &iter, 0) {
		phys_addr_t phys = page_to_phys(sg_page_iter_page(&iter));
		dma_addr_t iova = obj->dma_addr + count * PAGE_SIZE;

		/* A hit on page zero must differ from an absent translation. */
		if (iommu_iova_to_phys(dom, iova + 1) != phys + 1) {
			ret = -EIO;
			break;
		}
		count++;
	}
	if (count != obj->base.size >> PAGE_SHIFT)
		ret = -EIO;
	if (!ret)
		dev_info_once(dev, "DPI DMA %pad, %u pages in %u segments verified\n",
			      &obj->dma_addr, count, sgt->orig_nents);
	sg_free_table(sgt);
	kfree(sgt);
	return ret;
}
#else
static int mt8377_dpi_check_mapping(struct device *dev, struct drm_gem_dma_object *obj)
{
	return 0;
}
#endif

/* The pixel input is shared with HDMI. Never take over an HDMI route. */
static int mt8377_dpi_check_source(struct mt8377_dpi *dpi)
{
	u32 val;
	int ret;

	ret = regmap_read(dpi->mmsys, MMSYS_DPI_CK_SRC, &val);
	if (ret)
		return ret;

	return val & DPI_CK_FROM_HDMI ? -EBUSY : 0;
}

static void mt8377_dpi_enable(struct drm_crtc *output, struct drm_atomic_commit *commit)
{
	struct mt8377_dpi *dpi = to_mt8377_dpi(output->dev);
	struct drm_crtc_state *crtc = drm_atomic_get_new_crtc_state(commit, output);
	struct drm_plane_state *plane = drm_atomic_get_new_plane_state(commit, output->primary);
	const struct drm_display_mode *m = &crtc->adjusted_mode;
	dma_addr_t addr;
	u32 pitch;
	unsigned long pll_rate;
	u32 hsync, vsync, clock, bus_flags = to_mt8377_crtc_state(crtc)->bus_flags;
	int div, ret;

	if (dpi->scanout) {
		ret = -EBUSY;
		goto fail;
	}
	ret = mt8377_dpi_check_mapping(dpi->drm.dev, mt8377_dpi_buffer(plane));
	if (ret)
		goto fail;
	ret = mt8377_dpi_scanout(plane, &addr, &pitch);
	if (ret)
		goto fail;
	div = mt8377_dpi_clock(dpi, m->clock * 1000UL, &pll_rate);
	if (div < 0) {
		ret = div;
		goto fail;
	}
	ret = pm_runtime_resume_and_get(dpi->drm.dev);
	if (ret < 0)
		goto fail;
	ret = mt8377_dpi_check_source(dpi);
	if (ret)
		goto put_runtime;
	ret = mt8377_dpi_bandwidth(dpi, m, plane->fb, pll_rate, div);
	if (ret)
		goto put_runtime;
	ret = clk_set_rate(dpi->pll, pll_rate);
	if (ret)
		goto drop_bw;
	ret = clk_prepare_enable(dpi->pixel);
	if (ret)
		goto drop_bw;
	if (clk_get_rate(dpi->pixel) != pll_rate) {
		ret = -EIO;
		goto disable_pixel;
	}
	ret = clk_bulk_prepare_enable(dpi->num_clocks, dpi->clocks);
	if (ret)
		goto disable_pixel;
	writel(0, dpi->regs + DPI_EN);
	ret = regmap_update_bits(dpi->mmsys, 0x900, GENMASK(2, 0), BIT(0));
	if (ret)
		goto disable_engine;

	clock = (div - 1) | ((div / 2) << 8);
	if (bus_flags & DRM_BUS_FLAG_PIXDATA_DRIVE_NEGEDGE)
		clock |= BIT(31);
	hsync = (m->hsync_end - m->hsync_start - 1) |
		((m->htotal - m->hsync_end - 1) << 8) |
		((m->hsync_start - m->hdisplay - 1) << 16);
	if (m->flags & DRM_MODE_FLAG_PHSYNC)
		hsync |= BIT(24);
	if (bus_flags & DRM_BUS_FLAG_DE_LOW)
		hsync |= BIT(25);
	vsync = (m->vsync_end - m->vsync_start - 1) |
		((m->vtotal - m->vsync_end - 1) << 8) |
		((m->vsync_start - m->vdisplay - 1) << 16);
	if (m->flags & DRM_MODE_FLAG_PVSYNC)
		vsync |= BIT(24);

	writel(0, dpi->regs + DPI_INT_ENABLE);
	writel(0, dpi->regs + DPI_INT_STATUS);
	writel(BIT(12) | BIT(13) | BIT(14) |
	       mt8377_dpi_format(plane->fb),
	       dpi->regs + DPI_CNTL);
	writel((u32)m->hdisplay | ((u32)m->vdisplay << 16), dpi->regs + DPI_SIZE);
	writel(clock, dpi->regs + DPI_CLK_CNTL);
	writel(hsync, dpi->regs + DPI_HCNTL);
	writel(vsync, dpi->regs + DPI_VCNTL);
	writel(400 | (496 << 16), dpi->regs + DPI_FIFO_TH);
	writel(8 | (8 << 16), dpi->regs + DPI_FIFO_STEP);
	writel(512, dpi->regs + DPI_REQ_TH);
	writel(0, dpi->regs + DPI_CURSOR_CNTL);
	writel(0, dpi->regs + DPI_TMODE);
	writel(0x41, dpi->regs + DPI_GMC_CNTL);
	writel(addr, dpi->regs + DPI_FB_ADDR);
	writel(pitch, dpi->regs + DPI_FB_PITCH);
	ret = mt8377_dpi_test_start(dpi, plane->fb, addr, pitch);
	if (ret)
		goto disable_engine;

	mt8377_dpi_set_buffer(dpi, plane);
	dpi->enabled = true;
	enable_irq(dpi->irq);
	writel(1, dpi->regs + DPI_EN);
	dev_dbg(dpi->drm.dev, "DPI enabled %p4cc control %#x pitch %u\n",
		&plane->fb->format->format, readl(dpi->regs + DPI_CNTL),
		readl(dpi->regs + DPI_FB_PITCH));
	drm_crtc_vblank_on(output);
	mt8377_dpi_arm_event(output);
	return;

disable_engine:
	clk_bulk_disable_unprepare(dpi->num_clocks, dpi->clocks);
disable_pixel:
	clk_disable_unprepare(dpi->pixel);
drop_bw:
	icc_set_bw(dpi->memory, 0, 0);
put_runtime:
	pm_runtime_put(dpi->drm.dev);
fail:
	dev_err(dpi->drm.dev, "Cannot enable DPI: %d\n", ret);
	mt8377_dpi_complete_event(output);
}

static void mt8377_dpi_stop(struct mt8377_dpi *dpi)
{
	void __iomem *regs = dpi->regs;
	u32 active = readl(regs + DPI_STATUS);
	u32 status;
	int ret;

	/* Stop fetch and timing before withdrawing the bus vote and clocks. */
	writel(0, regs + DPI_EN);
	ret = readl_poll_timeout(regs + DPI_STATUS, status,
				 !(status & DPI_STATUS_BUSY), 10, 50000);
	if (ret)
		dev_warn_ratelimited(dpi->drm.dev, "DPI busy after disable (%#x)\n", status);
	dev_dbg(dpi->drm.dev, "DPI stop %#x -> %#x, fifo %#x/%#x, lost %u, sum %#x\n",
		active, status, readl(regs + DPI_MON_0), readl(regs + DPI_FIFO_SIZE),
		readl(regs + DPI_ERR_COUNTER), readl(regs + DPI_CKSUM));
}

/*
 * Quiesce firmware scanout and finish the DMA handoff in probe. Taking
 * the IOMMU group mutex on the first GEM mapping would be too late once
 * DRM clients can allocate concurrently.
 */
static int mt8377_dpi_handoff(struct mt8377_dpi *dpi)
{
	struct device *dev = dpi->drm.dev;
	int ret;

	if (IS_ENABLED(CONFIG_MTK_IOMMU_MT8377_DMA) &&
	    of_property_present(dev->of_node, "iommus") && !iommu_default_passthrough()) {
		if (!dev_dma_iommu(dev))
			return -ENODEV;
	} else if (dpi->pixel == dpi->pll) {
		return 0;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = mt8377_dpi_check_source(dpi);
	if (ret)
		goto put;
	/* Stop inherited scanout before changing either the pixel clock or DMA. */
	ret = clk_bulk_prepare_enable(dpi->num_clocks, dpi->clocks);
	if (ret)
		goto put;

	if (IS_ENABLED(CONFIG_MTK_IOMMU_MT8377_SELFTEST))
		dev_info(dev, "DPI handoff enable %#x, state %#x, FIFO %#x/%u\n",
			 readl(dpi->regs + DPI_EN), readl(dpi->regs + DPI_STATUS),
			 readl(dpi->regs + DPI_MON_0), readl(dpi->regs + DPI_FIFO_SIZE));
	mt8377_dpi_stop(dpi);
	if (!mt8377_dpi_idle(dpi))
		ret = -EBUSY;

#ifdef CONFIG_MTK_IOMMU_MT8377_DMA
	if (!ret && dev_dma_iommu(dev)) {
		struct iommu_domain *dom = iommu_get_domain_for_dev(dev);

		if (!dom || !iommu_is_dma_domain(dom))
			ret = -ENODEV;
		else
			ret = iommu_deferred_attach(dev, dom);
	}
#endif
	clk_bulk_disable_unprepare(dpi->num_clocks, dpi->clocks);
put:
	pm_runtime_put(dev);
	return ret;
}

static void mt8377_dpi_disable(struct drm_crtc *crtc, struct drm_atomic_commit *commit)
{
	struct mt8377_dpi *dpi = to_mt8377_dpi(crtc->dev);

	if (!dpi->enabled)
		goto complete;
	drm_crtc_vblank_off(crtc);
	disable_irq(dpi->irq);
	mt8377_dpi_stop(dpi);
	dpi->enabled = false;
	if (!mt8377_dpi_idle(dpi) || mt8377_dpi_test_stop(dpi)) {
		dev_err(dpi->drm.dev, "DPI failed to stop, retaining scanout and power\n");
		goto complete;
	}
	mt8377_dpi_set_buffer(dpi, NULL);
	clk_bulk_disable_unprepare(dpi->num_clocks, dpi->clocks);
	clk_disable_unprepare(dpi->pixel);
	icc_set_bw(dpi->memory, 0, 0);
	pm_runtime_put(dpi->drm.dev);
complete:
	if (!crtc->state->active)
		mt8377_dpi_complete_event(crtc);
}

static void mt8377_dpi_update(struct drm_plane *primary, struct drm_atomic_commit *commit)
{
	struct drm_plane_state *plane = drm_atomic_get_new_plane_state(commit, primary);
	struct mt8377_dpi *dpi = to_mt8377_dpi(primary->dev);
	struct drm_crtc *crtc = &dpi->crtc;
	dma_addr_t addr;
	u32 pitch;
	int ret;

	if (!dpi->enabled) {
		if (!crtc->state->active || !drm_atomic_crtc_needs_modeset(crtc->state))
			mt8377_dpi_complete_event(crtc);
		return;
	}
	if (!plane->fb)
		return;

#ifdef CONFIG_DRM_MEDIATEK_MT8377_M4U_TEST
	if (dpi->test_fb) {
		mt8377_dpi_complete_event(crtc);
		return;
	}
#endif
	ret = mt8377_dpi_scanout(plane, &addr, &pitch);
	if (ret) {
		/* Do not leave DPI fetching from a retiring framebuffer. */
		drm_err(&dpi->drm, "Cannot access scanout source: %d\n", ret);
		mt8377_dpi_disable(crtc, commit);
		mt8377_dpi_complete_event(crtc);
		return;
	}
	mt8377_dpi_set_buffer(dpi, plane);
	writel(addr, dpi->regs + DPI_FB_ADDR);
	writel(pitch, dpi->regs + DPI_FB_PITCH);
	/*
	 * An async flip of a packed source is complete once the copy is.
	 * DPI never fetches the client's buffer, and the commit tail still
	 * holds both packed buffers past the next vblank.
	 */
	if (crtc->state->async_flip && to_mt8377_plane_state(plane)->front)
		mt8377_dpi_complete_event(crtc);
	else
		mt8377_dpi_arm_event(crtc);
}

static int mt8377_dpi_enable_vblank(struct drm_crtc *crtc)
{
	struct mt8377_dpi *dpi = to_mt8377_dpi(crtc->dev);

	if (!dpi->enabled)
		return -EINVAL;
	writel(DPI_INT_VSYNC, dpi->regs + DPI_INT_ENABLE);
	return 0;
}

static void mt8377_dpi_disable_vblank(struct drm_crtc *crtc)
{
	struct mt8377_dpi *dpi = to_mt8377_dpi(crtc->dev);

	if (dpi->enabled)
		writel(0, dpi->regs + DPI_INT_ENABLE);
}

static irqreturn_t mt8377_dpi_irq(int irq, void *data)
{
	struct mt8377_dpi *dpi = data;
	u32 status = readl(dpi->regs + DPI_INT_STATUS);

	if (!(status & DPI_INT_VSYNC))
		return IRQ_NONE;
	writel(0, dpi->regs + DPI_INT_STATUS);
	drm_crtc_handle_vblank(&dpi->crtc);
	return IRQ_HANDLED;
}

static const struct drm_plane_funcs mt8377_dpi_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.atomic_create_state = mt8377_dpi_create_plane_state,
	.atomic_duplicate_state = mt8377_dpi_duplicate_plane_state,
	.atomic_destroy_state = mt8377_dpi_destroy_plane_state,
};

static const struct drm_plane_helper_funcs mt8377_dpi_plane_helper_funcs = {
	.prepare_fb = mt8377_dpi_prepare_fb,
	.cleanup_fb = mt8377_dpi_cleanup_fb,
	.begin_fb_access = mt8377_dpi_begin_fb_access,
	.end_fb_access = mt8377_dpi_end_fb_access,
	.atomic_check = mt8377_dpi_plane_check,
	.atomic_update = mt8377_dpi_update,
};

static const struct drm_crtc_funcs mt8377_dpi_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.destroy = drm_crtc_cleanup,
	.atomic_create_state = mt8377_dpi_create_crtc_state,
	.atomic_duplicate_state = mt8377_dpi_duplicate_crtc_state,
	.atomic_destroy_state = mt8377_dpi_destroy_crtc_state,
	.enable_vblank = mt8377_dpi_enable_vblank,
	.disable_vblank = mt8377_dpi_disable_vblank,
};

static const struct drm_crtc_helper_funcs mt8377_dpi_crtc_helper_funcs = {
	.mode_valid = mt8377_dpi_mode_valid,
	.atomic_check = mt8377_dpi_crtc_check,
	.atomic_enable = mt8377_dpi_enable,
	.atomic_disable = mt8377_dpi_disable,
};

static const struct drm_encoder_funcs mt8377_dpi_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int mt8377_dpi_atomic_check(struct drm_device *dev,
				   struct drm_atomic_commit *state)
{
	struct drm_plane_state *old, *new;
	struct drm_plane *plane;
	int i;

	/*
	 * A live address flip can retain the old fetch format. In particular,
	 * a transition from RGB565 to RGB888 can still fetch two bytes per
	 * pixel. Program format, address and pitch together with DPI
	 * disabled. Mark this before the helpers check the modeset and add
	 * affected connectors and bridges to the commit.
	 */
	for_each_oldnew_plane_in_state(state, plane, old, new, i) {
		struct drm_crtc_state *crtc;

		if (!old->fb || !new->fb || !new->crtc ||
		    mt8377_dpi_format(old->fb) == mt8377_dpi_format(new->fb))
			continue;

		crtc = drm_atomic_get_crtc_state(state, new->crtc);
		if (IS_ERR(crtc))
			return PTR_ERR(crtc);
		crtc->mode_changed = true;
	}

	return drm_atomic_helper_check(dev, state);
}

static const struct drm_mode_config_funcs mt8377_dpi_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = mt8377_dpi_atomic_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(mt8377_dpi_fops);

static const struct drm_driver mt8377_dpi_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.name = "mt8377-dpi",
	.desc = "MediaTek MT8377 DPI",
	.major = 1,
	.fops = &mt8377_dpi_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int mt8377_dpi_probe(struct platform_device *pdev)
{
	static const u32 formats[] = {
		DRM_FORMAT_RGB565, DRM_FORMAT_RGB888,
		DRM_FORMAT_XRGB8888, DRM_FORMAT_ARGB8888,
		DRM_FORMAT_XBGR8888, DRM_FORMAT_ABGR8888,
	};
	struct device *dev = &pdev->dev;
	struct drm_connector *connector;
	struct mt8377_dpi *dpi;
	int ret;

	dpi = devm_drm_dev_alloc(dev, &mt8377_dpi_driver, struct mt8377_dpi, drm);
	if (IS_ERR(dpi))
		return PTR_ERR(dpi);
	dpi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dpi->regs))
		return PTR_ERR(dpi->regs);
	dpi->memory = devm_of_icc_get(dev, "dma");
	if (IS_ERR(dpi->memory))
		return dev_err_probe(dev, PTR_ERR(dpi->memory), "Missing memory path\n");
	ret = mtk_smi_larb_link(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot link display arbiter\n");
	if (!of_property_present(dev->of_node, "mediatek,larb")) {
		/* Older DTs supply the two fabric gates directly. */
		dpi->clocks[dpi->num_clocks++].id = "larb-emi";
		dpi->clocks[dpi->num_clocks++].id = "larb";
	} else if (of_property_match_string(dev->of_node, "clock-names", "interface") >= 0) {
		/* Keep the top interface gate open from handoff through DMA stop. */
		dpi->clocks[dpi->num_clocks++].id = "interface";
	}
	dpi->clocks[dpi->num_clocks++].id = "engine";
	ret = devm_clk_bulk_get(dev, dpi->num_clocks, dpi->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "Missing engine or fabric clocks\n");
	dpi->pll = devm_clk_get(dev, "pll");
	if (IS_ERR(dpi->pll))
		return dev_err_probe(dev, PTR_ERR(dpi->pll), "Missing PLL\n");
	dpi->pixel = devm_clk_get_optional(dev, "pixel");
	if (IS_ERR(dpi->pixel))
		return dev_err_probe(dev, PTR_ERR(dpi->pixel), "Missing pixel clock\n");
	/* Older device trees connected the PLL directly. */
	if (!dpi->pixel)
		dpi->pixel = dpi->pll;
	dpi->mmsys = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,mmsys");
	if (IS_ERR(dpi->mmsys))
		return dev_err_probe(dev, PTR_ERR(dpi->mmsys), "Missing MMSYS\n");
	dpi->bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
	if (IS_ERR(dpi->bridge))
		return dev_err_probe(dev, PTR_ERR(dpi->bridge), "Missing output bridge\n");
	dpi->irq = platform_get_irq(pdev, 0);
	if (dpi->irq < 0)
		return dpi->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	/* PRIME imports need one contiguous DMA range for the scanout base. */
	dma_set_max_seg_size(dev, UINT_MAX);
	ret = drmm_mode_config_init(&dpi->drm);
	if (ret)
		return ret;
	dpi->drm.mode_config.funcs = &mt8377_dpi_mode_config_funcs;
	dpi->drm.mode_config.max_width = U16_MAX / 3;
	dpi->drm.mode_config.max_height = U16_MAX;
	dpi->drm.mode_config.async_page_flip = true;
	ret = drm_universal_plane_init(&dpi->drm, &dpi->plane, 0,
				       &mt8377_dpi_plane_funcs, formats, ARRAY_SIZE(formats),
				       NULL, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&dpi->plane, &mt8377_dpi_plane_helper_funcs);
	/* The sole plane drives RGB directly and ignores pixel alpha. */
	ret = drm_plane_create_blend_mode_property(&dpi->plane,
						   BIT(DRM_MODE_BLEND_PIXEL_NONE));
	if (ret)
		return ret;

	ret = drm_crtc_init_with_planes(&dpi->drm, &dpi->crtc, &dpi->plane, NULL,
					&mt8377_dpi_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&dpi->crtc, &mt8377_dpi_crtc_helper_funcs);

	ret = drm_encoder_init(&dpi->drm, &dpi->encoder, &mt8377_dpi_encoder_funcs,
			       DRM_MODE_ENCODER_NONE, NULL);
	if (ret)
		return ret;
	dpi->encoder.possible_crtcs = drm_crtc_mask(&dpi->crtc);
	ret = drm_bridge_attach(&dpi->encoder, dpi->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;
	connector = drm_bridge_connector_init(&dpi->drm, &dpi->encoder);
	if (IS_ERR(connector))
		return PTR_ERR(connector);
	ret = drm_vblank_init(&dpi->drm, 1);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, dpi->irq, mt8377_dpi_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), dpi);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = drm_mode_config_create_initial_state(&dpi->drm);
	if (ret)
		return ret;
	ret = mt8377_dpi_handoff(dpi);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot take ownership of DPI DMA\n");
	platform_set_drvdata(pdev, dpi);
	ret = drm_dev_register(&dpi->drm, 0);
	if (ret)
		return ret;
	drm_client_setup_with_fourcc(&dpi->drm, DRM_FORMAT_RGB565);
	return 0;
}

static void mt8377_dpi_shutdown(struct platform_device *pdev)
{
	struct mt8377_dpi *dpi = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&dpi->drm);
}

static void mt8377_dpi_remove(struct platform_device *pdev)
{
	struct mt8377_dpi *dpi = platform_get_drvdata(pdev);

	drm_dev_unregister(&dpi->drm);
	mt8377_dpi_shutdown(pdev);
}

static int mt8377_dpi_suspend(struct device *dev)
{
	struct mt8377_dpi *dpi = dev_get_drvdata(dev);
	int ret;

	ret = drm_mode_config_helper_suspend(&dpi->drm);
	if (!ret && dpi->scanout) {
		drm_mode_config_helper_resume(&dpi->drm);
		return -EBUSY;
	}
	return ret;
}

static int mt8377_dpi_resume(struct device *dev)
{
	struct mt8377_dpi *dpi = dev_get_drvdata(dev);

	return drm_mode_config_helper_resume(&dpi->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt8377_dpi_pm_ops, mt8377_dpi_suspend,
			      mt8377_dpi_resume);

static const struct of_device_id mt8377_dpi_match[] = {
	{ .compatible = "mediatek,mt8377-dpi" },
	{ .compatible = "mediatek,mt6577-dpi" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_dpi_match);

static struct platform_driver mt8377_dpi_platform_driver = {
	.probe = mt8377_dpi_probe,
	.remove = mt8377_dpi_remove,
	.shutdown = mt8377_dpi_shutdown,
	.driver = {
		.name = "mt8377-dpi",
		.of_match_table = mt8377_dpi_match,
		.pm = pm_sleep_ptr(&mt8377_dpi_pm_ops),
	},
};

drm_module_platform_driver(mt8377_dpi_platform_driver);

MODULE_DESCRIPTION("MediaTek MT8377 DPI display controller");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
