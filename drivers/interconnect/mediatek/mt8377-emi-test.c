// SPDX-License-Identifier: GPL-2.0-only
/* Manual MT8377 bandwidth, admission and idle interconnect tests. */
#include <dt-bindings/interconnect/mediatek,mt8377.h>
#include <kunit/device.h>
#include <kunit/resource.h>
#include <kunit/test.h>
#include <linux/delay.h>
#include <linux/interconnect-provider.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <soc/mediatek/mt8377-bus.h>

#include "../internal.h"

#define SMI_HIGH_PRIORITY	0xa00
#define SMI_FILTER(n)		(0xa04 + (n) * 4)

static const struct {
	const char *name;
	unsigned int id;
	u32 avg;
	u32 peak;
} requests[] = {
	{ "larb0", MT8377_MASTER_LARB0, 250000, 375000 },
	{ "larb2", MT8377_MASTER_LARB2, 125000, 250000 },
	{ "larb1", MT8377_MASTER_LARB1, 112500, 150000 },
	{ "larb3", MT8377_MASTER_LARB3, 250000, 300000 },
	{ "cpu-axi", MT8377_MASTER_CPU, 1000000, 2000000 },
};

struct mt8377_test {
	struct icc_node **nodes;
	struct icc_path *paths[ARRAY_SIZE(requests)];
	struct platform_device *smi;
	struct platform_device *dramc;
	void __iomem *smi_base;
	void __iomem *emi_base;
	bool active;
};

static void mt8377_test_release(void *arg)
{
	struct mt8377_test *ctx = arg;
	int i;

	for (i = ARRAY_SIZE(requests) - 1; i >= 0; i--)
		if (!IS_ERR_OR_NULL(ctx->paths[i]))
			icc_put(ctx->paths[i]);
	if (ctx->smi_base)
		iounmap(ctx->smi_base);
	if (ctx->emi_base)
		iounmap(ctx->emi_base);
	if (ctx->active)
		pm_runtime_put(&ctx->smi->dev);
	platform_device_put(ctx->smi);
	platform_device_put(ctx->dramc);
}

static struct platform_device *mt8377_test_device(struct device_node *np, const char *prop)
{
	struct device_node *target __free(device_node) = of_parse_phandle(np, prop, 0);

	return target ? of_find_device_by_node(target) : NULL;
}

static int mt8377_test_prepare(struct mt8377_test *ctx, struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "mediatek,mt8377-emi");
	struct of_phandle_args spec = {
		.np = np, .args_count = 1, .args = { MT8377_DRAM },
	};
	struct icc_node_data *dst __free(kfree) = NULL;
	struct icc_onecell_data *data;
	struct icc_node *lcd;
	unsigned int i;

	if (!np || system_state != SYSTEM_RUNNING)
		return -ENODEV;
	dst = of_icc_get_from_provider(&spec);
	if (IS_ERR(dst))
		return PTR_ERR(no_free_ptr(dst));
	data = dst->node->provider->data;
	ctx->nodes = data->nodes;
	ctx->smi = mt8377_test_device(np, "mediatek,smi");
	ctx->dramc = mt8377_test_device(np, "mediatek,dramc");
	if (!ctx->smi || !ctx->dramc)
		return -ENODEV;

	/* Only the display and a smaller peripheral peak may be active. */
	lcd = ctx->nodes[MT8377_MASTER_LARB1];
	if (!lcd->avg_bw || lcd->avg_bw != dst->node->avg_bw ||
	    !lcd->peak_bw || lcd->peak_bw != dst->node->peak_bw ||
	    pm_runtime_get_if_active(&ctx->smi->dev) <= 0)
		return -EBUSY;
	ctx->active = true;
	ctx->smi_base = of_iomap(ctx->smi->dev.of_node, 0);
	ctx->emi_base = of_iomap(np, 0);
	if (!ctx->smi_base || !ctx->emi_base)
		return -ENOMEM;
	if (readl(ctx->emi_base + EMI_ARB(0)) != 0x4000 ||
	    readl(ctx->smi_base + SMI_HIGH_PRIORITY))
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(requests); i++) {
		struct icc_node *src = ctx->nodes[requests[i].id];

		if (src != lcd && (src->avg_bw || src->peak_bw))
			return -EBUSY;
		ctx->paths[i] = icc_get(dev, src->name, dst->node->name);
		if (IS_ERR_OR_NULL(ctx->paths[i]))
			return ctx->paths[i] ? PTR_ERR(ctx->paths[i]) : -ENODEV;
	}
	return 0;
}

/* Observe both grant banks and the DDR request after the core returns. */
static void mt8377_test_snapshot(struct kunit *test, const char *name,
				 u32 avg, u32 peak, int err)
{
	struct mt8377_test *ctx = test->priv;
	struct icc_node *dram = ctx->nodes[MT8377_DRAM];
	u32 smi[4], emi[EMI_NR_MASTERS];
	unsigned int i;
	s32 min_khz;

	for (i = 0; i < ARRAY_SIZE(smi); i++)
		smi[i] = readl(ctx->smi_base + SMI_FILTER(i));
	for (i = 0; i < ARRAY_SIZE(emi); i++)
		emi[i] = readl(ctx->emi_base + EMI_ARB(i));
	min_khz = dev_pm_qos_read_value(&ctx->dramc->dev, DEV_PM_QOS_MIN_FREQUENCY);
	kunit_info(test, "VOTE %s avg=%u peak=%u err=%d smi=%08x,%08x,%08x,%08x,%08x emi=%08x,%08x,%08x,%08x,%08x,%08x,%08x khz=%d\n",
		   name, avg, peak, err, readl(ctx->smi_base + SMI_HIGH_PRIORITY),
		   smi[0], smi[1], smi[2], smi[3], emi[0], emi[1], emi[2],
		   emi[3], emi[4], emi[5], emi[6], min_khz);
	KUNIT_EXPECT_EQ(test, min_khz, DIV_ROUND_UP(max(dram->avg_bw, dram->peak_bw),
						    EMI_BYTES_PER_CYCLE));
}

static void mt8377_test_vote(struct kunit *test, unsigned int i, u32 avg, u32 peak, int expected)
{
	struct mt8377_test *ctx = test->priv;
	int ret = icc_set_bw(ctx->paths[i], avg, peak);

	mt8377_test_snapshot(test, requests[i].name, avg, peak, ret);
	KUNIT_EXPECT_EQ(test, ret, expected);
}

static void mt8377_test_reenable(struct kunit *test)
{
	struct mt8377_test *ctx = test->priv;
	struct icc_path *path = ctx->paths[3];
	u32 avg = requests[3].avg, peak = requests[3].peak;
	int ret;

	/* A sleeping consumer can change its request without reserving the bus. */
	ret = icc_disable(path);
	mt8377_test_snapshot(test, "larb3-off", 0, 0, ret);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ret = icc_set_bw(path, 1100000, 1100000);
	mt8377_test_snapshot(test, "larb3-store", 1100000, 1100000, ret);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ret = icc_enable(path);
	mt8377_test_snapshot(test, "larb3-enable", 1100000, 1100000, ret);
	KUNIT_ASSERT_EQ(test, ret, -ERANGE);

	/* The rejected request must stay out of a different client's aggregate. */
	mt8377_test_vote(test, 2, 0, 0, 0);
	mt8377_test_vote(test, 2, requests[2].avg, requests[2].peak, 0);
	ret = icc_set_bw(path, avg, peak);
	mt8377_test_snapshot(test, "larb3-store", avg, peak, ret);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ret = icc_enable(path);
	mt8377_test_snapshot(test, "larb3-enable", avg, peak, ret);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static void mt8377_icc_votes(struct kunit *test)
{
	static const unsigned int ids[] = { MT8377_MASTER_LARB1, MT8377_SMI, MT8377_DRAM };
	struct mt8377_test *ctx;
	struct device *dev;
	int i;

	dev = kunit_device_register(test, "mt8377-icc-consumer");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	test->priv = ctx;
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, mt8377_test_release, ctx), 0);
	KUNIT_ASSERT_EQ(test, mt8377_test_prepare(ctx, dev), 0);
	mt8377_test_snapshot(test, "baseline", 0, 0, 0);
	for (i = 0; i < ARRAY_SIZE(requests); i++)
		mt8377_test_vote(test, i, requests[i].avg, requests[i].peak, 0);

	/* Sum of SMI averages, sum of DDR averages, then a single AXI peak. */
	mt8377_test_vote(test, 3, 1100000, 1100000, -ERANGE);
	mt8377_test_vote(test, 4, 2200000, 2200000, -ERANGE);
	mt8377_test_vote(test, 0, 250000, 1334667, -ERANGE);
	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		struct icc_node *node = ctx->nodes[ids[i]];

		kunit_info(test, "%s %u %u\n", node->name, node->avg_bw, node->peak_bw);
	}
	/* Drop the CPU request so only the SMI limit rejects reactivation. */
	mt8377_test_vote(test, 4, 0, 0, 0);
	mt8377_test_reenable(test);
	for (i = ARRAY_SIZE(requests) - 2; i >= 0; i--)
		mt8377_test_vote(test, i, 0, 0, 0);

	/* DDR3 at MAINPLL / 3, rounded down to whole kHz for PM QoS. */
	mt8377_test_vote(test, 4, 0, 2669328, 0);
	mt8377_test_vote(test, 4, 0, 2669329, -ERANGE);
	mt8377_test_vote(test, 4, 0, 0, 0);
}

static struct kunit_case mt8377_icc_cases[] = {
	KUNIT_CASE(mt8377_icc_votes),
	{}
};

static struct kunit_suite mt8377_icc_suite = {
	.name = "mt8377-icc",
	.test_cases = mt8377_icc_cases,
};

#define TOPAXI_SI4		0x210
#define TOPAXI_PROT_EN		0x220
#define TOPAXI_PROT_STA		0x224
#define TOPAXI_MM_EMI		BIT(4)
#define TOPAXI_MM_READY		BIT(20)

/* Observe the live DPI reader. Never touch MM registers during protection. */
#define DPI_ERR_COUNTER	0xa4
#define DPI_FIFO_PTR	0xb0
#define DPI_FIFO_SIZE	0xb4

struct mt8377_mm_window {
	u32 fifo, ptr, before, head, first, last, both, either, ticks;
	u32 trans, beats, after, end, size, resumed;
	u64 ns;
};

static int mt8377_mm_sample(void __iomem *top, void __iomem *emi,
			    void __iomem *dpi, struct mt8377_mm_window *p, bool protect)
{
	u32 start, tx, beats, status, request, cleared;
	unsigned long flags;
	int i, ret = 0;
	u64 begin;

	local_irq_save(flags);
	p->ptr = readl(dpi + DPI_FIFO_PTR);
	p->fifo = readl(dpi + DPI_FIFO_SIZE);
	if (p->fifo < 448 || p->fifo > 512) {
		ret = -EAGAIN;
		goto done;
	}

	/* Match the same busy indication in the test and both controls. */
	for (i = 0; i < 128; i++) {
		p->before = readl(top + TOPAXI_PROT_STA);
		if (p->before != 0x7ff)
			break;
	}
	if (p->before != 0x7ef) {
		ret = p->before == 0x7ff ? -EAGAIN : -EBUSY;
		goto done;
	}

	/*
	 * No other protection user in this eMMC-disabled RAM test. Use
	 * bounded direct accesses for the pulse. Only touch bit 4 and
	 * never wait for an MM register, interrupt or idle transition.
	 */
	begin = ktime_get_mono_fast_ns();
	if (readl(top + TOPAXI_PROT_EN)) {
		ret = -EBUSY;
		goto done;
	}
	if (protect)
		writel(TOPAXI_MM_EMI, top + TOPAXI_PROT_EN);
	request = readl(top + TOPAXI_PROT_EN);
	p->head = readl(top + TOPAXI_PROT_STA);
	p->first = readl(top + TOPAXI_PROT_STA);
	p->either = p->both = p->first;
	start = readl(emi + 0x408);
	beats = readl(emi + 0x428);
	tx = readl(emi + 0x418);
	for (i = 0; i < 5; i++) {
		status = readl(top + TOPAXI_PROT_STA);
		p->either |= status;
		p->both &= status;
	}
	p->trans = readl(emi + 0x418) - tx;
	p->beats = readl(emi + 0x428) - beats;
	p->ticks = readl(emi + 0x408) - start;
	p->last = readl(top + TOPAXI_PROT_STA);
	p->either |= p->last;
	p->both &= p->last;
	cleared = readl(top + TOPAXI_PROT_EN) & ~TOPAXI_MM_EMI;
	if (protect)
		writel(cleared, top + TOPAXI_PROT_EN);
	cleared = readl(top + TOPAXI_PROT_EN);
	p->ns = ktime_get_mono_fast_ns() - begin;
	if (cleared || request != (protect ? TOPAXI_MM_EMI : 0)) {
		ret = -EIO;
		goto done;
	}
	ret = readl_poll_timeout_atomic(top + TOPAXI_PROT_STA, p->after,
					!(p->after & TOPAXI_MM_READY), 0, 100);
	if (ret)
		goto done;
	p->size = readl(dpi + DPI_FIFO_SIZE);
	p->end = readl(dpi + DPI_FIFO_PTR);
	p->resumed = readl(emi + 0x418) - tx - p->trans;
done:
	local_irq_restore(flags);
	return ret;
}

static void mt8377_mm_display_put(void *data)
{
	struct platform_device *pdev = data;

	pm_runtime_put(&pdev->dev);
	platform_device_put(pdev);
}

/* Read-only console DMA, no GPU traffic and no new DMA mappings. */
static void mt8377_mm_reads(struct kunit *test)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "mediatek,mt8377-dpi");
	unsigned int i, tries, controls = 0;
	struct platform_device *display;
	void __iomem *emi, *sc, *dpi, *top;
	struct regmap *map;
	struct device *dev;
	u32 gate, val, fb;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc) || !np) {
		kunit_skip(test, "requires the isolated manual diagnostic");
		return;
	}

	dev = kunit_device_register(test, "mt8377-mm-reads");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	map = syscon_regmap_lookup_by_compatible("mediatek,mt8377-infracfg");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, map);
	display = of_find_device_by_node(np);
	KUNIT_ASSERT_NOT_NULL(test, display);
	if (pm_runtime_get_if_active(&display->dev) <= 0) {
		platform_device_put(display);
		KUNIT_FAIL(test, "display not active");
		return;
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, mt8377_mm_display_put, display), 0);
	sc = devm_ioremap(dev, 0xc0006000, SZ_4K);
	emi = devm_ioremap(dev, 0xc0003000, SZ_4K);
	dpi = devm_ioremap(dev, 0xc208c000, 0xb8);
	top = devm_ioremap(dev, 0xc0001000, SZ_4K);
	KUNIT_ASSERT_NOT_NULL(test, top);
	KUNIT_ASSERT_NOT_NULL(test, sc);
	KUNIT_ASSERT_NOT_NULL(test, emi);
	KUNIT_ASSERT_NOT_NULL(test, dpi);
	KUNIT_ASSERT_EQ(test, regmap_read(map, TOPAXI_SI4, &val), 0);
	KUNIT_ASSERT_EQ(test, val, 0x010000fc);
	KUNIT_ASSERT_EQ(test, readl(sc + 0x520), 0x1f);
	KUNIT_ASSERT_EQ(test, readl(dpi), 1);
	KUNIT_ASSERT_EQ(test, readl(dpi + 4) & BIT(4), 0);
	KUNIT_ASSERT_EQ(test, readl(dpi + 0x10), 0x03000400);
	KUNIT_ASSERT_EQ(test, readl(dpi + 0x34), 2048);
	KUNIT_ASSERT_EQ(test, readl(dpi + DPI_ERR_COUNTER), 0);
	fb = readl(dpi + 0x30);
	KUNIT_ASSERT_NE(test, fb, 0);
	kunit_info(test, "console=%x control=%x bmen=%x id=%x priority=%x acp=%x\n",
		   fb, readl(dpi + 4), readl(emi + 0x400), readl(emi + 0x4e8),
		   readl(emi + 0x4e0), readl(top + 0xf04));

	/* Start with controls and bracket each pulse with unprotected windows. */
	for (i = 0; i < 21; i++) {
		struct mt8377_mm_window p = {};
		bool protect = i > 3 && i % 3 == 1;
		u32 lost;

		KUNIT_ASSERT_EQ(test, readl(sc + 0x520), 0x1f);
		KUNIT_ASSERT_EQ(test, regmap_read(map, 0x20, &gate), 0);
		KUNIT_ASSERT_EQ(test, gate, 0x1d40);
		KUNIT_ASSERT_EQ(test, regmap_read(map, TOPAXI_PROT_EN, &val), 0);
		KUNIT_ASSERT_EQ(test, val, 0);
		KUNIT_ASSERT_EQ(test, readl(dpi + 0x30), fb);
		KUNIT_ASSERT_EQ(test, readl(dpi + DPI_ERR_COUNTER), 0);
		/* perf owns and programs slot 0 for multimedia reads. */
		KUNIT_ASSERT_EQ(test, readl(emi + 0x400) & 0xff7f0133, 0x400011);
		KUNIT_ASSERT_EQ(test, readl(emi + 0x4e8) & BIT(0), 0);
		KUNIT_ASSERT_EQ(test, readl(emi + 0x4e0) & BIT(0), 0);
		if (protect)
			KUNIT_ASSERT_GE(test, controls, 2);

		for (tries = 0; tries < 40; tries++) {
			ret = mt8377_mm_sample(top, emi, dpi, &p, protect);
			if (ret != -EAGAIN)
				break;
			usleep_range(60, 120);
		}
		kunit_info(test, "i=%u protect=%u status=%x,%x,%x,%x and=%x or=%x after=%x cycles=%u tx=%u words=%u next=%u ns=%llu fifo=%u,%u ptr=%x,%x ret=%d\n",
			   i, protect, p.before, p.head, p.first, p.last, p.both, p.either,
			   p.after, p.ticks, p.trans, p.beats, p.resumed, p.ns, p.fifo, p.size,
			   p.ptr, p.end, ret);
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_ASSERT_EQ(test, regmap_read(map, TOPAXI_PROT_EN, &val), 0);
		KUNIT_ASSERT_EQ(test, val, 0);
		KUNIT_ASSERT_EQ(test, p.after | TOPAXI_MM_EMI, 0x7ff);
		KUNIT_ASSERT_LT(test, p.ns, 6000);
		KUNIT_ASSERT_GE(test, p.size, 256);
		if (!protect && p.trans)
			controls++;
		usleep_range(200, 400);
		lost = readl(dpi + DPI_ERR_COUNTER);
		KUNIT_ASSERT_EQ(test, lost, 0);
		KUNIT_ASSERT_EQ(test, readl(dpi), 1);
	}
	KUNIT_EXPECT_EQ(test, readl(sc + 0x520), 0x1f);
	KUNIT_EXPECT_EQ(test, readl(dpi + 0x30), fb);
	KUNIT_EXPECT_EQ(test, readl(dpi + DPI_ERR_COUNTER), 0);
}

static struct kunit_case mt8377_read_cases[] = {
	KUNIT_CASE(mt8377_mm_reads),
	{}
};

static struct kunit_suite mt8377_read_suite = {
	.name = "mt8377-mm-reads",
	.test_cases = mt8377_read_cases,
};

/* Characterize the idle handshake only. Neither MM domain may be active. */
static void mt8377_mm_protect(struct kunit *test)
{
	struct device_node *np __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	u32 si4, gate, enable, before, held = 0, after = 0, request = 0;
	struct regmap *map;
	struct device *dev;
	void __iomem *sc;
	int ret, release;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !np || of_device_is_available(np)) {
		kunit_skip(test, "requires the manual eMMC-disabled diagnostic");
		return;
	}

	map = syscon_regmap_lookup_by_compatible("mediatek,mt8377-infracfg");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, map);
	dev = kunit_device_register(test, "mt8377-mm-protect");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sc = devm_ioremap(dev, 0xc0006000, SZ_4K);
	KUNIT_ASSERT_NOT_NULL(test, sc);
	KUNIT_ASSERT_EQ(test, readl(sc + 0x520), 0xf);
	KUNIT_ASSERT_EQ(test, readl(sc + 0x210), 0x19a);
	KUNIT_ASSERT_EQ(test, readl(sc + 0x214), 0x19a);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x20, &gate), 0);
	KUNIT_ASSERT_EQ(test, gate, 0x1fe0);
	KUNIT_ASSERT_EQ(test, regmap_read(map, TOPAXI_SI4, &si4), 0);
	KUNIT_ASSERT_EQ(test, si4, 0x010000fc);
	KUNIT_ASSERT_EQ(test, regmap_read(map, TOPAXI_PROT_EN, &enable), 0);
	KUNIT_ASSERT_EQ(test, enable, 0);
	KUNIT_ASSERT_EQ(test, regmap_read(map, TOPAXI_PROT_STA, &before), 0);
	KUNIT_ASSERT_EQ(test, before, 0x7ff);

	/* No assertion or early exit between request and release. */
	ret = regmap_set_bits(map, TOPAXI_PROT_EN, TOPAXI_MM_EMI);
	if (!ret)
		ret = regmap_read(map, TOPAXI_PROT_EN, &request);
	if (!ret)
		ret = regmap_read_poll_timeout(map, TOPAXI_PROT_STA, held,
					       held & TOPAXI_MM_READY, 1, 1000);
	release = regmap_clear_bits(map, TOPAXI_PROT_EN, TOPAXI_MM_EMI);
	if (!release)
		release = regmap_read_poll_timeout(map, TOPAXI_PROT_STA, after,
						   !(after & TOPAXI_MM_READY), 1, 1000);
	kunit_info(test, "request=%x status=%x,%x,%x result=%d,%d\n",
		   request, before, held, after, ret, release);
	KUNIT_ASSERT_EQ(test, release, 0);
	KUNIT_ASSERT_EQ(test, regmap_read(map, TOPAXI_PROT_EN, &enable), 0);
	KUNIT_ASSERT_EQ(test, enable, 0);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, request, TOPAXI_MM_EMI);
	KUNIT_EXPECT_EQ(test, held, before | TOPAXI_MM_READY);
	KUNIT_EXPECT_EQ(test, after, before);
	KUNIT_EXPECT_EQ(test, readl(sc + 0x520), 0xf);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x20, &gate), 0);
	KUNIT_EXPECT_EQ(test, gate, 0x1fe0);
	KUNIT_ASSERT_EQ(test, regmap_read(map, TOPAXI_SI4, &si4), 0);
	KUNIT_EXPECT_EQ(test, si4, 0x010000fc);
}

static struct kunit_case mt8377_protect_cases[] = {
	KUNIT_CASE(mt8377_mm_protect),
	{}
};

static struct kunit_suite mt8377_protect_suite = {
	.name = "mt8377-mm-protect",
	.test_cases = mt8377_protect_cases,
};
kunit_test_suites(&mt8377_icc_suite, &mt8377_protect_suite, &mt8377_read_suite);
