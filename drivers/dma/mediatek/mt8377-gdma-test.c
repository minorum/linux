// SPDX-License-Identifier: GPL-2.0-only
/* Measure the read-side delay of an idle APDMA copy channel. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#define GDMA_FLAG		0x00
#define GDMA_IRQ_EN		0x04
#define GDMA_START		0x08
#define GDMA_RESET		0x0c
#define GDMA_STOP		0x10
#define GDMA_FLUSH		0x14
#define GDMA_CON		0x18
#define GDMA_SLOW_EN		BIT(2)
#define GDMA_SLOW_COUNT		GENMASK(14, 5)
#define GDMA_BURST		GENMASK(18, 16)
#define GDMA_SRC		0x1c
#define GDMA_DST		0x20
#define GDMA_LEN		0x24
#define GDMA_WRAP_LEN		0x28
#define GDMA_JUMP		0x2c
#define GDMA_BUFFER		0x30
#define GDMA_CONNECT		0x34
#define GDMA_DEBUG		0x50

#define GUARD_SIZE		64
#define COPY_SIZE		SZ_16K
#define STRIDE			(COPY_SIZE + 2 * GUARD_SIZE)

/* Interleave short and long delays to distinguish the slope from drift. */
static const u16 delays[] = { 0, 128, 384, 640, 896, 1023, 768, 512, 256, 64 };
#define ARENA_SIZE		(2 * STRIDE * ARRAY_SIZE(delays))

struct mt8377_copy {
	struct clk *clk;
	void __iomem *base;
	void *prepared;
	void *arena;
	dma_addr_t phys;
	bool watched;
};

static bool mt8377_copy_unused(void __iomem *base)
{
	static const u8 empty[] = {
		GDMA_FLAG, GDMA_IRQ_EN, GDMA_START, GDMA_RESET, GDMA_STOP, GDMA_FLUSH,
		GDMA_CON, GDMA_SRC, GDMA_DST, GDMA_LEN, GDMA_WRAP_LEN, GDMA_JUMP,
		GDMA_BUFFER, GDMA_CONNECT,
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(empty); i++)
		if (readl(base + empty[i]))
			return false;
	return readl(base + GDMA_DEBUG) == 0x13;
}

static int mt8377_copy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8377_copy *copy;
	int ret;

	if (!of_machine_is_compatible("modecom,freetab8001") || device_iommu_mapped(dev))
		return -ENODEV;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	copy = devm_kzalloc(dev, sizeof(*copy), GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	copy->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(copy->base))
		return PTR_ERR(copy->base);
	copy->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(copy->clk))
		return dev_err_probe(dev, PTR_ERR(copy->clk), "Missing APDMA clock\n");
	platform_set_drvdata(pdev, copy);
	return 0;
}

static const struct of_device_id mt8377_copy_match[] = {
	{ .compatible = "linux,mt8377-gdma-test" },
	{}
};

static struct platform_driver mt8377_copy_driver = {
	.probe = mt8377_copy_probe,
	.driver = {
		.name = "mt8377-gdma-test",
		.of_match_table = mt8377_copy_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt8377_copy_driver);

static u32 mt8377_copy_pattern(unsigned int slot, unsigned int i)
{
	return (slot * (COPY_SIZE / sizeof(u32)) + i) * 0x9e3779b9U ^ 0xb9462f51;
}

static bool mt8377_copy_matches(const u32 *src, const u32 *dst, unsigned int slot,
				unsigned int len)
{
	unsigned int tail = COPY_SIZE - len + GUARD_SIZE;
	unsigned int i;

	for (i = 0; i < len / sizeof(*src); i++)
		if (src[i] != mt8377_copy_pattern(slot, i) || dst[i] != src[i])
			return false;
	return !memchr_inv((const u8 *)src - GUARD_SIZE, 0xa5, GUARD_SIZE) &&
	       !memchr_inv((const u8 *)src + len, 0xa5, tail) &&
	       !memchr_inv((const u8 *)dst - GUARD_SIZE, 0xa5, GUARD_SIZE) &&
	       !memchr_inv((const u8 *)dst + len, 0xa5, tail);
}

static unsigned int mt8377_copy_len(unsigned int burst)
{
	/* With code 6 keep each source range within one 4 KiB page. */
	return burst == 7 ? SZ_1K : COPY_SIZE;
}

/* A separately selected observer for EMI slot zero, PERI writes only. */
#define PERI_REQUEST	0x220
#define PERI_STATUS	0x224
#define PERI_EMI	BIT(2)
#define PERI_READY	BIT(18)
#define EMI_BMEN	0x400
#define EMI_BCNT	0x408
#define EMI_TACT	0x410
#define EMI_TX		0x418
#define EMI_WORDS	0x428
#define DRAMC_R2R_PAGE_HIT	0x280

struct mt8377_copy_path {
	void __iomem *top;
	void __iomem *emi;
	void __iomem *dram;
	bool hold;
	bool missed;
};

/*
 * Bracket DRAMC counters with two global EMI transaction counts. This
 * samples the existing perf session without pausing it. The snapshots
 * need no protection request and confer no authority to free memory.
 */
struct mt8377_cmd_sample {
	u32 first, last, tx, words, ticks;
	u32 transition[4];
};

static bool mt8377_cmd_running(struct mt8377_copy_path *path)
{
	return (readl(path->emi + EMI_BMEN) & 0xff7f0133) == 0x40021 &&
	       !((readl(path->emi + 0x4e8) | readl(path->emi + 0x4e0)) & BIT(0));
}

static void mt8377_cmd_sample(struct mt8377_copy_path *path, struct mt8377_cmd_sample *s)
{
	void __iomem *base = path->dram + DRAMC_R2R_PAGE_HIT;
	unsigned long flags;
	int i;

	local_irq_save(flags);
	s->ticks = readl(path->emi + EMI_BCNT);
	s->first = readl(path->emi + EMI_TACT);
	/* Each transition has page hit, page miss and interbank counters. */
	for (i = 0; i < ARRAY_SIZE(s->transition); i++, base += 12) {
		u32 count = readl(base);

		count += readl(base + 4);
		s->transition[i] = count + readl(base + 8);
	}
	s->last = readl(path->emi + EMI_TACT);
	s->tx = readl(path->emi + EMI_TX);
	s->words = readl(path->emi + EMI_WORDS);
	local_irq_restore(flags);
}

static void mt8377_cmd_report(struct kunit *test, unsigned int slot, const char *phase,
			       const struct mt8377_cmd_sample *a, const struct mt8377_cmd_sample *b)
{
	kunit_info(test, "cmd=%u %s cycles=%u all=%u/%u peri=%u/%u rr=%u rw=%u wr=%u ww=%u\n",
		   slot, phase, b->ticks - a->ticks, b->first - a->last, b->last - a->first,
		   b->tx - a->tx, b->words - a->words, b->transition[0] - a->transition[0],
		   b->transition[1] - a->transition[1], b->transition[2] - a->transition[2],
		   b->transition[3] - a->transition[3]);
}

struct mt8377_copy_sample {
	u32 pre, head, first, last, after, request, cleared;
	u32 base_tx, base_words, pos, tx, words, ticks;
	u64 ns;
};

static int mt8377_peri_idle(struct kunit *test, struct mt8377_copy_path *path)
{
	void __iomem *top = path->top, *emi = path->emi;
	u32 before, req, held = 0, after = 0, tx, words;
	unsigned long flags;
	int ret, release;

	/* No other control bit may change. DPI reads can toggle idle bit 4. */
	if (readl(top + PERI_REQUEST) ||
	    (readl(emi + EMI_BMEN) & 0xff7f0133) != 0x40021 ||
	    ((readl(emi + 0x4e8) | readl(emi + 0x4e0)) & BIT(0)))
		return -EBUSY;
	before = readl(top + PERI_STATUS);
	if ((before | BIT(4)) != 0x7ff)
		return -EBUSY;
	tx = readl(emi + EMI_TX);
	words = readl(emi + EMI_WORDS);
	local_irq_save(flags);
	writel(PERI_EMI, top + PERI_REQUEST);
	req = readl(top + PERI_REQUEST);
	ret = readl_poll_timeout_atomic(top + PERI_STATUS, held, held & PERI_READY, 0, 20);
	writel(readl(top + PERI_REQUEST) & ~PERI_EMI, top + PERI_REQUEST);
	release = readl_poll_timeout_atomic(top + PERI_STATUS, after, !(after & PERI_READY), 0, 20);
	local_irq_restore(flags);
	kunit_info(test, "idle=%x,%x,%x request=%x bmen=%x result=%d,%d\n",
		   before, held, after, req, readl(emi + EMI_BMEN), ret, release);
	if (ret || release || req != PERI_EMI || readl(top + PERI_REQUEST) ||
	    (held | BIT(4)) != (0x7ff | PERI_READY) || (after | BIT(4)) != 0x7ff ||
	    readl(emi + EMI_TX) != tx || readl(emi + EMI_WORDS) != words)
		return -EIO;
	return 0;
}

/*
 * An ordinary unthrottled transfer lasts about 145 us. Wait for 64 of
 * 512 transactions, then sample the counters away from both ends.
 * Never access the PERI bus while protection is requested.
 */
static void mt8377_peri_sample(struct mt8377_copy_path *path,
				struct mt8377_copy_sample *p, bool hold)
{
	void __iomem *top = path->top, *emi = path->emi;
	u32 pos, start, tx, words, enable;
	unsigned long flags;
	u64 begin;
	int i;

	if (readl_poll_timeout_atomic(emi + EMI_TX, pos, pos - p->base_tx >= 64, 0, 100))
		return;

	local_irq_save(flags);
	for (i = 0; i < 32; i++) {
		p->pre = readl(top + PERI_STATUS);
		if (!(p->pre & PERI_EMI))
			break;
	}
	p->pos = readl(emi + EMI_TX) - p->base_tx;
	if ((p->pre | BIT(4)) != 0x7fb || p->pos < 64 || p->pos >= 384 ||
	    readl(top + PERI_REQUEST) ||
	    (readl(emi + EMI_BMEN) & 0xff7f0133) != 0x40021)
		goto out;

	begin = ktime_get_mono_fast_ns();
	if (hold)
		writel(PERI_EMI, top + PERI_REQUEST);
	p->request = readl(top + PERI_REQUEST);
	p->head = readl(top + PERI_STATUS);
	p->first = readl(top + PERI_STATUS);
	start = readl(emi + EMI_BCNT);
	words = readl(emi + EMI_WORDS);
	tx = readl(emi + EMI_TX);
	for (i = 0; i < 5; i++)
		readl(emi + EMI_BCNT);
	p->tx = readl(emi + EMI_TX) - tx;
	p->words = readl(emi + EMI_WORDS) - words;
	p->ticks = readl(emi + EMI_BCNT) - start;
	p->last = readl(top + PERI_STATUS);
	enable = readl(top + PERI_REQUEST);
	if (hold)
		writel(enable & ~PERI_EMI, top + PERI_REQUEST);
	p->cleared = readl(top + PERI_REQUEST);
	p->ns = ktime_get_mono_fast_ns() - begin;
	readl_poll_timeout_atomic(top + PERI_STATUS, p->after, !(p->after & PERI_READY), 0, 20);
out:
	local_irq_restore(flags);
}

static int mt8377_copy_one(struct kunit *test, struct mt8377_copy *copy,
			    unsigned int burst, unsigned int slot,
			    struct mt8377_copy_path *path)
{
	struct mt8377_cmd_sample idle, start, stop, late;
	struct mt8377_copy_sample p = {};
	bool commands = path && path->dram;
	bool hold = path && path->hold && slot % 3 == 1;
	u32 delay = path ? 0 : delays[slot];
	u32 end_tx = 0, end_words = 0;
	unsigned int offset = slot * 2 * STRIDE + GUARD_SIZE;
	unsigned int len = mt8377_copy_len(burst);
	void __iomem *base = copy->base;
	u32 *src = copy->arena + offset;
	u32 *dst = copy->arena + offset + STRIDE;
	u32 from = copy->phys + offset, to = from + STRIDE;
	u32 config = FIELD_PREP(GDMA_BURST, burst - 1);
	u32 busy, flag, left, buffer, debug, rd, wr, control;
	u64 ns;
	int i, ret;

	if (!mt8377_copy_unused(base))
		return -EBUSY;
	if (delay)
		config |= FIELD_PREP(GDMA_SLOW_COUNT, delay) | GDMA_SLOW_EN;
	for (i = 0; i < len / sizeof(*src); i++) {
		src[i] = mt8377_copy_pattern(slot, i);
		dst[i] = ~src[i];
	}
	dma_wmb();
	/* No fixed address, wrapping, interrupt, global delay or reset. */
	writel(from, base + GDMA_SRC);
	writel(to, base + GDMA_DST);
	writel(len, base + GDMA_LEN);
	writel(config, base + GDMA_CON);
	if (readl(base + GDMA_SRC) != from || readl(base + GDMA_DST) != to ||
	    readl(base + GDMA_LEN) != len || readl(base + GDMA_CON) != config)
		return -EIO;

	if (commands) {
		if (!mt8377_cmd_running(path))
			return -EBUSY;
		mt8377_cmd_sample(path, &idle);
		udelay(12);
		mt8377_cmd_sample(path, &start);
	} else if (path) {
		p.base_tx = readl(path->emi + EMI_TX);
		p.base_words = readl(path->emi + EMI_WORDS);
	}
	ns = ktime_get_ns();
	writel(1, base + GDMA_START);
	if (path && !commands) {
		mt8377_peri_sample(path, &p, hold);
		if (p.cleared || (p.after & PERI_READY))
			return -EIO;
	}
	ret = readl_poll_timeout_atomic(base + GDMA_START, busy, !busy, 0, 200000);
	if (path && !commands) {
		end_tx = readl(path->emi + EMI_TX) - p.base_tx;
		end_words = readl(path->emi + EMI_WORDS) - p.base_words;
	}
	ns = ktime_get_ns() - ns;
	if (commands) {
		mt8377_cmd_sample(path, &stop);
		udelay(12);
		mt8377_cmd_sample(path, &late);
		mt8377_cmd_report(test, slot, "idle", &idle, &start);
		mt8377_cmd_report(test, slot, "copy", &start, &stop);
		mt8377_cmd_report(test, slot, "late", &stop, &late);
		if (!mt8377_cmd_running(path))
			path->missed = true;
	}
	flag = readl(base + GDMA_FLAG);
	left = readl(base + GDMA_LEN);
	buffer = readl(base + GDMA_BUFFER);
	debug = readl(base + GDMA_DEBUG);
	rd = readl(base + GDMA_SRC) - from;
	wr = readl(base + GDMA_DST) - to;
	control = readl(base + GDMA_CON);
	kunit_info(test, "burst=%u delay=%u ns=%llu busy=%x irqflag=%x left=%u buf=%u dbg=%x rd=%u wr=%u con=%08x\n",
		   burst, delay, ns, busy, flag, left, buffer, debug, rd, wr, control);
	/*
	 * Poll EN for normal completion. With interrupts masked MT8377
	 * leaves FLAG clear even after both pointers reach the end. Reject
	 * early termination and independently check every copied word.
	 */
	if (ret || flag > 1 || left || buffer || rd != len || wr != len ||
	    readl(base + GDMA_IRQ_EN) || readl(base + GDMA_RESET) ||
	    readl(base + GDMA_STOP) || readl(base + GDMA_FLUSH))
		return ret ?: -EIO;
	dma_rmb();
	if (!mt8377_copy_matches(src, dst, slot, len))
		return -EILSEQ;

	if (path && !commands) {
		u32 tx = readl(path->emi + EMI_TX) - p.base_tx;
		u32 words = readl(path->emi + EMI_WORDS) - p.base_words;

		kunit_info(test, "slot=%u hold=%u pos=%u status=%x,%x,%x,%x,%x request=%x,%x cycles=%u tx=%u words=%u ns=%llu end=%u,%u final=%u,%u\n",
			   slot, hold, p.pos, p.pre, p.head, p.first, p.last, p.after,
			   p.request, p.cleared, p.ticks, p.tx, p.words, p.ns,
			   end_tx, end_words, tx, words);
		if (tx != len / 32 || words != len / 8)
			return -EIO;
		if (!p.ticks || !p.ns || p.ns >= 6000 || p.request != (hold ? PERI_EMI : 0) ||
		    (!hold && (!p.tx || !p.words)) || (hold && !(p.last & PERI_READY)))
			path->missed = true;
	}

	writel(0, base + GDMA_FLAG);
	writel(0, base + GDMA_SRC);
	writel(0, base + GDMA_DST);
	writel(0, base + GDMA_CON);
	if (!mt8377_copy_unused(base)) {
		kunit_err(test, "channel not cleared, con=%08x flag=%x dbg=%x\n",
			  readl(base + GDMA_CON), readl(base + GDMA_FLAG),
			  readl(base + GDMA_DEBUG));
		return -EIO;
	}
	return 0;
}

/*
 * Allocate before userspace samples PFNs under memory pressure. A coherent
 * allocation can migrate movable pages out of CMA. This step neither clocks
 * the channel nor publishes an address. Only the next plain copy may use it.
 */
static void mt8377_copy_prepare(struct kunit *test)
{
	struct mt8377_copy *copy;
	struct device *dev;
	int ret = -ENODEV;

	dev = driver_find_next_device(&mt8377_copy_driver.driver, NULL);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	device_lock(dev);
	if (dev->driver != &mt8377_copy_driver.driver)
		goto out;
	copy = dev_get_drvdata(dev);
	ret = -EBUSY;
	if (copy->arena || copy->prepared)
		goto out;
	copy->prepared = dma_alloc_coherent(dev, ARENA_SIZE, &copy->phys, GFP_KERNEL);
	ret = copy->prepared ? 0 : -ENOMEM;
out:
	device_unlock(dev);
	put_device(dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static void mt8377_copy_run(struct kunit *test, unsigned int burst, struct mt8377_copy_path *path)
{
	struct mt8377_copy *copy;
	struct device *dev;
	int i, ret = -ENODEV;

	dev = driver_find_next_device(&mt8377_copy_driver.driver, NULL);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	device_lock(dev);
	if (dev->driver != &mt8377_copy_driver.driver)
		goto out;
	copy = dev_get_drvdata(dev);
	ret = -EBUSY;
	if (copy->arena || (copy->prepared && (path || burst != 4)) ||
	    (path && path->hold && !copy->watched))
		goto out;
	copy->watched = false;
	ret = clk_prepare_enable(copy->clk);
	if (ret)
		goto out;
	ret = -EBUSY;
	if (!mt8377_copy_unused(copy->base)) {
		kunit_err(test, "not idle, debug=%x buffer=%x config=%x\n",
			  readl(copy->base + GDMA_DEBUG), readl(copy->base + GDMA_BUFFER),
			  readl(copy->base + GDMA_CON));
		goto disable;
	}
	if (path && !path->dram) {
		ret = mt8377_peri_idle(test, path);
		if (ret)
			goto disable;
	}
	if (copy->prepared) {
		copy->arena = copy->prepared;
		copy->prepared = NULL;
		kunit_info(test, "prepared=%pad size=%zu\n", &copy->phys, ARENA_SIZE);
	} else {
		ret = -ENOMEM;
		copy->arena = dma_alloc_coherent(dev, ARENA_SIZE, &copy->phys, GFP_KERNEL);
		if (!copy->arena)
			goto disable;
	}
	memset(copy->arena, 0xa5, ARENA_SIZE);
	for (i = 0; i < ARRAY_SIZE(delays); i++) {
		ret = mt8377_copy_one(test, copy, burst, i, path);
		if (ret) {
			/* No reset, reuse, clock release or retry after uncertainty. */
			kunit_err(test, "copy failed slot=%d retained=1\n", i);
			goto out;
		}
		if (path && path->missed) {
			ret = -ENODATA;
			goto done;
		}
		cond_resched();
	}
	copy->watched = path && !path->dram && !path->hold;
	kunit_info(test, "burst=%u copies=%zu bytes=%zu guarded=1 rate=%lu\n",
		   burst, ARRAY_SIZE(delays), ARRAY_SIZE(delays) * mt8377_copy_len(burst),
		   clk_get_rate(copy->clk));
done:
	dma_free_coherent(dev, ARENA_SIZE, copy->arena, copy->phys);
	copy->arena = NULL;
disable:
	clk_disable_unprepare(copy->clk);
out:
	device_unlock(dev);
	put_device(dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static void mt8377_copy_monitor(struct kunit *test, bool hold, unsigned int burst)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct mt8377_copy_path path = { .hold = hold };
	struct device *dev;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "requires manual storage-free diagnostic");
		return;
	}

	dev = kunit_device_register(test, "mt8377-copy-monitor");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	path.emi = devm_ioremap(dev, 0xc0003000, SZ_4K);
	KUNIT_ASSERT_NOT_NULL(test, path.emi);
	if (burst) {
		path.dram = devm_ioremap(dev, 0xc0004000, SZ_4K);
		KUNIT_ASSERT_NOT_NULL(test, path.dram);
		KUNIT_ASSERT_TRUE(test, mt8377_cmd_running(&path));
		mt8377_copy_run(test, burst, &path);
		return;
	}
	path.top = devm_ioremap(dev, 0xc0001000, SZ_4K);
	KUNIT_ASSERT_NOT_NULL(test, path.top);
	mt8377_copy_run(test, 4, &path);
}

#define MT8377_COPY_SUITE(n, action)						\
static void mt8377_gdma_##n(struct kunit *test)				\
{									\
	action;								\
}									\
static struct kunit_case mt8377_gdma_cases_##n[] = {			\
	KUNIT_CASE(mt8377_gdma_##n),					\
	{}								\
};									\
static struct kunit_suite mt8377_gdma_suite_##n = {			\
	.name = "mt8377-gdma-" #n,					\
	.test_cases = mt8377_gdma_cases_##n,				\
}

MT8377_COPY_SUITE(1, mt8377_copy_run(test, 1, NULL));
MT8377_COPY_SUITE(4, mt8377_copy_run(test, 4, NULL));
MT8377_COPY_SUITE(5, mt8377_copy_run(test, 5, NULL));
MT8377_COPY_SUITE(7, mt8377_copy_run(test, 7, NULL));
MT8377_COPY_SUITE(8, mt8377_copy_run(test, 8, NULL));
MT8377_COPY_SUITE(prepare, mt8377_copy_prepare(test));
MT8377_COPY_SUITE(watch, mt8377_copy_monitor(test, false, 0));
MT8377_COPY_SUITE(hold, mt8377_copy_monitor(test, true, 0));
MT8377_COPY_SUITE(cmd1, mt8377_copy_monitor(test, false, 1));
MT8377_COPY_SUITE(cmd4, mt8377_copy_monitor(test, false, 4));
MT8377_COPY_SUITE(cmd8, mt8377_copy_monitor(test, false, 8));

kunit_test_suites(&mt8377_gdma_suite_1, &mt8377_gdma_suite_4, &mt8377_gdma_suite_5,
		  &mt8377_gdma_suite_7, &mt8377_gdma_suite_8, &mt8377_gdma_suite_prepare,
		  &mt8377_gdma_suite_watch, &mt8377_gdma_suite_hold,
		  &mt8377_gdma_suite_cmd1, &mt8377_gdma_suite_cmd4, &mt8377_gdma_suite_cmd8);
