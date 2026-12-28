// SPDX-License-Identifier: GPL-2.0-only
/* Manual CCF tests on idle outputs, included by clk-mt8377.c. */
#include <dt-bindings/clock/mediatek,mt8377-mmsys.h>
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/iopoll.h>
#include <linux/irqchip/arm-gic.h>
#include <linux/kernel_stat.h>
#include <linux/perf_event.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/stop_machine.h>

#define MT8377_FQMTR_CTL	0x400
#define MT8377_FQMTR_SEL	0x404
#define MT8377_FQMTR_DATA	0x410
#define MT8377_FQMTR_BUSY	BIT(15)

KUNIT_DEFINE_ACTION_WRAPPER(mt8377_test_clk_put, clk_put, struct clk *);

static struct clk *mt8377_test_clk(struct kunit *test, const char *compat, u32 id)
{
	struct of_phandle_args spec = { .args_count = 1, .args = { id } };
	struct clk *clk;
	int ret;

	spec.np = of_find_compatible_node(NULL, NULL, compat);
	if (!spec.np)
		return ERR_PTR(-ENODEV);
	clk = of_clk_get_from_provider(&spec);
	of_node_put(spec.np);
	if (IS_ERR(clk))
		return clk;
	ret = kunit_add_action_or_reset(test, mt8377_test_clk_put, clk);
	return ret ? ERR_PTR(ret) : clk;
}

/* The manual suite is the only meter user in the isolated kernel. */
static int mt8377_test_count(void __iomem *base, u16 sel)
{
	u16 status, count;
	int ret;

	if (readw(base + MT8377_FQMTR_CTL) || readw(base + MT8377_FQMTR_SEL))
		return -EBUSY;

	writew(sel, base + MT8377_FQMTR_SEL);
	writew(0xc800, base + MT8377_FQMTR_CTL);
	writew(0x8800, base + MT8377_FQMTR_CTL);
	ret = readw_poll_timeout(base + MT8377_FQMTR_SEL, status,
				 !(status & MT8377_FQMTR_BUSY), 10, 100000);
	count = readw(base + MT8377_FQMTR_DATA);
	writew(0, base + MT8377_FQMTR_CTL);
	writew(0, base + MT8377_FQMTR_SEL);
	if (readw(base + MT8377_FQMTR_CTL) || readw(base + MT8377_FQMTR_SEL))
		return -EIO;
	return ret ?: count;
}

#define IRDA_MIN_T	0x0c
#define IRDA_IRQ_ENABLE	0x30
#define IRDA_IRQ_STA	0x34
#define IRDA_MIN_DONE	BIT(5)
#define IRDA_COUNT_EN	0x48
#define IRDA_MIN_EN	BIT(1)

static bool mt8377_irda_quiet(void __iomem *base)
{
	return readw(base + 0x08) == 16000 && readw(base + IRDA_MIN_T) == 65000 &&
	       readw(base + 0x44) == 3000 && readw(base + 0x68) == 5 &&
	       readw(base + 0x14) == 85 && !readw(base + 0x4c) && !readw(base + 0x50) &&
	       !readw(base + 0x24) && !readw(base + 0x28) && !readw(base + IRDA_IRQ_ENABLE) &&
	       !readw(base + IRDA_COUNT_EN) && !readw(base + 0x60);
}

/* MT6577 SPI 72, distinct from DMA SPI 64. Never enable delivery. */
#define IRDA_GIC_BANK	12
#define IRDA_GIC_MASK	BIT(8)

static bool mt8377_irda_level(void __iomem *gic)
{
	return readl(gic + GIC_DIST_PENDING_SET + IRDA_GIC_BANK) & IRDA_GIC_MASK;
}

static bool mt8377_irda_masked(void __iomem *gic)
{
	return !(readl(gic + GIC_DIST_ENABLE_SET + IRDA_GIC_BANK) & IRDA_GIC_MASK) &&
	       !(readl(gic + GIC_DIST_ACTIVE_SET + IRDA_GIC_BANK) & IRDA_GIC_MASK) &&
	       !(readl(gic + GIC_DIST_CONFIG + 24) & BIT(17));
}

static int mt8377_irda_timer(struct kunit *test, struct device *dev, void __iomem *base,
			     struct clk *clk)
{
	void __iomem *gic;
	u16 status, armed, ticks;
	bool level;
	unsigned int i;
	int ret = 0;

	gic = devm_ioremap(dev, 0xc000b000, SZ_4K);
	if (!gic)
		return -ENOMEM;
	if (!mt8377_irda_quiet(base) || !mt8377_irda_masked(gic))
		return -EBUSY;

	status = readw(base + IRDA_IRQ_STA);
	level = mt8377_irda_level(gic);
	kunit_info(test, "initial=%x masked=1 level=%d\n", status, level);
	if (status || !level)
		return -EBUSY;

	for (i = 0; i < 12; i++) {
		u64 start, gated, resume, edge;
		bool pause = i % 4 == 3;

		ticks = 65000 >> min(i % 4, 2U);
		writew(ticks, base + IRDA_MIN_T);
		if (readw(base + IRDA_MIN_T) != ticks || readw(base + IRDA_COUNT_EN) ||
		    readw(base + IRDA_IRQ_STA)) {
			ret = -EIO;
			break;
		}
		/* Observe the level before consuming the clear-on-read status. */
		writew(IRDA_MIN_DONE, base + IRDA_IRQ_ENABLE);
		if (readw(base + IRDA_IRQ_ENABLE) != IRDA_MIN_DONE ||
		    !mt8377_irda_level(gic)) {
			ret = -EIO;
			break;
		}
		start = ktime_get_ns();
		writew(IRDA_MIN_EN, base + IRDA_COUNT_EN);
		armed = readw(base + IRDA_COUNT_EN);
		gated = resume = ktime_get_ns();
		if (pause) {
			udelay(400);
			clk_disable(clk);
			gated = ktime_get_ns();
			if (__clk_is_enabled(clk))
				ret = -EIO;
			usleep_range(7000, 7500);
			if (clk_enable(clk))
				return -EHOSTDOWN;
			if (!__clk_is_enabled(clk)) {
				clk_disable(clk);
				return -EHOSTDOWN;
			}
			resume = ktime_get_ns();
		}
		do {
			level = mt8377_irda_level(gic);
			edge = ktime_get_ns();
			cpu_relax();
		} while (level && edge - resume < 30 * NSEC_PER_MSEC);
		status = readw(base + IRDA_IRQ_STA);
		writew(0, base + IRDA_COUNT_EN);
		writew(0, base + IRDA_IRQ_ENABLE);
		kunit_info(test, "i=%u ticks=%u armed=%x status=%x level=%d pre=%llu gap=%llu post=%llu\n",
			   i, ticks, armed, status, level, gated - start, resume - gated, edge - resume);
		if (ret || armed != IRDA_MIN_EN || status != IRDA_MIN_DONE || level ||
		    readw(base + IRDA_COUNT_EN) || readw(base + IRDA_IRQ_ENABLE) ||
		    !mt8377_irda_masked(gic) || !mt8377_irda_level(gic)) {
			ret = status ? -EIO : -ETIMEDOUT;
			break;
		}
	}

	writew(0, base + IRDA_IRQ_ENABLE);
	writew(65000, base + IRDA_MIN_T);
	status = readw(base + IRDA_IRQ_STA);
	level = mt8377_irda_level(gic);
	kunit_info(test, "restored=%u pending=%x level=%d\n", readw(base + IRDA_MIN_T), status, level);
	if (!mt8377_irda_quiet(base) || status || !level || !mt8377_irda_masked(gic))
		return -EIO;
	return ret;
}

/* Compare an ungated source with its last user gone after USB disconnect. */
static bool irda_suspend;
module_param(irda_suspend, bool, 0600);
MODULE_PARM_DESC(irda_suspend, "One guarded standby with the infrared timer");

static int mt8377_irda_pause(void __iomem *base, void __iomem *gic,
			     struct clk *gate, struct clk *timer, unsigned int i)
{
	struct clk *src = clk_get_parent(timer);
	struct mt8377_wpll *out = container_of(__clk_get_hw(src), struct mt8377_wpll, hw);
	bool hold = i == 0 || i == 3;
	u64 start, gated, resume, edge;
	u16 status, word, upll;
	bool level;
	int ret = 0, count, usb, second, third;

	if (!mt8377_irda_quiet(base) || !mt8377_irda_masked(gic) ||
	    !mt8377_irda_level(gic) || readw(base + IRDA_IRQ_STA))
		return -EBUSY;

	writew(16250, base + IRDA_MIN_T);
	writew(IRDA_MIN_DONE, base + IRDA_IRQ_ENABLE);
	if (readw(base + IRDA_MIN_T) != 16250 ||
	    readw(base + IRDA_IRQ_ENABLE) != IRDA_MIN_DONE ||
	    !mt8377_irda_level(gic)) {
		ret = -EIO;
		goto restore;
	}
	if (hold) {
		ret = clk_enable(timer);
		if (ret)
			goto restore;
	}

	start = ktime_get_ns();
	writew(IRDA_MIN_EN, base + IRDA_COUNT_EN);
	if (readw(base + IRDA_COUNT_EN) != IRDA_MIN_EN) {
		ret = -EIO;
		goto release;
	}
	udelay(400);
	clk_disable(gate);
	gated = ktime_get_ns();
	word = readw(out->base + MT8377_WPLL_CON0);
	upll = readw(out->base + MT8377_UPLL_CON0);
	if (__clk_is_enabled(gate) || !mt8377_usb_idle(out) ||
	    __clk_is_enabled(src) != hold || __clk_get_enable_count(src) != hold ||
	    __clk_get_enable_count(timer) != hold)
		ret = -EIO;
	count = mt8377_test_count(out->base, 0x0c);
	usb = mt8377_test_count(out->base, 0x08);
	second = mt8377_test_count(out->base, 0x1b);
	third = mt8377_test_count(out->base, 0x2c);
	usleep_range(3500, 4000);
	level = mt8377_irda_level(gic);
	if (clk_enable(gate)) {
		if (hold)
			clk_disable(timer);
		return -EHOSTDOWN;
	}
	resume = ktime_get_ns();
	do {
		edge = ktime_get_ns();
	} while (mt8377_irda_level(gic) && edge - resume < 12000000);
	status = readw(base + IRDA_IRQ_STA);
	pm_pr_dbg("mt8377: IRDA i=%u hold=%d pll=%x/%x counts=%d,%d,%d,%d level=%d status=%x pre=%llu gap=%llu post=%llu\n",
		  i, hold, word, upll, count, usb, second, third, level, status,
		  gated - start, resume - gated, edge - resume);
	if (status != IRDA_MIN_DONE || count < 0 || usb < 0 || second < 0 || third < 0 ||
	    !mt8377_irda_masked(gic))
		ret = -EIO;
release:
	if (hold)
		clk_disable(timer);
restore:
	writew(0, base + IRDA_COUNT_EN);
	writew(0, base + IRDA_IRQ_ENABLE);
	writew(65000, base + IRDA_MIN_T);
	if (!mt8377_irda_quiet(base) || readw(base + IRDA_IRQ_STA) || !mt8377_irda_level(gic))
		return -EIO;
	return ret;
}

static int mt8377_irda_compare(struct device *dev, struct clk *gate, struct clk *timer)
{
	struct resource res = DEFINE_RES_MEM(0xc1015000, SZ_4K);
	struct clk *src = clk_get_parent(timer);
	struct mt8377_wpll *out;
	void __iomem *base, *gic;
	unsigned int i;
	int ret;

	if (!src || !clk_is_match(clk_get_parent(gate), src) ||
	    clk_get_rate(timer) != 7680000 || __clk_get_enable_count(timer) ||
	    strcmp(__clk_get_name(src), "mt8377_wpll61") || clk_get_rate(src) != 61440000 ||
	    __clk_is_enabled(src) || __clk_get_enable_count(src) || __clk_is_enabled(gate))
		return -EBUSY;
	out = container_of(__clk_get_hw(src), struct mt8377_wpll, hw);
	if (!mt8377_usb_idle(out) || (readw(out->base + MT8377_UPLL_CON0) & BIT(1)))
		return -EBUSY;

	base = devm_ioremap_resource(dev, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);
	gic = devm_ioremap(dev, 0xc000b000, SZ_4K);
	if (!gic)
		return -ENOMEM;
	ret = clk_prepare(timer);
	if (ret)
		return ret;
	ret = clk_prepare_enable(gate);
	if (!ret) {
		for (i = 0; i < 4; i++) {
			ret = mt8377_irda_pause(base, gic, gate, timer, i);
			if (ret)
				break;
		}
		if (ret == -EHOSTDOWN)
			clk_unprepare(gate);
		else
			clk_disable_unprepare(gate);
	}
	clk_unprepare(timer);
	if (__clk_is_enabled(src) || __clk_get_enable_count(src) ||
	    __clk_is_enabled(gate) || !mt8377_usb_idle(out))
		return -EIO;
	pm_pr_dbg("mt8377: IRDA released pll=%x rc=%d\n",
		  readw(out->base + MT8377_WPLL_CON0), ret);
	return ret;
}

static int mt8377_irda_suspend_late(struct device *dev)
{
	struct device_node *mmc __free(device_node) = NULL;
	struct of_phandle_args spec = { .args_count = 1, .args = { CLK_MT8377_IRDA } };
	struct clk *gate, *timer;
	void *group;
	int ret;

	if (device_get_match_data(dev) != mt8377_peri_probe || !READ_ONCE(irda_suspend))
		return 0;
	WRITE_ONCE(irda_suspend, false);
	mmc = of_find_node_by_path("/soc/mmc@c1220000");
	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") || !mmc ||
	    of_device_is_available(mmc) || pm_suspend_target_state != PM_SUSPEND_STANDBY)
		return -EPERM;

	spec.np = dev->of_node;
	gate = of_clk_get_from_provider(&spec);
	if (IS_ERR(gate))
		return PTR_ERR(gate);
	spec.args[0] = CLK_MT8377_IRDA_MIN;
	timer = of_clk_get_from_provider(&spec);
	if (IS_ERR(timer)) {
		ret = PTR_ERR(timer);
		goto put_gate;
	}
	group = devres_open_group(dev, NULL, GFP_KERNEL);
	if (group) {
		ret = mt8377_irda_compare(dev, gate, timer);
		devres_release_group(dev, group);
	} else {
		ret = -ENOMEM;
	}
	clk_put(timer);
put_gate:
	clk_put(gate);
	return ret;
}

static void mt8377_irda_test(struct kunit *test, bool timer)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct resource res = DEFINE_RES_MEM(0xc1015000, SZ_4K);
	struct device *dev;
	struct regmap *map;
	struct clk *clk;
	void __iomem *base;
	unsigned int i;
	u32 gate, on, off;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	dev = kunit_device_register(test, "mt8377-irda-map");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap_resource(dev, &res);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	map = syscon_regmap_lookup_by_compatible("mediatek,mt8377-pericfg");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, map);
	clk = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_IRDA);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk);
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(clk));
	KUNIT_ASSERT_EQ(test, mt8377_peri_check_off(map, BIT(23), BIT(23)), 0);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x10, &gate), 0);
	KUNIT_ASSERT_NE(test, gate & BIT(23), 0U);
	KUNIT_ASSERT_EQ(test, clk_prepare_enable(clk), 0);
	ret = regmap_read(map, 0x10, &on);
	if (!ret && (on & BIT(23) || !__clk_is_enabled(clk)))
		ret = -EIO;
	if (!ret) {
		kunit_info(test, "start=%x on=%x parent=%s rate=%lu\n",
			   gate, on, __clk_get_name(clk_get_parent(clk)), clk_get_rate(clk));
		for (i = 0; i < 2; i++) {
			kunit_info(test, "pass=%u max=%x min=%x threshold=%x fir=%x rate=%x fix=%x div=%x\n",
				   i, readw(base + 0x08), readw(base + 0x0c), readw(base + 0x44),
				   readw(base + 0x68), readw(base + 0x4c), readw(base + 0x50),
				   readw(base + 0x14));
			kunit_info(test, "tx=%x rx=%x interrupts=%x counters=%x mode=%x\n",
				   readw(base + 0x24), readw(base + 0x28), readw(base + 0x30),
				   readw(base + 0x48), readw(base + 0x60));
		}
	}
	if (!ret && timer)
		ret = mt8377_irda_timer(test, dev, base, clk);
	if (ret == -EHOSTDOWN)
		clk_unprepare(clk);
	else
		clk_disable_unprepare(clk);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x10, &off), 0);
	kunit_info(test, "off=%x\n", off);
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(clk));
	KUNIT_EXPECT_NE(test, off & BIT(23), 0U);
}

/* Check the address and clock fields without touching FIFO or IRQ status. */
static void mt8377_irda_map(struct kunit *test)
{
	mt8377_irda_test(test, false);
}

static void mt8377_irda_clock(struct kunit *test)
{
	mt8377_irda_test(test, true);
}

static struct kunit_case mt8377_irda_clock_cases[] = {
	KUNIT_CASE(mt8377_irda_clock),
	{}
};

static struct kunit_suite mt8377_irda_clock_suite = {
	.name = "mt8377-irda-clock",
	.test_cases = mt8377_irda_clock_cases,
};

static struct kunit_case mt8377_irda_cases[] = {
	KUNIT_CASE(mt8377_irda_map),
	{}
};

static struct kunit_suite mt8377_irda_suite = {
	.name = "mt8377-irda-map",
	.test_cases = mt8377_irda_cases,
};

/* Vary only the unused leaf gate, never touch the peripheral itself. */
static void mt8377_peri_taps(struct kunit *test)
{
	static const u32 ids[] = {
		CLK_MT8377_APHIF, CLK_MT8377_ACCDET, CLK_MT8377_SEJ, CLK_MT8377_TRNG,
	};
	const u32 bank0 = BIT(19) | BIT(22), bank1 = BIT(0) | BIT(1);
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct regmap *map;
	struct clk *main, *clk;
	void __iomem *meter;
	u32 gate0, gate1;
	int counts[3][64];
	int n, i, j, ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	main = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_MAINPLL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, main);
	meter = to_mt8377_pll(__clk_get_hw(main))->base;
	map = syscon_regmap_lookup_by_compatible("mediatek,mt8377-pericfg");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, map);

	for (n = 0; n < ARRAY_SIZE(ids); n++) {
		clk = mt8377_test_clk(test, "mediatek,mt8377-pericfg", ids[n]);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk);
		KUNIT_ASSERT_FALSE(test, __clk_is_enabled(clk));
		for (i = 0; i < 3; i++) {
			if (i == 1)
				KUNIT_ASSERT_EQ(test, clk_prepare_enable(clk), 0);
			ret = regmap_read(map, 0x10, &gate0) ?: regmap_read(map, 0x14, &gate1);
			if (!ret) {
				kunit_info(test, "leaf=%d phase=%d gates=%x/%x\n",
					   n, i, gate0, gate1);
				if (__clk_is_enabled(clk) != (i == 1) ||
				    (i != 1 && ((gate0 & bank0) != bank0 ||
						(gate1 & bank1) != bank1)))
					ret = -EIO;
			}
			for (j = 0; !ret && j < ARRAY_SIZE(counts[i]); j++) {
				counts[i][j] = mt8377_test_count(meter, j);
				if (counts[i][j] < 0)
					ret = counts[i][j];
			}
			if (i == 1)
				clk_disable_unprepare(clk);
			KUNIT_ASSERT_EQ(test, ret, 0);
		}
		for (j = 0; j < ARRAY_SIZE(counts[0]); j++) {
			if (j == 1 || j == 6 || (counts[1][j] && !counts[0][j] && !counts[2][j]))
				kunit_info(test, "leaf=%d tap=%02x samples=%d,%d,%d\n",
					   n, j, counts[0][j], counts[1][j], counts[2][j]);
		}
	}
}

static struct kunit_case mt8377_peri_cases[] = {
	KUNIT_CASE(mt8377_peri_taps),
	{}
};

static struct kunit_suite mt8377_peri_suite = {
	.name = "mt8377-peri-taps",
	.test_cases = mt8377_peri_cases,
};

/* Observe the MIC debounce clock with no comparator, bias or TV output. */
#define ACC_RSTB	0x00
#define ACC_CTRL	0x04
#define ACC_SWCTRL	0x08
#define ACC_PWM_IDLE	0x28
#define ACC_DEB3	0x38
#define ACC_IRQ		0x3c
#define ACC_CURR	0x40
#define ACC_FSM		0x50
#define ACC_DEB		0x54

static bool mt8377_acc_idle(void __iomem *base)
{
	int i;

	if (readw(base + ACC_RSTB) != 1 || readw(base + ACC_CTRL) ||
	    readw(base + ACC_SWCTRL) != 1 || readw(base + ACC_PWM_IDLE) ||
	    readw(base + ACC_IRQ) || readw(base + ACC_FSM))
		return false;
	for (i = ACC_CURR; i < ACC_FSM; i += 4)
		if (readw(base + i) != 3)
			return false;
	return true;
}

static int mt8377_acc_window(struct kunit *test, void __iomem *base, u16 ticks, bool run)
{
	u64 start, first = 0, last = 0, now, latch;
	u16 state, states = 0, inputs, irq;
	unsigned int reads = 0;
	int ret;

	if (!mt8377_acc_idle(base))
		return -EBUSY;
	start = ktime_get_ns();
	writew(ticks, base + ACC_DEB3);
	ret = readw_poll_timeout(base + ACC_DEB, state, state == ticks, 0, 250);
	latch = ktime_get_ns() - start;
	if (ret || readw(base + ACC_DEB3) != ticks)
		return ret ?: -EIO;

	start = ktime_get_ns();
	writew(run, base + ACC_CTRL);
	if (readw(base + ACC_CTRL) != run)
		ret = -EIO;
	do {
		state = readw(base + ACC_FSM);
		now = ktime_get_ns() - start;
		if (state > 5) {
			ret = -EIO;
			break;
		}
		if (state) {
			if (!first)
				first = now;
			last = now;
		}
		states |= BIT(state);
		reads++;
	} while (!ret && now < 2 * NSEC_PER_MSEC);
	inputs = readw(base + ACC_CURR);
	irq = readw(base + ACC_IRQ);
	writew(0, base + ACC_CTRL);
	if (readw_poll_timeout(base + ACC_FSM, state, !state, 1, 200) ||
	    !mt8377_acc_idle(base) || inputs != 3 || irq)
		ret = -EIO;
	kunit_info(test, "run=%d ticks=%d latch=%llu states=%x first=%llu last=%llu ns=%llu reads=%u in=%x irq=%x\n",
		   run, ticks, latch, states, first, last, now, reads, inputs, irq);
	return ret;
}

#define ACC_SAMPLE	0x44
#define ACC_MEM		0x48
#define ACC_LAST	0x4c
#define ACC_DEFAULT	0xf0c
#define ACC_OVERRIDE	BIT(15)

/* Current, sampled, memorized and previous two-bit inputs. */
static u16 mt8377_acc_history(void __iomem *base)
{
	return readw(base + ACC_CURR) << 12 | readw(base + ACC_SAMPLE) << 8 |
	       readw(base + ACC_MEM) << 4 | readw(base + ACC_LAST);
}

/* Time the MIC_INIT latch, independent of any physical input or IRQ. */
static int mt8377_acc_edges(struct kunit *test, void __iomem *base, struct clk *clk)
{
	u16 before, held, after, val, prev = 3;
	u64 origin, start, gated, resume, edge;
	unsigned int i;
	int ret = 0;

	if (!mt8377_acc_idle(base) || readl(base + ACC_DEFAULT) != 0xff)
		return -EBUSY;

	origin = ktime_get_ns();
	for (i = 0; i < 32; i++) {
		u16 next = i & 1;
		bool pause = i >= 16 && i < 24;
		u32 def = ACC_OVERRIDE | next * 0x55;

		if (readw(base + ACC_CTRL) || readw(base + ACC_SWCTRL) != 1 ||
		    readw(base + ACC_IRQ) || readw(base + ACC_FSM) ||
		    readw(base + ACC_PWM_IDLE) || readw(base + ACC_RSTB) != 1) {
			ret = -EBUSY;
			break;
		}
		writel(def, base + ACC_DEFAULT);
		udelay(40 + (7 * i) % 29);
		before = mt8377_acc_history(base);
		if (before != prev * 0x1111 || readl(base + ACC_DEFAULT) != def) {
			kunit_err(test, "sample=%d default=%x initial=%04x\n",
				  i, readl(base + ACC_DEFAULT), before);
			ret = -EIO;
			break;
		}
		/* Keep the local reset deasserted and all analog outputs off. */
		start = ktime_get_ns();
		writel(3, base + ACC_RSTB);
		readl(base + ACC_RSTB);
		gated = resume = ktime_get_ns();
		if (pause) {
			clk_disable(clk);
			gated = ktime_get_ns();
			if (__clk_is_enabled(clk))
				ret = -EIO;
			udelay(110 + i);
			if (clk_enable(clk))
				return -EHOSTDOWN;
			if (!__clk_is_enabled(clk)) {
				clk_disable(clk);
				return -EHOSTDOWN;
			}
			resume = ktime_get_ns();
		}
		do {
			val = readw(base + ACC_MEM);
			edge = ktime_get_ns();
		} while (val == prev && edge - resume < 200 * NSEC_PER_USEC);
		held = mt8377_acc_history(base);
		writel(1, base + ACC_RSTB);
		udelay(70);
		after = mt8377_acc_history(base);
		kunit_info(test, "i=%u pre=%04x held=%04x post=%04x t=%llu off=%llu gap=%llu dt=%llu\n",
			   i, before, held, after, edge - origin, gated - start,
			   resume - gated, edge - resume);
		if (ret || val != next || held != next * 0x1111 || held != after) {
			ret = -EIO;
			break;
		}
		prev = next;
	}
	/* Restore the four captured defaults and wait across multiple ticks. */
	writel(ACC_OVERRIDE | 0xff, base + ACC_DEFAULT);
	writel(3, base + ACC_RSTB);
	udelay(125);
	writel(1, base + ACC_RSTB);
	writel(0xff, base + ACC_DEFAULT);
	udelay(100);
	after = mt8377_acc_history(base);
	kunit_info(test, "restored=%04x default=%x\n", after, readl(base + ACC_DEFAULT));
	if (readl(base + ACC_DEFAULT) != 0xff || !mt8377_acc_idle(base))
		return -EIO;
	return ret;
}

static void mt8377_acc_test(struct kunit *test, bool edge)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct resource res = DEFINE_RES_MEM(0xc1016000, SZ_4K);
	struct device *dev;
	struct clk *clk;
	void __iomem *base;
	u16 state;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	dev = kunit_device_register(test, "mt8377-acc-clock");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap_resource(dev, &res);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	clk = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_ACCDET);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk);
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(clk));
	KUNIT_ASSERT_EQ(test, clk_prepare_enable(clk), 0);
	if (!__clk_is_enabled(clk) || !mt8377_acc_idle(base) ||
	    readw(base + ACC_DEB3) != 16 || readw(base + ACC_DEB) != 16) {
		clk_disable_unprepare(clk);
		KUNIT_FAIL(test, "unexpected accessory state");
		return;
	}

	if (edge) {
		ret = mt8377_acc_edges(test, base, clk);
		if (ret == -EHOSTDOWN) {
			clk_unprepare(clk);
			KUNIT_FAIL(test, "accessory clock did not restart");
			return;
		}
	} else {
		ret = mt8377_acc_window(test, base, 32, false) ?:
		      mt8377_acc_window(test, base, 16, true) ?:
		      mt8377_acc_window(test, base, 32, true) ?:
		      mt8377_acc_window(test, base, 16, true);
	}
	writew(16, base + ACC_DEB3);
	if (readw_poll_timeout(base + ACC_DEB, state, state == 16, 1, 250) ||
	    readw(base + ACC_DEB3) != 16 || !mt8377_acc_idle(base))
		ret = -EIO;
	clk_disable_unprepare(clk);
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(clk));
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static void mt8377_acc_clock(struct kunit *test)
{
	mt8377_acc_test(test, false);
}

static void mt8377_acc_trigger(struct kunit *test)
{
	mt8377_acc_test(test, true);
}

static struct kunit_case mt8377_trigger_cases[] = {
	KUNIT_CASE(mt8377_acc_trigger),
	{}
};

static struct kunit_suite mt8377_trigger_suite = {
	.name = "mt8377-acc-trigger",
	.test_cases = mt8377_trigger_cases,
};

static struct kunit_case mt8377_acc_cases[] = {
	KUNIT_CASE(mt8377_acc_clock),
	{}
};

static struct kunit_suite mt8377_acc_suite = {
	.name = "mt8377-acc-clock",
	.test_cases = mt8377_acc_cases,
};

/* No memory interface or pin is enabled. Stop well before IRQ1 expires. */
#define AFE_DIV_RESET		BIT(16)
#define AFE_PDN			BIT(2)
#define AFE_DAC			0x10
#define AFE_RUNNING		(BIT(12) | BIT(0))
#define AFE_IRQ_CON		0x3a0
#define AFE_IRQ_STATUS		0x3a4
#define AFE_IRQ_PERIOD		0x3ac
#define AFE_IRQ_REMAIN		0x3c0
#define AFE_IRQ_COUNT		0x3c8
#define AFE_LONG_PERIOD		GENMASK(17, 0)
#define AFE_IDLE_TOP		0x8001007c

static int mt8377_afe_count(struct kunit *test, void __iomem *base, u32 mode)
{
	u32 ctl = mode << 4, start, stop, dac, count, enabled;
	u64 begin, end;

	writel(ctl, base + AFE_IRQ_CON);
	if (readl(base + AFE_IRQ_CON) != ctl)
		return -EIO;
	writel(ctl | BIT(0), base + AFE_IRQ_CON);
	enabled = readl(base + AFE_IRQ_CON);
	usleep_range(800, 900);
	start = readl(base + AFE_IRQ_REMAIN);
	begin = ktime_get_ns();
	usleep_range(24000, 25000);
	stop = readl(base + AFE_IRQ_REMAIN);
	end = ktime_get_ns();
	dac = readl(base + AFE_DAC);
	count = readl(base + AFE_IRQ_COUNT);
	writel(0, base + AFE_IRQ_CON);
	if (readl(base + AFE_IRQ_CON))
		return -EIO;
	kunit_info(test, "mode=%x con=%x dac=%x enable=%x ns=%llu count=%u/%u irq=%x\n",
		   mode, enabled, dac, count, end - begin, start, stop,
		   readl(base + AFE_IRQ_STATUS));
	if (enabled != (ctl | BIT(0)) || dac & ~AFE_RUNNING ||
	    readl(base + AFE_IRQ_STATUS) || end - begin > NSEC_PER_SEC)
		return -EIO;
	return 0;
}

/* Only AFE_ON and the local counter run. The bus owns a separate F26M vote. */
static int mt8377_afe_rejoin(struct kunit *test, void __iomem *base, struct clk *clk)
{
	struct clk *ref = clk_get_parent(clk);
	u32 first, mid, last, top, dac, held, users;
	u64 begin, resume, end;
	int ret;

	writel(0xa0, base + AFE_IRQ_CON);
	if (readl(base + AFE_IRQ_CON) != 0xa0)
		return -EIO;
	writel(0xa1, base + AFE_IRQ_CON);
	if (readl(base + AFE_IRQ_CON) != 0xa1)
		return -EIO;
	usleep_range(800, 900);
	first = readl(base + AFE_IRQ_REMAIN);
	begin = ktime_get_ns();
	clk_disable_unprepare(clk);
	top = readl(base);
	dac = readl(base + AFE_DAC);
	held = __clk_get_enable_count(ref);
	users = __clk_get_enable_count(clk);
	usleep_range(12000, 13000);
	mid = readl(base + AFE_IRQ_REMAIN);
	resume = ktime_get_ns();
	ret = clk_prepare_enable(clk);
	if (ret) {
		kunit_err(test, "AFE restart failed: %d\n", ret);
		writel(0, base + AFE_IRQ_CON);
		writel(0, base + AFE_DAC);
		return -EUCLEAN;
	}
	usleep_range(12000, 13000);
	last = readl(base + AFE_IRQ_REMAIN);
	end = ktime_get_ns();
	writel(0, base + AFE_IRQ_CON);
	kunit_info(test, "busy=%x/%x refs=%u/%u rejoin=%u/%u ns=%llu/%llu count=%u/%u/%u\n",
		   top, dac, users, held, __clk_get_enable_count(clk),
		   __clk_get_enable_count(ref), resume - begin, end - resume, first, mid, last);
	if (top != (AFE_IDLE_TOP & ~(AFE_PDN | AFE_DIV_RESET)) || dac != AFE_RUNNING ||
	    users || held != 1 || __clk_get_enable_count(clk) != 1 ||
	    __clk_get_enable_count(ref) != 2 || !__clk_is_enabled(clk) ||
	    first <= mid || mid <= last || readl(base + AFE_IRQ_CON) ||
	    readl(base + AFE_IRQ_STATUS) || readl(base + AFE_DAC) != AFE_RUNNING)
		return -EIO;

	return 0;
}

/* An armed timer can need the sample clock before AFE_ON starts it. */
static int mt8377_afe_armed(struct kunit *test, void __iomem *base, struct clk *clk)
{
	struct clk *ref = clk_get_parent(clk);
	u32 top, dac, timer, users, held;
	int ret;

	writel(BIT(0), base + AFE_IRQ_CON);
	if (readl(base + AFE_IRQ_CON) != BIT(0))
		return -EIO;
	clk_disable_unprepare(clk);
	top = readl(base);
	dac = readl(base + AFE_DAC);
	timer = readl(base + AFE_IRQ_CON);
	users = __clk_get_enable_count(clk);
	held = __clk_get_enable_count(ref);
	ret = clk_prepare_enable(clk);
	if (ret) {
		kunit_err(test, "Cannot reacquire armed AFE: %d\n", ret);
		writel(0, base + AFE_IRQ_CON);
		return -EUCLEAN;
	}

	writel(0, base + AFE_IRQ_CON);
	kunit_info(test, "timer=%x dac=%x top=%x refs=%u/%u rejoin=%u/%u\n",
		   timer, dac, top, users, held, __clk_get_enable_count(clk),
		   __clk_get_enable_count(ref));
	if (top != (AFE_IDLE_TOP & ~(AFE_PDN | AFE_DIV_RESET)) || dac || timer != BIT(0) ||
	    users || held != 1 || __clk_get_enable_count(clk) != 1 ||
	    __clk_get_enable_count(ref) != 2 || !__clk_is_enabled(clk) ||
	    readl(base + AFE_IRQ_CON) || readl(base + AFE_IRQ_STATUS) ||
	    readl(base + AFE_DAC) || readl(base) != top)
		return -EIO;

	return 0;
}

static int mt8377_afe_measure(struct kunit *test, void __iomem *base, struct clk *clk)
{
	u32 top = readl(base), period = readl(base + AFE_IRQ_PERIOD);
	u32 i2s = readl(base + 0x18) | readl(base + 0x34);
	u32 dl = readl(base + 0x108), ul = readl(base + 0x114);
	u32 val;
	int ret = -EIO;

	kunit_info(test, "top=%x dac=%x i2s=%x src=%x/%x irq=%x/%x period=%x md=%x\n",
		   top, readl(base + AFE_DAC), i2s, dl, ul, readl(base + AFE_IRQ_CON),
		   readl(base + AFE_IRQ_STATUS), period, readl(base + 0xa0));
	/* Only the downlink saturation flags and oversampling ratio may be set. */
	if (top != (AFE_IDLE_TOP & ~(AFE_PDN | AFE_DIV_RESET)) || readl(base + AFE_DAC) ||
	    i2s || (dl & ~GENMASK(27, 24)) || ul ||
	    readl(base + AFE_IRQ_CON) || readl(base + AFE_IRQ_STATUS) ||
	    readl(base + 0xa0) || period > AFE_LONG_PERIOD)
		return -EBUSY;

	writel(AFE_LONG_PERIOD, base + AFE_IRQ_PERIOD);
	if (readl(base + AFE_IRQ_PERIOD) != AFE_LONG_PERIOD)
		goto restore;
	/* Negative control with the global front end disabled. */
	ret = mt8377_afe_count(test, base, 0);
	if (!ret)
		ret = mt8377_afe_armed(test, base, clk);
	if (ret == -EUCLEAN)
		return ret;
	if (ret)
		goto restore;
	if (readl(base + AFE_DAC)) {
		ret = -EBUSY;
		goto restore;
	}
	writel(BIT(0), base + AFE_DAC);
	ret = readl_poll_timeout(base + AFE_DAC, val, val == AFE_RUNNING, 10, 1000);
	if (!ret)
		ret = mt8377_afe_count(test, base, 0);
	if (!ret)
		ret = mt8377_afe_count(test, base, 10);
	if (!ret)
		ret = mt8377_afe_rejoin(test, base, clk);
	if (ret == -EUCLEAN)
		return ret;

restore:
	writel(0, base + AFE_IRQ_CON);
	if (readl(base + AFE_IRQ_CON))
		return -EUCLEAN;
	writel(0, base + AFE_DAC);
	if (readl_poll_timeout(base + AFE_DAC, val, !val, 10, 1000))
		return -EUCLEAN;
	writel(period, base + AFE_IRQ_PERIOD);
	kunit_info(test, "restore=%x dac=%x irq=%x/%x period=%x\n",
		   readl(base), readl(base + AFE_DAC), readl(base + AFE_IRQ_CON),
		   readl(base + AFE_IRQ_STATUS), readl(base + AFE_IRQ_PERIOD));
	if (readl(base + 0x108) != dl || readl(base + 0x114) != ul ||
	    readl(base) != top || readl(base + AFE_IRQ_PERIOD) != period ||
	    readl(base + AFE_IRQ_STATUS))
		return -EUCLEAN;
	return ret;
}

static void mt8377_clk_afe(struct kunit *test)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct device *dev;
	struct clk *clk, *ref;
	void __iomem *base;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	dev = kunit_device_register(test, "mt8377-afe-clock");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap(dev, 0xc2071000, SZ_1K);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	clk = mt8377_test_clk(test, "mediatek,mt8377-audsys", CLK_MT8377_AUD_AFE);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk);
	ref = mt8377_test_clk(test, "mediatek,mt8377-mmsys2", CLK_MT8377_MM2_F26M);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ref);
	dev = clk_hw_get_dev(__clk_get_hw(clk));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk_get_parent(clk));
	KUNIT_ASSERT_STREQ(test, __clk_get_name(clk_get_parent(clk)), "mt8377_mm2_f26m");
	KUNIT_ASSERT_EQ(test, clk_get_rate(clk), 26000000UL);
	KUNIT_ASSERT_GE(test, pm_runtime_resume_and_get(dev), 0);
	ret = -EBUSY;
	if (!__clk_is_enabled(ref) || __clk_get_enable_count(ref) != 1 ||
	    readl(base) != AFE_IDLE_TOP || readl(base + AFE_DAC))
		goto suspend;
	kunit_info(test, "idle i2s=%x/%x dai=%x src=%x/%x md=%x\n",
		   readl(base + 0x18), readl(base + 0x34), readl(base + 0x1c),
		   readl(base + 0x108), readl(base + 0x114), readl(base + 0xa0));
	if ((readl(base + 0x18) | readl(base + 0x34) | readl(base + 0x1c) |
	     readl(base + 0x108) | readl(base + 0x114)) & BIT(0))
		goto suspend;
	ret = clk_prepare_enable(clk);
	if (ret)
		goto suspend;
	kunit_info(test, "parent=%s rate=%lu refs=%u\n", __clk_get_name(clk_get_parent(clk)),
		   clk_get_rate(clk), __clk_get_enable_count(ref));
	ret = __clk_is_enabled(clk) && __clk_get_enable_count(ref) == 2 ?
		mt8377_afe_measure(test, base, clk) : -EIO;
	if (ret == -EUCLEAN) {
		kunit_err(test, "AFE busy, reset required\n");
		KUNIT_FAIL(test, "restore failed");
		return;
	}
	clk_disable_unprepare(clk);
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(clk));
	KUNIT_EXPECT_EQ(test, readl(base), AFE_IDLE_TOP);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(ref), 1U);
suspend:
	pm_runtime_put_sync(dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static struct kunit_case mt8377_afe_cases[] = {
	KUNIT_CASE(mt8377_clk_afe),
	{}
};

static struct kunit_suite mt8377_afe_suite = {
	.name = "mt8377-afe-clock",
	.test_cases = mt8377_afe_cases,
};

/* No I2S_ON, VUL_ON, serial port, converter or memory interface. */
#define AFE_IRQ2_PERIOD		0x3b0
#define AFE_IRQ2_REMAIN		0x3c4
#define AFE_IRQ_BOTH		((10 << 8) | BIT(1) | BIT(0))

static int mt8377_aud_window(struct kunit *test, void __iomem *base, struct clk *afe,
			     unsigned int users, unsigned int refs)
{
	u32 top = readl(base), expected = AFE_IDLE_TOP, dac, a, b, x, y;
	u64 begin, end;
	int ret = -EIO;

	if (refs)
		expected &= ~(AFE_PDN | AFE_DIV_RESET | users << 5);
	kunit_info(test, "users=%u top=%x refs=%u on=%d\n", users, top,
		   __clk_get_enable_count(afe), __clk_is_enabled(afe));
	if (top != expected || __clk_get_enable_count(afe) != refs ||
	    !!refs != __clk_is_enabled(afe))
		return -EIO;
	if (!refs)
		return 0;
	if (readl(base + AFE_DAC) || readl(base + AFE_IRQ_CON) || readl(base + AFE_IRQ_STATUS) ||
	    readl(base + 0x18) || readl(base + 0x34) || readl(base + 0x114) ||
	    (readl(base + 0x108) & ~GENMASK(27, 24)) || readl(base + 0xa0) ||
	    readl(base + AFE_IRQ_PERIOD) || readl(base + AFE_IRQ2_PERIOD))
		return -EBUSY;

	writel(AFE_LONG_PERIOD, base + AFE_IRQ_PERIOD);
	writel(AFE_LONG_PERIOD, base + AFE_IRQ2_PERIOD);
	if (readl(base + AFE_IRQ_PERIOD) != AFE_LONG_PERIOD ||
	    readl(base + AFE_IRQ2_PERIOD) != AFE_LONG_PERIOD)
		goto restore;
	writel(BIT(0), base + AFE_DAC);
	if (readl_poll_timeout(base + AFE_DAC, dac, dac == AFE_RUNNING, 10, 1000))
		goto restore;
	writel(AFE_IRQ_BOTH, base + AFE_IRQ_CON);
	if (readl(base + AFE_IRQ_CON) != AFE_IRQ_BOTH)
		goto restore;
	usleep_range(800, 900);
	a = readl(base + AFE_IRQ_REMAIN);
	x = readl(base + AFE_IRQ2_REMAIN);
	begin = ktime_get_ns();
	usleep_range(24000, 25000);
	b = readl(base + AFE_IRQ_REMAIN);
	y = readl(base + AFE_IRQ2_REMAIN);
	end = ktime_get_ns();
	dac = readl(base + AFE_DAC);
	kunit_info(test, "dac=%x ns=%llu irq1=%u/%u irq2=%u/%u\n",
		   dac, end - begin, a, b, x, y);
	if (dac == AFE_RUNNING && a > b && x > y && readl(base) == top &&
	    !readl(base + AFE_IRQ_STATUS))
		ret = 0;
restore:
	writel(0, base + AFE_IRQ_CON);
	if (readl(base + AFE_IRQ_CON))
		return -EUCLEAN;
	writel(0, base + AFE_DAC);
	if (readl_poll_timeout(base + AFE_DAC, dac, !dac, 10, 1000))
		return -EUCLEAN;
	writel(0, base + AFE_IRQ_PERIOD);
	writel(0, base + AFE_IRQ2_PERIOD);
	if (readl(base + AFE_IRQ_PERIOD) || readl(base + AFE_IRQ2_PERIOD) ||
	    readl(base + AFE_IRQ_STATUS))
		return -EUCLEAN;
	return ret;
}

static void mt8377_aud_share(struct kunit *test)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct clk *clks[CLK_MT8377_AUD_NR_CLK], *afe;
	struct device *dev;
	void __iomem *base;
	unsigned int i;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	dev = kunit_device_register(test, "mt8377-aud-share");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap(dev, 0xc2071000, SZ_1K);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		clks[i] = mt8377_test_clk(test, "mediatek,mt8377-audsys", i);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clks[i]);
		KUNIT_ASSERT_EQ(test, __clk_get_enable_count(clks[i]), 0U);
	}

	afe = clks[CLK_MT8377_AUD_AFE];
	dev = clk_hw_get_dev(__clk_get_hw(afe));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_GE(test, pm_runtime_resume_and_get(dev), 0);
	ret = mt8377_aud_window(test, base, afe, 0, 0);
	if (!ret) {
		ret = clk_prepare_enable(afe);
		if (!ret) {
			ret = mt8377_aud_window(test, base, afe, 0, 1);
			if (ret == -EUCLEAN)
				goto stuck;
			clk_disable_unprepare(afe);
		}
	}
	for (i = 0; !ret && i < 2; i++) {
		struct clk *first = clks[i ? CLK_MT8377_AUD_I2S : CLK_MT8377_AUD_ADC];
		struct clk *second = clks[i ? CLK_MT8377_AUD_ADC : CLK_MT8377_AUD_I2S];
		bool acquired = false;

		ret = clk_prepare_enable(first);
		if (ret)
			break;
		ret = mt8377_aud_window(test, base, afe, BIT(i), 1);
		if (!ret) {
			ret = clk_prepare_enable(second);
			if (!ret) {
				acquired = true;
				ret = mt8377_aud_window(test, base, afe, 3, 2);
			}
		}
		if (ret == -EUCLEAN)
			goto stuck;
		clk_disable_unprepare(first);
		if (acquired) {
			if (!ret)
				ret = mt8377_aud_window(test, base, afe, BIT(!i), 1);
			if (ret == -EUCLEAN)
				goto stuck;
			clk_disable_unprepare(second);
		}
		if (!ret)
			ret = mt8377_aud_window(test, base, afe, 0, 0);
	}
	pm_runtime_put_sync(dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
	return;
stuck:
	KUNIT_FAIL(test, "AFE busy, reset required");
}

static struct kunit_case mt8377_aud_share_cases[] = {
	KUNIT_CASE(mt8377_aud_share),
	{}
};

static struct kunit_suite mt8377_aud_share_suite = {
	.name = "mt8377-aud-share",
	.test_cases = mt8377_aud_share_cases,
};

/* Digital routes terminate at the AWB monitor. All memory ports stay off. */
#define AFE_MODES		0x14
#define AFE_CONN2		0x28
#define AFE_CONN3		0x2c
#define AFE_AWB_MON		0xe0
#define AFE_UL_CON		0x114
#define AFE_TONE		0x118
#define AFE_LOOP		0x200

static bool mt8377_tone_quiet(void __iomem *base)
{
	/* No serial, Bluetooth, downlink, IRQ or output routing user. */
	return !readl(base + 0x18) && !readl(base + 0x34) && !readl(base + 0x1c) &&
	       !readl(base + 0x20) && !readl(base + 0x24) && !readl(base + 0x30) &&
	       !(readl(base + 0x108) & ~GENMASK(27, 24)) && !readl(base + 0xa0) &&
	       !readl(base + AFE_IRQ_CON) && !readl(base + AFE_IRQ_STATUS);
}

static bool mt8377_tone_idle(void __iomem *base)
{
	return mt8377_tone_quiet(base) && !readl(base + AFE_DAC) &&
	       !readl(base + AFE_CONN2) && !readl(base + AFE_CONN3) &&
	       !readl(base + AFE_UL_CON) && !readl(base + AFE_TONE) &&
	       !readl(base + AFE_LOOP);
}

static void mt8377_tone_sample(struct kunit *test, void __iomem *base)
{
	unsigned int left = 0, right = 0, edges = 0, count = 0;
	u32 prev = readl(base + AFE_AWB_MON);
	int min_l = (s16)prev, max_l = min_l;
	int min_r = (s16)(prev >> 16), max_r = min_r;
	u64 end, start = ktime_get_ns();

	do {
		u32 val = readl(base + AFE_AWB_MON);
		int l = (s16)val, r = (s16)(val >> 16);

		if (val != prev) {
			min_l = min(min_l, l);
			max_l = max(max_l, l);
			min_r = min(min_r, r);
			max_r = max(max_r, r);
			left += !!((val ^ prev) & BIT(15));
			right += !!((val ^ prev) & BIT(31));
			prev = val;
			edges++;
		}
		count++;
		end = ktime_get_ns();
	} while (end - start < 16000000);

	kunit_info(test, "ns=%llu reads=%u edges=%u signs=%u/%u range=%d,%d/%d,%d\n",
		   end - start, count, edges, left, right, min_l, max_l, min_r, max_r);
}

static int mt8377_tone_window(struct kunit *test, void __iomem *base,
			      unsigned int leaf, unsigned int path, u32 mode)
{
	/* I05/I06 from the test mux, or I03/I04 from the uplink mux. */
	u32 con2 = path == 1 ? BIT(27) : path == 2 ? BIT(31) | BIT(26) : 0;
	u32 con3 = path == 1 ? BIT(0) : 0;
	u32 loop = path == 1 ? BIT(28) : 0;
	u32 ul = path == 2 ? BIT(30) : 0;
	/* Two steps per left sample, one per right, minimum amplitude. */
	u32 tone = BIT(27) | BIT(16) | BIT(5) | (mode << 12) | mode;
	u32 rates = BIT(25) | BIT(19) | (mode << 12) | mode;
	u32 top = 0x80000078 & ~(leaf << 5);
	u32 val;
	int ret = -EIO;

	if (path > 2 || leaf > 2 || (mode != 0 && mode != 8 && mode != 10))
		return -EINVAL;
	if (readl(base) != top || !mt8377_tone_idle(base) || readl(base + AFE_MODES))
		return -EBUSY;

	/* Match the DL1 and AWB rates and hold the local arbiter clock. */
	writel(rates, base + AFE_MODES);
	if (readl(base + AFE_MODES) != rates)
		goto restore;
	writel(con2, base + AFE_CONN2);
	writel(con3, base + AFE_CONN3);
	writel(tone, base + AFE_TONE);
	writel(ul, base + AFE_UL_CON);
	if (readl(base + AFE_CONN2) != con2 || readl(base + AFE_CONN3) != con3 ||
	    readl(base + AFE_TONE) != tone || readl(base + AFE_UL_CON) != ul ||
	    readl(base + AFE_DAC) || !mt8377_tone_quiet(base))
		goto restore;

	writel(BIT(0), base + AFE_DAC);
	if (readl_poll_timeout(base + AFE_DAC, val, val == AFE_RUNNING, 10, 1000))
		goto restore;
	usleep_range(200, 300);
	writel(loop, base + AFE_LOOP);
	kunit_info(test, "leaf=%u path=%u mode=%u top=%x route=%x/%x tone=%x ul=%x loop=%x rates=%x\n",
		   leaf, path, mode, readl(base), readl(base + AFE_CONN2), readl(base + AFE_CONN3),
		   readl(base + AFE_TONE), readl(base + AFE_UL_CON), readl(base + AFE_LOOP),
		   readl(base + AFE_MODES));
	if (readl(base + AFE_LOOP) != loop || readl(base + AFE_MODES) != rates)
		goto restore;
	usleep_range(200, 300);
	mt8377_tone_sample(test, base);
	if (readl(base + AFE_DAC) == AFE_RUNNING && mt8377_tone_quiet(base))
		ret = 0;
restore:
	writel(0, base + AFE_DAC);
	if (readl_poll_timeout(base + AFE_DAC, val, !val, 10, 1000))
		return -EUCLEAN;
	writel(0, base + AFE_LOOP);
	writel(0, base + AFE_UL_CON);
	writel(0, base + AFE_TONE);
	writel(0, base + AFE_CONN3);
	writel(0, base + AFE_CONN2);
	writel(0, base + AFE_MODES);
	if (!mt8377_tone_idle(base) || readl(base + AFE_MODES) || readl(base) != top)
		return -EUCLEAN;
	return ret;
}

/* Request a coefficient read only. Bit 24 (write) stays zero. */
static int mt8377_aud_read_coeff(struct kunit *test, void __iomem *base, u8 leaf)
{
	void __iomem *ctl = base + 0x1e0;
	u32 before = readl(ctl), val, after;
	unsigned int i;

	if (before & ~GENMASK(30, 29)) {
		/* Leave any unexplained coefficient port state untouched. */
		kunit_info(test, "leaf=%u skipped=%x\n", leaf, before);
		return 0;
	}
	for (i = 0; i < 2; i++) {
		u32 start = readl(ctl);
		u64 ns = ktime_get_ns();
		int ret;

		writel(BIT(25) | (i << 16), ctl);
		ret = readl_poll_timeout_atomic(ctl, val, (val ^ start) & BIT(30), 0, 100);
		ns = ktime_get_ns() - ns;
		writel(0, ctl);
		after = readl(ctl);
		kunit_info(test, "leaf=%u tap=%u ready=%x/%x/%x ns=%llu rc=%d\n",
			   leaf, i, start, val, after, ns, ret);
		if (((start | val | after) & BIT(24)) || ((start ^ after) & BIT(29)) ||
		    (after & ~GENMASK(30, 29)))
			return -EUCLEAN;
		if (ret)
			break;
	}
	return 0;
}

static int mt8377_aud_taps(struct kunit *test, void __iomem *base, struct clk **clks,
			    void __iomem *meter)
{
	static const u8 steps[] = { 0, CLK_MT8377_AUD_ADC, 0, CLK_MT8377_AUD_I2S, 0 };
	u16 counts[ARRAY_SIZE(steps)][64];
	unsigned int i, j;
	u32 val;
	int ret;

	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		u8 leaf = steps[i];
		struct clk *gate = leaf ? clks[leaf] : NULL;
		u32 top = 0x80000078 & ~(leaf << 5);

		ret = clk_prepare_enable(gate);
		if (ret)
			return ret;
		ret = -EBUSY;
		if (!mt8377_tone_idle(base) || readl(base) != top)
			goto stop;
		writel(BIT(0), base + AFE_DAC);
		ret = readl_poll_timeout(base + AFE_DAC, val, val == AFE_RUNNING, 10, 1000);
		kunit_info(test, "step=%u gate=%u top=%x dac=%x\n", i, leaf, readl(base), val);
		for (j = 0; !ret && j < ARRAY_SIZE(counts[i]); j++) {
			int count = mt8377_test_count(meter, j);

			if (count < 0) {
				kunit_err(test, "meter %u failed at step %u: %d\n", j, i, count);
				ret = count;
			} else {
				counts[i][j] = count;
			}
		}
		if (!ret)
			ret = mt8377_aud_read_coeff(test, base, leaf);
		writel(0, base + AFE_DAC);
		if (readl_poll_timeout(base + AFE_DAC, val, !val, 10, 1000) ||
		    !mt8377_tone_idle(base) || readl(base) != top || ret == -EUCLEAN)
			return -EUCLEAN;
stop:
		clk_disable_unprepare(gate);
		if (readl(base) != 0x80000078)
			return -EUCLEAN;
		if (ret)
			return ret;
	}
	for (j = 0; j < ARRAY_SIZE(counts[0]); j++)
		if (j == 1 || j == 6 || (counts[1][j] && !counts[0][j] && !counts[2][j]) ||
		    (counts[3][j] && !counts[2][j] && !counts[4][j]))
			kunit_info(test, "meter=%02x samples=%d,%d,%d,%d,%d\n", j,
				   counts[0][j], counts[1][j], counts[2][j],
				   counts[3][j], counts[4][j]);
	return 0;
}

static void mt8377_aud_sweep(struct kunit *test, bool taps)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	static const u8 cases[][3] = {
		/* Optional clock, injection path, rate code. */
		{ 0, 0, 10 }, { 0, 1, 0 }, { 0, 1, 8 }, { 0, 1, 10 },
		{ 0, 2, 10 }, { 1, 1, 10 }, { 1, 2, 10 },
		{ 2, 1, 10 }, { 2, 2, 10 }, { 0, 1, 10 }, { 0, 0, 10 },
	};
	struct clk *clks[CLK_MT8377_AUD_NR_CLK], *afe;
	struct device *dev;
	void __iomem *base;
	unsigned int i;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	dev = kunit_device_register(test, taps ? "mt8377-aud-taps" : "mt8377-aud-tone");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap(dev, 0xc2071000, SZ_1K);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		clks[i] = mt8377_test_clk(test, "mediatek,mt8377-audsys", i);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clks[i]);
		KUNIT_ASSERT_EQ(test, __clk_get_enable_count(clks[i]), 0U);
	}

	afe = clks[CLK_MT8377_AUD_AFE];
	dev = clk_hw_get_dev(__clk_get_hw(afe));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_GE(test, pm_runtime_resume_and_get(dev), 0);
	kunit_info(test, "idle=%x con=%x/%x tone=%x ul=%x loop=%x\n", readl(base),
		   readl(base + AFE_CONN2), readl(base + AFE_CONN3), readl(base + AFE_TONE),
		   readl(base + AFE_UL_CON), readl(base + AFE_LOOP));
	ret = -EBUSY;
	if (readl(base) != AFE_IDLE_TOP || !mt8377_tone_idle(base))
		goto suspend;
	ret = clk_prepare_enable(afe);
	if (ret)
		goto suspend;
	if (taps) {
		struct clk *main = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys",
						   CLK_MT8377_MAINPLL);

		ret = IS_ERR_OR_NULL(main) ? -ENODEV :
			mt8377_aud_taps(test, base, clks, to_mt8377_pll(__clk_get_hw(main))->base);
		if (ret == -EUCLEAN)
			goto stuck;
		goto disable;
	}
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		u8 leaf = cases[i][0];
		struct clk *gate = leaf ? clks[leaf] : NULL;

		ret = clk_prepare_enable(gate);
		if (ret)
			break;
		ret = mt8377_tone_window(test, base, leaf, cases[i][1], cases[i][2]);
		if (ret == -EUCLEAN)
			goto stuck;
		clk_disable_unprepare(gate);
		if (readl(base) != 0x80000078)
			goto stuck;
		if (ret)
			break;
		cond_resched();
	}
disable:
	clk_disable_unprepare(afe);
	if (readl(base) != AFE_IDLE_TOP || !mt8377_tone_idle(base))
		goto stuck;
	kunit_info(test, "restored=%x dac=%x\n", readl(base), readl(base + AFE_DAC));
suspend:
	pm_runtime_put_sync(dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
	return;
stuck:
	KUNIT_FAIL(test, "AFE busy, reset required");
}

static void mt8377_aud_tone(struct kunit *test)
{
	mt8377_aud_sweep(test, false);
}

static void mt8377_aud_meter(struct kunit *test)
{
	mt8377_aud_sweep(test, true);
}

static struct kunit_case mt8377_aud_meter_cases[] = {
	KUNIT_CASE(mt8377_aud_meter),
	{}
};

static struct kunit_suite mt8377_aud_meter_suite = {
	.name = "mt8377-aud-taps",
	.test_cases = mt8377_aud_meter_cases,
};

static struct kunit_case mt8377_tone_cases[] = {
	KUNIT_CASE(mt8377_aud_tone),
	{}
};

static struct kunit_suite mt8377_tone_suite = {
	.name = "mt8377-aud-tone",
	.test_cases = mt8377_tone_cases,
};

/* Nothing is transferred. Only the stopped performance monitor is programmed. */
#define NLI_STA		0x00
#define NLI_IDLE	(BIT(16) | BIT(8))
#define NLI_CS		0x14
#define NLI_SOURCE	0x40
#define NLI_CLEAR	0x44
#define NLI_START	0x48
#define NLI_RD		0x50
#define NLI_WR		0x54
#define NLI_CYC		0x58

static void mt8377_nli_reset_counts(void __iomem *base)
{
	writel(1, base + NLI_CLEAR);
	readl(base + NLI_CLEAR);
	writel(0, base + NLI_CLEAR);
	readl(base + NLI_CLEAR);
}

static int mt8377_nli_measure(struct kunit *test, void __iomem *base)
{
	static const u16 period[] = { 1000, 4000, 8000 };
	u32 count[ARRAY_SIZE(period) + 1], stop, rd, wr;
	u64 before[ARRAY_SIZE(count)], after[ARRAY_SIZE(count)];
	unsigned long flags;
	int ret = 0, i;

	kunit_info(test, "idle=%x select=%x source=%x ctl=%x/%x counters=%x/%x/%x\n",
		   readl(base + NLI_STA), readl(base + NLI_CS), readl(base + NLI_SOURCE),
		   readl(base + NLI_CLEAR), readl(base + NLI_START), readl(base + NLI_RD),
		   readl(base + NLI_WR), readl(base + NLI_CYC));
	if (readl(base + NLI_STA) != NLI_IDLE || readl(base + NLI_CS) != 0x51430 ||
	    readl(base + NLI_SOURCE) || readl(base + NLI_START) || readl(base + NLI_CLEAR))
		return -EBUSY;

	mt8377_nli_reset_counts(base);
	if (readl(base + NLI_CYC) || readl(base + NLI_RD) || readl(base + NLI_WR))
		return -EIO;

	writel(1, base + NLI_START);
	if (readl(base + NLI_START) != 1)
		ret = -EIO;
	for (i = 0; !ret && i < ARRAY_SIZE(count); i++) {
		if (i)
			usleep_range(period[i - 1], period[i - 1] + 500);
		local_irq_save(flags);
		before[i] = ktime_get_ns();
		count[i] = readl(base + NLI_CYC);
		after[i] = ktime_get_ns();
		local_irq_restore(flags);
	}
	writel(0, base + NLI_START);
	if (readl(base + NLI_START))
		return -EIO;
	for (i = 1; !ret && i < ARRAY_SIZE(count); i++)
		kunit_info(test, "sample=%d ns=%llu/%llu cycles=%u\n", i,
			   before[i] - after[i - 1], after[i] - before[i - 1],
			   count[i] - count[i - 1]);
	stop = readl(base + NLI_CYC);
	rd = readl(base + NLI_RD);
	wr = readl(base + NLI_WR);
	usleep_range(1000, 1500);
	kunit_info(test, "stopped=%u/%u reads=%u writes=%u\n", stop, readl(base + NLI_CYC),
		   rd, wr);
	if (stop != readl(base + NLI_CYC) || rd || wr)
		ret = -EIO;
	/* Keep the stopped count for the next boot's read-only comparison. */
	if (readl(base + NLI_SOURCE) || readl(base + NLI_CLEAR) ||
	    readl(base + NLI_CS) != 0x51430)
		return -EIO;

	return ret;
}

/* Check the last Linux release against the hardware bit, never disable a shared gate. */
static int mt8377_test_shared_gate(struct kunit *test, const char *compat, u32 id)
{
	struct clk *clk = mt8377_test_clk(test, compat, id);
	unsigned int before, during, after;
	bool active;
	int ret;

	if (IS_ERR(clk))
		return PTR_ERR(clk);

	/* The normal writable gates propagate rate changes to the parent. */
	if (clk_hw_get_flags(__clk_get_hw(clk)) & CLK_SET_RATE_PARENT ||
	    !__clk_is_enabled(clk))
		return -EBUSY;

	before = __clk_get_enable_count(clk);
	ret = clk_prepare_enable(clk);
	if (ret)
		return ret;
	during = __clk_get_enable_count(clk);
	active = __clk_is_enabled(clk);
	clk_disable_unprepare(clk);
	after = __clk_get_enable_count(clk);
	active &= __clk_is_enabled(clk);

	kunit_info(test, "held=%s refs=%u/%u/%u running=%d\n",
		   __clk_get_name(clk), before, during, after, active);
	return active && during == before + 1 && after == before ? 0 : -EIO;
}

static void mt8377_clk_nli(struct kunit *test)
{
	static const u32 infra[] = {
		CLK_MT8377_INFRA_DBG, CLK_MT8377_INFRA_RINGOSC, CLK_MT8377_TOP_NLI,
		CLK_MT8377_TOP_EFUSE, CLK_MT8377_TOP_MCUDBG,
	};
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct resource res = DEFINE_RES_MEM(0xc100d000, SZ_256);
	struct device *dev;
	struct clk *clk, *top;
	void __iomem *base;
	unsigned int i;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	for (i = 0; i < ARRAY_SIZE(infra); i++) {
		ret = mt8377_test_shared_gate(test, "mediatek,mt8377-infracfg", infra[i]);
		KUNIT_ASSERT_EQ(test, ret, 0);
	}
	ret = mt8377_test_shared_gate(test, "mediatek,mt8377-pericfg", CLK_MT8377_CCIF);
	KUNIT_ASSERT_EQ(test, ret, 0);

	dev = kunit_device_register(test, "mt8377-nli-clock");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap_resource(dev, &res);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	clk = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_NLI_ARB);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk);
	top = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_NLI);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, top);
	KUNIT_ASSERT_EQ(test, clk_get_rate(clk), 83416666UL);
	KUNIT_ASSERT_TRUE(test, __clk_is_enabled(top));
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(clk));
	KUNIT_ASSERT_EQ(test, clk_prepare_enable(clk), 0);
	ret = __clk_is_enabled(clk) ? mt8377_nli_measure(test, base) : -EIO;
	if (__clk_is_enabled(clk) &&
	    (readl(base + NLI_STA) != NLI_IDLE || readl(base + NLI_START))) {
		kunit_err(test, "NLI busy, reset required\n");
		KUNIT_FAIL(test, "Leaving NLI clock enabled");
		return;
	}
	clk_disable_unprepare(clk);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(clk));
	KUNIT_EXPECT_TRUE(test, __clk_is_enabled(top));
}

/*
 * Use the phase of a completed, ordered register read relative to the CPU
 * cycle counter. Vary issue time so a fixed loop cannot imitate bus edges.
 * The interface clock can be independent of the peripheral's data clock.
 */
#ifdef CONFIG_HW_PERF_EVENTS
static int mt8377_apb_edges(struct kunit *test, struct perf_event *event,
			    const char *name, void __iomem *reg, bool half)
{
	u32 ticks[97], word = 0, changed = 0;
	unsigned long flags;
	u16 delta[32];
	int i, j;

	local_irq_save(flags);
	if (event->state != PERF_EVENT_STATE_ACTIVE || event->hw.idx != 31) {
		local_irq_restore(flags);
		return -EAGAIN;
	}
	for (i = 0; i < ARRAY_SIZE(ticks); i++) {
		u32 next;

		for (j = (i * 13) & 31; j; j--)
			asm volatile("nop");
		if (!reg)
			next = READ_ONCE(word);
		else if (half)
			next = readw_relaxed(reg);
		else
			next = readl_relaxed(reg);
		dsb(sy);
		isb();
		/* Read only the PMCCNTR reserved by the armv7 perf event. */
		asm volatile("mrc p15, 0, %0, c9, c13, 0" : "=r" (ticks[i]) : : "memory");
		if (i)
			changed |= next ^ word;
		word = next;
	}
	local_irq_restore(flags);

	kunit_info(test, "port=%s word=%x changed=%x\n", name, word, changed);
	for (i = 0; i < ARRAY_SIZE(ticks) - 1; i += ARRAY_SIZE(delta)) {
		for (j = 0; j < ARRAY_SIZE(delta); j++) {
			u32 d = ticks[i + j + 1] - ticks[i + j];

			if (!d || d > U16_MAX)
				return -ERANGE;
			delta[j] = d;
		}
		kunit_info(test, "port=%s start=%d cycles=%*phN\n",
			   name, i, (int)sizeof(delta), delta);
	}

	return changed ? -EIO : 0;
}

static int mt8377_apb_sample(struct kunit *test, struct device *dev, struct perf_event *event)
{
	static const struct {
		const char *name;
		u32 reg;
		int gate;
	} ports[] = {
		{ "local", 0, -1 },
		{ "gic", 0xc000b004, -1 },
		{ "emi", 0xc0003000, -1 },
		{ "infra", 0xc0001000, -1 },
		{ "peri", 0xc100000c, -1 },
		{ "dma", 0xc100100c, CLK_MT8377_APDMA },
		{ "nli", 0xc100d000, CLK_MT8377_NLI_ARB },
		{ "ccif", 0xc1007000, CLK_MT8377_CCIF },
		{ "acc", 0xc1016004, CLK_MT8377_ACCDET },
		/* Read only KP_DEBOUNCE while the input driver owns the gate. */
		{ "kp", 0xc100e018, CLK_MT8377_KP },
	};
	struct clk *clk;
	void __iomem *reg;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		int gate = ports[i].gate;
		bool idle = gate == CLK_MT8377_NLI_ARB || gate == CLK_MT8377_ACCDET;
		unsigned int kp_before = 0, kp_held = 0;

		reg = NULL;
		if (ports[i].reg) {
			reg = devm_ioremap(dev, ports[i].reg, 4);
			if (!reg)
				return -ENOMEM;
		}
		clk = NULL;
		if (gate >= 0) {
			clk = mt8377_test_clk(test, "mediatek,mt8377-pericfg", gate);
			if (IS_ERR(clk))
				return PTR_ERR(clk);
			if (gate == CLK_MT8377_CCIF && clk_get_rate(clk) != 41708333)
				return -EIO;
			if (gate == CLK_MT8377_KP) {
				kp_before = __clk_get_enable_count(clk);
				if (kp_before != 1 || !__clk_is_enabled(clk))
					return -EBUSY;
			}
			if (idle && __clk_is_enabled(clk))
				return -EBUSY;
			ret = clk_prepare_enable(clk);
			if (ret)
				return ret;
			if (gate == CLK_MT8377_KP)
				kp_held = __clk_get_enable_count(clk);
		}
		if (clk && !__clk_is_enabled(clk))
			ret = -EIO;
		else
			ret = mt8377_apb_edges(test, event, ports[i].name, reg,
					       gate == CLK_MT8377_ACCDET);
		/* Never stop a clock under a live controller. */
		if (idle && __clk_is_enabled(clk) &&
		    (gate == CLK_MT8377_ACCDET ? readw(reg) : readl(reg) != NLI_IDLE))
			return -EBUSY;
		clk_disable_unprepare(clk);
		if (gate == CLK_MT8377_KP) {
			unsigned int users = __clk_get_enable_count(clk);
			bool enabled = __clk_is_enabled(clk);

			kunit_info(test, "kp_users=%u,%u,%u enabled=%d\n",
				   kp_before, kp_held, users, enabled);
			if (!enabled || users != kp_before || kp_held != kp_before + 1)
				return -EIO;
		}
		if (ret || (idle && __clk_is_enabled(clk)))
			return ret ?: -EIO;
	}
	return 0;
}
#endif

static void mt8377_apb_clock(struct kunit *test)
{
#ifdef CONFIG_HW_PERF_EVENTS
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct perf_event_attr attr = {
		.type = PERF_TYPE_HARDWARE,
		.size = sizeof(attr),
		.config = PERF_COUNT_HW_CPU_CYCLES,
		.pinned = 1,
	};
	struct perf_event *event;
	unsigned long rate;
	struct clk *cpu, *bus;
	struct device *dev;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	dev = kunit_device_register(test, "mt8377-apb-clock");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	cpu = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_CPU);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, cpu);
	bus = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_AXI);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, bus);
	rate = clk_get_rate(cpu);
	KUNIT_ASSERT_TRUE(test, rate == 1209000000 || rate == 604500000);
	KUNIT_ASSERT_EQ(test, clk_get_rate(bus), 166833333UL);
	kunit_info(test, "cpu=%lu axi=%lu\n", rate, clk_get_rate(bus));
	event = perf_event_create_kernel_counter(&attr, -1, current, NULL, NULL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, event);
	ret = mt8377_apb_sample(test, dev, event);
	perf_event_release_kernel(event);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, clk_get_rate(cpu), rate);
	KUNIT_EXPECT_EQ(test, clk_get_rate(bus), 166833333UL);
#else
	kunit_skip(test, "requires ARM hardware performance counters");
#endif
}

static struct kunit_case mt8377_bus_cases[] = {
	KUNIT_CASE(mt8377_apb_clock),
	{}
};

static struct kunit_suite mt8377_bus_suite = {
	.name = "mt8377-apb-clock",
	.test_cases = mt8377_bus_cases,
};

static struct kunit_case mt8377_nli_cases[] = {
	KUNIT_CASE(mt8377_clk_nli),
	{}
};

static struct kunit_suite mt8377_nli_suite = {
	.name = "mt8377-nli-clock",
	.test_cases = mt8377_nli_cases,
};

static bool mt8377_rosc_inactive(void __iomem *base)
{
	return readw(base + MT8377_CA9_ROSC_CTRL) == 4 && !readw(base + 0x904) &&
	       !readw(base + 0x908) && !readw(base + 0x90c) &&
	       !readw(base + 0x910) && !readw(base + 0x914) &&
	       !readw(base + MT8377_CA9_ROSC_STATUS) && !readw(base + 0x920) &&
	       !readw(base + 0x940) && readw(base + 0x980) == 4 &&
	       !readw(base + 0x990) && !readw(base + MT8377_CA9_ROSC_MON) &&
	       !readw(base + 0x9b8) && readw(base + 0x9bc) == U16_MAX;
}

static int mt8377_rosc_window(struct kunit *test, struct clk *clk,
			      void __iomem *base, u16 window)
{
	unsigned long flags;
	u16 first = 0, last = 0, pulses = 0;
	u64 ns = 0;
	int ret;

	if (!mt8377_rosc_inactive(base) ||
	    readw(base + MT8377_CA9_ROSC_GATE) != MT8377_CA9_ROSC_26M_STOP)
		return -EBUSY;

	ret = clk_prepare_enable(clk);
	if (ret)
		return ret;
	ret = clk_prepare_enable(clk);
	if (ret)
		goto out;

	clk_disable_unprepare(clk);
	if (__clk_get_enable_count(clk) != 1 || readw(base + MT8377_CA9_ROSC_GATE)) {
		ret = -EIO;
		goto out;
	}

	/* First delay path, divide the reference by two. */
	writew(8, base + MT8377_CA9_ROSC_CTRL);
	writew(4, base + MT8377_CA9_ROSC_CTRL);
	writew(1, base + 0x90c);
	writew(5, base + MT8377_CA9_ROSC_CTRL);
	writew(window, base + 0x904);
	writew(1, base + 0x908);

	local_irq_save(flags);
	ns = ktime_get_mono_fast_ns();
	writew(7, base + MT8377_CA9_ROSC_CTRL);
	ret = readw_poll_timeout_atomic(base + MT8377_CA9_ROSC_STATUS, first,
					first & MT8377_CA9_ROSC_BUSY, 0, 40);
	if (!ret)
		ret = readw_poll_timeout_atomic(base + MT8377_CA9_ROSC_STATUS, last,
						!(last & MT8377_CA9_ROSC_BUSY), 1, 200);
	ns = ktime_get_mono_fast_ns() - ns;
	local_irq_restore(flags);
	pulses = readw(base + 0x918);
	writew(8, base + MT8377_CA9_ROSC_CTRL);
	writew(4, base + MT8377_CA9_ROSC_CTRL);
	writew(0, base + 0x90c);
	writew(0, base + 0x908);
	writew(0, base + 0x904);
	if (first != MT8377_CA9_ROSC_BUSY || last || !pulses || !mt8377_rosc_inactive(base))
		ret = ret ?: -EIO;
out:
	clk_disable_unprepare(clk);
	kunit_info(test, "window=%u busy=%x/%x ns=%llu data=%u gate=%x users=%u ret=%d\n",
		   window, first, last, ns, pulses, readw(base + MT8377_CA9_ROSC_GATE),
		   __clk_get_enable_count(clk), ret);
	if (readw(base + MT8377_CA9_ROSC_GATE) != MT8377_CA9_ROSC_26M_STOP ||
	    __clk_get_enable_count(clk)) {
		kunit_err(test, "Oscillator clock stuck, reset required\n");
		return -EIO;
	}
	return ret;
}

static void mt8377_clk_ring(struct kunit *test)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	void __iomem *base;
	struct clk *ref;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	ref = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_CA9_ROSC_26M);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ref);
	KUNIT_ASSERT_EQ(test, clk_get_rate(ref), 26000000UL);
	KUNIT_ASSERT_EQ(test, __clk_get_enable_count(ref), 0U);
	base = to_mt8377_pll(__clk_get_hw(ref))->base;
	KUNIT_ASSERT_EQ(test, mt8377_rosc_window(test, ref, base, 680), 0);
	KUNIT_ASSERT_EQ(test, mt8377_rosc_window(test, ref, base, 1360), 0);
}

static struct kunit_case mt8377_ring_cases[] = {
	KUNIT_CASE(mt8377_clk_ring),
	{}
};

static struct kunit_suite mt8377_ring_suite = {
	.name = "mt8377-ring-clock",
	.test_cases = mt8377_ring_cases,
};

/* Counterpart to the APB control on the AXI bus. Never start the 2D engine. */
static int mt8377_mm_port_clock(struct kunit *test, struct device *dev, void __iomem *engine)
{
#ifdef CONFIG_HW_PERF_EVENTS
	struct perf_event_attr attr = {
		.type = PERF_TYPE_HARDWARE,
		.size = sizeof(attr),
		.config = PERF_COUNT_HW_CPU_CYCLES,
		.pinned = 1,
	};
	struct perf_event *event;
	void __iomem *peri, *mm, *larb;
	struct clk *cpu;
	int ret;

	cpu = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_CPU);
	if (IS_ERR(cpu))
		return PTR_ERR(cpu);
	if (clk_get_rate(cpu) != 1209000000)
		return -EBUSY;
	peri = devm_ioremap(dev, 0xc100000c, 4);
	mm = devm_ioremap(dev, 0xc20c0300, 4);
	larb = devm_ioremap(dev, 0xc20c1070, 4);
	if (!peri || !mm || !larb)
		return -ENOMEM;

	event = perf_event_create_kernel_counter(&attr, -1, current, NULL, NULL);
	if (IS_ERR(event))
		return PTR_ERR(event);
	ret = mt8377_apb_edges(test, event, "peri", peri, false) ?:
	      mt8377_apb_edges(test, event, "mm", mm, false) ?:
	      mt8377_apb_edges(test, event, "larb", larb, false) ?:
	      mt8377_apb_edges(test, event, "status", engine + 0x0c, true) ?:
	      mt8377_apb_edges(test, event, "slow", engine + 0x14, false);
	perf_event_release_kernel(event);
	if (clk_get_rate(cpu) != 1209000000)
		return -EIO;
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}

/*
 * Hold LARB3 across all three samples. Probe the independent 2D clock
 * without changing any engine, reset, AXI or address register.
 */
static void mt8377_clk_g2d(struct kunit *test)
{
	struct resource res = DEFINE_RES_MEM(0xc20c5000, SZ_256);
	struct clk *g2d, *main;
	void __iomem *meter, *engine;
	struct regmap *map;
	struct device *dev;
	u32 gate[3], axi[3], reset[3];
	int counts[3][64], i, j;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001")) {
		kunit_skip(test, "manual diagnostic only");
		return;
	}
	g2d = mt8377_test_clk(test, "mediatek,mt8377-mmsys2", CLK_MT8377_MM2_G2D);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, g2d);
	main = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_MAINPLL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, main);
	meter = to_mt8377_pll(__clk_get_hw(main))->base;
	map = syscon_regmap_lookup_by_compatible("mediatek,mt8377-mmsys2");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, map);
	dev = kunit_device_register(test, "mt8377-g2d-clock");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	engine = devm_ioremap_resource(dev, &res);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, engine);

	KUNIT_ASSERT_EQ(test, clk_prepare(g2d), 0);
	for (i = 0; i < 3; i++) {
		if (i == 1) {
			ret = clk_enable(g2d);
			if (ret)
				break;
		}
		ret = regmap_read(map, 0x300, &gate[i]) ?:
		      regmap_read(map, 0x400, &axi[i]) ?:
		      regmap_read(map, 0x30c, &reset[i]);
		if (ret || (gate[i] & (BIT(0) | BIT(17))) ||
		    !!(gate[i] & BIT(3)) != (i != 1) || reset[i] ||
		    (axi[i] & GENMASK(3, 2)) ||
		    (i && gate[i] != (gate[0] ^ (i == 1 ? BIT(3) : 0)))) {
			ret = -EBUSY;
			goto release;
		}
		kunit_info(test, "phase=%u gate=%x axi=%x reset=%x\n",
			   i, gate[i], axi[i], reset[i]);
		if (i == 1) {
			u16 status = readw(engine + 0x0c);

			kunit_info(test, "status=%x irq=%x slow=%x mode=%x roi=%x\n",
				   status, readw(engine + 0x10), readl(engine + 0x14),
				   readl(engine + 0x04), readl(engine + 0x40));
			if (status) {
				KUNIT_FAIL(test, "unexpected G2D activity, keeping clock on");
				return;
			}
			ret = mt8377_mm_port_clock(test, dev, engine);
			if (ret)
				goto release;
		}
		for (j = 0; j < ARRAY_SIZE(counts[i]); j++) {
			ret = mt8377_test_count(meter, j);
			if (ret < 0)
				break;
			counts[i][j] = ret;
			ret = 0;
		}
release:
		if (i == 1)
			clk_disable(g2d);
		if (ret)
			break;
	}
	clk_unprepare(g2d);
	KUNIT_ASSERT_EQ(test, ret, 0);
	for (j = 0; j < ARRAY_SIZE(counts[0]); j++) {
		if (j == 1 || j == 6 || (counts[1][j] && !counts[0][j] && !counts[2][j]))
			kunit_info(test, "tap=%02x samples=%d,%d,%d\n",
				   j, counts[0][j], counts[1][j], counts[2][j]);
	}
}

static struct kunit_case mt8377_g2d_cases[] = {
	KUNIT_CASE(mt8377_clk_g2d),
	{}
};

static struct kunit_suite mt8377_g2d_suite = {
	.name = "mt8377-g2d-clock",
	.test_cases = mt8377_g2d_cases,
};

/* Time one immediate conversion. The data register clears ready on read. */
#define ADC_TIMED	0x00
#define ADC_REQUEST	0x04
#define ADC_STATUS	0x14
#define ADC_WARM	BIT(11)
#define ADC_BUSY	BIT(0)
#define ADC_DATA0	0x18
#define ADC_READY	BIT(12)
#define ADC_MISC	0x94
#define ADC_LIST	0x9c

static int mt8377_adc_one(void __iomem *base, u16 div, bool warm, u64 *duration)
{
	u16 mode = warm ? ADC_WARM : 0;
	u16 status, data;
	u64 start;
	int ret;

	if (readw(base + ADC_TIMED) || readw(base + ADC_REQUEST) ||
	    readw(base + ADC_LIST) || (readw(base + ADC_STATUS) & ~ADC_WARM))
		return -EBUSY;
	writew(div, base + ADC_MISC);
	writew(mode, base + ADC_STATUS);
	if (readw(base + ADC_MISC) != div || readw(base + ADC_STATUS) != mode ||
	    (readw(base + ADC_DATA0) & ADC_READY))
		return -EIO;

	start = ktime_get_ns();
	writew(BIT(0), base + ADC_REQUEST);
	ret = readw_poll_timeout(base + ADC_STATUS, status, status & ADC_BUSY, 0, 1000);
	if (!ret)
		ret = readw_poll_timeout(base + ADC_DATA0, data, data & ADC_READY, 0, 5000);
	*duration = ktime_get_ns() - start;
	writew(0, base + ADC_REQUEST);
	if (readw_poll_timeout(base + ADC_STATUS, status, !(status & ADC_BUSY), 1, 5000))
		return -ETIMEDOUT;
	if (readw(base + ADC_REQUEST) || status != mode ||
	    (readw(base + ADC_DATA0) & ADC_READY))
		return -EIO;
	return ret;
}

static void mt8377_clk_adc(struct kunit *test)
{
	static const u16 divs[] = { 48, 96, 72, 192 };
	struct resource res = DEFINE_RES_MEM(0xc1006000, SZ_256);
	struct clk *adc, *therm;
	struct device *dev;
	void __iomem *base;
	u64 plain, warm;
	int ret, i, j;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001")) {
		kunit_skip(test, "manual diagnostic only");
		return;
	}
	adc = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_AUXADC);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, adc);
	therm = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_THERM);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, therm);
	dev = kunit_device_register(test, "mt8377-auxadc-clock");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap_resource(dev, &res);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(therm));
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(adc));
	KUNIT_ASSERT_EQ(test, clk_get_rate(adc), 41708333UL);
	KUNIT_ASSERT_EQ(test, clk_prepare_enable(adc), 0);
	if (!__clk_is_enabled(adc) || readw(base + ADC_TIMED) || readw(base + ADC_REQUEST) ||
	    readw(base + 0x10) || readw(base + ADC_STATUS) || readw(base + ADC_LIST) ||
	    readw(base + ADC_MISC) != 48) {
		KUNIT_FAIL(test, "unexpected initial state");
		goto put;
	}
	/* Use the inherited divider and slower even dividers only. */
	for (i = 0; i < ARRAY_SIZE(divs); i++) {
		for (j = 0; j < 9; j++) {
			ret = mt8377_adc_one(base, divs[i], false, &plain);
			if (!ret)
				ret = mt8377_adc_one(base, divs[i], true, &warm);
			if (ret) {
				KUNIT_FAIL(test, "div=%u pair=%u error=%d status=%x",
					   divs[i], j, ret, readw(base + ADC_STATUS));
				goto restore;
			}
			kunit_info(test, "div=%u pair=%u plain=%llu warm=%llu\n",
				   divs[i], j, plain, warm);
		}
	}
restore:
	if (readw(base + ADC_REQUEST) || (readw(base + ADC_STATUS) & ADC_BUSY)) {
		KUNIT_FAIL(test, "converter busy, retaining clock");
		return;
	}
	writew(0, base + ADC_STATUS);
	writew(48, base + ADC_MISC);
	KUNIT_EXPECT_EQ(test, readw(base + ADC_MISC), 48);
	KUNIT_EXPECT_EQ(test, readw(base + ADC_STATUS), 0);
	KUNIT_EXPECT_EQ(test, readw(base + ADC_LIST), 0);
put:
	clk_disable_unprepare(adc);
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(adc));
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(therm));
}

static struct kunit_case mt8377_adc_cases[] = {
	KUNIT_CASE(mt8377_clk_adc),
	{}
};

static struct kunit_suite mt8377_adc_suite = {
	.name = "mt8377-aux-clock",
	.test_cases = mt8377_adc_cases,
};

/* Separate the thermal AHB bus cadence from ADC conversion latency. */
#define THERM_ENABLE	0x00
#define THERM_PERIOD	0x04
#define THERM_INTERVAL	0x08
#define THERM_IRQ_EN	0x0c
#define THERM_IRQ_ST	0x10
#define THERM_SAMPLE	0x38
#define THERM_BUS	0x3c
#define THERM_POLL	0x40
#define THERM_TIMEOUT	0x44
#define THERM_MUX	0x54
#define THERM_START	0x60
#define THERM_MUX_ADDR	0x68
#define THERM_EN_ADDR	0x74
#define THERM_VALID	0x78
#define THERM_RESULT	0x7c
#define THERM_RD_CTRL	0x80
#define THERM_READY	0x84
#define THERM_SHIFT	0x88
#define THERM_WR_CTRL	0x8c
#define THERM_MSR0	0x90
#define THERM_IMMD0	0xa0

/* Nothing here selects an analog sensor, enables interrupts or targets RAM. */
static const struct {
	u32 offset, active, reset;
} mt8377_thermal_setup[] = {
	{ THERM_IRQ_EN, 0 },
	{ THERM_SAMPLE, 0 },
	{ THERM_POLL, 15 },
	{ THERM_TIMEOUT, 0xff, U32_MAX },
	{ THERM_MUX, 0 },
	{ THERM_START, 0 },		/* Keep the converter idle */
	{ THERM_MUX_ADDR, 0xc1006004 },	/* AUXADC_CON1 */
	{ THERM_EN_ADDR, 0xc1006004 },
	{ THERM_VALID, 0xc100f004 },	/* TEMPMONCTL1, always valid */
	{ THERM_RESULT, 0xc100f004 },	/* Same 32-bit period word */
	{ THERM_RD_CTRL, 0 },		/* One stable status and result word */
	{ THERM_READY, 12 },		/* Bit 12 clear */
	{ THERM_SHIFT, 0 },
	{ THERM_WR_CTRL, 0 },		/* No optional writes */
};

static bool mt8377_thermal_check(void __iomem *base, bool active)
{
	const typeof(*mt8377_thermal_setup) *cfg;
	int i;

	for (i = 0; i < ARRAY_SIZE(mt8377_thermal_setup); i++) {
		cfg = &mt8377_thermal_setup[i];
		if (readl(base + cfg->offset) != (active ? cfg->active : cfg->reset))
			return false;
	}
	return true;
}

/* The CPU and sequencer use the same CON1 request and CON3 busy bit. */
static int mt8377_thermal_control(struct kunit *test, void __iomem *adc)
{
	u16 status, data = 0, request;
	int ret;

	writew(BIT(0), adc + ADC_REQUEST);
	request = readw(adc + ADC_REQUEST);
	ret = readw_poll_timeout(adc + ADC_STATUS, status, status & ADC_BUSY, 0, 1000);
	if (!ret)
		ret = readw_poll_timeout(adc + ADC_DATA0, data, data & ADC_READY, 0, 5000);
	writew(0, adc + ADC_REQUEST);
	if (readw_poll_timeout(adc + ADC_STATUS, status, !status, 1, 5000) ||
	    readw(adc + ADC_REQUEST))
		return -EBUSY;
	kunit_info(test, "set=%x ready=%x clear=0\n", request, data);
	return request == BIT(0) && !ret && !(readw(adc + ADC_DATA0) & ADC_READY) ? 0 : -EIO;
}

static int mt8377_thermal_window(struct kunit *test, void __iomem *base,
				  void __iomem *adc, u32 unit, u32 interval, u32 valid)
{
	u16 div = readw(adc + ADC_MISC);
	u64 edge[9] = {}, width[9] = {};
	u32 value, bus, enabled, states = 0;
	u32 live, immediate, irq;
	int i, ret = 0;

	writel(unit, base + THERM_PERIOD);
	writel(interval, base + THERM_INTERVAL);
	if (!mt8377_thermal_check(base, true) || readl(base + THERM_BUS) ||
	    readl(base + THERM_PERIOD) != unit || readl(base + THERM_INTERVAL) != interval ||
	    readw(adc + ADC_STATUS) || readw(adc + ADC_REQUEST) || readw(adc + ADC_MISC) != div)
		return -EIO;
	writel(valid, base + THERM_READY);
	if (readl(base + THERM_READY) != valid)
		return -EIO;
	writel(1, base + THERM_ENABLE);
	for (i = 0; i < ARRAY_SIZE(edge); i++) {
		ret = readl_poll_timeout(base + THERM_BUS, value, value, 0, 50000);
		if (ret)
			break;
		edge[i] = ktime_get_ns();
		states |= value;
		ret = readl_poll_timeout(base + THERM_BUS, value, !value, 0, 10000);
		if (ret)
			break;
		width[i] = ktime_get_ns() - edge[i];
	}
	bus = readl(base + THERM_BUS);
	enabled = readl(base + THERM_ENABLE);
	live = readl(base + THERM_MSR0);
	immediate = readl(base + THERM_IMMD0);
	irq = readl(base + THERM_IRQ_ST);
	writel(0, base + THERM_ENABLE);
	if (readl(base + THERM_ENABLE))
		return -EBUSY;
	/* Wait past one full measurement interval before releasing either clock. */
	usleep_range(20000, 21000);
	if (readl_poll_timeout(base + THERM_BUS, value, !value, 1, 100000) ||
	    readw(adc + ADC_STATUS) || readw(adc + ADC_REQUEST))
		return -EBUSY;
	value = readl(base + THERM_MSR0);
	writel(12, base + THERM_READY);
	kunit_info(test, "valid=%x live=%x immediate=%x irq=%x\n",
		   valid, live, immediate, irq);
	kunit_info(test, "unit=%u interval=%u edges=%d msr=%x div=%u states=%x\n",
		   unit, interval, i, value, div, states);
	kunit_info(test, "wait=%d en=%x bus=%x req=%x status=%x\n",
		   ret, enabled, bus, readw(adc + ADC_REQUEST), readw(adc + ADC_STATUS));
	for (i = 1; i < ARRAY_SIZE(edge) && width[i]; i++)
		kunit_info(test, "unit=%u interval=%u edge=%d ns=%llu width=%llu\n",
			   unit, interval, i, edge[i] - edge[i - 1], width[i]);
	if (readw(adc + ADC_MISC) != div || (readw(adc + ADC_DATA0) & ADC_READY))
		return -EIO;
	return ret;
}

static void mt8377_clk_thermal(struct kunit *test)
{
	static const u16 period[][3] = {
		{ 255, 63, 12 }, { 511, 63, 12 }, { 255, 127, 12 }, { 127, 63, 12 },
		/* TEMPMONCTL1 bit 0 is set, unlike bit 12. Compare both polarities. */
		{ 255, 127, 0 }, { 255, 127, BIT(5) },
	};
	struct resource adc_res = DEFINE_RES_MEM(0xc1006000, SZ_256);
	struct resource temp_res = DEFINE_RES_MEM(0xc100f000, SZ_256);
	struct clk *adc, *therm;
	void __iomem *base, *aux;
	struct device *dev;
	int i, ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001")) {
		kunit_skip(test, "manual diagnostic only");
		return;
	}
	adc = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_AUXADC);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, adc);
	therm = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_THERM);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, therm);
	KUNIT_ASSERT_EQ(test, clk_get_rate(therm), 41708333UL);
	dev = kunit_device_register(test, "mt8377-thermal-clock");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	aux = devm_ioremap_resource(dev, &adc_res);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, aux);
	base = devm_ioremap_resource(dev, &temp_res);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(therm));
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(adc));
	KUNIT_ASSERT_EQ(test, clk_prepare_enable(adc), 0);
	ret = clk_prepare_enable(therm);
	if (ret)
		goto put_adc;
	if (!__clk_is_enabled(adc) || !__clk_is_enabled(therm) || readl(base + THERM_ENABLE) ||
	    readl(base + THERM_PERIOD) || readl(base + THERM_INTERVAL) || readl(base + THERM_BUS) ||
	    !mt8377_thermal_check(base, false) || readw(aux + ADC_TIMED) || readw(aux + ADC_REQUEST) ||
	    readw(aux + ADC_STATUS) || readw(aux + ADC_LIST) || readw(aux + ADC_MISC) != 48 ||
	    (readw(aux + ADC_DATA0) & ADC_READY)) {
		ret = -EINVAL;
		goto put;
	}
	ret = mt8377_thermal_control(test, aux);
	if (ret == -EBUSY) {
		KUNIT_FAIL(test, "ADC busy, retaining clocks");
		return;
	}
	if (ret)
		goto put;
	for (i = 0; i < ARRAY_SIZE(mt8377_thermal_setup); i++)
		writel(mt8377_thermal_setup[i].active, base + mt8377_thermal_setup[i].offset);
	for (i = 0; i < ARRAY_SIZE(period); i++) {
		ret = mt8377_thermal_window(test, base, aux, period[i][0], period[i][1],
					     period[i][2]);
		if (ret)
			break;
	}
	if (readl(base + THERM_ENABLE) || readl(base + THERM_BUS) ||
	    readw(aux + ADC_REQUEST) || readw(aux + ADC_STATUS)) {
		KUNIT_FAIL(test, "target still active, retaining both clocks and routes");
		return;
	}
	KUNIT_EXPECT_EQ(test, readw(aux + ADC_MISC), 48);
	for (i = ARRAY_SIZE(mt8377_thermal_setup) - 1; i >= 0; i--)
		writel(mt8377_thermal_setup[i].reset, base + mt8377_thermal_setup[i].offset);
	writel(0, base + THERM_PERIOD);
	writel(0, base + THERM_INTERVAL);
	KUNIT_EXPECT_TRUE(test, mt8377_thermal_check(base, false));
	KUNIT_EXPECT_EQ(test, readl(base + THERM_PERIOD), 0);
	KUNIT_EXPECT_EQ(test, readl(base + THERM_INTERVAL), 0);
put:
	clk_disable_unprepare(therm);
put_adc:
	clk_disable_unprepare(adc);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(adc));
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(therm));
}

static struct kunit_case mt8377_thermal_cases[] = {
	KUNIT_CASE(mt8377_clk_thermal),
	{}
};

static struct kunit_suite mt8377_thermal_suite = {
	.name = "mt8377-thermal-clock",
	.test_cases = mt8377_thermal_cases,
};

static void mt8377_clk_fix(struct kunit *test)
{
	struct clk *fix, *legacy, *main;
	void __iomem *meter;
	unsigned int users;
	int ref, count;
	u32 gate;

	fix = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_FIX);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, fix);
	legacy = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_LCD);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, legacy);
	main = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_MAINPLL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, main);
	meter = to_mt8377_pll(__clk_get_hw(main))->base;

	/* Never interrupt the clock feeding the private peripherals. */
	KUNIT_ASSERT_TRUE(test, clk_is_match(fix, legacy));
	KUNIT_ASSERT_TRUE(test, clk_hw_get_flags(__clk_get_hw(fix)) & CLK_IS_CRITICAL);
	KUNIT_ASSERT_TRUE(test, __clk_is_enabled(fix));
	KUNIT_ASSERT_EQ(test, regmap_read(mt8377_fix.map, 0x20, &gate), 0);
	KUNIT_EXPECT_EQ(test, gate & BIT(14), 0);
	users = __clk_get_enable_count(fix);
	ref = mt8377_test_count(meter, 1);
	count = mt8377_test_count(meter, 0x21);
	kunit_info(test, "rate=%lu users=%u ref=%d tap21=%d\n",
		   clk_get_rate(fix), users, ref, count);
	KUNIT_EXPECT_GE(test, users, 2U);
	KUNIT_EXPECT_EQ(test, clk_get_rate(fix), 13000000UL);
	KUNIT_EXPECT_EQ(test, ref, 2049);
	KUNIT_EXPECT_TRUE(test, count == 1024 || count == 1025);
}

static void mt8377_clk_msdc2(struct kunit *test)
{
	struct mt8377_root_clk *mux;
	struct clk *sel, *osc, *fast;
	u32 old, value = 0, gates, restored;
	int ret;

	sel = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_MSDC2_SEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sel);
	fast = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_WPLL197);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, fast);
	osc = clk_get_parent(sel);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, osc);
	mux = to_mt8377_root(__clk_get_hw(sel));

	/* The unclaimed leaf must remain off, including during parent changes. */
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x10, &gates), 0);
	KUNIT_ASSERT_NE(test, gates & BIT(17), 0);
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x0c, &old), 0);
	KUNIT_ASSERT_EQ(test, old & GENMASK(6, 5), 0);
	KUNIT_ASSERT_EQ(test, clk_get_rate(sel), 26000000UL);
	KUNIT_ASSERT_EQ(test, clk_get_rate(fast), 196608000UL);
	KUNIT_ASSERT_EQ(test, clk_prepare(sel), 0);
	ret = clk_set_parent(sel, fast);
	clk_unprepare(sel);
	if (!ret)
		clk_set_parent(sel, osc);
	KUNIT_ASSERT_EQ(test, ret, -EBUSY);

	KUNIT_ASSERT_EQ(test, clk_set_parent(sel, fast), 0);
	KUNIT_EXPECT_EQ(test, regmap_read(mux->map, 0x0c, &value), 0);
	KUNIT_EXPECT_EQ(test, value, old | BIT(5));
	KUNIT_EXPECT_EQ(test, clk_get_rate(sel), 196608000UL);
	KUNIT_EXPECT_EQ(test, regmap_read(mux->map, 0x10, &gates), 0);
	KUNIT_EXPECT_NE(test, gates & BIT(17), 0);
	KUNIT_ASSERT_EQ(test, clk_set_parent(sel, osc), 0);
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x0c, &restored), 0);
	KUNIT_EXPECT_EQ(test, restored, old);
	kunit_info(test, "source=%x,%x,%x prepared=%d\n", old, value, restored, ret);
	KUNIT_EXPECT_EQ(test, clk_get_rate(sel), 26000000UL);
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x10, &gates), 0);
	KUNIT_EXPECT_NE(test, gates & BIT(17), 0);
}

/* The third host is disconnected at the pin mux. Keep it that way. */
static bool mt8377_msdc2_pads_off(void __iomem *gpio)
{
	/* GPIO182..184 and GPIO185..187, five three-bit fields per word. */
	return !(readw(gpio) & GENMASK(14, 6)) &&
	       !(readw(gpio + 16) & GENMASK(8, 0));
}

static bool mt8377_msdc2_idle(void __iomem *base, void __iomem *gpio)
{
	return mt8377_msdc2_pads_off(gpio) &&
	       readl(base + 0x100) == 0x20101111 && readl(base + 0x104) == 4 &&
	       readl(base) == 0x98 && !readl(base + 8) &&
	       !readl(base + 0xc) && !readl(base + 0x10) &&
	       !readl(base + 0x14) && readl(base + 0x30) == 0x100000 &&
	       !readl(base + 0x34) && !readl(base + 0x38) &&
	       !readl(base + 0x3c) && readl(base + 0x98) == 0x6000 &&
	       !readl(base + 0x9c);
}

/* Clock divider only, no command or data, PIO retained and CLK tri-stated. */
static int mt8377_msdc2_step(void __iomem *base, u32 cfg, u64 *duration, u32 *first)
{
	u32 result;
	u64 start;
	int ret;

	start = ktime_get_ns();
	writel(cfg, base);
	*first = readl(base);
	ret = readl_poll_timeout(base, result, result & BIT(7), 0, 10000);
	*duration = ktime_get_ns() - start;
	if (ret)
		return ret;
	return result == (cfg | BIT(7)) ? 0 : -EIO;
}

static int mt8377_msdc2_measure(struct kunit *test, void __iomem *base, void __iomem *gpio,
				u32 source)
{
	static const u8 divisors[] = { 63, 127, 255, 127, 255, 127, 63 };
	u64 duration;
	u32 first;
	int i, ret = 0;

	if (!mt8377_msdc2_idle(base, gpio))
		return -EBUSY;

	for (i = 0; i < ARRAY_SIZE(divisors); i++) {
		u32 cfg = (divisors[i] << 8) | BIT(3);

		if (!mt8377_msdc2_pads_off(gpio))
			return -EHOSTDOWN;
		ret = mt8377_msdc2_step(base, cfg, &duration, &first);
		kunit_info(test, "src=%x div=%u first=%x stable_ns=%llu rc=%d\n",
			   source, divisors[i], first, duration, ret);
		if (ret)
			return -EHOSTDOWN;
	}
	/* Restore the inherited drive setting only with the pads still disconnected. */
	if (!mt8377_msdc2_pads_off(gpio) ||
	    mt8377_msdc2_step(base, BIT(4) | BIT(3), &duration, &first) ||
	    !mt8377_msdc2_idle(base, gpio))
		return -EHOSTDOWN;
	return 0;
}

static void mt8377_msdc2_clock(struct kunit *test)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	static const u8 source[] = { 0, 1, 2, 1, 0 };
	struct mt8377_root_clk *mux;
	struct clk *sel, *leaf, *parent[3];
	struct mt8377_pll *pll;
	struct device *dev;
	void __iomem *base, *gpio;
	u32 word, gates;
	unsigned int before, during, after;
	int i, ret, count;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	dev = kunit_device_register(test, "mt8377-msdc2-clock-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	gpio = devm_ioremap(dev, 0xc0005e40, 0x20);
	KUNIT_ASSERT_NOT_NULL(test, gpio);
	KUNIT_ASSERT_TRUE(test, mt8377_msdc2_pads_off(gpio));
	KUNIT_ASSERT_NOT_NULL(test, devm_request_mem_region(dev, 0xc1250000, 0x108, "mt8377-msdc2-test"));
	base = devm_ioremap(dev, 0xc1250000, 0x108);
	KUNIT_ASSERT_NOT_NULL(test, base);
	sel = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_MSDC2_SEL);
	leaf = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_MSDC2);
	parent[1] = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_WPLL197);
	parent[2] = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_AUDPLL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sel);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, leaf);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, parent[1]);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, parent[2]);
	parent[0] = clk_get_parent(sel);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, parent[0]);
	pll = to_mt8377_pll(__clk_get_hw(parent[2]));
	KUNIT_ASSERT_EQ(test, readw(pll->base + MT8377_AUDPLL_CON0), 0x5b00);
	KUNIT_ASSERT_EQ(test, readw(pll->base + MT8377_AUDPLL_CON1), 0);
	KUNIT_ASSERT_EQ(test, readw(pll->base + MT8377_AUDPLL_CON0 + 8), 0xff00);
	KUNIT_ASSERT_EQ(test, mt8377_test_count(pll->base, 0x11), 0);
	mux = to_mt8377_root(__clk_get_hw(sel));
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x0c, &word), 0);
	KUNIT_ASSERT_EQ(test, word, 1U);
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x10, &gates), 0);
	KUNIT_ASSERT_TRUE(test, gates & BIT(17));
	KUNIT_ASSERT_EQ(test, __clk_get_enable_count(leaf), 0U);
	KUNIT_ASSERT_EQ(test, clk_get_rate(parent[0]), 26000000UL);
	KUNIT_ASSERT_EQ(test, clk_get_rate(parent[1]), 196608000UL);
	KUNIT_ASSERT_EQ(test, clk_get_rate(parent[2]), 208000000UL);
	KUNIT_ASSERT_EQ(test, clk_hw_get_num_parents(&mux->hw), 3U);
	KUNIT_ASSERT_FALSE(test, clk_hw_get_flags(__clk_get_hw(parent[1])) & CLK_IS_CRITICAL);
	KUNIT_ASSERT_FALSE(test, gates & BIT(16));
	KUNIT_ASSERT_TRUE(test, __clk_is_enabled(parent[1]));
	for (i = 0; i < ARRAY_SIZE(source); i++) {
		ret = mt8377_mux_check_off(mux);
		if (ret)
			break;
		ret = clk_set_parent(sel, parent[source[i]]);
		if (ret)
			break;
		if (regmap_read(mux->map, 0x0c, &word) ||
		    word != (1U | (source[i] << 5))) {
			ret = -EIO;
			break;
		}
		before = __clk_get_enable_count(parent[1]);
		ret = clk_prepare_enable(leaf);
		if (ret)
			break;
		during = __clk_get_enable_count(parent[1]);
		count = mt8377_test_count(pll->base, 0x11);
		kunit_info(test, "select=%x aud_count=%d\n", word, count);
		if ((source[i] == 2 ? abs(count - 16392) > 2 : count != 0) ||
		    clk_get_rate(leaf) != clk_get_rate(parent[source[i]]))
			ret = -EIO;
		else
			ret = mt8377_msdc2_measure(test, base, gpio, word);
		if (ret == -EHOSTDOWN) {
			kunit_err(test, "uncertain MSDC2 state, retaining clocks for watchdog\n");
			msleep(35000);
			KUNIT_FAIL(test, "MSDC2 watchdog missing");
			return;
		}
		clk_disable_unprepare(leaf);
		after = __clk_get_enable_count(parent[1]);
		if (regmap_read(mux->map, 0x10, &gates) || mt8377_mux_check_off(mux))
			ret = -EIO;
		kunit_info(test, "votes=%u/%u/%u hosts=%x tap=%x\n",
			   before, during, after, ~gates >> 15 & 0xf,
			   readw(pll->base + MT8377_WPLL_CON0));
		if (during != before + 1 || after != before || (gates & BIT(16)) ||
		    !(gates & BIT(17)) || !__clk_is_enabled(parent[1]))
			ret = -EIO;
		if (ret)
			break;
	}
	KUNIT_EXPECT_EQ(test, clk_set_parent(sel, parent[0]), 0);
	KUNIT_EXPECT_EQ(test, mt8377_test_count(pll->base, 0x11), 0);
	KUNIT_EXPECT_EQ(test, readw(pll->base + MT8377_AUDPLL_CON0), 0x5b00);
	KUNIT_EXPECT_EQ(test, regmap_read(mux->map, 0x0c, &word), 0);
	KUNIT_EXPECT_EQ(test, word, 1U);
	KUNIT_EXPECT_EQ(test, regmap_read(mux->map, 0x10, &gates), 0);
	KUNIT_EXPECT_TRUE(test, gates & BIT(17));
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(leaf), 0U);
	KUNIT_EXPECT_TRUE(test, mt8377_msdc2_pads_off(gpio));
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static struct kunit_case mt8377_msdc2_cases[] = {
	KUNIT_CASE(mt8377_msdc2_clock),
	{}
};

static struct kunit_suite mt8377_msdc2_suite = {
	.name = "mt8377-msdc2-clock",
	.test_cases = mt8377_msdc2_cases,
};

/* Observe the MIPI PLL test output without switching the panel or any pads. */
static void mt8377_mipi_taps(struct kunit *test)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct clk *main, *dpi, *tx, *dsi, *engine;
	struct mt8377_root_clk *mux;
	u16 counts[64][5];
	void __iomem *meter, *base;
	struct device *dev;
	u32 top, infra, actual, wanted;
	bool acquired = false;
	int i, j, count, ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	main = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_MAINPLL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, main);
	meter = to_mt8377_pll(__clk_get_hw(main))->base;
	dpi = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_DPI_SEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dpi);
	mux = to_mt8377_root(__clk_get_hw(dpi));
	tx = clk_get_parent(dpi);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, tx);
	KUNIT_ASSERT_STREQ(test, __clk_get_name(tx), "mt8377_mipi_tx");
	KUNIT_ASSERT_EQ(test, clk_get_rate(tx), 143000000UL);
	dev = clk_hw_get_dev(__clk_get_hw(tx));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_TRUE(test, pm_runtime_active(dev));
	engine = mt8377_test_clk(test, "mediatek,mt8377-mmsys", CLK_MT8377_MM_DSI);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, engine);
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(engine));
	dsi = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_DSI);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dsi);
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(dsi));
	dev = kunit_device_register(test, "mt8377-mipi-taps");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap(dev, 0xc20a3800, 0x34);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x890, &infra), 0);
	KUNIT_ASSERT_EQ(test, infra & 0x1110, 0x100);
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x20, &top), 0);
	KUNIT_ASSERT_EQ(test, top & (BIT(9) | BIT(7)), 0);
	KUNIT_ASSERT_EQ(test, readl(base), 0x23);
	KUNIT_ASSERT_EQ(test, readl(base + 4), 0x320);
	KUNIT_ASSERT_EQ(test, readl(base + 8), 0);
	KUNIT_ASSERT_EQ(test, readl(base + 12), 0x7000);

	/* FMDEN alone, then the unused controller clock, then reverse both. */
	ret = 0;
	for (i = 0; i < 5; i++) {
		wanted = i >= 1 && i <= 3 ? BIT(5) : 0;
		if (i == 1 || i == 4) {
			actual = readl(base + 8);
			if (actual != (i == 1 ? 0 : BIT(5))) {
				ret = -EBUSY;
				break;
			}
			writel(wanted, base + 8);
			acquired = true;
		}
		if (i == 2) {
			ret = clk_prepare_enable(dsi);
			if (ret)
				break;
		}
		ret = regmap_read(mux->map, 0x20, &actual);
		if (!ret) {
			kunit_info(test, "phase=%d top=%x meter=%x\n",
				   i, actual, readl(base + 8));
			if (readl(base + 8) != wanted ||
			    actual != (i == 2 ? top & ~BIT(10) : top) ||
			    __clk_is_enabled(engine) || readl(base) != 0x23 ||
			    readl(base + 4) != 0x320 || readl(base + 12) != 0x7000)
				ret = -EIO;
		}
		for (j = 0; !ret && j < ARRAY_SIZE(counts); j++) {
			count = mt8377_test_count(meter, j);
			if (count < 0)
				ret = count;
			else
				counts[j][i] = count;
		}
		if (i == 2)
			clk_disable_unprepare(dsi);
		if (ret)
			break;
	}
	actual = readl(base + 8);
	if (acquired && (actual & BIT(5)))
		writel(actual & ~BIT(5), base + 8);
	KUNIT_EXPECT_EQ(test, readl(base + 8), 0);
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(dsi));
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(engine));
	KUNIT_ASSERT_EQ(test, ret, 0);
	for (j = 0; j < ARRAY_SIZE(counts); j++)
		kunit_info(test, "tap=%02x samples=%u,%u,%u,%u,%u\n", j,
			   counts[j][0], counts[j][1], counts[j][2], counts[j][3], counts[j][4]);
}

static struct kunit_case mt8377_mipi_cases[] = {
	KUNIT_CASE(mt8377_mipi_taps),
	{}
};

static struct kunit_suite mt8377_mipi_suite = {
	.name = "mt8377-mipi-taps",
	.test_cases = mt8377_mipi_cases,
};

/* Time the disconnected FIFO with the CRTC stopped. No DMA or pad writes. */
#define SPI_CFG0	0x00
#define SPI_CFG1	0x04
#define SPI_TX		0x10
#define SPI_RX		0x14
#define SPI_CMD		0x18
#define SPI_DONE	0x1c
#define SPI_IDLE	0x20

struct mt8377_spi_probe {
	struct clk *engine, *top;
	bool stop_engine;
	struct regmap *infra, *mm;
	void __iomem *base, *gpio;
};

static bool mt8377_spi_pads_off(void __iomem *gpio)
{
	/* Compare all four alternate groups against the installed handoff. */
	static const u8 pads[][2] = {
		{ 69, 1 }, { 70, 1 }, { 76, 1 }, { 81, 1 },
		{ 83, 0 }, { 84, 0 }, { 85, 0 }, { 86, 0 },
		{ 164, 1 }, { 165, 1 }, { 166, 1 }, { 168, 1 },
		{ 183, 0 }, { 185, 0 }, { 186, 0 }, { 187, 0 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pads); i++) {
		u8 pin = pads[i][0];
		u16 sel = readw(gpio + (pin / 5) * 16);

		if (((sel >> ((pin % 5) * 3)) & 7) != pads[i][1])
			return false;
	}
	return true;
}

static bool mt8377_spi_quiet(struct mt8377_spi_probe *p)
{
	void __iomem *base = p->base;

	return mt8377_spi_pads_off(p->gpio) &&
	       readl(base + SPI_IDLE) == 1 && !readl(base + SPI_CMD) &&
	       !readl(base + SPI_CFG0) && !readl(base + SPI_CFG1) &&
	       !readl(base + 8) && !readl(base + 12);
}

static int mt8377_spi_packet(struct kunit *test, struct mt8377_spi_probe *p,
			     unsigned int half, bool gap, bool gate)
{
	struct clk *target = p->stop_engine ? p->engine : p->top;
	struct regmap *map = p->stop_engine ? p->mm : p->infra;
	u32 offset = p->stop_engine ? 8 : 0x20;
	u32 bit = p->stop_engine ? BIT(1) : BIT(7);
	void __iomem *base = p->base;
	u32 cfg = 0x07070000 | (half - 1) * 0x101;
	u32 busy, idle, done, cmd, top, bank, state = 0;
	u64 start, before, after, end;
	int i, ret = 0;

	if (!mt8377_spi_quiet(p) ||
	    regmap_read(p->infra, 0x20, &top) ||
	    (top & (BIT(9) | BIT(7) | BIT(5))) != BIT(9) ||
	    regmap_read(p->mm, 8, &bank) || (bank & (BIT(4) | BIT(1))) != BIT(4))
		return -EBUSY;

	writel(cfg, base + SPI_CFG0);
	writel(31 << 16 | 7, base + SPI_CFG1);
	if (readl(base + SPI_CFG0) != cfg || readl(base + SPI_CFG1) != (31 << 16 | 7) ||
	    readl(base + SPI_CMD) || readl(base + SPI_IDLE) != 1 ||
	    !mt8377_spi_pads_off(p->gpio)) {
		ret = -EIO;
		goto restore;
	}
	/* Exactly one 32-byte packet. ACT is the only command bit set. */
	for (i = 0; i < 8; i++)
		writel(0, base + SPI_TX);

	start = ktime_get_ns();
	writel(BIT(0), base + SPI_CMD);
	busy = readl(base + SPI_IDLE);
	if (gap && !busy)
		udelay(120);
	before = ktime_get_ns();
	if (gap && !busy) {
		u32 expected = p->stop_engine ? bank : top;

		/* Do not access SPI until the gate has reopened. */
		if (gate)
			clk_disable(target);
		ret = regmap_read(map, offset, &state);
		udelay(1500);
		if (gate && clk_enable(target))
			return -EHOSTDOWN;
		if (regmap_read(map, offset, &idle) || idle != expected)
			return -EHOSTDOWN;
		if (ret || state != (expected | (gate ? bit : 0)))
			ret = -EIO;
	}
	after = ktime_get_ns();
	if (readl_poll_timeout(base + SPI_IDLE, idle, idle == 1, 0, 10000))
		return -ETIMEDOUT;
	end = ktime_get_ns();
	done = readl(base + SPI_DONE);
	cmd = readl(base + SPI_CMD);
	kunit_info(test, "half=%u gate=%u top=%x during=%x mm=%x busy=%x done=%x cmd=%x pre=%llu gap=%llu post=%llu\n",
		   half, gate, top, state, bank, busy, done, cmd, before - start,
		   after - before, end - after);
	if (busy || (done & ~BIT(0)) || (cmd & ~BIT(0)))
		ret = -EIO;
	for (i = 0; i < 8; i++)
		readl(base + SPI_RX);
restore:
	writel(0, base + SPI_CMD);
	writel(0, base + SPI_CFG1);
	writel(0, base + SPI_CFG0);
	if (!mt8377_spi_quiet(p))
		return -EIO;
	return ret;
}

/* Observe the raw, active-low SPI 80 without enabling GIC delivery. */
#define SPI_GIC_MASK	BIT(16)
#define SPI_GIC_BANK	12

static bool mt8377_spi_masked(void __iomem *gic, void __iomem *pol)
{
	return !(readl(pol) & SPI_GIC_MASK) &&
	       !(readl(gic + GIC_DIST_ENABLE_SET + SPI_GIC_BANK) & SPI_GIC_MASK) &&
	       !(readl(gic + GIC_DIST_ACTIVE_SET + SPI_GIC_BANK) & SPI_GIC_MASK) &&
	       !(readl(gic + GIC_DIST_CONFIG + 28) & BIT(1));
}

static int mt8377_spi_irq_packets(struct kunit *test, struct mt8377_spi_probe *p,
				  void __iomem *gic, void __iomem *pol)
{
	static const u32 commands[] = {
		BIT(0), BIT(16) | BIT(0),
		BIT(17) | BIT(16) | BIT(4) | BIT(0),
		BIT(17) | BIT(16) | BIT(1),
	};
	void __iomem *pending = gic + GIC_DIST_PENDING_SET + SPI_GIC_BANK;
	void __iomem *base = p->base;
	u32 idle, busy, done, again, top, bank, level, before, during, after;
	unsigned int i, j;
	int ret = 0;

	if (!mt8377_spi_masked(gic, pol) || !mt8377_spi_quiet(p) ||
	    !(readl(pending) & SPI_GIC_MASK) || readl(base + SPI_DONE) ||
	    regmap_read(p->infra, 0x20, &top) ||
	    (top & (BIT(9) | BIT(7) | BIT(5))) != (BIT(9) | BIT(7)) ||
	    regmap_read(p->mm, 8, &bank) || (bank & (BIT(4) | BIT(1))) != BIT(4))
		return -EBUSY;

	writel(0x07077f7f, base + SPI_CFG0);
	writel(31 << 16 | 7, base + SPI_CFG1);
	for (i = 0; i < ARRAY_SIZE(commands); i++) {
		u32 cmd = commands[i];

		before = !!(readl(pending) & SPI_GIC_MASK);
		if (!mt8377_spi_masked(gic, pol) || !mt8377_spi_pads_off(p->gpio) ||
		    !before || readl(base + SPI_CFG0) != 0x07077f7f ||
		    readl(base + SPI_CFG1) != (31 << 16 | 7) ||
		    readl(base + SPI_IDLE) != 1) {
			if (i == 3)
				return -EHOSTDOWN;
			ret = -EIO;
			break;
		}
		for (j = 0; j < 8; j++)
			writel(0, base + SPI_TX);
		writel(cmd, base + SPI_CMD);
		busy = readl(base + SPI_IDLE);
		if (readl_poll_timeout(base + SPI_IDLE, idle, idle == 1, 0, 10000))
			return -ETIMEDOUT;
		udelay(2);
		during = !!(readl(pending) & SPI_GIC_MASK);
		done = readl(base + SPI_DONE);
		ret = readl_poll_timeout(pending, level, level & SPI_GIC_MASK, 1, 500);
		after = !!(level & SPI_GIC_MASK);
		again = readl(base + SPI_DONE);
		kunit_info(test, "cmd=%x top=%x mm=%x busy=%x idle=%x done=%x,%x raw80=%u,%u,%u\n",
			   cmd, top, bank, busy, idle, done, again, before, during, after);
		for (j = 0; j < 8; j++)
			readl(base + SPI_RX);
		if (ret || busy || during != !i || done != (i == 2 ? 2 : 1) || again ||
		    !mt8377_spi_masked(gic, pol)) {
			if (i == 2 || (done & BIT(1)))
				return -EHOSTDOWN;
			ret = -EIO;
			break;
		}
	}
	writel(0, base + SPI_CMD);
	writel(0, base + SPI_CFG1);
	writel(0, base + SPI_CFG0);
	if (!mt8377_spi_quiet(p) || !(readl(pending) & SPI_GIC_MASK))
		return -EIO;
	return ret;
}

enum mt8377_spi_case {
	SPI_TEST_FIFO,
	SPI_TEST_TOP,
	SPI_TEST_ENGINE,
	SPI_TEST_IRQ,
};

static void mt8377_spi_experiment(struct kunit *test, enum mt8377_spi_case mode)
{
	static const u16 periods[] = { 256, 128, 64, 256 };
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct mt8377_spi_probe p = { .stop_engine = mode == SPI_TEST_ENGINE };
	bool gap = mode == SPI_TEST_ENGINE || mode == SPI_TEST_TOP;
	void __iomem *gic = NULL, *pol = NULL;
	struct device *dev, *provider;
	struct clk *sel;
	u32 top, final;
	int i, ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	dev = kunit_device_register(test, "mt8377-spi-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	p.engine = mt8377_test_clk(test, "mediatek,mt8377-mmsys", CLK_MT8377_MM_SPI);
	p.top = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_SPI);
	sel = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_DPI_SEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, p.engine);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, p.top);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sel);
	p.infra = to_mt8377_root(__clk_get_hw(sel))->map;
	p.mm = syscon_regmap_lookup_by_compatible("mediatek,mt8377-mmsys");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, p.mm);
	provider = clk_hw_get_dev(__clk_get_hw(p.engine));
	KUNIT_ASSERT_NOT_NULL(test, provider);
	KUNIT_ASSERT_EQ(test, regmap_read(p.infra, 0x20, &top), 0);
	KUNIT_ASSERT_EQ(test, top & (BIT(9) | BIT(7)), BIT(9) | BIT(7));
	KUNIT_ASSERT_EQ(test, __clk_get_enable_count(p.engine), 0U);
	KUNIT_ASSERT_EQ(test, __clk_get_enable_count(p.top), 0U);
	p.gpio = devm_ioremap(dev, 0xc0005c00, 0x260);
	KUNIT_ASSERT_NOT_NULL(test, p.gpio);
	KUNIT_ASSERT_TRUE(test, mt8377_spi_pads_off(p.gpio));
	KUNIT_ASSERT_NOT_NULL(test, devm_request_mem_region(dev, 0xc2097000, 0x2c, "mt8377-spi-test"));
	p.base = devm_ioremap(dev, 0xc2097000, 0x2c);
	KUNIT_ASSERT_NOT_NULL(test, p.base);

	if (mode == SPI_TEST_IRQ) {
		gic = devm_ioremap(dev, 0xc000b000, SZ_4K);
		pol = devm_ioremap(dev, 0xc0009058, 4);
		KUNIT_ASSERT_NOT_NULL(test, gic);
		KUNIT_ASSERT_NOT_NULL(test, pol);
	}

	KUNIT_ASSERT_GE(test, pm_runtime_resume_and_get(provider), 0);
	ret = mode == SPI_TEST_IRQ ? 0 : clk_prepare_enable(p.top);
	if (ret)
		goto put;
	ret = clk_prepare_enable(p.engine);
	if (ret)
		goto drop;
	kunit_info(test, "pads=16 engine=%lu top=%lu idle=%x cmd=%x cfg=%x,%x\n",
		   clk_get_rate(p.engine), clk_get_rate(p.top), readl(p.base + SPI_IDLE),
		   readl(p.base + SPI_CMD), readl(p.base), readl(p.base + SPI_CFG1));
	if (mode == SPI_TEST_IRQ)
		ret = mt8377_spi_irq_packets(test, &p, gic, pol);
	else
		for (i = 0; i < ARRAY_SIZE(periods) && !ret; i++)
			ret = mt8377_spi_packet(test, &p, gap ? 256 : periods[i], gap,
						gap && (i == 1 || i == 2));
	if (ret == -ETIMEDOUT || ret == -EHOSTDOWN) {
		kunit_err(test, "SPI idle or clock restore failed, keeping clocks\n");
		/* Let the already armed watchdog recover without further MMIO. */
		msleep(35000);
		KUNIT_FAIL(test, "SPI watchdog missing");
		return;
	}
	clk_disable_unprepare(p.engine);
drop:
	if (mode != SPI_TEST_IRQ)
		clk_disable_unprepare(p.top);
put:
	pm_runtime_put_sync(provider);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, regmap_read(p.infra, 0x20, &final), 0);
	KUNIT_EXPECT_EQ(test, final, top);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(p.engine), 0U);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(p.top), 0U);
	KUNIT_EXPECT_TRUE(test, mt8377_spi_pads_off(p.gpio));
}

static void mt8377_spi_pio(struct kunit *test)
{
	mt8377_spi_experiment(test, SPI_TEST_FIFO);
}

static void mt8377_spi_top(struct kunit *test)
{
	mt8377_spi_experiment(test, SPI_TEST_TOP);
}

static struct kunit_case mt8377_spi_cases[] = {
	KUNIT_CASE(mt8377_spi_pio),
	{}
};

static struct kunit_suite mt8377_spi_suite = {
	.name = "mt8377-spi-pio",
	.test_cases = mt8377_spi_cases,
};

static struct kunit_case mt8377_spi_top_cases[] = {
	KUNIT_CASE(mt8377_spi_top),
	{}
};

static struct kunit_suite mt8377_spi_top_suite = {
	.name = "mt8377-spi-top",
	.test_cases = mt8377_spi_top_cases,
};

static void mt8377_spi_engine(struct kunit *test)
{
	mt8377_spi_experiment(test, SPI_TEST_ENGINE);
}

static struct kunit_case mt8377_spi_engine_cases[] = {
	KUNIT_CASE(mt8377_spi_engine),
	{}
};

static struct kunit_suite mt8377_spi_engine_suite = {
	.name = "mt8377-spi-engine",
	.test_cases = mt8377_spi_engine_cases,
};

static void mt8377_spi_irq(struct kunit *test)
{
	mt8377_spi_experiment(test, SPI_TEST_IRQ);
}

static struct kunit_case mt8377_spi_irq_cases[] = {
	KUNIT_CASE(mt8377_spi_irq),
	{}
};

static struct kunit_suite mt8377_spi_irq_suite = {
	.name = "mt8377-spi-irq",
	.test_cases = mt8377_spi_irq_cases,
};

#if IS_BUILTIN(CONFIG_SPI_MT65XX)
KUNIT_DEFINE_ACTION_WRAPPER(mt8377_test_spi_unregister, spi_unregister_device, struct spi_device *);

static void mt8377_spi_host(struct kunit *test)
{
	static const u8 lengths[][2] = { { 32 }, { 65 }, { 3, 35 }, { 1 }, { 96 } };
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct device *dev __free(put_device) =
		bus_find_device_by_name(&platform_bus_type, NULL, "c2097000.spi");
	struct spi_board_info info = {
		.modalias = "mt8377-test",
		.max_speed_hz = 1000000,
	};
	struct spi_controller *host;
	struct spi_device *spi;
	void __iomem *gpio;
	struct clk *engine, *top;
	struct device *owner;
	unsigned int i, j;
	bool suspended, masked;
	u8 *tx, *rx;
	int irq;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc) || !dev) {
		kunit_skip(test, "needs the isolated SPI test tree");
		return;
	}
	KUNIT_ASSERT_TRUE(test, of_device_is_compatible(dev->of_node, "mediatek,mt8377-spi"));
	KUNIT_ASSERT_EQ(test, device_get_child_node_count(dev), 0U);
	KUNIT_ASSERT_FALSE(test, device_property_present(dev, "pinctrl-0"));
	KUNIT_ASSERT_FALSE(test, device_property_present(dev, "cs-gpios"));
	KUNIT_ASSERT_TRUE(test, pm_runtime_suspended(dev));
	owner = kunit_device_register(test, "mt8377-spi-host-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, owner);
	gpio = devm_ioremap(owner, 0xc0005c00, 0x260);
	KUNIT_ASSERT_NOT_NULL(test, gpio);
	KUNIT_ASSERT_TRUE(test, mt8377_spi_pads_off(gpio));
	host = dev_get_drvdata(dev);
	KUNIT_ASSERT_NOT_NULL(test, host);
	irq = platform_get_irq(to_platform_device(dev), 0);
	KUNIT_ASSERT_GT(test, irq, 0);
	KUNIT_ASSERT_EQ(test, irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked), 0);
	KUNIT_ASSERT_TRUE(test, masked);
	engine = mt8377_test_clk(test, "mediatek,mt8377-mmsys", CLK_MT8377_MM_SPI);
	top = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_SPI);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, engine);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, top);
	KUNIT_ASSERT_EQ(test, clk_get_rate(engine), 130000000UL);
	KUNIT_ASSERT_EQ(test, __clk_get_enable_count(engine), 0U);
	KUNIT_ASSERT_EQ(test, __clk_get_enable_count(top), 0U);
	tx = kunit_kmalloc(test, 96, GFP_KERNEL);
	rx = kunit_kmalloc(test, 96, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tx);
	KUNIT_ASSERT_NOT_NULL(test, rx);
	memset(tx, 0, 96);

	spi = spi_new_device(host, &info);
	KUNIT_ASSERT_NOT_NULL(test, spi);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, mt8377_test_spi_unregister, spi), 0);
	kunit_info(test, "pads=16 min=%u max=%u irq=%d\n",
		   host->min_speed_hz, host->max_speed_hz, irq);
	for (i = 0; i < ARRAY_SIZE(lengths); i++) {
		unsigned int total = 0, count = 0, before, irqs;
		struct spi_transfer xfers[2] = {};
		struct spi_message message;
		int ret;

		KUNIT_ASSERT_TRUE(test, mt8377_spi_pads_off(gpio));
		memset(rx, 0x5a, 96);
		spi_message_init(&message);
		for (j = 0; j < ARRAY_SIZE(xfers) && lengths[i][j]; j++) {
			struct spi_transfer *xfer = &xfers[j];

			xfer->len = lengths[i][j];
			xfer->speed_hz = 500000;
			xfer->tx_buf = tx + total;
			xfer->rx_buf = rx + total;
			KUNIT_ASSERT_FALSE(test, host->can_dma(host, spi, xfer));
			total += xfer->len;
			count += DIV_ROUND_UP(xfer->len, 32);
			spi_message_add_tail(xfer, &message);
		}
		before = kstat_irqs_usr(irq);
		ret = spi_sync(spi, &message);
		irqs = kstat_irqs_usr(irq) - before;
		kunit_info(test, "bytes=%u,%u actual=%u irqs=%u rc=%d\n",
			   lengths[i][0], lengths[i][1], message.actual_length, irqs, ret);
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_ASSERT_EQ(test, message.actual_length, total);
		KUNIT_ASSERT_EQ(test, irqs, count);
		KUNIT_ASSERT_PTR_EQ(test, memchr_inv(rx + total, 0x5a, 96 - total), NULL);
		KUNIT_ASSERT_EQ(test, read_poll_timeout(pm_runtime_suspended, suspended,
							suspended, 100, 200000, false, dev), 0);
		KUNIT_ASSERT_EQ(test, irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked), 0);
		KUNIT_ASSERT_TRUE(test, masked);
		KUNIT_ASSERT_EQ(test, __clk_get_enable_count(engine), 0U);
		KUNIT_ASSERT_EQ(test, __clk_get_enable_count(top), 0U);
	}
	kunit_info(test, "messages=%u masked=1 released=1\n", i);
	KUNIT_EXPECT_TRUE(test, mt8377_spi_pads_off(gpio));
}

static struct kunit_case mt8377_spi_host_cases[] = {
	KUNIT_CASE(mt8377_spi_host),
	{}
};

static struct kunit_suite mt8377_spi_host_suite = {
	.name = "mt8377-spi-host",
	.test_cases = mt8377_spi_host_cases,
};
kunit_test_suite(mt8377_spi_host_suite);
#endif

/*
 * CPU0 restores the test gate independently of CPU1's access. DPI
 * remains read-only. ACCDET may exercise a disabled debounce latch.
 */
struct mt8377_read_window {
	void __iomem *reg;
	struct regmap *map;
	struct clk *gate;
	u32 during, restored, value;
	u16 gate_reg;
	bool half, program;
	int ready, start, step, sample;
	u64 begin, end;
};

static int mt8377_read_pair(void *data)
{
	struct mt8377_read_window *w = data;
	int i, ret;

	if (smp_processor_id()) {
		smp_store_release(&w->ready, 1);
		for (i = 0; i < 4000000; i++) {
			if (smp_load_acquire(&w->start))
				break;
		}
		if (i == 4000000 || w->start < 0)
			return -ETIMEDOUT;
		w->begin = ktime_get_mono_fast_ns();
		smp_store_release(&w->step, 1);
		if (w->program)
			writew(32, w->reg);
		w->value = w->half ? readw(w->reg) : readl(w->reg);
		w->end = ktime_get_mono_fast_ns();
		smp_store_release(&w->step, 2);
		return 0;
	}

	for (i = 0; i < 4000000; i++) {
		if (smp_load_acquire(&w->ready))
			break;
	}
	if (i == 4000000)
		return -ETIMEDOUT;
	if (w->gate)
		clk_disable(w->gate);
	ret = regmap_read(w->map, w->gate_reg, &w->during);
	smp_store_release(&w->start, ret ? -1 : 1);
	for (i = 0; i < 500000; i++)
		barrier();
	w->sample = smp_load_acquire(&w->step);
	if (w->gate && clk_enable(w->gate))
		return -EHOSTDOWN;
	return ret ?: regmap_read(w->map, w->gate_reg, &w->restored);
}

/* Distinguish the register read path from the clock sampling a write. */
static int mt8377_acc_gate_windows(struct kunit *test, struct regmap *map,
				    void __iomem *base, struct clk *clk, bool program)
{
	struct mt8377_read_window w;
	u16 stored, latched;
	int i, ret;

	guard(cpus_read_lock)();
	if (num_online_cpus() != 2 || !cpu_online(0) || !cpu_online(1) ||
	    __clk_get_enable_count(clk) != 1 || !mt8377_acc_idle(base) ||
	    readw(base + ACC_DEB3) != 16 || readw(base + ACC_DEB) != 16)
		return -EBUSY;

	for (i = 0; i < 3; i++) {
		w = (struct mt8377_read_window) {
			.reg = base + ACC_DEB3,
			.map = map,
			.gate = i == 1 ? clk : NULL,
			.gate_reg = 0x10,
			.half = true,
			.program = program,
		};
		ret = stop_machine_cpuslocked(mt8377_read_pair, &w, cpu_online_mask);
		kunit_info(test, "phase=%d gates=%x/%x state=%d value=%x ns=%llu rc=%d\n",
			   i, w.during, w.restored, w.sample, w.value, w.end - w.begin, ret);
		if (!__clk_is_enabled(clk))
			return -EHOSTDOWN;
		if (program) {
			u16 restored;

			usleep_range(150, 200);
			stored = readw(base + ACC_DEB3);
			latched = readw(base + ACC_DEB);
			writew(16, base + ACC_DEB3);
			if (readw_poll_timeout(base + ACC_DEB, restored, restored == 16, 1, 250) ||
			    readw(base + ACC_DEB3) != 16 || !mt8377_acc_idle(base))
				return -EIO;
			kunit_info(test, "phase=%d stored=%u latched=%u restored=%u\n",
				   i, stored, latched, restored);
			if (stored != latched || (stored != 32 && (i != 1 || stored != 16)))
				return -EIO;
		}
		if (ret || w.sample < 1 || !!(w.during & BIT(22)) != (i == 1) ||
		    (w.restored & BIT(22)) ||
		    (i != 1 && (w.value != (program ? 32 : 16) || w.sample != 2)))
			return ret ?: -EIO;
	}

	return readw(base + ACC_DEB3) == 16 && mt8377_acc_idle(base) ? 0 : -EIO;
}

static void mt8377_acc_gate_test(struct kunit *test, bool program)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct resource res = DEFINE_RES_MEM(0xc1016000, SZ_4K);
	struct device *dev;
	struct regmap *map;
	struct clk *clk;
	void __iomem *base;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	dev = kunit_device_register(test, "mt8377-acc-gate");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap_resource(dev, &res);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, base);
	map = syscon_regmap_lookup_by_compatible("mediatek,mt8377-pericfg");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, map);
	clk = mt8377_test_clk(test, "mediatek,mt8377-pericfg", CLK_MT8377_ACCDET);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk);
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(clk));
	KUNIT_ASSERT_EQ(test, clk_prepare_enable(clk), 0);
	ret = __clk_is_enabled(clk) ?
	      mt8377_acc_gate_windows(test, map, base, clk, program) : -EIO;
	if (__clk_get_enable_count(clk))
		clk_disable_unprepare(clk);
	else
		clk_unprepare(clk);
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(clk));
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static void mt8377_acc_gate(struct kunit *test)
{
	mt8377_acc_gate_test(test, false);
}

static void mt8377_acc_program(struct kunit *test)
{
	mt8377_acc_gate_test(test, true);
}

static struct kunit_case mt8377_program_cases[] = {
	KUNIT_CASE(mt8377_acc_program),
	{}
};

static struct kunit_suite mt8377_program_suite = {
	.name = "mt8377-acc-program",
	.test_cases = mt8377_program_cases,
};

static struct kunit_case mt8377_acc_gate_cases[] = {
	KUNIT_CASE(mt8377_acc_gate),
	{}
};

static struct kunit_suite mt8377_acc_gate_suite = {
	.name = "mt8377-acc-gate",
	.test_cases = mt8377_acc_gate_cases,
};

/* Keep an independent MIPI vote after DRM blanks the CRTC. */
static int mt8377_dpi_read_windows(struct kunit *test, struct regmap *map,
				   void __iomem *base, struct clk *pixel,
				   struct clk *interface)
{
	const u8 regs[] = { 0xa0, 0xa4, 0xac };
	const u8 masks[] = { 0, 7, 9, 0 };
	u32 orig, ctl, status;
	unsigned int i, j;
	int ret;

	if (regmap_read(map, 0x20, &orig) || (orig & (BIT(9) | BIT(7) | BIT(5))) ||
	    __clk_get_enable_count(pixel) != 1 || __clk_get_enable_count(interface) != 1)
		return -EBUSY;
	ctl = readl(base + 0x14);
	status = readl(base + 0xa0);
	kunit_info(test, "top=%x divider=%x status=%x en=%x fifo=%x\n",
		   orig, ctl, status, readl(base), readl(base + 0xb4));
	if (readl(base) || readl(base + 0xb4) || (status & 0x3f) || ctl != 0x80000101)
		return -EBUSY;

	guard(cpus_read_lock)();
	if (num_online_cpus() != 2 || !cpu_online(0) || !cpu_online(1))
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u32 ref = readl(base + regs[i]);

		for (j = 0; j < ARRAY_SIZE(masks); j++) {
			struct mt8377_read_window w = {
				.reg = base + regs[i],
				.map = map,
				.gate_reg = 0x20,
				.gate = masks[j] == 9 ? pixel : masks[j] == 7 ? interface : NULL,
			};
			u32 expected = masks[j] ? orig | BIT(masks[j]) : orig;

			ret = stop_machine_cpuslocked(mt8377_read_pair, &w, cpu_online_mask);
			kunit_info(test, "offset=%x bit=%d top=%x/%x state=%d value=%x ns=%llu rc=%d\n",
				   regs[i], masks[j], w.during, w.restored, w.sample, w.value,
				   w.end - w.begin, ret);
			if (ret || w.restored != orig || w.during != expected ||
			    w.sample < 1 || w.value != ref)
				return ret ?: -EIO;
		}
	}
	return readl(base) || readl(base + 0x14) != ctl || readl(base + 0xa0) != status ?
		-EIO : 0;
}

static void mt8377_dpi_inputs(struct kunit *test)
{
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct device *dpi __free(put_device) =
		bus_find_device_by_name(&platform_bus_type, NULL, "c208c000.display-controller");
	struct clk_bulk_data clks[4] = {};
	struct device *dev;
	struct regmap *map;
	void __iomem *base;
	unsigned int i;
	u32 top, after;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}
	KUNIT_ASSERT_NOT_NULL(test, dpi);
	KUNIT_ASSERT_TRUE(test, pm_runtime_suspended(dpi));
	dev = kunit_device_register(test, "mt8377-dpi-clock-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = devm_ioremap(dev, 0xc208c000, 0xb8);
	KUNIT_ASSERT_NOT_NULL(test, base);
	clks[0].clk = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_DPI_SEL);
	clks[1].clk = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_DPI);
	clks[2].clk = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_SPI);
	clks[3].clk = mt8377_test_clk(test, "mediatek,mt8377-mmsys", CLK_MT8377_MM_DPI);
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clks[i].clk);
		KUNIT_ASSERT_EQ(test, __clk_get_enable_count(clks[i].clk), 0U);
	}
	map = to_mt8377_root(__clk_get_hw(clks[0].clk))->map;
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x20, &top), 0);
	KUNIT_ASSERT_EQ(test, top & (BIT(9) | BIT(7) | BIT(5)), BIT(9) | BIT(7));
	KUNIT_ASSERT_EQ(test, clk_get_rate(clks[0].clk), 143000000UL);
	KUNIT_ASSERT_EQ(test, clk_bulk_prepare_enable(ARRAY_SIZE(clks), clks), 0);
	ret = mt8377_dpi_read_windows(test, map, base, clks[1].clk, clks[2].clk);
	if (ret == -EHOSTDOWN) {
		kunit_err(test, "DPI gate did not reopen, retaining domain\n");
		msleep(35000);
		KUNIT_FAIL(test, "DPI watchdog missing");
		return;
	}
	clk_bulk_disable_unprepare(ARRAY_SIZE(clks), clks);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, regmap_read(map, 0x20, &after), 0);
	KUNIT_EXPECT_EQ(test, top, after);
	KUNIT_EXPECT_TRUE(test, pm_runtime_suspended(dpi));
}

static struct kunit_case mt8377_dpi_input_cases[] = {
	KUNIT_CASE(mt8377_dpi_inputs),
	{}
};

static struct kunit_suite mt8377_dpi_input_suite = {
	.name = "mt8377-dpi-inputs",
	.test_cases = mt8377_dpi_input_cases,
};

/* Run with the CRTC disabled. Keep MM1 up, but leave the PHY isolated. */
static void mt8377_clk_analog(struct kunit *test)
{
	struct clk *dpi, *tx, *ref, *spi, *main, *fg;
	struct mt8377_root_clk *mux;
	struct device *dev;
	void __iomem *base;
	u32 infra, top, value = 0;
	u16 old, on, off;
	unsigned int idle_refs, held_refs;
	int idle, interface, single, shared, released;
	int ret;

	dpi = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_DPI_SEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dpi);
	spi = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_SPI);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, spi);
	main = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_MAINPLL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, main);
	fg = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_FG_26M);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, fg);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk_get_parent(fg));
	KUNIT_ASSERT_STREQ(test, __clk_get_name(clk_get_parent(fg)), "clock-26m");
	KUNIT_ASSERT_TRUE(test, __clk_is_enabled(fg));
	KUNIT_ASSERT_EQ(test, clk_get_rate(fg), 26000000UL);
	mux = to_mt8377_root(__clk_get_hw(dpi));
	base = to_mt8377_pll(__clk_get_hw(main))->base;
	tx = clk_get_parent(dpi);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, tx);
	KUNIT_ASSERT_STREQ(test, __clk_get_name(tx), "mt8377_mipi_tx");
	ref = clk_get_parent(tx);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ref);
	KUNIT_ASSERT_STREQ(test, __clk_get_name(ref), "mt8377_ana26m");
	KUNIT_ASSERT_EQ(test, clk_get_rate(ref), 26000000UL);
	dev = clk_hw_get_dev(__clk_get_hw(tx));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x890, &infra), 0);
	KUNIT_ASSERT_EQ(test, infra & (BIT(12) | BIT(8) | BIT(4)), BIT(4));
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x20, &top), 0);
	KUNIT_ASSERT_EQ(test, top & (BIT(14) | BIT(9) | BIT(7)), BIT(9) | BIT(7));
	KUNIT_ASSERT_EQ(test, readw(base + MT8377_MAINPLL_CON0), 0x4ca0);
	KUNIT_ASSERT_EQ(test, readw(base + MT8377_MAINPLL_CON1), 0x16);
	KUNIT_ASSERT_EQ(test, readw(base + MT8377_MEMPLL_CON0), 0x1310);
	KUNIT_ASSERT_EQ(test, readw(base + MT8377_MEMPLL_CON1), 0x16);
	old = readw(base + MT8377_PLL_CON1);
	KUNIT_ASSERT_EQ(test, old & BIT(4), 0);
	KUNIT_ASSERT_EQ(test, mt8377_test_count(base, 1), 2049);
	KUNIT_ASSERT_GE(test, pm_runtime_resume_and_get(dev), 0);
	idle_refs = __clk_get_enable_count(fg);
	ret = clk_prepare_enable(fg);
	KUNIT_EXPECT_EQ(test, ret, 0);
	if (ret)
		goto put;
	held_refs = __clk_get_enable_count(fg);
	KUNIT_EXPECT_EQ(test, held_refs, idle_refs + 1);
	idle = mt8377_test_count(base, 0x12);
	ret = clk_prepare_enable(spi);
	KUNIT_EXPECT_EQ(test, ret, 0);
	if (ret)
		goto release;
	interface = mt8377_test_count(base, 0x12);
	KUNIT_EXPECT_EQ(test, regmap_read(mux->map, 0x20, &value), 0);
	KUNIT_EXPECT_EQ(test, value & (BIT(9) | BIT(7)), BIT(9));
	clk_disable_unprepare(spi);
	ret = clk_prepare_enable(ref);
	KUNIT_EXPECT_EQ(test, ret, 0);
	if (ret)
		goto release;
	on = readw(base + MT8377_PLL_CON1);
	KUNIT_EXPECT_TRUE(test, __clk_is_enabled(fg));
	KUNIT_EXPECT_EQ(test, clk_get_rate(fg), 26000000UL);
	single = mt8377_test_count(base, 0x12);
	ret = clk_prepare_enable(ref);
	KUNIT_EXPECT_EQ(test, ret, 0);
	if (!ret)
		clk_disable_unprepare(ref);
	shared = mt8377_test_count(base, 0x12);
	KUNIT_EXPECT_EQ(test, regmap_read(mux->map, 0x890, &value), 0);
	KUNIT_EXPECT_EQ(test, value, infra);
	clk_disable_unprepare(ref);
	released = mt8377_test_count(base, 0x12);
	off = readw(base + MT8377_PLL_CON1);
	kunit_info(test, "analog=%x,%x,%x tap12=%d,%d,%d,%d,%d infra=%x\n",
		   old, on, off, idle, interface, single, shared, released, infra);
	KUNIT_EXPECT_EQ(test, idle, 0);
	KUNIT_EXPECT_EQ(test, interface, 0);
	KUNIT_EXPECT_EQ(test, single, 2049);
	KUNIT_EXPECT_EQ(test, shared, 2049);
	KUNIT_EXPECT_EQ(test, released, 0);
	KUNIT_EXPECT_EQ(test, on, old | BIT(4));
	KUNIT_EXPECT_EQ(test, off, old);
	KUNIT_EXPECT_EQ(test, regmap_read(mux->map, 0x20, &value), 0);
	KUNIT_EXPECT_EQ(test, (top ^ value) & (BIT(14) | BIT(9) | BIT(7)), 0);
release:
	clk_disable_unprepare(fg);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(fg), idle_refs);
	KUNIT_EXPECT_TRUE(test, __clk_is_enabled(fg));
	KUNIT_EXPECT_EQ(test, readw(base + MT8377_PLL_CON1), old);
	kunit_info(test, "fg=%lu refs=%u,%u,%u con1=%x aud=%x\n", clk_get_rate(fg),
		   idle_refs, held_refs, __clk_get_enable_count(fg),
		   readw(base + MT8377_PLL_CON1), readw(base + MT8377_AUDPLL_CON1));
put:
	pm_runtime_put_sync(dev);
}

/* CRTC off. Exercise both last-user orders without starting a DSI transfer. */
static void mt8377_clk_dsi(struct kunit *test)
{
	static const u8 steps[] = { BIT(0), BIT(1), BIT(0), 0 };
	struct clk *main, *dpi, *dsi, *tx, *phy, *engine;
	struct mt8377_root_clk *mux;
	u32 top, infra, control;
	unsigned int i, held = 0;
	void __iomem *meter;
	int count, ret;

	dsi = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_TOP_DSI);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dsi);
	phy = clk_get_parent(dsi);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, phy);
	KUNIT_ASSERT_STREQ(test, __clk_get_name(phy), "mt8377_dsi_phy");
	tx = clk_get_parent(phy);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, tx);
	KUNIT_ASSERT_STREQ(test, __clk_get_name(tx), "mt8377_mipi_tx");
	dpi = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_DPI_SEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dpi);
	KUNIT_ASSERT_TRUE(test, clk_is_match(clk_get_parent(dpi), tx));
	mux = to_mt8377_root(__clk_get_hw(dpi));
	main = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_MAINPLL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, main);
	meter = to_mt8377_pll(__clk_get_hw(main))->base;
	engine = mt8377_test_clk(test, "mediatek,mt8377-mmsys", CLK_MT8377_MM_DSI);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, engine);
	KUNIT_ASSERT_EQ(test, clk_get_rate(dsi), 17875000UL);
	KUNIT_ASSERT_EQ(test, __clk_get_enable_count(tx), 0);
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x20, &top), 0);
	KUNIT_ASSERT_EQ(test, top & 0x4680, 0x680);
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0x890, &infra), 0);
	KUNIT_ASSERT_EQ(test, infra & 0x1110, 0x10);
	KUNIT_ASSERT_EQ(test, mt8377_test_count(meter, 0x12), 0);

	/* DSI only, both, DPI only, both, DSI only, neither. */
	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		unsigned int want = steps[i];
		struct clk *next = want == BIT(1) ? dpi : dsi;

		if (want) {
			ret = clk_prepare_enable(next);
			if (ret)
				break;
			held |= want;
			if (held == 3) {
				KUNIT_EXPECT_EQ(test, __clk_get_enable_count(tx), 2);
				KUNIT_EXPECT_EQ(test, mt8377_test_count(meter, 0x12), 2049);
			}
		}
		if ((held & BIT(1)) && !(want & BIT(1)))
			clk_disable_unprepare(dpi);
		if ((held & BIT(0)) && !(want & BIT(0)))
			clk_disable_unprepare(dsi);
		held = want;
		ret = regmap_read(mux->map, 0x20, &control) ?:
		      regmap_read(mux->map, 0x890, &infra);
		if (ret)
			break;
		count = mt8377_test_count(meter, 0x12);
		kunit_info(test, "owner=%u tx=%u dsi=%lu top=%x infra=%x ref=%d\n",
			   held, __clk_get_enable_count(tx), clk_get_rate(dsi),
			   control, infra, count);
		KUNIT_EXPECT_EQ(test, __clk_get_enable_count(tx), !!held);
		KUNIT_EXPECT_EQ(test, control & 0x4680, held == BIT(0) ? 0x280 : 0x680);
		KUNIT_EXPECT_EQ(test, infra & 0x1110, held ? 0x100 : 0x10);
		KUNIT_EXPECT_EQ(test, count, held ? 2049 : 0);
		KUNIT_EXPECT_EQ(test, __clk_is_enabled(dsi), !!(held & BIT(0)));
		KUNIT_EXPECT_FALSE(test, __clk_is_enabled(engine));
	}
	if (held & BIT(1))
		clk_disable_unprepare(dpi);
	if (held & BIT(0))
		clk_disable_unprepare(dsi);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

/* Test the matched DDR path with the shared MIPI reference absent. */
static void mt8377_clk_ddr_reference(struct kunit *test)
{
	struct clk *main, *axi, *mem, *ddr;
	u32 *p __free(kvfree) = NULL;
	void __iomem *base;
	unsigned int i, pass;
	int taps[4];

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001")) {
		kunit_skip(test, "manual diagnostic with display blanked only");
		return;
	}
	main = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_MAINPLL);
	axi = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_AXI);
	mem = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_MEMPLL);
	ddr = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_DDR);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, main);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, axi);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, mem);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ddr);
	KUNIT_ASSERT_TRUE(test, clk_is_match(clk_get_parent(axi), main));
	KUNIT_ASSERT_TRUE(test, clk_is_match(clk_get_parent(mem), axi));
	KUNIT_ASSERT_TRUE(test, clk_is_match(clk_get_parent(ddr), mem));
	KUNIT_ASSERT_GT(test, __clk_get_enable_count(ddr), 0U);
	base = to_mt8377_pll(__clk_get_hw(main))->base;
	p = kvmalloc(SZ_4M, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, p);
	for (pass = 0; pass <= 2; pass++) {
		KUNIT_ASSERT_EQ(test, readw(base + MT8377_PLL_CON1) & BIT(4), 0);
		KUNIT_ASSERT_EQ(test, mt8377_test_count(base, 0x12), 0);
		KUNIT_ASSERT_EQ(test, mt8377_test_count(base, 1), 2049);
		for (i = 0; i < ARRAY_SIZE(taps); i++) {
			taps[i] = mt8377_test_count(base, 0x15 + i);
			KUNIT_ASSERT_GE(test, taps[i], 26294);
			KUNIT_ASSERT_LE(test, taps[i], 26297);
		}
		kunit_info(test, "pass=%u main=%lu axi=%lu mem=%lu ddr=%lu taps=%d,%d,%d,%d bytes=%u\n",
			   pass, clk_get_rate(main), clk_get_rate(axi), clk_get_rate(mem),
			   clk_get_rate(ddr), taps[0], taps[1], taps[2], taps[3], pass * SZ_4M);
		if (pass == 2)
			break;
		for (i = 0; i < SZ_4M / sizeof(*p); i++)
			WRITE_ONCE(p[i], (i * 0x9e3779b9U) ^ -pass);
		for (i = 0; i < SZ_4M / sizeof(*p); i++) {
			u32 expected = (i * 0x9e3779b9U) ^ -pass;

			if (READ_ONCE(p[i]) != expected) {
				KUNIT_FAIL(test, "DDR mismatch on pass %u at word %u", pass, i);
				return;
			}
		}
	}
}

static struct kunit_case mt8377_analog_cases[] = {
	KUNIT_CASE(mt8377_clk_analog),
	KUNIT_CASE(mt8377_clk_dsi),
	KUNIT_CASE(mt8377_clk_ddr_reference),
	{}
};

static struct kunit_suite mt8377_analog_suite = {
	.name = "mt8377-analog",
	.test_cases = mt8377_analog_cases,
};

static void mt8377_clk_wpll(struct kunit *test)
{
	struct mt8377_wpll *out;
	struct clk *clk, *g3d;
	unsigned long before, during, after;
	void __iomem *base;
	u16 old, on, off;
	int ref, count;

	clk = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_WPLL281);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk);
	g3d = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_G3D_PARENT);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, g3d);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, clk_get_parent(g3d));
	KUNIT_ASSERT_STREQ(test, __clk_get_name(clk_get_parent(g3d)), "mt8377_mm_parent");
	before = clk_get_rate(g3d);
	KUNIT_ASSERT_EQ(test, before, 260000000UL);
	out = container_of(__clk_get_hw(clk), struct mt8377_wpll, hw);
	base = out->base;
	old = readw(base + MT8377_WPLL_CON0);
	/* Never select the output on the GPU or retune the PLL. */
	KUNIT_ASSERT_EQ(test, old & (BIT(0) | BIT(2)), BIT(0));
	KUNIT_ASSERT_EQ(test, readw(base + MT8377_PLL_CON11) & MT8377_PLL_CON11_G3D,
			MT8377_PLL_CON11_G3D);
	KUNIT_ASSERT_EQ(test, clk_get_rate(clk), 280860000UL);
	ref = mt8377_test_count(base, 1);
	KUNIT_ASSERT_EQ(test, ref, 2049);
	KUNIT_ASSERT_EQ(test, mt8377_test_count(base, 0x0e), 0);
	KUNIT_ASSERT_EQ(test, clk_prepare_enable(clk), 0);
	on = readw(base + MT8377_WPLL_CON0);
	during = clk_get_rate(g3d);
	count = mt8377_test_count(base, 0x0e);
	clk_disable_unprepare(clk);
	off = readw(base + MT8377_WPLL_CON0);
	after = clk_get_rate(g3d);
	kunit_info(test, "source=%x graphics=%lu,%lu,%lu\n",
		   readw(base + MT8377_PLL_CON11), before, during, after);
	KUNIT_EXPECT_EQ(test, during, before);
	KUNIT_EXPECT_EQ(test, after, before);
	kunit_info(test, "gate=%x,%x,%x ref=%d count=%d\n", old, on, off, ref, count);
	KUNIT_EXPECT_EQ(test, on, old | BIT(2));
	KUNIT_EXPECT_EQ(test, off, old);
	KUNIT_EXPECT_EQ(test, mt8377_test_count(base, 0x0e), 0);
	KUNIT_EXPECT_LE(test, abs(count - DIV_ROUND_CLOSEST(280860 * ref, 26000)), 2);
}

static void mt8377_clk_tv(struct kunit *test)
{
	struct clk *tv, *dpi;
	struct mt8377_pll *pll;
	struct mt8377_root_clk *mux;
	void __iomem *base;
	u16 old_hi, old_lo, old_ctl;
	u32 select;
	int i, count, ret = 0;

	tv = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_TVDDS);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, tv);
	dpi = mt8377_test_clk(test, "mediatek,mt8377-infracfg", CLK_MT8377_DPI_SEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dpi);
	mux = to_mt8377_root(__clk_get_hw(dpi));
	KUNIT_ASSERT_EQ(test, regmap_read(mux->map, 0, &select), 0);
	KUNIT_ASSERT_EQ(test, select & BIT(8), 0);
	KUNIT_ASSERT_EQ(test, clk_get_rate(dpi), 143000000UL);
	pll = to_mt8377_pll(__clk_get_hw(tv));
	base = pll->base;
	old_hi = readw(base + MT8377_TVDDS_CON0);
	old_lo = readw(base + MT8377_TVDDS_CON1);
	old_ctl = readw(base + MT8377_TVDDS_CON2);
	KUNIT_ASSERT_EQ(test, old_ctl, MT8377_TVDDS_OFF);
	KUNIT_ASSERT_EQ(test, clk_get_rate(clk_get_parent(tv)), 624000000UL);
	KUNIT_ASSERT_EQ(test, mt8377_test_count(base, 1), 2049);
	KUNIT_ASSERT_EQ(test, mt8377_test_count(base, 0x0b), 0);
	KUNIT_ASSERT_EQ(test, clk_rate_exclusive_get(tv), 0);
	for (i = 0; i < ARRAY_SIZE(mt8377_tv_rates); i++) {
		unsigned long rate = mt8377_tv_rates[i].rate;
		int expected = DIV_ROUND_CLOSEST(rate / 1000 * 2049, 26000);

		ret = clk_set_rate(tv, rate);
		if (ret || clk_get_rate(tv) != rate)
			break;
		ret = clk_prepare_enable(tv);
		if (ret)
			break;
		count = mt8377_test_count(base, 0x0b);
		clk_disable_unprepare(tv);
		kunit_info(test, "rate=%lu count=%d\n", rate, count);
		if (abs(count - expected) > 2 || mt8377_test_count(base, 0x0b) ||
		    readw(base + MT8377_TVDDS_CON2) != (BIT(14) | MT8377_TVDDS_OFF))
			break;
	}

	/* Restore the parked word only while the output is verifiably off. */
	if ((readw(base + MT8377_TVDDS_CON2) & ~BIT(14)) == MT8377_TVDDS_OFF) {
		writew(old_hi, base + MT8377_TVDDS_CON0);
		writew(old_lo, base + MT8377_TVDDS_CON1);
		writew(old_ctl, base + MT8377_TVDDS_CON2);
	}
	clk_rate_exclusive_put(tv);
	KUNIT_EXPECT_EQ(test, readw(base + MT8377_TVDDS_CON0), old_hi);
	KUNIT_EXPECT_EQ(test, readw(base + MT8377_TVDDS_CON1), old_lo);
	KUNIT_EXPECT_EQ(test, readw(base + MT8377_TVDDS_CON2), old_ctl);
	KUNIT_EXPECT_EQ(test, clk_get_rate(dpi), 143000000UL);
	kunit_info(test, "parked=%04x%04x/%04x ret=%d\n", old_hi, old_lo, old_ctl, ret);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, i, ARRAY_SIZE(mt8377_tv_rates));
}

static struct kunit_case mt8377_clock_cases[] = {
	KUNIT_CASE(mt8377_clk_msdc2),
	KUNIT_CASE(mt8377_clk_wpll),
	KUNIT_CASE(mt8377_clk_tv),
	KUNIT_CASE(mt8377_clk_fix),
	{}
};

static struct kunit_suite mt8377_clock_suite = {
	.name = "mt8377-clocks",
	.test_cases = mt8377_clock_cases,
};

/* Keep GPIO running and check that only its independent ABB sibling changes. */
static void mt8377_clk_abb(struct kunit *test)
{
	struct clk *aud, *abb, *gpio;
	struct device *rtc;
	struct mt8377_pll *pll;
	struct regmap *map;
	u32 bbpu, osc, con, irqen, val, active = 0;
	void __iomem *base;
	bool running;
	u16 gate;
	int count, ret;

	aud = mt8377_test_clk(test, "mediatek,mt8377-apmixedsys", CLK_MT8377_AUDPLL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, aud);
	abb = mt8377_test_clk(test, "mediatek,mt8377-pwrc", CLK_MT8377_RTC_ABB);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, abb);
	gpio = mt8377_test_clk(test, "mediatek,mt8377-pwrc", CLK_MT8377_RTC_GPIO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, gpio);
	KUNIT_ASSERT_TRUE(test, clk_is_match(clk_get_parent(aud), abb));
	KUNIT_ASSERT_EQ(test, clk_get_rate(abb), 32768UL);
	KUNIT_ASSERT_EQ(test, clk_get_rate(aud), 208000000UL);
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(aud));
	KUNIT_ASSERT_FALSE(test, __clk_is_enabled(abb));
	KUNIT_ASSERT_TRUE(test, __clk_is_enabled(gpio));

	/* Read control words only. Never read the pending IRQ latch at +4. */
	rtc = clk_hw_get_dev(__clk_get_hw(abb));
	KUNIT_ASSERT_NOT_NULL(test, rtc);
	map = dev_get_regmap(rtc, NULL);
	KUNIT_ASSERT_NOT_NULL(test, map);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x00, &bbpu), 0);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x08, &irqen), 0);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x4c, &osc), 0);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x78, &con), 0);
	KUNIT_ASSERT_EQ(test, bbpu, 5);
	KUNIT_ASSERT_EQ(test, irqen & BIT(0), 0);
	KUNIT_ASSERT_EQ(test, osc & BIT(11), 0);
	KUNIT_ASSERT_EQ(test, con & BIT(5), 0);

	/* Require the parked PLL profile with the 26 MHz path on CLKSQ. */
	pll = to_mt8377_pll(__clk_get_hw(aud));
	base = pll->base;
	KUNIT_ASSERT_EQ(test, readw(base + MT8377_AUDPLL_CON0), 0x5b00);
	KUNIT_ASSERT_EQ(test, readw(base + MT8377_AUDPLL_CON0 + 4), 0);
	KUNIT_ASSERT_EQ(test, readw(base + MT8377_AUDPLL_CON0 + 8), 0xff00);
	KUNIT_ASSERT_EQ(test, mt8377_test_count(base, 1), 2049);
	KUNIT_ASSERT_EQ(test, mt8377_test_count(base, 0x11), 0);
	KUNIT_ASSERT_EQ(test, clk_prepare_enable(aud), 0);
	gate = readw(base + MT8377_AUDPLL_CON0);
	ret = regmap_read(map, 0x4c, &active);
	running = __clk_is_enabled(abb) && __clk_is_enabled(aud) && __clk_is_enabled(gpio);
	count = mt8377_test_count(base, 0x11);
	clk_disable_unprepare(aud);
	kunit_info(test, "osc=%04x,%04x gpio=%04x gate=%04x count=%d\n",
		   osc, active, con, gate, count);

	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_TRUE(test, running);
	KUNIT_EXPECT_EQ(test, active, osc | BIT(11));
	KUNIT_EXPECT_EQ(test, gate, 0x5b01);
	KUNIT_EXPECT_LE(test, abs(count - 8 * 2049), 2);
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(aud));
	KUNIT_EXPECT_FALSE(test, __clk_is_enabled(abb));
	KUNIT_EXPECT_TRUE(test, __clk_is_enabled(gpio));
	KUNIT_EXPECT_EQ(test, mt8377_test_count(base, 0x11), 0);
	KUNIT_EXPECT_EQ(test, readw(base + MT8377_AUDPLL_CON0), 0x5b00);
	KUNIT_EXPECT_EQ(test, readw(base + MT8377_AUDPLL_CON0 + 4), 0);
	KUNIT_EXPECT_EQ(test, readw(base + MT8377_AUDPLL_CON0 + 8), 0xff00);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x00, &val), 0);
	KUNIT_EXPECT_EQ(test, val, bbpu);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x08, &val), 0);
	KUNIT_EXPECT_EQ(test, val, irqen);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x4c, &val), 0);
	KUNIT_EXPECT_EQ(test, val, osc);
	KUNIT_ASSERT_EQ(test, regmap_read(map, 0x78, &val), 0);
	KUNIT_EXPECT_EQ(test, val, con);
}

static struct kunit_case mt8377_abb_cases[] = {
	KUNIT_CASE(mt8377_clk_abb),
	{}
};

static struct kunit_suite mt8377_abb_suite = {
	.name = "mt8377-abb",
	.test_cases = mt8377_abb_cases,
};
/* These cases use private register images, independent of the meter tests. */
static void mt8377_cpu_dividers_test(struct kunit *test)
{
	static const struct {
		unsigned long rate;
		u8 code;
	} points[] = {
		{ 1209000000, 0x00 }, { 1007500000, 0x19 }, { 906750000, 0x09 },
		{ 806000000, 0x1a }, { 604500000, 0x0a }, { 302250000, 0x0b },
	};
	static const struct regmap_config config = {
		.reg_bits = 32,
		.val_bits = 32,
		.reg_stride = 4,
		.max_register = MT8377_TOP_MISC,
	};
	struct device *dev = kunit_device_register(test, "mt8377-cpu-test");
	struct mt8377_root_clk cpu = {};
	unsigned long parent = points[0].rate;
	void __iomem *base;
	unsigned int i;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	base = (__force void __iomem *)kunit_kzalloc(test, MT8377_TOP_MISC + 4, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, base);
	cpu.map = devm_regmap_init_mmio(dev, base, &config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, cpu.map);
	KUNIT_EXPECT_EQ(test, mt8377_cpu_set_rate(&cpu.hw, parent, parent), -EOPNOTSUPP);
	writel(MT8377_CPU_ASYNC_ARMPLL, base + MT8377_TOP_CKMUXSEL);
	writel(0x18, base + 4);
	for (i = 0; i < ARRAY_SIZE(points); i++) {
		KUNIT_ASSERT_EQ(test, mt8377_cpu_set_rate(&cpu.hw, points[i].rate, parent), 0);
		KUNIT_EXPECT_EQ(test, readl(base + MT8377_TOP_CKDIV1), points[i].code);
		KUNIT_EXPECT_EQ(test, mt8377_cpu_rate(&cpu.hw, parent), points[i].rate);
	}
	KUNIT_EXPECT_EQ(test, mt8377_cpu_set_rate(&cpu.hw, parent - 1, parent), -EINVAL);
	KUNIT_EXPECT_EQ(test, readl(base + MT8377_TOP_CKDIV1), MT8377_CPU_DIV4);
	writel(BIT(0), base + MT8377_TOP_MISC);
	KUNIT_EXPECT_EQ(test, mt8377_cpu_set_rate(&cpu.hw, parent, parent), -EOPNOTSUPP);
	writel(0, base + MT8377_TOP_MISC);
	writel(U32_MAX, base + MT8377_TOP_CKDIV1);
	KUNIT_EXPECT_EQ(test, mt8377_cpu_set_rate(&cpu.hw, parent, parent), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, readl(base + MT8377_TOP_CKDIV1), U32_MAX);
	KUNIT_EXPECT_EQ(test, readl(base + MT8377_TOP_CKMUXSEL), MT8377_CPU_ASYNC_ARMPLL);
	KUNIT_EXPECT_EQ(test, readl(base + 4), 0x18U);
}

static void mt8377_ddr_clock_test(struct kunit *test)
{
	static const struct {
		u16 word;
		unsigned long axi;
		unsigned long ck;
	} points[] = {
		{ 0x2260, 151666666, 303333333 },
		{ 0x46a0, 153833333, 307666666 },
		{ 0x2360, 156000000, 312000000 },
		{ 0x48a0, 158166666, 316333333 },
		{ 0x2460, 160333333, 320666666 },
		{ 0x4aa0, 162500000, 325000000 },
		{ 0x4ba0, 164666666, 329333333 },
		{ 0x4ca0, 166833333, 333666666 },
	};
	struct mt8377_pll_output ddr = {};
	struct mt8377_pll mem = { .reg = MT8377_MEMPLL_CON0 };
	unsigned long parent = 333666666;
	unsigned int i;

	ddr.base = (__force void __iomem *)kunit_kzalloc(test, SZ_1K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ddr.base);
	mem.base = ddr.base;
	KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, parent), 0UL);
	writew(0x4ca0, ddr.base + MT8377_MAINPLL_CON0);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, parent), 0UL);
	writew(0x16, ddr.base + MT8377_MAINPLL_CON1);
	writew(0x16, ddr.base + MT8377_MEMPLL_CON1);
	writew(0x1311, ddr.base + MT8377_MEMPLL_CON0);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, parent), 0UL);
	KUNIT_EXPECT_EQ(test, mt8377_pll_rate(&mem.hw, 166833333), 0UL);
	writew(0x1310, ddr.base + MT8377_MEMPLL_CON0);
	KUNIT_EXPECT_EQ(test, mt8377_pll_rate(&mem.hw, 26000000), 0UL);
	KUNIT_EXPECT_EQ(test, mt8377_pll_rate(&mem.hw, 166833333), parent);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, parent), 333666666UL);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, parent - 1), 0UL);
	writew(0x26, ddr.base + MT8377_MAINPLL_CON1);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, parent), 0UL);
	writew(0x16, ddr.base + MT8377_MAINPLL_CON1);
	writew(0x06, ddr.base + MT8377_MEMPLL_CON1);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, parent), 0UL);
	writew(0x26, ddr.base + MT8377_MEMPLL_CON1);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, parent), 0UL);
	KUNIT_EXPECT_EQ(test, readw(ddr.base + MT8377_MAINPLL_CON0), 0x4ca0);

	/* Only the nominal pair authorizes cycling the MIPI reference. */
	writew(0x16, ddr.base + MT8377_MEMPLL_CON1);
	for (i = 0; i < ARRAY_SIZE(points); i++) {
		writew(points[i].word, ddr.base + MT8377_MAINPLL_CON0);
		KUNIT_EXPECT_EQ(test, mt8377_ddr_prepare(&ddr.hw), 0);
		KUNIT_EXPECT_EQ(test, mt8377_pll_rate(&mem.hw, points[i].axi), points[i].ck);
		KUNIT_EXPECT_EQ(test, mt8377_pll_rate(&mem.hw, points[i].axi + 1), 0UL);
		KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, points[i].ck), points[i].ck);
		KUNIT_EXPECT_EQ(test, mt8377_ddr3_plls(points[i].word, 0x16, 0x1310, 0x16),
				points[i].word == 0x4ca0);
	}
	writew(0x2460, ddr.base + MT8377_MAINPLL_CON0);
	KUNIT_EXPECT_EQ(test, mt8377_pll_rate(&mem.hw, 166833333), 0UL);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_rate(&ddr.hw, parent), 0UL);
	writew(0x1311, ddr.base + MT8377_MEMPLL_CON0);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_prepare(&ddr.hw), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, mt8377_pll_rate(&mem.hw, 160333333), 0UL);
	writew(0x1310, ddr.base + MT8377_MEMPLL_CON0);
	writew(0x4da0, ddr.base + MT8377_MAINPLL_CON0);
	KUNIT_EXPECT_EQ(test, mt8377_pll_rate(&mem.hw, 169000000), 0UL);
	KUNIT_EXPECT_EQ(test, mt8377_ddr_prepare(&ddr.hw), -EOPNOTSUPP);
}

static void mt8377_rosc_gate_test(struct kunit *test)
{
	static const u16 held[][2] = {
		{ MT8377_CA9_ROSC_CTRL, BIT(0) },
		{ MT8377_CA9_ROSC_CTRL, BIT(1) },
		{ MT8377_CA9_ROSC_STATUS, MT8377_CA9_ROSC_BUSY },
		{ MT8377_CA9_ROSC_MON, MT8377_CA9_ROSC_MON_EN },
	};
	struct mt8377_pll clk = { .reg = MT8377_CA9_ROSC_GATE };
	void __iomem *base;
	unsigned int i;

	base = (__force void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, base);
	clk.base = base;
	writew(BIT(1), base + clk.reg);
	for (i = 0; i < ARRAY_SIZE(held); i++) {
		writew(held[i][1], base + held[i][0]);
		mt8377_rosc_disable(&clk.hw);
		KUNIT_EXPECT_EQ(test, readw(base + clk.reg), BIT(1));
		writew(0, base + held[i][0]);
	}

	writew(4, base + MT8377_CA9_ROSC_CTRL);
	mt8377_rosc_disable(&clk.hw);
	KUNIT_EXPECT_FALSE(test, mt8377_rosc_is_enabled(&clk.hw));
	KUNIT_EXPECT_EQ(test, readw(base + clk.reg), BIT(1) | MT8377_CA9_ROSC_26M_STOP);
	KUNIT_EXPECT_EQ(test, mt8377_rosc_enable(&clk.hw), 0);
	KUNIT_EXPECT_TRUE(test, mt8377_rosc_is_enabled(&clk.hw));
	KUNIT_EXPECT_EQ(test, readw(base + clk.reg), BIT(1));
}

static void mt8377_reset_indices(struct kunit *test)
{
	unsigned int i;

	KUNIT_ASSERT_EQ(test, mt8377_infra_rst.rst_idx_map_nr, 4U);
	for (i = 0; i < mt8377_infra_rst.rst_idx_map_nr; i++)
		KUNIT_EXPECT_EQ(test, mt8377_infra_rst.rst_idx_map[i], 9 - i);

	KUNIT_ASSERT_EQ(test, mt8377_peri_rst.rst_idx_map_nr, 29U);
	/* PERI bit 27 is not a consumer reset. */
	for (i = 0; i < mt8377_peri_rst.rst_idx_map_nr; i++)
		KUNIT_EXPECT_EQ(test, mt8377_peri_rst.rst_idx_map[i], i + (i >= 27));
	KUNIT_EXPECT_EQ(test, mt8377_peri_rst.rst_idx_map[MT8377_PERI_RST_USB], 28);
	KUNIT_EXPECT_EQ(test, mt8377_peri_rst.rst_idx_map[MT8377_PERI_RST_RTC], 29);
}

static struct kunit_case mt8377_clk_policy_cases[] = {
	KUNIT_CASE(mt8377_cpu_dividers_test),
	KUNIT_CASE(mt8377_ddr_clock_test),
	KUNIT_CASE(mt8377_rosc_gate_test),
	KUNIT_CASE(mt8377_reset_indices),
	{}
};

static struct kunit_suite mt8377_clk_policy_suite = {
	.name = "mt8377-clock-policy",
	.test_cases = mt8377_clk_policy_cases,
};
kunit_test_suites(&mt8377_clock_suite, &mt8377_abb_suite, &mt8377_clk_policy_suite,
		  &mt8377_analog_suite, &mt8377_adc_suite, &mt8377_thermal_suite,
		  &mt8377_g2d_suite, &mt8377_ring_suite, &mt8377_nli_suite,
		  &mt8377_bus_suite, &mt8377_acc_gate_suite, &mt8377_program_suite,
		  &mt8377_afe_suite, &mt8377_aud_share_suite, &mt8377_peri_suite,
		  &mt8377_acc_suite, &mt8377_trigger_suite, &mt8377_mipi_suite,
		  &mt8377_irda_suite, &mt8377_irda_clock_suite,
		  &mt8377_spi_suite, &mt8377_spi_top_suite, &mt8377_spi_engine_suite,
		  &mt8377_spi_irq_suite, &mt8377_msdc2_suite,
		  &mt8377_tone_suite, &mt8377_aud_meter_suite,
		  &mt8377_dpi_input_suite);
