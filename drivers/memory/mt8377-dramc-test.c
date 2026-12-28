// SPDX-License-Identifier: GPL-2.0-only
/* Included by mt8377-dramc.c. Only the optional clock diagnostic uses live MMIO. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/clk-provider.h>
#include <linux/sizes.h>

static int mt8377_dram_test_init(struct kunit *test)
{
	struct mt8377_dramc *dram;

	dram = kunit_kzalloc(test, sizeof(*dram), GFP_KERNEL);
	if (!dram)
		return -ENOMEM;
	dram->base = (__force void __iomem *)kunit_kzalloc(test, SZ_1K, GFP_KERNEL);
	if (!dram->base)
		return -ENOMEM;
	test->priv = dram;
	return 0;
}

static void mt8377_dram_idle_admission(struct kunit *test)
{
	u32 pd = DRAMC_DCM_EN | DRAMC_REF_FREERUN | BIT(16);
	u32 cke = DRAMC_CKE_ON;

	KUNIT_ASSERT_TRUE(test, mt8377_dram_has_idle(cke, 0, pd));
	KUNIT_EXPECT_FALSE(test, mt8377_dram_has_idle(0, 0, pd));
	KUNIT_EXPECT_FALSE(test, mt8377_dram_has_idle(cke | DRAMC_SELF_REFRESH, 0, pd));
	KUNIT_EXPECT_FALSE(test, mt8377_dram_has_idle(cke, BIT(2), pd));
	KUNIT_EXPECT_FALSE(test, mt8377_dram_has_idle(cke, BIT(3), pd));
	KUNIT_EXPECT_FALSE(test, mt8377_dram_has_idle(cke, 0, pd & ~DRAMC_DCM_EN));
	KUNIT_EXPECT_FALSE(test, mt8377_dram_has_idle(cke, 0, pd & ~DRAMC_REF_FREERUN));
	KUNIT_EXPECT_FALSE(test, mt8377_dram_has_idle(cke, 0, pd & ~DRAMC_REF_FREE_CNT));
}

static void mt8377_dram_idle_qos(struct kunit *test)
{
	struct mt8377_dramc *dram = test->priv;
	void __iomem *ctrl = dram->base + DRAMC_PD_CTRL;
	u32 saved = DRAMC_DCM_EN | DRAMC_REF_FREERUN | BIT(18) | BIT(7);

	dram->pd_ctrl = saved;
	writel(saved, ctrl);
	KUNIT_EXPECT_EQ(test, mt8377_dram_idle(dram, 0), -EBUSY);
	KUNIT_EXPECT_EQ(test, readl(ctrl), saved);

	writel(DRAMC_CKE_ON, dram->base + DRAMC_CONF1);
	KUNIT_ASSERT_EQ(test, mt8377_dram_idle(dram, 0), 0);
	KUNIT_EXPECT_EQ(test, readl(ctrl), saved & ~DRAMC_DCM_EN);
	KUNIT_EXPECT_EQ(test, mt8377_dram_idle(dram, 1000), 0);
	KUNIT_EXPECT_EQ(test, readl(ctrl), saved & ~DRAMC_DCM_EN);
	KUNIT_EXPECT_EQ(test, mt8377_dram_idle(dram, PM_QOS_LATENCY_ANY), 0);
	KUNIT_EXPECT_EQ(test, readl(ctrl), saved);

	writel(saved ^ BIT(16), ctrl);
	KUNIT_EXPECT_EQ(test, mt8377_dram_idle(dram, 0), -EBUSY);
	KUNIT_EXPECT_EQ(test, readl(ctrl), saved ^ BIT(16));
	KUNIT_EXPECT_EQ(test, dram->pd_ctrl, saved);
}

static void mt8377_dram_training(struct kunit *test)
{
	struct mt8377_dramc *dram = test->priv;
	unsigned int i;
	u16 changed;

	/* DELDLY1 is live in automatic mode, trained state in manual mode. */
	writel(BIT(12), dram->base + DRAMC_DELDLY1);
	KUNIT_EXPECT_TRUE(test, mt8377_dram_timings_match(dram, &changed));
	writel(0, dram->base + DRAMC_DELDLY1);
	writel(DRAMC_MDQS, dram->base + DRAMC_DLLCONF);
	for (i = 0; i < ARRAY_SIZE(mt8377_timing_regs); i++)
		dram->timing[i] = readl(dram->base + mt8377_timing_regs[i].offset);
	KUNIT_ASSERT_TRUE(test, mt8377_dram_timings_match(dram, &changed));
	for (i = 0; i < ARRAY_SIZE(mt8377_timing_regs); i++) {
		u16 offset = mt8377_timing_regs[i].offset;
		u32 mask = mt8377_timing_regs[i].mask;
		u32 altered = dram->timing[i] ^ BIT(__ffs(mask));

		changed = U16_MAX;
		writel(altered, dram->base + offset);
		KUNIT_EXPECT_FALSE(test, mt8377_dram_timings_match(dram, &changed));
		KUNIT_EXPECT_EQ(test, changed, offset);
		KUNIT_EXPECT_EQ(test, readl(dram->base + offset), altered);
		writel(dram->timing[i] ^ ~mask, dram->base + offset);
		KUNIT_EXPECT_TRUE(test, mt8377_dram_timings_match(dram, &changed));
		writel(dram->timing[i], dram->base + offset);
	}

#ifdef CONFIG_MTK_MT8377_DDR_DFS
	/* Only the fixed CKE profile and trained gates in the common window. */
	writel(0x22f74563, dram->base + DRAMC_ACTIM);
	writel(0xf00401e1, dram->base + DRAMC_CONF1);
	writel(0x0040683f, dram->base + DRAMC_CONF2);
	writel(0xa08632dd, dram->base + DRAMC_DDR2CTL);
	writel(0x80300900, dram->base + DRAMC_MCKDLY);
	writel(0xa2, dram->base + DRAMC_PADCTL1);
	writel(0x83010010, dram->base + DRAMC_DQSCTL0);
	writel(0x11010010, dram->base + DRAMC_DQSCTL1);
	writel(MT8377_TRAINED_PD, dram->base + DRAMC_PD_CTRL);
	writel(0x9f968ca0, dram->base + DRAMC_TEST2_3);
	for (i = 0; i < 128; i++) {
		writel(BIT(31) | i * 0x01010101, dram->base + DRAMC_DQSIEN);
		KUNIT_EXPECT_EQ(test, mt8377_dram_switchable(dram->base, MT8377_DDR_NOMINAL),
				i >= 16 && i <= 112 && !(i & 7));
	}
	writel(0xb8383038, dram->base + DRAMC_DQSIEN);
	KUNIT_EXPECT_FALSE(test, mt8377_dram_switchable(dram->base, MT8377_DDR_NOMINAL));
	writel(0xb8383838, dram->base + DRAMC_DQSIEN);
	KUNIT_EXPECT_FALSE(test, mt8377_dram_switchable(dram->base, 303333333));
	writel(MT8377_DFS_PD, dram->base + DRAMC_PD_CTRL);
	KUNIT_EXPECT_FALSE(test, mt8377_dram_switchable(dram->base, MT8377_DDR_NOMINAL));
	for (i = 0; i < ARRAY_SIZE(mt8377_ddr_rates); i++) {
		const struct mt8377_ddr_rate *point = &mt8377_ddr_rates[i];
		unsigned long rate = point->mainpll / 3;

		writel(0x9f808ca0 | FIELD_PREP(DRAMC_TRFC, point->trfc),
		       dram->base + DRAMC_TEST2_3);
		KUNIT_EXPECT_TRUE(test, mt8377_dram_switchable(dram->base, rate));
		KUNIT_EXPECT_FALSE(test, mt8377_dram_switchable(dram->base, rate + 1));
	}
	writel(0xf00481e1, dram->base + DRAMC_CONF1);
	KUNIT_EXPECT_FALSE(test, mt8377_dram_switchable(dram->base, MT8377_DDR_NOMINAL));
#endif
}

KUNIT_DEFINE_ACTION_WRAPPER(mt8377_dram_remove_opps, dev_pm_opp_remove_all_dynamic, struct device *);

static void mt8377_dram_opp(struct kunit *test)
{
	struct mt8377_dramc *dram = test->priv;
	struct device *dev = kunit_device_register(test, "mt8377-dram-test");
	unsigned long rate = 100000000;
	unsigned long freq;
	struct clk_hw *hw;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev_set_drvdata(dev, dram);
	hw = devm_clk_hw_register_fixed_rate(dev, "mt8377-test-ddr", NULL, 0, rate);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, hw);
	dram->clk = devm_clk_hw_get_clk(dev, hw, NULL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dram->clk);

	/* The second synthetic OPP must never become a clock-only change. */
	KUNIT_ASSERT_EQ(test, dev_pm_opp_add(dev, rate, 0), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, mt8377_dram_remove_opps, dev), 0);
	KUNIT_ASSERT_EQ(test, dev_pm_opp_add(dev, 2 * rate, 0), 0);
	freq = rate;
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), -EOPNOTSUPP);
	writel(DRAMC_DDR3_PINMUX | DRAMC_MEMCK_DIV10, dram->base + DRAMC_MCKDLY);
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), -EOPNOTSUPP);
	writel(DRAMC_DDR3_EN, dram->base + DRAMC_PADCTL1);
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), -EOPNOTSUPP);
	writel(DRAMC_FDIV2, dram->base + DRAMC_DDR2CTL);
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), -EOPNOTSUPP);
	writel(DRAMC_PHYPHEN | DRAMC_ADLLRCKSEL, dram->base + DRAMC_DQSCTL0);
	writel(DRAMC_MCKMOD, dram->base + DRAMC_TEST2_4);
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), -EOPNOTSUPP);
	writel(DRAMC_MEMCPEN2, dram->base + DRAMC_TEST2_4);
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), -EOPNOTSUPP);
	writel(0, dram->base + DRAMC_TEST2_4);
	writel(DRAMC_DDR3_PINMUX, dram->base + DRAMC_MCKDLY);
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), -EOPNOTSUPP);
	writel(DRAMC_DDR3_PINMUX | DRAMC_MEMCK_DIV10, dram->base + DRAMC_MCKDLY);
	freq = rate + 1;
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, DEVFREQ_FLAG_LEAST_UPPER_BOUND), 0);
	KUNIT_EXPECT_EQ(test, freq, rate);
	freq = rate + 1;
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, freq, 2 * rate);
	KUNIT_EXPECT_EQ(test, clk_get_rate(dram->clk), rate);

	KUNIT_EXPECT_EQ(test, mt8377_dram_select_opp(dev, rate + 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, dev_pm_opp_get_opp_count(dev), 2);
	KUNIT_ASSERT_EQ(test, dev_pm_opp_add(dev, rate / 2, 0), 0);
	KUNIT_ASSERT_EQ(test, mt8377_dram_select_opp(dev, rate), 0);
	KUNIT_EXPECT_EQ(test, dev_pm_opp_get_opp_count(dev), 1);
	KUNIT_EXPECT_EQ(test, dram->profile.initial_freq, rate);
	freq = 2 * rate;
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), 0);
	KUNIT_EXPECT_EQ(test, freq, rate);
	freq = rate / 2;
	KUNIT_EXPECT_EQ(test, mt8377_dram_target(dev, &freq, 0), 0);
	KUNIT_EXPECT_EQ(test, freq, rate);
}

static struct kunit_case mt8377_dram_cases[] = {
	KUNIT_CASE(mt8377_dram_idle_admission),
	KUNIT_CASE(mt8377_dram_idle_qos),
	KUNIT_CASE(mt8377_dram_training),
	KUNIT_CASE(mt8377_dram_opp),
	{}
};

static struct kunit_suite mt8377_dram_suite = {
	.name = "mt8377-dram",
	.init = mt8377_dram_test_init,
	.test_cases = mt8377_dram_cases,
};

kunit_test_suite(mt8377_dram_suite);

#ifdef CONFIG_COMMON_CLK_MT8377_KUNIT_TEST
/* Only measurement intervals and counter enables may change. */
#define DRAMC_CKPH0		0x114
#define DRAMC_CKPHCNTEN		BIT(23)
#define DRAMC_DMMONITOR		0x1d8
#define DRAMC_JMTR_EN		BIT(0)
#define DRAMC_JMETER_ST		0x2bc
#define DRAMC_CKPHCNT		0x3e8

static int mt8377_measure_phase(struct kunit *test, void __iomem *base, u16 cycles,
				bool run, bool jitter)
{
	struct {
		u32 ticks;
		u32 lo;
		u32 hi;
	} samples[32];
	void __iomem *ctrl = base + (jitter ? DRAMC_DMMONITOR : DRAMC_CKPH0);
	void __iomem *result = base + (jitter ? DRAMC_JMETER_ST : DRAMC_CKPHCNT);
	u32 enable = jitter ? DRAMC_JMTR_EN : DRAMC_CKPHCNTEN;
	u32 saved = jitter ? 0x00c80000 : 0;
	u32 interval = jitter ? (u32)cycles << 16 : cycles;
	u32 active = interval | (run ? enable : 0);
	u32 before, prev, count, armed, final, after;
	bool sample = jitter && run && cycles >= 8192;
	unsigned int i, edges = 0, used = 0;
	u64 start, ns, first = 0, last = 0;

	if (readl(ctrl) != saved)
		return -EBUSY;

	writel(interval, ctrl);
	if (readl(ctrl) != interval) {
		writel(saved, ctrl);
		return readl(ctrl) != saved ? -EUCLEAN : -EIO;
	}

	before = readl(result);
	prev = before;
	start = ktime_get_ns();
	if (run)
		writel(active, ctrl);
	armed = readl(ctrl);
	for (i = 0; i < 8192; i++) {
		u64 lo = sample ? ktime_get_ns() - start : 0;

		count = readl(result);
		ns = ktime_get_ns() - start;
		/* Fit the running count, excluding start and completion latency. */
		if (sample && !(count & BIT(31)) && used < ARRAY_SIZE(samples)) {
			u32 ticks = (count & 0xffff) + (count >> 16);

			if (ticks > used * cycles / ARRAY_SIZE(samples)) {
				samples[used].ticks = ticks;
				samples[used].lo = lo;
				samples[used].hi = ns;
				used++;
			}
		}
		if (prev != count) {
			if (!edges++)
				first = ns;
			last = ns;
			prev = count;
		}
		if (ns >= (jitter ? 1200000 : 600000))
			break;
	}
	final = readl(ctrl);
	writel(saved, ctrl);
	if (readl(ctrl) != saved)
		return -EUCLEAN;
	after = readl(result);
	kunit_info(test, "run=%d cycles=%u ctrl=%x/%x count=%u/%u/%u edges=%u ns=%llu/%llu/%llu\n",
		   run, cycles, armed, final, before, prev, after, edges, first, last, ns);
	for (i = 0; i < used; i++)
		kunit_info(test, "sample=%u ticks=%u ns=%u/%u\n", i, samples[i].ticks,
			   samples[i].lo, samples[i].hi);

	if (armed != active || (final != active && final != interval) ||
	    (!jitter && (before | prev | after) > U16_MAX) || (!run && edges))
		return -EIO;
	return 0;
}

static void mt8377_dram_measure(struct kunit *test, bool jitter)
{
	static const u16 periods[][4] = {
		{ 8192, 32768, 61440, 8192 },
		{ 200, 32760, 24576, 32760 },
	};
	const u16 *cycles = periods[jitter];
	struct device_node *mmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct device *dev __free(put_device) =
		driver_find_device_by_name(&mt8377_dram_driver.driver, "c0004000.memory-controller");
	struct mt8377_dramc *dram;
	unsigned int i;
	int ret;

	if (IS_ENABLED(CONFIG_KUNIT_AUTORUN_ENABLED) ||
	    !of_machine_is_compatible("modecom,freetab8001") ||
	    !mmc || of_device_is_available(mmc)) {
		kunit_skip(test, "manual diagnostic without storage only");
		return;
	}

	KUNIT_ASSERT_NOT_NULL(test, dev);
	dram = dev_get_drvdata(dev);
	KUNIT_ASSERT_NOT_NULL(test, dram);
	KUNIT_ASSERT_EQ(test, mt8377_dram_validate(dev), 0);
	KUNIT_ASSERT_EQ(test, clk_get_rate(dram->clk), dram->rate);
	KUNIT_ASSERT_EQ(test, readl(dram->base + DRAMC_CKPH0), 0U);
	KUNIT_ASSERT_EQ(test, readl(dram->base + DRAMC_DMMONITOR), 0x00c80000U);
	KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(dev), 0);
	scoped_guard(mutex, &dram->lock) {
		ret = mt8377_measure_phase(test, dram->base, cycles[0], false, jitter);
		for (i = 0; !ret && i < ARRAY_SIZE(periods[0]); i++)
			ret = mt8377_measure_phase(test, dram->base, cycles[i], true, jitter);
		if (!ret)
			ret = mt8377_measure_phase(test, dram->base, cycles[0], false, jitter);
	}
	pm_runtime_put_autosuspend(dev);
	if (ret == -EUCLEAN)
		kunit_err(test, "phase counter requires reset\n");
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, readl(dram->base + DRAMC_CKPH0), 0U);
	KUNIT_EXPECT_EQ(test, readl(dram->base + DRAMC_DMMONITOR), 0x00c80000U);
	KUNIT_EXPECT_EQ(test, mt8377_dram_validate(dev), 0);
}

static void mt8377_dram_phase(struct kunit *test)
{
	mt8377_dram_measure(test, false);
}

static void mt8377_dram_jitter(struct kunit *test)
{
	mt8377_dram_measure(test, true);
}

static struct kunit_case mt8377_dram_phase_cases[] = {
	KUNIT_CASE(mt8377_dram_phase),
	{}
};

static struct kunit_suite mt8377_dram_phase_suite = {
	.name = "mt8377-dram-phase",
	.test_cases = mt8377_dram_phase_cases,
};

static struct kunit_case mt8377_dram_jitter_cases[] = {
	KUNIT_CASE(mt8377_dram_jitter),
	{}
};

static struct kunit_suite mt8377_dram_jitter_suite = {
	.name = "mt8377-dram-jitter",
	.test_cases = mt8377_dram_jitter_cases,
};

kunit_test_suites(&mt8377_dram_phase_suite, &mt8377_dram_jitter_suite);
#endif
