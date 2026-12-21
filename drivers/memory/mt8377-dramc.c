// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT8377 DRAM controller */
#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq-event.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/timekeeping.h>
#include <soc/mediatek/mt8377-bus.h>

#define DRAMC_POLL_MS		250U

#define DRAMC_ACTIM		0x000
#define DRAMC_CONF1		0x004
#define DRAMC_CKE_ON		BIT(15)
#define DRAMC_SELF_REFRESH	BIT(26)
#define DRAMC_CONF2		0x008
#define DRAMC_DELDLY1		0x018
#define DRAMC_DLLCONF		0x028
#define DRAMC_MDQS		BIT(28)
#define DRAMC_TEST2_3		0x044
#define DRAMC_ADVPREEN		BIT(31)
#define DRAMC_ADVREFEN		BIT(30)
#define DRAMC_DMPGTIM		GENMASK(28, 24)
#define DRAMC_TRFC		GENMASK(20, 16)
#define DRAMC_TEST2_4		0x048
#define DRAMC_MCKMOD		BIT(19)
#define DRAMC_MEMCPEN2		BIT(16)
#define DRAMC_DDR2CTL		0x07c
#define DRAMC_FDIV2		BIT(0)
#define DRAMC_PHYCTL2		0x08c
#define DRAMC_DQSIEN		0x094
#define DRAMC_MIO_CK_DLY	0x0d4
#define DRAMC_MCKDLY		0x0d8
#define DRAMC_DDR3_PINMUX	BIT(31)
#define DRAMC_MEMCKINDIV	GENMASK(11, 8)
#define DRAMC_MEMCK_DIV10	(9U << 8)
#define DRAMC_DQSCTL0		0x0dc
#define DRAMC_PHYPHEN		BIT(25)
#define DRAMC_ADLLRCKSEL	BIT(24)
#define DRAMC_DQSCTL1		0x0e0
#define DRAMC_PADCTL1		0x0e4
#define DRAMC_DDR3_EN		BIT(7)
#define DRAMC_CKE_FIXED		GENMASK(3, 2)
#define DRAMC_PHYCTL1		0x0f0
#define DRAMC_GDDR3CTL1		0x0f4
#define DRAMC_RKCFG		0x110
#define DRAMC_PD_CTRL		0x1dc
#define DRAMC_REF_FREERUN	BIT(24)
#define DRAMC_DCM_EN		BIT(25)
#define DRAMC_REF_FREE_CNT	GENMASK(23, 16)
#define DRAMC_REF_CNT		GENMASK(7, 0)
#define DRAMC_DQODLY(n)		(0x200 + 4 * (n))
#define DRAMC_DQIDLY(n)		(0x210 + 4 * (n))
#define DRAMC_INPUT_DELAYS	0x7f7f7f7f

/* Compare trained settings against this boot. Never replay them on live DRAM. */
static const struct {
	u16 offset;
	u32 mask;
} mt8377_timing_regs[] = {
	{ DRAMC_ACTIM, U32_MAX },
	{ DRAMC_CONF1, U32_MAX },
	{ DRAMC_CONF2, U32_MAX },
	{ DRAMC_DLLCONF, BIT(30) | DRAMC_MDQS | BIT(27) | GENMASK(25, 21) |
			 GENMASK(19, 8) | GENMASK(6, 0) },
	{ DRAMC_DELDLY1, DRAMC_INPUT_DELAYS },
	/* Only the clock and timing fields are relevant in the test registers. */
	{ DRAMC_TEST2_3, DRAMC_ADVPREEN | DRAMC_ADVREFEN | DRAMC_DMPGTIM | DRAMC_TRFC },
	{ DRAMC_TEST2_4, DRAMC_MCKMOD | DRAMC_MEMCPEN2 },
	{ DRAMC_DDR2CTL, GENMASK(31, 16) | GENMASK(14, 12) | GENMASK(10, 0) },
	{ DRAMC_PHYCTL2, GENMASK(19, 16) | GENMASK(1, 0) },
	{ DRAMC_DQSIEN, DRAMC_INPUT_DELAYS },
	{ DRAMC_MIO_CK_DLY, GENMASK(6, 0) },
	{ DRAMC_MCKDLY, U32_MAX },
	/* Two 12-bit coarse strobe gate settings per word. */
	{ DRAMC_DQSCTL0, DRAMC_PHYPHEN | DRAMC_ADLLRCKSEL | GENMASK(23, 0) },
	{ DRAMC_DQSCTL1, GENMASK(23, 0) },
	{ DRAMC_PADCTL1, U32_MAX },
	{ DRAMC_PHYCTL1, U32_MAX },
	{ DRAMC_GDDR3CTL1, U32_MAX },
	{ DRAMC_RKCFG, GENMASK(19, 16) | GENMASK(13, 12) | GENMASK(10, 8) | GENMASK(5, 3) },
	{ DRAMC_DQODLY(0), U32_MAX },
	{ DRAMC_DQODLY(1), U32_MAX },
	{ DRAMC_DQODLY(2), U32_MAX },
	{ DRAMC_DQODLY(3), U32_MAX },
	{ DRAMC_DQIDLY(0), DRAMC_INPUT_DELAYS },
	{ DRAMC_DQIDLY(1), DRAMC_INPUT_DELAYS },
	{ DRAMC_DQIDLY(2), DRAMC_INPUT_DELAYS },
	{ DRAMC_DQIDLY(3), DRAMC_INPUT_DELAYS },
	{ DRAMC_DQIDLY(4), DRAMC_INPUT_DELAYS },
	{ DRAMC_DQIDLY(5), DRAMC_INPUT_DELAYS },
	{ DRAMC_DQIDLY(6), DRAMC_INPUT_DELAYS },
	{ DRAMC_DQIDLY(7), DRAMC_INPUT_DELAYS },
};

struct mt8377_dramc {
	void __iomem *base;
	struct clk *clk;
	struct devfreq *devfreq;
	struct devfreq_event_dev *monitor;
	struct devfreq_dev_profile profile;
	u32 timing[ARRAY_SIZE(mt8377_timing_regs)];
	struct mutex lock; /* Serializes power-down requests with validation. */
	u32 pd_ctrl;
};

static int mt8377_dram_freq(struct device *dev, unsigned long *freq)
{
	struct mt8377_dramc *dram = dev_get_drvdata(dev);
	void __iomem *base = dram->base;
	u32 phase = DRAMC_PHYPHEN | DRAMC_ADLLRCKSEL;
	u32 mck = readl(base + DRAMC_MCKDLY);

	*freq = 0;
	if (!(mck & DRAMC_DDR3_PINMUX) ||
	    !(readl(base + DRAMC_PADCTL1) & DRAMC_DDR3_EN))
		return -EOPNOTSUPP;

	/* The trained DDR3 profile runs the controller at half the memory rate. */
	if ((mck & DRAMC_MEMCKINDIV) != DRAMC_MEMCK_DIV10 ||
	    !(readl(base + DRAMC_DDR2CTL) & DRAMC_FDIV2) ||
	    (readl(base + DRAMC_TEST2_4) & (DRAMC_MCKMOD | DRAMC_MEMCPEN2)) ||
	    (readl(base + DRAMC_DQSCTL0) & phase) != phase)
		return -EOPNOTSUPP;

	*freq = clk_get_rate(dram->clk);
	/* Older DTs name this same trained clock by its integer MHz value. */
	if (*freq == 333666666 && dram->profile.initial_freq == 333000000)
		*freq = 333000000;

	return *freq ? 0 : -EIO;
}

static int mt8377_dram_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct dev_pm_opp *opp;
	unsigned long rate;
	int ret;

	ret = mt8377_dram_freq(dev, &rate);
	if (ret)
		return ret;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	*freq = dev_pm_opp_get_freq(opp);
	dev_pm_opp_put(opp);

	/* Never switch a live memory PLL using a clock-only OPP transition. */
	return *freq == rate ? 0 : -EOPNOTSUPP;
}

/*
 * Preserve the trained refresh source, period, PHY clock and exit timings.
 * Only permit automatic idle entry on a profile already using hardware CKE.
 * There is no qualified worst-case exit time for a finite latency request.
 */
static bool mt8377_dram_has_idle(u32 conf, u32 pad, u32 pd)
{
	return (conf & (DRAMC_CKE_ON | DRAMC_SELF_REFRESH)) == DRAMC_CKE_ON &&
	       (pd & DRAMC_DCM_EN) && (pd & DRAMC_REF_FREERUN) &&
	       (pd & DRAMC_REF_FREE_CNT) && !(pad & DRAMC_CKE_FIXED);
}

static int mt8377_dram_idle(struct mt8377_dramc *dram, s32 limit)
{
	void __iomem *ctrl = dram->base + DRAMC_PD_CTRL;
	u32 value = dram->pd_ctrl;

	if (readl(ctrl) != value ||
	    !mt8377_dram_has_idle(readl(dram->base + DRAMC_CONF1),
				  readl(dram->base + DRAMC_PADCTL1), value | DRAMC_DCM_EN))
		return -EBUSY;

	if (limit < 0 || limit == PM_QOS_LATENCY_ANY)
		value |= DRAMC_DCM_EN;
	else
		value &= ~DRAMC_DCM_EN;
	if (value == dram->pd_ctrl)
		return 0;

	writel(value, ctrl);
	if (readl(ctrl) != value)
		return -EIO;

	dram->pd_ctrl = value;
	return 0;
}

static void mt8377_dram_latency(struct device *dev, s32 limit)
{
	struct mt8377_dramc *dram = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&dram->lock);
	ret = mt8377_dram_idle(dram, limit);
	if (ret)
		dev_err_ratelimited(dev, "cannot change DRAM idle policy: %d\n", ret);
}

static void mt8377_dram_hide_latency(void *data)
{
	struct device *dev = data;

	dev_pm_qos_hide_latency_tolerance(dev);
	dev->power.set_latency_tolerance = NULL;
}

static bool mt8377_dram_timings_match(struct mt8377_dramc *dram, u16 *changed)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt8377_timing_regs); i++) {
		u16 offset = mt8377_timing_regs[i].offset;
		u32 mask = mt8377_timing_regs[i].mask;

		/* In automatic mode the DLL controls the strobe delay. */
		if (offset == DRAMC_DELDLY1 && !(readl(dram->base + DRAMC_DLLCONF) & DRAMC_MDQS))
			continue;

		if ((readl(dram->base + offset) ^ dram->timing[i]) & mask) {
			*changed = offset;
			return false;
		}
	}

	return true;
}

static int mt8377_dram_validate(struct device *dev)
{
	struct mt8377_dramc *dram = dev_get_drvdata(dev);
	unsigned long rate;
	u16 offset;
	int ret;

	ret = mt8377_dram_freq(dev, &rate);
	if (ret || rate != dram->profile.initial_freq)
		return dev_err_probe(dev, -EIO, "memory clock profile changed\n");

	guard(mutex)(&dram->lock);
	if (readl(dram->base + DRAMC_PD_CTRL) != dram->pd_ctrl)
		return dev_err_probe(dev, -EIO, "memory power-down configuration changed\n");

	if (!mt8377_dram_timings_match(dram, &offset))
		return dev_err_probe(dev, -EIO, "memory timing changed at %#x\n", offset);

	return 0;
}

/*
 * A sample is the difference between two reads of the same counters.
 * Leave a normal polling period of scheduling slack. If userspace asks
 * for a longer interval than autosuspend covers, arm a one-shot runtime
 * PM timer. The next get cancels it, without changing the configured
 * autosuspend delay or holding a usage reference across system sleep.
 */
static void mt8377_dram_put_monitor(struct device *dev, unsigned int interval)
{
	unsigned int delay = min(interval, UINT_MAX - DRAMC_POLL_MS) + DRAMC_POLL_MS;
	u64 deadline = ktime_get_mono_fast_ns() + (u64)delay * NSEC_PER_MSEC;

	pm_runtime_mark_last_busy(dev);
	if (!interval || pm_runtime_autosuspend_expiration(dev) >= deadline) {
		pm_runtime_put(dev);
		return;
	}

	pm_runtime_put_noidle(dev);
	pm_schedule_suspend(dev, delay);
}

/*
 * EMI is an ICC consumer of this devfreq device. Look up its optional
 * devfreq-event supplier when a governor first asks for load so neither
 * device has to wait on the other at probe.
 */
static int mt8377_dram_status(struct device *dev, struct devfreq_dev_status *status)
{
	struct mt8377_dramc *dram = dev_get_drvdata(dev);
	struct devfreq_event_data data = {};
	struct devfreq_event_dev *monitor;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	ret = mt8377_dram_freq(dev, &status->current_frequency);
	if (ret)
		goto put;

	if (!dram->monitor) {
		monitor = devfreq_event_get_edev_by_phandle(dev, "devfreq-events", 0);
		if (IS_ERR(monitor)) {
			ret = PTR_ERR(monitor);
			goto put;
		}
		ret = devfreq_event_enable_edev(monitor);
		if (ret)
			goto put;
		dram->monitor = monitor;
	} else {
		ret = devfreq_event_get_event(dram->monitor, &data);
		if (ret)
			goto put;
	}

	/* A first sample has zero elapsed time. The governor uses its maximum. */
	status->busy_time = data.load_count;
	status->total_time = data.total_count;
	ret = devfreq_event_set_event(dram->monitor);
put:
	mt8377_dram_put_monitor(dev, ret ? 0 : dram->profile.polling_ms);
	return ret;
}

static int mt8377_dram_runtime_suspend(struct device *dev)
{
	struct mt8377_dramc *dram = dev_get_drvdata(dev);
	int ret;

	/* Release only the bus counters. DRAM refresh must remain active. */
	if (!dram->monitor)
		return 0;
	ret = devfreq_event_disable_edev(dram->monitor);
	if (!ret)
		dram->monitor = NULL;
	return ret;
}

static int mt8377_dram_suspend(struct device *dev)
{
	struct mt8377_dramc *dram = dev_get_drvdata(dev);
	int ret;

	ret = mt8377_dram_validate(dev);
	if (ret)
		return ret;
	ret = devfreq_suspend_device(dram->devfreq);
	if (ret)
		return ret;
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		devfreq_resume_device(dram->devfreq);
	return ret;
}

static int mt8377_dram_resume(struct device *dev)
{
	struct mt8377_dramc *dram = dev_get_drvdata(dev);
	int ret;

	ret = mt8377_dram_validate(dev);
	if (ret)
		return ret;
	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;
	return devfreq_resume_device(dram->devfreq);
}

static const struct dev_pm_ops mt8377_dram_pm = {
	RUNTIME_PM_OPS(mt8377_dram_runtime_suspend, mt8377_dram_validate, NULL)
	SYSTEM_SLEEP_PM_OPS(mt8377_dram_suspend, mt8377_dram_resume)
};

static int mt8377_dram_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8377_dramc *dram;
	struct dev_pm_opp *opp;
	struct clk *mempll;
	unsigned long rate;
	u32 pd, conf, pad;
	int i, ret;

	dram = devm_kzalloc(dev, sizeof(*dram), GFP_KERNEL);
	if (!dram)
		return -ENOMEM;
	mutex_init(&dram->lock);
	platform_set_drvdata(pdev, dram);
	dram->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dram->base))
		return PTR_ERR(dram->base);
	dram->clk = devm_clk_get_enabled(dev, "dram");
	if (IS_ERR(dram->clk))
		return dev_err_probe(dev, PTR_ERR(dram->clk), "missing DRAM clock\n");

	/* PHY training and refresh timings depend on this rate and its parents. */
	ret = devm_clk_rate_exclusive_get(dev, dram->clk);
	if (ret)
		return dev_err_probe(dev, ret, "cannot protect DRAM rate\n");

	/* Preserve the explicit PHY vote on DTs describing both clock inputs. */
	mempll = devm_clk_get_optional_enabled(dev, "mempll");
	if (IS_ERR(mempll))
		return dev_err_probe(dev, PTR_ERR(mempll), "cannot acquire MEMPLL\n");
	if (mempll) {
		ret = devm_clk_rate_exclusive_get(dev, mempll);
		if (ret)
			return dev_err_probe(dev, ret, "cannot protect MEMPLL rate\n");
	}

	ret = mt8377_dram_freq(dev, &rate);
	if (ret)
		return dev_err_probe(dev, ret, "unsupported trained memory profile\n");

	pd = readl(dram->base + DRAMC_PD_CTRL);
	dram->pd_ctrl = pd;
	if (!(pd & DRAMC_REF_FREERUN ? pd & DRAMC_REF_FREE_CNT :
	      readl(dram->base + DRAMC_CONF2) & DRAMC_REF_CNT))
		return dev_err_probe(dev, -EINVAL, "missing refresh period\n");

	for (i = 0; i < ARRAY_SIZE(mt8377_timing_regs); i++)
		dram->timing[i] = readl(dram->base + mt8377_timing_regs[i].offset);

	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return dev_err_probe(dev, ret, "missing DRAM OPP table\n");
	if (dev_pm_opp_get_opp_count(dev) != 1)
		return dev_err_probe(dev, -EINVAL, "unsupported DRAM transition\n");
	opp = dev_pm_opp_find_freq_ceil(dev, &dram->profile.initial_freq);
	if (IS_ERR(opp))
		return dev_err_probe(dev, PTR_ERR(opp), "trained rate absent from OPP table\n");
	dev_pm_opp_put(opp);
	ret = mt8377_dram_freq(dev, &rate);
	if (ret || dram->profile.initial_freq != rate)
		return dev_err_probe(dev, -EINVAL, "OPP does not match trained rate\n");

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	if (IS_ENABLED(CONFIG_PM_DEVFREQ_EVENT) &&
	    of_property_present(dev->of_node, "devfreq-events")) {
		dram->profile.get_dev_status = mt8377_dram_status;
		/* Deferral on an idle CPU can outlast the monitor's PM reference. */
		dram->profile.timer = DEVFREQ_TIMER_DELAYED;
		dram->profile.polling_ms = DRAMC_POLL_MS;
	}
	dram->profile.target = mt8377_dram_target;
	dram->profile.get_cur_freq = mt8377_dram_freq;
	dram->devfreq = devm_devfreq_add_device(dev, &dram->profile,
					       DEVFREQ_GOV_PERFORMANCE, NULL);
	if (IS_ERR(dram->devfreq))
		return dev_err_probe(dev, PTR_ERR(dram->devfreq), "devfreq registration failed\n");

	conf = readl(dram->base + DRAMC_CONF1);
	pad = readl(dram->base + DRAMC_PADCTL1);
	if (IS_ENABLED(CONFIG_PM) && mt8377_dram_has_idle(conf, pad, pd)) {
		dev->power.set_latency_tolerance = mt8377_dram_latency;
		ret = dev_pm_qos_expose_latency_tolerance(dev);
		if (ret) {
			dev->power.set_latency_tolerance = NULL;
			return dev_err_probe(dev, ret, "cannot expose DRAM idle policy\n");
		}
		ret = devm_add_action_or_reset(dev, mt8377_dram_hide_latency, dev);
		if (ret)
			return ret;
	}

	dev_info(dev, "DDR3 %lu Hz, refresh clock %s, idle policy %s\n", rate,
		 pd & DRAMC_REF_FREERUN ? "free-running" : "DRAMC",
		 dev->power.set_latency_tolerance ? "automatic" : "fixed");
	return 0;
}

static const struct of_device_id mt8377_dram_of_match[] = {
	{ .compatible = "mediatek,mt8377-dramc" },
	{}
};

static struct platform_driver mt8377_dram_driver = {
	.probe = mt8377_dram_probe,
	.driver = {
		.name = "mt8377-dramc",
		.of_match_table = mt8377_dram_of_match,
		.pm = pm_ptr(&mt8377_dram_pm),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt8377_dram_driver);

/* The linked EMI PMU must also check DRAMC's independent software control. */
void __iomem *mt8377_dramc_pmu_base(struct device *dev)
{
	struct mt8377_dramc *dram = dev_get_drvdata(dev);

	if (dev->driver != &mt8377_dram_driver.driver || !dram)
		return NULL;

	return dram->base;
}

#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
#include "mt8377-dramc-test.c"
#endif
