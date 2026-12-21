// SPDX-License-Identifier: GPL-2.0-only
/* Included by the identification driver. No bus master or interrupt enable. */
#include <kunit/test.h>
#include <linux/clk-provider.h>
#include <linux/pm_qos.h>

#define SGX_EVENT_INTERVAL	0x100000
#define SGX_LOAD_INTERVAL	0xf00000

/*
 * The diagnostic device executes one event at a time under clk_lock.
 * End a sampling interval at the acknowledgement, before any subsequent
 * rate change. Do not equate time powered up with time doing work.
 */
static int sgx_event_status(struct device *dev, struct devfreq_dev_status *stat)
{
	struct sgx_device *sgx = dev_get_drvdata(dev);

	if (smp_load_acquire(&event_live))
		atomic64_cmpxchg(&sgx->event_request, 0, ktime_get_ns());

	guard(mutex)(&sgx->clk_lock);
	if (sgx->clk_fault || sgx->root)
		return -EIO;

	return sgx_load_status(&sgx->load, stat, clk_get_rate(sgx->clk));
}

static bool load_arm;
module_param(load_arm, bool, 0600);
MODULE_PARM_DESC(load_arm, "Run two SGX timer events with demand-based clock selection");


static bool event_arm;
module_param(event_arm, bool, 0600);
MODULE_PARM_DESC(event_arm, "Permit one diagnostic event timer interval");

/* Serialize the entire hardware interval against rate changes and runtime PM. */
static int sgx_event_interval(struct kunit *test, struct device *dev, struct sgx_device *sgx,
			      bool load)
{
	void __iomem *regs = sgx->regs;
	u64 start, requested, done, released;
	u32 idle, active = 0, final, timer, status, first, ticks, remaining;
	u32 interval = load ? SGX_LOAD_INTERVAL : SGX_EVENT_INTERVAL;
	unsigned long rate;
	int ret;

	guard(mutex)(&sgx->clk_lock);
	if (!sgx->enabled || !sgx->identified || sgx->clk_fault || sgx->root ||
	    READ_ONCE(timer_active) || !sgx_core_idle(regs) ||
	    reset_control_status(sgx->rst))
		return -EBUSY;
	rate = clk_get_rate(sgx->clk);
	if (rate != 130000000 && rate != 166833333 && rate != 260000000)
		return -EINVAL;
	ret = mt8377_mmsys2_read_gpu_idle(dev, &idle);
	if (ret || !(idle & BIT(0)))
		return ret ?: -EBUSY;

	writel(SGX531_DONOR_CLKGATECTL, regs + SGX_CLKGATECTL);
	ret = mt8377_mmsys2_read_gpu_idle(dev, &active);
	if (ret || (active & BIT(0)) ||
	    readl(regs + SGX_CLKGATECTL) != SGX531_DONOR_CLKGATECTL) {
		ret = ret ?: -EIO;
		goto restore;
	}

	atomic64_set(&sgx->event_request, 0);
	atomic64_set(&event_switch, 0);
	/* Confirm the counter runs with the internal clocks requested. */
	first = readl(regs + SGX_TIMER_COUNTER);
	usleep_range(100, 200);
	if (first == readl(regs + SGX_TIMER_COUNTER)) {
		ret = -EIO;
		goto restore;
	}
	/* Match the interrupt test's initial acknowledgement, with IRQs masked. */
	writel(SGX_EVENT_TIMER_BIT | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_CLEAR);
	if (readl(regs + SGX_EVENT_STATUS) || readl(regs + SGX_EVENT_TIMER)) {
		ret = -EBUSY;
		goto restore;
	}
	first = readl(regs + SGX_TIMER_COUNTER);
	start = ktime_get_ns();
	writel(SGX_EVENT_TIMER_ENABLE | interval, regs + SGX_EVENT_TIMER);
	timer = readl(regs + SGX_EVENT_TIMER);
	udelay(8);
	remaining = readl(regs + SGX_EVENT_TIMER);
	if ((remaining & SGX_EVENT_TIMER_ENABLE) && remaining < timer) {
		/* Admit a request only once the countdown is visible. */
		smp_store_release(&event_live, true);
		ret = readl_poll_timeout(regs + SGX_EVENT_STATUS, status,
					 status & SGX_EVENT_TIMER_BIT, 20, 250000);
		WRITE_ONCE(event_live, false);
	} else {
		status = readl(regs + SGX_EVENT_STATUS);
		ret = -EIO;
	}
	done = ktime_get_ns();
	ticks = readl(regs + SGX_TIMER_COUNTER) - first;
	requested = atomic64_read(&sgx->event_request);
	writel(0, regs + SGX_EVENT_TIMER);
	readl(regs + SGX_EVENT_TIMER);
	writel(SGX_EVENT_TIMER_BIT | SGX_EVENT_MASTER, regs + SGX_EVENT_HOST_CLEAR);
	if (readl(regs + SGX_EVENT_STATUS) || readl(regs + SGX_EVENT_STATUS2) ||
	    (status & ~(SGX_EVENT_TIMER_BIT | SGX_EVENT_MASTER)) ||
	    clk_get_rate(sgx->clk) != rate || !ticks ||
	    requested <= start || requested >= done)
		ret = ret ?: -EIO;
	released = ktime_get_ns();
	kunit_info(test, "rate=%lu timer=%08x remaining=%08x status=%08x ticks=%u start=%llu request=%llu done=%llu clear=%llu\n",
		   rate, timer, remaining, status, ticks, start, requested, done, released);
restore:
	writel(0, regs + SGX_CLKGATECTL);
	if (!sgx_core_idle(regs) || mt8377_mmsys2_read_gpu_idle(dev, &final) || final != idle) {
		sgx->clk_fault = true;
		return -EIO;
	}
	if (!ret && load)
		sgx_load_account(&sgx->load, start, done);
	kunit_info(test, "restored idle=%x active=%x final=%x result=%d\n",
		   idle, active, final, ret);
	return ret;
}

static int sgx_load_intervals(struct kunit *test, struct device *dev, struct sgx_device *sgx)
{
	unsigned long rates[] = { 130000000, 260000000, 130000000 };
	u64 switched;
	int ret, i;

	/* The cooling device rounds its maximum up to whole kHz. */
	if (dev_pm_qos_read_value(dev, DEV_PM_QOS_MAX_FREQUENCY) == 166834)
		rates[1] = 166833333;

	for (i = 0; i < 2; i++) {
		if (clk_get_rate(sgx->clk) != rates[i])
			return -ERANGE;
		ret = sgx_event_interval(test, dev, sgx, true);
		if (ret)
			return ret;
		ret = read_poll_timeout(atomic64_read, switched, switched, 50, 100000,
					false, &event_switch);
		if (ret)
			return ret;

		guard(mutex)(&sgx->clk_lock);
		kunit_info(test, "stop=%llu rate=%lu refs=%u\n", switched, clk_get_rate(sgx->clk),
			   __clk_get_enable_count(sgx->clk));
		if (sgx->clk_fault || !sgx->enabled || clk_get_rate(sgx->clk) != rates[i + 1])
			return -EIO;
	}
	return 0;
}

static void sgx_event_test(struct kunit *test)
{
	struct device *dev;
	int ret = -ENODEV;
	bool load = xchg(&load_arm, false);

	if (xchg(&event_arm, false) == load) {
		kunit_skip(test, "requires one rate request or demand mode");
		return;
	}
	dev = driver_find_next_device(&sgx_driver.driver, NULL);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	device_lock(dev);
	if (dev->driver == &sgx_driver.driver && pm_runtime_get_if_active(dev) > 0) {
		if (load)
			ret = sgx_load_intervals(test, dev, dev_get_drvdata(dev));
		else
			ret = sgx_event_interval(test, dev, dev_get_drvdata(dev), false);
		pm_runtime_put(dev);
	}
	device_unlock(dev);
	put_device(dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static struct kunit_case sgx_event_cases[] = {
	KUNIT_CASE(sgx_event_test),
	{}
};

static struct kunit_suite sgx_event_suite = {
	.name = "sgx-event",
	.test_cases = sgx_event_cases,
};

/* The read-cache clear operation needs no address, directory or DMA. */
static bool cache_arm;
module_param(cache_arm, bool, 0600);
MODULE_PARM_DESC(cache_arm, "Permit one isolated graphics read-cache test");

#define GDC_WAY_EN	0x08
#define GDC_RSTN	0x0c
#define GDC_MKC		0x50
#define GDC_SELF_ENABLE	BIT(2)
#define GDC_SELF_COUNT	0x5c
#define GDC_COUNT	GENMASK(9, 0)
#define GDC_IDLE	0x1008
#define GDC_EVENT	GENMASK(9, 8)

static bool cache_rate_arm;
module_param(cache_rate_arm, bool, 0600);
MODULE_PARM_DESC(cache_rate_arm, "Serialize a frequency request with a graphics cache clear");

static bool socif_arm;
module_param(socif_arm, bool, 0600);
MODULE_PARM_DESC(socif_arm, "Check the MFG interface handshake without a GPU address space");

#define MFG_PROTECTION	0x404
#define MFG_PROT_REQ	BIT(0)
#define MFG_PROT_IDLE	BIT(16)
#define MFG_PROT_READY	BIT(17)
#define MFG_PROTECTED	(MFG_PROT_REQ | MFG_PROT_IDLE | MFG_PROT_READY)

/*
 * Touch only the MM2 protection register between request and release.
 * This distinguishes a local indication from the MFG and GDC activity
 * signals. It cannot say anything about a write that reached EMI.
 */
static int sgx_interface_window(struct kunit *test, struct sgx_device *sgx,
				void __iomem *mm2, unsigned int phase)
{
	void __iomem *reg = mm2 + MFG_PROTECTION;
	void __iomem *cache = sgx->gdc;
	u32 idle, state, initial, first, held, last, released, final;
	int ret = -EBUSY, err;

	if (!sgx_core_idle(sgx->regs) || sgx_gdc_busy(sgx) ||
	    readl(reg) != MFG_PROT_IDLE || readl(mm2 + 0x518) != 1)
		return -EBUSY;

	/* No commands, timer event, memory request or external client. */
	if (phase == 1)
		writel(SGX531_DONOR_CLKGATECTL, sgx->regs + SGX_CLKGATECTL);
	else if (phase == 2)
		writel(1, cache + GDC_OP);
	idle = readl(mm2 + 0x518);
	state = readl(cache + GDC_STATE);
	initial = readl(reg);
	if ((phase == 1 && readl(sgx->regs + SGX_CLKGATECTL) != SGX531_DONOR_CLKGATECTL) ||
	    idle != (phase != 1) || state != (phase == 2 ? 0x1180 : GDC_IDLE) ||
	    readl(cache + GDC_OP) != (phase == 2) || initial != MFG_PROT_IDLE) {
		kunit_err(test, "phase=%u mfg=%x cache=%x before=%x\n", phase, idle, state, initial);
		goto restore;
	}

	writel(MFG_PROT_REQ, reg);
	first = readl(reg);
	ret = readl_poll_timeout_atomic(reg, held, held == MFG_PROTECTED, 1, 100);
	udelay(2);
	last = readl(reg);
	writel(0, reg);
	released = readl(reg);
	err = readl_poll_timeout_atomic(reg, final, final == initial, 1, 100);
	kunit_info(test, "phase=%u mfg=%x cache=%x before=%x request=%x/%x/%x drop=%x/%x\n",
		   phase, idle, state, initial, first, held, last, released, final);
	if (err)
		return -EUCLEAN;
	if (last != MFG_PROTECTED || readl(mm2 + 0x518) != idle ||
	    readl(cache + GDC_STATE) != state || readl(cache + GDC_OP) != (phase == 2))
		ret = -EIO;
restore:
	if (phase == 1)
		writel(0, sgx->regs + SGX_CLKGATECTL);
	else if (phase == 2)
		writel(0, cache + GDC_OP);

	if (readl_poll_timeout(cache + GDC_STATE, state, state == GDC_IDLE, 1, 1000) ||
	    readl(cache + GDC_OP) || readl(mm2 + 0x518) != 1 ||
	    !sgx_core_idle(sgx->regs) || readl(reg) != MFG_PROT_IDLE)
		return -EUCLEAN;

	return ret;
}

static int sgx_cache_rate(struct kunit *test, struct device *dev, struct sgx_device *sgx,
			  void __iomem *cache, void __iomem *mm2, unsigned long rate)
{
	u32 active, pending, op, idle, after, final;
	u64 start, requested = 0, done, released;
	int ret = -EIO, release;

	atomic64_set(&sgx->event_request, 0);
	atomic64_set(&event_switch, 0);
	writel(1, cache + GDC_OP);
	active = readl(cache + GDC_STATE);
	start = ktime_get_ns();
	/*
	 * Try a real OPP change without the command lock as the interlock.
	 * The test owns a runtime reference and the device lock throughout.
	 */
	if (active == 0x1180 && readl(cache + GDC_OP) == 1 && sgx_gdc_busy(sgx)) {
		unsigned long target = rate == 260000000 ? 130000000 : 260000000;
		u32 vetoes = sgx->cache_vetoes;
		struct dev_pm_opp *opp;
		long rounded;
		int err;

		mutex_unlock(&sgx->clk_lock);
		/* An active CLK_SET_RATE_GATE rounds back to its current rate. */
		rounded = clk_round_rate(sgx->clk, target);
		opp = devfreq_recommended_opp(dev, &target, 0);
		if (IS_ERR(opp)) {
			err = PTR_ERR(opp);
		} else {
			err = dev_pm_opp_set_opp(dev, opp);
			dev_pm_opp_put(opp);
		}
		mutex_lock(&sgx->clk_lock);
		if (!sgx->enabled || sgx->clk_fault)
			return -EIO;
		kunit_info(test, "target=%lu rounded=%ld vetoes=%u result=%d rate=%lu state=%x op=%x\n",
			   target, rounded, sgx->cache_vetoes - vetoes, err, clk_get_rate(sgx->clk),
			   readl(cache + GDC_STATE), readl(cache + GDC_OP));
		if (err != -EBUSY || sgx->cache_vetoes != vetoes + 1 ||
		    clk_get_rate(sgx->clk) != rate || readl(cache + GDC_STATE) != active ||
		    readl(cache + GDC_OP) != 1)
			goto finish;
	} else {
		goto finish;
	}
	smp_store_release(&event_live, true);
	ret = read_poll_timeout(atomic64_read, requested, requested, 10, 20000,
				false, &sgx->event_request);
	WRITE_ONCE(event_live, false);
finish:
	pending = readl(cache + GDC_STATE);
	op = readl(cache + GDC_OP);
	idle = readl(mm2 + 0x518);
	done = ktime_get_ns();
	writel(0, cache + GDC_OP);
	release = readl_poll_timeout(cache + GDC_STATE, after, after == GDC_IDLE, 1, 1000);
	final = readl(cache + GDC_OP);
	released = ktime_get_ns();
	kunit_info(test, "clear=%x pending=%x op=%x mfg=%x final=%x/%x start=%llu request=%llu done=%llu release=%llu ret=%d,%d\n",
		   active, pending, op, idle, after, final, start, requested, done, released,
		   ret, release);
	if (release || final || !sgx_core_idle(sgx->regs) || readl(mm2 + 0x518) != 1) {
		sgx->clk_fault = true;
		return -EIO;
	}
	if (requested <= start || requested >= done || active != pending || op != 1 ||
	    atomic64_read(&event_switch) || clk_get_rate(sgx->clk) != rate)
		return -EIO;
	return ret;
}

/*
 * Does the GDC self-release counter advance on a local clear alone?
 * Keep write-clear single request mode unchanged. No microkernel access,
 * directory, tag programming or bus traffic from the GPU is needed.
 */
static int sgx_cache_release(struct kunit *test, struct sgx_device *sgx,
			     void __iomem *cache, u32 mode, u32 count)
{
	u32 saved = readl(cache + GDC_SELF_COUNT);
	u32 limit = (saved & ~GDC_COUNT) | count;
	u32 active, first, last, op, final, seen;
	u64 start, changed = 0, ns;
	unsigned int i;
	int ret;

	if (saved != 0x7ff || readl(cache + GDC_MKC) || readl(cache + GDC_OP) ||
	    readl(cache + GDC_STATE) != GDC_IDLE)
		return -EBUSY;

	writel(limit, cache + GDC_SELF_COUNT);
	writel(mode, cache + GDC_MKC);
	active = readl(cache + GDC_MKC);
	if (active != mode || readl(cache + GDC_SELF_COUNT) != limit) {
		ret = -EIO;
		goto restore;
	}

	start = ktime_get_ns();
	writel(1, cache + GDC_OP);
	first = last = seen = readl(cache + GDC_STATE);
	for (i = 0; i < 2048; i++) {
		last = readl_relaxed(cache + GDC_STATE);
		ns = ktime_get_ns() - start;
		seen |= last;
		if (first != last && !changed)
			changed = ns;
		if (ns >= 32000)
			break;
	}
	op = readl(cache + GDC_OP);
	writel(0, cache + GDC_OP);
	ret = readl_poll_timeout(cache + GDC_STATE, final, final == GDC_IDLE, 1, 1000);
	kunit_info(test, "self=%x count=%u first=%x last=%x seen=%x op=%x change=%llu ns=%llu\n",
		   active, count, first, last, seen, op, changed, ns);
restore:
	writel(0, cache + GDC_MKC);
	writel(saved, cache + GDC_SELF_COUNT);
	if (readl(cache + GDC_SELF_COUNT) != saved || readl(cache + GDC_MKC) ||
	    readl(cache + GDC_OP) || readl(cache + GDC_STATE) != GDC_IDLE) {
		sgx->clk_fault = true;
		return -EIO;
	}

	return ret;
}

static bool retry_arm;
module_param(retry_arm, bool, 0600);
MODULE_PARM_DESC(retry_arm, "Reject a verified GPU clock restart once, then check rollback");

static int sgx_retry_clock(struct kunit *test, struct device *dev, struct sgx_device *sgx,
			   void __iomem *mm2, unsigned long rate, u32 source)
{
	unsigned long target, returned;
	u32 id, revision, final, port;
	int ret;

	lockdep_assert_held(&sgx->clk_lock);
	if (READ_ONCE(cache_rate_arm) || READ_ONCE(socif_arm) || sgx->reject_restart ||
	    !sgx->cache_clks[0].clk || sgx->isolated || readl(mm2 + MFG_PROTECTION) != MFG_PROT_IDLE)
		return -EBUSY;

	switch (rate) {
	case 260000000:
		target = 166833333;
		break;
	case 166833333:
		target = 130000000;
		break;
	case 130000000:
		target = 260000000;
		break;
	default:
		return -EINVAL;
	}

	sgx->rejected_rate = 0;
	sgx->reject_restart = true;
	mutex_unlock(&sgx->clk_lock);
	ret = sgx_devfreq_target(dev, &target, 0);
	mutex_lock(&sgx->clk_lock);
	sgx->reject_restart = false;

	if (!sgx->enabled || sgx->isolated || sgx->clk_fault || sgx->root)
		return -EIO;
	port = readl(mm2 + MFG_PROTECTION);
	if (port != MFG_PROT_IDLE || readl(mm2 + 0x300) != 0x48008 ||
	    readl(mm2 + 0x400) != 0x10004 || readl(mm2 + 0x518) != 1)
		return -EIO;
	id = readl(sgx->regs + SGX_CORE_ID);
	revision = readl(sgx->regs + SGX_CORE_REVISION);
	returned = clk_get_rate(sgx->clk);
	final = readl(mm2 + 0x504);
	kunit_info(test, "reject=%lu target=%lu rc=%d restored=%lu source=%x port=%x id=%x rev=%x\n",
		   sgx->rejected_rate, target, ret, returned, final, port, id, revision);
	if (ret != -ECANCELED || sgx->rejected_rate != target || rate != returned ||
	    final != source || FIELD_GET(SGX_CORE_ID_MODEL, id) != MT8377_SGX_CORE_ID ||
	    revision != MT8377_SGX_REV_110 || sgx_stop_blocked(sgx))
		return -EIO;
	return 0;
}

static int sgx_cache_timing(struct kunit *test, struct device *dev, struct sgx_device *sgx,
			    void __iomem *cache, void __iomem *mm2)
{
	u32 idle, gates, axi, source, after, final;
	unsigned int i, j;
	unsigned long rate;
	bool retry = xchg(&retry_arm, false);
	int ret;

	guard(mutex)(&sgx->clk_lock);
	if (!sgx->enabled || !sgx->identified || sgx->clk_fault || sgx->root ||
	    READ_ONCE(timer_active) || !sgx_core_idle(sgx->regs) ||
	    reset_control_status(sgx->rst))
		return -EBUSY;
	rate = clk_get_rate(sgx->clk);
	ret = mt8377_mmsys2_read_gpu_idle(dev, &idle);
	if (ret || idle != 1 || (rate != 130000000 && rate != 260000000 &&
				  !(retry && rate == 166833333)))
		return ret ?: -EBUSY;
	gates = readl(mm2 + 0x300);
	axi = readl(mm2 + 0x400);
	source = readl(mm2 + 0x504);
	kunit_info(test, "rate=%lu gates=%x axi=%x source=%x socif=%x\n",
		   rate, gates, axi, source, readl(mm2 + 0x404));
	if (gates != 0x48008 || axi != 0x10004 || readl(mm2 + 0x30c) ||
	    source != (rate == 130000000 ? 0 : rate == 166833333 ? 1 : 6))
		return -EBUSY;

	kunit_info(test, "initial=%x op=%x ways=%x rst=%x mkc=%x limit=%x\n",
		   readl(cache + GDC_STATE), readl(cache + GDC_OP),
		   readl(cache + GDC_WAY_EN), readl(cache + GDC_RSTN),
		   readl(cache + GDC_MKC), readl(cache + GDC_SELF_COUNT));
	if (readl(cache + GDC_STATE) != GDC_IDLE || readl(cache + GDC_OP) ||
	    readl(cache + GDC_WAY_EN) != 0xff || readl(cache + GDC_RSTN) != 1 ||
	    readl(cache + GDC_MKC))
		return -EBUSY;

	if (retry)
		return sgx_retry_clock(test, dev, sgx, mm2, rate, source);

	if (xchg(&socif_arm, false)) {
		if (READ_ONCE(cache_rate_arm))
			return -EBUSY;
		for (i = 0; i < 3; i++) {
			ret = sgx_interface_window(test, sgx, mm2, i);
			if (ret)
				return ret;
		}
		if (readl(mm2 + 0x300) != gates || readl(mm2 + 0x400) != axi ||
		    readl(mm2 + 0x504) != source || readl(cache + GDC_WAY_EN) != 0xff)
			return -EIO;
		return 0;
	}

	if (xchg(&cache_rate_arm, false))
		return sgx_cache_rate(test, dev, sgx, cache, mm2, rate);

	for (i = 0; i < 10; i++) {
		u32 first, last, combined, held, released, value = i != 0 && i != 9;
		u64 start, elapsed;

		start = ktime_get_ns();
		writel(value, cache + GDC_OP);
		first = last = combined = readl_relaxed(cache + GDC_STATE);
		for (j = 1; !(last & GDC_EVENT) && j < 64; j++) {
			last = readl_relaxed(cache + GDC_STATE);
			combined |= last;
		}
		elapsed = ktime_get_ns() - start;
		held = readl(cache + GDC_OP);
		writel(0, cache + GDC_OP);
		released = readl(cache + GDC_OP);
		ret = readl_poll_timeout(cache + GDC_STATE, after, after == GDC_IDLE, 1, 1000);
		kunit_info(test, "op=%u first=%x last=%x seen=%x reads=%u ns=%llu held=%x release=%x final=%x result=%d\n",
			   value, first, last, combined, j, elapsed, held, released, after, ret);
		if (ret || released) {
			sgx->clk_fault = true;
			return -EIO;
		}
		if (!value && combined != GDC_IDLE)
			return -EBUSY;
	}
	/* Isolate automatic release from a software deassertion of GDC_OP. */
	for (i = 0; i < 5; i++) {
		u32 mode = i && i < 4 ? GDC_SELF_ENABLE : 0;
		u32 count = i == 2 ? 511 : 1023;

		ret = sgx_cache_release(test, sgx, cache, mode, count);
		if (ret)
			return ret;
	}

	if (readl(mm2 + 0x300) != gates || readl(mm2 + 0x400) != axi ||
	    readl(mm2 + 0x504) != source || !sgx_core_idle(sgx->regs) ||
	    mt8377_mmsys2_read_gpu_idle(dev, &final) || final != idle)
		return -EIO;
	return 0;
}

static void sgx_cache_test(struct kunit *test)
{
	struct device_node *np __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct device *dev;
	struct sgx_device *sgx;
	void __iomem *mm2;
	int ret = -ENODEV;

	if (!xchg(&cache_arm, false) || !of_machine_is_compatible("modecom,freetab8001") ||
	    !np || of_device_is_available(np)) {
		kunit_skip(test, "requires the armed eMMC-disabled diagnostic");
		return;
	}
	dev = driver_find_next_device(&sgx_driver.driver, NULL);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	device_lock(dev);
	if (dev->driver == &sgx_driver.driver && pm_runtime_get_if_active(dev) > 0) {
		sgx = dev_get_drvdata(dev);
		mm2 = ioremap(0xc20c0000, SZ_4K);
		if (sgx->gdc && mm2)
			ret = sgx_cache_timing(test, dev, sgx, sgx->gdc, mm2);
		if (mm2)
			iounmap(mm2);
		pm_runtime_put(dev);
	}
	device_unlock(dev);
	put_device(dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static struct kunit_case sgx_cache_cases[] = {
	KUNIT_CASE(sgx_cache_test),
	{}
};

static struct kunit_suite sgx_cache_suite = {
	.name = "sgx-cache",
	.test_cases = sgx_cache_cases,
};
kunit_test_suites(&sgx_event_suite, &sgx_cache_suite);
