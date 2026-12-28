// SPDX-License-Identifier: GPL-2.0-only
/* MT8377 EMI, DRAMC and SMI bus monitors. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/devfreq-event.h>
#include <linux/math64.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/perf_event.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <soc/mediatek/mt8377-bus.h>

#define EMI_BMEN			0x400
#define BM_ENABLE			BIT(0)
#define BM_PAUSE			BIT(1)
#define BM_RW				GENMASK(5, 4)
#define BM_OVERRUN			BIT(8)
#define BM_MASTER			GENMASK(22, 16)
#define EMI_BCNT			0x408
#define EMI_TACT			0x410
#define EMI_TSCT			0x418
#define EMI_WACT			0x420
#define EMI_WSCT			0x428
#define EMI_MSEL			0x440
#define EMI_TSCT2			0x448
#define EMI_TSCT3			0x450
#define EMI_WSCT2			0x458
#define EMI_WSCT3			0x460
#define EMI_WSCT4			0x464
#define EMI_MSEL2			0x468
#define EMI_BMEN1			0x4e0
#define EMI_BMEN2			0x4e8

#define EMI_BACT			0x430
#define EMI_BSCT			0x438
#define EMI_MSEL_REG(n)			((n) ? EMI_MSEL2 + 8 * ((n) - 1) : EMI_MSEL)
#define EMI_BMID(n)			(0x4b0 + 8 * (n))
#define EMI_TTYPE(n)			(0x500 + 8 * (n))
#define EMI_CHANNELS			21
#define EMI_CHANNEL_MASK		GENMASK(EMI_CHANNELS - 1, 0)
#define EMI_SELECT_MASK			0xff7fU
#define EMI_EVENT_BANDWIDTH		25
#define EMI_EVENT_OVERHEAD		26
#define EMI_EVENT_TYPE			27
#define EMI_EVENT_MASTER_BYTES		28
#define EMI_EVENT_MASTER_TRANS		29
#define EMI_EVENTS			(EMI_EVENT_TYPE + EMI_CHANNELS)

#define DRAMC_DM_MONITOR		0x1d8
#define DRAMC_BUSMONEN_SW		BIT(3)
#define DRAMC_MONPAUSE_SW		BIT(2)
#define DRAMC_R2R_PAGE_HIT		0x280
#define DRAMC_IDLE			0x2b0
#define DRAMC_REFCLK			0x2b4
#define DRAMC_REFRESH			0x2b8
#define DRAMC_EVENTS			15

#define SMI_LARB_MON			0x400
#define SMI_COMMON_MON			0x9a0
#define SMI_ENA				0x00
#define SMI_CLEAR			0x04
#define SMI_PORT			0x08
#define SMI_TYPE			0x0c
#define SMI_CON				0x10
#define SMI_AXI_BUS_SEL			GENMASK(20, 18)
#define SMI_ACTIVE			0x20
#define SMI_ENABLE			BIT(0)
#define SMI_AXI				BIT(1)
#define SMI_EMI_ONLY			BIT(0)
#define SMI_MON_MODE			GENMASK(5, 0)
#define SMI_BYTES			4
#define SMI_PHASE_MAX			7
#define SMI_OUTSTANDING_MAX		8
#define SMI_EVENTS			9

/* The M4U owns the other control bits, including the fault response. */
#define M4U_CTRL			0x210
#define M4U_MON_ENABLE			BIT(2)
#define M4U_MON_CLEAR			BIT(3)
#define M4U_ACC_CNT			0x230
#define M4U_EVENTS			4

enum mt8377_pmu_type {
	MT8377_PMU_EMI,
	MT8377_PMU_LARB,
	MT8377_PMU_COMMON,
	MT8377_PMU_M4U,
};

#define EVENT_ID			GENMASK_ULL(7, 0)
#define EVENT_PORT			GENMASK_ULL(14, 8)
#define EVENT_RW			GENMASK_ULL(17, 16)
#define EVENT_DEST			GENMASK_ULL(19, 18)
#define EVENT_AXI			BIT_ULL(20)
#define EVENT_IDLE_SEL			BIT_ULL(21)
#define EVENT_IDLE_LIMIT		GENMASK_ULL(24, 22)
#define EVENT_WEIGHTED			BIT_ULL(25)
#define EVENT_SMI_MODE			GENMASK_ULL(26, 21)
#define EVENT_FILTER			(EVENT_PORT | EVENT_RW | EVENT_DEST | EVENT_AXI | \
					 EVENT_SMI_MODE)

#define EVENT_MASTER			GENMASK_ULL(14, 8)
#define EVENT_TYPE			GENMASK_ULL(31, 24)
#define EVENT_SIZE			GENMASK_ULL(30, 28)
#define EVENT_AXI_ID			GENMASK_ULL(39, 32)
#define EVENT_FILTER_ID			BIT_ULL(40)
#define EVENT_PRIORITY			BIT_ULL(41)
#define EVENT_CHANNEL			GENMASK_ULL(46, 42)
#define EVENT_TYPE_FILTER		(EVENT_TYPE | EVENT_AXI_ID | EVENT_FILTER_ID | \
					 EVENT_PRIORITY)

/* One word in WACT and WSCT is eight bytes, independent of burst length. */
static const struct {
	u16 offset;
	u8 shift;
} mt8377_events[] = {
	{ EMI_BCNT, 0 }, { EMI_TACT, 0 }, { EMI_WACT, 3 },
	{ EMI_WSCT, 3 }, { EMI_WSCT2, 3 }, { EMI_WSCT3, 3 }, { EMI_WSCT4, 3 },
	{ EMI_TSCT, 0 }, { EMI_TSCT2, 0 }, { EMI_TSCT3, 0 },
};

struct mt8377_emi_regs {
	u32 msel[EMI_CHANNELS / 2];
	u32 bmid[DIV_ROUND_UP(EMI_CHANNELS, 4)];
	u32 high;
	u32 ids;
};

struct mt8377_emi_channel {
	u64 filter;
	unsigned int users;
};

struct mt8377_emi_monitor {
	struct mt8377_emi_regs saved;
	struct mt8377_emi_channel channels[EMI_CHANNELS];
	bool sleep_sample;
};

struct mt8377_pmu {
	struct pmu pmu;
	struct device *dev;
	void __iomem *base;
	void __iomem *dram;
	raw_spinlock_t lock;
	struct hrtimer timer;
	unsigned int users;
	bool suspended;
	bool running;
	enum mt8377_pmu_type type;
	/* SMI selects a single port and bus for the entire counter bank. */
	u8 nr_ports;
	u8 nr_axi_ports;
	u32 selector;
	u32 saved_bmen, saved_msel, saved_msel2;
	u32 saved_con;
	u32 peak_mask;
	u32 bmen;
	struct mt8377_emi_monitor *emi;
	u64 total[EMI_EVENTS];
	struct devfreq_event_desc desc;
	struct clk *dram_clk;
	u64 sample_ns;
	u64 sample_bytes;
};

#define to_mt8377_pmu(event) container_of((event)->pmu, struct mt8377_pmu, pmu)

/*
 * The first four channels also feed the word and transaction counters.
 * Existing aliases select CPU, peripheral, multimedia and modem traffic.
 */
static int mt8377_emi_channel(u64 config)
{
	unsigned int id = FIELD_GET(EVENT_ID, config);

	if (id >= 3 && id <= 6)
		return id - 3;
	if (id >= 7 && id <= 9)
		return id - 7;
	if (id >= EMI_EVENT_BANDWIDTH)
		return FIELD_GET(EVENT_CHANNEL, config);
	return -1;
}

static u64 mt8377_emi_filter(u64 config)
{
	static const u8 masters[] = { EMI_MST_CPU, EMI_MST_PERI, EMI_MST_MM, EMI_MST_MODEM };
	u32 master = FIELD_GET(EVENT_MASTER, config);
	int channel = mt8377_emi_channel(config);

	if (channel < 0)
		return 0;
	if (FIELD_GET(EVENT_ID, config) < EMI_EVENT_BANDWIDTH)
		master = masters[channel];

	return FIELD_PREP(EVENT_MASTER, master ?: EMI_MST_ALL) | (config & EVENT_TYPE_FILTER);
}

static int mt8377_emi_index(u64 config)
{
	unsigned int id = FIELD_GET(EVENT_ID, config);
	unsigned int channel = FIELD_GET(EVENT_CHANNEL, config);
	u64 allowed = EVENT_ID | EVENT_RW;

	if (FIELD_GET(EVENT_RW, config) == 3)
		return -EINVAL;
	if (id >= EMI_EVENT_BANDWIDTH)
		allowed |= EVENT_MASTER;
	if (id >= EMI_EVENT_TYPE)
		allowed |= EVENT_CHANNEL;
	if (id == EMI_EVENT_TYPE)
		allowed |= EVENT_TYPE_FILTER;
	if ((config & ~allowed) || (FIELD_GET(EVENT_MASTER, config) & ~EMI_MST_ALL) ||
	    ((config & EVENT_AXI_ID) && !(config & EVENT_FILTER_ID)) ||
	    FIELD_GET(EVENT_SIZE, config) > 4)
		return -EINVAL;

	switch (id) {
	case EMI_EVENT_TYPE:
		return channel < EMI_CHANNELS ? EMI_EVENT_TYPE + channel : -EINVAL;
	case EMI_EVENT_MASTER_BYTES:
		return channel < 4 ? 3 + channel : -EINVAL;
	case EMI_EVENT_MASTER_TRANS:
		return channel < 3 ? 7 + channel : -EINVAL;
	default:
		return id < EMI_EVENT_TYPE ? id : -EINVAL;
	}
}

static int mt8377_monitor_available(struct mt8377_pmu *mon)
{
	void __iomem *base = mon->base;
	int i;

	/* Never stop a running monitor or change any master's arbitration. */
	if (readl(base + EMI_BMEN) & (BM_ENABLE | BM_PAUSE | BM_OVERRUN))
		return -EBUSY;
	/* Software can own the coupled counters even when EMI_BMEN is clear. */
	if (readl(mon->dram + DRAMC_DM_MONITOR) & (DRAMC_BUSMONEN_SW | DRAMC_MONPAUSE_SW))
		return -EBUSY;
	if ((readl(base + EMI_BMEN1) | readl(base + EMI_BMEN2)) & EMI_CHANNEL_MASK)
		return -EBUSY;
	for (i = 0; i < EMI_NR_MASTERS; i++)
		if ((EMI_MST_ALL & BIT(i)) && (readl(base + EMI_ARB(i)) & EMI_ARB_BW_DISABLE))
			return -EBUSY;

	return 0;
}

static bool mt8377_emi_write(void __iomem *reg, u32 value)
{
	if (readl(reg) == value)
		return true;
	writel(value, reg);
	return readl(reg) == value;
}

static int mt8377_emi_write_filters(struct mt8377_pmu *mon, struct mt8377_emi_regs *regs)
{
	void __iomem *base = mon->base;
	bool ok = true;
	int i;

	for (i = 0; i < ARRAY_SIZE(regs->msel); i++)
		ok &= mt8377_emi_write(base + EMI_MSEL_REG(i), regs->msel[i]);
	for (i = 0; i < ARRAY_SIZE(regs->bmid); i++)
		ok &= mt8377_emi_write(base + EMI_BMID(i), regs->bmid[i]);
	ok &= mt8377_emi_write(base + EMI_BMEN1, regs->high);
	ok &= mt8377_emi_write(base + EMI_BMEN2, regs->ids);
	return ok ? 0 : -EIO;
}

static void mt8377_emi_restore(struct mt8377_pmu *mon)
{
	writel(mon->saved_bmen, mon->base + EMI_BMEN);
	if (mt8377_emi_write_filters(mon, &mon->emi->saved))
		dev_err_ratelimited(mon->dev, "failed to restore EMI filters\n");
}

/* Update only disabled hardware. The first selector shares the control word. */
static int mt8377_emi_program(struct mt8377_pmu *mon)
{
	struct mt8377_emi_regs regs = mon->emi->saved;
	u32 bmen, *word;
	int i;

	bmen = (mon->saved_bmen & ~BM_RW) | FIELD_PREP(BM_RW, FIELD_GET(EVENT_RW, mon->selector));
	for (i = 0; i < EMI_CHANNELS; i++) {
		struct mt8377_emi_channel *chan = &mon->emi->channels[i];
		u64 filter = chan->filter;
		u32 shift, value;

		if (!chan->users)
			continue;

		value = FIELD_GET(EVENT_MASTER, filter) | FIELD_GET(EVENT_TYPE, filter) << 8;
		word = i ? &regs.msel[(i - 1) / 2] : &bmen;
		shift = i % 2 ? 0 : 16;
		*word = (*word & ~(EMI_SELECT_MASK << shift)) | (value << shift);
		if (filter & EVENT_PRIORITY)
			regs.high |= BIT(i);
		if (!(filter & EVENT_FILTER_ID))
			continue;

		regs.ids |= BIT(i);
		shift = (i % 4) * 8;
		word = &regs.bmid[i / 4];
		*word = (*word & ~(0xffU << shift)) | (FIELD_GET(EVENT_AXI_ID, filter) << shift);
	}

	if (mt8377_emi_write_filters(mon, &regs))
		return -EIO;
	mon->bmen = bmen | BM_ENABLE;
	if (!mt8377_emi_write(mon->base + EMI_BMEN, mon->bmen)) {
		writel(mon->saved_bmen, mon->base + EMI_BMEN);
		return -EIO;
	}
	return 0;
}

static void mt8377_smi_clear(void __iomem *base)
{
	writel(1, base + SMI_CLEAR);
	writel(0, base + SMI_CLEAR);
}

static void mt8377_smi_enable(struct mt8377_pmu *mon)
{
	/* Clear the visible counters before enabling the selected port. */
	mt8377_smi_clear(mon->base);
	writel(mon->bmen, mon->base + SMI_ENA);
}

static void mt8377_monitor_restore(struct mt8377_pmu *mon)
{
	void __iomem *base = mon->base;

	if (mon->nr_ports) {
		writel(0, base + SMI_ENA);
		/* Do not leave a partial measurement under the restored selectors. */
		if (mon->running)
			mt8377_smi_clear(base);
		if (mon->type == MT8377_PMU_LARB)
			writel(mon->saved_msel, base + SMI_PORT);
		writel(mon->saved_con, base + SMI_CON);
		writel(mon->saved_msel2, base + SMI_TYPE);
		writel(mon->saved_bmen, base + SMI_ENA);
		readl(base + SMI_ENA);
	} else if (mon->type == MT8377_PMU_M4U) {
		writel(mon->saved_bmen, base + M4U_CTRL);
		readl(base + M4U_CTRL);
	} else {
		mt8377_emi_restore(mon);
	}

	mon->running = false;
}

static int mt8377_smi_start(struct mt8377_pmu *mon)
{
	void __iomem *base = mon->base;
	u32 con;
	u32 port = FIELD_GET(EVENT_PORT, mon->selector);
	u32 type = FIELD_GET(EVENT_RW, mon->selector) << 2 |
		   FIELD_GET(EVENT_DEST, mon->selector);

	mon->saved_bmen = readl(base + SMI_ENA);
	if (mon->saved_bmen & SMI_ENABLE)
		return -EBUSY;

	if (mon->type == MT8377_PMU_LARB)
		mon->saved_msel = readl(base + SMI_PORT);
	mon->saved_con = readl(base + SMI_CON);
	mon->saved_msel2 = readl(base + SMI_TYPE);
	mon->bmen = SMI_ENABLE | (mon->selector & EVENT_AXI ? SMI_AXI : 0);

	/* The starvation detector and cross-page controls are independent. */
	con = (mon->saved_con & ~SMI_MON_MODE) | FIELD_GET(EVENT_SMI_MODE, mon->selector);
	if (mon->type == MT8377_PMU_COMMON) {
		con = (con & ~SMI_AXI_BUS_SEL) | FIELD_PREP(SMI_AXI_BUS_SEL, port);
		type |= SMI_EMI_ONLY;
	}

	if (mon->type == MT8377_PMU_LARB)
		writel(port, base + SMI_PORT);
	writel(con, base + SMI_CON);
	writel(type, base + SMI_TYPE);
	if (readl(base + SMI_CON) != con ||
	    (mon->type == MT8377_PMU_LARB && readl(base + SMI_PORT) != port) ||
	    readl(base + SMI_TYPE) != type)
		goto restore;

	/* Establish the new measurement window after the selectors latch. */
	mt8377_smi_enable(mon);
	if (readl(base + SMI_ENA) == mon->bmen)
		return 0;

restore:
	mt8377_monitor_restore(mon);
	return -EIO;
}

static int mt8377_emi_start(struct mt8377_pmu *mon)
{
	struct mt8377_emi_regs *saved = &mon->emi->saved;
	void __iomem *base = mon->base;
	int ret, i;

	ret = mt8377_monitor_available(mon);
	if (ret)
		return ret;

	mon->saved_bmen = readl(base + EMI_BMEN);
	for (i = 0; i < ARRAY_SIZE(saved->msel); i++)
		saved->msel[i] = readl(base + EMI_MSEL_REG(i));
	for (i = 0; i < ARRAY_SIZE(saved->bmid); i++)
		saved->bmid[i] = readl(base + EMI_BMID(i));
	saved->high = readl(base + EMI_BMEN1);
	saved->ids = readl(base + EMI_BMEN2);
	ret = mt8377_emi_program(mon);
	if (ret)
		mt8377_emi_restore(mon);
	return ret;
}

static void mt8377_m4u_pmu_clear(struct mt8377_pmu *mon)
{
	writel(mon->saved_bmen | M4U_MON_CLEAR, mon->base + M4U_CTRL);
	writel(mon->saved_bmen, mon->base + M4U_CTRL);
}

static int mt8377_m4u_pmu_start(struct mt8377_pmu *mon)
{
	void __iomem *ctrl = mon->base + M4U_CTRL;

	mon->saved_bmen = readl(ctrl);
	if (mon->saved_bmen & (M4U_MON_ENABLE | M4U_MON_CLEAR))
		return -EBUSY;

	mt8377_m4u_pmu_clear(mon);
	mon->bmen = mon->saved_bmen | M4U_MON_ENABLE;
	writel(mon->bmen, ctrl);
	if (readl(ctrl) == mon->bmen)
		return 0;

	mt8377_monitor_restore(mon);
	return -EIO;
}

static ktime_t mt8377_monitor_interval(struct mt8377_pmu *mon)
{
	/*
	 * In weighted mode up to 31 data waits can accumulate per cycle.
	 * At 260 MHz a 32-bit counter can then saturate in 533 ms.
	 */
	if (mon->nr_ports && (mon->selector & EVENT_WEIGHTED))
		return ms_to_ktime(250);
	return ns_to_ktime(NSEC_PER_SEC);
}

static int mt8377_monitor_start(struct mt8377_pmu *mon)
{
	int ret;

	if (mon->type == MT8377_PMU_M4U)
		ret = mt8377_m4u_pmu_start(mon);
	else if (mon->nr_ports)
		ret = mt8377_smi_start(mon);
	else
		ret = mt8377_emi_start(mon);
	if (ret)
		return ret;

	mon->running = true;
	hrtimer_start(&mon->timer, mt8377_monitor_interval(mon), HRTIMER_MODE_REL);
	return 0;
}

static u32 mt8377_read_raw(struct mt8377_pmu *mon, unsigned int id)
{
	u32 raw;

	static_assert(ARRAY_SIZE(mt8377_events) + DRAMC_EVENTS == EMI_EVENT_BANDWIDTH);
	if (mon->nr_ports) {
		raw = readl(mon->base + SMI_ACTIVE + 4 * id);
		if (id == SMI_PHASE_MAX)
			return raw & GENMASK(19, 0);
		/* In-flight commands at stop can affect later outstanding counts. */
		if (id == SMI_OUTSTANDING_MAX)
			return raw & GENMASK(4, 0);
		return raw;
	}

	if (mon->type == MT8377_PMU_M4U)
		return readl(mon->base + M4U_ACC_CNT + 4 * id);

	if (id >= EMI_EVENT_TYPE)
		return readl(mon->base + EMI_TTYPE(id - EMI_EVENT_TYPE));
	if (id == EMI_EVENT_OVERHEAD)
		return readl(mon->base + EMI_BSCT);
	if (id == EMI_EVENT_BANDWIDTH)
		return readl(mon->base + EMI_BACT);

	/* The DRAMC bank follows the EMI monitor's enable, pause and clear. */
	if (id >= ARRAY_SIZE(mt8377_events))
		return readl(mon->dram + DRAMC_R2R_PAGE_HIT +
			     4 * (id - ARRAY_SIZE(mt8377_events)));

	return readl(mon->base + mt8377_events[id].offset);
}

static u64 mt8377_read_counter(struct mt8377_pmu *mon, unsigned int id)
{
	u64 value = mt8377_read_raw(mon, id);

	if (mon->type == MT8377_PMU_EMI && id < ARRAY_SIZE(mt8377_events))
		value <<= mt8377_events[id].shift;
	return value;
}

/* A clear affects the whole bank. Fold every event into its software total. */
static void mt8377_monitor_snapshot(struct mt8377_pmu *mon)
{
	int i;

	if (mon->nr_ports) {
		writel(0, mon->base + SMI_ENA);
		for (i = 0; i < SMI_EVENTS; i++) {
			u64 value;

			if (i >= SMI_PHASE_MAX && !(mon->peak_mask & BIT(i)))
				continue;
			value = mt8377_read_counter(mon, i);
			if (i >= SMI_PHASE_MAX) {
				if (value > mon->total[i])
					mon->total[i] = value;
				continue;
			}
			if (value == U32_MAX)
				dev_warn_ratelimited(mon->dev, "SMI counter %u saturated\n", i);
			mon->total[i] += value;
		}
		return;
	}

	if (mon->type == MT8377_PMU_M4U) {
		writel(mon->saved_bmen, mon->base + M4U_CTRL);
		for (i = 0; i < M4U_EVENTS; i++) {
			u32 value = mt8377_read_counter(mon, i);

			if (value == U32_MAX)
				dev_warn_ratelimited(mon->dev, "M4U counter %d saturated\n", i);
			mon->total[i] += value;
		}
		mt8377_m4u_pmu_clear(mon);
		return;
	}

	writel(mon->bmen | BM_PAUSE, mon->base + EMI_BMEN);
	if (readl(mon->base + EMI_BMEN) & BM_OVERRUN)
		dev_warn_ratelimited(mon->dev, "EMI counter saturated, counts are lower bounds\n");
	for (i = 0; i < ARRAY_SIZE(mon->total); i++)
		mon->total[i] += mt8377_read_counter(mon, i);

	writel(mon->bmen & ~BM_ENABLE, mon->base + EMI_BMEN);
	readl(mon->base + EMI_BMEN);
}

/*
 * Stopping an active monitor loses transactions until it restarts.
 * Sample the additive counters without disturbing an ordinary window.
 * Use raw units here. EMI counts 64-bit words, not bytes, and clears
 * the DRAM counters at the same time. Leave at least half the range
 * for another interval. SMI byte counts at 8 bytes per 260 MHz cycle
 * and weighted waits can consume nearly half the range in one interval,
 * so reserve three quarters for those and for the M4U counters.
 */
static bool mt8377_monitor_needs_clear(struct mt8377_pmu *mon)
{
	u32 limit = BIT(31);
	int i, count;

	if (mon->type == MT8377_PMU_EMI) {
		if (readl(mon->base + EMI_BMEN) & BM_OVERRUN)
			return true;
		count = EMI_EVENTS;
	} else if (mon->nr_ports) {
		count = SMI_PHASE_MAX;
		if (mon->selector & EVENT_WEIGHTED)
			limit = BIT(30);
	} else {
		count = M4U_EVENTS;
		limit = BIT(30);
	}

	for (i = 0; i < count; i++) {
		u32 threshold = mon->nr_ports && i == SMI_BYTES ? BIT(30) : limit;

		if (mt8377_read_raw(mon, i) >= threshold)
			return true;
	}
	return false;
}

static enum hrtimer_restart mt8377_pmu_timer(struct hrtimer *timer)
{
	struct mt8377_pmu *mon = container_of(timer, struct mt8377_pmu, timer);

	guard(raw_spinlock_irqsave)(&mon->lock);
	if (!mon->running)
		return HRTIMER_NORESTART;

	if (!mt8377_monitor_needs_clear(mon))
		goto rearm;

	/* The 32-bit bus counters saturate instead of wrapping. */
	mt8377_monitor_snapshot(mon);
	if (mon->type == MT8377_PMU_M4U)
		writel(mon->bmen, mon->base + M4U_CTRL);
	else if (mon->nr_ports)
		mt8377_smi_enable(mon);
	else
		writel(mon->bmen, mon->base + EMI_BMEN);
rearm:
	hrtimer_forward_now(timer, mt8377_monitor_interval(mon));
	return HRTIMER_RESTART;
}

static void mt8377_event_destroy(struct perf_event *event)
{
	pm_runtime_put(to_mt8377_pmu(event)->dev);
}

/* Maxima cannot be subtracted from a per-reader baseline. */
static u32 mt8377_peak_bit(struct mt8377_pmu *mon, u64 config)
{
	u32 id = FIELD_GET(EVENT_ID, config);

	if (mon->nr_ports && id >= SMI_PHASE_MAX && id < SMI_EVENTS)
		return BIT(id);
	return 0;
}

static bool mt8377_same_filter(struct perf_event *a, struct perf_event *b)
{
	u64 x = a->attr.config, y = b->attr.config;

	if (a->pmu != b->pmu || to_mt8377_pmu(a)->type == MT8377_PMU_M4U)
		return true;
	if (to_mt8377_pmu(a)->nr_ports) {
		if (a != b && x == y && mt8377_peak_bit(to_mt8377_pmu(a), x))
			return false;
		return !((x ^ y) & EVENT_FILTER);
	}
	if ((x ^ y) & EVENT_RW)
		return false;

	return mt8377_emi_channel(x) != mt8377_emi_channel(y) ||
	       mt8377_emi_filter(x) == mt8377_emi_filter(y);
}

static bool mt8377_smi_event_valid(struct mt8377_pmu *mon, u64 config)
{
	u32 ports = mon->nr_ports;

	if (config & ~(EVENT_ID | EVENT_FILTER) ||
	    FIELD_GET(EVENT_ID, config) >= SMI_EVENTS ||
	    FIELD_GET(EVENT_RW, config) == 3 || FIELD_GET(EVENT_DEST, config) == 2 ||
	    ((config & EVENT_IDLE_SEL) && (config & EVENT_IDLE_LIMIT)))
		return false;

	/* The common monitor only supports one AXI direction at a time. */
	if (mon->type == MT8377_PMU_COMMON &&
	    ((config & (EVENT_AXI | EVENT_DEST)) || !(config & EVENT_RW)))
		return false;

	/*
	 * On MM1, PORT selects a local GMC input. LARB1 AXI counts
	 * translated display reads independently of PORT and misses
	 * bypassed reads. Require the default field for MM1 AXI.
	 * LARB3 has separate AXI master ports.
	 */
	if (config & EVENT_AXI) {
		if (!(config & EVENT_RW))
			return false;
		ports = mon->nr_axi_ports;
	}
	return FIELD_GET(EVENT_PORT, config) < ports;
}

static int mt8377_event_init(struct perf_event *event)
{
	struct perf_event_attr *attr = &event->attr;
	struct mt8377_pmu *mon = to_mt8377_pmu(event);
	struct perf_event *sibling;
	u64 config = attr->config;
	int ret;

	if (attr->type != event->pmu->type)
		return -ENOENT;
	if (event->cpu < 0 || is_sampling_event(event) ||
	    (event->attach_state & PERF_ATTACH_TASK))
		return -EOPNOTSUPP;
	if (attr->config1 || attr->config2)
		return -EINVAL;
	if (mon->type == MT8377_PMU_M4U) {
		if (config >= M4U_EVENTS)
			return -EINVAL;
		event->hw.idx = config;
	} else if (mon->emi) {
		ret = mt8377_emi_index(config);
		if (ret < 0)
			return ret;
		event->hw.idx = ret;
	} else {
		if (!mt8377_smi_event_valid(mon, config))
			return -EINVAL;
		event->hw.idx = FIELD_GET(EVENT_ID, config);
	}

	if (!mt8377_same_filter(event, event->group_leader))
		return -EINVAL;
	for_each_sibling_event(sibling, event->group_leader)
		if (!mt8377_same_filter(event, sibling))
			return -EINVAL;

	if (mon->emi)
		return 0;

	/* perf schedules events under a raw lock. Power the bank at open. */
	ret = pm_runtime_resume_and_get(mon->dev);
	if (ret < 0)
		return ret;
	event->destroy = mt8377_event_destroy;
	return 0;
}

static u64 mt8377_counter_value(struct mt8377_pmu *mon, unsigned int id)
{
	return mon->total[id] + (mon->running ? mt8377_read_counter(mon, id) : 0);
}

static u64 mt8377_event_value(struct perf_event *event)
{
	return mt8377_counter_value(to_mt8377_pmu(event), event->hw.idx);
}

/*
 * Start a fresh interval for one peak register. The hardware clear is
 * bank-wide, so retain every sibling's total or maximum. Folding at read
 * also lets PERF_EVENT_IOC_RESET discard the preceding maximum.
 */
static void mt8377_smi_peak(struct perf_event *event, bool start)
{
	struct mt8377_pmu *mon = to_mt8377_pmu(event);
	u64 *peak = &mon->total[event->hw.idx];

	if (mon->running) {
		mt8377_monitor_snapshot(mon);
		mt8377_smi_enable(mon);
	}
	if (!start && *peak > local64_read(&event->count))
		local64_set(&event->count, *peak);
	*peak = 0;
}

static void mt8377_event_update(struct perf_event *event)
{
	u64 now, prev;

	if (mt8377_peak_bit(to_mt8377_pmu(event), event->attr.config)) {
		mt8377_smi_peak(event, false);
		return;
	}
	now = mt8377_event_value(event);
	prev = local64_xchg(&event->hw.prev_count, now);
	local64_add(now - prev, &event->count);
}

static void mt8377_event_read(struct perf_event *event)
{
	struct mt8377_pmu *mon = to_mt8377_pmu(event);

	guard(raw_spinlock_irqsave)(&mon->lock);
	if (!(event->hw.state & PERF_HES_STOPPED))
		mt8377_event_update(event);
}

static void mt8377_event_start(struct perf_event *event, int flags)
{
	struct mt8377_pmu *mon = to_mt8377_pmu(event);

	guard(raw_spinlock_irqsave)(&mon->lock);
	if (mt8377_peak_bit(mon, event->attr.config))
		mt8377_smi_peak(event, true);
	else
		local64_set(&event->hw.prev_count, mt8377_event_value(event));
	event->hw.state = 0;
}

static void mt8377_event_stop(struct perf_event *event, int flags)
{
	struct mt8377_pmu *mon = to_mt8377_pmu(event);

	guard(raw_spinlock_irqsave)(&mon->lock);
	if (!(event->hw.state & PERF_HES_STOPPED)) {
		mt8377_event_update(event);
		event->hw.state = PERF_HES_STOPPED | PERF_HES_UPTODATE;
	}
}

/* Add a new filter without dropping the other users' accumulated counts. */
static int mt8377_monitor_get(struct mt8377_pmu *mon, u64 config)
{
	struct mt8377_emi_channel *chan = NULL;
	u32 selector = config & (mon->nr_ports ? EVENT_FILTER : EVENT_RW);
	u32 peak = mt8377_peak_bit(mon, config);
	int index = mon->emi ? mt8377_emi_channel(config) : -1;
	int ret = 0;

	guard(raw_spinlock_irqsave)(&mon->lock);
	if (mon->suspended || (mon->peak_mask & peak) ||
	    (mon->users && (!mon->running || mon->selector != selector)))
		return -EAGAIN;

	if (index >= 0) {
		u64 filter = mt8377_emi_filter(config);

		chan = &mon->emi->channels[index];
		if (chan->users && chan->filter != filter)
			return -EAGAIN;
		chan->filter = filter;
		chan->users++;
	}

	if (!mon->users) {
		mon->selector = selector;
		ret = mt8377_monitor_start(mon);
	} else if (chan && chan->users == 1) {
		mt8377_monitor_snapshot(mon);
		ret = mt8377_emi_program(mon);
	}
	if (ret) {
		if (chan)
			chan->users--;
		if (mon->users && mt8377_emi_program(mon))
			mt8377_monitor_restore(mon);
		return ret;
	}

	mon->peak_mask |= peak;
	mon->users++;
	return 0;
}

static void mt8377_monitor_put(struct mt8377_pmu *mon, u64 config)
{
	int index = mon->emi ? mt8377_emi_channel(config) : -1;
	bool unused = false;

	guard(raw_spinlock_irqsave)(&mon->lock);
	if (index >= 0)
		unused = !--mon->emi->channels[index].users;
	mon->peak_mask &= ~mt8377_peak_bit(mon, config);
	mon->users--;
	if (!mon->running)
		return;
	if (!mon->users) {
		hrtimer_try_to_cancel(&mon->timer);
		mt8377_monitor_restore(mon);
	} else if (unused) {
		mt8377_monitor_snapshot(mon);
		if (mt8377_emi_program(mon))
			mt8377_monitor_restore(mon);
	}
}

static int mt8377_event_add(struct perf_event *event, int flags)
{
	int ret;

	ret = mt8377_monitor_get(to_mt8377_pmu(event), event->attr.config);
	if (ret)
		return ret;
	event->hw.state = PERF_HES_STOPPED | PERF_HES_UPTODATE;
	if (flags & PERF_EF_START)
		mt8377_event_start(event, flags);

	return 0;
}

static void mt8377_event_del(struct perf_event *event, int flags)
{
	mt8377_event_stop(event, flags);
	mt8377_monitor_put(to_mt8377_pmu(event), event->attr.config);
}

static int mt8377_bw_enable(struct devfreq_event_dev *edev)
{
	return mt8377_monitor_get(devfreq_event_get_drvdata(edev), 0);
}

static int mt8377_bw_disable(struct devfreq_event_dev *edev)
{
	mt8377_monitor_put(devfreq_event_get_drvdata(edev), 0);
	return 0;
}

static int mt8377_bw_set(struct devfreq_event_dev *edev)
{
	struct mt8377_pmu *mon = devfreq_event_get_drvdata(edev);

	guard(raw_spinlock_irqsave)(&mon->lock);
	if (!mon->running)
		return -EAGAIN;
	mon->sample_bytes = mt8377_counter_value(mon, 2);
	mon->sample_ns = ktime_get_ns();
	return 0;
}

static int mt8377_bw_get(struct devfreq_event_dev *edev, struct devfreq_event_data *data)
{
	struct mt8377_pmu *mon = devfreq_event_get_drvdata(edev);
	u64 elapsed, bytes, capacity;

	scoped_guard(raw_spinlock_irqsave, &mon->lock) {
		if (!mon->running)
			return -EAGAIN;
		bytes = mt8377_counter_value(mon, 2) - mon->sample_bytes;
		elapsed = ktime_get_ns() - mon->sample_ns;
	}

	/*
	 * A running monitor excludes DFS. Sample the actual CK rate outside
	 * the spinlock. The bus can be gated, so use elapsed wall time.
	 */
	capacity = (u64)clk_get_rate(mon->dram_clk) * EMI_BYTES_PER_CYCLE;
	if (!capacity)
		return -EIO;
	capacity = mul_u64_u64_div_u64(elapsed, capacity, NSEC_PER_SEC);
	bytes = min(bytes, capacity);
	while (capacity > ULONG_MAX) {
		capacity >>= 1;
		bytes >>= 1;
	}
	data->load_count = bytes;
	data->total_count = capacity;
	return 0;
}

static const struct devfreq_event_ops mt8377_bw_ops = {
	.enable = mt8377_bw_enable,
	.disable = mt8377_bw_disable,
	.set_event = mt8377_bw_set,
	.get_event = mt8377_bw_get,
};

void mt8377_pmu_suspend(struct mt8377_pmu *mon)
{
	if (!mon)
		return;
	guard(raw_spinlock_irqsave)(&mon->lock);
	mon->suspended = true;
	if (mon->running) {
		hrtimer_try_to_cancel(&mon->timer);
		mt8377_monitor_snapshot(mon);
		mt8377_monitor_restore(mon);
	}
}
EXPORT_SYMBOL_GPL(mt8377_pmu_suspend);

int mt8377_pmu_resume(struct mt8377_pmu *mon)
{
	if (!mon)
		return 0;
	guard(raw_spinlock_irqsave)(&mon->lock);
	mon->suspended = false;
	return mon->users ? mt8377_monitor_start(mon) : 0;
}
EXPORT_SYMBOL_GPL(mt8377_pmu_resume);

/*
 * During a debug suspend, sample the coupled EMI and DRAMC banks
 * between noirq callbacks. Compare traffic on the three AP paths with
 * the complete interval. The first selector shares the control word,
 * so no other filter register or perf count needs to change. No timer
 * can extend the physical counters during sleep. Report overflow too.
 */
void mt8377_emi_pmu_sleep(struct mt8377_pmu *mon, bool entering)
{
	void __iomem *ctrl;
	u32 active, status;

	if (!mon || !mon->emi)
		return;

	guard(raw_spinlock_irqsave)(&mon->lock);
	ctrl = mon->base + EMI_BMEN;
	active = (mon->saved_bmen & ~(BM_MASTER | BM_RW)) | BM_ENABLE |
		 FIELD_PREP(BM_MASTER, EMI_MST_CPU | EMI_MST_PERI | EMI_MST_MM);
	if (entering) {
		if (!pm_debug_messages_on || !mon->suspended || !mon->users ||
		    mon->running || mt8377_monitor_available(mon) ||
		    readl(ctrl) != mon->saved_bmen)
			return;

		mon->emi->sleep_sample = mt8377_emi_write(ctrl, active);
		return;
	}

	if (!mon->emi->sleep_sample)
		return;

	mon->emi->sleep_sample = false;
	if ((readl(ctrl) & ~BM_OVERRUN) != active) {
		pm_pr_dbg("mt8377: EMI monitor state changed in sleep\n");
		return;
	}
	writel(active | BM_PAUSE, ctrl);
	status = readl(ctrl);
	pm_pr_dbg("mt8377: sleep EMI ctrl=%x cycles=%u transactions=%u words=%u idle=%u refclk=%u refresh=%u ap_tx=%u ap_words=%u\n",
		  status, readl(mon->base + EMI_BCNT), readl(mon->base + EMI_TACT),
		  readl(mon->base + EMI_WACT), readl(mon->dram + DRAMC_IDLE),
		  readl(mon->dram + DRAMC_REFCLK), readl(mon->dram + DRAMC_REFRESH),
		  readl(mon->base + EMI_TSCT), readl(mon->base + EMI_WSCT));
	if (!mt8377_emi_write(ctrl, mon->saved_bmen))
		dev_err_ratelimited(mon->dev, "failed to stop EMI sleep sample\n");
}

PMU_FORMAT_ATTR(event, "config:0-7");
PMU_FORMAT_ATTR(port, "config:8-14");
PMU_FORMAT_ATTR(rw, "config:16-17");
PMU_FORMAT_ATTR(dest, "config:18-19");
PMU_FORMAT_ATTR(axi, "config:20");
PMU_FORMAT_ATTR(idle_sel, "config:21");
PMU_FORMAT_ATTR(idle_limit, "config:22-24");
PMU_FORMAT_ATTR(weighted, "config:25");
PMU_FORMAT_ATTR(max_data, "config:26");

static struct attribute *larb_format_attrs[] = {
	&format_attr_event.attr,
	&format_attr_port.attr,
	&format_attr_rw.attr,
	&format_attr_idle_sel.attr,
	&format_attr_idle_limit.attr,
	&format_attr_weighted.attr,
	&format_attr_max_data.attr,
	&format_attr_dest.attr,
	&format_attr_axi.attr,
	NULL,
};

static const struct attribute_group larb_format_group = {
	.name = "format",
	.attrs = larb_format_attrs,
};

PMU_FORMAT_ATTR(master, "config:8-14");
PMU_FORMAT_ATTR(len, "config:24-27");
PMU_FORMAT_ATTR(size, "config:28-30");
PMU_FORMAT_ATTR(incr, "config:31");
PMU_FORMAT_ATTR(axi_id, "config:32-39");
PMU_FORMAT_ATTR(filter_id, "config:40");
PMU_FORMAT_ATTR(high, "config:41");
PMU_FORMAT_ATTR(channel, "config:42-46");

static struct attribute *mt8377_format_attrs[] = {
	&format_attr_master.attr,
	&format_attr_rw.attr,
	&format_attr_len.attr,
	&format_attr_size.attr,
	&format_attr_incr.attr,
	&format_attr_axi_id.attr,
	&format_attr_filter_id.attr,
	&format_attr_high.attr,
	&format_attr_channel.attr,
	&format_attr_event.attr,
	NULL,
};

static const struct attribute_group mt8377_format_group = {
	.name = "format",
	.attrs = mt8377_format_attrs,
};

#define EMI_EVENT(name, id) PMU_EVENT_ATTR_STRING(name, emi_##name, "event=" #id)

EMI_EVENT(cycles, 0);
EMI_EVENT(transactions, 1);
EMI_EVENT(bytes, 2);
EMI_EVENT(cpu_bytes, 3);
EMI_EVENT(peripheral_bytes, 4);
EMI_EVENT(multimedia_bytes, 5);
EMI_EVENT(modem_bytes, 6);
EMI_EVENT(cpu_transactions, 7);
EMI_EVENT(peripheral_transactions, 8);
EMI_EVENT(multimedia_transactions, 9);
EMI_EVENT(dram_r2r_page_hit, 10);
EMI_EVENT(dram_r2r_page_miss, 11);
EMI_EVENT(dram_r2r_interbank, 12);
EMI_EVENT(dram_r2w_page_hit, 13);
EMI_EVENT(dram_r2w_page_miss, 14);
EMI_EVENT(dram_r2w_interbank, 15);
EMI_EVENT(dram_w2r_page_hit, 16);
EMI_EVENT(dram_w2r_page_miss, 17);
EMI_EVENT(dram_w2r_interbank, 18);
EMI_EVENT(dram_w2w_page_hit, 19);
EMI_EVENT(dram_w2w_page_miss, 20);
EMI_EVENT(dram_w2w_interbank, 21);
EMI_EVENT(dram_idle_cycles, 22);
EMI_EVENT(dram_26m_cycles, 23);
EMI_EVENT(dram_refresh, 24);
EMI_EVENT(bandwidth_words, 25);
EMI_EVENT(overhead_words, 26);
EMI_EVENT(transaction_type, 27);
EMI_EVENT(master_bytes, 28);
EMI_EVENT(master_transactions, 29);

static struct attribute *mt8377_event_attrs[] = {
	&emi_cycles.attr.attr,
	&emi_transactions.attr.attr,
	&emi_bytes.attr.attr,
	&emi_cpu_bytes.attr.attr,
	&emi_peripheral_bytes.attr.attr,
	&emi_multimedia_bytes.attr.attr,
	&emi_modem_bytes.attr.attr,
	&emi_cpu_transactions.attr.attr,
	&emi_peripheral_transactions.attr.attr,
	&emi_multimedia_transactions.attr.attr,
	&emi_dram_r2r_page_hit.attr.attr,
	&emi_dram_r2r_page_miss.attr.attr,
	&emi_dram_r2r_interbank.attr.attr,
	&emi_dram_r2w_page_hit.attr.attr,
	&emi_dram_r2w_page_miss.attr.attr,
	&emi_dram_r2w_interbank.attr.attr,
	&emi_dram_w2r_page_hit.attr.attr,
	&emi_dram_w2r_page_miss.attr.attr,
	&emi_dram_w2r_interbank.attr.attr,
	&emi_dram_w2w_page_hit.attr.attr,
	&emi_dram_w2w_page_miss.attr.attr,
	&emi_dram_w2w_interbank.attr.attr,
	&emi_dram_idle_cycles.attr.attr,
	&emi_dram_26m_cycles.attr.attr,
	&emi_dram_refresh.attr.attr,
	&emi_bandwidth_words.attr.attr,
	&emi_overhead_words.attr.attr,
	&emi_transaction_type.attr.attr,
	&emi_master_bytes.attr.attr,
	&emi_master_transactions.attr.attr,
	NULL,
};

static const struct attribute_group mt8377_event_group = {
	.name = "events",
	.attrs = mt8377_event_attrs,
};

static const struct attribute_group *mt8377_pmu_groups[] = {
	&mt8377_format_group,
	&mt8377_event_group,
	NULL,
};

static ssize_t mt8377_smi_event_show(struct device *dev, struct device_attribute *attr,
				     char *buf)
{
	struct perf_pmu_events_attr *event = container_of(attr, struct perf_pmu_events_attr, attr);
	struct pmu *pmu = dev_get_drvdata(dev);
	struct mt8377_pmu *mon = container_of(pmu, struct mt8377_pmu, pmu);

	/* The common AXI monitor cannot measure both directions at once. */
	return sysfs_emit(buf, "event=%llu%s\n", event->id,
			  mon->type == MT8377_PMU_COMMON ? ",rw=?" : "");
}

PMU_EVENT_ATTR(cycles, larb_cycles, 0, mt8377_smi_event_show);
PMU_EVENT_ATTR(transactions, larb_transactions, 1, mt8377_smi_event_show);
PMU_EVENT_ATTR(idle_cycles, larb_idle_cycles, 2, mt8377_smi_event_show);
PMU_EVENT_ATTR(beats, larb_beats, 3, mt8377_smi_event_show);
PMU_EVENT_ATTR(bytes, larb_bytes, 4, mt8377_smi_event_show);
PMU_EVENT_ATTR(command_cycles, larb_command, 5, mt8377_smi_event_show);
PMU_EVENT_ATTR(data_cycles, larb_data, 6, mt8377_smi_event_show);
PMU_EVENT_ATTR(max_phase_cycles, larb_phase_max, 7, mt8377_smi_event_show);
PMU_EVENT_ATTR(max_outstanding, larb_outstanding_max, 8, mt8377_smi_event_show);

static struct attribute *larb_event_attrs[] = {
	&larb_cycles.attr.attr,
	&larb_transactions.attr.attr,
	&larb_idle_cycles.attr.attr,
	&larb_beats.attr.attr,
	&larb_bytes.attr.attr,
	&larb_command.attr.attr,
	&larb_data.attr.attr,
	&larb_phase_max.attr.attr,
	&larb_outstanding_max.attr.attr,
	NULL,
};

static const struct attribute_group larb_event_group = {
	.name = "events",
	.attrs = larb_event_attrs,
};

static struct attribute *common_format_attrs[] = {
	&format_attr_event.attr,
	&format_attr_port.attr,
	&format_attr_rw.attr,
	&format_attr_idle_sel.attr,
	&format_attr_idle_limit.attr,
	&format_attr_weighted.attr,
	&format_attr_max_data.attr,
	NULL,
};

static const struct attribute_group common_format_group = {
	.name = "format",
	.attrs = common_format_attrs,
};

static const struct attribute_group *common_groups[] = {
	&common_format_group,
	&larb_event_group,
	NULL,
};

static const struct attribute_group *larb_groups[] = {
	&larb_format_group,
	&larb_event_group,
	NULL,
};

PMU_EVENT_ATTR_STRING(transactions, m4u_transactions, "event=0");
PMU_EVENT_ATTR_STRING(main_tlb_misses, m4u_main_misses, "event=1");
PMU_EVENT_ATTR_STRING(prefetch_tlb_misses, m4u_prefetch_misses, "event=2");
PMU_EVENT_ATTR_STRING(prefetches, m4u_prefetches, "event=3");

static struct attribute *m4u_event_attrs[] = {
	&m4u_transactions.attr.attr,
	&m4u_main_misses.attr.attr,
	&m4u_prefetch_misses.attr.attr,
	&m4u_prefetches.attr.attr,
	NULL,
};

static const struct attribute_group m4u_event_group = {
	.name = "events",
	.attrs = m4u_event_attrs,
};

static struct attribute *m4u_format_attrs[] = {
	&format_attr_event.attr,
	NULL,
};

static const struct attribute_group m4u_format_group = {
	.name = "format",
	.attrs = m4u_format_attrs,
};

static const struct attribute_group *m4u_groups[] = {
	&m4u_format_group,
	&m4u_event_group,
	NULL,
};

static struct mt8377_pmu *mt8377_pmu_register(struct device *dev, void __iomem *base,
					       void __iomem *dram, const char *name,
					       u8 nr_ports, u8 nr_axi_ports,
					       enum mt8377_pmu_type type)
{
	static const struct attribute_group ** const groups[] = {
		[MT8377_PMU_EMI] = mt8377_pmu_groups,
		[MT8377_PMU_COMMON] = common_groups,
		[MT8377_PMU_LARB] = larb_groups,
		[MT8377_PMU_M4U] = m4u_groups,
	};
	struct mt8377_pmu *mon;
	int ret;

	mon = devm_kzalloc(dev, sizeof(*mon), GFP_KERNEL);
	if (!mon)
		return ERR_PTR(-ENOMEM);

	if (type == MT8377_PMU_EMI) {
		mon->emi = devm_kzalloc(dev, sizeof(*mon->emi), GFP_KERNEL);
		if (!mon->emi)
			return ERR_PTR(-ENOMEM);
	}

	mon->type = type;
	mon->nr_ports = nr_ports;
	mon->nr_axi_ports = nr_axi_ports;
	mon->dev = dev;
	mon->base = base;
	mon->dram = dram;
	raw_spin_lock_init(&mon->lock);
	hrtimer_setup(&mon->timer, mt8377_pmu_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	mon->pmu = (struct pmu) {
		.module = THIS_MODULE,
		.scope = PERF_PMU_SCOPE_SYS_WIDE,
		.task_ctx_nr = perf_invalid_context,
		.capabilities = PERF_PMU_CAP_NO_EXCLUDE | PERF_PMU_CAP_NO_INTERRUPT,
		.attr_groups = groups[type],
		.event_init = mt8377_event_init,
		.add = mt8377_event_add,
		.del = mt8377_event_del,
		.start = mt8377_event_start,
		.stop = mt8377_event_stop,
		.read = mt8377_event_read,
	};

	ret = perf_pmu_register(&mon->pmu, name, -1);
	return ret ? ERR_PTR(ret) : mon;
}

struct mt8377_pmu *mt8377_emi_pmu_register(struct device *dev, void __iomem *base,
					   void __iomem *dram, struct clk *clk)
{
	struct devfreq_event_dev *edev;
	struct mt8377_pmu *mon;

	if (!dram || !clk)
		return ERR_PTR(-ENODEV);

	mon = mt8377_pmu_register(dev, base, dram, "mt8377_emi", 0, 0, MT8377_PMU_EMI);
	if (IS_ERR(mon) || !IS_ENABLED(CONFIG_PM_DEVFREQ_EVENT))
		return mon;

	mon->dram_clk = clk;
	mon->desc.name = dev_name(dev);
	mon->desc.driver_data = mon;
	mon->desc.ops = &mt8377_bw_ops;
	edev = devm_devfreq_event_add_edev(dev, &mon->desc);
	if (IS_ERR(edev))
		dev_warn(dev, "cannot register devfreq counter: %pe\n", edev);
	return mon;
}

static const struct {
	u8 local, axi;
} mt8377_larb_ports[] = {
	{ 27, 1 }, { 31, 1 }, { 9, 1 }, { 4, 4 },
};

struct mt8377_pmu *mt8377_larb_pmu_register(struct device *dev, void __iomem *base, u32 id)
{
	const char *name;

	if (id >= ARRAY_SIZE(mt8377_larb_ports))
		return ERR_PTR(-EINVAL);

	name = devm_kasprintf(dev, GFP_KERNEL, "mt8377_larb%u", id);
	if (!name)
		return ERR_PTR(-ENOMEM);
	return mt8377_pmu_register(dev, base + SMI_LARB_MON, NULL, name,
				   mt8377_larb_ports[id].local, mt8377_larb_ports[id].axi,
				   MT8377_PMU_LARB);
}
EXPORT_SYMBOL_GPL(mt8377_larb_pmu_register);

struct mt8377_pmu *mt8377_common_pmu_register(struct device *dev, void __iomem *base)
{
	/* Selector 0 is the output, 1..4 are the LARB0..3 inputs. */
	return mt8377_pmu_register(dev, base + SMI_COMMON_MON, NULL, "mt8377_smi", 5, 0,
				   MT8377_PMU_COMMON);
}
EXPORT_SYMBOL_GPL(mt8377_common_pmu_register);

struct mt8377_pmu *mt8377_m4u_pmu_register(struct device *dev, void __iomem *base, u32 id)
{
	const char *name;

	name = devm_kasprintf(dev, GFP_KERNEL, "mt8377_m4u%u", id);
	if (!name)
		return ERR_PTR(-ENOMEM);
	return mt8377_pmu_register(dev, base, NULL, name, 0, 0, MT8377_PMU_M4U);
}

void mt8377_pmu_unregister(struct mt8377_pmu *mon)
{
	if (!mon)
		return;
	perf_pmu_unregister(&mon->pmu);
	hrtimer_cancel(&mon->timer);
}
EXPORT_SYMBOL_GPL(mt8377_pmu_unregister);

#ifdef CONFIG_MTK_MT8377_BUS_PMU_KUNIT_TEST
#include "mt8377-bus-test.c"
#endif
