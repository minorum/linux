// SPDX-License-Identifier: GPL-2.0-only
/* Included by mt8377-bus.c. Only access private, word-aligned register images. */
#include <kunit/test.h>
#include <linux/sizes.h>

static int mt8377_bus_test_init(struct kunit *test)
{
	struct mt8377_pmu *mon;

	mon = kunit_kzalloc(test, sizeof(*mon), GFP_KERNEL);
	if (!mon)
		return -ENOMEM;
	mon->base = (__force void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	mon->dram = (__force void __iomem *)kunit_kzalloc(test, SZ_1K, GFP_KERNEL);
	if (!mon->base || !mon->dram)
		return -ENOMEM;
	test->priv = mon;
	return 0;
}

static void mt8377_smi_ports(struct kunit *test)
{
	struct mt8377_pmu *mon = test->priv;
	unsigned int i, j;
	u64 read = FIELD_PREP(EVENT_RW, 1);

	mon->type = MT8377_PMU_LARB;
	for (i = 0; i < ARRAY_SIZE(mt8377_larb_ports); i++) {
		mon->nr_ports = mt8377_larb_ports[i].local;
		mon->nr_axi_ports = mt8377_larb_ports[i].axi;
		for (j = 0; j <= FIELD_MAX(EVENT_PORT); j++) {
			u64 local = FIELD_PREP(EVENT_PORT, j) | SMI_BYTES;
			u64 axi = local | EVENT_AXI;

			KUNIT_EXPECT_EQ(test, mt8377_smi_event_valid(mon, local),
					j < mon->nr_ports);
			KUNIT_EXPECT_FALSE(test, mt8377_smi_event_valid(mon, axi));
			KUNIT_EXPECT_EQ(test, mt8377_smi_event_valid(mon, axi | read),
					j == 0 || (i == 3 && j < 4));
		}
	}
	mon->type = MT8377_PMU_COMMON;
	mon->nr_ports = 5;
	mon->nr_axi_ports = 0;
	for (i = 0; i < SMI_EVENTS; i++) {
		KUNIT_EXPECT_FALSE(test, mt8377_smi_event_valid(mon, i));
		KUNIT_EXPECT_TRUE(test, mt8377_smi_event_valid(mon, i | read));
		KUNIT_EXPECT_TRUE(test, mt8377_smi_event_valid(mon, i | FIELD_PREP(EVENT_RW, 2)));
		KUNIT_EXPECT_FALSE(test, mt8377_smi_event_valid(mon, i | EVENT_RW));
	}
	KUNIT_EXPECT_FALSE(test, mt8377_smi_event_valid(mon, SMI_EVENTS | read));
	KUNIT_EXPECT_FALSE(test, mt8377_smi_event_valid(mon, read | EVENT_AXI));
	KUNIT_EXPECT_FALSE(test, mt8377_smi_event_valid(mon, read | EVENT_DEST));
	KUNIT_EXPECT_FALSE(test, mt8377_smi_event_valid(mon, read | FIELD_PREP(EVENT_PORT, 5)));
}

static void mt8377_smi_selectors(struct kunit *test)
{
	struct mt8377_pmu *mon = test->priv;
	void __iomem *base = mon->base;

	mon->type = MT8377_PMU_LARB;
	mon->nr_ports = 31;
	mon->selector = EVENT_AXI | FIELD_PREP(EVENT_RW, 1);
	writel(2, base + SMI_PORT);
	writel(8, base + SMI_TYPE);
	writel(BIT(12) | SMI_MON_MODE, base + SMI_CON);
	writel(SMI_ENABLE, base + SMI_ENA);
	KUNIT_EXPECT_EQ(test, mt8377_smi_start(mon), -EBUSY);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_PORT), 2U);
	writel(0, base + SMI_ENA);
	KUNIT_ASSERT_EQ(test, mt8377_smi_start(mon), 0);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_PORT), 0U);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_ENA), 3U);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_TYPE), 4U);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_CON), BIT(12));
	mt8377_monitor_restore(mon);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_TYPE), 8U);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_PORT), 2U);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_CON), BIT(12) | SMI_MON_MODE);

	mon->type = MT8377_PMU_COMMON;
	mon->nr_ports = 5;
	mon->selector = FIELD_PREP(EVENT_PORT, 2) | FIELD_PREP(EVENT_RW, 1);
	KUNIT_ASSERT_EQ(test, mt8377_smi_start(mon), 0);
	KUNIT_EXPECT_EQ(test, FIELD_GET(SMI_AXI_BUS_SEL, readl(base + SMI_CON)), 2U);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_TYPE), 5U);
	mt8377_monitor_restore(mon);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_ENA), 0U);
	KUNIT_EXPECT_EQ(test, readl(base + SMI_CON), BIT(12) | SMI_MON_MODE);
}

static void mt8377_emi_channels(struct kunit *test)
{
	struct mt8377_pmu *mon = test->priv;
	struct mt8377_emi_monitor *emi;
	unsigned int i;

	emi = kunit_kzalloc(test, sizeof(*emi), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, emi);
	mon->emi = emi;
	mon->type = MT8377_PMU_EMI;
	for (i = 0; i < EMI_CHANNELS; i++) {
		u64 channel = FIELD_PREP(EVENT_CHANNEL, i);
		u64 cfg = EMI_EVENT_TYPE | channel | EVENT_FILTER_ID |
			  FIELD_PREP(EVENT_AXI_ID, i + 1);

		KUNIT_EXPECT_EQ(test, mt8377_emi_index(cfg), EMI_EVENT_TYPE + i);
		KUNIT_EXPECT_EQ(test, mt8377_emi_index(EMI_EVENT_MASTER_BYTES | channel),
				i < 4 ? 3 + (int)i : -EINVAL);
		KUNIT_EXPECT_EQ(test, mt8377_emi_index(EMI_EVENT_MASTER_TRANS | channel),
				i < 3 ? 7 + (int)i : -EINVAL);
		emi->channels[i].filter = mt8377_emi_filter(cfg);
		emi->channels[i].users = 1;
	}
	KUNIT_EXPECT_EQ(test, mt8377_emi_index(EMI_EVENT_TYPE | EVENT_CHANNEL), -EINVAL);
	KUNIT_EXPECT_EQ(test, mt8377_emi_index(EMI_EVENT_TYPE | EVENT_AXI_ID), -EINVAL);
	KUNIT_EXPECT_EQ(test, mt8377_emi_index(EMI_EVENT_TYPE | EVENT_SIZE), -EINVAL);

	writel(BIT(31), mon->base + EMI_BMEN2);
	for (i = 1; i <= 3; i++) {
		u32 control = FIELD_PREP(DRAMC_BUSMONEN_SW | DRAMC_MONPAUSE_SW, i);

		writel(control, mon->dram + DRAMC_DM_MONITOR);
		KUNIT_ASSERT_EQ(test, mt8377_emi_start(mon), -EBUSY);
		KUNIT_EXPECT_EQ(test, readl(mon->dram + DRAMC_DM_MONITOR), control);
		KUNIT_EXPECT_EQ(test, readl(mon->base + EMI_BMEN), 0U);
		KUNIT_EXPECT_EQ(test, readl(mon->base + EMI_BMEN2), BIT(31));
	}
	writel(0x00c80000, mon->dram + DRAMC_DM_MONITOR);
	KUNIT_ASSERT_EQ(test, mt8377_emi_start(mon), 0);
	KUNIT_EXPECT_EQ(test, readl(mon->base + EMI_BMEN2), BIT(31) | EMI_CHANNEL_MASK);
	for (i = 0; i < EMI_CHANNELS; i++) {
		u32 word = readl(mon->base + EMI_BMID(i / 4));

		KUNIT_EXPECT_EQ(test, (word >> (8 * (i % 4))) & 0xff, i + 1);
	}
	mt8377_monitor_restore(mon);
	KUNIT_EXPECT_EQ(test, readl(mon->base + EMI_BMEN2), BIT(31));
	KUNIT_EXPECT_EQ(test, readl(mon->base + EMI_BMEN), 0U);
	for (i = 0; i < ARRAY_SIZE(emi->saved.bmid); i++)
		KUNIT_EXPECT_EQ(test, readl(mon->base + EMI_BMID(i)), 0U);
}

static void mt8377_group_filters(struct kunit *test)
{
	struct mt8377_pmu *mon = test->priv;
	struct perf_event *a, *b;

	a = kunit_kzalloc(test, sizeof(*a), GFP_KERNEL);
	b = kunit_kzalloc(test, sizeof(*b), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, a);
	KUNIT_ASSERT_NOT_NULL(test, b);
	a->pmu = &mon->pmu;
	b->pmu = &mon->pmu;
	mon->type = MT8377_PMU_EMI;

	/* The multimedia byte alias occupies channel 2. */
	a->attr.config = 5;
	b->attr.config = EMI_EVENT_MASTER_TRANS | FIELD_PREP(EVENT_CHANNEL, 2) |
			 FIELD_PREP(EVENT_MASTER, EMI_MST_MM);
	KUNIT_EXPECT_TRUE(test, mt8377_same_filter(a, b));
	b->attr.config &= ~EVENT_MASTER;
	KUNIT_EXPECT_FALSE(test, mt8377_same_filter(a, b));
	b->attr.config &= ~EVENT_CHANNEL;
	KUNIT_EXPECT_TRUE(test, mt8377_same_filter(a, b));
	b->attr.config |= FIELD_PREP(EVENT_RW, 2);
	KUNIT_EXPECT_FALSE(test, mt8377_same_filter(a, b));

	mon->type = MT8377_PMU_LARB;
	mon->nr_ports = 31;
	a->attr.config = SMI_PHASE_MAX;
	b->attr.config = SMI_PHASE_MAX;
	KUNIT_EXPECT_FALSE(test, mt8377_same_filter(a, b));
	b->attr.config = SMI_BYTES;
	KUNIT_EXPECT_TRUE(test, mt8377_same_filter(a, b));
	b->attr.config |= FIELD_PREP(EVENT_PORT, 1);
	KUNIT_EXPECT_FALSE(test, mt8377_same_filter(a, b));
}

static void mt8377_clear_limits(struct kunit *test)
{
	struct mt8377_pmu *mon = test->priv;
	void __iomem *base = mon->base;

	/* EMI reports a word count which perf scales to bytes. */
	mon->type = MT8377_PMU_EMI;
	writel(BIT(31) - 1, base + EMI_WACT);
	KUNIT_EXPECT_EQ(test, mt8377_read_counter(mon, 2), 8ULL * (BIT(31) - 1));
	KUNIT_EXPECT_FALSE(test, mt8377_monitor_needs_clear(mon));
	writel(BIT(31), mon->dram + DRAMC_REFRESH);
	KUNIT_EXPECT_TRUE(test, mt8377_monitor_needs_clear(mon));
	writel(0, mon->dram + DRAMC_REFRESH);
	writel(BIT(31), base + EMI_TTYPE(EMI_CHANNELS - 1));
	KUNIT_EXPECT_TRUE(test, mt8377_monitor_needs_clear(mon));
	writel(0, base + EMI_TTYPE(EMI_CHANNELS - 1));
	writel(BM_OVERRUN, base + EMI_BMEN);
	KUNIT_EXPECT_TRUE(test, mt8377_monitor_needs_clear(mon));

	mon->type = MT8377_PMU_M4U;
	writel(BIT(30) - 1, base + M4U_ACC_CNT);
	KUNIT_EXPECT_FALSE(test, mt8377_monitor_needs_clear(mon));
	writel(BIT(30), base + M4U_ACC_CNT);
	KUNIT_EXPECT_TRUE(test, mt8377_monitor_needs_clear(mon));

	mon->type = MT8377_PMU_LARB;
	mon->nr_ports = 31;
	writel(BIT(30), base + SMI_ACTIVE);
	KUNIT_EXPECT_FALSE(test, mt8377_monitor_needs_clear(mon));
	mon->selector = EVENT_WEIGHTED;
	KUNIT_EXPECT_TRUE(test, mt8377_monitor_needs_clear(mon));
	mon->selector = 0;
	writel(BIT(30), base + SMI_ACTIVE + 4 * SMI_BYTES);
	KUNIT_EXPECT_TRUE(test, mt8377_monitor_needs_clear(mon));
}

static struct kunit_case mt8377_bus_cases[] = {
	KUNIT_CASE(mt8377_smi_ports),
	KUNIT_CASE(mt8377_smi_selectors),
	KUNIT_CASE(mt8377_emi_channels),
	KUNIT_CASE(mt8377_group_filters),
	KUNIT_CASE(mt8377_clear_limits),
	{}
};

static struct kunit_suite mt8377_bus_suite = {
	.name = "mt8377-bus",
	.init = mt8377_bus_test_init,
	.test_cases = mt8377_bus_cases,
};
kunit_test_suite(mt8377_bus_suite);
