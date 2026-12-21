// SPDX-License-Identifier: GPL-2.0-only
/* Included by mt8377-mm2.c. All registers live in the test's own memory. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/sizes.h>

static int mt8377_sc_test_init(struct kunit *test)
{
	test->priv = kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	return test->priv ? 0 : -ENOMEM;
}

static void mt8377_cpu_retention(struct kunit *test)
{
	void __iomem *base = (__force void __iomem *)test->priv;
	unsigned int i, bit;

	for (i = 0; i < MT8377_POWER_DOMAIN_MM1; i++)
		writel(PWR_SW_CTRL | PWR_STATE_ON | PWR_MEM_SLP_B, base + SC_PWR_CON(i));
	KUNIT_ASSERT_TRUE(test, mt8377_cpu_standby_ready(base));
	for (i = 0; i < MT8377_POWER_DOMAIN_MM1; i++) {
		void __iomem *ctrl = base + SC_PWR_CON(i);
		u32 saved = readl(ctrl);
		u32 required = PWR_SW_CTRL | PWR_STATE_MASK;

		if (i == MT8377_POWER_DOMAIN_CPU || i == MT8377_POWER_DOMAIN_CPUSYS)
			required |= PWR_MEM_CTRL_SEL | PWR_MEM_SLP_B;
		for (bit = 0; bit < 32; bit++) {
			if (!(required & BIT(bit)))
				continue;
			writel(saved ^ BIT(bit), ctrl);
			KUNIT_EXPECT_FALSE(test, mt8377_cpu_standby_ready(base));
			writel(saved, ctrl);
		}
	}
	writel(1, base + SC_APMCU_PWRCTL);
	KUNIT_EXPECT_FALSE(test, mt8377_cpu_standby_ready(base));
	writel(0, base + SC_APMCU_PWRCTL);
	KUNIT_EXPECT_TRUE(test, mt8377_cpu_standby_ready(base));
}

static void mt8377_timer_guards(struct kunit *test)
{
	void __iomem *base = (__force void __iomem *)test->priv;
	static const struct {
		u16 offset;
		u32 idle, changed;
	} states[] = {
		{ SC_TIMER_CON, SC_TIMER_DBG | SC_TIMER_EN, SC_TIMER_EN },
		{ SC_TIMER_STA, SC_CMD_CPL, 0 },
		{ SC_WAKEUP_MASK, U32_MAX, U32_MAX & ~BIT(6) },
		{ SC_ISR_MASK, SC_ISR_ALL, SC_ISR_TIMER },
		{ SC_ISR_STATUS, 0, SC_ISR_PAUSE },
		{ SC_DBG_WAKEUP, 0, BIT(0) },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(states); i++)
		writel(states[i].idle, base + states[i].offset);
	KUNIT_ASSERT_TRUE(test, mt8377_timer_idle(base));
	for (i = 0; i < ARRAY_SIZE(states); i++) {
		writel(states[i].changed, base + states[i].offset);
		KUNIT_EXPECT_FALSE(test, mt8377_timer_idle(base));
		writel(states[i].idle, base + states[i].offset);
	}
}

static void mt8377_mm1_guards(struct kunit *test)
{
	static const struct regmap_config config = {
		.reg_bits = 32,
		.val_bits = 32,
		.reg_stride = 4,
		.max_register = SZ_4K - 4,
	};
	struct device *dev = kunit_device_register(test, "mt8377-mm1-test");
	void __iomem *base = (__force void __iomem *)test->priv;
	struct mt8377_domain pd = {};
	unsigned int i;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	/* Gate banks and MIPI controls use disjoint offsets in the image. */
	pd.mmsys = devm_regmap_init_mmio(dev, base, &config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pd.mmsys);
	pd.infracfg = pd.mmsys;

	for (i = 0; i < ARRAY_SIZE(mt8377_mm1_gates); i++)
		writel(U32_MAX, base + MM1_CG_STA(i));
	KUNIT_ASSERT_EQ(test, mt8377_mm1_check(&pd, false), 0);
	writel(MIPI_TX_EN, base + INFRA_MIPI_CON);
	KUNIT_EXPECT_EQ(test, mt8377_mm1_check(&pd, false), -EBUSY);
	writel(MIPI_RX_EN, base + INFRA_MIPI_CON);
	KUNIT_EXPECT_EQ(test, mt8377_mm1_check(&pd, false), -EBUSY);
	writel(0, base + INFRA_MIPI_CON);
	for (i = 0; i < ARRAY_SIZE(mt8377_mm1_gates); i++) {
		writel(U32_MAX & ~BIT(0), base + MM1_CG_STA(i));
		KUNIT_EXPECT_EQ(test, mt8377_mm1_check(&pd, false), -EBUSY);
		writel(U32_MAX, base + MM1_CG_STA(i));
	}

	/* The LCD EMI bit follows LARB0. Check it but never drive it. */
	writel(GENMASK(8, 0), base + MM1_CG_STA(2));
	KUNIT_EXPECT_EQ(test, mt8377_mm1_check(&pd, false), -EBUSY);
	KUNIT_EXPECT_EQ(test, mt8377_mm1_check(&pd, true), -EIO);
	KUNIT_EXPECT_EQ(test, readl(base + MM1_CG_SET(2)), GENMASK(8, 0));
	writel(GENMASK(9, 0), base + MM1_CG_STA(2));
	KUNIT_EXPECT_EQ(test, mt8377_mm1_check(&pd, true), 0);
}

static void mt8377_mm2_sequence(struct kunit *test)
{
	void __iomem *base = (__force void __iomem *)test->priv;
	struct mt8377_domain pd = {
		.control = base + SC_PWR_CON(MT8377_POWER_DOMAIN_MM2),
		.status = base + SC_PWR_STA,
		.mask = BIT(MT8377_POWER_DOMAIN_MM2),
	};
	u32 saved = PWR_MEM_SLP_B | PWR_SW_CTRL;

	writel(saved | PWR_STATE_OFF, pd.control);
	/* A different domain's acknowledgement must not satisfy the poll. */
	writel(BIT(MT8377_POWER_DOMAIN_MM1), pd.status);
	KUNIT_EXPECT_EQ(test, mt8377_set_power(&pd, true), -ETIMEDOUT);
	KUNIT_ASSERT_EQ(test, mt8377_set_power(&pd, false), 0);
	KUNIT_EXPECT_EQ(test, readl(pd.control), saved | PWR_STATE_OFF);
	writel(pd.mask, pd.status);
	KUNIT_ASSERT_EQ(test, mt8377_set_power(&pd, true), 0);
	KUNIT_EXPECT_EQ(test, readl(pd.control), saved | PWR_STATE_ON);
	writel(0, pd.status);
	KUNIT_ASSERT_EQ(test, mt8377_set_power(&pd, false), 0);
	KUNIT_EXPECT_EQ(test, readl(pd.control), saved | PWR_STATE_OFF);
	pd.fault = true;
	KUNIT_EXPECT_EQ(test, mt8377_power_on(&pd.genpd), -EIO);
	KUNIT_EXPECT_EQ(test, readl(pd.control), saved | PWR_STATE_OFF);
}

static struct kunit_case mt8377_sc_cases[] = {
	KUNIT_CASE(mt8377_cpu_retention),
	KUNIT_CASE(mt8377_timer_guards),
	KUNIT_CASE(mt8377_mm1_guards),
	KUNIT_CASE(mt8377_mm2_sequence),
	{}
};

static struct kunit_suite mt8377_sc_suite = {
	.name = "mt8377-sc",
	.init = mt8377_sc_test_init,
	.test_cases = mt8377_sc_cases,
};
kunit_test_suite(mt8377_sc_suite);
