// SPDX-License-Identifier: GPL-2.0-only
/* Included by mtk-smi.c. Both register banks and the clock are private. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/clk-provider.h>
#include <linux/sizes.h>

static int mt8377_smi_test_init(struct kunit *test)
{
	struct mtk_smi_larb *larb;
	struct mtk_smi *common;
	struct clk_hw *hw;
	struct clk *clk;

	larb = kunit_kzalloc(test, sizeof(*larb), GFP_KERNEL);
	common = kunit_kzalloc(test, sizeof(*common), GFP_KERNEL);
	if (!larb || !common)
		return -ENOMEM;
	larb->dev = kunit_device_register(test, "smi-larb");
	if (IS_ERR(larb->dev))
		return PTR_ERR(larb->dev);
	common->dev = kunit_device_register(test, "smi-common");
	if (IS_ERR(common->dev))
		return PTR_ERR(common->dev);
	common->base = (void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	larb->base = (void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	if (!common->base || !larb->base)
		return -ENOMEM;
	common->plat = &mtk_smi_common_mt8377;
	larb->smi_common_dev = common->dev;
	larb->larbid = 1;
	larb->larb_gen = &mtk_smi_larb_mt8377;
	larb->smi.dev = larb->dev;
	dev_set_drvdata(larb->dev, larb);
	dev_set_drvdata(common->dev, common);

	hw = devm_clk_hw_register_fixed_rate(larb->dev, "smi-test-clock", NULL, 0, 130000000);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	clk = devm_clk_hw_get_clk(larb->dev, hw, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	larb->smi.clks[0].clk = clk;
	larb->smi.clk_num = 1;
	/* RAM does not model the write-one-to-set alias. */
	writel(MT8377_SMI_LARB_DCM, larb->base + MT8377_SMI_LARB_CON);
	test->priv = larb;

	return 0;
}

static void mt8377_smi_test_exit(struct kunit *test)
{
	struct mtk_smi_larb *larb = test->priv;
	struct clk *clk = larb->smi.clks[0].clk;

	if (__clk_get_enable_count(clk))
		clk_disable_unprepare(clk);
}

static void mt8377_smi_direct_resume(struct kunit *test)
{
	struct mtk_smi_larb *larb = test->priv;
	struct clk *clk = larb->smi.clks[0].clk;

	KUNIT_ASSERT_FALSE(test, larb->bound);
	KUNIT_ASSERT_EQ(test, mtk_smi_larb_resume(larb->dev), 0);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(clk), 1U);
	KUNIT_EXPECT_EQ(test, mtk_smi_larb_suspend(larb->dev), 0);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(clk), 0U);
}

static int mt8377_smi_test_config_port(struct device *dev)
{
	return -EPERM;
}

static void mt8377_smi_component_resume(struct kunit *test)
{
	static const struct mtk_smi_larb_gen gen = {
		.config_port = mt8377_smi_test_config_port,
	};
	struct mtk_smi_larb *larb = test->priv;
	struct clk *clk = larb->smi.clks[0].clk;

	larb->larb_gen = &gen;
	KUNIT_EXPECT_EQ(test, mtk_smi_larb_resume(larb->dev), -EAGAIN);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(clk), 0U);
	/* Publish the binding just as the component master does. */
	smp_store_release(&larb->bound, true);
	KUNIT_EXPECT_EQ(test, mtk_smi_larb_resume(larb->dev), -EPERM);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(clk), 0U);
}

static void mt8377_smi_active_route(struct kunit *test)
{
	struct mtk_smi_larb *larb = test->priv;
	struct clk *clk = larb->smi.clks[0].clk;

	KUNIT_ASSERT_EQ(test, mtk_smi_larb_resume(larb->dev), 0);
	KUNIT_ASSERT_EQ(test, mt8377_smi_set_mmu(larb->dev, 0, BIT(2)), 0);
	KUNIT_EXPECT_EQ(test, mtk_smi_larb_suspend(larb->dev), -EBUSY);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(clk), 1U);
	KUNIT_EXPECT_EQ(test, mt8377_smi_set_mmu(larb->dev, 0, BIT(3)), -EBUSY);
	KUNIT_EXPECT_EQ(test, readl(larb->base + MT8377_SMI_MMUEN0), BIT(2));
	KUNIT_ASSERT_EQ(test, mt8377_smi_set_mmu(larb->dev, BIT(2), 0), 0);
	KUNIT_EXPECT_EQ(test, mtk_smi_larb_suspend(larb->dev), 0);
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(clk), 0U);
}

static void mt8377_smi_inherited_route(struct kunit *test)
{
	struct mtk_smi_larb *larb = test->priv;
	struct clk *clk = larb->smi.clks[0].clk;
	void __iomem *reg = larb->base + MT8377_SMI_MMUEN1;

	writel(BIT(0), reg);
	KUNIT_EXPECT_EQ(test, mtk_smi_larb_resume(larb->dev), -EBUSY);
	KUNIT_EXPECT_EQ(test, readl(reg), BIT(0));
	KUNIT_EXPECT_EQ(test, __clk_get_enable_count(clk), 0U);
}

static void mt8377_smi_invalidate_selectors(struct kunit *test)
{
	struct mtk_smi_larb *larb = test->priv;
	struct mtk_smi *common = dev_get_drvdata(larb->smi_common_dev);
	void __iomem *start = common->base + MT8377_SMI_MMU_START;
	void __iomem *end = common->base + MT8377_SMI_MMU_END;
	/* Inspect the command written to RAM, never the hardware command port. */
	void __iomem *cmd = common->base + MT8377_SMI_MMU_INV;

	writel(0x44555008, start);
	writel(0x44666000, end);
	KUNIT_ASSERT_EQ(test, mt8377_smi_invalidate(larb->dev, 0x3000, 0x5fff), 0);
	KUNIT_EXPECT_EQ(test, readl(cmd), MT8377_SMI_MMU_INV_RANGE);
	KUNIT_EXPECT_EQ(test, readl(start), 0x44555008U);
	KUNIT_EXPECT_EQ(test, readl(end), 0x44666000U);
	KUNIT_ASSERT_EQ(test, mt8377_smi_invalidate(larb->dev, 0, U32_MAX), 0);
	KUNIT_EXPECT_EQ(test, readl(cmd), MT8377_SMI_MMU_INV_ALL);
	KUNIT_EXPECT_EQ(test, readl(start), 0x44555008U);
	KUNIT_EXPECT_EQ(test, readl(end), 0x44666000U);
}

static void mt8377_smi_filter_conflict(struct kunit *test)
{
	struct mtk_smi_larb *larb = test->priv;
	struct mtk_smi *common = dev_get_drvdata(larb->smi_common_dev);
	void __iomem *first = common->base + MT8377_SMI_L1ARB(1);
	void __iomem *last = common->base + MT8377_SMI_L1ARB(3);

	common->bw_filter[1] = MT8377_SMI_BW_ENABLE | 10;
	common->bw_filter[3] = MT8377_SMI_BW_ENABLE | 18;
	writel(MT8377_SMI_BW_ENABLE | 5, last);
	KUNIT_EXPECT_EQ(test, mt8377_smi_restore_filters(common), -EBUSY);
	KUNIT_EXPECT_EQ(test, readl(first), 0U);
	KUNIT_EXPECT_EQ(test, readl(last), MT8377_SMI_BW_ENABLE | 5);
	writel(0, last);
	KUNIT_ASSERT_EQ(test, mt8377_smi_restore_filters(common), 0);
	KUNIT_EXPECT_EQ(test, readl(first), common->bw_filter[1]);
	KUNIT_EXPECT_EQ(test, readl(last), common->bw_filter[3]);
}

static struct kunit_case mt8377_smi_test_cases[] = {
	KUNIT_CASE(mt8377_smi_direct_resume),
	KUNIT_CASE(mt8377_smi_component_resume),
	KUNIT_CASE(mt8377_smi_active_route),
	KUNIT_CASE(mt8377_smi_inherited_route),
	KUNIT_CASE(mt8377_smi_invalidate_selectors),
	KUNIT_CASE(mt8377_smi_filter_conflict),
	{}
};

static struct kunit_suite mt8377_smi_test_suite = {
	.name = "mt8377_smi",
	.init = mt8377_smi_test_init,
	.exit = mt8377_smi_test_exit,
	.test_cases = mt8377_smi_test_cases,
};

kunit_test_suite(mt8377_smi_test_suite);
