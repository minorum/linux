// SPDX-License-Identifier: GPL-2.0-only
/* Included by powervr-sgx.c. No live hardware, reset provider or DMA mapping. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/clk-provider.h>

struct sgx_pm_test {
	struct sgx_device sgx;
	struct device *dev;
	struct dev_pm_opp *opp;
	struct sgx_test_root root;
};

KUNIT_DEFINE_ACTION_WRAPPER(sgx_test_opp_put, dev_pm_opp_put, struct dev_pm_opp *);
KUNIT_DEFINE_ACTION_WRAPPER(sgx_test_remove_opps, dev_pm_opp_remove_all_dynamic, struct device *);

static int sgx_pm_test_init(struct kunit *test)
{
	struct sgx_pm_test *ctx;
	struct clk_hw *hw;
	unsigned long rate = 130000000;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->sgx.regs = (__force void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	if (!ctx->sgx.regs)
		return -ENOMEM;
	writel(SGX_BIF_CTRL_BYPASS, ctx->sgx.regs + SGX_BIF_CTRL);
	ctx->dev = kunit_device_register(test, "sgx-pm-test");
	if (IS_ERR(ctx->dev))
		return PTR_ERR(ctx->dev);
	dev_set_drvdata(ctx->dev, &ctx->sgx);
	mutex_init(&ctx->sgx.clk_lock);
	hw = devm_clk_hw_register_fixed_rate(ctx->dev, "sgx-test-clock", NULL, 0, rate);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	ctx->sgx.clk = devm_clk_hw_get_clk(ctx->dev, hw, NULL);
	if (IS_ERR(ctx->sgx.clk))
		return PTR_ERR(ctx->sgx.clk);
	ret = dev_pm_opp_add(ctx->dev, rate, 0);
	if (ret)
		return ret;
	ret = kunit_add_action_or_reset(test, sgx_test_remove_opps, ctx->dev);
	if (ret)
		return ret;
	ctx->opp = dev_pm_opp_find_freq_exact(ctx->dev, rate, true);
	if (IS_ERR(ctx->opp))
		return PTR_ERR(ctx->opp);
	ret = kunit_add_action_or_reset(test, sgx_test_opp_put, ctx->opp);
	if (ret)
		return ret;
	ret = clk_prepare_enable(ctx->sgx.clk);
	if (ret)
		return ret;
	ctx->sgx.enabled = true;
	test->priv = ctx;
	return 0;
}

static void sgx_pm_test_exit(struct kunit *test)
{
	struct sgx_pm_test *ctx = test->priv;

	if (!ctx)
		return;
	/* This marker never held DMA memory or reached a bus master. */
	ctx->sgx.root = NULL;
	sgx_clock_release(&ctx->sgx);
}

static void sgx_test_pm_ownership(struct kunit *test)
{
	struct sgx_pm_test *ctx = test->priv;

	ctx->sgx.identified = true;
	KUNIT_EXPECT_EQ(test, sgx_prepare(ctx->dev), 0);
	ctx->sgx.root = &ctx->root;
	KUNIT_EXPECT_EQ(test, sgx_prepare(ctx->dev), -EBUSY);
	KUNIT_EXPECT_EQ(test, sgx_runtime_suspend(ctx->dev), -EBUSY);
	KUNIT_EXPECT_EQ(test, sgx_config_clks(ctx->dev, NULL, ctx->opp, NULL, false), -EBUSY);
	sgx_clock_release(&ctx->sgx);
	KUNIT_EXPECT_PTR_EQ(test, ctx->sgx.root, &ctx->root);
	KUNIT_EXPECT_TRUE(test, ctx->sgx.enabled);
}

static void sgx_test_pm_clock_guards(struct kunit *test)
{
	struct sgx_pm_test *ctx = test->priv;
	unsigned long rate = 0;

	KUNIT_EXPECT_EQ(test, sgx_config_clks(ctx->dev, NULL, ctx->opp, NULL, false), -EBUSY);
	ctx->sgx.identified = true;
	KUNIT_EXPECT_EQ(test, sgx_config_clks(ctx->dev, NULL, NULL, NULL, false), -EBUSY);
	KUNIT_EXPECT_EQ(test, sgx_config_clks(ctx->dev, NULL, ctx->opp, NULL, false), 0);
	KUNIT_EXPECT_EQ(test, sgx_get_cur_freq(ctx->dev, &rate), 0);
	KUNIT_EXPECT_EQ(test, rate, 130000000UL);
	KUNIT_EXPECT_EQ(test, sgx_runtime_suspend(ctx->dev), 0);
	KUNIT_EXPECT_FALSE(test, ctx->sgx.enabled);
	ctx->sgx.clk_fault = true;
	KUNIT_EXPECT_EQ(test, sgx_get_cur_freq(ctx->dev, &rate), -EIO);
	KUNIT_EXPECT_EQ(test, sgx_runtime_resume(ctx->dev), -EIO);
	KUNIT_EXPECT_EQ(test, sgx_config_clks(ctx->dev, NULL, ctx->opp, NULL, false), -EIO);
	KUNIT_EXPECT_FALSE(test, ctx->sgx.enabled);
}

static void sgx_test_core_busy(struct kunit *test)
{
	static const u32 offsets[] = {
		SGX_SOFT_RESET, SGX_CLKGATECTL, SGX_CLKGATECTL2,
		SGX_BIF_CTRL, SGX_BIF_DIR_LIST_BASE0, SGX_BIF_MEM_REQ_STATUS,
		SGX_BIF_INT_STATUS, SGX_EVENT_PDS_ENABLE, SGX_EVENT_TIMER,
		SGX_EVENT_HOST_ENABLE, SGX_EVENT_HOST_ENABLE2,
		SGX_EVENT_STATUS, SGX_EVENT_STATUS2,
	};
	struct sgx_pm_test *ctx = test->priv;
	struct sgx_device *sgx = &ctx->sgx;
	struct dev_pm_opp *high;
	unsigned int i;
	u32 saved;

	sgx->identified = true;
	KUNIT_ASSERT_EQ(test, dev_pm_opp_add(ctx->dev, 260000000, 0), 0);
	high = dev_pm_opp_find_freq_exact(ctx->dev, 260000000, true);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, high);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sgx_test_opp_put, high), 0);
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		saved = readl(sgx->regs + offsets[i]);
		writel(saved ^ 1, sgx->regs + offsets[i]);
		KUNIT_ASSERT_EQ(test, sgx_runtime_suspend(ctx->dev), -EBUSY);
		KUNIT_EXPECT_EQ(test, sgx_config_clks(ctx->dev, NULL, high, NULL, false), -EBUSY);
		KUNIT_EXPECT_TRUE(test, sgx->enabled);
		KUNIT_EXPECT_EQ(test, __clk_get_enable_count(sgx->clk), 1U);
		writel(saved, sgx->regs + offsets[i]);
	}
	KUNIT_EXPECT_EQ(test, sgx_runtime_suspend(ctx->dev), 0);
	KUNIT_EXPECT_FALSE(test, sgx->enabled);
}

static void sgx_test_cache_busy(struct kunit *test)
{
	struct sgx_pm_test *ctx = test->priv;
	struct sgx_device *sgx = &ctx->sgx;
	void __iomem *gdc;
	int bit;

	gdc = (__force void __iomem *)kunit_kzalloc(test, 8, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, gdc);
	sgx->identified = true;
	sgx->gdc = gdc;
	writel(0x1008, gdc + GDC_STATE);
	writel(1, gdc + GDC_OP);
	KUNIT_EXPECT_EQ(test, sgx_runtime_suspend(ctx->dev), -EBUSY);
	writel(0, gdc + GDC_OP);
	for (bit = 0; bit < 12; bit++) {
		writel(0x1008 ^ BIT(bit), gdc + GDC_STATE);
		KUNIT_EXPECT_EQ(test, sgx_runtime_suspend(ctx->dev), -EBUSY);
		KUNIT_EXPECT_TRUE(test, sgx->enabled);
	}
	writel(0x1008, gdc + GDC_STATE);
	KUNIT_EXPECT_EQ(test, sgx_runtime_suspend(ctx->dev), 0);
	KUNIT_EXPECT_FALSE(test, sgx->enabled);
}

static struct kunit_case sgx_pm_cases[] = {
	KUNIT_CASE(sgx_test_pm_ownership),
	KUNIT_CASE(sgx_test_pm_clock_guards),
	KUNIT_CASE(sgx_test_core_busy),
	KUNIT_CASE(sgx_test_cache_busy),
	{}
};

static struct kunit_suite sgx_pm_suite = {
	.name = "sgx-pm",
	.init = sgx_pm_test_init,
	.exit = sgx_pm_test_exit,
	.test_cases = sgx_pm_cases,
};
kunit_test_suite(sgx_pm_suite);
