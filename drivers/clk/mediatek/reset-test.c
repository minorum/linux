// SPDX-License-Identifier: GPL-2.0-only
/* Included by reset.c. No reset controller is published to consumers. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/sizes.h>

struct mtk_reset_test {
	struct mtk_clk_rst_data data;
	struct mtk_clk_rst_desc desc;
	void __iomem *base;
};

static int mtk_reset_test_init(struct kunit *test)
{
	static const struct regmap_config config = {
		.reg_bits = 32,
		.val_bits = 32,
		.reg_stride = 4,
		.max_register = SZ_1K - 4,
	};
	struct mtk_reset_test *ctx;
	struct device *dev;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->base = (__force void __iomem *)kunit_kzalloc(test, SZ_1K, GFP_KERNEL);
	if (!ctx->base)
		return -ENOMEM;
	dev = kunit_device_register(test, "mtk-reset-test");
	if (IS_ERR(dev))
		return PTR_ERR(dev);
	ctx->data.regmap = devm_regmap_init_mmio(dev, ctx->base, &config);
	if (IS_ERR(ctx->data.regmap))
		return PTR_ERR(ctx->data.regmap);
	ctx->data.rcdev.dev = dev;
	ctx->data.desc = &ctx->desc;
	test->priv = ctx;
	return 0;
}

static void mtk_reset_banks(struct kunit *test)
{
	struct mtk_reset_test *ctx = test->priv;
	struct reset_controller_dev *rc = &ctx->data.rcdev;
	struct of_phandle_args spec = { .args_count = 1 };
	u16 offsets[] = { 0x10, 0x20, 0x40 };
	u16 lines[] = { 0, RST_NR_PER_BANK, 2 * RST_NR_PER_BANK + 7 };
	int id;

	ctx->desc = (struct mtk_clk_rst_desc) {
		.version = MTK_RST_SIMPLE,
		.rst_bank_nr = ARRAY_SIZE(offsets),
		.rst_bank_ofs = offsets,
		.rst_status_ofs = offsets,
		.rst_idx_map = lines,
		.rst_idx_map_nr = ARRAY_SIZE(lines),
	};
	rc->nr_resets = ARRAY_SIZE(lines);
	spec.args[0] = ARRAY_SIZE(lines);
	KUNIT_EXPECT_EQ(test, reset_xlate(rc, &spec), -EINVAL);
	spec.args[0] = 2;
	id = reset_xlate(rc, &spec);
	KUNIT_ASSERT_EQ(test, id, 71);
	writel(BIT(12), ctx->base + offsets[2]);
	KUNIT_ASSERT_EQ(test, mtk_reset_assert(rc, id), 0);
	KUNIT_EXPECT_EQ(test, mtk_reset_status(rc, id), 1);
	KUNIT_EXPECT_EQ(test, readl(ctx->base + offsets[2]), BIT(7) | BIT(12));
	KUNIT_EXPECT_EQ(test, mtk_reset_deassert(rc, id), 0);
	KUNIT_EXPECT_EQ(test, mtk_reset_status(rc, id), 0);
	KUNIT_EXPECT_EQ(test, readl(ctx->base + offsets[2]), BIT(12));
	KUNIT_EXPECT_EQ(test, readl(ctx->base + offsets[0]), 0U);
	KUNIT_EXPECT_EQ(test, readl(ctx->base + offsets[1]), 0U);
}

static void mtk_reset_set_clear(struct kunit *test)
{
	struct mtk_reset_test *ctx = test->priv;
	struct reset_controller_dev *rc = &ctx->data.rcdev;
	u16 set = 0x20, status = 0x30;

	ctx->desc = (struct mtk_clk_rst_desc) {
		.version = MTK_RST_SET_CLR,
		.rst_bank_nr = 1,
		.rst_bank_ofs = &set,
		.rst_status_ofs = &status,
	};
	KUNIT_EXPECT_EQ(test, mtk_reset_assert(rc, 3), -EIO);
	KUNIT_EXPECT_EQ(test, readl(ctx->base + set), BIT(3));
	writel(BIT(3), ctx->base + status);
	KUNIT_EXPECT_EQ(test, mtk_reset_assert(rc, 3), 0);
	KUNIT_EXPECT_EQ(test, mtk_reset_deassert(rc, 3), -EIO);
	KUNIT_EXPECT_EQ(test, readl(ctx->base + set + 4), BIT(3));
	writel(0, ctx->base + status);
	KUNIT_EXPECT_EQ(test, mtk_reset_deassert(rc, 3), 0);
}

static void mtk_reset_pm(struct kunit *test)
{
	struct mtk_reset_test *ctx = test->priv;
	struct reset_controller_dev *rc = &ctx->data.rcdev;
	struct device *dev = rc->dev;
	u16 offset = 0x10;

	ctx->desc = (struct mtk_clk_rst_desc) {
		.version = MTK_RST_SIMPLE,
		.rst_bank_nr = 1,
		.rst_bank_ofs = &offset,
		.rst_status_ofs = &offset,
		.need_runtime_pm = true,
	};
	KUNIT_ASSERT_EQ(test, devm_pm_runtime_set_active_enabled(dev), 0);
	/* A powered bank with no client still cannot be reset. */
	KUNIT_EXPECT_EQ(test, mtk_reset_status(rc, 1), -EHOSTDOWN);
	KUNIT_EXPECT_EQ(test, mtk_reset_assert(rc, 1), -EHOSTDOWN);
	KUNIT_EXPECT_EQ(test, readl(ctx->base + offset), 0U);

	pm_runtime_get_noresume(dev);
	KUNIT_EXPECT_EQ(test, mtk_reset_assert(rc, 1), 0);
	KUNIT_EXPECT_EQ(test, mtk_reset_status(rc, 1), 1);
	KUNIT_EXPECT_EQ(test, mtk_reset_deassert(rc, 1), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 1);
	pm_runtime_put_noidle(dev);
	KUNIT_EXPECT_EQ(test, mtk_reset_status(rc, 1), -EHOSTDOWN);
}

static struct kunit_case mtk_reset_cases[] = {
	KUNIT_CASE(mtk_reset_banks),
	KUNIT_CASE(mtk_reset_set_clear),
	KUNIT_CASE(mtk_reset_pm),
	{}
};

static struct kunit_suite mtk_reset_suite = {
	.name = "mtk-reset",
	.init = mtk_reset_test_init,
	.test_cases = mtk_reset_cases,
};
kunit_test_suite(mtk_reset_suite);
