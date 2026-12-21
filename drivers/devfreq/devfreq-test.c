// SPDX-License-Identifier: GPL-2.0-only
/* Exercise the governor interface in devfreq.c with a private OPP device. */
#include <kunit/device.h>
#include <kunit/test.h>

#define TEST_FREQ_LOW	100000000UL
#define TEST_FREQ_HIGH	200000000UL

struct devfreq_test_ctx {
	struct devfreq_dev_profile profile;
	struct devfreq *df;
	unsigned long freq;
	unsigned int requests;
	bool reject_low;
};

static int devfreq_test_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct devfreq_test_ctx *ctx = dev_get_drvdata(dev);
	struct dev_pm_opp *opp;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	*freq = dev_pm_opp_get_freq(opp);
	dev_pm_opp_put(opp);
	ctx->requests++;
	if (ctx->reject_low && *freq == TEST_FREQ_LOW)
		return -EBUSY;
	ctx->freq = *freq;
	return 0;
}

static int devfreq_test_status(struct device *dev, struct devfreq_dev_status *status)
{
	struct devfreq_test_ctx *ctx = dev_get_drvdata(dev);

	status->current_frequency = ctx->freq;
	status->busy_time = 1;
	status->total_time = 2;
	return 0;
}

static void devfreq_test_remove_opps(void *dev)
{
	dev_pm_opp_remove_all_dynamic(dev);
}

static int devfreq_test_init(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "devfreq-test");
	struct devfreq_test_ctx *ctx;
	int ret;

	if (IS_ERR(dev))
		return PTR_ERR(dev);
	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	dev_set_drvdata(dev, ctx);
	ret = dev_pm_opp_add(dev, TEST_FREQ_LOW, 0);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, devfreq_test_remove_opps, dev);
	if (ret)
		return ret;
	ret = dev_pm_opp_add(dev, TEST_FREQ_HIGH, 0);
	if (ret)
		return ret;

	ctx->freq = TEST_FREQ_HIGH;
	ctx->profile.initial_freq = ctx->freq;
	ctx->profile.target = devfreq_test_target;
	ctx->df = devm_devfreq_add_device(dev, &ctx->profile, DEVFREQ_GOV_PERFORMANCE, NULL);
	if (IS_ERR(ctx->df))
		return PTR_ERR(ctx->df);
	test->priv = ctx;
	return 0;
}

static ssize_t devfreq_test_switch(struct devfreq *df, const char *name)
{
	return governor_store(&df->dev, &dev_attr_governor, name, strlen(name));
}

static void devfreq_test_governors(struct kunit *test)
{
	struct devfreq_test_ctx *ctx = test->priv;
	struct devfreq *df = ctx->df;
	char *buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);
	const char *gov = DEVFREQ_GOV_SIMPLE_ONDEMAND;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_GT(test, available_governors_show(&df->dev, NULL, buf), 0);
	KUNIT_EXPECT_NULL(test, strstr(buf, gov));
	KUNIT_EXPECT_EQ(test, devfreq_test_switch(df, gov), -EINVAL);
	KUNIT_EXPECT_STREQ(test, df->governor->name, DEVFREQ_GOV_PERFORMANCE);

	ctx->profile.get_dev_status = devfreq_test_status;
	KUNIT_ASSERT_GT(test, available_governors_show(&df->dev, NULL, buf), 0);
	KUNIT_EXPECT_NOT_NULL(test, strstr(buf, gov));
	KUNIT_EXPECT_EQ(test, devfreq_test_switch(df, gov), (ssize_t)strlen(gov));
	KUNIT_EXPECT_STREQ(test, df->governor->name, gov);
}

static void devfreq_test_rollback(struct kunit *test)
{
	struct devfreq_test_ctx *ctx = test->priv;
	struct devfreq *df = ctx->df;
	unsigned int before = ctx->requests;

	ctx->reject_low = true;
	KUNIT_EXPECT_EQ(test, devfreq_test_switch(df, DEVFREQ_GOV_POWERSAVE), -EBUSY);
	KUNIT_ASSERT_NOT_NULL(test, df->governor);
	KUNIT_EXPECT_STREQ(test, df->governor->name, DEVFREQ_GOV_PERFORMANCE);
	KUNIT_EXPECT_EQ(test, ctx->requests - before, 2U);
	KUNIT_EXPECT_EQ(test, df->previous_freq, TEST_FREQ_HIGH);
	KUNIT_EXPECT_EQ(test, ctx->freq, TEST_FREQ_HIGH);

	ctx->reject_low = false;
	KUNIT_ASSERT_GT(test, devfreq_test_switch(df, DEVFREQ_GOV_POWERSAVE), 0);
	KUNIT_EXPECT_EQ(test, ctx->freq, TEST_FREQ_LOW);
}

static void devfreq_test_qos(struct kunit *test)
{
	struct devfreq_test_ctx *ctx = test->priv;
	struct devfreq *df = ctx->df;

	KUNIT_ASSERT_GE(test, dev_pm_qos_update_request(&df->user_max_freq_req,
						       TEST_FREQ_LOW / HZ_PER_KHZ), 0);
	KUNIT_EXPECT_EQ(test, ctx->freq, TEST_FREQ_LOW);
	KUNIT_ASSERT_GE(test, dev_pm_qos_update_request(&df->user_max_freq_req,
						       PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE), 0);
	KUNIT_EXPECT_EQ(test, ctx->freq, TEST_FREQ_HIGH);
	KUNIT_ASSERT_GT(test, devfreq_test_switch(df, DEVFREQ_GOV_POWERSAVE), 0);
	KUNIT_ASSERT_GE(test, dev_pm_qos_update_request(&df->user_min_freq_req,
						       TEST_FREQ_HIGH / HZ_PER_KHZ), 0);
	KUNIT_EXPECT_EQ(test, ctx->freq, TEST_FREQ_HIGH);
	KUNIT_ASSERT_GE(test, dev_pm_qos_update_request(&df->user_min_freq_req, 0), 0);
	KUNIT_EXPECT_EQ(test, ctx->freq, TEST_FREQ_LOW);
}

static void devfreq_test_nested_suspend(struct kunit *test)
{
	struct devfreq_test_ctx *ctx = test->priv;
	struct devfreq *df = ctx->df;

	/* System and device PM can both hold the same devfreq instance. */
	ctx->profile.get_dev_status = devfreq_test_status;
	KUNIT_ASSERT_GT(test, devfreq_test_switch(df, DEVFREQ_GOV_SIMPLE_ONDEMAND), 0);
	KUNIT_ASSERT_FALSE(test, df->stop_polling);
	KUNIT_ASSERT_EQ(test, devfreq_suspend_device(df), 0);
	KUNIT_ASSERT_EQ(test, devfreq_suspend_device(df), 0);
	KUNIT_EXPECT_TRUE(test, df->stop_polling);
	KUNIT_ASSERT_EQ(test, devfreq_resume_device(df), 0);
	KUNIT_EXPECT_TRUE(test, df->stop_polling);
	KUNIT_ASSERT_EQ(test, devfreq_resume_device(df), 0);
	KUNIT_EXPECT_FALSE(test, df->stop_polling);
	KUNIT_EXPECT_EQ(test, atomic_read(&df->suspend_count), 0);
}

static struct kunit_case devfreq_test_cases[] = {
	KUNIT_CASE(devfreq_test_governors),
	KUNIT_CASE(devfreq_test_rollback),
	KUNIT_CASE(devfreq_test_qos),
	KUNIT_CASE(devfreq_test_nested_suspend),
	{}
};

static struct kunit_suite devfreq_test_suite = {
	.name = "devfreq-policy",
	.init = devfreq_test_init,
	.test_cases = devfreq_test_cases,
};
kunit_test_suite(devfreq_test_suite);
