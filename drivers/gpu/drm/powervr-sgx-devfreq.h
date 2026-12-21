/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __POWERVR_SGX_DEVFREQ_H
#define __POWERVR_SGX_DEVFREQ_H

#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/of.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/units.h>

struct sgx_devfreq_ops {
	/* A driver retaining published GPU memory may veto every transition. */
	bool supports_cooling;
	config_clks_t config_clks;
	int (*get_cur_freq)(struct device *dev, unsigned long *freq);
	int (*get_dev_status)(struct device *dev, struct devfreq_dev_status *stat);
};

#if IS_ENABLED(CONFIG_PM_DEVFREQ) && IS_ENABLED(CONFIG_ARCH_MEDIATEK)
/* The identification and render drivers are mutually exclusive. */
static int sgx_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct dev_pm_opp *opp;
	unsigned long max_khz;
	int ret;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	/*
	 * Devfreq clamps before rounding to an OPP. A request still inside
	 * the kHz limit (e.g. 166834000 Hz) can round up past the last
	 * eligible OPP (166833333 Hz). Apply the ceiling to the result too.
	 */
	max_khz = dev_pm_qos_read_value(dev, DEV_PM_QOS_MAX_FREQUENCY);
	if (DIV_ROUND_UP(*freq, HZ_PER_KHZ) > max_khz) {
		dev_pm_opp_put(opp);
		*freq = max_khz * HZ_PER_KHZ;
		opp = devfreq_recommended_opp(dev, freq, DEVFREQ_FLAG_LEAST_UPPER_BOUND);
		if (IS_ERR(opp))
			return PTR_ERR(opp);
	}

	*freq = dev_pm_opp_get_freq(opp);
	ret = dev_pm_opp_set_opp(dev, opp);
	dev_pm_opp_put(opp);
	return ret;
}

static void sgx_devfreq_cooling_unregister(void *data)
{
	devfreq_cooling_unregister(data);
}

static int sgx_devfreq_init(struct device *dev, struct clk *clk,
			    const struct sgx_devfreq_ops *ops)
{
	static const char * const clocks[] = { NULL, NULL };
	struct dev_pm_opp_config config = {
		.clk_names = clocks,
		.config_clks = ops->config_clks,
	};
	struct devfreq_dev_profile *profile;
	struct thermal_cooling_device *cooling;
	struct dev_pm_opp *opp;
	struct devfreq *df;
	unsigned long rate, freq = 0;
	int count, ret;

	if (!of_property_present(dev->of_node, "operating-points-v2"))
		return 0;

	rate = clk_get_rate(clk);
	if (!rate && IS_ENABLED(CONFIG_DRM_POWERVR_SGX_TIMER_RATE_TEST))
		return 0;

	/* Only the first clock, the core, changes with the OPP. */
	ret = devm_pm_opp_set_config(dev, &config);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot configure GPU clock\n");
	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot load GPU operating points\n");

	/* Check the table while the GPU clock is still unprepared. */
	count = dev_pm_opp_get_opp_count(dev);
	if (count < 1)
		return dev_err_probe(dev, count ?: -ENODEV, "No GPU operating points\n");
	while (count--) {
		opp = dev_pm_opp_find_freq_ceil(dev, &freq);
		if (IS_ERR(opp))
			return PTR_ERR(opp);
		dev_pm_opp_put(opp);
		if (clk_round_rate(clk, freq) != freq)
			return dev_err_probe(dev, -EINVAL, "Unsupported GPU rate %lu\n", freq);
		freq++;
	}
	opp = dev_pm_opp_find_freq_exact(dev, rate, true);
	if (IS_ERR(opp))
		return dev_err_probe(dev, PTR_ERR(opp), "Missing GPU rate %lu\n", rate);
	dev_pm_opp_put(opp);

	profile = devm_kzalloc(dev, sizeof(*profile), GFP_KERNEL);
	if (!profile)
		return -ENOMEM;
	profile->initial_freq = rate;
	profile->target = sgx_devfreq_target;
	/* Report the clock selection even if a governor request failed. */
	profile->get_cur_freq = ops->get_cur_freq;
	if (ops->get_dev_status) {
		profile->get_dev_status = ops->get_dev_status;
		profile->polling_ms = 10;
		profile->timer = DEVFREQ_TIMER_DELAYED;
	}
	df = devm_devfreq_add_device(dev, profile, DEVFREQ_GOV_PERFORMANCE, NULL);
	if (IS_ERR(df))
		return dev_err_probe(dev, PTR_ERR(df), "Cannot register GPU devfreq\n");

	if (!IS_ENABLED(CONFIG_DEVFREQ_THERMAL) || !ops->supports_cooling ||
	    !of_property_present(dev->of_node, "#cooling-cells"))
		return 0;

	cooling = of_devfreq_cooling_register(dev->of_node, df);
	if (IS_ERR(cooling))
		return dev_err_probe(dev, PTR_ERR(cooling), "Cannot register GPU cooling\n");

	return devm_add_action_or_reset(dev, sgx_devfreq_cooling_unregister, cooling);
}
#else
static inline int sgx_devfreq_init(struct device *dev, struct clk *clk,
			    const struct sgx_devfreq_ops *ops)
{
	return 0;
}
#endif
#endif
