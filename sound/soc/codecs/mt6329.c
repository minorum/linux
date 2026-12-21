// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6329 stereo Class D amplifier */
#include <linux/delay.h>
#include <linux/mfd/mt6329.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/soc.h>

#define SPK_CLK_PDN		BIT(1)
#define SPK_THERMAL		BIT(6)
#define SPK_ENABLE		BIT(0)
#define SPK_D_OC_ENABLE		BIT(7)
#define SPK_OC_SHUTDOWN		BIT(4)
#define SPK_VOLUME		GENMASK(2, 0)
#define SPK_GAIN_MASK		(SPK_D_OC_ENABLE | SPK_OC_SHUTDOWN | SPK_VOLUME)
#define SPK_GAIN_ON		(SPK_D_OC_ENABLE | SPK_OC_SHUTDOWN | 4)
#define SPK_GAIN_IDLE		3
#define SPK_OC_STATUS		GENMASK(3, 0)
#define SPK_OC_FILTERED		GENMASK(1, 0)

struct mt6329_speaker {
	struct device *dev;
	struct regmap *power;
	struct regmap *bank;
	struct mutex lock;
	struct delayed_work monitor;
	unsigned long deadline;
	bool active;
	bool fault;
};

static const struct {
	unsigned int ctl;
	unsigned int gain;
	unsigned int oc;
	unsigned int sel;
} mt6329_channels[] = {
	{ MT6329_BANK1_SPK_L, MT6329_BANK1_SPK_GAIN_L,
	  MT6329_BANK1_SPK_OC_L, MT6329_BANK1_SPK_SEL_L },
	{ MT6329_BANK1_SPK_R, MT6329_BANK1_SPK_GAIN_R,
	  MT6329_BANK1_SPK_OC_R, MT6329_BANK1_SPK_SEL_R },
};

static int mt6329_speaker_check(struct mt6329_speaker *spk, bool on)
{
	unsigned int i, val;
	int ret;

	ret = regmap_read(spk->power, MT6329_OCSTATUS2, &val);
	if (ret || (val & SPK_OC_STATUS))
		return ret ?: -EIO;

	/* The gauge also owns fields in this clock register. */
	ret = regmap_read(spk->bank, 0x15, &val);
	if (ret || (val & SPK_CLK_PDN))
		return ret ?: -EBUSY;

	for (i = 0; i < ARRAY_SIZE(mt6329_channels); i++) {
		ret = regmap_read(spk->bank, mt6329_channels[i].oc, &val);
		if (ret || (val & SPK_OC_FILTERED))
			return ret ?: -EIO;
		ret = regmap_read(spk->bank, mt6329_channels[i].ctl, &val);
		if (ret || val != (SPK_THERMAL | (on ? SPK_ENABLE : 0)))
			return ret ?: -EBUSY;
		ret = regmap_read(spk->bank, mt6329_channels[i].gain, &val);
		if (ret || val != (on ? SPK_GAIN_ON : SPK_GAIN_IDLE))
			return ret ?: -EBUSY;
		/* Normal speaker input, no receiver or forced enable. */
		ret = regmap_read(spk->bank, mt6329_channels[i].sel, &val);
		if (ret || val != 0x14)
			return ret ?: -EBUSY;
	}

	return 0;
}

static int mt6329_speaker_set(struct mt6329_speaker *spk, unsigned int reg,
			      unsigned int mask, unsigned int bits)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(spk->bank, reg, mask, bits);
	if (ret)
		return ret;
	ret = regmap_read(spk->bank, reg, &val);
	if (ret)
		return ret;
	return (val & mask) == bits ? 0 : -EIO;
}

static int mt6329_speaker_off(struct mt6329_speaker *spk)
{
	unsigned int i, attempt;
	int ret = 0;

	if (!spk->active)
		return 0;

	/*
	 * Try both outputs even after a bus error. Leave protection armed
	 * if either output cannot be confirmed off.
	 */
	for (attempt = 0; attempt < 3; attempt++) {
		ret = 0;
		for (i = 0; i < ARRAY_SIZE(mt6329_channels); i++)
			if (mt6329_speaker_set(spk, mt6329_channels[i].ctl, SPK_ENABLE, 0))
				ret = -EIO;
		if (!ret)
			break;
	}
	if (!ret) {
		for (i = 0; i < ARRAY_SIZE(mt6329_channels); i++)
			if (mt6329_speaker_set(spk, mt6329_channels[i].gain,
					       SPK_GAIN_MASK, SPK_GAIN_IDLE))
				ret = -EIO;
		if (!ret)
			spk->active = false;
	}
	if (!ret)
		ret = mt6329_speaker_check(spk, false);
	if (ret)
		spk->fault = true;

	return ret;
}

static int mt6329_speaker_on(struct mt6329_speaker *spk)
{
	unsigned int i;
	int ret;

	if (spk->fault)
		return -EIO;
	if (spk->active)
		return -EBUSY;
	ret = mt6329_speaker_check(spk, false);
	if (ret)
		return ret;

	spk->active = true;
	for (i = 0; i < ARRAY_SIZE(mt6329_channels); i++) {
		ret = mt6329_speaker_set(spk, mt6329_channels[i].gain,
					 SPK_GAIN_MASK, SPK_GAIN_ON);
		if (ret)
			goto stop;
	}
	for (i = 0; i < ARRAY_SIZE(mt6329_channels); i++) {
		ret = mt6329_speaker_set(spk, mt6329_channels[i].ctl, SPK_ENABLE, SPK_ENABLE);
		if (ret)
			goto stop;
	}

	/* Both channels need 55 ms to settle before the first sample. */
	for (i = 0; i < 5; i++) {
		fsleep(11000);
		ret = mt6329_speaker_check(spk, true);
		if (ret)
			goto stop;
	}
	return 0;

stop:
	spk->fault = true;
	mt6329_speaker_off(spk);
	return ret;
}

static void mt6329_speaker_monitor(struct work_struct *work)
{
	struct mt6329_speaker *spk = container_of(to_delayed_work(work),
						 struct mt6329_speaker, monitor);
	int ret;

	guard(mutex)(&spk->lock);
	if (!spk->active)
		return;

	ret = mt6329_speaker_check(spk, true);
	if (IS_ENABLED(CONFIG_SND_SOC_MT8377_GUARDED) && time_after_eq(jiffies, spk->deadline))
		ret = -ETIMEDOUT;
	if (ret || spk->fault) {
		int off = mt6329_speaker_off(spk);

		spk->fault = true;
		dev_err_ratelimited(spk->dev, "Speaker fault %d, shutdown %d\n", ret, off);
	}
	if (spk->active)
		schedule_delayed_work(&spk->monitor, msecs_to_jiffies(25));
}

static int mt6329_speaker_stop(struct mt6329_speaker *spk)
{
	int ret;

	cancel_delayed_work_sync(&spk->monitor);
	guard(mutex)(&spk->lock);
	ret = mt6329_speaker_off(spk);
	if (spk->active)
		schedule_delayed_work(&spk->monitor, msecs_to_jiffies(25));
	return ret;
}

static int mt6329_speaker_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *c = snd_soc_dapm_to_component(w->dapm);
	struct mt6329_speaker *spk = snd_soc_component_get_drvdata(c);
	int ret;

	if (event == SND_SOC_DAPM_PRE_PMD)
		return mt6329_speaker_stop(spk);

	guard(mutex)(&spk->lock);
	spk->deadline = jiffies + msecs_to_jiffies(950);
	ret = mt6329_speaker_on(spk);
	if (spk->active)
		schedule_delayed_work(&spk->monitor, msecs_to_jiffies(25));
	return ret;
}

static int mt6329_speaker_status(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct mt6329_speaker *spk = snd_soc_component_get_drvdata(c);

	guard(mutex)(&spk->lock);
	if (spk->fault)
		return -EIO;
	value->value.integer.value[0] = spk->active;
	return 0;
}

static const struct snd_kcontrol_new mt6329_speaker_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Speaker Amplifier Active",
		.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = snd_ctl_boolean_mono_info,
		.get = mt6329_speaker_status,
	},
};

static const struct snd_kcontrol_new mt6329_speaker_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_soc_dapm_widget mt6329_speaker_widgets[] = {
	SND_SOC_DAPM_INPUT("SPKIN"),
	SND_SOC_DAPM_SWITCH_E("Speaker Playback", SND_SOC_NOPM, 0, 0, &mt6329_speaker_switch,
			      mt6329_speaker_event, SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPKOUT"),
};

static const struct snd_soc_dapm_route mt6329_speaker_routes[] = {
	{ "Speaker Playback", "Switch", "SPKIN" },
	{ "SPKOUT", NULL, "Speaker Playback" },
};

static const struct snd_soc_component_driver mt6329_speaker_component = {
	.controls = mt6329_speaker_controls,
	.num_controls = ARRAY_SIZE(mt6329_speaker_controls),
	.dapm_widgets = mt6329_speaker_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6329_speaker_widgets),
	.dapm_routes = mt6329_speaker_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6329_speaker_routes),
};

static void mt6329_speaker_shutdown(struct platform_device *pdev)
{
	struct mt6329_speaker *spk = platform_get_drvdata(pdev);

	mt6329_speaker_stop(spk);
	cancel_delayed_work_sync(&spk->monitor);
}

static int mt6329_speaker_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6329_speaker *spk;

	spk = devm_kzalloc(dev, sizeof(*spk), GFP_KERNEL);
	if (!spk)
		return -ENOMEM;

	spk->dev = dev;
	spk->bank = dev_get_regmap(dev->parent, "bank1");
	spk->power = dev_get_regmap(dev->parent, "power");
	if (!spk->bank || !spk->power)
		return -ENODEV;

	mutex_init(&spk->lock);
	INIT_DELAYED_WORK(&spk->monitor, mt6329_speaker_monitor);
	platform_set_drvdata(pdev, spk);

	return devm_snd_soc_register_component(dev, &mt6329_speaker_component, NULL, 0);
}

static const struct of_device_id mt6329_speaker_of_match[] = {
	{ .compatible = "mediatek,mt6329-speaker" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6329_speaker_of_match);

static struct platform_driver mt6329_speaker_driver = {
	.driver = {
		.name = "mt6329-speaker",
		.of_match_table = mt6329_speaker_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = mt6329_speaker_probe,
	.remove = mt6329_speaker_shutdown,
	.shutdown = mt6329_speaker_shutdown,
};
module_platform_driver(mt6329_speaker_driver);

MODULE_DESCRIPTION("MediaTek MT6329 Class D speaker amplifier");
MODULE_LICENSE("GPL");
