// SPDX-License-Identifier: GPL-2.0-only
/* Modecom FreeTAB 8001 3G+ sound card */
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/jack.h>
#include <sound/soc.h>

struct modecom_audio {
	struct snd_soc_card card;
	struct snd_soc_jack hp_jack;
	struct snd_soc_jack_gpio hp_gpio;
	struct snd_soc_dai_link links[2];
	struct snd_soc_dai_link_component cpus[2];
	struct snd_soc_dai_link_component platform;
	struct snd_soc_dai_link_component codec;
};

static const struct snd_kcontrol_new modecom_hp_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_soc_dapm_widget modecom_widgets[] = {
	SND_SOC_DAPM_SPK("Speakers", NULL),
	SND_SOC_DAPM_HP("Headphones", NULL),
	SND_SOC_DAPM_SWITCH("Headphone Playback", SND_SOC_NOPM, 0, 0,
			    &modecom_hp_switch),
};

static const struct snd_soc_dapm_route modecom_routes[] = {
	{ "SPKIN", NULL, "LINEOUT" },
	{ "Speakers", NULL, "SPKOUT" },
	{ "Headphone Playback", "Switch", "LINEOUT" },
	{ "Headphones", NULL, "Headphone Playback" },
};

static struct snd_soc_jack_pin modecom_hp_pins[] = {
	{ .pin = "Headphones", .mask = SND_JACK_HEADPHONE },
	{ .pin = "Speakers", .mask = SND_JACK_HEADPHONE, .invert = true },
};

/*
 * Headset microphone (AIN3/ACCDET) is not yet qualified, so reject capture
 * while a jack is inserted. Playback is allowed on both paths because
 * modecom_hp_pins disables Speakers while Headphones are inserted.
 */
static int modecom_check_jack(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct modecom_audio *audio = snd_soc_card_to_priv(rtd->card);
	int inserted;

	if (!audio->hp_gpio.desc)
		return -ENODEV;

	inserted = gpiod_get_value_cansleep(audio->hp_gpio.desc);
	if (inserted < 0)
		return inserted;

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE && inserted)
		return -EBUSY;

	return 0;
}

static const struct snd_soc_ops modecom_analog_ops = {
	.startup = modecom_check_jack,
	.prepare = modecom_check_jack,
};

static int modecom_audio_late_probe(struct snd_soc_card *card)
{
	struct modecom_audio *audio = snd_soc_card_to_priv(card);
	int ret;

	ret = snd_soc_card_jack_new_pins(card, "Headphone Jack",
					 SND_JACK_HEADPHONE, &audio->hp_jack,
					 modecom_hp_pins,
					 ARRAY_SIZE(modecom_hp_pins));
	if (ret)
		return ret;

	audio->hp_gpio = (struct snd_soc_jack_gpio) {
		.name = "hp-det",
		.report = SND_JACK_HEADPHONE,
		.debounce_time = 200,
	};

	return snd_soc_jack_add_gpiods(card->dev, &audio->hp_jack, 1,
				       &audio->hp_gpio);
}

static void modecom_audio_put(void *node)
{
	of_node_put(node);
}

static int modecom_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct of_phandle_args args = {};
	struct modecom_audio *audio;
	struct device_node *node;
	unsigned int i;
	int ret;

	audio = devm_kzalloc(dev, sizeof(*audio), GFP_KERNEL);
	if (!audio)
		return -ENOMEM;

	node = of_parse_phandle(dev->of_node, "audio-controller", 0);
	if (!node)
		return -EINVAL;
	ret = devm_add_action_or_reset(dev, modecom_audio_put, node);
	if (ret)
		return ret;

	args.np = node;
	args.args_count = 1;
	for (i = 0; i < ARRAY_SIZE(audio->cpus); i++) {
		args.args[0] = i;
		ret = snd_soc_get_dlc(&args, &audio->cpus[i]);
		if (ret)
			return dev_err_probe(dev, ret, "Missing AFE DAI %u\n", i);
	}
	audio->platform.of_node = node;
	node = of_parse_phandle(dev->of_node, "audio-codec", 0);
	if (!node)
		return -EINVAL;
	ret = devm_add_action_or_reset(dev, modecom_audio_put, node);
	if (ret)
		return ret;
	args.np = node;
	args.args_count = 0;
	ret = snd_soc_get_dlc(&args, &audio->codec);
	if (ret)
		return dev_err_probe(dev, ret, "Missing codec DAI\n");

	audio->links[0] = (struct snd_soc_dai_link) {
		.name = "MT8377 PCM",
		.stream_name = "Internal loopback",
		.cpus = &audio->cpus[0],
		.num_cpus = 1,
		.platforms = &audio->platform,
		.num_platforms = 1,
		.codecs = &snd_soc_dummy_dlc,
		.num_codecs = 1,
		.symmetric_rate = 1,
	};
	audio->links[1] = (struct snd_soc_dai_link) {
		.name = "MT8377 Analog",
		.stream_name = "Analog",
		.id = 1,
		.cpus = &audio->cpus[1],
		.num_cpus = 1,
		.platforms = &audio->platform,
		.num_platforms = 1,
		.codecs = &audio->codec,
		.num_codecs = 1,
		.ignore_pmdown_time = 1,
		.ops = &modecom_analog_ops,
	};
	audio->card = (struct snd_soc_card) {
		.owner = THIS_MODULE,
		.dev = dev,
		.name = "FreeTAB",
		.dai_link = audio->links,
		.num_links = ARRAY_SIZE(audio->links),
		.dapm_widgets = modecom_widgets,
		.num_dapm_widgets = ARRAY_SIZE(modecom_widgets),
		.dapm_routes = modecom_routes,
		.num_dapm_routes = ARRAY_SIZE(modecom_routes),
		.late_probe = modecom_audio_late_probe,
	};
	snd_soc_card_set_priv(&audio->card, audio);
	ret = snd_soc_card_of_parse_aux_devs(&audio->card, "aux-devs");
	if (ret)
		return dev_err_probe(dev, ret, "Missing speaker amplifier\n");

	return devm_snd_soc_register_card(dev, &audio->card);
}

static const struct of_device_id modecom_audio_match[] = {
	{ .compatible = "modecom,freetab8001-audio" },
	{}
};
MODULE_DEVICE_TABLE(of, modecom_audio_match);

static struct platform_driver modecom_audio_driver = {
	.driver = {
		.name = "mt8377-modecom",
		.of_match_table = modecom_audio_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = modecom_audio_probe,
};
module_platform_driver(modecom_audio_driver);

MODULE_DESCRIPTION("Modecom FreeTAB 8001 sound card");
MODULE_LICENSE("GPL");
