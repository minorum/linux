// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT8377 analog audio in the baseband register space */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <sound/soc.h>

#define ABB_FIRST		0x100
#define AUD_ZCD			0x300
#define AUD_GAIN_L		0x304
#define AUD_GAIN_R		0x308
#define AUD_DAC			0x30c
#define AUD_MUX			0x314
#define AUD_OUTPUT_BIAS		0x318
#define AUD_OUTPUT_START	0x31c
#define AUD_PROTECT		0x320
#define AUD_FIFO		0x324
#define AUD_SCRAMBLER		0x328
#define AUD_DEPOP		0x344
#define AUD_STEREO		0x338
#define AUD_PREAMP_GAIN		0x380
#define AUD_PREAMP_L		0x384
#define AUD_PREAMP_R		0x388
#define AUD_ADC			0x38c
#define AUD_ADC_TEST		0x390
#define AUD_ADC_CLK		0x3ac
#define AUD_MICBIAS		0x3b8
#define AUD_NCP0		0x400
#define AUD_NCP1		0x404
#define AUD_LDO0		0x440
#define AUD_LDO1		0x444
#define AUD_LDO2		0x448
#define AUD_BIAS0		0x480
#define AUD_BIAS1		0x484
#define AUD_REG1		0x4c4

#define PREAMP_AIN1		(BIT(12) | BIT(8))
#define MICBIAS_1V9		BIT(15)
#define PREAMP_GAIN_12DB	0x1a1a

struct mt8377_adda {
	struct device *dev;
	void __iomem *base;
	struct regulator *va2;
	struct mutex lock;
	struct delayed_work cutoff;
	bool active;
	bool playback;
	bool fault;
};

struct mt8377_setting {
	u16 reg;
	u16 value;
	u16 mask;
	u16 delay_us;
};

#define AUDIO_CTL(reg, value, mask, delay)	{ reg, value, mask, delay }

static const struct mt8377_setting mt8377_mic_on[] = {
	AUDIO_CTL(AUD_ADC,		0xcc00,	0xffff,	200),
	AUDIO_CTL(AUD_PREAMP_L,		PREAMP_AIN1, 0xffff, 0),
	AUDIO_CTL(AUD_PREAMP_R,		PREAMP_AIN1, 0xffff, 0),
	AUDIO_CTL(AUD_LDO1,		0x3000,	0xffff,	0),
	AUDIO_CTL(AUD_LDO2,		0x0013,	0x0013,	0),
	AUDIO_CTL(AUD_ADC_CLK,		0x8000,	0xffff,	200),
	AUDIO_CTL(AUD_PREAMP_GAIN,	PREAMP_GAIN_12DB, 0x3f3f, 0),
	AUDIO_CTL(AUD_MICBIAS,		MICBIAS_1V9, 0xb000, 0),
	AUDIO_CTL(AUD_STEREO,		0x00c0,	0xc0c0,	200),
	AUDIO_CTL(AUD_NCP0,		0x102b,	0xffff,	0),
	AUDIO_CTL(AUD_NCP1,		0x0600,	0x0e00,	0),
	AUDIO_CTL(AUD_LDO0,		0x1030,	0x1fff,	0),
	AUDIO_CTL(AUD_LDO1,		0x3010,	0xffff,	0),
	AUDIO_CTL(AUD_REG1,		0x0001,	0x0001,	200),
};

/* Restore the measured idle configuration even after a partial power-up. */
static const struct mt8377_setting mt8377_mic_off[] = {
	AUDIO_CTL(AUD_LDO1,		0x0000,	0xffff,	0),
	AUDIO_CTL(AUD_LDO2,		0x0000,	0x0013,	0),
	AUDIO_CTL(AUD_ADC_CLK,		0x0000,	0xffff,	0),
	AUDIO_CTL(AUD_STEREO,		0x0000,	0xc0c0,	200),
	AUDIO_CTL(AUD_PREAMP_GAIN,	0x0000,	0x3f3f,	0),
	AUDIO_CTL(AUD_MICBIAS,		0x0000,	0xb000,	0),
	AUDIO_CTL(AUD_ADC,		0x4400,	0xffff,	200),
	AUDIO_CTL(AUD_NCP0,		0x002b,	0xffff,	0),
	AUDIO_CTL(AUD_NCP1,		0x0e00,	0x0e00,	0),
	AUDIO_CTL(AUD_LDO0,		0x0000,	0x1fff,	0),
	AUDIO_CTL(AUD_REG1,		0x0000,	0x0001,	0),
	AUDIO_CTL(AUD_PREAMP_L,		0x0000,	0xffff,	0),
	AUDIO_CTL(AUD_PREAMP_R,		0x0000,	0xffff,	0),
	AUDIO_CTL(AUD_ADC,		0x0000,	0xffff,	0),
	AUDIO_CTL(AUD_ADC_CLK,		0x4000,	0xffff,	0),
};

/*
 * Use the audio DAC input with both level controls at -32 dB. The
 * short-circuit disable bits in AUD_PROTECT must remain clear.
 */
static const struct mt8377_setting mt8377_dac_on[] = {
	AUDIO_CTL(AUD_MUX,		0x0440,	0x0ff0,	0),
	AUDIO_CTL(AUD_GAIN_L,		0x2c2c,	0x3f3f,	0),
	AUDIO_CTL(AUD_GAIN_R,		0x002c,	0x003f,	0),
	AUDIO_CTL(AUD_NCP0,		0x102b,	0xffff,	0),
	AUDIO_CTL(AUD_NCP1,		0x0000,	0x0e00,	0),
	AUDIO_CTL(AUD_LDO0,		0x1030,	0x1fff,	0),
	AUDIO_CTL(AUD_LDO1,		0x3010,	0xffff,	0),
	AUDIO_CTL(AUD_LDO2,		0x0011,	0x0011,	0),
	AUDIO_CTL(AUD_BIAS0,		0x3d30,	0xffff,	0),
	AUDIO_CTL(AUD_REG1,		0x0001,	0x0001,	0),
	AUDIO_CTL(AUD_MUX,		0x0000,	0xfff0,	0),
	AUDIO_CTL(AUD_ZCD,		0x0200,	0x0f00,	0),
	AUDIO_CTL(AUD_OUTPUT_BIAS,	0x0a33,	0x0fff,	0),
	AUDIO_CTL(AUD_STEREO,		0x00c0,	0x00c0,	0),
	AUDIO_CTL(AUD_SCRAMBLER,	0x01a1,	0xffff,	0),
	AUDIO_CTL(AUD_FIFO,		0x0052,	0xfffe,	1),
	AUDIO_CTL(AUD_FIFO,		0x0001,	0x0001,	0),
	AUDIO_CTL(AUD_DAC,		0x0040,	0x00f2,	0),
	AUDIO_CTL(AUD_DEPOP,		0x10c8,	0xffff,	10),
	AUDIO_CTL(AUD_DAC,		0x01f0,	0x01f0,	10),
	AUDIO_CTL(AUD_MUX,		0x0440,	0x0ff0,	0),
	AUDIO_CTL(AUD_DEPOP,		0x0008,	0xffff,	0),
	AUDIO_CTL(AUD_DAC,		0x01b0,	0x01f0,	0),
	AUDIO_CTL(AUD_ZCD,		0x0003,	0x0043,	100),
};

/* Disconnect the outputs before removing the bias and pump. */
static const struct mt8377_setting mt8377_dac_off[] = {
	AUDIO_CTL(AUD_MUX,		0x0000,	0xfff0,	0),
	AUDIO_CTL(AUD_DAC,		0x0000,	0x01f0,	0),
	AUDIO_CTL(AUD_DAC,		0x0002,	0x0002,	10),
	AUDIO_CTL(AUD_REG1,		0x0000,	0x0001,	0),
	AUDIO_CTL(AUD_NCP1,		0x0800,	0x0e00,	0),
	AUDIO_CTL(AUD_NCP0,		0x0000,	0x1000,	0),
	AUDIO_CTL(AUD_LDO2,		0x0000,	0x0013,	0),
	AUDIO_CTL(AUD_FIFO,		0x0008,	0x000b,	0),
	AUDIO_CTL(AUD_LDO1,		0x0000,	0x0010,	0),
	AUDIO_CTL(AUD_STEREO,		0x0000,	0x00c0,	100),
	AUDIO_CTL(AUD_DEPOP,		0x0000,	0xffff,	0),
	AUDIO_CTL(AUD_OUTPUT_BIAS,	0x0533,	0x0fff,	0),
	AUDIO_CTL(AUD_SCRAMBLER,	0x0000,	0xffff,	0),
	AUDIO_CTL(AUD_FIFO,		0x0058,	0xffff,	0),
	AUDIO_CTL(AUD_BIAS0,		0x2920,	0xffff,	0),
	AUDIO_CTL(AUD_NCP1,		0x0e00,	0x0e00,	0),
	AUDIO_CTL(AUD_LDO1,		0x0000,	0xffff,	0),
	AUDIO_CTL(AUD_LDO0,		0x0000,	0x1fff,	0),
	AUDIO_CTL(AUD_ZCD,		0x0000,	0x0f43,	0),
	AUDIO_CTL(AUD_GAIN_L,		0x3f3f,	0x3f3f,	0),
	AUDIO_CTL(AUD_GAIN_R,		0x003f,	0x003f,	0),
};

static const struct {
	u16 reg;
	u16 value;
} mt8377_quiet[] = {
	{ ABB_FIRST, 0xffe0 }, { AUD_ZCD, 0 }, { AUD_GAIN_L, 0x3f3f },
	{ AUD_GAIN_R, 0x3f }, { AUD_DAC, 2 }, { AUD_MUX, 0 },
	{ AUD_OUTPUT_BIAS, 0x0533 }, { AUD_OUTPUT_START, 0x3f },
	{ AUD_PROTECT, 0 }, { AUD_FIFO, 0x58 }, { AUD_SCRAMBLER, 0 },
	{ AUD_DEPOP, 0 },
	{ AUD_STEREO, 0 }, { AUD_ADC, 0 }, { AUD_ADC_TEST, 0 },
	{ AUD_PREAMP_L, 0 }, { AUD_PREAMP_R, 0 }, { AUD_PREAMP_GAIN, 0 },
	{ AUD_MICBIAS, 0 }, { AUD_ADC_CLK, 0x4000 },
	{ AUD_NCP0, 0x2b }, { AUD_NCP1, 0xe00 },
	{ AUD_LDO0, 0 }, { AUD_LDO1, 0 }, { AUD_LDO2, 0 },
	{ AUD_BIAS0, 0x2920 }, { AUD_BIAS1, 0 }, { AUD_REG1, 0 },
};

static int mt8377_check_idle(struct mt8377_adda *codec)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt8377_quiet); i++) {
		u16 reg = mt8377_quiet[i].reg;
		u32 val = readl(codec->base + (reg - ABB_FIRST));

		if (val != mt8377_quiet[i].value) {
			dev_err(codec->dev, "Unexpected idle state at %#x (%#x)\n", reg, val);
			return -EBUSY;
		}
	}
	return 0;
}

/* The AP port uses 32-bit accesses at a four-byte stride. */
static int mt8377_apply(struct mt8377_adda *codec, const struct mt8377_setting *steps,
			size_t count, bool powering_up)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < count; i++) {
		const struct mt8377_setting *step = &steps[i];
		void __iomem *addr = codec->base + (step->reg - ABB_FIRST);
		u32 old = readl(addr);
		u32 next = (old & ~step->mask) | step->value;
		u32 val;

		if (next != old)
			writel(next, addr);
		val = readl(addr);
		if (!powering_up && ((val ^ next) & step->mask)) {
			writel(next, addr);
			val = readl(addr);
		}
		if ((val ^ next) & step->mask) {
			dev_err(codec->dev, "Audio control %#x read %#x, expected %#x\n",
				step->reg, val, next);
			ret = -EIO;
			if (powering_up)
				break;
		}
		if (step->delay_us)
			fsleep(step->delay_us);
	}

	return ret;
}

static int mt8377_adda_power_down(struct mt8377_adda *codec)
{
	int ret, idle;

	if (!codec->active)
		return 0;

	if (codec->playback)
		ret = mt8377_apply(codec, mt8377_dac_off, ARRAY_SIZE(mt8377_dac_off), false);
	else
		ret = mt8377_apply(codec, mt8377_mic_off, ARRAY_SIZE(mt8377_mic_off), false);
	idle = mt8377_check_idle(codec);
	if (idle) {
		codec->fault = true;
		/* Preserve the shared supply and allow shutdown to try again. */
		return idle;
	}
	codec->active = false;
	if (regulator_disable(codec->va2))
		ret = -EIO;
	if (ret)
		codec->fault = true;

	return ret;
}

static void mt8377_cutoff(struct work_struct *work)
{
	struct mt8377_adda *codec = container_of(to_delayed_work(work), struct mt8377_adda,
						  cutoff);

	guard(mutex)(&codec->lock);
	if (codec->active) {
		mt8377_adda_power_down(codec);
		codec->fault = true;
		dev_err(codec->dev, "Analog timeout\n");
	}
}

static int mt8377_adda_prepare(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct mt8377_adda *codec = snd_soc_component_get_drvdata(dai->component);
	int ret;

	guard(mutex)(&codec->lock);
	if (codec->fault)
		return -EIO;
	if (codec->active)
		return 0;
	if (regulator_is_enabled(codec->va2) != 1 ||
	    regulator_get_voltage(codec->va2) != 2500000)
		return -EBUSY;

	ret = regulator_enable(codec->va2);
	if (ret)
		return ret;
	ret = mt8377_check_idle(codec);
	if (ret) {
		regulator_disable(codec->va2);
		return ret;
	}

	codec->playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	codec->active = true;
	if (IS_ENABLED(CONFIG_SND_SOC_MT8377_GUARDED))
		schedule_delayed_work(&codec->cutoff, msecs_to_jiffies(1300));
	if (codec->playback)
		ret = mt8377_apply(codec, mt8377_dac_on, ARRAY_SIZE(mt8377_dac_on), true);
	else
		ret = mt8377_apply(codec, mt8377_mic_on, ARRAY_SIZE(mt8377_mic_on), true);
	if (ret) {
		codec->fault = true;
		mt8377_adda_power_down(codec);
	}
	return ret;
}

static int mt8377_adda_hw_free(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct mt8377_adda *codec = snd_soc_component_get_drvdata(dai->component);

	cancel_delayed_work_sync(&codec->cutoff);
	guard(mutex)(&codec->lock);
	return mt8377_adda_power_down(codec);
}

static const struct snd_soc_dai_ops mt8377_adda_ops = {
	.prepare = mt8377_adda_prepare,
	.hw_free = mt8377_adda_hw_free,
};

static struct snd_soc_dai_driver mt8377_adda_dai = {
	.name = "mt8377-adda",
	.ops = &mt8377_adda_ops,
	.playback = {
		.stream_name = "DAC Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name = "ADC",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

static const struct snd_soc_dapm_widget mt8377_adda_widgets[] = {
	SND_SOC_DAPM_DAC("Stereo DAC", "DAC Playback", SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUTPUT("LINEOUT"),
};

static const struct snd_soc_dapm_route mt8377_adda_routes[] = {
	{ "LINEOUT", NULL, "Stereo DAC" },
};

static const struct snd_soc_component_driver mt8377_adda_component = {
	.name = "mt8377-adda",
	.dapm_widgets = mt8377_adda_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt8377_adda_widgets),
	.dapm_routes = mt8377_adda_routes,
	.num_dapm_routes = ARRAY_SIZE(mt8377_adda_routes),
};

static void mt8377_adda_shutdown(struct platform_device *pdev)
{
	struct mt8377_adda *codec = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&codec->cutoff);
	guard(mutex)(&codec->lock);
	mt8377_adda_power_down(codec);
}

static int mt8377_adda_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8377_adda *codec;
	struct resource *res;

	codec = devm_kzalloc(dev, sizeof(*codec), GFP_KERNEL);
	if (!codec)
		return -ENOMEM;
	codec->dev = dev;
	mutex_init(&codec->lock);
	INIT_DELAYED_WORK(&codec->cutoff, mt8377_cutoff);
	codec->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(codec->base))
		return PTR_ERR(codec->base);
	if (resource_size(res) < AUD_REG1 - ABB_FIRST + 4)
		return -EINVAL;
	codec->va2 = devm_regulator_get(dev, "va2");
	if (IS_ERR(codec->va2))
		return dev_err_probe(dev, PTR_ERR(codec->va2), "Missing VA2\n");

	platform_set_drvdata(pdev, codec);
	return devm_snd_soc_register_component(dev, &mt8377_adda_component,
					       &mt8377_adda_dai, 1);
}

static const struct of_device_id mt8377_adda_match[] = {
	{ .compatible = "mediatek,mt8377-adda" },
	{}
};
MODULE_DEVICE_TABLE(of, mt8377_adda_match);

static struct platform_driver mt8377_adda_driver = {
	.driver = {
		.name = "mt8377-adda",
		.of_match_table = mt8377_adda_match,
		.suppress_bind_attrs = true,
	},
	.probe = mt8377_adda_probe,
	.shutdown = mt8377_adda_shutdown,
};
module_platform_driver(mt8377_adda_driver);

MODULE_DESCRIPTION("MediaTek MT8377 analog audio codec");
MODULE_LICENSE("GPL");
