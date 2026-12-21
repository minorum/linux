// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT8377 PCM front end */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/uio.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define AFE_DAC_CON0		0x010
#define AFE_ON			BIT(0)
#define DL1_ON			BIT(1)
#define AWB_ON			BIT(6)
#define AFE_RETIMED		BIT(12)
#define DL1_RETIMED		BIT(13)
#define AWB_RETIMED		BIT(16)
#define AFE_DAC_CON1		0x014
#define ADC_16K			BIT(16)
#define ADC_48K			GENMASK(17, 16)
#define DL1_MASTER		BIT(19)
#define AFE_CONN1		0x024
#define I06_O03			BIT(27)
#define AFE_CONN2		0x028
#define I05_O04			BIT(17)
#define I03_O05			BIT(26)
#define I04_O06			BIT(31)
#define I05_O05			BIT(27)
#define AFE_CONN3		0x02c
#define I06_O06			BIT(0)
#define AFE_DL1_BASE		0x040
#define AFE_AWB_BASE		0x070
#define MEMIF_CUR		0x004
#define MEMIF_END		0x008
/* The legacy DL_SRC1 offsets 0x100 and 0x104 are reserved on this part. */
#define AFE_DL_SRC2_1		0x108
#define DL_44100		(7U << 28)
#define DL_48K			(8U << 28)
#define DL_X8			GENMASK(25, 24)
#define DL_SATURATE		GENMASK(27, 26)
#define DL_MUTE_SPEED		GENMASK(10, 9)
#define DL_MUTE_BOTH		GENMASK(4, 3)
#define DL_GAIN_ON		BIT(1)
#define DL_ON			BIT(0)
#define DL_CONFIG_BASE		(DL_X8 | DL_SATURATE | DL_GAIN_ON)
#define AFE_DL_SRC2_2		0x10c
#define DL_UNITY		GENMASK(31, 16)
#define AFE_DL_SDM_CON0		0x110
#define AFE_DL_SDM_GAIN		0x168
#define AFE_UL_SRC0		0x114
#define UL_16K			(BIT(19) | BIT(17))
#define UL_48K			GENMASK(20, 17)
#define UL_ON			BIT(0)
#define AFE_VAGC_CON0		0x20c
#define UL_GAIN_MASK		(GENMASK(31, 20) | GENMASK(15, 4))
#define UL_GAIN_UNITY		((20 << 20) | (20 << 4))
#define AFE_IRQ_CON		0x3a0
#define AFE_IRQ_STATUS		0x3a4
#define IRQ_SOURCES		GENMASK(3, 0)
#define AFE_IRQ_CLR		0x3a8
#define AFE_IRQ_PERIOD		0x3ac
#define IRQ1_ON			BIT(0)
#define IRQ_MCU_CLR		BIT(4)

#define RATE_16K		4
#define RATE_44100		9
#define RATE_48K		10
#define PERIOD_FRAMES		256
#define FRAME_BYTES		4
#define PERIOD_BYTES		(PERIOD_FRAMES * FRAME_BYTES)
#define PERIODS			12
#define RING_BYTES		(PERIOD_BYTES * PERIODS)
#define AWB_OFFSET		0x4000

static const unsigned int mt8377_dl_regs[] = {
	AFE_DL_SRC2_1, AFE_DL_SRC2_2, AFE_DL_SDM_CON0, AFE_DL_SDM_GAIN,
};

struct mt8377_pcm {
	struct regmap *map;
	struct clk_bulk_data clks[4];
	unsigned int num_clks;
	unsigned int saved_gain;
	unsigned int saved_dl[ARRAY_SIZE(mt8377_dl_regs)];
	unsigned int rate;
	unsigned int period_frames;
	unsigned int dl_atten;
	bool params_set[2];
	bool mic;
	bool dac;
	int irq;
	struct snd_dma_buffer ring[2];
	struct mutex open_lock;
	unsigned int users;
	unsigned int saved_period;
	spinlock_t lock;
	struct snd_pcm_substream *running[2];
	bool fault;
};

static const struct snd_pcm_hardware mt8377_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_BATCH,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
	.rate_min = 44100,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = RING_BYTES,
	.period_bytes_min = PERIOD_BYTES,
	.period_bytes_max = RING_BYTES / 2,
	.periods_min = 2,
	.periods_max = PERIODS,
};

static unsigned int mt8377_rate_code(unsigned int rate)
{
	if (rate == 16000)
		return RATE_16K;
	if (rate == 44100)
		return RATE_44100;
	return RATE_48K;
}

static unsigned int mt8377_effective_rate(const struct mt8377_pcm *afe)
{
	return afe->rate ?: (afe->mic ? 16000 : 48000);
}

static unsigned int mt8377_effective_period(const struct mt8377_pcm *afe)
{
	return afe->period_frames ?: PERIOD_FRAMES;
}

static unsigned int mt8377_dl_config(const struct mt8377_pcm *afe)
{
	return (mt8377_effective_rate(afe) == 44100 ? DL_44100 : DL_48K) |
	       DL_CONFIG_BASE;
}

static unsigned int mt8377_ul_rate(const struct mt8377_pcm *afe)
{
	return mt8377_effective_rate(afe) == 48000 ? UL_48K : UL_16K;
}

static unsigned int mt8377_dl_gain(const struct mt8377_pcm *afe)
{
	return ((255U - afe->dl_atten) * 0x0101U) << 16;
}

static unsigned int mt8377_base(int direction)
{
	return direction == SNDRV_PCM_STREAM_PLAYBACK ? AFE_DL1_BASE : AFE_AWB_BASE;
}

static int mt8377_write(struct mt8377_pcm *afe, unsigned int reg, unsigned int value)
{
	unsigned int readback;
	int ret;

	ret = regmap_write(afe->map, reg, value);
	if (ret)
		return ret;
	ret = regmap_read(afe->map, reg, &readback);
	if (ret)
		return ret;

	if (readback != value) {
		dev_err(regmap_get_device(afe->map), "AFE %#x read %#x, expected %#x\n",
			reg, readback, value);
		return -EIO;
	}

	return 0;
}

/* Refuse to reconfigure a live path, including serial and modem ports. */
static int mt8377_idle(struct mt8377_pcm *afe)
{
	static const unsigned int idle[] = {
		AFE_DAC_CON0, AFE_DAC_CON1, 0x18, 0x1c, 0x20, AFE_CONN1,
		AFE_CONN2, AFE_CONN3, 0x30, 0x34, 0xa0, 0x114, 0x118,
		0x200, AFE_IRQ_CON, AFE_IRQ_STATUS,
	};
	unsigned int i, val;
	int ret;

	for (i = 0; i < ARRAY_SIZE(idle); i++) {
		ret = regmap_read(afe->map, idle[i], &val);
		if (ret)
			return ret;
		if (idle[i] == AFE_IRQ_STATUS)
			val &= IRQ_SOURCES;
		if (val)
			return -EBUSY;
	}
	ret = regmap_read(afe->map, AFE_DL_SRC2_1, &val);
	if (ret)
		return ret;

	return val & ~GENMASK(27, 24) ? -EBUSY : 0;
}

static int mt8377_dac_save(struct mt8377_pcm *afe)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(mt8377_dl_regs); i++) {
		ret = regmap_read(afe->map, mt8377_dl_regs[i], &afe->saved_dl[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static int mt8377_dac_route(struct mt8377_pcm *afe, bool on)
{
	unsigned int rate_code = mt8377_rate_code(mt8377_effective_rate(afe));
	unsigned int period = mt8377_effective_period(afe);
	unsigned int i;
	int ret;

	/* The analog stereo pair uses the two crossed connections. */
	ret = mt8377_write(afe, AFE_CONN1, on ? I06_O03 : 0);
	if (ret)
		return ret;
	ret = mt8377_write(afe, AFE_CONN2, on ? I05_O04 : 0);
	if (ret)
		return ret;
	ret = mt8377_write(afe, AFE_DAC_CON1, on ? DL1_MASTER | rate_code : 0);
	if (ret)
		return ret;
	ret = mt8377_write(afe, AFE_IRQ_PERIOD, on ? period : afe->saved_period);
	if (ret)
		return ret;

	if (!on) {
		for (i = 0; i < ARRAY_SIZE(mt8377_dl_regs); i++) {
			ret = mt8377_write(afe, mt8377_dl_regs[i], afe->saved_dl[i]);
			if (ret)
				return ret;
		}
		return 0;
	}

	ret = mt8377_write(afe, AFE_DL_SRC2_2,
			   mt8377_dl_gain(afe) | (afe->saved_dl[1] & ~DL_UNITY));
	if (ret)
		return ret;
	ret = mt8377_write(afe, AFE_DL_SDM_CON0, 0x08800000);
	if (ret)
		return ret;
	ret = mt8377_write(afe, AFE_DL_SDM_GAIN, 0x1e);
	if (ret)
		return ret;

	return mt8377_write(afe, AFE_DL_SRC2_1, mt8377_dl_config(afe));
}

static int mt8377_mic_route(struct mt8377_pcm *afe, bool on)
{
	unsigned int rate = mt8377_effective_rate(afe);
	unsigned int period = mt8377_effective_period(afe);
	unsigned int con1 = rate == 48000 ? ADC_48K | (RATE_48K << 12) :
					    ADC_16K | (RATE_16K << 12);
	int ret;

	ret = mt8377_write(afe, AFE_CONN2, on ? I03_O05 | I04_O06 : 0);
	if (ret)
		return ret;
	ret = mt8377_write(afe, AFE_DAC_CON1, on ? con1 : 0);
	if (ret)
		return ret;
	ret = mt8377_write(afe, AFE_UL_SRC0, on ? mt8377_ul_rate(afe) : 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(afe->map, AFE_VAGC_CON0, UL_GAIN_MASK,
				 on ? UL_GAIN_UNITY : afe->saved_gain);
	if (ret)
		return ret;

	return mt8377_write(afe, AFE_IRQ_PERIOD, on ? period : afe->saved_period);
}

static int mt8377_route(struct mt8377_pcm *afe, bool on)
{
	unsigned int rate_code = mt8377_rate_code(mt8377_effective_rate(afe));
	unsigned int period = mt8377_effective_period(afe);
	int ret;

	if (afe->mic)
		return mt8377_mic_route(afe, on);
	if (afe->dac)
		return mt8377_dac_route(afe, on);

	/* DL1 stereo feeds only the two writeback inputs. */
	ret = mt8377_write(afe, AFE_CONN2, on ? I05_O05 : 0);
	if (ret)
		return ret;
	ret = mt8377_write(afe, AFE_CONN3, on ? I06_O06 : 0);
	if (ret)
		return ret;
	ret = mt8377_write(afe, AFE_DAC_CON1,
			    on ? DL1_MASTER | (rate_code << 12) | rate_code : 0);
	if (ret)
		return ret;

	return mt8377_write(afe, AFE_IRQ_PERIOD, on ? period : afe->saved_period);
}

static int mt8377_open(struct snd_soc_component *component,
		       struct snd_pcm_substream *substream)
{
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	bool analog = snd_soc_rtd_to_cpu(rtd, 0)->id == 1;
	bool mic = analog && substream->stream == SNDRV_PCM_STREAM_CAPTURE;
	struct snd_pcm_hardware hw = mt8377_hw;
	int ret;

	guard(mutex)(&afe->open_lock);
	if (READ_ONCE(afe->fault))
		return -EIO;
	if (afe->users && (analog || afe->mic || afe->dac))
		return -EBUSY;
	if (mic) {
		hw.rates = SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_48000;
		hw.rate_min = 16000;
		hw.rate_max = 48000;
	}
	ret = snd_soc_set_runtime_hwparams(substream, &hw);
	if (ret)
		return ret;
	ret = snd_pcm_hw_constraint_integer(substream->runtime,
					    SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_step(substream->runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_SIZE, 4);
	if (ret < 0)
		return ret;
	if (!afe->users) {
		afe->mic = mic;
		afe->dac = analog && !mic;
		afe->rate = mic ? 16000 : 48000;
		afe->period_frames = PERIOD_FRAMES;
		afe->params_set[0] = false;
		afe->params_set[1] = false;
		afe->num_clks = mic ? ARRAY_SIZE(afe->clks) : ARRAY_SIZE(afe->clks) - 1;
		ret = clk_bulk_prepare_enable(afe->num_clks, afe->clks);
		if (ret)
			return ret;
		ret = mt8377_idle(afe);
		if (ret)
			goto clock_off;
		ret = regmap_read(afe->map, AFE_IRQ_PERIOD, &afe->saved_period);
		if (ret)
			goto clock_off;
		if (mic) {
			ret = regmap_read(afe->map, AFE_VAGC_CON0, &afe->saved_gain);
			if (ret)
				goto clock_off;
		}
		if (afe->dac) {
			ret = mt8377_dac_save(afe);
			if (ret)
				goto clock_off;
		}
		ret = mt8377_route(afe, true);
		if (ret) {
			if (mt8377_route(afe, false)) {
				WRITE_ONCE(afe->fault, true);
				return ret;
			}
			goto clock_off;
		}
		enable_irq(afe->irq);
	}
	afe->users++;

	return 0;

clock_off:
	clk_bulk_disable_unprepare(afe->num_clks, afe->clks);
	return ret;
}

static int mt8377_close(struct snd_soc_component *component,
			struct snd_pcm_substream *substream)
{
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);
	int ret;

	guard(mutex)(&afe->open_lock);
	if (--afe->users)
		return 0;

	disable_irq(afe->irq);
	if (afe->fault)
		return -EIO;
	ret = mt8377_route(afe, false);
	if (!ret)
		ret = mt8377_idle(afe);
	if (ret) {
		WRITE_ONCE(afe->fault, true);
		return ret;
	}
	clk_bulk_disable_unprepare(afe->num_clks, afe->clks);
	return 0;
}

static int mt8377_hw_params(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream,
			    struct snd_pcm_hw_params *params)
{
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);
	unsigned int rate = params_rate(params);
	unsigned int period_frames = params_period_size(params);
	unsigned int period_bytes = params_period_bytes(params);
	unsigned int periods = params_periods(params);
	unsigned int buf_bytes = params_buffer_bytes(params);
	bool valid_rate;
	bool busy;
	int ret;

	guard(mutex)(&afe->open_lock);
	if (READ_ONCE(afe->fault))
		return -EIO;

	valid_rate = afe->mic ? (rate == 16000 || rate == 48000) :
				(rate == 44100 || rate == 48000);
	if (!valid_rate ||
	    params_channels(params) != 2 ||
	    params_format(params) != SNDRV_PCM_FORMAT_S16_LE ||
	    (period_frames & 3) ||
	    period_bytes < PERIOD_BYTES || period_bytes > RING_BYTES / 2 ||
	    periods < 2 || periods > PERIODS ||
	    buf_bytes != period_bytes * periods || buf_bytes > RING_BYTES)
		return -EINVAL;

	if (afe->params_set[!substream->stream] &&
	    (rate != afe->rate || period_frames != afe->period_frames))
		return -EBUSY;

	if (rate != afe->rate || period_frames != afe->period_frames) {
		scoped_guard(spinlock_irqsave, &afe->lock)
			busy = afe->running[0] || afe->running[1];
		if (busy)
			return -EBUSY;

		afe->rate = rate;
		afe->period_frames = period_frames;
		ret = mt8377_route(afe, true);
		if (ret) {
			WRITE_ONCE(afe->fault, true);
			return ret;
		}
	}

	afe->params_set[substream->stream] = true;
	snd_pcm_set_runtime_buffer(substream, &afe->ring[substream->stream]);
	return 0;
}

static int mt8377_hw_free(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);
	struct snd_dma_buffer *ring = &afe->ring[substream->stream];

	guard(mutex)(&afe->open_lock);
	afe->params_set[substream->stream] = false;
	if (afe->mic && !READ_ONCE(afe->fault)) {
		memset_io((void __iomem __force *)ring->area, 0, ring->bytes);
		wmb();
	}

	/* Only detach the ALSA view. Both hardware ranges remain dedicated. */
	snd_pcm_set_runtime_buffer(substream, NULL);
	return 0;
}

/*
 * Use only a stopped, dedicated stream. Check individual words and
 * consecutive writes separately, before publishing the range to DL1.
 */
static int mt8377_test_port(struct device *dev, void __iomem *sram)
{
	u32 buf[16], val, slow = 0, bulk = 0, zeros = 0, ones = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(buf); i++) {
		buf[i] = 0x5a0fc300 ^ (i * 0x01010101);
		writel(buf[i], sram + i * sizeof(u32));
		if (readl(sram + i * sizeof(u32)) == buf[i])
			slow++;
	}
	for (i = 0; i < ARRAY_SIZE(buf); i++)
		buf[i] = ~buf[i];
	memcpy_toio(sram, buf, sizeof(buf));
	wmb();
	for (i = 0; i < ARRAY_SIZE(buf); i++) {
		val = readl(sram + i * sizeof(u32));
		bulk += val == buf[i];
		zeros += val == 0;
		ones += val == U32_MAX;
	}
	dev_info(dev, "SRAM scalar %u burst %u zero %u ones %u of %zu\n",
		 slow, bulk, zeros, ones, ARRAY_SIZE(buf));

	return slow == ARRAY_SIZE(buf) && bulk == ARRAY_SIZE(buf) ? 0 : -EIO;
}

static int mt8377_prepare(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);
	struct snd_dma_buffer *ring = &afe->ring[substream->stream];
	unsigned int base = mt8377_base(substream->stream);
	size_t buf_bytes = snd_pcm_lib_buffer_bytes(substream);
	int ret;

	if (READ_ONCE(afe->fault))
		return -EIO;
	if (!buf_bytes || buf_bytes > ring->bytes)
		return -EINVAL;
	if (IS_ENABLED(CONFIG_SND_DEBUG) &&
	    substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = mt8377_test_port(component->dev, (void __iomem __force *)ring->area);
		if (ret)
			return ret;
	}
	memset_io((void __iomem __force *)ring->area, 0, buf_bytes);
	/* Finish clearing SRAM before publishing its address. */
	wmb();
	ret = mt8377_write(afe, base, ring->addr);
	if (ret)
		return ret;
	return mt8377_write(afe, base + MEMIF_END, ring->addr + buf_bytes - 1);
}

/* Retimed bits acknowledge the sample-domain switch, not DMA retirement. */
static int mt8377_run(struct mt8377_pcm *afe, unsigned int bits)
{
	unsigned int expected = bits, val;
	int ret;

	if (bits & AFE_ON)
		expected |= AFE_RETIMED;
	if (bits & DL1_ON)
		expected |= DL1_RETIMED;
	if (bits & AWB_ON)
		expected |= AWB_RETIMED;

	ret = regmap_write(afe->map, AFE_DAC_CON0, bits);
	if (ret)
		return ret;

	return regmap_read_poll_timeout_atomic(afe->map, AFE_DAC_CON0, val,
					       val == expected, 1, 1000);
}

static int mt8377_ack(struct mt8377_pcm *afe)
{
	unsigned int status;
	int ret;

	ret = regmap_read(afe->map, AFE_IRQ_STATUS, &status);
	if (ret)
		return ret;

	/* Only bits 3:0 are IRQ sources. Do not echo upper status bits. */
	status &= IRQ_SOURCES;
	if (status & ~IRQ1_ON)
		return -EIO;
	ret = regmap_write(afe->map, AFE_IRQ_CLR, status ?: IRQ_MCU_CLR);
	if (ret)
		return ret;

	return !!status;
}

static int mt8377_stop(struct mt8377_pcm *afe)
{
	int ret, off;

	ret = mt8377_write(afe, AFE_IRQ_CON, 0);
	if (afe->mic) {
		off = mt8377_write(afe, AFE_UL_SRC0, mt8377_ul_rate(afe));
		udelay(200);
		if (off)
			ret = off;
	}
	if (afe->dac) {
		off = mt8377_write(afe, AFE_DL_SRC2_1,
				   mt8377_dl_config(afe) | DL_MUTE_SPEED | DL_MUTE_BOTH);
		udelay(200);
		if (off)
			ret = off;
	}
	off = mt8377_run(afe, AFE_ON);
	if (!off)
		off = mt8377_run(afe, 0);
	if (ret || off)
		return ret ?: off;
	ret = mt8377_ack(afe);

	return ret < 0 ? ret : 0;
}

static int mt8377_trigger(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream, int cmd)
{
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);
	unsigned int dir = substream->stream, bits = AFE_ON;
	bool start, first;
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		start = true;
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		start = false;
		break;
	default:
		return -EINVAL;
	}

	guard(spinlock_irqsave)(&afe->lock);
	if (afe->fault)
		return -EIO;
	if (start == !!afe->running[dir])
		return start ? -EBUSY : 0;

	first = !afe->running[0] && !afe->running[1];
	afe->running[dir] = start ? substream : NULL;
	if (afe->running[SNDRV_PCM_STREAM_PLAYBACK])
		bits |= DL1_ON;
	if (afe->running[SNDRV_PCM_STREAM_CAPTURE])
		bits |= AWB_ON;

	if (bits == AFE_ON) {
		ret = mt8377_stop(afe);
	} else {
		ret = first ? mt8377_run(afe, AFE_ON) : 0;
		if (!ret && first && afe->mic) {
			/* The ADC settles before AWB starts consuming samples. */
			udelay(200);
			ret = mt8377_write(afe, AFE_UL_SRC0, mt8377_ul_rate(afe) | UL_ON);
			udelay(200);
		}
		if (!ret)
			ret = mt8377_run(afe, bits);
		if (!ret && first && afe->dac) {
			/* The modulator needs at least 150 us after AFE_ON. */
			udelay(200);
			ret = mt8377_write(afe, AFE_DL_SRC2_1,
					   mt8377_dl_config(afe) | DL_ON);
		}
		if (!ret && first) {
			unsigned int rate = mt8377_rate_code(mt8377_effective_rate(afe));

			ret = mt8377_write(afe, AFE_IRQ_CON, (rate << 4) | IRQ1_ON);
		}
	}
	if (!ret)
		return 0;

	afe->running[0] = NULL;
	afe->running[1] = NULL;
	WRITE_ONCE(afe->fault, true);
	dev_err(component->dev, "PCM transition %#x failed: %d, stop %d\n",
		bits, ret, mt8377_stop(afe));
	return ret;
}

static irqreturn_t mt8377_irq(int irq, void *data)
{
	struct mt8377_pcm *afe = data;
	struct snd_pcm_substream *play, *capture;
	int ret;

	scoped_guard(spinlock, &afe->lock) {
		ret = mt8377_ack(afe);
		if (ret < 0) {
			mt8377_stop(afe);
			WRITE_ONCE(afe->fault, true);
			disable_irq_nosync(irq);
			return IRQ_HANDLED;
		}
		if (!ret)
			return IRQ_HANDLED;
		play = afe->running[SNDRV_PCM_STREAM_PLAYBACK];
		capture = afe->running[SNDRV_PCM_STREAM_CAPTURE];
	}

	if (play)
		snd_pcm_period_elapsed(play);
	if (capture)
		snd_pcm_period_elapsed(capture);
	return IRQ_HANDLED;
}

static int mt8377_sync_stop(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);

	synchronize_irq(afe->irq);
	return 0;
}

static snd_pcm_uframes_t mt8377_pointer(struct snd_soc_component *component,
				       struct snd_pcm_substream *substream)
{
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);
	struct snd_dma_buffer *ring = &afe->ring[substream->stream];
	unsigned int reg = mt8377_base(substream->stream) + MEMIF_CUR;
	size_t buf_bytes = snd_pcm_lib_buffer_bytes(substream);
	unsigned int addr;

	if (READ_ONCE(afe->fault) || !buf_bytes || buf_bytes > ring->bytes ||
	    regmap_read(afe->map, reg, &addr))
		return SNDRV_PCM_POS_XRUN;
	if (!addr)
		return 0;
	if (addr < ring->addr || addr - ring->addr >= buf_bytes)
		return SNDRV_PCM_POS_XRUN;

	return bytes_to_frames(substream->runtime, addr - ring->addr);
}

/* Check playback prefill through the CPU port before the first fetch. */
static int mt8377_check_sram(void __iomem *sram, struct iov_iter *src, size_t bytes)
{
	u32 expected[16], observed[16];
	size_t len;

	while (bytes) {
		len = min(bytes, sizeof(expected));
		if (copy_from_iter(expected, len, src) != len)
			return -EFAULT;
		memcpy_fromio(observed, sram, len);
		if (memcmp(expected, observed, len))
			return -EIO;
		bytes -= len;
		sram += len;
	}

	return 0;
}

static int mt8377_copy(struct snd_soc_component *component,
		       struct snd_pcm_substream *substream, int channel,
		       unsigned long pos, struct iov_iter *iter, unsigned long bytes)
{
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);
	struct snd_dma_buffer *ring = &afe->ring[substream->stream];
	void __iomem *area = (void __iomem __force *)ring->area;
	size_t buf_bytes = snd_pcm_lib_buffer_bytes(substream);
	size_t copied;

	if (READ_ONCE(afe->fault))
		return -EIO;
	if (channel || !buf_bytes || buf_bytes > ring->bytes ||
	    pos >= buf_bytes || bytes > buf_bytes - pos)
		return -EINVAL;
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		struct iov_iter src = *iter;

		copied = copy_from_iter_toio(area + pos, bytes, iter);
		/* Make samples visible before ALSA advances the producer. */
		wmb();
		if (IS_ENABLED(CONFIG_SND_DEBUG) && copied == bytes &&
		    substream->runtime->state == SNDRV_PCM_STATE_PREPARED) {
			int ret = mt8377_check_sram(area + pos, &src, bytes);

			if (ret)
				return ret;
			dev_info(component->dev, "Verified DL1 prefill %lu+%lu bytes\n",
				 pos, bytes);
		}
	} else {
		/* Order the audio cursor read before consuming the data. */
		rmb();
		copied = copy_to_iter_fromio(area + pos, bytes, iter);
	}
	return copied == bytes ? 0 : -EFAULT;
}

static int mt8377_dl_vol_info(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 255;
	return 0;
}

static int mt8377_dl_vol_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);

	guard(mutex)(&afe->open_lock);
	ucontrol->value.integer.value[0] = 255 - afe->dl_atten;
	return 0;
}

static int mt8377_dl_vol_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct mt8377_pcm *afe = snd_soc_component_get_drvdata(component);
	long val = ucontrol->value.integer.value[0];
	unsigned int atten, old_atten;
	int ret;

	if (val < 0 || val > 255)
		return -EINVAL;

	atten = 255 - val;
	guard(mutex)(&afe->open_lock);
	if (afe->dl_atten == atten)
		return 0;

	old_atten = afe->dl_atten;
	afe->dl_atten = atten;
	if (afe->dac && afe->users && !READ_ONCE(afe->fault)) {
		ret = mt8377_write(afe, AFE_DL_SRC2_2,
				   mt8377_dl_gain(afe) | (afe->saved_dl[1] & ~DL_UNITY));
		if (ret) {
			afe->dl_atten = old_atten;
			return ret;
		}
	}
	return 1;
}

static const struct snd_kcontrol_new mt8377_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Digital Playback Volume",
		.info = mt8377_dl_vol_info,
		.get = mt8377_dl_vol_get,
		.put = mt8377_dl_vol_put,
	},
};

static const struct snd_soc_component_driver mt8377_component = {
	.name = "mt8377-afe",
	.controls = mt8377_controls,
	.num_controls = ARRAY_SIZE(mt8377_controls),
	.open = mt8377_open,
	.close = mt8377_close,
	.hw_params = mt8377_hw_params,
	.hw_free = mt8377_hw_free,
	.prepare = mt8377_prepare,
	.trigger = mt8377_trigger,
	.sync_stop = mt8377_sync_stop,
	.pointer = mt8377_pointer,
	.copy = mt8377_copy,
};

static struct snd_soc_dai_driver mt8377_dais[] = {
	{
		.name = "mt8377-pcm",
		.playback = {
			.stream_name = "DL1",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.capture = {
			.stream_name = "AWB",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
	}, {
		.id = 1,
		.name = "mt8377-analog",
		.playback = {
			.stream_name = "Analog Playback",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.capture = {
			.stream_name = "Analog Capture",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
	},
};

static int mt8377_pcm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8377_pcm *afe;
	void __iomem *sram;
	struct resource *res;
	unsigned int dir;
	int ret;

	afe = devm_kzalloc(dev, sizeof(*afe), GFP_KERNEL);
	if (!afe)
		return -ENOMEM;

	mutex_init(&afe->open_lock);
	spin_lock_init(&afe->lock);
	platform_set_drvdata(pdev, afe);

	afe->map = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,audsys");
	if (IS_ERR(afe->map))
		return dev_err_probe(dev, PTR_ERR(afe->map), "Missing audio controller\n");
	/* Both SRAM gates are shared with GDC, independent of GPU power. */
	afe->clks[0].id = "afe";
	afe->clks[1].id = "gdc";
	afe->clks[2].id = "gdc-half";
	afe->clks[3].id = "adc";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(afe->clks), afe->clks);
	if (ret)
		return dev_err_probe(dev, ret, "Missing AFE or SRAM clock\n");

	/*
	 * Dedicated MM SRAM, outside system memory. The two ranges are fixed
	 * for the lifetime of the controller, including failed starts/stops.
	 * Do not substitute DMA pool or userspace backing for either one.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (!res || resource_size(res) < AWB_OFFSET + RING_BYTES ||
	    res->end > U32_MAX || !IS_ALIGNED(res->start, 32))
		return -EINVAL;
	sram = devm_ioremap_resource(dev, res);
	if (IS_ERR(sram))
		return PTR_ERR(sram);

	for (dir = 0; dir < ARRAY_SIZE(afe->ring); dir++) {
		unsigned int offset = dir == SNDRV_PCM_STREAM_CAPTURE ? AWB_OFFSET : 0;
		struct snd_dma_buffer *ring = &afe->ring[dir];

		ring->dev.type = SNDRV_DMA_TYPE_DEV_IRAM;
		ring->dev.dev = dev;
		ring->addr = res->start + offset;
		ring->area = (__force unsigned char *)(sram + offset);
		ring->bytes = RING_BYTES;
	}

	afe->irq = platform_get_irq(pdev, 0);
	if (afe->irq < 0)
		return afe->irq;
	ret = devm_request_irq(dev, afe->irq, mt8377_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), afe);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot request AFE interrupt\n");

	return devm_snd_soc_register_component(dev, &mt8377_component, mt8377_dais,
					       ARRAY_SIZE(mt8377_dais));
}

static const struct of_device_id mt8377_pcm_match[] = {
	{ .compatible = "mediatek,mt8377-afe" },
	{}
};
MODULE_DEVICE_TABLE(of, mt8377_pcm_match);

static struct platform_driver mt8377_pcm_driver = {
	.driver = {
		.name = "mt8377-afe",
		.of_match_table = mt8377_pcm_match,
		.suppress_bind_attrs = true,
	},
	.probe = mt8377_pcm_probe,
};
builtin_platform_driver(mt8377_pcm_driver);

MODULE_DESCRIPTION("MediaTek MT8377 PCM front end");
MODULE_LICENSE("GPL");
