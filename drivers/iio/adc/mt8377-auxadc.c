// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT8377 immediate-mode auxiliary ADC. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/iio/iio.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>

/* This generation uses halfword accesses, CON3 status and a separate data bank. */
#define ADC_TIMED		0x00
#define ADC_REQUEST		0x04
#define ADC_STATUS		0x14
#define ADC_BUSY		BIT(0)
#define ADC_DATA(n)		(0x18 + 4 * (n))
#define ADC_READY		BIT(12)
#define ADC_VALUE		GENMASK(11, 0)
#define ADC_MISC		0x94
#define ADC_DIV_DEFAULT		48
#define ADC_LIST		0x9c
#define ADC_TIMEOUT_US		5000

struct mt8377_auxadc {
	void __iomem *base;
	struct clk *clk;
	struct mutex lock;
	bool clocked;
	bool suspended;
};

static bool mt8377_adc_idle(struct mt8377_auxadc *adc)
{
	return !readw(adc->base + ADC_TIMED) && !readw(adc->base + ADC_LIST) &&
	       !readw(adc->base + ADC_REQUEST) && !(readw(adc->base + ADC_STATUS) & ADC_BUSY);
}

static int mt8377_adc_release(struct mt8377_auxadc *adc)
{
	if (!adc->clocked)
		return 0;
	if (!mt8377_adc_idle(adc))
		return -EBUSY;

	clk_disable_unprepare(adc->clk);
	adc->clocked = false;
	return 0;
}

static int mt8377_adc_convert(struct mt8377_auxadc *adc, unsigned int channel, int *raw)
{
	void __iomem *base = adc->base;
	void __iomem *result = base + ADC_DATA(channel);
	u16 value, status;
	int ret;

	if (!mt8377_adc_idle(adc))
		return -EBUSY;

	/* No timed requests, touch drive, background list or alternate divider. */
	if (readw(base + ADC_MISC) != ADC_DIV_DEFAULT || readw(base + ADC_STATUS))
		return -EOPNOTSUPP;
	if (readw(result) & ADC_READY)
		return -EIO;

	writew(BIT(channel), base + ADC_REQUEST);
	ret = readw_poll_timeout(result, value, value & ADC_READY, 1, ADC_TIMEOUT_US);
	writew(0, base + ADC_REQUEST);
	if (readw_poll_timeout(base + ADC_STATUS, status, !(status & ADC_BUSY),
			       1, ADC_TIMEOUT_US))
		return -ETIMEDOUT;
	if (readw(base + ADC_REQUEST) || (readw(result) & ADC_READY))
		return -EIO;
	if (ret)
		return ret;

	*raw = FIELD_GET(ADC_VALUE, value);
	return IIO_VAL_INT;
}

static int mt8377_adc_read_raw(struct iio_dev *indio_dev, const struct iio_chan_spec *chan,
			       int *val, int *val2, long info)
{
	struct mt8377_auxadc *adc = iio_priv(indio_dev);
	int ret;

	if (info != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	guard(mutex)(&adc->lock);
	if (adc->suspended)
		return -EBUSY;

	/* A timed-out request can leave a clock reference until the next idle check. */
	if (!adc->clocked) {
		ret = clk_prepare_enable(adc->clk);
		if (ret)
			return ret;
		adc->clocked = true;
	}

	ret = mt8377_adc_convert(adc, chan->channel, val);
	if (mt8377_adc_release(adc) && ret >= 0)
		return -EBUSY;
	return ret;
}

static const struct iio_info mt8377_adc_info = {
	.read_raw = mt8377_adc_read_raw,
};

#define MT8377_ADC_CHANNEL(n) {				\
	.type = IIO_VOLTAGE,				\
	.indexed = 1,					\
	.channel = (n),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),	\
}

static const struct iio_chan_spec mt8377_adc_channels[] = {
	MT8377_ADC_CHANNEL(0),
	MT8377_ADC_CHANNEL(1),
	MT8377_ADC_CHANNEL(2),
	MT8377_ADC_CHANNEL(3),
	MT8377_ADC_CHANNEL(4),
	MT8377_ADC_CHANNEL(5), /* APMIXED temperature sensor mux */
};

static int mt8377_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8377_auxadc *adc;
	struct iio_dev *indio_dev;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);
	mutex_init(&adc->lock);
	adc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adc->base))
		return PTR_ERR(adc->base);
	adc->clk = devm_clk_get(dev, "main");
	if (IS_ERR(adc->clk))
		return dev_err_probe(dev, PTR_ERR(adc->clk), "missing ADC clock\n");
	if (!clk_get_rate(adc->clk))
		return dev_err_probe(dev, -EINVAL, "invalid ADC clock\n");

	platform_set_drvdata(pdev, adc);
	indio_dev->name = "mt8377-auxadc";
	indio_dev->info = &mt8377_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = mt8377_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(mt8377_adc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static int mt8377_adc_suspend(struct device *dev)
{
	struct mt8377_auxadc *adc = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&adc->lock);
	ret = mt8377_adc_release(adc);
	if (!ret)
		adc->suspended = true;

	return ret;
}

static int mt8377_adc_resume(struct device *dev)
{
	struct mt8377_auxadc *adc = dev_get_drvdata(dev);

	guard(mutex)(&adc->lock);
	adc->suspended = false;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt8377_adc_pm, mt8377_adc_suspend, mt8377_adc_resume);

static const struct of_device_id mt8377_adc_of_match[] = {
	{ .compatible = "mediatek,mt8377-auxadc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_adc_of_match);

static struct platform_driver mt8377_adc_driver = {
	.probe = mt8377_adc_probe,
	.driver = {
		.name = "mt8377-auxadc",
		.of_match_table = mt8377_adc_of_match,
		.pm = pm_sleep_ptr(&mt8377_adc_pm),
	},
};
module_platform_driver(mt8377_adc_driver);

MODULE_DESCRIPTION("MediaTek MT8377 auxiliary ADC");
MODULE_LICENSE("GPL");
