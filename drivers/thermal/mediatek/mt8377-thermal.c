// SPDX-License-Identifier: GPL-2.0-only
/* MT8377 APMIXED temperature inputs on the auxiliary ADC. */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#define TS_CON0			0x00
#define TS_CON1			0x04
#define TS_CHOP			2
#define TS_CON2			0x08
#define TS_INPUT		GENMASK(9, 8)
#define TS_OFF			FIELD_PREP(TS_INPUT, 3)
#define TS_CON3			0x0c
#define TS_FILTER		BIT(8)

#define TS_CAL_VALID		BIT(0)
#define TS_CAL_TEMP		GENMASK(6, 1)
#define TS_SLOPE_NEGATIVE	BIT(7)
#define TS_CAL_CODE		GENMASK(25, 17)
#define TS_CAL_SLOPE		GENMASK(31, 26)

struct mt8377_calibration {
	int offset;
	int gain;
	int slope;
	int reference;
	int temp;
};

struct mt8377_thermal;

struct mt8377_sensor {
	struct mt8377_thermal *ts;
	unsigned int id;
};

struct mt8377_thermal {
	struct regmap *map;
	struct iio_channel *channel;
	struct mutex lock; /* Shared analog selector, settle and conversion */
	struct mt8377_calibration cal;
	struct mt8377_sensor sensor[2];
};

/* Both sides of the factory calibration use the same fixed-point rounding. */
static int mt8377_normalize(const struct mt8377_calibration *cal, int raw)
{
	return ((raw - cal->offset) * 10000 / 4096) * 10000 / cal->gain;
}

static int mt8377_calibrate(struct mt8377_calibration *cal, u32 trim, u32 offset,
			    u32 gain, u32 use_slope)
{
	int slope = use_slope ? FIELD_GET(TS_CAL_SLOPE, trim) : 0;

	if (!(trim & TS_CAL_VALID))
		return -ENODATA;
	if (offset > U8_MAX || gain > U8_MAX || use_slope > 1)
		return -EINVAL;

	cal->offset = (int)offset - 128;
	cal->gain = 10000 + ((int)gain - 128) * 10000 / 4096;
	cal->slope = 165 + (trim & TS_SLOPE_NEGATIVE ? -slope : slope);
	cal->temp = FIELD_GET(TS_CAL_TEMP, trim) / 2 * 1000;
	cal->reference = mt8377_normalize(cal, FIELD_GET(TS_CAL_CODE, trim) + 2700);
	return 0;
}

static int mt8377_temperature(const struct mt8377_calibration *cal, int raw, int *temp)
{
	int delta;

	if (raw <= 0 || raw >= 4095)
		return -ERANGE;

	delta = mt8377_normalize(cal, raw) - cal->reference;
	*temp = cal->temp - (delta * 100 / cal->slope) * 100;
	return 0;
}

static int mt8377_read_trim(struct device *dev, struct mt8377_calibration *cal)
{
	u32 trim, offset, gain, use_slope;
	int ret;

	ret = nvmem_cell_read_variable_le_u32(dev, "sensor", &trim);
	if (ret)
		return ret;
	ret = nvmem_cell_read_variable_le_u32(dev, "adc-offset", &offset);
	if (ret)
		return ret;
	ret = nvmem_cell_read_variable_le_u32(dev, "adc-gain", &gain);
	if (ret)
		return ret;
	ret = nvmem_cell_read_variable_le_u32(dev, "use-slope", &use_slope);
	if (ret)
		return ret;

	return mt8377_calibrate(cal, trim, offset, gain, use_slope);
}

static bool mt8377_sensor_idle(struct regmap *map)
{
	unsigned int val;

	return !regmap_read(map, TS_CON0, &val) && !val &&
	       !regmap_read(map, TS_CON1, &val) && !val &&
	       !regmap_read(map, TS_CON2, &val) && val == TS_OFF &&
	       !regmap_read(map, TS_CON3, &val) && !val;
}

static int mt8377_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct mt8377_sensor *sensor = thermal_zone_device_priv(tz);
	struct mt8377_thermal *ts = sensor->ts;
	unsigned int sel = FIELD_PREP(TS_INPUT, sensor->id);
	struct regmap *map = ts->map;
	unsigned int val;
	int ret, raw;

	guard(mutex)(&ts->lock);
	if (!mt8377_sensor_idle(map))
		return -EBUSY;

	ret = regmap_write(map, TS_CON3, TS_FILTER);
	if (ret)
		goto restore;
	ret = regmap_write(map, TS_CON1, TS_CHOP);
	if (ret)
		goto restore;
	ret = regmap_write(map, TS_CON2, sel);
	if (ret)
		goto restore;
	if (regmap_read(map, TS_CON3, &val) || val != TS_FILTER ||
	    regmap_read(map, TS_CON1, &val) || val != TS_CHOP ||
	    regmap_read(map, TS_CON2, &val) || val != sel) {
		ret = -EIO;
		goto restore;
	}
	usleep_range(1000, 1200);
	ret = iio_read_channel_raw(ts->channel, &raw);
restore:
	/* Disconnect before changing the source and reverting the filter. */
	regmap_write(map, TS_CON2, TS_OFF);
	regmap_write(map, TS_CON1, 0);
	regmap_write(map, TS_CON3, 0);
	if (!mt8377_sensor_idle(map))
		return -EIO;
	if (ret < 0)
		return ret;
	return mt8377_temperature(&ts->cal, raw, temp);
}

static const struct thermal_zone_device_ops mt8377_thermal_ops = {
	.get_temp = mt8377_get_temp,
};

static int mt8377_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8377_thermal *ts;
	int ret, i;

	ts = devm_kzalloc_obj(dev, *ts);
	if (!ts)
		return -ENOMEM;
	ts->map = dev_get_regmap(dev->parent, "thermal");
	if (!ts->map)
		return dev_err_probe(dev, -ENODEV, "missing sensor controls\n");
	ts->channel = devm_iio_channel_get(dev, NULL);
	if (IS_ERR(ts->channel))
		return dev_err_probe(dev, PTR_ERR(ts->channel), "missing ADC channel\n");
	ret = mt8377_read_trim(dev, &ts->cal);
	if (ret)
		return dev_err_probe(dev, ret, "missing sensor calibration\n");

	mutex_init(&ts->lock);
	for (i = 0; i < ARRAY_SIZE(ts->sensor); i++) {
		struct thermal_zone_device *tz;

		ts->sensor[i].ts = ts;
		ts->sensor[i].id = i;
		tz = devm_thermal_of_zone_register(dev, i, &ts->sensor[i], &mt8377_thermal_ops);
		if (IS_ERR(tz) && PTR_ERR(tz) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(tz), "cannot register sensor %d\n", i);
	}

	return 0;
}

static const struct of_device_id mt8377_thermal_match[] = {
	{ .compatible = "mediatek,mt8377-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_thermal_match);

static struct platform_driver mt8377_thermal_driver = {
	.probe = mt8377_thermal_probe,
	.driver = {
		.name = "mt8377-thermal",
		.of_match_table = mt8377_thermal_match,
	},
};
module_platform_driver(mt8377_thermal_driver);

MODULE_DESCRIPTION("MediaTek MT8377 die temperature sensors");
MODULE_LICENSE("GPL");
