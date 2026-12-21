// SPDX-License-Identifier: GPL-2.0-only
/* Domintech DMARD08 three-axis accelerometer and temperature sensor */

#include <linux/bitops.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/units.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#define DMARD08_REG_TEMP		0x00
#define DMARD08_NUM_CHANNELS		4
#define DMARD08_BITS			11

struct dmard08_data {
	struct i2c_client *client;
	struct iio_mount_matrix orientation;
};

static const struct iio_mount_matrix *
dmard08_get_mount_matrix(const struct iio_dev *indio_dev,
			 const struct iio_chan_spec *chan)
{
	struct dmard08_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info dmard08_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_TYPE, dmard08_get_mount_matrix),
	{ }
};

#define DMARD08_SCAN_TYPE {			\
	.sign = 's',				\
	.realbits = DMARD08_BITS,		\
	.storagebits = 16,			\
	.endianness = IIO_CPU,			\
}

#define DMARD08_ACCEL_CHANNEL(_axis, _index) {				\
	.type = IIO_ACCEL,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = dmard08_ext_info,					\
	.scan_index = (_index),						\
	.scan_type = DMARD08_SCAN_TYPE,					\
}

static const struct iio_chan_spec dmard08_channels[] = {
	{
		.type = IIO_TEMP,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_OFFSET) |
				      BIT(IIO_CHAN_INFO_SCALE),
		.scan_index = 0,
		.scan_type = DMARD08_SCAN_TYPE,
	},
	DMARD08_ACCEL_CHANNEL(X, 1),
	DMARD08_ACCEL_CHANNEL(Y, 2),
	DMARD08_ACCEL_CHANNEL(Z, 3),
	IIO_CHAN_SOFT_TIMESTAMP(4),
};

static int dmard08_read_sample(struct dmard08_data *data, s16 *sample)
{
	u8 raw[2 * DMARD08_NUM_CHANNELS];
	int ret, i;

	/* All four outputs are latched for the duration of a transfer. */
	ret = i2c_smbus_read_i2c_block_data(data->client, DMARD08_REG_TEMP,
					    sizeof(raw), raw);
	if (ret < 0)
		return ret;
	if (ret != sizeof(raw))
		return -EIO;

	/* Each high byte is followed by the bottom three bits, right aligned. */
	for (i = 0; i < DMARD08_NUM_CHANNELS; i++) {
		u16 val = raw[2 * i] << 3 | (raw[2 * i + 1] & GENMASK(2, 0));

		sample[i] = sign_extend32(val, DMARD08_BITS - 1);
	}

	return 0;
}

static int dmard08_read_raw(struct iio_dev *indio_dev,
			    const struct iio_chan_spec *chan, int *val,
			    int *val2, long mask)
{
	struct dmard08_data *data = iio_priv(indio_dev);
	s16 sample[DMARD08_NUM_CHANNELS];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
		ret = dmard08_read_sample(data, sample);
		iio_device_release_direct(indio_dev);
		if (ret)
			return ret;
		*val = sample[chan->scan_index];
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_OFFSET:
		/* Temperature reads zero at 25 degrees C. */
		*val = 25 * 16;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_TEMP) {
			*val = MILLI;
			*val2 = 16;
			return IIO_VAL_FRACTIONAL;
		}
		*val = 0;
		*val2 = IIO_G_TO_M_S_2(NANO / 256);
		return IIO_VAL_INT_PLUS_NANO;
	default:
		return -EINVAL;
	}
}

static irqreturn_t dmard08_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct dmard08_data *data = iio_priv(indio_dev);
	struct {
		s16 chan[DMARD08_NUM_CHANNELS];
		aligned_s64 timestamp;
	} scan = { };
	s16 sample[DMARD08_NUM_CHANNELS];
	int bit, i = 0;

	if (!dmard08_read_sample(data, sample)) {
		iio_for_each_active_channel(indio_dev, bit)
			scan.chan[i++] = sample[bit];

		iio_push_to_buffers_with_ts(indio_dev, &scan, sizeof(scan), pf->timestamp);
	}

	iio_trigger_notify_done(indio_dev->trig);
	return IRQ_HANDLED;
}

static const struct iio_info dmard08_info = {
	.read_raw = dmard08_read_raw,
};

static int dmard08_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct dmard08_data *data;
	struct iio_dev *indio_dev;
	s16 sample[DMARD08_NUM_CHANNELS];
	int ret;

	/* A short combined I2C read also works on adapters with small FIFOs. */
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C) &&
	    !i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_READ_I2C_BLOCK))
		return -EOPNOTSUPP;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return ret;

	/* There is no ID register. Leave the writable thresholds intact. */
	ret = dmard08_read_sample(data, sample);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot read sensor outputs\n");

	indio_dev->name = "dmard08";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = dmard08_channels;
	indio_dev->num_channels = ARRAY_SIZE(dmard08_channels);
	indio_dev->info = &dmard08_info;

	ret = devm_iio_triggered_buffer_setup(dev, indio_dev, iio_pollfunc_store_time,
					      dmard08_trigger_handler, NULL);
	if (ret)
		return ret;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id dmard08_of_match[] = {
	{ .compatible = "domintech,dmard08" },
	{ }
};
MODULE_DEVICE_TABLE(of, dmard08_of_match);

static const struct i2c_device_id dmard08_id[] = {
	{ "dmard08" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, dmard08_id);

static struct i2c_driver dmard08_driver = {
	.driver = {
		.name = "dmard08",
		.of_match_table = dmard08_of_match,
	},
	.probe = dmard08_probe,
	.id_table = dmard08_id,
};
module_i2c_driver(dmard08_driver);

MODULE_DESCRIPTION("Domintech DMARD08 accelerometer and temperature sensor");
MODULE_LICENSE("GPL");
