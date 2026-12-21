// SPDX-License-Identifier: GPL-2.0-only
/* MEMSIC MMC3280MA three-axis magnetometer */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/unaligned.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#define MMC3280MA_DATA			0x00
#define MMC3280MA_STATUS		0x06
#define MMC3280MA_READY			BIT(0)
#define MMC3280MA_NVM_DONE		BIT(2)
#define MMC3280MA_CTRL			0x07
#define MMC3280MA_MEASURE		BIT(0)
#define MMC3280MA_RM			BIT(5)
#define MMC3280MA_RRM			BIT(6)

#define MMC3280MA_NUM_CHANNELS		3
#define MMC3280MA_BITS			13
#define MMC3280MA_ZERO			BIT(12)
#define MMC3280MA_REFRESH_SAMPLES	150

struct mmc3280ma_data {
	struct i2c_client *client;
	struct iio_mount_matrix orientation;
	unsigned int remaining;
};

static const struct iio_mount_matrix *
mmc3280ma_get_mount_matrix(const struct iio_dev *indio_dev,
			   const struct iio_chan_spec *chan)
{
	struct mmc3280ma_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info mmc3280ma_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_TYPE, mmc3280ma_get_mount_matrix),
	{ }
};

#define MMC3280MA_CHANNEL(_axis, _index) {				\
	.type = IIO_MAGN,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = mmc3280ma_ext_info,					\
	.scan_index = (_index),						\
	.scan_type = {							\
		.sign = 's',						\
		.realbits = MMC3280MA_BITS,				\
		.storagebits = 16,					\
		.endianness = IIO_CPU,					\
	},								\
}

static const struct iio_chan_spec mmc3280ma_channels[] = {
	MMC3280MA_CHANNEL(X, 0),
	MMC3280MA_CHANNEL(Y, 1),
	MMC3280MA_CHANNEL(Z, 2),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static int mmc3280ma_command(struct i2c_client *client, u8 cmd, unsigned int delay_ms)
{
	int ret;

	ret = i2c_smbus_write_byte_data(client, MMC3280MA_CTRL, cmd);
	if (ret < 0)
		return ret;

	fsleep(delay_ms * 1000);
	return 0;
}

static int mmc3280ma_refresh(struct i2c_client *client)
{
	int ret, restore;

	/*
	 * Periodically re-magnetize the bridges in both directions. Discard
	 * the reversed sample and restore normal polarity even on error.
	 */
	ret = mmc3280ma_command(client, MMC3280MA_RRM, 10);
	if (!ret)
		ret = mmc3280ma_command(client, MMC3280MA_MEASURE, 50);

	restore = mmc3280ma_command(client, MMC3280MA_RM, 100);
	return ret ?: restore;
}

/* The IIO direct-mode lock or the one-shot trigger serializes conversions. */
static int mmc3280ma_read_sample(struct mmc3280ma_data *data, s16 *sample)
{
	struct i2c_client *client = data->client;
	u8 raw[2 * MMC3280MA_NUM_CHANNELS];
	int status, ret, i;

	if (!data->remaining) {
		ret = mmc3280ma_refresh(client);
		if (ret)
			return ret;
		data->remaining = MMC3280MA_REFRESH_SAMPLES;
	}

	/* READY can stay set across a read, so always wait for a new sample. */
	ret = mmc3280ma_command(client, MMC3280MA_MEASURE, 10);
	if (ret)
		return ret;
	data->remaining--;

	ret = read_poll_timeout(i2c_smbus_read_byte_data, status,
				status < 0 || (status & MMC3280MA_READY),
				1000, 40000, false, client, MMC3280MA_STATUS);
	if (ret)
		return ret;
	if (status < 0)
		return status;
	if (!(status & MMC3280MA_NVM_DONE))
		return -EIO;

	ret = i2c_smbus_read_i2c_block_data(client, MMC3280MA_DATA, sizeof(raw), raw);
	if (ret < 0)
		return ret;
	if (ret != sizeof(raw))
		return -EIO;

	for (i = 0; i < MMC3280MA_NUM_CHANNELS; i++) {
		u16 val = get_unaligned_le16(&raw[2 * i]);

		if (val >= BIT(MMC3280MA_BITS))
			return -ERANGE;

		sample[i] = val - MMC3280MA_ZERO;
	}

	return 0;
}

static int mmc3280ma_read_raw(struct iio_dev *indio_dev,
			     const struct iio_chan_spec *chan, int *val,
			     int *val2, long mask)
{
	struct mmc3280ma_data *data = iio_priv(indio_dev);
	s16 sample[MMC3280MA_NUM_CHANNELS];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
		ret = mmc3280ma_read_sample(data, sample);
		iio_device_release_direct(indio_dev);
		if (ret)
			return ret;
		*val = sample[chan->scan_index];
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = 1;
		*val2 = 9;	/* 512 counts per gauss */
		return IIO_VAL_FRACTIONAL_LOG2;
	default:
		return -EINVAL;
	}
}

static irqreturn_t mmc3280ma_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct mmc3280ma_data *data = iio_priv(indio_dev);
	struct {
		s16 chan[MMC3280MA_NUM_CHANNELS];
		aligned_s64 timestamp;
	} scan = { };
	s16 sample[MMC3280MA_NUM_CHANNELS];
	int bit, i = 0;

	if (!mmc3280ma_read_sample(data, sample)) {
		iio_for_each_active_channel(indio_dev, bit)
			scan.chan[i++] = sample[bit];

		iio_push_to_buffers_with_ts(indio_dev, &scan, sizeof(scan), pf->timestamp);
	}

	iio_trigger_notify_done(indio_dev->trig);
	return IRQ_HANDLED;
}

static const struct iio_info mmc3280ma_info = {
	.read_raw = mmc3280ma_read_raw,
};

static int mmc3280ma_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct mmc3280ma_data *data;
	struct iio_dev *indio_dev;
	s16 sample[MMC3280MA_NUM_CHANNELS];
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C) &&
	    !i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA |
					      I2C_FUNC_SMBUS_READ_I2C_BLOCK))
		return -EOPNOTSUPP;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return ret;

	/* Board-declared devices only. Check status before any writes. */
	ret = i2c_smbus_read_byte_data(client, MMC3280MA_STATUS);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Cannot read status\n");
	if (!(ret & MMC3280MA_NVM_DONE))
		return dev_err_probe(dev, -ENODEV, "NVM not ready\n");

	ret = mmc3280ma_read_sample(data, sample);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot read sensor outputs\n");

	indio_dev->name = "mmc3280ma";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = mmc3280ma_channels;
	indio_dev->num_channels = ARRAY_SIZE(mmc3280ma_channels);
	indio_dev->info = &mmc3280ma_info;

	ret = devm_iio_triggered_buffer_setup(dev, indio_dev, iio_pollfunc_store_time,
					      mmc3280ma_trigger_handler, NULL);
	if (ret)
		return ret;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id mmc3280ma_of_match[] = {
	{ .compatible = "memsic,mmc3280ma" },
	{ }
};
MODULE_DEVICE_TABLE(of, mmc3280ma_of_match);

static const struct i2c_device_id mmc3280ma_id[] = {
	{ "mmc3280ma" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mmc3280ma_id);

static struct i2c_driver mmc3280ma_driver = {
	.driver = {
		.name = "mmc3280ma",
		.of_match_table = mmc3280ma_of_match,
	},
	.probe = mmc3280ma_probe,
	.id_table = mmc3280ma_id,
};
module_i2c_driver(mmc3280ma_driver);

MODULE_DESCRIPTION("MEMSIC MMC3280MA magnetometer");
MODULE_LICENSE("GPL");
