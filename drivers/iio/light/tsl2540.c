// SPDX-License-Identifier: GPL-2.0-only
/*
 * ams TSL2540 ambient light sensor (I2C), minimal polled driver.
 *
 * Fixed setup: 100.8 ms integration, 4x gain. in_illuminance_raw is the
 * visible channel; with in_illuminance_scale it gives an approximate lux
 * figure (ams open-air figure, not corrected for the cover glass or for IR).
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>

#define TSL2540_REG_ENABLE	0x80
#define  TSL2540_ENABLE_PON	BIT(0)
#define  TSL2540_ENABLE_AEN	BIT(1)
#define TSL2540_REG_ATIME	0x81
#define  TSL2540_ATIME_100MS	0x23	/* (35 + 1) * 2.8 ms */
#define TSL2540_REG_CFG1	0x90
#define  TSL2540_CFG1_AGAIN_4X	0x01
#define TSL2540_REG_ID		0x92
#define  TSL2540_ID		0xe4
#define TSL2540_REG_VISDATA	0x94
#define TSL2540_REG_IRDATA	0x96

static int tsl2540_power(struct i2c_client *client, bool on)
{
	int ret;

	if (!on)
		return i2c_smbus_write_byte_data(client, TSL2540_REG_ENABLE, 0);

	ret = i2c_smbus_write_byte_data(client, TSL2540_REG_ENABLE, TSL2540_ENABLE_PON);
	if (ret)
		return ret;
	ret = i2c_smbus_write_byte_data(client, TSL2540_REG_ATIME, TSL2540_ATIME_100MS);
	if (ret)
		return ret;
	ret = i2c_smbus_write_byte_data(client, TSL2540_REG_CFG1, TSL2540_CFG1_AGAIN_4X);
	if (ret)
		return ret;
	return i2c_smbus_write_byte_data(client, TSL2540_REG_ENABLE,
					 TSL2540_ENABLE_PON | TSL2540_ENABLE_AEN);
}

static const struct iio_chan_spec tsl2540_channels[] = {
	{
		.type = IIO_LIGHT,
		.address = TSL2540_REG_VISDATA,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) | BIT(IIO_CHAN_INFO_SCALE),
	}, {
		.type = IIO_INTENSITY,
		.modified = 1,
		.channel2 = IIO_MOD_LIGHT_IR,
		.address = TSL2540_REG_IRDATA,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

static int tsl2540_read_raw(struct iio_dev *indio_dev,
			    const struct iio_chan_spec *chan,
			    int *val, int *val2, long mask)
{
	struct i2c_client *client = iio_device_get_drvdata(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = i2c_smbus_read_word_data(client, chan->address);
		if (ret < 0)
			return ret;
		*val = ret;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* lux per count = DGF / (ms * gain) = 53 / (100.8 * 4) */
		*val = 0;
		*val2 = 131448;
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static const struct iio_info tsl2540_info = {
	.read_raw = tsl2540_read_raw,
};

static void tsl2540_off(void *data)
{
	tsl2540_power(data, false);
}

static int tsl2540_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	int ret;

	ret = devm_regulator_get_enable_optional(dev, "vdd");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "vdd supply\n");

	ret = i2c_smbus_read_byte_data(client, TSL2540_REG_ID);
	if (ret < 0)
		return dev_err_probe(dev, ret, "id read\n");
	if (ret != TSL2540_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected id 0x%02x\n", ret);

	indio_dev = devm_iio_device_alloc(dev, 0);
	if (!indio_dev)
		return -ENOMEM;
	iio_device_set_drvdata(indio_dev, client);
	i2c_set_clientdata(client, indio_dev);

	ret = tsl2540_power(client, true);
	if (ret)
		return dev_err_probe(dev, ret, "power on\n");
	ret = devm_add_action_or_reset(dev, tsl2540_off, client);
	if (ret)
		return ret;

	indio_dev->name = "tsl2540";
	indio_dev->info = &tsl2540_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = tsl2540_channels;
	indio_dev->num_channels = ARRAY_SIZE(tsl2540_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static int tsl2540_suspend(struct device *dev)
{
	return tsl2540_power(to_i2c_client(dev), false);
}

static int tsl2540_resume(struct device *dev)
{
	return tsl2540_power(to_i2c_client(dev), true);
}

static DEFINE_SIMPLE_DEV_PM_OPS(tsl2540_pm_ops, tsl2540_suspend, tsl2540_resume);

static const struct of_device_id tsl2540_of_match[] = {
	{ .compatible = "ams,tsl2540" },
	{ }
};
MODULE_DEVICE_TABLE(of, tsl2540_of_match);

static const struct i2c_device_id tsl2540_id[] = {
	{ "tsl2540" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tsl2540_id);

static struct i2c_driver tsl2540_driver = {
	.driver = {
		.name = "tsl2540",
		.of_match_table = tsl2540_of_match,
		.pm = pm_sleep_ptr(&tsl2540_pm_ops),
	},
	.probe = tsl2540_probe,
	.id_table = tsl2540_id,
};
module_i2c_driver(tsl2540_driver);

MODULE_DESCRIPTION("ams TSL2540 ambient light sensor");
MODULE_LICENSE("GPL");
