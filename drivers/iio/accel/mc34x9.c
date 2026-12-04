// SPDX-License-Identifier: GPL-2.0-only
/*
 * mCube MC34X9 (MC3419 / MC3479) 3-axis accelerometer, SPI.
 *
 * Minimal polled driver: raw X/Y/Z, scale, mount matrix. Enough for
 * iio-sensor-proxy style orientation detection. On the Samsung Galaxy Tab A7
 * Lite the chip sits on the SCP's SPI0 pins, muxed to the AP's SPI4.
 *
 * SPI protocol: read = (reg | 0x80), one dummy byte, data...; write = reg, data.
 */
#include <linux/delay.h>
#include <linux/iio/iio.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

#define MC34X9_REG_MODE		0x07
#define  MC34X9_MODE_STANDBY	0x00
#define  MC34X9_MODE_WAKE	0x01
#define MC34X9_REG_SR		0x08
#define  MC34X9_SR_25HZ		0x10
#define MC34X9_REG_XOUT_LSB	0x0d
#define MC34X9_REG_CHIP_ID	0x18
#define  MC34X9_CHIP_ID		0xa4
#define MC34X9_REG_RANGE	0x20
#define  MC34X9_RANGE_2G	0x00

struct mc34x9 {
	struct spi_device *spi;
	struct mutex lock;
	struct iio_mount_matrix orientation;
};

static int mc34x9_read(struct mc34x9 *st, u8 reg, u8 *buf, size_t len)
{
	u8 tx[2] = { reg | 0x80, 0 };

	return spi_write_then_read(st->spi, tx, sizeof(tx), buf, len);
}

static int mc34x9_write(struct mc34x9 *st, u8 reg, u8 val)
{
	u8 tx[2] = { reg, val };

	return spi_write(st->spi, tx, sizeof(tx));
}

static int mc34x9_start(struct mc34x9 *st)
{
	int ret;

	/* configuration registers are writable in standby only */
	ret = mc34x9_write(st, MC34X9_REG_MODE, MC34X9_MODE_STANDBY);
	if (ret)
		return ret;
	usleep_range(10000, 12000);
	ret = mc34x9_write(st, MC34X9_REG_RANGE, MC34X9_RANGE_2G);
	if (ret)
		return ret;
	ret = mc34x9_write(st, MC34X9_REG_SR, MC34X9_SR_25HZ);
	if (ret)
		return ret;
	ret = mc34x9_write(st, MC34X9_REG_MODE, MC34X9_MODE_WAKE);
	if (ret)
		return ret;
	msleep(50);
	return 0;
}

static const struct iio_mount_matrix *
mc34x9_get_mount_matrix(const struct iio_dev *indio_dev,
			const struct iio_chan_spec *chan)
{
	struct mc34x9 *st = iio_priv(indio_dev);

	return &st->orientation;
}

static const struct iio_chan_spec_ext_info mc34x9_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, mc34x9_get_mount_matrix),
	{ }
};

#define MC34X9_CHAN(_axis, _idx) {					\
	.type = IIO_ACCEL,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.address = _idx,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = mc34x9_ext_info,					\
}

static const struct iio_chan_spec mc34x9_channels[] = {
	MC34X9_CHAN(X, 0),
	MC34X9_CHAN(Y, 1),
	MC34X9_CHAN(Z, 2),
};

static int mc34x9_read_raw(struct iio_dev *indio_dev,
			   const struct iio_chan_spec *chan,
			   int *val, int *val2, long mask)
{
	struct mc34x9 *st = iio_priv(indio_dev);
	u8 buf[6];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		mutex_lock(&st->lock);
		ret = mc34x9_read(st, MC34X9_REG_XOUT_LSB, buf, sizeof(buf));
		mutex_unlock(&st->lock);
		if (ret)
			return ret;
		*val = (s16)(buf[chan->address * 2] |
			     (buf[chan->address * 2 + 1] << 8));
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* +-2 g over 16 bit: 9.80665 / 16384 m/s^2 per LSB */
		*val = 0;
		*val2 = 598550;
		return IIO_VAL_INT_PLUS_NANO;
	default:
		return -EINVAL;
	}
}

static const struct iio_info mc34x9_info = {
	.read_raw = mc34x9_read_raw,
};

static void mc34x9_standby(void *data)
{
	mc34x9_write(data, MC34X9_REG_MODE, MC34X9_MODE_STANDBY);
}

static int mc34x9_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct iio_dev *indio_dev;
	struct mc34x9 *st;
	u8 id;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;
	st = iio_priv(indio_dev);
	st->spi = spi;
	mutex_init(&st->lock);
	spi_set_drvdata(spi, indio_dev);

	ret = devm_regulator_get_enable_optional(dev, "vdd");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "vdd supply\n");
	ret = devm_regulator_get_enable_optional(dev, "vddio");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "vddio supply\n");
	usleep_range(5000, 6000);

	ret = mc34x9_read(st, MC34X9_REG_CHIP_ID, &id, 1);
	if (ret)
		return dev_err_probe(dev, ret, "chip id read\n");
	if (id != MC34X9_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected chip id 0x%02x\n", id);

	ret = iio_read_mount_matrix(dev, &st->orientation);
	if (ret)
		return ret;

	ret = mc34x9_start(st);
	if (ret)
		return dev_err_probe(dev, ret, "start\n");
	ret = devm_add_action_or_reset(dev, mc34x9_standby, st);
	if (ret)
		return ret;

	indio_dev->name = "mc34x9";
	indio_dev->info = &mc34x9_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = mc34x9_channels;
	indio_dev->num_channels = ARRAY_SIZE(mc34x9_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static int mc34x9_suspend(struct device *dev)
{
	struct mc34x9 *st = iio_priv(dev_get_drvdata(dev));

	return mc34x9_write(st, MC34X9_REG_MODE, MC34X9_MODE_STANDBY);
}

static int mc34x9_resume(struct device *dev)
{
	return mc34x9_start(iio_priv(dev_get_drvdata(dev)));
}

static DEFINE_SIMPLE_DEV_PM_OPS(mc34x9_pm_ops, mc34x9_suspend, mc34x9_resume);

static const struct of_device_id mc34x9_of_match[] = {
	{ .compatible = "mcube,mc3419" },
	{ }
};
MODULE_DEVICE_TABLE(of, mc34x9_of_match);

static const struct spi_device_id mc34x9_id[] = {
	{ "mc3419" },
	{ }
};
MODULE_DEVICE_TABLE(spi, mc34x9_id);

static struct spi_driver mc34x9_driver = {
	.driver = {
		.name = "mc34x9",
		.of_match_table = mc34x9_of_match,
		.pm = pm_sleep_ptr(&mc34x9_pm_ops),
	},
	.probe = mc34x9_probe,
	.id_table = mc34x9_id,
};
module_spi_driver(mc34x9_driver);

MODULE_DESCRIPTION("mCube MC34X9 accelerometer (SPI)");
MODULE_LICENSE("GPL");
