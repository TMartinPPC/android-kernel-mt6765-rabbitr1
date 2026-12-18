// SPDX-License-Identifier: GPL-2.0-only
/*
 * Voltafield AF6133E 3-axis magnetometer
 *
 * Register sequence taken from the vendor MediaTek drivers
 * (drivers/misc/mediatek/sensors-1.0/magnetometer/af6133e, e.g.
 * github.com/Teracube-Inc/kernel_teracube_mt6765-4.19 and
 * github.com/gemian/cosmo-linux-kernel-4.4 af6133e-new):
 * product code 0x68 at 0x00, "golden mode" setup, one single measurement
 * triggered by writing 0x01 to 0x0a (vendor waits 8 ms), X/Y/Z as
 * little-endian s16 from 0x03, 0.15 uT per LSB.
 *
 * Not ported: the vendor's coil self-test (per-axis gain and cross-axis
 * terms), the Z offset and the temperature compensation.  The output is
 * the raw field.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>

#define AF6133E_REG_PCODE	0x00
#define AF6133E_PCODE		0x68
#define AF6133E_REG_OUT		0x03	/* 3 x 16 bit little endian: X, Y, Z */
#define AF6133E_REG_MEASURE	0x0a
#define AF6133E_MEASURE_ONE	0x01
#define AF6133E_REG_AVG		0x13
#define AF6133E_REG_SR_MODE	0x14
#define AF6133E_REG_AVG_2ND	0x15
#define AF6133E_REG_OSR		0x16
#define AF6133E_REG_OSC_FREQ	0x19
#define AF6133E_REG_XY_WAITING	0x32
#define AF6133E_REG_MAX		0x3f

/* The vendor waits 8 ms after a trigger; keep a margin. */
#define AF6133E_MEAS_US		10000

static const struct reg_sequence af6133e_init_seq[] = {
	{ AF6133E_REG_AVG,	  0x47 },
	{ AF6133E_REG_SR_MODE,	  0x0d },
	{ AF6133E_REG_OSR,	  0x3d },
	{ AF6133E_REG_OSC_FREQ,	  0x3f },
	{ AF6133E_REG_XY_WAITING, 0x07 },
	{ AF6133E_REG_AVG_2ND,	  0x50 },
};

struct af6133e {
	struct regmap *regmap;
	struct mutex lock;
};

static int af6133e_measure(struct af6133e *d, __le16 buf[3])
{
	int ret;

	ret = regmap_write(d->regmap, AF6133E_REG_MEASURE, AF6133E_MEASURE_ONE);
	if (ret)
		return ret;
	fsleep(AF6133E_MEAS_US);
	return regmap_bulk_read(d->regmap, AF6133E_REG_OUT, buf, 6);
}

static int af6133e_read_raw(struct iio_dev *indio, struct iio_chan_spec const *ch,
			    int *val, int *val2, long mask)
{
	struct af6133e *d = iio_priv(indio);
	__le16 buf[3];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		mutex_lock(&d->lock);
		ret = af6133e_measure(d, buf);
		mutex_unlock(&d->lock);
		if (ret)
			return ret;
		*val = (s16)le16_to_cpu(buf[ch->scan_index]);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* 0.15 uT = 0.0015 gauss per LSB */
		*val = 0;
		*val2 = 1500000;
		return IIO_VAL_INT_PLUS_NANO;
	}
	return -EINVAL;
}

static const struct iio_info af6133e_info = {
	.read_raw = af6133e_read_raw,
};

#define AF6133E_CHAN(_i, _ax) {						\
	.type = IIO_MAGN,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_ax,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.scan_index = _i,						\
}

static const struct iio_chan_spec af6133e_channels[] = {
	AF6133E_CHAN(0, X), AF6133E_CHAN(1, Y), AF6133E_CHAN(2, Z),
};

static const struct regmap_config af6133e_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AF6133E_REG_MAX,
};

static int af6133e_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio;
	struct af6133e *d;
	unsigned int v;
	int ret;

	indio = devm_iio_device_alloc(dev, sizeof(*d));
	if (!indio)
		return -ENOMEM;
	d = iio_priv(indio);
	mutex_init(&d->lock);

	d->regmap = devm_regmap_init_i2c(client, &af6133e_regmap);
	if (IS_ERR(d->regmap))
		return PTR_ERR(d->regmap);

	ret = regmap_read(d->regmap, AF6133E_REG_PCODE, &v);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read product code\n");
	if (v != AF6133E_PCODE)
		return dev_err_probe(dev, -ENODEV, "unexpected product code 0x%02x\n", v);

	ret = regmap_multi_reg_write(d->regmap, af6133e_init_seq,
				     ARRAY_SIZE(af6133e_init_seq));
	if (ret)
		return dev_err_probe(dev, ret, "init failed\n");
	fsleep(5000);

	indio->name = "af6133e";
	indio->info = &af6133e_info;
	indio->modes = INDIO_DIRECT_MODE;
	indio->channels = af6133e_channels;
	indio->num_channels = ARRAY_SIZE(af6133e_channels);
	return devm_iio_device_register(dev, indio);
}

static const struct of_device_id af6133e_of_match[] = {
	{ .compatible = "voltafield,af6133e" },
	{ }
};
MODULE_DEVICE_TABLE(of, af6133e_of_match);

static const struct i2c_device_id af6133e_id[] = {
	{ "af6133e" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, af6133e_id);

static struct i2c_driver af6133e_driver = {
	.driver = {
		.name = "af6133e",
		.of_match_table = af6133e_of_match,
	},
	.probe = af6133e_probe,
	.id_table = af6133e_id,
};
module_i2c_driver(af6133e_driver);

MODULE_DESCRIPTION("Voltafield AF6133E magnetometer");
MODULE_LICENSE("GPL");
