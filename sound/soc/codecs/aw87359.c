// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW87359 class-K speaker amplifier (I2C controlled, analog in).
 *
 * The chip has no audio interface: it is switched on by writing a register
 * profile and off by clearing the system control register. The profiles come
 * from the vendor's "ACF" tuning container (the same file format the AW87390
 * uses), which holds one register list per device index and use case; only
 * the "Music" profile is used.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/unaligned.h>
#include <sound/soc.h>

#define AW87359_REG_CHIPID	0x00
#define AW87359_REG_SYSCTRL	0x01
#define AW87359_CHIPID		0x59

#define AW87359_ACF_ID		0x0a15f908
#define AW87359_ACF_HDR_LEN	80
#define AW87359_ACF_DDE_LEN	64
#define AW87359_ACF_NAME	"aw87359"
#define AW87359_PROFILE_MUSIC	0
#define AW87359_SEC_TYPE_REG	0
#define AW87359_MAX_REGS	64

struct aw87359 {
	struct i2c_client *i2c;
	u32 dev_index;
	const char *fw_name;
	u8 regs[AW87359_MAX_REGS * 2];
	unsigned int num_regs;
	bool fw_tried;
};

static int aw87359_load_profile(struct aw87359 *aw)
{
	struct device *dev = &aw->i2c->dev;
	const struct firmware *fw;
	u32 num, table, i;
	int ret;

	if (aw->num_regs)
		return 0;
	if (aw->fw_tried)
		return -ENOENT;
	aw->fw_tried = true;

	ret = request_firmware(&fw, aw->fw_name, dev);
	if (ret) {
		dev_err(dev, "no tuning file %s (%d), amplifier stays off\n",
			aw->fw_name, ret);
		return ret;
	}

	ret = -EINVAL;
	if (fw->size < AW87359_ACF_HDR_LEN ||
	    get_unaligned_le32(fw->data) != AW87359_ACF_ID)
		goto out;
	num = get_unaligned_le32(fw->data + 56);
	table = get_unaligned_le32(fw->data + 60);
	if (table > fw->size || num > (fw->size - table) / AW87359_ACF_DDE_LEN)
		goto out;

	ret = -ENOENT;
	for (i = 0; i < num; i++) {
		const u8 *dde = fw->data + table + i * AW87359_ACF_DDE_LEN;
		u32 size = get_unaligned_le32(dde + 32);
		u32 off = get_unaligned_le32(dde + 36);

		if (strncmp(dde + 4, AW87359_ACF_NAME, 16) ||
		    get_unaligned_le16(dde + 20) != aw->dev_index ||
		    get_unaligned_le16(dde + 26) != AW87359_PROFILE_MUSIC ||
		    get_unaligned_le32(dde + 28) != AW87359_SEC_TYPE_REG)
			continue;
		if (!size || size & 1 || size > sizeof(aw->regs) ||
		    off > fw->size || size > fw->size - off) {
			ret = -EINVAL;
			break;
		}
		memcpy(aw->regs, fw->data + off, size);
		aw->num_regs = size / 2;
		ret = 0;
		break;
	}
out:
	if (ret)
		dev_err(dev, "%s: no usable music profile for amplifier %u (%d)\n",
			aw->fw_name, aw->dev_index, ret);
	release_firmware(fw);
	return ret;
}

static int aw87359_power(struct aw87359 *aw, bool on)
{
	unsigned int i;
	int ret;

	if (!on)
		return i2c_smbus_write_byte_data(aw->i2c, AW87359_REG_SYSCTRL, 0);

	ret = aw87359_load_profile(aw);
	if (ret)
		return 0;	/* stay silent, do not fail the whole stream */

	for (i = 0; i < aw->num_regs; i++) {
		ret = i2c_smbus_write_byte_data(aw->i2c, aw->regs[2 * i],
						aw->regs[2 * i + 1]);
		if (ret) {
			dev_err(&aw->i2c->dev, "write reg 0x%02x failed (%d)\n",
				aw->regs[2 * i], ret);
			return ret;
		}
	}
	return 0;
}

static int aw87359_drv_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *c = snd_soc_dapm_to_component(w->dapm);
	struct aw87359 *aw = snd_soc_component_get_drvdata(c);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		return aw87359_power(aw, true);
	case SND_SOC_DAPM_PRE_PMD:
		return aw87359_power(aw, false);
	}
	return 0;
}

static const struct snd_soc_dapm_widget aw87359_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("IN"),
	SND_SOC_DAPM_OUT_DRV_E("DRV", SND_SOC_NOPM, 0, 0, NULL, 0, aw87359_drv_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route aw87359_dapm_routes[] = {
	{ "DRV", NULL, "IN" },
	{ "OUT", NULL, "DRV" },
};

static const struct snd_soc_component_driver aw87359_component = {
	.dapm_widgets = aw87359_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aw87359_dapm_widgets),
	.dapm_routes = aw87359_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(aw87359_dapm_routes),
};

static int aw87359_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct aw87359 *aw;
	int id;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;
	aw->i2c = i2c;
	i2c_set_clientdata(i2c, aw);

	id = i2c_smbus_read_byte_data(i2c, AW87359_REG_CHIPID);
	if (id < 0)
		return dev_err_probe(dev, id, "cannot read the chip id\n");
	if (id != AW87359_CHIPID)
		return dev_err_probe(dev, -ENODEV, "unexpected chip id 0x%02x\n", id);

	device_property_read_u32(dev, "awinic,dev-index", &aw->dev_index);
	aw->fw_name = "aw87359_acf.bin";
	device_property_read_string(dev, "firmware-name", &aw->fw_name);

	/* off until a stream needs it */
	i2c_smbus_write_byte_data(i2c, AW87359_REG_SYSCTRL, 0);

	return devm_snd_soc_register_component(dev, &aw87359_component, NULL, 0);
}

static const struct of_device_id aw87359_of_match[] = {
	{ .compatible = "awinic,aw87359" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw87359_of_match);

static const struct i2c_device_id aw87359_i2c_id[] = {
	{ "aw87359" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw87359_i2c_id);

static struct i2c_driver aw87359_i2c_driver = {
	.driver = {
		.name = "aw87359",
		.of_match_table = aw87359_of_match,
	},
	.probe = aw87359_i2c_probe,
	.id_table = aw87359_i2c_id,
};
module_i2c_driver(aw87359_i2c_driver);

MODULE_DESCRIPTION("Awinic AW87359 speaker amplifier driver");
MODULE_LICENSE("GPL");
