// SPDX-License-Identifier: GPL-2.0-only
/*
 * Himax HX83102E in-cell (TDDI) touchscreen on SPI, flash-less ("zero flash"):
 * the host downloads the touch firmware into the controller's SRAM every time
 * the panel comes up.
 *
 * Written for the Samsung Galaxy Tab A7 Lite (SM-T220). Protocol taken from
 * Samsung's GPL driver (drivers/input/touchscreen/mediatek/hxchipset_ot8,
 * Copyright (C) 2019 Himax Corporation) and the event format from
 * himax_hx83112b.c.
 */

#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define HX_SPI_WRITE		0xf2
#define HX_SPI_READ		0xf3

#define HX_CMD_AHB_ADDR		0x00
#define HX_CMD_AHB_RDATA	0x08
#define HX_CMD_AHB_DIR		0x0c
#define HX_CMD_INCR4		0x0d
#define HX_CMD_CONTI		0x13
#define HX_CMD_EVENT_STACK	0x30
#define HX_CMD_PSW_LB		0x31
#define HX_CMD_PSW_UB		0x32

#define HX_REG_SYSTEM_RESET	0x90000018
#define HX_REG_RELOAD_ACTIVE	0x90000048
#define HX_REG_CTRL_FW		0x9000005c
#define HX_REG_CENTRAL_STATE	0x900000a8
#define HX_REG_ICID		0x900000d0
#define HX_REG_TCON_RST		0x80020020
#define HX_REG_CRC_STATUS	0x80050000
#define HX_REG_CRC_RESULT	0x80050018
#define HX_REG_CRC_ADDR		0x80050020
#define HX_REG_CRC_CMD		0x80050028
#define HX_REG_FW_VENDOR	0x10007000
#define HX_REG_FW_VER		0x10007004
#define HX_REG_FW_CFG		0x10007084
#define HX_REG_INT_IS_EDGE	0x10007088
#define HX_REG_RXTX_MAXPT	0x100070f4
#define HX_REG_XY_RES		0x100070fc
#define HX_REG_SET_FRAME	0x10007294
#define HX_REG_RELOAD_DONE	0x100072c0
#define HX_REG_RAW_OUT_SEL	0x100072ec
#define HX_REG_FLASH_RELOAD	0x10007f00
#define HX_REG_SORTING_MODE	0x10007f04
#define HX_REG_HAND_BLADE	0x10007fe4

#define HX_ICID_HX83102E	0x83102e
#define HX_MAP_CFG_TABLE	0x00000a00
#define HX_CFG_TABLE_DEFAULT	0x10000
#define HX_DSRAM_SIZE		0x8000

#define HX_CHUNK		4096
#define HX_BUF_SIZE		(HX_CHUNK + 16)

#define HX_MAX_POINTS		10
#define HX_COORD_INFO_SIZE	56	/* 10 * 4 coords, 12 widths, 4 info */
#define HX_EVENT_SIZE		80	/* + 24 bytes Samsung finger info */

#define HX_FW_RETRY_MS		2000
#define HX_FW_RETRIES		90

struct hx_ts {
	struct spi_device *spi;
	struct device *dev;
	struct gpio_desc *rst;
	struct input_dev *input;
	struct touchscreen_properties props;
	struct drm_panel_follower follower;
	struct delayed_work fw_work;
	struct mutex lock;	/* firmware load vs panel state */
	struct mutex bus_lock;	/* tx/rx buffers */
	const char *fw_name;
	u8 *fw;
	size_t fw_size;
	u8 *tx;
	u8 *rx;
	unsigned int fw_tries;
	unsigned int events;
	unsigned int bad_events;
	unsigned int reloads;
	bool is_follower;
	bool panel_on;
	bool running;
};

static bool hx_debug;
module_param_named(debug, hx_debug, bool, 0644);

static int hx_bus_write(struct hx_ts *ts, u8 cmd, const void *data, size_t len)
{
	int ret;

	if (len + 2 > HX_BUF_SIZE)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);
	ts->tx[0] = HX_SPI_WRITE;
	ts->tx[1] = cmd;
	memcpy(ts->tx + 2, data, len);
	ret = spi_write(ts->spi, ts->tx, len + 2);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int hx_bus_write8(struct hx_ts *ts, u8 cmd, u8 val)
{
	return hx_bus_write(ts, cmd, &val, 1);
}

static int hx_bus_read(struct hx_ts *ts, u8 cmd, void *data, size_t len)
{
	struct spi_transfer xfer = { };
	int ret;

	if (len + 3 > HX_BUF_SIZE)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);
	memset(ts->tx, 0, len + 3);
	ts->tx[0] = HX_SPI_READ;
	ts->tx[1] = cmd;
	xfer.tx_buf = ts->tx;
	xfer.rx_buf = ts->rx;
	xfer.len = len + 3;
	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	if (!ret)
		memcpy(data, ts->rx + 3, len);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int hx_burst(struct hx_ts *ts, bool auto_add_4)
{
	int ret;

	ret = hx_bus_write8(ts, HX_CMD_CONTI, 0x31);
	if (ret)
		return ret;
	return hx_bus_write8(ts, HX_CMD_INCR4, 0x10 | auto_add_4);
}

/* one AHB write, at most HX_CHUNK bytes */
static int hx_reg_write(struct hx_ts *ts, u32 addr, const void *data, size_t len)
{
	u8 *buf;
	int ret;

	if (len > HX_CHUNK)
		return -EINVAL;

	ret = hx_burst(ts, len > 4);
	if (ret)
		return ret;

	buf = kmalloc(len + 4, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	put_unaligned_le32(addr, buf);
	memcpy(buf + 4, data, len);
	ret = hx_bus_write(ts, HX_CMD_AHB_ADDR, buf, len + 4);
	kfree(buf);
	return ret;
}

static int hx_reg_write32(struct hx_ts *ts, u32 addr, u32 val)
{
	__le32 v = cpu_to_le32(val);

	return hx_reg_write(ts, addr, &v, sizeof(v));
}

static int hx_reg_read(struct hx_ts *ts, u32 addr, void *data, size_t len)
{
	__le32 a = cpu_to_le32(addr);
	int ret;

	ret = hx_burst(ts, len > 4);
	if (ret)
		return ret;
	ret = hx_bus_write(ts, HX_CMD_AHB_ADDR, &a, sizeof(a));
	if (ret)
		return ret;
	ret = hx_bus_write8(ts, HX_CMD_AHB_DIR, 0x00);
	if (ret)
		return ret;
	return hx_bus_read(ts, HX_CMD_AHB_RDATA, data, len);
}

static int hx_reg_read32(struct hx_ts *ts, u32 addr, u32 *val)
{
	__le32 v = 0;
	int ret;

	ret = hx_reg_read(ts, addr, &v, sizeof(v));
	*val = le32_to_cpu(v);
	return ret;
}

static int hx_mem_write(struct hx_ts *ts, u32 addr, const u8 *data, size_t len)
{
	int ret;

	while (len) {
		size_t n = min_t(size_t, len, HX_CHUNK);

		ret = hx_reg_write(ts, addr, data, n);
		if (ret)
			return ret;
		addr += n;
		data += n;
		len -= n;
		udelay(100);
	}
	return 0;
}

static void hx_pin_reset(struct hx_ts *ts, unsigned int low_ms, unsigned int high_ms)
{
	gpiod_set_value_cansleep(ts->rst, 1);
	msleep(low_ms);
	gpiod_set_value_cansleep(ts->rst, 0);
	msleep(high_ms);
}

/* stop the firmware and enter safe mode */
static int hx_sense_off(struct hx_ts *ts)
{
	u32 val = 0;
	int i, ret;

	ret = hx_reg_write32(ts, HX_REG_CTRL_FW, 0xa5);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	for (i = 0; i < 6; i++) {
		ret = hx_bus_write8(ts, HX_CMD_PSW_LB, 0x27);
		if (ret)
			return ret;
		ret = hx_bus_write8(ts, HX_CMD_PSW_UB, 0x95);
		if (ret)
			return ret;

		ret = hx_reg_read32(ts, HX_REG_CENTRAL_STATE, &val);
		if (ret)
			return ret;
		if ((val & 0xff) == 0x0c) {
			ret = hx_reg_write32(ts, HX_REG_TCON_RST, 0);
			usleep_range(1000, 1100);
			return ret;
		}

		usleep_range(5000, 5100);
		hx_pin_reset(ts, 20, 50);
	}

	dev_err(ts->dev, "safe mode not entered (state %#010x)\n", val);
	return -EIO;
}

static u32 hx_crc(const u8 *buf, size_t len)
{
	u32 crc = 0xffffffff;
	size_t i;
	int j;

	for (i = 0; i + 4 <= len; i += 4) {
		crc ^= get_unaligned_le32(buf + i);
		for (j = 0; j < 32; j++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x82f63b78 : crc >> 1;
	}
	return crc;
}

static int hx_hw_crc(struct hx_ts *ts, u32 addr, size_t len, u32 *crc)
{
	u32 val;
	int i, ret;

	ret = hx_reg_write32(ts, HX_REG_CRC_ADDR, addr);
	if (ret)
		return ret;
	ret = hx_reg_write32(ts, HX_REG_CRC_CMD, 0x00990000 | ((len / 4) & 0xffff));
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		ret = hx_reg_read32(ts, HX_REG_CRC_STATUS, &val);
		if (ret)
			return ret;
		if (!(val & 1))
			return hx_reg_read32(ts, HX_REG_CRC_RESULT, crc);
		usleep_range(1000, 1100);
	}
	return -ETIMEDOUT;
}

static u32 hx_find_cfg_table(struct hx_ts *ts)
{
	const u8 *fw = ts->fw;
	u32 pos;

	/* optional description table: 16-byte rows { code, flash address, ... } */
	if (memchr_inv(fw, 0, 8) || fw[0x0e] != 0x87)
		return HX_CFG_TABLE_DEFAULT;

	for (pos = 0; pos + 16 <= 0x400; pos += 16) {
		if (!memchr_inv(fw + pos, 0, 16))
			break;
		if (get_unaligned_le32(fw + pos) == HX_MAP_CFG_TABLE)
			return get_unaligned_le32(fw + pos + 4);
	}
	return HX_CFG_TABLE_DEFAULT;
}

/* download firmware code + configuration into SRAM (controller in safe mode) */
static int hx_download(struct hx_ts *ts)
{
	const u8 *fw = ts->fw;
	u32 table = hx_find_cfg_table(ts);
	u32 code_addr, code_size, code_off;
	u32 base = U32_MAX, top = 0, crc, sw_crc;
	unsigned int parts, i;
	size_t cfg_size;
	u8 *cfg;
	int ret, try;

	if (table + 16 > ts->fw_size)
		return -EINVAL;
	parts = fw[table + 12];
	if (parts < 2 || table + parts * 16 > ts->fw_size)
		return -EINVAL;

	code_addr = get_unaligned_le32(fw + table);
	code_size = get_unaligned_le32(fw + table + 4);
	code_off = get_unaligned_le32(fw + table + 8);
	if ((u64)code_off + code_size > ts->fw_size)
		return -EINVAL;

	for (i = 1; i < parts; i++) {
		const u8 *e = fw + table + i * 16;
		u32 addr = get_unaligned_le32(e) & ~3U;
		u32 size = get_unaligned_le32(e + 4);
		u32 off = get_unaligned_le32(e + 8);

		if ((u64)off + size > ts->fw_size || size > HX_DSRAM_SIZE)
			return -EINVAL;
		base = min(base, addr);
		top = max(top, addr + size);
	}
	cfg_size = ALIGN(top - base, 16);
	if (top <= base || cfg_size > HX_DSRAM_SIZE || cfg_size > HX_CHUNK)
		return -EINVAL;

	cfg = kzalloc(cfg_size, GFP_KERNEL);
	if (!cfg)
		return -ENOMEM;
	for (i = 1; i < parts; i++) {
		const u8 *e = fw + table + i * 16;

		memcpy(cfg + ((get_unaligned_le32(e) & ~3U) - base),
		       fw + get_unaligned_le32(e + 8), get_unaligned_le32(e + 4));
	}
	sw_crc = hx_crc(cfg, cfg_size);

	for (try = 0; try < 3; try++) {
		ret = hx_mem_write(ts, code_addr, fw + code_off, code_size);
		if (ret)
			goto out;
		ret = hx_hw_crc(ts, code_addr, code_size, &crc);
		if (ret)
			goto out;
		if (!crc)
			break;
		dev_warn(ts->dev, "firmware CRC %#010x, retrying\n", crc);
	}
	if (crc) {
		ret = -EIO;
		goto out;
	}

	for (try = 0; try < 3; try++) {
		ret = hx_reg_write(ts, base, cfg, cfg_size);
		if (ret)
			goto out;
		ret = hx_hw_crc(ts, base, cfg_size, &crc);
		if (ret)
			goto out;
		if (crc == sw_crc)
			break;
		dev_warn(ts->dev, "config CRC %#010x != %#010x, retrying\n", crc, sw_crc);
	}
	if (crc != sw_crc) {
		ret = -EIO;
		goto out;
	}

	dev_info(ts->dev, "firmware in SRAM: %u bytes at %#x, config %zu bytes at %#x, CRC ok\n",
		 code_size, code_addr, cfg_size, base);
	/* N frame back to 1 for normal mode */
	ret = hx_reg_write32(ts, HX_REG_SET_FRAME, 1);
out:
	kfree(cfg);
	return ret;
}

static int hx_sense_on(struct hx_ts *ts)
{
	u8 conti = 0, incr = 0, dummy[4];
	u32 val = 0;
	int i, ret;

	/* interface on */
	ret = hx_bus_read(ts, HX_CMD_AHB_RDATA, dummy, sizeof(dummy));
	if (ret)
		return ret;
	for (i = 0; i < 10; i++) {
		hx_burst(ts, false);
		hx_bus_read(ts, HX_CMD_CONTI, &conti, 1);
		hx_bus_read(ts, HX_CMD_INCR4, &incr, 1);
		if (conti == 0x31 && incr == 0x10)
			break;
		usleep_range(1000, 1100);
	}

	ret = hx_reg_write32(ts, HX_REG_CTRL_FW, 0);
	if (ret)
		return ret;
	usleep_range(100, 110);
	ret = hx_reg_write32(ts, HX_REG_HAND_BLADE, 0xa55aa55a);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	hx_pin_reset(ts, 5, 5);

	/* run from SRAM */
	for (i = 0; i < 5; i++) {
		ret = hx_reg_write32(ts, HX_REG_RELOAD_ACTIVE, 0xec);
		if (ret)
			return ret;
		usleep_range(1000, 1100);
		ret = hx_reg_read32(ts, HX_REG_RELOAD_ACTIVE, &val);
		if (ret)
			return ret;
		if ((val & 0xffff) == 0x01ec)
			return 0;
	}
	dev_warn(ts->dev, "reload-to-active not confirmed (%#010x)\n", val);
	return 0;
}

static int hx_start(struct hx_ts *ts)
{
	u8 knock, info[8] = { };
	u32 val = 0, ver = 0, cfg = 0, vendor = 0, res = 0, edge = 0;
	int i, ret;

	hx_pin_reset(ts, 5, 5);
	ret = hx_bus_read(ts, HX_CMD_CONTI, &knock, 1);
	if (ret)
		return ret;

	ret = hx_sense_off(ts);
	if (ret)
		return ret;

	ret = hx_reg_read32(ts, HX_REG_ICID, &val);
	if (ret)
		return ret;
	if (val >> 8 != HX_ICID_HX83102E) {
		dev_err(ts->dev, "unexpected IC id %#010x\n", val);
		return -ENODEV;
	}
	dev_info_once(ts->dev, "HX83102E found on SPI (id %#010x)\n", val);

	ret = hx_reg_write32(ts, HX_REG_SYSTEM_RESET, 0x55);
	if (ret)
		return ret;
	ret = hx_sense_off(ts);
	if (ret)
		return ret;

	ret = hx_download(ts);
	if (ret)
		return ret;

	/* no flash to reload from */
	ret = hx_reg_write32(ts, HX_REG_FLASH_RELOAD, 0x00009aa9);
	if (ret)
		return ret;
	hx_reg_write32(ts, HX_REG_RAW_OUT_SEL, 0);
	hx_reg_write32(ts, HX_REG_SORTING_MODE, 0);
	hx_reg_write32(ts, HX_REG_RELOAD_DONE, 0);

	ret = hx_sense_on(ts);
	if (ret)
		return ret;

	for (i = 0; i < 30; i++) {
		ret = hx_reg_read32(ts, HX_REG_RELOAD_DONE, &val);
		if (ret)
			return ret;
		if (val == 0x000072c0)
			break;
		usleep_range(10000, 11000);
	}
	if (val != 0x000072c0)
		dev_warn(ts->dev, "firmware did not report reload done (%#010x)\n", val);

	hx_reg_read32(ts, HX_REG_FW_VER, &ver);
	hx_reg_read32(ts, HX_REG_FW_CFG, &cfg);
	hx_reg_read32(ts, HX_REG_FW_VENDOR, &vendor);
	hx_reg_read(ts, HX_REG_RXTX_MAXPT, info, sizeof(info));
	hx_reg_read32(ts, HX_REG_XY_RES, &res);
	hx_reg_read32(ts, HX_REG_INT_IS_EDGE, &edge);
	hx_reg_read32(ts, HX_REG_CENTRAL_STATE, &val);
	dev_info(ts->dev,
		 "firmware running: ver %#010x cfg %#010x vendor %#010x rx %u tx %u maxpt %u res %#010x int %s state %#04x\n",
		 ver, cfg, vendor, info[2], info[3], info[4], res,
		 (edge >> 8) & 1 ? "edge" : "level", val & 0xff);
	return 0;
}

static void hx_release_all(struct hx_ts *ts)
{
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void hx_stop_locked(struct hx_ts *ts)
{
	if (ts->running) {
		disable_irq(ts->spi->irq);
		ts->running = false;
		hx_release_all(ts);
	}
}

static void hx_fw_work(struct work_struct *work)
{
	struct hx_ts *ts = container_of(work, struct hx_ts, fw_work.work);
	const struct firmware *fw;
	int ret;

	mutex_lock(&ts->lock);
	if (!ts->panel_on)
		goto out;

	if (!ts->fw) {
		ret = firmware_request_nowarn(&fw, ts->fw_name, ts->dev);
		if (ret) {
			/* built in, so the root filesystem may not be there yet */
			if (ts->fw_tries++ < HX_FW_RETRIES)
				schedule_delayed_work(&ts->fw_work,
						      msecs_to_jiffies(HX_FW_RETRY_MS));
			else
				dev_err(ts->dev, "firmware %s not found: %d\n",
					ts->fw_name, ret);
			goto out;
		}
		if (fw->size < 0x400)
			ret = -EINVAL;
		else
			ts->fw = kvmemdup(fw->data, fw->size, GFP_KERNEL);
		ts->fw_size = fw->size;
		release_firmware(fw);
		if (!ts->fw) {
			dev_err(ts->dev, "firmware %s unusable\n", ts->fw_name);
			goto out;
		}
	}

	hx_stop_locked(ts);
	ret = hx_start(ts);
	if (ret) {
		dev_err(ts->dev, "touch start failed: %d\n", ret);
		goto out;
	}
	ts->running = true;
	enable_irq(ts->spi->irq);
out:
	mutex_unlock(&ts->lock);
}

static irqreturn_t hx_irq(int irq, void *data)
{
	struct hx_ts *ts = data;
	u8 buf[HX_EVENT_SIZE];
	unsigned int i, sum = 0;
	bool same = true;

	if (hx_bus_read(ts, HX_CMD_EVENT_STACK, buf, sizeof(buf)))
		return IRQ_HANDLED;

	if (hx_debug)
		dev_info(ts->dev, "event %*ph\n", HX_COORD_INFO_SIZE, buf);

	for (i = 0; i < HX_COORD_INFO_SIZE; i++) {
		sum += buf[i];
		if (buf[i] != buf[0])
			same = false;
	}

	if (same) {
		/* 0xeb/0xec/0xed: firmware fault, the controller needs a reload */
		if (buf[0] >= 0xeb && buf[0] <= 0xed && ts->reloads < 20) {
			ts->reloads++;
			dev_warn(ts->dev, "firmware fault %#04x, reloading\n", buf[0]);
			schedule_delayed_work(&ts->fw_work, 0);
		}
		ts->bad_events++;
		return IRQ_HANDLED;
	}
	if (sum & 0xff) {
		ts->bad_events++;
		return IRQ_HANDLED;
	}

	ts->events++;
	for (i = 0; i < HX_MAX_POINTS; i++) {
		u16 x = get_unaligned_be16(buf + i * 4);
		u16 y = get_unaligned_be16(buf + i * 4 + 2);
		u8 w = buf[HX_MAX_POINTS * 4 + i];

		if (x == 0xffff || y == 0xffff)
			continue;

		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->props, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, w);
		input_report_abs(ts->input, ABS_MT_WIDTH_MAJOR, w);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static void hx_panel_on(struct hx_ts *ts)
{
	mutex_lock(&ts->lock);
	ts->panel_on = true;
	ts->fw_tries = 0;
	mutex_unlock(&ts->lock);
	schedule_delayed_work(&ts->fw_work, 0);
}

static void hx_panel_off(struct hx_ts *ts)
{
	mutex_lock(&ts->lock);
	ts->panel_on = false;
	mutex_unlock(&ts->lock);
	cancel_delayed_work_sync(&ts->fw_work);

	mutex_lock(&ts->lock);
	hx_stop_locked(ts);
	gpiod_set_value_cansleep(ts->rst, 1);
	mutex_unlock(&ts->lock);
}

static int hx_panel_enabled(struct drm_panel_follower *follower)
{
	hx_panel_on(container_of(follower, struct hx_ts, follower));
	return 0;
}

static int hx_panel_disabling(struct drm_panel_follower *follower)
{
	hx_panel_off(container_of(follower, struct hx_ts, follower));
	return 0;
}

static const struct drm_panel_follower_funcs hx_follower_funcs = {
	.panel_enabled = hx_panel_enabled,
	.panel_disabling = hx_panel_disabling,
};

static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hx_ts *ts = dev_get_drvdata(dev);
	u32 state = 0, done = 0, ver = 0;
	int ret = -ENODEV;

	mutex_lock(&ts->lock);
	if (ts->running) {
		ret = hx_reg_read32(ts, HX_REG_CENTRAL_STATE, &state);
		hx_reg_read32(ts, HX_REG_RELOAD_DONE, &done);
		hx_reg_read32(ts, HX_REG_FW_VER, &ver);
	}
	mutex_unlock(&ts->lock);

	return sysfs_emit(buf,
			  "running %d panel %d bus %d state %#04x reload_done %#06x fw_ver %#010x events %u bad %u reloads %u\n",
			  ts->running, ts->panel_on, ret, state & 0xff, done, ver,
			  ts->events, ts->bad_events, ts->reloads);
}
static DEVICE_ATTR_RO(status);

static ssize_t reload_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct hx_ts *ts = dev_get_drvdata(dev);

	schedule_delayed_work(&ts->fw_work, 0);
	return count;
}
static DEVICE_ATTR_WO(reload);

static struct attribute *hx_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_reload.attr,
	NULL
};
ATTRIBUTE_GROUPS(hx);

static void hx_shutdown_action(void *data)
{
	hx_panel_off(data);
}

static int hx_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct hx_ts *ts;
	int error;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	ts->dev = dev;
	mutex_init(&ts->lock);
	mutex_init(&ts->bus_lock);
	INIT_DELAYED_WORK(&ts->fw_work, hx_fw_work);
	spi_set_drvdata(spi, ts);

	ts->tx = devm_kzalloc(dev, HX_BUF_SIZE, GFP_KERNEL | GFP_DMA);
	ts->rx = devm_kzalloc(dev, HX_BUF_SIZE, GFP_KERNEL | GFP_DMA);
	if (!ts->tx || !ts->rx)
		return -ENOMEM;

	spi->mode = SPI_MODE_3;
	spi->bits_per_word = 8;
	error = spi_setup(spi);
	if (error)
		return dev_err_probe(dev, error, "SPI setup failed\n");

	ts->fw_name = "Himax_mdt_firmware.bin";
	device_property_read_string(dev, "firmware-name", &ts->fw_name);

	error = devm_regulator_get_enable(dev, "vdd");
	if (error)
		return dev_err_probe(dev, error, "Failed to enable vdd\n");

	ts->rst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->rst))
		return dev_err_probe(dev, PTR_ERR(ts->rst), "Failed to get reset GPIO\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "Himax Touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(ts->input, ABS_MT_WIDTH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->props);
	error = input_mt_init_slots(ts->input, HX_MAX_POINTS,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;
	error = input_register_device(ts->input);
	if (error)
		return error;

	error = devm_request_threaded_irq(dev, spi->irq, NULL, hx_irq,
					  IRQF_ONESHOT | IRQF_NO_AUTOEN,
					  "himax-hx83102e", ts);
	if (error)
		return dev_err_probe(dev, error, "Failed to request IRQ\n");

	error = devm_add_action_or_reset(dev, hx_shutdown_action, ts);
	if (error)
		return error;

	ts->is_follower = drm_is_panel_follower(dev);
	if (ts->is_follower) {
		ts->follower.funcs = &hx_follower_funcs;
		error = devm_drm_panel_add_follower(dev, &ts->follower);
		if (error)
			return dev_err_probe(dev, error, "Failed to add panel follower\n");
	} else {
		hx_panel_on(ts);
	}

	return 0;
}

static const struct of_device_id hx_of_match[] = {
	{ .compatible = "himax,hx83102e-spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, hx_of_match);

static const struct spi_device_id hx_spi_id[] = {
	{ "hx83102e-spi" },
	{ }
};
MODULE_DEVICE_TABLE(spi, hx_spi_id);

static struct spi_driver hx_driver = {
	.probe = hx_probe,
	.id_table = hx_spi_id,
	.driver = {
		.name = "himax-hx83102e-spi",
		.of_match_table = hx_of_match,
		.dev_groups = hx_groups,
	},
};
module_spi_driver(hx_driver);

MODULE_DESCRIPTION("Himax HX83102E SPI zero-flash touchscreen driver");
MODULE_LICENSE("GPL");
