// SPDX-License-Identifier: GPL-2.0
/*
 * MT6357 PMIC ACCDET (headset detect) ASoC jack driver
 *
 * Reduced port of the vendor "mt6357-accdet.c" (Argus Lin, MediaTek) as shipped
 * in the Samsung SM-T220 GPL kernel.  The register sequence and the state
 * machine are the vendor's; kept: PMIC EINT0 plug detection, the AUXADC
 * "no comparator" pole check (3-pole / 4-pole) and the three key headset
 * buttons.  Dropped: moisture detection, AP GPIO EINT, EINT1 / bi-EINT, 4-key
 * mode, the char device, sysfs debug files and the Samsung notifier.
 *
 * Copyright (C) 2019 MediaTek Inc.
 */

#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/mfd/mt6357/core.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/soc.h>

#include "mt6357-accdet.h"

/* ---- registers (names follow the vendor header, addresses from mt6357/registers.h) */
#define ACCDET_EN_ADDR			MT6357_ACCDET_CON1
#define ACCDET_EN_SFT			0
#define ACCDET_SEQ_INIT_ADDR		MT6357_ACCDET_CON1
#define ACCDET_SEQ_INIT_SFT		1
#define ACCDET_EINT0_EN_ADDR		MT6357_ACCDET_CON1
#define ACCDET_EINT0_EN_SFT		2
#define ACCDET_PWM_EN_ADDR		MT6357_ACCDET_CON2	/* [2:0] CMP/VTH/MICBIAS PWM en, [10:8] idle */
#define ACCDET_PWM_IDLE_SFT		8
#define ACCDET_EINT0_PWM_EN_SFT		3
#define ACCDET_EINT0_PWM_IDLE_SFT	11
#define ACCDET_PWM_WIDTH_ADDR		MT6357_ACCDET_CON3
#define ACCDET_PWM_THRESH_ADDR		MT6357_ACCDET_CON4
#define ACCDET_RISE_DELAY_ADDR		MT6357_ACCDET_CON5
#define ACCDET_DEBOUNCE0_ADDR		MT6357_ACCDET_CON6
#define ACCDET_DEBOUNCE1_ADDR		MT6357_ACCDET_CON7
#define ACCDET_DEBOUNCE3_ADDR		MT6357_ACCDET_CON9
#define ACCDET_DEBOUNCE4_ADDR		MT6357_ACCDET_CON10
#define ACCDET_IRQ_ADDR			MT6357_ACCDET_CON12
#define ACCDET_IRQ_MASK			BIT(0)
#define ACCDET_EINT0_IRQ_MASK		BIT(2)
#define ACCDET_IRQ_CLR_SFT		8
#define ACCDET_EINT0_IRQ_CLR_SFT	10
#define ACCDET_EINT0_IRQ_POL_SFT	14
#define ACCDET_MEM_IN_ADDR		MT6357_ACCDET_CON14
#define ACCDET_MEM_IN_SFT		6
#define ACCDET_EINT0_DEB_ADDR		MT6357_ACCDET_CON15	/* debounce [6:3], PWM thresh [10:8], width [13:12] */
#define ACCDET_EINT0_DEB_SFT		3
#define ACCDET_EINT0_MEM_IN_ADDR	MT6357_ACCDET_CON18
#define ACCDET_EINT0_MEM_IN_SFT		10
#define ACCDET_HWEN_SEL_ADDR		MT6357_ACCDET_CON24
#define ACCDET_HWMODE_SEL_BIT		BIT(2)
#define ACCDET_FAST_DISCHARGE_BIT	BIT(4)
#define ACCDET_EINT0_DEB_IN_256		0x0e
#define ACCDET_EINT0_DEB_OUT_012	0x01

#define RG_ACCDET_RST_ADDR		MT6357_AUD_TOP_RST_CON0
#define RG_ACCDET_RST_SFT		1
#define RG_INT_STATUS_ACCDET_ADDR	MT6357_AUD_TOP_INT_STATUS0
#define RG_INT_STATUS_ACCDET_SFT	5
#define RG_INT_STATUS_ACCDET_EINT0_SFT	6
#define RG_AUDPWDBMICBIAS1_ADDR		MT6357_AUDENC_ANA_CON9
#define RG_AUDMICBIAS1VREF_SFT		4
#define RG_AUDMICBIAS1DCSW1PEN_SFT	8
#define RG_AUDACCDETMICBIAS0PULLLOW_ADDR MT6357_AUDENC_ANA_CON10
#define RG_ACCDET_MODE_ANA10_MODE1	0x1c07
#define RG_ACCDET_MODE_ANA10_MODE2	0x0887
#define RG_ACCDET_MODE_ANA10_MODE6	0x0887
#define RG_AUDSPARE_ADDR		MT6357_AUDENC_ANA_CON6
#define RG_AUDSPARE_FSTDSCHRG_ANALOG_DIR_EN BIT(5)
#define RG_AUDSPARE_FSTDSCHRG_IMPR_EN	BIT(7)

#define ACCDET_STATE_AB_MASK		0x03
#define ACCDET_STATE_AB_00		0x00
#define ACCDET_STATE_AB_01		0x01
#define ACCDET_STATE_AB_11		0x03

#define ACCDET_ACK_TIMEOUT_US		400
#define ACCDET_MICBIAS_DISABLE_DELAY	msecs_to_jiffies(6000)
#define ACCDET_OPEN_CABLE_DELAY		msecs_to_jiffies(1000)

/* headset modes (DT accdet-mic-mode) */
#define HEADSET_MODE_1			1	/* ACC */
#define HEADSET_MODE_2			2	/* DCC, no internal bias */
#define HEADSET_MODE_6			6	/* DCC, internal bias */

/* AUXADC pole classification result (what the comparator AB state would be) */
#define TYPE_AB_00			0x00	/* 3-pole or hook switch */
#define TYPE_AB_01			0x01	/* 4-pole */

enum accdet_status {
	PLUG_OUT,
	MIC_BIAS,
	HOOK_SWITCH,
};

enum accdet_cable {
	NO_DEVICE,
	HEADSET_MIC,
	HEADSET_NO_MIC,
};

enum { NO_KEY, UP_KEY, MD_KEY, DW_KEY };

struct mt6357_accdet {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *auxadc;
	struct snd_soc_jack *jack;

	/* from DT */
	u32 mic_vol, mic_mode;
	u32 pwm_width, pwm_thresh, fall_delay, rise_delay;
	u32 debounce0, debounce1, debounce3, debounce4;
	u32 key_mid, key_up, key_down;
	u32 vol_min_3pole, vol_max_3pole, vol_min_4pole, vol_max_4pole, vol_bias;

	int auxadc_offset;
	struct mutex res_lock;
	bool eint_sync;
	bool plug_in;			/* EINT state */
	bool micbias_dis_done;
	u32 eint_id;			/* EINT0_MEM_IN at the last interrupt */
	u32 status;
	u32 cable;
	u32 cur_key;
	u32 cali_voltage;
	u32 jack_state;

	struct work_struct accdet_work;
	struct work_struct eint_work;
	struct delayed_work dis_micbias_work;
	struct delayed_work open_cable_work;
};

static inline u32 acc_read(struct mt6357_accdet *a, u32 addr)
{
	u32 val = 0;

	regmap_read(a->regmap, addr, &val);
	return val;
}

static inline void acc_set(struct mt6357_accdet *a, u32 addr, u32 mask)
{
	regmap_update_bits(a->regmap, addr, mask, mask);
}

static inline void acc_clr(struct mt6357_accdet *a, u32 addr, u32 mask)
{
	regmap_update_bits(a->regmap, addr, mask, 0);
}

/* ---- jack reporting ------------------------------------------------------ */

#define ACCDET_BTN_MASK (SND_JACK_BTN_0 | SND_JACK_BTN_1 | SND_JACK_BTN_2 | SND_JACK_BTN_3)

static void accdet_report_state(struct mt6357_accdet *a, u32 state)
{
	a->jack_state = state;
	if (a->jack)
		snd_soc_jack_report(a->jack, state, SND_JACK_HEADSET | ACCDET_BTN_MASK);
}

static void send_key_event(struct mt6357_accdet *a, u32 key, bool pressed)
{
	u32 btn;

	switch (key) {
	case MD_KEY:
		btn = SND_JACK_BTN_0;
		break;
	case DW_KEY:
		btn = SND_JACK_BTN_1;
		break;
	case UP_KEY:
		btn = SND_JACK_BTN_2;
		break;
	default:
		return;
	}
	if (!a->jack)
		return;
	snd_soc_jack_report(a->jack, pressed ? btn : 0, btn);
}

static void send_status_event(struct mt6357_accdet *a, u32 cable, bool in)
{
	switch (cable) {
	case HEADSET_NO_MIC:
		accdet_report_state(a, in ? SND_JACK_HEADPHONE : 0);
		break;
	case HEADSET_MIC:
		accdet_report_state(a, in ? SND_JACK_HEADSET : 0);
		/*
		 * A key pressed for a long time before the plug-in must not
		 * let the micbias timer switch the bias off.
		 */
		cancel_delayed_work(&a->dis_micbias_work);
		break;
	}
}

/* ---- AUXADC helpers ------------------------------------------------------ */

static u32 accdet_get_auxadc(struct mt6357_accdet *a)
{
	int vol = 0, ret;

	ret = iio_read_channel_processed(a->auxadc, &vol);
	if (ret < 0) {
		dev_warn(a->dev, "AUXADC read failed: %d\n", ret);
		return 0;
	}
	vol -= a->auxadc_offset;
	return vol < 0 ? 0 : vol;
}

static u32 key_check(struct mt6357_accdet *a, u32 v)
{
	if (v < a->key_down && v >= a->key_up)
		return DW_KEY;
	if (v < a->key_up && v >= a->key_mid)
		return UP_KEY;
	if (v < a->key_mid)
		return MD_KEY;
	return NO_KEY;
}

static void set_debounce(struct mt6357_accdet *a, u32 addr, u32 debounce)
{
	regmap_write(a->regmap, addr, debounce);
}

static void set_eint_debounce(struct mt6357_accdet *a, u32 debounce)
{
	regmap_update_bits(a->regmap, ACCDET_EINT0_DEB_ADDR,
			   0xf << ACCDET_EINT0_DEB_SFT,
			   debounce << ACCDET_EINT0_DEB_SFT);
}

/* ---- interrupt clear helpers -------------------------------------------- */

static void wait_irq_clear(struct mt6357_accdet *a, u32 mask)
{
	u32 val;

	regmap_read_poll_timeout(a->regmap, ACCDET_IRQ_ADDR, val,
				 !(val & mask), 0, ACCDET_ACK_TIMEOUT_US);
}

static void clear_accdet_int(struct mt6357_accdet *a)
{
	acc_set(a, ACCDET_IRQ_ADDR, BIT(ACCDET_IRQ_CLR_SFT));
}

static void clear_accdet_int_check(struct mt6357_accdet *a)
{
	wait_irq_clear(a, ACCDET_IRQ_MASK);
	acc_clr(a, ACCDET_IRQ_ADDR, BIT(ACCDET_IRQ_CLR_SFT));
	acc_set(a, RG_INT_STATUS_ACCDET_ADDR, BIT(RG_INT_STATUS_ACCDET_SFT));
}

static void clear_eint(struct mt6357_accdet *a)
{
	acc_set(a, ACCDET_IRQ_ADDR, BIT(ACCDET_EINT0_IRQ_CLR_SFT));
}

static void clear_eint_check(struct mt6357_accdet *a)
{
	wait_irq_clear(a, ACCDET_EINT0_IRQ_MASK);
	acc_clr(a, ACCDET_IRQ_ADDR, BIT(ACCDET_EINT0_IRQ_CLR_SFT));
	acc_set(a, RG_INT_STATUS_ACCDET_ADDR, BIT(RG_INT_STATUS_ACCDET_EINT0_SFT));
}

/* The EINT is level (low = inserted); flip its polarity after each edge. */
static void eint_polarity_reverse(struct mt6357_accdet *a)
{
	if (!a->plug_in)
		acc_set(a, ACCDET_IRQ_ADDR, BIT(ACCDET_EINT0_IRQ_POL_SFT));
	else
		acc_clr(a, ACCDET_IRQ_ADDR, BIT(ACCDET_EINT0_IRQ_POL_SFT));
}

/* ---- enable / disable ---------------------------------------------------- */

static void enable_accdet(struct mt6357_accdet *a)
{
	acc_set(a, ACCDET_EN_ADDR, BIT(ACCDET_EN_SFT));
}

static void disable_accdet(struct mt6357_accdet *a)
{
	/* sync with the irq handler before the unit is turned off */
	clear_accdet_int(a);
	udelay(200);
	mutex_lock(&a->res_lock);
	clear_accdet_int_check(a);
	mutex_unlock(&a->res_lock);

	set_debounce(a, ACCDET_DEBOUNCE0_ADDR, a->debounce0);
	set_debounce(a, ACCDET_DEBOUNCE3_ADDR, a->debounce3);
	acc_clr(a, ACCDET_EN_ADDR, BIT(ACCDET_EN_SFT));
	/* PWM off to avoid leakage */
	acc_clr(a, ACCDET_PWM_EN_ADDR, 0x7);
}

static void accdet_init(struct mt6357_accdet *a)
{
	/* pulse the sequencer init bit on every plug-in */
	acc_set(a, ACCDET_SEQ_INIT_ADDR, BIT(ACCDET_SEQ_INIT_SFT));
	usleep_range(2000, 3000);
	acc_clr(a, ACCDET_SEQ_INIT_ADDR, BIT(ACCDET_SEQ_INIT_SFT));
	usleep_range(1000, 1500);

	set_debounce(a, ACCDET_DEBOUNCE0_ADDR, a->debounce0);
	set_debounce(a, ACCDET_DEBOUNCE1_ADDR, a->debounce1);
	set_debounce(a, ACCDET_DEBOUNCE3_ADDR, a->debounce3);
	set_debounce(a, ACCDET_DEBOUNCE4_ADDR, a->debounce4);
}

/* One-time setup of the analog and PWM blocks, and arming of EINT0. */
static void accdet_init_once(struct mt6357_accdet *a)
{
	u32 reg;

	acc_set(a, RG_ACCDET_RST_ADDR, BIT(RG_ACCDET_RST_SFT));
	acc_clr(a, RG_ACCDET_RST_ADDR, BIT(RG_ACCDET_RST_SFT));

	regmap_write(a->regmap, ACCDET_PWM_WIDTH_ADDR, a->pwm_width - 1);
	regmap_write(a->regmap, ACCDET_PWM_THRESH_ADDR, a->pwm_thresh - 1);
	regmap_write(a->regmap, ACCDET_RISE_DELAY_ADDR,
		     a->fall_delay << 15 | a->rise_delay);

	/* micbias1 reference is only controlled by accdet (<= 2.7 V) */
	reg = acc_read(a, RG_AUDPWDBMICBIAS1_ADDR);
	if (a->mic_vol <= 7)
		regmap_write(a->regmap, RG_AUDPWDBMICBIAS1_ADDR,
			     reg | (a->mic_vol << RG_AUDMICBIAS1VREF_SFT));

	reg = acc_read(a, RG_AUDACCDETMICBIAS0PULLLOW_ADDR);
	switch (a->mic_mode) {
	case HEADSET_MODE_1:
		regmap_write(a->regmap, RG_AUDACCDETMICBIAS0PULLLOW_ADDR,
			     reg | RG_ACCDET_MODE_ANA10_MODE1);
		break;
	case HEADSET_MODE_2:
		regmap_write(a->regmap, RG_AUDACCDETMICBIAS0PULLLOW_ADDR,
			     reg | RG_ACCDET_MODE_ANA10_MODE2);
		break;
	case HEADSET_MODE_6:
		regmap_write(a->regmap, RG_AUDACCDETMICBIAS0PULLLOW_ADDR,
			     reg | RG_ACCDET_MODE_ANA10_MODE6);
		acc_set(a, RG_AUDPWDBMICBIAS1_ADDR, BIT(RG_AUDMICBIAS1DCSW1PEN_SFT));
		break;
	}

	/* analog fast discharge */
	acc_set(a, RG_AUDSPARE_ADDR, RG_AUDSPARE_FSTDSCHRG_IMPR_EN |
				     RG_AUDSPARE_FSTDSCHRG_ANALOG_DIR_EN);

	/* EINT0: PWM thresh 6 / width 2, PWM on + idle high, then enable */
	acc_set(a, ACCDET_EINT0_DEB_ADDR, 0x600);
	acc_set(a, ACCDET_EINT0_DEB_ADDR, 0x2000);
	acc_set(a, ACCDET_PWM_EN_ADDR, BIT(ACCDET_EINT0_PWM_EN_SFT));
	acc_set(a, ACCDET_PWM_EN_ADDR, BIT(ACCDET_EINT0_PWM_IDLE_SFT));
	acc_set(a, ACCDET_EINT0_EN_ADDR, BIT(ACCDET_EINT0_EN_SFT));

	/* software mode (no HW-triggered sequencing), digital fast discharge on */
	reg = acc_read(a, ACCDET_HWEN_SEL_ADDR);
	regmap_write(a->regmap, ACCDET_HWEN_SEL_ADDR,
		     (reg & ~ACCDET_HWMODE_SEL_BIT) | ACCDET_FAST_DISCHARGE_BIT);

	/* wait for a plug-in: polarity bit 0 (reset default) */
	acc_clr(a, ACCDET_IRQ_ADDR, BIT(ACCDET_EINT0_IRQ_POL_SFT));
}

/* ---- pole / key state machine -------------------------------------------- */

static u32 check_pole_type(struct mt6357_accdet *a)
{
	u32 vol = accdet_get_auxadc(a);

	if (vol <= a->vol_max_4pole && vol >= a->vol_min_4pole)
		return TYPE_AB_01;
	if (vol <= a->vol_max_3pole && vol > a->vol_min_3pole)
		return TYPE_AB_00;
	return 0x02;	/* illegal: ignore */
}

static void multi_key_detection(struct mt6357_accdet *a, u32 cur_ab)
{
	bool no_eint_pending;

	if (cur_ab == ACCDET_STATE_AB_00)
		a->cur_key = key_check(a, a->cali_voltage);

	/* wait so that a plug-out side effect key is flagged by its EINT first */
	usleep_range(10000, 12000);

	no_eint_pending = !(acc_read(a, ACCDET_IRQ_ADDR) & ACCDET_EINT0_IRQ_MASK);
	if (no_eint_pending && a->plug_in)
		send_key_event(a, a->cur_key, !cur_ab);
	else
		a->cur_key = NO_KEY;

	if (cur_ab)
		a->cur_key = NO_KEY;
}

static void check_cable_type(struct mt6357_accdet *a)
{
	u32 cur_ab = check_pole_type(a);

	switch (a->status) {
	case PLUG_OUT:
		if (cur_ab == ACCDET_STATE_AB_00) {
			mutex_lock(&a->res_lock);
			if (a->eint_sync) {
				a->cable = HEADSET_NO_MIC;
				a->status = HOOK_SWITCH;
			}
			mutex_unlock(&a->res_lock);
		} else if (cur_ab == ACCDET_STATE_AB_01) {
			mutex_lock(&a->res_lock);
			if (a->eint_sync) {
				a->status = MIC_BIAS;
				a->cable = HEADSET_MIC;
				set_debounce(a, ACCDET_DEBOUNCE3_ADDR, a->debounce3 * 30);
			}
			mutex_unlock(&a->res_lock);
			/* shorter hook switch debounce so fast key presses are not missed */
			set_debounce(a, ACCDET_DEBOUNCE0_ADDR, 0x400);
		}
		break;
	case MIC_BIAS:
		mutex_lock(&a->res_lock);
		if (a->eint_sync) {
			if (cur_ab == ACCDET_STATE_AB_00) {
				a->status = HOOK_SWITCH;
				multi_key_detection(a, cur_ab);
			} else if (cur_ab == ACCDET_STATE_AB_01) {
				a->cable = HEADSET_MIC;
			} else if (cur_ab == ACCDET_STATE_AB_11) {
				a->status = PLUG_OUT;
			}
		}
		mutex_unlock(&a->res_lock);
		break;
	case HOOK_SWITCH:
		mutex_lock(&a->res_lock);
		if (a->eint_sync) {
			if (cur_ab == ACCDET_STATE_AB_01) {
				multi_key_detection(a, cur_ab);
				a->status = MIC_BIAS;
				a->cable = HEADSET_MIC;
			} else if (cur_ab == ACCDET_STATE_AB_11) {
				a->status = PLUG_OUT;
			}
		}
		mutex_unlock(&a->res_lock);
		break;
	}
}

static void accdet_work_fn(struct work_struct *work)
{
	struct mt6357_accdet *a = container_of(work, struct mt6357_accdet, accdet_work);
	u32 pre_cable = a->cable;

	check_cable_type(a);

	mutex_lock(&a->res_lock);
	if (a->eint_sync && (pre_cable != a->cable || a->cable == HEADSET_MIC))
		send_status_event(a, a->cable, true);
	mutex_unlock(&a->res_lock);
}

static void headset_plug_out(struct mt6357_accdet *a)
{
	send_status_event(a, a->cable, false);
	accdet_report_state(a, 0);
	a->status = PLUG_OUT;
	a->cable = NO_DEVICE;
	if (a->cur_key) {
		send_key_event(a, a->cur_key, false);
		a->cur_key = NO_KEY;
	}
	a->micbias_dis_done = false;
}

static void eint_work_fn(struct work_struct *work)
{
	struct mt6357_accdet *a = container_of(work, struct mt6357_accdet, eint_work);

	if (a->plug_in) {
		mutex_lock(&a->res_lock);
		a->eint_sync = true;
		mutex_unlock(&a->res_lock);

		accdet_init(a);
		/* PWM idle on, PWM on, then start the unit */
		acc_set(a, ACCDET_PWM_EN_ADDR, 0x7 << ACCDET_PWM_IDLE_SFT);
		acc_set(a, ACCDET_PWM_EN_ADDR, BIT(ACCDET_EINT0_PWM_IDLE_SFT));
		acc_set(a, ACCDET_PWM_EN_ADDR, 0x7);
		enable_accdet(a);

		/* the vendor waits 180 ms for the bias to settle before the pole check */
		msleep(180);
		check_cable_type(a);
		if (a->status == MIC_BIAS)
			a->cali_voltage = accdet_get_auxadc(a);
		/* an open (no mic, no accdet irq) cable gets re-checked after 1 s */
		schedule_delayed_work(&a->open_cable_work, ACCDET_OPEN_CABLE_DELAY);
		/* report what the first pole check found */
		mutex_lock(&a->res_lock);
		if (a->eint_sync && a->cable != NO_DEVICE)
			send_status_event(a, a->cable, true);
		mutex_unlock(&a->res_lock);
	} else {
		mutex_lock(&a->res_lock);
		a->eint_sync = false;
		mutex_unlock(&a->res_lock);

		cancel_delayed_work_sync(&a->dis_micbias_work);
		cancel_delayed_work_sync(&a->open_cable_work);
		acc_clr(a, ACCDET_PWM_EN_ADDR, 0x7 << ACCDET_PWM_IDLE_SFT);
		disable_accdet(a);
		headset_plug_out(a);
	}
}

static void open_cable_work_fn(struct work_struct *work)
{
	struct mt6357_accdet *a = container_of(to_delayed_work(work),
					       struct mt6357_accdet, open_cable_work);

	schedule_work(&a->accdet_work);
}

/* No accdet irq 6 s after plug-in: nothing needs the micbias, switch it off. */
static void dis_micbias_work_fn(struct work_struct *work)
{
	struct mt6357_accdet *a = container_of(to_delayed_work(work),
					       struct mt6357_accdet, dis_micbias_work);
	u32 cur_ab;

	if (!a->plug_in || a->micbias_dis_done)
		return;

	cur_ab = (acc_read(a, ACCDET_MEM_IN_ADDR) >> ACCDET_MEM_IN_SFT) & ACCDET_STATE_AB_MASK;
	if (a->cable == HEADSET_NO_MIC || cur_ab == ACCDET_STATE_AB_00 ||
	    cur_ab == ACCDET_STATE_AB_11) {
		acc_clr(a, ACCDET_PWM_EN_ADDR, 0x7 << ACCDET_PWM_IDLE_SFT);
		disable_accdet(a);
	}
}

/* ---- interrupts ---------------------------------------------------------- */

static irqreturn_t mt6357_accdet_irq(int irq, void *data)
{
	struct mt6357_accdet *a = data;
	u32 irq_status = acc_read(a, ACCDET_IRQ_ADDR);

	if ((irq_status & ACCDET_IRQ_MASK) && !(irq_status & ACCDET_EINT0_IRQ_MASK)) {
		cancel_delayed_work(&a->open_cable_work);
		clear_accdet_int(a);
		if (a->status == MIC_BIAS)
			a->cali_voltage = accdet_get_auxadc(a);
		schedule_work(&a->accdet_work);
		clear_accdet_int_check(a);
	} else if (irq_status & ACCDET_EINT0_IRQ_MASK) {
		a->eint_id = (acc_read(a, ACCDET_EINT0_MEM_IN_ADDR) >>
			      ACCDET_EINT0_MEM_IN_SFT) & 1;
		eint_polarity_reverse(a);
		clear_eint(a);
		clear_eint_check(a);

		if (a->plug_in) {
			/* plug-out */
			set_eint_debounce(a, ACCDET_EINT0_DEB_IN_256);
			set_debounce(a, ACCDET_DEBOUNCE3_ADDR, a->debounce3);
			a->plug_in = false;
			schedule_work(&a->eint_work);
		} else {
			set_eint_debounce(a, ACCDET_EINT0_DEB_OUT_012);
			a->plug_in = true;
			schedule_delayed_work(&a->dis_micbias_work,
					      ACCDET_MICBIAS_DISABLE_DELAY);
			schedule_work(&a->eint_work);
		}
	}
	return IRQ_HANDLED;
}

/* ---- jack API for the machine driver ------------------------------------- */

int mt6357_accdet_enable_jack_detect(struct snd_soc_component *component,
				     struct snd_soc_jack *jack)
{
	struct mt6357_accdet *a = snd_soc_component_get_drvdata(component);

	snd_jack_set_key(jack->jack, SND_JACK_BTN_0, KEY_PLAYPAUSE);
	snd_jack_set_key(jack->jack, SND_JACK_BTN_1, KEY_VOLUMEDOWN);
	snd_jack_set_key(jack->jack, SND_JACK_BTN_2, KEY_VOLUMEUP);

	a->jack = jack;
	snd_soc_jack_report(jack, a->jack_state, SND_JACK_HEADSET | ACCDET_BTN_MASK);
	return 0;
}
EXPORT_SYMBOL_GPL(mt6357_accdet_enable_jack_detect);

static const struct snd_soc_component_driver mt6357_accdet_soc_driver = {
	.name = "mt6357-accdet",
};

/* ---- probe --------------------------------------------------------------- */

static int accdet_parse_dt(struct mt6357_accdet *a)
{
	struct device_node *np = a->dev->of_node;
	u32 pwm_deb[8], keys[4], vol[5];
	int ret;

	if (of_property_read_u32(np, "accdet-mic-vol", &a->mic_vol))
		a->mic_vol = 6;
	if (of_property_read_u32(np, "accdet-mic-mode", &a->mic_mode))
		a->mic_mode = HEADSET_MODE_2;

	ret = of_property_read_u32_array(np, "headset-mode-setting", pwm_deb,
					 ARRAY_SIZE(pwm_deb));
	if (ret)
		return dev_err_probe(a->dev, ret, "headset-mode-setting missing\n");
	a->pwm_width = pwm_deb[0];
	a->pwm_thresh = pwm_deb[1];
	a->fall_delay = pwm_deb[2];
	a->rise_delay = pwm_deb[3];
	a->debounce0 = pwm_deb[4];
	a->debounce1 = pwm_deb[5];
	a->debounce3 = pwm_deb[6];
	a->debounce4 = pwm_deb[7];
	if (!a->pwm_width || !a->pwm_thresh)
		return -EINVAL;

	/* <0 mid up down>: key ranges in mV, first cell unused */
	ret = of_property_read_u32_array(np, "headset-three-key-threshold", keys,
					 ARRAY_SIZE(keys));
	if (ret)
		return dev_err_probe(a->dev, ret, "headset-three-key-threshold missing\n");
	a->key_mid = keys[1];
	a->key_up = keys[2];
	a->key_down = keys[3];

	/* <min_3pole max_3pole min_4pole max_4pole bias> in mV */
	ret = of_property_read_u32_array(np, "headset-vol-threshold", vol, ARRAY_SIZE(vol));
	if (ret)
		return dev_err_probe(a->dev, ret, "headset-vol-threshold missing\n");
	a->vol_min_3pole = vol[0];
	a->vol_max_3pole = vol[1];
	a->vol_min_4pole = vol[2];
	a->vol_max_4pole = vol[3];
	a->vol_bias = vol[4];
	return 0;
}

/* Efuse word 82 holds the AUXADC offset (signed byte, applied halved). */
static void accdet_read_efuse(struct mt6357_accdet *a)
{
	struct nvmem_device *nv;
	u16 val = 0;
	int off;

	nv = devm_nvmem_device_get(a->dev, "mt63xx-accdet-efuse");
	if (IS_ERR(nv)) {
		dev_info(a->dev, "no efuse (%pe), AUXADC offset 0\n", nv);
		return;
	}
	if (nvmem_device_read(nv, 82 * 2, 2, &val) != 2)
		return;
	off = val & 0xff;
	if (off > 128)
		off -= 256;
	a->auxadc_offset = off >> 1;
}

static int mt6357_accdet_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct mt6357_accdet *a;
	int ret, irq;

	a = devm_kzalloc(&pdev->dev, sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;

	a->dev = &pdev->dev;
	a->regmap = chip->regmap;
	mutex_init(&a->res_lock);
	INIT_WORK(&a->accdet_work, accdet_work_fn);
	INIT_WORK(&a->eint_work, eint_work_fn);
	INIT_DELAYED_WORK(&a->dis_micbias_work, dis_micbias_work_fn);
	INIT_DELAYED_WORK(&a->open_cable_work, open_cable_work_fn);

	ret = accdet_parse_dt(a);
	if (ret)
		return ret;

	a->auxadc = devm_iio_channel_get(&pdev->dev, "pmic_accdet");
	if (IS_ERR(a->auxadc))
		return dev_err_probe(&pdev->dev, PTR_ERR(a->auxadc),
				     "AUXADC channel pmic_accdet\n");
	accdet_read_efuse(a);

	platform_set_drvdata(pdev, a);
	ret = devm_snd_soc_register_component(&pdev->dev, &mt6357_accdet_soc_driver, NULL, 0);
	if (ret)
		return ret;

	/* resource 0: accdet, 1: EINT0 */
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL, mt6357_accdet_irq,
					IRQF_TRIGGER_HIGH | IRQF_ONESHOT, "ACCDET_IRQ", a);
	if (ret)
		return ret;

	irq = platform_get_irq(pdev, 1);
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL, mt6357_accdet_irq,
					IRQF_TRIGGER_HIGH | IRQF_ONESHOT, "ACCDET_EINT0", a);
	if (ret)
		return ret;

	accdet_init(a);
	accdet_init_once(a);
	return 0;
}

static void mt6357_accdet_remove(struct platform_device *pdev)
{
	struct mt6357_accdet *a = platform_get_drvdata(pdev);

	acc_clr(a, ACCDET_EINT0_EN_ADDR, BIT(ACCDET_EINT0_EN_SFT));
	acc_clr(a, ACCDET_EN_ADDR, BIT(ACCDET_EN_SFT));
	cancel_work_sync(&a->eint_work);
	cancel_work_sync(&a->accdet_work);
	cancel_delayed_work_sync(&a->dis_micbias_work);
	cancel_delayed_work_sync(&a->open_cable_work);
}

static struct platform_driver mt6357_accdet_driver = {
	.driver = {
		.name = "mt6357-accdet",
	},
	.probe = mt6357_accdet_probe,
	.remove = mt6357_accdet_remove,
};
module_platform_driver(mt6357_accdet_driver);

MODULE_DESCRIPTION("MT6357 PMIC ACCDET headset jack driver");
MODULE_AUTHOR("Argus Lin <argus.lin@mediatek.com>");
MODULE_LICENSE("GPL v2");
