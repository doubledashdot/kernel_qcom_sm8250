// SPDX-License-Identifier: GPL-2.0
/*
 * Based on max77650-charger.c
 *
 * Copyright (C) 2025 Dzmitry Sankouski <dsankouski@gmail.org>
 *
 * Battery charger driver for MAXIM 77705 charger/power-supply.
 */

#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/mfd/max77693-common.h>
#include <linux/mfd/max77705-private.h>
#include <linux/power/max77705_charger.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define TEMP_POLL_MS		10000
#define TEMP_RECHECK_MS		1000
#define TEMP_HYSTERESIS_MC	2000

/*
 * Limits of the vendor kernel for the Galaxy S20 FE. They only apply to boards
 * that describe the thermistors.
 */
#define WARM_MC			42000
#define WARM_RECOVERY_MC	40000
#define WARM_CHARGE_UA		1550000
#define WARM_FLOAT_UV		4150000
#define WARM_RECHARGE_UV	4000000
#define MIXED_CHG_MC		50000
#define MIXED_RECOVERY_MC	39000
#define CHG_WARM_MC		45000
#define CHG_WARM_RECOVERY_MC	43000
#define CHG_WARM_CHARGE_UA	1900000
#define USB_HOT_MC		70000
#define USB_HOT_RECOVERY_MC	68000

static const struct {
	int temp;	/* and below */
	int ua;
} max77705_cold_limits[] = {
	{ 5000, 400000 },
	{ 15000, 1000000 },
};

static const char *max77705_charger_model		= "max77705";
static const char *max77705_charger_manufacturer	= "Maxim Integrated";

static const struct regmap_config max77705_chg_regmap_config = {
	.reg_base = MAX77705_CHG_REG_BASE,
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77705_CHG_REG_SAFEOUT_CTRL,
};

static enum power_supply_property max77705_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static irqreturn_t max77705_aicl_irq(int irq, void *irq_drv_data)
{
	struct max77705_charger_data *chg = irq_drv_data;
	enum max77705_field_idx fidx = MAX77705_CHG_CHGIN_LIM;
	unsigned int regval, irq_status, floor = 0x10;
	int err;

	err = regmap_read(chg->regmap, MAX77705_CHG_REG_INT_OK, &irq_status);
	if (err < 0)
		return IRQ_HANDLED;

	if (!(irq_status & MAX77705_CHGIN_OK) && (irq_status & MAX77705_WCIN_OK)) {
		fidx = MAX77705_CHG_WCIN;
		floor = MAX77705_WCIN_LIM_FLOOR;
	}

	// irq is fiered at the end of current decrease sequence too
	// early check AICL_I bit to guard against that excess irq call
	while (!(irq_status & BIT(MAX77705_AICL_I))) {
		err = regmap_field_read(chg->rfield[fidx], &regval);
		if (err < 0)
			return IRQ_HANDLED;

		if (regval <= floor)
			break;

		regval--;

		err = regmap_field_write(chg->rfield[fidx], regval);
		if (err < 0)
			return IRQ_HANDLED;

		msleep(AICL_WORK_DELAY_MS);

		err = regmap_read(chg->regmap, MAX77705_CHG_REG_INT_OK, &irq_status);
		if (err < 0)
			return IRQ_HANDLED;
	}

	return IRQ_HANDLED;
}

static irqreturn_t max77705_chgin_irq(int irq, void *irq_drv_data)
{
	struct max77705_charger_data *chg = irq_drv_data;

	queue_work(chg->wqueue, &chg->chgin_work);

	return IRQ_HANDLED;
}

static irqreturn_t max77705_wcin_irq(int irq, void *irq_drv_data)
{
	struct max77705_charger_data *chg = irq_drv_data;

	mod_delayed_work(chg->wqueue, &chg->wcin_work, 0);
	queue_work(chg->wqueue, &chg->chgin_work);

	return IRQ_HANDLED;
}

static const struct regmap_irq max77705_charger_irqs[] = {
	REGMAP_IRQ_REG_LINE(MAX77705_BYP_I, BITS_PER_BYTE),
	REGMAP_IRQ_REG_LINE(MAX77705_INP_LIMIT_I, BITS_PER_BYTE),
	REGMAP_IRQ_REG_LINE(MAX77705_BATP_I, BITS_PER_BYTE),
	REGMAP_IRQ_REG_LINE(MAX77705_BAT_I, BITS_PER_BYTE),
	REGMAP_IRQ_REG_LINE(MAX77705_CHG_I, BITS_PER_BYTE),
	REGMAP_IRQ_REG_LINE(MAX77705_WCIN_I, BITS_PER_BYTE),
	REGMAP_IRQ_REG_LINE(MAX77705_CHGIN_I, BITS_PER_BYTE),
	REGMAP_IRQ_REG_LINE(MAX77705_AICL_I, BITS_PER_BYTE),
};

static const struct regmap_irq_chip max77705_charger_irq_chip = {
	.name			= "max77705-charger",
	.status_base		= MAX77705_CHG_REG_INT,
	.mask_base		= MAX77705_CHG_REG_INT_MASK,
	.num_regs		= 1,
	.irqs			= max77705_charger_irqs,
	.num_irqs		= ARRAY_SIZE(max77705_charger_irqs),
};

static int max77705_charger_enable(struct max77705_charger_data *chg)
{
	int rv;

	rv = regmap_field_write(chg->rfield[MAX77705_CHG_EN], 1);
	if (rv)
		dev_err(chg->dev, "unable to enable the charger: %d\n", rv);

	return rv;
}

static void max77705_charger_disable(void *data)
{
	struct max77705_charger_data *chg = data;
	int rv;

	rv = regmap_field_write(chg->rfield[MAX77705_CHG_EN], MAX77705_CHG_DISABLE);
	if (rv)
		dev_err(chg->dev, "unable to disable the charger: %d\n", rv);
}

/* The mode without OTG or UNO. BUCK alone runs the system, not the battery. */
static unsigned int max77705_input_mode(struct max77705_charger_data *chg)
{
	/* Run from the battery */
	if (chg->temp.usb_hot)
		return 0;

	if (chg->bypass || chg->temp.health != POWER_SUPPLY_HEALTH_GOOD ||
	    chg->temp.warm_pause || chg->temp.mixed_pause)
		return MAX77705_BUCK_MASK;

	return MAX77705_CHG_MASK | MAX77705_BUCK_MASK;
}

/* VBUS is a valid input as well while this device supplies it. */
static bool max77705_is_source(struct max77705_charger_data *chg)
{
	return chg->otg_enabled || chg->usbc_source;
}

/*
 * What is left of VBUS after turning it off is not a charger. If it stays,
 * there is one, so a timeout is fine.
 */
static void max77705_wait_vbus_off(struct max77705_charger_data *chg)
{
	unsigned int status;

	regmap_read_poll_timeout(chg->regmap, MAX77705_CHG_REG_INT_OK, status,
				 !(status & MAX77705_CHGIN_OK),
				 VBUS_OFF_POLL_US, VBUS_OFF_TIMEOUT_US);
}

static int max77705_get_online(struct max77705_charger_data *chg, int *val)
{
	unsigned int data;
	int ret;

	ret = regmap_read(chg->regmap, MAX77705_CHG_REG_INT_OK, &data);
	if (ret < 0)
		return ret;

	*val = (data & MAX77705_CHGIN_OK) && !max77705_is_source(chg);

	return 0;
}

static int max77705_get_inputs(struct max77705_charger_data *chg, unsigned int *val)
{
	int ret;

	ret = regmap_read(chg->regmap, MAX77705_CHG_REG_INT_OK, val);
	if (ret < 0)
		return ret;

	*val &= MAX77705_CHGIN_OK | MAX77705_WCIN_OK;
	if (chg->uno_enabled)
		*val &= ~MAX77705_WCIN_OK;

	return 0;
}

static int max77705_set_integer(struct max77705_charger_data *chg, enum max77705_field_idx fidx,
				unsigned int clamp_min, unsigned int clamp_max,
				unsigned int div, int val)
{
	unsigned int regval;

	regval = clamp_val(val, clamp_min, clamp_max) / div;

	return regmap_field_write(chg->rfield[fidx], regval);
}

static int max77705_check_battery(struct max77705_charger_data *chg, int *val)
{
	unsigned int reg_data;
	unsigned int reg_data2;
	struct regmap *regmap = chg->regmap;

	regmap_read(regmap, MAX77705_CHG_REG_INT_OK, &reg_data);

	dev_dbg(chg->dev, "CHG_INT_OK(0x%x)\n", reg_data);

	regmap_read(regmap, MAX77705_CHG_REG_DETAILS_00, &reg_data2);

	dev_dbg(chg->dev, "CHG_DETAILS00(0x%x)\n", reg_data2);

	if ((reg_data & MAX77705_BATP_OK) || !(reg_data2 & MAX77705_BATP_DTLS))
		*val = true;
	else
		*val = false;

	return 0;
}

static int max77705_get_charge_type(struct max77705_charger_data *chg, int *val)
{
	struct regmap *regmap = chg->regmap;
	unsigned int reg_data, chg_en;

	regmap_field_read(chg->rfield[MAX77705_CHG_EN], &chg_en);
	if (!chg_en) {
		*val = POWER_SUPPLY_CHARGE_TYPE_NONE;
		return 0;
	}

	regmap_read(regmap, MAX77705_CHG_REG_DETAILS_01, &reg_data);
	reg_data &= MAX77705_CHG_DTLS;

	switch (reg_data) {
	case 0x0:
	case MAX77705_CHARGER_CONSTANT_CURRENT:
	case MAX77705_CHARGER_CONSTANT_VOLTAGE:
		*val = POWER_SUPPLY_CHARGE_TYPE_FAST;
		return 0;
	default:
		*val = POWER_SUPPLY_CHARGE_TYPE_NONE;
		return 0;
	}

	return 0;
}

/* If the chip cannot be read, assume that there is a charger */
static bool max77705_is_powered(struct max77705_charger_data *chg)
{
	unsigned int inputs;

	if (max77705_get_inputs(chg, &inputs))
		return true;
	if (max77705_is_source(chg))
		inputs &= ~MAX77705_CHGIN_OK;

	return inputs;
}

static int max77705_get_status(struct max77705_charger_data *chg, int *val)
{
	struct regmap *regmap = chg->regmap;
	unsigned int reg_data, chg_en, mode = MAX77705_CHG_MASK;

	if (!max77705_is_powered(chg)) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	regmap_field_read(chg->rfield[MAX77705_CHG_EN], &chg_en);
	regmap_field_read(chg->rfield[MAX77705_MODE], &mode);
	if (!chg_en || !(mode & MAX77705_CHG_MASK)) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	regmap_read(regmap, MAX77705_CHG_REG_DETAILS_01, &reg_data);
	reg_data &= MAX77705_CHG_DTLS;

	switch (reg_data) {
	case 0x0:
	case MAX77705_CHARGER_CONSTANT_CURRENT:
	case MAX77705_CHARGER_CONSTANT_VOLTAGE:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		return 0;
	case MAX77705_CHARGER_END_OF_CHARGE:
	case MAX77705_CHARGER_DONE:
		*val = POWER_SUPPLY_STATUS_FULL;
		return 0;
	/* those values hard coded as in vendor kernel, because of */
	/* failure to determine it's actual meaning. */
	case 0x05:
	case 0x06:
	case 0x07:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case 0x08:
	case 0xA:
	case 0xB:
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		return 0;
	}

	return 0;
}

static int max77705_get_vbus_state(struct regmap *regmap, int *value)
{
	int ret;
	unsigned int charge_dtls;

	ret = regmap_read(regmap, MAX77705_CHG_REG_DETAILS_00, &charge_dtls);
	if (ret)
		return ret;

	charge_dtls = ((charge_dtls & MAX77705_CHGIN_DTLS) >>
			MAX77705_CHGIN_DTLS_SHIFT);

	switch (charge_dtls) {
	case 0x00:
		*value = POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
		break;
	case 0x01:
		*value = POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
		break;
	case 0x02:
		*value = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		break;
	case 0x03:
		*value = POWER_SUPPLY_HEALTH_GOOD;
		break;
	default:
		return 0;
	}
	return 0;
}

static int max77705_get_battery_health(struct max77705_charger_data *chg,
					int *value)
{
	struct regmap *regmap = chg->regmap;
	unsigned int bat_dtls;

	regmap_read(regmap, MAX77705_CHG_REG_DETAILS_01, &bat_dtls);
	bat_dtls = ((bat_dtls & MAX77705_BAT_DTLS) >> MAX77705_BAT_DTLS_SHIFT);

	switch (bat_dtls) {
	case MAX77705_BATTERY_NOBAT:
		dev_dbg(chg->dev, "%s: No battery and the chg is suspended\n",
			__func__);
		*value = POWER_SUPPLY_HEALTH_NO_BATTERY;
		break;
	case MAX77705_BATTERY_PREQUALIFICATION:
		dev_dbg(chg->dev, "%s: battery is okay but its voltage is low(~VPQLB)\n",
			__func__);
		break;
	case MAX77705_BATTERY_DEAD:
		dev_dbg(chg->dev, "%s: battery dead\n", __func__);
		*value = POWER_SUPPLY_HEALTH_DEAD;
		break;
	case MAX77705_BATTERY_GOOD:
	case MAX77705_BATTERY_LOWVOLTAGE:
		*value = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case MAX77705_BATTERY_OVERVOLTAGE:
		dev_dbg(chg->dev, "%s: battery ovp\n", __func__);
		*value = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		break;
	default:
		dev_dbg(chg->dev, "%s: battery unknown\n", __func__);
		*value = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
		break;
	}

	return 0;
}

static int max77705_get_health(struct max77705_charger_data *chg, int *val)
{
	struct regmap *regmap = chg->regmap;
	int ret, is_online = 0;

	ret = max77705_get_online(chg, &is_online);
	if (ret)
		return ret;
	if (is_online) {
		ret = max77705_get_vbus_state(regmap, val);
		if (ret || (*val != POWER_SUPPLY_HEALTH_GOOD))
			return ret;
	}
	if (chg->temp.health != POWER_SUPPLY_HEALTH_GOOD) {
		*val = chg->temp.health;
		return 0;
	}
	return max77705_get_battery_health(chg, val);
}

static int max77705_get_input_current(struct max77705_charger_data *chg,
					int *val)
{
	unsigned int reg_data;
	int get_current = 0;

	regmap_field_read(chg->rfield[MAX77705_CHG_CHGIN_LIM], &reg_data);

	if (reg_data <= 3)
		get_current = MAX77705_CURRENT_CHGIN_MIN;
	else
		get_current = (reg_data + 1) * MAX77705_CURRENT_CHGIN_STEP;

	*val = get_current;

	return 0;
}

static int max77705_get_charge_current(struct max77705_charger_data *chg,
					int *val)
{
	unsigned int reg_data;

	regmap_field_read(chg->rfield[MAX77705_CHG_CC_LIM], &reg_data);

	*val = reg_data <= 0x2 ? MAX77705_CURRENT_CHGIN_MIN : reg_data * MAX77705_CURRENT_CHG_STEP;

	return 0;
}

static int max77705_update_charge_current(struct max77705_charger_data *chg)
{
	int ua = min(chg->cc_ua, chg->temp.cold_ua);

	if (chg->temp.warm)
		ua = min(ua, WARM_CHARGE_UA);
	if (chg->temp.chg_warm)
		ua = min(ua, CHG_WARM_CHARGE_UA);

	return max77705_set_integer(chg, MAX77705_CHG_CC_LIM,
				    MAX77705_CURRENT_CHGIN_MIN,
				    MAX77705_CURRENT_CHGIN_MAX,
				    MAX77705_CURRENT_CHG_STEP, ua);
}

static int max77705_set_float_voltage(struct max77705_charger_data *chg,
					int float_voltage)
{
	int float_voltage_mv;
	unsigned int reg_data = 0;

	float_voltage_mv = float_voltage / 1000;
	reg_data = float_voltage_mv <= 4000 ? 0x0 :
		float_voltage_mv >= 4500 ? 0x23 :
		(float_voltage_mv <= 4200) ? (float_voltage_mv - 4000) / 50 :
		(((float_voltage_mv - 4200) / 10) + 0x04);

	return regmap_field_write(chg->rfield[MAX77705_CHG_CV_PRM], reg_data);
}

static int max77705_get_float_voltage(struct max77705_charger_data *chg,
					int *val)
{
	unsigned int reg_data = 0;
	int voltage_mv;

	regmap_field_read(chg->rfield[MAX77705_CHG_CV_PRM], &reg_data);
	voltage_mv = reg_data <= 0x04 ? reg_data * 50 + 4000 :
					(reg_data - 4) * 10 + 4200;
	*val = voltage_mv * 1000;

	return 0;
}

static int max77705_chg_get_property(struct power_supply *psy,
					enum power_supply_property psp,
					union power_supply_propval *val)
{
	struct max77705_charger_data *chg = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return max77705_get_online(chg, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE: {
		int is_online;
		int ret = max77705_get_online(chg, &is_online);

		if (ret)
			return ret;

		/*
		 * The charger has no cable type detection register; any
		 * valid input is reported as a Standard Downstream Port.
		 */
		val->intval = is_online ? POWER_SUPPLY_USB_TYPE_SDP :
				      POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	}
	case POWER_SUPPLY_PROP_PRESENT:
		return max77705_check_battery(chg, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return max77705_get_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return max77705_get_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return max77705_get_health(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return max77705_get_input_current(chg, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return max77705_get_charge_current(chg, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return max77705_get_float_voltage(chg, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = chg->bat_info->voltage_max_design_uv;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = max77705_charger_model;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = max77705_charger_manufacturer;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int max77705_set_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 const union power_supply_propval *val)
{
	struct max77705_charger_data *chg = power_supply_get_drvdata(psy);
	int err = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		/* For the Type-C driver: 0 while the port supplies VBUS */
		if (val->intval)
			max77705_wait_vbus_off(chg);
		chg->usbc_source = !val->intval;
		power_supply_changed(psy);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		mutex_lock(&chg->mode_lock);
		chg->cc_ua = val->intval;
		err = max77705_update_charge_current(chg);
		mutex_unlock(&chg->mode_lock);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		err = max77705_set_integer(chg, MAX77705_CHG_CHGIN_LIM,
					   MAX77705_CURRENT_CHGIN_MIN,
					   MAX77705_CURRENT_CHGIN_MAX,
					   MAX77705_CURRENT_CHGIN_STEP,
					   val->intval);
		break;
	default:
		err = -EINVAL;
	}

	return err;
};

static int max77705_property_is_writeable(struct power_supply *psy,
					  enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return true;
	default:
		return false;
	}
}

static const struct power_supply_desc max77705_charger_psy_desc = {
	.name = "max77705-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP),
	.properties = max77705_charger_props,
	.property_is_writeable = max77705_property_is_writeable,
	.num_properties = ARRAY_SIZE(max77705_charger_props),
	.get_property = max77705_chg_get_property,
	.set_property = max77705_set_property,
};

static void max77705_chgin_isr_work(struct work_struct *work)
{
	struct max77705_charger_data *chg =
		container_of(work, struct max77705_charger_data, chgin_work);
	bool uno_lost = false;
	unsigned int inputs;

	mutex_lock(&chg->mode_lock);
	if (!max77705_get_inputs(chg, &inputs)) {
		uno_lost = chg->uno_enabled && inputs;
		if (uno_lost || (!inputs && !chg->otg_enabled && !chg->uno_enabled)) {
			chg->bypass = false;
			regmap_field_write(chg->rfield[MAX77705_CHGPROT],
					   MAX77705_CHGPROT_UNLOCKED);
			regmap_field_write(chg->rfield[MAX77705_MODE],
					   max77705_input_mode(chg));
		}
		if (uno_lost) {
			regmap_field_write(chg->rfield[MAX77705_VBYPSET], 0);
			chg->uno_enabled = false;
		}
	}
	mutex_unlock(&chg->mode_lock);

	if (uno_lost)
		regulator_notifier_call_chain(chg->uno_rdev,
					      REGULATOR_EVENT_FORCE_DISABLE, NULL);

	if (chg->batt_temp)
		mod_delayed_work(system_freezable_wq, &chg->temp_work, 0);

	power_supply_changed(chg->psy_chg);
}

/* Above the threshold, and then until it is back at the recovery temperature */
static bool max77705_is_warm(bool was_warm, int temp, int threshold, int recovery)
{
	return temp >= threshold || (was_warm && temp > recovery);
}

static bool max77705_battery_below(int uv)
{
	struct power_supply *psy = power_supply_get_by_name("max170xx_battery");
	union power_supply_propval val;
	bool below = false;

	if (!psy)
		return false;
	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val))
		below = val.intval < uv;
	power_supply_put(psy);

	return below;
}

static int max77705_temp_health(struct max77705_charger_data *chg, int temp)
{
	int min = chg->bat_info->temp_min * 1000;
	int max = chg->bat_info->temp_max * 1000;

	if (chg->temp.health == POWER_SUPPLY_HEALTH_COLD)
		min += TEMP_HYSTERESIS_MC;
	else if (chg->temp.health == POWER_SUPPLY_HEALTH_OVERHEAT)
		max -= TEMP_HYSTERESIS_MC;

	if (temp <= min)
		return POWER_SUPPLY_HEALTH_COLD;
	if (temp >= max)
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	return POWER_SUPPLY_HEALTH_GOOD;
}

static int max77705_cold_limit(struct max77705_charger_data *chg, int temp)
{
	for (int i = 0; i < ARRAY_SIZE(max77705_cold_limits); i++) {
		int limit = max77705_cold_limits[i].temp;
		int ua = max77705_cold_limits[i].ua;

		if (temp <= limit ||
		    (chg->temp.cold_ua <= ua && temp < limit + TEMP_HYSTERESIS_MC))
			return ua;
	}

	return INT_MAX;
}

/*
 * The chip does not know the battery temperature, so limit or stop charging
 * here. A single reading can be wrong.
 */
static void max77705_check_temp(struct max77705_charger_data *chg, int status,
				int temp)
{
	const struct max77705_temp_state *old = &chg->temp;
	struct max77705_temp_state new = {
		.health = max77705_temp_health(chg, temp),
		.cold_ua = max77705_cold_limit(chg, temp),
		.warm = max77705_is_warm(old->warm, temp, WARM_MC, WARM_RECOVERY_MC),
		.chg_warm = max77705_is_warm(old->chg_warm, chg->chg_mc, CHG_WARM_MC,
					     CHG_WARM_RECOVERY_MC),
		.usb_hot = max77705_is_warm(old->usb_hot, chg->usb_mc, USB_HOT_MC,
					    USB_HOT_RECOVERY_MC),
	};

	new.mixed_pause = (temp >= WARM_MC && chg->chg_mc >= MIXED_CHG_MC) ||
			  (old->mixed_pause && temp > MIXED_RECOVERY_MC);

	/* A warm battery must not stay at a high voltage */
	if (new.warm)
		new.warm_pause = (!old->warm || old->warm_pause ||
				  status == POWER_SUPPLY_STATUS_FULL) &&
				 !max77705_battery_below(WARM_RECHARGE_UV);

	if (new.health == old->health && new.cold_ua == old->cold_ua &&
	    new.warm == old->warm && new.warm_pause == old->warm_pause &&
	    new.mixed_pause == old->mixed_pause &&
	    new.chg_warm == old->chg_warm && new.usb_hot == old->usb_hot) {
		chg->temp_recheck = false;
		return;
	}
	chg->temp_recheck = !chg->temp_recheck;
	if (chg->temp_recheck)
		return;

	mutex_lock(&chg->mode_lock);
	chg->temp = new;
	regmap_field_write(chg->rfield[MAX77705_CHGPROT], MAX77705_CHGPROT_UNLOCKED);
	max77705_update_charge_current(chg);
	max77705_set_float_voltage(chg, new.warm ? min(WARM_FLOAT_UV, chg->float_uv) :
						   chg->float_uv);
	if (!chg->otg_enabled && !chg->uno_enabled)
		regmap_field_write(chg->rfield[MAX77705_MODE],
				   max77705_input_mode(chg));
	mutex_unlock(&chg->mode_lock);

	dev_info(chg->dev, "battery %d mC, charger %d mC, connector %d mC: charging %s\n",
		 temp, chg->chg_mc, chg->usb_mc,
		 !(max77705_input_mode(chg) & MAX77705_CHG_MASK) ? "stopped" :
		 new.warm || new.chg_warm || new.cold_ua != INT_MAX ? "limited" :
								      "allowed");
	power_supply_changed(chg->psy_chg);
}

/* Without the thermistor there is no limit. On an error, keep the last value. */
static int max77705_read_temp(struct max77705_charger_data *chg,
			      struct iio_channel *channel, int *temp)
{
	int ret, val;

	if (!channel)
		return 0;

	ret = iio_read_channel_processed(channel, &val);
	if (ret < 0) {
		dev_warn_ratelimited(chg->dev, "cannot read a temperature: %d\n", ret);
		return ret;
	}
	*temp = val;

	return 0;
}

static void max77705_temp_work(struct work_struct *work)
{
	struct max77705_charger_data *chg =
		container_of(work, struct max77705_charger_data, temp_work.work);
	int status = POWER_SUPPLY_STATUS_UNKNOWN;
	int temp;
	bool powered;

	max77705_get_status(chg, &status);
	max77705_read_temp(chg, chg->chg_temp, &chg->chg_mc);
	max77705_read_temp(chg, chg->usb_temp, &chg->usb_mc);
	if (!max77705_read_temp(chg, chg->batt_temp, &temp))
		max77705_check_temp(chg, status, temp);

	/*
	 * This work does not run in suspend, so stay awake while charging. The
	 * status is no sign of a charger: it can be DISCHARGING for a moment
	 * when charging starts again.
	 */
	powered = max77705_is_powered(chg);
	max77705_get_status(chg, &status);
	if (!powered || status == POWER_SUPPLY_STATUS_FULL)
		pm_relax(chg->dev);
	else
		pm_stay_awake(chg->dev);

	if (powered ||
	    chg->temp.health != POWER_SUPPLY_HEALTH_GOOD || chg->temp.usb_hot ||
	    chg->temp_recheck)
		queue_delayed_work(system_freezable_wq, &chg->temp_work,
				   msecs_to_jiffies(chg->temp_recheck ?
						    TEMP_RECHECK_MS : TEMP_POLL_MS));
}

static void max77705_wcin_work(struct work_struct *work)
{
	struct max77705_charger_data *chg =
		container_of(work, struct max77705_charger_data, wcin_work.work);
	unsigned int status, limit;

	if (regmap_read(chg->regmap, MAX77705_CHG_REG_INT_OK, &status))
		return;

	if (chg->uno_enabled || !(status & MAX77705_WCIN_OK)) {
		regmap_field_write(chg->rfield[MAX77705_CHG_WCIN], MAX77705_WCIN_LIM_400);
		return;
	}

	if (!(status & MAX77705_AICL_OK) ||
	    regmap_field_read(chg->rfield[MAX77705_CHG_WCIN], &limit) ||
	    limit >= MAX77705_WCIN_LIM_800)
		return;

	limit = min(limit + MAX77705_WCIN_LIM_STEP, MAX77705_WCIN_LIM_800);
	regmap_field_write(chg->rfield[MAX77705_CHG_WCIN], limit);
	queue_delayed_work(chg->wqueue, &chg->wcin_work,
			   msecs_to_jiffies(WCIN_WORK_DELAY_MS));
}

static int max77705_charger_initialize(struct max77705_charger_data *chg)
{
	struct power_supply_battery_info *info;
	struct regmap *regmap = chg->regmap;
	int err;

	err = power_supply_get_battery_info(chg->psy_chg, &info);
	if (err)
		return dev_err_probe(chg->dev, err, "error on getting battery info");

	chg->bat_info = info;

	/* unlock charger setting protect */
	/* slowest LX slope */
	err = regmap_field_write(chg->rfield[MAX77705_CHGPROT], MAX77705_CHGPROT_UNLOCKED);
	if (err)
		goto err;

	err = regmap_field_write(chg->rfield[MAX77705_LX_SLOPE], MAX77705_SLOWEST_LX_SLOPE);
	if (err)
		goto err;

	/* fast charge timer disable */
	/* restart threshold disable */
	/* pre-qual charge disable */
	err = regmap_field_write(chg->rfield[MAX77705_FCHGTIME], MAX77705_FCHGTIME_DISABLE);
	if (err)
		goto err;

	err = regmap_field_write(chg->rfield[MAX77705_CHG_RSTRT], MAX77705_CHG_RSTRT_DISABLE);
	if (err)
		goto err;

	err = regmap_field_write(chg->rfield[MAX77705_CHG_PQEN], MAX77705_CHG_PQEN_DISABLE);
	if (err)
		goto err;

	err = regmap_field_write(chg->rfield[MAX77705_MODE],
			MAX77705_CHG_MASK | MAX77705_BUCK_MASK);
	if (err)
		goto err;

	/* charge current 450mA(default) */
	/* otg current limit 900mA */
	err = regmap_field_write(chg->rfield[MAX77705_OTG_ILIM], MAX77705_OTG_ILIM_900);
	if (err)
		goto err;

	/* BAT to SYS OCP 4.80A */
	err = regmap_field_write(chg->rfield[MAX77705_REG_B2SOVRC], MAX77705_B2SOVRC_4_8A);
	if (err)
		goto err;

	/* top off current 150mA */
	/* top off timer 30min */
	err = regmap_field_write(chg->rfield[MAX77705_TO], MAX77705_TO_ITH_150MA);
	if (err)
		goto err;

	err = regmap_field_write(chg->rfield[MAX77705_TO_TIME], MAX77705_TO_TIME_30M);
	if (err)
		goto err;

	err = regmap_field_write(chg->rfield[MAX77705_SYS_TRACK], MAX77705_SYS_TRACK_DISABLE);
	if (err)
		goto err;

	/* cv voltage 4.2V or 4.35V */
	/* MINVSYS 3.6V(default) */
	if (info->voltage_max_design_uv < 0) {
		dev_warn(chg->dev, "missing battery:voltage-max-design-microvolt\n");
		chg->float_uv = 4200000;
	} else {
		chg->float_uv = info->voltage_max_design_uv;
	}
	max77705_set_float_voltage(chg, chg->float_uv);

	err = regmap_field_write(chg->rfield[MAX77705_VCHGIN], MAX77705_VCHGIN_4_5);
	if (err)
		goto err;

	err = regmap_field_write(chg->rfield[MAX77705_WCIN], MAX77705_WCIN_4_5);
	if (err)
		goto err;

	err = regmap_field_write(chg->rfield[MAX77705_CHG_WCIN], MAX77705_WCIN_LIM_400);
	if (err)
		goto err;

	/* Watchdog timer */
	regmap_update_bits(regmap, MAX77705_CHG_REG_CNFG_00,
				MAX77705_WDTEN_MASK, 0);

	/* VBYPSET=5.0V */
	err = regmap_field_write(chg->rfield[MAX77705_VBYPSET], 0);
	if (err)
		goto err;

	/* Switching Frequency : 1.5MHz */
	err = regmap_field_write(chg->rfield[MAX77705_REG_FSW], MAX77705_CHG_FSW_1_5MHz);
	if (err)
		goto err;

	/* Auto skip mode */
	err = regmap_field_write(chg->rfield[MAX77705_REG_DISKIP], MAX77705_AUTO_SKIP);
	if (err)
		goto err;

	if (info->constant_charge_current_max_ua > 0) {
		chg->cc_ua = info->constant_charge_current_max_ua;
		err = max77705_update_charge_current(chg);
	} else {
		err = max77705_get_charge_current(chg, &chg->cc_ua);
	}
	if (err)
		goto err;

	return 0;

err:
	return dev_err_probe(chg->dev, err, "error while configuring");

}

static int max77705_otg_vbus_enable(struct regulator_dev *rdev)
{
	struct max77705_charger_data *chg = rdev_get_drvdata(rdev);
	bool uno_lost;
	int ret;

	mutex_lock(&chg->mode_lock);
	uno_lost = chg->uno_enabled;
	ret = regmap_field_write(chg->rfield[MAX77705_CHGPROT],
				 MAX77705_CHGPROT_UNLOCKED);
	if (!ret && uno_lost)
		ret = regmap_field_write(chg->rfield[MAX77705_MODE],
					 MAX77705_BUCK_MASK);
	if (!ret)
		ret = regmap_field_write(chg->rfield[MAX77705_VBYPSET], 0);
	if (!ret && uno_lost) {
		chg->uno_enabled = false;
		msleep(50);
	}
	if (!ret)
		ret = regmap_field_write(chg->rfield[MAX77705_CHG_EN], 0);
	if (!ret) {
		/* Has to be set before there is a voltage at CHGIN */
		chg->otg_enabled = true;
		ret = regmap_field_write(chg->rfield[MAX77705_MODE],
					 MAX77705_OTG_CTRL | MAX77705_BUCK_MASK);
		if (ret)
			chg->otg_enabled = false;
	}
	uno_lost = uno_lost && !chg->uno_enabled;
	mutex_unlock(&chg->mode_lock);

	if (uno_lost)
		regulator_notifier_call_chain(chg->uno_rdev,
					      REGULATOR_EVENT_FORCE_DISABLE, NULL);
	power_supply_changed(chg->psy_chg);

	return ret;
}

static int max77705_otg_vbus_disable(struct regulator_dev *rdev)
{
	struct max77705_charger_data *chg = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chg->mode_lock);
	ret = regmap_field_write(chg->rfield[MAX77705_CHGPROT],
				 MAX77705_CHGPROT_UNLOCKED);
	chg->bypass = false;
	if (!ret)
		ret = regmap_field_write(chg->rfield[MAX77705_MODE],
					 max77705_input_mode(chg));
	if (!ret)
		ret = regmap_field_write(chg->rfield[MAX77705_CHG_EN], 1);
	if (!ret) {
		max77705_wait_vbus_off(chg);
		chg->otg_enabled = false;
	}
	mutex_unlock(&chg->mode_lock);
	power_supply_changed(chg->psy_chg);

	return ret;
}

static int max77705_otg_vbus_is_enabled(struct regulator_dev *rdev)
{
	struct max77705_charger_data *chg = rdev_get_drvdata(rdev);
	int enabled;

	mutex_lock(&chg->mode_lock);
	enabled = chg->otg_enabled;
	mutex_unlock(&chg->mode_lock);

	return enabled;
}

static const struct regulator_ops max77705_otg_vbus_ops = {
	.enable = max77705_otg_vbus_enable,
	.disable = max77705_otg_vbus_disable,
	.is_enabled = max77705_otg_vbus_is_enabled,
};

static const struct regulator_desc max77705_otg_vbus_desc = {
	.name = "max77705-otg-vbus",
	.of_match = "otg-vbus",
	.regulators_node = "regulators",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &max77705_otg_vbus_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static int max77705_uno_enable(struct regulator_dev *rdev)
{
	struct max77705_charger_data *chg = rdev_get_drvdata(rdev);
	unsigned int inputs;
	int ret;

	mutex_lock(&chg->mode_lock);
	ret = max77705_get_inputs(chg, &inputs);
	if (!ret && (inputs || chg->otg_enabled))
		ret = -EBUSY;
	if (!ret)
		ret = regmap_field_write(chg->rfield[MAX77705_CHGPROT],
					 MAX77705_CHGPROT_UNLOCKED);
	if (!ret)
		ret = regmap_field_write(chg->rfield[MAX77705_VBYPSET], 0);
	if (!ret)
		ret = regmap_field_write(chg->rfield[MAX77705_UNO_ILIM],
					 MAX77705_UNO_ILIM_1500);
	if (!ret)
		ret = regmap_field_write(chg->rfield[MAX77705_MODE], MAX77705_BOOST_MASK);
	if (!ret)
		chg->uno_enabled = true;
	mutex_unlock(&chg->mode_lock);

	return ret;
}

static int max77705_uno_disable(struct regulator_dev *rdev)
{
	struct max77705_charger_data *chg = rdev_get_drvdata(rdev);
	int ret = 0;

	mutex_lock(&chg->mode_lock);
	if (chg->uno_enabled) {
		chg->bypass = false;
		ret = regmap_field_write(chg->rfield[MAX77705_MODE],
					 max77705_input_mode(chg));
		if (!ret)
			ret = regmap_field_write(chg->rfield[MAX77705_VBYPSET], 0);
		if (!ret)
			chg->uno_enabled = false;
	}
	mutex_unlock(&chg->mode_lock);

	return ret;
}

static int max77705_uno_is_enabled(struct regulator_dev *rdev)
{
	struct max77705_charger_data *chg = rdev_get_drvdata(rdev);

	return chg->uno_enabled;
}

static int max77705_uno_set_voltage_sel(struct regulator_dev *rdev, unsigned int sel)
{
	struct max77705_charger_data *chg = rdev_get_drvdata(rdev);
	int ret = -EBUSY;

	mutex_lock(&chg->mode_lock);
	if (chg->uno_enabled)
		ret = regmap_field_write(chg->rfield[MAX77705_VBYPSET], sel);
	mutex_unlock(&chg->mode_lock);

	return ret;
}

static int max77705_uno_get_voltage_sel(struct regulator_dev *rdev)
{
	struct max77705_charger_data *chg = rdev_get_drvdata(rdev);
	unsigned int sel;
	int ret;

	ret = regmap_field_read(chg->rfield[MAX77705_VBYPSET], &sel);

	return ret ? ret : sel;
}

static const struct regulator_ops max77705_uno_ops = {
	.enable = max77705_uno_enable,
	.disable = max77705_uno_disable,
	.is_enabled = max77705_uno_is_enabled,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_sel = max77705_uno_set_voltage_sel,
	.get_voltage_sel = max77705_uno_get_voltage_sel,
};

static const struct regulator_desc max77705_uno_desc = {
	.name = "max77705-uno",
	.of_match = "uno",
	.regulators_node = "regulators",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &max77705_uno_ops,
	.min_uV = MAX77705_UNO_MIN_UV,
	.uV_step = MAX77705_UNO_STEP_UV,
	.n_voltages = MAX77705_UNO_N_VOLTAGES,
};

static int max77705_get_thermistor(struct device *dev, const char *name,
				   struct iio_channel **channel)
{
	if (device_property_match_string(dev, "io-channel-names", name) < 0)
		return 0;

	*channel = devm_iio_channel_get(dev, name);
	if (IS_ERR(*channel))
		return dev_err_probe(dev, PTR_ERR(*channel), "cannot get %s\n", name);

	return 0;
}

static int max77705_charger_probe(struct i2c_client *i2c)
{
	struct power_supply_config pscfg = {};
	struct max77705_charger_data *chg;
	struct regmap_irq_chip *chip_desc;
	struct device *dev;
	struct regmap_irq_chip_data *irq_data;
	int ret;

	dev = &i2c->dev;

	chg = devm_kzalloc_obj(dev, *chg);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->temp.health = POWER_SUPPLY_HEALTH_GOOD;
	chg->temp.cold_ua = INT_MAX;
	mutex_init(&chg->mode_lock);
	i2c_set_clientdata(i2c, chg);

	chip_desc = devm_kmemdup(dev, &max77705_charger_irq_chip,
				 sizeof(max77705_charger_irq_chip),
				 GFP_KERNEL);
	if (!chip_desc)
		return -ENOMEM;
	chip_desc->irq_drv_data = chg;

	chg->regmap = devm_regmap_init_i2c(i2c, &max77705_chg_regmap_config);
	if (IS_ERR(chg->regmap))
		return PTR_ERR(chg->regmap);

	for (int i = 0; i < MAX77705_N_REGMAP_FIELDS; i++) {
		chg->rfield[i] = devm_regmap_field_alloc(dev, chg->regmap,
							 max77705_reg_field[i]);
		if (IS_ERR(chg->rfield[i]))
			return dev_err_probe(dev, PTR_ERR(chg->rfield[i]),
					     "cannot allocate regmap field\n");
	}

	if (IS_REACHABLE(CONFIG_IIO) && device_property_present(dev, "io-channels")) {
		chg->batt_temp = devm_iio_channel_get(dev, "batt-temp");
		if (IS_ERR(chg->batt_temp))
			return dev_err_probe(dev, PTR_ERR(chg->batt_temp),
					     "cannot get the battery thermistor\n");

		ret = max77705_get_thermistor(dev, "chg-temp", &chg->chg_temp);
		if (ret)
			return ret;
		ret = max77705_get_thermistor(dev, "usb-temp", &chg->usb_temp);
		if (ret)
			return ret;
	}

	pscfg.fwnode = dev_fwnode(dev);
	pscfg.drv_data = chg;

	chg->psy_chg = devm_power_supply_register(dev, &max77705_charger_psy_desc, &pscfg);
	if (IS_ERR(chg->psy_chg))
		return PTR_ERR(chg->psy_chg);

	ret = devm_regmap_add_irq_chip(chg->dev, chg->regmap, i2c->irq,
					IRQF_ONESHOT, 0,
					chip_desc, &irq_data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add irq chip\n");

	chg->wqueue = devm_alloc_ordered_workqueue(dev, "%s", 0, dev_name(dev));
	if (!chg->wqueue)
		return -ENOMEM;

	ret = devm_work_autocancel(dev, &chg->chgin_work, max77705_chgin_isr_work);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize interrupt work\n");

	ret = devm_delayed_work_autocancel(dev, &chg->wcin_work, max77705_wcin_work);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize wireless input work\n");

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &chg->temp_work, max77705_temp_work);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize temperature work\n");

	ret = max77705_charger_initialize(chg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize charger IC\n");

	if (chg->bat_info->temp_min == INT_MIN || chg->bat_info->temp_max == INT_MAX)
		chg->batt_temp = NULL;

	{
		struct regulator_config rcfg = {
			.dev = dev,
			.driver_data = chg,
		};

		chg->uno_rdev = devm_regulator_register(dev, &max77705_uno_desc, &rcfg);
		if (IS_ERR(chg->uno_rdev))
			return dev_err_probe(dev, PTR_ERR(chg->uno_rdev),
					     "failed to register uno regulator\n");
	}

	ret = devm_request_threaded_irq(dev, regmap_irq_get_virq(irq_data, MAX77705_CHGIN_I),
					NULL, max77705_chgin_irq,
					IRQF_TRIGGER_NONE,
					"chgin-irq", chg);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, regmap_irq_get_virq(irq_data, MAX77705_WCIN_I),
					NULL, max77705_wcin_irq,
					IRQF_TRIGGER_NONE,
					"wcin-irq", chg);
	if (ret)
		return ret;

	queue_delayed_work(chg->wqueue, &chg->wcin_work, 0);
	if (chg->batt_temp)
		queue_delayed_work(system_freezable_wq, &chg->temp_work, 0);

	ret = devm_request_threaded_irq(dev, regmap_irq_get_virq(irq_data, MAX77705_AICL_I),
					NULL, max77705_aicl_irq,
					IRQF_TRIGGER_NONE,
					"aicl-irq", chg);
	if (ret)
		return ret;

	ret = max77705_charger_enable(chg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable charge\n");

	{
		struct regulator_config rcfg = {
			.dev = dev,
			.driver_data = chg,
		};
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(dev, &max77705_otg_vbus_desc, &rcfg);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register otg-vbus regulator\n");
	}

	return devm_add_action_or_reset(dev, max77705_charger_disable, chg);
}

static const struct of_device_id max77705_charger_of_match[] = {
	{ .compatible = "maxim,max77705-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77705_charger_of_match);

static ssize_t bypass_charging_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct max77705_charger_data *chg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chg->bypass);
}

static ssize_t bypass_charging_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct max77705_charger_data *chg = dev_get_drvdata(dev);
	bool bypass;
	int ret;

	ret = kstrtobool(buf, &bypass);
	if (ret)
		return ret;

	mutex_lock(&chg->mode_lock);
	if (chg->otg_enabled || chg->uno_enabled) {
		mutex_unlock(&chg->mode_lock);
		return -EBUSY;
	}
	chg->bypass = bypass;
	ret = regmap_field_write(chg->rfield[MAX77705_CHGPROT],
				 MAX77705_CHGPROT_UNLOCKED);
	if (!ret)
		ret = regmap_field_write(chg->rfield[MAX77705_MODE],
					 max77705_input_mode(chg));
	mutex_unlock(&chg->mode_lock);
	if (ret)
		return ret;

	power_supply_changed(chg->psy_chg);
	dev_info(chg->dev, "bypass charging %s\n", bypass ? "enabled" : "disabled");
	return count;
}

static DEVICE_ATTR_RW(bypass_charging);

static struct attribute *max77705_charger_attrs[] = {
	&dev_attr_bypass_charging.attr,
	NULL,
};
ATTRIBUTE_GROUPS(max77705_charger);

static void max77705_charger_shutdown(struct i2c_client *client)
{
	struct max77705_charger_data *chg = i2c_get_clientdata(client);

	if (!chg)
		return;

	mutex_lock(&chg->mode_lock);
	chg->otg_enabled = false;
	chg->uno_enabled = false;
	regmap_field_write(chg->rfield[MAX77705_CHGPROT],
			   MAX77705_CHGPROT_UNLOCKED);
	chg->bypass = false;
	regmap_field_write(chg->rfield[MAX77705_MODE],
			   max77705_input_mode(chg));
	regmap_field_write(chg->rfield[MAX77705_VBYPSET], 0);
	regmap_field_write(chg->rfield[MAX77705_CHG_EN], 1);
	mutex_unlock(&chg->mode_lock);
}

static struct i2c_driver max77705_charger_driver = {
	.driver = {
		.name = "max77705-charger",
		.of_match_table = max77705_charger_of_match,
		.dev_groups = max77705_charger_groups,
	},
	.probe = max77705_charger_probe,
	.shutdown = max77705_charger_shutdown,
};
module_i2c_driver(max77705_charger_driver);

MODULE_AUTHOR("Dzmitry Sankouski <dsankouski@gmail.com>");
MODULE_DESCRIPTION("Maxim MAX77705 charger driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
