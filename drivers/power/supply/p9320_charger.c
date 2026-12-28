// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the IDT P9320 wireless power receiver and transmitter
 *
 * Copyright (C) 2015 Samsung Electronics, Inc.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define P9320_REG_CHIP_ID		0x00
#define P9320_REG_FW_REV		0x04
#define P9320_REG_RX_PRMC_ID		0x0a
#define P9320_REG_STATUS		0x20
#define P9320_REG_INT			0x22
#define P9320_REG_INT_EN		0x24
#define P9320_REG_INT_CLR		0x26
#define P9320_REG_COMM_AFC_FET		0x37
#define P9320_REG_ADC_VOUT		0x3c
#define P9320_REG_VOUT_SET		0x3e
#define P9320_REG_TX_ILIM		0x42
#define P9320_REG_ADC_IOUT		0x44
#define P9320_REG_ILIM_SET		0x4c
#define P9320_REG_CMD			0x4e
#define P9320_REG_DATA_COM		0x58
#define P9320_REG_TX_IOFFSET		0x62
#define P9320_REG_TX_FOD1_LIMIT		0x64
#define P9320_REG_TX_FOD2_LIMIT		0x66
#define P9320_REG_EPT_COUNTER		0x68
#define P9320_REG_MODE_SEL		0x69
#define P9320_REG_OV_CLAMP		0x6a
#define P9320_REG_COMM_FET		0x6b
#define P9320_REG_RX_FOD		0x70
#define P9320_REG_TX_VIN		0xc8
#define P9320_REG_TX_MIN_DUTY		0xd3
#define P9320_REG_TX_FOD_THRESHOLD	0xe3
#define P9320_REG_MAX			0xfff

#define P9320_CHIP_ID			0x20
#define P9320_PRMC_ID_SAMSUNG		0x42

#define P9320_INT_TX_CONFLICT		BIT(1)
#define P9320_INT_OVER_TEMP		BIT(2)
#define P9320_INT_OP_MODE		BIT(5)
#define P9320_INT_VRECT			BIT(6)
#define P9320_INT_AC_MISSING		BIT(10)
#define P9320_INT_RX_CONNECT		BIT(11)
#define P9320_INT_TX_FOD		BIT(12)
#define P9320_INT_RX_NOT_FOUND		BIT(13)
#define P9320_INT_DATA			BIT(15)

#define P9320_CMD_CLEAR_INT		BIT(5)
#define P9320_MODE_SEL_TX		0x03
#define P9320_VOUT_5V			0x0f
#define P9320_VOUT_5V5			0x14
#define P9320_ILIM_1A6			0x0f
#define P9320_COMM_FET_CMA		0x30

#define P9320_DATA_CHARGE_STATUS	0x05
#define P9320_DATA_END_POWER		0x02
#define P9320_DATA_SAMSUNG		0x28
#define P9320_DATA_SAMSUNG_TX_OFF	0x19
#define P9320_CHARGE_STATUS_FULL	100
#define P9320_END_POWER_OVER_TEMP	3

#define P9320_RX_MAX_UA			800000
#define P9320_RX_MAX_UV			5500000
#define P9320_TX_ILIM_MA		900
#define P9320_TX_IOFFSET_MA		150
#define P9320_TX_WEARABLE_FOD1_MA	1300
#define P9320_TX_WEARABLE_FOD2_MA	1000
#define P9320_TX_PHONE_FOD		0x50
#define P9320_TX_WEARABLE_UV		5000000
#define P9320_TX_PHONE_UV		7500000
#define P9320_TX_MIN_CAPACITY		30
#define P9320_TX_MIN_TEMP		0
#define P9320_TX_MAX_TEMP		450

#define P9320_DEBOUNCE_MS		100
#define P9320_TX_SETTLE_MS		5000
#define P9320_TX_DETECT_MS		1000
#define P9320_MONITOR_MS		10000
#define P9320_TX_IDLE_MS		180000
#define P9320_INT_RETRIES		10
#define P9320_NUM_FOD			12

enum p9320_fod {
	P9320_FOD_CC,
	P9320_FOD_CV,
	P9320_FOD_FULL,
	P9320_FOD_COUNT,
};

static const char * const p9320_fod_props[P9320_FOD_COUNT] = {
	[P9320_FOD_CC] = "idt,fod-cc",
	[P9320_FOD_CV] = "idt,fod-cv",
	[P9320_FOD_FULL] = "idt,fod-full",
};

struct p9320 {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *battery;
	struct regulator *uno;
	struct notifier_block uno_nb;
	struct gpio_desc *det;
	struct gpio_desc *irq_gpio;
	struct mutex lock;
	struct delayed_work det_work;
	struct delayed_work monitor_work;
	struct work_struct tx_off_work;
	int det_irq;
	int fod_state;
	unsigned long tx_idle_since;
	u8 fod[P9320_FOD_COUNT][P9320_NUM_FOD];
	bool has_fod;
	bool online;
	bool tx;
	bool tx_connected;
	bool tx_boosted;
	bool tx_settled;
};

static int p9320_read16(struct p9320 *p, unsigned int reg, unsigned int *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(p->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*val = buf[0] | buf[1] << 8;

	return 0;
}

static int p9320_write16(struct p9320 *p, unsigned int reg, unsigned int val)
{
	int ret;

	ret = regmap_write(p->regmap, reg, val & 0xff);
	if (ret)
		return ret;

	return regmap_write(p->regmap, reg + 1, val >> 8);
}

static int p9320_battery(struct p9320 *p, enum power_supply_property psp, int *val)
{
	union power_supply_propval propval;
	int ret;

	ret = power_supply_get_property(p->battery, psp, &propval);
	if (ret)
		return ret;

	*val = propval.intval;

	return 0;
}

static int p9320_check_chip(struct p9320 *p)
{
	unsigned int id, rev;
	int ret, i;

	for (i = 0; i < 5; i++) {
		ret = p9320_read16(p, P9320_REG_CHIP_ID, &id);
		if (!ret)
			ret = p9320_read16(p, P9320_REG_FW_REV, &rev);
		if (!ret)
			break;
		msleep(50);
	}
	if (ret)
		return ret;

	dev_dbg(p->dev, "chip 0x%04x firmware 0x%04x\n", id, rev);

	return (id & 0xff) == P9320_CHIP_ID ? 0 : -ENODEV;
}

static void p9320_set_fod(struct p9320 *p)
{
	int state = P9320_FOD_CC;
	int capacity, status;

	if (!p->has_fod)
		return;

	if (!p9320_battery(p, POWER_SUPPLY_PROP_STATUS, &status) &&
	    status == POWER_SUPPLY_STATUS_FULL)
		state = P9320_FOD_FULL;
	else if (!p9320_battery(p, POWER_SUPPLY_PROP_CAPACITY, &capacity) &&
		 capacity > 85)
		state = P9320_FOD_CV;

	if (state == p->fod_state)
		return;

	for (int i = 0; i < P9320_NUM_FOD; i++)
		if (regmap_write(p->regmap, P9320_REG_RX_FOD + i, p->fod[state][i]))
			return;

	p->fod_state = state;
}

static void p9320_rx_start(struct p9320 *p)
{
	int ret;

	ret = p9320_check_chip(p);
	if (ret) {
		dev_err(p->dev, "receiver does not answer: %d\n", ret);
		return;
	}

	regmap_write(p->regmap, P9320_REG_VOUT_SET, P9320_VOUT_5V5);
	regmap_set_bits(p->regmap, P9320_REG_INT_EN, P9320_INT_OP_MODE);
	regmap_write(p->regmap, P9320_REG_OV_CLAMP, 0);
	regmap_write(p->regmap, P9320_REG_ILIM_SET, P9320_ILIM_1A6);
	regmap_write(p->regmap, P9320_REG_COMM_AFC_FET, 0);
	regmap_write(p->regmap, P9320_REG_COMM_FET, P9320_COMM_FET_CMA);

	p->fod_state = -1;
	p9320_set_fod(p);
}

static int p9320_tx_allowed(struct p9320 *p)
{
	int capacity, temp, ret;

	ret = p9320_battery(p, POWER_SUPPLY_PROP_CAPACITY, &capacity);
	if (ret)
		return ret;

	ret = p9320_battery(p, POWER_SUPPLY_PROP_TEMP, &temp);
	if (ret)
		return ret;

	if (capacity <= P9320_TX_MIN_CAPACITY)
		return -ENOSPC;

	if (temp <= P9320_TX_MIN_TEMP || temp >= P9320_TX_MAX_TEMP)
		return -ERANGE;

	return 0;
}

static int p9320_tx_set_chip_voltage(struct p9320 *p, int uv)
{
	return regmap_write(p->regmap, P9320_REG_TX_VIN, uv / 100000);
}

static int p9320_tx_set_voltage(struct p9320 *p, int uv)
{
	bool boost = uv > P9320_TX_WEARABLE_UV;
	int ret;

	if (boost) {
		ret = regulator_set_voltage(p->uno, uv, uv);
		if (!ret)
			ret = p9320_tx_set_chip_voltage(p, uv);
	} else {
		ret = p9320_tx_set_chip_voltage(p, uv);
		if (!ret)
			ret = regulator_set_voltage(p->uno, uv, uv);
	}
	if (!ret)
		p->tx_boosted = boost;

	return ret;
}

static int p9320_tx_set_min_duty(struct p9320 *p, unsigned int percent)
{
	return regmap_write(p->regmap, P9320_REG_TX_MIN_DUTY, percent * 256 / 100);
}

static int p9320_tx_begin(struct p9320 *p)
{
	unsigned int status;
	int ret;

	ret = p9320_read16(p, P9320_REG_STATUS, &status);
	if (ret)
		return ret;

	if (!(status & P9320_INT_AC_MISSING))
		return 0;

	return regmap_write(p->regmap, P9320_REG_MODE_SEL, P9320_MODE_SEL_TX);
}

static void p9320_tx_stop(struct p9320 *p)
{
	if (!p->tx)
		return;

	regulator_set_voltage(p->uno, P9320_TX_WEARABLE_UV, P9320_TX_WEARABLE_UV);
	regulator_disable(p->uno);
	WRITE_ONCE(p->tx, false);
	p->tx_connected = false;
	p->tx_boosted = false;
	pm_relax(p->dev);
	sysfs_notify(&p->psy->dev.kobj, NULL, "tx_enable");
	power_supply_changed(p->psy);
}

static int p9320_tx_start(struct p9320 *p)
{
	int ret;

	if (p->tx)
		return 0;

	if (p->online || gpiod_get_value_cansleep(p->det))
		return -EBUSY;

	ret = p9320_tx_allowed(p);
	if (ret)
		return ret;

	ret = regulator_enable(p->uno);
	if (ret)
		return ret;

	pm_stay_awake(p->dev);
	p->tx_settled = false;
	p->tx_idle_since = jiffies;
	WRITE_ONCE(p->tx, true);

	ret = regulator_set_voltage(p->uno, P9320_TX_WEARABLE_UV, P9320_TX_WEARABLE_UV);
	if (ret)
		goto err;

	msleep(200);

	ret = p9320_check_chip(p);
	if (!ret)
		ret = p9320_tx_set_min_duty(p, 30);
	if (!ret)
		ret = p9320_tx_set_chip_voltage(p, P9320_TX_WEARABLE_UV);
	if (!ret)
		ret = p9320_write16(p, P9320_REG_TX_ILIM, P9320_TX_ILIM_MA);
	if (!ret)
		ret = p9320_write16(p, P9320_REG_TX_IOFFSET, P9320_TX_IOFFSET_MA);
	if (!ret)
		ret = regmap_set_bits(p->regmap, P9320_REG_INT_EN + 1,
				      P9320_INT_RX_NOT_FOUND >> 8);
	if (!ret)
		ret = p9320_tx_begin(p);
	if (ret)
		goto err;

	queue_delayed_work(system_freezable_wq, &p->monitor_work,
			   msecs_to_jiffies(P9320_TX_SETTLE_MS));
	power_supply_changed(p->psy);

	return 0;

err:
	dev_err(p->dev, "failed to start power sharing: %d\n", ret);
	p9320_tx_stop(p);

	return ret;
}

static void p9320_tx_off_work(struct work_struct *work)
{
	struct p9320 *p = container_of(work, struct p9320, tx_off_work);

	guard(mutex)(&p->lock);
	p9320_tx_stop(p);
}

static void p9320_tx_off(struct p9320 *p, const char *reason)
{
	dev_info(p->dev, "power sharing stopped: %s\n", reason);
	schedule_work(&p->tx_off_work);
}

static int p9320_uno_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct p9320 *p = container_of(nb, struct p9320, uno_nb);

	if ((event & REGULATOR_EVENT_FORCE_DISABLE) && READ_ONCE(p->tx))
		p9320_tx_off(p, "cable connected");

	return NOTIFY_OK;
}

static int p9320_tx_setup_receiver(struct p9320 *p)
{
	unsigned int prmc, ept;
	int ret;

	ret = p9320_read16(p, P9320_REG_RX_PRMC_ID, &prmc);
	if (!ret)
		ret = regmap_read(p->regmap, P9320_REG_EPT_COUNTER, &ept);
	if (ret)
		return ret;

	if (prmc == P9320_PRMC_ID_SAMSUNG && ept) {
		ret = p9320_write16(p, P9320_REG_TX_FOD1_LIMIT, P9320_TX_WEARABLE_FOD1_MA);
		if (ret)
			return ret;

		return p9320_write16(p, P9320_REG_TX_FOD2_LIMIT, P9320_TX_WEARABLE_FOD2_MA);
	}

	ret = regmap_write(p->regmap, P9320_REG_TX_FOD_THRESHOLD, P9320_TX_PHONE_FOD);
	if (ret)
		return ret;

	return p9320_tx_set_voltage(p, P9320_TX_PHONE_UV);
}

static void p9320_monitor_tx(struct p9320 *p)
{
	unsigned int status;
	bool connected;
	int ret;

	ret = p9320_tx_allowed(p);
	if (ret) {
		dev_info(p->dev, "power sharing stopped: battery limit (%d)\n", ret);
		p9320_tx_stop(p);
		return;
	}

	ret = p9320_read16(p, P9320_REG_STATUS, &status);
	if (!ret && (status & (P9320_INT_OVER_TEMP | P9320_INT_TX_FOD)))
		ret = -EIO;
	if (ret)
		goto err;

	if (!p->tx_settled) {
		ret = p9320_tx_set_min_duty(p, 20);
		if (ret)
			goto err;
		p->tx_settled = true;
	}

	connected = status & P9320_INT_RX_CONNECT;
	if (connected != p->tx_connected) {
		if (connected)
			ret = p9320_tx_setup_receiver(p);
		else if (p->tx_boosted)
			ret = p9320_tx_set_voltage(p, P9320_TX_WEARABLE_UV);
		if (ret)
			goto err;
		p->tx_connected = connected;
	}

	if (connected) {
		p->tx_idle_since = jiffies;
	} else if (time_after(jiffies, p->tx_idle_since + msecs_to_jiffies(P9320_TX_IDLE_MS))) {
		dev_info(p->dev, "power sharing stopped: no receiver\n");
		p9320_tx_stop(p);
	}

	return;

err:
	dev_err(p->dev, "power sharing failed: %d\n", ret);
	p9320_tx_stop(p);
}

static void p9320_monitor_work(struct work_struct *work)
{
	struct p9320 *p = container_of(work, struct p9320, monitor_work.work);

	guard(mutex)(&p->lock);

	if (p->tx)
		p9320_monitor_tx(p);
	else if (p->online)
		p9320_set_fod(p);

	if (p->tx || p->online)
		queue_delayed_work(system_freezable_wq, &p->monitor_work,
				   msecs_to_jiffies(P9320_MONITOR_MS));
}

static void p9320_det_work(struct work_struct *work)
{
	struct p9320 *p = container_of(work, struct p9320, det_work.work);
	bool online = gpiod_get_value_cansleep(p->det);

	guard(mutex)(&p->lock);

	if (online == p->online)
		return;

	if (online) {
		p9320_tx_stop(p);
		p9320_rx_start(p);
		mod_delayed_work(system_freezable_wq, &p->monitor_work,
				 msecs_to_jiffies(P9320_MONITOR_MS));
	}

	p->online = online;
	power_supply_changed(p->psy);
}

static irqreturn_t p9320_det_irq(int irq, void *data)
{
	struct p9320 *p = data;

	pm_wakeup_event(p->dev, 2 * P9320_DEBOUNCE_MS);
	mod_delayed_work(system_freezable_wq, &p->det_work,
			 msecs_to_jiffies(P9320_DEBOUNCE_MS));

	return IRQ_HANDLED;
}

static void p9320_tx_data(struct p9320 *p)
{
	u8 data[3];

	if (regmap_bulk_read(p->regmap, P9320_REG_DATA_COM, data, sizeof(data)))
		return;

	if (data[0] == P9320_DATA_CHARGE_STATUS && data[1] == P9320_CHARGE_STATUS_FULL)
		p9320_tx_off(p, "receiver is full");
	else if (data[0] == P9320_DATA_END_POWER && data[1] == P9320_END_POWER_OVER_TEMP)
		p9320_tx_off(p, "receiver is too hot");
	else if (data[0] == P9320_DATA_SAMSUNG && data[1] == P9320_DATA_SAMSUNG_TX_OFF)
		p9320_tx_off(p, "receiver asked to stop");
}

static void p9320_tx_irq(struct p9320 *p, unsigned int irqs, unsigned int status)
{
	if (irqs & P9320_INT_OVER_TEMP)
		p9320_tx_off(p, "chip is too hot");
	else if (irqs & status & P9320_INT_TX_FOD)
		p9320_tx_off(p, "foreign object");
	else if (irqs & status & P9320_INT_TX_CONFLICT)
		p9320_tx_off(p, "another transmitter");
	else if (irqs & P9320_INT_VRECT)
		p9320_tx_off(p, "unexpected input");
	else if ((irqs & P9320_INT_RX_NOT_FOUND) && !(irqs & P9320_INT_RX_CONNECT))
		p9320_tx_off(p, "no receiver");

	if (irqs & P9320_INT_AC_MISSING)
		p9320_tx_begin(p);

	if (irqs & P9320_INT_DATA)
		p9320_tx_data(p);

	if (irqs & P9320_INT_RX_CONNECT)
		mod_delayed_work(system_freezable_wq, &p->monitor_work,
				 msecs_to_jiffies(P9320_TX_DETECT_MS));
}

static irqreturn_t p9320_irq(int irq, void *data)
{
	struct p9320 *p = data;
	unsigned int irqs, status;

	for (int i = 0; i < P9320_INT_RETRIES; i++) {
		if (!gpiod_get_value_cansleep(p->irq_gpio))
			break;

		if (p9320_read16(p, P9320_REG_INT, &irqs) ||
		    p9320_read16(p, P9320_REG_STATUS, &status))
			break;

		if (READ_ONCE(p->tx))
			p9320_tx_irq(p, irqs, status);

		if (p9320_write16(p, P9320_REG_INT_CLR, irqs) ||
		    regmap_set_bits(p->regmap, P9320_REG_CMD, P9320_CMD_CLEAR_INT))
			break;

		msleep(10);
	}

	return IRQ_HANDLED;
}

static const enum power_supply_property p9320_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
};

static int p9320_get_property(struct power_supply *psy, enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct p9320 *p = power_supply_get_drvdata(psy);
	bool online = READ_ONCE(p->online);
	unsigned int reg, raw;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = online ? P9320_RX_MAX_UV : 0;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = online ? P9320_RX_MAX_UA : 0;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		reg = P9320_REG_ADC_VOUT;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		reg = P9320_REG_ADC_IOUT;
		break;
	default:
		return -EINVAL;
	}

	val->intval = 0;
	if (!online && !READ_ONCE(p->tx))
		return 0;

	ret = p9320_read16(p, reg, &raw);
	if (ret)
		return ret;

	val->intval = raw * 1000;

	return 0;
}

static const struct power_supply_desc p9320_psy_desc = {
	.name = "wireless",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = p9320_props,
	.num_properties = ARRAY_SIZE(p9320_props),
	.get_property = p9320_get_property,
};

static ssize_t tx_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct p9320 *p = power_supply_get_drvdata(to_power_supply(dev));

	return sysfs_emit(buf, "%d\n", READ_ONCE(p->tx));
}

static ssize_t tx_enable_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct p9320 *p = power_supply_get_drvdata(to_power_supply(dev));
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&p->lock);

	if (enable)
		ret = p9320_tx_start(p);
	else
		p9320_tx_stop(p);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(tx_enable);

static struct attribute *p9320_attrs[] = {
	&dev_attr_tx_enable.attr,
	NULL,
};
ATTRIBUTE_GROUPS(p9320);

static const struct regmap_config p9320_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = P9320_REG_MAX,
};

static void p9320_stop(void *data)
{
	struct p9320 *p = data;

	cancel_delayed_work_sync(&p->det_work);
	cancel_work_sync(&p->tx_off_work);
	scoped_guard(mutex, &p->lock) {
		p9320_tx_stop(p);
		p->online = false;
	}
	cancel_delayed_work_sync(&p->monitor_work);
}

static int p9320_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	struct device *dev = &client->dev;
	struct gpio_desc *enable;
	struct p9320 *p;
	int ret, i;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->dev = dev;
	i2c_set_clientdata(client, p);
	INIT_DELAYED_WORK(&p->det_work, p9320_det_work);
	INIT_DELAYED_WORK(&p->monitor_work, p9320_monitor_work);
	INIT_WORK(&p->tx_off_work, p9320_tx_off_work);

	ret = devm_mutex_init(dev, &p->lock);
	if (ret)
		return ret;

	p->regmap = devm_regmap_init_i2c(client, &p9320_regmap_config);
	if (IS_ERR(p->regmap))
		return PTR_ERR(p->regmap);

	p->battery = devm_power_supply_get_by_reference(dev, "idt,battery");
	if (IS_ERR(p->battery))
		return dev_err_probe(dev, PTR_ERR(p->battery), "failed to get battery\n");
	if (!p->battery)
		return dev_err_probe(dev, -EPROBE_DEFER, "battery is not ready\n");

	p->uno = devm_regulator_get(dev, "uno");
	if (IS_ERR(p->uno))
		return dev_err_probe(dev, PTR_ERR(p->uno), "failed to get supply\n");

	enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(enable))
		return dev_err_probe(dev, PTR_ERR(enable), "failed to get enable gpio\n");

	p->det = devm_gpiod_get(dev, "detect", GPIOD_IN);
	if (IS_ERR(p->det))
		return dev_err_probe(dev, PTR_ERR(p->det), "failed to get detect gpio\n");

	p->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(p->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(p->irq_gpio), "failed to get irq gpio\n");

	p->has_fod = true;
	for (i = 0; i < P9320_FOD_COUNT; i++)
		if (device_property_read_u8_array(dev, p9320_fod_props[i], p->fod[i],
						  P9320_NUM_FOD))
			p->has_fod = false;

	cfg.drv_data = p;
	cfg.attr_grp = p9320_groups;
	p->psy = devm_power_supply_register(dev, &p9320_psy_desc, &cfg);
	if (IS_ERR(p->psy))
		return dev_err_probe(dev, PTR_ERR(p->psy), "failed to register supply\n");

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, p9320_stop, p);
	if (ret)
		return ret;

	p->uno_nb.notifier_call = p9320_uno_notify;
	ret = devm_regulator_register_notifier(p->uno, &p->uno_nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to watch supply\n");

	p->det_irq = gpiod_to_irq(p->det);
	if (p->det_irq < 0)
		return p->det_irq;

	ret = devm_request_threaded_irq(dev, p->det_irq, NULL, p9320_det_irq,
					IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING |
					IRQF_ONESHOT, "p9320-detect", p);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request detect irq\n");

	ret = devm_request_threaded_irq(dev, client->irq, NULL, p9320_irq,
					IRQF_ONESHOT, "p9320", p);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	mod_delayed_work(system_freezable_wq, &p->det_work, 0);

	return 0;
}

static void p9320_shutdown(struct i2c_client *client)
{
	struct p9320 *p = i2c_get_clientdata(client);

	disable_irq(p->det_irq);
	disable_irq(client->irq);
	p9320_stop(p);

	if (gpiod_get_value_cansleep(p->det))
		regmap_write(p->regmap, P9320_REG_VOUT_SET, P9320_VOUT_5V);
}

static int p9320_suspend(struct device *dev)
{
	struct p9320 *p = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		enable_irq_wake(p->det_irq);

	return 0;
}

static int p9320_resume(struct device *dev)
{
	struct p9320 *p = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(p->det_irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(p9320_pm_ops, p9320_suspend, p9320_resume);

static const struct of_device_id p9320_of_match[] = {
	{ .compatible = "idt,p9320" },
	{ }
};
MODULE_DEVICE_TABLE(of, p9320_of_match);

static struct i2c_driver p9320_driver = {
	.driver = {
		.name = "p9320",
		.of_match_table = p9320_of_match,
		.pm = pm_sleep_ptr(&p9320_pm_ops),
	},
	.probe = p9320_probe,
	.shutdown = p9320_shutdown,
};
module_i2c_driver(p9320_driver);

MODULE_DESCRIPTION("IDT P9320 wireless power receiver and transmitter driver");
MODULE_LICENSE("GPL");
