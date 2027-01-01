// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal driver for the STMicroelectronics FTS5CU56A touchscreen
 * (Samsung TSP firmware, "stm,fts_touch" protocol generation) as found
 * in the Samsung Galaxy S20 FE (r8q).
 *
 * Protocol distilled from Samsung's downstream fts5cu56a driver
 * (drivers/input/touchscreen/stm/fts5cu56a). Raw-byte writes; reads are
 * a one-byte register write followed by a read. Events are 16-byte
 * records drained from a FIFO at reg 0x60/0x61.
 */

#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define FTS_READ_DEVICE_ID	0x22
#define FTS_ID0			0x48
#define FTS_ID1			0x36

#define FTS_READ_ONE_EVENT	0x60
#define FTS_READ_ALL_EVENT	0x61
#define FTS_CMD_CLEAR_ALL_EVENT	0x62
#define FTS_CMD_SET_TOUCHTYPE	0x30
#define FTS_TOUCHTYPE_DEFAULT	0x0061	/* TOUCH | PALM | WET */
#define FTS_CMD_SET_OPMODE	0x31
#define FTS_OPMODE_NORMAL	0
#define FTS_OPMODE_LOWPOWER	1
#define FTS_CMD_SET_EAR_DETECT	0x41
#define FTS_EAR_DETECT_OFF	0
#define FTS_EAR_DETECT_LOW	1	/* less sensitive */
#define FTS_EAR_DETECT_HIGH	3

/* Settings of the gesture detection in low power mode */
#define FTS_CMD_SPONGE_WRITE	0xaa
#define FTS_CMD_SPONGE_NOTIFY	0xc0
#define FTS_SPONGE_LP_FEATURES	0x0000
#define FTS_LP_FINGERPRINT	BIT(4)
#define FTS_LP_DOUBLE_TAP	BIT(5)
#define FTS_SPONGE_FP_MODE	0x0014
#define FTS_FP_MODE_FAST	BIT(0)
#define FTS_SPONGE_FP_AREA	0x004b

#define FTS_EVENT_SIZE		16
#define FTS_FIFO_MAX		31
#define FTS_FINGER_MAX		10

#define FTS_EV_COORDINATE	0
#define FTS_EV_STATUS		1
#define FTS_EV_GESTURE		2

#define FTS_ACT_PRESS		1
#define FTS_ACT_MOVE		2
#define FTS_ACT_RELEASE		3

#define FTS_STYPE_INFO		2
#define FTS_INFO_READY		0x00
#define FTS_STYPE_VENDOR	7
#define FTS_VENDOR_PROXIMITY	0x6a

/* Proximity levels that mean nothing is near */
#define FTS_PROXIMITY_NONE	0
#define FTS_PROXIMITY_FAR	5

/* Gestures, and the kinds of them in the next byte */
#define FTS_GESTURE_DOUBLE_TAP	1
#define FTS_DOUBLE_TAP_WAKEUP	1
#define FTS_GESTURE_FINGERPRINT	3
#define FTS_FINGERPRINT_LONG	0
#define FTS_FINGERPRINT_PRESS	1

/* Time for user space to take over a proximity event or a gesture */
#define FTS_WAKEUP_MS		500

#define FTS_MAX_COORD		4095	/* downstream stm,max_coords */

struct fts5_data {
	struct i2c_client *client;
	struct input_dev *input;
	struct regulator_bulk_data supplies[2];
	struct touchscreen_properties prop;
	struct mutex pm_lock;
	struct work_struct resume_work;
	struct drm_panel_follower panel_follower;
	bool following_panel;
	bool panel_off;
	bool powered;

	struct iio_dev *prox_dev;
	u8 prox_mode;
	bool prox_enabled;
	bool prox_near;
	bool low_power;
	bool irq_suspended;

	/* Gestures while the panel is off */
	bool double_tap;
	u8 lp_features;

	/* Finger on the fingerprint reader below the panel */
	struct iio_dev *fp_dev;
	u16 fp_area[4];		/* left, top, right, bottom */
	bool fp_enabled;
	bool fp_down;
};

static int fts5_write(struct fts5_data *ts, const u8 *buf, int len)
{
	int ret = i2c_master_send(ts->client, buf, len);

	if (ret < 0)
		return ret;
	return ret != len ? -EIO : 0;
}

static int fts5_read(struct fts5_data *ts, u8 reg, u8 *buf, int len)
{
	struct i2c_msg msgs[2] = {
		{ .addr = ts->client->addr, .len = 1, .buf = &reg },
		{ .addr = ts->client->addr, .flags = I2C_M_RD,
		  .len = len, .buf = buf },
	};
	int ret = i2c_transfer(ts->client->adapter, msgs, 2);

	if (ret < 0)
		return ret;
	return ret != 2 ? -EIO : 0;
}

static int fts5_write_sponge(struct fts5_data *ts, u16 offset, const u8 *data,
			     unsigned int len)
{
	u8 buf[3 + 8] = { FTS_CMD_SPONGE_WRITE, offset >> 8, offset & 0xff };
	int ret;

	if (WARN_ON(len > sizeof(buf) - 3))
		return -EINVAL;

	memcpy(buf + 3, data, len);
	ret = fts5_write(ts, buf, 3 + len);
	if (ret)
		return ret;

	buf[0] = FTS_CMD_SPONGE_NOTIFY;
	return fts5_write(ts, buf, 3);
}

static int fts5_write_lp_features(struct fts5_data *ts, u8 features)
{
	static const u8 fp_mode = FTS_FP_MODE_FAST;
	u8 area[8];
	int i, ret;

	if (features & FTS_LP_FINGERPRINT) {
		for (i = 0; i < ARRAY_SIZE(ts->fp_area); i++)
			put_unaligned_le16(ts->fp_area[i], &area[i * 2]);

		ret = fts5_write_sponge(ts, FTS_SPONGE_FP_MODE, &fp_mode, 1);
		if (ret)
			return ret;
		ret = fts5_write_sponge(ts, FTS_SPONGE_FP_AREA, area,
					sizeof(area));
		if (ret)
			return ret;
	}

	return fts5_write_sponge(ts, FTS_SPONGE_LP_FEATURES, &features, 1);
}

static int fts5_wait_for_ready(struct fts5_data *ts)
{
	u8 ev[FTS_EVENT_SIZE];
	int retry;

	for (retry = 0; retry < 50; retry++) {
		if (fts5_read(ts, FTS_READ_ONE_EVENT, ev, sizeof(ev)))
			return -EIO;

		if ((ev[0] & 0x3) == FTS_EV_STATUS &&
		    ((ev[0] >> 2) & 0xf) == FTS_STYPE_INFO &&
		    ev[1] == FTS_INFO_READY)
			return 0;

		if (ev[0] == 0xf3)	/* error report */
			dev_warn(&ts->client->dev,
				 "boot error event: %*ph\n", 8, ev);

		msleep(20);
	}
	return -ETIMEDOUT;
}

static int fts5_system_reset(struct fts5_data *ts)
{
	static const u8 cmd[] = { 0xfa, 0x20, 0x00, 0x00, 0x24, 0x81 };
	int ret;

	ret = fts5_write(ts, cmd, sizeof(cmd));
	if (ret)
		return ret;
	msleep(10);
	return fts5_wait_for_ready(ts);
}

static void fts5_report_event(struct fts5_data *ts, const u8 *ev)
{
	u8 id = ev[0] & 0x3;
	u8 tid, action;
	unsigned int x, y;
	u8 z, major, minor;

	if (id != FTS_EV_COORDINATE)
		return;

	tid = (ev[0] >> 2) & 0xf;
	action = ev[0] >> 6;
	if (tid >= FTS_FINGER_MAX)
		return;

	x = (ev[1] << 4) | (ev[3] >> 4);
	y = (ev[2] << 4) | (ev[3] & 0xf);
	major = ev[4];
	minor = ev[5];
	z = ev[6] & 0x3f;

	input_mt_slot(ts->input, tid);

	switch (action) {
	case FTS_ACT_PRESS:
	case FTS_ACT_MOVE:
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, major);
		input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, minor);
		input_report_abs(ts->input, ABS_MT_PRESSURE, z ? z : 1);
		break;
	case FTS_ACT_RELEASE:
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
		break;
	}
}

static bool fts5_is_proximity_event(const u8 *ev)
{
	return (ev[0] & 0x3) == FTS_EV_STATUS &&
	       ((ev[0] >> 2) & 0xf) == FTS_STYPE_VENDOR &&
	       ev[1] == FTS_VENDOR_PROXIMITY;
}

static void fts5_report_proximity(struct fts5_data *ts, u8 level, bool touched)
{
	bool near = level != FTS_PROXIMITY_NONE && level != FTS_PROXIMITY_FAR;
	enum iio_event_direction dir;

	dev_dbg(&ts->client->dev, "proximity level %u%s%s\n", level,
		touched ? ", touched" : "", ts->low_power ? ", low power" : "");

	if (!ts->prox_enabled)
		return;

	/* A finger that uses the screen is not an ear. */
	if (near == ts->prox_near || (near && touched))
		return;

	ts->prox_near = near;
	dir = near ? IIO_EV_DIR_RISING : IIO_EV_DIR_FALLING;
	pm_wakeup_event(&ts->client->dev, FTS_WAKEUP_MS);
	iio_push_event(ts->prox_dev,
		       IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0,
					    IIO_EV_TYPE_THRESH, dir),
		       iio_get_time_ns(ts->prox_dev));
}

static void fts5_report_double_tap(struct fts5_data *ts)
{
	if (!ts->double_tap)
		return;

	pm_wakeup_event(&ts->client->dev, FTS_WAKEUP_MS);
	input_report_key(ts->input, KEY_WAKEUP, 1);
	input_sync(ts->input);
	input_report_key(ts->input, KEY_WAKEUP, 0);
	input_sync(ts->input);
}

static void fts5_report_fingerprint(struct fts5_data *ts, bool down)
{
	enum iio_event_direction dir = down ? IIO_EV_DIR_RISING :
						  IIO_EV_DIR_FALLING;

	if (!ts->fp_enabled || down == ts->fp_down)
		return;

	ts->fp_down = down;
	pm_wakeup_event(&ts->client->dev, FTS_WAKEUP_MS);
	iio_push_event(ts->fp_dev,
		       IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0,
					    IIO_EV_TYPE_THRESH, dir),
		       iio_get_time_ns(ts->fp_dev));
}

static void fts5_report_gesture(struct fts5_data *ts, const u8 *ev)
{
	dev_dbg(&ts->client->dev, "gesture %*ph\n", 8, ev);

	switch ((ev[0] >> 2) & 0xf) {
	case FTS_GESTURE_DOUBLE_TAP:
		if (ev[1] == FTS_DOUBLE_TAP_WAKEUP)
			fts5_report_double_tap(ts);
		break;
	case FTS_GESTURE_FINGERPRINT:
		/* The other kinds are the release, and a finger that left. */
		fts5_report_fingerprint(ts, ev[1] == FTS_FINGERPRINT_LONG ||
					    ev[1] == FTS_FINGERPRINT_PRESS);
		break;
	}
}

static irqreturn_t fts5_irq_handler(int irq, void *dev_id)
{
	struct fts5_data *ts = dev_id;
	u8 data[FTS_FIFO_MAX * FTS_EVENT_SIZE];
	bool contacts = false;
	int left, i;

	if (fts5_read(ts, FTS_READ_ONE_EVENT, data, FTS_EVENT_SIZE))
		return IRQ_HANDLED;

	left = data[7] & 0x1f;
	if (left >= FTS_FIFO_MAX)
		left = FTS_FIFO_MAX - 1;
	if (left > 0 &&
	    fts5_read(ts, FTS_READ_ALL_EVENT, data + FTS_EVENT_SIZE,
		      left * FTS_EVENT_SIZE))
		left = 0;

	for (i = 0; i <= left; i++) {
		const u8 *ev = data + i * FTS_EVENT_SIZE;

		if (fts5_is_proximity_event(ev)) {
			fts5_report_proximity(ts, ev[2], contacts ||
					      test_bit(BTN_TOUCH, ts->input->key));
		} else if (!ts->low_power) {
			contacts |= (ev[0] & 0x3) == FTS_EV_COORDINATE;
			fts5_report_event(ts, ev);
		} else if ((ev[0] & 0x3) == FTS_EV_GESTURE) {
			fts5_report_gesture(ts, ev);
		}
	}

	/* This releases the fingers that had no event. */
	if (contacts) {
		input_mt_sync_frame(ts->input);
		input_sync(ts->input);
	}

	return IRQ_HANDLED;
}

static int fts5_hw_init(struct fts5_data *ts, bool is_probe)
{
	static const u8 clear_events = FTS_CMD_CLEAR_ALL_EVENT;
	static const u8 touchtype[] = { FTS_CMD_SET_TOUCHTYPE,
		FTS_TOUCHTYPE_DEFAULT & 0xff, FTS_TOUCHTYPE_DEFAULT >> 8 };
	static const u8 int_on[] = { 0xa4, 0x01, 0x01 };
	static const u8 scan_on[] = { 0xa0, 0x00, 0x01 };
	u8 id[5];
	int ret = -EIO;
	int attempt;

	for (attempt = 0; attempt < 15; attempt++) {
		ret = fts5_read(ts, FTS_READ_DEVICE_ID, id, sizeof(id));
		if (!ret)
			break;
		msleep(20);
	}
	if (ret)
		return dev_err_probe(&ts->client->dev, ret, "no response\n");

	if (id[2] != FTS_ID0 || id[3] != FTS_ID1)
		return dev_err_probe(&ts->client->dev, -ENODEV,
				     "unexpected chip id %*ph\n", 5, id);

	if (is_probe)
		dev_info(&ts->client->dev, "found %c%c %02x %02x rev %02x\n",
			 id[0], id[1], id[2], id[3], id[4]);

	ret = fts5_system_reset(ts);
	if (ret)
		dev_warn(&ts->client->dev,
			 "system reset not confirmed (%d), continuing\n", ret);

	fts5_write(ts, &clear_events, 1);
	fts5_write(ts, touchtype, sizeof(touchtype));
	fts5_write(ts, int_on, sizeof(int_on));
	msleep(10);
	fts5_write(ts, scan_on, sizeof(scan_on));
	msleep(50);

	return 0;
}

static void fts5_release_all_fingers(struct fts5_data *ts)
{
	int i;

	for (i = 0; i < FTS_FINGER_MAX; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void fts5_power_down(struct fts5_data *ts)
{
	static const u8 scan_off[] = { 0xa0, 0x00, 0x00 };
	static const u8 int_off[] = { 0xa4, 0x01, 0x00 };

	if (!ts->powered)
		return;

	disable_irq(ts->client->irq);

	fts5_write(ts, scan_off, sizeof(scan_off));
	fts5_write(ts, int_off, sizeof(int_off));

	fts5_release_all_fingers(ts);
	if (ts->low_power) {
		disable_irq_wake(ts->client->irq);
		ts->low_power = false;
	}

	regulator_bulk_disable(ARRAY_SIZE(ts->supplies), ts->supplies);
	ts->powered = false;
}

static int fts5_power_up(struct fts5_data *ts)
{
	int ret;

	if (ts->powered)
		return 0;

	ret = regulator_bulk_enable(ARRAY_SIZE(ts->supplies), ts->supplies);
	if (ret)
		return ret;

	msleep(30);

	ret = fts5_hw_init(ts, false);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(ts->supplies), ts->supplies);
		dev_err(&ts->client->dev, "failed to reinit touchscreen: %d\n",
			ret);
		return ret;
	}

	ts->powered = true;
	ts->prox_mode = FTS_EAR_DETECT_OFF;
	ts->lp_features = 0;
	enable_irq(ts->client->irq);
	return 0;
}

/*
 * Switch the ear detection, and the low power mode in which the controller
 * only does that and looks for gestures. Ear detection is less sensitive in
 * low power mode, as Samsung does.
 */
static int fts5_set_mode(struct fts5_data *ts, bool low_power)
{
	u8 opmode[] = { FTS_CMD_SET_OPMODE,
		low_power ? FTS_OPMODE_LOWPOWER : FTS_OPMODE_NORMAL };
	u8 ear_detect[] = { FTS_CMD_SET_EAR_DETECT, FTS_EAR_DETECT_OFF };
	u8 lp_features = 0;
	int ret = 0;

	if (ts->prox_enabled)
		ear_detect[1] = low_power ? FTS_EAR_DETECT_LOW :
					    FTS_EAR_DETECT_HIGH;

	/* The gestures matter in low power mode only. */
	if (!low_power) {
		lp_features = ts->lp_features;
	} else {
		if (ts->double_tap)
			lp_features |= FTS_LP_DOUBLE_TAP;
		if (ts->fp_enabled)
			lp_features |= FTS_LP_FINGERPRINT;
	}

	if (ear_detect[1] == ts->prox_mode && low_power == ts->low_power &&
	    lp_features == ts->lp_features)
		return 0;

	disable_irq(ts->client->irq);

	if (low_power != ts->low_power) {
		ret = fts5_write(ts, opmode, sizeof(opmode));
		msleep(20);
	}
	if (!ret && ear_detect[1] != ts->prox_mode)
		ret = fts5_write(ts, ear_detect, sizeof(ear_detect));
	if (!ret && lp_features != ts->lp_features)
		ret = fts5_write_lp_features(ts, lp_features);
	if (ret) {
		dev_err(&ts->client->dev, "failed to change the mode: %d\n",
			ret);
		goto out;
	}

	ts->prox_mode = ear_detect[1];
	ts->lp_features = lp_features;
	if (low_power != ts->low_power) {
		ts->low_power = low_power;
		ts->fp_down = false;
		if (low_power) {
			fts5_release_all_fingers(ts);
			enable_irq_wake(ts->client->irq);
		} else {
			disable_irq_wake(ts->client->irq);
		}
	}

out:
	enable_irq(ts->client->irq);
	return ret;
}

/*
 * The controller is needed for touch input while the panel is on, for gestures
 * while it is off, and for the proximity detection at any time. Called with
 * pm_lock held.
 */
static int fts5_update_power(struct fts5_data *ts)
{
	int ret;

	if (ts->panel_off && !ts->prox_enabled && !ts->double_tap &&
	    !ts->fp_enabled) {
		fts5_power_down(ts);
		return 0;
	}

	ret = fts5_power_up(ts);
	if (ret)
		return ret;

	ret = fts5_set_mode(ts, ts->panel_off);
	if (!ret)
		return 0;

	/* Start over with a controller that does not listen. */
	fts5_power_down(ts);
	return fts5_power_up(ts) ?: fts5_set_mode(ts, ts->panel_off);
}

static int fts5_set_panel_off(struct fts5_data *ts, bool panel_off)
{
	guard(mutex)(&ts->pm_lock);
	ts->panel_off = panel_off;
	return fts5_update_power(ts);
}

static void fts5_resume_work(struct work_struct *work)
{
	struct fts5_data *ts = container_of(work, struct fts5_data, resume_work);

	fts5_set_panel_off(ts, false);
}

static int fts5_panel_prepared(struct drm_panel_follower *follower)
{
	struct fts5_data *ts = container_of(follower, struct fts5_data,
					    panel_follower);

	schedule_work(&ts->resume_work);
	return 0;
}

static int fts5_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct fts5_data *ts = container_of(follower, struct fts5_data,
					    panel_follower);

	cancel_work_sync(&ts->resume_work);
	fts5_set_panel_off(ts, true);

	return 0;
}

static const struct drm_panel_follower_funcs fts5_panel_follower_funcs = {
	.panel_prepared = fts5_panel_prepared,
	.panel_unpreparing = fts5_panel_unpreparing,
};

static int fts5_suspend(struct device *dev)
{
	struct fts5_data *ts = dev_get_drvdata(dev);

	if (!ts->following_panel) {
		cancel_work_sync(&ts->resume_work);
		fts5_set_panel_off(ts, true);
	}

	/* The interrupt can wake the system, but the bus is not up by then. */
	guard(mutex)(&ts->pm_lock);
	if (ts->low_power) {
		disable_irq(ts->client->irq);
		ts->irq_suspended = true;
	}

	return 0;
}

static int fts5_resume(struct device *dev)
{
	struct fts5_data *ts = dev_get_drvdata(dev);

	scoped_guard(mutex, &ts->pm_lock) {
		if (ts->irq_suspended) {
			ts->irq_suspended = false;
			enable_irq(ts->client->irq);
		}
	}

	if (ts->following_panel)
		return 0;

	return fts5_set_panel_off(ts, false);
}

static DEFINE_SIMPLE_DEV_PM_OPS(fts5_pm_ops, fts5_suspend, fts5_resume);

static const struct iio_event_spec fts5_prox_event = {
	.type = IIO_EV_TYPE_THRESH,
	.dir = IIO_EV_DIR_EITHER,
	.mask_separate = BIT(IIO_EV_INFO_ENABLE),
};

static const struct iio_chan_spec fts5_prox_channel = {
	.type = IIO_PROXIMITY,
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	.event_spec = &fts5_prox_event,
	.num_event_specs = 1,
};

static struct fts5_data *fts5_from_iio_dev(struct iio_dev *iio_dev)
{
	return *(struct fts5_data **)iio_priv(iio_dev);
}

/* 1 for near, 0 for far. There is no value while the detection is off. */
static int fts5_prox_read_raw(struct iio_dev *prox_dev,
			      const struct iio_chan_spec *chan,
			      int *val, int *val2, long mask)
{
	struct fts5_data *ts = fts5_from_iio_dev(prox_dev);

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	guard(mutex)(&ts->pm_lock);
	if (!ts->prox_enabled)
		return -ENODATA;

	*val = ts->prox_near;
	return IIO_VAL_INT;
}

static int fts5_prox_read_event_config(struct iio_dev *prox_dev,
				       const struct iio_chan_spec *chan,
				       enum iio_event_type type,
				       enum iio_event_direction dir)
{
	return fts5_from_iio_dev(prox_dev)->prox_enabled;
}

static int fts5_set_prox_enabled(struct fts5_data *ts, bool enabled)
{
	int ret;

	guard(mutex)(&ts->pm_lock);
	if (enabled == ts->prox_enabled)
		return 0;

	ts->prox_near = false;
	ts->prox_enabled = enabled;
	ret = fts5_update_power(ts);
	if (ret && enabled) {
		ts->prox_enabled = false;
		fts5_update_power(ts);
	}

	return ret;
}

static int fts5_prox_write_event_config(struct iio_dev *prox_dev,
					const struct iio_chan_spec *chan,
					enum iio_event_type type,
					enum iio_event_direction dir,
					bool state)
{
	return fts5_set_prox_enabled(fts5_from_iio_dev(prox_dev), state);
}

static const struct iio_info fts5_prox_info = {
	.read_raw = fts5_prox_read_raw,
	.read_event_config = fts5_prox_read_event_config,
	.write_event_config = fts5_prox_write_event_config,
};

static void fts5_prox_disable(void *data)
{
	fts5_set_prox_enabled(data, false);
}

/*
 * The phone has no proximity sensor. The touch controller looks for an ear
 * instead.
 */
static int fts5_init_proximity(struct fts5_data *ts)
{
	struct device *dev = &ts->client->dev;
	struct iio_dev *prox_dev;
	int ret;

	prox_dev = devm_iio_device_alloc(dev, sizeof(ts));
	if (!prox_dev)
		return -ENOMEM;

	*(struct fts5_data **)iio_priv(prox_dev) = ts;
	ts->prox_dev = prox_dev;

	prox_dev->name = "fts5cu56a";
	prox_dev->info = &fts5_prox_info;
	prox_dev->channels = &fts5_prox_channel;
	prox_dev->num_channels = 1;
	prox_dev->modes = INDIO_DIRECT_MODE;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	/* Runs after the IIO device is gone. */
	ret = devm_add_action(dev, fts5_prox_disable, ts);
	if (ret)
		return ret;

	return devm_iio_device_register(dev, prox_dev);
}

/* 1 while a finger is on the reader. Only detected while the panel is off. */
static int fts5_fp_read_raw(struct iio_dev *fp_dev,
			    const struct iio_chan_spec *chan,
			    int *val, int *val2, long mask)
{
	struct fts5_data *ts = fts5_from_iio_dev(fp_dev);

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	guard(mutex)(&ts->pm_lock);
	if (!ts->fp_enabled)
		return -ENODATA;

	*val = ts->fp_down;
	return IIO_VAL_INT;
}

static int fts5_fp_read_event_config(struct iio_dev *fp_dev,
				     const struct iio_chan_spec *chan,
				     enum iio_event_type type,
				     enum iio_event_direction dir)
{
	return fts5_from_iio_dev(fp_dev)->fp_enabled;
}

static int fts5_set_fp_enabled(struct fts5_data *ts, bool enabled)
{
	int ret;

	guard(mutex)(&ts->pm_lock);
	if (enabled == ts->fp_enabled)
		return 0;

	ts->fp_down = false;
	ts->fp_enabled = enabled;
	ret = fts5_update_power(ts);
	if (ret && enabled) {
		ts->fp_enabled = false;
		fts5_update_power(ts);
	}

	return ret;
}

static int fts5_fp_write_event_config(struct iio_dev *fp_dev,
				      const struct iio_chan_spec *chan,
				      enum iio_event_type type,
				      enum iio_event_direction dir,
				      bool state)
{
	return fts5_set_fp_enabled(fts5_from_iio_dev(fp_dev), state);
}

static const struct iio_info fts5_fp_info = {
	.read_raw = fts5_fp_read_raw,
	.read_event_config = fts5_fp_read_event_config,
	.write_event_config = fts5_fp_write_event_config,
};

static void fts5_fp_disable(void *data)
{
	fts5_set_fp_enabled(data, false);
}

/*
 * The fingerprint reader below the panel cannot see a finger by itself while
 * the panel is off. The touch controller can, when it knows where the reader
 * is.
 */
static int fts5_init_fingerprint(struct fts5_data *ts)
{
	struct device *dev = &ts->client->dev;
	struct iio_dev *fp_dev;
	u32 area[4];
	int ret;

	if (!device_property_present(dev, "samsung,fingerprint-area"))
		return 0;

	ret = device_property_read_u32_array(dev, "samsung,fingerprint-area",
					     area, ARRAY_SIZE(area));
	if (ret)
		return ret;

	ts->fp_area[0] = area[0];
	ts->fp_area[1] = area[1];
	ts->fp_area[2] = area[0] + area[2];
	ts->fp_area[3] = area[1] + area[3];

	fp_dev = devm_iio_device_alloc(dev, sizeof(ts));
	if (!fp_dev)
		return -ENOMEM;

	*(struct fts5_data **)iio_priv(fp_dev) = ts;
	ts->fp_dev = fp_dev;

	fp_dev->name = "fts5cu56a";
	fp_dev->label = "proximity-fingerprint";
	fp_dev->info = &fts5_fp_info;
	fp_dev->channels = &fts5_prox_channel;
	fp_dev->num_channels = 1;
	fp_dev->modes = INDIO_DIRECT_MODE;

	/* Runs after the IIO device is gone. */
	ret = devm_add_action(dev, fts5_fp_disable, ts);
	if (ret)
		return ret;

	return devm_iio_device_register(dev, fp_dev);
}

static ssize_t double_tap_wakeup_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct fts5_data *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", ts->double_tap);
}

static ssize_t double_tap_wakeup_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct fts5_data *ts = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&ts->pm_lock);
	if (enable == ts->double_tap)
		return count;

	ts->double_tap = enable;
	ret = fts5_update_power(ts);
	if (ret && enable) {
		ts->double_tap = false;
		fts5_update_power(ts);
	}

	return ret ?: count;
}
static DEVICE_ATTR_RW(double_tap_wakeup);

static struct attribute *fts5_attrs[] = {
	&dev_attr_double_tap_wakeup.attr,
	NULL
};
ATTRIBUTE_GROUPS(fts5);

/*
 * devres turns the detection of an ear and of a finger on the reader off,
 * after their IIO devices are gone.
 */
static void fts5_shutdown(struct fts5_data *ts)
{
	if (ts->following_panel)
		drm_panel_remove_follower(&ts->panel_follower);

	cancel_work_sync(&ts->resume_work);

	guard(mutex)(&ts->pm_lock);
	ts->panel_off = true;
	ts->double_tap = false;
	fts5_power_down(ts);
}

static int fts5_probe(struct i2c_client *client)
{
	struct fts5_data *ts;
	int ret;

	ts = devm_kzalloc(&client->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	mutex_init(&ts->pm_lock);
	INIT_WORK(&ts->resume_work, fts5_resume_work);

	ts->supplies[0].supply = "avdd";
	ts->supplies[1].supply = "vdd";
	ret = devm_regulator_bulk_get(&client->dev, ARRAY_SIZE(ts->supplies),
				      ts->supplies);
	if (ret)
		return ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ts->supplies), ts->supplies);
	if (ret)
		return ret;

	msleep(30);

	ret = fts5_hw_init(ts, true);
	if (ret)
		goto err_disable;

	ts->input = devm_input_allocate_device(&client->dev);
	if (!ts->input) {
		ret = -ENOMEM;
		goto err_disable;
	}

	ts->input->name = "FTS5CU56A Touchscreen";
	ts->input->id.bustype = BUS_I2C;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0,
			     FTS_MAX_COORD, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0,
			     FTS_MAX_COORD, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 63, 0, 0);

	input_set_capability(ts->input, EV_KEY, KEY_WAKEUP);

	touchscreen_parse_properties(ts->input, true, &ts->prop);

	ret = input_mt_init_slots(ts->input, FTS_FINGER_MAX,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		goto err_disable;

	ret = input_register_device(ts->input);
	if (ret)
		goto err_disable;

	ret = devm_request_threaded_irq(&client->dev, client->irq, NULL,
					fts5_irq_handler,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"fts5cu56a", ts);
	if (ret)
		goto err_disable;

	ts->powered = true;
	enable_irq(client->irq);
	i2c_set_clientdata(client, ts);

	if (drm_is_panel_follower(&client->dev)) {
		ts->panel_follower.funcs = &fts5_panel_follower_funcs;
		ret = drm_panel_add_follower(&client->dev,
					     &ts->panel_follower);
		if (ret) {
			disable_irq(client->irq);
			ts->powered = false;
			goto err_disable;
		}
		ts->following_panel = true;
	}

	ret = fts5_init_proximity(ts);
	if (ret) {
		fts5_shutdown(ts);
		return dev_err_probe(&client->dev, ret,
				     "failed to register the proximity sensor\n");
	}

	ret = fts5_init_fingerprint(ts);
	if (ret) {
		fts5_shutdown(ts);
		return dev_err_probe(&client->dev, ret,
				     "failed to set up the fingerprint area\n");
	}

	return 0;

err_disable:
	regulator_bulk_disable(ARRAY_SIZE(ts->supplies), ts->supplies);
	return ret;
}

static void fts5_remove(struct i2c_client *client)
{
	fts5_shutdown(i2c_get_clientdata(client));
}

static const struct of_device_id fts5_of_match[] = {
	{ .compatible = "samsung,fts5cu56a" },
	{ }
};
MODULE_DEVICE_TABLE(of, fts5_of_match);

static const struct i2c_device_id fts5_id[] = {
	{ "fts5cu56a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, fts5_id);

static struct i2c_driver fts5_driver = {
	.driver = {
		.name = "fts5cu56a",
		.of_match_table = fts5_of_match,
		.pm = pm_sleep_ptr(&fts5_pm_ops),
		.dev_groups = fts5_groups,
	},
	.probe = fts5_probe,
	.remove = fts5_remove,
	.id_table = fts5_id,
};
module_i2c_driver(fts5_driver);

MODULE_DESCRIPTION("STM FTS5CU56A (Samsung TSP) touchscreen driver");
MODULE_LICENSE("GPL");
