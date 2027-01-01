// SPDX-License-Identifier: GPL-2.0-only

#include <drm/drm_panel.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

/* Register Map */

#define ZINITIX_SWRESET_CMD			0x0000
#define ZINITIX_WAKEUP_CMD			0x0001

#define ZINITIX_IDLE_CMD			0x0004
#define ZINITIX_SLEEP_CMD			0x0005

#define ZINITIX_CLEAR_INT_STATUS_CMD		0x0003
#define ZINITIX_CALIBRATE_CMD			0x0006
#define ZINITIX_SAVE_STATUS_CMD			0x0007
#define ZINITIX_SAVE_CALIBRATION_CMD		0x0008
#define ZINITIX_RECALL_FACTORY_CMD		0x000f

#define ZINITIX_THRESHOLD			0x0020

/* Hover level of the ear detection, ZT generation only */
#define ZINITIX_PROXIMITY_DETECT		0x0024

#define ZINITIX_LARGE_PALM_REJECT_AREA_TH	0x003F

#define ZINITIX_DEBUG_REG			0x0115 /* 0~7 */

#define ZINITIX_TOUCH_MODE			0x0010

#define ZINITIX_CHIP_REVISION			0x0011
#define ZINITIX_CHIP_BTX0X_MASK			0xF0F0
#define ZINITIX_CHIP_BT4X2			0x4020
#define ZINITIX_CHIP_BT4X3			0x4030
#define ZINITIX_CHIP_BT4X4			0x4040

#define ZINITIX_FIRMWARE_VERSION		0x0012

#define ZINITIX_USB_DETECT			0x116
/* What the ZT generation calls the same register, a set of mode bits */
#define ZINITIX_OPTIONAL_SETTING		0x0116
#define ZINITIX_OPTIONAL_EAR_DETECT		BIT(6)	/* self capacitance */
#define ZINITIX_OPTIONAL_EAR_DETECT_MUTUAL	BIT(7)	/* mutual capacitance */

#define ZINITIX_MINOR_FW_VERSION		0x0121

#define ZINITIX_VENDOR_ID			0x001C
#define ZINITIX_HW_ID				0x0014

#define ZINITIX_DATA_VERSION_REG		0x0013
#define ZINITIX_SUPPORTED_FINGER_NUM		0x0015
#define ZINITIX_EEPROM_INFO			0x0018
#define ZINITIX_INITIAL_TOUCH_MODE		0x0019

#define ZINITIX_TOTAL_NUMBER_OF_X		0x0060
#define ZINITIX_TOTAL_NUMBER_OF_Y		0x0061

#define ZINITIX_DELAY_RAW_FOR_HOST		0x007f

#define ZINITIX_BUTTON_SUPPORTED_NUM		0x00B0
#define ZINITIX_BUTTON_SENSITIVITY		0x00B2
#define ZINITIX_DUMMY_BUTTON_SENSITIVITY	0X00C8

#define ZINITIX_X_RESOLUTION			0x00C0
#define ZINITIX_Y_RESOLUTION			0x00C1

#define ZINITIX_BT4X2_ICON_STATUS_REG		0x009A
#define ZINITIX_BT4X3_ICON_STATUS_REG		0x00A0
#define ZINITIX_BT4X4_ICON_STATUS_REG		0x00A0
#define ZINITIX_BT5XX_ICON_STATUS_REG		0x00AA

#define ZINITIX_AFE_FREQUENCY			0x0100
#define ZINITIX_DND_N_COUNT			0x0122
#define ZINITIX_DND_U_COUNT			0x0135

#define ZINITIX_RAWDATA_REG			0x0200

#define ZINITIX_EEPROM_INFO_REG			0x0018

#define ZINITIX_INT_ENABLE_FLAG			0x00f0
#define ZINITIX_PERIODICAL_INTERRUPT_INTERVAL	0x00f1

#define ZINITIX_BTN_WIDTH			0x016d

#define ZINITIX_CHECKSUM_RESULT			0x012c

#define ZINITIX_INIT_FLASH			0x01d0
#define ZINITIX_WRITE_FLASH			0x01d1
#define ZINITIX_READ_FLASH			0x01d2

/*
 * Settings of the gesture detection in low power mode, ZT generation only.
 * They are in a memory of their own, behind one register.
 */
#define ZINITIX_SPONGE_WRITE			0xa403
#define ZINITIX_SPONGE_SYNC_CMD			0xa404
#define ZINITIX_SPONGE_LP_FEATURES		0x0000
#define ZINITIX_LP_FINGERPRINT			BIT(4)
#define ZINITIX_LP_DOUBLE_TAP			BIT(5)
#define ZINITIX_SPONGE_FINGERPRINT_MODE		0x0014
#define ZINITIX_FINGERPRINT_FAST		BIT(0)
#define ZINITIX_SPONGE_FINGERPRINT_AREA		0x004b

#define ZINITIX_INTERNAL_FLAG_02		0x011e
#define ZINITIX_INTERNAL_FLAG_03		0x011f

#define ZINITIX_I2C_CHECKSUM_WCNT		0x016a
#define ZINITIX_I2C_CHECKSUM_RESULT		0x016c

/* Interrupt & status register flags */

#define BIT_PT_CNT_CHANGE			BIT(0)
#define BIT_DOWN				BIT(1)
#define BIT_MOVE				BIT(2)
#define BIT_UP					BIT(3)
#define BIT_PALM				BIT(4)
#define BIT_PALM_REJECT				BIT(5)
#define BIT_RESERVED_0				BIT(6)
#define BIT_RESERVED_1				BIT(7)
#define BIT_WEIGHT_CHANGE			BIT(8)
#define BIT_PT_NO_CHANGE			BIT(9)
#define BIT_REJECT				BIT(10)
#define BIT_PT_EXIST				BIT(11)
#define BIT_PROXIMITY				BIT(12)
#define BIT_ERROR				BIT(13)
#define BIT_DEBUG				BIT(14)
#define BIT_ICON_EVENT				BIT(15)

#define SUB_BIT_EXIST				BIT(0)
#define SUB_BIT_DOWN				BIT(1)
#define SUB_BIT_MOVE				BIT(2)
#define SUB_BIT_UP				BIT(3)
#define SUB_BIT_UPDATE				BIT(4)
#define SUB_BIT_WAIT				BIT(5)

#define DEFAULT_TOUCH_POINT_MODE		2
#define MAX_SUPPORTED_FINGER_NUM		5
#define MAX_SUPPORTED_BUTTON_NUM		8

#define CHIP_ON_DELAY				15 // ms
#define FIRMWARE_ON_DELAY			40 // ms

/* Fields of a ZT-generation event (struct zinitix_zt_event) */
#define ZINITIX_ZT_EVENT_ID			GENMASK(1, 0)
#define ZINITIX_ZT_EVENT_TID			GENMASK(5, 2)
#define ZINITIX_ZT_EVENT_STATUS			GENMASK(7, 6)
#define ZINITIX_ZT_XY_LO_Y			GENMASK(3, 0)
#define ZINITIX_ZT_XY_LO_X			GENMASK(7, 4)
#define ZINITIX_ZT_EVENTS_LEFT			GENMASK(3, 0)
#define ZINITIX_ZT_TYPE_HI			GENMASK(7, 6)	/* in strength */
#define ZINITIX_ZT_TYPE_LO			GENMASK(7, 6)	/* in left */

/* ZINITIX_ZT_EVENT_ID values */
#define ZINITIX_ZT_EID_COORD			0
#define ZINITIX_ZT_EID_GESTURE			2

/* ZINITIX_ZT_EVENT_TID value of a gesture, and its kind in the next byte */
#define ZINITIX_ZT_GESTURE_DOUBLE_TAP		1
#define ZINITIX_ZT_DOUBLE_TAP_WAKEUP		1
#define ZINITIX_ZT_GESTURE_FINGERPRINT		3
#define ZINITIX_ZT_FINGERPRINT_LONG_PRESS	0
#define ZINITIX_ZT_FINGERPRINT_PRESS		1

/* ZINITIX_ZT_EVENT_STATUS values */
#define ZINITIX_ZT_TOUCH_NONE			0
#define ZINITIX_ZT_TOUCH_PRESS			1
#define ZINITIX_ZT_TOUCH_MOVE			2
#define ZINITIX_ZT_TOUCH_RELEASE		3

/* Touch type, ZINITIX_ZT_TYPE_HI << 2 | ZINITIX_ZT_TYPE_LO */
#define ZINITIX_ZT_TYPE_PROXIMITY		7

/* ZINITIX_PROXIMITY_DETECT values that mean nothing is near */
#define ZINITIX_ZT_PROXIMITY_NONE		0
#define ZINITIX_ZT_PROXIMITY_FAR		5

/* Time for user space to take over a proximity event or a gesture */
#define ZINITIX_WAKEUP_MS			500

#define ZINITIX_ZT_MAX_FINGER_NUM		10

/*
 * Differences between the BT4xx/BT5xx generation and the newer ZT generation.
 * The configuration register map is shared, but the vendor commands live at
 * different addresses, the touch points are read from a different register,
 * "point mode" is numbered differently, and the coordinate event layout is
 * not the same at all (see struct zinitix_zt_event).
 */
struct zinitix_chip_data {
	u16 vcmd_enable;
	u16 vcmd_intn_clr;
	u16 vcmd_nvm_init;
	u16 vcmd_nvm_prog_start;
	u16 point_status_reg;
	u16 point_mode;
	u8 max_fingers;
	u8 read_delay_us;
	bool zt_events;
};

static const struct zinitix_chip_data zinitix_btxxx_data = {
	.vcmd_enable		= 0xc000,
	.vcmd_intn_clr		= 0xc004,
	.vcmd_nvm_init		= 0xc002,
	.vcmd_nvm_prog_start	= 0xc001,
	.point_status_reg	= 0x0080,
	.point_mode		= DEFAULT_TOUCH_POINT_MODE,
	.max_fingers		= MAX_SUPPORTED_FINGER_NUM,
};

/*
 * Zinitix ZT7650, as fitted to (some) Samsung Galaxy S20 FE (r8q) units.
 * Register addresses and timings are taken from Samsung's downstream driver
 * (drivers/input/touchscreen/zinitix/zt7650/zinitix_ts.c).
 */
static const struct zinitix_chip_data zinitix_zt7650_data = {
	.vcmd_enable		= 0x10f0,
	.vcmd_intn_clr		= 0x14f0,
	.vcmd_nvm_init		= 0x12f0,
	.vcmd_nvm_prog_start	= 0x11f0,
	.point_status_reg	= 0x0200,
	.point_mode		= 0,
	.max_fingers		= ZINITIX_ZT_MAX_FINGER_NUM,
	.read_delay_us		= 50,
	.zt_events		= true,
};

#ifdef CONFIG_OF
static const struct of_device_id zinitix_of_match[] = {
	{ .compatible = "zinitix,bt402", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt403", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt404", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt412", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt413", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt431", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt432", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt531", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt532", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt538", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt541", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt548", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,bt554", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,at100", .data = &zinitix_btxxx_data },
	{ .compatible = "zinitix,zt7650", .data = &zinitix_zt7650_data },
	{ }
};
MODULE_DEVICE_TABLE(of, zinitix_of_match);
#endif

struct point_coord {
	__le16	x;
	__le16	y;
	u8	width;
	u8	sub_status;
	// currently unused, but needed as padding:
	u8	minor_width;
	u8	angle;
};

struct touch_event {
	__le16	status;
	u8	finger_mask;
	u8	time_stamp;
	struct point_coord point_coord[MAX_SUPPORTED_FINGER_NUM];
};

/*
 * The ZT generation reports one 16-byte event per contact instead of a single
 * packet holding every finger, and packs x and y as 12-bit values across three
 * bytes. The first event of a burst says how many events follow it.
 */
struct zinitix_zt_event {
	u8	status;		/* event id, touch id, touch status */
	u8	x_hi;
	u8	y_hi;
	u8	xy_lo;		/* low nibbles of x and y */
	u8	major;
	u8	minor;
	u8	strength;	/* z value + high bits of the touch type */
	u8	left;		/* events left in this burst + low bits of it */
	u8	noise;
	u8	max_sensitivity;
	u8	area;
	u8	reserved[5];
};
static_assert(sizeof(struct zinitix_zt_event) == 16);

struct bt541_ts_data {
	struct i2c_client *client;
	struct input_dev *input_dev;
	struct touchscreen_properties prop;
	struct regulator_bulk_data supplies[2];
	u32 zinitix_mode;
	u32 keycodes[MAX_SUPPORTED_BUTTON_NUM];
	int num_keycodes;
	bool have_versioninfo;
	u16 chip_revision;
	u16 firmware_version;
	u16 regdata_version;
	u16 icon_status_reg;
	const struct zinitix_chip_data *chip;
	struct work_struct resume_work;
	struct drm_panel_follower panel_follower;
	bool following_panel;
	bool panel_off;
	bool opened;
	bool powered;

	/* Proximity detection, ZT generation only */
	struct iio_dev *prox_dev;
	u16 prox_mode;
	bool prox_enabled;
	bool prox_near;
	bool low_power;
	bool irq_suspended;

	/* Gestures while the panel is off, ZT generation only */
	bool double_tap;
	u16 lp_features;

	/* Finger on the fingerprint reader below the panel */
	struct iio_dev *fp_dev;
	u16 fp_area[4];		/* left, top, right, bottom */
	bool fp_enabled;
	bool fp_down;
};

static int zinitix_read_data(struct bt541_ts_data *bt541,
			     u16 reg, void *values, size_t length)
{
	struct i2c_client *client = bt541->client;
	__le16 reg_le = cpu_to_le16(reg);
	int ret;

	/* A single i2c_transfer() transaction does not work here. */
	ret = i2c_master_send(client, (u8 *)&reg_le, sizeof(reg_le));
	if (ret != sizeof(reg_le))
		return ret < 0 ? ret : -EIO;

	/* The ZT generation wants a gap before the data phase. */
	if (bt541->chip->read_delay_us)
		udelay(bt541->chip->read_delay_us);

	ret = i2c_master_recv(client, (u8 *)values, length);
	if (ret != length)
		return ret < 0 ? ret : -EIO;

	return 0;
}

static int zinitix_write_u16(struct i2c_client *client, u16 reg, u16 value)
{
	__le16 packet[2] = {cpu_to_le16(reg), cpu_to_le16(value)};
	int ret;

	ret = i2c_master_send(client, (u8 *)packet, sizeof(packet));
	if (ret != sizeof(packet))
		return ret < 0 ? ret : -EIO;

	return 0;
}

static int zinitix_write_cmd(struct i2c_client *client, u16 reg)
{
	__le16 reg_le = cpu_to_le16(reg);
	int ret;

	ret = i2c_master_send(client, (u8 *)&reg_le, sizeof(reg_le));
	if (ret != sizeof(reg_le))
		return ret < 0 ? ret : -EIO;

	return 0;
}

static int zinitix_write_sponge(struct i2c_client *client, u16 offset,
				const u16 *values, unsigned int count)
{
	__le16 packet[7];
	unsigned int i;
	int ret, len;

	if (WARN_ON(count > ARRAY_SIZE(packet) - 3))
		return -EINVAL;

	packet[0] = cpu_to_le16(ZINITIX_SPONGE_WRITE);
	packet[1] = cpu_to_le16(offset);
	packet[2] = cpu_to_le16(count * sizeof(*values));
	for (i = 0; i < count; i++)
		packet[3 + i] = cpu_to_le16(values[i]);

	len = (3 + count) * sizeof(*packet);
	ret = i2c_master_send(client, (u8 *)packet, len);
	if (ret != len)
		return ret < 0 ? ret : -EIO;

	return zinitix_write_cmd(client, ZINITIX_SPONGE_SYNC_CMD);
}

static int zinitix_write_lp_features(struct bt541_ts_data *bt541, u16 features)
{
	static const u16 fp_mode = ZINITIX_FINGERPRINT_FAST;
	struct i2c_client *client = bt541->client;
	int error;

	if (features & ZINITIX_LP_FINGERPRINT) {
		error = zinitix_write_sponge(client,
					     ZINITIX_SPONGE_FINGERPRINT_MODE,
					     &fp_mode, 1);
		if (error)
			return error;

		error = zinitix_write_sponge(client,
					     ZINITIX_SPONGE_FINGERPRINT_AREA,
					     bt541->fp_area,
					     ARRAY_SIZE(bt541->fp_area));
		if (error)
			return error;
	}

	return zinitix_write_sponge(client, ZINITIX_SPONGE_LP_FEATURES,
				    &features, 1);
}

static u16 zinitix_get_u16_reg(struct bt541_ts_data *bt541, u16 vreg)
{
	int error;
	__le16 val;

	error = zinitix_read_data(bt541, vreg, (void *)&val, 2);
	if (error)
		return U8_MAX;

	return le16_to_cpu(val);
}

static int zinitix_init_touch(struct bt541_ts_data *bt541)
{
	const struct zinitix_chip_data *chip = bt541->chip;
	struct i2c_client *client = bt541->client;
	int i;
	int error;
	u16 int_flags;

	error = zinitix_write_cmd(client, ZINITIX_SWRESET_CMD);
	if (error) {
		dev_err(&client->dev, "Failed to write reset command\n");
		return error;
	}

	/*
	 * Read and cache the chip revision and firmware version the first time
	 * we get here.
	 */
	if (!bt541->have_versioninfo) {
		bt541->chip_revision = zinitix_get_u16_reg(bt541,
						ZINITIX_CHIP_REVISION);
		bt541->firmware_version = zinitix_get_u16_reg(bt541,
						ZINITIX_FIRMWARE_VERSION);
		bt541->regdata_version = zinitix_get_u16_reg(bt541,
						ZINITIX_DATA_VERSION_REG);
		bt541->have_versioninfo = true;

		dev_dbg(&client->dev,
			"chip revision %04x firmware version %04x regdata version %04x\n",
			bt541->chip_revision, bt541->firmware_version,
			bt541->regdata_version);

		/*
		 * Determine the "icon" status register which varies by the
		 * chip.
		 */
		switch (bt541->chip_revision & ZINITIX_CHIP_BTX0X_MASK) {
		case ZINITIX_CHIP_BT4X2:
			bt541->icon_status_reg = ZINITIX_BT4X2_ICON_STATUS_REG;
			break;

		case ZINITIX_CHIP_BT4X3:
			bt541->icon_status_reg = ZINITIX_BT4X3_ICON_STATUS_REG;
			break;

		case ZINITIX_CHIP_BT4X4:
			bt541->icon_status_reg = ZINITIX_BT4X4_ICON_STATUS_REG;
			break;

		default:
			bt541->icon_status_reg = ZINITIX_BT5XX_ICON_STATUS_REG;
			break;
		}
	}

	/*
	 * The ZT generation only wants the reset and the touch mode: Samsung's
	 * downstream driver programs none of the registers below, the
	 * controller comes out of reset with its interrupt already enabled and
	 * with the panel resolution baked into its firmware.
	 */
	if (!chip->zt_events) {
		error = zinitix_write_u16(client, ZINITIX_INT_ENABLE_FLAG, 0x0);
		if (error) {
			dev_err(&client->dev,
				"Failed to reset interrupt enable flag\n");
			return error;
		}

		/* initialize */
		error = zinitix_write_u16(client, ZINITIX_X_RESOLUTION,
					  bt541->prop.max_x);
		if (error)
			return error;

		error = zinitix_write_u16(client, ZINITIX_Y_RESOLUTION,
					  bt541->prop.max_y);
		if (error)
			return error;

		error = zinitix_write_u16(client, ZINITIX_SUPPORTED_FINGER_NUM,
					  chip->max_fingers);
		if (error)
			return error;

		error = zinitix_write_u16(client, ZINITIX_BUTTON_SUPPORTED_NUM,
					  bt541->num_keycodes);
		if (error)
			return error;

		error = zinitix_write_u16(client, ZINITIX_INITIAL_TOUCH_MODE,
					  bt541->zinitix_mode);
		if (error)
			return error;
	}

	error = zinitix_write_u16(client, ZINITIX_TOUCH_MODE,
				  bt541->zinitix_mode);
	if (error)
		return error;

	/*
	 * Enable the touch event interrupts. Samsung's downstream ZT driver
	 * never writes this register in its normal path -- it trusts the
	 * controller's NVM defaults -- but nothing guarantees those, and a
	 * chip that comes up with its interrupt masked simply never reports
	 * anything.
	 */
	int_flags = BIT_PT_CNT_CHANGE | BIT_DOWN | BIT_MOVE | BIT_UP;
	if (bt541->num_keycodes)
		int_flags |= BIT_ICON_EVENT;
	/* Only raised while the ear detection is on. */
	if (chip->zt_events)
		int_flags |= BIT_PROXIMITY;

	error = zinitix_write_u16(client, ZINITIX_INT_ENABLE_FLAG, int_flags);
	if (error)
		return error;

	/* clear queue */
	for (i = 0; i < 10; i++) {
		zinitix_write_cmd(client, ZINITIX_CLEAR_INT_STATUS_CMD);
		udelay(10);
	}

	return 0;
}

static int zinitix_init_regulators(struct bt541_ts_data *bt541)
{
	struct device *dev = &bt541->client->dev;
	int error;

	/*
	 * Some older device trees have erroneous names for the regulators,
	 * so check if "vddo" is present and in that case use these names.
	 * Else use the proper supply names on the component.
	 */
	if (of_property_present(dev->of_node, "vddo-supply")) {
		bt541->supplies[0].supply = "vdd";
		bt541->supplies[1].supply = "vddo";
	} else {
		/* Else use the proper supply names */
		bt541->supplies[0].supply = "vcca";
		bt541->supplies[1].supply = "vdd";
	}
	error = devm_regulator_bulk_get(dev,
					ARRAY_SIZE(bt541->supplies),
					bt541->supplies);
	if (error < 0) {
		dev_err(dev, "Failed to get regulators: %d\n", error);
		return error;
	}

	return 0;
}

static int zinitix_send_power_on_sequence(struct bt541_ts_data *bt541)
{
	const struct zinitix_chip_data *chip = bt541->chip;
	struct i2c_client *client = bt541->client;
	int error;

	error = zinitix_write_u16(client, chip->vcmd_enable, 0x0001);
	if (error) {
		dev_err(&client->dev,
			"Failed to send power sequence(vendor cmd enable)\n");
		return error;
	}
	udelay(10);

	error = zinitix_write_cmd(client, chip->vcmd_intn_clr);
	if (error) {
		dev_err(&client->dev,
			"Failed to send power sequence (intn clear)\n");
		return error;
	}
	udelay(10);

	error = zinitix_write_u16(client, chip->vcmd_nvm_init, 0x0001);
	if (error) {
		dev_err(&client->dev,
			"Failed to send power sequence (nvm init)\n");
		return error;
	}
	mdelay(2);

	error = zinitix_write_u16(client, chip->vcmd_nvm_prog_start, 0x0001);
	if (error) {
		dev_err(&client->dev,
			"Failed to send power sequence (program start)\n");
		return error;
	}
	msleep(FIRMWARE_ON_DELAY);

	return 0;
}

/*
 * Some boards -- the Samsung Galaxy S20 FE (r8q) among them -- are dual
 * sourced and describe every touch controller they might carry in the same
 * device tree, leaving it to the drivers to work out which one is actually
 * fitted. Only the fitted part answers on the bus, so a bare register pointer
 * write is enough to tell: an absent controller NACKs its own address.
 */
static int zinitix_check_presence(struct bt541_ts_data *bt541)
{
	int error;

	error = regulator_bulk_enable(ARRAY_SIZE(bt541->supplies),
				      bt541->supplies);
	if (error)
		return error;

	msleep(CHIP_ON_DELAY);

	error = zinitix_write_cmd(bt541->client, ZINITIX_CHIP_REVISION);

	regulator_bulk_disable(ARRAY_SIZE(bt541->supplies), bt541->supplies);

	return error;
}

static void zinitix_report_finger(struct bt541_ts_data *bt541, int slot,
				  const struct point_coord *p)
{
	u16 x, y;

	if (unlikely(!(p->sub_status &
		       (SUB_BIT_UP | SUB_BIT_DOWN | SUB_BIT_MOVE)))) {
		dev_dbg(&bt541->client->dev, "unknown finger event %#02x\n",
			p->sub_status);
		return;
	}

	x = le16_to_cpu(p->x);
	y = le16_to_cpu(p->y);

	input_mt_slot(bt541->input_dev, slot);
	if (input_mt_report_slot_state(bt541->input_dev, MT_TOOL_FINGER,
				       !(p->sub_status & SUB_BIT_UP))) {
		touchscreen_report_pos(bt541->input_dev,
				       &bt541->prop, x, y, true);
		input_report_abs(bt541->input_dev,
				 ABS_MT_TOUCH_MAJOR, p->width);
		dev_dbg(&bt541->client->dev, "finger %d %s (%u, %u)\n",
			slot, p->sub_status & SUB_BIT_DOWN ? "down" : "move",
			x, y);
	} else {
		dev_dbg(&bt541->client->dev, "finger %d up (%u, %u)\n",
			slot, x, y);
	}
}

static void zinitix_report_keys(struct bt541_ts_data *bt541, u16 icon_events)
{
	int i;

	for (i = 0; i < bt541->num_keycodes; i++)
		input_report_key(bt541->input_dev,
				 bt541->keycodes[i], icon_events & BIT(i));
}

static void zinitix_report_zt_event(struct bt541_ts_data *bt541,
				    const struct zinitix_zt_event *event)
{
	struct input_dev *input_dev = bt541->input_dev;
	unsigned int slot, status;
	u16 x, y;

	slot = FIELD_GET(ZINITIX_ZT_EVENT_TID, event->status);
	if (slot >= bt541->chip->max_fingers) {
		dev_dbg(&bt541->client->dev, "bad touch id %u\n", slot);
		return;
	}

	status = FIELD_GET(ZINITIX_ZT_EVENT_STATUS, event->status);
	if (status == ZINITIX_ZT_TOUCH_NONE)
		return;

	x = (event->x_hi << 4) | FIELD_GET(ZINITIX_ZT_XY_LO_X, event->xy_lo);
	y = (event->y_hi << 4) | FIELD_GET(ZINITIX_ZT_XY_LO_Y, event->xy_lo);

	input_mt_slot(input_dev, slot);
	if (input_mt_report_slot_state(input_dev, MT_TOOL_FINGER,
				       status != ZINITIX_ZT_TOUCH_RELEASE)) {
		touchscreen_report_pos(input_dev, &bt541->prop, x, y, true);
		input_report_abs(input_dev, ABS_MT_TOUCH_MAJOR, event->major);
		dev_dbg(&bt541->client->dev, "finger %u %s (%u, %u)\n", slot,
			status == ZINITIX_ZT_TOUCH_PRESS ? "down" : "move",
			x, y);
	} else {
		dev_dbg(&bt541->client->dev, "finger %u up (%u, %u)\n",
			slot, x, y);
	}
}

static bool zinitix_is_proximity_event(const struct zinitix_zt_event *event)
{
	return (FIELD_GET(ZINITIX_ZT_TYPE_HI, event->strength) << 2 |
		FIELD_GET(ZINITIX_ZT_TYPE_LO, event->left)) ==
	       ZINITIX_ZT_TYPE_PROXIMITY;
}

static int zinitix_report_proximity(struct bt541_ts_data *bt541, bool touched)
{
	enum iio_event_direction dir;
	__le16 value;
	u16 level;
	bool near;
	int error;

	if (!bt541->prox_enabled)
		return 0;

	error = zinitix_read_data(bt541, ZINITIX_PROXIMITY_DETECT, &value,
				  sizeof(value));
	if (error)
		return error;

	level = le16_to_cpu(value);
	near = level != ZINITIX_ZT_PROXIMITY_NONE &&
	       level != ZINITIX_ZT_PROXIMITY_FAR;
	dev_dbg(&bt541->client->dev, "proximity level %u%s%s\n", level,
		touched ? ", touched" : "", bt541->low_power ? ", low power" : "");

	/* A finger that uses the screen is not an ear. */
	touched |= test_bit(BTN_TOUCH, bt541->input_dev->key);
	if (near == bt541->prox_near || (near && touched))
		return 0;

	bt541->prox_near = near;
	dir = near ? IIO_EV_DIR_RISING : IIO_EV_DIR_FALLING;
	pm_wakeup_event(&bt541->client->dev, ZINITIX_WAKEUP_MS);
	iio_push_event(bt541->prox_dev,
		       IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0,
					    IIO_EV_TYPE_THRESH, dir),
		       iio_get_time_ns(bt541->prox_dev));

	return 0;
}

static void zinitix_report_double_tap(struct bt541_ts_data *bt541)
{
	struct input_dev *input_dev = bt541->input_dev;

	if (!bt541->double_tap)
		return;

	pm_wakeup_event(&bt541->client->dev, ZINITIX_WAKEUP_MS);
	input_report_key(input_dev, KEY_WAKEUP, 1);
	input_sync(input_dev);
	input_report_key(input_dev, KEY_WAKEUP, 0);
	input_sync(input_dev);
}

static void zinitix_report_fingerprint(struct bt541_ts_data *bt541, bool down)
{
	enum iio_event_direction dir = down ? IIO_EV_DIR_RISING :
						  IIO_EV_DIR_FALLING;

	if (!bt541->fp_enabled || down == bt541->fp_down)
		return;

	bt541->fp_down = down;
	pm_wakeup_event(&bt541->client->dev, ZINITIX_WAKEUP_MS);
	iio_push_event(bt541->fp_dev,
		       IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0,
					    IIO_EV_TYPE_THRESH, dir),
		       iio_get_time_ns(bt541->fp_dev));
}

/* The byte after the status says what kind of this gesture it is. */
static void zinitix_report_gesture(struct bt541_ts_data *bt541,
				   const struct zinitix_zt_event *event)
{
	dev_dbg(&bt541->client->dev, "gesture %16ph\n", event);

	if (!bt541->low_power)
		return;

	switch (FIELD_GET(ZINITIX_ZT_EVENT_TID, event->status)) {
	case ZINITIX_ZT_GESTURE_DOUBLE_TAP:
		if (event->x_hi == ZINITIX_ZT_DOUBLE_TAP_WAKEUP)
			zinitix_report_double_tap(bt541);
		break;
	case ZINITIX_ZT_GESTURE_FINGERPRINT:
		/* The other kinds are the release, and a finger that left. */
		zinitix_report_fingerprint(bt541,
			event->x_hi == ZINITIX_ZT_FINGERPRINT_LONG_PRESS ||
			event->x_hi == ZINITIX_ZT_FINGERPRINT_PRESS);
		break;
	}
}

/*
 * A burst is one event for every contact the controller currently sees, so
 * anything not reported here is released by input_mt_sync_frame() below.
 * An event of the ear detection is not a contact.
 */
static int zinitix_read_zt_events(struct bt541_ts_data *bt541)
{
	struct zinitix_zt_event events[ZINITIX_ZT_MAX_FINGER_NUM];
	bool contacts = false, proximity = false, touched = false;
	unsigned int left, i;
	int error;

	error = zinitix_read_data(bt541, bt541->chip->point_status_reg,
				  &events[0], sizeof(events[0]));
	if (error)
		return error;

	switch (FIELD_GET(ZINITIX_ZT_EVENT_ID, events[0].status)) {
	case ZINITIX_ZT_EID_COORD:
		break;
	case ZINITIX_ZT_EID_GESTURE:
		zinitix_report_gesture(bt541, &events[0]);
		return 0;
	default:
		return 0;
	}

	left = min_t(unsigned int,
		     FIELD_GET(ZINITIX_ZT_EVENTS_LEFT, events[0].left),
		     ARRAY_SIZE(events) - 1);
	if (left) {
		error = zinitix_read_data(bt541,
					  bt541->chip->point_status_reg + 1,
					  &events[1], left * sizeof(events[0]));
		if (error)
			return error;
	}

	for (i = 0; i <= left; i++) {
		dev_dbg(&bt541->client->dev, "event %u/%u: %16ph\n", i, left,
			&events[i]);
		if (zinitix_is_proximity_event(&events[i])) {
			proximity = true;
			continue;
		}
		if (bt541->low_power)
			continue;
		contacts = true;
		if (FIELD_GET(ZINITIX_ZT_EVENT_STATUS, events[i].status) !=
		    ZINITIX_ZT_TOUCH_NONE)
			touched = true;
		zinitix_report_zt_event(bt541, &events[i]);
	}

	if (contacts) {
		input_mt_sync_frame(bt541->input_dev);
		input_sync(bt541->input_dev);
	}

	return proximity ? zinitix_report_proximity(bt541, touched) : 0;
}

static irqreturn_t zinitix_ts_irq_handler(int irq, void *bt541_handler)
{
	struct bt541_ts_data *bt541 = bt541_handler;
	struct i2c_client *client = bt541->client;
	struct touch_event touch_event;
	unsigned long finger_mask;
	__le16 icon_events;
	int error;
	int i;

	if (bt541->chip->zt_events) {
		error = zinitix_read_zt_events(bt541);
		if (error)
			dev_err(&client->dev, "Failed to read touch events\n");
		goto out;
	}

	memset(&touch_event, 0, sizeof(struct touch_event));

	error = zinitix_read_data(bt541, bt541->chip->point_status_reg,
				  &touch_event, sizeof(struct touch_event));
	if (error) {
		dev_err(&client->dev, "Failed to read in touchpoint struct\n");
		goto out;
	}

	if (le16_to_cpu(touch_event.status) & BIT_ICON_EVENT) {
		error = zinitix_read_data(bt541, bt541->icon_status_reg,
					  &icon_events, sizeof(icon_events));
		if (error) {
			dev_err(&client->dev, "Failed to read icon events\n");
			goto out;
		}

		zinitix_report_keys(bt541, le16_to_cpu(icon_events));
	}

	finger_mask = touch_event.finger_mask;
	for_each_set_bit(i, &finger_mask, MAX_SUPPORTED_FINGER_NUM) {
		const struct point_coord *p = &touch_event.point_coord[i];

		/* Only process contacts that are actually reported */
		if (p->sub_status & SUB_BIT_EXIST)
			zinitix_report_finger(bt541, i, p);
	}

	input_mt_sync_frame(bt541->input_dev);
	input_sync(bt541->input_dev);

out:
	zinitix_write_cmd(bt541->client, ZINITIX_CLEAR_INT_STATUS_CMD);
	return IRQ_HANDLED;
}

static void zinitix_release_all_fingers(struct bt541_ts_data *bt541)
{
	int i;

	for (i = 0; i < bt541->chip->max_fingers; i++) {
		input_mt_slot(bt541->input_dev, i);
		input_mt_report_slot_state(bt541->input_dev, MT_TOOL_FINGER,
					   false);
	}
	input_mt_sync_frame(bt541->input_dev);
	input_sync(bt541->input_dev);
}

static int zinitix_start(struct bt541_ts_data *bt541)
{
	int error;

	if (bt541->powered)
		return 0;

	error = regulator_bulk_enable(ARRAY_SIZE(bt541->supplies),
				      bt541->supplies);
	if (error) {
		dev_err(&bt541->client->dev,
			"Failed to enable regulators: %d\n", error);
		return error;
	}

	msleep(CHIP_ON_DELAY);

	error = zinitix_send_power_on_sequence(bt541);
	if (error) {
		dev_err(&bt541->client->dev,
			"Error while sending power-on sequence: %d\n", error);
		goto err_disable_regulators;
	}

	error = zinitix_init_touch(bt541);
	if (error) {
		dev_err(&bt541->client->dev,
			"Error while configuring touch IC\n");
		goto err_disable_regulators;
	}

	bt541->powered = true;
	bt541->prox_mode = 0;
	bt541->lp_features = 0;
	enable_irq(bt541->client->irq);

	return 0;

err_disable_regulators:
	regulator_bulk_disable(ARRAY_SIZE(bt541->supplies), bt541->supplies);
	return error;
}

static int zinitix_stop(struct bt541_ts_data *bt541)
{
	int error;

	if (!bt541->powered)
		return 0;

	disable_irq(bt541->client->irq);
	zinitix_release_all_fingers(bt541);
	if (bt541->low_power) {
		disable_irq_wake(bt541->client->irq);
		bt541->low_power = false;
	}

	error = regulator_bulk_disable(ARRAY_SIZE(bt541->supplies),
				       bt541->supplies);
	if (error) {
		dev_err(&bt541->client->dev,
			"Failed to disable regulators: %d\n", error);
		return error;
	}

	bt541->powered = false;

	return 0;
}

/*
 * Switch the ear detection of the ZT generation, and the low power mode in
 * which the controller only does that and looks for gestures. Ear detection
 * uses the less sensitive mutual capacitance in low power mode, as Samsung
 * does.
 */
static int zinitix_set_mode(struct bt541_ts_data *bt541, bool low_power)
{
	struct i2c_client *client = bt541->client;
	u16 lp_features = 0;
	u16 prox_mode = 0;
	int error = 0;

	if (bt541->prox_enabled)
		prox_mode = low_power ? ZINITIX_OPTIONAL_EAR_DETECT_MUTUAL :
					ZINITIX_OPTIONAL_EAR_DETECT;

	/* The gestures matter in low power mode only. */
	if (!low_power) {
		lp_features = bt541->lp_features;
	} else {
		if (bt541->double_tap)
			lp_features |= ZINITIX_LP_DOUBLE_TAP;
		if (bt541->fp_enabled)
			lp_features |= ZINITIX_LP_FINGERPRINT;
	}

	if (prox_mode == bt541->prox_mode && low_power == bt541->low_power &&
	    lp_features == bt541->lp_features)
		return 0;

	/* A write between the two transfers of a read would break the read. */
	disable_irq(client->irq);

	if (bt541->low_power && !low_power)
		error = zinitix_write_cmd(client, ZINITIX_WAKEUP_CMD);
	if (!error)
		error = zinitix_write_u16(client, ZINITIX_OPTIONAL_SETTING,
					  prox_mode);
	if (!error && lp_features != bt541->lp_features)
		error = zinitix_write_lp_features(bt541, lp_features);
	if (!error && low_power && !bt541->low_power)
		error = zinitix_write_cmd(client, ZINITIX_SLEEP_CMD);
	if (error) {
		dev_err(&client->dev, "Failed to change the mode: %d\n", error);
		goto out;
	}

	bt541->prox_mode = prox_mode;
	bt541->lp_features = lp_features;
	if (low_power != bt541->low_power) {
		bt541->low_power = low_power;
		bt541->fp_down = false;
		if (low_power) {
			zinitix_release_all_fingers(bt541);
			enable_irq_wake(client->irq);
		} else {
			disable_irq_wake(client->irq);
		}
	}

out:
	enable_irq(client->irq);
	return error;
}

/*
 * The controller is needed for touch input while the panel is on, for gestures
 * while it is off, and for the proximity detection at any time. Called with
 * the mutex of the input device held.
 */
static int zinitix_update_power(struct bt541_ts_data *bt541)
{
	bool touch = bt541->opened && !bt541->panel_off;
	int error;

	if (!touch && !bt541->prox_enabled && !bt541->fp_enabled &&
	    !(bt541->opened && bt541->double_tap))
		return zinitix_stop(bt541);

	error = zinitix_start(bt541);
	if (error || !bt541->chip->zt_events)
		return error;

	error = zinitix_set_mode(bt541, !touch);
	if (!error)
		return 0;

	/* Start over with a controller that does not listen. */
	zinitix_stop(bt541);
	return zinitix_start(bt541) ?: zinitix_set_mode(bt541, !touch);
}

static int zinitix_input_open(struct input_dev *dev)
{
	struct bt541_ts_data *bt541 = input_get_drvdata(dev);
	int error;

	bt541->opened = true;
	error = zinitix_update_power(bt541);
	if (error)
		bt541->opened = false;

	return error;
}

static void zinitix_input_close(struct input_dev *dev)
{
	struct bt541_ts_data *bt541 = input_get_drvdata(dev);

	bt541->opened = false;
	zinitix_update_power(bt541);
}

static int zinitix_init_input_dev(struct bt541_ts_data *bt541)
{
	struct input_dev *input_dev;
	int error;
	int i;

	input_dev = devm_input_allocate_device(&bt541->client->dev);
	if (!input_dev) {
		dev_err(&bt541->client->dev,
			"Failed to allocate input device.");
		return -ENOMEM;
	}

	input_set_drvdata(input_dev, bt541);
	bt541->input_dev = input_dev;

	input_dev->name = "Zinitix Capacitive TouchScreen";
	input_dev->phys = "input/ts";
	input_dev->id.bustype = BUS_I2C;
	input_dev->open = zinitix_input_open;
	input_dev->close = zinitix_input_close;

	if (bt541->num_keycodes) {
		input_dev->keycode = bt541->keycodes;
		input_dev->keycodemax = bt541->num_keycodes;
		input_dev->keycodesize = sizeof(bt541->keycodes[0]);
		for (i = 0; i < bt541->num_keycodes; i++)
			input_set_capability(input_dev, EV_KEY, bt541->keycodes[i]);
	}

	if (bt541->chip->zt_events)
		input_set_capability(input_dev, EV_KEY, KEY_WAKEUP);

	input_set_capability(input_dev, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(input_dev, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(input_dev, ABS_MT_WIDTH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);

	touchscreen_parse_properties(input_dev, true, &bt541->prop);
	if (!bt541->prop.max_x || !bt541->prop.max_y) {
		dev_err(&bt541->client->dev,
			"Touchscreen-size-x and/or touchscreen-size-y not set in dts\n");
		return -EINVAL;
	}

	error = input_mt_init_slots(input_dev, bt541->chip->max_fingers,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error) {
		dev_err(&bt541->client->dev,
			"Failed to initialize MT slots: %d", error);
		return error;
	}

	error = input_register_device(input_dev);
	if (error) {
		dev_err(&bt541->client->dev,
			"Failed to register input device: %d", error);
		return error;
	}

	return 0;
}

static const struct iio_event_spec zinitix_prox_event = {
	.type = IIO_EV_TYPE_THRESH,
	.dir = IIO_EV_DIR_EITHER,
	.mask_separate = BIT(IIO_EV_INFO_ENABLE),
};

static const struct iio_chan_spec zinitix_prox_channel = {
	.type = IIO_PROXIMITY,
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	.event_spec = &zinitix_prox_event,
	.num_event_specs = 1,
};

static struct bt541_ts_data *zinitix_from_iio_dev(struct iio_dev *iio_dev)
{
	return *(struct bt541_ts_data **)iio_priv(iio_dev);
}

/* 1 for near, 0 for far. There is no value while the detection is off. */
static int zinitix_prox_read_raw(struct iio_dev *prox_dev,
				 const struct iio_chan_spec *chan,
				 int *val, int *val2, long mask)
{
	struct bt541_ts_data *bt541 = zinitix_from_iio_dev(prox_dev);

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	guard(mutex)(&bt541->input_dev->mutex);
	if (!bt541->prox_enabled)
		return -ENODATA;

	*val = bt541->prox_near;
	return IIO_VAL_INT;
}

static int zinitix_prox_read_event_config(struct iio_dev *prox_dev,
					  const struct iio_chan_spec *chan,
					  enum iio_event_type type,
					  enum iio_event_direction dir)
{
	return zinitix_from_iio_dev(prox_dev)->prox_enabled;
}

static int zinitix_set_prox_enabled(struct bt541_ts_data *bt541, bool enabled)
{
	int error;

	guard(mutex)(&bt541->input_dev->mutex);
	if (enabled == bt541->prox_enabled)
		return 0;

	bt541->prox_near = false;
	bt541->prox_enabled = enabled;
	error = zinitix_update_power(bt541);
	if (error && enabled) {
		bt541->prox_enabled = false;
		zinitix_update_power(bt541);
	}

	return error;
}

static int zinitix_prox_write_event_config(struct iio_dev *prox_dev,
					   const struct iio_chan_spec *chan,
					   enum iio_event_type type,
					   enum iio_event_direction dir,
					   bool state)
{
	return zinitix_set_prox_enabled(zinitix_from_iio_dev(prox_dev), state);
}

static const struct iio_info zinitix_prox_info = {
	.read_raw = zinitix_prox_read_raw,
	.read_event_config = zinitix_prox_read_event_config,
	.write_event_config = zinitix_prox_write_event_config,
};

static void zinitix_prox_disable(void *data)
{
	zinitix_set_prox_enabled(data, false);
}

/*
 * Phones without a proximity sensor have the touch controller look for an ear
 * instead. Samsung's firmware for the ZT generation supports that.
 */
static int zinitix_init_proximity(struct bt541_ts_data *bt541)
{
	struct device *dev = &bt541->client->dev;
	struct iio_dev *prox_dev;
	int error;

	prox_dev = devm_iio_device_alloc(dev, sizeof(bt541));
	if (!prox_dev)
		return -ENOMEM;

	*(struct bt541_ts_data **)iio_priv(prox_dev) = bt541;
	bt541->prox_dev = prox_dev;

	prox_dev->name = bt541->client->name;
	prox_dev->info = &zinitix_prox_info;
	prox_dev->channels = &zinitix_prox_channel;
	prox_dev->num_channels = 1;
	prox_dev->modes = INDIO_DIRECT_MODE;

	error = devm_device_init_wakeup(dev);
	if (error)
		return error;

	/* Runs after the IIO device is gone. */
	error = devm_add_action(dev, zinitix_prox_disable, bt541);
	if (error)
		return error;

	return devm_iio_device_register(dev, prox_dev);
}

/* 1 while a finger is on the reader. Only detected while the panel is off. */
static int zinitix_fp_read_raw(struct iio_dev *fp_dev,
			       const struct iio_chan_spec *chan,
			       int *val, int *val2, long mask)
{
	struct bt541_ts_data *bt541 = zinitix_from_iio_dev(fp_dev);

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	guard(mutex)(&bt541->input_dev->mutex);
	if (!bt541->fp_enabled)
		return -ENODATA;

	*val = bt541->fp_down;
	return IIO_VAL_INT;
}

static int zinitix_fp_read_event_config(struct iio_dev *fp_dev,
					const struct iio_chan_spec *chan,
					enum iio_event_type type,
					enum iio_event_direction dir)
{
	return zinitix_from_iio_dev(fp_dev)->fp_enabled;
}

static int zinitix_set_fp_enabled(struct bt541_ts_data *bt541, bool enabled)
{
	int error;

	guard(mutex)(&bt541->input_dev->mutex);
	if (enabled == bt541->fp_enabled)
		return 0;

	bt541->fp_down = false;
	bt541->fp_enabled = enabled;
	error = zinitix_update_power(bt541);
	if (error && enabled) {
		bt541->fp_enabled = false;
		zinitix_update_power(bt541);
	}

	return error;
}

static int zinitix_fp_write_event_config(struct iio_dev *fp_dev,
					 const struct iio_chan_spec *chan,
					 enum iio_event_type type,
					 enum iio_event_direction dir,
					 bool state)
{
	return zinitix_set_fp_enabled(zinitix_from_iio_dev(fp_dev), state);
}

static const struct iio_info zinitix_fp_info = {
	.read_raw = zinitix_fp_read_raw,
	.read_event_config = zinitix_fp_read_event_config,
	.write_event_config = zinitix_fp_write_event_config,
};

static void zinitix_fp_disable(void *data)
{
	zinitix_set_fp_enabled(data, false);
}

/*
 * A fingerprint reader below the panel cannot see a finger by itself while the
 * panel is off. The touch controller can, when it knows where the reader is.
 */
static int zinitix_init_fingerprint(struct bt541_ts_data *bt541)
{
	struct device *dev = &bt541->client->dev;
	struct iio_dev *fp_dev;
	u32 area[4];
	int error;

	if (!device_property_present(dev, "samsung,fingerprint-area"))
		return 0;

	error = device_property_read_u32_array(dev, "samsung,fingerprint-area",
					       area, ARRAY_SIZE(area));
	if (error)
		return error;

	bt541->fp_area[0] = area[0];
	bt541->fp_area[1] = area[1];
	bt541->fp_area[2] = area[0] + area[2];
	bt541->fp_area[3] = area[1] + area[3];

	fp_dev = devm_iio_device_alloc(dev, sizeof(bt541));
	if (!fp_dev)
		return -ENOMEM;

	*(struct bt541_ts_data **)iio_priv(fp_dev) = bt541;
	bt541->fp_dev = fp_dev;

	fp_dev->name = bt541->client->name;
	fp_dev->label = "proximity-fingerprint";
	fp_dev->info = &zinitix_fp_info;
	fp_dev->channels = &zinitix_prox_channel;
	fp_dev->num_channels = 1;
	fp_dev->modes = INDIO_DIRECT_MODE;

	/* Runs after the IIO device is gone. */
	error = devm_add_action(dev, zinitix_fp_disable, bt541);
	if (error)
		return error;

	return devm_iio_device_register(dev, fp_dev);
}

static ssize_t double_tap_wakeup_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct bt541_ts_data *bt541 = i2c_get_clientdata(to_i2c_client(dev));

	return sysfs_emit(buf, "%d\n", bt541->double_tap);
}

static ssize_t double_tap_wakeup_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct bt541_ts_data *bt541 = i2c_get_clientdata(to_i2c_client(dev));
	bool enable;
	int error;

	error = kstrtobool(buf, &enable);
	if (error)
		return error;

	guard(mutex)(&bt541->input_dev->mutex);
	if (enable == bt541->double_tap)
		return count;

	bt541->double_tap = enable;
	error = zinitix_update_power(bt541);
	if (error && enable) {
		bt541->double_tap = false;
		zinitix_update_power(bt541);
	}

	return error ?: count;
}
static DEVICE_ATTR_RW(double_tap_wakeup);

static struct attribute *zinitix_attrs[] = {
	&dev_attr_double_tap_wakeup.attr,
	NULL
};

static umode_t zinitix_attr_is_visible(struct kobject *kobj,
				       struct attribute *attr, int n)
{
	struct i2c_client *client = to_i2c_client(kobj_to_dev(kobj));
	struct bt541_ts_data *bt541 = i2c_get_clientdata(client);

	return bt541->chip->zt_events ? attr->mode : 0;
}

static const struct attribute_group zinitix_group = {
	.attrs = zinitix_attrs,
	.is_visible = zinitix_attr_is_visible,
};
__ATTRIBUTE_GROUPS(zinitix);

static void zinitix_resume_work(struct work_struct *work)
{
	struct bt541_ts_data *bt541 =
		container_of(work, struct bt541_ts_data, resume_work);

	guard(mutex)(&bt541->input_dev->mutex);
	bt541->panel_off = false;
	zinitix_update_power(bt541);
}

static int zinitix_panel_prepared(struct drm_panel_follower *follower)
{
	struct bt541_ts_data *bt541 =
		container_of(follower, struct bt541_ts_data, panel_follower);

	schedule_work(&bt541->resume_work);
	return 0;
}

static int zinitix_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct bt541_ts_data *bt541 =
		container_of(follower, struct bt541_ts_data, panel_follower);

	cancel_work_sync(&bt541->resume_work);

	guard(mutex)(&bt541->input_dev->mutex);
	bt541->panel_off = true;
	zinitix_update_power(bt541);

	return 0;
}

static const struct drm_panel_follower_funcs zinitix_panel_follower_funcs = {
	.panel_prepared = zinitix_panel_prepared,
	.panel_unpreparing = zinitix_panel_unpreparing,
};

static int zinitix_ts_probe(struct i2c_client *client)
{
	struct bt541_ts_data *bt541;
	int error;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(&client->dev,
			"Failed to assert adapter's support for plain I2C.\n");
		return -ENXIO;
	}

	bt541 = devm_kzalloc_obj(&client->dev, *bt541);
	if (!bt541)
		return -ENOMEM;

	bt541->client = client;
	INIT_WORK(&bt541->resume_work, zinitix_resume_work);
	i2c_set_clientdata(client, bt541);

	bt541->chip = i2c_get_match_data(client);
	if (!bt541->chip) {
		dev_err(&client->dev, "No chip data for this device\n");
		return -ENODEV;
	}

	error = zinitix_init_regulators(bt541);
	if (error) {
		dev_err(&client->dev,
			"Failed to initialize regulators: %d\n", error);
		return error;
	}

	error = zinitix_check_presence(bt541);
	if (error) {
		dev_info(&client->dev,
			 "No controller answering at 0x%02x (%d), not fitted\n",
			 client->addr, error);
		return -ENODEV;
	}

	error = devm_request_threaded_irq(&client->dev, client->irq,
					  NULL, zinitix_ts_irq_handler,
					  IRQF_ONESHOT | IRQF_NO_AUTOEN,
					  client->name, bt541);
	if (error) {
		dev_err(&client->dev, "Failed to request IRQ: %d\n", error);
		return error;
	}

	if (device_property_present(&client->dev, "linux,keycodes")) {
		bt541->num_keycodes = device_property_count_u32(&client->dev,
								"linux,keycodes");
		if (bt541->num_keycodes < 0) {
			dev_err(&client->dev, "Failed to count keys (%d)\n",
				bt541->num_keycodes);
			return bt541->num_keycodes;
		} else if (bt541->num_keycodes > ARRAY_SIZE(bt541->keycodes)) {
			dev_err(&client->dev, "Too many keys defined (%d)\n",
				bt541->num_keycodes);
			return -EINVAL;
		}

		error = device_property_read_u32_array(&client->dev,
						       "linux,keycodes",
						       bt541->keycodes,
						       bt541->num_keycodes);
		if (error) {
			dev_err(&client->dev,
				"Unable to parse \"linux,keycodes\" property: %d\n",
				error);
			return error;
		}
	}

	error = zinitix_init_input_dev(bt541);
	if (error) {
		dev_err(&client->dev,
			"Failed to initialize input device: %d\n", error);
		return error;
	}

	error = device_property_read_u32(&client->dev, "zinitix,mode",
					 &bt541->zinitix_mode);
	if (error < 0) {
		/* fall back to this generation's point mode */
		bt541->zinitix_mode = bt541->chip->point_mode;
	}

	if (bt541->zinitix_mode != bt541->chip->point_mode) {
		/*
		 * If there are devices that don't support the point mode,
		 * support for the other modes will be needed.
		 */
		dev_err(&client->dev,
			"Malformed zinitix,mode property, must be %u (supplied: %d)\n",
			bt541->chip->point_mode, bt541->zinitix_mode);
		return -EINVAL;
	}

	if (bt541->chip->zt_events) {
		error = zinitix_init_proximity(bt541);
		if (error) {
			dev_err(&client->dev,
				"Failed to register the proximity sensor: %d\n",
				error);
			return error;
		}

		error = zinitix_init_fingerprint(bt541);
		if (error) {
			dev_err(&client->dev,
				"Failed to set up the fingerprint area: %d\n",
				error);
			return error;
		}
	}

	if (drm_is_panel_follower(&client->dev)) {
		bt541->panel_follower.funcs = &zinitix_panel_follower_funcs;
		error = drm_panel_add_follower(&client->dev,
					       &bt541->panel_follower);
		if (error)
			return error;
		bt541->following_panel = true;
	}

	return 0;
}

static void zinitix_ts_remove(struct i2c_client *client)
{
	struct bt541_ts_data *bt541 = i2c_get_clientdata(client);

	if (bt541->following_panel)
		drm_panel_remove_follower(&bt541->panel_follower);

	cancel_work_sync(&bt541->resume_work);
}

static int zinitix_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct bt541_ts_data *bt541 = i2c_get_clientdata(client);

	if (!bt541->following_panel)
		cancel_work_sync(&bt541->resume_work);

	guard(mutex)(&bt541->input_dev->mutex);

	if (!bt541->following_panel) {
		bt541->panel_off = true;
		zinitix_update_power(bt541);
	}

	/* The interrupt can wake the system, but the bus is not up by then. */
	if (bt541->low_power) {
		disable_irq(client->irq);
		bt541->irq_suspended = true;
	}

	return 0;
}

static int zinitix_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct bt541_ts_data *bt541 = i2c_get_clientdata(client);

	guard(mutex)(&bt541->input_dev->mutex);

	if (bt541->irq_suspended) {
		bt541->irq_suspended = false;
		enable_irq(client->irq);
	}

	if (bt541->following_panel)
		return 0;

	bt541->panel_off = false;
	return zinitix_update_power(bt541);
}

static DEFINE_SIMPLE_DEV_PM_OPS(zinitix_pm_ops, zinitix_suspend, zinitix_resume);

static struct i2c_driver zinitix_ts_driver = {
	.probe = zinitix_ts_probe,
	.remove = zinitix_ts_remove,
	.driver = {
		.name = "Zinitix-TS",
		.dev_groups = zinitix_groups,
		.pm = pm_sleep_ptr(&zinitix_pm_ops),
		.of_match_table = of_match_ptr(zinitix_of_match),
	},
};
module_i2c_driver(zinitix_ts_driver);

MODULE_AUTHOR("Michael Srba <Michael.Srba@seznam.cz>");
MODULE_DESCRIPTION("Zinitix touchscreen driver");
MODULE_LICENSE("GPL v2");
