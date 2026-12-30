// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 Samsung S20 FE (r8q) mainline bring-up
 *
 * V4L2 subdev driver for Sony IMX616 32MP Quad-Bayer camera sensor.
 */

#include <linux/clk.h>
#include <linux/gcd.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define IMX616_MCLK_FREQ_24MHZ		24000000
#define IMX616_LINK_FREQ_1028MHZ	1028000000ULL
#define IMX616_LINK_FREQ_1108MHZ	1108000000ULL
#define IMX616_DATA_LANES		4

#define IMX616_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX616_CHIP_ID			0x0616

/* Tries to detect the sensor, and the first pause between them (it doubles) */
#define IMX616_DETECT_TRIES		5
#define IMX616_DETECT_PAUSE_MS		100

#define IMX616_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX616_MODE_STANDBY		0x00
#define IMX616_MODE_STREAMING		0x01

#define IMX616_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX616_HFLIP			BIT(0)
#define IMX616_VFLIP			BIT(1)

#define IMX616_REG_GROUP_HOLD		CCI_REG8(0x0104)

#define IMX616_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX616_EXPOSURE_MIN		4
#define IMX616_EXPOSURE_STEP		1
#define IMX616_EXPOSURE_MARGIN		18

#define IMX616_REG_AGAIN		CCI_REG16(0x0204)
#define IMX616_AGAIN_MIN		16
#define IMX616_AGAIN_MAX		1024
#define IMX616_AGAIN_STEP		1
#define IMX616_AGAIN_DEFAULT		16
#define IMX616_AGAIN_REG_MAX		1008

#define IMX616_REG_DGAIN_GR		CCI_REG16(0x020e)
#define IMX616_REG_DGAIN_R		CCI_REG16(0x0210)
#define IMX616_REG_DGAIN_B		CCI_REG16(0x0212)
#define IMX616_REG_DGAIN_GB		CCI_REG16(0x0214)
#define IMX616_DGAIN_MIN		256
#define IMX616_DGAIN_MAX		4057
#define IMX616_DGAIN_STEP		1
#define IMX616_DGAIN_DEFAULT		256

#define IMX616_REG_FLL			CCI_REG16(0x0340)
#define IMX616_FLL_MAX			0xffff

#define IMX616_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define IMX616_NATIVE_WIDTH		6560
#define IMX616_NATIVE_HEIGHT		4928

#define to_imx616(_sd) container_of_const(_sd, struct imx616, sd)

enum {
	IMX616_LINK_FREQ_1028MHZ_IDX,
	IMX616_LINK_FREQ_1108MHZ_IDX,
};

static const s64 imx616_link_freq_menu[] = {
	[IMX616_LINK_FREQ_1028MHZ_IDX] = IMX616_LINK_FREQ_1028MHZ,
	[IMX616_LINK_FREQ_1108MHZ_IDX] = IMX616_LINK_FREQ_1108MHZ,
};

static const u32 imx616_mbus_formats[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const char * const imx616_test_pattern_menu[] = {
	"Disabled",
	"Solid colour",
	"100% colour bars",
	"Fade to grey colour bars",
	"PN9",
};

static const char * const imx616_supply_names[] = {
	"vddio",
	"avdd",
	"dvdd",
};

struct imx616_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct imx616_mode {
	u32 width;
	u32 height;
	u32 llp;
	u32 fll;
	u64 pixel_rate;
	u32 exposure_def;
	u32 link_freq_idx;
	struct v4l2_rect crop;
	struct imx616_reg_list reg_list;
};

struct imx616 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx616_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	const struct imx616_mode *cur_mode;
};

static const struct cci_reg_sequence imx616_init_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x3c7e), 0x0c },
	{ CCI_REG8(0x3c7f), 0x14 },
	{ CCI_REG8(0x0111), 0x02 },
	{ CCI_REG8(0x380c), 0x00 },
	{ CCI_REG8(0x3c00), 0x01 },
	{ CCI_REG8(0x3c01), 0x00 },
	{ CCI_REG8(0x3c02), 0x00 },
	{ CCI_REG8(0x3c03), 0x03 },
	{ CCI_REG8(0x3c04), 0xff },
	{ CCI_REG8(0x3c05), 0x01 },
	{ CCI_REG8(0x3c06), 0x00 },
	{ CCI_REG8(0x3c07), 0x00 },
	{ CCI_REG8(0x3c08), 0x03 },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c0a), 0x00 },
	{ CCI_REG8(0x3c0b), 0x00 },
	{ CCI_REG8(0x3c0c), 0x10 },
	{ CCI_REG8(0x3c0d), 0x10 },
	{ CCI_REG8(0x3c0e), 0x10 },
	{ CCI_REG8(0x3c0f), 0x10 },
	{ CCI_REG8(0x3c10), 0x10 },
	{ CCI_REG8(0x3c11), 0x20 },
	{ CCI_REG8(0x3c15), 0x00 },
	{ CCI_REG8(0x3c16), 0x00 },
	{ CCI_REG8(0x3c17), 0x01 },
	{ CCI_REG8(0x3c18), 0x00 },
	{ CCI_REG8(0x3c19), 0x01 },
	{ CCI_REG8(0x3c1a), 0x00 },
	{ CCI_REG8(0x3c1b), 0x01 },
	{ CCI_REG8(0x3c1c), 0x00 },
	{ CCI_REG8(0x3c1d), 0x01 },
	{ CCI_REG8(0x3c1e), 0x00 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3f89), 0x01 },
	{ CCI_REG8(0x3f8f), 0x01 },
	{ CCI_REG8(0x53b9), 0x01 },
	{ CCI_REG8(0x571c), 0x00 },
	{ CCI_REG8(0x571d), 0x72 },
	{ CCI_REG8(0x5732), 0x00 },
	{ CCI_REG8(0x5733), 0xad },
	{ CCI_REG8(0x5736), 0x00 },
	{ CCI_REG8(0x5737), 0x2f },
	{ CCI_REG8(0x5748), 0x00 },
	{ CCI_REG8(0x5749), 0x72 },
	{ CCI_REG8(0x5754), 0x00 },
	{ CCI_REG8(0x5755), 0xad },
	{ CCI_REG8(0x5756), 0x00 },
	{ CCI_REG8(0x5757), 0x59 },
	{ CCI_REG8(0x5768), 0x00 },
	{ CCI_REG8(0x5769), 0x8b },
	{ CCI_REG8(0x577a), 0x00 },
	{ CCI_REG8(0x577b), 0x72 },
	{ CCI_REG8(0x577c), 0x00 },
	{ CCI_REG8(0x577d), 0x1d },
	{ CCI_REG8(0x5784), 0x02 },
	{ CCI_REG8(0x5785), 0x4e },
	{ CCI_REG8(0x5786), 0x00 },
	{ CCI_REG8(0x5787), 0xad },
	{ CCI_REG8(0x5788), 0x00 },
	{ CCI_REG8(0x5789), 0x66 },
	{ CCI_REG8(0x5794), 0x06 },
	{ CCI_REG8(0x5795), 0xb3 },
	{ CCI_REG8(0x579c), 0x00 },
	{ CCI_REG8(0x579d), 0xad },
	{ CCI_REG8(0x579e), 0x00 },
	{ CCI_REG8(0x579f), 0x48 },
	{ CCI_REG8(0x57a8), 0x02 },
	{ CCI_REG8(0x57a9), 0x4e },
	{ CCI_REG8(0x57ac), 0x00 },
	{ CCI_REG8(0x57ad), 0x4f },
	{ CCI_REG8(0x57b0), 0x00 },
	{ CCI_REG8(0x57b1), 0x98 },
	{ CCI_REG8(0x57b4), 0x06 },
	{ CCI_REG8(0x57b5), 0xb3 },
	{ CCI_REG8(0x57b6), 0x00 },
	{ CCI_REG8(0x57b7), 0x7a },
	{ CCI_REG8(0x57ba), 0x02 },
	{ CCI_REG8(0x57bb), 0x4e },
	{ CCI_REG8(0x57c2), 0x00 },
	{ CCI_REG8(0x57c3), 0x72 },
	{ CCI_REG8(0x57c4), 0x00 },
	{ CCI_REG8(0x57c5), 0x18 },
	{ CCI_REG8(0x57ce), 0x00 },
	{ CCI_REG8(0x57cf), 0xad },
	{ CCI_REG8(0x57d0), 0x00 },
	{ CCI_REG8(0x57d1), 0x66 },
	{ CCI_REG8(0x57de), 0x00 },
	{ CCI_REG8(0x57df), 0x4a },
	{ CCI_REG8(0x57e2), 0x00 },
	{ CCI_REG8(0x57e3), 0x98 },
	{ CCI_REG8(0x57ec), 0x00 },
	{ CCI_REG8(0x57ed), 0x72 },
	{ CCI_REG8(0x57f8), 0x00 },
	{ CCI_REG8(0x57f9), 0xad },
	{ CCI_REG8(0x57fa), 0x00 },
	{ CCI_REG8(0x57fb), 0x59 },
	{ CCI_REG8(0x580c), 0x00 },
	{ CCI_REG8(0x580d), 0x72 },
	{ CCI_REG8(0x5818), 0x00 },
	{ CCI_REG8(0x5819), 0xad },
	{ CCI_REG8(0x581a), 0x00 },
	{ CCI_REG8(0x581b), 0x59 },
	{ CCI_REG8(0x582c), 0x00 },
	{ CCI_REG8(0x582d), 0x72 },
	{ CCI_REG8(0x5838), 0x00 },
	{ CCI_REG8(0x5839), 0xad },
	{ CCI_REG8(0x583a), 0x00 },
	{ CCI_REG8(0x583b), 0x59 },
	{ CCI_REG8(0x6076), 0x01 },
	{ CCI_REG8(0x6077), 0x01 },
	{ CCI_REG8(0x6078), 0x01 },
	{ CCI_REG8(0x6079), 0x01 },
	{ CCI_REG8(0x60d5), 0x0f },
	{ CCI_REG8(0x60d6), 0x0f },
	{ CCI_REG8(0x60d7), 0x0f },
	{ CCI_REG8(0x60d8), 0x0f },
	{ CCI_REG8(0x60d9), 0x0f },
	{ CCI_REG8(0x60da), 0x0f },
	{ CCI_REG8(0x60db), 0x0f },
	{ CCI_REG8(0x60dc), 0x0f },
	{ CCI_REG8(0x60dd), 0x0f },
	{ CCI_REG8(0x60de), 0x0f },
	{ CCI_REG8(0x60df), 0x0f },
	{ CCI_REG8(0x60e0), 0x0f },
	{ CCI_REG8(0x60e1), 0x0f },
	{ CCI_REG8(0x60e2), 0x0f },
	{ CCI_REG8(0x60e3), 0x0f },
	{ CCI_REG8(0x62a2), 0x08 },
	{ CCI_REG8(0x62a3), 0x08 },
	{ CCI_REG8(0x62a5), 0x08 },
	{ CCI_REG8(0x62a7), 0x08 },
	{ CCI_REG8(0x62a9), 0x08 },
	{ CCI_REG8(0x62ab), 0x08 },
	{ CCI_REG8(0x62ad), 0x08 },
	{ CCI_REG8(0x62b1), 0x08 },
	{ CCI_REG8(0x62b2), 0x08 },
	{ CCI_REG8(0x62b3), 0x08 },
	{ CCI_REG8(0x62b4), 0x08 },
	{ CCI_REG8(0x62b5), 0x08 },
	{ CCI_REG8(0x62b6), 0x08 },
	{ CCI_REG8(0x62b7), 0x10 },
	{ CCI_REG8(0x62b8), 0x10 },
	{ CCI_REG8(0x62b9), 0x10 },
	{ CCI_REG8(0x62ba), 0x10 },
	{ CCI_REG8(0x62bb), 0x10 },
	{ CCI_REG8(0x62bc), 0x10 },
	{ CCI_REG8(0x62bd), 0x10 },
	{ CCI_REG8(0x62be), 0x10 },
	{ CCI_REG8(0x62bf), 0x10 },
	{ CCI_REG8(0x62c0), 0x10 },
	{ CCI_REG8(0x62c1), 0x10 },
	{ CCI_REG8(0x62c2), 0x10 },
	{ CCI_REG8(0x62c3), 0x10 },
	{ CCI_REG8(0x62c4), 0x04 },
	{ CCI_REG8(0x62c5), 0x04 },
	{ CCI_REG8(0x62c6), 0x04 },
	{ CCI_REG8(0x62c7), 0x04 },
	{ CCI_REG8(0x62c8), 0x04 },
	{ CCI_REG8(0x62c9), 0x04 },
	{ CCI_REG8(0x62ca), 0x04 },
	{ CCI_REG8(0x62cb), 0x04 },
	{ CCI_REG8(0x62cc), 0x04 },
	{ CCI_REG8(0x62cd), 0x04 },
	{ CCI_REG8(0x62ce), 0x04 },
	{ CCI_REG8(0x62cf), 0x04 },
	{ CCI_REG8(0x62d0), 0x04 },
	{ CCI_REG8(0x62d1), 0x04 },
	{ CCI_REG8(0x62d2), 0x04 },
	{ CCI_REG8(0x62d3), 0x04 },
	{ CCI_REG8(0x62d4), 0x04 },
	{ CCI_REG8(0x62d5), 0x04 },
	{ CCI_REG8(0x62d6), 0x04 },
	{ CCI_REG8(0x62d7), 0x04 },
	{ CCI_REG8(0x62d8), 0x04 },
	{ CCI_REG8(0x62d9), 0x04 },
	{ CCI_REG8(0x62da), 0x04 },
	{ CCI_REG8(0x62db), 0x04 },
	{ CCI_REG8(0x62dc), 0x04 },
	{ CCI_REG8(0x62dd), 0x04 },
	{ CCI_REG8(0x62de), 0x04 },
	{ CCI_REG8(0x62df), 0x04 },
	{ CCI_REG8(0x62e0), 0x04 },
	{ CCI_REG8(0x62e1), 0x04 },
	{ CCI_REG8(0x62e2), 0x04 },
	{ CCI_REG8(0x62e3), 0x04 },
	{ CCI_REG8(0x62e4), 0x04 },
	{ CCI_REG8(0x62e5), 0x04 },
	{ CCI_REG8(0x62e6), 0x05 },
	{ CCI_REG8(0x62e7), 0x05 },
	{ CCI_REG8(0x62e8), 0x05 },
	{ CCI_REG8(0x62e9), 0x05 },
	{ CCI_REG8(0x62ea), 0x05 },
	{ CCI_REG8(0x62eb), 0x05 },
	{ CCI_REG8(0x62ec), 0x05 },
	{ CCI_REG8(0x62ed), 0x05 },
	{ CCI_REG8(0x62ee), 0x05 },
	{ CCI_REG8(0x62ef), 0x05 },
	{ CCI_REG8(0x62f0), 0x05 },
	{ CCI_REG8(0x62f1), 0x05 },
	{ CCI_REG8(0x62f2), 0x05 },
	{ CCI_REG8(0x62f3), 0x01 },
	{ CCI_REG8(0x62f4), 0x01 },
	{ CCI_REG8(0x62f5), 0x01 },
	{ CCI_REG8(0x62f6), 0x01 },
	{ CCI_REG8(0x62f7), 0x01 },
	{ CCI_REG8(0x62f8), 0x01 },
	{ CCI_REG8(0x62f9), 0x01 },
	{ CCI_REG8(0x62fa), 0x01 },
	{ CCI_REG8(0x62fb), 0x01 },
	{ CCI_REG8(0x62fc), 0x01 },
	{ CCI_REG8(0x62fd), 0x01 },
	{ CCI_REG8(0x62fe), 0x01 },
	{ CCI_REG8(0x62ff), 0x01 },
	{ CCI_REG8(0x6300), 0x01 },
	{ CCI_REG8(0x6301), 0x01 },
	{ CCI_REG8(0x6302), 0x01 },
	{ CCI_REG8(0x6303), 0x01 },
	{ CCI_REG8(0x6304), 0x01 },
	{ CCI_REG8(0x6305), 0x01 },
	{ CCI_REG8(0x6306), 0x01 },
	{ CCI_REG8(0x6307), 0x01 },
	{ CCI_REG8(0x6308), 0x01 },
	{ CCI_REG8(0x6309), 0x01 },
	{ CCI_REG8(0x630a), 0x01 },
	{ CCI_REG8(0x630b), 0x01 },
	{ CCI_REG8(0x630c), 0x01 },
	{ CCI_REG8(0x630d), 0x01 },
	{ CCI_REG8(0x630e), 0x01 },
	{ CCI_REG8(0x630f), 0x01 },
	{ CCI_REG8(0x6310), 0x01 },
	{ CCI_REG8(0x6311), 0x01 },
	{ CCI_REG8(0x6312), 0x01 },
	{ CCI_REG8(0x6313), 0x01 },
	{ CCI_REG8(0x6314), 0x01 },
	{ CCI_REG8(0x6315), 0x01 },
	{ CCI_REG8(0x6316), 0x01 },
	{ CCI_REG8(0x6317), 0x01 },
	{ CCI_REG8(0x6318), 0x01 },
	{ CCI_REG8(0x6319), 0x01 },
	{ CCI_REG8(0x631a), 0x01 },
	{ CCI_REG8(0x631b), 0x01 },
	{ CCI_REG8(0x631c), 0x01 },
	{ CCI_REG8(0x631d), 0x01 },
	{ CCI_REG8(0x631e), 0x01 },
	{ CCI_REG8(0x631f), 0x01 },
	{ CCI_REG8(0x6320), 0x01 },
	{ CCI_REG8(0x6321), 0x01 },
	{ CCI_REG8(0x6366), 0x00 },
	{ CCI_REG8(0x6367), 0x55 },
	{ CCI_REG8(0x6368), 0x00 },
	{ CCI_REG8(0x6369), 0x55 },
	{ CCI_REG8(0x636a), 0x00 },
	{ CCI_REG8(0x636b), 0x55 },
	{ CCI_REG8(0x636c), 0x00 },
	{ CCI_REG8(0x636d), 0x55 },
	{ CCI_REG8(0x636e), 0x00 },
	{ CCI_REG8(0x636f), 0x55 },
	{ CCI_REG8(0x6370), 0x00 },
	{ CCI_REG8(0x6371), 0x55 },
	{ CCI_REG8(0x6372), 0x00 },
	{ CCI_REG8(0x6373), 0x55 },
	{ CCI_REG8(0x6374), 0x00 },
	{ CCI_REG8(0x6375), 0x55 },
	{ CCI_REG8(0x6376), 0x00 },
	{ CCI_REG8(0x6377), 0x55 },
	{ CCI_REG8(0x6378), 0x00 },
	{ CCI_REG8(0x6379), 0x55 },
	{ CCI_REG8(0x637a), 0x00 },
	{ CCI_REG8(0x637b), 0x55 },
	{ CCI_REG8(0x637c), 0x00 },
	{ CCI_REG8(0x637d), 0x55 },
	{ CCI_REG8(0x637e), 0x00 },
	{ CCI_REG8(0x637f), 0x55 },
	{ CCI_REG8(0x63c4), 0x00 },
	{ CCI_REG8(0x63c5), 0xbc },
	{ CCI_REG8(0x63c6), 0x00 },
	{ CCI_REG8(0x63c7), 0xbc },
	{ CCI_REG8(0x63c8), 0x00 },
	{ CCI_REG8(0x63c9), 0xbc },
	{ CCI_REG8(0x63ca), 0x00 },
	{ CCI_REG8(0x63cb), 0xbc },
	{ CCI_REG8(0x63cc), 0x00 },
	{ CCI_REG8(0x63cd), 0xbc },
	{ CCI_REG8(0x63ce), 0x00 },
	{ CCI_REG8(0x63cf), 0xbc },
	{ CCI_REG8(0x63d0), 0x00 },
	{ CCI_REG8(0x63d1), 0xbc },
	{ CCI_REG8(0x63d2), 0x00 },
	{ CCI_REG8(0x63d3), 0xbc },
	{ CCI_REG8(0x63d4), 0x00 },
	{ CCI_REG8(0x63d5), 0xbc },
	{ CCI_REG8(0x63d6), 0x00 },
	{ CCI_REG8(0x63d7), 0xbc },
	{ CCI_REG8(0x63d8), 0x00 },
	{ CCI_REG8(0x63d9), 0xbc },
	{ CCI_REG8(0x63da), 0x00 },
	{ CCI_REG8(0x63db), 0xbc },
	{ CCI_REG8(0x63dc), 0x00 },
	{ CCI_REG8(0x63dd), 0xbc },
	{ CCI_REG8(0x63ea), 0x00 },
	{ CCI_REG8(0x63eb), 0xbc },
	{ CCI_REG8(0x63ec), 0x00 },
	{ CCI_REG8(0x63ed), 0xbc },
	{ CCI_REG8(0x63ee), 0x19 },
	{ CCI_REG8(0x63ef), 0x19 },
	{ CCI_REG8(0x63f0), 0x19 },
	{ CCI_REG8(0x63f1), 0x19 },
	{ CCI_REG8(0x63f2), 0x19 },
	{ CCI_REG8(0x63f3), 0x19 },
	{ CCI_REG8(0x63f4), 0x19 },
	{ CCI_REG8(0x63f5), 0x19 },
	{ CCI_REG8(0x63f6), 0x19 },
	{ CCI_REG8(0x63f7), 0x19 },
	{ CCI_REG8(0x63f8), 0x19 },
	{ CCI_REG8(0x63f9), 0x19 },
	{ CCI_REG8(0x63fa), 0x19 },
	{ CCI_REG8(0x63fb), 0x19 },
	{ CCI_REG8(0x63fc), 0x19 },
	{ CCI_REG8(0x63fd), 0x19 },
	{ CCI_REG8(0x63fe), 0x19 },
	{ CCI_REG8(0x63ff), 0x19 },
	{ CCI_REG8(0x6400), 0x19 },
	{ CCI_REG8(0x6401), 0x19 },
	{ CCI_REG8(0x6402), 0x19 },
	{ CCI_REG8(0x6403), 0x19 },
	{ CCI_REG8(0x6404), 0x19 },
	{ CCI_REG8(0x6405), 0x19 },
	{ CCI_REG8(0x6406), 0x19 },
	{ CCI_REG8(0x6407), 0x19 },
	{ CCI_REG8(0x6408), 0x19 },
	{ CCI_REG8(0x6409), 0x19 },
	{ CCI_REG8(0x640a), 0x19 },
	{ CCI_REG8(0x640b), 0x19 },
	{ CCI_REG8(0x640c), 0x19 },
	{ CCI_REG8(0x640d), 0x19 },
	{ CCI_REG8(0x640e), 0x19 },
	{ CCI_REG8(0x640f), 0x19 },
	{ CCI_REG8(0x6410), 0x19 },
	{ CCI_REG8(0x6411), 0x19 },
	{ CCI_REG8(0x6412), 0x19 },
	{ CCI_REG8(0x6413), 0x19 },
	{ CCI_REG8(0x6414), 0x19 },
	{ CCI_REG8(0x6415), 0x19 },
	{ CCI_REG8(0x6416), 0x19 },
	{ CCI_REG8(0x6417), 0x19 },
	{ CCI_REG8(0x6418), 0x19 },
	{ CCI_REG8(0x6419), 0x19 },
	{ CCI_REG8(0x641a), 0x19 },
	{ CCI_REG8(0x641b), 0x19 },
	{ CCI_REG8(0x641c), 0x19 },
	{ CCI_REG8(0x644a), 0x00 },
	{ CCI_REG8(0x644b), 0x21 },
	{ CCI_REG8(0x644c), 0x00 },
	{ CCI_REG8(0x644d), 0x1d },
	{ CCI_REG8(0x644e), 0x00 },
	{ CCI_REG8(0x644f), 0x09 },
	{ CCI_REG8(0x6450), 0x00 },
	{ CCI_REG8(0x6451), 0x18 },
	{ CCI_REG8(0x6452), 0x00 },
	{ CCI_REG8(0x6453), 0x06 },
	{ CCI_REG8(0x6454), 0x00 },
	{ CCI_REG8(0x6455), 0x18 },
	{ CCI_REG8(0x6456), 0x00 },
	{ CCI_REG8(0x6457), 0x06 },
	{ CCI_REG8(0x6462), 0x00 },
	{ CCI_REG8(0x6463), 0x21 },
	{ CCI_REG8(0x6464), 0x00 },
	{ CCI_REG8(0x6465), 0x1e },
	{ CCI_REG8(0x6466), 0x00 },
	{ CCI_REG8(0x6467), 0x1c },
	{ CCI_REG8(0x6468), 0x00 },
	{ CCI_REG8(0x6469), 0x18 },
	{ CCI_REG8(0x646a), 0x00 },
	{ CCI_REG8(0x646b), 0x17 },
	{ CCI_REG8(0x646c), 0x00 },
	{ CCI_REG8(0x646d), 0x18 },
	{ CCI_REG8(0x646e), 0x00 },
	{ CCI_REG8(0x646f), 0x17 },
	{ CCI_REG8(0x647a), 0x00 },
	{ CCI_REG8(0x647b), 0x1d },
	{ CCI_REG8(0x647c), 0x00 },
	{ CCI_REG8(0x647d), 0x18 },
	{ CCI_REG8(0x647e), 0x00 },
	{ CCI_REG8(0x647f), 0x18 },
	{ CCI_REG8(0x6486), 0x00 },
	{ CCI_REG8(0x6487), 0x1e },
	{ CCI_REG8(0x6488), 0x00 },
	{ CCI_REG8(0x6489), 0x18 },
	{ CCI_REG8(0x648a), 0x00 },
	{ CCI_REG8(0x648b), 0x18 },
	{ CCI_REG8(0x648c), 0x00 },
	{ CCI_REG8(0x648d), 0x38 },
	{ CCI_REG8(0x648e), 0x00 },
	{ CCI_REG8(0x648f), 0x32 },
	{ CCI_REG8(0x6490), 0x00 },
	{ CCI_REG8(0x6491), 0x31 },
	{ CCI_REG8(0x6492), 0x00 },
	{ CCI_REG8(0x6493), 0x29 },
	{ CCI_REG8(0x6494), 0x00 },
	{ CCI_REG8(0x6495), 0x29 },
	{ CCI_REG8(0x6496), 0x00 },
	{ CCI_REG8(0x6497), 0x2a },
	{ CCI_REG8(0x6498), 0x00 },
	{ CCI_REG8(0x6499), 0x29 },
	{ CCI_REG8(0x64a4), 0x08 },
	{ CCI_REG8(0x64a5), 0x08 },
	{ CCI_REG8(0x64a6), 0x01 },
	{ CCI_REG8(0x64a7), 0x07 },
	{ CCI_REG8(0x64a8), 0x00 },
	{ CCI_REG8(0x64a9), 0x05 },
	{ CCI_REG8(0x64aa), 0x00 },
	{ CCI_REG8(0x64b0), 0x08 },
	{ CCI_REG8(0x64b1), 0x07 },
	{ CCI_REG8(0x64b2), 0x07 },
	{ CCI_REG8(0x64b3), 0x07 },
	{ CCI_REG8(0x64b4), 0x07 },
	{ CCI_REG8(0x64b5), 0x05 },
	{ CCI_REG8(0x64b6), 0x05 },
	{ CCI_REG8(0x64bc), 0x07 },
	{ CCI_REG8(0x64bd), 0x07 },
	{ CCI_REG8(0x64be), 0x05 },
	{ CCI_REG8(0x64c2), 0x07 },
	{ CCI_REG8(0x64c3), 0x07 },
	{ CCI_REG8(0x64c4), 0x05 },
	{ CCI_REG8(0x64c5), 0x0d },
	{ CCI_REG8(0x64c6), 0x0c },
	{ CCI_REG8(0x64c7), 0x0c },
	{ CCI_REG8(0x64c8), 0x0c },
	{ CCI_REG8(0x64c9), 0x0c },
	{ CCI_REG8(0x64ca), 0x08 },
	{ CCI_REG8(0x64cb), 0x08 },
	{ CCI_REG8(0x6558), 0x01 },
	{ CCI_REG8(0x6559), 0x01 },
	{ CCI_REG8(0x655a), 0x01 },
	{ CCI_REG8(0x655b), 0x01 },
	{ CCI_REG8(0x655c), 0x01 },
	{ CCI_REG8(0x655d), 0x01 },
	{ CCI_REG8(0x655e), 0x01 },
	{ CCI_REG8(0x655f), 0x01 },
	{ CCI_REG8(0x6560), 0x01 },
	{ CCI_REG8(0x6561), 0x01 },
	{ CCI_REG8(0x6562), 0x01 },
	{ CCI_REG8(0x6563), 0x01 },
	{ CCI_REG8(0x6564), 0x01 },
	{ CCI_REG8(0x6565), 0x01 },
	{ CCI_REG8(0x6566), 0x01 },
	{ CCI_REG8(0x6567), 0x01 },
	{ CCI_REG8(0x6568), 0x01 },
	{ CCI_REG8(0x6569), 0x01 },
	{ CCI_REG8(0x656a), 0x01 },
	{ CCI_REG8(0x656b), 0x01 },
	{ CCI_REG8(0x656c), 0x01 },
	{ CCI_REG8(0x656d), 0x01 },
	{ CCI_REG8(0x656e), 0x01 },
	{ CCI_REG8(0x656f), 0x01 },
	{ CCI_REG8(0x6570), 0x01 },
	{ CCI_REG8(0x6571), 0x01 },
	{ CCI_REG8(0x6572), 0x01 },
	{ CCI_REG8(0x6573), 0x01 },
	{ CCI_REG8(0x6574), 0x01 },
	{ CCI_REG8(0x6575), 0x01 },
	{ CCI_REG8(0x6576), 0x01 },
	{ CCI_REG8(0x6577), 0x01 },
	{ CCI_REG8(0x6578), 0x01 },
	{ CCI_REG8(0x6579), 0x01 },
	{ CCI_REG8(0x657a), 0x01 },
	{ CCI_REG8(0x657b), 0x01 },
	{ CCI_REG8(0x657c), 0x01 },
	{ CCI_REG8(0x657d), 0x01 },
	{ CCI_REG8(0x657e), 0x01 },
	{ CCI_REG8(0x657f), 0x01 },
	{ CCI_REG8(0x658f), 0x07 },
	{ CCI_REG8(0x6590), 0x05 },
	{ CCI_REG8(0x6591), 0x07 },
	{ CCI_REG8(0x6592), 0x05 },
	{ CCI_REG8(0x6593), 0x07 },
	{ CCI_REG8(0x6594), 0x05 },
	{ CCI_REG8(0x6595), 0x07 },
	{ CCI_REG8(0x6596), 0x05 },
	{ CCI_REG8(0x6597), 0x05 },
	{ CCI_REG8(0x6598), 0x05 },
	{ CCI_REG8(0x6599), 0x05 },
	{ CCI_REG8(0x659a), 0x05 },
	{ CCI_REG8(0x659b), 0x05 },
	{ CCI_REG8(0x659c), 0x05 },
	{ CCI_REG8(0x659d), 0x05 },
	{ CCI_REG8(0x659e), 0x07 },
	{ CCI_REG8(0x659f), 0x05 },
	{ CCI_REG8(0x65a0), 0x07 },
	{ CCI_REG8(0x65a1), 0x05 },
	{ CCI_REG8(0x65a2), 0x07 },
	{ CCI_REG8(0x65a3), 0x05 },
	{ CCI_REG8(0x65a4), 0x07 },
	{ CCI_REG8(0x65a5), 0x05 },
	{ CCI_REG8(0x65a6), 0x05 },
	{ CCI_REG8(0x65a7), 0x05 },
	{ CCI_REG8(0x65a8), 0x05 },
	{ CCI_REG8(0x65a9), 0x05 },
	{ CCI_REG8(0x65aa), 0x05 },
	{ CCI_REG8(0x65ab), 0x05 },
	{ CCI_REG8(0x65ac), 0x05 },
	{ CCI_REG8(0x65ad), 0x07 },
	{ CCI_REG8(0x65ae), 0x07 },
	{ CCI_REG8(0x65af), 0x07 },
	{ CCI_REG8(0x65b0), 0x05 },
	{ CCI_REG8(0x65b1), 0x05 },
	{ CCI_REG8(0x65b2), 0x05 },
	{ CCI_REG8(0x65b3), 0x05 },
	{ CCI_REG8(0x65b4), 0x07 },
	{ CCI_REG8(0x65b5), 0x07 },
	{ CCI_REG8(0x65b6), 0x07 },
	{ CCI_REG8(0x65b7), 0x07 },
	{ CCI_REG8(0x65b8), 0x05 },
	{ CCI_REG8(0x65b9), 0x05 },
	{ CCI_REG8(0x65ba), 0x05 },
	{ CCI_REG8(0x65bb), 0x05 },
	{ CCI_REG8(0x65bc), 0x05 },
	{ CCI_REG8(0x65bd), 0x05 },
	{ CCI_REG8(0x65be), 0x05 },
	{ CCI_REG8(0x65bf), 0x05 },
	{ CCI_REG8(0x65c0), 0x05 },
	{ CCI_REG8(0x65c1), 0x05 },
	{ CCI_REG8(0x65c2), 0x05 },
	{ CCI_REG8(0x65c3), 0x05 },
	{ CCI_REG8(0x65c4), 0x05 },
	{ CCI_REG8(0x65c5), 0x05 },
	{ CCI_REG8(0x65c6), 0x00 },
	{ CCI_REG8(0x65c7), 0x34 },
	{ CCI_REG8(0x65c8), 0x1e },
	{ CCI_REG8(0x65c9), 0x28 },
	{ CCI_REG8(0x65ca), 0x14 },
	{ CCI_REG8(0x65cb), 0x18 },
	{ CCI_REG8(0x65cc), 0x0f },
	{ CCI_REG8(0x65ce), 0x2c },
	{ CCI_REG8(0x65d0), 0x1a },
	{ CCI_REG8(0x65d2), 0x30 },
	{ CCI_REG8(0x65d4), 0x34 },
	{ CCI_REG8(0x65d5), 0x00 },
	{ CCI_REG8(0x65d6), 0x46 },
	{ CCI_REG8(0x65d7), 0x37 },
	{ CCI_REG8(0x65d8), 0x3c },
	{ CCI_REG8(0x65d9), 0x28 },
	{ CCI_REG8(0x65da), 0x28 },
	{ CCI_REG8(0x65db), 0x23 },
	{ CCI_REG8(0x65dd), 0x41 },
	{ CCI_REG8(0x65df), 0x2d },
	{ CCI_REG8(0x65e1), 0x46 },
	{ CCI_REG8(0x65e3), 0x4b },
	{ CCI_REG8(0x65e4), 0x00 },
	{ CCI_REG8(0x65e5), 0x4b },
	{ CCI_REG8(0x65e6), 0x4b },
	{ CCI_REG8(0x65e7), 0x41 },
	{ CCI_REG8(0x65e8), 0x41 },
	{ CCI_REG8(0x65e9), 0x2d },
	{ CCI_REG8(0x65ea), 0x2d },
	{ CCI_REG8(0x65ec), 0x3c },
	{ CCI_REG8(0x65ee), 0x28 },
	{ CCI_REG8(0x65f0), 0x41 },
	{ CCI_REG8(0x65f2), 0x46 },
	{ CCI_REG8(0x65f3), 0x00 },
	{ CCI_REG8(0x65f4), 0x00 },
	{ CCI_REG8(0x65f5), 0x00 },
	{ CCI_REG8(0x65f6), 0x00 },
	{ CCI_REG8(0x65f7), 0x00 },
	{ CCI_REG8(0x65f8), 0x00 },
	{ CCI_REG8(0x65f9), 0x00 },
	{ CCI_REG8(0x65fb), 0x00 },
	{ CCI_REG8(0x65fd), 0x00 },
	{ CCI_REG8(0x65ff), 0x00 },
	{ CCI_REG8(0x6601), 0x00 },
	{ CCI_REG8(0x6e1c), 0x00 },
	{ CCI_REG8(0x6e1d), 0x00 },
	{ CCI_REG8(0x6e25), 0x00 },
	{ CCI_REG8(0x6e38), 0x03 },
	{ CCI_REG8(0x7529), 0x07 },
	{ CCI_REG8(0x752a), 0x08 },
	{ CCI_REG8(0x895c), 0x01 },
	{ CCI_REG8(0x895d), 0x00 },
	{ CCI_REG8(0x8966), 0x00 },
	{ CCI_REG8(0x8967), 0x4e },
	{ CCI_REG8(0x896a), 0x00 },
	{ CCI_REG8(0x896b), 0x24 },
	{ CCI_REG8(0x896f), 0x34 },
	{ CCI_REG8(0x8976), 0x00 },
	{ CCI_REG8(0x8977), 0x00 },
	{ CCI_REG8(0x9004), 0x1f },
	{ CCI_REG8(0x9200), 0xb7 },
	{ CCI_REG8(0x9201), 0x34 },
	{ CCI_REG8(0x9202), 0xb7 },
	{ CCI_REG8(0x9203), 0x36 },
	{ CCI_REG8(0x9204), 0xb7 },
	{ CCI_REG8(0x9205), 0x37 },
	{ CCI_REG8(0x9206), 0xb7 },
	{ CCI_REG8(0x9207), 0x38 },
	{ CCI_REG8(0x9208), 0xb7 },
	{ CCI_REG8(0x9209), 0x39 },
	{ CCI_REG8(0x920a), 0xb7 },
	{ CCI_REG8(0x920b), 0x3a },
	{ CCI_REG8(0x920c), 0xb7 },
	{ CCI_REG8(0x920d), 0x3c },
	{ CCI_REG8(0x920e), 0xb7 },
	{ CCI_REG8(0x920f), 0x3d },
	{ CCI_REG8(0x9210), 0xb7 },
	{ CCI_REG8(0x9211), 0x3e },
	{ CCI_REG8(0x9212), 0xb7 },
	{ CCI_REG8(0x9213), 0x3f },
	{ CCI_REG8(0x9214), 0xf6 },
	{ CCI_REG8(0x9215), 0x13 },
	{ CCI_REG8(0x9216), 0xf6 },
	{ CCI_REG8(0x9217), 0x34 },
	{ CCI_REG8(0x9218), 0xf4 },
	{ CCI_REG8(0x9219), 0xa7 },
	{ CCI_REG8(0x921a), 0xf4 },
	{ CCI_REG8(0x921b), 0xaa },
	{ CCI_REG8(0x921c), 0xf4 },
	{ CCI_REG8(0x921d), 0xad },
	{ CCI_REG8(0x921e), 0xf4 },
	{ CCI_REG8(0x921f), 0xb0 },
	{ CCI_REG8(0x9220), 0xf4 },
	{ CCI_REG8(0x9221), 0xb3 },
	{ CCI_REG8(0x9222), 0x85 },
	{ CCI_REG8(0x9223), 0x77 },
	{ CCI_REG8(0x9224), 0xc4 },
	{ CCI_REG8(0x9225), 0x4b },
	{ CCI_REG8(0x9226), 0xc4 },
	{ CCI_REG8(0x9227), 0x4c },
	{ CCI_REG8(0x9228), 0xc4 },
	{ CCI_REG8(0x9229), 0x4d },
	{ CCI_REG8(0x922a), 0xf5 },
	{ CCI_REG8(0x922b), 0x5e },
	{ CCI_REG8(0x922c), 0xf5 },
	{ CCI_REG8(0x922d), 0x5f },
	{ CCI_REG8(0x922e), 0xf5 },
	{ CCI_REG8(0x922f), 0x64 },
	{ CCI_REG8(0x9230), 0xf5 },
	{ CCI_REG8(0x9231), 0x65 },
	{ CCI_REG8(0x9232), 0xf5 },
	{ CCI_REG8(0x9233), 0x6a },
	{ CCI_REG8(0x9234), 0xf5 },
	{ CCI_REG8(0x9235), 0x6b },
	{ CCI_REG8(0x9236), 0xf5 },
	{ CCI_REG8(0x9237), 0x70 },
	{ CCI_REG8(0x9238), 0xf5 },
	{ CCI_REG8(0x9239), 0x71 },
	{ CCI_REG8(0x923a), 0xf5 },
	{ CCI_REG8(0x923b), 0x76 },
	{ CCI_REG8(0x923c), 0xf5 },
	{ CCI_REG8(0x923d), 0x77 },
	{ CCI_REG8(0x9360), 0x00 },
	{ CCI_REG8(0x9361), 0x00 },
	{ CCI_REG8(0x9362), 0xd8 },
	{ CCI_REG8(0x9363), 0x00 },
	{ CCI_REG8(0x9810), 0x14 },
	{ CCI_REG8(0x9814), 0x14 },
	{ CCI_REG8(0xb074), 0xf0 },
	{ CCI_REG8(0xbc7c), 0x11 },
	{ CCI_REG8(0xbc7d), 0x04 },
	{ CCI_REG8(0xbc7e), 0x07 },
	{ CCI_REG8(0xbc7f), 0xb8 },
	{ CCI_REG8(0xc020), 0x00 },
	{ CCI_REG8(0xc026), 0x00 },
	{ CCI_REG8(0xc027), 0x00 },
	{ CCI_REG8(0xc448), 0x01 },
	{ CCI_REG8(0xc44f), 0x01 },
	{ CCI_REG8(0xc450), 0x00 },
	{ CCI_REG8(0xc451), 0x00 },
	{ CCI_REG8(0xc452), 0x01 },
	{ CCI_REG8(0xc455), 0x00 },
	{ CCI_REG8(0xe186), 0x2b },
	{ CCI_REG8(0xe206), 0x35 },
	{ CCI_REG8(0xe226), 0x32 },
	{ CCI_REG8(0xe266), 0x32 },
	{ CCI_REG8(0xe2a6), 0x32 },
	{ CCI_REG8(0xe2c6), 0x31 },
	{ CCI_REG8(0xe2e6), 0x31 },
	{ CCI_REG8(0xec00), 0x01 },
	{ CCI_REG8(0x3e14), 0x01 },
	{ CCI_REG8(0xe013), 0x01 },
	{ CCI_REG8(0x88d6), 0x60 },
	{ CCI_REG8(0x9852), 0x00 },
	{ CCI_REG8(0xa569), 0x06 },
	{ CCI_REG8(0xa56a), 0x13 },
	{ CCI_REG8(0xa56b), 0x13 },
	{ CCI_REG8(0xa56c), 0x01 },
	{ CCI_REG8(0xa678), 0x00 },
	{ CCI_REG8(0xa679), 0x20 },
	{ CCI_REG8(0xa812), 0x00 },
	{ CCI_REG8(0xa813), 0x3f },
	{ CCI_REG8(0xa814), 0x3f },
	{ CCI_REG8(0xa830), 0x68 },
	{ CCI_REG8(0xa831), 0x56 },
	{ CCI_REG8(0xa832), 0x2b },
	{ CCI_REG8(0xa833), 0x55 },
	{ CCI_REG8(0xa834), 0x55 },
	{ CCI_REG8(0xa835), 0x16 },
	{ CCI_REG8(0xa837), 0x51 },
	{ CCI_REG8(0xa838), 0x34 },
	{ CCI_REG8(0xa854), 0x4f },
	{ CCI_REG8(0xa855), 0x48 },
	{ CCI_REG8(0xa856), 0x45 },
	{ CCI_REG8(0xa857), 0x02 },
	{ CCI_REG8(0xa85a), 0x23 },
	{ CCI_REG8(0xa85b), 0x16 },
	{ CCI_REG8(0xa85c), 0x12 },
	{ CCI_REG8(0xa85d), 0x02 },
	{ CCI_REG8(0xaa55), 0x00 },
	{ CCI_REG8(0xaa56), 0x01 },
	{ CCI_REG8(0xaa57), 0x30 },
	{ CCI_REG8(0xaa58), 0x01 },
	{ CCI_REG8(0xaa59), 0x30 },
	{ CCI_REG8(0xac72), 0x01 },
	{ CCI_REG8(0xac73), 0x26 },
	{ CCI_REG8(0xac74), 0x01 },
	{ CCI_REG8(0xac75), 0x26 },
	{ CCI_REG8(0xac76), 0x00 },
	{ CCI_REG8(0xac77), 0xc4 },
	{ CCI_REG8(0xae09), 0xff },
	{ CCI_REG8(0xae0a), 0xff },
	{ CCI_REG8(0xae12), 0x58 },
	{ CCI_REG8(0xae13), 0x58 },
	{ CCI_REG8(0xae15), 0x10 },
	{ CCI_REG8(0xae16), 0x10 },
	{ CCI_REG8(0xaf05), 0x48 },
	{ CCI_REG8(0xb069), 0x02 },
	{ CCI_REG8(0xea4b), 0x00 },
	{ CCI_REG8(0xea4c), 0x00 },
	{ CCI_REG8(0xea4d), 0x00 },
	{ CCI_REG8(0xea4e), 0x00 },
};

static const struct cci_reg_sequence imx616_3264x2448_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0xb8 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xd2 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x13 },
	{ CCI_REG8(0x034b), 0x3f },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3140), 0x00 },
	{ CCI_REG8(0x3246), 0x81 },
	{ CCI_REG8(0x3247), 0x81 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x08 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x08 },
	{ CCI_REG8(0x040c), 0x0c },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x09 },
	{ CCI_REG8(0x040f), 0x90 },
	{ CCI_REG8(0x034c), 0x0c },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x09 },
	{ CCI_REG8(0x034f), 0x90 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xed },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x01 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x3c12), 0x56 },
	{ CCI_REG8(0x3c13), 0x52 },
	{ CCI_REG8(0x3c14), 0x3e },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x01 },
	{ CCI_REG8(0x3f80), 0x04 },
	{ CCI_REG8(0x3f81), 0x73 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x21 },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0x4c },
	{ CCI_REG8(0xbcf1), 0x00 },
	{ CCI_REG8(0x0202), 0x09 },
	{ CCI_REG8(0x0203), 0xa2 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3fe0), 0x01 },
	{ CCI_REG8(0x3fe1), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x70 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x3fe2), 0x00 },
	{ CCI_REG8(0x3fe3), 0x70 },
	{ CCI_REG8(0x3fe4), 0x01 },
	{ CCI_REG8(0x3fe5), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
	{ CCI_REG8(0x323b), 0x00 },
	{ CCI_REG8(0x323d), 0x00 },
	{ CCI_REG8(0x323c), 0x00 },
	{ CCI_REG8(0x323e), 0x00 },
	{ CCI_REG8(0x323f), 0x00 },
	{ CCI_REG8(0x0b06), 0x01 },
};

static const struct cci_reg_sequence imx616_3264x1836_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0xb8 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xd2 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x13 },
	{ CCI_REG8(0x034b), 0x3f },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3140), 0x00 },
	{ CCI_REG8(0x3246), 0x81 },
	{ CCI_REG8(0x3247), 0x81 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x08 },
	{ CCI_REG8(0x040a), 0x01 },
	{ CCI_REG8(0x040b), 0x3a },
	{ CCI_REG8(0x040c), 0x0c },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x07 },
	{ CCI_REG8(0x040f), 0x2c },
	{ CCI_REG8(0x034c), 0x0c },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0x2c },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xed },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x01 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x3c12), 0x56 },
	{ CCI_REG8(0x3c13), 0x52 },
	{ CCI_REG8(0x3c14), 0x3e },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x01 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0xa0 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x32 },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0xdc },
	{ CCI_REG8(0xbcf1), 0x00 },
	{ CCI_REG8(0x0202), 0x09 },
	{ CCI_REG8(0x0203), 0xa2 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3fe0), 0x01 },
	{ CCI_REG8(0x3fe1), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x70 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x3fe2), 0x00 },
	{ CCI_REG8(0x3fe3), 0x70 },
	{ CCI_REG8(0x3fe4), 0x01 },
	{ CCI_REG8(0x3fe5), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
	{ CCI_REG8(0x323b), 0x00 },
	{ CCI_REG8(0x323d), 0x00 },
	{ CCI_REG8(0x323c), 0x00 },
	{ CCI_REG8(0x323e), 0x00 },
	{ CCI_REG8(0x323f), 0x00 },
	{ CCI_REG8(0x0b06), 0x01 },
};

static const struct cci_reg_sequence imx616_1632x1224_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x08 },
	{ CCI_REG8(0x0343), 0xc8 },
	{ CCI_REG8(0x0340), 0x05 },
	{ CCI_REG8(0x0341), 0x0a },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x10 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x13 },
	{ CCI_REG8(0x034b), 0x2f },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x44 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3140), 0x00 },
	{ CCI_REG8(0x3246), 0x89 },
	{ CCI_REG8(0x3247), 0x89 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x04 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x06 },
	{ CCI_REG8(0x040d), 0x60 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0xc8 },
	{ CCI_REG8(0x034c), 0x06 },
	{ CCI_REG8(0x034d), 0x60 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0xc8 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x22 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x01 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x3c12), 0x3e },
	{ CCI_REG8(0x3c13), 0x3a },
	{ CCI_REG8(0x3c14), 0x22 },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x00 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0x00 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x55 },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0x78 },
	{ CCI_REG8(0xbcf1), 0x00 },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0xda },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3fe0), 0x01 },
	{ CCI_REG8(0x3fe1), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x70 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x3fe2), 0x00 },
	{ CCI_REG8(0x3fe3), 0x70 },
	{ CCI_REG8(0x3fe4), 0x01 },
	{ CCI_REG8(0x3fe5), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
	{ CCI_REG8(0x323b), 0x00 },
	{ CCI_REG8(0x323d), 0x00 },
	{ CCI_REG8(0x323c), 0x00 },
	{ CCI_REG8(0x323e), 0x00 },
	{ CCI_REG8(0x323f), 0x00 },
	{ CCI_REG8(0x0b06), 0x01 },
	{ CCI_REG8(0x3e20), 0x01 },
	{ CCI_REG8(0x3e3b), 0x00 },
	{ CCI_REG8(0x4034), 0x00 },
	{ CCI_REG8(0x4035), 0xcc },
};

/*
 * The whole width of the sensor without binning, remosaiced by the sensor.
 *
 * Stock sets 0x3621 as well: gains against the uneven sensitivity of the four
 * pixels under each colour filter, by region of the image. They come from a
 * table that has to be written to the sensor first. Without it they are
 * arbitrary, and tint large spots by 10% and more.
 */
static const struct cci_reg_sequence imx616_6528x3672_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x1c },
	{ CCI_REG8(0x0343), 0x18 },
	{ CCI_REG8(0x0340), 0x0f },
	{ CCI_REG8(0x0341), 0xa4 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x02 },
	{ CCI_REG8(0x0347), 0x60 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x10 },
	{ CCI_REG8(0x034b), 0xdf },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x3140), 0x00 },
	{ CCI_REG8(0x3246), 0x01 },
	{ CCI_REG8(0x3247), 0x01 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x10 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x14 },
	{ CCI_REG8(0x040c), 0x19 },
	{ CCI_REG8(0x040d), 0x80 },
	{ CCI_REG8(0x040e), 0x0e },
	{ CCI_REG8(0x040f), 0x58 },
	{ CCI_REG8(0x034c), 0x19 },
	{ CCI_REG8(0x034d), 0x80 },
	{ CCI_REG8(0x034e), 0x0e },
	{ CCI_REG8(0x034f), 0x58 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x68 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x15 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x01 },
	{ CCI_REG8(0x3621), 0x00 },	/* see above */
	{ CCI_REG8(0x3c12), 0x62 },
	{ CCI_REG8(0x3c13), 0x32 },
	{ CCI_REG8(0x3c14), 0x20 },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x01 },
	{ CCI_REG8(0x3f80), 0x04 },
	{ CCI_REG8(0x3f81), 0x58 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x1c },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0x0a },
	{ CCI_REG8(0xbcf1), 0x00 },
	{ CCI_REG8(0x0202), 0x13 },
	{ CCI_REG8(0x0203), 0x5d },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3fe0), 0x01 },
	{ CCI_REG8(0x3fe1), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x70 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x3fe2), 0x00 },
	{ CCI_REG8(0x3fe3), 0x70 },
	{ CCI_REG8(0x3fe4), 0x01 },
	{ CCI_REG8(0x3fe5), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
	{ CCI_REG8(0x323b), 0x00 },
	{ CCI_REG8(0x323d), 0x00 },
	{ CCI_REG8(0x323c), 0x00 },
	{ CCI_REG8(0x323e), 0x00 },
	{ CCI_REG8(0x323f), 0x00 },
	{ CCI_REG8(0x0b06), 0x01 },
};

/* As above, and reduced by 16/27 by the scaler of the sensor. */
static const struct cci_reg_sequence imx616_3840x2160_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x1c },
	{ CCI_REG8(0x0343), 0x18 },
	{ CCI_REG8(0x0340), 0x0f },
	{ CCI_REG8(0x0341), 0xa4 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x02 },
	{ CCI_REG8(0x0347), 0x60 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x10 },
	{ CCI_REG8(0x034b), 0xdf },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x3140), 0x00 },
	{ CCI_REG8(0x3246), 0x01 },
	{ CCI_REG8(0x3247), 0x01 },
	{ CCI_REG8(0x0401), 0x02 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x1b },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x28 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x20 },
	{ CCI_REG8(0x040c), 0x19 },
	{ CCI_REG8(0x040d), 0x50 },
	{ CCI_REG8(0x040e), 0x0e },
	{ CCI_REG8(0x040f), 0x3e },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0x00 },
	{ CCI_REG8(0x034e), 0x08 },
	{ CCI_REG8(0x034f), 0x70 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x68 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x15 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x01 },
	{ CCI_REG8(0x3621), 0x00 },	/* see above */
	{ CCI_REG8(0x3c12), 0x62 },
	{ CCI_REG8(0x3c13), 0x32 },
	{ CCI_REG8(0x3c14), 0x20 },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x01 },
	{ CCI_REG8(0x3f80), 0x04 },
	{ CCI_REG8(0x3f81), 0x58 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x1c },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0x0a },
	{ CCI_REG8(0xbcf1), 0x00 },
	{ CCI_REG8(0x0202), 0x13 },
	{ CCI_REG8(0x0203), 0x5d },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3fe0), 0x01 },
	{ CCI_REG8(0x3fe1), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x70 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x3fe2), 0x00 },
	{ CCI_REG8(0x3fe3), 0x70 },
	{ CCI_REG8(0x3fe4), 0x01 },
	{ CCI_REG8(0x3fe5), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
	{ CCI_REG8(0x323b), 0x00 },
	{ CCI_REG8(0x323d), 0x00 },
	{ CCI_REG8(0x323c), 0x00 },
	{ CCI_REG8(0x323e), 0x00 },
	{ CCI_REG8(0x323f), 0x00 },
	{ CCI_REG8(0x0b06), 0x01 },
};

static const struct imx616_mode imx616_supported_modes[] = {
	{
		.width = 6528,
		.height = 3672,
		.llp = 7192,
		.fll = 4004,
		.pixel_rate = 864000000ULL,
		.exposure_def = 3956,
		.link_freq_idx = IMX616_LINK_FREQ_1108MHZ_IDX,
		.crop = { 16, 628, 6528, 3672 },
		.reg_list = {
			.regs = imx616_6528x3672_regs,
			.num_regs = ARRAY_SIZE(imx616_6528x3672_regs),
		},
	},
	{
		.width = 3840,
		.height = 2160,
		.llp = 7192,
		.fll = 4004,
		.pixel_rate = 864000000ULL,
		.exposure_def = 3956,
		.link_freq_idx = IMX616_LINK_FREQ_1108MHZ_IDX,
		.crop = { 40, 640, 6480, 3646 },
		.reg_list = {
			.regs = imx616_3840x2160_regs,
			.num_regs = ARRAY_SIZE(imx616_3840x2160_regs),
		},
	},
	{
		.width = 3264,
		.height = 2448,
		.llp = 3768,
		.fll = 2514,
		.pixel_rate = 568800000ULL,
		.exposure_def = 2466,
		.link_freq_idx = IMX616_LINK_FREQ_1028MHZ_IDX,
		.crop = { 16, 16, 6528, 4896 },
		.reg_list = {
			.regs = imx616_3264x2448_regs,
			.num_regs = ARRAY_SIZE(imx616_3264x2448_regs),
		},
	},
	{
		.width = 3264,
		.height = 1836,
		.llp = 3768,
		.fll = 2514,
		.pixel_rate = 568800000ULL,
		.exposure_def = 2466,
		.link_freq_idx = IMX616_LINK_FREQ_1028MHZ_IDX,
		.crop = { 16, 628, 6528, 3672 },
		.reg_list = {
			.regs = imx616_3264x1836_regs,
			.num_regs = ARRAY_SIZE(imx616_3264x1836_regs),
		},
	},
	{
		.width = 1632,
		.height = 1224,
		.llp = 2248,
		.fll = 1290,
		.pixel_rate = 348000000ULL,
		.exposure_def = 1242,
		.link_freq_idx = IMX616_LINK_FREQ_1028MHZ_IDX,
		.crop = { 16, 16, 6528, 4896 },
		.reg_list = {
			.regs = imx616_1632x1224_regs,
			.num_regs = ARRAY_SIZE(imx616_1632x1224_regs),
		},
	},
};

static u64 imx616_pixel_rate_for_mode(const struct imx616_mode *mode)
{
	return mode->pixel_rate;
}

static u32 imx616_get_format_code(struct imx616 *imx616)
{
	unsigned int idx;

	idx = (imx616->vflip->val ? 2 : 0) | (imx616->hflip->val ? 1 : 0);

	return imx616_mbus_formats[idx];
}

static void imx616_update_pad_format(struct imx616 *imx616,
				     const struct imx616_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = imx616_get_format_code(imx616);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static u16 imx616_again_to_reg(s32 gain)
{
	/*
	 * V4L2_CID_ANALOGUE_GAIN uses linear 1/16x units (16 = 1x .. 1024 = 64x);
	 * sensor register 0x0204 encodes gain = 1024 / (1024 - reg).
	 */
	u32 val = clamp_t(u32, gain, IMX616_AGAIN_MIN, IMX616_AGAIN_MAX);
	u32 reg = 1024 - DIV_ROUND_CLOSEST(1024 * IMX616_AGAIN_MIN, val);

	return min_t(u32, reg, IMX616_AGAIN_REG_MAX);
}

static int imx616_set_dgain(struct imx616 *imx616, u32 val)
{
	int ret = 0;

	cci_write(imx616->regmap, IMX616_REG_DGAIN_GR, val, &ret);
	cci_write(imx616->regmap, IMX616_REG_DGAIN_R, val, &ret);
	cci_write(imx616->regmap, IMX616_REG_DGAIN_B, val, &ret);
	cci_write(imx616->regmap, IMX616_REG_DGAIN_GB, val, &ret);

	return ret;
}

static int imx616_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx616 *imx616 = container_of(ctrl->handler, struct imx616,
					     ctrl_handler);
	const struct imx616_mode *mode = imx616->cur_mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - IMX616_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(imx616->exposure,
					 IMX616_EXPOSURE_MIN, exposure_max,
					 IMX616_EXPOSURE_STEP,
					 min_t(s64, mode->exposure_def,
					       exposure_max));
	}

	if (!pm_runtime_get_if_active(imx616->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(imx616->regmap, IMX616_REG_AGAIN,
				imx616_again_to_reg(ctrl->val), NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = imx616_set_dgain(imx616, ctrl->val);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(imx616->regmap, IMX616_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(imx616->regmap, IMX616_REG_FLL,
				ctrl->val + mode->height, NULL);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = cci_write(imx616->regmap, IMX616_REG_ORIENTATION,
				(imx616->vflip->val ? IMX616_VFLIP : 0) |
				(imx616->hflip->val ? IMX616_HFLIP : 0), NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(imx616->regmap, IMX616_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_LINK_FREQ:
	case V4L2_CID_PIXEL_RATE:
		ret = 0;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx616->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx616_ctrl_ops = {
	.s_ctrl = imx616_set_ctrl,
};

static int imx616_init_controls(struct imx616 *imx616)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &imx616->ctrl_handler;
	const struct imx616_mode *mode = imx616->cur_mode;
	struct v4l2_fwnode_device_properties props;
	s64 pixel_rate, hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 10);

	imx616->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &imx616_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(imx616_link_freq_menu) - 1,
						   mode->link_freq_idx,
						   imx616_link_freq_menu);
	if (imx616->link_freq)
		imx616->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	pixel_rate = imx616_pixel_rate_for_mode(mode);
	imx616->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &imx616_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       pixel_rate, pixel_rate, 1,
					       pixel_rate);

	hblank = mode->llp - mode->width;
	imx616->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx616_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (imx616->hblank)
		imx616->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->fll - mode->height;
	imx616->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx616_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   IMX616_FLL_MAX - mode->height, 1,
					   vblank);

	exposure_max = mode->fll - IMX616_EXPOSURE_MARGIN;
	imx616->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &imx616_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX616_EXPOSURE_MIN, exposure_max,
					     IMX616_EXPOSURE_STEP,
					     mode->exposure_def);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx616_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX616_AGAIN_MIN, IMX616_AGAIN_MAX,
			  IMX616_AGAIN_STEP, IMX616_AGAIN_DEFAULT);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx616_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX616_DGAIN_MIN, IMX616_DGAIN_MAX,
			  IMX616_DGAIN_STEP, IMX616_DGAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &imx616_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx616_test_pattern_menu) - 1,
				     0, 0, imx616_test_pattern_menu);

	imx616->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx616_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx616->hflip)
		imx616->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx616->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx616_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx616->vflip)
		imx616->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(imx616->dev, &props);
	if (ret)
		goto err_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx616_ctrl_ops,
					      &props);
	if (ret)
		goto err_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto err_free_hdlr;
	}

	imx616->sd.ctrl_handler = ctrl_hdlr;

	return 0;

err_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	return ret;
}

static int imx616_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx616 *imx616 = to_imx616(sd);
	const struct imx616_reg_list *reg_list = &imx616->cur_mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(imx616->dev);
	if (ret < 0)
		return ret;

	cci_multi_reg_write(imx616->regmap, imx616_init_regs,
			    ARRAY_SIZE(imx616_init_regs), &ret);
	cci_multi_reg_write(imx616->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(imx616->sd.ctrl_handler);
	if (ret)
		goto err_put;

	ret = cci_write(imx616->regmap, IMX616_REG_MODE_SELECT,
			IMX616_MODE_STREAMING, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	dev_err(imx616->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(imx616->dev);
	return ret;
}

static int imx616_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx616 *imx616 = to_imx616(sd);
	int ret;

	ret = cci_write(imx616->regmap, IMX616_REG_MODE_SELECT,
			IMX616_MODE_STANDBY, NULL);
	if (ret)
		dev_err(imx616->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(imx616->dev);

	return ret;
}

static int imx616_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx616 *imx616 = to_imx616(sd);
	const struct imx616_mode *mode;
	s64 hblank, vblank, exposure_max;
	u64 pixel_rate;

	mode = v4l2_find_nearest_size(imx616_supported_modes,
				      ARRAY_SIZE(imx616_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	imx616_update_pad_format(imx616, mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || imx616->cur_mode == mode)
		goto set_format;

	__v4l2_ctrl_s_ctrl(imx616->link_freq, mode->link_freq_idx);
	pixel_rate = imx616_pixel_rate_for_mode(mode);
	__v4l2_ctrl_modify_range(imx616->pixel_rate, pixel_rate, pixel_rate, 1,
				 pixel_rate);

	hblank = mode->llp - mode->width;
	__v4l2_ctrl_modify_range(imx616->hblank, hblank, hblank, 1, hblank);

	vblank = mode->fll - mode->height;
	__v4l2_ctrl_modify_range(imx616->vblank, vblank,
				 IMX616_FLL_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(imx616->vblank, vblank);

	exposure_max = mode->fll - IMX616_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(imx616->exposure, IMX616_EXPOSURE_MIN,
				 exposure_max, IMX616_EXPOSURE_STEP,
				 mode->exposure_def);
	__v4l2_ctrl_s_ctrl(imx616->exposure, mode->exposure_def);

	if (imx616->sd.ctrl_handler->error)
		return imx616->sd.ctrl_handler->error;

	imx616->cur_mode = mode;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int imx616_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx616 *imx616 = to_imx616(sd);

	if (code->index > 0)
		return -EINVAL;

	code->code = imx616_get_format_code(imx616);

	return 0;
}

static int imx616_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx616 *imx616 = to_imx616(sd);

	if (fse->index >= ARRAY_SIZE(imx616_supported_modes))
		return -EINVAL;

	if (fse->code != imx616_get_format_code(imx616))
		return -EINVAL;

	fse->min_width = imx616_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx616_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int imx616_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct imx616 *imx616 = to_imx616(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = imx616->cur_mode->crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX616_NATIVE_WIDTH;
		sel->r.height = IMX616_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx616_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	struct imx616 *imx616 = to_imx616(sd);
	unsigned int i;

	if (fie->code != imx616_get_format_code(imx616) || fie->index >= 32)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(imx616_supported_modes); i++) {
		const struct imx616_mode *mode = &imx616_supported_modes[i];
		u32 line_rate, divisor;
		u64 vts;

		if (fie->width != mode->width || fie->height != mode->height)
			continue;

		line_rate = DIV_ROUND_CLOSEST_ULL(mode->pixel_rate,
						  mode->llp);
		vts = (u64)mode->fll << fie->index;
		if (fie->index && vts * 15 > line_rate)
			return -EINVAL;

		divisor = gcd((u32)vts, line_rate);
		fie->interval.numerator = vts / divisor;
		fie->interval.denominator = line_rate / divisor;
		return 0;
	}

	return -EINVAL;
}

static int imx616_get_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx616 *imx616 = to_imx616(sd);
	const struct imx616_mode *mode = imx616->cur_mode;
	u32 line_rate, vts, divisor;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	line_rate = DIV_ROUND_CLOSEST_ULL(mode->pixel_rate, mode->llp);
	vts = mode->height + imx616->vblank->val;
	divisor = gcd(vts, line_rate);
	fi->interval.numerator = vts / divisor;
	fi->interval.denominator = line_rate / divisor;

	return 0;
}

static int imx616_set_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx616 *imx616 = to_imx616(sd);
	const struct imx616_mode *mode = imx616->cur_mode;
	u64 denominator, vts;
	int ret;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE ||
	    !fi->interval.numerator || !fi->interval.denominator)
		return -EINVAL;

	denominator = (u64)mode->llp * fi->interval.denominator;
	vts = mul_u64_add_u64_div_u64(mode->pixel_rate,
				      fi->interval.numerator,
				      denominator / 2, denominator);
	vts = clamp_t(u64, vts, mode->fll, IMX616_FLL_MAX);

	ret = __v4l2_ctrl_s_ctrl(imx616->vblank, vts - mode->height);
	if (ret)
		return ret;

	return imx616_get_frame_interval(sd, state, fi);
}

static int imx616_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct imx616 *imx616 = to_imx616(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = imx616->cur_mode->width,
			.height = imx616->cur_mode->height,
		},
	};

	return imx616_set_pad_format(sd, NULL, state, &fmt);
}

static const struct v4l2_subdev_video_ops imx616_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx616_pad_ops = {
	.set_fmt = imx616_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = imx616_get_selection,
	.enum_mbus_code = imx616_enum_mbus_code,
	.enum_frame_size = imx616_enum_frame_size,
	.enum_frame_interval = imx616_enum_frame_interval,
	.get_frame_interval = imx616_get_frame_interval,
	.set_frame_interval = imx616_set_frame_interval,
	.enable_streams = imx616_enable_streams,
	.disable_streams = imx616_disable_streams,
};

static const struct v4l2_subdev_ops imx616_subdev_ops = {
	.video = &imx616_video_ops,
	.pad = &imx616_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx616_internal_ops = {
	.init_state = imx616_init_state,
};

static const struct media_entity_operations imx616_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int imx616_identify_module(struct imx616 *imx616)
{
	u64 val;
	int ret;

	ret = cci_read(imx616->regmap, IMX616_REG_CHIP_ID, &val, NULL);
	if (ret)
		return ret;

	if (val != IMX616_CHIP_ID) {
		dev_err(imx616->dev, "chip id mismatch: 0x%x != 0x%llx\n",
			IMX616_CHIP_ID, val);
		return -ENXIO;
	}

	return 0;
}

static int imx616_check_hwcfg(struct imx616 *imx616)
{
	struct fwnode_handle *fwnode = dev_fwnode(imx616->dev);
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long link_freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENXIO;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX616_DATA_LANES) {
		dev_err(imx616->dev, "invalid number of CSI2 data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto err_free;
	}

	ret = v4l2_link_freq_to_bitmap(imx616->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx616_link_freq_menu,
				       ARRAY_SIZE(imx616_link_freq_menu),
				       &link_freq_bitmap);

err_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int imx616_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx616 *imx616 = to_imx616(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(imx616->supplies),
				    imx616->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(imx616->clk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(imx616->supplies),
				       imx616->supplies);
		return ret;
	}

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(imx616->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;
}

static int imx616_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx616 *imx616 = to_imx616(sd);

	gpiod_set_value_cansleep(imx616->reset_gpio, 1);
	clk_disable_unprepare(imx616->clk);
	regulator_bulk_disable(ARRAY_SIZE(imx616->supplies), imx616->supplies);

	return 0;
}

/*
 * The sensor sometimes does not answer its first power up of a boot, and the
 * bus times out. It answers after another power cycle, so try a few of them.
 * The pauses add up to more than the time another camera may keep the shared
 * I/O supply on, so that the last tries start with this sensor fully off.
 *
 * Leaves the sensor powered on success and off on failure.
 */
static int imx616_detect(struct imx616 *imx616)
{
	unsigned int try;
	int ret;

	for (try = 1; ; try++) {
		ret = imx616_power_on(imx616->dev);
		if (ret)
			return ret;

		ret = imx616_identify_module(imx616);
		if (!ret)
			return 0;

		imx616_power_off(imx616->dev);
		if (try == IMX616_DETECT_TRIES)
			return ret;

		dev_warn(imx616->dev, "no answer on try %u: %d, power cycling\n",
			 try, ret);
		msleep(IMX616_DETECT_PAUSE_MS << (try - 1));
	}
}

static const struct dev_pm_ops imx616_pm_ops = {
	SET_RUNTIME_PM_OPS(imx616_power_off, imx616_power_on, NULL)
};

static int imx616_probe(struct i2c_client *client)
{
	struct imx616 *imx616;
	unsigned long freq;
	unsigned int i;
	int ret;

	imx616 = devm_kzalloc_obj(&client->dev, *imx616);
	if (!imx616)
		return -ENOMEM;

	imx616->dev = &client->dev;
	v4l2_i2c_subdev_init(&imx616->sd, client, &imx616_subdev_ops);

	imx616->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx616->regmap))
		return dev_err_probe(imx616->dev, PTR_ERR(imx616->regmap),
				     "failed to init CCI\n");

	imx616->clk = devm_v4l2_sensor_clk_get(imx616->dev, NULL);
	if (IS_ERR(imx616->clk))
		return dev_err_probe(imx616->dev, PTR_ERR(imx616->clk),
				     "failed to get MCLK\n");

	freq = clk_get_rate(imx616->clk);
	if (freq < IMX616_MCLK_FREQ_24MHZ - 100000 ||
	    freq > IMX616_MCLK_FREQ_24MHZ + 100000)
		return dev_err_probe(imx616->dev, -EINVAL,
				     "unsupported MCLK rate: %lu\n", freq);

	imx616->reset_gpio = devm_gpiod_get_optional(imx616->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(imx616->reset_gpio))
		return dev_err_probe(imx616->dev, PTR_ERR(imx616->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(imx616_supply_names); i++)
		imx616->supplies[i].supply = imx616_supply_names[i];

	ret = devm_regulator_bulk_get(imx616->dev, ARRAY_SIZE(imx616->supplies),
				      imx616->supplies);
	if (ret)
		return dev_err_probe(imx616->dev, ret,
				     "failed to get supplies\n");

	ret = imx616_check_hwcfg(imx616);
	if (ret)
		return ret;

	ret = imx616_detect(imx616);
	if (ret)
		return dev_err_probe(imx616->dev, ret, "failed to find sensor\n");

	imx616->cur_mode = &imx616_supported_modes[0];
	ret = imx616_init_controls(imx616);
	if (ret)
		goto err_power_off;

	imx616->sd.state_lock = imx616->ctrl_handler.lock;
	imx616->sd.internal_ops = &imx616_internal_ops;
	imx616->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx616->sd.entity.ops = &imx616_subdev_entity_ops;
	imx616->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx616->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx616->sd.entity, 1, &imx616->pad);
	if (ret)
		goto err_ctrl_free;

	ret = v4l2_subdev_init_finalize(&imx616->sd);
	if (ret < 0)
		goto err_media_cleanup;

	pm_runtime_set_active(imx616->dev);
	pm_runtime_enable(imx616->dev);

	ret = v4l2_async_register_subdev_sensor(&imx616->sd);
	if (ret < 0)
		goto err_subdev_cleanup;

	pm_runtime_set_autosuspend_delay(imx616->dev, 1000);
	pm_runtime_use_autosuspend(imx616->dev);
	pm_runtime_idle(imx616->dev);

	return 0;

err_subdev_cleanup:
	v4l2_subdev_cleanup(&imx616->sd);
	pm_runtime_disable(imx616->dev);
	pm_runtime_set_suspended(imx616->dev);
err_media_cleanup:
	media_entity_cleanup(&imx616->sd.entity);
err_ctrl_free:
	v4l2_ctrl_handler_free(imx616->sd.ctrl_handler);
err_power_off:
	imx616_power_off(imx616->dev);
	return ret;
}

static void imx616_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx616 *imx616 = to_imx616(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(imx616->dev);
	if (!pm_runtime_status_suspended(imx616->dev)) {
		imx616_power_off(imx616->dev);
		pm_runtime_set_suspended(imx616->dev);
	}
}

static const struct of_device_id imx616_of_match[] = {
	{ .compatible = "sony,imx616" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx616_of_match);

static struct i2c_driver imx616_i2c_driver = {
	.driver = {
		.name = "imx616",
		.of_match_table = imx616_of_match,
		.pm = pm_ptr(&imx616_pm_ops),
	},
	.probe = imx616_probe,
	.remove = imx616_remove,
};
module_i2c_driver(imx616_i2c_driver);

MODULE_DESCRIPTION("Sony IMX616 image sensor driver");
MODULE_LICENSE("GPL");
