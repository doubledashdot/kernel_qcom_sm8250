// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 Samsung S20 FE (r8q) mainline bring-up
 *
 * V4L2 subdev driver for Samsung S5K3L6 13MP raw camera sensor.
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
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K3L6_MCLK_FREQ_19P2MHZ	19200000
#define S5K3L6_LINK_FREQ_569P6MHZ	569600000ULL
#define S5K3L6_DATA_LANES		4
/* Sensor pixel clock from the stock sensormodule mode table. */
#define S5K3L6_PIXEL_RATE		478000000ULL

#define S5K3L6_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K3L6_CHIP_ID			0x30c6

#define S5K3L6_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5K3L6_MODE_STANDBY		0x00
#define S5K3L6_MODE_STREAMING		0x01

#define S5K3L6_REG_ORIENTATION		CCI_REG8(0x0101)
#define S5K3L6_HFLIP			BIT(0)
#define S5K3L6_VFLIP			BIT(1)

#define S5K3L6_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K3L6_EXPOSURE_MIN		4
#define S5K3L6_EXPOSURE_STEP		1
#define S5K3L6_EXPOSURE_MARGIN		8

#define S5K3L6_REG_AGAIN		CCI_REG16(0x0204)
#define S5K3L6_AGAIN_MIN		32
#define S5K3L6_AGAIN_MAX		512
#define S5K3L6_AGAIN_STEP		1
#define S5K3L6_AGAIN_DEFAULT		32

#define S5K3L6_REG_DGAIN		CCI_REG16(0x020e)
#define S5K3L6_DGAIN_MIN		256
#define S5K3L6_DGAIN_MAX		768
#define S5K3L6_DGAIN_STEP		1
#define S5K3L6_DGAIN_DEFAULT		256

#define S5K3L6_REG_VTS			CCI_REG16(0x0340)
#define S5K3L6_VTS_MAX			0xffff

#define S5K3L6_REG_TEST_PATTERN		CCI_REG16(0x0600)
#define S5K3L6_REG_STREAM_SYNC		CCI_REG16(0x3c1e)

#define S5K3L6_NATIVE_WIDTH		4208
#define S5K3L6_NATIVE_HEIGHT		3120

#define to_s5k3l6(_sd) container_of_const(_sd, struct s5k3l6, sd)

static const s64 s5k3l6_link_freq_menu[] = {
	S5K3L6_LINK_FREQ_569P6MHZ,
};

static const u32 s5k3l6_mbus_formats[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
};

static const char * const s5k3l6_test_pattern_menu[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey colour bars",
	"PN9",
};

static const char * const s5k3l6_supply_names[] = {
	"vddio",
	"avdd",
	"dvdd",
};

struct s5k3l6_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k3l6_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 exposure_def;
	struct v4l2_rect crop;
	struct s5k3l6_reg_list reg_list;
};

struct s5k3l6 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5k3l6_supply_names)];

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

	const struct s5k3l6_mode *cur_mode;
};

static const struct cci_reg_sequence s5k3l6_init_regs[] = {
	{ CCI_REG16(0x306a), 0x2f4c },
	{ CCI_REG16(0x306c), 0xca01 },
	{ CCI_REG16(0x307a), 0x0d20 },
	{ CCI_REG16(0x309e), 0x002d },
	{ CCI_REG16(0x3072), 0x0013 },
	{ CCI_REG16(0x3074), 0x0977 },
	{ CCI_REG16(0x3076), 0x9411 },
	{ CCI_REG16(0x3024), 0x0016 },
	{ CCI_REG16(0x3002), 0x0e00 },
	{ CCI_REG16(0x3006), 0x1000 },
	{ CCI_REG16(0x300a), 0x0c00 },
	{ CCI_REG16(0x3018), 0xc500 },
	{ CCI_REG16(0x303a), 0x0204 },
	{ CCI_REG16(0x3266), 0x0001 },
	{ CCI_REG16(0x38da), 0x000a },
	{ CCI_REG16(0x38dc), 0x000b },
	{ CCI_REG16(0x38d6), 0x000a },
	{ CCI_REG16(0x3070), 0x3d00 },
	{ CCI_REG16(0x3084), 0x1314 },
	{ CCI_REG16(0x3086), 0x0ce7 },
	{ CCI_REG16(0x3004), 0x0800 },
	{ CCI_REG16(0x3c08), 0xffff },
};

static const struct cci_reg_sequence s5k3l6_4000x3000_regs[] = {
	{ CCI_REG16(0x314a), 0x5f00 },
	{ CCI_REG16(0x3064), 0xffcf },
	{ CCI_REG16(0x3066), 0x7e00 },
	{ CCI_REG16(0x309c), 0x0640 },
	{ CCI_REG16(0x380c), 0x001a },
	{ CCI_REG16(0x32b2), 0x0000 },
	{ CCI_REG16(0x32b4), 0x0000 },
	{ CCI_REG16(0x32b6), 0x0000 },
	{ CCI_REG16(0x32b8), 0x0000 },
	{ CCI_REG16(0x3090), 0x8800 },
	{ CCI_REG16(0x3238), 0x000c },
	{ CCI_REG16(0x0100), 0x0000 },
	{ CCI_REG16(0x0344), 0x0070 },
	{ CCI_REG16(0x0348), 0x100f },
	{ CCI_REG16(0x0346), 0x0044 },
	{ CCI_REG16(0x034a), 0x0bfb },
	{ CCI_REG16(0x034c), 0x0fa0 },
	{ CCI_REG16(0x034e), 0x0bb8 },
	{ CCI_REG16(0x0202), 0x03de },
	{ CCI_REG16(0x3400), 0x0000 },
	{ CCI_REG16(0x3402), 0x4e42 },
	{ CCI_REG16(0x0136), 0x1333 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x0306), 0x0070 },
	{ CCI_REG16(0x030c), 0x0003 },
	{ CCI_REG16(0x030e), 0x0059 },
	{ CCI_REG16(0x3c16), 0x0000 },
	{ CCI_REG16(0x0342), 0x1320 },
	{ CCI_REG16(0x0340), 0x0cb5 },
	{ CCI_REG16(0x0900), 0x0000 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x3452), 0x0000 },
	{ CCI_REG16(0x345a), 0x0000 },
	{ CCI_REG16(0x345c), 0x0000 },
	{ CCI_REG16(0x345e), 0x0000 },
	{ CCI_REG16(0x3460), 0x0000 },
	{ CCI_REG16(0x38c4), 0x0009 },
	{ CCI_REG16(0x38d8), 0x0028 },
	{ CCI_REG16(0x38da), 0x000a },
	{ CCI_REG16(0x38dc), 0x000a },
	{ CCI_REG16(0x38c2), 0x0009 },
	{ CCI_REG16(0x38c0), 0x000e },
	{ CCI_REG16(0x38d6), 0x0009 },
	{ CCI_REG16(0x38d4), 0x0008 },
	{ CCI_REG16(0x38b0), 0x000e },
	{ CCI_REG16(0x3932), 0x1000 },
	{ CCI_REG16(0x0820), 0x0473 },
	{ CCI_REG16(0x3c34), 0x0008 },
	{ CCI_REG16(0x3c36), 0x3800 },
	{ CCI_REG16(0x3c38), 0x0020 },
	{ CCI_REG16(0x393e), 0x4000 },
	{ CCI_REG16(0x3892), 0x3600 },
	{ CCI_REG16(0x3c1e), 0x0100 },
};

static const struct cci_reg_sequence s5k3l6_4000x2256_regs[] = {
	{ CCI_REG16(0x314a), 0x5f00 },
	{ CCI_REG16(0x3064), 0xffcf },
	{ CCI_REG16(0x3066), 0x7e00 },
	{ CCI_REG16(0x309c), 0x0640 },
	{ CCI_REG16(0x380c), 0x001a },
	{ CCI_REG16(0x32b2), 0x0000 },
	{ CCI_REG16(0x32b4), 0x0000 },
	{ CCI_REG16(0x32b6), 0x0000 },
	{ CCI_REG16(0x32b8), 0x0000 },
	{ CCI_REG16(0x3090), 0x8800 },
	{ CCI_REG16(0x3238), 0x000c },
	{ CCI_REG16(0x0100), 0x0000 },
	{ CCI_REG16(0x0344), 0x0070 },
	{ CCI_REG16(0x0348), 0x100f },
	{ CCI_REG16(0x0346), 0x01b8 },
	{ CCI_REG16(0x034a), 0x0a87 },
	{ CCI_REG16(0x034c), 0x0fa0 },
	{ CCI_REG16(0x034e), 0x08d0 },
	{ CCI_REG16(0x0202), 0x03de },
	{ CCI_REG16(0x3400), 0x0000 },
	{ CCI_REG16(0x3402), 0x4e42 },
	{ CCI_REG16(0x0136), 0x1333 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x0306), 0x0070 },
	{ CCI_REG16(0x030c), 0x0003 },
	{ CCI_REG16(0x030e), 0x0059 },
	{ CCI_REG16(0x3c16), 0x0000 },
	{ CCI_REG16(0x0342), 0x1320 },
	{ CCI_REG16(0x0340), 0x0cb5 },
	{ CCI_REG16(0x0900), 0x0000 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x3452), 0x0000 },
	{ CCI_REG16(0x345a), 0x0000 },
	{ CCI_REG16(0x345c), 0x0000 },
	{ CCI_REG16(0x345e), 0x0000 },
	{ CCI_REG16(0x3460), 0x0000 },
	{ CCI_REG16(0x38c4), 0x0009 },
	{ CCI_REG16(0x38d8), 0x0028 },
	{ CCI_REG16(0x38da), 0x000a },
	{ CCI_REG16(0x38dc), 0x000a },
	{ CCI_REG16(0x38c2), 0x0009 },
	{ CCI_REG16(0x38c0), 0x000e },
	{ CCI_REG16(0x38d6), 0x0009 },
	{ CCI_REG16(0x38d4), 0x0008 },
	{ CCI_REG16(0x38b0), 0x000e },
	{ CCI_REG16(0x3932), 0x1000 },
	{ CCI_REG16(0x0820), 0x0473 },
	{ CCI_REG16(0x3c34), 0x0008 },
	{ CCI_REG16(0x3c36), 0x3800 },
	{ CCI_REG16(0x3c38), 0x0020 },
	{ CCI_REG16(0x393e), 0x4000 },
	{ CCI_REG16(0x3892), 0x3600 },
	{ CCI_REG16(0x3c1e), 0x0100 },
};

static const struct cci_reg_sequence s5k3l6_992x744_regs[] = {
	{ CCI_REG16(0x314a), 0x5f00 },
	{ CCI_REG16(0x3064), 0xffcf },
	{ CCI_REG16(0x3066), 0x7e00 },
	{ CCI_REG16(0x309c), 0x0640 },
	{ CCI_REG16(0x380c), 0x0040 },
	{ CCI_REG16(0x32b2), 0x0006 },
	{ CCI_REG16(0x32b4), 0x0006 },
	{ CCI_REG16(0x32b6), 0x0006 },
	{ CCI_REG16(0x32b8), 0x0006 },
	{ CCI_REG16(0x3090), 0x8000 },
	{ CCI_REG16(0x3238), 0x000a },
	{ CCI_REG16(0x0100), 0x0000 },
	{ CCI_REG16(0x0344), 0x0080 },
	{ CCI_REG16(0x0348), 0x0fff },
	{ CCI_REG16(0x0346), 0x0050 },
	{ CCI_REG16(0x034a), 0x0bef },
	{ CCI_REG16(0x034c), 0x03e0 },
	{ CCI_REG16(0x034e), 0x02e8 },
	{ CCI_REG16(0x0202), 0x0329 },
	{ CCI_REG16(0x3400), 0x0000 },
	{ CCI_REG16(0x3402), 0x4e46 },
	{ CCI_REG16(0x0136), 0x1333 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x0306), 0x0070 },
	{ CCI_REG16(0x030c), 0x0003 },
	{ CCI_REG16(0x030e), 0x0059 },
	{ CCI_REG16(0x3c16), 0x0000 },
	{ CCI_REG16(0x0342), 0x1320 },
	{ CCI_REG16(0x0340), 0x032d },
	{ CCI_REG16(0x0900), 0x0144 },
	{ CCI_REG16(0x0386), 0x0007 },
	{ CCI_REG16(0x3452), 0x0000 },
	{ CCI_REG16(0x345a), 0x0000 },
	{ CCI_REG16(0x345c), 0x0000 },
	{ CCI_REG16(0x345e), 0x0000 },
	{ CCI_REG16(0x3460), 0x0000 },
	{ CCI_REG16(0x38c4), 0x0009 },
	{ CCI_REG16(0x38d8), 0x0028 },
	{ CCI_REG16(0x38da), 0x000a },
	{ CCI_REG16(0x38dc), 0x000a },
	{ CCI_REG16(0x38c2), 0x0009 },
	{ CCI_REG16(0x38c0), 0x000e },
	{ CCI_REG16(0x38d6), 0x0009 },
	{ CCI_REG16(0x38d4), 0x0008 },
	{ CCI_REG16(0x38b0), 0x000e },
	{ CCI_REG16(0x3932), 0x1000 },
	{ CCI_REG16(0x0820), 0x0473 },
	{ CCI_REG16(0x3c34), 0x0008 },
	{ CCI_REG16(0x3c36), 0x3800 },
	{ CCI_REG16(0x3c38), 0x0020 },
	{ CCI_REG16(0x393e), 0x4000 },
	{ CCI_REG16(0x3892), 0x3600 },
	{ CCI_REG16(0x3c1e), 0x0100 },
};

static const struct s5k3l6_mode s5k3l6_supported_modes[] = {
	{
		.width = 4000,
		.height = 3000,
		.hts = 4896,
		.vts = 3253,
		.exposure_def = 0x03de,
		.crop = { 0x70, 0x44, 4000, 3000 },
		.reg_list = {
			.regs = s5k3l6_4000x3000_regs,
			.num_regs = ARRAY_SIZE(s5k3l6_4000x3000_regs),
		},
	},
	{
		.width = 4000,
		.height = 2256,
		.hts = 4896,
		.vts = 3253,
		.exposure_def = 0x03de,
		.crop = { 0x70, 0x1b8, 4000, 2256 },
		.reg_list = {
			.regs = s5k3l6_4000x2256_regs,
			.num_regs = ARRAY_SIZE(s5k3l6_4000x2256_regs),
		},
	},
	{
		.width = 992,
		.height = 744,
		.hts = 4896,
		.vts = 813,
		.exposure_def = 0x0329,
		.crop = { 0x80, 0x50, 3968, 2976 },
		.reg_list = {
			.regs = s5k3l6_992x744_regs,
			.num_regs = ARRAY_SIZE(s5k3l6_992x744_regs),
		},
	},
};

static u32 s5k3l6_get_format_code(struct s5k3l6 *s5k3l6)
{
	unsigned int idx;

	idx = (s5k3l6->vflip->val ? 2 : 0) | (s5k3l6->hflip->val ? 1 : 0);

	return s5k3l6_mbus_formats[idx];
}

static void s5k3l6_update_pad_format(struct s5k3l6 *s5k3l6,
				     const struct s5k3l6_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k3l6_get_format_code(s5k3l6);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k3l6_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3l6 *s5k3l6 = container_of(ctrl->handler, struct s5k3l6,
					     ctrl_handler);
	const struct s5k3l6_mode *mode = s5k3l6->cur_mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - S5K3L6_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k3l6->exposure,
					 S5K3L6_EXPOSURE_MIN, exposure_max,
					 S5K3L6_EXPOSURE_STEP,
					 min_t(s64, mode->exposure_def,
					       exposure_max));
	}

	if (!pm_runtime_get_if_active(s5k3l6->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k3l6->regmap, S5K3L6_REG_AGAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(s5k3l6->regmap, S5K3L6_REG_DGAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k3l6->regmap, S5K3L6_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k3l6->regmap, S5K3L6_REG_VTS,
				ctrl->val + mode->height, NULL);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = cci_write(s5k3l6->regmap, S5K3L6_REG_ORIENTATION,
				(s5k3l6->vflip->val ? S5K3L6_VFLIP : 0) |
				(s5k3l6->hflip->val ? S5K3L6_HFLIP : 0), NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5k3l6->regmap, S5K3L6_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s5k3l6->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k3l6_ctrl_ops = {
	.s_ctrl = s5k3l6_set_ctrl,
};

static int s5k3l6_init_controls(struct s5k3l6 *s5k3l6)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5k3l6->ctrl_handler;
	const struct s5k3l6_mode *mode = s5k3l6->cur_mode;
	struct v4l2_fwnode_device_properties props;
	s64 pixel_rate, hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 10);

	s5k3l6->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &s5k3l6_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k3l6_link_freq_menu) - 1,
						   0, s5k3l6_link_freq_menu);
	if (s5k3l6->link_freq)
		s5k3l6->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	pixel_rate = S5K3L6_PIXEL_RATE;
	s5k3l6->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l6_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       pixel_rate, pixel_rate, 1,
					       pixel_rate);

	hblank = mode->hts - mode->width;
	s5k3l6->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l6_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (s5k3l6->hblank)
		s5k3l6->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k3l6->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l6_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K3L6_VTS_MAX - mode->height, 1,
					   vblank);

	exposure_max = mode->vts - S5K3L6_EXPOSURE_MARGIN;
	s5k3l6->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l6_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K3L6_EXPOSURE_MIN, exposure_max,
					     S5K3L6_EXPOSURE_STEP,
					     mode->exposure_def);

	v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l6_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K3L6_AGAIN_MIN, S5K3L6_AGAIN_MAX,
			  S5K3L6_AGAIN_STEP, S5K3L6_AGAIN_DEFAULT);

	v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l6_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  S5K3L6_DGAIN_MIN, S5K3L6_DGAIN_MAX,
			  S5K3L6_DGAIN_STEP, S5K3L6_DGAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &s5k3l6_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k3l6_test_pattern_menu) - 1,
				     0, 0, s5k3l6_test_pattern_menu);

	s5k3l6->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l6_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5k3l6->hflip)
		s5k3l6->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5k3l6->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l6_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k3l6->vflip)
		s5k3l6->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(s5k3l6->dev, &props);
	if (ret)
		goto err_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &s5k3l6_ctrl_ops,
					      &props);
	if (ret)
		goto err_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto err_free_hdlr;
	}

	s5k3l6->sd.ctrl_handler = ctrl_hdlr;

	return 0;

err_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	return ret;
}

static int s5k3l6_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);
	const struct s5k3l6_reg_list *reg_list = &s5k3l6->cur_mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(s5k3l6->dev);
	if (ret < 0)
		return ret;

	cci_multi_reg_write(s5k3l6->regmap, s5k3l6_init_regs,
			    ARRAY_SIZE(s5k3l6_init_regs), &ret);
	cci_multi_reg_write(s5k3l6->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(s5k3l6->sd.ctrl_handler);
	if (ret)
		goto err_put;

	cci_write(s5k3l6->regmap, S5K3L6_REG_MODE_SELECT,
		  S5K3L6_MODE_STREAMING, &ret);
	cci_write(s5k3l6->regmap, S5K3L6_REG_STREAM_SYNC, 0x0000, &ret);
	if (ret)
		goto err_put;

	return 0;

err_put:
	dev_err(s5k3l6->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k3l6->dev);
	return ret;
}

static int s5k3l6_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);
	int ret;

	ret = cci_write(s5k3l6->regmap, S5K3L6_REG_MODE_SELECT,
			S5K3L6_MODE_STANDBY, NULL);
	if (ret)
		dev_err(s5k3l6->dev, "failed to stop streaming: %d\n", ret);

	usleep_range(20000, 21000);
	pm_runtime_put_autosuspend(s5k3l6->dev);

	return ret;
}

static int s5k3l6_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);
	const struct s5k3l6_mode *mode;
	s64 hblank, vblank, exposure_max;

	mode = v4l2_find_nearest_size(s5k3l6_supported_modes,
				      ARRAY_SIZE(s5k3l6_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k3l6_update_pad_format(s5k3l6, mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k3l6->cur_mode == mode)
		goto set_format;

	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(s5k3l6->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(s5k3l6->vblank, vblank,
				 S5K3L6_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(s5k3l6->vblank, vblank);

	exposure_max = mode->vts - S5K3L6_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(s5k3l6->exposure, S5K3L6_EXPOSURE_MIN,
				 exposure_max, S5K3L6_EXPOSURE_STEP,
				 mode->exposure_def);
	__v4l2_ctrl_s_ctrl(s5k3l6->exposure, mode->exposure_def);

	if (s5k3l6->sd.ctrl_handler->error)
		return s5k3l6->sd.ctrl_handler->error;

	s5k3l6->cur_mode = mode;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int s5k3l6_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);

	if (code->index > 0)
		return -EINVAL;

	code->code = s5k3l6_get_format_code(s5k3l6);

	return 0;
}

static int s5k3l6_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);

	if (fse->index >= ARRAY_SIZE(s5k3l6_supported_modes))
		return -EINVAL;

	if (fse->code != s5k3l6_get_format_code(s5k3l6))
		return -EINVAL;

	fse->min_width = s5k3l6_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k3l6_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k3l6_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = s5k3l6->cur_mode->crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K3L6_NATIVE_WIDTH;
		sel->r.height = S5K3L6_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k3l6_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);
	unsigned int i;

	if (fie->code != s5k3l6_get_format_code(s5k3l6) || fie->index >= 32)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(s5k3l6_supported_modes); i++) {
		const struct s5k3l6_mode *mode = &s5k3l6_supported_modes[i];
		u32 line_rate, divisor;
		u64 vts;

		if (fie->width != mode->width || fie->height != mode->height)
			continue;

		line_rate = DIV_ROUND_CLOSEST_ULL(S5K3L6_PIXEL_RATE,
						  mode->hts);
		vts = (u64)mode->vts << fie->index;
		if (fie->index && vts * 15 > line_rate)
			return -EINVAL;

		divisor = gcd((u32)vts, line_rate);
		fie->interval.numerator = vts / divisor;
		fie->interval.denominator = line_rate / divisor;
		return 0;
	}

	return -EINVAL;
}

static int s5k3l6_get_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);
	const struct s5k3l6_mode *mode = s5k3l6->cur_mode;
	u32 line_rate, vts, divisor;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	line_rate = DIV_ROUND_CLOSEST_ULL(S5K3L6_PIXEL_RATE, mode->hts);
	vts = mode->height + s5k3l6->vblank->val;
	divisor = gcd(vts, line_rate);
	fi->interval.numerator = vts / divisor;
	fi->interval.denominator = line_rate / divisor;

	return 0;
}

static int s5k3l6_set_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);
	const struct s5k3l6_mode *mode = s5k3l6->cur_mode;
	u64 denominator, vts;
	int ret;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE ||
	    !fi->interval.numerator || !fi->interval.denominator)
		return -EINVAL;

	denominator = (u64)mode->hts * fi->interval.denominator;
	vts = mul_u64_add_u64_div_u64(S5K3L6_PIXEL_RATE,
				      fi->interval.numerator,
				      denominator / 2, denominator);
	vts = clamp_t(u64, vts, mode->vts, S5K3L6_VTS_MAX);

	ret = __v4l2_ctrl_s_ctrl(s5k3l6->vblank, vts - mode->height);
	if (ret)
		return ret;

	return s5k3l6_get_frame_interval(sd, state, fi);
}

static int s5k3l6_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = s5k3l6->cur_mode->width,
			.height = s5k3l6->cur_mode->height,
		},
	};

	return s5k3l6_set_pad_format(sd, NULL, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k3l6_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k3l6_pad_ops = {
	.set_fmt = s5k3l6_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k3l6_get_selection,
	.enum_mbus_code = s5k3l6_enum_mbus_code,
	.enum_frame_size = s5k3l6_enum_frame_size,
	.enum_frame_interval = s5k3l6_enum_frame_interval,
	.get_frame_interval = s5k3l6_get_frame_interval,
	.set_frame_interval = s5k3l6_set_frame_interval,
	.enable_streams = s5k3l6_enable_streams,
	.disable_streams = s5k3l6_disable_streams,
};

static const struct v4l2_subdev_ops s5k3l6_subdev_ops = {
	.video = &s5k3l6_video_ops,
	.pad = &s5k3l6_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3l6_internal_ops = {
	.init_state = s5k3l6_init_state,
};

static const struct media_entity_operations s5k3l6_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k3l6_identify_module(struct s5k3l6 *s5k3l6)
{
	u64 val;
	int ret;

	ret = cci_read(s5k3l6->regmap, S5K3L6_REG_CHIP_ID, &val, NULL);
	if (ret)
		return ret;

	if (val != S5K3L6_CHIP_ID) {
		dev_err(s5k3l6->dev, "chip id mismatch: 0x%x != 0x%llx\n",
			S5K3L6_CHIP_ID, val);
		return -ENXIO;
	}

	return 0;
}

static int s5k3l6_check_hwcfg(struct s5k3l6 *s5k3l6)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k3l6->dev);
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

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K3L6_DATA_LANES) {
		dev_err(s5k3l6->dev, "invalid number of CSI2 data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto err_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k3l6->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k3l6_link_freq_menu,
				       ARRAY_SIZE(s5k3l6_link_freq_menu),
				       &link_freq_bitmap);

err_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int s5k3l6_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(s5k3l6->supplies),
				    s5k3l6->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(s5k3l6->clk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(s5k3l6->supplies),
				       s5k3l6->supplies);
		return ret;
	}

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(s5k3l6->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;
}

static int s5k3l6_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);

	gpiod_set_value_cansleep(s5k3l6->reset_gpio, 1);
	clk_disable_unprepare(s5k3l6->clk);
	regulator_bulk_disable(ARRAY_SIZE(s5k3l6->supplies), s5k3l6->supplies);

	return 0;
}

static const struct dev_pm_ops s5k3l6_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k3l6_power_off, s5k3l6_power_on, NULL)
};

static int s5k3l6_probe(struct i2c_client *client)
{
	struct s5k3l6 *s5k3l6;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5k3l6 = devm_kzalloc_obj(&client->dev, *s5k3l6);
	if (!s5k3l6)
		return -ENOMEM;

	s5k3l6->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5k3l6->sd, client, &s5k3l6_subdev_ops);

	s5k3l6->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k3l6->regmap))
		return dev_err_probe(s5k3l6->dev, PTR_ERR(s5k3l6->regmap),
				     "failed to init CCI\n");

	s5k3l6->clk = devm_v4l2_sensor_clk_get(s5k3l6->dev, NULL);
	if (IS_ERR(s5k3l6->clk))
		return dev_err_probe(s5k3l6->dev, PTR_ERR(s5k3l6->clk),
				     "failed to get MCLK\n");

	freq = clk_get_rate(s5k3l6->clk);
	if (freq < S5K3L6_MCLK_FREQ_19P2MHZ - 100000 ||
	    freq > S5K3L6_MCLK_FREQ_19P2MHZ + 100000)
		return dev_err_probe(s5k3l6->dev, -EINVAL,
				     "unsupported MCLK rate: %lu\n", freq);

	s5k3l6->reset_gpio = devm_gpiod_get_optional(s5k3l6->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k3l6->reset_gpio))
		return dev_err_probe(s5k3l6->dev, PTR_ERR(s5k3l6->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(s5k3l6_supply_names); i++)
		s5k3l6->supplies[i].supply = s5k3l6_supply_names[i];

	ret = devm_regulator_bulk_get(s5k3l6->dev, ARRAY_SIZE(s5k3l6->supplies),
				      s5k3l6->supplies);
	if (ret)
		return dev_err_probe(s5k3l6->dev, ret,
				     "failed to get supplies\n");

	ret = s5k3l6_check_hwcfg(s5k3l6);
	if (ret)
		return ret;

	ret = s5k3l6_power_on(s5k3l6->dev);
	if (ret)
		return dev_err_probe(s5k3l6->dev, ret, "failed to power on\n");

	ret = s5k3l6_identify_module(s5k3l6);
	if (ret) {
		dev_err(s5k3l6->dev, "failed to find sensor: %d\n", ret);
		goto err_power_off;
	}

	s5k3l6->cur_mode = &s5k3l6_supported_modes[0];
	ret = s5k3l6_init_controls(s5k3l6);
	if (ret)
		goto err_power_off;

	s5k3l6->sd.state_lock = s5k3l6->ctrl_handler.lock;
	s5k3l6->sd.internal_ops = &s5k3l6_internal_ops;
	s5k3l6->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k3l6->sd.entity.ops = &s5k3l6_subdev_entity_ops;
	s5k3l6->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k3l6->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k3l6->sd.entity, 1, &s5k3l6->pad);
	if (ret)
		goto err_ctrl_free;

	ret = v4l2_subdev_init_finalize(&s5k3l6->sd);
	if (ret < 0)
		goto err_media_cleanup;

	pm_runtime_set_active(s5k3l6->dev);
	pm_runtime_enable(s5k3l6->dev);

	ret = v4l2_async_register_subdev_sensor(&s5k3l6->sd);
	if (ret < 0)
		goto err_subdev_cleanup;

	pm_runtime_set_autosuspend_delay(s5k3l6->dev, 1000);
	pm_runtime_use_autosuspend(s5k3l6->dev);
	pm_runtime_idle(s5k3l6->dev);

	return 0;

err_subdev_cleanup:
	v4l2_subdev_cleanup(&s5k3l6->sd);
	pm_runtime_disable(s5k3l6->dev);
	pm_runtime_set_suspended(s5k3l6->dev);
err_media_cleanup:
	media_entity_cleanup(&s5k3l6->sd.entity);
err_ctrl_free:
	v4l2_ctrl_handler_free(s5k3l6->sd.ctrl_handler);
err_power_off:
	s5k3l6_power_off(s5k3l6->dev);
	return ret;
}

static void s5k3l6_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3l6 *s5k3l6 = to_s5k3l6(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(s5k3l6->dev);
	if (!pm_runtime_status_suspended(s5k3l6->dev)) {
		s5k3l6_power_off(s5k3l6->dev);
		pm_runtime_set_suspended(s5k3l6->dev);
	}
}

static const struct of_device_id s5k3l6_of_match[] = {
	{ .compatible = "samsung,s5k3l6" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k3l6_of_match);

static struct i2c_driver s5k3l6_i2c_driver = {
	.driver = {
		.name = "s5k3l6",
		.of_match_table = s5k3l6_of_match,
		.pm = pm_ptr(&s5k3l6_pm_ops),
	},
	.probe = s5k3l6_probe,
	.remove = s5k3l6_remove,
};
module_i2c_driver(s5k3l6_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K3L6 image sensor driver");
MODULE_LICENSE("GPL");
