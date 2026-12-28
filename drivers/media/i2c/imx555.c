// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for the Sony IMX555 CMOS image sensor (Samsung r8q rear wide).
 *
 * Register tables were extracted from the stock CamX sensormodule blob
 * (com.samsung.sensormodule.0_0_sony_imx555.bin) with the parser in
 * extract_sensormodule.py; see imx555-regs.h and README-imx555.md.
 *
 * The revision register selects the initialization table. Revisions
 * 32 and 33 share the same register sequence.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gcd.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/videodev2.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "imx555-regs.h"

#define IMX555_REG_REVISION	CCI_REG8(0x0018)
#define IMX555_REG_MODE		CCI_REG8(0x0100)
#define IMX555_REG_GROUP_HOLD	CCI_REG8(0x0104)
#define IMX555_REG_EXPOSURE	CCI_REG16(0x0202)
#define IMX555_REG_ANALOG_GAIN	CCI_REG16(0x0204)
#define IMX555_REG_SHORT_EXPOSURE	CCI_REG16(0x0224)
#define IMX555_REG_VTS		CCI_REG16(0x0340)
#define IMX555_REG_HTS		CCI_REG16(0x0342)

/* Linear 1/16x units, 16 = 1x .. 128 = 8x; reg encodes 1024/(1024-reg). */
#define IMX555_AGAIN_MIN	16
#define IMX555_AGAIN_MAX	128
#define IMX555_AGAIN_REG_MAX	896

/* RAW10 at 2394 Mpixel/s over three C-PHY trios, 16 bits per 7 symbols. */
#define IMX555_LINK_FREQ	1745625000LL

static int imx555_sensor_version;
module_param_named(sensor_version, imx555_sensor_version, int, 0644);
MODULE_PARM_DESC(sensor_version,
		 "Override sensor revision (0 = auto, 21, 32, 33 or 48)");

static bool imx555_binned_only;
module_param_named(binned_only, imx555_binned_only, bool, 0644);
MODULE_PARM_DESC(binned_only,
		 "Offer only binned sizes (change before camera discovery)");

static const char *const imx555_supply_names[] = {
	"avdd",	/* 2.8 V analog (board fixed LDO via GPIO32 on r8q) */
	"dvdd",	/* 1.1 V digital core (PM8150L LDO2 on r8q) */
	"dovdd", /* 1.8 V I/O (PM8150L LDO7 on r8q) */
};

struct imx555_mode {
	u32 width;
	u32 height;
	u32 hts;	/* line length in sensor timing units (reg 0x0342) */
	u32 vts;	/* frame length in sensor timing units (reg 0x0340) */
	u64 pixel_rate;	/* hts * vts * fps, keeps line time consistent */
	u32 fps;	/* nominal frame rate at default vblank */
	u32 exposure_offset; /* vts - max exposure, from the stock table */
	bool dual_exposure;
	u8 revision;	/* the only sensor revision with this mode, or 0 */
	const struct cci_reg_sequence *regs;
	u32 num_regs;
	const struct imx555_mode *fast;	/* same image at a higher frame rate */
};

/* Keep the binned modes together at the end of the table. */
#define IMX555_FIRST_BINNED_MODE 2

static const struct imx555_mode imx555_mode_uhd120 = {
	.width = 4032, .height = 2268,
	.hts = 11440, .vts = 3188,
	.pixel_rate = 11440ULL * 3188 * 120,
	.fps = 120, .exposure_offset = 32,
	.dual_exposure = true,
	.revision = 48,
	.regs = imx555_mode_4032x2268_120fps,
	.num_regs = ARRAY_SIZE(imx555_mode_4032x2268_120fps),
};

static const struct imx555_mode imx555_mode_uhd60 = {
	.width = 4032, .height = 2268,
	.hts = 11440, .vts = 6376,
	.pixel_rate = 11440ULL * 6376 * 60,
	.fps = 60, .exposure_offset = 32,
	.dual_exposure = true,
	.regs = imx555_mode_4032x2268_60fps,
	.num_regs = ARRAY_SIZE(imx555_mode_4032x2268_60fps),
	.fast = &imx555_mode_uhd120,
};

static const struct imx555_mode imx555_modes[] = {
	{
		.width = 4032, .height = 3024,
		.hts = 11440, .vts = 12752,
		.pixel_rate = 11440ULL * 12752 * 30,
		.fps = 30, .exposure_offset = 32,
		.dual_exposure = true,
		.regs = imx555_mode_4032x3024,
		.num_regs = ARRAY_SIZE(imx555_mode_4032x3024),
	},
	{
		.width = 4032, .height = 2268,
		.hts = 11440, .vts = 12752,
		.pixel_rate = 11440ULL * 12752 * 30,
		.fps = 30, .exposure_offset = 32,
		.dual_exposure = true,
		.regs = imx555_mode_4032x2268,
		.num_regs = ARRAY_SIZE(imx555_mode_4032x2268),
		.fast = &imx555_mode_uhd60,
	},
	[IMX555_FIRST_BINNED_MODE] = {
		/*
		 * Binned 240 fps stock mode (blob mode 23).  The 960 fps
		 * sibling (mode 22) was not used: its x_output_size is
		 * 1008 and its data rate exceeds the CSI-2 link.
		 */
		.width = 2016, .height = 1134,
		.hts = 6496, .vts = 2804,
		.pixel_rate = 6496ULL * 2804 * 240,
		.fps = 240, .exposure_offset = 32,
		.regs = imx555_mode_2016x1134,
		.num_regs = ARRAY_SIZE(imx555_mode_2016x1134),
	},
	{
		.width = 1008, .height = 756,
		.hts = 22432, .vts = 1624,
		.pixel_rate = 22432ULL * 1624 * 120,
		.fps = 120, .exposure_offset = 96,
		.regs = imx555_mode_1008x756,
		.num_regs = ARRAY_SIZE(imx555_mode_1008x756),
	},
};

static unsigned int imx555_first_mode(void)
{
	return READ_ONCE(imx555_binned_only) ? IMX555_FIRST_BINNED_MODE : 0;
}

struct imx555 {
	u8 revision;
	struct v4l2_mbus_config_mipi_csi2 csi2;
	struct device *dev;
	struct clk *clk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx555_supply_names)];
	struct gpio_desc *reset;
	struct gpio_desc *enable;
	struct regmap *regmap;

	struct v4l2_subdev subdev;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *pixel_rate;

	const struct imx555_mode *mode;
	bool streaming;
};

static inline struct imx555 *to_imx555(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx555, subdev);
}

static int imx555_set_exposure(struct imx555 *sensor, u32 exposure)
{
	struct regmap *map = sensor->regmap;
	int ret, release;

	if (!sensor->mode->dual_exposure)
		return cci_write(map, IMX555_REG_EXPOSURE, exposure, NULL);

	/*
	 * Full-resolution modes interleave two exposures in the Bayer
	 * mosaic. Keep them equal for a single SDR image and latch both
	 * on the same frame boundary.
	 */
	ret = cci_write(map, IMX555_REG_GROUP_HOLD, 1, NULL);
	if (ret)
		return ret;

	cci_write(map, IMX555_REG_EXPOSURE, exposure, &ret);
	cci_write(map, IMX555_REG_SHORT_EXPOSURE, exposure, &ret);
	release = cci_write(map, IMX555_REG_GROUP_HOLD, 0, NULL);

	return ret ?: release;
}

static u16 imx555_again_to_reg(s32 gain)
{
	u32 val = clamp_t(u32, gain, IMX555_AGAIN_MIN, IMX555_AGAIN_MAX);
	u32 reg = 1024 - DIV_ROUND_CLOSEST(1024 * IMX555_AGAIN_MIN, val);

	return min_t(u32, reg, IMX555_AGAIN_REG_MAX);
}

static int imx555_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx555 *sensor = container_of(ctrl->handler, struct imx555,
					     ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		u32 exposure_max = sensor->mode->height + ctrl->val -
				   sensor->mode->exposure_offset;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum,
					 exposure_max, sensor->exposure->step,
					 sensor->exposure->default_value);
	}

	if (IS_ENABLED(CONFIG_PM) && pm_runtime_get_if_in_use(sensor->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = imx555_set_exposure(sensor, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(sensor->regmap, IMX555_REG_ANALOG_GAIN,
				imx555_again_to_reg(ctrl->val), NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(sensor->regmap, IMX555_REG_VTS,
				sensor->mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_HBLANK:
		ret = cci_write(sensor->regmap, IMX555_REG_HTS,
				sensor->mode->width + ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);
	return ret;
}

static const struct v4l2_ctrl_ops imx555_ctrl_ops = {
	.s_ctrl = imx555_s_ctrl,
};

static void imx555_update_ctrl_ranges(struct imx555 *sensor)
{
	const struct imx555_mode *mode = sensor->mode;
	u32 vblank = mode->vts - mode->height;
	u32 hblank = mode->hts - mode->width;

	__v4l2_ctrl_modify_range(sensor->hblank, hblank, 0xffff - mode->width,
				 1, hblank);
	__v4l2_ctrl_modify_range(sensor->vblank, vblank, 0xffff - mode->height,
				 1, vblank);
	__v4l2_ctrl_modify_range(sensor->exposure, 1,
				 mode->vts - mode->exposure_offset, 1,
				 mode->vts - mode->exposure_offset);
	__v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate,
				 mode->pixel_rate, 1, mode->pixel_rate);
	__v4l2_ctrl_s_ctrl(sensor->hblank, hblank);
	__v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	__v4l2_ctrl_s_ctrl(sensor->exposure,
			   mode->vts - mode->exposure_offset);
}

static int imx555_ctrls_init(struct imx555 *sensor)
{
	struct v4l2_fwnode_device_properties props;
	static const s64 link_freqs[] = { IMX555_LINK_FREQ };
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret < 0)
		return ret;

	v4l2_ctrl_handler_init(&sensor->ctrls, 8);

	ctrl = v4l2_ctrl_new_int_menu(&sensor->ctrls, &imx555_ctrl_ops,
				      V4L2_CID_LINK_FREQ, 0, 0, link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->pixel_rate = v4l2_ctrl_new_std(&sensor->ctrls, NULL,
					       V4L2_CID_PIXEL_RATE,
					       sensor->mode->pixel_rate,
					       sensor->mode->pixel_rate, 1,
					       sensor->mode->pixel_rate);
	sensor->exposure = v4l2_ctrl_new_std(&sensor->ctrls, &imx555_ctrl_ops,
					     V4L2_CID_EXPOSURE, 1,
					     sensor->mode->vts -
					     sensor->mode->exposure_offset, 1,
					     sensor->mode->vts -
					     sensor->mode->exposure_offset);
	v4l2_ctrl_new_std(&sensor->ctrls, &imx555_ctrl_ops,
			  V4L2_CID_ANALOGUE_GAIN, IMX555_AGAIN_MIN,
			  IMX555_AGAIN_MAX, 1, IMX555_AGAIN_MIN);
	sensor->hblank = v4l2_ctrl_new_std(&sensor->ctrls, &imx555_ctrl_ops,
					   V4L2_CID_HBLANK, 0, 0xffff, 1, 0);
	sensor->vblank = v4l2_ctrl_new_std(&sensor->ctrls, &imx555_ctrl_ops,
					   V4L2_CID_VBLANK, 0, 0xffff, 1, 0);
	v4l2_ctrl_new_fwnode_properties(&sensor->ctrls, &imx555_ctrl_ops,
					&props);

	if (sensor->ctrls.error) {
		ret = sensor->ctrls.error;
		v4l2_ctrl_handler_free(&sensor->ctrls);
		return dev_err_probe(sensor->dev, ret, "failed to add controls\n");
	}
	sensor->subdev.ctrl_handler = &sensor->ctrls;
	mutex_lock(sensor->ctrls.lock);
	imx555_update_ctrl_ranges(sensor);
	mutex_unlock(sensor->ctrls.lock);
	return 0;
}

static const struct cci_reg_sequence *imx555_init_table(int revision, u32 *num_regs)
{
	switch (revision) {
	case 21:
		*num_regs = ARRAY_SIZE(imx555_init_ver21);
		return imx555_init_ver21;
	case 48:
		*num_regs = ARRAY_SIZE(imx555_init_ver48);
		return imx555_init_ver48;
	case 32:
	case 33:
		*num_regs = ARRAY_SIZE(imx555_init_ver33);
		return imx555_init_ver33;
	default:
		return NULL;
	}
}

static int imx555_revision(struct imx555 *sensor)
{
	return READ_ONCE(imx555_sensor_version) ?: sensor->revision;
}

static int imx555_setup(struct imx555 *sensor)
{
	const struct cci_reg_sequence *init;
	int revision = imx555_revision(sensor);
	u32 num_init;
	int ret = 0;

	init = imx555_init_table(revision, &num_init);
	if (!init) {
		dev_err_ratelimited(sensor->dev, "unsupported revision %d\n", revision);
		return -EINVAL;
	}

	dev_info(sensor->dev, "init table for sensorVersion %d (%u regs)\n",
		 revision, num_init);

	cci_multi_reg_write(sensor->regmap, init, num_init, &ret);
	cci_multi_reg_write(sensor->regmap, imx555_master,
			    ARRAY_SIZE(imx555_master), &ret);
	cci_multi_reg_write(sensor->regmap, sensor->mode->regs,
			    sensor->mode->num_regs, &ret);
	return ret;
}

static int imx555_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx555 *sensor = to_imx555(sd);
	struct v4l2_subdev_state *state;
	int ret;

	state = v4l2_subdev_lock_and_get_active_state(sd);

	if (!enable) {
		if (!sensor->streaming) {
			ret = 0;
			goto unlock;
		}
		sensor->streaming = false;
		ret = cci_write(sensor->regmap, IMX555_REG_MODE, 0, NULL);
		pm_runtime_put_autosuspend(sensor->dev);
		goto unlock;
	}

	if (sensor->streaming) {
		ret = 0;
		goto unlock;
	}

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0)
		goto unlock;

	ret = imx555_setup(sensor);
	if (ret)
		goto err_pm;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto err_pm;

	ret = cci_write(sensor->regmap, IMX555_REG_MODE, 1, NULL);
	if (ret)
		goto err_pm;
	sensor->streaming = true;

	dev_info(sensor->dev, "streaming %ux%u\n",
		 sensor->mode->width, sensor->mode->height);
unlock:
	v4l2_subdev_unlock_state(state);
	return ret;

err_pm:
	pm_runtime_put_sync(sensor->dev);
	goto unlock;
}

static int imx555_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	/* The sensor reports GRBG in the CCS pixel order register (0x0006). */
	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int imx555_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	unsigned int first = imx555_first_mode();
	const struct imx555_mode *mode;

	if (fse->index >= ARRAY_SIZE(imx555_modes) - first ||
	    fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	mode = &imx555_modes[first + fse->index];
	fse->min_width = fse->max_width = mode->width;
	fse->min_height = fse->max_height = mode->height;
	return 0;
}

/* The next faster variant of a mode that this sensor has, or NULL. */
static const struct imx555_mode *imx555_faster(struct imx555 *sensor,
					       const struct imx555_mode *mode)
{
	const struct imx555_mode *fast = mode->fast;

	if (fast && fast->revision && fast->revision != imx555_revision(sensor))
		return NULL;
	return fast;
}

static int imx555_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	struct imx555 *sensor = to_imx555(sd);
	unsigned int i;

	if (fie->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	for (i = imx555_first_mode(); i < ARRAY_SIZE(imx555_modes); i++) {
		const struct imx555_mode *mode = &imx555_modes[i];
		const struct imx555_mode *fast = mode;
		u32 fps;

		if (fie->width != mode->width || fie->height != mode->height)
			continue;

		while (imx555_faster(sensor, fast))
			fast = imx555_faster(sensor, fast);
		fps = fast->fps;

		/* Double the frame length at each step down to 30 fps. */
		if (fie->index >= 32 || (fps >> fie->index) < 30)
			return -EINVAL;

		fie->interval.numerator = 1;
		fie->interval.denominator = fps >> fie->index;
		return 0;
	}

	return -EINVAL;
}

static int imx555_get_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx555 *sensor = to_imx555(sd);
	const struct imx555_mode *mode = sensor->mode;
	u32 hts, vts, line_rate, divisor;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	hts = mode->width + sensor->hblank->val;
	vts = mode->height + sensor->vblank->val;
	/* The pixel rate exceeds 32 bits, but the line rate fits. */
	line_rate = DIV_ROUND_CLOSEST_ULL(mode->pixel_rate, hts);
	divisor = gcd(vts, line_rate);
	fi->interval.numerator = vts / divisor;
	fi->interval.denominator = line_rate / divisor;

	return 0;
}

static const struct imx555_mode *imx555_find_mode(u32 width, u32 height)
{
	unsigned int first = imx555_first_mode();

	return v4l2_find_nearest_size(imx555_modes + first,
				      ARRAY_SIZE(imx555_modes) - first,
				      width, height, width, height);
}

static int imx555_set_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx555 *sensor = to_imx555(sd);
	const struct imx555_mode *mode;
	u64 hts, denominator, vts;
	int ret;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE ||
	    !fi->interval.numerator || !fi->interval.denominator)
		return -EINVAL;

	/* Mode tables are only (re)applied in s_stream(). */
	if (!sensor->streaming) {
		mode = imx555_find_mode(sensor->mode->width, sensor->mode->height);
		while (imx555_faster(sensor, mode) &&
		       fi->interval.denominator > (u64)fi->interval.numerator * mode->fps)
			mode = imx555_faster(sensor, mode);
		if (mode != sensor->mode) {
			sensor->mode = mode;
			imx555_update_ctrl_ranges(sensor);
		}
	}

	mode = sensor->mode;
	hts = mode->width + sensor->hblank->val;
	denominator = hts * fi->interval.denominator;
	vts = mul_u64_add_u64_div_u64(mode->pixel_rate, fi->interval.numerator,
				      denominator / 2, denominator);
	vts = clamp_t(u64, vts, mode->vts, U16_MAX);

	/* The active state and controls share the same lock. */
	ret = __v4l2_ctrl_s_ctrl(sensor->vblank, vts - mode->height);
	if (ret)
		return ret;

	return imx555_get_frame_interval(sd, state, fi);
}

static int imx555_set_format(struct v4l2_subdev *sd,
			     const struct v4l2_subdev_client_info *ci,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *fmt)
{
	struct imx555 *sensor = to_imx555(sd);
	struct v4l2_mbus_framefmt *format;
	const struct imx555_mode *mode;

	mode = imx555_find_mode(fmt->format.width, fmt->format.height);
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    (mode->width != sensor->mode->width || mode->height != sensor->mode->height)) {
		/* Mode tables are only (re)applied in s_stream(). */
		if (sensor->streaming)
			return -EBUSY;
		sensor->mode = mode;
		imx555_update_ctrl_ranges(sensor);
	}

	format = v4l2_subdev_state_get_format(state, fmt->pad);
	format->width = mode->width;
	format->height = mode->height;
	format->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	format->field = V4L2_FIELD_NONE;
	format->colorspace = V4L2_COLORSPACE_RAW;
	format->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	format->quantization = V4L2_QUANTIZATION_DEFAULT;
	format->xfer_func = V4L2_XFER_FUNC_NONE;
	fmt->format = *format;
	return 0;
}

static int imx555_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	const struct imx555_mode *mode = &imx555_modes[imx555_first_mode()];
	struct v4l2_subdev_format format = {
		.format = {
			.width = mode->width,
			.height = mode->height,
		},
	};

	return imx555_set_format(sd, NULL, state, &format);
}

static const struct v4l2_subdev_video_ops imx555_video_ops = {
	.s_stream = imx555_s_stream,
};

static int imx555_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_config *config)
{
	config->type = V4L2_MBUS_CSI2_CPHY;
	config->bus.mipi_csi2 = to_imx555(sd)->csi2;
	config->link_freq = IMX555_LINK_FREQ;

	return 0;
}

static const struct v4l2_subdev_pad_ops imx555_pad_ops = {
	.get_mbus_config = imx555_get_mbus_config,
	.enum_mbus_code = imx555_enum_mbus_code,
	.enum_frame_size = imx555_enum_frame_size,
	.enum_frame_interval = imx555_enum_frame_interval,
	.get_frame_interval = imx555_get_frame_interval,
	.set_frame_interval = imx555_set_frame_interval,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx555_set_format,
};

static const struct v4l2_subdev_ops imx555_subdev_ops = {
	.video = &imx555_video_ops,
	.pad = &imx555_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx555_internal_ops = {
	.init_state = imx555_init_state,
};

static int imx555_power_on(struct imx555 *sensor)
{
	int ret;

	gpiod_set_value_cansleep(sensor->enable, 0);
	gpiod_set_value_cansleep(sensor->reset, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies),
				    sensor->supplies);
	if (ret < 0)
		return ret;

	ret = clk_prepare_enable(sensor->clk);
	if (ret < 0)
		goto err_regulators;

	usleep_range(100, 200);
	gpiod_set_value_cansleep(sensor->enable, 1);
	usleep_range(100, 200);
	gpiod_set_value_cansleep(sensor->reset, 0);
	/* Stock powerSetting waits are in the ms range; be generous. */
	usleep_range(10000, 11000);
	return 0;

err_regulators:
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	return ret;
}

static void imx555_power_off(struct imx555 *sensor)
{
	gpiod_set_value_cansleep(sensor->reset, 1);
	gpiod_set_value_cansleep(sensor->enable, 0);
	clk_disable_unprepare(sensor->clk);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
}

static int imx555_parse_hw_config(struct imx555 *sensor)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_CPHY,
	};
	struct fwnode_handle *ep;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(sensor->supplies); i++)
		sensor->supplies[i].supply = imx555_supply_names[i];

	ret = devm_regulator_bulk_get(sensor->dev,
				      ARRAY_SIZE(sensor->supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "failed to get supplies\n");

	sensor->reset = devm_gpiod_get_optional(sensor->dev, "reset",
						GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->reset),
				     "failed to get reset GPIO\n");

	/*
	 * Optional, for boards where the AVDD LDO is not modelled as a
	 * regulator.  Not used on r8q: GPIO32 belongs to the cam1_avdd
	 * fixed regulator and is toggled via regulator_bulk_enable().
	 */
	sensor->enable = devm_gpiod_get_optional(sensor->dev, "enable",
						 GPIOD_OUT_LOW);
	if (IS_ERR(sensor->enable))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->enable),
				     "failed to get enable GPIO\n");

	sensor->clk = devm_v4l2_sensor_clk_get(sensor->dev, NULL);
	if (IS_ERR(sensor->clk))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->clk),
				     "failed to get clock\n");

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!ep)
		return -ENXIO;
	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 3 ||
	    bus_cfg.nr_of_link_frequencies != 1 ||
	    bus_cfg.link_frequencies[0] != IMX555_LINK_FREQ)
		ret = -EINVAL;

	sensor->csi2 = bus_cfg.bus.mipi_csi2;
	v4l2_fwnode_endpoint_free(&bus_cfg);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "invalid C-PHY configuration\n");

	if (clk_get_rate(sensor->clk) != 19200000)
		dev_warn(sensor->dev, "MCLK is %lu Hz, expected 19200000\n",
			 clk_get_rate(sensor->clk));
	return 0;
}

static int imx555_probe(struct i2c_client *client)
{
	struct imx555 *sensor;
	u64 val;
	int ret;

	sensor = devm_kzalloc_obj(&client->dev, *sensor);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = &client->dev;
	sensor->mode = &imx555_modes[imx555_first_mode()];

	ret = imx555_parse_hw_config(sensor);
	if (ret)
		return ret;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	ret = imx555_power_on(sensor);
	if (ret)
		return ret;

	ret = cci_read(sensor->regmap, CCI_REG16(0x0016), &val, NULL);
	if (ret) {
		dev_err_probe(sensor->dev, ret, "failed to read chip ID\n");
		goto err_power;
	}
	if (val != 0x0555) {
		ret = dev_err_probe(sensor->dev, -ENODEV,
				    "unexpected chip ID 0x%04llx\n", val);
		goto err_power;
	}

	ret = cci_read(sensor->regmap, IMX555_REG_REVISION, &val, NULL);
	if (ret) {
		dev_err_probe(sensor->dev, ret, "failed to read sensor revision\n");
		goto err_power;
	}
	sensor->revision = val;

	v4l2_i2c_subdev_init(&sensor->subdev, client, &imx555_subdev_ops);
	sensor->subdev.internal_ops = &imx555_internal_ops;

	ret = imx555_ctrls_init(sensor);
	if (ret)
		goto err_power;

	sensor->subdev.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	sensor->subdev.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sensor->subdev.entity, 1, &sensor->pad);
	if (ret < 0)
		goto err_ctrls;

	sensor->subdev.state_lock = sensor->subdev.ctrl_handler->lock;
	ret = v4l2_subdev_init_finalize(&sensor->subdev);
	if (ret)
		goto err_entity;

	ret = pm_runtime_set_active(sensor->dev);
	if (ret)
		goto err_subdev;


	pm_runtime_get_noresume(sensor->dev);
	pm_runtime_enable(sensor->dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->subdev);
	if (ret < 0)
		goto err_pm;

	pm_runtime_set_autosuspend_delay(sensor->dev, 1000);
	pm_runtime_use_autosuspend(sensor->dev);
	pm_runtime_put_autosuspend(sensor->dev);
	return 0;

err_pm:
	pm_runtime_disable(sensor->dev);
	pm_runtime_put_noidle(sensor->dev);
	pm_runtime_set_suspended(sensor->dev);
err_subdev:
	v4l2_subdev_cleanup(&sensor->subdev);
err_entity:
	media_entity_cleanup(&sensor->subdev.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
err_power:
	imx555_power_off(sensor);
	return ret;
}

static void imx555_remove(struct i2c_client *client)
{
	struct v4l2_subdev *subdev = i2c_get_clientdata(client);
	struct imx555 *sensor = to_imx555(subdev);

	v4l2_async_unregister_subdev(subdev);
	v4l2_subdev_cleanup(subdev);
	media_entity_cleanup(&sensor->subdev.entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(sensor->dev);
	if (!pm_runtime_status_suspended(sensor->dev))
		imx555_power_off(sensor);
	pm_runtime_set_suspended(sensor->dev);
}

static int imx555_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *subdev = i2c_get_clientdata(client);

	return imx555_power_on(to_imx555(subdev));
}

static int imx555_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *subdev = i2c_get_clientdata(client);

	imx555_power_off(to_imx555(subdev));
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx555_pm_ops, imx555_runtime_suspend,
				 imx555_runtime_resume, NULL);

static const struct of_device_id imx555_of_match[] = {
	{ .compatible = "sony,imx555" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx555_of_match);

static struct i2c_driver imx555_driver = {
	.probe = imx555_probe,
	.remove = imx555_remove,
	.driver = {
		.name = "imx555",
		.of_match_table = imx555_of_match,
		.pm = pm_ptr(&imx555_pm_ops),
	},
};
module_i2c_driver(imx555_driver);

MODULE_DESCRIPTION("Sony IMX555 image sensor driver");
MODULE_LICENSE("GPL");
