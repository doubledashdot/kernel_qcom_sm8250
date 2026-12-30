// SPDX-License-Identifier: GPL-2.0-only
/*
 * Galaxy S20 FE (r8q, SM8250) 6.46" 1080x2400 AMOLED panel driver supporting
 * all three factory panel variants:
 *
 *  - Samsung S6E3FC3 DDIC / AMS646YD01 (lcd_id & 0x805080 == 0x805080, e.g.
 *    0x805081): MIPI DSI command mode, 4 lanes, DSC 1.1 (8 bpc, 8 bpp,
 *    540x40 slices, two per line), TE pin, 120 Hz.
 *  - Magna EA8079B DDIC / AMS646YB01 (lcd_id & 0x0050c0 == 0x000040, e.g.
 *    0x800040..0x800042): MIPI DSI command mode, 4 lanes, identical DSC 1.1
 *    (8 bpc, 8 bpp, 540x40 slices, two per line), TE pin, 120 Hz.
 *  - Magna EA8076A DDIC / AMS646UJ10 (R8_Rev00): MIPI DSI command mode,
 *    4 lanes, uncompressed (no DSC), TE pin, 60 Hz.
 *
 * The two production 120 Hz DSC panels (S6E3FC3 and EA8079B) share identical
 * geometry, DSC 1.1 parameters and link rate (~1108-1110 Mbps), so the driver
 * auto-detects them at runtime via DA/DB/DC under the existing compatible
 * "samsung,s6e3fc3-ams646yd01". Separate compatibles are also provided for
 * EA8079B and the uncompressed 60 Hz EA8076A.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_crtc.h>
#include <drm/drm_connector.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#define R8Q_HBM_TIMEOUT_MS	3000
#define R8Q_DISPLAY_ON_TRIES	3
#define S6E3FC3_MAX_BRIGHTNESS	1023

enum r8q_panel_variant {
	R8Q_PANEL_S6E3FC3,
	R8Q_PANEL_EA8079B,
	R8Q_PANEL_EA8076A,
};

struct r8q_panel_desc {
	enum r8q_panel_variant default_variant;
	const struct drm_display_mode *mode;
	bool has_dsc;
};

static bool use_vendor_pps;
module_param(use_vendor_pps, bool, 0644);
MODULE_PARM_DESC(use_vendor_pps,
		 "Send the bootloader's PPS bytes instead of the one computed for the DSC encoder (debug)");

static bool acl_enable = true;
module_param(acl_enable, bool, 0644);
MODULE_PARM_DESC(acl_enable,
		 "Enable AMOLED Automatic Current Limit (15% power saving on bright frames)");

struct s6e3fc3 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	const struct r8q_panel_desc *desc;
	enum r8q_panel_variant variant;
	struct drm_dsc_config dsc;
	struct regulator *vdd3;
	struct gpio_desc *reset_gpio;
	struct backlight_device *bl;
	struct drm_connector *connector;
	unsigned int refresh_rate;
	struct mutex bl_lock;
	struct delayed_work display_on;
	ktime_t display_on_time;
	struct delayed_work hbm_timeout;
	bool hbm;
	bool hbm_registered;
	u8 restore_retries;
	bool enabled;
};

static inline struct s6e3fc3 *to_panel_r8q(struct drm_panel *panel)
{
	return container_of(panel, struct s6e3fc3, panel);
}

#define s6e3fc3_key_lvl1_on(ctx)  mipi_dsi_dcs_write_seq_multi(ctx, 0x9f, 0xa5, 0xa5)
#define s6e3fc3_key_lvl1_off(ctx) mipi_dsi_dcs_write_seq_multi(ctx, 0x9f, 0x5a, 0x5a)
#define s6e3fc3_key_lvl2_on(ctx)  mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a)
#define s6e3fc3_key_lvl2_off(ctx) mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5)
#define s6e3fc3_key_lvl3_on(ctx)  mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0x5a, 0x5a)
#define s6e3fc3_key_lvl3_off(ctx) mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0xa5, 0xa5)

/* Picture parameter set exactly as the bootloader sends it (vendor DT). */
static const u8 s6e3fc3_vendor_pps[] = {
	0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60, 0x04, 0x38, 0x00, 0x28,
	0x02, 0x1c, 0x02, 0x1c, 0x02, 0x00, 0x02, 0x0e, 0x00, 0x20, 0x03, 0xdd,
	0x00, 0x07, 0x00, 0x0c, 0x02, 0x77, 0x02, 0x8b, 0x18, 0x00, 0x10, 0xf0,
	0x03, 0x0c, 0x20, 0x00, 0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
	0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b, 0x7d, 0x7e, 0x01, 0x02,
	0x01, 0x00, 0x09, 0x40, 0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
	0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6, 0x2b, 0x34, 0x2b, 0x74,
	0x3b, 0x74, 0x6b, 0xf4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
static_assert(sizeof(s6e3fc3_vendor_pps) == sizeof(struct drm_dsc_picture_parameter_set));

/*
 * The panel needs this long after its init commands before it may show a
 * picture. It accepts frames in the meantime, so only note the time here and
 * let the display on command wait for it.
 */
static void panel_r8q_set_display_on_time(struct s6e3fc3 *ctx, unsigned int delay_ms)
{
	ctx->display_on_time = ktime_add_ms(ktime_get(), delay_ms);
}

static void panel_r8q_read_id(struct s6e3fc3 *ctx)
{
	static const u8 regs[] = { 0xda, 0xdb, 0xdc };
	struct device *dev = &ctx->dsi->dev;
	u8 id[3] = { };
	u32 lcd_id;
	ssize_t ret;
	int i;

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = mipi_dsi_dcs_read(ctx->dsi, regs[i], &id[i], 1);
		if (ret < 0) {
			dev_warn(dev, "reading ID register 0x%02x failed: %zd\n", regs[i], ret);
			break;
		}
	}
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	if (i < ARRAY_SIZE(regs))
		return;

	lcd_id = id[0] << 16 | id[1] << 8 | id[2];
	if ((lcd_id & 0x805080) == 0x805080) {
		ctx->variant = R8Q_PANEL_S6E3FC3;
		dev_info(dev, "detected S6E3FC3/AMS646YD01, lcd_id 0x%06x\n", lcd_id);
	} else if ((lcd_id & 0x0050c0) == 0x000040) {
		ctx->variant = R8Q_PANEL_EA8079B;
		dev_info(dev, "detected EA8079B/AMS646YB01, lcd_id 0x%06x\n", lcd_id);
	} else if (lcd_id != 0 && lcd_id != 0xffffff) {
		ctx->variant = R8Q_PANEL_EA8076A;
		dev_info(dev, "detected EA8076A/AMS646UJ10, lcd_id 0x%06x\n", lcd_id);
		if (ctx->desc->has_dsc)
			dev_warn(dev,
				 "EA8076A/AMS646UJ10 does not support DSC; set compatible \"samsung,ea8076a-ams646uj10\" in DT\n");
	} else {
		dev_warn(dev, "unknown lcd_id 0x%06x, using default variant\n", lcd_id);
	}
}

static void panel_r8q_send_pps(struct s6e3fc3 *ctx, struct mipi_dsi_multi_context *dsi_ctx)
{
	struct drm_dsc_picture_parameter_set pps;
	static bool reported;

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);

	if (!reported && memcmp(&pps, s6e3fc3_vendor_pps, sizeof(pps))) {
		const u8 *p = (const u8 *)&pps;
		int i, shown = 0;

		for (i = 0; i < sizeof(pps) && shown < 8; i++) {
			if (p[i] == s6e3fc3_vendor_pps[i])
				continue;
			dev_info(&ctx->dsi->dev, "PPS byte %d: computed 0x%02x, vendor 0x%02x\n",
				 i, p[i], s6e3fc3_vendor_pps[i]);
			shown++;
		}
		reported = true;
	}

	if (use_vendor_pps)
		memcpy(&pps, s6e3fc3_vendor_pps, sizeof(pps));

	mipi_dsi_picture_parameter_set_multi(dsi_ctx, &pps);
}

/*
 * The DSC panels use the same DSI lane rate in both refresh modes.  The
 * 60 Hz mode doubles vtotal instead of halving the pixel clock, preserving
 * the 1108/1110 Mbps link rate and therefore the existing FFC programming.
 * The DDIC refresh selector is programmed separately below.
 */
static unsigned int panel_r8q_get_refresh_rate(struct s6e3fc3 *ctx)
{
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;

	if (!ctx->connector || !ctx->connector->state)
		return 120;

	conn_state = ctx->connector->state;
	if (!conn_state->crtc || !conn_state->crtc->state)
		return 120;

	crtc_state = conn_state->crtc->state;
	return drm_mode_vrefresh(&crtc_state->adjusted_mode) <= 60 ? 60 : 120;
}

static int s6e3fc3_on(struct s6e3fc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 br = ctx->bl ? backlight_get_brightness(ctx->bl) : S6E3FC3_MAX_BRIGHTNESS;
	u8 bl_cmd[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, br >> 8, br & 0xff };

	/* vendor: qcom,mdss-dsi-on-command-state = "dsi_hs_mode" */
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 40);

	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2,
				     0x00, 0x05, 0x0e, 0x58, 0x54, 0x01, 0x0c, 0x00,
				     0x04, 0x27, 0x24, 0x2f, 0xb0, 0x0c, 0x09, 0x74,
				     0x26, 0xe4, 0x0c, 0x00, 0x04, 0x10, 0x00, 0x10,
				     0x26, 0xa8, 0x10, 0x00, 0x10, 0x10, 0x34, 0x10,
				     0x00, 0x40, 0x30, 0xc8, 0x00, 0xc8, 0x00, 0x00,
				     0xce);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, 1080 - 1);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, 2400 - 1);

	/* FFC for a 1108 Mbps lane rate */
	s6e3fc3_key_lvl3_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x2a, 0xc5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5, 0x0d, 0x10, 0x80, 0x45);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x2e, 0xc5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5, 0x53, 0xc7);
	s6e3fc3_key_lvl3_off(&dsi_ctx);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe5, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xed, 0x44, 0x4c, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x04, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x54);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcc, 0x5c, 0x50);

	mipi_dsi_compression_mode_multi(&dsi_ctx, true);
	panel_r8q_send_pps(ctx, &dsi_ctx);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x2e, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x91, 0x63);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x60);
	/* DDIC frequency select. Keep the 120 Hz value used by the vendor
	 * init sequence unless the atomic mode is 60 Hz.
	 */	
	if (ctx->refresh_rate == 60)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00, 0x00);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x28, 0x68);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x68, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x02, 0x01);
	/* brightness control block on, then the current backlight level */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));
	if (acl_enable) {
		/* ACL ON: 32-frame avg, start step 50%, normal ACL 15% */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x03, 0xb3, 0x65);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65,
					     0x55, 0x00, 0xb0, 0x51, 0x66, 0x98, 0x15,
					     0x55, 0x55, 0x55, 0x08, 0xf1, 0xc6, 0x48,
					     0x40, 0x00, 0x20, 0x10, 0x09);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x03);
	}
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	s6e3fc3_key_lvl2_off(&dsi_ctx);
	panel_r8q_set_display_on_time(ctx, 90);

	return dsi_ctx.accum_err;
}

static int ea8079b_on(struct s6e3fc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 br = ctx->bl ? backlight_get_brightness(ctx->bl) : S6E3FC3_MAX_BRIGHTNESS;
	u8 bl_cmd[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, br >> 8, br & 0xff };

	/* vendor: Magna DSC command only works in HS mode */
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);

	/* TE Vsync On */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, 1080 - 1);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, 2400 - 1);

	/* Vsync Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x01);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* PCD Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe8, 0x55, 0x12);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* ACL Setting Value */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xca);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xcf);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x41, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xd9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x20);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* DSC Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_compression_mode_multi(&dsi_ctx, true);
	panel_r8q_send_pps(ctx, &dsi_ctx);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* FFC for 1110 Mbps lane rate */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	s6e3fc3_key_lvl3_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe4, 0xa4, 0xf5, 0xbb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe9,
				     0x11, 0x75, 0xa4, 0xf5, 0xbb, 0x9e, 0x1f,
				     0x46, 0x9e, 0x1f, 0x46, 0x00, 0x32, 0x32);
	s6e3fc3_key_lvl2_off(&dsi_ctx);
	s6e3fc3_key_lvl3_off(&dsi_ctx);

	/* TE Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf,
				     0x00, 0x00, 0x00, 0x01, 0x95, 0x80, 0x0c);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* Smooth Dimming Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x08);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* AOD Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xee, 0x00);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* SAP Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4, 0x10, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* Brightness and DDIC refresh-rate selection. */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	if (ctx->refresh_rate == 60)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x01, 0x5c, 0xcb, 0x0d, 0xc0, 0x16);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));
	if (acl_enable) {
		/* ACL ON: 32-frame avg, start 50%, ACL 15% (LUT programmed above) */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x02);
	}
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
	s6e3fc3_key_lvl2_off(&dsi_ctx);
	panel_r8q_set_display_on_time(ctx, 110);

	return dsi_ctx.accum_err;
}

static int ea8076a_on(struct s6e3fc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 br = ctx->bl ? backlight_get_brightness(ctx->bl) : S6E3FC3_MAX_BRIGHTNESS;
	u8 bl_cmd[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, br >> 8, br & 0xff };

	/* vendor: qcom,mdss-dsi-on-command-state = "dsi_lp_mode" */
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);

	/* TE Vsync On */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, 1080 - 1);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, 2400 - 1);

	/* ERR_FG Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	s6e3fc3_key_lvl3_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe1,
				     0x00, 0x00, 0x02, 0x00, 0x10, 0x10, 0x00,
				     0x00, 0x20, 0x00, 0x00, 0x01, 0x19);
	s6e3fc3_key_lvl2_off(&dsi_ctx);
	s6e3fc3_key_lvl3_off(&dsi_ctx);

	/* Vsync Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x01);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* PCD Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe3, 0x55, 0x12);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* SAP Setting */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4, 0x40);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* ACL Setting Value */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xcc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x55, 0x27, 0x65);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0xd7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9,
				     0x02, 0x61, 0x24, 0x49, 0x41, 0xff, 0x20);
	s6e3fc3_key_lvl2_off(&dsi_ctx);

	/* FFC for 1195.5 Mbps */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	s6e3fc3_key_lvl3_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe9,
				     0x11, 0x65, 0x99, 0x29, 0x89, 0xa9, 0xbb,
				     0x0f, 0x00, 0x1a, 0xb8);
	s6e3fc3_key_lvl2_off(&dsi_ctx);
	s6e3fc3_key_lvl3_off(&dsi_ctx);

	/* Brightness */
	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x01, 0x53, 0x28, 0x4d, 0x00, 0x96);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));
	s6e3fc3_key_lvl2_off(&dsi_ctx);
	panel_r8q_set_display_on_time(ctx, 110);

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	return dsi_ctx.accum_err;
}

static int panel_r8q_prepare(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_panel_r8q(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	/*
	 * Reset has to be low for 10 ms with the supply on, then high for
	 * 10 ms (S6E3FC3) or 15 ms (EA8079B, EA8076A).
	 */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	ret = regulator_enable(ctx->vdd3);
	if (ret < 0) {
		dev_err(dev, "failed to enable vdd3: %d\n", ret);
		return ret;
	}
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(15000, 16000);

	panel_r8q_read_id(ctx);
	ctx->refresh_rate = ctx->desc->has_dsc ?
		panel_r8q_get_refresh_rate(ctx) : 60;

	switch (ctx->variant) {
	case R8Q_PANEL_EA8079B:
		ret = ea8079b_on(ctx);
		break;
	case R8Q_PANEL_EA8076A:
		ret = ea8076a_on(ctx);
		break;
	case R8Q_PANEL_S6E3FC3:
	default:
		ret = s6e3fc3_on(ctx);
		break;
	}
	if (ret < 0) {
		dev_err(dev, "failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_disable(ctx->vdd3);
		return ret;
	}

	return 0;
}

static int panel_r8q_send_display_on(struct s6e3fc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (ctx->variant == R8Q_PANEL_S6E3FC3) {
		/* samsung,display_on_tx_cmds_revA */
		s6e3fc3_key_lvl1_on(&dsi_ctx);
		mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
		s6e3fc3_key_lvl1_off(&dsi_ctx);
	} else {
		mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	}

	return dsi_ctx.accum_err;
}

static void panel_r8q_display_on(struct work_struct *work)
{
	struct s6e3fc3 *ctx = container_of(to_delayed_work(work), struct s6e3fc3, display_on);
	s64 left_us = ktime_us_delta(ctx->display_on_time, ktime_get());
	int ret, i;

	/* The timer is not exact, and flushing the work skips it. */
	if (left_us > 0)
		fsleep(left_us);

	guard(mutex)(&ctx->bl_lock);
	if (!ctx->enabled)
		return;

	for (i = 0; i < R8Q_DISPLAY_ON_TRIES; i++) {
		ret = panel_r8q_send_display_on(ctx);
		if (!ret)
			return;
		usleep_range(17000, 18000);
	}
	dev_err(&ctx->dsi->dev, "failed to turn the display on: %d\n", ret);
}

/* The first frame is sent after this, while the panel gets ready to show it. */
static int panel_r8q_enable(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_panel_r8q(panel);
	s64 left_ms = ktime_ms_delta(ctx->display_on_time, ktime_get());

	guard(mutex)(&ctx->bl_lock);
	ctx->enabled = true;
	queue_delayed_work(system_highpri_wq, &ctx->display_on,
			   msecs_to_jiffies(max(left_ms, 0)));

	return 0;
}

/*
 * Change the refresh rate while the panel shows a picture. The other values
 * that Samsung's driver sends along are the same for 60 and 120 Hz.
 */
static int panel_r8q_switch_mode(struct drm_panel *panel, const struct drm_display_mode *mode)
{
	struct s6e3fc3 *ctx = to_panel_r8q(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct mipi_dsi_multi_context lock_ctx = { .dsi = ctx->dsi };
	unsigned int rate = drm_mode_vrefresh(mode) <= 60 ? 60 : 120;

	guard(mutex)(&ctx->bl_lock);
	if (!ctx->enabled || rate == ctx->refresh_rate)
		return 0;

	s6e3fc3_key_lvl2_on(&dsi_ctx);
	if (ctx->variant == R8Q_PANEL_S6E3FC3) {
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x60, rate == 60 ? 0x00 : 0x08, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	} else {
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x60, rate == 60 ? 0x00 : 0x10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
	}
	s6e3fc3_key_lvl2_off(&lock_ctx);

	if (!dsi_ctx.accum_err)
		ctx->refresh_rate = rate;

	return dsi_ctx.accum_err ?: lock_ctx.accum_err;
}

static int panel_r8q_disable(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_panel_r8q(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	cancel_delayed_work_sync(&ctx->display_on);

	guard(mutex)(&ctx->bl_lock);
	ctx->enabled = false;
	ctx->hbm = false;
	cancel_delayed_work(&ctx->hbm_timeout);

	/* qcom,mdss-dsi-off-command */
	if (ctx->variant == R8Q_PANEL_S6E3FC3)
		s6e3fc3_key_lvl1_on(&dsi_ctx);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	msleep(120);
	if (ctx->variant == R8Q_PANEL_S6E3FC3)
		s6e3fc3_key_lvl1_off(&dsi_ctx);

	if (dsi_ctx.accum_err) {
		dev_warn(&ctx->dsi->dev, "panel shutdown failed: %d, asserting reset\n",
			 dsi_ctx.accum_err);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	}

	return 0;
}

static int panel_r8q_unprepare(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_panel_r8q(panel);

	guard(mutex)(&ctx->bl_lock);
	ctx->enabled = false;
	ctx->hbm = false;
	cancel_delayed_work(&ctx->hbm_timeout);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->vdd3);

	return 0;
}

/*
 * Vendor 120 Hz timing (S6E3FC3 & EA8079B), except hfp: padded 80 -> 104 so
 * that the DSC-adjusted link rate msm derives from the mode
 * ((636 / 1356) * clock * 24 bpp / 4 lanes) lands on ~1108 Mbps, matching
 * both S6E3FC3 (1108 Mbps) and EA8079B (1110 Mbps) FFC settings. Porches are
 * otherwise meaningless to a command-mode panel.
 */
static const struct drm_display_mode s6e3fc3_mode = {
	.clock = (1080 + 104 + 84 + 88) * (2400 + 15 + 2 + 2) * 120 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 104,
	.hsync_end = 1080 + 104 + 84,
	.htotal = 1080 + 104 + 84 + 88,
	.vdisplay = 2400,
	.vsync_start = 2400 + 15,
	.vsync_end = 2400 + 15 + 2,
	.vtotal = 2400 + 15 + 2 + 2,
	.width_mm = 67,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER,
};

/* Vendor 60 Hz uncompressed timing for EA8076A/AMS646UJ10 (R8_Rev00). */
/*
 * 60 Hz mode for the two DSC panels.  Keeping the pixel clock unchanged
 * keeps the DSI byte clock and the panel FFC values at their known-good
 * 120 Hz link rate; the longer vertical blanking gives a 60 Hz frame period.
 */
static const struct drm_display_mode s6e3fc3_mode_60hz = {
	.clock = (1080 + 104 + 84 + 88) * (2400 + 15 + 2 + 2) * 120 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 104,
	.hsync_end = 1080 + 104 + 84,
	.htotal = 1080 + 104 + 84 + 88,
	.vdisplay = 2400,
	.vsync_start = 2400 + 15,
	.vsync_end = 2400 + 15 + 2,
	.vtotal = (2400 + 15 + 2 + 2) * 2,
	.width_mm = 67,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER,
};

static const struct drm_display_mode ea8076a_mode = {
	.clock = (1080 + 91 + 88 + 92) * (2400 + 176 + 2 + 16) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 91,
	.hsync_end = 1080 + 91 + 88,
	.htotal = 1080 + 91 + 88 + 92,
	.vdisplay = 2400,
	.vsync_start = 2400 + 176,
	.vsync_end = 2400 + 176 + 2,
	.vtotal = 2400 + 176 + 2 + 16,
	.width_mm = 67,
	.height_mm = 149,
	.type = DRM_MODE_TYPE_DRIVER,
};

static const struct r8q_panel_desc s6e3fc3_desc = {
	.default_variant = R8Q_PANEL_S6E3FC3,
	.mode = &s6e3fc3_mode,
	.has_dsc = true,
};

static const struct r8q_panel_desc ea8079b_desc = {
	.default_variant = R8Q_PANEL_EA8079B,
	.mode = &s6e3fc3_mode,
	.has_dsc = true,
};

static const struct r8q_panel_desc ea8076a_desc = {
	.default_variant = R8Q_PANEL_EA8076A,
	.mode = &ea8076a_mode,
	.has_dsc = false,
};

static int panel_r8q_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct s6e3fc3 *ctx = to_panel_r8q(panel);
	struct drm_display_mode *mode;
	int count = 0;

	ctx->connector = connector;

	mode = drm_mode_duplicate(connector->dev, ctx->desc->mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);	
	mode->type |= DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode);
	count++;

	if (!ctx->desc->has_dsc)
		return count;

	mode = drm_mode_duplicate(connector->dev, &s6e3fc3_mode_60hz);
	if (!mode)
		return count;

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);
	count++;

	return count;
}

static const struct drm_panel_funcs s6e3fc3_panel_funcs = {
	.prepare = panel_r8q_prepare,
	.enable = panel_r8q_enable,
	.disable = panel_r8q_disable,
	.unprepare = panel_r8q_unprepare,
	.get_modes = panel_r8q_get_modes,
	.switch_mode = panel_r8q_switch_mode,
};

static int s6e3fc3_set_hbm(struct s6e3fc3 *ctx, bool enable, u16 level)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct mipi_dsi_multi_context lock_ctx = { .dsi = ctx->dsi };

	s6e3fc3_key_lvl2_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x91, 0x63);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x63, enable ? 0x20 : 0x60);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x63, 0xf1, enable ? 0x00 : 0x07);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					 enable ? 0xe0 : 0x20);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
					 level >> 8, level & 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x63, 0xf0, enable ? 0x07 : 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	s6e3fc3_key_lvl2_off(&lock_ctx);

	return dsi_ctx.accum_err ?: lock_ctx.accum_err;
}

static int panel_r8q_set_hbm(struct s6e3fc3 *ctx, bool enable)
{
	u8 control = enable ? 0xe0 : 0x20;
	u16 level = enable ? S6E3FC3_MAX_BRIGHTNESS : backlight_get_brightness(ctx->bl);
	int ret, err;

	lockdep_assert_held(&ctx->bl_lock);

	if (ctx->variant == R8Q_PANEL_S6E3FC3)
		return s6e3fc3_set_hbm(ctx, enable, level);

	ret = mipi_dsi_dcs_write(ctx->dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				 &control, sizeof(control));
	if (ret < 0 && enable)
		return ret;

	err = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, level);
	return ret < 0 ? ret : err;
}

/*
 * The panel shows a fingerprint brightness change this many frames after the
 * command. Waiting for them lets the caller send a matching picture next.
 */
static void panel_r8q_wait_hbm(struct s6e3fc3 *ctx, bool enable)
{
	unsigned int frames;

	switch (ctx->variant) {
	case R8Q_PANEL_EA8079B:
		frames = 1;
		break;
	case R8Q_PANEL_EA8076A:
		frames = enable ? 2 : 0;
		break;
	case R8Q_PANEL_S6E3FC3:
	default:
		frames = 0;
		break;
	}

	if (frames)
		fsleep(frames * USEC_PER_SEC / ctx->refresh_rate);
}

static int panel_r8q_restore_brightness(struct s6e3fc3 *ctx)
{
	int ret;

	if (!ctx->hbm)
		return 0;

	ret = panel_r8q_set_hbm(ctx, false);
	if (ret < 0) {
		dev_err_ratelimited(&ctx->dsi->dev, "failed to restore brightness: %d\n", ret);
		if (ctx->restore_retries++ < 3) {
			mod_delayed_work(system_wq, &ctx->hbm_timeout, msecs_to_jiffies(250));
			return ret;
		}
	}

	ctx->hbm = false;
	cancel_delayed_work(&ctx->hbm_timeout);

	return ret;
}

static void panel_r8q_hbm_timeout(struct work_struct *work)
{
	struct s6e3fc3 *ctx = container_of(to_delayed_work(work), struct s6e3fc3,
					  hbm_timeout);

	guard(mutex)(&ctx->bl_lock);
	if (ctx->enabled && ctx->hbm && !delayed_work_pending(&ctx->hbm_timeout))
		panel_r8q_restore_brightness(ctx);
}

static ssize_t local_hbm_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct s6e3fc3 *ctx = bl_get_data(to_backlight_device(dev));

	guard(mutex)(&ctx->bl_lock);
	return sysfs_emit(buf, "%d\n", ctx->hbm);
}

static ssize_t local_hbm_mode_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct s6e3fc3 *ctx = bl_get_data(to_backlight_device(dev));
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	/* The sensor needs light, so wait until the display is on. */
	if (enable)
		flush_delayed_work(&ctx->display_on);

	guard(mutex)(&ctx->bl_lock);
	if (!enable) {
		if (!ctx->hbm)
			return count;
		ret = panel_r8q_restore_brightness(ctx);
		if (ret < 0)
			return ret;
		panel_r8q_wait_hbm(ctx, false);
		return count;
	}

	if (!ctx->enabled || !backlight_get_brightness(ctx->bl))
		return -EBUSY;

	if (!ctx->hbm) {
		ctx->hbm = true;
		ctx->restore_retries = 0;
		ret = panel_r8q_set_hbm(ctx, true);
		if (ret < 0) {
			panel_r8q_restore_brightness(ctx);
			return ret;
		}
		panel_r8q_wait_hbm(ctx, true);
	}

	mod_delayed_work(system_wq, &ctx->hbm_timeout, msecs_to_jiffies(R8Q_HBM_TIMEOUT_MS));
	return count;
}
static DEVICE_ATTR_RW(local_hbm_mode);

static ssize_t local_hbm_max_timeout_show(struct device *dev, struct device_attribute *attr,
					  char *buf)
{
	return sysfs_emit(buf, "%u\n", R8Q_HBM_TIMEOUT_MS);
}
static DEVICE_ATTR_RO(local_hbm_max_timeout);

static struct attribute *panel_r8q_hbm_attrs[] = {
	&dev_attr_local_hbm_mode.attr,
	&dev_attr_local_hbm_max_timeout.attr,
	NULL,
};
ATTRIBUTE_GROUPS(panel_r8q_hbm);

static int panel_r8q_bl_update_status(struct backlight_device *bl)
{
	struct s6e3fc3 *ctx = bl_get_data(bl);
	u16 brightness;
	int ret;

	guard(mutex)(&ctx->bl_lock);
	if (!ctx->enabled)
		return 0;

	brightness = backlight_get_brightness(bl);
	if (ctx->hbm)
		return brightness ? 0 : panel_r8q_restore_brightness(ctx);

	ret = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, brightness);
	if (brightness && (ret == -ETIMEDOUT || ret == -EIO || ret == -EAGAIN)) {
		usleep_range(17000, 18000);
		brightness = backlight_get_brightness(bl);
		ret = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, brightness);
	}
	if (ret)
		dev_err_ratelimited(&ctx->dsi->dev, "failed to set brightness %u: %d\n",
				    brightness, ret);

	return ret;
}

static const struct backlight_ops s6e3fc3_bl_ops = {
	.update_status = panel_r8q_bl_update_status,
};

static int panel_r8q_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = S6E3FC3_MAX_BRIGHTNESS,
		.max_brightness = S6E3FC3_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_LINEAR,
	};
	struct device *dev = &dsi->dev;
	struct s6e3fc3 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct s6e3fc3, panel, &s6e3fc3_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->desc = of_device_get_match_data(dev);
	if (!ctx->desc)
		ctx->desc = &s6e3fc3_desc;
	ctx->variant = ctx->desc->default_variant;

	ctx->vdd3 = devm_regulator_get(dev, "vdd3");
	if (IS_ERR(ctx->vdd3))
		return dev_err_probe(dev, PTR_ERR(ctx->vdd3), "failed to get vdd3\n");

	/* the bootloader leaves the panel running: keep it out of reset */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio), "failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* no qcom,mdss-dsi-force-clock-lane-hs; qcom,mdss-dsi-tx-eot-append */
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* qcom,mdss-dsi-lp11-init */
	ctx->panel.prepare_prev_first = true;

	mutex_init(&ctx->bl_lock);
	ctx->bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
						 &s6e3fc3_bl_ops, &props);
	if (IS_ERR(ctx->bl))
		return dev_err_probe(dev, PTR_ERR(ctx->bl), "failed to register backlight\n");
	ctx->panel.backlight = ctx->bl;

	INIT_DELAYED_WORK(&ctx->display_on, panel_r8q_display_on);
	INIT_DELAYED_WORK(&ctx->hbm_timeout, panel_r8q_hbm_timeout);

	if (ctx->desc->has_dsc) {
		ctx->dsc.dsc_version_major = 1;
		ctx->dsc.dsc_version_minor = 1;
		ctx->dsc.slice_height = 40;
		ctx->dsc.slice_width = 540;
		ctx->dsc.slice_count = 1080 / 540;
		ctx->dsc.bits_per_component = 8;
		ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
		ctx->dsc.block_pred_enable = true;
		dsi->dsc = &ctx->dsc;
	}

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err(dev, "failed to attach to DSI host: %d\n", ret);
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	ret = sysfs_create_groups(&ctx->bl->dev.kobj, panel_r8q_hbm_groups);
	ctx->hbm_registered = !ret;
	if (ret)
		dev_warn(dev, "failed to register fingerprint brightness controls: %d\n", ret);

	return 0;
}

static void panel_r8q_remove(struct mipi_dsi_device *dsi)
{
	struct s6e3fc3 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	if (ctx->hbm_registered)
		sysfs_remove_groups(&ctx->bl->dev.kobj, panel_r8q_hbm_groups);
	scoped_guard(mutex, &ctx->bl_lock) {
		if (ctx->hbm)
			panel_r8q_set_hbm(ctx, false);
		ctx->hbm = false;
		ctx->enabled = false;
	}
	cancel_delayed_work_sync(&ctx->display_on);
	cancel_delayed_work_sync(&ctx->hbm_timeout);

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id s6e3fc3_of_match[] = {
	{ .compatible = "samsung,s6e3fc3-ams646yd01", .data = &s6e3fc3_desc },
	{ .compatible = "samsung,ea8079b-ams646yb01", .data = &ea8079b_desc },
	{ .compatible = "samsung,ea8076a-ams646uj10", .data = &ea8076a_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s6e3fc3_of_match);

static struct mipi_dsi_driver s6e3fc3_driver = {
	.probe = panel_r8q_probe,
	.remove = panel_r8q_remove,
	.driver = {
		.name = "panel-samsung-s6e3fc3",
		.of_match_table = s6e3fc3_of_match,
	},
};
module_mipi_dsi_driver(s6e3fc3_driver);

MODULE_DESCRIPTION("DRM driver for Galaxy S20 FE (r8q) AMOLED panels (S6E3FC3/EA8079B/EA8076A)");
MODULE_LICENSE("GPL");
