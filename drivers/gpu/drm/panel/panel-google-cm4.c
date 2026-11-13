// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google CM4 MIPI-DSI command mode AMOLED panel driver, for a panel the
 * bootloader already brought up.
 *
 * The bootloader leaves the panel out of sleep with the display on, at
 * 60 Hz; probe takes that over without toggling reset or regulators. It
 * exposes normal-range brightness via backlight, puts the panel to sleep
 * and wakes it across DPMS, and switches between 60 and 120 Hz in HS
 * manual mode.
 *
 * Register sequences and timings from Google's MIT-licensed panel-gs-cm4.c.
 */

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

/* Google's PVT/EVT1+ normal DBV range (2-1250 nits) and 140-nit default */
#define CM4_MIN_BRIGHTNESS	176
#define CM4_MAX_BRIGHTNESS	3271
#define CM4_DEFAULT_BRIGHTNESS	1209
#define CM4_DCS_ALL_PIXEL_OFF	0x22

struct cm4 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	/* protects brightness, awake, and pixel_off */
	struct mutex lock;
	u16 brightness;
	bool awake;
	bool pixel_off;
};

static inline struct cm4 *to_cm4(struct drm_panel *panel)
{
	return container_of(panel, struct cm4, panel);
}

static void cm4_unlock(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
}

static void cm4_lock(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
}

static void cm4_write_rate(struct mipi_dsi_multi_context *dsi_ctx,
			   unsigned int hz)
{
	cm4_unlock(dsi_ctx);

	if (hz == 120) {
		/* Fixed TE, early exit on, manual 120 Hz HS */
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x51);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x08, 0xb9);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9,
					     0x0b, 0x1e, 0x00, 0x1f,
					     0x0b, 0x1e, 0x00, 0x1f);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x02, 0xb9);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x00);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2, 0x01);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x60, 0x00);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x01, 0xbd);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x01);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x10, 0xbd);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x22);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x82, 0xbd);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x22, 0x22, 0x22, 0x22);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x21);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x60, 0x00);
	} else {
		/* Changeable TE, early exit off, manual 60 Hz HS */
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x04);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x04, 0xb9);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x0b, 0x1e, 0x00, 0x1f);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2, 0x01);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x60, 0x01);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x01, 0xbd);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x81);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x10, 0xbd);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x00);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x82, 0xbd);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x00, 0x00, 0x00, 0x00);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x21);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x60, 0x01);
	}

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x0f);
	cm4_lock(dsi_ctx);
}

static void cm4_write_brightness(struct cm4 *ctx,
				 struct mipi_dsi_multi_context *dsi_ctx)
{
	/* Use pixel off (0x22) instead of DBV 0 */
	if (!ctx->brightness) {
		if (!ctx->pixel_off) {
			mipi_dsi_dcs_write_seq_multi(dsi_ctx,
						     CM4_DCS_ALL_PIXEL_OFF);
			if (!dsi_ctx->accum_err)
				ctx->pixel_off = true;
		}
		return;
	}

	if (ctx->pixel_off) {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx,
					     MIPI_DCS_ENTER_NORMAL_MODE);
		if (!dsi_ctx->accum_err)
			ctx->pixel_off = false;
	}

	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx,
					 MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
					 ctx->brightness >> 8,
					 ctx->brightness & 0xff);
}

static int cm4_prepare(struct drm_panel *panel)
{
	struct cm4 *ctx = to_cm4(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	if (ctx->awake)
		return 0;

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	/* Cold wake assumes 60 Hz for gs_dsim_panel_wake() */
	cm4_write_rate(&dsi_ctx, 60);
	cm4_write_brightness(ctx, &dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->awake = true;

	return dsi_ctx.accum_err;
}

static int cm4_enable(struct drm_panel *panel)
{
	struct cm4 *ctx = to_cm4(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int cm4_disable(struct drm_panel *panel)
{
	struct cm4 *ctx = to_cm4(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	cm4_unlock(&dsi_ctx);
	/* Enforce manual + peak HS rate before display off, as Google does */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x21);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	cm4_lock(&dsi_ctx);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	return dsi_ctx.accum_err;
}

static int cm4_unprepare(struct drm_panel *panel)
{
	struct cm4 *ctx = to_cm4(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (!dsi_ctx.accum_err) {
		ctx->awake = false;
		ctx->pixel_off = false;
	}

	return dsi_ctx.accum_err;
}

static int cm4_set_refresh_rate(struct drm_panel *panel, unsigned int hz)
{
	struct cm4 *ctx = to_cm4(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (hz != 60 && hz != 120)
		return -EINVAL;

	guard(mutex)(&ctx->lock);
	if (!ctx->awake)
		return -ENODEV;
	cm4_write_rate(&dsi_ctx, hz);

	return dsi_ctx.accum_err;
}

#define CM4_MODE(hz, flags) {						\
	.clock = (1280 + 80 + 24 + 46) * (2856 + 12 + 4 + 28) * (hz) / 1000, \
	.hdisplay = 1280,						\
	.hsync_start = 1280 + 80,					\
	.hsync_end = 1280 + 80 + 24,					\
	.htotal = 1280 + 80 + 24 + 46,					\
	.vdisplay = 2856,						\
	.vsync_start = 2856 + 12,					\
	.vsync_end = 2856 + 12 + 4,					\
	.vtotal = 2856 + 12 + 4 + 28,					\
	.width_mm = 66,							\
	.height_mm = 147,						\
	.type = DRM_MODE_TYPE_DRIVER | (flags),				\
}

/* 60 Hz (preferred, the bootloader's) and 120 Hz */
static const struct drm_display_mode cm4_modes[] = {
	CM4_MODE(60, DRM_MODE_TYPE_PREFERRED),
	CM4_MODE(120, 0),
};

static int cm4_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(cm4_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &cm4_modes[i]);
		if (!mode)
			return i;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	return i;
}

static const struct drm_panel_funcs cm4_panel_funcs = {
	.prepare = cm4_prepare,
	.enable = cm4_enable,
	.disable = cm4_disable,
	.unprepare = cm4_unprepare,
	.get_modes = cm4_get_modes,
	.set_refresh_rate = cm4_set_refresh_rate,
};

static int cm4_bl_update_status(struct backlight_device *bl)
{
	struct cm4 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 brightness = backlight_get_brightness(bl);

	/* Keep below-normal requests above 0 at Google's floor */
	if (brightness && brightness < CM4_MIN_BRIGHTNESS)
		brightness = CM4_MIN_BRIGHTNESS;

	guard(mutex)(&ctx->lock);
	ctx->brightness = brightness;
	if (!ctx->awake)
		return 0;
	cm4_write_brightness(ctx, &dsi_ctx);
	/* Ignore -EPERM while gs-dsim-cmd allow_tx is off; level stays saved */
	if (dsi_ctx.accum_err == -EPERM)
		return 0;

	return dsi_ctx.accum_err;
}

static const struct backlight_ops cm4_bl_ops = {
	.update_status = cm4_bl_update_status,
};

static int cm4_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = CM4_DEFAULT_BRIGHTNESS,
		.max_brightness = CM4_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;
	struct cm4 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct cm4, panel, &cm4_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ctx->dsi = dsi;
	ctx->brightness = CM4_DEFAULT_BRIGHTNESS;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* The bootloader left the panel out of sleep with the display on */
	ctx->awake = true;
	ctx->panel.prepared = true;
	ctx->panel.enabled = true;
	ctx->panel.prepare_prev_first = true;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &cm4_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl), "failed to register backlight\n");
	ctx->panel.backlight = bl;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void cm4_remove(struct mipi_dsi_device *dsi)
{
	struct cm4 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id cm4_of_match[] = {
	{ .compatible = "google,cm4" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, cm4_of_match);

static struct mipi_dsi_driver cm4_driver = {
	.probe = cm4_probe,
	.remove = cm4_remove,
	.driver = {
		.name = "panel-google-cm4",
		.of_match_table = cm4_of_match,
	},
};
module_mipi_dsi_driver(cm4_driver);

MODULE_DESCRIPTION("Google CM4 DSI command mode panel");
MODULE_LICENSE("GPL");
