// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Nokia 6.1 (PL2) 1080x1920 video mode MIPI-DSI panel driver supporting both
 * hardware variants (FocalTech FT8716U and Renesas/Raydium R69338), selected
 * at runtime from the bootloader mdss_mdp.panel command line.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/string.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct pl2_panel;

struct pl2_panel_desc {
	const char *name;
	const struct drm_display_mode *mode;
	unsigned long mode_flags;
	void (*reset)(struct pl2_panel *ctx);
	void (*init)(struct mipi_dsi_multi_context *ctx);
	void (*off)(struct mipi_dsi_multi_context *ctx);
};

struct pl2_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	const struct pl2_panel_desc *desc;
};

static inline struct pl2_panel *to_pl2_panel(struct drm_panel *panel)
{
	return container_of(panel, struct pl2_panel, panel);
}

static void pl2_ft8716u_reset(struct pl2_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static void pl2_ft8716u_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x87, 0x16, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x87, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x81);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x82);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x85);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x83);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0xc0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x84);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x85);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x85);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x86);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0xc0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x87);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x88);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x70);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x89);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x8a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x8b);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x70);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x8c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x98);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc5, 0x33);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x00, 0x00);
	mipi_dsi_usleep_range(ctx, 5000, 6000);
	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35);
	mipi_dsi_usleep_range(ctx, 10000, 11000);
}

static void pl2_ft8716u_off(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_set_display_off_multi(ctx);
	mipi_dsi_usleep_range(ctx, 10000, 11000);
	mipi_dsi_dcs_enter_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);
}

static const struct drm_display_mode pl2_ft8716u_mode = {
	.clock = (1080 + 106 + 4 + 106) * (1920 + 16 + 2 + 16) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 106,
	.hsync_end = 1080 + 106 + 4,
	.htotal = 1080 + 106 + 4 + 106,
	.vdisplay = 1920,
	.vsync_start = 1920 + 16,
	.vsync_end = 1920 + 16 + 2,
	.vtotal = 1920 + 16 + 2 + 16,
	.width_mm = 68,
	.height_mm = 120,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static const struct pl2_panel_desc pl2_ft8716u_desc = {
	.name = "FocalTech FT8716U",
	.mode = &pl2_ft8716u_mode,
	.mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_NO_EOT_PACKET |
		      MIPI_DSI_CLOCK_NON_CONTINUOUS,
	.reset = pl2_ft8716u_reset,
	.init = pl2_ft8716u_init,
	.off = pl2_ft8716u_off,
};

static void pl2_r69338_reset(struct pl2_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(100);
}

static void pl2_r69338_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x51, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x24);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x55, 0x01);
	mipi_dsi_dcs_set_display_on_multi(ctx);
	mipi_dsi_msleep(ctx, 20);
	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);
}

static void pl2_r69338_off(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_set_display_off_multi(ctx);
	mipi_dsi_msleep(ctx, 2);
	mipi_dsi_dcs_enter_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 121);
}

static const struct drm_display_mode pl2_r69338_mode = {
	/* Downstream panel framerate is 57 Hz with non_burst_sync_event */
	.clock = (1080 + 136 + 4 + 52) * (1920 + 4 + 1 + 3) * 57 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 136,
	.hsync_end = 1080 + 136 + 4,
	.htotal = 1080 + 136 + 4 + 52,
	.vdisplay = 1920,
	.vsync_start = 1920 + 4,
	.vsync_end = 1920 + 4 + 1,
	.vtotal = 1920 + 4 + 1 + 3,
	.width_mm = 68,
	.height_mm = 120,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static const struct pl2_panel_desc pl2_r69338_desc = {
	.name = "Renesas R69338",
	.mode = &pl2_r69338_mode,
	.mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_NO_EOT_PACKET |
		      MIPI_DSI_CLOCK_NON_CONTINUOUS,
	.reset = pl2_r69338_reset,
	.init = pl2_r69338_init,
	.off = pl2_r69338_off,
};

static int pl2_panel_prepare(struct drm_panel *panel)
{
	struct pl2_panel *ctx = to_pl2_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->desc->reset(ctx);

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ctx->desc->init(&dsi_ctx);

	if (dsi_ctx.accum_err) {
		dev_err(&ctx->dsi->dev, "Failed to initialize %s panel: %d\n",
			ctx->desc->name, dsi_ctx.accum_err);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		return dsi_ctx.accum_err;
	}

	return 0;
}

static int pl2_panel_unprepare(struct drm_panel *panel)
{
	struct pl2_panel *ctx = to_pl2_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ctx->desc->off(&dsi_ctx);

	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "Failed to un-initialize %s panel: %d\n",
			ctx->desc->name, dsi_ctx.accum_err);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	return 0;
}

static int pl2_panel_get_modes(struct drm_panel *panel,
			       struct drm_connector *connector)
{
	struct pl2_panel *ctx = to_pl2_panel(panel);

	return drm_connector_helper_get_modes_fixed(connector, ctx->desc->mode);
}

static const struct drm_panel_funcs pl2_panel_funcs = {
	.prepare = pl2_panel_prepare,
	.unprepare = pl2_panel_unprepare,
	.get_modes = pl2_panel_get_modes,
};

static bool pl2_panel_is_r69338(void)
{
	const char *bootargs;

	return !of_property_read_string(of_chosen, "bootargs", &bootargs) &&
	       strstr(bootargs, "mdss_dsi_r69338_1080p_video");
}

static int pl2_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct pl2_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct pl2_panel, panel,
				   &pl2_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	/*
	 * Hold the panel in reset while the DSI PHY stabilizes so it shows
	 * black instead of garbage until prepare() runs.
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->desc = pl2_panel_is_r69338() ? &pl2_r69338_desc : &pl2_ft8716u_desc;
	dev_info(dev, "Detected %s panel\n", ctx->desc->name);

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = ctx->desc->mode_flags;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void pl2_panel_remove(struct mipi_dsi_device *dsi)
{
	struct pl2_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id pl2_panel_of_match[] = {
	{ .compatible = "nokia,pl2-panel" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, pl2_panel_of_match);

static struct mipi_dsi_driver pl2_panel_driver = {
	.probe = pl2_panel_probe,
	.remove = pl2_panel_remove,
	.driver = {
		.name = "panel-nokia-pl2",
		.of_match_table = pl2_panel_of_match,
	},
};
module_mipi_dsi_driver(pl2_panel_driver);

MODULE_AUTHOR("Aman <duckyduckg65@gmail.com>");
MODULE_AUTHOR("Zoro-15 <214566349+Zoro-15@users.noreply.github.com>");
MODULE_DESCRIPTION("Nokia 6.1 (PL2) FT8716U/R69338 1080p video mode DSI panel driver");
MODULE_LICENSE("GPL");
