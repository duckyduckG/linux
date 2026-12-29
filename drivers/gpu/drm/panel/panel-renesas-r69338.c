// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * DRM panel driver for the Renesas/Raydium R69338 1080p video mode DSI panel
 * found on Nokia 6.1 (PL2) devices.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct r69338_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
};

static inline struct r69338_panel *to_r69338_panel(struct drm_panel *panel)
{
	return container_of(panel, struct r69338_panel, panel);
}

static void r69338_reset(struct r69338_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(100);
}

static int r69338_on(struct r69338_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x01);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int r69338_off(struct r69338_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 2);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 121);

	return dsi_ctx.accum_err;
}

static int r69338_prepare(struct drm_panel *panel)
{
	struct r69338_panel *ctx = to_r69338_panel(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	r69338_reset(ctx);

	ret = r69338_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		return ret;
	}

	return 0;
}

static int r69338_unprepare(struct drm_panel *panel)
{
	struct r69338_panel *ctx = to_r69338_panel(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = r69338_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	return 0;
}

static const struct drm_display_mode r69338_mode = {
	.clock = (1080 + 136 + 4 + 52) * (1920 + 4 + 1 + 3) * 60 / 1000,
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

static int r69338_get_modes(struct drm_panel *panel,
			    struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &r69338_mode);
}

static const struct drm_panel_funcs r69338_panel_funcs = {
	.prepare = r69338_prepare,
	.unprepare = r69338_unprepare,
	.get_modes = r69338_get_modes,
};

static int r69338_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct r69338_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct r69338_panel, panel,
				   &r69338_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;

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

static void r69338_remove(struct mipi_dsi_device *dsi)
{
	struct r69338_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id r69338_of_match[] = {
	{ .compatible = "renesas,r69338" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, r69338_of_match);

static struct mipi_dsi_driver r69338_driver = {
	.probe = r69338_probe,
	.remove = r69338_remove,
	.driver = {
		.name = "panel-renesas-r69338",
		.of_match_table = r69338_of_match,
	},
};
module_mipi_dsi_driver(r69338_driver);

MODULE_AUTHOR("Aman <duckyduckg65@gmail.com>");
MODULE_AUTHOR("Zoro-15 <214566349+Zoro-15@users.noreply.github.com>");
MODULE_DESCRIPTION("DRM driver for Renesas/Raydium R69338 1080p video mode DSI panel");
MODULE_LICENSE("GPL");
