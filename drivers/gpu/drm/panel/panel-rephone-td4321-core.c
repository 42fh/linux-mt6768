// SPDX-License-Identifier: GPL-2.0-only
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include "rephone-panel-lifecycle.h"

struct rephone_panel {
	struct drm_panel panel;
	struct rephone_td4321 lifecycle;
	struct gpio_desc *enable;
	bool retain_for_gestures;
	struct drm_display_mode mode;
	struct mutex lock;
};

static struct rephone_panel *to_rephone_panel(struct drm_panel *panel)
{
	return container_of(panel, struct rephone_panel, panel);
}

/* Timing is board data until a measured native mode can replace the draft. */
static bool rephone_panel_mode_valid(const struct drm_display_mode *mode)
{
	return mode->clock > 0 && mode->hdisplay == 1080 && mode->vdisplay == 2340 &&
	       mode->hsync_start >= mode->hdisplay &&
	       mode->hsync_end > mode->hsync_start && mode->htotal >= mode->hsync_end &&
	       mode->vsync_start >= mode->vdisplay &&
	       mode->vsync_end > mode->vsync_start && mode->vtotal >= mode->vsync_end &&
	       !(mode->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN)) &&
	       mode->vscan <= 1;
}

static int rephone_panel_prepare(struct drm_panel *panel)
{
	struct rephone_panel *ctx = to_rephone_panel(panel);
	int ret = 0, level;

	mutex_lock(&ctx->lock);
	if (ctx->lifecycle.prepared)
		goto out;
	/* DRM may skip unprepare after a failed prepare: retry our own cleanup. */
	if (ctx->lifecycle.vsp_enabled || ctx->lifecycle.vsn_enabled) {
		ret = rephone_td4321_unprepare(&ctx->lifecycle);
		if (ret)
			goto out;
	}
	level = gpiod_get_value_cansleep(ctx->lifecycle.reset);
	if (level < 0) {
		ret = level;
		goto out;
	}
	ret = gpiod_direction_output(ctx->lifecycle.reset, level);
	if (ret)
		goto out;
	ret = rephone_td4321_prepare(&ctx->lifecycle);
	if (ret)
		dev_err(panel->dev, "Panel prepare failed: %d, cleanup: %d\n",
			ret, ctx->lifecycle.cleanup_error);
out:
	mutex_unlock(&ctx->lock);
	return ret;
}

static int rephone_panel_unprepare(struct drm_panel *panel)
{
	struct rephone_panel *ctx = to_rephone_panel(panel);
	int ret;

	mutex_lock(&ctx->lock);
	/*
	 * DRM has already blanked the backlight. Keep the assembly running
	 * while the host stops scanout, without sending DCS sleep.
	 */
	if (ctx->retain_for_gestures && ctx->lifecycle.prepared) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	ret = rephone_td4321_unprepare(&ctx->lifecycle);
	if (ret)
		dev_err(panel->dev, "Panel unprepare failed: %d, cleanup: %d\n",
			ret, ctx->lifecycle.cleanup_error);
	mutex_unlock(&ctx->lock);

	/*
	 * The panel needs reinitialization even if sleep or rail release
	 * failed. Let DRM clear prepared so the next prepare can retry any
	 * outstanding regulator releases before running the reset sequence.
	 */
	return 0;
}

static int rephone_panel_get_modes(struct drm_panel *panel,
				   struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &to_rephone_panel(panel)->mode);
	if (!mode)
		return -ENOMEM;
	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = to_rephone_panel(panel)->mode.width_mm;
	connector->display_info.height_mm = to_rephone_panel(panel)->mode.height_mm;
	return 1;
}

static const struct drm_panel_funcs rephone_panel_funcs = {
	.prepare = rephone_panel_prepare,
	.unprepare = rephone_panel_unprepare,
	.get_modes = rephone_panel_get_modes,
};

static int rephone_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct rephone_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct rephone_panel, panel,
				   &rephone_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	/* DCS prepare/unprepare require the DSI host clocks and LP command path. */
	ctx->panel.prepare_prev_first = true;
	mutex_init(&ctx->lock);
	ctx->retain_for_gestures = of_property_read_bool(dev->of_node,
						       "gigaset,retain-for-gestures");
	ret = of_get_drm_panel_display_mode(dev->of_node, &ctx->mode, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "Explicit panel timing is required\n");
	if (!rephone_panel_mode_valid(&ctx->mode))
		return dev_err_probe(dev, -EINVAL, "Unsupported panel timing\n");
	ctx->lifecycle.vsp = devm_regulator_get(dev, "vsp");
	if (IS_ERR(ctx->lifecycle.vsp))
		return dev_err_probe(dev, PTR_ERR(ctx->lifecycle.vsp),
				     "Cannot acquire positive bias\n");
	ctx->lifecycle.vsn = devm_regulator_get(dev, "vsn");
	if (IS_ERR(ctx->lifecycle.vsn))
		return dev_err_probe(dev, PTR_ERR(ctx->lifecycle.vsn),
				     "Cannot acquire negative bias\n");
	/* Keep inherited reset level until the first deliberate prepare. */
	ctx->lifecycle.reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->lifecycle.reset))
		return dev_err_probe(dev, PTR_ERR(ctx->lifecycle.reset),
				     "Cannot acquire panel reset GPIO\n");
	if (!gpiod_is_active_low(ctx->lifecycle.reset))
		return dev_err_probe(dev, -EINVAL, "Panel reset must be active-low\n");
	/* Shipped Rephone LK holds this asserted across panel sleep/reset cycles. */
	ctx->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(ctx->enable))
		return dev_err_probe(dev, PTR_ERR(ctx->enable),
				     "Cannot acquire panel enable GPIO\n");
	if (ctx->enable) {
		if (gpiod_is_active_low(ctx->enable))
			return dev_err_probe(dev, -EINVAL,
					     "Panel enable must be active-high\n");
		ret = gpiod_direction_output(ctx->enable, 1);
		if (ret)
			return dev_err_probe(dev, ret,
					     "Cannot assert panel enable\n");
	}
	ctx->lifecycle.dsi = dsi;
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;
	mipi_dsi_set_drvdata(dsi, ctx);
	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot acquire panel backlight\n");
	drm_panel_add(&ctx->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Cannot attach panel to DSI host\n");
	}
	return 0;
}

static void rephone_panel_remove(struct mipi_dsi_device *dsi)
{
	struct rephone_panel *ctx = mipi_dsi_get_drvdata(dsi);

	mutex_lock(&ctx->lock);
	ctx->retain_for_gestures = false;
	mutex_unlock(&ctx->lock);
	if (ctx->panel.enabled)
		drm_panel_disable(&ctx->panel);
	if (ctx->panel.prepared)
		drm_panel_unprepare(&ctx->panel);
	/* A failed prepare can retain references without DRM marking prepared. */
	if (ctx->lifecycle.vsp_enabled || ctx->lifecycle.vsn_enabled)
		rephone_panel_unprepare(&ctx->panel);
	drm_panel_remove(&ctx->panel);
	mipi_dsi_detach(dsi);
}

/* Local board assembly identity; full power/timing/DMA validation is pending. */
static const struct of_device_id rephone_panel_of_match[] = {
	{ .compatible = "gigaset,rephone-panel" },
	{ }
};
MODULE_DEVICE_TABLE(of, rephone_panel_of_match);

static struct mipi_dsi_driver rephone_panel_driver = {
	.probe = rephone_panel_probe,
	.remove = rephone_panel_remove,
	.driver = {
		.name = "panel-rephone-td4321",
		.of_match_table = rephone_panel_of_match,
	},
};
module_mipi_dsi_driver(rephone_panel_driver);

MODULE_DESCRIPTION("Experimental Rephone AUO TD4321 DSI panel");
MODULE_LICENSE("GPL");
