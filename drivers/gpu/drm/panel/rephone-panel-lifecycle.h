/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_PANEL_LIFECYCLE_H
#define REPHONE_PANEL_LIFECYCLE_H

#include <linux/types.h>

struct gpio_desc;
struct mipi_dsi_device;
struct regulator_bulk_data;

struct rephone_td4321 {
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset;
	struct regulator_bulk_data *supplies;
	unsigned int num_supplies;
	/* Cleanup may fail independently of the command error returned to DRM. */
	int cleanup_error;
	bool supplies_enabled;
	bool prepared;
};

int rephone_td4321_prepare(struct rephone_td4321 *ctx);
int rephone_td4321_unprepare(struct rephone_td4321 *ctx);

#endif
