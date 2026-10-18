/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_PANEL_COMMANDS_H
#define REPHONE_PANEL_COMMANDS_H

struct mipi_dsi_device;

int rephone_td4321_init_commands(struct mipi_dsi_device *dsi);
int rephone_td4321_suspend_commands(struct mipi_dsi_device *dsi);

#endif
