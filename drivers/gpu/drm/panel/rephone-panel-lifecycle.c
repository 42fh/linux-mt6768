// SPDX-License-Identifier: GPL-2.0-only
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>

#include "rephone-panel-commands.h"
#include "rephone-panel-lifecycle.h"

/* The reset descriptor must use GPIO_ACTIVE_LOW: logical 1 asserts reset. */
int rephone_td4321_prepare(struct rephone_td4321 *ctx)
{
	int ret;

	if (ctx->prepared)
		return 0;
	if (ctx->supplies_enabled)
		return -EBUSY;

	ret = regulator_bulk_enable(ctx->num_supplies, ctx->supplies);
	if (ret)
		return ret;
	ctx->supplies_enabled = true;
	msleep(10);
	gpiod_set_value_cansleep(ctx->reset, 0);
	msleep(10);
	gpiod_set_value_cansleep(ctx->reset, 1);
	msleep(10);
	gpiod_set_value_cansleep(ctx->reset, 0);
	msleep(60);

	ret = rephone_td4321_init_commands(ctx->dsi);
	if (ret) {
		gpiod_set_value_cansleep(ctx->reset, 1);
		ctx->cleanup_error = regulator_bulk_disable(ctx->num_supplies,
						    ctx->supplies);
		if (!ctx->cleanup_error)
			ctx->supplies_enabled = false;
		return ret;
	}
	ctx->prepared = true;
	return 0;
}

int rephone_td4321_unprepare(struct rephone_td4321 *ctx)
{
	int command_ret, supply_ret;

	if (!ctx->supplies_enabled)
		return 0;

	/* Even a failed sleep command must not skip power cleanup. */
	command_ret = ctx->prepared ?
		rephone_td4321_suspend_commands(ctx->dsi) : 0;
	supply_ret = regulator_bulk_disable(ctx->num_supplies, ctx->supplies);
	ctx->cleanup_error = supply_ret;
	msleep(10);
	gpiod_set_value_cansleep(ctx->reset, 1);
	msleep(10);
	ctx->prepared = false;
	if (!supply_ret)
		ctx->supplies_enabled = false;
	return command_ret ? command_ret : supply_ret;
}
