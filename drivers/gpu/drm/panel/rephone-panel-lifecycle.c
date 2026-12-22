// SPDX-License-Identifier: GPL-2.0-only
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>

#include "rephone-panel-commands.h"
#include "rephone-panel-lifecycle.h"

/* Match the vendor TPS65132 path: VSP, 1 ms, VSN; reverse on release. */
static int rephone_td4321_disable_bias(struct rephone_td4321 *ctx)
{
	int ret;

	if (ctx->vsn_enabled) {
		ret = regulator_disable(ctx->vsn);
		if (ret)
			return ret;
		ctx->vsn_enabled = false;
		msleep(1);
	}
	if (ctx->vsp_enabled) {
		ret = regulator_disable(ctx->vsp);
		if (ret)
			return ret;
		ctx->vsp_enabled = false;
	}
	return 0;
}

/* The reset descriptor must use GPIO_ACTIVE_LOW: logical 1 asserts reset. */
int rephone_td4321_prepare(struct rephone_td4321 *ctx)
{
	int ret, bias_ret;

	if (ctx->prepared)
		return 0;
	if (ctx->vsp_enabled || ctx->vsn_enabled)
		return -EBUSY;

	ctx->cleanup_error = 0;
	ret = regulator_enable(ctx->vsp);
	if (ret)
		return ret;
	ctx->vsp_enabled = true;
	msleep(1);
	ret = regulator_enable(ctx->vsn);
	if (ret)
		goto disable_bias;
	ctx->vsn_enabled = true;
	msleep(10);
	ret = gpiod_set_value_cansleep(ctx->reset, 0);
	if (ret)
		goto assert_reset;
	msleep(10);
	ret = gpiod_set_value_cansleep(ctx->reset, 1);
	if (ret)
		goto assert_reset;
	msleep(10);
	ret = gpiod_set_value_cansleep(ctx->reset, 0);
	if (ret)
		goto assert_reset;
	msleep(60);

	ret = rephone_td4321_init_commands(ctx->dsi);
	if (ret)
		goto assert_reset;
	ctx->prepared = true;
	return 0;

assert_reset:
	ctx->cleanup_error = gpiod_set_value_cansleep(ctx->reset, 1);
disable_bias:
	bias_ret = rephone_td4321_disable_bias(ctx);
	if (bias_ret)
		ctx->cleanup_error = bias_ret;
	return ret;
}

EXPORT_SYMBOL_GPL(rephone_td4321_prepare);

int rephone_td4321_unprepare(struct rephone_td4321 *ctx)
{
	int command_ret = 0, reset_ret;

	if (!ctx->vsp_enabled && !ctx->vsn_enabled)
		return 0;

	/* Even a failed sleep command must not skip ordered power cleanup. */
	if (ctx->prepared)
		command_ret = rephone_td4321_suspend_commands(ctx->dsi);
	ctx->cleanup_error = rephone_td4321_disable_bias(ctx);
	msleep(10);
	reset_ret = gpiod_set_value_cansleep(ctx->reset, 1);
	if (!ctx->cleanup_error)
		ctx->cleanup_error = reset_ret;
	msleep(10);
	ctx->prepared = false;
	return command_ret ? command_ret : ctx->cleanup_error;
}

EXPORT_SYMBOL_GPL(rephone_td4321_unprepare);

MODULE_DESCRIPTION("Rephone TD4321 command and ordered bias lifecycle support");
MODULE_LICENSE("GPL");
