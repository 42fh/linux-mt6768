// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rephone OV64B40 and S5K4H7YX binned modes.
 * Register sequences adapted from MediaTek vendor sensor drivers.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-event.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

struct ov_reg { u16 reg; u8 value; };
#include "ov64b40-mode.h"
#include "s5k4h7yx-preview.h"

#define OV64B40 0x566442
#define S5K4H7YX 0x487b
#define STREAM 0x0100

struct rear_mode {
	u32 id, bus_code, width, height, xclk_rate;
	u32 pixel_rate, line_length, frame_length, exposure, gain_min, gain_max;
	u16 id_reg;
	u8 id_length;
	u8 exposure_step;
};

static const struct rear_mode ov64_mode = {
	.id = OV64B40, .bus_code = MEDIA_BUS_FMT_SBGGR10_1X10,
	.width = 4624, .height = 3472, .xclk_rate = 12000000,
	/* Table reports 115 MHz over 936 internal timing units per line. */
	.pixel_rate = 568119658, .line_length = 4624, .frame_length = 4102,
	.exposure = 4076, .exposure_step = 2,
	.gain_min = 0x100, .gain_max = 0xf80,
	.id_reg = 0x300a, .id_length = 3,
};

static const struct rear_mode s5k4_mode = {
	.id = S5K4H7YX, .bus_code = MEDIA_BUS_FMT_SGBRG10_1X10,
	.width = 1632, .height = 1224, .xclk_rate = 24000000,
	.pixel_rate = 280000000, .line_length = 3688, .frame_length = 2530,
	.exposure = 520, .exposure_step = 1,
	.gain_min = 0x20, .gain_max = 0x200,
	.id_reg = 0x0000, .id_length = 2,
};

struct rear_sensor {
	struct i2c_client *client;
	const struct rear_mode *mode;
	struct clk *xclk, *parent, *previous_parent;
	struct regulator *io, *analog, *digital;
	struct gpio_desc *reset, *pwdn, *analog_enable, *digital_enable;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler controls;
	struct mutex lock;
	struct kref ref;
	bool releasing;
	bool streaming;
};

static struct rear_sensor *to_rear(struct v4l2_subdev *sd)
{
	return container_of(sd, struct rear_sensor, sd);
}

static int rear_write(struct rear_sensor *sensor, u16 reg, u8 value)
{
	u8 data[] = { reg >> 8, reg, value };
	int ret = i2c_master_send(sensor->client, data, sizeof(data));

	return ret == sizeof(data) ? 0 : ret < 0 ? ret : -EIO;
}

static int rear_identify(struct rear_sensor *sensor)
{
	struct i2c_client *client = sensor->client;
	const struct rear_mode *mode = sensor->mode;
	u8 pointer[] = { mode->id_reg >> 8, mode->id_reg };
	u8 id[3];
	struct i2c_msg msgs[] = {
		{ .addr = client->addr, .len = sizeof(pointer), .buf = pointer },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = mode->id_length, .buf = id },
	};
	u32 value = 0;
	unsigned int i;
	int ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;
	for (i = 0; i < mode->id_length; ++i)
		value = (value << 8) | id[i];
	return value == mode->id ? 0 : -ENODEV;
}

static int rear_power_on(struct device *dev)
{
	struct rear_sensor *sensor = to_rear(dev_get_drvdata(dev));
	bool samsung = sensor->mode->id == S5K4H7YX;
	int ret;

	ret = pinctrl_pm_select_default_state(dev);
	if (ret)
		return ret;
	gpiod_set_value_cansleep(sensor->reset, 1);
	gpiod_set_value_cansleep(sensor->pwdn, sensor->mode->id != S5K4H7YX);
	if (!samsung)
		usleep_range(3000, 3500);
	sensor->previous_parent = clk_get_parent(sensor->xclk);
	ret = clk_set_parent(sensor->xclk, sensor->parent);
	if (ret)
		goto sleep_pins;
	if (clk_get_rate(sensor->xclk) != sensor->mode->xclk_rate) {
		ret = -EINVAL;
		goto restore_parent;
	}
	ret = clk_prepare_enable(sensor->xclk);
	if (ret)
		goto restore_parent;
	ret = regulator_enable(sensor->io);
	if (ret)
		goto disable_clock;
	if (samsung) {
		usleep_range(1000, 1500);
		ret = regulator_enable(sensor->digital);
		if (ret)
			goto disable_io;
		usleep_range(2000, 2500);
		ret = regulator_enable(sensor->analog);
		if (ret)
			goto disable_digital;
		usleep_range(1000, 1500);
	} else {
		gpiod_set_value_cansleep(sensor->analog_enable, 1);
		gpiod_set_value_cansleep(sensor->digital_enable, 1);
	}
	gpiod_set_value_cansleep(sensor->pwdn, samsung);
	gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(samsung ? 1000 : 5000, samsung ? 1500 : 6000);
	return 0;

disable_digital:
	regulator_disable(sensor->digital);
disable_io:
	regulator_disable(sensor->io);
disable_clock:
	clk_disable_unprepare(sensor->xclk);
restore_parent:
	if (sensor->previous_parent)
		clk_set_parent(sensor->xclk, sensor->previous_parent);
sleep_pins:
	pinctrl_pm_select_sleep_state(dev);
	return ret;
}

static int rear_power_off(struct device *dev)
{
	struct rear_sensor *sensor = to_rear(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(sensor->reset, 1);
	gpiod_set_value_cansleep(sensor->pwdn, sensor->mode->id != S5K4H7YX);
	if (sensor->mode->id == S5K4H7YX) {
		regulator_disable(sensor->analog);
		regulator_disable(sensor->digital);
	} else {
		gpiod_set_value_cansleep(sensor->digital_enable, 0);
		gpiod_set_value_cansleep(sensor->analog_enable, 0);
	}
	regulator_disable(sensor->io);
	clk_disable_unprepare(sensor->xclk);
	if (sensor->previous_parent)
		clk_set_parent(sensor->xclk, sensor->previous_parent);
	pinctrl_pm_select_sleep_state(dev);
	return 0;
}

static void rear_disable_pm(struct device *dev)
{
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev)) {
		rear_power_off(dev);
		pm_runtime_set_suspended(dev);
	}
}

static int rear_program(struct rear_sensor *sensor)
{
	static const struct ov_reg no_pdaf[] = {
		{ 0x3684, 0x05 }, { 0x45c0, 0x01 }, { 0x4641, 0x30 },
		{ 0x4643, 0x04 }, { 0x480e, 0x00 },
	};
	unsigned int i;
	int ret;

	if (sensor->mode->id == S5K4H7YX) {
		for (i = 0; i < ARRAY_SIZE(preview); i++) {
			ret = rear_write(sensor, preview[i].reg, preview[i].value);
			if (ret)
				return ret;
		}
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(init_mode); i++) {
		ret = rear_write(sensor, init_mode[i].reg, init_mode[i].value);
		if (ret)
			return ret;
		if (init_mode[i].reg == 0x0103)
			msleep(20);
	}
	for (i = 0; i < ARRAY_SIZE(preview_mode); i++) {
		ret = rear_write(sensor, preview_mode[i].reg, preview_mode[i].value);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(no_pdaf); i++) {
		ret = rear_write(sensor, no_pdaf[i].reg, no_pdaf[i].value);
		if (ret)
			return ret;
	}
	return 0;
}

static int rear_set_control(struct v4l2_ctrl *ctrl)
{
	struct rear_sensor *sensor = container_of(ctrl->handler, struct rear_sensor, controls);
	struct device *dev = &sensor->client->dev;
	bool samsung = sensor->mode->id == S5K4H7YX;
	u16 reg;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		reg = samsung ? 0x0202 : 0x3501;
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		reg = samsung ? 0x0204 : 0x3508;
		break;
	default:
		return 0;
	}
	ret = pm_runtime_get_if_in_use(dev);
	if (ret <= 0)
		return ret;

	ret = rear_write(sensor, reg, ctrl->val >> 8);
	if (!ret)
		ret = rear_write(sensor, reg + 1, ctrl->val);
	pm_runtime_put(dev);
	return ret;
}

static const struct v4l2_ctrl_ops rear_ctrl_ops = { .s_ctrl = rear_set_control };

static int rear_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct rear_sensor *sensor = to_rear(sd);
	struct device *dev = &sensor->client->dev;
	int ret = 0;

	mutex_lock(&sensor->lock);
	if (sensor->streaming == !!enable)
		goto unlock;
	if (!enable) {
		ret = rear_write(sensor, STREAM, 0);
		/* Vendor OV64B40 streaming_control waits before power removal. */
		if (!ret && sensor->mode->id == OV64B40)
			msleep(30);
		sensor->streaming = false;
		pm_runtime_put_sync(dev);
		goto unlock;
	}
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto unlock;
	ret = rear_program(sensor);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&sensor->controls);
	if (!ret)
		ret = rear_write(sensor, STREAM, 1);
	if (ret) {
		rear_write(sensor, STREAM, 0);
		pm_runtime_put_sync(dev);
	} else {
		sensor->streaming = true;
	}
unlock:
	mutex_unlock(&sensor->lock);
	return ret;
}

static int rear_get_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			struct v4l2_subdev_format *fmt)
{
	const struct rear_mode *mode = to_rear(sd)->mode;

	if (fmt->pad)
		return -EINVAL;
	fmt->format = (struct v4l2_mbus_framefmt) {
		.width = mode->width, .height = mode->height,
		.code = mode->bus_code, .field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.xfer_func = V4L2_XFER_FUNC_NONE,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
	return 0;
}

static int rear_set_fmt(struct v4l2_subdev *sd, const struct v4l2_subdev_client_info *ci,
			struct v4l2_subdev_state *state, struct v4l2_subdev_format *fmt)
{
	return rear_get_fmt(sd, state, fmt);
}

static int rear_enum_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index)
		return -EINVAL;
	code->code = to_rear(sd)->mode->bus_code;
	return 0;
}

static int rear_enum_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			   struct v4l2_subdev_frame_size_enum *size)
{
	const struct rear_mode *mode = to_rear(sd)->mode;

	if (size->pad || size->index || size->code != mode->bus_code)
		return -EINVAL;
	size->min_width = size->max_width = mode->width;
	size->min_height = size->max_height = mode->height;
	return 0;
}

static int rear_selection(struct v4l2_subdev *sd, const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state, struct v4l2_subdev_selection *sel)
{
	const struct rear_mode *mode = to_rear(sd)->mode;

	if (sel->pad)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->flags = 0;
		/* Both preview modes bin the entire active array 2x2. */
		sel->r = (struct v4l2_rect) {
			.width = mode->width * 2,
			.height = mode->height * 2,
		};
		return 0;
	default:
		return -EINVAL;
	}
}

static int rear_set_selection(struct v4l2_subdev *sd,
			      const struct v4l2_subdev_client_info *ci,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_selection *sel)
{
	/* The supported sensor mode has a fixed crop. */
	if (sel->target != V4L2_SEL_TGT_CROP || sel->flags)
		return -EINVAL;

	return rear_selection(sd, ci, state, sel);
}

static const struct v4l2_subdev_core_ops rear_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops rear_video_ops = { .s_stream = rear_s_stream };
static const struct v4l2_subdev_pad_ops rear_pad_ops = {
	.get_fmt = rear_get_fmt, .set_fmt = rear_set_fmt, .enum_mbus_code = rear_enum_code,
	.enum_frame_size = rear_enum_size, .get_selection = rear_selection,
	.set_selection = rear_set_selection,
};
static const struct v4l2_subdev_ops rear_ops = {
	.core = &rear_core_ops,
	.video = &rear_video_ops,
	.pad = &rear_pad_ops,
};

static void rear_fixed_control(struct rear_sensor *sensor, u32 id, s64 value)
{
	struct v4l2_ctrl *ctrl;

	ctrl = v4l2_ctrl_new_std(&sensor->controls, NULL, id, value, value, 1, value);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
}

static int rear_get_power(struct rear_sensor *sensor)
{
	struct device *dev = &sensor->client->dev;
	int ret;

	sensor->xclk = devm_v4l2_sensor_clk_get(dev, "xclk");
	if (IS_ERR(sensor->xclk))
		return PTR_ERR(sensor->xclk);
	sensor->parent = devm_clk_get(dev, "xclk-parent");
	if (IS_ERR(sensor->parent))
		return PTR_ERR(sensor->parent);
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return PTR_ERR(sensor->reset);
	/* Macro PDN uses the factory physical low-off/high-on levels. */
	sensor->pwdn = devm_gpiod_get(dev, "powerdown",
				     sensor->mode->id == S5K4H7YX ? GPIOD_OUT_LOW : GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->pwdn))
		return PTR_ERR(sensor->pwdn);
	sensor->io = devm_regulator_get(dev, "dovdd");
	if (IS_ERR(sensor->io))
		return PTR_ERR(sensor->io);
	ret = regulator_set_voltage(sensor->io, 1800000, 1800000);
	if (ret)
		return ret;
	if (sensor->mode->id == S5K4H7YX) {
		sensor->analog = devm_regulator_get(dev, "avdd");
		if (IS_ERR(sensor->analog))
			return PTR_ERR(sensor->analog);
		sensor->digital = devm_regulator_get(dev, "dvdd");
		if (IS_ERR(sensor->digital))
			return PTR_ERR(sensor->digital);
		ret = regulator_set_voltage(sensor->analog, 2800000, 2800000);
		if (ret)
			return ret;
		return regulator_set_voltage(sensor->digital, 1200000, 1200000);
	}
	sensor->analog_enable = devm_gpiod_get(dev, "analog-enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->analog_enable))
		return PTR_ERR(sensor->analog_enable);
	sensor->digital_enable = devm_gpiod_get(dev, "digital-enable", GPIOD_OUT_LOW);
	return PTR_ERR_OR_ZERO(sensor->digital_enable);
}


static void rear_free(struct kref *ref)
{
	struct rear_sensor *sensor = container_of(ref, struct rear_sensor, ref);

	v4l2_ctrl_handler_free(&sensor->controls);
	media_entity_cleanup(&sensor->sd.entity);
	mutex_destroy(&sensor->lock);
	kfree(sensor);
}

static void rear_put(void *data)
{
	struct rear_sensor *sensor = data;

	kref_put(&sensor->ref, rear_free);
}

static int rear_registered(struct v4l2_subdev *sd)
{
	/* A file may still hold the previous bridge's subdevice node. */
	return READ_ONCE(to_rear(sd)->releasing) ? -EBUSY : 0;
}

static void rear_unregistered(struct v4l2_subdev *sd)
{
	struct rear_sensor *sensor = to_rear(sd);

	kref_get(&sensor->ref);
	WRITE_ONCE(sensor->releasing, true);
}

static void rear_release(struct v4l2_subdev *sd)
{
	struct rear_sensor *sensor = to_rear(sd);

	/* Registration error cleanup may also release a devnode. */
	if (xchg(&sensor->releasing, false))
		rear_put(sensor);
}

static const struct v4l2_subdev_internal_ops rear_internal_ops = {
	.registered = rear_registered,
	.unregistered = rear_unregistered,
	.release = rear_release,
};

static int rear_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *endpoint;
	struct rear_sensor *sensor;
	const struct rear_mode *mode = i2c_get_match_data(client);
	int ret;

	if (!mode || !i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EINVAL;
	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret || ep.bus.mipi_csi2.num_data_lanes != 4)
		return -EINVAL;
	sensor = kzalloc_obj(*sensor);
	if (!sensor)
		return -ENOMEM;

	kref_init(&sensor->ref);
	mutex_init(&sensor->lock);
	ret = devm_add_action_or_reset(dev, rear_put, sensor);
	if (ret)
		return ret;

	sensor->client = client;
	sensor->mode = mode;
	ret = rear_get_power(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot get sensor power resources\n");
	v4l2_i2c_subdev_init(&sensor->sd, client, &rear_ops);
	sensor->sd.internal_ops = &rear_internal_ops;
	/* The common I2C driver has two model IDs. Expose the model to userspace. */
	snprintf(sensor->sd.name, sizeof(sensor->sd.name), "%s %s",
		 mode->id == OV64B40 ? "ov64b40" : "s5k4h7yx", dev_name(dev));
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;
	v4l2_ctrl_handler_init(&sensor->controls, 7);
	sensor->controls.lock = &sensor->lock;
	v4l2_ctrl_new_std(&sensor->controls, &rear_ctrl_ops, V4L2_CID_EXPOSURE,
			  8, mode->frame_length - 8, mode->exposure_step, mode->exposure);
	v4l2_ctrl_new_std(&sensor->controls, &rear_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  mode->gain_min, mode->gain_max, 1, mode->gain_min);
	rear_fixed_control(sensor, V4L2_CID_PIXEL_RATE, mode->pixel_rate);
	rear_fixed_control(sensor, V4L2_CID_HBLANK, mode->line_length > mode->width ?
			   mode->line_length - mode->width : 0);
	rear_fixed_control(sensor, V4L2_CID_VBLANK, mode->frame_length - mode->height);
	ret = v4l2_fwnode_device_parse(dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(&sensor->controls, &rear_ctrl_ops, &props);
	if (ret || sensor->controls.error)
		return ret ?: sensor->controls.error;
	sensor->sd.ctrl_handler = &sensor->controls;
	ret = rear_power_on(dev);
	if (ret)
		return ret;
	ret = rear_identify(sensor);
	rear_power_off(dev);
	if (ret) {
		dev_err_probe(dev, ret, "Rear sensor identity read failed\n");
		return ret;
	}
	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (!ret)
		return 0;
	rear_disable_pm(dev);
	return ret;
}

static void rear_remove(struct i2c_client *client)
{
	struct rear_sensor *sensor = to_rear(i2c_get_clientdata(client));

	v4l2_async_unregister_subdev(&sensor->sd);
	rear_s_stream(&sensor->sd, 0);
	rear_disable_pm(&client->dev);
}

static const struct dev_pm_ops rear_pm_ops = {
	SET_RUNTIME_PM_OPS(rear_power_off, rear_power_on, NULL)
};
static const struct of_device_id rear_of_match[] = {
	{ .compatible = "ovti,ov64b40", .data = &ov64_mode },
	{ .compatible = "samsung,s5k4h7yx", .data = &s5k4_mode },
	{}
};
MODULE_DEVICE_TABLE(of, rear_of_match);
static struct i2c_driver rear_driver = {
	.driver = { .name = "rephone-rear-sensors", .pm = pm_ptr(&rear_pm_ops),
		    .of_match_table = rear_of_match },
	.probe = rear_probe, .remove = rear_remove,
};
module_i2c_driver(rear_driver);
MODULE_DESCRIPTION("OV64B40 and S5K4H7YX binned Bayer camera sensors");
MODULE_LICENSE("GPL");
