// SPDX-License-Identifier: GPL-2.0-only
/* OV16A1Q, fixed 2328x1748 binned Bayer mode.
 * Register data and power ordering derived from Gigaset's published MediaTek
 * kernel-4.14 OV16A1Q driver; original notice retained in ov16a1q-tables.h.
 * See local camera provenance for the exact source hash and adaptations.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define OV16_WIDTH 2328
#define OV16_HEIGHT 1748
#define OV16_VTS 3920
#define OV16_EXPOSURE_MAX (OV16_VTS - 8)
/* Vendor timing clock100MHz and HTS850 imply an 8.5us line. Express the
 * same period in a three-pixel timing domain; this is not the MIPI link rate.
 */
#define OV16_PIXEL_RATE 300000000
#define OV16_LINE_LENGTH 2550
struct ov16_reg { u16 reg; u8 value; u16 delay_ms; };
#include "ov16a1q-tables.h"
struct ov16a1q {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler controls;
	struct mutex lock;
	struct kref ref;
	bool releasing;
	struct i2c_client *client;
	struct clk *xclk;
	struct regulator *dovdd, *avdd, *dvdd;
	struct gpio_desc *reset, *pwdn;
	bool streaming;
};
static inline struct ov16a1q *to_ov16(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov16a1q, sd);
}
static int ov16_write(struct ov16a1q *ov, u16 reg, u8 value)
{
	u8 data[] = { reg >> 8, reg & 0xff, value };
	int ret = i2c_master_send(ov->client, data, sizeof(data));

	return ret == sizeof(data) ? 0 : ret < 0 ? ret : -EIO;
}
static int ov16_read_id(struct ov16a1q *ov)
{
	u8 addr[] = { 0x30, 0x0a }, id[3];
	struct i2c_msg msgs[] = {
		{ .addr = ov->client->addr, .len = 2, .buf = addr },
		{ .addr = ov->client->addr, .flags = I2C_M_RD, .len = 3, .buf = id },
	};
	int ret = i2c_transfer(ov->client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;
	return id[0] == 0x56 && id[1] == 0x16 && id[2] == 0x41 ? 0 : -ENODEV;
}
static int ov16_table(struct ov16a1q *ov, const struct ov16_reg *table, size_t count)
{
	unsigned int i;
	int ret;

	for (i = 0; i < count; i++) {
		if (table[i].delay_ms) {
			msleep(table[i].delay_ms);
			continue;
		}
		ret = ov16_write(ov, table[i].reg, table[i].value);
		if (ret)
			return ret;
	}
	return 0;
}
static int ov16_power_on(struct device *dev)
{
	struct ov16a1q *ov = to_ov16(dev_get_drvdata(dev));
	int ret;

	if (clk_get_rate(ov->xclk) != 24000000) {
		dev_err(dev, "xclk must be 24 MHz\n");
		return -EINVAL;
	}

	ret = pinctrl_pm_select_default_state(dev);
	if (ret)
		return ret;
	gpiod_set_value_cansleep(ov->reset, 1);
	gpiod_set_value_cansleep(ov->pwdn, 1);
	ret = clk_prepare_enable(ov->xclk);
	if (ret)
		goto sleep_pins;
	ret = regulator_enable(ov->dovdd);
	if (ret)
		goto disable_clock;
	usleep_range(1000, 1500);
	ret = regulator_enable(ov->avdd);
	if (ret)
		goto disable_dovdd;
	usleep_range(1000, 1500);
	ret = regulator_enable(ov->dvdd);
	if (ret)
		goto disable_avdd;
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ov->reset, 0);
	usleep_range(2000, 3000);
	return 0;

disable_avdd:
	regulator_disable(ov->avdd);
disable_dovdd:
	regulator_disable(ov->dovdd);
disable_clock:
	clk_disable_unprepare(ov->xclk);
sleep_pins:
	pinctrl_pm_select_sleep_state(dev);
	return ret;
}

static int ov16_power_off(struct device *dev)
{
	struct ov16a1q *ov = to_ov16(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(ov->reset, 1);
	gpiod_set_value_cansleep(ov->pwdn, 1);
	regulator_disable(ov->dvdd);
	regulator_disable(ov->avdd);
	regulator_disable(ov->dovdd);
	clk_disable_unprepare(ov->xclk);
	pinctrl_pm_select_sleep_state(dev);
	return 0;
}

static void ov16_disable_pm(struct device *dev)
{
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev)) {
		ov16_power_off(dev);
		pm_runtime_set_suspended(dev);
	}
}

static int ov16_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov16a1q *ov = container_of(ctrl->handler, struct ov16a1q, controls);
	struct device *dev = &ov->client->dev;
	int ret;

	ret = pm_runtime_get_if_in_use(dev);
	if (ret <= 0)
		return ret;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = ov16_write(ov, 0x3500, ctrl->val >> 16);
		if (!ret)
			ret = ov16_write(ov, 0x3501, ctrl->val >> 8);
		if (!ret)
			ret = ov16_write(ov, 0x3502, ctrl->val & 0xfe);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = ov16_write(ov, 0x3508, ctrl->val >> 8);
		if (!ret)
			ret = ov16_write(ov, 0x3509, ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = ov16_write(ov, 0x5081, ctrl->val);
		break;
	default:
		ret = 0;
		break;
	}
	pm_runtime_put(dev);
	return ret;
}
static const struct v4l2_ctrl_ops ov16_ctrl_ops = {
	.s_ctrl = ov16_set_ctrl,
};
static int ov16_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct ov16a1q *ov = to_ov16(sd);
	struct device *dev = &ov->client->dev;
	int ret = 0;

	mutex_lock(&ov->lock);
	if (ov->streaming == !!enable)
		goto unlock;
	if (!enable) {
		ret = ov16_write(ov, 0x0100, 0);
		ov->streaming = false;
		pm_runtime_put_sync(dev);
		goto unlock;
	}
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto unlock;
	ret = ov16_table(ov, ov16_sensor_init, ARRAY_SIZE(ov16_sensor_init));
	if (!ret)
		ret = ov16_table(ov, ov16_preview_setting, ARRAY_SIZE(ov16_preview_setting));
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&ov->controls);
	if (!ret)
		ret = ov16_write(ov, 0x0100, 1);
	if (ret) {
		ov16_write(ov, 0x0100, 0);
		pm_runtime_put_sync(dev);
	} else {
		ov->streaming = true;
	}
unlock:
	mutex_unlock(&ov->lock);
	return ret;
}
static void ov16_format(struct v4l2_mbus_framefmt *fmt)
{
	*fmt = (struct v4l2_mbus_framefmt) {
		.width = OV16_WIDTH, .height = OV16_HEIGHT,
		.code = MEDIA_BUS_FMT_SBGGR10_1X10, .field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.xfer_func = V4L2_XFER_FUNC_NONE,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
}
static int ov16_get_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			struct v4l2_subdev_format *fmt)
{
	if (fmt->pad)
		return -EINVAL;
	ov16_format(&fmt->format);
	return 0;
}
static int ov16_set_fmt(struct v4l2_subdev *sd,
			const struct v4l2_subdev_client_info *ci,
			struct v4l2_subdev_state *state,
			struct v4l2_subdev_format *fmt)
{
	return ov16_get_fmt(sd, state, fmt);
}
static int ov16_enum_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}
static int ov16_enum_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->pad || fse->index || fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;
	fse->min_width = fse->max_width = OV16_WIDTH;
	fse->min_height = fse->max_height = OV16_HEIGHT;
	return 0;
}
static int ov16_get_selection(struct v4l2_subdev *sd,
			     const struct v4l2_subdev_client_info *ci,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_selection *sel)
{
	if (sel->pad)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->flags = 0;
		sel->r = (struct v4l2_rect) { .width = 4656, .height = 3496 };
		return 0;
	default:
		return -EINVAL;
	}
}
static int ov16_set_selection(struct v4l2_subdev *sd,
			      const struct v4l2_subdev_client_info *ci,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_selection *sel)
{
	/* The supported sensor mode has a fixed crop. */
	if (sel->target != V4L2_SEL_TGT_CROP || sel->flags)
		return -EINVAL;

	return ov16_get_selection(sd, ci, state, sel);
}

static const struct v4l2_subdev_core_ops ov16_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops ov16_video_ops = { .s_stream = ov16_s_stream };
static const struct v4l2_subdev_pad_ops ov16_pad_ops = {
	.get_fmt = ov16_get_fmt, .set_fmt = ov16_set_fmt,
	.enum_mbus_code = ov16_enum_code, .enum_frame_size = ov16_enum_size,
	.get_selection = ov16_get_selection,
	.set_selection = ov16_set_selection,
};
static const struct v4l2_subdev_ops ov16_ops = {
	.core = &ov16_core_ops,
	.video = &ov16_video_ops,
	.pad = &ov16_pad_ops,
};

static void ov16_free(struct kref *ref)
{
	struct ov16a1q *ov = container_of(ref, struct ov16a1q, ref);

	v4l2_ctrl_handler_free(&ov->controls);
	media_entity_cleanup(&ov->sd.entity);
	mutex_destroy(&ov->lock);
	kfree(ov);
}

static void ov16_put(void *data)
{
	struct ov16a1q *ov = data;

	kref_put(&ov->ref, ov16_free);
}

static int ov16_registered(struct v4l2_subdev *sd)
{
	/* A file may still hold the previous bridge's subdevice node. */
	return READ_ONCE(to_ov16(sd)->releasing) ? -EBUSY : 0;
}

static void ov16_unregistered(struct v4l2_subdev *sd)
{
	struct ov16a1q *ov = to_ov16(sd);

	kref_get(&ov->ref);
	WRITE_ONCE(ov->releasing, true);
}

static void ov16_release(struct v4l2_subdev *sd)
{
	struct ov16a1q *ov = to_ov16(sd);

	/* Registration error cleanup may also release a devnode. */
	if (xchg(&ov->releasing, false))
		ov16_put(ov);
}

static const struct v4l2_subdev_internal_ops ov16_internal_ops = {
	.registered = ov16_registered,
	.unregistered = ov16_unregistered,
	.release = ov16_release,
};

static int ov16_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct v4l2_fwnode_device_properties props;
	struct fwnode_handle *endpoint;
	struct v4l2_ctrl *ctrl;
	struct ov16a1q *ov;
	static const char * const patterns[] = { "Disabled", "Colour bars" };
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	ov = kzalloc_obj(*ov);
	if (!ov)
		return -ENOMEM;

	kref_init(&ov->ref);
	mutex_init(&ov->lock);
	ret = devm_add_action_or_reset(dev, ov16_put, ov);
	if (ret)
		return ret;

	ov->client = client;
	ov->xclk = devm_v4l2_sensor_clk_get(dev, "xclk");
	if (IS_ERR(ov->xclk))
		return PTR_ERR(ov->xclk);
	ov->dovdd = devm_regulator_get(dev, "dovdd");
	if (IS_ERR(ov->dovdd))
		return PTR_ERR(ov->dovdd);
	ov->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ov->avdd))
		return PTR_ERR(ov->avdd);
	ov->dvdd = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(ov->dvdd))
		return PTR_ERR(ov->dvdd);
	ret = regulator_set_voltage(ov->avdd, 2800000, 2800000);
	if (ret)
		return ret;
	ret = regulator_set_voltage(ov->dovdd, 1800000, 1800000);
	if (ret)
		return ret;
	ret = regulator_set_voltage(ov->dvdd, 1200000, 1200000);
	if (ret)
		return ret;
	ov->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov->reset))
		return PTR_ERR(ov->reset);
	ov->pwdn = devm_gpiod_get(dev, "powerdown", GPIOD_OUT_HIGH);
	if (IS_ERR(ov->pwdn))
		return PTR_ERR(ov->pwdn);
	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret || ep.bus.mipi_csi2.num_data_lanes != 4)
		return -EINVAL;
	v4l2_i2c_subdev_init(&ov->sd, client, &ov16_ops);
	ov->sd.internal_ops = &ov16_internal_ops;
	ov->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	ov->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&ov->sd.entity, 1, &ov->pad);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(&ov->controls, 10);
	ov->controls.lock = &ov->lock;
	v4l2_ctrl_new_std(&ov->controls, &ov16_ctrl_ops, V4L2_CID_EXPOSURE,
			  8, OV16_EXPOSURE_MAX, 2, OV16_EXPOSURE_MAX);
	v4l2_ctrl_new_std(&ov->controls, &ov16_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  0x100, 0xf80, 1, 0x100);
	v4l2_ctrl_new_std_menu_items(&ov->controls, &ov16_ctrl_ops,
		V4L2_CID_TEST_PATTERN, 1, 0, 0, patterns);
	ctrl = v4l2_ctrl_new_std(&ov->controls, NULL, V4L2_CID_PIXEL_RATE,
			       OV16_PIXEL_RATE, OV16_PIXEL_RATE, 1, OV16_PIXEL_RATE);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(&ov->controls, NULL, V4L2_CID_HBLANK,
		OV16_LINE_LENGTH - OV16_WIDTH, OV16_LINE_LENGTH - OV16_WIDTH,
		1, OV16_LINE_LENGTH - OV16_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(&ov->controls, NULL, V4L2_CID_VBLANK,
		OV16_VTS - OV16_HEIGHT, OV16_VTS - OV16_HEIGHT, 1, OV16_VTS - OV16_HEIGHT);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ret = v4l2_fwnode_device_parse(dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(&ov->controls, &ov16_ctrl_ops, &props);
	if (ret || ov->controls.error)
		return ret ?: ov->controls.error;
	ov->sd.ctrl_handler = &ov->controls;
	ret = ov16_power_on(dev);
	if (ret)
		return ret;
	ret = ov16_read_id(ov);
	ov16_power_off(dev);
	if (ret)
		return ret;
	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev_sensor(&ov->sd);
	if (!ret)
		return 0;
	ov16_disable_pm(dev);
	return ret;
}
static void ov16_remove(struct i2c_client *client)
{
	struct ov16a1q *ov = to_ov16(i2c_get_clientdata(client));

	v4l2_async_unregister_subdev(&ov->sd);
	ov16_s_stream(&ov->sd, 0);
	ov16_disable_pm(&client->dev);
}
static const struct dev_pm_ops ov16_pm_ops = {
	SET_RUNTIME_PM_OPS(ov16_power_off, ov16_power_on, NULL)
};
static const struct of_device_id ov16_of_match[] = { { .compatible = "ovti,ov16a1q" }, {} };
MODULE_DEVICE_TABLE(of, ov16_of_match);
static struct i2c_driver ov16_driver = {
	.driver = {
		.name = "ov16a1q",
		.pm = pm_ptr(&ov16_pm_ops),
		.of_match_table = ov16_of_match,
	},
	.probe = ov16_probe, .remove = ov16_remove,
};
module_i2c_driver(ov16_driver);
MODULE_DESCRIPTION("OmniVision OV16A1Q binned Bayer sensor");
MODULE_LICENSE("GPL");
