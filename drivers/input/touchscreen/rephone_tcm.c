// SPDX-License-Identifier: GPL-2.0-only
/* Experimental polled Linux input driver for the verified Rephone TD4321. */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#include "rephone_tcm_report.h"

#define TCM_MAX_PAYLOAD 256
#define TCM_CONFIG_SIZE 128
#define TCM_GESTURE_DOUBLE_TAP 1

static const u8 gesture_config[TCM_CONFIG_SIZE] = { 0x10, 8 };

struct rephone_tcm {
	struct i2c_client *client;
	struct input_dev *input;
	struct input_dev *wake_input;
	bool gesture_armed;
	bool gesture_restore;
	struct touchscreen_properties props;
	/* Protect transport, report publication, and consumer/shutdown state. */
	struct mutex lock;
	bool enabled;
	bool opened;
	bool ready;
	bool panel_prepared;
	bool registered;
	struct drm_panel_follower follower;
	struct work_struct resume_work;
	struct delayed_work poll_work;
	bool shutting_down;
	u8 data[TCM_MAX_PAYLOAD + 3];
	u16 length;
	unsigned int errors;
};

static const u8 report_config[] = {
	0x0f, 0x01, 0x04, 0x01, 0x06, 0x04, 0x07, 0x04,
	0x08, 0x0c, 0x09, 0x0c, 0x0a, 0x08, 0x0b, 0x08,
	0x0c, 0x08, 0x0d, 0x10, 0x0e, 0x10, 0x03, 0x00,
};

static int tcm_receive(struct rephone_tcm *tcm)
{
	u8 header[4];
	int ret;
	u16 length;

	tcm->length = 0;
	ret = i2c_master_recv(tcm->client, header, sizeof(header));
	if (ret != sizeof(header))
		return ret < 0 ? ret : -EIO;
	if (header[0] != 0xa5)
		return -EPROTO;
	if (header[1] == 0 || header[1] == 2 || header[1] == 0xff)
		return header[1];
	length = get_unaligned_le16(header + 2);
	if (length > TCM_MAX_PAYLOAD)
		return -EMSGSIZE;
	if (length) {
		ret = i2c_master_recv(tcm->client, tcm->data, length + 3);
		if (ret != length + 3)
			return ret < 0 ? ret : -EIO;
		if (tcm->data[0] != 0xa5 || tcm->data[1] != 3 ||
		    tcm->data[length + 2] != 0x5a)
			return -EPROTO;
		memmove(tcm->data, tcm->data + 2, length);
	}
	tcm->length = length;
	return header[1];
}

static int tcm_command(struct rephone_tcm *tcm, u8 command,
		       const u8 *payload, u8 size, u8 response)
{
	u8 packet[TCM_CONFIG_SIZE + 3] = { command, size, 0 };
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);
	int ret;

	if (size > sizeof(packet) - 3)
		return -EINVAL;
	if (size)
		memcpy(packet + 3, payload, size);
	ret = i2c_master_send(tcm->client, packet, size + 3);
	if (ret != size + 3)
		return ret < 0 ? ret : -EIO;
	do {
		ret = tcm_receive(tcm);
		if (ret < 0)
			return ret;
		if (ret == response)
			return 0;
		if (ret > 2 && ret < 0x10)
			return -EIO;
		usleep_range(1000, 2000);
	} while (time_before(jiffies, deadline));
	return -ETIMEDOUT;
}

static void tcm_release(struct rephone_tcm *tcm)
{
	input_mt_sync_frame(tcm->input);
	input_sync(tcm->input);
}

static void tcm_poll(struct input_dev *input)
{
	struct rephone_tcm *tcm = input_get_drvdata(input);
	struct rephone_tcm_frame frame;
	int code;
	unsigned int i;

	guard(mutex)(&tcm->lock);
	if (!tcm->enabled || !tcm->panel_prepared || !tcm->ready ||
	    tcm->shutting_down)
		return;
	code = tcm_receive(tcm);
	if (code == 0x11) {
		if (rephone_tcm_decode(tcm->data, tcm->length, &frame)) {
			dev_warn_ratelimited(&tcm->client->dev, "Invalid touch frame\n");
			tcm_release(tcm);
		} else {
			for (i = 0; i < frame.count; i++) {
				struct rephone_tcm_contact *c = &frame.contacts[i];
				bool active = c->classification == 1 || c->classification == 2;

				input_mt_slot(tcm->input, c->slot);
				input_mt_report_slot_state(tcm->input, MT_TOOL_FINGER, active);
				if (active) {
					touchscreen_report_pos(tcm->input, &tcm->props,
							       c->x, c->y, true);
					input_report_abs(tcm->input, ABS_MT_PRESSURE, c->pressure);
					input_report_abs(tcm->input, ABS_MT_TOUCH_MAJOR,
							 max(c->width_x, c->width_y));
					input_report_abs(tcm->input, ABS_MT_TOUCH_MINOR,
							 min(c->width_x, c->width_y));
				}
			}
			input_mt_sync_frame(tcm->input);
			input_sync(tcm->input);
		}
	}
	if (code < 0) {
		tcm_release(tcm);
		if (tcm->errors < 11)
			tcm->errors++;
		dev_warn_ratelimited(&tcm->client->dev, "Touch read failed: %d\n", code);
	} else {
		tcm->errors = 0;
	}
	if (code == 0x10) {
		tcm_release(tcm);
		tcm->enabled = false;
		tcm->ready = false;
		dev_warn_ratelimited(&tcm->client->dev,
				     "Controller identified again; revalidating touch\n");
		schedule_work(&tcm->resume_work);
	}

}

static void tcm_poll_work(struct work_struct *work)
{
	struct rephone_tcm *tcm = container_of(work, struct rephone_tcm, poll_work.work);

	tcm_poll(tcm->input);
	guard(mutex)(&tcm->lock);
	if (tcm->opened && tcm->enabled && tcm->ready &&
	    tcm->panel_prepared && !tcm->shutting_down)
		queue_delayed_work(system_freezable_wq, &tcm->poll_work,
			msecs_to_jiffies(tcm->errors > 10 ? 500 : 10));
}

/* Caller serializes transport and lifecycle with tcm->lock. */
static int tcm_start_reports(struct rephone_tcm *tcm)
{
	u8 report = 0x11;
	int ret;

	if (tcm->enabled)
		return 0;
	ret = tcm_command(tcm, 0x05, &report, 1, 1);
	if (ret)
		return ret;
	tcm->errors = 0;
	tcm->enabled = true;
	queue_delayed_work(system_freezable_wq, &tcm->poll_work, 0);
	return 0;
}

static int tcm_open(struct input_dev *input)
{
	struct rephone_tcm *tcm = input_get_drvdata(input);
	int ret = 0;

	guard(mutex)(&tcm->lock);
	if (tcm->shutting_down)
		return -ESHUTDOWN;
	tcm->opened = true;
	/* Consumer state survives panel-off; do not access unpowered hardware. */
	if (tcm->panel_prepared && tcm->registered) {
		if (tcm->ready)
			ret = tcm_start_reports(tcm);
		else
			schedule_work(&tcm->resume_work);
	}
	if (ret)
		tcm->opened = false;
	return ret;
}

static void tcm_stop_reports(struct rephone_tcm *tcm)
{
	u8 report = 0x11;
	int ret;

	if (!tcm->enabled)
		return;
	tcm->enabled = false;
	if (tcm->panel_prepared && tcm->ready && !tcm->shutting_down) {
		ret = tcm_command(tcm, 0x06, &report, 1, 1);
		if (ret)
			dev_warn(&tcm->client->dev, "Failed to disable touch reports: %d\n", ret);
	}
}

static void tcm_close(struct input_dev *input)
{
	struct rephone_tcm *tcm = input_get_drvdata(input);

	scoped_guard(mutex, &tcm->lock) {
		tcm->opened = false;
		tcm_stop_reports(tcm);
		tcm_release(tcm);
	}
	/* Never wait for a worker while holding its transport mutex. */
	cancel_delayed_work_sync(&tcm->poll_work);
}

static int tcm_gesture_mode(struct rephone_tcm *tcm, bool enabled)
{
	u8 config[] = { 0x09, enabled, 0 };
	int ret;

	ret = tcm_command(tcm, 0x24, config, sizeof(config), 1);
	if (ret)
		return ret;
	ret = tcm_command(tcm, 0x23, config, 1, 1);
	if (ret)
		return ret;
	if (tcm->length != 2 || get_unaligned_le16(tcm->data) != enabled)
		return -EPROTO;
	return 0;
}

static void tcm_gesture_disable_irq(struct rephone_tcm *tcm)
{
	if (!tcm->gesture_armed)
		return;
	tcm->gesture_armed = false;
	disable_irq_nosync(tcm->client->irq);
}

static int tcm_restore_reports(struct rephone_tcm *tcm)
{
	u8 normal_config[TCM_CONFIG_SIZE] = {};
	u8 report = 0x11;
	int ret;

	memcpy(normal_config, report_config, sizeof(report_config));
	ret = tcm_command(tcm, 0x06, &report, 1, 1);
	if (ret)
		return ret;
	ret = tcm_gesture_mode(tcm, false);
	if (ret)
		return ret;
	ret = tcm_command(tcm, 0x26, normal_config, sizeof(normal_config), 1);
	if (!ret)
		tcm->gesture_restore = false;
	return ret;
}

static int tcm_arm_gesture(struct rephone_tcm *tcm)
{
	u8 report = 0x11;
	int ret;

	/* Even a failed command may have changed the controller. */
	tcm->gesture_restore = true;
	ret = tcm_command(tcm, 0x06, &report, 1, 1);
	if (ret)
		return ret;
	ret = tcm_command(tcm, 0x26, gesture_config, sizeof(gesture_config), 1);
	if (ret)
		return ret;
	ret = tcm_command(tcm, 0x25, NULL, 0, 1);
	if (ret)
		return ret;
	if (tcm->length != sizeof(gesture_config) ||
	    memcmp(tcm->data, gesture_config, sizeof(gesture_config)))
		return -EPROTO;
	ret = tcm_gesture_mode(tcm, true);
	if (ret)
		return ret;
	tcm->gesture_armed = true;
	enable_irq(tcm->client->irq);
	ret = tcm_command(tcm, 0x05, &report, 1, 1);
	if (ret)
		tcm_gesture_disable_irq(tcm);
	return ret;
}

static irqreturn_t tcm_gesture_irq(int irq, void *data)
{
	struct rephone_tcm *tcm = data;
	int code, i;

	guard(mutex)(&tcm->lock);
	if (!tcm->gesture_armed)
		return IRQ_HANDLED;

	for (i = 0; i < 32; i++) {
		code = tcm_receive(tcm);
		if (code == 0 || code == 2 || code == 0xff)
			return IRQ_HANDLED;
		if (code < 0 || code == 0x10)
			break;
		if (code != 0x11 || tcm->length != 1 ||
		    tcm->data[0] != TCM_GESTURE_DOUBLE_TAP)
			continue;

		dev_dbg(&tcm->client->dev, "Double-tap wake gesture\n");
		input_report_key(tcm->wake_input, KEY_WAKEUP, 1);
		input_sync(tcm->wake_input);
		input_report_key(tcm->wake_input, KEY_WAKEUP, 0);
		input_sync(tcm->wake_input);
	}

	tcm_gesture_disable_irq(tcm);
	dev_warn(&tcm->client->dev, "Gesture IRQ stopped after report error or drain limit: %d\n",
		 code);
	return IRQ_HANDLED;
}

static int tcm_validate(struct rephone_tcm *tcm)
{
	int ret, i;

	/* A freshly prepared controller may still be starting application firmware. */
	ret = tcm_command(tcm, 0x02, NULL, 0, 1);
	if (ret)
		return ret;
	if (tcm->length != 24 || tcm->data[0] != 1 || tcm->data[1] != 1 ||
	    memcmp(tcm->data + 2, "TD4321-12.0.13", 14))
		return -ENODEV;
	ret = tcm_command(tcm, 0x20, NULL, 0, 1);
	if (ret)
		return ret;
	if (tcm->length < 44)
		return -ENODEV;
	if (get_unaligned_le16(tcm->data + 2))
		return -EAGAIN;
	if (get_unaligned_le16(tcm->data + 32) != 1079 ||
	    get_unaligned_le16(tcm->data + 34) != 2339 ||
	    get_unaligned_le16(tcm->data + 36) != REPHONE_TCM_SLOTS)
		return -ENODEV;
	ret = tcm_command(tcm, 0x25, NULL, 0, 1);
	if (ret)
		return ret;
	if (tcm->length != 128 || memcmp(tcm->data, report_config, sizeof(report_config)))
		return -ENODEV;
	for (i = sizeof(report_config); i < tcm->length; i++)
		if (tcm->data[i])
			return -ENODEV;
	return tcm_command(tcm, 0x2d, NULL, 0, 1);
}

static void tcm_resume_work(struct work_struct *work)
{
	struct rephone_tcm *tcm = container_of(work, struct rephone_tcm, resume_work);
	bool register_input;
	int ret, i;

	scoped_guard(mutex, &tcm->lock) {
		if (!tcm->panel_prepared || tcm->shutting_down)
			return;
		tcm->ready = false;
		tcm->enabled = false;
		for (i = 0; i < 4; i++) {
			ret = tcm->gesture_restore ? tcm_restore_reports(tcm) : 0;
			if (!ret)
				ret = tcm_validate(tcm);
			if (!ret || (ret != -ETIMEDOUT && ret != -EIO &&
				     ret != -EPROTO && ret != -EAGAIN))
				break;
			if (i < 3)
				msleep(100);
		}
		if (ret) {
			dev_err(&tcm->client->dev, "Touch readiness validation failed: %d\n", ret);
			return;
		}
		tcm->ready = true;
		register_input = !tcm->registered;
	}
	/* Input handlers may call open(): do not hold the transport mutex. */
	if (register_input) {
		ret = input_register_device(tcm->input);
		if (ret) {
			guard(mutex)(&tcm->lock);
			tcm->ready = false;
			dev_err(&tcm->client->dev, "Touch input registration failed: %d\n", ret);
			return;
		}
	}
	guard(mutex)(&tcm->lock);
	if (register_input)
		tcm->registered = true;
	if (tcm->panel_prepared && tcm->ready && tcm->opened && !tcm->shutting_down) {
		ret = tcm_start_reports(tcm);
		if (ret) {
			tcm->ready = false;
			dev_err(&tcm->client->dev, "Touch report enable failed: %d\n", ret);
		}
	}
}

static int tcm_panel_prepared(struct drm_panel_follower *follower)
{
	struct rephone_tcm *tcm = container_of(follower, struct rephone_tcm, follower);

	guard(mutex)(&tcm->lock);
	if (!tcm->shutting_down) {
		tcm_gesture_disable_irq(tcm);
		tcm->panel_prepared = true;
		schedule_work(&tcm->resume_work);
	}
	return 0;
}

static int tcm_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct rephone_tcm *tcm = container_of(follower, struct rephone_tcm, follower);

	scoped_guard(mutex, &tcm->lock) {
		if (tcm->wake_input && tcm->ready && tcm->panel_prepared &&
		    !tcm->shutting_down && !tcm->gesture_restore) {
			int ret = tcm_arm_gesture(tcm);

			tcm->enabled = false;
			if (ret) {
				dev_warn(&tcm->client->dev, "Cannot arm gesture wake: %d\n", ret);
				tcm_restore_reports(tcm);
			} else {
				dev_dbg(&tcm->client->dev, "Gesture wake armed\n");
			}
		} else {
			tcm_stop_reports(tcm);
		}
		tcm->panel_prepared = false;
		tcm->ready = false;
		if (tcm->registered)
			tcm_release(tcm);
	}
	/* Gates above prevent requeue; completion drains any in-flight read. */
	cancel_work_sync(&tcm->resume_work);
	cancel_delayed_work_sync(&tcm->poll_work);
	return 0;
}

static const struct drm_panel_follower_funcs tcm_panel_funcs = {
	.panel_prepared = tcm_panel_prepared,
	.panel_unpreparing = tcm_panel_unpreparing,
};

static void tcm_shutdown(struct i2c_client *client)
{
	struct rephone_tcm *tcm = i2c_get_clientdata(client);

	scoped_guard(mutex, &tcm->lock) {
		tcm_stop_reports(tcm);
		tcm_gesture_disable_irq(tcm);
		if (tcm->gesture_restore)
			tcm_restore_reports(tcm);
		tcm->shutting_down = true;
		tcm->panel_prepared = false;
		tcm->ready = false;
		if (tcm->registered)
			tcm_release(tcm);
	}
	cancel_work_sync(&tcm->resume_work);
	cancel_delayed_work_sync(&tcm->poll_work);
}

static void tcm_remove(struct i2c_client *client)
{
	struct rephone_tcm *tcm = i2c_get_clientdata(client);

	tcm_shutdown(client);
	drm_panel_remove_follower(&tcm->follower);
	if (tcm->registered)
		input_unregister_device(tcm->input);
	else
		input_free_device(tcm->input);
}

static int tcm_setup_gesture(struct rephone_tcm *tcm)
{
	struct device *dev = &tcm->client->dev;
	struct device_node *panel;
	struct input_dev *input;
	bool retain;
	int ret;

	panel = of_parse_phandle(dev->of_node, "panel", 0);
	retain = of_property_read_bool(panel, "gigaset,retain-for-gestures");
	of_node_put(panel);
	if (!retain)
		return 0;
	if (tcm->client->irq <= 0)
		return -EINVAL;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	input->name = "Rephone TD4321 wake gesture";
	input->id.bustype = BUS_I2C;
	input_set_capability(input, EV_KEY, KEY_WAKEUP);
	ret = input_register_device(input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, tcm->client->irq, NULL,
					tcm_gesture_irq, IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), tcm);
	if (ret)
		return ret;
	tcm->wake_input = input;
	return 0;
}

static int tcm_probe(struct i2c_client *client)
{
	struct rephone_tcm *tcm;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	tcm = devm_kzalloc(&client->dev, sizeof(*tcm), GFP_KERNEL);
	if (!tcm)
		return -ENOMEM;
	tcm->client = client;
	mutex_init(&tcm->lock);
	INIT_WORK(&tcm->resume_work, tcm_resume_work);
	INIT_DELAYED_WORK(&tcm->poll_work, tcm_poll_work);
	tcm->follower.funcs = &tcm_panel_funcs;
	i2c_set_clientdata(client, tcm);
	tcm->input = input_allocate_device();
	if (!tcm->input)
		return -ENOMEM;
	tcm->input->dev.parent = &client->dev;
	tcm->input->name = "Rephone TD4321 touchscreen";
	tcm->input->id.bustype = BUS_I2C;
	tcm->input->open = tcm_open;
	tcm->input->close = tcm_close;
	input_set_drvdata(tcm->input, tcm);
	input_set_abs_params(tcm->input, ABS_MT_POSITION_X, 0, 1079, 0, 0);
	input_set_abs_params(tcm->input, ABS_MT_POSITION_Y, 0, 2339, 0, 0);
	input_set_abs_params(tcm->input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(tcm->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(tcm->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	touchscreen_parse_properties(tcm->input, true, &tcm->props);
	ret = input_mt_init_slots(tcm->input, REPHONE_TCM_SLOTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		goto free_input;
	ret = tcm_setup_gesture(tcm);
	if (ret)
		goto free_input;
	/* Initial validation/registration follows the panel's first prepare. */
	ret = drm_panel_add_follower(&client->dev, &tcm->follower);
	if (ret)
		goto free_input;
	dev_info(&client->dev, "TD4321 polling follows panel power state\n");
	return 0;

free_input:
	input_free_device(tcm->input);
	return dev_err_probe(&client->dev, ret, "Cannot set up touch panel follower\n");
}

static const struct of_device_id tcm_of_match[] = {
	{ .compatible = "gigaset,rephone-td4321" },
	{ }
};
MODULE_DEVICE_TABLE(of, tcm_of_match);

static struct i2c_driver tcm_driver = {
	.driver = {
		.name = "rephone-td4321",
		.of_match_table = tcm_of_match,
	},
	.probe = tcm_probe,
	.shutdown = tcm_shutdown,
	.remove = tcm_remove,
};
module_i2c_driver(tcm_driver);

MODULE_DESCRIPTION("Experimental Rephone TD4321 TCM input driver");
MODULE_LICENSE("GPL");
