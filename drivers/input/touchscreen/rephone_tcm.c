// SPDX-License-Identifier: GPL-2.0-only
/* Experimental polled Linux input driver for the verified Rephone TD4321. */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "rephone_tcm_report.h"

#define TCM_MAX_PAYLOAD 256

struct rephone_tcm {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties props;
	/* Protect transport, report publication, and consumer/shutdown state. */
	struct mutex lock;
	bool enabled;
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
	u8 packet[6] = { command, size, 0 };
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
	if (!tcm->enabled)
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
		dev_warn_ratelimited(&tcm->client->dev,
				     "Controller restarted; rebind to reinitialize touch\n");
	}
	input_set_poll_interval(input, tcm->errors > 10 ? 500 : 10);
}

static int tcm_open(struct input_dev *input)
{
	struct rephone_tcm *tcm = input_get_drvdata(input);
	u8 touch_report = 0x11;
	int ret;

	guard(mutex)(&tcm->lock);
	if (tcm->shutting_down)
		return -ESHUTDOWN;
	ret = tcm_command(tcm, 0x05, &touch_report, 1, 1);
	if (ret)
		return ret;
	tcm->errors = 0;
	tcm->enabled = true;
	return 0;
}

static void tcm_stop(struct rephone_tcm *tcm)
{
	u8 touch_report = 0x11;
	int ret;

	/* Serialize with polling, including input inhibition and shutdown. */
	guard(mutex)(&tcm->lock);
	if (!tcm->enabled)
		return;
	tcm->enabled = false;
	ret = tcm_command(tcm, 0x06, &touch_report, 1, 1);
	if (ret)
		dev_warn(&tcm->client->dev, "Failed to disable touch reports: %d\n", ret);
	tcm_release(tcm);
}

static void tcm_close(struct input_dev *input)
{
	tcm_stop(input_get_drvdata(input));
}

static void tcm_shutdown(struct i2c_client *client)
{
	struct rephone_tcm *tcm = i2c_get_clientdata(client);

	scoped_guard(mutex, &tcm->lock)
		tcm->shutting_down = true;
	tcm_stop(tcm);
}

static int tcm_probe(struct i2c_client *client)
{
	struct rephone_tcm *tcm;
	int ret, i;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	tcm = devm_kzalloc(&client->dev, sizeof(*tcm), GFP_KERNEL);
	if (!tcm)
		return -ENOMEM;
	tcm->client = client;
	mutex_init(&tcm->lock);
	i2c_set_clientdata(client, tcm);
	/* LK leaves the controller starting up; the first reply may be absent. */
	for (i = 0; i < 4; i++) {
		ret = tcm_command(tcm, 0x02, NULL, 0, 1);
		if (!ret || (ret != -ETIMEDOUT && ret != -EIO && ret != -EPROTO))
			break;
		if (i < 3)
			msleep(100);
	}
	if (ret)
		return dev_err_probe(&client->dev, ret, "Identify failed\n");
	if (i)
		dev_info(&client->dev, "Identify succeeded after %d retries\n", i);
	if (tcm->length != 24 || tcm->data[0] != 1 || tcm->data[1] != 1 ||
	    memcmp(tcm->data + 2, "TD4321-12.0.13", 14))
		return dev_err_probe(&client->dev, -ENODEV, "Unexpected TCM firmware\n");
	ret = tcm_command(tcm, 0x20, NULL, 0, 1);
	if (ret)
		return ret;
	if (tcm->length < 44 || get_unaligned_le16(tcm->data + 2) ||
	    get_unaligned_le16(tcm->data + 32) != 1079 ||
	    get_unaligned_le16(tcm->data + 34) != 2339 ||
	    get_unaligned_le16(tcm->data + 36) != REPHONE_TCM_SLOTS)
		return dev_err_probe(&client->dev, -ENODEV, "Unexpected touch capabilities\n");
	ret = tcm_command(tcm, 0x25, NULL, 0, 1);
	if (ret)
		return ret;
	if (tcm->length != 128 || memcmp(tcm->data, report_config, sizeof(report_config)))
		return dev_err_probe(&client->dev, -ENODEV, "Unexpected report layout\n");
	for (i = sizeof(report_config); i < tcm->length; i++)
		if (tcm->data[i])
			return -ENODEV;
	tcm->input = devm_input_allocate_device(&client->dev);
	if (!tcm->input)
		return -ENOMEM;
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
		return ret;
	ret = tcm_command(tcm, 0x2d, NULL, 0, 1);
	if (ret)
		return ret;
	ret = input_setup_polling(tcm->input, tcm_poll);
	if (ret)
		return ret;
	input_set_poll_interval(tcm->input, 10);
	input_set_min_poll_interval(tcm->input, 10);
	input_set_max_poll_interval(tcm->input, 500);
	ret = input_register_device(tcm->input);
	if (ret)
		return ret;
	dev_info(&client->dev, "TD4321 application firmware, 1080x2340, 10 slots; polling\n");
	return 0;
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
};
module_i2c_driver(tcm_driver);

MODULE_DESCRIPTION("Experimental Rephone TD4321 TCM input driver");
MODULE_LICENSE("GPL");
