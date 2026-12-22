// SPDX-License-Identifier: GPL-2.0-only
/* Awinic AW2016 indicator LED controller */

#include <linux/bitops.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define AW2016_ID		0x00
#define AW2016_GCR1		0x01
#define AW2016_GCR2		0x04
#define AW2016_ENABLE		0x30
#define AW2016_CONFIG(n)	(0x31 + (n))
#define AW2016_PWM(n)		(0x34 + (n))
#define AW2016_CHANNELS		3

struct aw2016 {
	struct regmap *map;
	/* Serialize PWM and channel-enable updates. */
	struct mutex lock;
	bool shutdown;
};

struct aw2016_led {
	struct led_classdev cdev;
	struct aw2016 *chip;
	u32 channel;
};

static int aw2016_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct aw2016_led *led = container_of(cdev, struct aw2016_led, cdev);
	struct aw2016 *chip = led->chip;
	unsigned int mask = BIT(led->channel);
	int ret;

	guard(mutex)(&chip->lock);
	if (chip->shutdown && value)
		return -ESHUTDOWN;
	if (value > cdev->max_brightness)
		return -EINVAL;

	if (value) {
		ret = regmap_write(chip->map, AW2016_PWM(led->channel), value);
		if (ret)
			return ret;
	}

	return regmap_update_bits(chip->map, AW2016_ENABLE, mask,
				  value ? mask : 0);
}

static void aw2016_off(void *data)
{
	struct aw2016 *chip = data;

	guard(mutex)(&chip->lock);
	chip->shutdown = true;
	regmap_write(chip->map, AW2016_ENABLE, 0);
	regmap_write(chip->map, AW2016_GCR1, 0);
}

static void aw2016_shutdown(struct i2c_client *client)
{
	aw2016_off(i2c_get_clientdata(client));
}

static const struct regmap_config aw2016_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
};

static int aw2016_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	unsigned int id, channels = 0;
	struct aw2016 *chip;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	ret = devm_mutex_init(dev, &chip->lock);
	if (ret)
		return ret;
	chip->map = devm_regmap_init_i2c(client, &aw2016_regmap);
	if (IS_ERR(chip->map))
		return PTR_ERR(chip->map);

	ret = regmap_read(chip->map, AW2016_ID, &id);
	if (ret)
		return ret;
	if (id != 0x09)
		return -ENODEV;

	i2c_set_clientdata(client, chip);
	ret = devm_add_action_or_reset(dev, aw2016_off, chip);
	if (ret)
		return ret;
	ret = regmap_write(chip->map, AW2016_ENABLE, 0);
	if (ret)
		return ret;
	/* Select the 5 mA global current range. */
	ret = regmap_write(chip->map, AW2016_GCR2, 2);
	if (ret)
		return ret;
	ret = regmap_write(chip->map, AW2016_GCR1, BIT(1) | BIT(0));
	if (ret)
		return ret;

	device_for_each_child_node_scoped(dev, child) {
		struct led_init_data init = { .fwnode = child };
		struct aw2016_led *led;
		u32 channel, limit;

		ret = fwnode_property_read_u32(child, "reg", &channel);
		if (ret || channel >= AW2016_CHANNELS || (channels & BIT(channel)))
			return dev_err_probe(dev, -EINVAL, "Invalid LED channel\n");

		if (fwnode_property_present(child, "max-brightness")) {
			ret = fwnode_property_read_u32(child, "max-brightness", &limit);
			if (ret || !limit || limit > LED_FULL)
				return dev_err_probe(dev, -EINVAL, "Invalid PWM limit\n");
		}

		led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
		if (!led)
			return -ENOMEM;

		led->chip = chip;
		led->channel = channel;
		led->cdev.max_brightness = LED_FULL;
		led->cdev.brightness_set_blocking = aw2016_set;
		led->cdev.flags = LED_CORE_SUSPENDRESUME;
		/* Use direct PWM mode and the vendor-board current code. */
		ret = regmap_write(chip->map, AW2016_CONFIG(channel), 5);
		if (ret)
			return ret;
		ret = devm_led_classdev_register_ext(dev, &led->cdev, &init);
		if (ret)
			return ret;

		channels |= BIT(channel);
	}

	return channels ? 0 : -EINVAL;
}

static const struct of_device_id aw2016_of_match[] = {
	{ .compatible = "awinic,aw2016" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw2016_of_match);

static struct i2c_driver aw2016_driver = {
	.driver = {
		.name = "aw2016",
		.of_match_table = aw2016_of_match,
	},
	.probe = aw2016_probe,
	.shutdown = aw2016_shutdown,
};
module_i2c_driver(aw2016_driver);

MODULE_DESCRIPTION("Awinic AW2016 indicator LED controller");
MODULE_LICENSE("GPL");
