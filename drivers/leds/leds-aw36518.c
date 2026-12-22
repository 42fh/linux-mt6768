// SPDX-License-Identifier: GPL-2.0-only
/* Awinic AW36518 continuous torch driver */

#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define AW36518_ID		0x00
#define AW36518_ENABLE		0x01
#define AW36518_TORCH_CURRENT	0x05
#define AW36518_MODE_TORCH	0x0b
#define AW36518_MIN_UA		750
#define AW36518_STEP_UA		1510
#define AW36518_MAX_CODE	127

struct aw36518 {
	struct led_classdev cdev;
	struct regmap *map;
	/* Serialize both writes with shutdown and other brightness changes. */
	struct mutex lock;
	bool shutdown;
};

static int aw36518_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct aw36518 *chip = container_of(cdev, struct aw36518, cdev);
	int ret;

	guard(mutex)(&chip->lock);
	if (chip->shutdown && value)
		return -ESHUTDOWN;
	if (value > cdev->max_brightness)
		return -EINVAL;

	if (value) {
		ret = regmap_write(chip->map, AW36518_TORCH_CURRENT, value - 1);
		if (ret)
			return ret;
	}

	return regmap_write(chip->map, AW36518_ENABLE,
				  value ? AW36518_MODE_TORCH : 0);
}

static void aw36518_off(void *data)
{
	struct aw36518 *chip = data;

	guard(mutex)(&chip->lock);
	chip->shutdown = true;
	regmap_write(chip->map, AW36518_ENABLE, 0);
}

static void aw36518_shutdown(struct i2c_client *client)
{
	aw36518_off(i2c_get_clientdata(client));
}

static const struct regmap_config aw36518_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
};

static int aw36518_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct led_init_data init = {};
	struct aw36518 *chip;
	unsigned int id;
	u32 max_ua, max_brightness, limit;
	int ret;

	struct fwnode_handle *child __free(fwnode_handle) =
		device_get_named_child_node(dev, "led");
	if (!child)
		return -EINVAL;

	ret = fwnode_property_read_u32(child, "led-max-microamp", &max_ua);
	if (ret || max_ua < AW36518_MIN_UA ||
	    max_ua > AW36518_MIN_UA + AW36518_STEP_UA * AW36518_MAX_CODE)
		return dev_err_probe(dev, -EINVAL, "Invalid torch current limit\n");

	/* LED class registration can replace the current-derived maximum. */
	max_brightness = 1 + (max_ua - AW36518_MIN_UA) / AW36518_STEP_UA;
	if (fwnode_property_present(child, "max-brightness")) {
		ret = fwnode_property_read_u32(child, "max-brightness", &limit);
		if (ret || !limit || limit > max_brightness)
			return dev_err_probe(dev, -EINVAL, "Invalid torch brightness limit\n");
	}

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	ret = devm_mutex_init(dev, &chip->lock);
	if (ret)
		return ret;
	chip->map = devm_regmap_init_i2c(client, &aw36518_regmap);
	if (IS_ERR(chip->map))
		return PTR_ERR(chip->map);

	ret = regmap_read(chip->map, AW36518_ID, &id);
	if (ret)
		return ret;
	if (id != 0x30)
		return -ENODEV;

	i2c_set_clientdata(client, chip);
	ret = aw36518_set(&chip->cdev, LED_OFF);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, aw36518_off, chip);
	if (ret)
		return ret;

	init.fwnode = child;
	chip->cdev.max_brightness = max_brightness;
	chip->cdev.brightness_set_blocking = aw36518_set;
	chip->cdev.flags = LED_CORE_SUSPENDRESUME;

	return devm_led_classdev_register_ext(dev, &chip->cdev, &init);
}

static const struct of_device_id aw36518_of_match[] = {
	{ .compatible = "awinic,aw36518" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw36518_of_match);

static struct i2c_driver aw36518_driver = {
	.driver = {
		.name = "aw36518",
		.of_match_table = aw36518_of_match,
	},
	.probe = aw36518_probe,
	.shutdown = aw36518_shutdown,
};
module_i2c_driver(aw36518_driver);

MODULE_DESCRIPTION("Awinic AW36518 continuous torch driver");
MODULE_LICENSE("GPL");
