// SPDX-License-Identifier: GPL-2.0-only
/* Maxic MT5725 Qi receiver telemetry. */

#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

#define MT5725_CHIP_ID		0x5725
#define MT5725_REG_CHIP_ID	0x0000
#define MT5725_REG_IOUT		0x0018
#define MT5725_REG_VOUT		0x001a

struct mt5725 {
	struct regmap *map;
	struct gpio_desc *status;
	struct power_supply *supply;
};

static const struct regmap_config mt5725_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
};

static int mt5725_read_word(struct mt5725 *rx, unsigned int reg, u16 *word)
{
	u8 data[2];
	int ret;

	ret = regmap_bulk_read(rx->map, reg, data, sizeof(data));
	if (!ret)
		*word = get_unaligned_le16(data);
	return ret;
}

static int mt5725_get_property(struct power_supply *supply,
			       enum power_supply_property prop,
			       union power_supply_propval *val)
{
	struct mt5725 *rx = power_supply_get_drvdata(supply);
	int online, ret;
	u16 word;

	online = gpiod_get_value_cansleep(rx->status);
	if (online < 0)
		return online;

	switch (prop) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		break;
	default:
		return -EINVAL;
	}

	if (!online)
		return -ENODATA;

	ret = mt5725_read_word(rx, MT5725_REG_CHIP_ID, &word);
	if (ret)
		return ret;
	if (word != MT5725_CHIP_ID)
		return -ENODEV;

	ret = mt5725_read_word(rx, prop == POWER_SUPPLY_PROP_VOLTAGE_NOW ?
			       MT5725_REG_VOUT : MT5725_REG_IOUT, &word);
	if (!ret)
		val->intval = word * 1000;
	return ret;
}

static enum power_supply_property mt5725_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
};

static const struct power_supply_desc mt5725_supply_desc = {
	.name = "mt5725-wireless",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = mt5725_properties,
	.num_properties = ARRAY_SIZE(mt5725_properties),
	.get_property = mt5725_get_property,
};

static irqreturn_t mt5725_status_irq(int irq, void *data)
{
	struct mt5725 *rx = data;

	power_supply_changed(rx->supply);
	return IRQ_HANDLED;
}

static int mt5725_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config config = {};
	struct mt5725 *rx;
	int irq;

	rx = devm_kzalloc(dev, sizeof(*rx), GFP_KERNEL);
	if (!rx)
		return -ENOMEM;

	rx->map = devm_regmap_init_i2c(client, &mt5725_regmap_config);
	if (IS_ERR(rx->map))
		return dev_err_probe(dev, PTR_ERR(rx->map), "initializing regmap\n");

	rx->status = devm_gpiod_get(dev, "status", GPIOD_IN);
	if (IS_ERR(rx->status))
		return dev_err_probe(dev, PTR_ERR(rx->status), "getting receiver status GPIO\n");

	irq = gpiod_to_irq(rx->status);
	if (irq < 0)
		return dev_err_probe(dev, irq, "mapping receiver status IRQ\n");

	config.drv_data = rx;
	config.fwnode = dev_fwnode(dev);
	rx->supply = devm_power_supply_register(dev, &mt5725_supply_desc, &config);
	if (IS_ERR(rx->supply))
		return dev_err_probe(dev, PTR_ERR(rx->supply), "registering receiver supply\n");

	return devm_request_irq(dev, irq, mt5725_status_irq,
				IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
				dev_name(dev), rx);
}

static const struct of_device_id mt5725_of_match[] = {
	{ .compatible = "maxic,mt5725" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt5725_of_match);

static struct i2c_driver mt5725_driver = {
	.probe = mt5725_probe,
	.driver = {
		.name = "mt5725-wireless",
		.of_match_table = mt5725_of_match,
	},
};
module_i2c_driver(mt5725_driver);

MODULE_DESCRIPTION("Maxic MT5725 wireless power receiver");
MODULE_LICENSE("GPL");
