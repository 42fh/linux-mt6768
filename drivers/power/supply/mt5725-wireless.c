// SPDX-License-Identifier: GPL-2.0-only
/* Maxic MT5725 Qi receiver telemetry. */

#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define MT5725_SETTLE_MS	100
#define MT5725_REFRESH_MS	5000

#define MT5725_CHIP_ID		0x5725
#define MT5725_REG_CHIP_ID	0x0000
#define MT5725_REG_IOUT		0x0018
#define MT5725_REG_VOUT		0x001a

struct mt5725 {
	struct regmap *map;
	struct gpio_desc *status;
	struct power_supply *supply;
	struct delayed_work sample;
	struct mutex lock; /* Serialize cache updates and status changes. */
	unsigned int generation;
	int voltage_uv;
	int current_ua;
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
	int online;

	online = gpiod_get_value_cansleep(rx->status);
	if (online < 0)
		return online;

	switch (prop) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = READ_ONCE(rx->voltage_uv);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = READ_ONCE(rx->current_ua);
		break;
	default:
		return -EINVAL;
	}

	return online && val->intval >= 0 ? 0 : -ENODATA;
}

static void mt5725_sample(struct work_struct *work)
{
	struct mt5725 *rx = container_of(to_delayed_work(work), struct mt5725, sample);
	int voltage_uv = -1, current_ua = -1;
	u16 id, voltage, current_ma;
	unsigned int generation;
	bool changed;
	int online;

	mutex_lock(&rx->lock);
	generation = rx->generation;
	mutex_unlock(&rx->lock);

	online = gpiod_get_value_cansleep(rx->status);
	if (online > 0 &&
	    !mt5725_read_word(rx, MT5725_REG_CHIP_ID, &id) &&
	    id == MT5725_CHIP_ID &&
	    !mt5725_read_word(rx, MT5725_REG_VOUT, &voltage) &&
	    !mt5725_read_word(rx, MT5725_REG_IOUT, &current_ma)) {
		voltage_uv = voltage * 1000;
		current_ua = current_ma * 1000;
	}

	mutex_lock(&rx->lock);
	/* An edge during I2C has already queued a new sample. */
	if (generation != rx->generation) {
		mutex_unlock(&rx->lock);
		return;
	}
	changed = rx->voltage_uv != voltage_uv || rx->current_ua != current_ua;
	WRITE_ONCE(rx->voltage_uv, voltage_uv);
	WRITE_ONCE(rx->current_ua, current_ua);
	/* Retry transient GPIO errors, but stop polling once offline. */
	if (online)
		queue_delayed_work(system_freezable_wq, &rx->sample,
				   msecs_to_jiffies(MT5725_REFRESH_MS));
	mutex_unlock(&rx->lock);
	if (changed)
		power_supply_changed(rx->supply);
}

static void mt5725_cancel_sample(void *data)
{
	struct mt5725 *rx = data;

	cancel_delayed_work_sync(&rx->sample);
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

	mutex_lock(&rx->lock);
	rx->generation++;
	WRITE_ONCE(rx->voltage_uv, -1);
	WRITE_ONCE(rx->current_ua, -1);
	mod_delayed_work(system_freezable_wq, &rx->sample,
			 msecs_to_jiffies(MT5725_SETTLE_MS));
	mutex_unlock(&rx->lock);
	power_supply_changed(rx->supply);
	return IRQ_HANDLED;
}

static int mt5725_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config config = {};
	struct mt5725 *rx;
	int irq, ret;

	rx = devm_kzalloc(dev, sizeof(*rx), GFP_KERNEL);
	if (!rx)
		return -ENOMEM;

	mutex_init(&rx->lock);
	rx->voltage_uv = -1;
	rx->current_ua = -1;
	INIT_DELAYED_WORK(&rx->sample, mt5725_sample);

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

	ret = devm_add_action_or_reset(dev, mt5725_cancel_sample, rx);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, mt5725_status_irq,
					IRQF_ONESHOT | IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING, dev_name(dev), rx);
	if (!ret)
		queue_delayed_work(system_freezable_wq, &rx->sample,
				   msecs_to_jiffies(MT5725_SETTLE_MS));
	return ret;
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
