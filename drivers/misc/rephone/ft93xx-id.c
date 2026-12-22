// SPDX-License-Identifier: GPL-2.0-only
/* Rephone SPI2 trial. Cache one probe and leave the reader off.
 * Reset timing from Gigaset's FocalTech plat-mt6762.c. Read commands
 * derived from the stock Fw93xx getters, verified ID on both Linux handsets.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

struct ft_sample {
	struct device *dev;
	struct gpio_desc *enable;
	struct gpio_desc *reset;
	atomic_t edges;
	u16 id;
	u16 flags;
	u16 mask;
	u8 mode;
};

static irqreturn_t ft_irq(int irq, void *data)
{
	struct ft_sample *sample = data;

	atomic_inc(&sample->edges);
	return IRQ_HANDLED;
}

static int ft_read_word(struct spi_device *spi, u8 index, u16 *word)
{
	const u8 cmd[] = { 0x04, 0xfb, 0x9a, index, 0, 0 };
	u8 rx[2];
	int ret;

	ret = spi_write_then_read(spi, cmd, sizeof(cmd), rx, sizeof(rx));
	if (!ret)
		*word = get_unaligned_be16(rx);
	return ret;
}

static int ft_read(struct spi_device *spi, struct ft_sample *sample)
{
	const u8 c6[] = { 0x08, 0xf7, 0xc6, 0 };
	const u8 mode[] = { 0x08, 0xf7, 0x80, 0 };
	int i, ret;
	u8 config;

	ret = spi_write_then_read(spi, c6, sizeof(c6), &config, 1);
	if (ret || config != 1)
		return ret ?: -EPROTO;
	for (i = 0; i < 3; i++) {
		ret = ft_read_word(spi, 0x8b, &sample->id);
		if (ret || sample->id != 0x9372)
			return ret ?: -ENODEV;
	}
	msleep(200);
	ret = spi_write_then_read(spi, mode, sizeof(mode), &sample->mode, 1);
	if (ret)
		return ret;
	ret = ft_read_word(spi, 0x83, &sample->mask);
	return ret ?: ft_read_word(spi, 0x82, &sample->flags);
}

static ssize_t chip_id_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ft_sample *sample = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%04x\n", sample->id);
}
static DEVICE_ATTR_RO(chip_id);

static ssize_t boot_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ft_sample *sample = dev_get_drvdata(dev);

	return sysfs_emit(buf, "mode=%#x mask=%#x flags=%#x falling=%d\n",
			  sample->mode, sample->mask, sample->flags,
			  atomic_read(&sample->edges));
}
static DEVICE_ATTR_RO(boot_status);

static struct attribute *ft_attrs[] = {
	&dev_attr_chip_id.attr,
	&dev_attr_boot_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(ft);

static int ft_power_off(struct ft_sample *sample)
{
	int ret, err;

	ret = gpiod_set_value_cansleep(sample->reset, 1);
	err = gpiod_set_value_cansleep(sample->enable, 0);
	return ret ?: err;
}

/*
 * Both boards leave the power line as an input with reset asserted.
 * Release the output driver only after powering down.
 */
static void ft_release_enable(void *data)
{
	struct ft_sample *sample = data;
	int ret;

	ret = ft_power_off(sample);
	if (ret)
		dev_warn(sample->dev, "Failed to power off reader: %d\n", ret);
	ret = gpiod_direction_input(sample->enable);
	if (ret)
		dev_warn(sample->dev, "Failed to release enable GPIO: %d\n", ret);
}

static int ft_identify(struct spi_device *spi, struct ft_sample *sample)
{
	int ret;

	msleep(50);
	ret = gpiod_set_value_cansleep(sample->enable, 1);
	if (ret)
		return ret;
	msleep(20);
	ret = gpiod_set_value_cansleep(sample->reset, 0);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = gpiod_set_value_cansleep(sample->reset, 1);
	if (ret)
		return ret;
	usleep_range(10000, 11000);
	atomic_set(&sample->edges, 0);
	ret = gpiod_set_value_cansleep(sample->reset, 0);
	if (ret)
		return ret;
	msleep(20);

	return ft_read(spi, sample);
}

static int ft_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft_sample *sample;
	const char *serial;
	int ret, err;

	if (!of_machine_is_compatible("gigaset,rephone") ||
	    of_property_read_string(of_root, "serial-number", &serial) ||
	    (strcmp(serial, "REPHONE_INTACT") && strcmp(serial, "REPHONE_UART")) ||
	    spi->controller->bus_num != 2 ||
	    spi_get_chipselect(spi, 0) || spi->mode != SPI_MODE_0 ||
	    spi->max_speed_hz != 500000 || spi->irq <= 0)
		return -ENODEV;

	sample = devm_kzalloc(dev, sizeof(*sample), GFP_KERNEL);
	if (!sample)
		return -ENOMEM;
	sample->dev = dev;
	spi_set_drvdata(spi, sample);

	/* Check both polarities before driving either line. */
	sample->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(sample->reset))
		return dev_err_probe(dev, PTR_ERR(sample->reset), "Failed to get reset GPIO\n");
	sample->enable = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(sample->enable))
		return dev_err_probe(dev, PTR_ERR(sample->enable), "Failed to get enable GPIO\n");
	if (!gpiod_is_active_low(sample->reset) || gpiod_is_active_low(sample->enable))
		return dev_err_probe(dev, -EINVAL, "Unexpected GPIO polarity\n");

	ret = gpiod_direction_output(sample->reset, 1);
	if (ret)
		return ret;
	ret = gpiod_direction_output(sample->enable, 0);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, ft_release_enable, sample);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, spi->irq, ft_irq, IRQF_TRIGGER_FALLING,
			       dev_name(dev), sample);
	if (ret)
		return ret;

	ret = ft_identify(spi, sample);
	devm_free_irq(dev, spi->irq, sample);
	err = ft_power_off(sample);
	return ret ?: err;
}

static const struct spi_device_id ft_ids[] = {
	{ "rephone-fingerprint" },
	{ "fingerprint-spidev" },
	{}
};
MODULE_DEVICE_TABLE(spi, ft_ids);

static const struct of_device_id ft_match[] = {
	{ .compatible = "gigaset,rephone-fingerprint" },
	/* Original Rephone identification DTBs. */
	{ .compatible = "focaltech,fingerprint-spidev" },
	{}
};
MODULE_DEVICE_TABLE(of, ft_match);

static struct spi_driver ft_driver = {
	.driver = {
		.name = "rephone-ft93xx-id",
		.of_match_table = ft_match,
		.dev_groups = ft_groups,
	},
	.id_table = ft_ids,
	.probe = ft_probe,
};
module_spi_driver(ft_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Rephone temporary FT93xx identification");
