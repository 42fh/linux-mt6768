// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6358 EINT0 accessory insertion detection.
 * Register definitions/sequence adapted from MediaTek's GPLv2 MT6358 ACCDET
 * driver, Copyright (C) 2017 MediaTek Inc. See the Rephone provenance record.
 * This first implementation reports headphone presence, not microphone/buttons.
 */
#include <linux/interrupt.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <sound/jack.h>
#include <sound/soc.h>

#define ACC_CLK                 0x220c
#define ACC_ANA                 0x239e
#define ACC_CTRL                0x250a
#define ACC_PWM                 0x250c
#define ACC_IRQ                 0x2520
#define ACC_EINT_CTL            0x2526
#define ACC_EINT_STATE          0x252c
#define ACC_HW_MODE             0x2538
#define ACC_ENABLE              BIT(2)
#define ACC_INIT                BIT(3)
#define ACC_PENDING             BIT(2)
#define ACC_CLEAR               BIT(10)
#define ACC_POLARITY            BIT(14)
#define ACC_MEMORY              BIT(10)
#define ACC_DEBOUNCE             GENMASK(6, 3)

struct mt6358_accdet_field {
	unsigned int reg;
	unsigned int mask;
};

static const struct mt6358_accdet_field mt6358_accdet_fields[] = {
	{ ACC_CLK, BIT(0) },
	{ ACC_ANA, 0x0807 },
	{ ACC_CTRL, ACC_ENABLE | ACC_INIT },
	{ ACC_PWM, BIT(3) | BIT(11) },
	{ ACC_EINT_CTL, 0x3778 },
	{ ACC_HW_MODE, BIT(2) },
	{ ACC_IRQ, ACC_POLARITY },
};

struct mt6358_accdet {
	struct device *dev;
	struct regmap *regmap;
	struct snd_soc_jack *jack;
	struct mutex lock;
	int irq;
	bool enabled;
	bool irq_enabled;
	unsigned int state;
	unsigned int events;
	int last_error;
	unsigned int saved[ARRAY_SIZE(mt6358_accdet_fields)];
};

static void mt6358_accdet_restore(struct mt6358_accdet *priv)
{
	int i;

	/* Stop the sequencer before restoring its configuration. */
	regmap_update_bits(priv->regmap, ACC_CTRL, ACC_ENABLE | ACC_INIT, 0);
	regmap_update_bits(priv->regmap, ACC_IRQ, ACC_CLEAR, 0);
	for (i = ARRAY_SIZE(mt6358_accdet_fields) - 1; i >= 0; i--)
		regmap_update_bits(priv->regmap, mt6358_accdet_fields[i].reg,
		     mt6358_accdet_fields[i].mask, priv->saved[i]);
	priv->enabled = false;
}

static int mt6358_accdet_sample(struct mt6358_accdet *priv)
{
	unsigned int state;
	bool inserted;
	int ret;

	ret = regmap_read(priv->regmap, ACC_EINT_STATE, &state);
	if (ret)
		return ret;
	inserted = !(state & ACC_MEMORY);
	/* The next interrupt is the opposite edge of the stable sampled state. */
	ret = regmap_update_bits(priv->regmap, ACC_IRQ, ACC_POLARITY,
			  inserted ? ACC_POLARITY : 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(priv->regmap, ACC_EINT_CTL, ACC_DEBOUNCE,
			  inserted ? 0x08 : 0x70);
	if (ret)
		return ret;
	priv->state = state;
	if (priv->jack)
		snd_soc_jack_report(priv->jack, inserted ? SND_JACK_HEADPHONE : 0,
		       SND_JACK_HEADPHONE);
	return 0;
}

static irqreturn_t mt6358_accdet_irq(int irq, void *data)
{
	struct mt6358_accdet *priv = data;
	unsigned int pending;
	int ret;

	mutex_lock(&priv->lock);
	ret = regmap_read(priv->regmap, ACC_IRQ, &pending);
	if (ret)
		goto fault;
	if (!(pending & ACC_PENDING)) {
		mutex_unlock(&priv->lock);
		return IRQ_NONE;
	}
	ret = mt6358_accdet_sample(priv);
	if (ret)
		goto fault;
	ret = regmap_update_bits(priv->regmap, ACC_IRQ, ACC_CLEAR, ACC_CLEAR);
	if (ret)
		goto fault;
	ret = regmap_read_poll_timeout(priv->regmap, ACC_IRQ, pending,
				!(pending & ACC_PENDING), 100, 10000);
	if (ret)
		goto fault;
	ret = regmap_update_bits(priv->regmap, ACC_IRQ, ACC_CLEAR, 0);
	if (ret)
		goto fault;
	priv->events++;
	mutex_unlock(&priv->lock);
	return IRQ_HANDLED;

fault:
	priv->last_error = ret;
	regmap_update_bits(priv->regmap, ACC_CTRL, ACC_ENABLE, 0);
	if (priv->irq_enabled) {
		disable_irq_nosync(priv->irq);
		priv->irq_enabled = false;
	}
	dev_err_ratelimited(priv->dev, "EINT0 detection stopped: %d\n", ret);
	mutex_unlock(&priv->lock);
	return IRQ_HANDLED;
}

static int mt6358_accdet_enable(struct mt6358_accdet *priv)
{
	unsigned int value;
	int ret, i;

	for (i = 0; i < ARRAY_SIZE(mt6358_accdet_fields); i++) {
		ret = regmap_read(priv->regmap, mt6358_accdet_fields[i].reg, &value);
		if (ret)
			return ret;
		priv->saved[i] = value & mt6358_accdet_fields[i].mask;
	}
	priv->enabled = true;
	ret = regmap_update_bits(priv->regmap, ACC_CTRL, ACC_ENABLE, 0);
	if (ret)
		goto restore;
	/* No micbias voltage or auxiliary ADC changes are needed for EINT0. */
	ret = regmap_update_bits(priv->regmap, ACC_CLK, BIT(0), 0);
	if (ret)
		goto restore;
	ret = regmap_update_bits(priv->regmap, ACC_ANA, 0x0807, 0x0807);
	if (ret)
		goto restore;
	ret = regmap_update_bits(priv->regmap, ACC_HW_MODE, BIT(2), 0);
	if (ret)
		goto restore;
	ret = regmap_update_bits(priv->regmap, ACC_IRQ,
			  ACC_POLARITY | ACC_CLEAR, 0);
	if (ret)
		goto restore;
	ret = regmap_update_bits(priv->regmap, ACC_EINT_CTL, 0x3778, 0x2670);
	if (ret)
		goto restore;
	ret = regmap_update_bits(priv->regmap, ACC_PWM,
			  BIT(3) | BIT(11), BIT(3) | BIT(11));
	if (ret)
		goto restore;
	ret = regmap_update_bits(priv->regmap, ACC_CTRL, ACC_ENABLE, ACC_ENABLE);
	if (ret)
		goto restore;
	/* Allow the vendor's 256 ms insertion debounce to settle at boot. */
	msleep(300);
	ret = mt6358_accdet_sample(priv);
	if (ret)
		goto restore;
	return 0;
restore:
	mt6358_accdet_restore(priv);
	return ret;
}

static int mt6358_accdet_set_jack(struct snd_soc_component *component,
				 struct snd_soc_jack *jack, void *data)
{
	struct mt6358_accdet *priv = snd_soc_component_get_drvdata(component);
	int ret = 0;

	if (!jack) {
		bool was_enabled;

		mutex_lock(&priv->lock);
		was_enabled = priv->irq_enabled;
		priv->irq_enabled = false;
		priv->jack = NULL;
		mutex_unlock(&priv->lock);
		if (was_enabled)
			disable_irq(priv->irq);
		mutex_lock(&priv->lock);
		if (priv->enabled)
			mt6358_accdet_restore(priv);
		mutex_unlock(&priv->lock);
		return 0;
	}
	mutex_lock(&priv->lock);
	priv->jack = jack;
	if (jack && !priv->enabled) {
		ret = mt6358_accdet_enable(priv);
		if (!ret) {
			priv->irq_enabled = true;
			enable_irq(priv->irq);
		} else {
			priv->jack = NULL;
		}
	}
	mutex_unlock(&priv->lock);
	return ret;
}

static void mt6358_accdet_component_remove(struct snd_soc_component *component)
{
	mt6358_accdet_set_jack(component, NULL, NULL);
}

static const struct snd_soc_component_driver mt6358_accdet_component = {
	.name = "mt6358-accdet",
	.set_jack = mt6358_accdet_set_jack,
	.remove = mt6358_accdet_component_remove,
};

static ssize_t jack_state_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct mt6358_accdet *priv = dev_get_drvdata(dev);
	static const unsigned int regs[] = {
		0x010c, ACC_CLK, ACC_ANA, ACC_CTRL, ACC_PWM, ACC_IRQ,
		ACC_EINT_CTL, ACC_EINT_STATE, ACC_HW_MODE, 0x252a,
		0x2228, 0x222e, 0x2234, 0x2236, 0x0198, 0x019e, 0x01a0,
	};
	unsigned int val[ARRAY_SIZE(regs)] = { 0 };
	int ret = 0, i;
	ssize_t n;

	mutex_lock(&priv->lock);
	if (priv->enabled) {
		for (i = 0; i < ARRAY_SIZE(regs); i++) {
			ret = regmap_read(priv->regmap, regs[i], &val[i]);
			if (ret)
				break;
		}
	}
	n = sysfs_emit(buf, "{\"enabled\":%u,\"irq_enabled\":%u,\"events\":%u,\"state\":%u,\"inserted\":%u,\"error\":%d,\"read_error\":%d,\"diag_revision\":3,\"top_clock\":%u,\"audio_clock\":%u,\"analog\":%u,\"control\":%u,\"pwm\":%u,\"irq\":%u,\"eint_control\":%u,\"hw_mode\":%u,\"test_debug\":%u,\"aud_enable\":%u,\"aud_mask\":%u,\"aud_status\":%u,\"aud_raw\":%u,\"top_mask\":%u,\"top_status\":%u,\"top_raw\":%u}\n",
		       priv->enabled, priv->irq_enabled, priv->events, val[7],
		       priv->enabled && !(val[7] & ACC_MEMORY), priv->last_error, ret,
		       val[0], val[1], val[2], val[3], val[4], val[5], val[6],
		       val[8], val[9], val[10], val[11], val[12], val[13],
		       val[14], val[15], val[16]);
	mutex_unlock(&priv->lock);
	return n;
}
static DEVICE_ATTR_RO(jack_state);
static struct attribute *mt6358_accdet_attrs[] = {
	&dev_attr_jack_state.attr,
	NULL,
};
static const struct attribute_group mt6358_accdet_group = {
	.attrs = mt6358_accdet_attrs,
};

static int mt6358_accdet_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct mt6358_accdet *priv;
	int ret;
	u32 eint, polarity;

	if (!pdev->dev.of_node)
		return -ENODEV;
	eint = 0;
	polarity = IRQ_TYPE_LEVEL_LOW;
	of_property_read_u32(pdev->dev.of_node, "mediatek,eint-num", &eint);
	of_property_read_u32(pdev->dev.of_node, "mediatek,eint-polarity", &polarity);
	if (eint != 0 || polarity != IRQ_TYPE_LEVEL_LOW)
		return dev_err_probe(&pdev->dev, -EINVAL, "Only active-low EINT0 is supported\n");
	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = &pdev->dev;
	priv->regmap = chip->regmap;
	mutex_init(&priv->lock);
	priv->irq = platform_get_irq_byname(pdev, "eint0");
	if (priv->irq < 0)
		return priv->irq;
	platform_set_drvdata(pdev, priv);
	ret = devm_request_threaded_irq(&pdev->dev, priv->irq, NULL,
				 mt6358_accdet_irq,
				 IRQF_ONESHOT | IRQF_NO_AUTOEN,
				 "mt6358-headphone-eint0", priv);
	if (ret)
		return ret;
	ret = devm_device_add_group(&pdev->dev, &mt6358_accdet_group);
	if (ret)
		return ret;
	return devm_snd_soc_register_component(&pdev->dev,
				       &mt6358_accdet_component, NULL, 0);
}

static const struct of_device_id mt6358_accdet_of_match[] = {
	{ .compatible = "mediatek,mt6358-accdet" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6358_accdet_of_match);
static struct platform_driver mt6358_accdet_driver = {
	.driver = { .name = "mt6358-accdet", .of_match_table = mt6358_accdet_of_match },
	.probe = mt6358_accdet_probe,
};
module_platform_driver(mt6358_accdet_driver);
MODULE_DESCRIPTION("MT6358 EINT0 headphone insertion detection");
MODULE_LICENSE("GPL");
