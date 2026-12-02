// SPDX-License-Identifier: GPL-2.0-only
/* MT6358 software-controlled NFC oscillator output. */

#include <linux/clk-provider.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define MT6358_DCXO_CW00	0x788
#define MT6358_DCXO_CW00_SET	0x78a
#define MT6358_DCXO_CW00_CLR	0x78c
#define MT6358_XO_NFC_MODE	GENMASK(7, 6)
#define MT6358_XO_NFC_ENABLE	BIT(8)

struct mt6358_xo_nfc {
	struct clk_hw hw;
	struct regmap *map;
	struct device *dev;
	bool voted;
};

static int mt6358_xo_nfc_prepare(struct clk_hw *hw)
{
	struct mt6358_xo_nfc *xo = container_of(hw, struct mt6358_xo_nfc, hw);
	unsigned int value;
	int ret;

	ret = regmap_read(xo->map, MT6358_DCXO_CW00, &value);
	if (ret)
		return ret;
	if (value & MT6358_XO_NFC_MODE)
		return -EBUSY;

	if (value & MT6358_XO_NFC_ENABLE)
		return 0;

	ret = regmap_write(xo->map, MT6358_DCXO_CW00_SET, MT6358_XO_NFC_ENABLE);
	if (!ret)
		xo->voted = true;
	return ret;
}

static void mt6358_xo_nfc_unprepare(struct clk_hw *hw)
{
	struct mt6358_xo_nfc *xo = container_of(hw, struct mt6358_xo_nfc, hw);
	int ret;

	if (!xo->voted)
		return;

	ret = regmap_write(xo->map, MT6358_DCXO_CW00_CLR, MT6358_XO_NFC_ENABLE);
	if (ret)
		dev_err(xo->dev, "failed to disable XO_NFC: %d\n", ret);
	else
		xo->voted = false;
}

static int mt6358_xo_nfc_is_prepared(struct clk_hw *hw)
{
	struct mt6358_xo_nfc *xo = container_of(hw, struct mt6358_xo_nfc, hw);
	unsigned int value;
	int ret;

	ret = regmap_read(xo->map, MT6358_DCXO_CW00, &value);
	return ret ? ret : !!(value & MT6358_XO_NFC_ENABLE);
}

static const struct clk_ops mt6358_xo_nfc_ops = {
	.prepare = mt6358_xo_nfc_prepare,
	.unprepare = mt6358_xo_nfc_unprepare,
	.is_prepared = mt6358_xo_nfc_is_prepared,
};

static int mt6358_xo_nfc_probe(struct platform_device *pdev)
{
	static const struct clk_parent_data parent = { .index = 0 };
	const struct clk_init_data init = {
		.name = "mt6358-xo-nfc",
		.ops = &mt6358_xo_nfc_ops,
		.parent_data = &parent,
		.num_parents = 1,
	};
	struct device *dev = &pdev->dev;
	struct mt6397_chip *pmic = dev_get_drvdata(dev->parent);
	struct mt6358_xo_nfc *xo;
	int ret;

	xo = devm_kzalloc(dev, sizeof(*xo), GFP_KERNEL);
	if (!xo)
		return -ENOMEM;
	xo->map = pmic->regmap;
	xo->dev = dev;
	xo->hw.init = &init;

	ret = devm_clk_hw_register(dev, &xo->hw);
	if (ret)
		return ret;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &xo->hw);
}

static const struct of_device_id mt6358_xo_nfc_match[] = {
	{ .compatible = "mediatek,mt6358-xo-nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6358_xo_nfc_match);

static struct platform_driver mt6358_xo_nfc_driver = {
	.probe = mt6358_xo_nfc_probe,
	.driver = {
		.name = "mt6358-xo-nfc",
		.of_match_table = mt6358_xo_nfc_match,
	},
};
module_platform_driver(mt6358_xo_nfc_driver);

MODULE_DESCRIPTION("MediaTek MT6358 XO_NFC clock");
MODULE_LICENSE("GPL");
