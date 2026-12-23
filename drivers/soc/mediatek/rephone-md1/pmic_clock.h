/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/mfd/mt6397/core.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>
#include "pmic_clock_control.h"
struct md1_pmic_clock {
	struct platform_device *pdev;
	struct md1_pmic_clock_control control;
};

static int md1_pmic_clock_get(struct device *dev, struct md1_pmic_clock *s)
{
	struct device_node *node;
	struct mt6397_chip *chip;
	int ret, restored;

	node = of_find_compatible_node(NULL, NULL, "mediatek,mt6358");
	if (!node)
		return -ENODEV;
	s->pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!s->pdev)
		return -ENODEV;
	chip = dev_get_drvdata(&s->pdev->dev);
	if (!chip || chip->chip_id != MT6358_CHIP_ID || !chip->regmap) {
		ret = -ENODEV;
		goto release;
	}
	s->control.map = chip->regmap;
	ret = md1_pmic_clock_begin(&s->control);
	if (!ret) {
		dev_dbg(dev,
			"MD1 PMIC full-mode: before=%04x after=%04x; CW23 bit0 cleared only\n",
			s->control.before, s->control.after);
		return 0;
	}
	restored = md1_pmic_clock_restore(&s->control);
	if (restored)
		dev_emerg(
			dev,
			"MD1 cleanup FAILED: PMIC begin rollback=%d; reset required\n",
			restored);
release:
	put_device(&s->pdev->dev);
	s->pdev = NULL;
	return ret;
}

/* Caller must have verified MD1 off before restoring the low-power selector. */
static int md1_pmic_clock_put(struct device *dev, struct md1_pmic_clock *s)
{
	int ret = md1_pmic_clock_restore(&s->control);

	dev_dbg(dev, "MD1 PMIC clock restore: before=%04x after=%04x ret=%d\n",
		s->control.before, s->control.after, ret);
	put_device(&s->pdev->dev);
	s->pdev = NULL;
	if (ret)
		dev_emerg(
			dev,
			"MD1 cleanup FAILED: PMIC clock restore=%d; reset required\n",
			ret);
	return ret;
}
