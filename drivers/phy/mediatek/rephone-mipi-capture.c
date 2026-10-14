// SPDX-License-Identifier: GPL-2.0-only
/* Temporary bring-up diagnostic; no PLL, lane or calibration writes. */
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define REPHONE_CAL_BANKS 5
#define REPHONE_CAL_BITS 10
#define REPHONE_CAL_STRIDE 0x100

static int rephone_mipi_capture_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *regs;
	struct clk *reference;
	u32 codes[2][REPHONE_CAL_BANKS] = {};
	unsigned int pass, bank, bit;

	if (!of_machine_is_compatible("gigaset,rephone"))
		return -ENODEV;

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	/* Hold the reference until removal; do not gate it between snapshots. */
	reference = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(reference))
		return dev_err_probe(dev, PTR_ERR(reference),
				     "Cannot enable MIPI reference clock\n");
	if (clk_get_rate(reference) != 26000000)
		return dev_err_probe(dev, -EINVAL, "Unexpected MIPI reference rate\n");
	dev_info(dev, "Calibration capture reference rate: %lu Hz\n",
		 clk_get_rate(reference));

	for (pass = 0; pass < ARRAY_SIZE(codes); pass++) {
		for (bank = 0; bank < REPHONE_CAL_BANKS; bank++) {
			for (bit = 0; bit < REPHONE_CAL_BITS; bit++) {
				u32 offset = REPHONE_CAL_STRIDE * (bank + 1) + bit * 4;
				u32 value = readl(regs + offset);

				codes[pass][bank] |= (value & 1) << bit;
				if (pass == 0)
					dev_info(dev, "Calibration register %#x: %#x\n",
						 offset, value);
			}
		}
	}
	for (bank = 0; bank < REPHONE_CAL_BANKS; bank++) {
		if (codes[0][bank] != codes[1][bank])
			return dev_err_probe(dev, -EAGAIN,
					     "Calibration changed during capture\n");
		dev_info(dev, "Inherited calibration bank %u: %#x\n",
			 bank, codes[0][bank]);
	}
	return 0;
}

static const struct of_device_id rephone_mipi_capture_match[] = {
	{ .compatible = "gigaset,rephone-mipi-calibration-capture" },
	{ }
};
MODULE_DEVICE_TABLE(of, rephone_mipi_capture_match);

static struct platform_driver rephone_mipi_capture_driver = {
	.probe = rephone_mipi_capture_probe,
	.driver = {
		.name = "rephone-mipi-calibration-capture",
		.of_match_table = rephone_mipi_capture_match,
	},
};
module_platform_driver(rephone_mipi_capture_driver);

MODULE_DESCRIPTION("Temporary Rephone inherited MIPI calibration capture");
MODULE_LICENSE("GPL");
