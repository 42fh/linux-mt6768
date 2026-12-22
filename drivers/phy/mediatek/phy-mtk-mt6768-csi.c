// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2023, MediaTek Inc.
 * Copyright (c) 2023, BayLibre Inc.
 * MT6768 CSI1 D-PHY adaptation: existing syscon/clock ownership, port1 D-PHY
 * register layout and shared CSI0 ANA40. Original v0.5 PHY source preserved
 * in provenance; only the measured four-data-lane mode is supported here.
 */
#include <linux/clk.h>
#include <dt-bindings/clock/mediatek,mt6768-mipi0a.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/delay.h>
#include "phy-mtk-mipi-csi-0-5-rx-reg.h"
#define CSIXB_OFFSET 0x1000
struct mt6768_csi_phy {
	struct device *dev;
	struct regmap *maps[2], *global;
	struct clk_bulk_data clocks[4];
	struct clk *shared_csr;
	u32 saved[2][8], global40;
	int error;
	bool powered, combo, restore_pending;
};
static const u32 mt6768_csi_offsets[] = {0, 0x18, 0x1c, 0x20, 0x24, 0x40, 0x80, 0xa8};
static void mt6768_csi_update(struct mt6768_csi_phy *csi, u32 offset, u32 mask, u32 value)
{
	int ret;

	if (csi->error)
		return;

	ret = regmap_update_bits(csi->maps[offset / CSIXB_OFFSET], offset % CSIXB_OFFSET,
				 mask, (value << __ffs(mask)) & mask);
	if (ret)
		csi->error = ret;
}

static int mt6768_csi_snapshot(struct mt6768_csi_phy *csi)
{
	unsigned int bank, i;
	int ret;

	csi->global = syscon_regmap_lookup_by_phandle(csi->dev->of_node,
						   "mediatek,global-syscon");
	if (IS_ERR(csi->global))
		return PTR_ERR(csi->global);
	ret = regmap_read(csi->global, 0x40, &csi->global40);
	if (ret)
		return ret;
	csi->maps[0] = syscon_regmap_lookup_by_phandle(csi->dev->of_node,
						    "mediatek,ana-a-syscon");
	csi->maps[1] = syscon_regmap_lookup_by_phandle(csi->dev->of_node,
						    "mediatek,ana-b-syscon");
	for (bank = 0; bank < 2; bank++) {
		if (IS_ERR(csi->maps[bank]))
			return PTR_ERR(csi->maps[bank]);
		for (i = 0; i < ARRAY_SIZE(mt6768_csi_offsets); i++) {
			ret = regmap_read(csi->maps[bank], mt6768_csi_offsets[i],
					  &csi->saved[bank][i]);
			if (ret)
				return ret;
		}
		if (csi->saved[bank][0] & (BIT(2) | BIT(3)))
			return -EBUSY;
	}
	return 0;
}

static int mt6768_csi_restore(struct mt6768_csi_phy *csi)
{
	unsigned int bank, i;
	int ret, error = 0;
	u32 value;

	for (bank = 0; bank < 2; bank++) {
		ret = regmap_update_bits(csi->maps[bank], 0, BIT(2) | BIT(3), 0);
		if (ret)
			error = ret;
		for (i = 1; i < ARRAY_SIZE(mt6768_csi_offsets); i++) {
			ret = regmap_write(csi->maps[bank], mt6768_csi_offsets[i],
					   csi->saved[bank][i]);
			if (ret)
				error = ret;
		}
		ret = regmap_write(csi->maps[bank], 0, csi->saved[bank][0]);
		if (ret)
			error = ret;
		for (i = 0; i < ARRAY_SIZE(mt6768_csi_offsets); i++) {
			ret = regmap_read(csi->maps[bank], mt6768_csi_offsets[i], &value);
			if (ret || value != csi->saved[bank][i])
				error = ret ? ret : -EIO;
		}
	}
	ret = regmap_write(csi->global, 0x40, csi->global40);
	if (ret)
		error = ret;
	ret = regmap_read(csi->global, 0x40, &value);
	if (ret || value != csi->global40)
		error = ret ? ret : -EIO;

	csi->restore_pending = !!error;
	if (error)
		dev_err(csi->dev, "failed to restore CSI analog registers: %d\n", error);
	return error;
}

static void mtk_phy_csi_cdphy_ana_eq_tune(struct mt6768_csi_phy *base)
{
	mt6768_csi_update(base, MIPI_RX_ANA18_CSIXA, RG_CSI0A_L0_T0AB_EQ_IS, 1);
	mt6768_csi_update(base, MIPI_RX_ANA18_CSIXA, RG_CSI0A_L0_T0AB_EQ_BW, 1);
	mt6768_csi_update(base, MIPI_RX_ANA1C_CSIXA, RG_CSI0A_L1_T1AB_EQ_IS, 1);
	mt6768_csi_update(base, MIPI_RX_ANA1C_CSIXA, RG_CSI0A_L1_T1AB_EQ_BW, 1);
	mt6768_csi_update(base, MIPI_RX_ANA20_CSI0A, RG_CSI0A_L2_T1BC_EQ_IS, 1);
	mt6768_csi_update(base, MIPI_RX_ANA20_CSI0A, RG_CSI0A_L2_T1BC_EQ_BW, 1);

	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI0A_L0_T0AB_EQ_IS, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI0A_L0_T0AB_EQ_BW, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA1C_CSIXA, RG_CSI0A_L1_T1AB_EQ_IS, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA1C_CSIXA, RG_CSI0A_L1_T1AB_EQ_BW, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA20_CSI0A, RG_CSI0A_L2_T1BC_EQ_IS, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA20_CSI0A, RG_CSI0A_L2_T1BC_EQ_BW, 1);
}

static void mtk_phy_csi_dphy_ana_eq_tune(struct mt6768_csi_phy *base)
{
	mt6768_csi_update(base, MIPI_RX_ANA18_CSIXA, RG_CSI1A_L0_EQ_IS, 1);
	mt6768_csi_update(base, MIPI_RX_ANA18_CSIXA, RG_CSI1A_L0_EQ_BW, 1);
	mt6768_csi_update(base, MIPI_RX_ANA18_CSIXA, RG_CSI1A_L1_EQ_IS, 1);
	mt6768_csi_update(base, MIPI_RX_ANA18_CSIXA, RG_CSI1A_L1_EQ_BW, 1);
	mt6768_csi_update(base, MIPI_RX_ANA1C_CSIXA, RG_CSI1A_L2_EQ_IS, 1);
	mt6768_csi_update(base, MIPI_RX_ANA1C_CSIXA, RG_CSI1A_L2_EQ_BW, 1);

	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L0_EQ_IS, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L0_EQ_BW, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L1_EQ_IS, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L1_EQ_BW, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA1C_CSIXA, RG_CSI1A_L2_EQ_IS, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA1C_CSIXA, RG_CSI1A_L2_EQ_BW, 1);
}

static int mt6768_csi_enable_analog(struct mt6768_csi_phy *base)
{
	int ret;

	if (base->combo) {
		mt6768_csi_update(base, MIPI_RX_ANA00_CSIXA, RG_CSI0A_CPHY_EN, 0);
		mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSI0A_CPHY_EN, 0);
	}


	/*
	 * Lane configuration:
	 *
	 * Only 4 data + 1 clock is supported for now with the following mapping:
	 *
	 * CSIXA_LNR0 --> D2
	 * CSIXA_LNR1 --> D0
	 * CSIXA_LNR2 --> C
	 * CSIXB_LNR0 --> D1
	 * CSIXB_LNR1 --> D3
	 */
	mt6768_csi_update(base, MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L0_CKMODE_EN, 0);
	mt6768_csi_update(base, MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L0_CKSEL, 1);
	mt6768_csi_update(base, MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L1_CKMODE_EN, 0);
	mt6768_csi_update(base, MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L1_CKSEL, 1);
	mt6768_csi_update(base, MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L2_CKMODE_EN, 1);
	mt6768_csi_update(base, MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L2_CKSEL, 1);

	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L0_CKMODE_EN, 0);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L0_CKSEL, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L1_CKMODE_EN, 0);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L1_CKSEL, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L2_CKMODE_EN, 0);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L2_CKSEL, 1);

	/* Byte clock invert */
	mt6768_csi_update(base, MIPI_RX_ANAA8_CSIXA, RG_CSIXA_CDPHY_L0_T0_BYTECK_INVERT, 1);
	mt6768_csi_update(base, MIPI_RX_ANAA8_CSIXA, RG_CSIXA_DPHY_L1_BYTECK_INVERT, 1);
	mt6768_csi_update(base, MIPI_RX_ANAA8_CSIXA, RG_CSIXA_CDPHY_L2_T1_BYTECK_INVERT, 1);

	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANAA8_CSIXA,
			  RG_CSIXA_CDPHY_L0_T0_BYTECK_INVERT, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANAA8_CSIXA,
			  RG_CSIXA_DPHY_L1_BYTECK_INVERT, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANAA8_CSIXA,
			  RG_CSIXA_CDPHY_L2_T1_BYTECK_INVERT, 1);

	/* Start ANA EQ tuning */
	if (base->combo)
		mtk_phy_csi_cdphy_ana_eq_tune(base);
	else
		mtk_phy_csi_dphy_ana_eq_tune(base);

	if (base->error)
		return base->error;

	ret = regmap_update_bits(base->global, 0x40, 0x90, 0x90);
	if (ret)
		return ret;

	mt6768_csi_update(base, MIPI_RX_ANA24_CSIXA, RG_CSIXA_RESERVE, 0x40);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA24_CSIXA, RG_CSIXA_RESERVE, 0x40);
	mt6768_csi_update(base, MIPI_RX_WRAPPER80_CSIXA, CSR_CSI_RST_MODE, 0);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_WRAPPER80_CSIXA, CSR_CSI_RST_MODE, 0);
	/* ANA power on */
	mt6768_csi_update(base, MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_CORE_EN, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_CORE_EN, 1);
	usleep_range(20, 40);
	mt6768_csi_update(base, MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_LPF_EN, 1);
	mt6768_csi_update(base, CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_LPF_EN, 1);

	return base->error;
}


static int mt6768_csi_power_on(struct phy *phy)
{
	struct mt6768_csi_phy *csi = phy_get_drvdata(phy);
	int ret;

	if (csi->powered)
		return 0;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(csi->clocks), csi->clocks);
	if (ret)
		return ret;
	ret = clk_prepare_enable(csi->shared_csr);
	if (ret)
		goto disable_clocks;

	/* Never overwrite the saved state after a failed restore. */
	if (csi->restore_pending) {
		ret = mt6768_csi_restore(csi);
		if (ret)
			goto disable_shared;
	}

	ret = mt6768_csi_snapshot(csi);
	if (ret)
		goto disable_shared;
	csi->error = 0;
	ret = mt6768_csi_enable_analog(csi);
	if (ret) {
		mt6768_csi_restore(csi);
		goto disable_shared;
	}
	csi->powered = true;
	return 0;
disable_shared:
	clk_disable_unprepare(csi->shared_csr);
disable_clocks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(csi->clocks), csi->clocks);
	return ret;
}

static int mt6768_csi_power_off(struct phy *phy)
{
	struct mt6768_csi_phy *csi = phy_get_drvdata(phy);

	if (!csi->powered)
		return 0;

	mt6768_csi_restore(csi);
	clk_disable_unprepare(csi->shared_csr);
	clk_bulk_disable_unprepare(ARRAY_SIZE(csi->clocks), csi->clocks);
	csi->powered = false;

	/*
	 * The clocks are off. Returning an error would keep the PHY core's
	 * power count elevated, bypassing power_on() and its restore check
	 * on the next stream.
	 */
	return 0;
}

static const struct phy_ops mt6768_csi_ops = {
	.power_on = mt6768_csi_power_on,
	.power_off = mt6768_csi_power_off,
	.owner = THIS_MODULE,
};
static void mt6768_csi_put_shared_csr(void *data)
{
	clk_put(data);
}

static int mt6768_csi_probe(struct platform_device *pdev)
{
	static const char * const names[] = { "csr-a", "csr-b", "csi0-26m", "csi1-26m" };
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct mt6768_csi_phy *csi;
	struct phy *phy;
	unsigned int i;
	int ret;

	csi = devm_kzalloc(dev, sizeof(*csi), GFP_KERNEL);
	if (!csi)
		return -ENOMEM;
	csi->dev = dev;
	csi->combo = of_device_is_compatible(dev->of_node, "mediatek,mt6768-csi0-dphy");
	for (i = 0; i < ARRAY_SIZE(names); i++)
		csi->clocks[i].id = names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(csi->clocks), csi->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get CSI clocks\n");
	/* CSI1/2 also access ANA40 in the shared CSI0A register bank. */
	if (!csi->combo) {
		struct of_phandle_args csr = {
			.args_count = 1,
			.args = { CLK_MIPI0A_CSR_CSI_EN_0A },
		};

		csr.np = of_parse_phandle(dev->of_node, "mediatek,global-syscon", 0);
		if (!csr.np)
			return -EINVAL;
		csi->shared_csr = of_clk_get_from_provider(&csr);
		of_node_put(csr.np);
		if (IS_ERR(csi->shared_csr))
			return dev_err_probe(dev, PTR_ERR(csi->shared_csr),
					     "cannot get shared CSI0A CSR clock\n");
		ret = devm_add_action_or_reset(dev, mt6768_csi_put_shared_csr,
					       csi->shared_csr);
		if (ret)
			return ret;
	}
	phy = devm_phy_create(dev, NULL, &mt6768_csi_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, csi);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}
static const struct of_device_id mt6768_csi_match[] = {
	{ .compatible = "mediatek,mt6768-csi0-dphy" },
	{ .compatible = "mediatek,mt6768-csi1-dphy" },
	{ .compatible = "mediatek,mt6768-csi2-dphy" }, {}
};
MODULE_DEVICE_TABLE(of, mt6768_csi_match);
static struct platform_driver mt6768_csi_driver = {
	.probe = mt6768_csi_probe,
	.driver = { .name = "mt6768-csi-dphy", .of_match_table = mt6768_csi_match },
};
module_platform_driver(mt6768_csi_driver);
MODULE_DESCRIPTION("MediaTek MT6768 four-lane D-PHY");
MODULE_LICENSE("GPL");
