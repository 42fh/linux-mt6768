/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MD1 power-on order adapted from MediaTek's MT6768 MTCMOS implementation.
 * Actual pinned Android4.19 spm_mtcmos_ctrl_md1_pwr confirms this order.
 * Diagnostic adds bounded polls and explicit end-state readback. The caller
 * verifies MD1 off, staged original payload, EMI/remap and isolation first.
 */
static int md1_stock_power_on(struct device *dev, void __iomem *spm)
{
	int ret;
	u32 control, sram, extra;

	md1_clear(spm + 0x320, BIT(0)); /* PWR_RST_B=0 */
	md1_set(spm + 0x320, BIT(2));
	md1_set(spm + 0x320, BIT(3));
	ret = md1_poll(spm + 0x180, 1, 1);
	if (ret)
		return ret;
	ret = md1_poll(spm + 0x184, 1, 1);
	if (ret)
		return ret;
	md1_clear(spm + 0x320, BIT(8)); /* SRAM_PDN=0 */
	md1_set(spm + 0x394, BIT(0));
	md1_clear(spm + 0x320, BIT(1)); /* Stock: ISO before CLK_DIS */
	md1_clear(spm + 0x320, BIT(4));
	md1_set(spm + 0x320, BIT(0));
	md1_clear(spm + 0x398, BIT(0));
	control = readl(spm + 0x320);
	sram = readl(spm + 0x394);
	extra = readl(spm + 0x398);
	dev_dbg(dev,
		"MD1 stock power-on order: control=%08x sram_iso=%08x extra=%08x; no boot release\n",
		control, sram, extra);
	if ((control & 0x11f) != 0x0d || !(sram & 1) || (extra & 1))
		return -EIO;
	return 0;
}
