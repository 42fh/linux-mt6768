/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6768 MTCMOS off order, confirmed in pinned Android4.19.
 * Diagnostic only: caller verified MD off and bus protection before entry.
 * This tests SRAM power-down before first release, not a complete restart.
 */
static int md1_stock_sram_down(struct device *dev, void __iomem *spm)
{
	int ret;
	u32 control, sram, extra;

	md1_set(spm + 0x398, BIT(0));
	md1_set(spm + 0x320, BIT(4));
	md1_set(spm + 0x320, BIT(1));
	md1_clear(spm + 0x394, BIT(0));
	md1_set(spm + 0x320, BIT(8));
	md1_clear(spm + 0x320, BIT(2));
	md1_clear(spm + 0x320, BIT(3));
	ret = md1_poll(spm + 0x180, 1, 0);
	if (ret)
		return ret;
	ret = md1_poll(spm + 0x184, 1, 0);
	if (ret)
		return ret;
	control = readl(spm + 0x320);
	sram = readl(spm + 0x394);
	extra = readl(spm + 0x398);
	dev_dbg(dev,
		"MD1 stock SRAM down: control=%08x sram_iso=%08x extra=%08x; no boot release\n",
		control, sram, extra);
	return (control & 0x11f) == 0x112 && !(sram & 1) && (extra & 1) ? 0 :
									  -EIO;
}

/* Only after shutdown acknowledgements and verified stopped/reset DMA.
 * Restore the independently checked entry state, preserving unrelated bits.
 */
static int md1_restore_sram_baseline(struct device *dev, void __iomem *spm)
{
	u32 control, sram, extra;

	if ((readl(spm + 0x180) | readl(spm + 0x184)) & 1)
		return -EBUSY;
	md1_clear(spm + 0x320, BIT(8));
	md1_set(spm + 0x394, BIT(0));
	md1_clear(spm + 0x398, BIT(0));
	control = readl(spm + 0x320);
	sram = readl(spm + 0x394);
	extra = readl(spm + 0x398);
	dev_dbg(dev,
		"MD1 SRAM baseline restored: control=%08x sram_iso=%08x extra=%08x\n",
		control, sram, extra);
	return control == 0x12 && (sram & 1) && !(extra & 1) ? 0 : -EIO;
}
