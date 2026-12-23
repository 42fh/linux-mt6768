/* SPDX-License-Identifier: GPL-2.0-only */
/* Same nineteen fixed always-on AP registers as the pinned4.19 shim. */
static void md1_platform_snapshot(struct device *dev, void __iomem *spm,
				  void __iomem *infra, const char *phase)
{
	static const u16 so[] = { 0x180, 0x184, 0x320, 0x394, 0x398 };
	static const u16 io[] = { 0x220, 0x228, 0x250, 0x258, 0x300,
				  0x304, 0x308, 0x30c, 0x320, 0x324,
				  0x328, 0x32c, 0x370, 0xf0c };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(so); i++)
		dev_dbg(dev,
			"MD1 PLATFORM: phase=%s base=10006000 offset=%03x value=%08x\n",
			phase, so[i], readl(spm + so[i]));
	for (i = 0; i < ARRAY_SIZE(io); i++)
		dev_dbg(dev,
			"MD1 PLATFORM: phase=%s base=10001000 offset=%03x value=%08x\n",
			phase, io[i], readl(infra + io[i]));
}
