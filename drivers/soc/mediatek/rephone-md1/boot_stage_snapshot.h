/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Fixed CCIF boot-stage words, producer identified in pinned MD ROM:
 * bootstrap012c79d8 and helpers90b86320/90b8639c. No RAM scan or writes.
 */
static void md1_boot_stage_snapshot(struct device *dev, void __iomem *md)
{
	u32 normal = readl(md + 0x2dc), extended = readl(md + 0x2b8);
	unsigned int i;

	dev_dbg(dev, "MD1 boot-stage tags normal=%08x extended=%08x\n", normal,
		extended);
	if (normal == 0x30305f49)
		for (i = 0; i < 4; i++)
			dev_dbg(dev, "MD1 boot-stage normal slot=%u stage=%u\n",
				i, readl(md + 0x2e0 + i * 4));
	if (extended == 0x30305f49)
		for (i = 0; i < 4; i++)
			dev_dbg(dev,
				"MD1 boot-stage extended slot=%u stage=%u timestamp=%08x\n",
				i, readl(md + 0x2bc + i * 8),
				readl(md + 0x2c0 + i * 8));
}
