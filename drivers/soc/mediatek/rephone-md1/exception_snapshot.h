/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Fixed MT6293 MDSS debug overview metadata, adapted from MediaTek2019
 * eccci/fsm/mdee_dumper_v3.h and v5.h. No variable offset or raw data dump.
 */
static void md1_exception_snapshot(struct device *dev, void __iomem *shared)
{
	void __iomem *b = shared + 0x800, *brief = b + 104, *info = brief + 8;
	u32 version = readl(b), cores = readl(b + 4), kind;

	dev_dbg(dev, "MD1 EE overview version=%08x cores=%u\n", version, cores);
	/* LR12A cc_ex_item.h describes eight packed 12-byte reason records. */
	if (version == 0xab000002 && cores == 8) {
		kind = readb(brief + 3);
		dev_dbg(dev,
			"MD1 EE LR12A brief type=%04x format=%u class=%u vpe=%u tc=%u\n",
			readw(brief), readb(brief + 2), kind, readb(brief + 5),
			readb(brief + 6));
		if (kind == 0)
			dev_dbg(dev,
				"MD1 EE LR12A assert line=%u lr=%08x args=%08x/%08x/%08x\n",
				readl(info + 256), readl(info + 272),
				readl(info + 260), readl(info + 264),
				readl(info + 268));
		else if (kind == 1)
			dev_dbg(dev,
				"MD1 EE LR12A fatal codes=%08x/%08x/%08x pc=%08x lr=%08x cause=%08x\n",
				readl(info), readl(info + 4), readl(info + 8),
				readl(info + 36), readl(info + 40),
				readl(info + 48));
		return;
	}
	if ((version != 0xab000003 && version != 0xab000005) || !cores ||
	    cores > 8)
		return;
	kind = readb(brief + 3);
	dev_dbg(dev, "MD1 EE brief type=%04x format=%u class=%u vpe=%u tc=%u\n",
		readw(brief), readb(brief + 2), kind, readb(brief + 5),
		readb(brief + 6));
	if (kind == 0)
		dev_dbg(dev, "MD1 EE assert line=%u lr=%08x\n",
			readl(info + 256), readl(info + 272));
	else if (kind == 1)
		dev_dbg(dev,
			"MD1 EE fatal status=%08x pc=%08x lr=%08x address=%08x cause=%08x\n",
			readl(info + 28), readl(info + 36), readl(info + 40),
			readl(info + 44), readl(info + 48));
}
