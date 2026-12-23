/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Fixed MT6768 vendor BUSREC status subranges; live read-only view.
 * No recorder stop/start, no payload trace range700..c1b and no RAM scan.
 */
static int md1_bus_status(struct device *dev)
{
	static const u32 bases[2] = { 0x0d0c6000, 0x0d0c8000 };
	static const unsigned int offsets[5] = { 0, 0x200, 0x300, 0x400, 0x500 };
	static const unsigned int lengths[5] = { 0x104, 0x18, 0x30, 0x18, 0x30 };
	void __iomem *bus;
	unsigned int block, range, i;
	u32 value;

	for (block = 0; block < 2; block++) {
		bus = devm_ioremap(dev, bases[block], 0x1000);
		if (!bus)
			return -ENOMEM;
		for (range = 0; range < 5; range++)
			for (i = 0; i < lengths[range]; i += 4) {
				value = readl(bus + offsets[range] + i);
				dev_dbg(dev,
					"MD1 BUS status block=%u offset=%03x value=%08x; live read-only\n",
					block, offsets[range] + i, value);
			}
	}
	return 0;
}
