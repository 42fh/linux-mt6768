/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MD6293 geometry adapted from MediaTek ccci_modem.c
 * (md1_6293_noncacheable_fat). Gen93 layout from the Rephone audio HAL.
 */
#define MD1_AUDIO_OFFSET 0x1b000
#define MD1_AUDIO_SIZE 0xd000
#define MD1_AUDIO_FEATURE 26

/* Called with MD1 off. Keep the two reserved bytes at 0x78 untouched. */
static int md1_audio_init(void __iomem *shared)
{
	void __iomem *p = shared + MD1_AUDIO_OFFSET;
	const u32 regions[][2] = {
		{ 0x80, 0x3000 }, { 0x3080, 0x2000 }, { 0x5080, 0x7f60 }
	};
	unsigned int i;

	static_assert(MD1_AUDIO_OFFSET + MD1_AUDIO_SIZE == 0x28000);
	memset_io(p, 0x0a, 32);
	memset_io(p + MD1_AUDIO_SIZE - 32, 0x0a, 32);
	memset_io(p + 0x20, 0, 0x78 - 0x20);
	memset_io(p + 0x7a, 0, MD1_AUDIO_SIZE - 32 - 0x7a);
	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		writel(regions[i][0], p + 0x28 + 16 * i);
		writel(regions[i][1], p + 0x2c + 16 * i);
	}
	writel(0x7c, p + 0x7c);
	/* Publish the Gen93 layout before setting the ready bit. */
	wmb();
	writel(1, p + 0x20);
	if (readl(p + 0x20) != 1 || readl(p + 0x7c) != 0x7c ||
	    readl(p) != 0x0a0a0a0a ||
	    readl(p + MD1_AUDIO_SIZE - 4) != 0x0a0a0a0a)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(regions); i++)
		if (readl(p + 0x28 + 16 * i) != regions[i][0] ||
		    readl(p + 0x2c + 16 * i) != regions[i][1] ||
		    readl(p + 0x30 + 16 * i) || readl(p + 0x34 + 16 * i))
			return -EIO;
	return 0;
}
