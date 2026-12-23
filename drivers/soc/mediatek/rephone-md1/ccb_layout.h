/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2015 MediaTek Inc. CCB sizes from mt6768/ccci_platform.c.
 * Generated with provenance and archived geometry checks in
 * build/md1-ccb-layout-20261206/layout.json.
 */
static const u32 md1_ccb_configs[20][6] = {
	{ 0, 0, 1024, 1024, 32768, 32768 },
	{ 0, 0, 20480, 128, 122880, 128 },
	{ 0, 0, 512, 1024, 36864, 32768 },
	{ 0, 0, 512, 128, 32768, 128 },
	{ 0, 0, 512, 128, 32768, 128 },
	{ 0, 0, 512, 128, 131072, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 128, 128 },
	{ 0, 0, 128, 128, 640, 128 },
	{ 1, 0, 512, 1024, 16384, 16384 },
	{ 2, 0, 66560, 64512, 532480, 516096 },
};

static void md1_ccb_init(void __iomem *shared)
{
	unsigned int i;
	void __iomem *p = shared + 0x18000;

	memset_io(p, 0, 0x1000);
	for (i = 0; i < 20; i++) {
		const u32 *r = md1_ccb_configs[i];

		writel(r[2], p + i * 64 + 20);
		writel(r[4], p + i * 64 + 24);
		writel(0xeeff0011, p + i * 64 + 28);
		writel(r[3], p + i * 64 + 52);
		writel(r[5], p + i * 64 + 56);
		writel(0xeeff0011, p + i * 64 + 60);
	}
}
