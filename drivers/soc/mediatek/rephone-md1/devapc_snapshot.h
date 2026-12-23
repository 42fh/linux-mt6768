/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6768 fixed DEVAPC PD status reads: vendor2019 devapc-mt6768.h,
 * matching stock DT PD10207000. No mask/clear/shift/control writes.
 */
static int md1_devapc_snapshot(struct device *dev, void __iomem *infra,
			       void __iomem *pd, const char *phase)
{
	unsigned int i;
	u32 gate = readl(infra + 0x94);

	if (gate & BIT(20))
		return -EAGAIN;
	for (i = 0; i < 9; i++)
		dev_dbg(dev, "MD1 DEVAPC phase=%s status=%u value=%08x\n",
			phase, i, readl(pd + 0x400 + 4 * i));
	dev_dbg(dev,
		"MD1 DEVAPC phase=%s dbg0=%08x dbg1=%08x control=%08x shift=%08x\n",
		phase, readl(pd + 0x900), readl(pd + 0x904), readl(pd + 0xf00),
		readl(pd + 0xf10));
	return 0;
}

/* Secure operation6 consumes fixed fault-FIFO entries after logging them. */
static int md1_devapc_fifo(struct device *dev, u32 phase)
{
	struct arm_smccc_res res;

	arm_smccc_smc(0xc200050b, 6, 1, phase, 0, 0, 0, 0, &res);
	dev_dbg(dev, "MD1 DEVAPC FIFO extraction phase=%u result=%016lx\n",
		phase, res.a0);
	return res.a0 ? -EIO : 0;
}
