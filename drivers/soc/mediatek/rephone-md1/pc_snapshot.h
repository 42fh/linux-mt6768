/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Bounded live PCMon reads adapted from MediaTek2015 MT6768
 * md_sys1_platform.c/modem_reg_base.h and mtk_spm_utils.c.
 * Does not write PCMon controls, halt cores, scan RAM or change EMI policy.
 */
#include "bus_status.h"
static bool md1_pc_boot_allowed(u32 state, u32 sram_length)
{
	if (!state && !sram_length)
		return false;
	return state == 0x54430007 || !state ||
	       (state >= 0x53310000 && state <= 0x533100ff);
}

static int md1_pc_snapshot(struct device *dev, void __iomem *spm, u32 state,
			   u32 sram_length)
{
	void __iomem *pc;
	u32 old, value, after, before[8], last[8], extra[48], *words;
	unsigned int i, group, changed_history = 0, changed_extra = 0,
			   changed_control = 0, per_history[2] = { 0 },
			   per_extra[2] = { 0 };
	u32 later_extra[48], later_control[8];
	int ret;

	if (!md1_pc_boot_allowed(state, sram_length))
		return -EPERM;
	words = devm_kmalloc(dev, 1024 * sizeof(u32), GFP_KERNEL);
	if (!words)
		return -ENOMEM;
	old = readl(spm + 0x430);
	writel(old | 1, spm + 0x430);
	ret = readl_poll_timeout(spm + 0x430, value, value & BIT(4), 100,
				 20000);
	if (ret) {
		dev_dbg(dev,
			"MD1 PC snapshot skipped: source clock ACK timeout req=%08x\n",
			value);
		goto restore;
	}
	pc = devm_ioremap(dev, 0x0d0d9000, 0x1000);
	if (!pc) {
		ret = -ENOMEM;
		goto restore;
	}
	/*
	 * Source-backed debug CLKSW alias, under the existing source-clock ACK.
	 * MediaTek MT6768 md_sys1_platform.h documents these offsets/ready bits;
	 * md_sys1_platform.c PLL dump reads this range at MD_CLKSW_BASE0d0d6000.
	 * No writes to clock muxes, gates or the debug window.
	 */
	{
		static const u32 offsets[] = { 0x24, 0x28, 0x30, 0x34,
					       0x40, 0x48, 0x84 };
		void __iomem *clock = devm_ioremap(dev, 0x0d0d6000, 0x1000);

		if (!clock) {
			ret = -ENOMEM;
			goto restore;
		}
		for (i = 0; i < ARRAY_SIZE(offsets); i++)
			dev_dbg(dev,
				"MD1 CLKSW status offset=%03x value=%08x; live read-only\n",
				offsets[i], readl(clock + offsets[i]));
	}
	ret = md1_bus_status(dev);
	if (ret)
		goto restore;
	/* PC monitor continues running: before/after controls expose a moving view. */
	for (i = 0; i < 8; i++)
		before[i] = readl(pc + 0x800 + i * 4);
	for (i = 0; i < 256; i++) {
		words[i] = readl(pc + i * 4);
		words[256 + i] = readl(pc + 0x400 + i * 4);
	}
	for (i = 0; i < 24; i++) {
		extra[i] = readl(pc + 0x900 + i * 4);
		extra[24 + i] = readl(pc + 0xa00 + i * 4);
	}
	for (i = 0; i < 8; i++)
		last[i] = readl(pc + 0x800 + i * 4);
	/* Compare the same qualified registers after a bounded process-context delay. */
	msleep(100);
	for (i = 0; i < 256; i++) {
		words[512 + i] = readl(pc + i * 4);
		words[768 + i] = readl(pc + 0x400 + i * 4);
		per_history[0] += words[i] != words[512 + i];
		per_history[1] += words[256 + i] != words[768 + i];
	}
	for (i = 0; i < 24; i++) {
		later_extra[i] = readl(pc + 0x900 + i * 4);
		later_extra[24 + i] = readl(pc + 0xa00 + i * 4);
	}
	for (i = 0; i < 48; i++)
		per_extra[i / 24] += extra[i] != later_extra[i];
	changed_history = per_history[0] + per_history[1];
	changed_extra = per_extra[0] + per_extra[1];
	for (i = 0; i < 8; i++) {
		later_control[i] = readl(pc + 0x800 + i * 4);
		changed_control += last[i] != later_control[i];
	}
	dev_dbg(dev,
		"MD1 PC temporal: delay_ms=100 history_changed=%u/512 extra_changed=%u/48 control_changed=%u/8; no PCMon writes\n",
		changed_history, changed_extra, changed_control);
	dev_dbg(dev,
		"MD1 PC snapshot BEGIN live monitor; state=%08x source=%08x\n",
		state, value);
	for (i = 0; i < 8; i++)
		dev_dbg(dev, "MD1 PC control index=%u before=%08x after=%08x\n",
			i, before[i], last[i]);
	for (group = 0; group < 64; group++) {
		u32 *r = words + group * 8;

		dev_dbg(dev,
			"MD1 PC core=%u index=%u words=%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x\n",
			group / 32, (group % 32) * 8, r[0], r[1], r[2], r[3],
			r[4], r[5], r[6], r[7]);
	}
	for (group = 0; group < 6; group++) {
		u32 *r = extra + group * 8;

		dev_dbg(dev,
			"MD1 PC extra core=%u index=%u words=%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x\n",
			group / 3, (group % 3) * 8, r[0], r[1], r[2], r[3],
			r[4], r[5], r[6], r[7]);
	}
	for (i = 0; i < 2; i++)
		dev_dbg(dev,
			"MD1 PC temporal block=%u history_changed=%u/256 extra_changed=%u/24\n",
			i, per_history[i], per_extra[i]);
	for (group = 0; group < 64; group++) {
		u32 *r = words + 512 + group * 8;

		dev_dbg(dev,
			"MD1 PC later core=%u index=%u words=%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x\n",
			group / 32, (group % 32) * 8, r[0], r[1], r[2], r[3],
			r[4], r[5], r[6], r[7]);
	}
	for (group = 0; group < 6; group++) {
		u32 *r = later_extra + group * 8;

		dev_dbg(dev,
			"MD1 PC later-extra core=%u index=%u words=%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x\n",
			group / 3, (group % 3) * 8, r[0], r[1], r[2], r[3],
			r[4], r[5], r[6], r[7]);
	}
	dev_dbg(dev, "MD1 PC snapshot END; no PCMon writes\n");
	ret = 0;
restore:
	after = readl(spm + 0x430);
	writel((after & ~1U) | (old & 1), spm + 0x430);
	after = readl(spm + 0x430);
	if ((after & 1) != (old & 1)) {
		dev_err(dev, "MD1 PC clock restore FAILED\n");
		return -EIO;
	}
	dev_dbg(dev,
		"MD1 PC clock request restored: before=%08x after=%08x ret=%d\n",
		old, after, ret);
	return ret;
}
