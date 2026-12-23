/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Fixed typed initialization metadata from pinned UART handset firmware. Physical
 * offsets follow its qualified bank0 remap; data alias is validated against
 * a known STACKEND producer before reading typed fields. No writes/scans.
 * AP reads may see MD write-back cache history, not the current CPU value.
 */
static int md1_init_state_snapshot(struct device *dev)
{
	void __iomem *boot, *stack, *task, *ready, *ccci, *table, *progress;
	u32 done, fn, id, a, b, count, pointer, stages[4], phases[4];
	unsigned int i;
	u8 flag, phase;

	boot = devm_ioremap(dev, 0xb09b2000, 0x1000);
	if (!boot)
		return -ENOMEM;
	done = readl(boot + 0xdcc);
	fn = readl(boot + 0xde0);
	if (done != 0x444f4e45 || fn != 0x90b86320) {
		dev_dbg(dev,
			"MD1 init-state skipped: boot sentinel match=%u/%u\n",
			done == 0x444f4e45, fn == 0x90b86320);
		return -EPROTO;
	}
	stack = devm_ioremap(dev, 0xb09ff000, 0x1000);
	if (!stack)
		return -ENOMEM;
	a = readl(stack + 0xc20);
	b = readl(stack + 0xc24);
	if (a != 0x43415453 || b != 0x444e454b) {
		dev_dbg(dev,
			"MD1 init-state skipped: STACKEND sentinel absent\n");
		return -EPROTO;
	}
	task = devm_ioremap(dev, 0xb09d3000, 0x1000);
	ready = devm_ioremap(dev, 0xb18c3000, 0x1000);
	if (!task || !ready)
		return -ENOMEM;
	id = readl(task + 0x168);
	flag = readb(ready + 0xcd8);
	ccci = devm_ioremap(dev, 0xb0bc2000, 0x1000);
	table = devm_ioremap(dev, 0xb0bdc000, 0x1000);
	if (!ccci || !table)
		return -ENOMEM;
	phase = readb(ccci + 0x500);
	count = readl(table + 0x5b8);
	pointer = readl(table + 0x5bc);
	if (id > 255 || flag > 1 || phase > 9 || count > 255) {
		dev_dbg(dev,
			"MD1 init-state skipped: typed fields outside evidenced range\n");
		return -ERANGE;
	}
	progress = devm_ioremap(dev, 0xb19c9000, 0x1000);
	if (!progress)
		return -ENOMEM;
	for (i = 0; i < 4; i++) {
		stages[i] = readl(progress + 0xd80 + 16 * i);
		phases[i] = readl(progress + 0xd88 + 16 * i);
		if (stages[i] > 767 || phases[i] > 255) {
			dev_dbg(dev,
				"MD1 driver-progress skipped: typed fields outside evidenced range\n");
			return -ERANGE;
		}
	}
	for (i = 0; i < 4; i++)
		dev_dbg(dev,
			"MD1 driver-progress DDR: hwtid_slot=%u boot_stage=%u driver_phase=%u; cache freshness unproven\n",
			i, stages[i], phases[i]);
	dev_dbg(dev,
		"MD1 init-state DDR: sentinels verified init_id=%u tasks_ready=%u; cache freshness unproven\n",
		id, flag);
	dev_dbg(dev,
		"MD1 init-phase DDR: ccci_phase=%u task_count=%u table_in_md=%u; cache freshness unproven\n",
		phase, count,
		((pointer >= 0x60000000 && pointer < 0x67e00000) ||
		 (pointer && pointer < 0x07e00000)));
	return 0;
}
