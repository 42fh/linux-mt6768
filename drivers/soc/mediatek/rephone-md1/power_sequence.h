/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MD power and PLL sequence adapted from MediaTek's MT6768 vendor sources:
 * Copyright (C) 2015 MediaTek Inc. (md_sys1_platform.c)
 * Copyright (c) 2018 MediaTek Inc. (clk-mt6768-pg.c)
 * Native diagnostic adds fixed-policy/readback gates, bounded polls, cleanup
 * and bounded first release/SRAM capture. Based on K6316Q3GS_20211112 kernel-4.14.
 */
#include "platform_snapshot.h"
#include <linux/arm-smccc.h>
#include <linux/iopoll.h>
#include <linux/regulator/consumer.h>
#include "expected_policy.h"
#include "cldma_transport.h"
#include "runtime_transport.h"
#include "pc_snapshot.h"
#include "exception_snapshot.h"
#include "boot_stage_snapshot.h"
#include "init_state_snapshot.h"
#include "devapc_snapshot.h"

/* Read-only MT6768 CLDMA status offsets; no descriptor/command writes. */
static int md1_cldma_snapshot(struct device *dev, void __iomem *ao,
			      void __iomem *pdn, const char *phase)
{
	u32 ul = readl(pdn + 0x28), dl = readl(ao + 0x414);

	dev_dbg(dev,
		"MD1 CLDMA phase=%s UL=%08x DL=%08x CFG=%08x MTU=%08x TXIRQ=%08x RXIRQ=%08x RXMASK=%08x\n",
		phase, ul, dl, readl(ao + 0x400), readl(ao + 0x418),
		readl(pdn + 0x800), readl(pdn + 0x830), readl(ao + 0x800));
	return ul || dl ? -EBUSY : 0;
}

static int md1_emi_snapshot(struct device *dev, const char *phase)
{
	struct arm_smccc_res res;
	unsigned int i;

	for (i = 0; i < 35; i++) {
		arm_smccc_smc(0xc200050b, 4, 1, i, 0, 0, 0, 0, &res);
		if (res.a0 > 0xffffffffUL)
			return dev_err_probe(dev, -EIO,
					     "EMI status reader unavailable\n");
		dev_dbg(dev, "MD1 EMI phase=%s index=%u value=%08lx\n", phase,
			i, res.a0);
	}
	return 0;
}

#include "pmic_clock.h"
#include "irq_transport.h"
static void md1_set(void __iomem *p, u32 mask)
{
	writel(readl(p) | mask, p);
}

static void md1_clear(void __iomem *p, u32 mask)
{
	writel(readl(p) & ~mask, p);
}

static int md1_poll(void __iomem *p, u32 mask, u32 expected)
{
	u32 value;

	return readl_poll_timeout(p, value, (value & mask) == expected, 10,
				  1000000);
}
#include "stock_power_on.h"
#include "stock_sram_down.h"
static bool md1_off(void __iomem *spm)
{
	return !((readl(spm + 0x180) | readl(spm + 0x184)) & 1) &&
	       readl(spm + 0x320) == 0x12;
}

static int md1_check_policy(struct device *dev, void __iomem *infra)
{
	const u32 maps[] = { 0xb100af, 0xb500b3, 0xb900b7, 0xbd00bb,
			     0x6f006d, 0x790071, 0x7d007b, 0x7b0079 };
	const u32 type[] = { 0, 1, 2, 2 }, group[] = { 0, 0, 0, 1 };
	struct arm_smccc_res res;
	unsigned int r, f;

	for (r = 0; r < 32; r++)
		for (f = 0; f < 4; f++) {
			arm_smccc_smc(0xc200050b, 2, type[f], r, group[f], 0, 0,
				      0, &res);
			/* Preserve either preloader value accepted by BL31. */
			if (r == 8 && f == 2 && res.a0 == 0xb6db6a)
				continue;
			if (res.a0 != expected_policy[r][f])
				return dev_err_probe(
					dev, -EPERM,
					"MPU mismatch region=%u field=%u\n", r,
					f);
		}
	for (r = 0; r < 8; r++)
		if (readl(infra + 0x300 +
			  (r < 4 ? r * 4 : 0x20 + (r - 4) * 4)) != maps[r])
			return dev_err_probe(dev, -EPERM,
					     "MD map mismatch slot=%u\n", r);
	return 0;
}

static int md1_stop(void __iomem *spm, void __iomem *infra)
{
	int ret;
	/* SET acknowledgements are mandatory, unlike the vendor CLEAR checks. */
	writel(BIT(7), infra + 0x2a0);
	ret = md1_poll(infra + 0x228, BIT(7), BIT(7));
	if (ret)
		return ret;
	writel(BIT(3) | BIT(4), infra + 0x2a0);
	ret = md1_poll(infra + 0x228, BIT(3) | BIT(4), BIT(3) | BIT(4));
	if (ret)
		return ret;
	writel(BIT(6), infra + 0x2a8);
	ret = md1_poll(infra + 0x258, BIT(6), BIT(6));
	if (ret)
		return ret;
	md1_set(spm + 0x320, BIT(1) | BIT(4));
	md1_clear(spm + 0x320, BIT(0));
	md1_clear(spm + 0x320, BIT(3));
	md1_clear(spm + 0x320, BIT(2));
	ret = md1_poll(spm + 0x180, 1, 0);
	if (ret)
		return ret;
	return md1_poll(spm + 0x184, 1, 0);
}

static int md1_pll(struct device *dev, void __iomem *pll, void __iomem *sw,
		   void __iomem *mixed)
{
	u32 value;
	int ret;
	/* Archived 4.19 UART handset reports this exact version. */
	ret = readl_poll_timeout(pll, value, value != 0, 1000, 1000000);
	if (ret)
		return ret;
	dev_dbg(dev, "MD1 PLL version=%08x\n", value);
	if (value != 0x20160627)
		return -ENODEV;
	md1_set(mixed, 2);
	udelay(100);
	writel(0x02020e93, pll + 0x04);
	writel(0x801713b1, pll + 0x60);
	writel(0x80171400, pll + 0x58);
	writel(0x80229e00, pll + 0x50);
	writel(0x80204e00, pll + 0x48);
	writel(0x80213c00, pll + 0x40);
	ret = md1_poll(pll + 0xc00, BIT(14), 0);
	if (ret)
		return ret;
	md1_clear(pll + 0x64, 0x80);
	writel(0x04c43100, pll + 0x104);
	writel(0x00100010, pll + 0x10);
	ret = md1_poll(pll + 0x10, ~0U, 0x00100010);
	if (ret)
		return ret;
	/*
	 * The Android 4.19 driver sleeps 20 ms after the final PLL read,
	 * even on the first successful read. Preserve that settle interval.
	 */
	{
		ktime_t settle_start = ktime_get();
		s64 elapsed;

		msleep(20);
		elapsed = ktime_us_delta(ktime_get(), settle_start);
		dev_dbg(dev,
			"MD1 PLL stock settle: elapsed_us=%lld; before CLKSW switch; original firmware\n",
			elapsed);
		if (elapsed < 20000)
			return -ETIMEDOUT;
	}
	ret = md1_poll(sw + 0x84, 0x8000, 0x8000);
	if (ret)
		return ret;
	md1_set(sw + 0x24, 0x3);
	md1_set(sw + 0x24, 0x58103fc);
	md1_set(sw + 0x28, 0x10);
	writel(1, sw + 0x20);
	writel(0xffff, pll + 0x314);
	writel(0xffff, pll + 0x318);
	writel(0x62930000, pll + 0xf00);
	return 0;
}

static int md1_run(struct md1 *md)
{
	struct platform_device *pdev = md->pdev;
	struct regulator *supply = md->supply;
	void __iomem *spm = md->spm, *ap = md->ap;
	int irq0 = md->irq0, irq1 = md->irq1;
	struct device *dev = &pdev->dev;
	struct md1_cldma dma = { .dev = dev };
	void __iomem *md_commands;
	bool md_bclk_changed = false;
	struct md1_pmic_clock pmic = { 0 };
	int dma_stopped = 0;
	struct md1_irq_observation o0 = { .count = ATOMIC_INIT(0), .ap = ap,
					   .md = md };
	struct md1_irq_observation o1 = { .count = ATOMIC_INIT(0), .ap = ap,
					   .md = md };
	void __iomem *infra, *top, *mixed, *pll, *sw, *boot, *rgu, *shared,
		*stats;
	void __iomem *cldma_ao, *cldma_pdn, *dhl, *devapc, *mdccif;
	struct md1_ring rings[8];
	struct md1_rx_event event;
	bool runtime_rx = false;
	u32 old_src, old_top, old_dummy, old_mixed, boot_en, old_con;
	u32 hdr[4], head, tail, pending;
	unsigned int i;
	bool hs1 = false;
	int ret, stopped;
	bool power_touched = false;

	{
		struct resource *r =
			platform_get_resource(pdev, IORESOURCE_MEM, 1);
		if (!r || r->start != 0x1020a000 || resource_size(r) != 0x1000)
			return -EINVAL;
	}
	mdccif = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(mdccif))
		return PTR_ERR(mdccif);
	cldma_ao = devm_platform_ioremap_resource(pdev, 2);
	cldma_pdn = devm_platform_ioremap_resource(pdev, 3);
	if (IS_ERR(cldma_ao))
		return PTR_ERR(cldma_ao);
	if (IS_ERR(cldma_pdn))
		return PTR_ERR(cldma_pdn);
	md_commands = devm_ioremap(dev, 0x1000f000, 0x14);
	if (!md_commands)
		return -ENOMEM;
	infra = devm_ioremap(dev, 0x10001000, 0x1000);
	dma.ao = cldma_ao;
	dma.pdn = cldma_pdn;
	dma.infra = infra;
	top = devm_ioremap(dev, 0x10000000, 0x1000);
	mixed = devm_ioremap(dev, 0x1000c000, 0x1000);
	pll = devm_ioremap(dev, 0x20140000, 0x1000);
	sw = devm_ioremap(dev, 0x20150000, 0x1000);
	boot = devm_ioremap(dev, 0x20000000, 0x1000);
	rgu = devm_ioremap(dev, 0x200f0000, 0x1000);
	shared = devm_ioremap(dev, 0x6c000000, 0x100000);
	stats = devm_ioremap(dev, 0x1020e000, 0x1000);
	if (!infra || !top || !mixed || !pll || !sw || !boot || !rgu ||
	    !shared || !stats)
		return -ENOMEM;
	if (!md1_off(spm))
		return -EBUSY;
	ret = md1_check_policy(dev, infra);
	if (ret)
		return ret;
	dhl = devm_ioremap(dev, 0x78200000, 0x1400000);
	if (!dhl)
		return -ENOMEM;
	memset_io(dhl, 0, 0x1400000);
	/* Finish clearing the log area before checking both ends. */
	wmb();
	if (readl(dhl) || readl(dhl + 0x13ffffc))
		return -EIO;
	dev_dbg(dev,
		"MD1 DHL resource initialized: AP78200000 MD46200000 size1400000; no AP log consumer\n");
	devapc = devm_ioremap(dev, 0x10207000, 0x1000);
	if (!devapc)
		return -ENOMEM;
	{
		struct arm_smccc_res log_result;

		arm_smccc_smc(0xc200050b, 5, 1, 0, 0, 0, 0, 0, &log_result);
		dev_dbg(dev, "MD1 DEVAPC secure logging result=%016lx\n",
			log_result.a0);
		if (log_result.a0)
			return -EIO;
	}
	ret = md1_devapc_snapshot(dev, infra, devapc, "before");
	if (ret)
		return ret;
	ret = md1_devapc_fifo(dev, 0);
	if (ret)
		return ret;
	ret = md1_emi_snapshot(dev, "before");
	if (ret)
		return ret;
	/* Preserve existing always-on voltage; never guess or change PMIC VOSEL. */
	if (regulator_is_enabled(supply) != 1 ||
	    regulator_get_voltage(supply) != 750000)
		return dev_err_probe(dev, -EINVAL,
				     "expected enabled 750mV VMODEM\n");
	if ((readl(spm + 0x394) & 1) != 1 || (readl(spm + 0x398) & 1) ||
	    (readl(infra + 0x228) & 0x98) != 0x98 ||
	    (readl(infra + 0x258) & 0x40) != 0x40)
		return dev_err_probe(dev, -EINVAL,
				     "unexpected isolation baseline\n");
	ret = md1_pmic_clock_get(dev, &pmic);
	if (ret)
		return ret;
	md1_vmodem_readback(dev, pmic.control.map, "entry");
	ret = clk_bulk_prepare_enable(md->count, md->clocks);
	if (ret)
		goto pmic_restore;
	ret = request_irq(irq0, md1_power_irq, 0, "md1-power0", &o0);
	if (ret)
		goto clocks_off;
	ret = request_irq(irq1, md1_power_irq, 0, "md1-power1", &o1);
	if (ret)
		goto irq0_free;
	ret = md1_rings_init(dev, shared, rings);
	if (ret)
		goto irq1_free;
	/* Wait while MD1 remains off; never delay a firmware handshake for CRNG. */
	for (i = 0; i < 500 && !rng_is_initialized(); i++) {
		if (kthread_should_stop())
			goto irq1_free;
		msleep(20);
	}
	if (kthread_should_stop())
		goto irq1_free;
	if (!rng_is_initialized()) {
		ret = -ETIMEDOUT;
		goto irq1_free;
	}
	dev_dbg(dev, "MD1 AP entropy source initialized; seed not logged\n");
	ret = md1_cldma_allocate(&dma);
	if (ret)
		goto irq1_free;
	old_con = readl(ap);
	if (readl(ap + 0x10)) {
		ret = -EBUSY;
		goto irq1_free;
	}
	/* The whole 512-byte CCIF SRAM is protocol memory, cleared with MD1 off. */
	for (i = 0; i < 512; i += 4)
		writel(0, ap + 0x100 + i);
	writel(1, ap); /* vendor arbitration setting */
	md1_platform_snapshot(dev, spm, infra, "before");
	old_src = readl(infra + 0xf0c);
	old_top = readl(top);
	old_dummy = readl(infra + 0x370);
	old_mixed = readl(mixed);
	md1_clear(top, BIT(8) | BIT(9));
	md1_clear(infra + 0x370, BIT(0));
	/*
	 * Keep MD-to-AP protection asserted and allow AP access only.
	 * Fixed EMI isolation is independently verified before domain power.
	 */
	if (readl(spm) != 1) {
		ret = -EINVAL;
		goto stop;
	}
	md_bclk_changed = true;
	writel(0x0b160003, spm);
	dev_dbg(dev, "MD1 SPM candidate config=%08x\n", readl(spm));
	if (readl(spm) != 3) {
		ret = -EIO;
		goto stop;
	}
	power_touched = true;
	ret = md1_stock_sram_down(dev, spm);
	if (ret)
		goto stop;
	ret = md1_stock_power_on(dev, spm);
	if (ret)
		goto stop;
	writel(BIT(3) | BIT(4) | BIT(7), infra + 0x2a4);
	writel((old_src & ~0xffU) | 0x21, infra + 0xf0c);
	boot_en = readl(boot + 0x24);
	dev_dbg(dev, "MD1 powered: status=%08x/%08x control=%08x boot=%08x\n",
		readl(spm + 0x180), readl(spm + 0x184), readl(spm + 0x320),
		boot_en);
	if (boot_en) {
		ret = -EBUSY;
		goto stop;
	}
	ret = md1_pll(dev, pll, sw, mixed);
	if (ret)
		goto stop;
	ret = md1_cldma_snapshot(dev, cldma_ao, cldma_pdn, "before-release");
	if (ret)
		goto stop;
	if (readl(infra + 0xac) & BIT(3)) {
		ret = -EIO;
		goto stop;
	}
	dev_dbg(dev, "MD1 CLDMA BCLK enabled; gate bit3 clear\n");
	ret = md1_cldma_program(&dma);
	if (ret)
		goto stop;
	writel(0x55000030, rgu + 0x100);
	dev_dbg(dev, "MD1 first release: boot=%08x\n", readl(boot + 0x24));
	writel(1, boot + 0x24);
	writel(BIT(7), infra + 0x2a0);
	ret = md1_poll(infra + 0x228, BIT(7), BIT(7));
	if (ret)
		goto stop;
	writel(BIT(6), infra + 0x2ac);
	ret = md1_poll(infra + 0x258, BIT(6), 0);
	if (ret)
		goto stop;
	md1_set(infra + 0x370, BIT(0));
	ret = md1_cldma_start_rx(&dma);
	if (ret)
		goto stop;
	for (i = 0; i < 100; i++) {
		if (kthread_should_stop())
			goto stop;
		if (atomic_read(&o0.count) || atomic_read(&o1.count))
			break;
		msleep(100);
	}
	/*
	 * Either handler may still be about to mask its boot interrupt.
	 * Join both before sampling their channel masks or enabling runtime
	 * delivery. The level remains asserted until the runtime ACK.
	 */
	md1_irq_quiesce(irq0, &o0);
	md1_irq_quiesce(irq1, &o1);
	pending = readl(ap + 0x10);
	for (i = 0; i < 4; i++)
		hdr[i] = readl(ap + 0x100 + 4 * i);
	head = readl(ap + 0x110);
	tail = readl(ap + 0x154);
	dev_dbg(dev,
		"MD1 receive: pending=%08x IRQs=%d/%d channels=%08x/%08x\n",
		pending, atomic_read(&o0.count), atomic_read(&o1.count),
		o0.channels, o1.channels);
	dev_dbg(dev, "MD1 SRAM header=%08x/%08x/%08x/%08x patterns=%08x/%08x\n",
		hdr[0], hdr[1], hdr[2], hdr[3], head, tail);
	hs1 = ((pending | o0.channels | o1.channels) & BIT(15)) &&
	      (atomic_read(&o0.count) || atomic_read(&o1.count)) &&
	      hdr[1] == 0 && (hdr[2] & 0xffff) == 0 && hdr[3] == 0x5555ffff &&
	      head == 0x49434343 && tail == 0x49434343;
	if (hs1) {
		/* Feature nibbles only: no records, filesystem contents or identifiers. */
		for (i = 0; i < 16; i++)
			dev_dbg(dev, "MD1 HS1 feature-word[%u]=%08x\n", i,
				readl(ap + 0x114 + i * 4));
		dev_dbg(dev, "MD1 HS1 received on native mainline CCIF\n");
		md1_rx_event_init(&event);
		md1_irq_runtime_enable(irq0, &o0, &event);
		md1_irq_runtime_enable(irq1, &o1, &event);
		dev_dbg(dev,
			"MD1 runtime IRQ mode enabled; ACK before dispatch\n");
		dev_dbg(dev, "MD1 SPM before HS1 reply config=%08x\n",
			readl(spm));
		ret = md1_runtime_reply(dev, ap, shared, pmic.control.map,
					md_commands);
		if (!ret) {
			/*
			 * The worker handles packets. The hard IRQ only
			 * acknowledges events and wakes the worker.
			 */
			ret = md1_runtime_receive(dev, ap, rings, &event,
						  supply, pmic.control.map,
						  md_commands, spm, md->fs,
						  hdr[2], md->at, &dma);
			md1_wwan_destroy(dma.wwan);
			if (kthread_should_stop())
				goto stop;
			runtime_rx = ret == 0;
			md1_vmodem_readback(dev, pmic.control.map, "endpoint");
			dev_dbg(dev, "MD1 VMODEM endpoint_uv=%d\n",
				regulator_get_voltage(supply));
			md1_platform_snapshot(dev, spm, infra, "after-runtime");
			md1_cldma_snapshot(dev, cldma_ao, cldma_pdn,
					   "after-runtime");
			if (md1_emi_snapshot(dev, "after"))
				dev_err(dev, "MD1 EMI after snapshot failed\n");
			/* Vendor AP-side boot status needs two dummy reads before sampling. */
			readl(stats + 0x300);
			readl(stats + 0x300);
			head = readl(stats + 0x300);
			readl(stats + 0x304);
			readl(stats + 0x304);
			tail = readl(stats + 0x304);
			dev_dbg(dev,
				"MD1 runtime boot-status=%08x/%08x APbusy=%08x pending=%08x\n",
				head, tail, readl(ap + 4), readl(ap + 0x10));
			if (md1_devapc_snapshot(dev, infra, devapc, "after"))
				dev_err(dev,
					"MD1 DEVAPC after clock gate unexpected\n");
			if (md1_devapc_fifo(dev, 1))
				dev_err(dev,
					"MD1 DEVAPC FIFO after extraction failed\n");
			md1_boot_stage_snapshot(dev, mdccif);
			dev_dbg(dev, "MD1 init-state observation result=%d\n",
				md1_init_state_snapshot(dev));
			md1_exception_snapshot(dev, shared);
			dev_dbg(dev, "MD1 PC snapshot result=%d\n",
				md1_pc_snapshot(dev, spm, head, hdr[1]));
			for (i = 0; i < 8; i++)
				dev_dbg(dev,
					"MD1 ring cursors q=%u RX=%u/%u TX=%u/%u\n",
					i, readl(rings[i].base + 8),
					readl(rings[i].base + 12),
					readl(rings[i].base + 20),
					readl(rings[i].base + 24));
		}
	} else {
		dev_dbg(dev, "MD1 HS1 not verified after first release\n");
		ret = -ETIMEDOUT;
	}
stop:
	md1_irq_quiesce(irq0, &o0);
	md1_irq_quiesce(irq1, &o1);
	dma_stopped = md1_cldma_stop_rx(&dma);
	if (power_touched) {
		stopped = md1_stop(spm, infra);
		if (!stopped && dma_stopped)
			dma_stopped = md1_cldma_reset_after_md_off(&dma);
		if (!stopped && !dma_stopped)
			stopped = md1_restore_sram_baseline(dev, spm);
		if (stopped || dma_stopped) {
			/* Keep clocks live until initramfs resets the system. */
			dev_emerg(
				dev,
				"MD1 cleanup FAILED ret=%d dma=%d; reset required\n",
				stopped, dma_stopped);
			free_irq(irq1, &o1);
			free_irq(irq0, &o0);
			/* Keep full clock mode while MD shutdown is unverified; reset follows. */
			put_device(&pmic.pdev->dev);
			return stopped ? stopped : dma_stopped;
		}
	}
	if (md_bclk_changed) {
		writel(0x0b160001, spm);
		dev_dbg(dev, "MD1 SPM restored config=%08x\n", readl(spm));
		if (readl(spm) != 1) {
			dev_emerg(dev,
				  "MD1 cleanup FAILED restoring SPM config\n");
			ret = -EIO;
		}
	}
	writel(old_src, infra + 0xf0c);
	writel(old_top, top);
	writel(old_dummy, infra + 0x370);
	writel(old_mixed, mixed);
	writel(old_con, ap);
irq1_free:
	md1_cldma_free(&dma);
	free_irq(irq1, &o1);
irq0_free:
	free_irq(irq0, &o0);
clocks_off:
	clk_bulk_disable_unprepare(md->count, md->clocks);
pmic_restore: {
	int restored = md1_pmic_clock_put(dev, &pmic);

	if (restored)
		ret = restored;
}
	dev_dbg(dev,
		"MD1 power test ret=%d off=%u IRQs=%d/%d channels=%08x/%08x\n",
		ret, md1_off(spm), atomic_read(&o0.count),
		atomic_read(&o1.count), o0.channels, o1.channels);
	if (!ret && hs1 && runtime_rx && md1_off(spm))
		dev_dbg(dev,
			"MD1 RPC probe passed; powered back off; filesystem RX verified\n");
	return ret;
}
