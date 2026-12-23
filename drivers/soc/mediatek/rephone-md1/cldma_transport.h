/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Bounded MT6293 AP CLDMA startup adapted from MediaTek (2015)
 * ccci_hif_cldma.c and mt6768/md_sys1_platform.c, with original authorship.
 * Polling diagnostic: IRQs masked, bounded TX on queue zero, no network payload logging.
 */
#ifndef MD1_CLDMA_HOST_TEST
#include <linux/dma-mapping.h>
#endif
#include "cldma_layout.h"
struct md1_cldma {
	struct device *dev;
	void __iomem *ao, *pdn, *infra;
	u8 *desc, *buffers;
	dma_addr_t desc_dma, buffer_dma;
	u32 old_cfg, old_mtu, old_ctrl;
	bool programmed, quiesced;
	unsigned int tx_count, rx_count, delivered, tx_bytes, rx_bytes;
	struct md1_wwan *wwan;
	bool data_open;
	u8 address[4], netif;
};

static int md1_cldma_allocate(struct md1_cldma *d)
{
	unsigned int q;
	int ret;

	ret = dma_set_mask_and_coherent(d->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	d->desc = dma_alloc_coherent(d->dev, MD1_CLDMA_DESC_BYTES, &d->desc_dma, GFP_KERNEL);
	if (!d->desc)
		return -ENOMEM;
	d->buffers = dma_alloc_coherent(
		d->dev, (MD1_CLDMA_RX_COUNT * MD1_CLDMA_RX_BYTES + 4 * 1536),
		&d->buffer_dma, GFP_KERNEL);
	if (!d->buffers)
		return -ENOMEM;
	ret = md1_cldma_rx_layout(d->desc, d->desc_dma, d->buffer_dma);
	if (ret)
		return ret;
	for (q = 0; q < 4; q++) {
		ret = md1_cldma_tx_layout(d->desc + MD1_CLDMA_TX_BASE + q * 64,
					  d->desc_dma + MD1_CLDMA_TX_BASE + q * 64, 4);
		if (ret)
			return ret;
	}
	dev_dbg(d->dev,
		"MD1 CLDMA allocated coherent32: descriptors=%pad buffers=%pad RX=512x3584 TX=4x4 empty\n",
		&d->desc_dma, &d->buffer_dma);
	return 0;
}

static void md1_cldma_free(struct md1_cldma *d)
{
	if (d->programmed && !d->quiesced) {
		dev_emerg(
			d->dev,
			"MD1 CLDMA memory retained: unverified stop; reset required\n");
		return;
	}
	if (d->buffers)
		dma_free_coherent(
			d->dev,
			(MD1_CLDMA_RX_COUNT * MD1_CLDMA_RX_BYTES + 4 * 1536),
			d->buffers, d->buffer_dma);
	if (d->desc)
		dma_free_coherent(d->dev, MD1_CLDMA_DESC_BYTES, d->desc, d->desc_dma);
	d->buffers = NULL;
	d->desc = NULL;
}

static int md1_cldma_mask(struct md1_cldma *d)
{
	writel(0xffffffff, d->pdn + 0x80c); /* TX L2 mask set */
	/* MT6293 AO set/clear alias needs the opposite RW latch cleared first. */
	writel(0, d->ao + 0x804);
	writel(0xffffffff, d->ao + 0x808); /* RX L2 mask set */
	writel(0xffffffff, d->pdn + 0x828);
	writel(0xffffffff, d->pdn + 0x82c);
	writel(0xffffffff, d->pdn + 0x850);
	writel(0xffffffff, d->pdn + 0x854);
	if ((readl(d->ao + 0x800) & 7) != 7 ||
	    (readl(d->pdn + 0x804) & 0xfff) != 0xfff)
		return -EIO;
	return 0;
}

static void md1_cldma_reset_hw(struct md1_cldma *d)
{
	/* Write-one reset controls: never replay unrelated readback bits. */
	writel(BIT(6), d->infra + 0x140);
	readl(d->infra + 0x140);
	writel(BIT(6), d->infra + 0x144);
	readl(d->infra + 0x144);
	writel(BIT(2), d->infra + 0x150);
	readl(d->infra + 0x150);
	writel(BIT(2), d->infra + 0x154);
	readl(d->infra + 0x154);
}

static int md1_cldma_program(struct md1_cldma *d)
{
	unsigned int q;

	if (readl(d->pdn + 0x28) || readl(d->ao + 0x414))
		return -EBUSY;
	d->old_cfg = readl(d->ao + 0x400);
	d->old_mtu = readl(d->ao + 0x418);
	d->old_ctrl = readl(d->infra + 0xc00);
	if (d->old_cfg & 1)
		return -EBUSY;
	md1_cldma_reset_hw(d);
	writel(d->old_ctrl | BIT(1), d->infra + 0xc00);
	d->programmed = true;
	d->quiesced = false;
	if (md1_cldma_mask(d))
		return -EIO;
	/*
	 * The entire coherent allocation and all next pointers are published before
	 * the queue start command. Upper address nibbles are explicitly zero.
	 */
	for (q = 0; q < 4; q++) {
		u32 addr = d->desc_dma + MD1_CLDMA_TX_BASE + q * 64;

		writel(addr, d->pdn + q * 4);
		writel(addr, d->ao + 4 + q * 4);
	}
	writel(0, d->pdn + 0x10);
	writel(0, d->ao + 0x14);
	writel((u32)d->desc_dma, d->ao + 0x404);
	writel(0, d->ao + 0x40c);
	dma_wmb();
	for (q = 0; q < 4; q++) {
		u32 addr = d->desc_dma + MD1_CLDMA_TX_BASE + q * 64;

		if (readl(d->pdn + q * 4) != addr ||
		    readl(d->ao + 4 + q * 4) != addr)
			return -EIO;
	}
	if (readl(d->ao + 0x404) != (u32)d->desc_dma || readl(d->ao + 0x40c) ||
	    readl(d->pdn + 0x10) || readl(d->ao + 0x14))
		return -EIO;
	dev_dbg(d->dev,
		"MD1 CLDMA reset and descriptor pointers verified; queues remain stopped\n");
	return 0;
}

static int md1_cldma_start_rx(struct md1_cldma *d)
{
	unsigned int i;

	writel(MD1_CLDMA_RX_BYTES, d->ao + 0x418);
	writel(readl(d->ao + 0x400) | 1, d->ao + 0x400);
	if (readl(d->ao + 0x418) != MD1_CLDMA_RX_BYTES ||
	    !(readl(d->ao + 0x400) & 1))
		return -EIO;
	dma_wmb();
	writel(1, d->pdn + 0x404);
	readl(d->pdn + 0x404);
	for (i = 0; i < 1000; i++) {
		if ((readl(d->ao + 0x414) & 1) &&
		    !(readl(d->pdn + 0x28) & 15)) {
			dev_dbg(d->dev,
				"MD1 CLDMA RX started: DL=1 UL=0 MTU=3584 IRQs masked\n");
			return 0;
		}
		usleep_range(100, 200);
	}
	return -ETIMEDOUT;
}

static int md1_cldma_stop_rx(struct md1_cldma *d)
{
	unsigned int i, done = 0;
	int mask_ret;

	if (!d->programmed)
		return 0;
	mask_ret = md1_cldma_mask(d);
	writel(15, d->pdn + 0x38);
	readl(d->pdn + 0x38);
	writel(15, d->pdn + 0x40c);
	readl(d->pdn + 0x40c);
	for (i = 0; i < 1000; i++) {
		if (!(readl(d->pdn + 0x28) & 15) && !(readl(d->ao + 0x414) & 1))
			break;
		usleep_range(100, 200);
	}
	if (i == 1000) {
		dev_dbg(d->dev,
			"MD1 CLDMA stop status timeout: UL=%08x DL=%08x; buffers retained pending MD off/reset\n",
			readl(d->pdn + 0x28), readl(d->ao + 0x414));
		return -ETIMEDOUT;
	}
	dma_rmb();
	for (i = 0; i < MD1_CLDMA_RX_COUNT; i++)
		if (!(READ_ONCE(d->desc[i * 16]) & 1))
			done++;
	dev_dbg(d->dev, "MD1 CLDMA stopped: UL=0 DL=0 RX completed=%u\n", done);
	for (i = 0; i < 4; i++) {
		writel(0, d->pdn + i * 4);
		writel(0, d->ao + 4 + i * 4);
	}
	writel(0, d->ao + 0x404);
	writel(0, d->ao + 0x40c);
	writel(d->old_cfg, d->ao + 0x400);
	writel(d->old_mtu, d->ao + 0x418);
	writel(d->old_ctrl, d->infra + 0xc00);
	readl(d->ao + 0x400);
	d->quiesced = true;
	return mask_ret;
}

/*
 * MT6293 vendor stop deliberately skips legacy status waits. If status stays
 * active, keep buffers until MD1 is verified off and the AP engine is reset.
 * This function must only be invoked after md1_stop succeeds.
 */
static int md1_cldma_reset_after_md_off(struct md1_cldma *d)
{
	unsigned int i, attempt;
	u32 ul = 0, dl = 0, enabled = 0, pointers = 0;

	if (!d->programmed || d->quiesced)
		return 0;
	md1_cldma_reset_hw(d);
	/*
	 * Keep buffers pinned until all of the original reset conditions are
	 * satisfied in one sample. Bound the wait and retain fail-closed reset.
	 */
	for (attempt = 0; attempt < 100; attempt++) {
		ul = readl(d->pdn + 0x28);
		dl = readl(d->ao + 0x414);
		enabled = readl(d->ao + 0x400) & 1;
		pointers = readl(d->ao + 0x404) | readl(d->ao + 0x40c);
		for (i = 0; i < 4; i++)
			pointers |= readl(d->pdn + i * 4) |
				    readl(d->ao + 4 + i * 4);
		if (!ul && !dl && !enabled && !pointers)
			break;
		if (!attempt || attempt == 99)
			dev_dbg(d->dev,
				"MD1 CLDMA reset sample=%u UL=%x DL=%x enable=%u pointers_nonzero=%u\n",
				attempt, ul, dl, enabled, !!pointers);
		usleep_range(100, 200);
	}
	if (attempt == 100)
		return -EIO;
	dma_rmb();
	writel(d->old_cfg, d->ao + 0x400);
	writel(d->old_mtu, d->ao + 0x418);
	writel(d->old_ctrl, d->infra + 0xc00);
	d->quiesced = true;
	dev_dbg(d->dev,
		"MD1 CLDMA reset after verified MD off: UL=0 DL=0 enable=0 pointers=0; coherent memory releasable\n");
	return 0;
}
