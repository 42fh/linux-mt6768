/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6293 queue 0. Layout and start/resume semantics adapted from MediaTek
 * (2015) eccci/hif/ccci_hif_cldma.{c,h}, mt6768/cldma_reg.h and
 * mtk_ccci_common.h. Raw IPv4 in TGPD with negotiated netif, four-byte LHIF on RX.
 * Filter by the active IPv4 address. Retain all DMA buffers through verified stop.
 */
#include "wwan_transport.h"

static bool probe_ip_allowed(const u8 *p, unsigned int len, bool tx,
			     const u8 *address)
{
	/*
	 * The negotiated bearer owns a single IPv4 address. Match it in both
	 * directions and reject invalid lengths before transferring ownership.
	 */
	return len >= 20 && len <= 1500 && (p[0] >> 4) == 4 &&
	       (p[0] & 15) >= 5 && (p[0] & 15) * 4U <= len &&
	       p[2] * 256U + p[3] == len &&
	       !memcmp(p + (tx ? 12 : 16), address, 4);
}

static int probe_ip_tx(struct md1_cldma *d, const u8 *p, unsigned int len)
{
	unsigned int slot = d->tx_count % 4;
	unsigned int off = MD1_CLDMA_RX_COUNT * MD1_CLDMA_RX_BYTES + slot * 1536;
	u8 *g = d->desc + MD1_CLDMA_TX_BASE + slot * 16;

	if (!d->data_open || !probe_ip_allowed(p, len, true, d->address))
		return -EPERM;
	if (READ_ONCE(g[0]) & 1)
		return -EBUSY;
	dma_rmb();
	for (unsigned int j = 0; j < len; j++)
		WRITE_ONCE(d->buffers[off + j], p[j]);
	g[1] = 1;
	g[2] = 0;
	g[3] = d->netif;
	md1_cldma_le32(g + 8, d->buffer_dma + off);
	md1_cldma_le32(g + 12, len);
	dma_wmb();
	WRITE_ONCE(g[0], 0x81);
	dma_wmb();
	if (!(readl(d->pdn + 0x28) & 1)) {
		unsigned int reg = d->tx_count ? 0x34 : 0x30;

		writel(1, d->pdn + reg);
		readl(d->pdn + reg);
	}
	d->tx_count++;
	d->tx_bytes += len;

	return 0;
}

static int probe_ip_rx(struct md1_cldma *d, struct socket *port)
{
	unsigned int i;
	/* MT6293 ccci_hif_cldma.c TX empty and RX done handlers, polled. */
	u32 done = readl(d->pdn + 0x800) & 0x11;

	if (done) {
		writel(done, d->pdn + 0x800);
		if ((done & 0x10) && !(readl(d->pdn + 0x28) & 1))
			writel(readl(d->pdn + 0x860), d->pdn + 0x860);
	}
	for (i = 0; i < MD1_CLDMA_RX_COUNT; i++) {
		unsigned int slot = d->rx_count % MD1_CLDMA_RX_COUNT;
		u8 *g = d->desc + slot * 16,
		   *b = d->buffers + slot * MD1_CLDMA_RX_BYTES;
		unsigned int len;

		if (READ_ONCE(g[0]) & 1)
			break;
		dma_rmb();
		len = g[12] + 256 * g[13];
		if (len < 4 || len > MD1_CLDMA_RX_BYTES)
			return -EPROTO;
		if (d->data_open && (b[3] & 31) == d->netif &&
		    probe_ip_allowed(b + 4, len - 4, false, d->address)) {
			if (d->wwan) {
				md1_net_rx(d->wwan, b + 4, len - 4);
				goto delivered;
			}
			struct kvec data = { .iov_base = b + 4,
					     .iov_len = len - 4 };
			struct msghdr msg = { .msg_flags = MSG_NOSIGNAL |
							   MSG_DONTWAIT };
			int ret = kernel_sendmsg(port, &msg, &data, 1, len - 4);

			if (ret == -EAGAIN)
				break;
			if (ret != len - 4)
				return ret < 0 ? ret : -EIO;
delivered:
			d->delivered++;
			d->rx_bytes += len - 4;
		} else if (d->rx_count < 128)
			dev_dbg(d->dev,
				"MD1 IP ignored netif=%u ver=%u bytes=%u\n",
				b[3] & 31, b[4] >> 4, len - 4);
		g[12] = g[13] = 0;
		dma_wmb();
		WRITE_ONCE(g[0], 0x81);
		d->rx_count++;
	}
	/* MediaTek MT6293 ccci_hif_cldma.c checks for an inactive DL
	 * queue even after an empty pass. The hardware can exhaust the
	 * ring just as the last descriptor is being given back.
	 */
	dma_wmb();
	if (!(readl(d->ao + 0x414) & 1)) {
		writel(1, d->pdn + 0x408);
		readl(d->pdn + 0x408);
		dev_info_once(d->dev, "MD1 CLDMA DL queue resumed\n");
	}
	/* On 6293 the raw queue-empty bit is eight positions above DONE.
	 * Acknowledge only observed queue-zero events, with IRQs masked.
	 */
	done = readl(d->pdn + 0x830) & (BIT(8) | BIT(0));
	if (done & BIT(8))
		writel(BIT(8), d->pdn + 0x830);
	if (done & BIT(0))
		writel(BIT(0), d->pdn + 0x830);
	if (done || i)
		writel(readl(d->pdn + 0x860), d->pdn + 0x860);
	return 0;
}
