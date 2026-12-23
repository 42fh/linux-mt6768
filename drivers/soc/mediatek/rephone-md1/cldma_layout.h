/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6293 GPD layout adapted from MediaTek ccci_hif_cldma.h (2015).
 * Copyright (C) MediaTek Inc. Explicit little-endian bytes avoid bitfields.
 * Conservative 32-bit DMA addresses; no hardware commands in this codec.
 */
#define MD1_CLDMA_GPD_SIZE 16
/* MT6293 normal DL ring from MediaTek ccci_hif_cldma.c. Keep the
 * four bounded uplink rings separate from the entire receive chain.
 */
#define MD1_CLDMA_RX_COUNT 512
#define MD1_CLDMA_TX_BASE (MD1_CLDMA_RX_COUNT * MD1_CLDMA_GPD_SIZE)
#define MD1_CLDMA_DESC_BYTES (MD1_CLDMA_TX_BASE + 4 * 4 * MD1_CLDMA_GPD_SIZE)
#define MD1_CLDMA_RX_BYTES 3584
static void md1_cldma_le32(u8 *p, u32 v)
{
	unsigned int i;

	for (i = 0; i < 4; i++)
		p[i] = v >> (8 * i);
}

static int md1_cldma_rx_layout(u8 *descs, u64 desc_dma, u64 buffer_dma)
{
	unsigned int i;

	if ((desc_dma & 15) || (buffer_dma & 63))
		return -EINVAL;
	if (desc_dma > 0xffffffffULL - (MD1_CLDMA_RX_COUNT * 16 - 1) ||
	    buffer_dma > 0xffffffffULL -
				 (MD1_CLDMA_RX_COUNT * MD1_CLDMA_RX_BYTES - 1))
		return -EOVERFLOW;
	memset(descs, 0, MD1_CLDMA_RX_COUNT * 16);
	for (i = 0; i < MD1_CLDMA_RX_COUNT; i++) {
		u8 *p = descs + i * 16;

		p[0] = 0x81; /* IOC|HWO; publish only after dma_wmb in hardware driver. */
		p[2] = MD1_CLDMA_RX_BYTES & 255;
		p[3] = MD1_CLDMA_RX_BYTES >> 8;
		md1_cldma_le32(p + 4,
			       desc_dma + ((i + 1) % MD1_CLDMA_RX_COUNT) * 16);
		md1_cldma_le32(p + 8, buffer_dma + i * MD1_CLDMA_RX_BYTES);
	}
	return 0;
}

static int md1_cldma_tx_layout(u8 *descs, u64 desc_dma, unsigned int count)
{
	unsigned int i;

	if (count < 2 || count > 256 || (desc_dma & 15))
		return -EINVAL;
	if (desc_dma > 0xffffffffULL - (count * 16 - 1))
		return -EOVERFLOW;
	memset(descs, 0, count * 16);
	for (i = 0; i < count; i++) {
		u8 *p = descs + i * 16;

		p[0] = 0x80; /* IOC, no HWO, no buffer owned by hardware. */
		md1_cldma_le32(p + 4, desc_dma + ((i + 1) % count) * 16);
	}
	return 0;
}
