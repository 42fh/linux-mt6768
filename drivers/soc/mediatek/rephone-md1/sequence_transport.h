/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Per-channel CCIF sequencing adapted from MediaTek ccci_hif_internal.h.
 * Copyright (C) MediaTek Inc. Bounded boot diagnostic, before HS2 only.
 * Sequence support bit0 only; status-poll support bit1 is not advertised.
 */
#define MD1_SEQUENCE_CHANNELS 256
struct md1_sequence {
	u32 rx_next[MD1_SEQUENCE_CHANNELS], tx_next[MD1_SEQUENCE_CHANNELS];
};

static int md1_sequence_rx(struct md1_sequence *s, u32 header)
{
	u32 channel = header & 0xffff, seq = (header >> 16) & 0x7fff;

	if (channel >= MD1_SEQUENCE_CHANNELS)
		return -EINVAL;
	if ((header & 0x80000000) && seq != s->rx_next[channel])
		return -EILSEQ;
	s->rx_next[channel] = (seq + 1) & 0x7fff;
	return 0;
}

static int md1_sequence_tx(struct md1_sequence *s, u8 *packet, u32 bytes)
{
	u32 ch;

	if (bytes < 16)
		return -EINVAL;
	ch = md1_u32(packet + 8) & 0xffff;
	if (ch >= MD1_SEQUENCE_CHANNELS)
		return -EINVAL;
	/* During BOOT_WAITING_FOR_HS2 RPC and FS carry the assert bit. */
	md1_put32(packet + 8, ch | ((s->tx_next[ch] | 0x8000) << 16));
	return 0;
}

static void md1_sequence_tx_commit(struct md1_sequence *s, const u8 *packet)
{
	u32 ch = md1_u32(packet + 8) & 0xffff;

	s->tx_next[ch] = (s->tx_next[ch] + 1) & 0x7fff;
}
