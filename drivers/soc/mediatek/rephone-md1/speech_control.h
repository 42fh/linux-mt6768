/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6293 CCCI_PCM control mailbox. Owned by the runtime CCIF thread. */
static bool md1_speech_alive(unsigned int queue, const u32 *header, u32 bytes)
{
	return !queue && bytes == 16 && header[0] == 0xffffffff &&
	       (header[2] & 0xffff) == 4 && (header[1] >> 16) == 0xafa0;
}

static int md1_speech_reply(void __iomem *ap, struct md1_ring *ring,
			    struct md1_sequence *seq)
{
	u8 frame[16] = {};
	int ret;

	md1_put32(frame, 0xffffffff);
	md1_put32(frame + 4, 0x2fa00000);
	md1_put32(frame + 8, 5);
	ret = md1_sequence_tx(seq, frame, sizeof(frame));
	if (!ret)
		ret = md1_ring_send(ap, ring, 0, frame, sizeof(frame));
	if (!ret)
		md1_sequence_tx_commit(seq, frame);
	return ret;
}
