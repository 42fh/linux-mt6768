/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6293 CCCI_PCM: vendor port_cfg.c / port_proxy.c. Speech message
 * layout inferred from the Rephone audio HAL, not a generic CCCI port.
 * The existing MD1 worker is the sole queue and sequence owner.
 */
#include "speech_gen93.h"
#define SPH_ON 0x2f20U
#define SPH_OFF 0x2f21U
#define SPH_WAIT_NS 500000000ULL
#define SPH_LEASE_NS 3000000000ULL

enum md1_sph_phase {
	SPH_IDLE, SPH_QUEUE_ON, SPH_WAIT_ON, SPH_ACKED,
	SPH_QUEUE_OFF, SPH_WAIT_OFF, SPH_FAULT
};

enum md1_sph_route { SPH_RECEIVER, SPH_SPEAKER, SPH_BT };

struct md1_speech {
	enum md1_sph_phase phase;
	u64 deadline;
	u64 lease;
	u32 rx, tx, timeouts, last_ack, param, value;
	bool online, loaded, speaker_loaded, bt_loaded;
	enum md1_sph_route route;
	void __iomem *memory;
	u32 index, codecs, errors;
	u64 codec_deadline;
	u8 params[SPH_PARAMS], handsfree[SPH_PARAMS], bluetooth[SPH_PARAMS];
};

static void md1_sph_stop(struct md1_speech *s, u64 now)
{
	if (s->phase == SPH_QUEUE_ON)
		s->phase = SPH_IDLE;
	else if (s->phase == SPH_WAIT_ON || s->phase == SPH_ACKED) {
		s->phase = SPH_QUEUE_OFF;
		s->deadline = now + SPH_WAIT_NS;
	}
}

static int md1_sph_request(struct md1_speech *s, u64 now, bool on)
{
	if (!s->online)
		return -ENODEV;
	if (!on) {
		md1_sph_stop(s, now);
		return 0;
	}
	if (s->phase == SPH_IDLE) {
		if (!s->loaded || !s->memory || s->errors)
			return -EINVAL;
		s->phase = SPH_QUEUE_ON;
		s->deadline = now + SPH_WAIT_NS;
	} else if (s->phase != SPH_ACKED || now >= s->lease) {
		return -EBUSY;
	}
	s->lease = now + SPH_LEASE_NS;
	return 0;
}

/* Require an acknowledged stop before changing acoustic profiles. */
static int md1_sph_start(struct md1_speech *s, u64 now, enum md1_sph_route route)
{
	if ((route == SPH_SPEAKER && !s->speaker_loaded) ||
	    (route == SPH_BT && !s->bt_loaded) || (unsigned int)route > SPH_BT)
		return -EINVAL;
	if (s->phase != SPH_IDLE && s->route != route)
		return -EBUSY;
	s->route = route;
	return md1_sph_request(s, now, true);
}

static void md1_sph_rx(struct md1_speech *s, const u32 *h, u32 bytes, u64 now)
{
	if (bytes != 16 || h[0] != 0xffffffff || (h[2] & 0xffff) != 4)
		return;
	s->rx++;
	if (h[1] >> 16 == 0xaf90 && s->memory) {
		if (!s->codec_deadline && md1_sph_codec(s->memory, h))
			s->codec_deadline = now + SPH_WAIT_NS;
		else
			s->errors++;
		return;
	}
	if (s->phase == SPH_WAIT_ON && h[1] >> 16 == (SPH_ON | 0x8000))
		s->phase = SPH_ACKED;
	else if ((s->phase == SPH_WAIT_OFF || s->phase == SPH_FAULT) &&
		 h[1] >> 16 == (SPH_OFF | 0x8000))
		s->phase = SPH_IDLE;
	else
		return;
	s->last_ack = h[1] >> 16;
	s->param = h[1] & 0xffff;
	s->value = h[3];
}

static void md1_sph_tick(struct md1_speech *s, u64 now, void __iomem *ap,
			 struct md1_ring *ring, struct md1_sequence *seq)
{
	u8 frame[150] = {};
	bool on;
	u32 bytes, write;
	int ret;

	if (s->codec_deadline) {
		md1_put32(frame, 0xffffffff);
		md1_put32(frame + 4, 0x2f900000);
		md1_put32(frame + 8, 5);
		ret = md1_sequence_tx(seq, frame, 16);
		if (!ret)
			ret = md1_ring_send(ap, ring, 0, frame, 16);
		if (!ret) {
			md1_sequence_tx_commit(seq, frame);
			s->codecs++;
			s->codec_deadline = 0;
		} else if (now >= s->codec_deadline) {
			s->errors++;
			s->codec_deadline = 0;
		}
		return;
	}
	if (s->phase == SPH_ACKED && (now >= s->lease || s->errors))
		md1_sph_stop(s, now);
	if (s->phase == SPH_IDLE || s->phase == SPH_ACKED || s->phase == SPH_FAULT)
		return;
	if (now >= s->deadline) {
		s->timeouts++;
		if (s->phase == SPH_WAIT_ON || s->phase == SPH_QUEUE_ON)
			md1_sph_stop(s, now);
		else
			s->phase = SPH_FAULT;
		return;
	}
	if (s->phase != SPH_QUEUE_ON && s->phase != SPH_QUEUE_OFF)
		return;
	on = s->phase == SPH_QUEUE_ON;
	bytes = on ? sizeof(frame) : 16;
	md1_put32(frame + 8, 5);
	if (on) {
		md1_put32(frame + 4, bytes);
		md1_put32(frame + 12, (SPH_ON << 16) | (bytes - 16));
		md1_put32(frame + 16, 0x0019a2a2);
		frame[20] = 128;
		frame[22 + 4] = 1;
		frame[22 + 5] = 1;
		frame[22 + 6] = SPH_PARAMS & 0xff;
		frame[22 + 7] = SPH_PARAMS >> 8;
		frame[22 + 18] = 2;
		frame[22 + 84] = 1;
	} else {
		md1_put32(frame, 0xffffffff);
		md1_put32(frame + 4, SPH_OFF << 16);
	}
	ret = md1_sequence_tx(seq, frame, bytes);
	if (!ret)
		ret = md1_ring_prepare(ap, ring, 0, bytes, &write);
	if (ret)
		return; /* bounded by the queue deadline, never abort WWAN */

	/* Publish parameters only when SpeechOn can be sent in this pass. */
	if (on) {
		const u8 *profile = s->params;

		if (s->route == SPH_SPEAKER)
			profile = s->handsfree;
		else if (s->route == SPH_BT)
			profile = s->bluetooth;

		if (md1_sph_params(s->memory, profile, &s->index)) {
			s->errors++;
			s->phase = SPH_IDLE;
			return;
		}
		frame[22 + 8] = s->index & 0xff;
		frame[22 + 9] = s->index >> 8;
	}
	md1_ring_publish(ap, ring, 0, frame, bytes, write);
	md1_sequence_tx_commit(seq, frame);
	s->tx++;
	s->phase = on ? SPH_WAIT_ON : SPH_WAIT_OFF;
	s->deadline = now + SPH_WAIT_NS;
}
