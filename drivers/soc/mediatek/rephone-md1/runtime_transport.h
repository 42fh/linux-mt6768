/* SPDX-License-Identifier: GPL-2.0-only
 * CCIF framing/layout adapted from MediaTek ccci_ringbuf.c (2016),
 * ccci_hif_ccif.c and ccci_modem.c; Copyright (C) MediaTek Inc.
 * Diagnostic: fixed reserved ranges, bounded reads, no payload logging.
 */
#ifndef MD1_TRANSPORT_HOST_TEST
#include <linux/random.h>
#include <linux/timekeeping.h>
#endif
#include "ccb_layout.h"
#include "speech_memory.h"
struct md1_ring {
	void __iomem *base;
	u32 rx, tx;
};

static const u32 md1_rx_sizes[8] = { 81920, 81920, 40960, 81920,
				     20480, 20480, 65536, 0 };
static const u32 md1_tx_sizes[8] = { 131072, 40960, 8192,  40960,
				     20480,  20480, 65536, 0 };

static int md1_ring_set(void __iomem *shared, u32 offset, u32 limit,
			const u32 *rx, const u32 *tx, struct md1_ring *rings)
{
	unsigned int i;
	u32 size, used = 0;

	for (i = 0; i < 8; i++) {
		size = 40 + rx[i] + tx[i];
		if (used > limit || size > limit - used)
			return -EOVERFLOW;
		memset_io(shared + offset + used, 0, size);
		writel(0xee0000ee, shared + offset + used);
		writel(0xee0000ee, shared + offset + used + 4);
		writel(rx[i], shared + offset + used + 16);
		writel(tx[i], shared + offset + used + 28);
		writel(0xff0000ff, shared + offset + used + size - 8);
		writel(0xff0000ff, shared + offset + used + size - 4);
		if (rings)
			rings[i] = (struct md1_ring){ shared + offset + used,
						      rx[i], tx[i] };
		used += size;
	}
	return 0;
}

static int md1_rings_init(struct device *dev, void __iomem *shared,
			  struct md1_ring *rings)
{
	const u32 exp[8] = { 12288, 32768, 8192, 0, 0, 0, 8192, 0 };
	int ret;

	ret = md1_audio_init(shared);
	if (ret)
		return ret;
	md1_ccb_init(shared);
	dev_dbg(dev,
		"MD1 CCB control initialized: 20 configs, offsets0/18/19, data bytes=178000\n");
	ret = md1_ring_set(shared, 0x28000, 0xb4400, md1_rx_sizes, md1_tx_sizes,
			   rings);
	if (ret)
		return ret;
	ret = md1_ring_set(shared, 0xdc400, 0x1e400, exp, exp, NULL);
	if (!ret)
		dev_dbg(dev,
			"MD1 eight normal/exception rings initialized within reserved smem\n");
	return ret;
}

static void md1_runtime_feature(void __iomem *where, u32 *offset, u8 id,
				u8 state, const u32 *data, u32 words)
{
	u32 i;

	writel(id | ((u32)state << 8), where + *offset);
	writel(words * 4, where + *offset + 4);
	for (i = 0; i < words; i++)
		writel(data[i], where + *offset + 8 + i * 4);
	*offset += 8 + words * 4;
}
#include <linux/regmap.h>
#include <linux/mfd/mt6358/registers.h>

static void md1_vmodem_readback(struct device *dev, struct regmap *map,
				const char *phase)
{
	unsigned int request, applied, status;
	int ret = regmap_read(map, MT6358_BUCK_VMODEM_ELR0, &request);

	if (!ret)
		ret = regmap_read(map, MT6358_BUCK_VMODEM_DBG0, &applied);
	if (!ret)
		ret = regmap_read(map, MT6358_BUCK_VMODEM_DBG1, &status);
	if (ret)
		dev_err(dev, "MD1 VMODEM %s read error=%d\n", phase, ret);
	else
		dev_dbg(dev, "MD1 VMODEM %s ELR0=%04x DBG0=%04x DBG1=%04x\n",
			phase, request, applied, status);
}

static void md1_voltage_commands(struct device *dev, void __iomem *base,
				 const char *phase)
{
	u32 words[5];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(words); i++)
		words[i] = readl(base + 4 * i);
	dev_dbg(dev, "MD1 DVFS %s cmd16..20=%08x/%08x/%08x/%08x/%08x\n", phase,
		words[0], words[1], words[2], words[3], words[4]);
}

static int md1_runtime_reply(struct device *dev, void __iomem *ap,
			     void __iomem *shared, struct regmap *map,
			     void __iomem *md_commands)
{
	void __iomem *rt = shared + 0xe800, *up = ap + 0x1f0,
		     *query = ap + 0x200;
	const u32 sequence_flags[4] = {
		1, 0, 0, 0
	}; /* sequence only, no status polling */
	const u32 boot_policy[4] = {
		0, 0, 0, 0
	}; /* AP default policy0, no RAT override */
	const u32 boot[4] = {
		0, 0, 0, 0
	}; /* normal boot, idle logging, RX control channel0 */
	const u32 exception[2] = { 0x40000000, 0x10000 };
	const u32 audio[2] = { 0x40000000 + MD1_AUDIO_OFFSET, MD1_AUDIO_SIZE };
	const u32 normal[2] = { 0x40028000, 0xb0140 },
		  exp[2] = { 0x400dc400, 0x1e400 };
	const u32 dhl[2] = { 0x46200000, 0x1400000 }, mtee_disabled[1] = { 0 };
	const u32 image[2] = { 0xae000000, 0x1307500 };
	const u32 ccb[4] = { 0x40018000, 0x1000, 0x46000000, 0x178000 };
	u32 clib_time[4] = { 0 }, seed[4] = { 0 }, offset = 0, i, state, words;
	const u32 *data;
	u64 seconds = ktime_get_real_seconds();

	clib_time[0] = (u32)seconds;
	clib_time[1] = seconds >> 32; /* AP UTC, no DST */
	/* Refuse any mandatory feature that this diagnostic cannot provide. */
	for (i = 0; i < 64; i++) {
		state = readb(ap + 0x114 + i);
		if (state >> 4)
			return -EPROTONOSUPPORT;
		if ((state & 15) == 2 && i != 0 && i != 1 && i != 2 && i != 7 &&
		    i != 9 && i != 10 && i != 11 && i != 13 && i != 15 &&
		    i != 16 && i != MD1_AUDIO_FEATURE && i != 27 && i != 28 && i != 32)
			return -EOPNOTSUPP;
		if ((state & 15) != 0 && (state & 15) != 2 && (state & 15) != 3)
			return -EPROTONOSUPPORT;
	}
	if (readb(ap + 0x114 + 7) & 15) {
		if (!rng_is_initialized())
			return -EAGAIN;
		get_random_bytes(
			seed,
			sizeof(seed[0])); /* Native AP entropy, never logged. */
	}
	memset_io(rt, 0, 0x800);
	for (i = 0; i < 64; i++) {
		data = NULL;
		words = 0;
		state = readb(ap + 0x114 + i) & 15;
		if (state) {
			state = 1; /* explicitly not supported unless implemented below */
			switch (i) {
			case 0:
				state = 2;
				data = boot;
				words = 4;
				break;
			case 1:
				state = 2;
				data = exception;
				words = 2;
				break;
			case 2:
				state = 2;
				data = normal;
				words = 2;
				break;
			case 7:
				state = 2;
				data = seed;
				words = 4;
				break;
			case 9:
				state = 2;
				data = boot_policy;
				words = 4;
				break;
			case 10:
				state = 2;
				data = sequence_flags;
				words = 4;
				break;
			case 11:
				state = 2;
				data = clib_time;
				words = 4;
				break;
			case 13:
				state = 2;
				data = image;
				words = 2;
				break;
			case 15:
				state = 2;
				data = ccb;
				words = 4;
				break;
			case 16:
				state = 2;
				data = dhl;
				words = 2;
				break;
			case MD1_AUDIO_FEATURE:
				state = 2;
				data = audio;
				words = 2;
#ifndef MD1_TRANSPORT_HOST_TEST
				((struct md1 *)dev_get_drvdata(dev))->audio_feature = true;
#endif
				dev_info(dev, "MD1 Gen93 audio feature 26 selected\n");
				break;
			case 27:
				state = 2;
				break; /* installed multi-MPU policy, v2.1 SRAM format */
			case 28:
				state = 2;
				data = exp;
				words = 2;
				break;
			case 32:
				state = 2;
				data = mtee_disabled;
				words = 1;
				break;
			}
		}
		if (offset + 8 + words * 4 > 0x800)
			return -EOVERFLOW;
		md1_runtime_feature(rt, &offset, i, state, data, words);
	}
	/* up_header follows DL header(16)+MD query(224) in the shared SRAM. */
	memset_io(up, 0, 16 + 156);
	writel(0, up);
	writel(16 + 156, up + 4);
	writel(1, up + 8);
	writel(0x5555ffff, up + 12);
	writel(0x43434349, query);
	writeb(0x10, query + 5); /* feature1.version1 special layout flag */
	writel(2, query + 0x44); /* MULTI_MD_MPU_SUPPORT */
	writel(0x4000e800, query + 0x48);
	writel(0x800, query + 0x4c);
	writel(0x4000f000, query + 0x50);
	writel(0x800, query + 0x54);
	writel(0x40000000, query + 0x58);
	writel(0x900000, query + 0x5c);
	writel(0x46000000, query + 0x60);
	writel(0x1600000, query + 0x64);
	writel(0x43434349, query + 0x98);
	/*
	 * md_cd_smem_sub_region_init places a 160-byte DBM between two
	 * guards at 64 KiB minus 176 bytes. This diagnostic uses the vendor
	 * DISABLE_PBM_FEATURE payload and lacks native power budgeting.
	 */
	writel(0x44444444, shared + 0xff50);
	writel(0x44444444, shared + 0xff54);
	for (i = 0; i < 40; i++)
		writel(0xffffffff, shared + 0xff58 + i * 4);
	writel(0x44444444, shared + 0xfff8);
	writel(0x44444444, shared + 0xfffc);
	dev_dbg(dev,
		"MD1 DBM guards initialized; diagnostic PBM-disabled payload\n");
	/* Order the shared runtime data before notifying the modem. */
	wmb();
	if (readl(ap + 4) & BIT(15))
		return -EBUSY;
	msleep(50);
	md1_vmodem_readback(dev, map, "prepared-before-notify");
	md1_voltage_commands(dev, md_commands, "prepared-before-notify");
	writel(BIT(15), ap + 0x14); /* consumed HS1 SRAM notification */
	writel(BIT(15), ap + 4);
	writel(15, ap + 0x0c);
	md1_vmodem_readback(dev, map, "after-notify");
	usleep_range(5000, 6000);
	md1_vmodem_readback(dev, map, "after-notify-5ms");
	md1_voltage_commands(dev, md_commands, "after-notify-5ms");
	dev_dbg(dev,
		"MD1 runtime reply sent: bytes=%u v2.1; features0/1/2/7/9/10/11/13/15/16/27/28/32, no filesystem service yet\n",
		offset);
	return 0;
}

/* Wrap-safe little-endian word read, including unaligned protocol data. */
static u32 md1_ring_word(void __iomem *data, u32 at, u32 length)
{
	u32 value = 0, i;

	for (i = 0; i < 4; i++)
		value |= (u32)readb(data + ((at + i) % length)) << (i * 8);
	return value;
}

static int md1_ring_take(struct md1_ring *ring, u32 header[4], u32 *bytes,
			 u8 *packet, u32 capacity)
{
	void __iomem *b = ring->base, *data = b + 32;
	u32 size = ring->rx + ring->tx + 40, read, write, available, payload,
	    total, footer, i;
	if (readl(b) != 0xee0000ee || readl(b + 4) != 0xee0000ee ||
	    readl(b + size - 8) != 0xff0000ff ||
	    readl(b + size - 4) != 0xff0000ff || readl(b + 16) != ring->rx ||
	    readl(b + 28) != ring->tx)
		return -EBADMSG;
	read = readl(b + 8);
	write = readl(b + 12);
	if (!ring->rx)
		return (read || write) ? -EBADMSG : 0;
	if (read >= ring->rx || write >= ring->rx || (read & 7) || (write & 7))
		return -EBADMSG;
	available = (write + ring->rx - read) % ring->rx;
	if (!available)
		return 0;
	if (available < 32)
		return -EAGAIN;
	/* Sample the producer cursor before reading the frame it covers. */
	rmb();
	if (md1_ring_word(data, read, ring->rx) != 0xaabbaabb)
		return -EBADMSG;
	payload = md1_ring_word(data, (read + 4) % ring->rx, ring->rx);
	if (payload < 16 || payload > ring->rx - 16)
		return -EMSGSIZE;
	total = ALIGN(payload + 16, 8);
	if (total > available)
		return -EAGAIN;
	footer = (read + total - 8) % ring->rx;
	if (md1_ring_word(data, footer, ring->rx) != 0xccddeeff ||
	    md1_ring_word(data, (footer + 4) % ring->rx, ring->rx) !=
		    0xccddeeff)
		return -EBADMSG;
	for (i = 0; i < 4; i++)
		header[i] = md1_ring_word(data, (read + 8 + i * 4) % ring->rx,
					  ring->rx);
	if (packet) {
		if (payload > capacity)
			return -EMSGSIZE;
		for (i = 0; i < payload; i++)
			packet[i] = readb(data + ((read + 8 + i) % ring->rx));
	}
	*bytes = payload;
	/* Consume only after all frame bounds and guards validate. */
	mb();
	writel((read + total) % ring->rx, b + 8);
	return 1;
}

#include "rpc_transport.h"
#include "sequence_transport.h"
#include "fs_service.h"
#include "at_transport.h"
#ifndef MD1_TRANSPORT_HOST_TEST
#include <linux/slab.h>
#include "speech_transport.h"
#endif
#include "speech_control.h"
#include "rx_event.h"
static void md1_latency_summary(struct device *dev, u32 count, u64 began,
				u64 first, u64 last, u64 gap)
{
	dev_dbg(dev,
		"MD1 RX timing: replies=%u first_us=%llu last_us=%llu max_gap_us=%llu elapsed_ms=%llu\n",
		count, first ? (first - began) / 1000 : 0,
		last ? (last - began) / 1000 : 0, gap / 1000,
		(ktime_get_ns() - began) / 1000000);
}
#ifndef MD1_TRANSPORT_HOST_TEST
/* Only retained MT6768 transport state is supported. Never rewind a
 * running GPD chain or synthesize a replacement DMA address on resume.
 */
static bool md1_retained(struct md1_cldma *d)
{
	return readl(d->ao + 0x404) == (u32)d->desc_dma &&
	       !readl(d->ao + 0x40c) && !readl(d->pdn + 0x10) &&
	       readl(d->pdn) == (u32)d->desc_dma + MD1_CLDMA_TX_BASE &&
	       readl(d->ao + 0x418) == MD1_CLDMA_RX_BYTES &&
	       (readl(d->ao + 0x400) & 1);
}

static int md1_park(struct md1 *md, struct md1_cldma *d,
		    struct md1_rx_event *event, bool alive_pending)
{
	struct md1_wwan *w = d->wwan;
	bool idle = w && !d->data_open && !alive_pending && !atomic_read(&event->pending) &&
		    skb_queue_empty(&w->commands) && skb_queue_empty(&w->packets) &&
		    !(readl(d->pdn + 0x28) & 15) && md1_retained(d);
	unsigned int i;

	mutex_lock(&md->speech_lock);
	idle = idle && md->speech->phase == SPH_IDLE && !md->speech->codec_deadline;
	mutex_unlock(&md->speech_lock);
	for (i = 0; idle && i < 4; i++)
		if (READ_ONCE(d->desc[MD1_CLDMA_TX_BASE + i * 16]) & 1)
			idle = false;
	if (atomic_cmpxchg(&md->sleep, MD1_REQUEST,
			   idle ? MD1_PARKED : MD1_BUSY) != MD1_REQUEST)
		return 0;
	if (idle && atomic_read(&event->pending))
		atomic_cmpxchg(&md->sleep, MD1_PARKED, MD1_INTERRUPTED);
	wake_up_all(&md->gate);
	if (!idle)
		return 0;
	wait_event(md->gate, atomic_read_acquire(&md->sleep) < MD1_PARKED ||
		   kthread_should_stop());
	if (!md1_retained(d)) {
		dev_err(d->dev, "MD1 lost CLDMA state during sleep\n");
		return -EIO;
	}
	dev_info(d->dev, "MD1 worker resumed, CLDMA retained\n");
	return 0;
}
#endif

static int md1_runtime_receive(struct device *dev, void __iomem *ap,
			       struct md1_ring *rings,
			       struct md1_rx_event *event,
			       struct regulator *supply, struct regmap *map,
			       void __iomem *md_commands, void __iomem *spm,
			       struct socket *fs_socket,
			       u32 hs1_channel_sequence,
			       struct socket *at_port, struct md1_cldma *dma)
{
	enum { WAITING_FOR_HS2, READY } state = WAITING_FOR_HS2;
	enum { RX_BUDGET = 128 };
	struct socket *at_socket = NULL;
	unsigned int commands_sent = 0;
	int consumed_uv = 0;
	u64 alive_deadline = 0;
	u32 q4_before = 0, q4_after = 0;
	u32 header[4], bytes, pending, rx[8] = { 0 }, rpc_count = 0, socket,
				       kind;
	unsigned int q, n;
	u64 began, deadline, now, first_reply = 0, last_reply = 0, max_gap = 0;
	int ret;
	struct md1_sequence *sequence =
		devm_kmalloc(dev, sizeof(*sequence), GFP_KERNEL);
	u8 *packet = devm_kmalloc(dev, 8192, GFP_KERNEL), reply[104];

	if (!packet || !sequence)
		return -ENOMEM;
	memset(sequence, 0, sizeof(*sequence));
	ret = md1_sequence_rx(sequence, hs1_channel_sequence);
	if (ret)
		return ret;
	began = ktime_get_ns();
	deadline = began + 145000000000ULL;
	while (!kthread_should_stop() &&
	       (at_socket || ktime_get_ns() < deadline)) {
		unsigned long ready = wait_for_completion_timeout(
			&event->ready, dma->data_open ? msecs_to_jiffies(2) :
							msecs_to_jiffies(20));
#ifndef MD1_TRANSPORT_HOST_TEST
		struct md1 *md = dev_get_drvdata(dev);

		if (unlikely(atomic_read(&md->sleep) == MD1_REQUEST)) {
			ret = md1_park(md, dma, event, alive_deadline != 0);
			if (ret)
				return ret;
		}
#endif
		if (kthread_should_stop())
			break;

		/*
		 * MT6768 D2H_EXCEPTION_INIT is sticky until the exception handshake.
		 * Check before accepting an AT command, even when the data IRQ is quiet.
		 */
		if (readl(ap + 0x10) & BIT(16)) {
			dev_err(dev,
				"MD1 exception init observed: HS2=%u AT_sent=%u q5_tx=%u/%u\n",
				state == READY, commands_sent,
				readl(rings[5].base + 20),
				readl(rings[5].base + 24));
			return -EIO;
		}
		if (rpc_count == 12 && !consumed_uv &&
		    readl(rings[1].base + 20) == 672 &&
		    readl(rings[1].base + 24) == 672) {
			q4_before = readl(rings[4].base + 12);
			consumed_uv = regulator_get_voltage(supply);
			md1_vmodem_readback(dev, map, "consumed");
			md1_voltage_commands(dev, md_commands, "rpc-consumed");
			dev_dbg(dev, "MD1 SPM rpc-consumed config=%08x\n",
				readl(spm));
			q4_after = readl(rings[4].base + 12);
			dev_dbg(dev, "MD1 VMODEM consumed_uv=%d q4=%u/%u\n",
				consumed_uv, q4_before, q4_after);
		}
		if (state == READY && !at_socket) {
			dev_dbg(dev,
				"MD1 READY verified at HS2; FS RX frames=%u RPC replies=%u\n",
				rx[4], rpc_count);
			at_socket = at_port;
		}
		if (at_socket) {
			ret = md1_at_command(dev, at_socket, ap, rings,
					     sequence, &commands_sent, dma,
					     packet);
			if (ret)
				return ret == 1 ? 0 : ret;
		}
		if (alive_deadline && state == READY) {
			ret = md1_speech_reply(ap, &rings[0], sequence);
			if (!ret) {
#ifndef MD1_TRANSPORT_HOST_TEST
				mutex_lock(&md->speech_lock);
				/* The normal ring starts immediately after RAW_AUDIO. */
				md->speech->memory = rings[0].base - MD1_AUDIO_SIZE;
				md->speech->online = md->audio_feature;
				mutex_unlock(&md->speech_lock);
#endif
				dev_info(dev, "MD1 speech alive acknowledged\n");
				alive_deadline = 0;
			} else if ((ret != -EBUSY && ret != -ENOSPC) ||
				   ktime_get_ns() >= alive_deadline) {
				dev_warn(dev, "MD1 speech alive reply failed: %d\n", ret);
				alive_deadline = 0;
			}
		}
#ifndef MD1_TRANSPORT_HOST_TEST
		if (state == READY && dma->wwan) {
			mutex_lock(&md->speech_lock);
			md1_sph_tick(md->speech, ktime_get_ns(), ap, &rings[0], sequence);
			mutex_unlock(&md->speech_lock);
		}
#endif
		if (!ready)
			continue;
		pending = md1_rx_event_take(event);
		for (q = 0; q < 8; q++) {
			for (n = 0; n < RX_BUDGET; n++) {
				ret = md1_ring_take(&rings[q], header, &bytes,
						    packet, 8192);
				if (ret < 0 && ret != -EAGAIN) {
					dev_dbg(dev,
						"MD1 ring invalid: q=%u ret=%d\n",
						q, ret);
					return ret;
				}
				if (ret <= 0)
					break;
				ret = md1_sequence_rx(sequence, header[2]);
				if (ret) {
					dev_dbg(dev,
						"MD1 sequence rejection: channel=%u sequence=%04x ret=%d\n",
						header[2] & 0xffff,
						header[2] >> 16, ret);
					return ret;
				}
				rx[q]++;
				dev_dbg(dev,
					"MD1 ring RX: q=%u count=%u bytes=%u channel=%u sequence=%04x\n",
					q, rx[q], bytes, header[2] & 0xffff,
					header[2] >> 16);
#ifndef MD1_TRANSPORT_HOST_TEST
				if (!q && (header[2] & 0xffff) == 4 && state == READY) {
					mutex_lock(&md->speech_lock);
					md1_sph_rx(md->speech, header, bytes, ktime_get_ns());
					mutex_unlock(&md->speech_lock);
				}
#endif
				if (state == READY && !alive_deadline &&
				    md1_speech_alive(q, header, bytes))
					alive_deadline = ktime_get_ns() + 500000000ULL;
				if ((header[2] & 0xffff) == 10 && state == READY) {
					if (q != 5)
						return -EPROTO;
					ret = md1_at_receive(dev, at_port, dma,
							     packet, bytes);
					if (ret)
						return ret;
				}
				if ((header[2] & 0xffff) == 0) {
					dev_dbg(dev,
						"MD1 control RX q=%u bytes=%u words=%08x/%08x/%08x/%08x\n",
						q, bytes, header[0], header[1],
						header[2], header[3]);
					if (q == 0 && bytes == 16 &&
					    header[0] == 0xffffffff &&
					    header[1] == 0 && header[3] == 0 &&
					    rx[4] > 1 &&
					    state == WAITING_FOR_HS2) {
						dev_dbg(dev,
							"MD1 HS2 received; state BOOT_WAITING_FOR_HS2 -> READY\n");
						state = READY;
					}
				}
				if ((header[2] & 0xffff) == 32 && bytes >= 24) {
					dev_dbg(dev,
						"MD1 RPC request: opcode=%08x argc=%u bytes=%u\n",
						md1_u32(packet + 16),
						md1_u32(packet + 20), bytes);
					u32 reply_bytes = 40;
					ret = md1_rpc_eint_reply(packet, bytes,
								 reply, &socket,
								 &kind);
					if (ret == -EOPNOTSUPP &&
					    md1_u32(packet + 16) == 0x400e &&
					    bytes >= 94 &&
					    md1_u32(packet + 4) == bytes &&
					    md1_u32(packet + 12) <= 1 &&
					    md1_u32(packet + 20) == 1 &&
					    md1_u32(packet + 24) == 66 &&
					    packet[28] == 1) {
						/* MediaTek port_rpc.c returns status plus a packed u32 and 64 chars.
       * The two properties in the captured Rephone md_attr_node both equal
       * the vendor's bytewise 0x0f fallback for an absent property.
       */
						bool model = !memcmp(
							packet + 30,
							"mediatek,md_product_name_model_id",
							sizeof("mediatek,md_product_name_model_id"));
						bool drdi = !memcmp(
							packet + 30,
							"mediatek,md_drdi_rf_set_idx",
							sizeof("mediatek,md_drdi_rf_set_idx"));
						reply_bytes = 104;
						memset(reply, 0, sizeof(reply));
						md1_put32(reply + 4,
							  reply_bytes);
						md1_put32(reply + 8, 33);
						md1_put32(reply + 12,
							  md1_u32(packet + 12));
						md1_put32(reply + 16,
							  0xffff400e);
						md1_put32(reply + 20, 2);
						md1_put32(reply + 24, 4);
						md1_put32(reply + 32, 68);
						memset(reply + 36, 0x0f, 68);
						socket = md1_u32(packet + 12);
						kind = 0x400e;
						dev_dbg(dev,
							"MD1 DTSI query property=%s value=0f0f0f0f\n",
							model ? "model_id" :
							drdi ? "drdi_rf_set_idx" :
							       "missing");
						ret = 0;
					}
					if (ret == -EOPNOTSUPP &&
					    md1_u32(packet + 16) != 0x4005) {
						u32 op = md1_u32(packet + 16);
						if (op > 0xffff ||
						    bytes > 2072 ||
						    md1_u32(packet + 4) !=
							    bytes ||
						    md1_u32(packet + 12) > 1)
							return -EPROTO;
						/* Unsupported AP service, vendor port_rpc FS_NO_OP envelope. */
						reply_bytes = 32;
						memset(reply, 0, reply_bytes);
						md1_put32(reply + 4,
							  reply_bytes);
						md1_put32(reply + 8, 33);
						md1_put32(reply + 12,
							  md1_u32(packet + 12));
						md1_put32(reply + 16,
							  0xffff0000U | op);
						md1_put32(reply + 20, 1);
						md1_put32(reply + 24, 4);
						md1_put32(reply + 28, (u32)-1);
						socket = md1_u32(packet + 12);
						kind = op;
						dev_dbg(dev,
							"MD1 RPC unsupported op=%x reply=FS_NO_OP\n",
							op);
						ret = 0;
					}
					if (ret) {
						dev_dbg(dev,
							"MD1 RPC not served: ret=%d\n",
							ret);
						return ret;
					}
					ret = md1_sequence_tx(sequence, reply,
							      reply_bytes);
					if (ret)
						return ret;
					ret = md1_ring_send(ap, &rings[q], q,
							    reply, reply_bytes);
					if (ret)
						return ret;
					md1_sequence_tx_commit(sequence, reply);
					now = ktime_get_ns();
					if (last_reply &&
					    now - last_reply > max_gap)
						max_gap = now - last_reply;
					if (!first_reply)
						first_reply = now;
					last_reply = now;
					rpc_count++;
					dev_dbg(dev,
						"MD1 RPC reply sent: socket=%u attribute=%u count=%u status=%d\n",
						socket, kind, rpc_count,
						(int)md1_u32(reply + 28));
				}
				if ((header[2] & 0xffff) == 14 && bytes >= 20) {
					if (q != 4)
						return -EPROTO;
					ret = md1_fs_exchange(dev, fs_socket,
							      ap, &rings[q],
							      sequence, packet,
							      bytes);
					if (ret) {
						dev_err(dev,
							"MD1 FS exchange failed ret=%d\n",
							ret);
						return ret;
					}
				}
			}
			/* A single ACK can cover more than one batch of frames. */
			if (n == RX_BUDGET) {
				atomic_or(BIT(q), &event->pending);
				complete(&event->ready);
			}
		}
		if (pending & MD1_CCIF_PEER_WAKE)
			dev_info_once(dev, "MD1 CCIF peer wake acknowledged\n");
		if (pending & MD1_CCIF_FATAL) {
			dev_err(dev,
				"MD1 exception notification after runtime reply: %08x\n",
				pending);
			return -EIO;
		}
	}
	dev_dbg(dev, "MD1 RX IRQ notifications=%d\n",
		atomic_read(&event->notifications));
	md1_latency_summary(dev, rpc_count, began, first_reply, last_reply,
			    max_gap);
	if (kthread_should_stop())
		return 0;
	dev_dbg(dev,
		"MD1 filesystem receive timed out; pending=%08x RPC replies=%u\n",
		readl(ap + 0x10), rpc_count);
	return -ETIMEDOUT;
}
