/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6293 ttyC0, from vendor port_cfg.c: queue 5, UART2 TX 12 / RX 10. */
#include "ip_transport.h"

static int md1_at_send(struct device *dev, void __iomem *ap,
		       struct md1_ring *ring, struct md1_sequence *seq,
		       unsigned int *sent, const u8 *command, u32 len)
{
	u8 frame[16 + MD1_AT_TX_MAX] = {};
	u32 bytes = 16 + len;
	int ret;

	if (len > MD1_AT_TX_MAX)
		return -EMSGSIZE;
	md1_put32(frame + 4, bytes);
	md1_put32(frame + 8, 12);
	memcpy(frame + 16, command, len);
	ret = md1_sequence_tx(seq, frame, bytes);
	if (!ret)
		ret = md1_ring_send(ap, ring, 5, frame, bytes);
	if (ret)
		return ret;

	md1_sequence_tx_commit(seq, frame);
	(*sent)++;
	dev_dbg(dev, "MD1 AT TX q=5 channel=12 command=%u bytes=%u\n", *sent, len);
	return 0;
}

static int md1_at_command(struct device *dev, struct socket *port,
			  void __iomem *ap, struct md1_ring *rings,
			  struct md1_sequence *seq, unsigned int *sent,
			  struct md1_cldma *dma, u8 *command)
{
	struct md1_wwan *w = dma->wwan;
	struct kvec data = { .iov_base = command, .iov_len = 1500 };
	struct msghdr message = { 0 };
	int ret;
	if (w || dma->data_open) {
		ret = probe_ip_rx(dma, port);
		if (ret)
			return ret;
	}
	/* Apply socket backpressure until the next queue slot is CPU-owned. */
	if (!w && dma->data_open &&
	    (READ_ONCE(dma->desc[MD1_CLDMA_TX_BASE + (dma->tx_count % 4) * 16]) & 1))
		return 0;
	ret = kernel_recvmsg(port, &message, &data, 1, 1500, MSG_DONTWAIT);
	if (ret == -EAGAIN) {
		struct sk_buff *skb;

		if (!w)
			return 0;
		if (dma->data_open && netif_running(w->net) &&
		    !(READ_ONCE(dma->desc[MD1_CLDMA_TX_BASE + (dma->tx_count % 4) * 16]) & 1)) {
			skb = skb_dequeue(&w->packets);
			if (skb) {
				if (!skb_linearize(skb) &&
				    !probe_ip_tx(dma, skb->data, skb->len)) {
					scoped_guard(preempt)
						dev_sw_netstats_tx_add(w->net, 1, skb->len);
				} else {
					dev_core_stats_tx_dropped_inc(w->net);
				}
				consume_skb(skb);
			}
		}

		guard(mutex)(&w->port_lock);
		skb = skb_peek(&w->commands);
		if (!skb)
			return 0;
		if (skb_copy_bits(skb, 0, command, skb->len))
			return -EIO;

		ret = md1_at_send(dev, ap, &rings[5], seq, sent, command, skb->len);
		if (ret == -EBUSY || ret == -ENOSPC)
			return 0;
		if (ret)
			return ret;

		consume_skb(skb_dequeue(&w->commands));
		if (skb_queue_len(&w->commands) == MD1_AT_TX_DEPTH - 1)
			wwan_port_txon(w->port);
		return 0;
	}
	if (ret < 0)
		return ret;
	if (message.msg_flags & MSG_TRUNC)
		return -EPROTO;
	if (ret == 4 && !memcmp(command, "WWAN", 4) && !w &&
	    !dma->data_open && *sent >= 12)
		return md1_wwan_create(dma);
	if (ret == 9 && command[8] <= 20 && command[8] != 8 &&
	    !memcmp(command, "IPON", 4) && (w || *sent >= 24) && !dma->data_open) {
		memcpy(dma->address, command + 4, 4);
		dma->netif = command[8];
		dma->data_open = true;
		if (w) {
			netif_carrier_on(w->net);
			if (netif_running(w->net))
				netif_wake_queue(w->net);
		}
		return 0;
	}
	if (dma->data_open) {
		if (ret == 5 && !memcmp(command, "IPOFF", 5)) {
			dma->data_open = false;
			if (w) {
				netif_carrier_off(w->net);
				netif_tx_disable(w->net);
				skb_queue_purge(&w->packets);
			}
			dev_dbg(dev,
				"MD1 IP totals TX=%u/%u RX=%u/%u UL=%x DL=%x HWO=%u\n",
				dma->tx_count, dma->tx_bytes, dma->delivered,
				dma->rx_bytes, readl(dma->pdn + 0x28),
				readl(dma->ao + 0x414),
				READ_ONCE(dma->desc[MD1_CLDMA_TX_BASE]) & 1);
			return 0;
		}
		return w ? -EPROTO : probe_ip_tx(dma, command, ret);
	}
	if (ret > 64)
		return -EPROTO;
	if (ret == 4 && !memcmp(command, "DONE", 4) && *sent > 0)
		return 1;
	if (w)
		return -EPROTO;
	if (!(ret == 17 && !memcmp(command, "AT+EAPNACT=0,0,1\r", 17)) &&
	    !(ret == 20 && !memcmp(command, "AT+EPDN=0,\"ifst\",20\r", 20)) &&
	    !(ret == 13 && !memcmp(command, "AT+CGACT=1,1\r", 13)) &&
	    !(ret == 11 && !memcmp(command, "AT+CGPADDR\r", 11)) &&
	    !(ret == 17 && !memcmp(command, "AT+EPDN=0,\"addr\"\r", 17)) &&
	    !(ret == 13 && !memcmp(command, "AT+CGPADDR=0\r", 13)) &&
	    !(ret == 15 && !memcmp(command, "AT+CGCONTRDP=1\r", 15)) &&
	    !(ret == 37 &&
	      !memcmp(command, "AT+EAPNACT=1,\"orange.fr\",\"default\",0\r",
		      37)) &&
	    !(ret == 17 && !memcmp(command, "AT+EPDN=1,\"addr\"\r", 17)) &&
	    !(ret == 13 && !memcmp(command, "AT+CGPADDR=1\r", 13)) &&
	    !(ret == 13 && !memcmp(command, "AT+CGCONTRDP\r", 13)) &&
	    !(ret == 10 && !memcmp(command, "AT+CGACT?\r", 10)) &&
	    !(ret == 50 &&
	      !memcmp(command,
		      "AT+EIAAPN=\"orange.fr\",0,\"IPV4V6\",\"IPV4V6\",0,\"\",\"\"\r",
		      50)) &&
	    !(ret == 34 &&
	      !memcmp(command, "AT+CGDCONT=1,\"IPV4V6\",\"orange.fr\"\r",
		      34)) &&
	    !(ret == 22 && !memcmp(command, "AT+COPS=1,2,\"26203\",7\r", 22)) &&
	    !(ret == 22 && !memcmp(command, "AT+CGDCONT=1,\"IPV4V6\"\r", 22)) &&
	    !(ret == 12 && !memcmp(command, "AT+ERAT=3,0\r", 12)) &&
	    !(ret == 11 && !memcmp(command, "AT+EIAAPN?\r", 11)) &&
	    !(ret == 17 && !memcmp(command, "AT+EIAMDPREFER=1\r", 17)) &&
	    !(ret == 12 && !memcmp(command, "AT+COPS=3,2\r", 12)) &&
	    !(ret == 11 && !memcmp(command, "AT+CGATT=1\r", 11)) &&
	    !(ret == 8 && !memcmp(command, "AT+CGSN\r", 8)) &&
	    !(ret == 10 && !memcmp(command, "AT+COPS=?\r", 10)) &&
	    !(ret == 14 && !memcmp(command, "AT+EREGINFO=1\r", 14)) &&
	    !(ret == 11 && !memcmp(command, "AT+EGREG=3\r", 11)) &&
	    !(ret == 10 && !memcmp(command, "AT+EGREG?\r", 10)) &&
	    !(ret == 10 && !memcmp(command, "AT+CMEE=2\r", 10)) &&
	    !(ret == 13 && !memcmp(command, "AT+EDALLOW=1\r", 13)) &&
	    !(ret == 12 && !memcmp(command, "AT+CGDCONT?\r", 12)) &&
	    !(ret == 11 && !memcmp(command, "AT+CEREG=3\r", 11)) &&
	    !(ret == 8 && !memcmp(command, "AT+CEER\r", 8)) &&
	    !(ret == 11 && !memcmp(command, "AT+ESADM=3\r", 11)) &&
	    !(ret == 8 && !memcmp(command, "AT+EPOC\r", 8)) &&
	    !(ret == 10 && !memcmp(command, "AT+EFUN=0\r", 10)) &&
	    !(ret == 9 && !memcmp(command, "AT+ES3G?\r", 9)) &&
	    !(ret == 12 && !memcmp(command, "AT+EDALLOW?\r", 12)) &&
	    !(ret == 10 && !memcmp(command, "AT+ICCID?\r", 10)) &&
	    !(ret == 9 && !memcmp(command, "AT+CREG?\r", 9)) &&
	    !(ret == 10 && !memcmp(command, "AT+CGREG?\r", 10)) &&
	    !(ret == 10 && !memcmp(command, "AT+CGATT?\r", 10)) &&
	    !(ret == 9 && !memcmp(command, "AT+ERAT?\r", 9)) &&
	    !(ret == 11 && !memcmp(command, "AT+EGTYPE?\r", 11)) &&
	    !(ret == 11 && !memcmp(command, "AT+CEREG=2\r", 11)) &&
	    !(ret == 10 && !memcmp(command, "AT+COPS=0\r", 10)) &&
	    !(ret == 10 && !memcmp(command, "AT+EFUN=1\r", 10)) &&
	    !(ret == 3 && !memcmp(command, "AT\r", 3)) &&
	    !(ret == 9 && !memcmp(command, "AT+CPIN?\r", 9)) &&
	    !(ret == 15 && !memcmp(command, "AT+ESLOTSINFO?\r", 15)) &&
	    !(ret == 9 && !memcmp(command, "AT+CFUN?\r", 9)) &&
	    !(ret == 9 && !memcmp(command, "AT+EFUN?\r", 9)) &&
	    !(ret == 10 && !memcmp(command, "AT+CEREG?\r", 10)) &&
	    !(ret == 9 && !memcmp(command, "AT+COPS?\r", 9)) &&
	    !(ret == 7 && !memcmp(command, "AT+CSQ\r", 7)) &&
	    !(ret == 10 && !memcmp(command, "AT+ESIMS?\r", 10)))
		return -EPROTO;
	return md1_at_send(dev, ap, &rings[5], seq, sent, command, ret);
}

static int md1_at_receive(struct device *dev, struct socket *port,
			  struct md1_cldma *dma, u8 *frame,
			  u32 bytes)
{
	struct kvec data = { .iov_base = frame + 16, .iov_len = bytes - 16 };
	struct msghdr msg = { .msg_flags = MSG_NOSIGNAL };
	int ret;
	if (bytes <= 16 || md1_u32(frame + 4) != bytes)
		return -EPROTO;
	dev_dbg(dev, "MD1 AT RX q=5 channel=10 bytes=%u sequence=%04x\n",
		bytes - 16, md1_u32(frame + 8) >> 16);
	if (dma->wwan)
		return md1_port_rx(dma->wwan, frame + 16, bytes - 16);
	ret = kernel_sendmsg(port, &msg, &data, 1, data.iov_len);
	return ret == data.iov_len ? 0 : (ret < 0 ? ret : -EIO);
}
