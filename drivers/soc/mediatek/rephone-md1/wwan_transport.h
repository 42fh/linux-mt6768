/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6293 has one UART2 and one qualified raw IPv4 bearer. The boot
 * service yields UART2 permanently after it verifies the slot mapping.
 * Only the MD1 worker touches CCIF, CLDMA or the negotiated address.
 */
#include <linux/if_arp.h>
#include <linux/wwan.h>

/* Allow a complete hexadecimal SMS PDU with SMSC, TPDU and Ctrl-Z. */
#define MD1_AT_TX_MAX 512
#define MD1_AT_TX_DEPTH 16
#define MD1_IP_TX_DEPTH 128

struct md1_wwan {
	struct wwan_port *port;
	struct net_device *net;
	struct mutex port_lock; /* Serialize port callbacks with the CCIF worker. */
	struct sk_buff_head commands;
	struct sk_buff_head packets;
	bool listening;
};

static int md1_port_start(struct wwan_port *port)
{
	struct md1_wwan *w = wwan_port_get_drvdata(port);

	guard(mutex)(&w->port_lock);
	w->listening = true;
	return 0;
}

static void md1_port_stop(struct wwan_port *port)
{
	struct md1_wwan *w = wwan_port_get_drvdata(port);

	guard(mutex)(&w->port_lock);
	w->listening = false;
	skb_queue_purge(&w->commands);
	wwan_port_txon(port);
}

static int md1_port_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct md1_wwan *w = wwan_port_get_drvdata(port);

	if (skb->len > MD1_AT_TX_MAX)
		return -EMSGSIZE;

	guard(mutex)(&w->port_lock);
	if (skb_queue_len(&w->commands) >= MD1_AT_TX_DEPTH)
		return -EAGAIN;
	skb_queue_tail(&w->commands, skb);
	if (skb_queue_len(&w->commands) == MD1_AT_TX_DEPTH)
		wwan_port_txoff(port);
	return 0;
}

static const struct wwan_port_ops md1_port_ops = {
	.start = md1_port_start,
	.stop = md1_port_stop,
	.tx = md1_port_tx,
};

static int md1_port_rx(struct md1_wwan *w, const u8 *buf, size_t len)
{
	struct sk_buff *skb;

	guard(mutex)(&w->port_lock);
	if (!w->listening)
		return 0;
	skb = alloc_skb(len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	skb_put_data(skb, buf, len);
	wwan_port_rx(w->port, skb);
	return 0;
}

static int md1_net_open(struct net_device *net)
{
	netif_start_queue(net);
	return 0;
}

static int md1_net_stop(struct net_device *net)
{
	struct md1_wwan *w = netdev_priv(net);

	netif_stop_queue(net);
	skb_queue_purge(&w->packets);
	return 0;
}

static netdev_tx_t md1_net_tx(struct sk_buff *skb, struct net_device *net)
{
	struct md1_wwan *w = netdev_priv(net);

	if (!netif_carrier_ok(net) || skb->protocol != htons(ETH_P_IP) ||
	    skb->len > net->mtu) {
		dev_core_stats_tx_dropped_inc(net);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	/* Stop under the queue lock so the worker cannot miss the wake. */
	spin_lock_bh(&w->packets.lock);
	if (skb_queue_len(&w->packets) >= MD1_IP_TX_DEPTH) {
		netif_stop_queue(net);
		spin_unlock_bh(&w->packets.lock);
		return NETDEV_TX_BUSY;
	}
	__skb_queue_tail(&w->packets, skb);
	if (skb_queue_len(&w->packets) == MD1_IP_TX_DEPTH)
		netif_stop_queue(net);
	spin_unlock_bh(&w->packets.lock);
	return NETDEV_TX_OK;
}

static struct sk_buff *md1_net_dequeue(struct md1_wwan *w)
{
	struct sk_buff *skb = skb_dequeue(&w->packets);

	if (skb && netif_queue_stopped(w->net) && netif_running(w->net) &&
	    skb_queue_len_lockless(&w->packets) <= MD1_IP_TX_DEPTH / 2)
		netif_wake_queue(w->net);
	return skb;
}

static const struct net_device_ops md1_net_ops = {
	.ndo_open = md1_net_open,
	.ndo_stop = md1_net_stop,
	.ndo_start_xmit = md1_net_tx,
};

static void md1_net_setup(struct net_device *net)
{
	net->netdev_ops = &md1_net_ops;
	net->type = ARPHRD_NONE;
	net->flags = IFF_POINTOPOINT | IFF_NOARP;
	net->min_mtu = 68;
	net->mtu = net->max_mtu = 1400;
	net->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
	netif_carrier_off(net);
}

static int md1_wwan_create(struct md1_cldma *dma)
{
	struct net_device *net;
	struct md1_wwan *w;
	int ret;

	net = alloc_netdev(sizeof(*w), "wwan%d", NET_NAME_ENUM, md1_net_setup);
	if (!net)
		return -ENOMEM;
	SET_NETDEV_DEV(net, dma->dev);
	w = netdev_priv(net);
	w->net = net;
	mutex_init(&w->port_lock);
	skb_queue_head_init(&w->packets);
	skb_queue_head_init(&w->commands);
	ret = register_netdev(net);
	if (ret)
		goto free;
	w->port = wwan_create_port(dma->dev, WWAN_PORT_AT, &md1_port_ops,
				   NULL, w);
	if (IS_ERR(w->port)) {
		ret = PTR_ERR(w->port);
		unregister_netdev(net);
		goto free;
	}
	dma->wwan = w;
	return 0;
free:
	free_netdev(net);
	return ret;
}

static void md1_wwan_destroy(struct md1_wwan *w)
{
	if (!w)
		return;
	wwan_remove_port(w->port);
	unregister_netdev(w->net);
	skb_queue_purge(&w->packets);
	skb_queue_purge(&w->commands);
	free_netdev(w->net);
}

static void md1_net_rx(struct md1_wwan *w, const u8 *buf, size_t len)
{
	struct net_device *net = w->net;
	struct sk_buff *skb;

	if (!netif_running(net) || len > net->mtu)
		return;
	skb = netdev_alloc_skb_ip_align(net, len);
	if (!skb) {
		dev_core_stats_rx_dropped_inc(net);
		return;
	}
	skb_put_data(skb, buf, len);
	skb_reset_mac_header(skb);
	skb->protocol = htons(ETH_P_IP);
	scoped_guard(preempt)
		dev_sw_netstats_rx_add(net, len);
	netif_rx(skb);
}
