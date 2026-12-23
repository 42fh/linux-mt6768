/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * IRQ notification state; packet handling has one process-context owner.
 */
#ifndef MD1_RX_EVENT_H
#define MD1_RX_EVENT_H
#ifndef MD1_TRANSPORT_HOST_TEST
#include <linux/completion.h>
#include <linux/atomic.h>

/* MediaTek MT6768 ccif_hif_platform.h, MD_GENERATION 6293.
 * RINGQ_EXP_BASE is 15. Channels 16..19 are exception stages,
 * 20 requests peer wake and 21 reports a sequence error.
 */
#define MD1_CCIF_PEER_WAKE BIT(20)
#define MD1_CCIF_FATAL (GENMASK(31, 16) & ~MD1_CCIF_PEER_WAKE)
#endif
struct md1_rx_event {
	atomic_t pending, notifications;
	struct completion ready;
};
static void md1_rx_event_init(struct md1_rx_event *e)
{
	atomic_set(&e->pending, 0);
	atomic_set(&e->notifications, 0);
	init_completion(&e->ready);
}
static void md1_rx_event_notify(struct md1_rx_event *e, u32 bits)
{
	atomic_or(bits, &e->pending);
	atomic_inc(&e->notifications);
	complete(&e->ready);
}
static u32 md1_rx_event_take(struct md1_rx_event *e)
{
	return atomic_xchg(&e->pending, 0);
}
#endif
