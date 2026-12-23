/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6293 ACK-before-dispatch adapted from MediaTek ccci_hif_ccif.c (2016).
 * Copyright (C) MediaTek Inc. Initial HS1 is preserved with the IRQ masked;
 * runtime mode ACKs hardware and wakes the sole process-context receiver.
 */
#include "rx_event.h"
struct md1_irq_observation {
	struct md1 *md;
	atomic_t count;
	void __iomem *ap;
	u32 channels;
	struct md1_rx_event *runtime;
	bool masked;
};

static irqreturn_t md1_power_irq(int irq, void *data)
{
	struct md1_irq_observation *o = data;
	/* Pair with md1_irq_runtime_enable() before using the receive event. */
	struct md1_rx_event *event = smp_load_acquire(&o->runtime);
	u32 bits = readl(o->ap + 0x10);

	if (!bits)
		return IRQ_NONE;
	atomic_inc(&o->count);
	o->channels |= bits;
	if (!event) {
		if (!xchg(&o->masked, true))
			disable_irq_nosync(irq);
		return IRQ_HANDLED;
	}
	/* Combine normal data ACK with the peer notification from
	 * modem_sys1.c:md_cd_ccif_isr. Retain wake events while parked.
	 * Leave all fault bits sticky for the shutdown path.
	 */
	writel(bits & (GENMASK(15, 0) | MD1_CCIF_PEER_WAKE), o->ap + 0x14);
	if (bits & MD1_CCIF_FATAL) {
		/* Unknown/exception notification: freeze the level until bounded cleanup. */
		if (!xchg(&o->masked, true))
			disable_irq_nosync(irq);
	}
	md1_rx_event_notify(event, bits);
	/* Cover the interval between worker park and suspend_device_irqs().
	 * After that the irq core handles wake without dispatching here.
	 */
	if (atomic_cmpxchg(&o->md->sleep, MD1_PARKED, MD1_INTERRUPTED) == MD1_PARKED)
		pm_system_wakeup();
	return IRQ_HANDLED;
}

static void md1_irq_runtime_enable(int irq, struct md1_irq_observation *o,
				   struct md1_rx_event *event)
{
	/* Publish the initialized event before the IRQ can deliver packets. */
	smp_store_release(&o->runtime, event);
	if (xchg(&o->masked, false))
		enable_irq(irq);
}

static void md1_irq_quiesce(int irq, struct md1_irq_observation *o)
{
	if (!xchg(&o->masked, true))
		disable_irq(irq);
	else
		synchronize_irq(irq);
	/* The joined handler can no longer reference the event or observer. */
	smp_store_release(&o->runtime, NULL);
}
