/* SPDX-License-Identifier: GPL-2.0-only */
/* Private stopped-engine address primitive; caller owns DMA lifetime/recovery. */
#ifndef __REPHONE_SCANOUT_BUFFER_H
#define __REPHONE_SCANOUT_BUFFER_H

#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>

#ifdef CONFIG_DRM_REPHONE_SCANOUT_CYCLE
static int rephone_scanout_set_buffer(struct device *dev, struct rephone_scanout_observe *s,
		struct rephone_scanout_context *c, struct rephone_scanout_buffer *buffer)
{
	struct rephone_scanout_context parked;
	struct iommu_domain *domain;
	u64 off;
	unsigned long granule;
	bool translated = of_property_read_bool(dev->of_node, "gigaset,translated-buffer-test");
	u32 flow, debug;
	int ret;

	if (!buffer)
		return -EINVAL;
	if (!s || !s->ready || !pm_runtime_active(dev))
		return -EHOSTDOWN;
	/* No translation or DMA-operation changes are performed by this helper. */
	if (!dev->dma_mask || dma_get_mask(dev) != DMA_BIT_MASK(32) ||
	    dev->coherent_dma_mask != DMA_BIT_MASK(32))
		return -EPERM;
	if (translated) {
		ret = rephone_scanout_identity_ready(dev);
		if (ret)
			return ret;
	} else if (device_iommu_mapped(dev) || get_dma_ops(dev) || dev->dma_range_map) {
		return -EPERM;
	}
	/* Fixed linear, unflipped full-frame ARGB8888 arrangement only. */
	if (!c || !c->captured || s->layers != 4 || c->layers != 4 ||
	    !c->memory_changed || !c->engine_changed || c->enable != 1 ||
	    c->source != 1 || c->ext || c->rdma_enable[0] != 1 ||
	    c->datapath != 0x81000001 ||
	    c->con[0] != 0x21ff || c->src_size[0] != 0x09240438 ||
	    c->roi != 0x09240438 || c->pitch[0] != 4352 ||
	    c->offset[0] || c->clip[0] || c->tile[0])
		return -EINVAL;
	if (buffer->size < 4352ULL * 2340 || (buffer->address & 0xfff) ||
	    buffer->address > DMA_BIT_MASK(32) || !buffer->size ||
	    buffer->size - 1 > DMA_BIT_MASK(32) - buffer->address)
		return -ERANGE;
	if (translated) {
		domain = iommu_get_domain_for_dev(dev);
		if (!domain || !domain->pgsize_bitmap)
			return -EPERM;
		granule = 1UL << __ffs(domain->pgsize_bitmap);
		if (granule > PAGE_SIZE || !IS_ALIGNED(buffer->size, PAGE_SIZE))
			return -ERANGE;
		for (off = 0; off < buffer->size; off += granule)
			if (!iommu_iova_to_phys(domain, buffer->address + off + 1))
				return -EFAULT;
	}
	/* Verify every captured physical layer before the sole address write. */
	parked = *c;
	parked.enable = 0;
	parked.source = 0;
	parked.rdma_enable[0] = 0;
	ret = rephone_scanout_operation(dev, s, REPHONE_SCANOUT_VERIFY, &parked);
	if (ret)
		return ret;
	flow = readl(s->regs + 0x240) & 0x3ff;
	debug = readl(s->regs + 0x24c);
	if ((flow != 1 && flow != 2) || !(readl(s->regs) & BIT(1)) ||
	    (debug & (BIT(30) | BIT(31))))
		return -EBUSY;
	/*
	 * This is an owning-engine predicate, not shared-SMI/DSI quiescence.
	 * The orchestrator must establish those too and serialize other controls.
	 * Mark exposure BEFORE MMIO: failed readback cannot justify freeing DMA.
	 */
	buffer->touched = true;
	writel((u32)buffer->address, s->regs + 0xf40);
	return readl(s->regs + 0xf40) == buffer->address ? 0 : -EIO;
}
#endif
#endif
