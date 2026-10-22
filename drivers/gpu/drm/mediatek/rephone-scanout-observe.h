/* SPDX-License-Identifier: GPL-2.0-only */
/* Private diagnostic: read firmware state through each engine's owning driver. */
#ifndef __REPHONE_SCANOUT_OBSERVE_H
#define __REPHONE_SCANOUT_OBSERVE_H

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/iommu.h>
#include <linux/of_iommu.h>
#include <linux/ktime.h>
#include <linux/of_address.h>
#include <linux/pm_runtime.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/seq_file.h>
#include "rephone-scanout-cycle.h"

struct rephone_scanout_observe {
	struct device_attribute attribute;
	struct attribute *attributes[2];
	struct attribute_group group;
	void __iomem *regs;
	struct clk *clk;
	struct device *dev;
	unsigned int layers, native_refs;
	bool clock_held, runtime_held, transferred, group_registered;
	bool ready;
};

static ssize_t rephone_scanout_state_read(struct rephone_scanout_observe *s, char *buf)
{
	static const u32 ovl_offsets[] = { 0, 0xc, 0x20, 0x24, 0x2c, 0x230, 0x234, 0x240, 0x324 };
	static const u32 rdma_offsets[] = {
		0x10, 0x14, 0x18, 0x24, 0x2c, 0x40, 0xf00, 0xf0, 0xf4, 0xf8, 0xfc,
	};
	u32 values[ARRAY_SIZE(rdma_offsets)], layer[4][9];
	const u32 *offsets = s->layers ? ovl_offsets : rdma_offsets;
	unsigned int count = s->layers ? ARRAY_SIZE(ovl_offsets) : ARRAY_SIZE(rdma_offsets);
	u64 before, after;
	unsigned int i;
	int len = 0;

	if (s->layers != 0 && s->layers != 2 && s->layers != 4)
		return -EINVAL;
	before = ktime_get_ns();
	for (i = 0; i < count; i++)
		values[i] = readl(s->regs + offsets[i]);
	for (i = 0; i < s->layers; i++) {
		layer[i][0] = readl(s->regs + 0x30 + 0x20 * i);
		layer[i][1] = readl(s->regs + 0x44 + 0x20 * i);
		layer[i][2] = readl(s->regs + 0xf40 + 0x20 * i);
		layer[i][3] = readl(s->regs + 0xc0 + 0x20 * i);
		layer[i][4] = readl(s->regs + 0x24c + 4 * i);
		layer[i][5] = readl(s->regs + 0x38 + 0x20 * i);
		layer[i][6] = readl(s->regs + 0x3c + 0x20 * i);
		layer[i][7] = readl(s->regs + 0x4c + 0x20 * i);
		layer[i][8] = readl(s->regs + 0x48 + 0x20 * i);
	}
	after = ktime_get_ns();
	len += sysfs_emit_at(buf, len, "before_ns=%llu after_ns=%llu layers=%u\n",
			     before, after, s->layers);
	for (i = 0; i < count; i++)
		len += sysfs_emit_at(buf, len, "reg[%#x]=%#x\n", offsets[i], values[i]);
	for (i = 0; i < s->layers; i++)
		len += sysfs_emit_at(buf, len,
			"layer[%u] con=%#x pitch=%#x addr=%#x rdma_ctrl=%#x debug=%#x src_size=%#x offset=%#x clip=%#x tile=%#x\n",
			i, layer[i][0], layer[i][1], layer[i][2], layer[i][3], layer[i][4],
			layer[i][5], layer[i][6], layer[i][7], layer[i][8]);
	return len;
}

static ssize_t rephone_scanout_state_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct rephone_scanout_observe *s =
		container_of(attr, struct rephone_scanout_observe, attribute);

	/* Firmware observer retains power/clocks and is retired before transfer. */
	if (!s->ready || !pm_runtime_active(dev))
		return -EHOSTDOWN;
	return rephone_scanout_state_read(s, buf);
}

/* Caller holds all DRM modeset locks and has waited for commit hw_done. */
static int rephone_scanout_native_snapshot(struct device *dev,
					 struct rephone_scanout_observe *s,
					 struct seq_file *m)
{
	char *buf;
	ssize_t len;

	if (!s || !s->transferred || s->ready || !s->native_refs ||
	    !pm_runtime_active(dev) || !__clk_is_enabled(s->clk))
		return -EHOSTDOWN;
	buf = kzalloc(PAGE_SIZE, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	len = rephone_scanout_state_read(s, buf);
	if (len >= 0)
		seq_write(m, buf, len);
	kfree(buf);
	return len < 0 ? len : 0;
}

/* Mask and synchronize every source before stopping any pipeline engine. */
static int rephone_scanout_native_mask_irqs(struct device *dev,
					  struct rephone_scanout_observe *s)
{
	unsigned int offset;
	int irq;

	if (!s || !s->transferred || s->ready || !s->native_refs ||
	    !pm_runtime_active(dev) || !__clk_is_enabled(s->clk))
		return -EHOSTDOWN;
	if (!of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff"))
		return -EPERM;
	if (s->layers != 0 && s->layers != 2 && s->layers != 4)
		return -EINVAL;
	irq = platform_get_irq(to_platform_device(dev), 0);
	if (irq < 0)
		return irq;
	offset = s->layers ? 0x4 : 0x0;
	writel(0, s->regs + offset);
	if (readl(s->regs + offset))
		return -EIO;
	synchronize_irq(irq);
	return 0;
}

/* Native commit tail only: all engine/larb power references remain held. */
static int rephone_scanout_native_quiesce(struct device *dev,
					struct rephone_scanout_observe *s)
{
	u32 value;
	unsigned int i;
	int ret;

	if (!s || !s->transferred || s->ready || !s->native_refs ||
	    !pm_runtime_active(dev) || !__clk_is_enabled(s->clk))
		return -EHOSTDOWN;
	if (s->layers != 0 && s->layers != 2 && s->layers != 4)
		return -EINVAL;
	if (!of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff"))
		return -EPERM;

	if (s->layers) {
		/* Extended layers need their own fetcher/idle accounting. */
		if (readl(s->regs + 0x324) ||
		    (readl(s->regs + 0x2c) & ~GENMASK(s->layers - 1, 0)))
			return -EOPNOTSUPP;
		/* Check every fetcher before the first write; upper bits are FIFO status. */
		for (i = 0; i < s->layers; i++)
			if (readl(s->regs + 0xc0 + 0x20 * i) &
			    ~(GENMASK(27, 16) | BIT(0)))
				return -EOPNOTSUPP;
		writel(0, s->regs + 0x2c);
		if (readl(s->regs + 0x2c))
			return -EIO;
		for (i = 0; i < s->layers; i++) {
			/* Do not replay the read-only FIFO status as configuration. */
			writel(0, s->regs + 0xc0 + 0x20 * i);
			if (readl(s->regs + 0xc0 + 0x20 * i) & BIT(0))
				return -EIO;
		}
		ret = readl_poll_timeout(s->regs, value, value & BIT(1), 100, 100000);
		if (ret)
			return ret;
		for (i = 0; i < s->layers; i++) {
			ret = readl_poll_timeout(s->regs + 0x24c + 4 * i, value,
					 !(value & (BIT(30) | BIT(31))), 100, 100000);
			if (ret)
				return ret;
		}
		writel(0, s->regs + 0xc);
		if (readl(s->regs + 0xc) & BIT(0))
			return -EIO;
		return readl_poll_timeout(s->regs + 0x240, value,
			(value & 0x3ff) == 1 || (value & 0x3ff) == 2, 100, 100000);
	}

	/* This pipeline uses RDMA direct-link, with no independent memory reader. */
	value = readl(s->regs + 0x10);
	if ((value & ~(GENMASK(12, 8) | BIT(0))) ||
	    readl(s->regs + 0xf00) || readl(s->regs + 0x2c))
		return -EOPNOTSUPP;
	writel(0, s->regs + 0x10);
	if (readl(s->regs + 0x10) & BIT(0))
		return -EIO;
	return readl_poll_timeout(s->regs + 0x10, value, !(value & BIT(12)), 100, 100000);
}

static void rephone_scanout_put_clock(void *data)
{
	struct rephone_scanout_observe *s = data;

	if (s->clock_held) {
		s->clock_held = false;
		clk_disable_unprepare(s->clk);
	}
}

static void rephone_scanout_put_runtime(void *data)
{
	struct rephone_scanout_observe *s = data;

	if (s->runtime_held) {
		s->runtime_held = false;
		pm_runtime_put_sync(s->dev);
	}
}

static void rephone_scanout_remove_group(void *data)
{
	struct rephone_scanout_observe *s = data;

	if (s->group_registered) {
		s->group_registered = false;
		sysfs_remove_group(&s->dev->kobj, &s->group);
	}
}

/* Native CRTC clock callbacks are serialized for this single Rephone pipeline. */
static int rephone_scanout_native_get(struct device *dev, struct rephone_scanout_observe *s)
{
	int ret;

	if (!of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff"))
		return 0;
	if (!s || (!s->ready && !s->transferred))
		return -EPERM;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	s->native_refs++;
	return 0;
}

static void rephone_scanout_native_put(struct device *dev, struct rephone_scanout_observe *s)
{
	if (!of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff"))
		return;
	if (WARN_ON_ONCE(!s || !s->native_refs))
		return;
	s->native_refs--;
	pm_runtime_put_sync(dev);
}

/* Called only after the shared handoff and complete native pipeline startup. */
static int rephone_scanout_native_complete(struct device *dev, struct rephone_scanout_observe *s)
{
	if (!of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff"))
		return 0;
	if (!s || !s->native_refs)
		return -EPERM;
	if (s->transferred)
		return 0;
	if (!s->ready)
		return -EPERM;
	/* Removal drains in-flight sysfs reads before native power-off can gate MMIO. */
	rephone_scanout_remove_group(s);
	s->ready = false;
	rephone_scanout_put_clock(s);
	rephone_scanout_put_runtime(s);
	s->transferred = true;
	return 0;
}

static inline int rephone_scanout_operation(struct device *dev,
		struct rephone_scanout_observe *s, enum rephone_scanout_operation op,
		struct rephone_scanout_context *c)
{
	u32 value, debug;
	unsigned int i;
	int ret;

	if (!s || !s->ready || !pm_runtime_active(dev))
		return -EHOSTDOWN;
	if (s->layers != 0 && s->layers != 2 && s->layers != 4)
		return -EINVAL;
	if (op == REPHONE_SCANOUT_CAPTURE) {
		memset(c, 0, sizeof(*c));
		c->layers = s->layers;
		c->enable = readl(s->regs + (s->layers ? 0xc : 0x10));
		if (s->layers) {
			c->source = readl(s->regs + 0x2c);
			c->ext = readl(s->regs + 0x324);
			c->datapath = readl(s->regs + 0x24);
			c->roi = readl(s->regs + 0x20);
			c->sta = readl(s->regs);
			c->flow = readl(s->regs + 0x240);
			for (i = 0; i < s->layers; i++) {
				c->addr[i] = readl(s->regs + 0xf40 + 0x20 * i);
				c->pitch[i] = readl(s->regs + 0x44 + 0x20 * i);
				c->con[i] = readl(s->regs + 0x30 + 0x20 * i);
				c->src_size[i] = readl(s->regs + 0x38 + 0x20 * i);
				c->offset[i] = readl(s->regs + 0x3c + 0x20 * i);
				c->clip[i] = readl(s->regs + 0x4c + 0x20 * i);
				c->tile[i] = readl(s->regs + 0x48 + 0x20 * i);
				/* Upper FIFO_USED_SZ bits are status, never replayed. */
				c->rdma_enable[i] = readl(s->regs + 0xc0 + 0x20 * i) & 1;
				c->debug[i] = readl(s->regs + 0x24c + 4 * i);
			}
		} else {
			c->roi = readl(s->regs + 0x14);
			c->size1 = readl(s->regs + 0x18);
			c->addr[0] = readl(s->regs + 0xf00);
			c->pitch[0] = readl(s->regs + 0x2c);
			for (i = 0; i < 4; i++)
				c->counters[i] = readl(s->regs + 0xf0 + 4 * i);
		}
		c->captured = true;
		return 0;
	}
	if (!c->captured || c->layers != s->layers)
		return -EINVAL;
	if (op == REPHONE_SCANOUT_STOP_INHERITED) {
		/* Native boot precedes the legacy userspace removal of LK's text layer. */
		if (!of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff"))
			return -EPERM;
		if (s->layers != 4 || (c->source != 1 && c->source != 9) || c->ext ||
		    !c->rdma_enable[0] || c->addr[0] != 0x7cfb0000 ||
		    c->pitch[0] != 4352 || c->src_size[0] != 0x09240438 ||
		    (c->source == 9 && (!c->rdma_enable[3] || c->addr[3] != 0x7d984000 ||
				       c->pitch[3] != 4320 || c->src_size[3] != 0x09240438)))
			return -EINVAL;
		if (readl(s->regs + 0x2c) != c->source || readl(s->regs + 0x324))
			return -EAGAIN;
		for (i = 0; i < 4; i++) {
			if (!(c->source & BIT(i)))
				continue;
			if (readl(s->regs + 0xf40 + 0x20 * i) != c->addr[i] ||
			    readl(s->regs + 0x44 + 0x20 * i) != c->pitch[i] ||
			    readl(s->regs + 0x38 + 0x20 * i) != c->src_size[i])
				return -EAGAIN;
			value = readl(s->regs + 0xc0 + 0x20 * i);
			if ((value & ~(GENMASK(27, 16) | BIT(0))) || !(value & BIT(0)))
				return -EAGAIN;
		}
		c->memory_changed = true;
		writel(0, s->regs + 0x2c);
		if (readl(s->regs + 0x2c))
			return -EIO;
		for (i = 0; i < 4; i++) {
			if (!(c->source & BIT(i)))
				continue;
			writel(0, s->regs + 0xc0 + 0x20 * i);
			if (readl(s->regs + 0xc0 + 0x20 * i) & 1)
				return -EIO;
		}
		ret = readl_poll_timeout(s->regs, value, value & BIT(1), 100, 100000);
		if (ret)
			return ret;
		for (i = 0; i < 4; i++) {
			if (!(c->source & BIT(i)))
				continue;
			ret = readl_poll_timeout(s->regs + 0x24c + 4 * i, debug,
					 !(debug & (BIT(30) | BIT(31))), 100, 100000);
			if (ret)
				return ret;
		}
		return 0;
	}
	if (op == REPHONE_SCANOUT_STOP_MEMORY || op == REPHONE_SCANOUT_RESTORE_MEMORY) {
		if (s->layers != 4 || c->source != 1 || c->ext || !c->rdma_enable[0])
			return -EINVAL;
		/* This diagnostic only supports the measured bit0-only configuration. */
		value = readl(s->regs + 0xc0);
		if (value & ~(GENMASK(27, 16) | BIT(0)))
			return -EAGAIN;
		if (op == REPHONE_SCANOUT_RESTORE_MEMORY) {
			writel(1, s->regs + 0xc0);
			writel(c->source, s->regs + 0x2c);
			return 0;
		}
		c->memory_changed = true;
		writel(0, s->regs + 0x2c);
		writel(0, s->regs + 0xc0);
		if (readl(s->regs + 0x2c) || (readl(s->regs + 0xc0) & 1))
			return -EIO;
		/* Both an owning-layer idle flag and no SMI busy/request are required. */
		ret = readl_poll_timeout(s->regs, value, value & BIT(1), 100, 100000);
		if (ret)
			return ret;
		return readl_poll_timeout(s->regs + 0x24c, debug,
				 !(debug & (BIT(30) | BIT(31))), 100, 100000);
	}
	if (op == REPHONE_SCANOUT_STOP_ENGINE || op == REPHONE_SCANOUT_RESTORE_ENGINE) {
		/* Require the original engine configuration, without replaying RO state. */
		if ((s->layers && c->enable != 1) ||
		    (!s->layers && (c->enable & ~GENMASK(12, 8)) != 1))
			return -EINVAL;
		if (op == REPHONE_SCANOUT_STOP_ENGINE)
			c->engine_changed = true;
		writel(op == REPHONE_SCANOUT_RESTORE_ENGINE ? 1 : 0,
		       s->regs + (s->layers ? 0xc : 0x10));
		if (op == REPHONE_SCANOUT_RESTORE_ENGINE)
			return 0;
		if (readl(s->regs + (s->layers ? 0xc : 0x10)) & 1)
			return -EIO;
		if (s->layers)
			return readl_poll_timeout(s->regs + 0x240, value,
				(value & 0x3ff) == 1 || (value & 0x3ff) == 2, 100, 100000);
		return readl_poll_timeout(s->regs + 0x10, value,
				 !(value & BIT(12)), 100, 100000);
	}
	if (op != REPHONE_SCANOUT_VERIFY)
		return -EINVAL;
	value = readl(s->regs + (s->layers ? 0xc : 0x10));
	if (s->layers) {
		if (value != c->enable || readl(s->regs + 0x2c) != c->source ||
		    readl(s->regs + 0x324) != c->ext ||
		    readl(s->regs + 0x24) != c->datapath || readl(s->regs + 0x20) != c->roi)
			return -EIO;
		for (i = 0; i < s->layers; i++)
			if (readl(s->regs + 0xf40 + 0x20 * i) != c->addr[i] ||
			    readl(s->regs + 0x44 + 0x20 * i) != c->pitch[i] ||
			    readl(s->regs + 0x30 + 0x20 * i) != c->con[i] ||
			    readl(s->regs + 0x38 + 0x20 * i) != c->src_size[i] ||
			    readl(s->regs + 0x3c + 0x20 * i) != c->offset[i] ||
			    readl(s->regs + 0x4c + 0x20 * i) != c->clip[i] ||
			    readl(s->regs + 0x48 + 0x20 * i) != c->tile[i] ||
			    (readl(s->regs + 0xc0 + 0x20 * i) & 1) != c->rdma_enable[i])
				return -EIO;
	} else if ((value & ~GENMASK(12, 8)) != (c->enable & ~GENMASK(12, 8)) ||
		   readl(s->regs + 0xf00) != c->addr[0] ||
		   readl(s->regs + 0x2c) != c->pitch[0] ||
		   readl(s->regs + 0x14) != c->roi || readl(s->regs + 0x18) != c->size1) {
		return -EIO;
	}
	return 0;
}

/* Private boot diagnostic: verify the whole reservation before larb PM writes. */
static int rephone_scanout_identity_ready(struct device *dev)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct iommu_resv_region *region;
	struct device_node *node;
	struct resource res;
	LIST_HEAD(regions);
	phys_addr_t addr;
	unsigned int count = 0;
	int ret;

	if (!of_property_read_bool(dev->of_node, "gigaset,scanout-identity-observe"))
		return -EPERM;
	if (!domain)
		return -EPROBE_DEFER;
	if (domain->type != IOMMU_DOMAIN_DMA && domain->type != IOMMU_DOMAIN_DMA_FQ)
		return -EINVAL;
	if (!(domain->pgsize_bitmap & PAGE_SIZE) ||
	    of_property_count_u32_elems(dev->of_node, "memory-region") != 1)
		return -EINVAL;
	node = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!node)
		return -EINVAL;
	ret = of_device_is_compatible(node, "mediatek,framebuffer") &&
	      of_property_read_bool(node, "no-map") ?
	      of_address_to_resource(node, 0, &res) : -EINVAL;
	of_node_put(node);
	if (ret)
		return ret;
	if (res.end < res.start || res.end >= BIT_ULL(32) ||
	    !IS_ALIGNED(res.start, PAGE_SIZE) ||
	    !IS_ALIGNED(resource_size(&res), PAGE_SIZE) ||
	    res.start < domain->geometry.aperture_start ||
	    res.end > domain->geometry.aperture_end)
		return -EINVAL;
	ret = of_iommu_get_resv_regions(dev, &regions);
	if (ret)
		goto out;
	list_for_each_entry(region, &regions, list) {
		if (++count != 1 || region->type != IOMMU_RESV_DIRECT ||
		    region->start != res.start || region->length != resource_size(&res) ||
		    (region->prot & (IOMMU_READ | IOMMU_WRITE)) != (IOMMU_READ | IOMMU_WRITE)) {
			ret = -EINVAL;
			goto out;
		}
	}
	if (count != 1) {
		ret = -EINVAL;
		goto out;
	}
	for (addr = res.start; addr <= res.end; addr += PAGE_SIZE) {
		/* Page zero requires a nonzero offset to distinguish an absent PTE. */
		if (iommu_iova_to_phys(domain, addr ? addr : 1) != (addr ? addr : 1)) {
			ret = -EFAULT;
			goto out;
		}
	}
	ret = 0;
out:
	iommu_put_resv_regions(dev, &regions);
	return ret;
}

static int rephone_scanout_observe_init(struct device *dev, struct clk *clk,
				       void __iomem *regs, unsigned int layers,
				       unsigned int addr,
				       struct rephone_scanout_observe **out)
{
	struct rephone_scanout_observe *s;
	struct device_node *node;
	struct resource res;
	int ret;

	if (!IS_ENABLED(CONFIG_DRM_REPHONE_LARB_OBSERVE) ||
	    !of_property_read_bool(dev->of_node, "gigaset,scanout-observe"))
		return 0;
	if (!of_machine_is_compatible("gigaset,rephone"))
		return -ENODEV;
	ret = of_address_to_resource(dev->of_node, 0, &res);
	if (ret)
		return ret;
	if (resource_size(&res) != 0x1000 ||
	    !((res.start == 0x1400b000 && layers == 4 && addr == 0xf40) ||
	      (res.start == 0x1400c000 && layers == 2 && addr == 0xf40) ||
	      (res.start == 0x1400d000 && layers == 0 && addr == 0xf00)))
		return -EINVAL;
	node = of_find_compatible_node(NULL, NULL, "mediatek,mt6768-m4u");
	if (!node)
		return -ENODEV;
	if (of_device_is_available(node))
		ret = rephone_scanout_identity_ready(dev);
	else
		ret = of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff") ?
			-EPERM : 0;
	of_node_put(node);
	if (ret)
		return ret;
	/* Native assembly requires explicit opt-in at both engine and DSI owner. */
	if (of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff")) {
		if (!IS_ENABLED(CONFIG_DRM_REPHONE_SCANOUT_CYCLE) ||
		    !of_property_read_bool(dev->of_node, "gigaset,scanout-identity-observe"))
			return -EPERM;
		node = of_find_compatible_node(NULL, NULL, "mediatek,mt6768-dsi");
		if (!node)
			return -EPERM;
		ret = of_device_is_available(node) &&
			of_property_read_bool(node, "gigaset,native-scanout-handoff") ? 0 : -EPERM;
	} else {
		node = of_find_compatible_node(NULL, NULL, "gigaset,rephone-dsi-state-capture");
		if (!node)
			return -EPERM;
		ret = of_device_is_available(node) ? 0 : -EPERM;
	}
	of_node_put(node);
	if (ret)
		return ret;
	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->regs = regs;
	s->clk = clk;
	s->dev = dev;
	s->layers = layers;
	sysfs_attr_init(&s->attribute.attr);
	s->attribute.attr.name = "scanout_state";
	s->attribute.attr.mode = 0400;
	s->attribute.show = rephone_scanout_state_show;
	s->attributes[0] = &s->attribute.attr;
	s->group.attrs = s->attributes;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret == -EAGAIN ? -EPROBE_DEFER : ret;
	s->runtime_held = true;
	ret = devm_add_action_or_reset(dev, rephone_scanout_put_runtime, s);
	if (ret)
		return ret;
	ret = clk_prepare_enable(clk);
	if (ret)
		return ret;
	s->clock_held = true;
	ret = devm_add_action_or_reset(dev, rephone_scanout_put_clock, s);
	if (ret)
		return ret;
	/* No snapshot at probe, and no IRQ, engine, route or address writes. */
	s->ready = true;
	ret = sysfs_create_group(&dev->kobj, &s->group);
	if (ret)
		return ret;
	s->group_registered = true;
	ret = devm_add_action_or_reset(dev, rephone_scanout_remove_group, s);
	if (ret)
		return ret;
	*out = s;
	dev_info(dev, "Scanout observer ready; power/clock retained, no snapshot requested\n");
	return 0;
}

#endif
