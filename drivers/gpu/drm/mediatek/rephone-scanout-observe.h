/* SPDX-License-Identifier: GPL-2.0-only */
/* Private diagnostic: read firmware state through each engine's owning driver. */
#ifndef __REPHONE_SCANOUT_OBSERVE_H
#define __REPHONE_SCANOUT_OBSERVE_H

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/of_address.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

struct rephone_scanout_observe {
	struct device_attribute attribute;
	struct attribute *attributes[2];
	struct attribute_group group;
	void __iomem *regs;
	struct clk *clk;
	unsigned int layers;
	bool ready;
};

static ssize_t rephone_scanout_state_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct rephone_scanout_observe *s =
		container_of(attr, struct rephone_scanout_observe, attribute);
	static const u32 ovl_offsets[] = { 0xc, 0x20, 0x24, 0x2c, 0x230, 0x234, 0x240, 0x324 };
	static const u32 rdma_offsets[] = {
		0x10, 0x14, 0x18, 0x24, 0x2c, 0x40, 0xf00, 0xf0, 0xf4, 0xf8, 0xfc,
	};
	u32 values[ARRAY_SIZE(rdma_offsets)], layer[4][5];
	const u32 *offsets = s->layers ? ovl_offsets : rdma_offsets;
	unsigned int count = s->layers ? ARRAY_SIZE(ovl_offsets) : ARRAY_SIZE(rdma_offsets);
	u64 before, after;
	unsigned int i;
	int len = 0;

	/* Init retains both power and clock references. No activation on a read. */
	if (!s->ready || !pm_runtime_active(dev))
		return -EHOSTDOWN;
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
	}
	after = ktime_get_ns();
	len += sysfs_emit_at(buf, len, "before_ns=%llu after_ns=%llu layers=%u\n",
			     before, after, s->layers);
	for (i = 0; i < count; i++)
		len += sysfs_emit_at(buf, len, "reg[%#x]=%#x\n", offsets[i], values[i]);
	for (i = 0; i < s->layers; i++)
		len += sysfs_emit_at(buf, len,
			"layer[%u] con=%#x pitch=%#x addr=%#x rdma_ctrl=%#x debug=%#x\n",
			i, layer[i][0], layer[i][1], layer[i][2], layer[i][3], layer[i][4]);
	return len;
}

static void rephone_scanout_put_clock(void *data)
{
	clk_disable_unprepare(data);
}

static void rephone_scanout_put_runtime(void *data)
{
	pm_runtime_put_sync(data);
}

static int rephone_scanout_observe_init(struct device *dev, struct clk *clk,
				       void __iomem *regs, unsigned int layers,
				       unsigned int addr)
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
	ret = of_device_is_available(node) ? -EPERM : 0;
	of_node_put(node);
	if (ret)
		return ret;
	/* A native DSI component must not complete the DRM graph in this image. */
	node = of_find_compatible_node(NULL, NULL, "gigaset,rephone-dsi-state-capture");
	if (!node)
		return -EPERM;
	ret = of_device_is_available(node) ? 0 : -EPERM;
	of_node_put(node);
	if (ret)
		return ret;
	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->regs = regs;
	s->clk = clk;
	s->layers = layers;
	sysfs_attr_init(&s->attribute.attr);
	s->attribute.attr.name = "scanout_state";
	s->attribute.attr.mode = 0400;
	s->attribute.show = rephone_scanout_state_show;
	s->attributes[0] = &s->attribute.attr;
	s->group.attrs = s->attributes;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = devm_add_action_or_reset(dev, rephone_scanout_put_runtime, dev);
	if (ret)
		return ret;
	ret = clk_prepare_enable(clk);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, rephone_scanout_put_clock, clk);
	if (ret)
		return ret;
	/* No snapshot at probe, and no IRQ, engine, route or address writes. */
	s->ready = true;
	ret = devm_device_add_group(dev, &s->group);
	if (ret)
		return ret;
	dev_info(dev, "Scanout observer ready; power/clock retained, no snapshot requested\n");
	return 0;
}

#endif
