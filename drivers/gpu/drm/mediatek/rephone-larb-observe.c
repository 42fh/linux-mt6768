// SPDX-License-Identifier: GPL-2.0-only
/* Temporary owning-driver observations; never configure ports or display routes. */
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <soc/mediatek/smi.h>
#include "rephone-scanout-cycle.h"

struct rephone_larb_observe {
	void __iomem *regs;
	struct regmap *mmsys;
	struct clk_bulk_data clocks[6];
};

#ifdef CONFIG_DRM_REPHONE_SCANOUT_CYCLE
static struct platform_driver rephone_larb_observe_driver;

int rephone_larb_cycle_status(struct device *dev, u32 *status)
{
	struct rephone_larb_observe *s;
	unsigned int i;
	int ret;

	if (!of_device_is_compatible(dev->of_node, "gigaset,rephone-larb-state-capture"))
		return mtk_smi_rephone_larb_status(dev, status);

	ACQUIRE(device_try, devlock)(dev);
	ret = ACQUIRE_ERR(device_try, &devlock);
	if (ret)
		return ret;
	if (!status || dev->driver != &rephone_larb_observe_driver.driver)
		return -EPERM;

	s = dev_get_drvdata(dev);
	if (!s || !pm_runtime_active(dev))
		return -EHOSTDOWN;
	/* Refuse changed display translation; no port configuration writes. */
	for (i = 0; i < 3; i++)
		if (readl(s->regs + 0x380 + 4 * i) & 1)
			return -EAGAIN;
	*status = readl(s->regs);
	return 0;
}
#endif

static const u32 rephone_route_offsets[] = {
	0xf30, 0xf3c, 0xf40, 0xf48, 0xf4c, 0xf50,
	0xf54, 0xf58, 0xf60, 0xf64, 0xf68, 0xf6c,
};

static ssize_t larb_state_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct rephone_larb_observe *state = dev_get_drvdata(dev);
	u32 routes[ARRAY_SIZE(rephone_route_offsets)];
	u32 nonsec[8], ostd[8], status;
	u64 before, after;
	unsigned int i;
	int ret, len = 0;

	/* Probe retains the domain and all six clock references until reboot. */
	if (!pm_runtime_active(dev))
		return -EHOSTDOWN;
	before = ktime_get_ns();
	for (i = 0; i < ARRAY_SIZE(rephone_route_offsets); i++) {
		ret = regmap_read(state->mmsys, rephone_route_offsets[i], &routes[i]);
		if (ret)
			return ret;
	}
	status = readl(state->regs);
	for (i = 0; i < 8; i++) {
		/* MT6768 larb0 has eight ports. No read/clear interrupt registers. */
		nonsec[i] = readl(state->regs + 0x380 + 4 * i);
		ostd[i] = readl(state->regs + 0x200 + 4 * i);
	}
	after = ktime_get_ns();
	len += sysfs_emit_at(buf, len, "before_ns=%llu after_ns=%llu status=%#x\n",
			     before, after, status);
	for (i = 0; i < ARRAY_SIZE(rephone_route_offsets); i++)
		len += sysfs_emit_at(buf, len, "mmsys[%#x]=%#x\n",
				     rephone_route_offsets[i], routes[i]);
	for (i = 0; i < 8; i++)
		len += sysfs_emit_at(buf, len, "port[%u] nonsec=%#x ostd=%#x\n",
				     i, nonsec[i], ostd[i]);
	return len;
}
static DEVICE_ATTR(larb_state, 0400, larb_state_show, NULL);

static struct attribute *rephone_larb_attrs[] = {
	&dev_attr_larb_state.attr,
	NULL,
};
static const struct attribute_group rephone_larb_group = {
	.attrs = rephone_larb_attrs,
};

static void rephone_larb_put_clocks(void *data)
{
	struct rephone_larb_observe *state = data;

	clk_bulk_disable_unprepare(ARRAY_SIZE(state->clocks), state->clocks);
}

static void rephone_larb_put_runtime(void *data)
{
	pm_runtime_put_sync(data);
}

static int rephone_larb_observe_probe(struct platform_device *pdev)
{
	static const char * const names[] = {
		"apb", "smi", "common-apb", "common-smi", "gals0", "gals1",
	};
	struct device *dev = &pdev->dev;
	struct rephone_larb_observe *state;
	struct device_node *node;
	struct resource resource;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("gigaset,rephone"))
		return -ENODEV;
	/* Never stand in for a functional SMI supplier while Linux IOMMU is active. */
	node = of_find_compatible_node(NULL, NULL, "mediatek,mt6768-m4u");
	if (!node)
		return -ENODEV;
	ret = of_device_is_available(node) ? -EPERM : 0;
	of_node_put(node);
	if (ret)
		return dev_err_probe(dev, ret, "Diagnostic requires disabled IOMMU\n");
	ret = of_address_to_resource(dev->of_node, 0, &resource);
	if (ret)
		return ret;
	if (resource.start != 0x14003000 || resource_size(&resource) != 0x1000)
		return -EINVAL;
	state = devm_kzalloc(dev, sizeof(*state), GFP_KERNEL);
	if (!state)
		return -ENOMEM;
	state->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(state->regs))
		return PTR_ERR(state->regs);
	node = of_parse_phandle(dev->of_node, "gigaset,mmsys", 0);
	if (!node)
		return -EINVAL;
	ret = of_address_to_resource(node, 0, &resource);
	if (!ret && (resource.start != 0x14000000 || resource_size(&resource) != 0x1000 ||
		     !of_device_is_compatible(node, "mediatek,mt6768-mmsys")))
		ret = -EINVAL;
	of_node_put(node);
	if (ret)
		return ret;
	state->mmsys = syscon_regmap_lookup_by_phandle(dev->of_node, "gigaset,mmsys");
	if (IS_ERR(state->mmsys))
		return PTR_ERR(state->mmsys);
	for (i = 0; i < ARRAY_SIZE(names); i++)
		state->clocks[i].id = names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(state->clocks), state->clocks);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = devm_add_action_or_reset(dev, rephone_larb_put_runtime, dev);
	if (ret)
		return ret;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(state->clocks), state->clocks);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, rephone_larb_put_clocks, state);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, state);
	ret = devm_device_add_group(dev, &rephone_larb_group);
	if (ret)
		return ret;
	dev_info(dev, "Larb observation ready; domain/clocks held, no register snapshot requested\n");
	return 0;
}

static const struct of_device_id rephone_larb_observe_match[] = {
	{ .compatible = "gigaset,rephone-larb-state-capture" },
	{ }
};
MODULE_DEVICE_TABLE(of, rephone_larb_observe_match);

static struct platform_driver rephone_larb_observe_driver = {
	.probe = rephone_larb_observe_probe,
	.driver = {
		.name = "rephone-larb-state-capture",
		.of_match_table = rephone_larb_observe_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(rephone_larb_observe_driver);

MODULE_DESCRIPTION("Temporary Rephone inherited SMI and display-route observer");
MODULE_LICENSE("GPL");
