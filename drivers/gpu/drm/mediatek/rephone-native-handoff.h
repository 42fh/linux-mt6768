/* SPDX-License-Identifier: GPL-2.0-only */
/* Experimental Rephone inherited-to-native boundary; no automatic DT opt-in. */
#ifndef __REPHONE_NATIVE_HANDOFF_H
#define __REPHONE_NATIVE_HANDOFF_H

#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/reboot.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <soc/mediatek/smi.h>
#include "rephone-scanout-cycle.h"

struct rephone_native_handoff {
	struct mutex lock;
	struct device *dev;
	void __iomem *regs;
	struct clk *engine, *digital;
	bool engine_held, digital_held, runtime_held, native_active, native_clocks, transferred;
	bool attempted, parked, recovering;
	int result;
	struct rephone_scanout_context before[3];
};

#if IS_ENABLED(CONFIG_DRM_REPHONE_SCANOUT_CYCLE)
static void rephone_native_handoff_cleanup(void *data)
{
	struct rephone_native_handoff *h = data;

	if (h->digital_held)
		clk_disable_unprepare(h->digital);
	if (h->engine_held)
		clk_disable_unprepare(h->engine);
	if (h->runtime_held)
		pm_runtime_put_sync(h->dev);
	if (h->native_active)
		pm_runtime_put_sync(h->dev);
	h->digital_held = h->engine_held = h->runtime_held = h->native_active = h->native_clocks = false;
}

/* Paired with the native DSI driver's first/last power reference. */
static int rephone_native_handoff_get(struct rephone_native_handoff *h)
{
	int ret = 0;

	if (!h)
		return 0;
	mutex_lock(&h->lock);
	if (!h->parked || h->recovering) {
		ret = -EPERM;
		goto out;
	}
	if (!h->native_active) {
		ret = pm_runtime_resume_and_get(h->dev);
		if (ret < 0)
			goto out;
		h->native_active = true;
		ret = 0;
	}
out:
	mutex_unlock(&h->lock);
	return ret;
}

static void rephone_native_handoff_put(struct rephone_native_handoff *h)
{
	if (!h)
		return;
	mutex_lock(&h->lock);
	if (h->native_active) {
		h->native_active = false;
		h->native_clocks = false;
		pm_runtime_put_sync(h->dev);
	}
	mutex_unlock(&h->lock);
}

/* Caller has acquired both native DSI clocks; this cannot gate the controller. */
static void rephone_native_handoff_transfer(struct rephone_native_handoff *h)
{
	if (!h)
		return;
	mutex_lock(&h->lock);
	if (h->parked && !h->recovering && h->native_active)
		h->native_clocks = true;
	if (h->native_clocks && !h->recovering && !h->transferred) {
		if (h->digital_held) {
			h->digital_held = false;
			clk_disable_unprepare(h->digital);
		}
		if (h->engine_held) {
			h->engine_held = false;
			clk_disable_unprepare(h->engine);
		}
		if (h->runtime_held) {
			h->runtime_held = false;
			pm_runtime_put_sync(h->dev);
		}
		h->transferred = true;
	}
	mutex_unlock(&h->lock);
}

static int rephone_native_handoff_init(struct device *dev, void __iomem *regs,
				      struct rephone_native_handoff **out)
{
	struct rephone_native_handoff *h;
	struct resource res;
	int ret;

	if (!of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff"))
		return 0;
	if (!of_machine_is_compatible("gigaset,rephone") ||
	    !of_device_is_compatible(dev->of_node, "mediatek,mt6768-dsi"))
		return -EPERM;
	ret = of_address_to_resource(dev->of_node, 0, &res);
	if (ret)
		return ret;
	if (res.start != 0x14014000 || resource_size(&res) != 0x1000)
		return -EINVAL;
	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	h->dev = dev;
	h->regs = regs;
	mutex_init(&h->lock);
	/* Resolve and validate clocks before acquiring any inherited holds. */
	h->engine = devm_clk_get(dev, "engine");
	if (IS_ERR(h->engine))
		return PTR_ERR(h->engine);
	h->digital = devm_clk_get(dev, "digital");
	if (IS_ERR(h->digital))
		return PTR_ERR(h->digital);
	if (clk_get_rate(h->engine) != 273000000 || clk_get_rate(h->digital) != 273000000)
		return -EINVAL;
	/* Retain transport clocks without touching the HS PLL or PHY. */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, rephone_native_handoff_cleanup, h);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	h->runtime_held = true;
	ret = clk_prepare_enable(h->engine);
	if (ret)
		return ret;
	h->engine_held = true;
	ret = clk_prepare_enable(h->digital);
	if (ret)
		return ret;
	h->digital_held = true;
	*out = h;
	return 0;
}

static struct device *rephone_native_engine(struct device *dev, unsigned int i)
{
	static const u32 addresses[] = { 0x1400b000, 0x1400c000, 0x1400d000 };
	struct device_node *node;
	struct platform_device *pdev;
	struct resource *res;

	node = of_parse_phandle(dev->of_node, "gigaset,scanout-engines", i);
	if (!node)
		return ERR_PTR(-EINVAL);
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != addresses[i] || resource_size(res) != 0x1000 ||
	    !pdev->dev.driver || strcmp(pdev->dev.driver->name,
				       i == 2 ? "mediatek-disp-rdma" : "mediatek-disp-ovl") ||
	    !of_property_read_bool(pdev->dev.of_node, "gigaset,native-scanout-handoff") ||
	    !pm_runtime_active(&pdev->dev)) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPERM);
	}
	return &pdev->dev;
}

static int rephone_native_engine_op(struct device *dev, unsigned int index,
		enum rephone_scanout_operation op, struct rephone_scanout_context *context)
{
	return index == 2 ? mtk_rdma_rephone_operation(dev, op, context) :
		mtk_ovl_rephone_operation(dev, op, context);
}

static int rephone_native_handoff_park(struct rephone_native_handoff *h)
{
	struct device *engines[3] = {}, *larb = NULL;
	struct device_node *node;
	struct platform_device *pdev;
	struct resource *res;
	u64 deadline;
	u32 status;
	unsigned int i, quiet = 0;
	bool changed = false;
	int ret = 0;

	if (!h)
		return 0;
	mutex_lock(&h->lock);
	if (h->attempted) {
		ret = h->recovering ? h->result : h->parked ? 0 : h->result;
		goto unlock;
	}
	h->attempted = true;
	if (!pm_runtime_active(h->dev) || readl(h->regs + 0x000) != 1) {
		ret = -EAGAIN;
		goto out;
	}
	for (i = 0; i < 3; i++) {
		engines[i] = rephone_native_engine(h->dev, i);
		if (IS_ERR(engines[i])) {
			ret = PTR_ERR(engines[i]);
			engines[i] = NULL;
			goto out;
		}
		ret = rephone_native_engine_op(engines[i], i, REPHONE_SCANOUT_CAPTURE,
					      &h->before[i]);
		if (ret)
			goto out;
	}
	/* Same selected framebuffer/direct-link arrangement as the tested stop. */
	if (h->before[0].layers != 4 || h->before[1].layers != 2 || h->before[2].layers ||
	    h->before[0].enable != 1 || h->before[1].enable != 1 ||
	    (h->before[0].source != 1 && h->before[0].source != 9) || h->before[1].source ||
	    h->before[0].ext || h->before[1].ext ||
	    h->before[0].addr[0] != 0x7cfb0000 || h->before[0].pitch[0] != 4352 ||
	    (h->before[0].source == 9 &&
	     (!h->before[0].rdma_enable[3] || h->before[0].addr[3] != 0x7d984000 ||
	      h->before[0].pitch[3] != 4320 || h->before[0].src_size[3] != 0x09240438)) ||
	    h->before[0].roi != 0x09240438 || h->before[1].roi != 0x09240438 ||
	    (h->before[2].enable & ~GENMASK(12, 8)) != 1 ||
	    h->before[2].roi != 1080 || h->before[2].size1 != 2340 ||
	    h->before[2].addr[0] || h->before[2].pitch[0]) {
		ret = -EINVAL;
		goto out;
	}
	node = of_parse_phandle(h->dev->of_node, "gigaset,scanout-larb", 0);
	if (!node) {
		ret = -EINVAL;
		goto out;
	}
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev) {
		ret = -EPROBE_DEFER;
		goto out;
	}
	larb = &pdev->dev;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x14003000 || resource_size(res) != 0x1000) {
		ret = -EINVAL;
		goto out;
	}
	/* Functional SMI backend checks active ownership, mask, bank and ports. */
	ret = mtk_smi_rephone_larb_status(larb, &status);
	if (ret)
		goto out;
	/* Every subsequent failure may have changed inherited scanout. */
	changed = true;
	ret = rephone_native_engine_op(engines[0], 0, REPHONE_SCANOUT_STOP_INHERITED,
				      &h->before[0]);
	if (ret)
		goto out;
	for (i = 0; i < 3; i++) {
		ret = rephone_native_engine_op(engines[i], i, REPHONE_SCANOUT_STOP_ENGINE,
					      &h->before[i]);
		if (ret)
			goto out;
	}
	writel(0, h->regs + 0x000);
	if (readl(h->regs + 0x000)) {
		ret = -EIO;
		goto out;
	}
	ret = readl_poll_timeout(h->regs + 0x00c, status, !(status & BIT(31)), 1000, 100000);
	if (ret)
		goto out;
	deadline = ktime_get_ns() + 100000000;
	do {
		ret = mtk_smi_rephone_larb_status(larb, &status);
		if (ret)
			goto out;
		quiet = status ? 0 : quiet + 1;
		if (quiet == 5)
			break;
		usleep_range(1000, 1500);
	} while (ktime_get_ns() < deadline);
	if (quiet != 5) {
		ret = -ETIMEDOUT;
		goto out;
	}
	h->parked = true;
	dev_info(h->dev, "Inherited scanout parked before native route/timing startup\n");
out:
	h->result = ret;
	if (ret && changed) {
		/* No native writes are permitted after a partially failed boundary. */
		writel(0, h->regs + 0x000);
		h->recovering = true;
		dev_crit(h->dev, "Native handoff stop failed: %d; recovery reboot\n", ret);
		orderly_reboot();
	}
	for (i = 0; i < 3; i++)
		if (engines[i])
			put_device(engines[i]);
	if (larb)
		put_device(larb);
unlock:
	mutex_unlock(&h->lock);
	return ret;
}
/* Called after every native memory reader and DSI have stopped, with power held. */
static int rephone_native_handoff_drain(struct rephone_native_handoff *h)
{
	struct device_node *node;
	struct platform_device *pdev;
	u64 deadline;
	u32 status;
	unsigned int quiet = 0;
	int ret;

	if (!h)
		return -EPERM;
	mutex_lock(&h->lock);
	if (!h->native_active || !h->native_clocks || h->recovering) {
		ret = -EHOSTDOWN;
		goto unlock;
	}
	node = of_parse_phandle(h->dev->of_node, "gigaset,scanout-larb", 0);
	if (!node) {
		ret = -EINVAL;
		goto unlock;
	}
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev) {
		ret = -ENODEV;
		goto unlock;
	}
	deadline = ktime_get_ns() + 100000000;
	do {
		ret = mtk_smi_rephone_larb_status(&pdev->dev, &status);
		if (ret)
			break;
		quiet = status ? 0 : quiet + 1;
		if (quiet == 5)
			break;
		usleep_range(1000, 1500);
	} while (ktime_get_ns() < deadline);
	if (!ret && quiet != 5)
		ret = -ETIMEDOUT;
	put_device(&pdev->dev);
unlock:
	mutex_unlock(&h->lock);
	return ret;
}

static void rephone_native_handoff_abort(struct rephone_native_handoff *h)
{
	if (!h)
		return;
	mutex_lock(&h->lock);
	if (h->parked && !h->recovering) {
		h->recovering = true;
		h->result = -EIO;
		/* Native power-off may already have gated the DSI controller. */
		if (((h->engine_held && h->digital_held) || h->native_clocks) &&
		    pm_runtime_active(h->dev) && __clk_is_enabled(h->engine) &&
		    __clk_is_enabled(h->digital))
			writel(0, h->regs + 0x000);
		dev_crit(h->dev, "Native startup failed after handoff; recovery reboot\n");
		orderly_reboot();
	}
	mutex_unlock(&h->lock);
}
#else
static inline int rephone_native_handoff_init(struct device *dev, void __iomem *regs,
					    struct rephone_native_handoff **out)
{
	return of_property_read_bool(dev->of_node, "gigaset,native-scanout-handoff") ?
		-EOPNOTSUPP : 0;
}

static inline int rephone_native_handoff_park(struct rephone_native_handoff *h)
{
	return h ? -EOPNOTSUPP : 0;
}
static inline void rephone_native_handoff_abort(struct rephone_native_handoff *h)
{
}
static inline int rephone_native_handoff_get(struct rephone_native_handoff *h)
{
	return h ? -EOPNOTSUPP : 0;
}

static inline void rephone_native_handoff_put(struct rephone_native_handoff *h)
{
}

static inline void rephone_native_handoff_transfer(struct rephone_native_handoff *h)
{
}

static inline int rephone_native_handoff_drain(struct rephone_native_handoff *h)
{
	return -EOPNOTSUPP;
}
#endif
#endif
