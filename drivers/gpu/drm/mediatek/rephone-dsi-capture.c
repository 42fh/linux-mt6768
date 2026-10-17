// SPDX-License-Identifier: GPL-2.0-only
/* Boot-time capture plus explicit one-shot DSI pause/native PHY test. */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/ktime.h>
#include <linux/phy/phy.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

static const u32 rephone_dsi_offsets[] = {
	0x000, 0x008, 0x010, 0x014, 0x018, 0x01c,
	0x020, 0x024, 0x028, 0x02c, 0x030, 0x038,
	0x050, 0x054, 0x058, 0x05c, 0x064,
	0x104, 0x108, 0x110, 0x114, 0x118, 0x11c,
};

/* Temporary one-shot native PHY test, under the capture driver's clock holds. */
#define REPHONE_DSI_START 0x000
#define REPHONE_DSI_INTSTA 0x00c
#define REPHONE_DSI_BUSY BIT(31)

struct rephone_dsi_native {
	void __iomem *regs;
	struct clk *hs;
	struct phy *phy;
	struct mutex lock;
	u32 inherited[ARRAY_SIZE(rephone_dsi_offsets)];
	bool attempted;
	bool powered;
	bool recovering;
	int result;
	bool cycle_attempted;
	bool cycle_restored;
	int cycle_result;
	u32 off_pll_count;
	u32 off_ref_count;
	u64 off_ns;
	u64 restored_ns;
};

static int rephone_dsi_native_run(struct device *dev, struct rephone_dsi_native *test)
{
	u32 status;
	unsigned int i;
	int ret;

	if (test->attempted)
		return -EALREADY;
	test->attempted = true;

	/* Refuse changed firmware configuration before the first register write. */
	for (i = 0; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		if (readl(test->regs + rephone_dsi_offsets[i]) != test->inherited[i])
			return -EAGAIN;
	if (test->inherited[0] != 1)
		return -EINVAL;

	writel(0, test->regs + REPHONE_DSI_START);
	ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				 !(status & REPHONE_DSI_BUSY), 1000, 100000);
	if (ret) {
		/* Analog state was never touched; restart the same transport. */
		writel(1, test->regs + REPHONE_DSI_START);
		return ret;
	}
	dev_info(dev, "Native PHY test: DSI stopped and idle\n");

	ret = clk_set_rate(test->hs, 1010000000);
	if (ret)
		goto restore_transport;
	ret = phy_init(test->phy);
	if (ret)
		goto restore_transport;
	ret = phy_power_on(test->phy);
	if (ret) {
		phy_exit(test->phy);
		test->recovering = true;
		dev_crit(dev, "Native PHY test failed %d; requesting recovery reboot\n", ret);
		orderly_reboot();
		return ret;
	}
	test->powered = true;
	dev_info(dev, "Native PHY test: power-on returned, logical rate %lu Hz\n",
		 clk_get_rate(test->hs));

	/* Keep the PHY owned while inherited scanout uses it; do not power it off. */
	writel(0, test->regs + REPHONE_DSI_START);
	writel(1, test->regs + REPHONE_DSI_START);
	dev_info(dev, "Native PHY test: retained DSI transport restarted\n");
	return 0;

restore_transport:
	writel(1, test->regs + REPHONE_DSI_START);
	return ret;
}

/* Diagnostic only: no PHY register access while its reference is gated. */
static int rephone_dsi_native_cycle(struct device *dev,
				    struct rephone_dsi_native *test)
{
	struct clk *reference = clk_get_parent(test->hs);
	u32 status;
	unsigned int i;
	int ret, outcome = 0;

	if (test->cycle_attempted)
		return -EALREADY;
	if (!test->powered || test->recovering || test->result)
		return -EINVAL;
	if (!reference || __clk_get_enable_count(test->hs) != 1 ||
	    __clk_get_enable_count(reference) != 2)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		if (readl(test->regs + rephone_dsi_offsets[i]) != test->inherited[i])
			return -EAGAIN;

	test->cycle_attempted = true;
	writel(0, test->regs + REPHONE_DSI_START);
	ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				 !(status & REPHONE_DSI_BUSY), 1000, 100000);
	if (ret) {
		writel(1, test->regs + REPHONE_DSI_START);
		return ret;
	}

	ret = phy_power_off(test->phy);
	if (ret)
		goto recover;
	test->powered = false;
	/* CCF software counts only; do not inspect the powered-down PHY MMIO. */
	test->off_pll_count = __clk_get_enable_count(test->hs);
	test->off_ref_count = __clk_get_enable_count(reference);
	test->off_ns = ktime_get_ns();
	dev_info(dev, "Native PHY cycle: off counts PLL=%u reference=%u\n",
		 test->off_pll_count, test->off_ref_count);
	if (test->off_pll_count || test->off_ref_count)
		outcome = -EBUSY;
	usleep_range(20000, 21000);

	/* Always try to restore our ownership, even after an unexpected off count. */
	ret = phy_power_on(test->phy);
	if (ret)
		goto recover;
	test->powered = true;
	if (__clk_get_enable_count(test->hs) != 1 ||
	    __clk_get_enable_count(reference) != 2) {
		ret = -EBUSY;
		goto recover;
	}
	writel(0, test->regs + REPHONE_DSI_START);
	writel(1, test->regs + REPHONE_DSI_START);
	test->restored_ns = ktime_get_ns();
	test->cycle_restored = true;
	dev_info(dev, "Native PHY cycle: retained transport restored\n");
	return outcome;

recover:
	test->recovering = true;
	dev_crit(dev, "Native PHY cycle failed %d; transport stopped, requesting reboot\n", ret);
	orderly_reboot();
	return ret;
}

static ssize_t native_phy_cycle_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	bool start;
	int ret;

	ret = kstrtobool(buf, &start);
	if (ret || !start)
		return -EINVAL;
	mutex_lock(&test->lock);
	ret = rephone_dsi_native_cycle(dev, test);
	if (ret != -EALREADY)
		test->cycle_result = ret;
	mutex_unlock(&test->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(native_phy_cycle);

static ssize_t native_phy_cycle_state_show(struct device *dev,
					  struct device_attribute *attr, char *buf)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	ssize_t length;

	mutex_lock(&test->lock);
	length = sysfs_emit(buf,
		"attempted=%u restored=%u result=%d off_pll=%u off_ref=%u off_ns=%llu restored_ns=%llu\n",
		test->cycle_attempted, test->cycle_restored, test->cycle_result,
		test->off_pll_count, test->off_ref_count,
		test->off_ns, test->restored_ns);
	mutex_unlock(&test->lock);
	return length;
}
static DEVICE_ATTR_RO(native_phy_cycle_state);

static ssize_t native_phy_test_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	bool start;
	int ret;

	ret = kstrtobool(buf, &start);
	if (ret || !start)
		return -EINVAL;
	mutex_lock(&test->lock);
	ret = rephone_dsi_native_run(dev, test);
	if (ret != -EALREADY)
		test->result = ret;
	mutex_unlock(&test->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(native_phy_test);

static ssize_t native_phy_state_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	ssize_t length;

	mutex_lock(&test->lock);
	length = sysfs_emit(buf, "attempted=%u powered=%u recovering=%u result=%d\n",
			    test->attempted, test->powered, test->recovering, test->result);
	mutex_unlock(&test->lock);
	return length;
}
static DEVICE_ATTR_RO(native_phy_state);

static struct attribute *rephone_dsi_native_attrs[] = {
	&dev_attr_native_phy_test.attr,
	&dev_attr_native_phy_state.attr,
	&dev_attr_native_phy_cycle.attr,
	&dev_attr_native_phy_cycle_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(rephone_dsi_native);

static void rephone_dsi_put_runtime(void *data)
{
	pm_runtime_put_sync(data);
}

static int rephone_dsi_capture_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk *engine, *digital;
	struct rephone_dsi_native *test;
	u32 first[ARRAY_SIZE(rephone_dsi_offsets)];
	void __iomem *regs;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("gigaset,rephone"))
		return -ENODEV;

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	test = devm_kzalloc(dev, sizeof(*test), GFP_KERNEL);
	if (!test)
		return -ENOMEM;
	test->regs = regs;
	mutex_init(&test->lock);
	test->hs = devm_clk_get(dev, "hs");
	if (IS_ERR(test->hs))
		return PTR_ERR(test->hs);
	test->phy = devm_phy_get(dev, "dphy");
	if (IS_ERR(test->phy))
		return PTR_ERR(test->phy);
	platform_set_drvdata(pdev, test);

	/* Platform core attaches the DISP domain before calling this probe. */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Cannot hold display power domain\n");
	ret = devm_add_action_or_reset(dev, rephone_dsi_put_runtime, dev);
	if (ret)
		return ret;

	/* Retain both clocks until removal; never enable the HS PLL during probe. */
	engine = devm_clk_get_enabled(dev, "engine");
	if (IS_ERR(engine))
		return dev_err_probe(dev, PTR_ERR(engine), "Cannot hold DSI engine clock\n");
	digital = devm_clk_get_enabled(dev, "digital");
	if (IS_ERR(digital))
		return dev_err_probe(dev, PTR_ERR(digital), "Cannot hold DSI digital clock\n");
	if (clk_get_rate(engine) != 273000000 || clk_get_rate(digital) != 273000000)
		return dev_err_probe(dev, -EINVAL, "Unexpected inherited DSI clock rates\n");

	dev_info(dev, "Inherited DSI clocks: engine %lu digital %lu Hz\n",
		 clk_get_rate(engine), clk_get_rate(digital));
	/* Exclude interrupt status, RX/ack and changing frame/status registers. */
	for (i = 0; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		first[i] = readl(regs + rephone_dsi_offsets[i]);
	for (i = 0; i < ARRAY_SIZE(rephone_dsi_offsets); i++) {
		u32 value = readl(regs + rephone_dsi_offsets[i]);

		if (value != first[i])
			return dev_err_probe(dev, -EAGAIN,
					     "DSI configuration changed at %#x\n",
					     rephone_dsi_offsets[i]);
	}
	memcpy(test->inherited, first, sizeof(first));
	for (i = 0; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		dev_info(dev, "Inherited DSI register %#x: %#x\n",
			 rephone_dsi_offsets[i], first[i]);

	return 0;
}

static const struct of_device_id rephone_dsi_capture_match[] = {
	{ .compatible = "gigaset,rephone-dsi-state-capture" },
	{ }
};
MODULE_DEVICE_TABLE(of, rephone_dsi_capture_match);

static struct platform_driver rephone_dsi_capture_driver = {
	.probe = rephone_dsi_capture_probe,
	.driver = {
		.name = "rephone-dsi-state-capture",
		.of_match_table = rephone_dsi_capture_match,
		.dev_groups = rephone_dsi_native_groups,
		/* Unbinding could gate clocks still used by inherited scanout. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(rephone_dsi_capture_driver);

MODULE_DESCRIPTION("Temporary Rephone inherited DSI timing capture");
MODULE_LICENSE("GPL");
