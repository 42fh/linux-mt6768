// SPDX-License-Identifier: GPL-2.0-only
/* Bounded MT6768 resource/identity diagnostic. No firmware execution or TX. */
#include <linux/clk.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/sizes.h>

/*
 * The platform core powers CONN during genpd attachment before probe.
 * Hold the MCU in reset before registering the diagnostic driver.
 */
static struct reset_control *held_reset;
static struct device_node *held_node;

struct consys_diag {
	struct device *dev;
	void __iomem *mcu;
	void __iomem *misc;
	struct clk *clock;
	struct reset_control *reset;
	struct regulator_bulk_data rails[3];
	struct pinctrl *pinctrl;
	struct pinctrl_state *active;
	struct pinctrl_state *sleep;
	/* Serialize an identity cycle with readers of the previous result. */
	struct mutex lock;
	bool quarantined;
	unsigned int runs;
	u32 ip;
	u32 hw;
	u32 fw;
	int last_error;
};

/* On failed restoration keep the module/resources for inspection until reboot. */
static int diag_quarantine(struct consys_diag *d, int error)
{
	if (!d->quarantined) {
		d->quarantined = true;
		__module_get(THIS_MODULE);
	}
	dev_err(d->dev, "restoration failed (%d); quarantined until reboot\n", error);
	return error;
}

static int diag_cycle(struct consys_diag *d)
{
	bool rails = false, clock = false, pins = false, powered = false;
	int ret, cleanup;

	if (d->quarantined)
		return -EUCLEAN;
	ret = regulator_bulk_enable(ARRAY_SIZE(d->rails), d->rails);
	if (ret)
		return diag_quarantine(d, ret);
	rails = true;
	ret = clk_prepare_enable(d->clock);
	if (ret)
		goto restore;
	clock = true;
	ret = pinctrl_select_state(d->pinctrl, d->active);
	if (ret) {
		/* A failed state application may have changed some pins. */
		pins = true;
		goto restore;
	}
	pins = true;
	ret = reset_control_assert(d->reset);
	if (ret) {
		/* Do not power up if reset cannot be established. */
		goto restore;
	}
	ret = pm_runtime_resume_and_get(d->dev);
	if (ret < 0)
		goto restore;
	powered = true;
	/* The MCU stays in reset. No EMI mapping, MPU change, firmware or radio TX. */
	ret = readl_poll_timeout(d->misc + 0x10, d->ip, d->ip == 0x10020501, 20000, 200000);
	if (!ret) {
		d->hw = readl(d->mcu);
		d->fw = readl(d->mcu + 4);
	}
restore:
	if (powered) {
		cleanup = pm_runtime_put_sync_suspend(d->dev);
		if (cleanup < 0) {
			pm_runtime_get_noresume(d->dev);
			return diag_quarantine(d, cleanup);
		}
	}
	if (pins) {
		cleanup = pinctrl_select_state(d->pinctrl, d->sleep);
		if (cleanup)
			return diag_quarantine(d, cleanup);
	}
	if (clock)
		clk_disable_unprepare(d->clock);
	if (rails) {
		cleanup = regulator_bulk_disable(ARRAY_SIZE(d->rails), d->rails);
		if (cleanup)
			return diag_quarantine(d, cleanup);
	}
	return ret;
}

static ssize_t identity_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_diag *d = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&d->lock);
	ret = sysfs_emit(buf, "runs=%u error=%d quarantined=%u ip=%08x hw=%08x fw=%08x\n",
			 d->runs, d->last_error, d->quarantined, d->ip, d->hw, d->fw);
	mutex_unlock(&d->lock);
	return ret;
}
static DEVICE_ATTR_RO(identity);

static ssize_t run_store(struct device *dev, struct device_attribute *attr, const char *buf,
			 size_t count)
{
	struct consys_diag *d = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "identity"))
		return -EINVAL;
	if (!mutex_trylock(&d->lock))
		return -EBUSY;

	/* A failed restore may need to keep the resources until reboot. */
	if (!try_module_get(THIS_MODULE)) {
		mutex_unlock(&d->lock);
		return -ENODEV;
	}

	d->fw = 0;
	d->hw = 0;
	d->ip = 0;
	d->runs++;
	ret = diag_cycle(d);
	d->last_error = ret;
	dev_info(dev, "identity run=%u result=%d ip=%08x quarantined=%u\n",
		 d->runs, ret, d->ip, d->quarantined);
	mutex_unlock(&d->lock);
	module_put(THIS_MODULE);

	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_WO(run);

static struct attribute *diag_attrs[] = {
	&dev_attr_identity.attr,
	&dev_attr_run.attr,
	NULL,
};
ATTRIBUTE_GROUPS(diag);

static int consys_diag_probe(struct platform_device *pdev)
{
	struct consys_diag *d;
	struct device_node *node;
	struct reserved_mem *mem;
	int ret;

	d = devm_kzalloc(&pdev->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = &pdev->dev;
	mutex_init(&d->lock);
	d->mcu = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(d->mcu))
		return PTR_ERR(d->mcu);
	d->misc = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(d->misc))
		return PTR_ERR(d->misc);
	d->clock = devm_clk_get(d->dev, "reference");
	if (IS_ERR(d->clock))
		return dev_err_probe(d->dev, PTR_ERR(d->clock), "reference clock\n");
	if (clk_get_rate(d->clock) != 26000000)
		return dev_err_probe(d->dev, -EINVAL, "expected 26MHz reference\n");
	if (d->dev->of_node != held_node || !held_reset)
		return -ENODEV;
	d->reset = held_reset;
	d->rails[0].supply = "vcn18";
	d->rails[1].supply = "vcn28";
	d->rails[2].supply = "vcn33";
	ret = devm_regulator_bulk_get(d->dev, ARRAY_SIZE(d->rails), d->rails);
	if (ret)
		return dev_err_probe(d->dev, ret, "radio supplies\n");
	ret = regulator_set_voltage(d->rails[2].consumer, 3300000, 3300000);
	if (ret)
		return dev_err_probe(d->dev, ret, "VCN33 voltage constraint\n");
	d->pinctrl = devm_pinctrl_get(d->dev);
	if (IS_ERR(d->pinctrl))
		return dev_err_probe(d->dev, PTR_ERR(d->pinctrl), "radio pins\n");
	d->active = pinctrl_lookup_state(d->pinctrl, "active");
	if (IS_ERR(d->active))
		return PTR_ERR(d->active);
	d->sleep = pinctrl_lookup_state(d->pinctrl, "sleep");
	if (IS_ERR(d->sleep))
		return PTR_ERR(d->sleep);
	ret = pinctrl_select_state(d->pinctrl, d->sleep);
	if (ret)
		return dev_err_probe(d->dev, ret, "initial idle pins\n");
	node = of_parse_phandle(d->dev->of_node, "memory-region", 0);
	if (!node)
		return -EINVAL;
	mem = of_reserved_mem_lookup(node);
	of_node_put(node);
	if (!mem || mem->size != SZ_4M || !IS_ALIGNED(mem->base, SZ_16M) ||
	    mem->base < 0x40000000 || mem->base + mem->size > 0xc0000000)
		return dev_err_probe(d->dev, -EINVAL, "invalid reserved firmware memory\n");
	platform_set_drvdata(pdev, d);
	ret = devm_pm_runtime_set_active_enabled(d->dev);
	if (ret)
		return ret;
	/* Platform bus attached CONN. Balance it to idle without touching radio MMIO. */
	pm_runtime_get_noresume(d->dev);
	ret = pm_runtime_put_sync_suspend(d->dev);
	if (ret < 0)
		return dev_err_probe(d->dev, ret, "initial CONN idle\n");
	dev_info(d->dev, "resources ready; MCU/firmware inactive; identity trigger required\n");
	return 0;
}

static const struct of_device_id consys_diag_of_match[] = {
	{ .compatible = "mediatek,mt6768-consys-diagnostic" },
	{ }
};
MODULE_DEVICE_TABLE(of, consys_diag_of_match);

static struct platform_driver consys_diag_driver = {
	.probe = consys_diag_probe,
	.driver = {
		.name = "rephone-consys-diagnostic",
		.of_match_table = consys_diag_of_match,
		.dev_groups = diag_groups,
		.suppress_bind_attrs = true,
	},
};

static int __init consys_diag_init(void)
{
	struct platform_device *pdev;
	struct device_node *other;
	int ret;

	held_node = of_find_compatible_node(NULL, NULL, "mediatek,mt6768-consys-diagnostic");
	if (!held_node)
		return -ENODEV;
	other = of_find_compatible_node(of_node_get(held_node), NULL,
					"mediatek,mt6768-consys-diagnostic");
	if (other) {
		of_node_put(other);
		ret = -EINVAL;
		goto put_node;
	}
	pdev = of_find_device_by_node(held_node);
	if (!pdev) {
		ret = -ENODEV;
		goto put_node;
	}
	held_reset = reset_control_get_exclusive(&pdev->dev, "mcu");
	put_device(&pdev->dev);
	if (IS_ERR(held_reset)) {
		ret = PTR_ERR(held_reset);
		held_reset = NULL;
		goto put_node;
	}
	ret = reset_control_assert(held_reset);
	if (ret)
		goto put_reset;
	ret = platform_driver_register(&consys_diag_driver);
	if (!ret)
		return 0;
put_reset:
	reset_control_put(held_reset);
	held_reset = NULL;
put_node:
	of_node_put(held_node);
	held_node = NULL;
	return ret;
}

static void __exit consys_diag_exit(void)
{
	platform_driver_unregister(&consys_diag_driver);
	/* Leave MCU reset asserted with CONN off; never start it during teardown. */
	reset_control_put(held_reset);
	held_reset = NULL;
	of_node_put(held_node);
	held_node = NULL;
}

module_init(consys_diag_init);
module_exit(consys_diag_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Bounded Rephone MT6768 CONSYS identity diagnostic");
