/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_CODEC_OWNER_H
#define REPHONE_CODEC_OWNER_H

#include <linux/capability.h>
#include <linux/cred.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

int rephone_codec_enter(void);
void rephone_codec_lock_cleanup(void);
void rephone_codec_leave(bool unsafe);

/* Local qualification policy for both engines. Keep device ACLs in
 * addition to these checks. No writable parameter or namespace-relative UID.
 */
static bool desktop;
module_param(desktop, bool, 0);
MODULE_PARM_DESC(desktop, "Allow the enrolled local desktop user");

static bool codec_board_allowed(void)
{
	const char *serial;

	return of_machine_is_compatible("gigaset,rephone") &&
	       !of_property_read_string(of_root, "serial-number", &serial) &&
	       !strcmp(serial, "REPHONE_UART");
}

static bool codec_open_allowed(void)
{
	return (desktop && uid_eq(current_euid(), KUIDT_INIT(1000))) ||
	       capable(CAP_SYS_ADMIN);
}

/* One DT instance per module. Never publish the node until probe has
 * acquired its register window and enabled the runtime PM link to SMI.
 */
static struct platform_device *engine;
static void __iomem *engine_base;

static int codec_bind(struct platform_device *pdev)
{
	int ret;

	if (!pdev->dev.pm_domain)
		return -ENODEV;
	engine_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(engine_base))
		return PTR_ERR(engine_base);
	ret = pm_runtime_set_active(&pdev->dev);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(&pdev->dev);
	if (ret) {
		pm_runtime_set_suspended(&pdev->dev);
		return ret;
	}
	engine = pdev;
	return 0;
}

static int codec_resume(struct device *larb)
{
	int ret;

	ret = pm_runtime_resume_and_get(&engine->dev);
	if (ret < 0)
		return ret;
	if (!pm_runtime_active(larb) ||
	    !atomic_read(&larb->power.usage_count)) {
		pm_runtime_put_sync_suspend(&engine->dev);
		return -EIO;
	}
	return 0;
}

static int codec_suspend(struct device *larb)
{
	int ret, put;

	/* The IOMMU device link releases its supplier asynchronously.
	 * Hold one extra reference until the engine is down. Complete
	 * supplier suspension synchronously before checking isolation.
	 */
	pm_runtime_get_noresume(larb);
	ret = pm_runtime_put_sync_suspend(&engine->dev);
	put = pm_runtime_put_sync_suspend(larb);
	if (ret < 0 || put < 0 || !pm_runtime_suspended(&engine->dev))
		return -EIO;
	return 0;
}
#endif
