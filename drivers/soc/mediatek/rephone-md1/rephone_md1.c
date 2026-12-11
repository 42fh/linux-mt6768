// SPDX-License-Identifier: GPL-2.0-only
/* Rephone MT6768 modem transport for the staged UART boot chain.
 * AP register offsets follow vendor eccci/mt6768/ccif_hif_platform.h.
 */
#include <linux/module.h>
#include <linux/kthread.h>
#include <linux/sched/task.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include "power_sequence.h"

struct md1 {
	struct platform_device *pdev;
	struct task_struct *worker;
	struct socket *fs, *at;
	struct clk_bulk_data *clocks;
	void __iomem *spm, *ap;
	int count, irq0, irq1;
};

static int md1_worker(void *arg)
{
	struct md1 *md = arg;
	int ret = md1_run(md->pdev, md->clocks, md->count, md->spm, md->ap,
			  md->irq0, md->irq1, md->fs, md->at);

	kernel_sock_shutdown(md->at, SHUT_RDWR);
	kernel_sock_shutdown(md->fs, SHUT_RDWR);
	if (ret)
		dev_err(&md->pdev->dev, "MD1 transport exited with %d\n", ret);
	else
		dev_info(&md->pdev->dev, "MD1 powered off\n");
	return ret;
}

static void md1_release_port(void *port)
{
	sock_release(port);
}

static void md1_stop_worker(struct platform_device *pdev)
{
	struct md1 *md = platform_get_drvdata(pdev);
	if (md->worker) {
		kthread_stop_put(md->worker);
		md->worker = NULL;
	}
}

static int md1_suspend(struct device *dev)
{
	/* No suspend/resume handshake with MD1 is qualified. */
	return -EBUSY;
}
static DEFINE_SIMPLE_DEV_PM_OPS(md1_pm, md1_suspend, NULL);

static int rephone_ccif_probe(struct platform_device *pdev)
{
	struct md1 *md;
	struct device_node *chosen, *root;
	const char *serial;
	u32 handoff[14];
	const u32 expected[] = { 1, 3,		0, 0xae000000, 0, 0x7e00000,
				 0, 0x6c000000, 0, 0x900000,   0, 0x78000000,
				 0, 0x1600000 };
	struct clk_bulk_data *clocks;
	struct resource *res;
	void __iomem *ap, *spm;
	int count, irq0, irq1, ret;

	root = of_find_node_by_path("/");
	ret = of_property_read_string(root, "serial-number", &serial);
	if (ret || strcmp(serial, "REPHONE_UART")) {
		of_node_put(root);
		return -ENODEV;
	}
	of_node_put(root);
	chosen = of_find_node_by_path("/chosen");
	ret = of_property_count_u32_elems(chosen, "rephone,md1-staged-v1");
	if (ret == 14)
		ret = of_property_read_u32_array(
			chosen, "rephone,md1-staged-v1", handoff, 14);
	else
		ret = -EINVAL;
	of_node_put(chosen);
	if (ret || memcmp(handoff, expected, sizeof(expected)))
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "missing validated MD1 handoff\n");
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x10209000 || resource_size(res) != 0x1000)
		return -EINVAL;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!res || res->start != 0x1020a000 || resource_size(res) != 0x1000)
		return -EINVAL;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (!res || res->start != 0x10014000 || resource_size(res) != 0x1000)
		return -EINVAL;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (!res || res->start != 0x1021b000 || resource_size(res) != 0x1000)
		return -EINVAL;
	/* Map only AP registers; do not touch the powered-off MD register window. */
	ap = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ap))
		return PTR_ERR(ap);
	count = devm_clk_bulk_get_all(&pdev->dev, &clocks);
	if (count < 0)
		return dev_err_probe(&pdev->dev, count, "clock lookup\n");
	if (count != 7)
		return dev_err_probe(
			&pdev->dev, -EINVAL,
			"expected six CCIF clocks and CLDMA BCLK\n");
	irq0 = platform_get_irq(pdev, 0);
	if (irq0 < 0)
		return irq0;
	irq1 = platform_get_irq(pdev, 1);
	if (irq1 < 0)
		return irq1;
	spm = devm_ioremap(&pdev->dev, 0x10006000, 0x1000);
	if (!spm)
		return -ENOMEM;
	md = devm_kzalloc(&pdev->dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;
	md->pdev = pdev;
	md->clocks = clocks;
	md->count = count;
	md->spm = spm;
	md->ap = ap;
	md->irq0 = irq0;
	md->irq1 = irq1;
	platform_set_drvdata(pdev, md);
	/* Resolve the two root-only sockets in the loader's mount namespace.
	 * The worker cannot see the service's /run after switch_root.
	 * AT requests remain queued until the modem completes HS2.
	 */
	ret = md1_port_connect(&md->fs, false);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "filesystem port\n");
	ret = devm_add_action_or_reset(&pdev->dev, md1_release_port, md->fs);
	if (ret)
		return ret;
	ret = md1_port_connect(&md->at, true);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "AT port\n");
	ret = devm_add_action_or_reset(&pdev->dev, md1_release_port, md->at);
	if (ret)
		return ret;

	md->worker = kthread_create(md1_worker, md, "rephone-md1");
	if (IS_ERR(md->worker))
		return PTR_ERR(md->worker);
	/* Keep a reference even if firmware startup fails before remove. */
	get_task_struct(md->worker);
	wake_up_process(md->worker);
	return 0;
}

static const struct of_device_id rephone_ccif_match[] = {
	{ .compatible = "gigaset,rephone-md1" },
	{}
};
MODULE_DEVICE_TABLE(of, rephone_ccif_match);
static struct platform_driver rephone_ccif_driver = {
	.probe = rephone_ccif_probe,
	.remove = md1_stop_worker,
	.shutdown = md1_stop_worker,
	.driver = {
		.pm = pm_sleep_ptr(&md1_pm),
		.name = "rephone-md1",
		.of_match_table = rephone_ccif_match,
	},
};
module_platform_driver(rephone_ccif_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Rephone MT6768 staged MD1 CCIF and CLDMA transport");
