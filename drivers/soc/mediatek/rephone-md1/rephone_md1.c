// SPDX-License-Identifier: GPL-2.0-only
/* Rephone MT6768 modem transport for the staged UART boot chain.
 * AP register offsets follow vendor eccci/mt6768/ccif_hif_platform.h.
 */
#include <crypto/sha2.h>
#include <linux/module.h>
#include <linux/kthread.h>
#include <linux/sched/task.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/suspend.h>

enum md1_sleep_state {
	MD1_RUNNING, MD1_REQUEST, MD1_PARKED, MD1_INTERRUPTED, MD1_BUSY,
};

struct md1_speech;
struct md1 {
	struct platform_device *pdev;
	struct task_struct *worker;
	struct socket *fs, *at;
	struct clk_bulk_data *clocks;
	struct regulator *supply;
	void __iomem *spm, *ap;
	int count, irq0, irq1;
	struct notifier_block pm;
	bool audio_feature;
	struct mutex speech_lock;
	struct md1_speech *speech;
	atomic_t sleep;
	wait_queue_head_t gate;
};

#include "power_sequence.h"

static int md1_worker(void *arg)
{
	struct md1 *md = arg;
	int ret = md1_run(md);

	mutex_lock(&md->speech_lock);
	md->speech->online = false;
	mutex_unlock(&md->speech_lock);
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

/* Stop at a frame boundary BEFORE freezing the socket servers. The
 * device callback alone would be too late for a pending FS exchange.
 * The PM notifier chain rolls back earlier clients on prepare failure,
 * but the failing client must undo its own request.
 */
static void md1_unpark(struct md1 *md)
{
	atomic_set_release(&md->sleep, MD1_RUNNING);
	wake_up_all(&md->gate);
}

static int md1_prepare(struct notifier_block *nb, unsigned long action, void *arg)
{
	struct md1 *md = container_of(nb, struct md1, pm);

	switch (action) {
	case PM_SUSPEND_PREPARE:
		if (atomic_cmpxchg(&md->sleep, MD1_RUNNING, MD1_REQUEST) != MD1_RUNNING)
			return notifier_from_errno(-EBUSY);
		if (!wait_event_timeout(md->gate,
					atomic_read(&md->sleep) != MD1_REQUEST,
					msecs_to_jiffies(500)) ||
		    atomic_read_acquire(&md->sleep) != MD1_PARKED) {
			md1_unpark(md);
			return notifier_from_errno(-EBUSY);
		}
		break;
	case PM_POST_SUSPEND:
		md1_unpark(md);
		break;
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		return notifier_from_errno(-EBUSY);
	}
	return NOTIFY_OK;
}

static void md1_unregister_pm(void *arg)
{
	struct md1 *md = arg;

	unregister_pm_notifier(&md->pm);
	md1_unpark(md);
}

static int md1_suspend(struct device *dev)
{
	struct md1 *md = dev_get_drvdata(dev);
	int ret;

	if (atomic_read_acquire(&md->sleep) != MD1_PARKED)
		return -EBUSY;
	ret = enable_irq_wake(md->irq0);
	if (ret)
		return ret;
	ret = enable_irq_wake(md->irq1);
	if (ret) {
		disable_irq_wake(md->irq0);
		return ret;
	}
	dev_info(dev, "MD1 parked, CCIF wake armed\n");
	return 0;
}

static int md1_resume(struct device *dev)
{
	struct md1 *md = dev_get_drvdata(dev);
	int ret = disable_irq_wake(md->irq1);
	int other = disable_irq_wake(md->irq0);

	return ret ?: other;
}

static DEFINE_SIMPLE_DEV_PM_OPS(md1_pm, md1_suspend, md1_resume);

/* Only the pinned speech profiles are accepted. No raw CCIF access. */
static ssize_t speech_params_write(struct file *file, struct kobject *kobj,
				   const struct bin_attribute *attr,
				   char *buf, loff_t off, size_t count)
{
	static const u8 expected[] = {
		0xb6, 0x78, 0x60, 0x18, 0x91, 0x4e, 0x44, 0xd2,
		0x66, 0xbf, 0x70, 0xfc, 0x17, 0xe8, 0xf8, 0xb3,
		0xb0, 0xb6, 0xb1, 0xeb, 0xde, 0x75, 0xb2, 0x5a,
		0xec, 0xb2, 0xb6, 0x0d, 0xd6, 0x4a, 0x0c, 0x9b
	};
	static const u8 handsfree[] = {
		0x15, 0x4e, 0x78, 0x58, 0xe8, 0x7e, 0x46, 0x50,
		0x2d, 0x6a, 0x8f, 0xa2, 0xd5, 0xbc, 0x34, 0xd0,
		0x6b, 0xef, 0x76, 0x50, 0x89, 0x8b, 0x77, 0x4e,
		0x7a, 0x7e, 0x57, 0xc4, 0xb3, 0xe4, 0x18, 0x7e,
	};
	static const u8 bluetooth[] = {
		0xe8, 0xff, 0xf7, 0x29, 0xb7, 0xfe, 0xa3, 0x3d,
		0x6a, 0xbe, 0x9d, 0xac, 0x30, 0x46, 0x77, 0xb3,
		0x79, 0x90, 0x86, 0xf6, 0x5d, 0xa5, 0xfa, 0xda,
		0xf9, 0x1d, 0xb7, 0x41, 0xf0, 0xcf, 0x9a, 0xc5,
	};
	struct md1 *md = dev_get_drvdata(kobj_to_dev(kobj));
	bool speaker, bt;
	u8 digest[SHA256_DIGEST_SIZE];

	if (off || count != SPH_PARAMS)
		return -EINVAL;
	sha256(buf, count, digest);
	speaker = !memcmp(digest, handsfree, sizeof(handsfree));
	bt = !memcmp(digest, bluetooth, sizeof(bluetooth));
	if (!bt && !speaker && memcmp(digest, expected, sizeof(expected)))
		return -EINVAL;
	mutex_lock(&md->speech_lock);
	if (!md->speech->online || md->speech->phase != SPH_IDLE) {
		mutex_unlock(&md->speech_lock);
		return -EBUSY;
	}
	if (bt) {
		memcpy(md->speech->bluetooth, buf, count);
		md->speech->bt_loaded = true;
	} else if (speaker) {
		memcpy(md->speech->handsfree, buf, count);
		md->speech->speaker_loaded = true;
	} else {
		memcpy(md->speech->params, buf, count);
		md->speech->loaded = true;
	}
	mutex_unlock(&md->speech_lock);
	return count;
}

static const BIN_ATTR_WO(speech_params, SPH_PARAMS);

static ssize_t speech_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct md1 *md = dev_get_drvdata(dev);
	struct md1_speech *s = md->speech;
	ssize_t ret;

	mutex_lock(&md->speech_lock);
	ret = sysfs_emit(buf,
			 "online=%u loaded=%u phase=%u tx=%u rx=%u ack=%04x timeouts=%u codecs=%u errors=%u speaker_loaded=%u bt_loaded=%u\n",
			 s->online, s->loaded, s->phase, s->tx, s->rx, s->last_ack,
			 s->timeouts, s->codecs, s->errors, s->speaker_loaded, s->bt_loaded);
	mutex_unlock(&md->speech_lock);
	return ret;
}

static ssize_t speech_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct md1 *md = dev_get_drvdata(dev);
	enum md1_sph_route route;
	bool on = true;
	int ret;

	if (sysfs_streq(buf, "gen93-receiver"))
		route = SPH_RECEIVER;
	else if (sysfs_streq(buf, "gen93-speaker"))
		route = SPH_SPEAKER;
	else if (sysfs_streq(buf, "gen93-bt"))
		route = SPH_BT;
	else if (sysfs_streq(buf, "off"))
		on = false;
	else
		return -EINVAL;
	mutex_lock(&md->speech_lock);
	if (atomic_read(&md->sleep) != MD1_RUNNING)
		ret = -EBUSY;
	else if (on)
		ret = md1_sph_start(md->speech, ktime_get_ns(), route);
	else
		ret = md1_sph_request(md->speech, ktime_get_ns(), false);
	mutex_unlock(&md->speech_lock);
	if (ret)
		return ret;
	return count;
}

static DEVICE_ATTR_ADMIN_RW(speech);

static struct attribute *md1_attrs[] = {
	&dev_attr_speech.attr,
	NULL,
};

static const struct bin_attribute *const md1_bin_attrs[] = {
	&bin_attr_speech_params, NULL,
};

static const struct attribute_group md1_group = {
	.attrs = md1_attrs,
	.bin_attrs = md1_bin_attrs,
};

static const struct attribute_group *md1_groups[] = { &md1_group, NULL };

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
	md->speech = devm_kzalloc(&pdev->dev, sizeof(*md->speech), GFP_KERNEL);
	if (!md->speech)
		return -ENOMEM;
	md->supply = devm_regulator_get(&pdev->dev, "vmodem");
	if (IS_ERR(md->supply))
		return dev_err_probe(&pdev->dev, PTR_ERR(md->supply), "VMODEM lookup\n");

	mutex_init(&md->speech_lock);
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

	init_waitqueue_head(&md->gate);
	md->pm.notifier_call = md1_prepare;
	ret = register_pm_notifier(&md->pm);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&pdev->dev, md1_unregister_pm, md);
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
		.dev_groups = md1_groups,
		.pm = pm_sleep_ptr(&md1_pm),
		.name = "rephone-md1",
		.of_match_table = rephone_ccif_match,
	},
};
module_platform_driver(rephone_ccif_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Rephone MT6768 staged MD1 CCIF and CLDMA transport");
