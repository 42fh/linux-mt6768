// SPDX-License-Identifier: GPL-2.0-only
/* MT6768 GPS byte stream over the MediaTek WMT/STP transport. */
#include <linux/gnss.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#include "stp_exp.h"
#include "wmt_exp.h"

/* STP exposes a single GPS callback without a context argument. */
static DEFINE_MUTEX(receiver_lock);
static struct gnss_device *receiver;
static bool running;
static bool failed_stop;

static void receive(struct work_struct *work)
{
	u8 bytes[512];
	int count;

	while (READ_ONCE(running)) {
		count = mtk_wcn_stp_receive_data(bytes, sizeof(bytes), GPS_TASK_INDX);
		if (count <= 0)
			break;
		gnss_insert_raw(receiver, bytes, count);
	}
}
static DECLARE_WORK(receive_work, receive);

static void rx_ready(void)
{
	if (READ_ONCE(running))
		schedule_work(&receive_work);
}

static void stop_receiver(struct gnss_device *gdev)
{
	WRITE_ONCE(running, false);
	mtk_wcn_stp_register_event_cb(GPS_TASK_INDX, NULL);
	cancel_work_sync(&receive_work);
	gpiod_set_value_cansleep(gnss_get_drvdata(gdev), 0);
	if (!mtk_wcn_wmt_func_off(WMTDRV_TYPE_GPS)) {
		failed_stop = true;
		dev_err(&gdev->dev, "WMT GPS stop failed; reboot required\n");
		return;
	}
	module_put(THIS_MODULE);
}

static int start_receiver(struct gnss_device *gdev)
{
	int ret;

	if (failed_stop)
		return -EIO;
	if (!try_module_get(THIS_MODULE))
		return -ENODEV;
	/* STP admits frames only while the channel callback is registered. */
	ret = mtk_wcn_stp_register_event_cb(GPS_TASK_INDX, rx_ready);
	if (ret) {
		module_put(THIS_MODULE);
		return ret;
	}
	gpiod_set_value_cansleep(gnss_get_drvdata(gdev), 1);
	if (!mtk_wcn_wmt_func_on(WMTDRV_TYPE_GPS)) {
		gpiod_set_value_cansleep(gnss_get_drvdata(gdev), 0);
		mtk_wcn_stp_register_event_cb(GPS_TASK_INDX, NULL);
		module_put(THIS_MODULE);
		return -EIO;
	}
	if (!mtk_wcn_stp_is_ready()) {
		stop_receiver(gdev);
		return -EIO;
	}
	WRITE_ONCE(running, true);
	rx_ready();
	return 0;
}

static int write_receiver(struct gnss_device *gdev, const u8 *buf, size_t count)
{
	/* The legacy API copies the payload into its transport buffer. */
	int sent = mtk_wcn_stp_send_data((u8 *)buf, count, GPS_TASK_INDX);

	return sent ? sent : -EAGAIN;
}

static const struct gnss_operations receiver_ops = {
	.open = start_receiver,
	.close = stop_receiver,
	.write_raw = write_receiver,
};

static int rephone_gnss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_desc *lna;
	int ret;

	lna = devm_gpiod_get(dev, "lna-enable", GPIOD_OUT_LOW);
	if (IS_ERR(lna))
		return dev_err_probe(dev, PTR_ERR(lna), "cannot request GNSS LNA enable\n");

	guard(mutex)(&receiver_lock);
	if (receiver || failed_stop)
		return -EBUSY;

	receiver = gnss_allocate_device(dev);
	if (!receiver)
		return -ENOMEM;
	gnss_set_drvdata(receiver, lna);
	receiver->type = GNSS_TYPE_MTK;
	receiver->ops = &receiver_ops;
	ret = gnss_register_device(receiver);
	if (ret) {
		gnss_put_device(receiver);
		receiver = NULL;
	}
	return ret;
}

static void rephone_gnss_remove(struct platform_device *pdev)
{
	guard(mutex)(&receiver_lock);
	gnss_deregister_device(receiver);
	gnss_put_device(receiver);
	receiver = NULL;
}

static const struct of_device_id rephone_gnss_of_match[] = {
	{ .compatible = "mediatek,mt6768-gnss" },
	{ }
};
MODULE_DEVICE_TABLE(of, rephone_gnss_of_match);

static struct platform_driver rephone_gnss_driver = {
	.probe = rephone_gnss_probe,
	.remove = rephone_gnss_remove,
	.driver = {
		.name = "rephone-gnss",
		.of_match_table = rephone_gnss_of_match,
	},
};
module_platform_driver(rephone_gnss_driver);

MODULE_DESCRIPTION("Rephone MT6768 GNSS over WMT/STP");
MODULE_LICENSE("GPL");
