// SPDX-License-Identifier: GPL-2.0-only
/* MT6768 GPS byte stream over the MediaTek WMT/STP transport. */
#include <linux/gnss.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/workqueue.h>

#include "stp_exp.h"
#include "wmt_exp.h"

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
	if (!mtk_wcn_wmt_func_on(WMTDRV_TYPE_GPS)) {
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

static int __init rephone_gnss_init(void)
{
	int ret;

	if (!of_machine_is_compatible("gigaset,rephone"))
		return -ENODEV;
	receiver = gnss_allocate_device(NULL);
	if (!receiver)
		return -ENOMEM;
	receiver->type = GNSS_TYPE_MTK;
	receiver->ops = &receiver_ops;
	ret = gnss_register_device(receiver);
	if (ret)
		gnss_put_device(receiver);
	return ret;
}
module_init(rephone_gnss_init);

static void __exit rephone_gnss_exit(void)
{
	gnss_deregister_device(receiver);
	gnss_put_device(receiver);
}
module_exit(rephone_gnss_exit);

MODULE_DESCRIPTION("Rephone MT6768 GNSS over WMT/STP");
MODULE_LICENSE("GPL");
