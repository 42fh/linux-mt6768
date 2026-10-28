// SPDX-License-Identifier: GPL-2.0-only
/* Standard HCI over the internal MediaTek WMT/STP Bluetooth task.
 * The transport owns no MMIO, firmware mappings, DMA or power registers.
 */
#include <linux/module.h>
#include <linux/firmware.h>
#include <linux/unaligned.h>
#include <linux/usb.h> /* btmtk.h contains shared USB helper types */
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/skbuff.h>
#include <linux/workqueue.h>
#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>
#include "btmtk.h"
#include "hci_uart.h" /* kernel H4 frame reassembly only; no UART registration */
#include "wmt_exp.h"
#include "stp_exp.h"

struct rephone_hci {
 struct hci_dev *hdev;
 struct device *parent;
 struct hci_uart h4;
 struct sk_buff *rx_skb;
 struct sk_buff_head txq;
 struct work_struct rx_work, tx_work;
 bool opened, pinned;
 int fault;
};
static struct rephone_hci *controller;
static bool raw_only;
module_param(raw_only, bool, 0444);
MODULE_PARM_DESC(raw_only, "Diagnostic user-channel only; disable automatic controller setup");
static const struct h4_recv_pkt packets[] = {
 { H4_RECV_EVENT, .recv = hci_recv_frame },
 { H4_RECV_ACL, .recv = hci_recv_frame },
 { H4_RECV_SCO, .recv = hci_recv_frame },
 { H4_RECV_ISO, .recv = hci_recv_frame },
};
static void receive(struct work_struct *work)
{
 struct rephone_hci *d = container_of(work, struct rephone_hci, rx_work);
 u8 bytes[512];
 int n;
 while (READ_ONCE(d->opened)) {
  n = mtk_wcn_stp_receive_data(bytes, sizeof(bytes), BT_TASK_INDX);
  if (n <= 0) break;
  d->hdev->stat.byte_rx += n;
  d->rx_skb = h4_recv_buf(&d->h4, d->rx_skb, bytes, n, packets, ARRAY_SIZE(packets));
  if (IS_ERR(d->rx_skb)) {
   bt_dev_err(d->hdev, "STP H4 reassembly failed (%ld)", PTR_ERR(d->rx_skb));
   d->rx_skb = NULL;
   d->hdev->stat.err_rx++;
  }
 }
}
static void rx_ready(void)
{
 struct rephone_hci *d = READ_ONCE(controller);
 if (d && READ_ONCE(d->opened)) schedule_work(&d->rx_work);
}
static void transmit(struct work_struct *work)
{
 struct rephone_hci *d = container_of(work, struct rephone_hci, tx_work);
 struct sk_buff *skb;
 int n = 0, tries;
 while (READ_ONCE(d->opened) && (skb = skb_dequeue(&d->txq))) {
  n = 0;
  for (tries = 0; tries < 100 && READ_ONCE(d->opened); tries++) {
   n = mtk_wcn_stp_send_data(skb->data, skb->len, BT_TASK_INDX);
   if (n) break;
   usleep_range(1000, 1500);
  }
  /* close_controller() deliberately cancels a zero-progress retry. No H4
   * bytes entered STP, so this is cancellation rather than transport damage.
   * A short/error send remains a fault even if close raced with its return.
   */
  if (!n && !READ_ONCE(d->opened)) {
   kfree_skb(skb);
   skb_queue_purge(&d->txq);
   break;
  }
  if (tries == 100 || n != skb->len) {
   d->fault = -EIO;
   d->hdev->stat.err_tx++;
   bt_dev_err(d->hdev, "STP transmit failed; close controller");
   kfree_skb(skb);
   skb_queue_purge(&d->txq);
   break;
  }
  d->hdev->stat.byte_tx += n;
  kfree_skb(skb);
 }
}
static int open_controller(struct hci_dev *hdev)
{
 struct rephone_hci *d = hci_get_drvdata(hdev);
 int ret;
 if (d->fault) return d->fault;
 if (!try_module_get(THIS_MODULE)) return -ENODEV;
 d->pinned = true;
 if (!mtk_wcn_wmt_func_on(WMTDRV_TYPE_BT)) {
  d->pinned = false;module_put(THIS_MODULE);return -EIO;
 }
 WRITE_ONCE(d->opened, true);
 ret = mtk_wcn_stp_register_event_cb(BT_TASK_INDX, rx_ready);
 if (ret) {
  WRITE_ONCE(d->opened, false);
  if (mtk_wcn_wmt_func_off(WMTDRV_TYPE_BT)) { d->pinned = false;module_put(THIS_MODULE); }
  else d->fault = -EIO;
 }
 return ret;
}
static int flush_controller(struct hci_dev *hdev)
{
 struct rephone_hci *d = hci_get_drvdata(hdev);
 cancel_work_sync(&d->tx_work);
 skb_queue_purge(&d->txq);
 return 0;
}
static int close_controller(struct hci_dev *hdev)
{
 struct rephone_hci *d = hci_get_drvdata(hdev);
 WRITE_ONCE(d->opened, false);
 /* Native STP unregister synchronizes callbacks before work is drained. */
 mtk_wcn_stp_register_event_cb(BT_TASK_INDX, NULL);
 cancel_work_sync(&d->rx_work);
 flush_controller(hdev);
 kfree_skb(d->rx_skb);d->rx_skb = NULL;
 if (!mtk_wcn_wmt_func_off(WMTDRV_TYPE_BT)) {
  d->fault = -EIO;return -EIO; /* retain module reference on unverified release */
 }
 if (d->pinned) { d->pinned = false;module_put(THIS_MODULE); }
 return 0;
}
static int send_frame(struct hci_dev *hdev, struct sk_buff *skb)
{
 struct rephone_hci *d = hci_get_drvdata(hdev);
 u8 type = hci_skb_pkt_type(skb);
 if (!READ_ONCE(d->opened)) return -ENETDOWN;
 if (d->fault) return d->fault;
 if (skb_queue_len(&d->txq) >= 128) return -ENOBUFS;
 if (skb_cow_head(skb, 1)) return -ENOMEM;
 switch (type) {
 case HCI_COMMAND_PKT:hdev->stat.cmd_tx++;break;
 case HCI_ACLDATA_PKT:hdev->stat.acl_tx++;break;
 case HCI_SCODATA_PKT:hdev->stat.sco_tx++;break;
 case HCI_ISODATA_PKT:break;
 default:return -EINVAL;
 }
 *(u8 *)skb_push(skb, 1) = type;
 skb_queue_tail(&d->txq, skb);
 schedule_work(&d->tx_work);
 return 0;
}
/* Stock libbluetooth_mtk.so (saved UART handset vendor image) reads the first6 bytes
 * of its438-byte NVRAM payload in display order and reverses them for FC1A.
 * Keep the original440-byte record and verify its marker/checksum before use.
 * RF calibration remains in WMT; further vendor preload fields are not guessed.
 */
static int setup_controller(struct hci_dev *hdev)
{
 const struct firmware *fw;
 struct sk_buff *reply;
 bdaddr_t address;
 u8 checksum = 0;
 unsigned int i;
 int ret;
 if (raw_only) return 0;
 ret = request_firmware_direct(&fw, "rephone/BT_Addr", &hdev->dev);
 if (ret) return ret;
 if (fw->size != 440 || fw->data[438] != 0xaa) { ret = -EINVAL;goto out; }
 for (i = 0; i < 438; i++)
  checksum = i & 1 ? checksum ^ fw->data[i] : checksum + fw->data[i];
 if (checksum != fw->data[439] || (fw->data[0] & 1) ||
     !memchr_inv(fw->data, 0, 6)) { ret = -EINVAL;goto out; }
 for (i = 0; i < 6; i++) address.b[i] = fw->data[5-i];
 ret = btmtk_set_bdaddr(hdev, &address);
 if (ret) goto out;
 reply = __hci_cmd_sync(hdev, HCI_OP_READ_BD_ADDR, 0, NULL, HCI_INIT_TIMEOUT);
 if (IS_ERR(reply)) { ret = PTR_ERR(reply);goto out; }
 ret = reply->len == 7 && !reply->data[0] &&
       !memcmp(reply->data + 1, address.b, 6) ? 0 : -EIO;
 kfree_skb(reply);
 if (ret) goto out;
 reply = __hci_cmd_sync(hdev, HCI_OP_READ_LOCAL_VERSION, 0, NULL, HCI_INIT_TIMEOUT);
 if (IS_ERR(reply)) { ret = PTR_ERR(reply);goto out; }
 if (reply->len != 9 || reply->data[0]) ret = -EIO;
 else {
  hci_clear_quirk(hdev, HCI_QUIRK_BROKEN_READ_SYNC_TRAIN_PARAMS);
  /* Raw trace: feature page2 advertises train support and command bit255,
   * but this exact firmware replies Unknown HCI Command to0x0c77.
   * Retain page2 Secure Connections/Ping; skip only the broken read.
   */
  if (reply->data[1] == 0x0b && get_unaligned_le16(reply->data + 2) == 0x1d3f &&
      reply->data[4] == 0x0b && get_unaligned_le16(reply->data + 5) == 70 &&
      get_unaligned_le16(reply->data + 7) == 0xfff5)
   hci_set_quirk(hdev, HCI_QUIRK_BROKEN_READ_SYNC_TRAIN_PARAMS);
 }
 kfree_skb(reply);
out:
 release_firmware(fw);
 return ret;
}
static int __init rephone_hci_init(void)
{
 struct device_node *np;
 struct rephone_hci *d;
 int ret;
 np = of_find_compatible_node(NULL, NULL, "mediatek,mt6768-btif");
 if (!np) return -ENODEV;
 d = kzalloc(sizeof(*d), GFP_KERNEL);
 if (!d) { of_node_put(np);return -ENOMEM; }
 d->parent = bus_find_device_by_of_node(&platform_bus_type, np);
 of_node_put(np);
 if (!d->parent) { kfree(d);return -EPROBE_DEFER; }
 d->hdev = hci_alloc_dev();
 if (!d->hdev) { ret = -ENOMEM;goto fail; }
 skb_queue_head_init(&d->txq);
 INIT_WORK(&d->rx_work, receive);INIT_WORK(&d->tx_work, transmit);
 d->h4.hdev = d->hdev;
 hci_set_drvdata(d->hdev, d);
 SET_HCIDEV_DEV(d->hdev, d->parent);
 d->hdev->bus = HCI_IPC;
 d->hdev->manufacturer = 70;
 d->hdev->setup = setup_controller;d->hdev->set_bdaddr = btmtk_set_bdaddr;
 hci_set_quirk(d->hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
 if (raw_only) hci_set_quirk(d->hdev, HCI_QUIRK_RAW_DEVICE);
 d->hdev->open = open_controller;d->hdev->close = close_controller;
 d->hdev->flush = flush_controller;d->hdev->send = send_frame;
 WRITE_ONCE(controller, d);
 ret = hci_register_dev(d->hdev);
 if (!ret) return 0;
 WRITE_ONCE(controller, NULL);
 hci_free_dev(d->hdev);
fail:
 put_device(d->parent);kfree(d);return ret;
}
static void __exit rephone_hci_exit(void)
{
 struct rephone_hci *d = controller;
 hci_unregister_dev(d->hdev);
 WRITE_ONCE(controller, NULL);
 cancel_work_sync(&d->rx_work);cancel_work_sync(&d->tx_work);
 skb_queue_purge(&d->txq);kfree_skb(d->rx_skb);
 hci_free_dev(d->hdev);put_device(d->parent);kfree(d);
}
module_init(rephone_hci_init);
module_exit(rephone_hci_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Rephone internal Bluetooth HCI over native WMT/STP");
