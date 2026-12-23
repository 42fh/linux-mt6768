// SPDX-License-Identifier: GPL-2.0-only
/*
 * Native PIO transport for the MT6768 AP BTIF. Register definitions and
 * initialization derive from btif_plat.c and btif_priv.h (copyright 2019
 * MediaTek) at the revision in ../SOURCE.json,
 * 98ed03615457ba6648858a42f6f90cb049fd1b53.
 *
 * Keep the WMT/STP calling convention. The clock framework owns the shared
 * gate and the transport uses only the BTIF FIFOs.
 */
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kfifo.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "mtk_btif_exp.h"
#include "rephone_btif.h"

#define DATA		0x00
#define IER		0x04
#define IIR		0x08
#define LCR		0x0c
#define LSR		0x14
#define DMA_EN		0x4c
#define TRIGGER		0x60
#define WAKE		0x64
#define HANDSHAKE	0x6c

#define RX_READY	BIT(0)
#define TX_READY	BIT(5)
#define TX_EMPTY	BIT(6)
#define FIFO_BYTES	65536

struct btif {
	struct device *dev;
	void __iomem *regs;
	struct clk *clk;
	int irq;
	int error;
	/* Protect the active session, FIFOs and RX history against the IRQ. */
	spinlock_t lock;
	/* Serialize callback replacement with delivery from the RX thread. */
	struct mutex rx_lock;
	struct kfifo tx;
	struct kfifo rx;
	struct work_struct tx_work;
	wait_queue_head_t rx_wait;
	struct task_struct *rx_thread;
	MTK_WCN_BTIF_RX_CB callback;
	bool open;
	bool pinned;
	unsigned long id;
	unsigned int interrupts;
	unsigned int tx_bytes;
	unsigned int rx_bytes;
	u8 history[256];
	unsigned int history_size;
	struct completion test_done;
	u8 test_rx[32];
	unsigned int test_size;
	unsigned int tests;
	int test_error;
};

/* Serialize port publication, session transitions and wake pulses. */
static DEFINE_MUTEX(port_lock);
static struct btif *port;
static unsigned long next_id;

static void update(struct btif *d, u32 reg, u32 mask, u32 value)
{
	writel((readl(d->regs + reg) & ~mask) | value, d->regs + reg);
}

static void reset_fifos(struct btif *d)
{
	update(d, IIR, BIT(1), BIT(1));
	update(d, IIR, BIT(1), 0);
	update(d, IIR, BIT(2), BIT(2));
	update(d, IIR, BIT(2), 0);
}

static void btif_tx_work(struct work_struct *work)
{
	struct btif *d = container_of(work, struct btif, tx_work);
	unsigned long flags;
	u8 byte;
	u32 status;
	int ret;

	for (;;) {
		spin_lock_irqsave(&d->lock, flags);
		if (!d->open || d->error || !kfifo_out(&d->tx, &byte, 1)) {
			spin_unlock_irqrestore(&d->lock, flags);
			break;
		}
		spin_unlock_irqrestore(&d->lock, flags);
		/* Clock remains held until cancel_work_sync completes during close. */
		ret = readl_poll_timeout(d->regs + LSR, status, status & (TX_READY | TX_EMPTY), 10,
					 10000);
		if (ret) {
			spin_lock_irqsave(&d->lock, flags);
			d->error = ret;
			spin_unlock_irqrestore(&d->lock, flags);
			dev_err(d->dev, "BTIF PIO transmit stalled; stop session (%d)\n", ret);
			break;
		}
		writeb(byte, d->regs + DATA);
		d->tx_bytes++;
	}
}

static irqreturn_t receive_irq(int irq, void *data)
{
	struct btif *d = data;
	unsigned long flags;
	unsigned int n;
	u8 byte;

	spin_lock_irqsave(&d->lock, flags);
	if (!d->open) {
		spin_unlock_irqrestore(&d->lock, flags);
		return IRQ_HANDLED;
	}
	d->interrupts++;
	readl(d->regs + IIR);
	for (n = 0; n < 2048 && (readl(d->regs + LSR) & RX_READY); n++) {
		byte = readb(d->regs + DATA);
		if (kfifo_in(&d->rx, &byte, 1) != 1) {
			d->error = -ENOSPC;
			writel(0, d->regs + IER);
			break;
		}
		d->rx_bytes++;
		if (d->history_size == sizeof(d->history)) {
			memmove(d->history, d->history + 1, sizeof(d->history) - 1);
			d->history_size--;
		}
		d->history[d->history_size++] = byte;
	}
	spin_unlock_irqrestore(&d->lock, flags);
	wake_up(&d->rx_wait);
	return IRQ_HANDLED;
}

static bool receive_pending(struct btif *d)
{
	return READ_ONCE(d->open) && READ_ONCE(d->callback) && !kfifo_is_empty(&d->rx);
}

static int receive_thread(void *data)
{
	struct btif *d = data;
	u8 bytes[512];
	unsigned int n;
	unsigned long flags;

	while (!kthread_should_stop()) {
		wait_event_interruptible(d->rx_wait, kthread_should_stop() || receive_pending(d));
		if (kthread_should_stop())
			break;
		mutex_lock(&d->rx_lock);
		spin_lock_irqsave(&d->lock, flags);
		n = d->open && d->callback ? kfifo_out(&d->rx, bytes, sizeof(bytes)) : 0;
		spin_unlock_irqrestore(&d->lock, flags);
		if (n)
			d->callback(bytes, n);
		mutex_unlock(&d->rx_lock);
	}
	return 0;
}

int mtk_wcn_btif_open(char *owner, unsigned long *id)
{
	struct btif *d;
	unsigned long flags;
	int ret;

	if (!owner || !id)
		return -EINVAL;
	mutex_lock(&port_lock);
	d = port;
	if (!d) {
		ret = -EPROBE_DEFER;
		goto out;
	}
	if (d->open || d->error) {
		ret = d->error ?: -EBUSY;
		goto out;
	}
	if (!try_module_get(THIS_MODULE)) {
		ret = -ENODEV;
		goto out;
	}
	d->pinned = true;
	ret = clk_prepare_enable(d->clk);
	if (ret) {
		d->pinned = false;
		module_put(THIS_MODULE);
		goto out;
	}
	spin_lock_irqsave(&d->lock, flags);
	kfifo_reset(&d->tx);
	kfifo_reset(&d->rx);
	d->history_size = 0;
	writel(0, d->regs + IER);
	writel(0, d->regs + LCR);
	writel(1, d->regs + HANDSHAKE);
	reset_fifos(d);
	writel(0x18, d->regs + TRIGGER); /* TX8 / RX1, loopback disabled */
	update(d, DMA_EN, 7, 4); /* PIO TX/RX, timeout auto-reset */
	d->callback = NULL;
	d->id = ++next_id;
	if (!d->id)
		d->id = ++next_id;
	d->open = true;
	writel(1, d->regs + IER);
	spin_unlock_irqrestore(&d->lock, flags);
	enable_irq(d->irq);
	*id = d->id;
	ret = 0;
out:
	mutex_unlock(&port_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_wcn_btif_open);

int mtk_wcn_btif_close(unsigned long id)
{
	struct btif *d;
	unsigned long flags;
	u32 status;
	int ret;

	mutex_lock(&port_lock);
	d = port;
	if (!d || id != READ_ONCE(d->id) || !d->open) {
		ret = -ENODEV;
		goto out;
	}
	spin_lock_irqsave(&d->lock, flags);
	d->open = false;
	writel(0, d->regs + IER);
	spin_unlock_irqrestore(&d->lock, flags);
	disable_irq(d->irq);
	cancel_work_sync(&d->tx_work);
	mutex_lock(&d->rx_lock);
	d->callback = NULL;
	mutex_unlock(&d->rx_lock);
	ret = readl_poll_timeout(d->regs + LSR, status, status & TX_EMPTY, 10, 10000);
	/* No DMA: after IRQ/work/callback synchronization there are no bus masters. */
	reset_fifos(d);
	clk_disable_unprepare(d->clk);
	if (ret)
		d->error = ret; /* block re-open after unverified FIFO drain */
	if (d->pinned) {
		d->pinned = false;
		module_put(THIS_MODULE);
	}
out:
	mutex_unlock(&port_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_wcn_btif_close);

int mtk_wcn_btif_write(unsigned long id, const unsigned char *bytes, unsigned int n)
{
	struct btif *d = READ_ONCE(port);
	unsigned long flags;
	int ret;

	if (!d || id != READ_ONCE(d->id) || !bytes || !n)
		return -EINVAL;
	spin_lock_irqsave(&d->lock, flags);
	if (!d->open || id != d->id)
		ret = -ENODEV;
	else if (d->error)
		ret = d->error;
	else
		ret = kfifo_in(&d->tx, bytes, n);
	if (ret > 0)
		schedule_work(&d->tx_work);
	spin_unlock_irqrestore(&d->lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_wcn_btif_write);

int mtk_wcn_btif_rx_cb_register(unsigned long id, MTK_WCN_BTIF_RX_CB callback)
{
	struct btif *d = READ_ONCE(port);

	if (!d)
		return -ENODEV;

	/* Match the receive thread's lock order. Close can finish and
	 * another client can open the port while we wait for rx_lock.
	 */
	guard(mutex)(&d->rx_lock);
	scoped_guard(spinlock_irqsave, &d->lock) {
		if (!d->open || id != d->id)
			return -ENODEV;
		WRITE_ONCE(d->callback, callback);
	}
	wake_up(&d->rx_wait);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_wcn_btif_rx_cb_register);

int mtk_wcn_btif_wakeup_consys(unsigned long id)
{
	struct btif *d;
	unsigned long flags;
	int ret = -ENODEV;

	mutex_lock(&port_lock);
	d = port;
	if (!d || !d->open || id != d->id)
		goto out;
	spin_lock_irqsave(&d->lock, flags);
	d->history_size = 0;
	spin_unlock_irqrestore(&d->lock, flags);
	update(d, WAKE, 1, 0);
	usleep_range(128, 160); /* Longer than one 32 kHz clock period. */
	update(d, WAKE, 1, 1);
	ret = 0;
out:
	mutex_unlock(&port_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_wcn_btif_wakeup_consys);

int mtk_wcn_btif_dpidle_ctrl(unsigned long id, enum _ENUM_BTIF_DPIDLE_ flag)
{
	struct btif *d = READ_ONCE(port);

	if (!d || flag != BTIF_DPIDLE_DISABLE)
		return -EOPNOTSUPP;

	guard(spinlock_irqsave)(&d->lock);
	return d->open && id == d->id ? 0 : -EOPNOTSUPP;
}
EXPORT_SYMBOL_GPL(mtk_wcn_btif_dpidle_ctrl);

int mtk_wcn_btif_loopback_ctrl(unsigned long id, enum _ENUM_BTIF_LPBK_MODE_ flag)
{
	struct btif *d = READ_ONCE(port);

	if (!d || flag >= BTIF_LPBK_MAX)
		return -EINVAL;

	guard(spinlock_irqsave)(&d->lock);
	if (!d->open || id != d->id)
		return -ENODEV;
	update(d, TRIGGER, BIT(7), flag == BTIF_LPBK_ENABLE ? BIT(7) : 0);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_wcn_btif_loopback_ctrl);

int mtk_btif_exp_rx_has_pending_data(unsigned long id)
{
	struct btif *d = READ_ONCE(port);

	if (!d)
		return 0;

	guard(spinlock_irqsave)(&d->lock);
	return d->open && id == d->id && !kfifo_is_empty(&d->rx);
}
EXPORT_SYMBOL_GPL(mtk_btif_exp_rx_has_pending_data);

int mtk_btif_exp_tx_has_pending_data(unsigned long id)
{
	struct btif *d = READ_ONCE(port);

	if (!d)
		return 0;

	guard(spinlock_irqsave)(&d->lock);
	if (!d->open || id != d->id)
		return 0;

	return work_busy(&d->tx_work) || !kfifo_is_empty(&d->tx) ||
	       !(readl(d->regs + LSR) & TX_EMPTY);
}
EXPORT_SYMBOL_GPL(mtk_btif_exp_tx_has_pending_data);

int mtk_btif_is_tx_complete(unsigned long id)
{
	return !mtk_btif_exp_tx_has_pending_data(id);
}
EXPORT_SYMBOL_GPL(mtk_btif_is_tx_complete);

struct task_struct *mtk_btif_exp_rx_thread_get(unsigned long id)
{
	struct btif *d = READ_ONCE(port);

	if (!d)
		return NULL;

	guard(spinlock_irqsave)(&d->lock);
	return d->open && id == d->id ? d->rx_thread : NULL;
}
EXPORT_SYMBOL_GPL(mtk_btif_exp_rx_thread_get);

bool mtk_wcn_btif_parser_wmt_evt(unsigned long id, const char *bytes, unsigned int n)
{
	struct btif *d = READ_ONCE(port);
	unsigned int i;

	if (!d || !bytes || !n)
		return false;

	guard(spinlock_irqsave)(&d->lock);
	if (!d->open || id != d->id)
		return false;

	for (i = 0; i + n <= d->history_size; i++) {
		if (!memcmp(d->history + i, bytes, n)) {
			d->history_size = 0;
			return true;
		}
	}
	return false;
}
EXPORT_SYMBOL_GPL(mtk_wcn_btif_parser_wmt_evt);

int mtk_wcn_btif_dbg_ctrl(unsigned long id, enum _ENUM_BTIF_DBG_ID_ flag)
{
	struct btif *d = READ_ONCE(port);

	if (!d || id != READ_ONCE(d->id))
		return -ENODEV;
	dev_info(d->dev, "PIO open=%u error=%d tx=%u rx=%u irqs=%u\n", d->open, d->error,
		 d->tx_bytes, d->rx_bytes, d->interrupts);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_wcn_btif_dbg_ctrl);

bool rephone_btif_active(void)
{
	struct btif *d = READ_ONCE(port);

	return d && READ_ONCE(d->open);
}
EXPORT_SYMBOL_GPL(rephone_btif_active);

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct btif *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "open=%u error=%d tx=%u rx=%u irqs=%u tests=%u test_error=%d\n",
			  d->open, d->error, d->tx_bytes, d->rx_bytes, d->interrupts, d->tests,
			  d->test_error);
}
static DEVICE_ATTR_RO(state);

static const u8 test_bytes[] = {
	0x55, 0xaa, 0x00, 0xff, 0x12, 0x34, 0x56, 0x78,
	0x9a, 0xbc, 0xde, 0xf0, 1, 2, 3, 4,
};

static int test_receive(unsigned char *bytes, unsigned int n)
{
	struct btif *d = READ_ONCE(port);
	unsigned int copy = min_t(unsigned int, n, sizeof(d->test_rx) - d->test_size);

	memcpy(d->test_rx + d->test_size, bytes, copy);
	d->test_size += copy;
	if (d->test_size >= sizeof(test_bytes))
		complete(&d->test_done);
	return n;
}

static ssize_t loopback_store(struct device *dev, struct device_attribute *attr, const char *buf,
			      size_t n)
{
	struct btif *d = dev_get_drvdata(dev);
	unsigned long id;
	int ret, close;

	if (!sysfs_streq(buf, "test"))
		return -EINVAL;
	ret = mtk_wcn_btif_open("loopback-test", &id);
	if (ret)
		return ret;
	reinit_completion(&d->test_done);
	d->test_size = 0;
	d->tests++;
	ret = mtk_wcn_btif_loopback_ctrl(id, BTIF_LPBK_ENABLE);
	if (!ret)
		ret = mtk_wcn_btif_rx_cb_register(id, test_receive);
	if (!ret) {
		ret = mtk_wcn_btif_write(id, test_bytes, sizeof(test_bytes));
		ret = ret == sizeof(test_bytes) ? 0 : -EIO;
	}
	if (!ret && !wait_for_completion_timeout(&d->test_done, msecs_to_jiffies(500)))
		ret = -ETIMEDOUT;
	mtk_wcn_btif_rx_cb_register(id, NULL);
	if (!ret && (d->test_size != sizeof(test_bytes) ||
		     memcmp(d->test_rx, test_bytes, sizeof(test_bytes))))
		ret = -EIO;
	mtk_wcn_btif_loopback_ctrl(id, BTIF_LPBK_DISABLE);
	close = mtk_wcn_btif_close(id);
	d->test_error = close ?: ret;
	return d->test_error ?: n;
}
static DEVICE_ATTR_WO(loopback);

static struct attribute *btif_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_loopback.attr,
	NULL,
};
ATTRIBUTE_GROUPS(btif);

static int btif_probe(struct platform_device *pdev)
{
	struct btif *d;
	int ret;

	if (port)
		return -EBUSY;
	d = devm_kzalloc(&pdev->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = &pdev->dev;
	d->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(d->regs))
		return PTR_ERR(d->regs);
	d->clk = devm_clk_get(&pdev->dev, "btif");
	if (IS_ERR(d->clk))
		return PTR_ERR(d->clk);
	d->irq = platform_get_irq(pdev, 0);
	if (d->irq < 0)
		return d->irq;
	spin_lock_init(&d->lock);
	mutex_init(&d->rx_lock);
	init_waitqueue_head(&d->rx_wait);
	INIT_WORK(&d->tx_work, btif_tx_work);
	init_completion(&d->test_done);
	ret = kfifo_alloc(&d->tx, FIFO_BYTES, GFP_KERNEL);
	if (ret)
		return ret;
	ret = kfifo_alloc(&d->rx, FIFO_BYTES, GFP_KERNEL);
	if (ret)
		goto free_tx;
	ret = devm_request_threaded_irq(&pdev->dev, d->irq, NULL, receive_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, dev_name(&pdev->dev), d);
	if (ret)
		goto free_rx;
	d->rx_thread = kthread_run(receive_thread, d, "rephone-btif-rx");
	if (IS_ERR(d->rx_thread)) {
		ret = PTR_ERR(d->rx_thread);
		goto free_rx;
	}
	platform_set_drvdata(pdev, d);
	mutex_lock(&port_lock);
	port = d;
	mutex_unlock(&port_lock);
	return 0;
free_rx:
	kfifo_free(&d->rx);
free_tx:
	kfifo_free(&d->tx);
	return ret;
}

static void btif_remove(struct platform_device *pdev)
{
	struct btif *d = platform_get_drvdata(pdev);

	mutex_lock(&port_lock);
	port = NULL;
	mutex_unlock(&port_lock);
	kthread_stop(d->rx_thread);
	cancel_work_sync(&d->tx_work);
	kfifo_free(&d->rx);
	kfifo_free(&d->tx);
}

static const struct of_device_id btif_of_match[] = {
	{ .compatible = "mediatek,mt6768-btif" },
	{ }
};
MODULE_DEVICE_TABLE(of, btif_of_match);

static struct platform_driver btif_driver = {
	.probe = btif_probe,
	.remove = btif_remove,
	.driver = {
		.name = "rephone-btif",
		.of_match_table = btif_of_match,
		.dev_groups = btif_groups,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(btif_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Native MT6768 PIO BTIF transport for WMT/STP");
