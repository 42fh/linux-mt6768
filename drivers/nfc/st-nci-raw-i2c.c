// SPDX-License-Identifier: GPL-2.0-only
/* Raw NCI I2C transport for the ST controller in the Gigaset Rephone. */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/mutex.h>
#include <net/nfc/nci_core.h>

#define ST_NCI_IDLE_BYTE	0x7e
#define ST_NCI_RESET_POWER_ON	0x01

struct st_nci_raw {
	struct i2c_client *client;
	struct nci_dev *ndev;
	struct gpio_desc *reset;
	struct clk *refclk;
	struct mutex io_lock;
};

static int st_nci_raw_recv(struct i2c_client *client, u8 *buf, size_t count)
{
	int ret = i2c_master_recv(client, buf, count);

	return ret < 0 ? ret : ret == count ? 0 : -EIO;
}

static struct sk_buff *st_nci_raw_read(struct i2c_client *client)
{
	u8 header[NCI_CTRL_HDR_SIZE];
	struct sk_buff *skb;
	size_t idle = 0;
	int ret;

	ret = st_nci_raw_recv(client, header, sizeof(header));
	if (ret)
		return ERR_PTR(ret);

	while (idle < sizeof(header) && header[idle] == ST_NCI_IDLE_BYTE)
		idle++;
	if (idle == sizeof(header))
		return ERR_PTR(-EAGAIN);
	if (idle) {
		memmove(header, header + idle, sizeof(header) - idle);
		ret = st_nci_raw_recv(client, header + sizeof(header) - idle,
				      idle);
		if (ret)
			return ERR_PTR(ret);
	}

	skb = alloc_skb(sizeof(header) + header[2], GFP_KERNEL);
	if (!skb)
		return ERR_PTR(-ENOMEM);
	skb_put_data(skb, header, sizeof(header));
	if (header[2]) {
		ret = st_nci_raw_recv(client, skb_put(skb, header[2]), header[2]);
		if (ret) {
			kfree_skb(skb);
			return ERR_PTR(ret);
		}
	}
	return skb;
}

static irqreturn_t st_nci_raw_irq(int irq, void *data)
{
	struct st_nci_raw *raw = data;
	struct sk_buff *skb;

	mutex_lock(&raw->io_lock);
	skb = st_nci_raw_read(raw->client);
	if (IS_ERR(skb) && PTR_ERR(skb) != -EAGAIN) {
		dev_err_ratelimited(&raw->client->dev, "NCI receive failed: %ld\n",
				    PTR_ERR(skb));
		/* Deassert a stuck interrupt and let the next open reset the link. */
		gpiod_set_value_cansleep(raw->reset, 1);
	}
	mutex_unlock(&raw->io_lock);

	if (IS_ERR(skb))
		return IRQ_HANDLED;

	/* The unsolicited boot-time reset must not complete CORE_RESET_CMD. */
	if (skb->len > NCI_CTRL_HDR_SIZE && skb->data[0] == 0x60 &&
	    skb->data[1] == 0 && skb->data[NCI_CTRL_HDR_SIZE] == ST_NCI_RESET_POWER_ON)
		kfree_skb(skb);
	else
		nci_recv_frame(raw->ndev, skb);
	return IRQ_HANDLED;
}

static int st_nci_raw_reset(struct st_nci_raw *raw)
{
	int ret;

	ret = gpiod_set_value_cansleep(raw->reset, 1);
	if (ret)
		return ret;

	msleep(20);
	return gpiod_set_value_cansleep(raw->reset, 0);
}

static int st_nci_raw_open(struct nci_dev *ndev)
{
	struct st_nci_raw *raw = nci_get_drvdata(ndev);
	int ret;

	ret = clk_prepare_enable(raw->refclk);
	if (ret)
		return ret;

	ret = st_nci_raw_reset(raw);
	if (ret)
		goto err_clk;
	usleep_range(10000, 11000);
	ret = st_nci_raw_reset(raw);
	if (ret)
		goto err_clk;
	msleep(80);
	enable_irq(raw->client->irq);
	return 0;

err_clk:
	gpiod_set_value_cansleep(raw->reset, 1);
	clk_disable_unprepare(raw->refclk);
	return ret;
}

static int st_nci_raw_close(struct nci_dev *ndev)
{
	struct st_nci_raw *raw = nci_get_drvdata(ndev);
	int ret;

	disable_irq(raw->client->irq);
	ret = gpiod_set_value_cansleep(raw->reset, 1);
	clk_disable_unprepare(raw->refclk);
	return ret;
}

static int st_nci_raw_send(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct st_nci_raw *raw = nci_get_drvdata(ndev);
	int ret;

	mutex_lock(&raw->io_lock);
	ret = i2c_master_send(raw->client, skb->data, skb->len);
	mutex_unlock(&raw->io_lock);
	if (ret >= 0)
		ret = ret == skb->len ? 0 : -EIO;
	consume_skb(skb);
	return ret;
}

static const struct nci_ops st_nci_raw_ops = {
	.open = st_nci_raw_open,
	.close = st_nci_raw_close,
	.send = st_nci_raw_send,
};

static int st_nci_raw_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct st_nci_raw *raw;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	if (client->irq <= 0)
		return -EINVAL;

	raw = devm_kzalloc(dev, sizeof(*raw), GFP_KERNEL);
	if (!raw)
		return -ENOMEM;
	raw->client = client;
	i2c_set_clientdata(client, raw);
	mutex_init(&raw->io_lock);

	raw->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(raw->reset))
		return dev_err_probe(dev, PTR_ERR(raw->reset), "getting reset GPIO\n");
	raw->refclk = devm_clk_get(dev, NULL);
	if (IS_ERR(raw->refclk))
		return dev_err_probe(dev, PTR_ERR(raw->refclk), "getting reference clock\n");

	raw->ndev = nci_allocate_device(&st_nci_raw_ops, NFC_PROTO_MIFARE_MASK,
					0, 0);
	if (!raw->ndev)
		return -ENOMEM;
	nci_set_drvdata(raw->ndev, raw);
	nfc_set_parent_dev(raw->ndev->nfc_dev, dev);

	ret = devm_request_threaded_irq(dev, client->irq, NULL, st_nci_raw_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), raw);
	if (!ret)
		ret = nci_register_device(raw->ndev);
	if (ret)
		nci_free_device(raw->ndev);
	return ret;
}

static void st_nci_raw_remove(struct i2c_client *client)
{
	struct st_nci_raw *raw = i2c_get_clientdata(client);

	nci_unregister_device(raw->ndev);
	nci_free_device(raw->ndev);
}

static const struct of_device_id st_nci_raw_of_match[] = {
	{ .compatible = "gigaset,rephone-nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, st_nci_raw_of_match);

static struct i2c_driver st_nci_raw_driver = {
	.driver = {
		.name = "st-nci-raw",
		.of_match_table = st_nci_raw_of_match,
	},
	.probe = st_nci_raw_probe,
	.remove = st_nci_raw_remove,
};
module_i2c_driver(st_nci_raw_driver);

MODULE_DESCRIPTION("ST raw NCI I2C transport");
MODULE_LICENSE("GPL");
