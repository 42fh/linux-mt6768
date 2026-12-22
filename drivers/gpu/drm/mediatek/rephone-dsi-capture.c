// SPDX-License-Identifier: GPL-2.0-only
/* Boot-time capture plus explicit one-shot DSI pause/native PHY test. */
#include <linux/mm.h>
#include <linux/of_address.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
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
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include "rephone-scanout-cycle.h"
#include "rephone-translated-dma.h"

#ifdef CONFIG_DRM_REPHONE_PANEL_INIT_TEST
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>
#include <drm/drm_mipi_dsi.h>
#include <video/mipi_display.h>
#include "../panel/rephone-panel-lifecycle.h"

struct rephone_dsi_panel_init {
	struct rephone_dsi_native *owner;
	struct mipi_dsi_host host;
	struct rephone_td4321 lifecycle;
	bool active;
	bool attempted;
	bool restored;
	int result;
	u32 packets;
	u32 bytes;
	u32 last_type;
	u32 last_command;
	u32 last_length;
	u32 last_status;
	u64 deadline_ns;
	u64 stopped_ns;
	u64 restored_ns;
};
#endif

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
#ifdef CONFIG_DRM_REPHONE_DMA_SCANOUT_TEST
	struct rephone_dma_scanout_test dma_scanout;
#endif
#ifdef CONFIG_DRM_REPHONE_SCANOUT_CYCLE
	struct rephone_scanout_cycle_test scanout;
#endif
	struct rephone_dsi_panel_init *panel;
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
	bool command_attempted;
	bool command_restored;
	int command_result;
	u32 command_rx[4];
	u32 command_rx_status;
	u32 command_ack_status;
	u64 command_stopped_ns;
	u64 command_restored_ns;
};

#ifdef CONFIG_DRM_REPHONE_SCANOUT_CYCLE
#include "rephone-scanout-cycle-test.h"
#endif
#ifdef CONFIG_DRM_REPHONE_DMA_SCANOUT_TEST
#include "rephone-dma-scanout-test.h"
#endif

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

/* Fixed DCS power-mode read only: no panel writes, reset or DMA takeover. */
#define REPHONE_DSI_INTEN 0x008
#define REPHONE_DSI_MODE 0x014
#define REPHONE_DSI_CMDQ_SIZE 0x060
#define REPHONE_DSI_RX_DATA0 0x074
#define REPHONE_DSI_RACK 0x084
#define REPHONE_DSI_LCCON 0x104
#define REPHONE_DSI_CMDQ0 0x200
#define REPHONE_DSI_CMDQ1 0x204
#define REPHONE_DSI_RD_READY BIT(0)
#define REPHONE_DSI_CMD_DONE BIT(1)

static int rephone_dsi_read_power_mode(struct device *dev,
				       struct rephone_dsi_native *test)
{
	struct clk *reference = clk_get_parent(test->hs);
	u32 inten, mode, lccon, size, queue0, queue1, status;
	unsigned int i;
	int ret, idle_ret;

	if (test->command_attempted)
		return -EALREADY;
	if (!test->powered || test->recovering || test->result)
		return -EINVAL;
	if (!reference || __clk_get_enable_count(test->hs) != 1 ||
	    __clk_get_enable_count(reference) != 2)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		if (readl(test->regs + rephone_dsi_offsets[i]) != test->inherited[i])
			return -EAGAIN;
	mode = readl(test->regs + REPHONE_DSI_MODE);
	if ((mode & 3) != 1 || test->inherited[0] != 1)
		return -EINVAL;

	inten = readl(test->regs + REPHONE_DSI_INTEN);
	lccon = readl(test->regs + REPHONE_DSI_LCCON);
	size = readl(test->regs + REPHONE_DSI_CMDQ_SIZE);
	queue0 = readl(test->regs + REPHONE_DSI_CMDQ0);
	queue1 = readl(test->regs + REPHONE_DSI_CMDQ1);
	test->command_attempted = true;
	/* No IRQ handler is installed by this diagnostic: poll with IRQs masked. */
	writel(0, test->regs + REPHONE_DSI_INTEN);
	readl(test->regs + REPHONE_DSI_INTEN);
	writel(0, test->regs + REPHONE_DSI_START);
	ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				 !(status & REPHONE_DSI_BUSY), 100, 100000);
	if (ret)
		goto restore_unmodified;
	test->command_stopped_ns = ktime_get_ns();
	writel(mode & ~3U, test->regs + REPHONE_DSI_MODE);
	/* Preserve all inherited clock-lane bits except HS TX enable. */
	writel(lccon & ~BIT(0), test->regs + REPHONE_DSI_LCCON);
	usleep_range(1000, 2000);
	/* Vendor queue format: maximum return size 1, then DCS 0x0a with BTA. */
	writel(0x00013700, test->regs + REPHONE_DSI_CMDQ0);
	writel(0x000a0604, test->regs + REPHONE_DSI_CMDQ1);
	writel(2, test->regs + REPHONE_DSI_CMDQ_SIZE);
	status = readl(test->regs + REPHONE_DSI_INTSTA);
	writel(status & ~(REPHONE_DSI_RD_READY | REPHONE_DSI_CMD_DONE),
	       test->regs + REPHONE_DSI_INTSTA);
	status = readl(test->regs + REPHONE_DSI_INTSTA);
	if (status & (REPHONE_DSI_RD_READY | REPHONE_DSI_CMD_DONE)) {
		ret = -EBUSY;
		goto restore_config;
	}
	writel(0, test->regs + REPHONE_DSI_START);
	writel(1, test->regs + REPHONE_DSI_START);
	ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				 status & REPHONE_DSI_RD_READY, 100, 100000);
	test->command_rx_status = status;
	/* Capture response before BTA acknowledgement, including on timeout. */
	for (i = 0; i < ARRAY_SIZE(test->command_rx); i++)
		test->command_rx[i] = readl(test->regs + REPHONE_DSI_RX_DATA0 + i * 4);
	writel(1, test->regs + REPHONE_DSI_RACK);
	idle_ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				      !(status & REPHONE_DSI_BUSY), 100, 100000);
	test->command_ack_status = status;
	writel(0, test->regs + REPHONE_DSI_START);
	if (idle_ret) {
		ret = idle_ret;
		goto recover_command;
	}
	if (!ret && !(status & REPHONE_DSI_CMD_DONE))
		ret = -EIO;
	/* A one-byte DCS short response is required, not an old RX payload. */
	if (!ret && (test->command_rx[0] & 0xff) != 0x21)
		ret = -EPROTO;
	if (!ret && ((test->command_rx[0] >> 8) & 0xff) != 0x1c)
		ret = -ENODATA;
restore_config:
	status = readl(test->regs + REPHONE_DSI_INTSTA);
	writel(status & ~(REPHONE_DSI_RD_READY | REPHONE_DSI_CMD_DONE),
	       test->regs + REPHONE_DSI_INTSTA);
	writel(queue0, test->regs + REPHONE_DSI_CMDQ0);
	writel(queue1, test->regs + REPHONE_DSI_CMDQ1);
	writel(size, test->regs + REPHONE_DSI_CMDQ_SIZE);
	writel(lccon, test->regs + REPHONE_DSI_LCCON);
	writel(mode, test->regs + REPHONE_DSI_MODE);
restore_unmodified:
	writel(inten, test->regs + REPHONE_DSI_INTEN);
	/* Verify restoration before allowing inherited video to run again. */
	for (i = 1; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		if (readl(test->regs + rephone_dsi_offsets[i]) != test->inherited[i]) {
			ret = -EIO;
			goto recover_command;
		}
	if (readl(test->regs + REPHONE_DSI_CMDQ_SIZE) != size ||
	    readl(test->regs + REPHONE_DSI_CMDQ0) != queue0 ||
	    readl(test->regs + REPHONE_DSI_CMDQ1) != queue1) {
		ret = -EIO;
		goto recover_command;
	}
	writel(0, test->regs + REPHONE_DSI_START);
	writel(1, test->regs + REPHONE_DSI_START);
	test->command_restored_ns = ktime_get_ns();
	test->command_restored = true;
	dev_info(dev, "DCS read result %d RX=%#x status=%#x ack=%#x; video restored\n",
		 ret, test->command_rx[0], test->command_rx_status, test->command_ack_status);
	return ret;

recover_command:
	writel(0, test->regs + REPHONE_DSI_START);
	writel(0, test->regs + REPHONE_DSI_INTEN);
	test->recovering = true;
	dev_crit(dev, "DCS read restore failed %d; requesting recovery reboot\n", ret);
	orderly_reboot();
	return ret;
}

static ssize_t panel_power_mode_store(struct device *dev,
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
	ret = rephone_dsi_read_power_mode(dev, test);
	if (ret != -EALREADY)
		test->command_result = ret;
	mutex_unlock(&test->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(panel_power_mode);

static ssize_t panel_power_mode_state_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	ssize_t length;

	mutex_lock(&test->lock);
	length = sysfs_emit(buf,
		"attempted=%u restored=%u result=%d rx0=%#x rx1=%#x rx2=%#x rx3=%#x rx_status=%#x ack_status=%#x stopped_ns=%llu restored_ns=%llu\n",
		test->command_attempted, test->command_restored, test->command_result,
		test->command_rx[0], test->command_rx[1], test->command_rx[2],
		test->command_rx[3], test->command_rx_status, test->command_ack_status,
		test->command_stopped_ns, test->command_restored_ns);
	mutex_unlock(&test->lock);
	return length;
}
static DEVICE_ATTR_RO(panel_power_mode_state);

#ifdef CONFIG_DRM_REPHONE_PANEL_INIT_TEST
/* Temporary VC0 write-only host; it never programs clocks, timing or DMA. */
#define REPHONE_PANEL_QUEUE_WORDS 47
#define REPHONE_PANEL_PACKETS 51
#define REPHONE_PANEL_BYTES 1610

static ssize_t rephone_dsi_panel_transfer(struct mipi_dsi_host *host,
					 const struct mipi_dsi_msg *msg)
{
	struct rephone_dsi_panel_init *panel =
		container_of(host, struct rephone_dsi_panel_init, host);
	struct rephone_dsi_native *test = panel->owner;
	struct mipi_dsi_packet packet;
	u32 queue[REPHONE_PANEL_QUEUE_WORDS] = {};
	u32 status;
	unsigned int i, words;
	int ret;
	u64 start;

	if (!READ_ONCE(panel->active))
		return -EPERM;
	lockdep_assert_held(&test->lock);
	if (ktime_get_ns() >= panel->deadline_ns)
		return -ETIMEDOUT;
	if (msg->channel || !msg->tx_buf || !msg->tx_len || msg->tx_len > 183 ||
	    msg->rx_len || msg->flags != MIPI_DSI_MSG_USE_LPM)
		return -EINVAL;
	switch (msg->type) {
	case MIPI_DSI_GENERIC_SHORT_WRITE_1_PARAM:
	case MIPI_DSI_DCS_SHORT_WRITE:
		if (msg->tx_len != 1)
			return -EINVAL;
		break;
	case MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM:
	case MIPI_DSI_DCS_SHORT_WRITE_PARAM:
		if (msg->tx_len != 2)
			return -EINVAL;
		break;
	case MIPI_DSI_GENERIC_LONG_WRITE:
	case MIPI_DSI_DCS_LONG_WRITE:
		if (msg->tx_len <= 2)
			return -EINVAL;
		break;
	default:
		return -EOPNOTSUPP;
	}
	if (panel->packets >= REPHONE_PANEL_PACKETS)
		return -E2BIG;
	ret = mipi_dsi_create_packet(&packet, msg);
	if (ret)
		return ret;
	if ((readl(test->regs + REPHONE_DSI_MODE) & 3) ||
	    readl(test->regs + REPHONE_DSI_INTEN) ||
	    (readl(test->regs + REPHONE_DSI_LCCON) & BIT(0)))
		return -EAGAIN;

	words = 1;
	queue[0] = (u32)packet.header[0] << 8;
	if (packet.payload_length) {
		words += DIV_ROUND_UP(packet.payload_length, 4);
		if (words > ARRAY_SIZE(queue))
			return -EMSGSIZE;
		queue[0] |= (packet.payload_length << 16) | 2;
		for (i = 0; i < packet.payload_length; i++)
			queue[1 + i / 4] |= (u32)packet.payload[i] << ((i % 4) * 8);
	} else {
		queue[0] |= (u32)packet.header[1] << 16 |
			    (u32)packet.header[2] << 24;
	}

	panel->last_type = msg->type;
	panel->last_command = *(const u8 *)msg->tx_buf;
	panel->last_length = msg->tx_len;
	start = ktime_get_ns();
	ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				 !(status & REPHONE_DSI_BUSY), 100, 100000);
	panel->last_status = status;
	if (ret)
		return ret;
	writel(status & ~(REPHONE_DSI_CMD_DONE | REPHONE_DSI_RD_READY),
	       test->regs + REPHONE_DSI_INTSTA);
	status = readl(test->regs + REPHONE_DSI_INTSTA);
	panel->last_status = status;
	if (status & (REPHONE_DSI_CMD_DONE | REPHONE_DSI_RD_READY))
		return -EBUSY;
	for (i = 0; i < words; i++)
		writel(queue[i], test->regs + REPHONE_DSI_CMDQ0 + i * 4);
	writel(words, test->regs + REPHONE_DSI_CMDQ_SIZE);
	writel(0, test->regs + REPHONE_DSI_START);
	writel(1, test->regs + REPHONE_DSI_START);
	ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				 (status & REPHONE_DSI_CMD_DONE) &&
				 !(status & REPHONE_DSI_BUSY), 100, 100000);
	panel->last_status = status;
	writel(0, test->regs + REPHONE_DSI_START);
	if (!ret && (status & REPHONE_DSI_RD_READY))
		ret = -EPROTO;
	dev_info(host->dev,
		 "Panel packet %u type=%#x command=%#x length=%u status=%#x result=%d elapsed_ns=%llu\n",
		 panel->packets + 1, panel->last_type, panel->last_command,
		 panel->last_length, status, ret, ktime_get_ns() - start);
	if (ret)
		return ret;
	panel->packets++;
	panel->bytes += msg->tx_len;
	return msg->tx_len;
}

static int rephone_dsi_panel_attach(struct mipi_dsi_host *host,
				    struct mipi_dsi_device *dsi)
{
	return dsi->channel == 0 && dsi->lanes == 4 &&
	       dsi->format == MIPI_DSI_FMT_RGB888 ? 0 : -EINVAL;
}

static int rephone_dsi_panel_detach(struct mipi_dsi_host *host,
				    struct mipi_dsi_device *dsi)
{
	return 0;
}

static const struct mipi_dsi_host_ops rephone_dsi_panel_ops = {
	.attach = rephone_dsi_panel_attach,
	.detach = rephone_dsi_panel_detach,
	.transfer = rephone_dsi_panel_transfer,
};

static void rephone_dsi_panel_host_unregister(void *data)
{
	mipi_dsi_host_unregister(data);
}

static int rephone_dsi_panel_init_probe(struct device *dev,
					struct rephone_dsi_native *test)
{
	const struct mipi_dsi_device_info info = { .type = "rephone-init-test" };
	struct rephone_dsi_panel_init *panel;
	int ret;

	if (!of_property_read_bool(dev->of_node, "gigaset,panel-init-test"))
		return 0;
	if (!of_find_property(dev->of_node, "panel-vsp-supply", NULL) ||
	    !of_find_property(dev->of_node, "panel-vsn-supply", NULL))
		return -EINVAL;
	panel = devm_kzalloc(dev, sizeof(*panel), GFP_KERNEL);
	if (!panel)
		return -ENOMEM;
	panel->owner = test;
	panel->lifecycle.vsp = devm_regulator_get(dev, "panel-vsp");
	if (IS_ERR(panel->lifecycle.vsp))
		return PTR_ERR(panel->lifecycle.vsp);
	panel->lifecycle.vsn = devm_regulator_get(dev, "panel-vsn");
	if (IS_ERR(panel->lifecycle.vsn))
		return PTR_ERR(panel->lifecycle.vsn);
	panel->lifecycle.reset = devm_gpiod_get(dev, "panel-reset", GPIOD_ASIS);
	if (IS_ERR(panel->lifecycle.reset))
		return PTR_ERR(panel->lifecycle.reset);
	if (!gpiod_is_active_low(panel->lifecycle.reset) ||
	    gpiod_get_direction(panel->lifecycle.reset) != 0 ||
	    gpiod_get_value_cansleep(panel->lifecycle.reset) != 0)
		return -EINVAL;
	panel->host.dev = dev;
	panel->host.ops = &rephone_dsi_panel_ops;
	ret = mipi_dsi_host_register(&panel->host);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, rephone_dsi_panel_host_unregister,
				       &panel->host);
	if (ret)
		return ret;
	panel->lifecycle.dsi = devm_mipi_dsi_device_register_full(dev, &panel->host, &info);
	if (IS_ERR(panel->lifecycle.dsi))
		return PTR_ERR(panel->lifecycle.dsi);
	panel->lifecycle.dsi->lanes = 4;
	panel->lifecycle.dsi->format = MIPI_DSI_FMT_RGB888;
	panel->lifecycle.dsi->mode_flags = MIPI_DSI_MODE_LPM;
	ret = devm_mipi_dsi_attach(dev, panel->lifecycle.dsi);
	if (ret)
		return ret;
	test->panel = panel;
	dev_info(dev, "Panel init diagnostic ready; reset and supplies remain unchanged\n");
	return 0;
}

static int rephone_dsi_panel_init_run(struct device *dev,
				      struct rephone_dsi_native *test)
{
	struct rephone_dsi_panel_init *panel = test->panel;
	struct clk *reference = clk_get_parent(test->hs);
	u32 saved_queue[REPHONE_PANEL_QUEUE_WORDS];
	u32 inten, mode, lccon, size, status;
	unsigned int i;
	int ret;

	if (!panel)
		return -ENODEV;
	if (panel->attempted)
		return -EALREADY;
	if (!test->powered || test->recovering || test->result ||
	    test->cycle_attempted || test->command_attempted)
		return -EINVAL;
	if (!reference || __clk_get_enable_count(test->hs) != 1 ||
	    __clk_get_enable_count(reference) != 2)
		return -EBUSY;
	if (regulator_get_voltage(panel->lifecycle.vsp) != 5500000 ||
	    regulator_get_voltage(panel->lifecycle.vsn) != 5500000 ||
	    regulator_is_enabled(panel->lifecycle.vsp) != 1 ||
	    regulator_is_enabled(panel->lifecycle.vsn) != 1 ||
	    gpiod_get_direction(panel->lifecycle.reset) != 0 ||
	    gpiod_get_value_cansleep(panel->lifecycle.reset) != 0)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		if (readl(test->regs + rephone_dsi_offsets[i]) != test->inherited[i])
			return -EAGAIN;
	mode = readl(test->regs + REPHONE_DSI_MODE);
	if ((mode & 3) != 1 || test->inherited[0] != 1)
		return -EINVAL;
	inten = readl(test->regs + REPHONE_DSI_INTEN);
	lccon = readl(test->regs + REPHONE_DSI_LCCON);
	size = readl(test->regs + REPHONE_DSI_CMDQ_SIZE);
	for (i = 0; i < ARRAY_SIZE(saved_queue); i++)
		saved_queue[i] = readl(test->regs + REPHONE_DSI_CMDQ0 + i * 4);
	panel->attempted = true;
	writel(0, test->regs + REPHONE_DSI_INTEN);
	readl(test->regs + REPHONE_DSI_INTEN);
	writel(0, test->regs + REPHONE_DSI_START);
	ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				 !(status & REPHONE_DSI_BUSY), 100, 100000);
	if (ret)
		goto restore_interrupts;
	panel->stopped_ns = ktime_get_ns();
	writel(mode & ~3U, test->regs + REPHONE_DSI_MODE);
	writel(lccon & ~BIT(0), test->regs + REPHONE_DSI_LCCON);
	usleep_range(1000, 2000);
	panel->deadline_ns = ktime_get_ns() + 8ULL * NSEC_PER_SEC;
	panel->active = true;
	ret = rephone_td4321_prepare(&panel->lifecycle);
	panel->active = false;
	if (ret)
		goto recover;
	if (ktime_get_ns() >= panel->deadline_ns) {
		ret = -ETIMEDOUT;
		goto recover;
	}
	if (panel->packets != REPHONE_PANEL_PACKETS || panel->bytes != REPHONE_PANEL_BYTES) {
		ret = -EIO;
		goto recover;
	}
	ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				 !(status & REPHONE_DSI_BUSY), 100, 100000);
	if (ret)
		goto recover;

	status = readl(test->regs + REPHONE_DSI_INTSTA);
	writel(status & ~(REPHONE_DSI_RD_READY | REPHONE_DSI_CMD_DONE),
	       test->regs + REPHONE_DSI_INTSTA);
	for (i = 0; i < ARRAY_SIZE(saved_queue); i++)
		writel(saved_queue[i], test->regs + REPHONE_DSI_CMDQ0 + i * 4);
	writel(size, test->regs + REPHONE_DSI_CMDQ_SIZE);
	writel(lccon, test->regs + REPHONE_DSI_LCCON);
	writel(mode, test->regs + REPHONE_DSI_MODE);
restore_interrupts:
	/* A stop timeout leaves the command queue and mode untouched. */
	writel(inten, test->regs + REPHONE_DSI_INTEN);
	for (i = 1; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		if (readl(test->regs + rephone_dsi_offsets[i]) != test->inherited[i]) {
			ret = -EIO;
			goto recover;
		}
	if (readl(test->regs + REPHONE_DSI_CMDQ_SIZE) != size) {
		ret = -EIO;
		goto recover;
	}
	for (i = 0; i < ARRAY_SIZE(saved_queue); i++)
		if (readl(test->regs + REPHONE_DSI_CMDQ0 + i * 4) != saved_queue[i]) {
			ret = -EIO;
			goto recover;
		}
	writel(0, test->regs + REPHONE_DSI_START);
	writel(1, test->regs + REPHONE_DSI_START);
	if (ret) {
		panel->restored = true;
		panel->restored_ns = ktime_get_ns();
		return ret; /* Stop timeout before any reset/init: original transport restored. */
	}
	ret = rephone_dsi_read_power_mode(dev, test);
	test->command_result = ret;
	if (ret)
		goto recover;
	panel->restored_ns = ktime_get_ns();
	panel->restored = true;
	dev_info(dev, "Panel reset/init passed: %u packets %u bytes, fresh power mode %#x; video restored\n",
		 panel->packets, panel->bytes, test->command_rx[0]);
	/* Retain references while the newly initialized panel supplies scanout. */
	return 0;
recover:
	panel->active = false;
	writel(0, test->regs + REPHONE_DSI_START);
	writel(0, test->regs + REPHONE_DSI_INTEN);
	dev_crit(dev, "Panel init failed %d at packet %u command %#x status %#x; recovery reboot\n",
		 ret, panel->packets + 1, panel->last_command, panel->last_status);
	if (!test->recovering) {
		test->recovering = true;
		orderly_reboot();
	}
	return ret;
}

static ssize_t panel_init_test_store(struct device *dev,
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
	ret = rephone_dsi_panel_init_run(dev, test);
	if (test->panel && ret != -EALREADY)
		test->panel->result = ret;
	mutex_unlock(&test->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(panel_init_test);

static ssize_t panel_init_state_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	struct rephone_dsi_panel_init *panel = test->panel;
	ssize_t length;

	if (!panel)
		return sysfs_emit(buf, "ready=0\n");
	mutex_lock(&test->lock);
	length = sysfs_emit(buf,
		"ready=1 attempted=%u restored=%u prepared=%u result=%d packets=%u bytes=%u last_type=%#x last_command=%#x last_length=%u last_status=%#x stopped_ns=%llu restored_ns=%llu\n",
		panel->attempted, panel->restored, panel->lifecycle.prepared, panel->result,
		panel->packets, panel->bytes, panel->last_type, panel->last_command,
		panel->last_length, panel->last_status, panel->stopped_ns, panel->restored_ns);
	mutex_unlock(&test->lock);
	return length;
}
static DEVICE_ATTR_RO(panel_init_state);
#endif

static struct attribute *rephone_dsi_native_attrs[] = {
#ifdef CONFIG_DRM_REPHONE_DMA_SCANOUT_TEST
	&dev_attr_dma_scanout_test.attr,
	&dev_attr_dma_scanout_state.attr,
#endif
#ifdef CONFIG_DRM_REPHONE_SCANOUT_CYCLE
	&dev_attr_scanout_cycle_test.attr,
	&dev_attr_scanout_cycle_state.attr,
#endif
	&dev_attr_native_phy_test.attr,
	&dev_attr_native_phy_state.attr,
	&dev_attr_native_phy_cycle.attr,
	&dev_attr_native_phy_cycle_state.attr,
	&dev_attr_panel_power_mode.attr,
	&dev_attr_panel_power_mode_state.attr,
#ifdef CONFIG_DRM_REPHONE_PANEL_INIT_TEST
	&dev_attr_panel_init_test.attr,
	&dev_attr_panel_init_state.attr,
#endif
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

#ifdef CONFIG_DRM_REPHONE_PANEL_INIT_TEST
	ret = rephone_dsi_panel_init_probe(dev, test);
	if (ret)
		dev_warn(dev, "Panel init diagnostic unavailable: %d; retaining capture clocks\n", ret);
#endif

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
