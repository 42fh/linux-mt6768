// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6768 legacy sensor hub firmware startup.
 * Loader layout follows the MediaTek MT6768 vendor SCP handoff and the
 * Gigaset Rephone stock loader verified on hardware.
 */
#include <linux/bitops.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/workqueue.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_reserved_mem.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#define SCP_FW_DIR		"mediatek/mt6768/rephone/"
#define SCP_LOADER_FIRMWARE	SCP_FW_DIR "loader.bin"
#define SCP_MAIN_FIRMWARE	SCP_FW_DIR "sensorhub.bin"
#define SCP_DRAM_FIRMWARE	SCP_FW_DIR "sensorhub-dram.bin"

#define SCP_RESET		0x0000
#define SCP_IRQ_STATUS		0x001c
#define SCP_IRQ_IPC		BIT(0)
#define SCP_IRQ_WATCHDOG	BIT(8)
#define SCP_TO_SPM		0x0020
#define SCP_HOST_IPI		0x0028
#define SCP_HOST_AWAKE		BIT(2)
#define SCP_SYS_CTRL		0x00e4
#define SCP_AHB_SLICE_POST_WT	BIT(1)

#define SCP_TCM_PDN		0x002c
#define SCP_L1_PDN		0x0080
#define SCP_TCM_TAIL_PDN	0x0094

#define SCP_LOADER_INFO		0x0400
#define SCP_IPI_RX		0x05c0
#define SCP_IPI_DATA		0x0010
#define SCP_IPI_TX		0x06e0
#define SCP_HOST_SEND		BIT(0)
#define SCP_IPI_LOGGER		4
#define SCP_IPI_SENSOR		8
#define SCP_IPI_READY		12
#define SCP_IPI_NANOHUB		24
#define SCP_IPI_NANOHUB_ACK	25
#define SCP_NANOHUB_WRITE	0x1091
#define SCP_NANOHUB_SYNC		0x31
/* The firmware rounds this request to its supported rates. */
#define SCP_VECTOR_REQUEST_RATE	(20 * 1024)
#define SCP_SENSOR_ACCEL	0
#define SCP_SENSOR_MAG		1
#define SCP_SENSOR_GYRO		3
#define SCP_SENSOR_LIGHT	4
#define SCP_SENSOR_PROXIMITY	7
#define SCP_ON_CHANGE_RATE	0xffffff01
#define SCP_PROX_NEAR_LEVEL	1
#define SCP_PROX_FIFO_NEAR	0
#define SCP_PROX_FIFO_FAR	5
#define SCP_OPTICAL_IDLE_MS	2000
#define SCP_TCM_SIZE		SZ_512K
#define SCP_FIRMWARE_OFFSET	0x0800
#define SCP_DRAM_OFFSET		0x80000
#define SCP_BACKUP_OFFSET	0x180000
#define SCP_DRAM_CAPACITY	SZ_1M
#define SCP_SENSOR_NOTIFY	6
#define SCP_SENSOR_INIT_DONE	0
#define SCP_SENSOR_GET_DATA	2
#define SCP_SENSOR_SET_FIFO	4
#define SCP_FIFO_RECORD_SIZE	68
#define SCP_FIFO_HEADER_SIZE	16
#define SCP_FIFO_BYTES		((SZ_1M - SCP_FIFO_HEADER_SIZE) / \
				 SCP_FIFO_RECORD_SIZE * SCP_FIFO_RECORD_SIZE)
#define SCP_LOGGER_OFFSET	(SZ_1M + SZ_4K)
#define SCP_LOGGER_MAGIC	0x504c5402
#define SCP_LOGGER_ACK		0x5a5a5a5a
#define SCP_AWAKE_SET		0xb14
#define SCP_AWAKE_CLEAR		0xb18
#define SCP_AWAKE_MAGIC		0xa0
#define SCP_AWAKE_LOCK		BIT(0)
#define SCP_AWAKE_UNLOCK	BIT(1)

struct mt6768_scp_scan {
	s32 values[3];
	aligned_s64 timestamp;
};

struct mt6768_scp_sensor {
	struct mt6768_scp *scp;
	struct iio_dev *iio;
	struct iio_mount_matrix orientation;
	struct completion sample_ready;
	struct delayed_work idle_work;
	struct mt6768_scp_scan sample;
	u64 last_hub_time;
	s64 time_offset;
	clockid_t timestamp_clock;
	u32 request_rate;
	int scale_divisor;
	int sample_hz;
	u8 id;
	bool active;
	bool buffered;
};

struct mt6768_scp {
	void __iomem *tcm;
	void __iomem *cfg;
	void __iomem *clocks;
	void __iomem *staging;
	void __iomem *shared;
	struct regmap *infra;
	struct completion ready;
	struct completion sensor_ready;
	struct completion fifo_ready;
	struct completion nano_ready;
	struct completion snapshot_ready;
	struct delayed_work capture_work;
	struct mutex sensor_lock;
	struct mt6768_scp_sensor *sensors[8];
	unsigned int active_sensors;
	unsigned int active_optical;
	u8 nano_reply[272];
	u32 nano_reply_size;
	u32 snapshot_request;
	u32 snapshot_value;
	int snapshot_error;
	u32 sequence;
	u32 read_pos;
	u32 shared_phys;
	bool logger_present;
	int fifo_error;
	u32 saved_pdn;
	u32 saved_l1_pdn;
	u32 saved_tail_pdn;
	bool post_write_enabled_by_driver;
	int boot_error;
};

static irqreturn_t mt6768_scp_irq(int irq, void *data)
{
	struct mt6768_scp *scp = data;
	u32 status = readl(scp->cfg + SCP_IRQ_STATUS);
	void __iomem *rx = scp->tcm + SCP_IPI_RX;
	struct completion *done = NULL;
	u32 id, size, header;

	if (!(status & (SCP_IRQ_IPC | SCP_IRQ_WATCHDOG)))
		return IRQ_NONE;

	if (status & SCP_IRQ_WATCHDOG) {
		writel(0, scp->cfg + SCP_RESET);
		WRITE_ONCE(scp->boot_error, -EIO);
		complete_all(&scp->ready);
		complete_all(&scp->sensor_ready);
		complete_all(&scp->fifo_ready);
		complete_all(&scp->nano_ready);
		complete_all(&scp->snapshot_ready);
	} else {
		id = readl(rx);
		size = readl(rx + sizeof(u32));
		header = readl(rx + SCP_IPI_DATA);
		switch (id) {
		case SCP_IPI_READY:
			if (size != sizeof(u32) || header != SCP_TCM_SIZE)
				WRITE_ONCE(scp->boot_error, -EPROTO);
			done = &scp->ready;
			break;
		case SCP_IPI_LOGGER:
			/* Firmware supplies a word address in its own SRAM. */
			if (size == 5 * sizeof(u32) &&
			    header >= SCP_FIRMWARE_OFFSET &&
			    header < SCP_TCM_SIZE && IS_ALIGNED(header, 4)) {
				writel(scp->shared_phys + SCP_LOGGER_OFFSET,
				       scp->tcm + header);
				WRITE_ONCE(scp->logger_present, true);
			}
			break;
		case SCP_IPI_NANOHUB:
			if (size >= 14 && size <= sizeof(scp->nano_reply)) {
				u32 i;

				for (i = 0; i < ALIGN(size, 4); i += sizeof(u32))
					put_unaligned_le32(readl(rx + SCP_IPI_DATA + i),
							   scp->nano_reply + i);
				scp->nano_reply_size = size;
				done = &scp->nano_ready;
			}
			break;
		case SCP_IPI_SENSOR:
			if (size < sizeof(u32) || size > 272)
				break;
			if (header == (SCP_SENSOR_NOTIFY << 8 | 0xff |
				       SCP_SENSOR_INIT_DONE << 16)) {
				done = &scp->sensor_ready;
			} else if ((header & 0xffff) == SCP_SENSOR_SET_FIFO << 8) {
				scp->fifo_error = header & GENMASK(23, 16) ? -EIO : 0;
				done = &scp->fifo_ready;
			} else if ((header & 0xffff) == READ_ONCE(scp->snapshot_request) &&
				   (header & GENMASK(15, 8)) == SCP_SENSOR_GET_DATA << 8) {
				unsigned int offset = (header & 0xff) == SCP_SENSOR_PROXIMITY ?
						      20 : 16;

				scp->snapshot_error = header & GENMASK(23, 16) ? -EIO : 0;
				if (size < offset + sizeof(u32))
					scp->snapshot_error = -EPROTO;
				else
					scp->snapshot_value = readl(rx + SCP_IPI_DATA + offset);
				done = &scp->snapshot_ready;
			}
			break;
		}
	}

	if (status & SCP_IRQ_IPC) {
		writel(SCP_HOST_AWAKE, scp->cfg + SCP_HOST_IPI);
		writel(1, scp->cfg + SCP_TO_SPM);
	}
	writel(status & (SCP_IRQ_IPC | SCP_IRQ_WATCHDOG), scp->cfg + SCP_IRQ_STATUS);
	if (done)
		complete(done);
	return IRQ_HANDLED;
}

static void mt6768_scp_power_down(void *data)
{
	struct mt6768_scp *scp = data;
	u32 sys_ctrl;

	writel(0, scp->cfg + SCP_RESET);
	readl(scp->cfg + SCP_RESET);
	if (scp->post_write_enabled_by_driver) {
		sys_ctrl = readl(scp->cfg + SCP_SYS_CTRL);
		writel(sys_ctrl & ~SCP_AHB_SLICE_POST_WT, scp->cfg + SCP_SYS_CTRL);
	}
	writel(scp->saved_tail_pdn, scp->clocks + SCP_TCM_TAIL_PDN);
	writel(scp->saved_l1_pdn, scp->clocks + SCP_L1_PDN);
	writel(scp->saved_pdn, scp->clocks + SCP_TCM_PDN);
}

static void mt6768_scp_write_image(void __iomem *to, const struct firmware *fw)
{
	size_t offset = 0;
	u32 tail = 0;

	while (offset + sizeof(u32) <= fw->size) {
		writel_relaxed(get_unaligned_le32(fw->data + offset), to + offset);
		offset += sizeof(u32);
	}
	if (offset != fw->size) {
		memcpy(&tail, fw->data + offset, fw->size - offset);
		writel_relaxed(le32_to_cpu((__force __le32)tail), to + offset);
	}
}

static int mt6768_scp_stage(struct device *dev, struct mt6768_scp *scp, u32 base)
{
	const struct firmware *loader, *main, *dram;
	void __iomem *info = scp->tcm + SCP_LOADER_INFO;
	u32 banks;
	int ret;

	ret = request_firmware(&loader, SCP_LOADER_FIRMWARE, dev);
	if (ret)
		return ret;
	ret = request_firmware(&main, SCP_MAIN_FIRMWARE, dev);
	if (ret)
		goto release_loader;
	ret = request_firmware(&dram, SCP_DRAM_FIRMWARE, dev);
	if (ret)
		goto release_main;

	/* The stock loader copies the main image in aligned 32-bit words. */
	if (loader->size < 8 || loader->size > SCP_IPI_RX ||
	    !IS_ALIGNED(loader->size, 4) ||
	    main->size < 8 || main->size > SCP_TCM_SIZE - SCP_FIRMWARE_OFFSET ||
	    !IS_ALIGNED(main->size, 4) ||
	    !dram->size || dram->size > SCP_DRAM_CAPACITY) {
		ret = -EINVAL;
		goto release_dram;
	}

	/* Clear one power-down bit at a time, as on the stock MT6768. */
	banks = scp->saved_pdn;
	while (banks) {
		banks &= ~BIT(fls(banks) - 1);
		writel(banks, scp->clocks + SCP_TCM_PDN);
	}
	writel(0, scp->clocks + SCP_L1_PDN);
	writel(0, scp->clocks + SCP_TCM_TAIL_PDN);
	readl(scp->clocks + SCP_TCM_TAIL_PDN);

	mt6768_scp_write_image(scp->staging, loader);
	mt6768_scp_write_image(scp->staging + SCP_FIRMWARE_OFFSET, main);
	memset_io(scp->staging + SCP_DRAM_OFFSET, 0, 2 * SCP_DRAM_CAPACITY);
	mt6768_scp_write_image(scp->staging + SCP_DRAM_OFFSET, dram);
	mt6768_scp_write_image(scp->staging + SCP_BACKUP_OFFSET, dram);
	mt6768_scp_write_image(scp->tcm, loader);

	for (banks = SCP_LOADER_INFO; banks < SCP_FIRMWARE_OFFSET; banks += sizeof(u32))
		writel_relaxed(0, scp->tcm + banks);
	writel(base, info);
	writel(loader->size, info + 0x04);
	writel(base + SCP_FIRMWARE_OFFSET, info + 0x08);
	writel(main->size, info + 0x0c);
	writel(base + SCP_DRAM_OFFSET, info + 0x10);
	writel(dram->size, info + 0x14);
	writel(base + SCP_BACKUP_OFFSET, info + 0x18);
	/* Stock LK initializes both cache configuration words to 0x10d. */
	writel(0x10d, info + 0x28);
	writel(0x10d, info + 0x2c);
	/* Publish the staged images and descriptor before releasing SCP reset. */
	wmb();
	if (readl(scp->tcm) != get_unaligned_le32(loader->data) ||
	    readl(scp->tcm + 4) != get_unaligned_le32(loader->data + 4) ||
	    readl(info + 8) != base + SCP_FIRMWARE_OFFSET ||
	    readl(scp->staging + SCP_FIRMWARE_OFFSET) != get_unaligned_le32(main->data)) {
		dev_err(dev, "SCP image readback failed: vectors=%#x/%#x pdn=%#x\n",
			readl(scp->tcm), readl(scp->tcm + 4),
			readl(scp->clocks + SCP_TCM_PDN));
		ret = -EIO;
	}

release_dram:
	release_firmware(dram);
release_main:
	release_firmware(main);
release_loader:
	release_firmware(loader);
	return ret;
}

static int mt6768_scp_awake(struct mt6768_scp *scp, u32 bit)
{
	unsigned int value;
	int ret;

	ret = regmap_write(scp->infra, SCP_AWAKE_SET, SCP_AWAKE_MAGIC | bit);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(scp->infra, SCP_AWAKE_SET, value,
				       (value & 0xf0) != SCP_AWAKE_MAGIC ||
				       !(value & bit), 10, 100000);
	if (ret)
		return ret;
	ret = regmap_write(scp->infra, SCP_AWAKE_CLEAR, value);
	if (ret)
		return ret;
	return (value & 0xf0) == SCP_AWAKE_MAGIC ? 0 : -EIO;
}

/* Probe is the only transmitter until the sensor interface is registered. */
static int mt6768_scp_send_bytes(struct mt6768_scp *scp, u32 id,
				 const u32 *payload, size_t len)
{
	void __iomem *tx = scp->tcm + SCP_IPI_TX;
	u32 value;
	size_t i;
	int ret;

	ret = mt6768_scp_awake(scp, SCP_AWAKE_LOCK);
	if (ret)
		return ret;
	ret = readl_poll_timeout(scp->cfg + SCP_HOST_IPI, value,
				 !(value & SCP_HOST_SEND), 20, 100000);
	if (!ret) {
		for (i = 0; i < DIV_ROUND_UP(len, sizeof(u32)); i++)
			writel(payload[i], tx + SCP_IPI_DATA + i * sizeof(u32));
		writel(len, tx + sizeof(u32));
		writel(id, tx);
		readl(tx);
		writel(SCP_HOST_SEND, scp->cfg + SCP_HOST_IPI);
	}
	mt6768_scp_awake(scp, SCP_AWAKE_UNLOCK);
	return ret;
}

static int mt6768_scp_configure(struct mt6768_scp *scp)
{
	void __iomem *logger = scp->shared + SCP_LOGGER_OFFSET;
	u32 fifo_size = SCP_FIFO_BYTES / SCP_FIFO_RECORD_SIZE * SCP_FIFO_RECORD_SIZE;
	u32 log_ack[] = { SCP_LOGGER_ACK };
	u32 config[] = { SCP_SENSOR_SET_FIFO << 8, scp->shared_phys,
			 fifo_size, 0, 0, 0, 0 };
	int ret;

	if (!wait_for_completion_timeout(&scp->sensor_ready, msecs_to_jiffies(5000)))
		return -ETIMEDOUT;
	ret = READ_ONCE(scp->boot_error);
	if (ret)
		return ret;
	if (READ_ONCE(scp->logger_present)) {
		ret = mt6768_scp_send_bytes(scp, SCP_IPI_LOGGER, log_ack, sizeof(log_ack));
		if (ret)
			return ret;
		writel(1, logger + 8);
	}
	writel(fifo_size, scp->shared + 8);
	ret = mt6768_scp_send_bytes(scp, SCP_IPI_SENSOR, config, sizeof(config));
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&scp->fifo_ready, msecs_to_jiffies(1000)))
		return -ETIMEDOUT;
	ret = READ_ONCE(scp->boot_error);
	return ret ? ret : scp->fifo_error;
}

static u32 mt6768_scp_crc(const u8 *bytes, size_t len)
{
	u32 crc = U32_MAX, word;
	size_t i;
	unsigned int bit;

	/* The wire CRC consumes little-endian words and pads the last one. */
	for (i = 0; i < len; i += sizeof(u32)) {
		word = get_unaligned_le32(bytes + i);
		if (len - i < sizeof(u32))
			word &= GENMASK((len - i) * 8 - 1, 0);
		crc ^= word;
		for (bit = 0; bit < 32; bit++)
			crc = (crc << 1) ^ (crc & BIT(31) ? 0x04c11db7 : 0);
	}
	return crc;
}

static int mt6768_scp_enable_sensor(struct mt6768_scp_sensor *sensor, bool enable)
{
	struct mt6768_scp *scp = sensor->scp;
	u8 frame[36] = { SCP_NANOHUB_SYNC };
	u32 payload[9], size, reason, sequence = ++scp->sequence;
	const u8 *reply = scp->nano_reply;
	unsigned int i, attempt;
	int ret;

	put_unaligned_le32(sequence, frame + 1);
	put_unaligned_le32(SCP_NANOHUB_WRITE, frame + 5);
	frame[9] = 20;
	put_unaligned_le32(0x300, frame + 10); /* Sensor configuration event */
	put_unaligned_le32(enable ? sensor->request_rate : 0, frame + 22);
	frame[26] = sensor->id + 1; /* Android sensor type */
	frame[27] = enable;
	put_unaligned_le32(mt6768_scp_crc(frame, 30), frame + 30);
	for (i = 0; i < ARRAY_SIZE(payload); i++)
		payload[i] = get_unaligned_le32(frame + i * sizeof(u32));

	reinit_completion(&scp->nano_ready);
	/* The mailbox length is in bytes, including the unpadded CRC. */
	ret = mt6768_scp_send_bytes(scp, SCP_IPI_NANOHUB, payload, 34);
	if (ret)
		return ret;

	for (attempt = 0; attempt < 2; attempt++) {
		if (!wait_for_completion_timeout(&scp->nano_ready, msecs_to_jiffies(800)))
			return -ETIMEDOUT;
		ret = READ_ONCE(scp->boot_error);
		if (ret)
			return ret;
		size = scp->nano_reply_size;
		if (reply[0] != SCP_NANOHUB_SYNC ||
		    get_unaligned_le32(reply + 1) != sequence ||
		    size != 14 + reply[9] ||
		    mt6768_scp_crc(reply, size - 4) != get_unaligned_le32(reply + size - 4))
			return -EPROTO;
		reason = get_unaligned_le32(reply + 5);
		ret = reason == SCP_NANOHUB_WRITE && reply[9] == 1 && reply[10] == 1;
		reinit_completion(&scp->nano_ready);
		if (mt6768_scp_send_bytes(scp, SCP_IPI_NANOHUB_ACK, &size, sizeof(size)))
			return -EIO;
		if (reason == SCP_NANOHUB_WRITE)
			return ret ? 0 : -EIO;
		if (reason)
			return -EIO;
	}
	return -EPROTO;
}

/* All firmware channels share one ring and one mailbox transaction stream. */
static int mt6768_scp_drain_fifo(struct mt6768_scp *scp)
{
	unsigned int remaining = 256;
	u32 write_pos;

	lockdep_assert_held(&scp->sensor_lock);

	write_pos = readl(scp->shared + 4);
	if (write_pos >= SCP_FIFO_BYTES || write_pos % SCP_FIFO_RECORD_SIZE)
		return -EPROTO;

	/* Only an idle hub can discard all records from a previous enable. */
	if (!scp->active_sensors && !scp->active_optical) {
		scp->read_pos = write_pos;
		writel(write_pos, scp->shared);
		return 0;
	}

	while (scp->read_pos != write_pos && remaining--) {
		void __iomem *record = scp->shared + SCP_FIFO_HEADER_SIZE + scp->read_pos;
		struct mt6768_scp_scan scan = {};
		struct mt6768_scp_sensor *sensor = NULL;
		u32 header = readl(record);
		u32 id = header & 0xff;
		u64 timestamp;
		unsigned int i;

		if (!(header & 0xff00) && id < ARRAY_SIZE(scp->sensors))
			sensor = scp->sensors[id];

		if (sensor && sensor->active && !sensor->sample_hz) {
			if (id == SCP_SENSOR_PROXIMITY) {
				u32 state = readl(record + 16);

				if (state != SCP_PROX_FIFO_NEAR && state != SCP_PROX_FIFO_FAR)
					goto advance;
				sensor->sample.values[0] = state == SCP_PROX_FIFO_NEAR ?
					2 * SCP_PROX_NEAR_LEVEL : 0;
			}
			complete_all(&sensor->sample_ready);
		}
		if (sensor && sensor->active && sensor->sample_hz) {
			timestamp = readl(record + 4);
			timestamp |= (u64)readl(record + 8) << 32;
			if (timestamp > sensor->last_hub_time) {
				clockid_t clock = iio_device_get_clock(sensor->iio);

				for (i = 0; i < ARRAY_SIZE(scan.values); i++)
					scan.values[i] = readl(record + 12 + i * sizeof(u32));
				if (!sensor->last_hub_time || clock != sensor->timestamp_clock) {
					sensor->time_offset =
						iio_get_time_ns(sensor->iio) - timestamp;
					sensor->timestamp_clock = clock;
				}
				scan.timestamp = timestamp + sensor->time_offset;
				sensor->last_hub_time = timestamp;
				sensor->sample = scan;
				if (sensor->buffered)
					iio_push_to_buffers_with_ts(sensor->iio, &scan,
								    sizeof(scan), scan.timestamp);
				else
					complete_all(&sensor->sample_ready);
			}
		}

advance:
		scp->read_pos += SCP_FIFO_RECORD_SIZE;
		if (scp->read_pos == SCP_FIFO_BYTES)
			scp->read_pos = 0;
		writel(scp->read_pos, scp->shared);
	}

	/* Don't admit a new client while older records are still pending. */
	return scp->read_pos == write_pos ? 0 : -EAGAIN;
}

static void mt6768_scp_capture(struct work_struct *work)
{
	struct mt6768_scp *scp = container_of(to_delayed_work(work), struct mt6768_scp,
					      capture_work);

	mutex_lock(&scp->sensor_lock);
	if ((scp->active_sensors || scp->active_optical) && !READ_ONCE(scp->boot_error)) {
		mt6768_scp_drain_fifo(scp);
		schedule_delayed_work(&scp->capture_work,
				      msecs_to_jiffies(scp->active_sensors ? 20 : 100));
	}
	mutex_unlock(&scp->sensor_lock);
}

static void mt6768_scp_cancel_capture(void *data)
{
	struct mt6768_scp *scp = data;

	cancel_delayed_work_sync(&scp->capture_work);
	cancel_delayed_work_sync(&scp->sensors[SCP_SENSOR_LIGHT]->idle_work);
	cancel_delayed_work_sync(&scp->sensors[SCP_SENSOR_PROXIMITY]->idle_work);
}

static int mt6768_scp_begin_capture(struct mt6768_scp_sensor *sensor, bool buffered)
{
	struct mt6768_scp *scp = sensor->scp;
	int ret;

	mutex_lock(&scp->sensor_lock);
	ret = READ_ONCE(scp->boot_error);
	if (ret)
		goto unlock;

	ret = mt6768_scp_drain_fifo(scp);
	if (ret)
		goto unlock;

	ret = mt6768_scp_enable_sensor(sensor, true);
	if (ret)
		goto unlock;

	reinit_completion(&sensor->sample_ready);
	sensor->buffered = buffered;
	sensor->active = true;
	scp->active_sensors++;
	mod_delayed_work(system_wq, &scp->capture_work, 0);
unlock:
	mutex_unlock(&scp->sensor_lock);
	return ret;
}

static int mt6768_scp_end_capture(struct mt6768_scp_sensor *sensor)
{
	struct mt6768_scp *scp = sensor->scp;
	int ret = 0;

	mutex_lock(&scp->sensor_lock);
	sensor->active = false;
	scp->active_sensors--;
	if (!READ_ONCE(scp->boot_error))
		ret = mt6768_scp_enable_sensor(sensor, false);
	mutex_unlock(&scp->sensor_lock);
	return ret;
}

static int mt6768_scp_buffer_enable(struct iio_dev *indio_dev)
{
	return mt6768_scp_begin_capture(iio_priv(indio_dev), true);
}

static int mt6768_scp_buffer_disable(struct iio_dev *indio_dev)
{
	return mt6768_scp_end_capture(iio_priv(indio_dev));
}

static int mt6768_scp_sample(struct mt6768_scp_sensor *sensor, int index, int *value)
{
	struct mt6768_scp *scp = sensor->scp;
	unsigned long ready;
	int ret, stop;

	ret = mt6768_scp_begin_capture(sensor, false);
	if (ret)
		return ret;

	ready = wait_for_completion_timeout(&sensor->sample_ready, msecs_to_jiffies(750));
	mutex_lock(&scp->sensor_lock);
	ret = READ_ONCE(scp->boot_error);
	if (!ret && !ready)
		ret = -ETIMEDOUT;
	if (!ret)
		*value = sensor->sample.values[index];
	mutex_unlock(&scp->sensor_lock);

	stop = mt6768_scp_end_capture(sensor);
	return ret ? ret : stop;
}

/* Optical sensors report changes to the FIFO; use the hub snapshot RPC for polling. */
static void mt6768_scp_optical_idle(struct work_struct *work)
{
	struct mt6768_scp_sensor *sensor =
		container_of(to_delayed_work(work), struct mt6768_scp_sensor, idle_work);
	struct mt6768_scp *scp = sensor->scp;

	mutex_lock(&scp->sensor_lock);
	if (!delayed_work_pending(&sensor->idle_work) && sensor->active) {
		if (READ_ONCE(scp->boot_error) || !mt6768_scp_enable_sensor(sensor, false)) {
			sensor->active = false;
			scp->active_optical--;
		} else {
			mod_delayed_work(system_wq, &sensor->idle_work,
					 msecs_to_jiffies(SCP_OPTICAL_IDLE_MS));
		}
	}
	mutex_unlock(&scp->sensor_lock);
}

static int mt6768_scp_optical_sample(struct mt6768_scp_sensor *sensor, int *value)
{
	struct mt6768_scp *scp = sensor->scp;
	u32 request = sensor->id | SCP_SENSOR_GET_DATA << 8;
	int ret;

	mutex_lock(&scp->sensor_lock);
	ret = READ_ONCE(scp->boot_error);
	if (ret)
		goto unlock;
	if (!sensor->active) {
		ret = mt6768_scp_drain_fifo(scp);
		if (ret)
			goto unlock;
		ret = mt6768_scp_enable_sensor(sensor, true);
		if (ret)
			goto unlock;
		reinit_completion(&sensor->sample_ready);
		sensor->active = true;
		scp->active_optical++;
		schedule_delayed_work(&scp->capture_work, 0);
		mutex_unlock(&scp->sensor_lock);
		/* The first optical event signals that the converter has settled. */
		wait_for_completion_timeout(&sensor->sample_ready, msecs_to_jiffies(600));
		mutex_lock(&scp->sensor_lock);
		ret = READ_ONCE(scp->boot_error);
		if (ret)
			goto idle;
	}

	/* A proximity change record is authoritative while this sensor stays enabled. */
	if (sensor->id == SCP_SENSOR_PROXIMITY && completion_done(&sensor->sample_ready)) {
		*value = sensor->sample.values[0];
		goto idle;
	}

	reinit_completion(&scp->snapshot_ready);
	WRITE_ONCE(scp->snapshot_request, request);
	ret = mt6768_scp_send_bytes(scp, SCP_IPI_SENSOR, &request, sizeof(request));
	if (!ret && !wait_for_completion_timeout(&scp->snapshot_ready, msecs_to_jiffies(600)))
		ret = -ETIMEDOUT;
	WRITE_ONCE(scp->snapshot_request, 0);
	if (!ret)
		ret = READ_ONCE(scp->boot_error);
	if (!ret)
		ret = scp->snapshot_error;
	if (!ret) {
		u32 reading = scp->snapshot_value;

		if (sensor->id == SCP_SENSOR_PROXIMITY) {
			/* The snapshot oneshot is 0 for near and 1 for far. */
			if (reading > 1)
				ret = -EPROTO;
			else
				*value = reading ? 0 : 2 * SCP_PROX_NEAR_LEVEL;
		} else if (reading > INT_MAX) {
			ret = -EPROTO;
		} else {
			*value = reading;
		}
	}
idle:
	mod_delayed_work(system_wq, &sensor->idle_work, msecs_to_jiffies(SCP_OPTICAL_IDLE_MS));
unlock:
	mutex_unlock(&scp->sensor_lock);
	return ret;
}

static int mt6768_scp_read_raw(struct iio_dev *indio_dev,
			     const struct iio_chan_spec *chan, int *val, int *val2, long mask)
{
	struct mt6768_scp_sensor *sensor = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
		if (sensor->sample_hz)
			ret = mt6768_scp_sample(sensor, chan->scan_index, val);
		else
			ret = mt6768_scp_optical_sample(sensor, val);
		iio_device_release_direct(indio_dev);
		return ret ? ret : IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = 1;
		*val2 = sensor->scale_divisor;
		return IIO_VAL_FRACTIONAL;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = sensor->sample_hz;
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static const struct iio_mount_matrix *
mt6768_scp_mount_matrix(const struct iio_dev *indio_dev, const struct iio_chan_spec *chan)
{
	struct mt6768_scp_sensor *sensor = iio_priv(indio_dev);

	return &sensor->orientation;
}

static const struct iio_chan_spec_ext_info mt6768_scp_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_TYPE, mt6768_scp_mount_matrix),
	{ }
};

#define SCP_VECTOR_CHAN(channel_type, axis, idx, ext) {		\
	.type = (channel_type),					\
	.modified = 1,						\
	.channel2 = IIO_MOD_ ## axis,				\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |	\
				    BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.scan_index = (idx),					\
	.scan_type = { .sign = 's', .realbits = 32, .storagebits = 32, \
		       .endianness = IIO_CPU },				\
	.ext_info = (ext),					\
}

#define SCP_VECTOR_CHANNELS(name, type, ext)				\
static const struct iio_chan_spec name[] = {				\
	SCP_VECTOR_CHAN(type, X, 0, ext),					\
	SCP_VECTOR_CHAN(type, Y, 1, ext),					\
	SCP_VECTOR_CHAN(type, Z, 2, ext),					\
	IIO_CHAN_SOFT_TIMESTAMP(3),					\
}

SCP_VECTOR_CHANNELS(mt6768_scp_accel_channels, IIO_ACCEL, mt6768_scp_ext_info);
SCP_VECTOR_CHANNELS(mt6768_scp_gyro_channels, IIO_ANGL_VEL, NULL);
SCP_VECTOR_CHANNELS(mt6768_scp_mag_channels, IIO_MAGN, NULL);

static const struct iio_chan_spec mt6768_scp_light_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.scan_index = -1,
	},
};

static ssize_t mt6768_scp_proximity_nearlevel(struct iio_dev *indio_dev, uintptr_t priv,
					     const struct iio_chan_spec *chan, char *buf)
{
	return sysfs_emit(buf, "%u\n", SCP_PROX_NEAR_LEVEL);
}

static const struct iio_chan_spec_ext_info mt6768_scp_prox_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = mt6768_scp_proximity_nearlevel,
	},
	{ }
};

static const struct iio_chan_spec mt6768_scp_prox_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.ext_info = mt6768_scp_prox_ext_info,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.scan_index = -1,
	},
};

static const struct mt6768_scp_sensor_spec {
	const char *name;
	const struct iio_chan_spec *channels;
	unsigned int num_channels;
	int scale_divisor;
	int sample_hz;
	u8 id;
} mt6768_scp_sensor_specs[] = {
	{
		.name = "mt6768-scp-accelerometer",
		.channels = mt6768_scp_accel_channels,
		.num_channels = ARRAY_SIZE(mt6768_scp_accel_channels),
		.scale_divisor = 1000,
		.sample_hz = 25,
		.id = SCP_SENSOR_ACCEL,
	}, {
		.name = "mt6768-scp-gyroscope",
		.channels = mt6768_scp_gyro_channels,
		.num_channels = ARRAY_SIZE(mt6768_scp_gyro_channels),
		/* The vendor gyrohub ABI uses 7505747 counts per rad/s. */
		.scale_divisor = 7505747,
		.sample_hz = 25,
		.id = SCP_SENSOR_GYRO,
	}, {
		.name = "mt6768-scp-magnetometer",
		.channels = mt6768_scp_mag_channels,
		.num_channels = ARRAY_SIZE(mt6768_scp_mag_channels),
		/* The vendor maghub ABI uses 100 counts per microtesla. */
		.scale_divisor = 10000, /* Counts per gauss for IIO */
		.sample_hz = 50,
		.id = SCP_SENSOR_MAG,
	}, {
		.name = "mt6768-scp-ambient-light",
		.channels = mt6768_scp_light_channels,
		.num_channels = ARRAY_SIZE(mt6768_scp_light_channels),
		.id = SCP_SENSOR_LIGHT,
	}, {
		.name = "mt6768-scp-proximity",
		.channels = mt6768_scp_prox_channels,
		.num_channels = ARRAY_SIZE(mt6768_scp_prox_channels),
		.id = SCP_SENSOR_PROXIMITY,
	},
};

static const unsigned long mt6768_scp_scan_masks[] = { GENMASK(2, 0), 0 };

static const struct iio_info mt6768_scp_iio_info = {
	.read_raw = mt6768_scp_read_raw,
};

static const struct iio_buffer_setup_ops mt6768_scp_buffer_ops = {
	.postenable = mt6768_scp_buffer_enable,
	.predisable = mt6768_scp_buffer_disable,
};

static int mt6768_scp_register_sensors(struct device *dev, struct mt6768_scp *scp)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(mt6768_scp_sensor_specs); i++) {
		const struct mt6768_scp_sensor_spec *spec = &mt6768_scp_sensor_specs[i];
		struct mt6768_scp_sensor *sensor;
		struct iio_dev *indio_dev;

		indio_dev = devm_iio_device_alloc(dev, sizeof(*sensor));
		if (!indio_dev)
			return -ENOMEM;
		sensor = iio_priv(indio_dev);
		sensor->scp = scp;
		sensor->iio = indio_dev;
		sensor->id = spec->id;
		sensor->request_rate = spec->sample_hz ?
			SCP_VECTOR_REQUEST_RATE : SCP_ON_CHANGE_RATE;
		sensor->scale_divisor = spec->scale_divisor;
		sensor->sample_hz = spec->sample_hz;
		init_completion(&sensor->sample_ready);
		if (spec->id == SCP_SENSOR_ACCEL) {
			ret = iio_read_mount_matrix(dev, &sensor->orientation);
			if (ret)
				return ret;
		}
		scp->sensors[spec->id] = sensor;
		indio_dev->name = spec->name;
		indio_dev->modes = INDIO_DIRECT_MODE;
		indio_dev->info = &mt6768_scp_iio_info;
		indio_dev->channels = spec->channels;
		indio_dev->num_channels = spec->num_channels;
		if (!spec->sample_hz) {
			INIT_DELAYED_WORK(&sensor->idle_work, mt6768_scp_optical_idle);
			continue;
		}
		indio_dev->available_scan_masks = mt6768_scp_scan_masks;
		ret = devm_iio_kfifo_buffer_setup(dev, indio_dev, &mt6768_scp_buffer_ops);
		if (ret)
			return ret;
	}

	ret = devm_add_action_or_reset(dev, mt6768_scp_cancel_capture, scp);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(mt6768_scp_sensor_specs); i++) {
		u8 id = mt6768_scp_sensor_specs[i].id;

		ret = devm_iio_device_register(dev, scp->sensors[id]->iio);
		if (ret)
			return ret;
	}
	return 0;
}

static struct reserved_mem *mt6768_scp_region(struct device *dev, int index,
					     phys_addr_t start, phys_addr_t end,
					     phys_addr_t min_size)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "memory-region", index);
	struct reserved_mem *rmem;

	/* Both regions are mapped write-combining, outside the linear map. */
	if (!np || !of_property_read_bool(np, "no-map") || of_property_read_bool(np, "reusable"))
		return NULL;

	rmem = of_reserved_mem_lookup(np);
	if (!rmem || !IS_ALIGNED(rmem->base, sizeof(u32)) || rmem->size < min_size ||
	    rmem->base < start || range_overflows(rmem->base, rmem->size, end))
		return NULL;

	return rmem;
}

static int mt6768_scp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reserved_mem *staging, *shared;
	struct mt6768_scp *scp;
	struct clk *clk;
	unsigned int clk_status;
	u32 sys_ctrl;
	int irq, ret;

	scp = devm_kzalloc(dev, sizeof(*scp), GFP_KERNEL);
	if (!scp)
		return -ENOMEM;
	mutex_init(&scp->sensor_lock);
	INIT_DELAYED_WORK(&scp->capture_work, mt6768_scp_capture);

	scp->tcm = devm_platform_ioremap_resource_byname(pdev, "tcm");
	if (IS_ERR(scp->tcm))
		return PTR_ERR(scp->tcm);
	scp->cfg = devm_platform_ioremap_resource_byname(pdev, "cfg");
	if (IS_ERR(scp->cfg))
		return PTR_ERR(scp->cfg);
	scp->clocks = devm_platform_ioremap_resource_byname(pdev, "clocks");
	if (IS_ERR(scp->clocks))
		return PTR_ERR(scp->clocks);
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot enable SCP clock\n");

	if (readl(scp->cfg + SCP_RESET))
		return dev_err_probe(dev, -EBUSY, "SCP is out of reset\n");

	staging = mt6768_scp_region(dev, 0, 0x90000000, 0xa0000000,
				    SCP_BACKUP_OFFSET + SCP_DRAM_CAPACITY);
	if (!staging)
		return dev_err_probe(dev, -EINVAL, "invalid SCP staging region\n");
	scp->staging = devm_ioremap_wc(dev, staging->base, staging->size);
	if (!scp->staging)
		return -ENOMEM;

	scp->infra = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(scp->infra))
		return PTR_ERR(scp->infra);
	ret = regmap_read(scp->infra, 0x90, &clk_status);
	if (ret)
		return ret;
	dev_info(dev, "SCP clock %lu Hz gate status %#x reset PC %#x\n",
		 clk_get_rate(clk), clk_status, readl(scp->cfg + 0xb4));

	shared = mt6768_scp_region(dev, 1, 0x40000000, 0x90000000,
				   SCP_LOGGER_OFFSET + SZ_1M + 32);
	if (!shared)
		return dev_err_probe(dev, -EINVAL, "invalid SCP shared region\n");
	scp->shared = devm_ioremap_wc(dev, shared->base, shared->size);
	if (!scp->shared)
		return -ENOMEM;
	scp->shared_phys = shared->base;

	scp->saved_pdn = readl(scp->clocks + SCP_TCM_PDN);
	scp->saved_l1_pdn = readl(scp->clocks + SCP_L1_PDN);
	scp->saved_tail_pdn = readl(scp->clocks + SCP_TCM_TAIL_PDN);
	ret = devm_add_action_or_reset(dev, mt6768_scp_power_down, scp);
	if (ret)
		return ret;

	ret = mt6768_scp_stage(dev, scp, staging->base);
	if (ret)
		return dev_err_probe(dev, ret, "cannot stage SCP firmware\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	init_completion(&scp->ready);
	init_completion(&scp->sensor_ready);
	init_completion(&scp->fifo_ready);
	init_completion(&scp->nano_ready);
	init_completion(&scp->snapshot_ready);
	memset_io(scp->shared, 0, SCP_FIFO_HEADER_SIZE);
	memset_io(scp->shared + SCP_LOGGER_OFFSET, 0, 32);
	writel(SCP_LOGGER_MAGIC, scp->shared + SCP_LOGGER_OFFSET);
	writel(24, scp->shared + SCP_LOGGER_OFFSET + 4);
	writel(24, scp->shared + SCP_LOGGER_OFFSET + 12);
	writel(32, scp->shared + SCP_LOGGER_OFFSET + 16);
	writel(SZ_1M, scp->shared + SCP_LOGGER_OFFSET + 20);
	writel(SCP_IRQ_IPC | SCP_IRQ_WATCHDOG, scp->cfg + SCP_IRQ_STATUS);
	ret = devm_request_irq(dev, irq, mt6768_scp_irq, 0, dev_name(dev), scp);
	if (ret)
		return ret;

	/* The factory boot enables posted AHB writes for remapped DRAM. */
	sys_ctrl = readl(scp->cfg + SCP_SYS_CTRL);
	if (!(sys_ctrl & SCP_AHB_SLICE_POST_WT)) {
		scp->post_write_enabled_by_driver = true;
		writel(sys_ctrl | SCP_AHB_SLICE_POST_WT, scp->cfg + SCP_SYS_CTRL);
		if (!(readl(scp->cfg + SCP_SYS_CTRL) & SCP_AHB_SLICE_POST_WT))
			return dev_err_probe(dev, -EIO, "cannot enable SCP AHB posted writes\n");
	}
	writel(1, scp->cfg + SCP_RESET);
	if (!wait_for_completion_timeout(&scp->ready, msecs_to_jiffies(3000))) {
		dev_err(dev, "SCP READY timed out: pc=%#x irq=%#x rx=%#x vector=%#x\n",
			readl(scp->cfg + 0xb4), readl(scp->cfg + SCP_IRQ_STATUS),
			readl(scp->tcm + SCP_IPI_RX),
			readl(scp->tcm + SCP_FIRMWARE_OFFSET + sizeof(u32)));
		return -ETIMEDOUT;
	}
	ret = READ_ONCE(scp->boot_error);
	if (ret)
		return dev_err_probe(dev, ret, "SCP startup failed\n");
	ret = mt6768_scp_configure(scp);
	if (ret)
		return dev_err_probe(dev, ret, "cannot configure SCP sensor FIFO\n");
	return mt6768_scp_register_sensors(dev, scp);
}

static const struct of_device_id mt6768_scp_match[] = {
	{ .compatible = "mediatek,mt6768-scp-sensorhub" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6768_scp_match);

static struct platform_driver mt6768_scp_driver = {
	.probe = mt6768_scp_probe,
	.driver = {
		.name = "mt6768-scp-sensorhub",
		.of_match_table = mt6768_scp_match,
	},
};
module_platform_driver(mt6768_scp_driver);

MODULE_FIRMWARE(SCP_LOADER_FIRMWARE);
MODULE_FIRMWARE(SCP_MAIN_FIRMWARE);
MODULE_FIRMWARE(SCP_DRAM_FIRMWARE);
MODULE_DESCRIPTION("MediaTek MT6768 legacy SCP sensor hub");
MODULE_LICENSE("GPL");
