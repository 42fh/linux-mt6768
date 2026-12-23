// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6768 SENINF/CAMSV0 capture with exclusive sensor selection.
 * Register sequences adapted from Louis Kuo/MediaTek/BayLibre ISP3v8 and
 * MediaTek/BayLibre CSI v0.5. MT6768 FBC, PAK and DMA format differences are
 * derived from the published vendor source and measured Rephone hardware.
 * Hardware-specific adaptations/provenance are recorded with the local series.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#define CAM_INPUTS 3
#define CAM_SOURCE_PAD 1
#define CAM_PADS (CAM_INPUTS + 1)
struct mt6768_input {
	struct v4l2_subdev *sensor;
	struct phy *phy;
	u32 lane_mux;
};

struct mt6768_connection {
	struct v4l2_async_connection asc;
	unsigned int index;
};

struct mt6768_mode {
	u32 width, height;
	u32 code10, code8, fourcc;
};

/* Slot order preserves the legacy front endpoint at port 0. */
static const struct mt6768_mode cam_modes[] = {
	{ 2328, 1748, MEDIA_BUS_FMT_SBGGR10_1X10, MEDIA_BUS_FMT_SBGGR8_1X8, V4L2_PIX_FMT_SBGGR8 },
	{ 4624, 3472, MEDIA_BUS_FMT_SBGGR10_1X10, MEDIA_BUS_FMT_SBGGR8_1X8, V4L2_PIX_FMT_SBGGR8 },
	{ 1632, 1224, MEDIA_BUS_FMT_SGBRG10_1X10, MEDIA_BUS_FMT_SGBRG8_1X8, V4L2_PIX_FMT_SGBRG8 },
};

static const u32 cam_ports[] = { 1, 0, 2 };
static const u32 cam_banks[] = { 0x2000, 0, 0x4000 };
#define CAM_MODULE_EN 0x10
#define CAM_FMT_SEL 0x14
#define CAM_INT_EN 0x18
#define CAM_INT_STATUS 0x1c
#define CAM_SW_CTL 0x20
#define CAM_FBC_KICK 0x2c
#define CAM_CLK_EN 0x30
#define CAM_PAK 0x4c
#define CAM_FBC_CTL1 0x110
#define CAM_FBC_ENQUEUE 0x118
#define CAM_SPECIAL_FUN 0x218
#define CAM_DMA_CONTROL 0x474
#define CAM_IMGO_BASE 0x220
#define CAM_IMGO_OFFSET 0x228
#define CAM_IMGO_XSIZE 0x230
#define CAM_IMGO_YSIZE 0x234
#define CAM_IMGO_STRIDE 0x238
#define CAM_IMGO_CON 0x23c
#define CAM_IMGO_CON2 0x240
#define CAM_FRAME_HEADER_EN 0xe00
#define CAM_TG_MODE 0x500
#define CAM_TG_VF 0x504
#define CAM_TG_PIXEL 0x508
#define CAM_TG_LINE 0x50c
#define CAM_TG_PATH 0x510
#define CAM_IRQ_SOF BIT(7)
#define CAM_IRQ_DONE BIT(10)
#define CAM_IRQ_ERROR (BIT(4) | BIT(5) | BIT(16))
#define CAM_IRQ_MASK (CAM_IRQ_SOF | CAM_IRQ_DONE | CAM_IRQ_ERROR)

struct mt6768_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

static const u32 sen_offsets[] = {
	0, 8, 0x10, 0x20, 0xd00, 0xd04, 0xd2c, 0xd3c, 0x2200, 0x2204,
	0x2600, 0x2604, 0x2614, 0x2824, 0x2a00, 0x2a08, 0x2a0c, 0x2a18,
	0x2a20, 0x2a40, 0x2a74, 0x2ae8, 0x2b20,
};

struct mt6768_camera {
	struct device *dev;
	void __iomem *cam, *sen;
	struct clk_bulk_data *clocks;
	unsigned int num_clocks;
	struct clk *timestamp;
	int irq;
	struct mt6768_input inputs[CAM_INPUTS];
	unsigned int selected, num_inputs;
	struct mutex mutex;
	spinlock_t lock;
	struct media_device media;
	struct v4l2_device v4l2;
	struct v4l2_subdev bridge;
	struct media_pad bridge_pads[CAM_PADS], video_pad;
	struct video_device video;
	struct vb2_queue queue;
	struct v4l2_async_notifier notifier;
	struct media_pipeline pipe;
	struct list_head pending;
	struct mt6768_buffer *active;
	void *scratch;
	dma_addr_t scratch_dma;
	u64 sof_time;
	u32 sequence, special_saved, dma_control_saved;
	bool running, media_registered, suspending;
	u32 sen_saved[ARRAY_SIZE(sen_offsets)];
};

static unsigned int cam_size(const struct mt6768_camera *cam)
{
	const struct mt6768_mode *mode = &cam_modes[cam->selected];

	return mode->width * mode->height;
}

static unsigned int sink_pad(unsigned int input)
{
	return input ? input + 1 : 0;
}

static u32 sen_reg(unsigned int input, u32 reg)
{
	if (reg >= 0x2200)
		return reg - 0x2000 + cam_banks[input];
	if (reg == 0x20)
		return 0x1c + 4 * cam_ports[input];
	return reg;
}

static bool cam_seninf_fits(unsigned int input, resource_size_t size)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sen_offsets); i++)
		if (sen_reg(input, sen_offsets[i]) + sizeof(u32) > size)
			return false;

	return true;
}

static void sen_update(struct mt6768_camera *cam, u32 reg, u32 mask, u32 val)
{
	reg = sen_reg(cam->selected, reg);
	writel((readl(cam->sen + reg) & ~mask) | (val & mask), cam->sen + reg);
}
static int cam_reset(struct mt6768_camera *cam)
{
	u32 status;
	int ret;

	writel(4, cam->cam + CAM_SW_CTL);
	writel(0, cam->cam + CAM_SW_CTL);
	writel(1, cam->cam + CAM_SW_CTL);
	ret = readl_poll_timeout(cam->cam + CAM_SW_CTL, status, status == 3, 10, 20000);
	writel(0, cam->cam + CAM_SW_CTL);
	return ret;
}
static void cam_configure(struct mt6768_camera *cam, dma_addr_t initial)
{
	const struct mt6768_mode *mode = &cam_modes[cam->selected];
	u32 pclk = BIT(10 + 2 * cam_ports[cam->selected]);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sen_offsets); i++)
		cam->sen_saved[i] = readl(cam->sen + sen_reg(cam->selected, sen_offsets[i]));
	sen_update(cam, 0, BIT(31) | BIT(10) | BIT(11) | pclk, BIT(10) | BIT(11) | pclk);
	sen_update(cam, 0x20, BIT(31) | BIT(0) | GENMASK(10, 8), BIT(31) | (2 << 8));
	writel(0, cam->sen + sen_reg(cam->selected, 0x2600));
	writel(1, cam->sen + sen_reg(cam->selected, 0x2604));
	writel(1, cam->sen + sen_reg(cam->selected, 0x2614));
	/* Program the data-lane order supplied by this receiver endpoint. */
	sen_update(cam, 0x2824, 0xff000000, cam->inputs[cam->selected].lane_mux);
	sen_update(cam, 0x2200, BIT(0) | GENMASK(14, 12) | GENMASK(30, 28), 1);
	sen_update(cam, 0x2204, BIT(1) | BIT(5) | BIT(6), BIT(6));
	writel(BIT(7), cam->sen + sen_reg(cam->selected, 0x2a0c));
	sen_update(cam, 0x2a08, 0xff00, 0x1500);
	sen_update(cam, 0x2a00, GENMASK(4, 0) | BIT(16) | BIT(27) | BIT(7) | BIT(25),
		   GENMASK(4, 0) | BIT(16) | BIT(25));
	sen_update(cam, 0x2a74, GENMASK(2, 0) | BIT(10) | BIT(11), 3);
	sen_update(cam, 0x2ae8, GENMASK(10, 0), 0);
	writel(0x001dff00, cam->sen + sen_reg(cam->selected, 0x2b20));
	sen_update(cam, 0x2a40, 0xff, 8);
	sen_update(cam, 0x2a18, BIT(31) | 0xff, BIT(31) | 0x1a);
	writel(0xfffffffe, cam->sen + sen_reg(cam->selected, 0x2a20));
	sen_update(cam, 0x2200, BIT(7), BIT(7));
	udelay(1);
	sen_update(cam, 0x2200, BIT(7), 0);
	/* Selected SENINF -> mux0 -> CAM2/CAMSV0. Preserve the other crossbar outputs. */
	sen_update(cam, 8, 0xf, cam_banks[cam->selected] >> 12);
	writel(0, cam->sen + 0x10);
	sen_update(cam, 0xd00, BIT(31) | GENMASK(15, 12) | GENMASK(29, 28) |
		   GENMASK(10, 8), BIT(31) | (8 << 12) | (2U << 28));
	sen_update(cam, 0xd3c, GENMASK(1, 0) | BIT(4) | BIT(8), 1 | BIT(8));
	writel(0, cam->sen + 0xd04);
	writel(0xc2000, cam->sen + 0xd2c);
	sen_update(cam, 0xd00, 3, 3);
	sen_update(cam, 0xd00, 3, 0);
	writel(0, cam->cam + CAM_INT_EN);
	writel(0, cam->cam + CAM_FBC_CTL1);
	writel(1, cam->cam + CAM_FMT_SEL); /* RAW10 input. */
	writel(0, cam->cam + CAM_PAK); /* MT6768 RAW8 output, PAK enabled below. */
	/* Seed the live DMA base before enabling double-buffered registers. */
	writel(lower_32_bits(initial), cam->cam + CAM_IMGO_BASE);
	writel(0, cam->cam + CAM_IMGO_OFFSET);
	writel(mode->width - 1, cam->cam + CAM_IMGO_XSIZE);
	writel(mode->height - 1, cam->cam + CAM_IMGO_YSIZE);
	/* Unlike MT8365: bus enable is bit24, single-pixel raw uses bus16. */
	writel(BIT(24) | BIT(16) | mode->width, cam->cam + CAM_IMGO_STRIDE);
	writel(0x80000080, cam->cam + CAM_IMGO_CON);
	writel(0x00800080, cam->cam + CAM_IMGO_CON2);
	cam->special_saved = readl(cam->cam + CAM_SPECIAL_FUN);
	cam->dma_control_saved = readl(cam->cam + CAM_DMA_CONTROL);
	if (cam->selected) {
		writel(cam->special_saved | 0x61000000, cam->cam + CAM_SPECIAL_FUN);
		writel(cam->dma_control_saved & ~BIT(31), cam->cam + CAM_DMA_CONTROL);
	} else {
		writel(0, cam->cam + CAM_SPECIAL_FUN);
	}
	/* This raw-image queue does not supply a frame-header DMA target. */
	writel(0, cam->cam + CAM_FRAME_HEADER_EN);
	writel(0, cam->cam + CAM_TG_MODE);
	writel(mode->width << 16, cam->cam + CAM_TG_PIXEL);
	writel(mode->height << 16, cam->cam + CAM_TG_LINE);
	writel(0x1000, cam->cam + CAM_TG_PATH);
	writel(BIT(0) | BIT(2) | BIT(15), cam->cam + CAM_CLK_EN);
	writel(BIT(30) | BIT(0) | BIT(2) | BIT(4), cam->cam + CAM_MODULE_EN);
	writel(BIT(16) | BIT(15) | BIT(22) | 1, cam->cam + CAM_FBC_CTL1);
}
static void cam_restore_seninf(struct mt6768_camera *cam)
{
	unsigned int i;

	sen_update(cam, 0x2a00, GENMASK(4, 0), 0);
	sen_update(cam, 0x2200, BIT(0), 0);
	for (i = 0; i < ARRAY_SIZE(sen_offsets); i++)
		writel(cam->sen_saved[i], cam->sen + sen_reg(cam->selected, sen_offsets[i]));
}
/* Called with cam->lock held. Always supply a valid target, including starvation. */
static void cam_arm_next(struct mt6768_camera *cam)
{
	dma_addr_t address = cam->scratch_dma;

	cam->active = NULL;
	if (!list_empty(&cam->pending)) {
		cam->active = list_first_entry(&cam->pending, struct mt6768_buffer, list);
		list_del(&cam->active->list);
		address = vb2_dma_contig_plane_dma_addr(&cam->active->vb.vb2_buf, 0);
	}
	writel(lower_32_bits(address), cam->cam + CAM_IMGO_BASE);
	writel(lower_32_bits(address), cam->cam + CAM_FBC_ENQUEUE);
	writel(1, cam->cam + CAM_FBC_KICK);
}
static irqreturn_t cam_irq(int irq, void *data)
{
	struct mt6768_camera *cam = data;
	struct mt6768_buffer *done;
	unsigned long flags;
	u32 status;

	if (!READ_ONCE(cam->running))
		return IRQ_NONE;
	status = readl(cam->cam + CAM_INT_STATUS);
	if (!(status & CAM_IRQ_MASK))
		return IRQ_NONE;
	spin_lock_irqsave(&cam->lock, flags);
	if (status & CAM_IRQ_SOF)
		cam->sof_time = ktime_get_ns();
	if (status & CAM_IRQ_DONE) {
		done = cam->active;
		if (done) {
			done->vb.sequence = cam->sequence;
			done->vb.vb2_buf.timestamp = cam->sof_time;
			done->vb.field = V4L2_FIELD_NONE;
			vb2_buffer_done(&done->vb.vb2_buf,
				status & CAM_IRQ_ERROR ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
		}
		cam->sequence++;
		cam_arm_next(cam);
	} else if (status & CAM_IRQ_ERROR) {
		/* Don't return a potentially live DMA target on an incomplete frame. */
		vb2_queue_error(&cam->queue);
	}
	spin_unlock_irqrestore(&cam->lock, flags);
	return IRQ_HANDLED;
}
static void cam_return_buffers(struct mt6768_camera *cam, enum vb2_buffer_state state)
{
	struct mt6768_buffer *buf, *next;
	unsigned long flags;

	spin_lock_irqsave(&cam->lock, flags);
	if (cam->active) {
		vb2_buffer_done(&cam->active->vb.vb2_buf, state);
		cam->active = NULL;
	}
	list_for_each_entry_safe(buf, next, &cam->pending, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&cam->lock, flags);
}
static void cam_quiesce(struct mt6768_camera *cam)
{
	int ret;

	writel(0, cam->cam + CAM_INT_EN);
	disable_irq(cam->irq);
	WRITE_ONCE(cam->running, false);
	writel(0, cam->cam + CAM_TG_VF);
	writel(0, cam->cam + CAM_TG_MODE);
	writel(0, cam->cam + CAM_MODULE_EN);
	writel(0, cam->cam + CAM_FBC_CTL1);
	ret = cam_reset(cam);
	if (ret)
		dev_crit(cam->dev, "CAMSV reset failed; retaining DMA buffers until reset succeeds or reboot\n");
	/*
	 * Never let VB2 unmap/free a target while its DMA master may still run.
	 * A persistent hardware reset failure blocks STREAMOFF, retaining mappings
	 * and power until reboot. Ordinary timeout/close uses the bounded reset.
	 */
	while (ret) {
		msleep(100);
		ret = cam_reset(cam);
	}
	writel(0, cam->cam + CAM_IMGO_BASE);
	writel(0, cam->cam + CAM_CLK_EN);
	writel(cam->special_saved, cam->cam + CAM_SPECIAL_FUN);
	writel(cam->dma_control_saved, cam->cam + CAM_DMA_CONTROL);
}
static int cam_queue_setup(struct vb2_queue *q, unsigned int *buffers,
			   unsigned int *planes, unsigned int sizes[], struct device *alloc_devs[])
{
	struct mt6768_camera *cam = vb2_get_drv_priv(q);

	if (*planes)
		return *planes == 1 && sizes[0] >= cam_size(cam) ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = cam_size(cam);
	return 0;
}

static bool cam_dma_valid(const struct mt6768_camera *cam, dma_addr_t address)
{
	return address <= U32_MAX - (cam_size(cam) - 1);
}

static int cam_buffer_prepare(struct vb2_buffer *vb)
{
	struct mt6768_camera *cam = vb2_get_drv_priv(vb->vb2_queue);
	dma_addr_t address;

	if (vb2_plane_size(vb, 0) < cam_size(cam))
		return -EINVAL;
	address = vb2_dma_contig_plane_dma_addr(vb, 0);
	if (!cam_dma_valid(cam, address))
		return -ERANGE;
	vb2_set_plane_payload(vb, 0, cam_size(cam));
	return 0;
}
static void cam_buffer_queue(struct vb2_buffer *vb)
{
	struct mt6768_camera *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct mt6768_buffer *buf = container_of(to_vb2_v4l2_buffer(vb), struct mt6768_buffer, vb);
	unsigned long flags;

	spin_lock_irqsave(&cam->lock, flags);
	list_add_tail(&buf->list, &cam->pending);
	spin_unlock_irqrestore(&cam->lock, flags);
}

static int cam_pipeline_start(struct mt6768_camera *cam)
{
	guard(mutex)(&cam->media.graph_mutex);

	if (!cam->inputs[cam->selected].sensor ||
	    !media_pad_remote_pad_first(&cam->bridge_pads[sink_pad(cam->selected)]))
		return -ENOLINK;

	return __video_device_pipeline_start(&cam->video, &cam->pipe);
}

static int cam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mt6768_camera *cam = vb2_get_drv_priv(q);
	struct mt6768_buffer *first;
	dma_addr_t initial;
	unsigned long flags;
	int ret;

	if (cam->suspending) {
		ret = -EBUSY;
		goto return_buffers;
	}

	ret = cam_pipeline_start(cam);
	if (ret)
		goto return_buffers;

	ret = pm_runtime_resume_and_get(cam->dev);
	if (ret < 0)
		goto stop_pipeline;
	ret = clk_bulk_prepare_enable(cam->num_clocks, cam->clocks);
	if (ret)
		goto put_pm;
	/*
	 * Rear sensors own CAMTG0 while streaming. Do not pin its mux on
	 * while they switch between the 12 and 24 MHz parents.
	 */
	if (!cam->selected) {
		ret = clk_prepare_enable(cam->timestamp);
		if (ret)
			goto disable_clocks;
	}
	ret = cam_reset(cam);
	if (ret)
		goto disable_timestamp;
	ret = phy_power_on(cam->inputs[cam->selected].phy);
	if (ret)
		goto disable_timestamp;

	cam->scratch = dma_alloc_coherent(cam->dev, cam_size(cam), &cam->scratch_dma, GFP_KERNEL);
	if (!cam->scratch) {
		ret = -ENOMEM;
		goto power_off_phy;
	}
	if (!cam_dma_valid(cam, cam->scratch_dma)) {
		ret = -ERANGE;
		goto free_scratch;
	}
	spin_lock_irqsave(&cam->lock, flags);
	first = list_first_entry_or_null(&cam->pending, struct mt6768_buffer, list);
	initial = first ? vb2_dma_contig_plane_dma_addr(&first->vb.vb2_buf, 0) :
		cam->scratch_dma;
	spin_unlock_irqrestore(&cam->lock, flags);
	cam_configure(cam, initial);
	cam->sequence = 0;
	cam->sof_time = ktime_get_ns();
	spin_lock_irqsave(&cam->lock, flags);
	cam_arm_next(cam);
	WRITE_ONCE(cam->running, true);
	spin_unlock_irqrestore(&cam->lock, flags);
	readl(cam->cam + CAM_INT_STATUS);
	writel(CAM_IRQ_MASK, cam->cam + CAM_INT_EN);
	enable_irq(cam->irq);
	writel(1, cam->cam + CAM_TG_MODE);
	writel(1, cam->cam + CAM_TG_VF);
	ret = v4l2_subdev_call(cam->inputs[cam->selected].sensor, video, s_stream, 1);
	if (!ret)
		return 0;
	cam_quiesce(cam);
	cam_restore_seninf(cam);
free_scratch:
	dma_free_coherent(cam->dev, cam_size(cam), cam->scratch, cam->scratch_dma);
	cam->scratch = NULL;
power_off_phy:
	phy_power_off(cam->inputs[cam->selected].phy);
disable_timestamp:
	if (!cam->selected)
		clk_disable_unprepare(cam->timestamp);
disable_clocks:
	clk_bulk_disable_unprepare(cam->num_clocks, cam->clocks);
put_pm:
	pm_runtime_put_sync_suspend(cam->dev);
stop_pipeline:
	video_device_pipeline_stop(&cam->video);
return_buffers:
	cam_return_buffers(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}
static void cam_stop_streaming(struct vb2_queue *q)
{
	struct mt6768_camera *cam = vb2_get_drv_priv(q);

	if (cam->inputs[cam->selected].sensor)
		v4l2_subdev_call(cam->inputs[cam->selected].sensor, video, s_stream, 0);
	cam_quiesce(cam);
	cam_restore_seninf(cam);
	dma_free_coherent(cam->dev, cam_size(cam), cam->scratch, cam->scratch_dma);
	cam->scratch = NULL;
	phy_power_off(cam->inputs[cam->selected].phy);
	if (!cam->selected)
		clk_disable_unprepare(cam->timestamp);
	clk_bulk_disable_unprepare(cam->num_clocks, cam->clocks);
	pm_runtime_put_sync_suspend(cam->dev);
	video_device_pipeline_stop(&cam->video);
	cam_return_buffers(cam, VB2_BUF_STATE_ERROR);
}
static const struct vb2_ops cam_queue_ops = {
	.queue_setup = cam_queue_setup, .buf_prepare = cam_buffer_prepare,
	.buf_queue = cam_buffer_queue, .start_streaming = cam_start_streaming,
	.stop_streaming = cam_stop_streaming,
};
static void cam_pixel_format(struct mt6768_camera *cam, struct v4l2_pix_format *pix)
{
	const struct mt6768_mode *mode = &cam_modes[cam->selected];

	*pix = (struct v4l2_pix_format) {
		.width = mode->width, .height = mode->height, .pixelformat = mode->fourcc,
		.field = V4L2_FIELD_NONE, .bytesperline = mode->width, .sizeimage = cam_size(cam),
		.colorspace = V4L2_COLORSPACE_RAW, .xfer_func = V4L2_XFER_FUNC_NONE,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
}
static int cam_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct mt6768_camera *cam = video_drvdata(file);

	strscpy(cap->driver, "mt6768-camsv", sizeof(cap->driver));
	strscpy(cap->card, "MT6768 CAMSV", sizeof(cap->card));
	strscpy(cap->bus_info, cam->media.bus_info, sizeof(cap->bus_info));
	return 0;
}
static int cam_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *fmt)
{
	struct mt6768_camera *cam = video_drvdata(file);
	unsigned int i, j, index = 0;

	/* Enumerate the wired inputs independently of the active link. */
	for (i = 0; i < cam->num_inputs; i++) {
		const struct mt6768_mode *mode = &cam_modes[i];

		if (fmt->mbus_code && fmt->mbus_code != mode->code8)
			continue;
		for (j = 0; j < i; j++)
			if (cam_modes[j].fourcc == mode->fourcc)
				break;
		if (j != i || index++ != fmt->index)
			continue;
		fmt->pixelformat = mode->fourcc;
		return 0;
	}

	return -EINVAL;
}

static int cam_enum_framesizes(struct file *file, void *priv,
			      struct v4l2_frmsizeenum *size)
{
	struct mt6768_camera *cam = video_drvdata(file);
	unsigned int i, index = 0;

	for (i = 0; i < cam->num_inputs; i++) {
		const struct mt6768_mode *mode = &cam_modes[i];

		if (mode->fourcc != size->pixel_format || index++ != size->index)
			continue;
		size->type = V4L2_FRMSIZE_TYPE_DISCRETE;
		size->discrete.width = mode->width;
		size->discrete.height = mode->height;
		return 0;
	}

	return -EINVAL;
}

static int cam_get_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	cam_pixel_format(video_drvdata(file), &fmt->fmt.pix);
	return 0;
}
static int cam_set_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	struct mt6768_camera *cam = video_drvdata(file);

	if (vb2_is_busy(&cam->queue))
		return -EBUSY;
	return cam_get_fmt(file, priv, fmt);
}
static int cam_enum_input(struct file *file, void *priv, struct v4l2_input *input)
{
	if (input->index)
		return -EINVAL;
	strscpy(input->name, "CAMSV0", sizeof(input->name));
	input->type = V4L2_INPUT_TYPE_CAMERA;
	return 0;
}
static int cam_get_input(struct file *file, void *priv, unsigned int *index)
{
	*index = 0;
	return 0;
}
static int cam_set_input(struct file *file, void *priv, unsigned int index)
{
	return index ? -EINVAL : 0;
}
static const struct v4l2_ioctl_ops cam_ioctl_ops = {
	.vidioc_querycap = cam_querycap, .vidioc_enum_fmt_vid_cap = cam_enum_fmt,
	.vidioc_enum_framesizes = cam_enum_framesizes,
	.vidioc_g_fmt_vid_cap = cam_get_fmt, .vidioc_try_fmt_vid_cap = cam_get_fmt,
	.vidioc_s_fmt_vid_cap = cam_set_fmt, .vidioc_enum_input = cam_enum_input,
	.vidioc_g_input = cam_get_input, .vidioc_s_input = cam_set_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs, .vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf, .vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf, .vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf, .vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};
static const struct v4l2_file_operations cam_fops = {
	.owner = THIS_MODULE, .open = v4l2_fh_open, .release = vb2_fop_release,
	.poll = vb2_fop_poll, .unlocked_ioctl = video_ioctl2, .mmap = vb2_fop_mmap,
};
static int bridge_get_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct mt6768_camera *cam = container_of(sd, struct mt6768_camera, bridge);
	const struct mt6768_mode *mode;

	if (fmt->pad >= CAM_PADS)
		return -EINVAL;
	mode = &cam_modes[fmt->pad == CAM_SOURCE_PAD ? READ_ONCE(cam->selected) :
			  fmt->pad ? fmt->pad - 1 : 0];
	fmt->format = (struct v4l2_mbus_framefmt) {
		.width = mode->width, .height = mode->height, .field = V4L2_FIELD_NONE,
		.code = fmt->pad == CAM_SOURCE_PAD ? mode->code8 : mode->code10,
		.colorspace = V4L2_COLORSPACE_RAW, .xfer_func = V4L2_XFER_FUNC_NONE,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
	return 0;
}
static int bridge_set_fmt(struct v4l2_subdev *sd, const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state, struct v4l2_subdev_format *fmt)
{
	return bridge_get_fmt(sd, state, fmt);
}
static int bridge_enum_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			    struct v4l2_subdev_mbus_code_enum *code)
{
	struct v4l2_subdev_format fmt = { .pad = code->pad };
	int ret;

	if (code->index)
		return -EINVAL;
	ret = bridge_get_fmt(sd, state, &fmt);
	if (ret)
		return ret;
	code->code = fmt.format.code;
	return 0;
}

static int bridge_enum_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			    struct v4l2_subdev_frame_size_enum *size)
{
	struct v4l2_subdev_format fmt = { .pad = size->pad };
	int ret;

	if (size->index)
		return -EINVAL;
	ret = bridge_get_fmt(sd, state, &fmt);
	if (ret)
		return ret;
	if (size->code != fmt.format.code)
		return -EINVAL;

	size->min_width = size->max_width = fmt.format.width;
	size->min_height = size->max_height = fmt.format.height;
	return 0;
}

static const struct v4l2_subdev_pad_ops bridge_pad_ops = {
	.get_fmt = bridge_get_fmt,
	.set_fmt = bridge_set_fmt,
	.enum_mbus_code = bridge_enum_code,
	.enum_frame_size = bridge_enum_size,
};
static const struct v4l2_subdev_ops bridge_ops = { .pad = &bridge_pad_ops };
static int bridge_link_setup(struct media_entity *entity, const struct media_pad *local,
			     const struct media_pad *remote, u32 flags)
{
	struct v4l2_subdev *sd = media_entity_to_v4l2_subdev(entity);
	struct mt6768_camera *cam = container_of(sd, struct mt6768_camera, bridge);
	unsigned int i, input;
	int ret = 0;

	if (local->index == CAM_SOURCE_PAD)
		return 0;
	input = local->index ? local->index - 1 : 0;
	/* STREAMON takes the queue lock before the graph lock. Never wait in the reverse order. */
	if (!mutex_trylock(&cam->mutex))
		return -EBUSY;
	if (vb2_is_busy(&cam->queue)) {
		ret = -EBUSY;
		goto unlock;
	}
	if (!(flags & MEDIA_LNK_FL_ENABLED))
		goto unlock;
	for (i = 0; i < CAM_INPUTS; i++) {
		if (i != input && media_pad_remote_pad_first(&cam->bridge_pads[sink_pad(i)])) {
			ret = -EBUSY;
			goto unlock;
		}
	}
	WRITE_ONCE(cam->selected, input);
unlock:
	mutex_unlock(&cam->mutex);
	return ret;
}

static const struct media_entity_operations bridge_entity_ops = {
	.link_setup = bridge_link_setup,
	.link_validate = v4l2_subdev_link_validate,
};

static int cam_bound(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
		     struct v4l2_async_connection *asc)
{
	struct mt6768_camera *cam = container_of(nf, struct mt6768_camera, notifier);
	struct mt6768_connection *conn = container_of(asc, struct mt6768_connection, asc);
	u32 flags = 0;
	int ret;

	guard(mutex)(&cam->mutex);
	guard(mutex)(&cam->media.graph_mutex);

	if (cam->num_inputs == 1)
		flags = MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE;
	else if (!conn->index && !cam->media_registered)
		flags = MEDIA_LNK_FL_ENABLED;

	ret = media_create_pad_link(&sd->entity, 0, &cam->bridge.entity,
				    sink_pad(conn->index), flags);
	if (!ret)
		cam->inputs[conn->index].sensor = sd;
	return ret;
}

static int cam_complete(struct v4l2_async_notifier *nf)
{
	struct mt6768_camera *cam = container_of(nf, struct mt6768_camera, notifier);
	int ret = v4l2_device_register_subdev_nodes(&cam->v4l2);

	if (ret || cam->media_registered)
		return ret;

	ret = media_device_register(&cam->media);
	if (!ret)
		cam->media_registered = true;
	return ret;
}

static void cam_unbind(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
		       struct v4l2_async_connection *asc)
{
	struct mt6768_camera *cam = container_of(nf, struct mt6768_camera, notifier);
	struct mt6768_connection *conn = container_of(asc, struct mt6768_connection, asc);

	guard(mutex)(&cam->mutex);

	/* Stop the pipeline while the sensor and its pads are still present. */
	if (cam->selected == conn->index && vb2_is_streaming(&cam->queue)) {
		vb2_streamoff(&cam->queue, cam->queue.type);
		vb2_queue_error(&cam->queue);
	}
	cam->inputs[conn->index].sensor = NULL;
}

static const struct v4l2_async_notifier_operations cam_notify_ops = {
	.bound = cam_bound, .complete = cam_complete, .unbind = cam_unbind,
};

static void cam_device_release(struct v4l2_device *v4l2)
{
	struct mt6768_camera *cam = container_of(v4l2, struct mt6768_camera, v4l2);

	media_entity_cleanup(&cam->video.entity);
	media_entity_cleanup(&cam->bridge.entity);
	media_device_cleanup(&cam->media);
	mutex_destroy(&cam->mutex);
	kfree(cam);
}

static int cam_lane_mux(const struct v4l2_mbus_config_mipi_csi2 *bus, u32 *mux)
{
	unsigned int i, lanes = BIT(2);
	u32 value = 0;

	if (bus->num_data_lanes != 4 || bus->clock_lane != 2 || bus->lane_polarities[0])
		return -EINVAL;

	for (i = 0; i < bus->num_data_lanes; i++) {
		u32 lane = bus->data_lanes[i];

		if (lane > 4 || (lanes & BIT(lane)) || bus->lane_polarities[i + 1])
			return -EINVAL;

		lanes |= BIT(lane);
		/* The two-bit selector skips the physical clock lane. */
		if (lane > bus->clock_lane)
			lane--;
		value |= lane << (24 + i * 2);
	}

	*mux = value;
	return 0;
}

static int cam_parse_inputs(struct mt6768_camera *cam, resource_size_t sen_size)
{
	static const char * const phy_names[] = { "csi", "csi0", "csi2" };
	struct device *dev = cam->dev;
	struct fwnode_handle *endpoint;
	int ret;

	fwnode_graph_for_each_endpoint(dev_fwnode(dev), endpoint) {
		struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
		struct mt6768_connection *conn;
		struct mt6768_input *input;
		unsigned int index;

		ret = v4l2_fwnode_endpoint_parse(endpoint, &ep);
		if (ret)
			goto put_endpoint;

		index = ep.base.port;
		if (index >= CAM_INPUTS || cam->inputs[index].phy) {
			ret = -EINVAL;
			goto put_endpoint;
		}

		if (!cam_seninf_fits(index, sen_size)) {
			ret = dev_err_probe(dev, -EINVAL,
					    "SENINF resource too small for input %u\n", index);
			goto put_endpoint;
		}

		input = &cam->inputs[index];
		ret = cam_lane_mux(&ep.bus.mipi_csi2, &input->lane_mux);
		if (ret)
			goto put_endpoint;

		input->phy = devm_phy_get(dev, phy_names[index]);
		if (IS_ERR(input->phy)) {
			ret = PTR_ERR(input->phy);
			goto put_endpoint;
		}

		conn = v4l2_async_nf_add_fwnode_remote(&cam->notifier, endpoint,
						       struct mt6768_connection);
		if (IS_ERR(conn)) {
			ret = PTR_ERR(conn);
			goto put_endpoint;
		}
		conn->index = index;
		cam->num_inputs++;
	}

	if (!cam->inputs[0].phy || (cam->num_inputs != 1 && cam->num_inputs != CAM_INPUTS))
		return -EINVAL;

	return 0;

put_endpoint:
	fwnode_handle_put(endpoint);
	return ret;
}

static int cam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6768_camera *cam;
	struct resource *res;
	unsigned int i;
	int ret;

	cam = kzalloc_obj(*cam);
	if (!cam)
		return -ENOMEM;
	cam->dev = dev;
	platform_set_drvdata(pdev, cam);
	mutex_init(&cam->mutex);
	spin_lock_init(&cam->lock);
	INIT_LIST_HEAD(&cam->pending);
	cam->cam = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(cam->cam)) {
		ret = PTR_ERR(cam->cam);
		goto free_cam;
	}
	if (resource_size(res) < CAM_FRAME_HEADER_EN + sizeof(u32)) {
		ret = dev_err_probe(dev, -EINVAL, "CAMSV resource too small\n");
		goto free_cam;
	}

	cam->sen = devm_platform_get_and_ioremap_resource(pdev, 1, &res);
	if (IS_ERR(cam->sen)) {
		ret = PTR_ERR(cam->sen);
		goto free_cam;
	}
	{
		static const char * const clocks[] = {
			"cam", "camtg", "camsv", "seninf", "seninf-top",
		};

		/* Clock devres release outlives the video-device reference. */
		cam->num_clocks = ARRAY_SIZE(clocks);
		cam->clocks = devm_kcalloc(dev, cam->num_clocks, sizeof(*cam->clocks),
					  GFP_KERNEL);
		if (!cam->clocks) {
			ret = -ENOMEM;
			goto free_cam;
		}
		for (i = 0; i < cam->num_clocks; i++)
			cam->clocks[i].id = clocks[i];
	}
	ret = devm_clk_bulk_get(dev, cam->num_clocks, cam->clocks);
	if (ret)
		goto free_cam;
	cam->timestamp = devm_clk_get(dev, "timestamp");
	if (IS_ERR(cam->timestamp)) {
		ret = PTR_ERR(cam->timestamp);
		goto free_cam;
	}
	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0) {
		ret = cam->irq;
		goto free_cam;
	}
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto free_cam;
	ret = devm_request_irq(dev, cam->irq, cam_irq, IRQF_NO_AUTOEN, dev_name(dev), cam);
	if (ret)
		goto free_cam;
	media_device_init(&cam->media);
	cam->media.dev = dev;
	strscpy(cam->media.model, "MT6768 CAMSV", sizeof(cam->media.model));
	strscpy(cam->media.driver_name, "mt6768-camsv", sizeof(cam->media.driver_name));
	snprintf(cam->media.bus_info, sizeof(cam->media.bus_info), "platform:%s", dev_name(dev));
	cam->v4l2.mdev = &cam->media;
	cam->v4l2.release = cam_device_release;
	ret = v4l2_device_register(dev, &cam->v4l2);
	if (ret)
		goto cleanup_media;
	v4l2_subdev_init(&cam->bridge, &bridge_ops);
	cam->bridge.owner = THIS_MODULE;
	cam->bridge.dev = dev;
	cam->bridge.flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	cam->bridge.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	cam->bridge.entity.ops = &bridge_entity_ops;
	strscpy(cam->bridge.name, "mt6768-seninf-camsv", sizeof(cam->bridge.name));
	for (i = 0; i < CAM_INPUTS; i++)
		cam->bridge_pads[sink_pad(i)].flags = MEDIA_PAD_FL_SINK;
	cam->bridge_pads[CAM_SOURCE_PAD].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&cam->bridge.entity, CAM_PADS, cam->bridge_pads);
	if (ret)
		goto unregister_v4l2;
	ret = v4l2_device_register_subdev(&cam->v4l2, &cam->bridge);
	if (ret)
		goto unregister_v4l2;
	cam->queue = (struct vb2_queue) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .io_modes = VB2_MMAP | VB2_DMABUF,
		.drv_priv = cam, .buf_struct_size = sizeof(struct mt6768_buffer),
		.ops = &cam_queue_ops, .mem_ops = &vb2_dma_contig_memops,
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE,
		.lock = &cam->mutex, .dev = dev, .min_queued_buffers = 2,
	};
	ret = vb2_queue_init(&cam->queue);
	if (ret)
		goto unregister_bridge;
	cam->video = (struct video_device) {
		.fops = &cam_fops, .ioctl_ops = &cam_ioctl_ops,
		.release = video_device_release_empty,
		.v4l2_dev = &cam->v4l2, .queue = &cam->queue, .lock = &cam->mutex,
		.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_IO_MC,
	};
	strscpy(cam->video.name, "MT6768 CAMSV capture", sizeof(cam->video.name));
	cam->video_pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&cam->video.entity, 1, &cam->video_pad);
	if (ret)
		goto unregister_bridge;
	video_set_drvdata(&cam->video, cam);
	v4l2_async_nf_init(&cam->notifier, &cam->v4l2);
	cam->notifier.ops = &cam_notify_ops;
	ret = cam_parse_inputs(cam, resource_size(res));
	if (ret)
		goto cleanup_notifier;

	ret = video_register_device(&cam->video, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto cleanup_notifier;
	ret = media_create_pad_link(&cam->bridge.entity, CAM_SOURCE_PAD, &cam->video.entity, 0,
				   MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		goto unregister_video;
	pm_runtime_enable(dev);
	ret = v4l2_async_nf_register(&cam->notifier);
	if (!ret)
		return 0;

	pm_runtime_disable(dev);
unregister_video:
	vb2_video_unregister_device(&cam->video);
cleanup_notifier:
	v4l2_async_nf_cleanup(&cam->notifier);
unregister_bridge:
	v4l2_device_unregister_subdev(&cam->bridge);
unregister_v4l2:
	v4l2_device_unregister(&cam->v4l2);
	devm_free_irq(dev, cam->irq, cam);
	v4l2_device_put(&cam->v4l2);
	return ret;

cleanup_media:
	media_device_cleanup(&cam->media);
	devm_free_irq(dev, cam->irq, cam);
free_cam:
	mutex_destroy(&cam->mutex);
	kfree(cam);
	return ret;
}

static void cam_remove(struct platform_device *pdev)
{
	struct mt6768_camera *cam = platform_get_drvdata(pdev);

	vb2_video_unregister_device(&cam->video);
	v4l2_async_nf_unregister(&cam->notifier);
	v4l2_async_nf_cleanup(&cam->notifier);
	if (cam->media_registered)
		media_device_unregister(&cam->media);
	v4l2_device_unregister_subdev(&cam->bridge);
	v4l2_device_unregister(&cam->v4l2);
	pm_runtime_disable(&pdev->dev);
	devm_free_irq(&pdev->dev, cam->irq, cam);
	v4l2_device_put(&cam->v4l2);
}

static int cam_pm_prepare(struct device *dev)
{
	struct mt6768_camera *cam = dev_get_drvdata(dev);

	guard(mutex)(&cam->mutex);

	/* A live target must remain mapped and powered until CAMSV resets. */
	if (cam->running)
		return -EBUSY;
	cam->suspending = true;
	return 0;
}

static void cam_pm_complete(struct device *dev)
{
	struct mt6768_camera *cam = dev_get_drvdata(dev);

	guard(mutex)(&cam->mutex);
	cam->suspending = false;
}

static const struct dev_pm_ops cam_pm_ops = {
	.prepare = cam_pm_prepare,
	.complete = cam_pm_complete,
};

static const struct of_device_id cam_match[] = { { .compatible = "mediatek,mt6768-camsv" }, {} };
MODULE_DEVICE_TABLE(of, cam_match);
static struct platform_driver cam_driver = {
	.probe = cam_probe, .remove = cam_remove,
	.driver = {
		.name = "mt6768-camsv",
		.of_match_table = cam_match,
		.pm = pm_sleep_ptr(&cam_pm_ops),
	},
};
module_platform_driver(cam_driver);
MODULE_DESCRIPTION("MediaTek MT6768 SENINF/CAMSV0 Bayer capture");
MODULE_LICENSE("GPL");
