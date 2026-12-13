// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6631 receive-only FM over MT6768 WMT/STP.
 * Command sequences adapted from MediaTek Inc. (C) 2016, GPLv2,
 * android_kernel_samsung_mt6768 commit 98ed03615457ba6648858a42f6f90cb049fd1b53
 * vendor/mediatek/kernel_modules/connectivity/fmradio/{chips/mt6631,core}.
 */
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/unaligned.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

#include "stp_exp.h"
#include "wmt_exp.h"

#define FM_PATCH "mt6631_fm_v1_patch.bin"
#define FM_COEFF "mt6631_fm_v1_coeff.bin"
#define FM_STEP 1600U /* 100 kHz in V4L2_TUNER_CAP_LOW units */

struct fm_radio {
	struct v4l2_device v4l;
	struct video_device video;
	struct v4l2_ctrl_handler controls;
	struct gpio_desc *lna;
	struct mutex lock; /* Serializes file lifecycle and all radio commands. */
	unsigned int freq;
	bool opened, powered, clocked, tuned, muted, removed;
	bool saved_clock;
	u32 clock;
	int err;
	size_t used;
	u8 rx[2048];
};

/* STP has one callback slot per task and no context argument. */
static DECLARE_COMPLETION(fm_rx);
static atomic_t claimed = ATOMIC_INIT(0);
static bool failed_stop;

static void fm_ready(void)
{
	complete(&fm_rx);
}

/* Bound every transaction. Skip unsolicited RDS and the preliminary tune ACK. */
static int fm_xfer(struct fm_radio *r, u8 op, const u8 *data, size_t len,
		   void *reply, size_t expected)
{
	unsigned long deadline = jiffies + 2 * HZ;
	u8 frame[4 + 2 + 512];
	int n;

	if (len > sizeof(frame) - 4)
		return -EMSGSIZE;
	frame[0] = 1;
	frame[1] = op;
	put_unaligned_le16(len, frame + 2);
	memcpy(frame + 4, data, len);
	n = mtk_wcn_stp_send_data(frame, len + 4, FM_TASK_INDX);
	if (n != len + 4)
		return -EIO;

	while (time_before(jiffies, deadline)) {
		if (r->used >= 4) {
			u8 code = r->rx[1];
			size_t size = get_unaligned_le16(r->rx + 2);
			size_t total = size + 4;
			bool done = code == op && (op != 9 || size);

			if (r->rx[0] != 4 || total > sizeof(r->rx))
				return -EPROTO;
			if (r->used < total)
				goto receive;
			if (done && op == 9 && (size != 1 || r->rx[4] != 1))
				return -EPROTO;
			if (done && op != 9 && size != expected)
				return -EPROTO;
			if (done && expected)
				memcpy(reply, r->rx + 4, expected);
			r->used -= total;
			memmove(r->rx, r->rx + total, r->used);
			if (done)
				return 0;
			continue;
		}
receive:
		reinit_completion(&fm_rx);
		n = mtk_wcn_stp_receive_data(r->rx + r->used, sizeof(r->rx) - r->used,
					     FM_TASK_INDX);
		if (n < 0)
			return -EIO;
		if (n)
			r->used += n;
		else
			wait_for_completion_timeout(&fm_rx, msecs_to_jiffies(50));
	}
	return -ETIMEDOUT;
}

/* Latch the first error so a partial sequence never issues dependent writes. */
static u32 fm_command(struct fm_radio *r, u8 op, const u8 *data, size_t len, size_t n)
{
	__le32 reply = 0;

	if (!r->err) {
		r->err = fm_xfer(r, op, data, len, &reply, n);
		if (r->err)
			dev_err(r->v4l.dev, "FM opcode %#x failed: %d\n", op, r->err);
	}
	return le32_to_cpu(reply);
}

/* Byte-list initializers. Pass only constants or side-effect-free values. */
#define L16(v) ((v) & 255), (((v) >> 8) & 255)
#define L32(v) L16(v), L16((u32)(v) >> 16)
#define WRITE_FM(a, v) 0x80, 3, (a), L16(v)
#define DELAY_US(v) 0x81, 4, L32(v)
#define MODIFY_FM(a, m, v) 0x83, 5, (a), L16(m), L16(v)
#define TOP_CLOCK(v) 0x85, 7, 4, L16(0x60), L32(v)
#define SEND(r, op, ...) do { \
	const u8 payload[] = { __VA_ARGS__ }; \
	fm_command(r, op, payload, sizeof(payload), 0); \
} while (0)

static u16 fm_read(struct fm_radio *r, u8 reg)
{
	return fm_command(r, 3, &reg, 1, 2);
}

static u32 host_read(struct fm_radio *r, u32 addr)
{
	const u8 data[] = { L32(addr) };

	return fm_command(r, 0x18, data, sizeof(data), 4);
}

static u32 top_read(struct fm_radio *r, u16 addr)
{
	const u8 data[] = { 4, L16(addr) };

	return fm_command(r, 0x21, data, sizeof(data), 4);
}

static void fm_download(struct fm_radio *r, u8 op, const struct firmware *fw)
{
	u8 block[514] = { DIV_ROUND_UP(fw->size, 512) };
	size_t offset;

	for (offset = 0; offset < fw->size && !r->err; offset += 512) {
		size_t len = min_t(size_t, 512, fw->size - offset);

		block[1] = offset / 512;
		memcpy(block + 2, fw->data + offset, len);
		fm_command(r, op, block, len + 2, 0);
	}
}

static void fm_wait(struct fm_radio *r, u8 reg, u16 mask, u16 value)
{
	int i;

	for (i = 0; i < 50 && !r->err; i++) {
		usleep_range(3000, 5000);
		if ((fm_read(r, reg) & mask) == value)
			return;
	}
	if (!r->err)
		r->err = -ETIMEDOUT;
}

static int fm_start(struct fm_radio *r, const struct firmware *patch,
		    const struct firmware *coeff)
{
	u32 val;

	if (patch->size != 1028 || coeff->size != 1092)
		return -EINVAL;
	r->err = 0;
	r->used = 0;
	if (mtk_wcn_stp_register_event_cb(FM_TASK_INDX, fm_ready))
		return -EIO;
	if (!mtk_wcn_wmt_func_on(WMTDRV_TYPE_FM)) {
		mtk_wcn_stp_register_event_cb(FM_TASK_INDX, NULL);
		return -EIO;
	}
	r->powered = true;
	if (!mtk_wcn_stp_is_ready())
		return -EIO;
	gpiod_set_value_cansleep(r->lna, 1);
	msleep(25);

	/* CONNAC 1.2 shared SPI and crystal sleep control. */
	SEND(r, 0x19, L32(0x8102600c), L32(0x800f));
	val = host_read(r, 0x81021500);
	SEND(r, 0x19, L32(0x81021500), L32(val | 2));
	r->clock = host_read(r, 0x81021200);
	r->saved_clock = !r->err;
	SEND(r, 0x19, L32(0x81021200), L32(r->clock | BIT(23)));
	val = top_read(r, 0xc0);
	SEND(r, 0x20, 4, L16(0xc0), L32(val | 0x18000000));
	SEND(r, 0x20, 4, L16(0xa10), L32(0xffffffff));
	if (top_read(r, 0x24) >> 16 != 0x6631)
		return r->err ?: -ENODEV;

	SEND(r, 7, TOP_CLOCK(48), TOP_CLOCK(53), DELAY_US(10), TOP_CLOCK(21),
	     TOP_CLOCK(5), DELAY_US(10), TOP_CLOCK(69), WRITE_FM(0x7f, 0x800f),
	     WRITE_FM(0x60, 1), DELAY_US(3000), WRITE_FM(0x60, 3),
	     WRITE_FM(0x60, 7), WRITE_FM(0x70, 0x40), MODIFY_FM(0x61, 0xefff, 0));
	r->clocked = !r->err;
	if (fm_read(r, 0x62) != 0x6631)
		return r->err ?: -ENODEV;

	/* Verify DSP ROM v1 before transferring either image. */
	SEND(r, 7, MODIFY_FM(0x61, 0x7fff, 0x8000), MODIFY_FM(0x61, 0xfffd, 2),
	     MODIFY_FM(0x61, 0xfffe, 0));
	fm_wait(r, 0x84, 0xffff, 1);
	val = fm_read(r, 0x83);
	SEND(r, 7, MODIFY_FM(0x61, 0x7fff, 0), MODIFY_FM(0x61, 0xfffc, 1));
	if (val >> 8 || r->err)
		return r->err ?: -ENODEV;
	fm_download(r, 0x12, patch);
	fm_download(r, 0x13, coeff);
	SEND(r, 4, 0x92, L16(0));
	SEND(r, 4, 0x90, L16(0x40));
	SEND(r, 4, 0x90, L16(0));

	/* 26 MHz reference, 50 us de-emphasis, start DSP and digital I2S. */
	SEND(r, 7, WRITE_FM(0x21, 0xe000), WRITE_FM(0xd8, 0x3f0),
	     WRITE_FM(0xd9, 0x3f04), WRITE_FM(0xda, 20), WRITE_FM(0xdb, 0x2a38),
	     WRITE_FM(0x23, 0x4000), WRITE_FM(0x6a, 33), WRITE_FM(0x6b, 33),
	     WRITE_FM(0x60, 15), MODIFY_FM(0x61, 0xfffd, 2),
	     MODIFY_FM(0x61, 0xfffe, 0), DELAY_US(100000));
	fm_wait(r, 0x64, 31, 2);
	if (fm_read(r, 0x62) != 0x6631)
		return r->err ?: -EIO;
	SEND(r, 7, WRITE_FM(0x60, 7), WRITE_FM(1, 0xbee8), WRITE_FM(3, 0xf6ed),
	     WRITE_FM(0x15, 0xd80), WRITE_FM(0x16, 0x68), WRITE_FM(0x17, 0x92a),
	     WRITE_FM(0x34, 0x807f), WRITE_FM(0x35, 0x311e), WRITE_FM(0x60, 15));
	SEND(r, 4, 0x9b, L16(0xf9ab));
	SEND(r, 0x19, L32(0x81024064), L32(0x14));
	SEND(r, 0x19, L32(0x81024058), L32(0x888100f3));
	SEND(r, 0x19, L32(0x81024054), L32(0x100));
	SEND(r, 4, 0x7d, L16(0x4027));
	SEND(r, 7, MODIFY_FM(0x9c, 0xfffc, r->muted ? 3 : 0));
	return r->err;
}

static void fm_stop(struct fm_radio *r)
{
	u32 val;

	if (!r->powered)
		return;
	r->err = 0;
	if (r->clocked) {
		SEND(r, 0x19, L32(0x81024064), L32(4));
		SEND(r, 0x19, L32(0x81024058), L32(0x88800000));
		SEND(r, 0x19, L32(0x81024054), L32(0x180));
		SEND(r, 7, MODIFY_FM(0x9b, 0xfff8, 0), WRITE_FM(0x60, 0x330f),
		     MODIFY_FM(0x61, 0xfffd, 1), MODIFY_FM(0x6e, 0xfff8, 0),
		     MODIFY_FM(0x6e, 0xfff8, 0), MODIFY_FM(0x6e, 0xfff8, 0),
		     MODIFY_FM(0x6e, 0xfff8, 0), WRITE_FM(0x60, 0),
		     WRITE_FM(0x60, 0x4000), WRITE_FM(0x60, 0),
		     TOP_CLOCK(5), TOP_CLOCK(21), TOP_CLOCK(53), TOP_CLOCK(48));
	}
	if (r->saved_clock) {
		r->err = 0;
		val = host_read(r, 0x81021200);
		val = (val & ~BIT(23)) | (r->clock & BIT(23));
		SEND(r, 0x19, L32(0x81021200), L32(val));
	}
	gpiod_set_value_cansleep(r->lna, 0);
	mtk_wcn_stp_register_event_cb(FM_TASK_INDX, NULL);
	if (!mtk_wcn_wmt_func_off(WMTDRV_TYPE_FM)) {
		failed_stop = true;
		__module_get(THIS_MODULE);
		dev_err(r->v4l.dev, "FM release failed, reboot required\n");
	}
	r->powered = false;
	r->clocked = false;
	r->saved_clock = false;
	r->tuned = false;
	r->err = 0;
}

static int fm_power(struct fm_radio *r)
{
	const struct firmware *patch, *coeff;
	int ret;

	if (failed_stop)
		return -EIO;
	ret = request_firmware(&patch, FM_PATCH, r->v4l.dev);
	if (ret)
		return ret;
	ret = request_firmware(&coeff, FM_COEFF, r->v4l.dev);
	if (!ret) {
		ret = fm_start(r, patch, coeff);
		release_firmware(coeff);
	}
	release_firmware(patch);
	return ret;
}

static int fm_tune(struct fm_radio *r, u32 freq)
{
	u16 chan = (freq - 640) * 2;

	if (r->tuned) {
		SEND(r, 7, MODIFY_FM(0x60, 0xfff0, 7), MODIFY_FM(15, 0xf800, 0),
		     MODIFY_FM(0x60, 0xfff0, 15), MODIFY_FM(0x63, 0xfff0, 0),
		     MODIFY_FM(0x63, 0xffef, 16), WRITE_FM(0x6a, 0), WRITE_FM(0x6b, 0));
		SEND(r, 14, MODIFY_FM(0x63, 0xfff0, 0), MODIFY_FM(0x63, 0xffff, 0x100),
		     0x82, 5, 0x69, L16(1), L16(1), MODIFY_FM(0x63, 0xfeff, 0),
		     MODIFY_FM(0x69, 0xffff, 1));
		SEND(r, 7, WRITE_FM(0x6b, 33), WRITE_FM(0x6a, 33));
	}

	/* DC offset calibration, RF fine tuning and hardware tune sequence. */
	SEND(r, 7, MODIFY_FM(0x60, 0xfff0, 7), DELAY_US(5),
	     WRITE_FM(0x37, 0xf68c), WRITE_FM(0x38, 0xb53),
	     MODIFY_FM(0x30, 0xc0ff, 0x1400), MODIFY_FM(0x30, 0xbfff, 0x4000),
	     WRITE_FM(0x40, 0x10f), DELAY_US(5), WRITE_FM(0x36, 0x37a),
	     WRITE_FM(0x32, 0x8000), DELAY_US(200),
	     MODIFY_FM(0x3d, 0xfffb, 4), WRITE_FM(0x32, 0));
	SEND(r, 7, MODIFY_FM(0x33, 0xfdff, 0), WRITE_FM(0x60, 7),
	     WRITE_FM(0x40, 0x1af), WRITE_FM(3, 0xfaf5), WRITE_FM(1, 0xeee8),
	     WRITE_FM(0x3f, 0x3221), DELAY_US(1000), WRITE_FM(0x3f, 0x220),
	     WRITE_FM(0x40, 0x100), WRITE_FM(1, 0xaee8), WRITE_FM(0x30, 0),
	     WRITE_FM(0x36, 0x17a), WRITE_FM(0x60, 15));
	SEND(r, 7, MODIFY_FM(0x60, 0xfff0, 7), MODIFY_FM(15, 0xf800, 0x455),
	     MODIFY_FM(0x30, 0xfff3, 0), MODIFY_FM(0x60, 0xfff0, 15),
	     MODIFY_FM(0x65, 0xc00, chan));
	SEND(r, 9, MODIFY_FM(0x63, 0xfff8, 1), DELAY_US(100000));
	if (r->err)
		return r->err;
	msleep(60);
	if ((fm_read(r, 0x65) & 1023) != chan)
		return r->err ?: -EIO;
	r->tuned = true;
	r->freq = freq;
	return 0;
}

static int fm_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "rephone-fm");
	strscpy(cap->card, "MT6631 FM");
	strscpy(cap->bus_info, "platform:rephone-fm");
	return 0;
}

static int fm_get_tuner(struct file *file, void *priv, struct v4l2_tuner *t)
{
	struct fm_radio *r = video_drvdata(file);

	if (t->index)
		return -EINVAL;
	strscpy(t->name, "FM");
	t->type = V4L2_TUNER_RADIO;
	t->capability = V4L2_TUNER_CAP_LOW | V4L2_TUNER_CAP_STEREO;
	t->rangelow = 875 * FM_STEP;
	t->rangehigh = 1080 * FM_STEP;
	t->audmode = V4L2_TUNER_MODE_STEREO;
	if (r->tuned) {
		u16 status = fm_read(r, 0x6c);
		int dbm = (sign_extend32(status, 9) * 6) >> 4;

		t->signal = clamp((dbm + 110) * 900, 0, 65535);
		t->rxsubchans = status & BIT(12) ? V4L2_TUNER_SUB_STEREO :
						   V4L2_TUNER_SUB_MONO;
	}
	return r->err;
}

static int fm_set_tuner(struct file *file, void *priv, const struct v4l2_tuner *t)
{
	return t->index ? -EINVAL : 0;
}

static int fm_get_freq(struct file *file, void *priv, struct v4l2_frequency *freq)
{
	struct fm_radio *r = video_drvdata(file);

	if (freq->tuner)
		return -EINVAL;
	freq->type = V4L2_TUNER_RADIO;
	freq->frequency = r->freq * FM_STEP;
	return 0;
}

static int fm_set_freq(struct file *file, void *priv, const struct v4l2_frequency *freq)
{
	struct fm_radio *r = video_drvdata(file);
	unsigned int value;
	int ret;

	if (r->removed)
		return -ENODEV;
	if (freq->tuner || freq->type != V4L2_TUNER_RADIO)
		return -EINVAL;
	value = clamp(freq->frequency, 875 * FM_STEP, 1080 * FM_STEP);
	ret = r->powered ? 0 : fm_power(r);
	if (!ret)
		ret = fm_tune(r, DIV_ROUND_CLOSEST(value, FM_STEP));
	if (ret)
		fm_stop(r);
	return ret;
}

static int fm_control(struct v4l2_ctrl *ctrl)
{
	struct fm_radio *r = container_of(ctrl->handler, struct fm_radio, controls);

	if (r->powered)
		SEND(r, 7, MODIFY_FM(0x9c, 0xfffc, ctrl->val ? 3 : 0));
	if (!r->err)
		r->muted = ctrl->val;
	return r->err;
}

static const struct v4l2_ctrl_ops fm_controls = {
	.s_ctrl = fm_control,
};

static const struct v4l2_ioctl_ops fm_ioctls = {
	.vidioc_querycap = fm_querycap,
	.vidioc_g_tuner = fm_get_tuner,
	.vidioc_s_tuner = fm_set_tuner,
	.vidioc_g_frequency = fm_get_freq,
	.vidioc_s_frequency = fm_set_freq,
};

static int fm_open(struct file *file)
{
	struct fm_radio *r = video_drvdata(file);
	int ret;

	guard(mutex)(&r->lock);
	if (r->removed)
		return -ENODEV;
	if (r->opened)
		return -EBUSY;
	ret = v4l2_fh_open(file);
	if (!ret)
		r->opened = true;
	return ret;
}

static int fm_close(struct file *file)
{
	struct fm_radio *r = video_drvdata(file);

	guard(mutex)(&r->lock);
	fm_stop(r);
	r->opened = false;
	return v4l2_fh_release(file);
}

static const struct v4l2_file_operations fm_fops = {
	.owner = THIS_MODULE,
	.open = fm_open,
	.release = fm_close,
	.unlocked_ioctl = video_ioctl2,
};

static void fm_free(struct v4l2_device *v4l)
{
	struct fm_radio *r = container_of(v4l, struct fm_radio, v4l);

	v4l2_device_unregister(v4l);
	v4l2_ctrl_handler_free(&r->controls);
	kfree(r);
	atomic_set(&claimed, 0);
}

static int fm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_desc *lna;
	struct fm_radio *r;
	int ret;

	lna = devm_gpiod_get(dev, "lna-enable", GPIOD_OUT_LOW);
	if (IS_ERR(lna))
		return dev_err_probe(dev, PTR_ERR(lna), "FM antenna GPIO\n");
	if (atomic_xchg(&claimed, 1))
		return -EBUSY;
	r = kzalloc_obj(*r);
	if (!r) {
		atomic_set(&claimed, 0);
		return -ENOMEM;
	}
	r->lna = lna;
	r->freq = 875;
	mutex_init(&r->lock);
	r->v4l.release = fm_free;
	ret = v4l2_device_register(dev, &r->v4l);
	if (ret) {
		kfree(r);
		atomic_set(&claimed, 0);
		return ret;
	}
	v4l2_ctrl_handler_init(&r->controls, 1);
	v4l2_ctrl_new_std(&r->controls, &fm_controls, V4L2_CID_AUDIO_MUTE, 0, 1, 1, 0);
	ret = r->controls.error;
	if (ret)
		goto put;
	r->video.v4l2_dev = &r->v4l;
	r->video.ctrl_handler = &r->controls;
	r->video.fops = &fm_fops;
	r->video.ioctl_ops = &fm_ioctls;
	r->video.release = video_device_release_empty;
	r->video.lock = &r->lock;
	r->video.device_caps = V4L2_CAP_RADIO | V4L2_CAP_TUNER;
	strscpy(r->video.name, "MT6631 FM");
	video_set_drvdata(&r->video, r);
	ret = video_register_device(&r->video, VFL_TYPE_RADIO, -1);
	if (!ret)
		return 0;
put:
	v4l2_device_put(&r->v4l);
	return ret;
}

static void fm_remove(struct platform_device *pdev)
{
	struct v4l2_device *v4l = platform_get_drvdata(pdev);
	struct fm_radio *r = container_of(v4l, struct fm_radio, v4l);

	mutex_lock(&r->lock);
	r->removed = true;
	fm_stop(r);
	mutex_unlock(&r->lock);
	video_unregister_device(&r->video);
	v4l2_device_disconnect(v4l);
	v4l2_device_put(v4l);
}

static const struct of_device_id fm_match[] = {
	{ .compatible = "mediatek,mt6768-fm" },
	{}
};
MODULE_DEVICE_TABLE(of, fm_match);

static struct platform_driver fm_driver = {
	.probe = fm_probe,
	.remove = fm_remove,
	.driver = {
		.name = "rephone-fm",
		.of_match_table = fm_match,
	},
};
module_platform_driver(fm_driver);

MODULE_FIRMWARE(FM_PATCH);
MODULE_FIRMWARE(FM_COEFF);
MODULE_DESCRIPTION("MT6631 FM receiver over MT6768 WMT/STP");
MODULE_LICENSE("GPL");
