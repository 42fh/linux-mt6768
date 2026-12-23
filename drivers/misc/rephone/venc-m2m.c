// SPDX-License-Identifier: GPL-2.0-only
/*
 * UART handset RAM trial only. One exclusive client, one independent IDR per job.
 * The queue buffers never serve as encoder DMA targets. The private bounce
 * allocation stays pinned on an uncertain stop, even if the client exits.
 * Queue API reference: drivers/media/test-drivers/vim2m.c at 31c010ac7f47.
 */
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/suspend.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define REPHONE_M2M

/*
 * Aggregate wall time per phase in microseconds across completed jobs.
 * The scheduler serializes process(), including when work migrates CPUs.
 */
static ktime_t stamp;
#define PHASE(name) static unsigned long us_##name; module_param(us_##name, ulong, 0400)
PHASE(setup);
PHASE(allocate);
PHASE(fill);
PHASE(hash_before);
PHASE(request);
PHASE(resume);
PHASE(stage);
PHASE(suspend);
PHASE(free_irq);
PHASE(inspect);
PHASE(unmap);
PHASE(release);
PHASE(total);
PHASE(max);
PHASE(irq_wait);
#define LAP(name) do { \
	ktime_t now = ktime_get(); \
	us_##name += ktime_us_delta(now, stamp); \
	stamp = now; \
} while (0)

/*
 * Leave the IRQ armed across a missed deadline. Never relaunch or
 * synthesize an acknowledgment from a status read. The usual event,
 * bus, isolation and buffer checks still apply to a late completion.
 */
static bool short_deadline;
static bool force_abort, force_final;
static unsigned int abort_after;
module_param(abort_after, uint, 0);
module_param(force_abort, bool, 0);
module_param(force_final, bool, 0);
static unsigned int final_irqs;
module_param(final_irqs, uint, 0400);
module_param(short_deadline, bool, 0);
static unsigned int deadlines, late_irqs;
module_param(deadlines, uint, 0400);
module_param(late_irqs, uint, 0400);

static bool wait_frame_irq(struct completion *event)
{
	if (force_abort && abort_after)
		abort_after--;
	else if (force_abort || force_final) {
		bool final = force_final;

		force_abort = force_final = false;
		if (try_wait_for_completion(event))
			return true;
		deadlines++;
		/* Exercise a completion between expiry and synchronous mask.
		 * Leave the event unconsumed for the final check.
		 */
		if (final)
			usleep_range(2000, 2500);
		return false;
	}
	if (short_deadline) {
		short_deadline = false;
		if (try_wait_for_completion(event))
			return true;
	} else if (wait_for_completion_timeout(event, msecs_to_jiffies(500))) {
		return true;
	}
	deadlines++;
	if (!wait_for_completion_timeout(event, msecs_to_jiffies(100)))
		return false;
	late_irqs++;
	return true;
}

#include "venc-stage.h"

static const u8 small_headers[] = {
	0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x14, 0x8d, 0x8d, 0x40, 0xa0, 0xcc, 0x80,
	0, 0, 0, 1, 0x68, 0xce, 0x3c, 0x80,
};
static const u8 vga_headers[] = {
	0, 0, 0, 1, 0x67, 0x42, 0xc0, 0x1e, 0x8d, 0x8d, 0x40, 0x50, 0x1e, 0xc8,
	0, 0, 0, 1, 0x68, 0xce, 0x3c, 0x80,
};
static_assert(sizeof(small_headers) == sizeof(vga_headers));
static const u8 *headers = small_headers;
static bool vga_probe;
module_param(vga_probe, bool, 0);
static struct v4l2_ctrl *level_control;
static struct platform_device *engine;
/* The RAM device is unbound. Skip v4l2_device_register driver-name lookup. */
static struct v4l2_device video = { .name = "rephone-venc" };
static struct v4l2_m2m_dev *scheduler;
static struct v4l2_fh handle;
static DEFINE_MUTEX(queue_lock);
static atomic_t opened = ATOMIC_INIT(0);
static unsigned int sequence_id;
REPORT(jobs);
REPORT(aborts);
REPORT(abort_ports);
REPORT(abort_bytes);
REPORT(abort_polls);
REPORT(abort_pages);
REPORT(abort_guards);
REPORT(abort_windows);
REPORT(abort_status);
REPORT(abort_slot_changes);
REPORT(errors);
REPORT(source_queued);
REPORT(capture_queued);
REPORT(stops);
REPORT(short_inputs);
REPORT(last_flags);
REPORT(eos);
REPORT(restarts);
REPORT(clients);
REPORT(releases);
REPORT(cancel_running);
REPORT(cancel_launched);
REPORT(cancel_irq);
REPORT(cancel_release);
REPORT(dropped_inputs);
REPORT(dropped_captures);
static bool closing;
REPORT(pm_prepares);
REPORT(pm_resumes);
REPORT(pm_clients);
REPORT(pm_busy);
REPORT(pm_jobs);
REPORT(pm_vetoes);
REPORT(pm_before);
REPORT(pm_after);
REPORT(pm_at_launch);
REPORT(pm_drained);
REPORT(pm_pages);
REPORT(pm_wait_us);
REPORT(pm_rejected);
static bool test_pm_veto;
module_param(test_pm_veto, bool, 0);
/* The temporary device has no bound driver's system PM callbacks.
 * Protect the context pointer cached by v4l2_m2m_suspend() against
 * concurrent release. job_finish() never takes this mutex.
 */
static DEFINE_MUTEX(context_lock);
static bool paused;

static int system_sleep(struct notifier_block *nb, unsigned long event, void *data)
{
	ktime_t start;
	int ret = NOTIFY_DONE;

	mutex_lock(&context_lock);
	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		pm_prepares++;
		if (atomic_read(&opened))
			pm_clients++;
		pm_before = READ_ONCE(jobs);
		if (v4l2_m2m_get_curr_priv(scheduler)) {
			pm_busy++;
			if (READ_ONCE(launched) && !READ_ONCE(isolated))
				pm_at_launch++;
		}
		start = ktime_get();
		v4l2_m2m_suspend(scheduler);
		pm_wait_us = ktime_us_delta(ktime_get(), start);
		pm_jobs = READ_ONCE(jobs);
		pm_pages = unmapped;
		if (!v4l2_m2m_get_curr_priv(scheduler) && isolated && completed &&
		    !retained && !failure && live_pages == mapped && mapped == unmapped)
			pm_drained++;
		/* Diagnostic injection tests the refusal path without stranding
		 * real DMA or changing the hardware retention decision.
		 */
		if (retained || test_pm_veto) {
			if (test_pm_veto && !retained)
				pm_rejected++;
			pm_vetoes++;
			v4l2_m2m_resume(scheduler);
			ret = NOTIFY_BAD;
		} else {
			paused = true;
			ret = NOTIFY_OK;
		}
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		if (paused) {
			pm_after = READ_ONCE(jobs);
			paused = false;
			pm_resumes++;
			v4l2_m2m_resume(scheduler);
			ret = NOTIFY_OK;
		}
		break;
	}
	mutex_unlock(&context_lock);
	return ret;
}

static struct notifier_block sleep_notifier = { .notifier_call = system_sleep };
static DEFINE_MUTEX(drain_lock);
static struct video_device node;
static struct v4l2_ctrl_handler controls;

static int subscribe(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static void end_event(void)
{
	const struct v4l2_event event = { .type = V4L2_EVENT_EOS };

	eos++;
	v4l2_event_queue(&node, &event);
}

static void fixed_control(u32 id, int value, bool menu)
{
	struct v4l2_ctrl *ctrl;

	if (menu)
		ctrl = v4l2_ctrl_new_std_menu(&controls, NULL, id, value, BIT(value) - 1, value);
	else
		ctrl = v4l2_ctrl_new_std(&controls, NULL, id, value, value, 1, value);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
}

static int interval(struct file *file, void *priv, struct v4l2_streamparm *parm)
{
	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	parm->parm.output = (struct v4l2_outputparm) {
		.capability = V4L2_CAP_TIMEPERFRAME,
		.timeperframe = { 1, 30 },
	};
	return 0;
}

static int query(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "rephone-venc", sizeof(cap->driver));
	strscpy(cap->card, "Rephone H.264 trial", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:17020000.video-codec", sizeof(cap->bus_info));
	return 0;
}

static int enumerate(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_TYPE_IS_OUTPUT(f->type) ? V4L2_PIX_FMT_YUV420 : V4L2_PIX_FMT_H264;
	return 0;
}

static u32 frame_size(enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? sizes[IN] : sizes[OUT] + sizeof(small_headers);
}

static const struct venc_geometry *requested(struct v4l2_format *f)
{
	return f->fmt.pix.width == 640 && f->fmt.pix.height == 480 ?
		&vga_picture : &small_picture;
}

static void select_geometry(const struct venc_geometry *g)
{
	geometry = g;
	sizes = g->slot;
	headers = g == &vga_picture ? vga_headers : small_headers;
	init_slot_crcs();
}

static int framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *f)
{
	const struct venc_geometry *g = f->index ? &vga_picture : &small_picture;

	if (f->index > 1 || (f->pixel_format != V4L2_PIX_FMT_YUV420 &&
			     f->pixel_format != V4L2_PIX_FMT_H264))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	f->discrete.width = g->width;
	f->discrete.height = g->height;
	return 0;
}

static int fill_format(struct v4l2_format *f, const struct venc_geometry *g)
{
	bool src = V4L2_TYPE_IS_OUTPUT(f->type);

	f->fmt.pix = (struct v4l2_pix_format) {
		.width = g->width, .height = g->height, .field = V4L2_FIELD_NONE,
		.pixelformat = src ? V4L2_PIX_FMT_YUV420 : V4L2_PIX_FMT_H264,
		.bytesperline = src ? g->width : 0,
		.sizeimage = src ? g->slot[IN] : g->slot[OUT] + sizeof(small_headers),
		.colorspace = V4L2_COLORSPACE_SMPTE170M,
	};
	return 0;
}

static int format(struct file *file, void *priv, struct v4l2_format *f)
{
	return fill_format(f, geometry);
}

static int try_format(struct file *file, void *priv, struct v4l2_format *f)
{
	return fill_format(f, requested(f));
}

static int set_format(struct file *file, void *priv, struct v4l2_format *f)
{
	const struct venc_geometry *g = requested(f);
	struct v4l2_m2m_ctx *ctx = handle.m2m_ctx;
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx, f->type)))
		return -EBUSY;
	if (g != geometry) {
		if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx)) || vb2_is_busy(v4l2_m2m_get_dst_vq(ctx)))
			return -EBUSY;
		ret = v4l2_ctrl_s_ctrl(level_control, g == &vga_picture ?
				       V4L2_MPEG_VIDEO_H264_LEVEL_3_0 :
				       V4L2_MPEG_VIDEO_H264_LEVEL_2_0);
		if (ret)
			return ret;
		select_geometry(g);
	}
	return fill_format(f, g);
}

/* The last source remains on the ready list until its job completes.
 * Serialize STOP with removal so a pending frame always precedes LAST.
 */
static int command(struct file *file, void *priv, struct v4l2_encoder_cmd *cmd)
{
	struct v4l2_m2m_ctx *ctx = handle.m2m_ctx;
	bool stopped;
	int ret;

	mutex_lock(&drain_lock);
	stopped = v4l2_m2m_has_stopped(ctx);
	if (cmd->cmd == V4L2_ENC_CMD_STOP)
		stops++;
	ret = v4l2_m2m_encoder_cmd(file, ctx, cmd);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_START) {
		restarts++;
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx));
		v4l2_m2m_try_schedule(ctx);
	} else if (!ret && !stopped && v4l2_m2m_has_stopped(ctx)) {
		/* The helper completed an already queued empty capture buffer. */
		last_flags++;
		end_event();
	}
	mutex_unlock(&drain_lock);
	return ret;
}

static const struct v4l2_ioctl_ops ioctls = {
	.vidioc_querycap = query,
	.vidioc_enum_framesizes = framesizes,
	.vidioc_g_parm = interval,
	.vidioc_s_parm = interval,
	.vidioc_subscribe_event = subscribe,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = command,
	.vidioc_enum_fmt_vid_out = enumerate,
	.vidioc_enum_fmt_vid_cap = enumerate,
	.vidioc_try_fmt_vid_out = try_format,
	.vidioc_try_fmt_vid_cap = try_format,
	.vidioc_g_fmt_vid_out = format,
	.vidioc_g_fmt_vid_cap = format,
	.vidioc_s_fmt_vid_out = set_format,
	.vidioc_s_fmt_vid_cap = set_format,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int setup(struct vb2_queue *q, unsigned int *count, unsigned int *planes,
		 unsigned int lengths[], struct device *devs[])
{
	if (*planes)
		return *planes == 1 && lengths[0] >= frame_size(q->type) ? 0 : -EINVAL;
	*count = min(*count, 8U);
	*planes = 1;
	lengths[0] = frame_size(q->type);
	return 0;
}

static int prepare(struct vb2_buffer *b)
{
	if (!vb2_plane_vaddr(b, 0) || vb2_plane_size(b, 0) < frame_size(b->type))
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(b->type)) {
		if (vb2_get_plane_payload(b, 0) != sizes[IN]) {
			short_inputs++;
			return -EINVAL;
		}
	} else {
		vb2_set_plane_payload(b, 0, 0);
	}
	to_vb2_v4l2_buffer(b)->field = V4L2_FIELD_NONE;
	return 0;
}

static void enqueue(struct vb2_buffer *b)
{
	if (V4L2_TYPE_IS_OUTPUT(b->type)) {
		source_queued++;
	} else {
		capture_queued++;
		if (v4l2_m2m_dst_buf_is_last(handle.m2m_ctx)) {
			v4l2_m2m_last_buffer_done(handle.m2m_ctx, to_vb2_v4l2_buffer(b));
			last_flags++;
			end_event();
			return;
		}
	}
	v4l2_m2m_buf_queue(handle.m2m_ctx, to_vb2_v4l2_buffer(b));
}

static int start(struct vb2_queue *q, unsigned int count)
{
	v4l2_m2m_update_start_streaming_state(handle.m2m_ctx, q);
	return 0;
}

static void stop(struct vb2_queue *q)
{
	struct vb2_v4l2_buffer *b;

	v4l2_m2m_update_stop_streaming_state(handle.m2m_ctx, q);
	for (;;) {
		b = V4L2_TYPE_IS_OUTPUT(q->type) ? v4l2_m2m_src_buf_remove(handle.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(handle.m2m_ctx);
		if (!b)
			break;
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			dropped_inputs++;
		else
			dropped_captures++;
		v4l2_m2m_buf_done(b, VB2_BUF_STATE_ERROR);
	}
	sequence_id = 0;
}

static const struct vb2_ops ops = {
	.queue_setup = setup,
	.buf_prepare = prepare,
	.buf_queue = enqueue,
	.start_streaming = start,
	.stop_streaming = stop,
};

static int init_queue(struct vb2_queue *q, enum v4l2_buf_type type)
{
	q->type = type;
	q->io_modes = VB2_MMAP;
	q->dev = &engine->dev;
	q->drv_priv = &handle;
	q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	q->ops = &ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->lock = &queue_lock;
	return vb2_queue_init(q);
}

static int queues(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	int ret = init_queue(src, V4L2_BUF_TYPE_VIDEO_OUTPUT);

	return ret ?: init_queue(dst, V4L2_BUF_TYPE_VIDEO_CAPTURE);
}

static int encode(u8 *input, u8 *output)
{
	ktime_t begin = ktime_get();
	unsigned long elapsed;
	int ret;

	if (retained || errors)
		return -EIO;
	stamp = begin;
#include "reset-venc.inc"
	isolate = true;
	guarded = 16;
	control = 10;
	reinit_completion(&venc_irq.done);
	job_input = input;
	job_output = output + sizeof(small_headers);
	job_crc = crc32_le(~0U, input, sizes[IN]) ^ ~0U;
	ret = isolated_probe(stage_probe);
	job_input = job_output = NULL;
	if (ret || failure || retained || !isolated || guard_checks != 17 ||
	    guard_errors || mapped != geometry->pages || live_pages != mapped ||
	    unmapped != mapped || traffic)
		return -EIO;
	if (aborted) {
		if (completed || exported || interrupts || acked || !wait_expired ||
		    mask_checks != 7 || !break_mask || !break_attempted || windows != 9)
			return -EIO;
		aborts++;
		abort_ports = active_ports;
		abort_bytes = produced;
		abort_pages = unmapped;
		abort_guards = guard_checks;
		abort_windows = windows;
		abort_polls = polls;
		abort_status = pause_status;
		abort_slot_changes = slot_changes;
	} else {
		if (!completed || mask_checks != 4 || !exported || exported != produced ||
		    produced < 5 ||
		    memcmp(output + sizeof(small_headers), "\x00\x00\x00\x01\x65", 5))
			return -EIO;
		memcpy(output, headers, sizeof(small_headers));
	}
	LAP(release);
	elapsed = ktime_us_delta(stamp, begin);
	us_total += elapsed;
	us_max = max(us_max, elapsed);
	us_irq_wait += wait_us;
	return aborted ? -ECANCELED : 0;
}

static void process(struct work_struct *work)
{
	struct v4l2_m2m_ctx *ctx = handle.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx);
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	bool last = false;
	int ret = src && dst ? encode(vb2_plane_vaddr(&src->vb2_buf, 0),
				       vb2_plane_vaddr(&dst->vb2_buf, 0)) : -EIO;

	if (!ret || ret == -ECANCELED) {
		v4l2_m2m_buf_copy_metadata(src, dst);
		dst->sequence = src->sequence = sequence_id++;
		if (!ret) {
			dst->flags |= V4L2_BUF_FLAG_KEYFRAME;
			vb2_set_plane_payload(&dst->vb2_buf, 0, sizeof(small_headers) + exported);
			state = VB2_BUF_STATE_DONE;
			WRITE_ONCE(jobs, jobs + 1);
		} else {
			dst->flags &= ~V4L2_BUF_FLAG_KEYFRAME;
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		}
	} else {
		errors++;
	}
	mutex_lock(&drain_lock);
	if (src) {
		v4l2_m2m_src_buf_remove(ctx);
		if (dst && v4l2_m2m_is_last_draining_src_buf(ctx, src)) {
			last = true;
			dst->flags |= V4L2_BUF_FLAG_LAST;
			last_flags++;
			v4l2_m2m_mark_stopped(ctx);
		}
		v4l2_m2m_buf_done(src, state);
	}
	if (dst)
		v4l2_m2m_buf_done(dst, state);
	if (last)
		end_event();
	mutex_unlock(&drain_lock);
	v4l2_m2m_job_finish(scheduler, ctx);
}
static DECLARE_WORK(job, process);

static void run(void *priv)
{
	schedule_work(&job);
}

/* The scheduler waits for job_finish() before releasing either queue.
 * Let the bounded worker drain and isolate the device. Never reset from
 * a second thread while the IRQ handler or worker owns the engine.
 */
static void cancel_job(void *priv)
{
	cancel_running++;
	if (READ_ONCE(closing))
		cancel_release++;
	if (READ_ONCE(launched) && !READ_ONCE(isolated)) {
		cancel_launched++;
		if (READ_ONCE(interrupts))
			cancel_irq++;
	}
}

static const struct v4l2_m2m_ops scheduling = {
	.device_run = run, .job_abort = cancel_job,
};

/* Diagnostic loads stay privileged. The UART handset generation may grant its
 * local desktop user access through the normal video device ACL as well.
 * No test or fault injection parameters are allowed in that configuration.
 */
static bool desktop;
module_param(desktop, bool, 0);

static int acquire(struct file *file)
{
	if (!(desktop && uid_eq(current_euid(), KUIDT_INIT(1000))) &&
	    !capable(CAP_SYS_ADMIN))
		return -EACCES;
	if (atomic_cmpxchg(&opened, 0, 1))
		return -EBUSY;
	v4l2_fh_init(&handle, video_devdata(file));
	handle.m2m_ctx = v4l2_m2m_ctx_init(scheduler, &handle, queues);
	if (IS_ERR(handle.m2m_ctx)) {
		int ret = PTR_ERR(handle.m2m_ctx);

		v4l2_fh_exit(&handle);
		atomic_set(&opened, 0);
		return ret;
	}
	clients++;
	v4l2_fh_add(&handle, file);
	return 0;
}

static int release_client(struct file *file)
{
	mutex_lock(&context_lock);
	WRITE_ONCE(closing, true);
	v4l2_fh_del(&handle, file);
	v4l2_m2m_ctx_release(handle.m2m_ctx);
	flush_work(&job);
	releases++;
	WRITE_ONCE(closing, false);
	v4l2_fh_exit(&handle);
	atomic_set(&opened, 0);
	mutex_unlock(&context_lock);
	return 0;
}

static const struct v4l2_file_operations files = {
	.owner = THIS_MODULE, .open = acquire, .release = release_client,
	.poll = v4l2_m2m_fop_poll, .mmap = v4l2_m2m_fop_mmap, .unlocked_ioctl = video_ioctl2,
};

static struct video_device node = {
	.name = "Rephone H.264 trial", .vfl_dir = VFL_DIR_M2M, .v4l2_dev = &video,
	.fops = &files, .ioctl_ops = &ioctls, .release = video_device_release_empty,
	.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING, .lock = &queue_lock,
};

static int __init register_encoder(void)
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/soc/video-codec@17020000");
	const char *serial;
	int ret;

	if (desktop && (vga_probe || force_abort || force_final || abort_after ||
			short_deadline || test_pm_veto))
		return -EINVAL;
	if (!np || !of_device_is_compatible(np, "mediatek,mt6768-vcodec-enc") ||
	    of_property_read_string(of_root, "serial-number", &serial) ||
	    strcmp(serial, "REPHONE_UART") || load_program(job_program))
		return -EINVAL;
	if (vga_probe) {
		select_geometry(&vga_picture);
		job_input = kvzalloc(sizes[IN], GFP_KERNEL);
		if (!job_input)
			return -ENOMEM;
		job_crc = crc32_le(~0U, job_input, sizes[IN]) ^ ~0U;
		control = 10;
		guarded = 15;
		isolate = true;
		stamp = ktime_get();
		ret = isolated_probe(stage_probe);
		kvfree(job_input);
		job_input = NULL;
		return ret;
	}
	select_geometry(&small_picture);
	engine = of_find_device_by_node(np);
	if (!engine)
		return -ENODEV;
	ret = v4l2_device_register(&engine->dev, &video);
	if (ret)
		goto put;
	scheduler = v4l2_m2m_init(&scheduling);
	if (IS_ERR(scheduler)) {
		ret = PTR_ERR(scheduler);
		goto unregister;
	}
	v4l2_ctrl_handler_init(&controls, 6);
	fixed_control(V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, false);
	fixed_control(V4L2_CID_MPEG_VIDEO_GOP_SIZE, 1, false);
	fixed_control(V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, false);
	fixed_control(V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 22, false);
	fixed_control(V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		      V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE, true);
	level_control = v4l2_ctrl_new_std_menu(&controls, NULL, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
					       V4L2_MPEG_VIDEO_H264_LEVEL_3_0,
					       GENMASK(7, 0) & ~BIT(V4L2_MPEG_VIDEO_H264_LEVEL_2_0),
					       V4L2_MPEG_VIDEO_H264_LEVEL_2_0);
	if (level_control)
		level_control->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	node.ctrl_handler = &controls;
	ret = controls.error ?: register_pm_notifier(&sleep_notifier);
	if (!ret) {
		ret = video_register_device(&node, VFL_TYPE_VIDEO, -1);
		if (!ret)
			return 0;
		unregister_pm_notifier(&sleep_notifier);
	}
	v4l2_ctrl_handler_free(&controls);
	v4l2_m2m_release(scheduler);
unregister:
	v4l2_device_unregister(&video);
put:
	platform_device_put(engine);
	return ret;
}
module_init(register_encoder);

static void __exit unregister_encoder(void)
{
	memzero_explicit(job_program, sizeof(job_program));
	if (vga_probe)
		return;
	video_unregister_device(&node);
	unregister_pm_notifier(&sleep_notifier);
	flush_work(&job);
	v4l2_ctrl_handler_free(&controls);
	v4l2_m2m_release(scheduler);
	v4l2_device_unregister(&video);
	platform_device_put(engine);
}
module_exit(unregister_encoder);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Temporary UART handset fixed-format V4L2 H.264 encoder trial");
