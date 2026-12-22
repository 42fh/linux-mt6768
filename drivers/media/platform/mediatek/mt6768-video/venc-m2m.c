// SPDX-License-Identifier: GPL-2.0-only
/* UART handset RAM trial only. Per-file controls and reference history.
 * The queue buffers never serve as encoder DMA targets. The private bounce
 * allocation stays pinned on an uncertain stop, even if the client exits.
 * Queue API reference: drivers/media/test-drivers/vim2m.c at 31c010ac7f47.
 */
#include <linux/arch_topology.h>
#include <linux/clk.h>
#include <linux/regulator/consumer.h>
#include <linux/dma-buf.h>
MODULE_IMPORT_NS("DMA_BUF");
#include <linux/suspend.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
/* Aggregate wall time per phase in microseconds across completed jobs.
 * The scheduler serializes process(), including when work migrates CPUs.
 */
static ktime_t stamp;
#define PHASE(name) static unsigned long us_##name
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
PHASE(to_device);
PHASE(to_cpu);
PHASE(unmap);
PHASE(release);
PHASE(total);
PHASE(max);
PHASE(irq_wait);
#define LAP(name)                                        \
	do {                                             \
		ktime_t now = ktime_get();               \
		us_##name += ktime_us_delta(now, stamp); \
		stamp = now;                             \
	} while (0)
/* Leave the IRQ armed across a missed deadline. Never relaunch or
 * synthesize an acknowledgment from a status read. The usual event,
 * bus, isolation and buffer checks still apply to a late completion.
 */
static unsigned int final_irqs;
static unsigned int deadlines, late_irqs;

static bool wait_frame_irq(struct completion *event)
{
	if (wait_for_completion_timeout(event, msecs_to_jiffies(500)))
		return true;
	deadlines++;
	if (!wait_for_completion_timeout(event, msecs_to_jiffies(100)))
		return false;
	late_irqs++;
	return true;
}

struct picture_storage {
	u8 *cpu;
	u32 size;
	struct sg_table table;
};

/* Only the first two cached Full HD MMAP sources get private staging.
 * No DMA mapping exists until the serialized job consumes this buffer.
 */
struct staged_input {
	struct work_struct work;
	struct picture_storage *storage;
	u8 *input;
	u32 crc;
	int error;
};

/* Keep the existing capture ABI until HEVC is explicitly enabled. */
static bool hevc;
module_param(hevc, bool, 0444);
MODULE_PARM_DESC(hevc, "Enable experimental HEVC Main capture on UART handset");

struct encoder_client {
	struct staged_input ahead[2], *active;
	struct picture_storage *storage;
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *level_control;
	struct work_struct job;
	const struct picture_mode *mode;
	struct v4l2_pix_format color;
	u8 *history;
	unsigned int sequence_id, next_index, force_key, period, qp_i, qp_p;
	u32 bitrate, rate_active, last_target;
	u32 hevc_i, hevc_p, group_bits, group_frames;
	bool use_hevc;
	int rate_qp;
	s64 debt;
	bool format_known, high_level, closing, allocated;
};

static struct encoder_client *client(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct encoder_client, fh);
}

/* Only the scheduler's current job accesses stage scratch. The reference
 * pointer is borrowed for the job and cleared before job_finish().
 */
static u8 *reference;
static unsigned int frame_index, job_qp;
static u32 picture_word;
static bool job_hevc;
static atomic_t allocated = ATOMIC_INIT(0);
#define MAX_ENCODERS 2

/* Bound the feedback to half a second. Charge headers as part of the stream.
 * At a scene cut the first frame uses the preceding scene's estimate.
 */
/* Account for whole groups including parameter sets. Decay the debt to
 * avoid turning a scene change into a long excursion at the QP limits.
 * The encoder advertises a 30 Hz source interval.
 */
static void hevc_account(struct encoder_client *ec, unsigned int bytes)
{
	s64 goal, diff;

	if (!frame_index) {
		ec->group_bits = 0;
		ec->group_frames = 0;
	}
	ec->group_bits += bytes * 8;
	if (++ec->group_frames < READ_ONCE(ec->period))
		return;

	goal = div_s64((s64)ec->last_target * ec->group_frames, 30);
	diff = ec->group_bits - goal;
	/* At the quality floor a short burst should not immediately
	 * coarsen the next group. Bank at most one group of credit.
	 * Charge persistent excess in full until the burst allowance
	 * (one group or half a second) is exhausted. Above the floor
	 * keep the existing damped correction for changing scenes.
	 */
	if (ec->rate_qp == 18) {
		s64 allowance = max_t(s64, goal, ec->last_target / 2);

		ec->debt = max_t(s64, -goal, ec->debt + diff);
		if (ec->debt <= allowance + goal / 12)
			return;
		ec->debt = min_t(s64, goal, ec->debt - allowance);
	} else {
		ec->debt = clamp_t(s64, div_s64(ec->debt, 2) + diff, -goal,
				   goal);
	}
	if (ec->debt > goal / 12)
		ec->rate_qp++;
	else if (ec->debt < -goal / 12)
		ec->rate_qp--;
	ec->rate_qp = clamp(ec->rate_qp, 18, 23);
}

static void account_frame(struct encoder_client *ec, unsigned int bytes)
{
	s64 goal, diff, correction;

	if (!ec->last_target)
		return;
	if (ec->use_hevc) {
		hevc_account(ec, bytes);
		return;
	}
	goal = ec->last_target / 30;
	diff = (s64)bytes * 8 - goal;
	/* If a very cheap scene abruptly becomes expensive, discard
	 * savings and restart from the normal initial quantizer.
	 */
	if (ec->debt < 0 && diff > goal / 2 && ec->rate_qp < 30) {
		ec->debt = 0;
		ec->rate_qp = 30;
	}
	ec->debt = clamp_t(s64, ec->debt + diff, -goal * 2, goal * 15);
	correction = diff + div_s64(ec->debt, 4);
	if (correction > goal * 2)
		ec->rate_qp += 4;
	else if (correction > goal / 2)
		ec->rate_qp += 2;
	else if (correction > goal / 10)
		ec->rate_qp++;
	else if (correction < -goal / 2)
		ec->rate_qp -= 2;
	else if (correction < -goal / 10)
		ec->rate_qp--;
	ec->rate_qp = clamp(ec->rate_qp, 12, 42);
}
/* MT6768 Rephone temporary I420 staging. Guards 16–18 encode synthetic IDRs.
 * Offset provenance and branch selection in codec-work.md.
 */
#include <crypto/sha2.h>
#include <linux/fs.h>
#include <linux/crc32.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/vmalloc.h>
#include <asm/cacheflush.h>
#include <linux/iommu.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

static const struct kernel_param_ops read_count = {
	.get = param_get_uint,
};
#define REPORT(name) static unsigned int name
REPORT(mask_checks);
REPORT(interrupts);
REPORT(hwirq);
REPORT(gic);
REPORT(gate);
REPORT(supplier_users);
REPORT(mapped);
REPORT(unmapped);
REPORT(input_crc);
REPORT(changed);
REPORT(capacity);
REPORT(mismatch);
REPORT(restored);
REPORT(status);
REPORT(completed);
REPORT(aborted);
REPORT(failure);
REPORT(frame_word);
REPORT(mode_word);
REPORT(frame_default);
REPORT(mode_default);
REPORT(mode_low);
REPORT(mode_post);
REPORT(address_checks);
REPORT(control);
REPORT(polls);
REPORT(pause_status);
REPORT(pause_read);
REPORT(pause_post);
REPORT(reset_status);
REPORT(larb_start);
REPORT(larb_stop);
REPORT(larb_end);
REPORT(samples);
REPORT(local_default);
REPORT(local_read);
REPORT(local_post);
REPORT(pending);
REPORT(pre_status);
REPORT(frame_post);
REPORT(local_low);
REPORT(mode_at_stop);
REPORT(frame_at_stop);
REPORT(frame_clean);
REPORT(mode_clean);
REPORT(local_clean);
REPORT(held);
REPORT(preserved);
REPORT(cleared);
REPORT(seq48);
REPORT(seq4c);
REPORT(seq50);
REPORT(seq1078);
REPORT(seq54);
REPORT(reset_delta);
REPORT(writes);

enum {
	IN,
	OUT,
	Y0,
	C0,
	A0,
	A1,
	A2,
	Y1,
	C1,
	M0,
	M1,
	M2,
	M3,
	RC_INFO,
	FR_INFO,
	RC_SPACE,
	SLOTS
};
/* H264_AllocWorkBuf b56ac..b5b6c, ordinary 16x32-aligned pictures.
 * The two modes have explicit per-slot limits and page counts.
 */
struct venc_geometry {
	u32 width, height, level, pages, slot[SLOTS];
};

static const struct venc_geometry small_picture = {
	320,
	192,
	20,
	369,
	{
		92160,
		SZ_1M,
		61440,
		30720,
		15360,
		15360,
		15360,
		61440,
		30720,
		2304,
		2304,
		2304,
		2304,
		2048,
		2048,
		32832,
	},
};
static const struct venc_geometry vga_picture = {
	640,
	480,
	30,
	692,
	{
		460800,
		SZ_1M,
		307200,
		153600,
		76800,
		76800,
		76800,
		307200,
		153600,
		9600,
		9600,
		9600,
		9600,
		2048,
		2048,
		32832,
	},
};
static const struct venc_geometry *geometry = &small_picture;
static const u32 *sizes = small_picture.slot;
REPORT(grid_read);
REPORT(pitch_read);
REPORT(blocks_read);

static u8 *job_input, *job_output;
static u32 direct_input;
static struct dma_buf *direct_buf;
static u32 job_crc, initial_crc[SLOTS];

/* Every job initializes non-input slots to the same bytes. Hash the
 * reference patterns once in ordinary RAM, not in the DMA allocation.
 */
static void init_slot_crcs(void)
{
	static u8 pattern[PAGE_SIZE];
	int i;

	for (i = 0; i < SLOTS; i++) {
		u32 remaining = sizes[i], crc = ~0U;

		if (i == IN)
			continue;
		memset(pattern, i == RC_INFO || i == FR_INFO ? 0 : 0xa5,
		       sizeof(pattern));
		while (remaining) {
			u32 span = min_t(u32, remaining, sizeof(pattern));

			crc = crc32_le(crc, pattern, span);
			remaining -= span;
		}
		initial_crc[i] = crc;
	}
}

static void __maybe_unused bars(u8 *p, bool reverse)
{
	static const u8 colors[][4] = {
		{ 81, 145, 41, 210 },
		{ 90, 54, 240, 16 },
		{ 240, 34, 110, 146 },
	};
	int plane, row, stripe;

	for (plane = 0; plane < 3; plane++) {
		int width = plane ? 40 : 80;

		for (row = 0; row < (plane ? 96 : 192); row++)
			for (stripe = 0; stripe < 4; stripe++) {
				memset(p,
				       colors[plane]
					     [reverse ? 3 - stripe : stripe],
				       width);
				p += width;
			}
	}
}

/* LARB4 has eleven ports including JPEG (5 and 6). Include both.
 * Bit 31 represents LARB_STAT, bits 0..10 are nonzero OSTD_MON.
 */
static u32 busy(void __iomem *regs)
{
	u32 bits = readl(regs) ? BIT(31) : 0;
	int port;

	for (port = 0; port < 11; port++)
		if (readl(regs + 0x280 + 4 * port))
			bits |= BIT(port);
	samples++;
	return bits;
}

REPORT(seq30);
REPORT(seq12c);
REPORT(frame16c);
REPORT(frame14);
REPORT(frame18);
REPORT(frame1c);
REPORT(frame20);
REPORT(frame124);
REPORT(frame128);
REPORT(extra_writes);
REPORT(extra_mismatch);
REPORT(extra_restored);
REPORT(extra_reset);
REPORT(extra_defaults);
REPORT(info8_immediate);
REPORT(info8_staged);
REPORT(info8_low);
REPORT(info8_reset);
REPORT(info4);
REPORT(info8);
REPORT(infoc);
REPORT(default4);
REPORT(default8);
REPORT(defaultc);
REPORT(guarded);
REPORT(windows);
REPORT(traffic);
REPORT(timeout_phase);

/* A quiet window is a prerequisite for teardown. It cannot prove
 * completion of an active frame or exclude later submissions.
 */
static int quiet_window(void __iomem *regs)
{
	unsigned int consecutive = 0, i;

	if (!regs)
		return 0;
	for (i = 0; i < 2000; i++) {
		u32 mask = busy(regs);

		traffic |= mask;
		consecutive = mask ? 0 : consecutive + 1;
		if (consecutive == 8) {
			windows++;
			return 0;
		}
		udelay(2);
	}
	timeout_phase = windows + 1;
	return -ETIMEDOUT;
}

REPORT(wait_us);
REPORT(masked_samples);
REPORT(pending_samples);
REPORT(active_samples);
REPORT(wait_expired);
REPORT(irq_snapshot);
REPORT(line_open);
REPORT(wait_failure);
static DECLARE_COMPLETION(idle_irq);
static int check_mask(int irq);

static irqreturn_t idle_event(int irq, void *data)
{
	void __iomem *base = data;

	disable_irq_nosync(irq);
	irq_snapshot = readl(base + 0x5c);
	interrupts++;
	complete(&idle_irq);
	return IRQ_HANDLED;
}

/* Negative control only. Any event is unexpected, even at the deadline.
 * Never acknowledge an unknown source. Hold the powered device on error.
 */
static int idle_wait(void __iomem *base, int irq)
{
	bool masked = true;
	ktime_t start;

	if (check_mask(irq) || readl(base + 0x5c) || readl(base + 0x98))
		return -EBUSY;
	start = ktime_get();
	enable_irq(irq);
	if (!irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked) &&
	    !masked)
		line_open = 1;
	wait_expired =
		!wait_for_completion_timeout(&idle_irq, msecs_to_jiffies(500));
	disable_irq(irq);
	wait_us = ktime_us_delta(ktime_get(), start);
	if (check_mask(irq) || !wait_expired || interrupts || !line_open ||
	    readl(base + 0x5c) || readl(base + 0x98))
		return -EIO;
	return 0;
}

REPORT(ec_initial);
REPORT(ec_read);
REPORT(ec_late);
REPORT(ec_clear);
REPORT(ec_reset);
REPORT(ec_sweeps);

REPORT(launched);
REPORT(produced);
REPORT(acked);
REPORT(post_bytes);
REPORT(post_status);
REPORT(count_reset);
REPORT(count_final);
REPORT(slot_changes);
REPORT(guard_checks);
REPORT(guard_errors);
REPORT(input_after);
REPORT(output_crc);
REPORT(exported);
static irqreturn_t frame_event(int irq, void *data)
{
	void __iomem *base = data;

	if (++interrupts == 1 && READ_ONCE(launched)) {
		irq_snapshot = readl(base + 0x5c);
		produced = readl(base + 0x98);
		if (irq_snapshot == 4) {
			writel(4, base + 0x60);
			acked = !readl(base + 0x5c);
		}
	}
	if (!acked || interrupts != 1)
		disable_irq_nosync(irq);
	complete(&idle_irq);
	return IRQ_HANDLED;
}

static int single_frame(void __iomem *base, int irq)
{
	bool masked, pending;
	ktime_t start;

	if (check_mask(irq) || readl(base + 0x5c) || readl(base + 0x98))
		return -EBUSY;
	start = ktime_get();
	enable_irq(irq);
	if (!irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked) &&
	    !masked &&
	    !irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &pending) &&
	    !pending && !READ_ONCE(interrupts) && !readl(base + 0x5c) &&
	    !readl(base + 0x98)) {
		line_open = 1;
		WRITE_ONCE(launched, 1);
		writel(4, base + 0x58);
		wait_expired = !wait_frame_irq(&idle_irq);
	}
	disable_irq(irq);
	wait_us = ktime_us_delta(ktime_get(), start);
	post_status = readl(base + 0x5c);
	post_bytes = readl(base + 0x98);
	if (check_mask(irq) || !launched)
		return -EIO;
	/* disable_irq() synchronized with the handler. Only consume a
	 * completion it actually delivered. Pending or mixed status fails.
	 */
	if (wait_expired && try_wait_for_completion(&idle_irq)) {
		final_irqs++;
		wait_expired = 0;
	}
	if (wait_expired && !interrupts && !acked && !post_status)
		return -ETIMEDOUT;
	if (wait_expired || interrupts != 1 || !acked || irq_snapshot != 4 ||
	    post_status || !produced || produced > sizes[OUT] ||
	    post_bytes != produced)
		return -EIO;
	return 0;
}

REPORT(first_bytes);
REPORT(first_crc);
REPORT(first_wait_us);
REPORT(first_status);
REPORT(first_changes);
REPORT(first_input);
REPORT(first_interrupts);
REPORT(between_power);
static u32 next_crc;

/* Queue independent CPU reads on a peer core. The job worker keeps
 * the codec lock and joins the peer before changing buffer ownership.
 */
static void queue_peer(struct work_struct *work)
{
	int cpu, target = WORK_CPU_UNBOUND;
	unsigned long best = 0;

	for_each_online_cpu(cpu) {
		unsigned long cap = arch_scale_cpu_capacity(cpu);

		if (cpu != raw_smp_processor_id() && cap > best) {
			target = cpu;
			best = cap;
		}
	}
	schedule_work_on(target, work);
}

struct check_pair {
	struct work_struct work;
	const u8 *input, *output;
	u32 in, out;
};

static void check_pair_work(struct work_struct *work)
{
	struct check_pair *p = container_of(work, struct check_pair, work);

	p->in = crc32_le(~0U, p->input, sizes[IN]);
	p->out = crc32_le(~0U, p->output, sizes[OUT]);
}

static int inspect_slots(bool first, u8 *cpu, const u32 *addr, u32 dma,
			 u32 size, const u32 *crc)
{
	u32 end = 0, bytes = first ? first_bytes : produced;
	u32 changes = 0, after = 0, checksum;
	u8 *out = cpu + (addr[OUT] - dma);
	struct check_pair pair = { .input = cpu + (addr[IN] - dma), .output = out };
	int i;

	INIT_WORK_ONSTACK(&pair.work, check_pair_work);
	queue_peer(&pair.work);
	for (i = 0; i <= SLOTS; i++) {
		u32 off = i == SLOTS ? size : addr[i] - dma;

		guard_checks++;
		if (memchr_inv(cpu + end, 0xa5, off - end))
			guard_errors |= BIT(i);
		if (i == SLOTS)
			break;
		if (i != IN && i != OUT &&
		    crc[i] != crc32_le(~0U, cpu + off, sizes[i]))
			changes |= BIT(i);
		end = off + sizes[i];
	}
	flush_work(&pair.work);
	destroy_work_on_stack(&pair.work);
	if (crc[IN] != pair.in)
		changes |= BIT(IN);
	if (crc[OUT] != pair.out)
		changes |= BIT(OUT);
	after = pair.in ^ ~0U;
	if (direct_input) {
		if (dma_buf_begin_cpu_access(direct_buf, DMA_FROM_DEVICE))
			return -EIO;
		after = crc32_le(~0U, job_input, sizes[IN]) ^ ~0U;
		if (dma_buf_end_cpu_access(direct_buf, DMA_FROM_DEVICE))
			return -EIO;
	}
	if (first) {
		first_changes = changes;
		first_input = after;
	} else {
		slot_changes = changes;
		input_after = after;
	}
	if (guard_errors || after != (first ? 61476448 : input_crc))
		return -EIO;
	if (!launched)
		return changes ? -EIO : 0;
	/* Aborted work may touch a subset of the usual output slots.
	 * Never export partial data or report it as a completed picture.
	 */
	if (guarded == 21)
		return changes & ~(BIT(OUT) | BIT(Y0) | BIT(C0)) ? -EIO : 0;
	/* The P trial wrote motion slot M1 as well as reconstructed Y/C. */
	if (changes != (BIT(OUT) | BIT(Y0) | BIT(C0) |
			(frame_index ? BIT(M1) : 0)) ||
	    !bytes || bytes > sizes[OUT])
		return -EIO;
	checksum = crc32_le(~0U, out, bytes) ^ ~0U;
	if (first)
		first_crc = checksum;
	else
		output_crc = checksum;
	if (job_output) {
		if (reference) {
			memcpy(reference + sizes[Y0] + sizes[C0],
			       cpu + (addr[M1] - dma), sizes[M1]);
			memcpy(reference, cpu + (addr[Y0] - dma), sizes[Y0]);
			memcpy(reference + sizes[Y0], cpu + (addr[C0] - dma),
			       sizes[C0]);
		}
		memcpy(job_output, out, bytes);
		exported = bytes;
		return 0;
	}
	return -EINVAL;
}

/* MT6765 venc_break suggests +ac. MT6768 labels +5c bit 4 PAUSE.
 * A pause indication alone cannot authorize teardown.
 */
REPORT(request_us);
REPORT(pause_late);
REPORT(bytes_late);
REPORT(masked_late);
REPORT(active_polls);
REPORT(active_ports);
REPORT(break_attempted);
REPORT(break_status);
REPORT(break_count);
REPORT(break_mask);
REPORT(break_ec);
REPORT(break_late);
REPORT(break_traffic);
static int observe_pause(void __iomem *base, void __iomem *regs, int irq,
			 bool running)
{
	bool state;
	ktime_t start;

	if (interrupts || readl(base + 0xac) || readl(base + 0x5c))
		return -EBUSY;
	start = ktime_get();
	if (!running) {
		if (check_mask(irq) || readl(base + 0x98) || busy(regs))
			return -EBUSY;
		WRITE_ONCE(launched, 1);
		start = ktime_get();
		writel(4, base + 0x58);
	}
	if (guarded >= 20) {
		/* LARB4 ports 5 and 6 are JPEG, exclude them. */
		do {
			active_ports |= busy(regs);
			active_polls++;
		} while (!(active_ports & 0x79f) && active_polls < 256 &&
			 !readl(base + 0x5c));
	}
	if (running && (!(active_ports & 0x79f) || (active_ports & 0x60) ||
			check_mask(irq)))
		return -EIO;
	pre_status = readl(base + 0x5c);
	if (!pre_status) {
		writel(1, base + 0xac);
		pause_read = readl(base + 0xac);
		request_us = ktime_us_delta(ktime_get(), start);
	}
	do {
		pause_status = readl(base + 0x5c);
		polls++;
	} while (!pause_status && polls < 5000);
	wait_us = ktime_us_delta(ktime_get(), start);
	produced = readl(base + 0x98);
	larb_stop = busy(regs);
	pending = irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &state) ?
			  2 :
			  state;
	quiet_window(regs);
	usleep_range(1000, 1200);
	post_status = readl(base + 0x5c);
	post_bytes = readl(base + 0x98);
	larb_end = busy(regs);
	usleep_range(10000, 11000);
	pause_late = readl(base + 0x5c);
	bytes_late = readl(base + 0x98);
	pause_post = readl(base + 0xac);
	masked_late = irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &state) ?
			      2 :
			      state;
	quiet_window(regs);
	if (guarded < 20 || !(active_ports & 0x79f) || (active_ports & 0x60) ||
	    pre_status || pause_status != BIT(4) || post_status != BIT(4) ||
	    pause_late != BIT(4) || pending != 1 || masked_late != 1 ||
	    interrupts || produced != post_bytes || produced != bytes_late ||
	    produced > sizes[OUT] || timeout_phase || larb_end || busy(regs) ||
	    readl(base + 0x5c) != BIT(4))
		return -EIO;

	/* Successful-pause arm of Gigaset 4.14 mt6765 venc_break.
	 * Guard 20 retains every mapping, the IRQ and power after reset.
	 */
	break_attempted = 1;
	writel(0, base + 0xa8);
	readl(base + 0xa8);
	writel(0, base + 0xac);
	writel(1, base + 0xa8);
	readl(base + 0xa8);
	reset_status = readl(base + 0x5c);
	if (reset_status & ~BIT(4))
		return -EIO;
	writel(BIT(4), base + 0x60);
	break_status = readl(base + 0x5c);
	break_count = readl(base + 0x98);
	break_ec = readl(base + 0xec);
	quiet_window(regs);
	usleep_range(10000, 11000);
	break_late = readl(base + 0x5c);
	break_traffic = busy(regs);
	break_mask = !check_mask(irq);
	if (guarded != 21 || reset_status || break_status || break_count ||
	    break_late || break_traffic || !break_mask || break_ec != 1 ||
	    traffic || timeout_phase || interrupts || larb_stop ||
	    readl(base + 0x98) || readl(base + 0xac))
		return -EIO;
	/* +ec stays set across the pause reset on UART handset. Confirm the
	 * explicit clear before joining the normal restore and isolation.
	 */
	ec_late = readl(base + 0xec);
	writel(0, base + 0xec);
	ec_clear = readl(base + 0xec);
	return ec_late != 1 || ec_clear || quiet_window(regs) ||
			       readl(base + 0x5c) || readl(base + 0x98) ?
		       -EIO :
		       0;
}

static int ec_wait(void __iomem *base, void __iomem *regs, int irq)
{
	u32 active = guarded == 12 || guarded >= 14;
	unsigned int i;
	int ret;

	ec_initial = readl(base + 0xec);
	if (ec_initial || traffic || address_checks != 3 ||
	    mode_word != 0x1200bf60 || frame_word != picture_word ||
	    readl(base + 0x5c) || readl(base + 0x98))
		return -EBUSY;
	if (active)
		writel(1, base + 0xec);
	ec_read = readl(base + 0xec);
	/* Extra pre-command observations from the idle +ec experiment.
	 * Keep the full diagnostic loop outside staged Full HD jobs.
	 * No change to completion, pause, reset or quiet windows.
	 */
	for (i = 0; i < (guarded == 16 && geometry->width == 1920 ? 64 : 1000); i++) {
		traffic |= busy(regs);
		ec_sweeps++;
		if (traffic || readl(base + 0x5c) || readl(base + 0x98))
			return -EBUSY;
		udelay(2);
	}
	if (guarded >= 15) {
		if (ec_read != 1)
			return -EIO;
		if (input_crc != job_crc || readl(base + 0x8c) ||
		    readl(base + 0x90))
			return -EIO;
		if (mapped != (guarded == 18 ? 738 : geometry->pages) ||
		    writes != 8 || extra_writes != 9 || local_read != 0x1f)
			return -EIO;
	}
	ret = guarded >= 16 ? single_frame(base, irq) : idle_wait(base, irq);
	if (ret == -ETIMEDOUT) {
		guarded = 21;
		return observe_pause(base, regs, irq, true);
	}
	if (ret || quiet_window(regs) || traffic || readl(base + 0x5c) ||
	    readl(base + 0x98) != produced)
		return -EIO;
	ec_late = readl(base + 0xec);
	if (active)
		writel(0, base + 0xec);
	ec_clear = readl(base + 0xec);
	if (ec_clear || ec_read != active || ec_late != active)
		mismatch |= BIT(29);
	return ec_clear ? -EIO : 0;
}

static int stage(void __iomem *base, const u32 *addr, void __iomem *regs,
		 int irq)
{
	/* Baseline sequence, then ordinary first picture counters. No hooks. */
	const struct {
		u32 off, value, *readback;
	} extra[] = {
		{ 0x30, (guarded == 8 ? 21 : geometry->level) << 22, &seq30 },
		{ 0x12c, 0x200, &seq12c },
		{ 0x16c, 0, &frame16c },
		{ 0x14, frame_index, &frame14 },
		{ 0x18, frame_index, &frame18 },
		{ 0x1c, frame_index ? frame_index - 1 : 0, &frame1c },
		{ 0x20, 0xff, &frame20 },
		{ 0x124, 0, &frame124 },
		{ 0x128, 0, &frame128 },
	};
	u32 saved[ARRAY_SIZE(extra)];
	bool write_seq = guarded >= 3 && guarded != 6;
	/* EncInfo before hooks, ordinary QP limits and fixed QP 22 or 24. */
	static const u32 offsets[] = {
		4, 8, 12, 0x48, 0x4c, 0x50, 0x1078, 0x54
	};
	const u32 values[] = {
		(job_qp << 26) | 0x7801e,
		0x626e03ae + (job_qp << 10),
		0x104f8000,
		0x403e8,
		0x1e0503,
		0x3003300,
		6,
		0x808,
	};
	u32 *reads[] = { &info4, &info8, &infoc,   &seq48,
			 &seq4c, &seq50, &seq1078, &seq54 };
	u32 initial[ARRAY_SIZE(offsets)];
	/* I420, pitch equals width. H264_SeqLvlMMRSetting bc5fa..bc6c0. */
	u32 cols = geometry->width / 16, rows = geometry->height / 16;
	u32 luma = geometry->width * geometry->height;
	u32 input_addr = addr[IN];

	if (direct_input)
		input_addr = direct_input;
	/* Even parity, regular reference selection. All offsets are bytes. */
	const struct {
		u32 off, value;
	} fields[] = {
		{ 0x24, rows << 16 | cols },
		{ 0x28, 3U << 29 | cols << 20 | cols << 11 },
		{ 0x2c, cols * rows },
		{ 0x68, sizes[OUT] >> 7 },
		{ 0x64, addr[OUT] >> 4 },
		{ 0x6c, input_addr >> 4 },
		{ 0x70, (input_addr + luma) >> 4 },
		{ 0x94, (input_addr + luma + luma / 4) >> 4 },
		{ 0x74, addr[Y1] >> 4 },
		{ 0x78, addr[C1] >> 4 },
		{ 0x7c, addr[Y0] >> 4 },
		{ 0x80, addr[C0] >> 4 },
		{ 0x84, addr[M0] >> 4 },
		{ 0x88, addr[M1] >> 4 },
	};
	int i;

	if (control > 1 && control != 10)
		return -EINVAL;
	if (readl(base + 0x5c) || readl(base + 0x98) || readl(base + 0xa8))
		return -EBUSY;
	writel(0, base + 0xa8);
	if (readl(base + 0xa8))
		return -EIO;
	writel(1, base + 0xa8);
	frame_default = readl(base + 0x10);
	mode_default = readl(base);
	if (mode_default != 0x10000020 || frame_default != 0x00100000 ||
	    readl(base + 0x8c) || readl(base + 0x90)) {
		writel(0, base + 0xa8);
		readl(base + 0xa8);
		return -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(fields); i++)
		if (readl(base + fields[i].off)) {
			writel(0, base + 0xa8);
			readl(base + 0xa8);
			return -EBUSY;
		}
	if (guarded >= 2) {
		for (i = 0; i < ARRAY_SIZE(offsets); i++)
			initial[i] = readl(base + offsets[i]);
		default4 = initial[0];
		default8 = initial[1];
		defaultc = initial[2];
		if (default4 || default8 != 0x120 || defaultc) {
			writel(0, base + 0xa8);
			readl(base + 0xa8);
			return -EBUSY;
		}
		if (guarded >= 6)
			for (i = 0; i < ARRAY_SIZE(extra); i++) {
				saved[i] = readl(base + extra[i].off);
				if (saved[i])
					extra_defaults |= BIT(i);
			}
		if (write_seq) {
			for (i = 0; i < ARRAY_SIZE(offsets); i++) {
				if (guarded >= 7 && i == 3) {
					writel(extra[0].value,
					       base + extra[0].off);
					extra_writes++;
				}
				writel(values[i], base + offsets[i]);
				if (i == 1)
					info8_immediate = readl(base + 8);
				writes++;
			}
			if (guarded >= 7) {
				writel(extra[1].value, base + extra[1].off);
				extra_writes++;
			}
		}
	}
	for (i = 0; i < ARRAY_SIZE(fields); i++)
		writel(fields[i].value, base + fields[i].off);
	for (i = 0; i < ARRAY_SIZE(fields); i++)
		if (readl(base + fields[i].off) != fields[i].value)
			mismatch |= BIT(i);
	grid_read = readl(base + 0x24);
	pitch_read = readl(base + 0x28);
	blocks_read = readl(base + 0x2c);
	if (grid_read != fields[0].value || pitch_read != fields[1].value ||
	    blocks_read != fields[2].value)
		mismatch |= BIT(0);
	/* SetRC uses device addresses in units of 16 bytes. Only guards 16–18
	 * can launch after the staged addresses and interrupt line are checked.
	 */
	if (!mismatch && control != 1) {
		writel(picture_word, base + 0x10);
		if (guarded >= 7)
			for (i = 2; i < ARRAY_SIZE(extra); i++) {
				writel(extra[i].value, base + extra[i].off);
				extra_writes++;
			}
		if (guarded >= 2)
			info8_staged = readl(base + 8);
		if (guarded >= 9) {
			local_default = readl(base + 0xa4);
			if (guarded >= 10)
				writel(0x3f, base + 0xa4);
			local_read = readl(base + 0xa4);
		}
		/* H264_SetHWModeSel mode 2, disableRC = 1. */
		writel(0x20, base);
		mode_low = readl(base);
		if (guarded >= 2)
			info8_low = readl(base + 8);
		writel(0x0200bf60, base);
		/* H264_SetHWModeSel mode 2, disableRC. No RC DMA targets. */
		if (!readl(base + 0x8c))
			address_checks |= BIT(0);
		if (!readl(base + 0x90))
			address_checks |= BIT(1);
		frame_word = readl(base + 0x10);
		mode_word = readl(base);
		if (control == 10) {
			if (quiet_window(regs))
				return -ETIMEDOUT;
			if (guarded >= 2)
				for (i = 0; i < ARRAY_SIZE(offsets); i++) {
					u32 expected = writes ? values[i] :
								initial[i];

					/* Check the low half separately. */
					if (guarded >= 4 && i == 1)
						expected &= 0xffff;
					*reads[i] = readl(base + offsets[i]);
					if (*reads[i] != expected)
						mismatch |= BIT(17 + i);
				}
			if (guarded >= 6)
				for (i = 0; i < ARRAY_SIZE(extra); i++) {
					u32 expected = extra_writes ?
							       extra[i].value :
							       saved[i];

					*extra[i].readback =
						readl(base + extra[i].off);
					if (*extra[i].readback != expected)
						extra_mismatch |= BIT(i);
				}
			if (guarded >= 9) {
				if (mismatch || extra_mismatch ||
				    local_default != 0x19f ||
				    local_read !=
					    (guarded >= 10 ? 0x1f : 0x19f) ||
				    (guarded >= 11 ? ec_wait(base, regs, irq) :
						     idle_wait(base, irq)) ||
				    quiet_window(regs) || traffic) {
					wait_failure = 1;
					return -EIO;
				}
				if (guarded >= 10)
					writel(local_default, base + 0xa4);
				local_clean = readl(base + 0xa4);
				if (local_clean != local_default)
					restored |= BIT(30);
			}
			/* Keep every mapping live until after explicit clear. */
			writel(0, base + 0xa8);
			readl(base + 0xa8);
			writel(1, base + 0xa8);
			readl(base + 0xa8);
			for (i = 0; i < ARRAY_SIZE(fields); i++) {
				u32 value = readl(base + fields[i].off);

				if (!value)
					cleared |= BIT(i);
				else if (value == fields[i].value)
					preserved |= BIT(i);
				else
					mismatch |= BIT(i);
			}
			if (readl(base + 0x8c) == addr[RC_SPACE] >> 4)
				preserved |= BIT(14);
			else if (!readl(base + 0x8c))
				cleared |= BIT(14);
			if (readl(base + 0x90) == addr[RC_INFO] >> 4)
				preserved |= BIT(15);
			else if (!readl(base + 0x90))
				cleared |= BIT(15);
			frame_post = readl(base + 0x10);
			if (guarded >= 11) {
				ec_reset = readl(base + 0xec);
				if (ec_reset)
					restored |= BIT(29);
			}
			if (guarded >= 2)
				info8_reset = readl(base + 8);
			if (quiet_window(regs))
				return -ETIMEDOUT;
			if ((preserved | cleared) != 0xffff ||
			    frame_post != frame_word)
				mismatch |= BIT(16);
		} else {
			writel(0x20, base);
		}
		mode_post = readl(base);
		if (address_checks != 3 || mode_word != 0x1200bf60 ||
		    mode_low != mode_default || mode_post != mode_default ||
		    frame_word != picture_word)
			mismatch |= BIT(14);
		writel(mode_default, base);
		writel(frame_default, base + 0x10);
		if (readl(base) != mode_default ||
		    readl(base + 0x10) != frame_default || readl(base + 0x8c) ||
		    readl(base + 0x90))
			restored |= BIT(14);
	}
	if (mismatch && windows == 1 && quiet_window(regs))
		return -ETIMEDOUT;
	if (guarded >= 2) {
		for (i = 0; i < ARRAY_SIZE(offsets); i++) {
			if (readl(base + offsets[i]) != initial[i])
				reset_delta |= BIT(i);
			if (writes)
				writel(initial[i], base + offsets[i]);
		}
		for (i = 0; i < ARRAY_SIZE(offsets); i++)
			if (readl(base + offsets[i]) != initial[i])
				restored |= BIT(17 + i);
	}
	if (guarded >= 6) {
		for (i = 0; i < ARRAY_SIZE(extra); i++) {
			if (readl(base + extra[i].off) != saved[i])
				extra_reset |= BIT(i);
			if (extra_writes)
				writel(saved[i], base + extra[i].off);
		}
		for (i = 0; i < ARRAY_SIZE(extra); i++)
			if (readl(base + extra[i].off) != saved[i])
				extra_restored |= BIT(i);
	}
	capacity = readl(base + 0x68);
	count_reset = readl(base + 0x98);
	status = readl(base + 0x5c) | (count_reset && count_reset != produced);
	for (i = ARRAY_SIZE(fields) - 1; i >= 0; i--)
		writel(0, base + fields[i].off);
	for (i = 0; i < ARRAY_SIZE(fields); i++)
		if (readl(base + fields[i].off))
			restored |= BIT(i);
	writel(0, base + 0xa8);
	count_final = readl(base + 0x98);
	status |= readl(base + 0xa8) | readl(base + 0x5c) |
		  (count_final && count_final != produced);
	return mismatch || restored || extra_mismatch || extra_restored ||
			       status ?
		       -EIO :
		       0;
}

/* H264_SeqLvlMMRSetting bc746..bc908, before hook +1c. Synthetic
 * fixed-QP 30 fps vector. Controls 11 (observe), 12 (property defaults)
 * and 13 (aqstrength 4, psyrd 3). Controls 14 and 15 stage the
 * RC sequence words for 1 Mbit/s at 30 and 120 fps respectively.
 * 16 uses the ordinary Bitrate defaults and 17 overrides both fields.
 * No RC program, mode enable, start, addresses or local IRQ.
 */
static int sequence(void __iomem *base, void __iomem *regs)
{
	static const u32 offsets[] = { 0x48, 0x4c, 0x50, 0x1078, 0x54 };
	u32 values[] = { 0, 30 << 16, 3 << 24, 6, 0x808 };
	u32 *reads[] = { &seq48, &seq4c, &seq50, &seq1078, &seq54 };
	u32 initial[ARRAY_SIZE(offsets)];
	int i;

	if (control == 13) {
		values[3] = 3;
		values[4] = 0x804;
	} else if (control >= 14) {
		values[0] = 0x40000 + (control == 15 ? 250 : 1000);
		values[1] += (5 << 8) + 3;
		if (control == 16)
			values[2] += 51 << 8;
		if (control == 17)
			values[2] += (42 << 8) + 12;
	}
	for (i = 0; i < ARRAY_SIZE(offsets); i++)
		initial[i] = readl(base + offsets[i]);
	if (control != 11) {
		for (i = 0; i < ARRAY_SIZE(offsets); i++) {
			writel(values[i], base + offsets[i]);
			writes++;
		}
	}
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		*reads[i] = readl(base + offsets[i]);
		if (*reads[i] != (writes ? values[i] : initial[i]))
			mismatch |= BIT(i);
	}
	larb_stop = busy(regs);
	pre_status = readl(base + 0x5c) | readl(base + 0x98);
	writel(0, base + 0xa8);
	readl(base + 0xa8);
	writel(1, base + 0xa8);
	readl(base + 0xa8);
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		if (readl(base + offsets[i]) != initial[i])
			reset_delta |= BIT(i);
		if (writes)
			writel(initial[i], base + offsets[i]);
	}
	for (i = 0; i < ARRAY_SIZE(offsets); i++)
		if (readl(base + offsets[i]) != initial[i])
			restored |= BIT(i);
	larb_end = busy(regs);
	reset_status = readl(base + 0x5c) | readl(base + 0x98);
	return mismatch || restored || pre_status || reset_status ||
			       larb_stop || larb_end ?
		       -EIO :
		       0;
}

/* Compare idle polling with the MT6765 venc_break sequence.
 * No frame command, buffer programming or Linux IRQ enable in either arm.
 */
static int idle_stop(void __iomem *base, struct platform_device *larb, int irq)
{
	struct resource *res = platform_get_resource(larb, IORESOURCE_MEM, 0);
	void __iomem *regs;
	bool asserted = false;
	bool pause = control & 1;
	int ret = -EBUSY;

	if (!res || res->start != 0x17010000 || resource_size(res) < SZ_4K)
		return -EINVAL;
	regs = ioremap(res->start, SZ_4K);
	if (!regs)
		return -ENOMEM;
	larb_start = busy(regs);
	if (larb_start || readl(base + 0x5c) || readl(base + 0x98) ||
	    readl(base + 0xa8) || readl(base + 0xac))
		goto out;
	writel(0, base + 0xa8);
	readl(base + 0xa8);
	writel(1, base + 0xa8);
	readl(base + 0xa8);
	mode_default = readl(base);
	frame_default = readl(base + 0x10);
	if (mode_default != 0x10000020 || frame_default != 0x00100000 ||
	    readl(base + 0x5c) || readl(base + 0x98) || readl(base + 0xac))
		goto reset;
	if (control >= 11) {
		ret = sequence(base, regs);
		goto reset;
	}
	local_default = readl(base + 0xa4);
	if (control >= 6) {
		/* Separate the pause bit from the other local sources. */
		writel(BIT(4), base + 0xa4);
		local_low = readl(base + 0xa4);
		writel(picture_word, base + 0x10);
		writel(0x0200bf60, base);
		frame_word = readl(base + 0x10);
		mode_word = readl(base);
	} else if (control >= 4) {
		writel(0x3f, base + 0xa4);
	}
	local_read = readl(base + 0xa4);
	pre_status = readl(base + 0x5c);
	if (control >= 6 &&
	    (local_low != BIT(4) || frame_word != picture_word ||
	     mode_word != 0x1200bf60))
		mismatch = 1;
	if (pause && !pre_status && !mismatch)
		writel(1, base + 0xac);
	pause_read = readl(base + 0xac);
	do {
		pause_status = readl(base + 0x5c);
		polls++;
	} while (!pause_status && polls < 5000);
	larb_stop = busy(regs);
	pending = irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &asserted) ?
			  2 :
			  asserted;
	if (control >= 6) {
		mode_at_stop = readl(base);
		frame_at_stop = readl(base + 0x10);
	} else if (control >= 4) {
		writel(local_default, base + 0xa4);
	}
	if (pause && !(pause_status & BIT(4)))
		writel(0, base + 0xac);
	writel(0, base + 0xa8);
	readl(base + 0xa8);
	if (control >= 8) {
		udelay(10);
		held = 10;
	}
	if (pause && (pause_status & BIT(4)))
		writel(0, base + 0xac);
	writel(1, base + 0xa8);
	readl(base + 0xa8);
	reset_status = readl(base + 0x5c);
	if (pause)
		writel(BIT(4), base + 0x60);
	status = readl(base + 0x5c) | readl(base + 0x98);
	pause_post = readl(base + 0xac);
	local_post = readl(base + 0xa4);
	if (control >= 6) {
		mode_post = readl(base);
		frame_post = readl(base + 0x10);
		if (mode_at_stop != mode_word || frame_at_stop != frame_word)
			mismatch = 1;
		/* The pulse resets mode but can preserve frame and local control.
		 * Always restore explicitly and verify before dropping power.
		 */
		writel(mode_default, base);
		writel(frame_default, base + 0x10);
		writel(local_default, base + 0xa4);
		mode_clean = readl(base);
		frame_clean = readl(base + 0x10);
		local_clean = readl(base + 0xa4);
		if (mode_clean != mode_default ||
		    frame_clean != frame_default ||
		    local_clean != local_default)
			restored = 1;
		if (mode_post != mode_default || frame_post != frame_word ||
		    local_post != local_read)
			mismatch = 1;
	}
	larb_end = busy(regs);
	ret = !mismatch && !restored && !pre_status &&
			      (control >= 6 || local_default == local_post) &&
			      pending <= 1 &&
			      pause_status == (pause ? BIT(4) : 0) &&
			      !(reset_status & ~pause_status) && !status &&
			      !pause_post && !larb_stop && !larb_end ?
		      0 :
		      -EIO;
reset:
	writel(0, base + 0xa8);
	count_final = readl(base + 0x98);
	status |= readl(base + 0xa8) | readl(base + 0x5c) |
		  (count_final && count_final != produced);
	if (status)
		ret = -EIO;
out:
	iounmap(regs);
	return ret;
}

REPORT(retained);
module_param_cb(retained, &read_count, &retained, 0400);
static const bool encoder = true;
/* Shared by the two single-engine temporary diagnostics. */
/* Direct LARB PM mode. Keep common powered to read its clamp while
 * the codec is off. No protection or power register writes in this monitor.
 */
static bool isolate;
REPORT(power_initial);
REPORT(power_active);
REPORT(power_stop);
REPORT(power_late);
REPORT(live_pages);
REPORT(isolated);
static struct regmap *spm_map, *infra_map, *smi_map;

static int power_sample(u32 *out)
{
	u32 ctl, sta, sta2, ack, clamp;

	if (regmap_read(spm_map, encoder ? 0x304 : 0x370, &ctl) ||
	    regmap_read(spm_map, 0x180, &sta) ||
	    regmap_read(spm_map, 0x184, &sta2) ||
	    regmap_read(infra_map, 0x258, &ack) ||
	    regmap_read(smi_map, 0x3c0, &clamp))
		return -EIO;
	*out = (ctl & 0x111f) |
	       ((sta & (encoder ? BIT(9) : BIT(8))) ? BIT(16) : 0) |
	       ((sta2 & (encoder ? BIT(9) : BIT(8))) ? BIT(17) : 0) |
	       ((ack & (encoder ? BIT(31) : BIT(30))) ? BIT(18) : 0) |
	       ((clamp & (encoder ? BIT(4) : BIT(1))) ? BIT(19) : 0);
	return 0;
}

static int verify_stop(struct device *larb, struct iommu_domain *dom,
		       dma_addr_t dma, size_t size)
{
	unsigned int i;

	if (power_sample(&power_stop) || power_stop != 0xc1112)
		return -EIO;
	/* Runtime suspend is synchronous. Keep the long observation
	 * for aborted and diagnostic work, then sample again after
	 * all device mappings have been verified.
	 */
	if (guarded != 16 || !acked || wait_expired)
		usleep_range(5000, 6000);
	if (power_sample(&power_late) || power_late != power_stop ||
	    !pm_runtime_suspended(larb) ||
	    atomic_read(&larb->power.usage_count))
		return -EBUSY;
	for (i = 0; i < size; i += PAGE_SIZE) {
		phys_addr_t phys = iommu_iova_to_phys(dom, dma + i);

		if (!phys || !IS_ALIGNED(phys, PAGE_SIZE) ||
		    iommu_iova_to_phys(dom, dma + i + PAGE_SIZE - 1) !=
			    phys + PAGE_SIZE - 1)
			return -EFAULT;
		live_pages++;
	}
	if (power_sample(&power_late) || power_late != power_stop ||
	    !pm_runtime_suspended(larb) ||
	    atomic_read(&larb->power.usage_count))
		return -EBUSY;
	isolated = 1;
	return 0;
}

#include "codec-owner.h"
#include "codec-dma.h"

/*
 * The DMA allocator may reuse an IOVA as soon as unmap returns. VB2
 * allocates MMAP planes outside codec_lock, including during another
 * client's teardown. Keep these allocations out of both post-unmap
 * checks without making queue setup wait for a whole frame.
 */
DEFINE_MUTEX(rephone_codec_iova_lock);
EXPORT_SYMBOL_GPL(rephone_codec_iova_lock);

static struct vb2_mem_ops codec_memops __ro_after_init;

static void *codec_alloc(struct vb2_buffer *vb, struct device *dev,
			 unsigned long size)
{
	guard(mutex)(&rephone_codec_iova_lock);
	return vb2_dma_contig_memops.alloc(vb, dev, size);
}

const struct vb2_mem_ops *rephone_codec_memops(void)
{
	return &codec_memops;
}
EXPORT_SYMBOL_GPL(rephone_codec_memops);

/* VENC owns the lock. The VDEC symbol dependency pins its lifetime.
 * Never issue another job on either engine after an uncertain drain.
 */

static DEFINE_MUTEX(codec_lock);
static bool codec_blocked;
int rephone_codec_enter(void)
{
	mutex_lock(&codec_lock);
	if (codec_blocked) {
		mutex_unlock(&codec_lock);
		return -EIO;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(rephone_codec_enter);

/* Serialize teardown even if a failed job has blocked new submissions.
 * This only permits cleanup of a pool that is safe to release.
 */
void rephone_codec_lock_cleanup(void)
{
	mutex_lock(&codec_lock);
}
EXPORT_SYMBOL_GPL(rephone_codec_lock_cleanup);

void rephone_codec_leave(bool unsafe)
{
	codec_blocked |= unsafe;
	mutex_unlock(&codec_lock);
}
EXPORT_SYMBOL_GPL(rephone_codec_leave);

static int guarded_probe(int (*probe)(struct platform_device *));

/* Only the opt-in board description supplies the mux and both parents.
 * Power domains and SMI still own gate enables. Never program VCORE or
 * DVFSRC here. Require the measured UART handset operating point throughout.
 */
#define VENC_MIN_UV 800000
static struct clk *venc_mux, *normal_parent, *fast_parent;
static struct regulator *vcore;
static bool protect_vcore;

static int venc_voltage_event(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	const struct pre_voltage_change_data *change = data;

	if (!READ_ONCE(protect_vcore))
		return NOTIFY_DONE;
	if (event & REGULATOR_EVENT_PRE_DISABLE)
		return NOTIFY_BAD;
	if ((event & REGULATOR_EVENT_PRE_VOLTAGE_CHANGE) &&
	    (!change || change->min_uV < VENC_MIN_UV))
		return NOTIFY_BAD;
	return NOTIFY_DONE;
}

static struct notifier_block voltage_guard = {
	.notifier_call = venc_voltage_event,
};

static int venc_clocks_init(struct device *dev)
{
	struct device_node *np = dev->of_node;

	if (!of_property_present(np, "clocks") &&
	    !of_property_present(np, "clock-names") &&
	    !of_property_present(np, "vcore-supply"))
		return 0;

	venc_mux = devm_clk_get(dev, "venc");
	if (IS_ERR(venc_mux))
		return PTR_ERR(venc_mux);
	normal_parent = devm_clk_get(dev, "normal");
	if (IS_ERR(normal_parent))
		return PTR_ERR(normal_parent);
	fast_parent = devm_clk_get(dev, "fast");
	if (IS_ERR(fast_parent))
		return PTR_ERR(fast_parent);
	vcore = devm_regulator_get_optional(dev, "vcore");
	if (IS_ERR(vcore))
		return PTR_ERR(vcore);
	return devm_regulator_register_notifier(vcore, &voltage_guard);
}

static bool venc_clock_matches(struct clk *parent, unsigned long rate)
{
	return clk_is_match(clk_get_parent(venc_mux), parent) &&
	       clk_get_rate(venc_mux) == rate;
}

/* Called under codec_lock, before runtime resume and after isolation.
 * regulator_get_voltage serializes with changes already in flight.
 */
static int venc_fast_job(int (*probe)(struct platform_device *))
{
	int ret, uv;

	ret = clk_rate_exclusive_get(venc_mux);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (!venc_clock_matches(normal_parent, 273000000) ||
	    clk_get_rate(fast_parent) != 416000000)
		goto release;

	WRITE_ONCE(protect_vcore, true);
	uv = regulator_get_voltage(vcore);
	if (uv < VENC_MIN_UV) {
		ret = uv < 0 ? uv : -ERANGE;
		goto release;
	}

	ret = clk_set_parent(venc_mux, fast_parent);
	if (!ret) {
		if (venc_clock_matches(fast_parent, 416000000))
			ret = guarded_probe(probe);
		else
			ret = -EIO;
	}

	/* An uncertain stop already pins the module and DMA buffers. */
	if (retained)
		return -EIO;
	if (clk_set_parent(venc_mux, normal_parent) ||
	    !venc_clock_matches(normal_parent, 273000000)) {
		dev_err(&engine->dev, "VENC clock restore failed, blocking codecs\n");
		codec_blocked = true;
		__module_get(THIS_MODULE);
		return -EIO;
	}
release:
	WRITE_ONCE(protect_vcore, false);
	clk_rate_exclusive_put(venc_mux);
	return ret;
}

static int isolated_probe(int (*probe)(struct platform_device *))
{
	int ret = rephone_codec_enter();

	if (ret)
		return ret;
	if (venc_mux && geometry->width == 1920)
		ret = venc_fast_job(probe);
	else
		ret = guarded_probe(probe);
	rephone_codec_leave(retained);
	return ret;
}

static int guarded_probe(int (*probe)(struct platform_device *))
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path(encoder ? "/soc/video-codec@17020000" :
					       "/soc/video-codec@16020000");
	struct device_node *sp __free(device_node) =
		of_find_node_by_path("/soc/smi@14002000");
	struct platform_device *pdev, *common;
	void *group;
	int ret = -ENODEV;

	if (!np || !sp ||
	    !of_device_is_compatible(np,
				     encoder ? "mediatek,mt6768-vcodec-enc" :
					       "mediatek,mt6768-vcodec-dec") ||
	    !of_device_is_compatible(sp, "mediatek,mt6768-smi-common"))
		return -EINVAL;
	pdev = of_find_device_by_node(np);
	common = of_find_device_by_node(sp);
	if (!pdev || !common || !common->dev.driver ||
	    strcmp(common->dev.driver->name, "mtk-smi-common"))
		goto out;
	spm_map = syscon_regmap_lookup_by_compatible("mediatek,mt6768-scpsys");
	infra_map = syscon_regmap_lookup_by_compatible(
		"mediatek,mt6768-infracfg-ao");
	smi_map = device_node_to_regmap(sp);
	if (IS_ERR(spm_map) || IS_ERR(infra_map) || IS_ERR(smi_map))
		goto out;
	device_lock(&pdev->dev);
	if (pdev != engine || !pdev->dev.driver)
		goto unlock;
	group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	if (!group)
		goto unlock;
	ret = pm_runtime_resume_and_get(&common->dev);
	if (ret >= 0) {
		ret = probe(pdev);
		if (retained) {
			device_unlock(&pdev->dev);
			return 0;
		}
		if (pm_runtime_put_sync(&common->dev) < 0)
			failure = EIO;
	}
	devres_release_group(&pdev->dev, group);
unlock:
	device_unlock(&pdev->dev);
out:
	if (common)
		platform_device_put(common);
	if (pdev)
		platform_device_put(pdev);
	return ret;
}

/* Fixed planar 720p/1080p command sequences measured on MT6768.
 * Reference Y/C/M are copied into Y1/C1/M0 by stage_probe. No RC DMA.
 * Repeated offsets are ordered writes. Restore each unique offset once.
 */
static int hevc_stage(void __iomem *base, const u32 *addr, void __iomem *regs,
		      int irq)
{
	const struct {
		u32 off, value;
	} fields[] = {
		{ 0x4, job_qp << 26 },
		{ 0x8, (job_qp << 10) | 0x3a0 },
		{ 0xc, 0x0U },
		{ 0x20, 0x200100ffU },
		{ 0x24, geometry->width == 1280 ? 0x2d0050U : 0x440078U },
		{ 0x28, geometry->width == 1280 ? 0x65028000U : 0x6783c008U },
		{ 0x2c, geometry->width == 1280 ? 0x80000398U : 0x811007f8U },
		{ 0x100c, geometry->width == 1280 ? 0x2d00500U : 0x4400780U },
		{ 0x1010, 0x0U },
		{ 0x1024, geometry->width == 1280 ? 0x2d050U : 0x44078U },
		{ 0x30, 0x7c00000U },
		{ 0x38, 0x2123U },
		{ 0x128, 0x0U },
		{ 0x48, 0x1060000U },
		{ 0x4c, 0x506U },
		{ 0x50, 0x2000000U },
		{ 0x54, 0x808U },
		{ 0x1c0, 0x10U },
		{ 0x12c, 0x600U },
		{ 0x180, 0x80000040U },
		{ 0x184, 0x1U },
		{ 0x190, 0x0U },
		{ 0x194, 0x1U },
		{ 0x10c0, 0x0U },
		{ 0x8, (job_qp << 10) | 0x3a0 },
		{ 0xc, 0x0U },
		{ 0x10, frame_index > 1 ? 0x8100 :
			frame_index	? 0x8000U :
					  0x800eU },
		{ 0x14, frame_index },
		{ 0x18, frame_index },
		{ 0x1c, 0x0U },
		{ 0x20, 0x200100ffU },
		{ 0x38,
		  frame_index == 1 || !(frame_index % 4) ?
			  0x21bbU :
			  0x21a3U },
		{ 0x48, 0x1040000U },
		{ 0x4c, 0x306U },
		{ 0x50, 0x2000000U },
		{ 0x54, 0x808U },
		{ 0xe4, 0x0U },
		{ 0x68, sizes[OUT] >> 7 },
		{ 0x64, addr[OUT] >> 4 },
		{ 0x6c, addr[IN] >> 4 },
		{ 0x70, geometry->width == 1280 ? (addr[IN] + 921600) >> 4 :
						  (addr[IN] + 2088960) >> 4 },
		{ 0x94, geometry->width == 1280 ? (addr[IN] + 1152000) >> 4 :
						  (addr[IN] + 2611200) >> 4 },
		{ 0x74, addr[Y1] >> 4 },
		{ 0x78, addr[C1] >> 4 },
		{ 0x7c, addr[Y0] >> 4 },
		{ 0x80, addr[C0] >> 4 },
		{ 0x84, addr[M0] >> 4 },
		{ 0x88, addr[M1] >> 4 },
		{ 0xa4, 0xbfU },
		{ 0x0, frame_index ? 0x200ffe5U : 0x208ffe5U },
		{ 0x17c, 0x0U },
		{ 0xec, 0x1U }
	};
	u32 before[ARRAY_SIZE(fields)], seen[ARRAY_SIZE(fields)];
	int i, j;

	if (direct_input || !hevc)
		return -EINVAL;
	if ((geometry->width != 1280 && geometry->width != 1920) ||
	    guarded != 16 || control != 10 || frame_index >= 120 ||
	    job_qp < 18 || job_qp > 28 || !regs || input_crc != job_crc ||
	    mapped != geometry->pages || traffic || readl(base + 0x5c) ||
	    readl(base + 0x98) || readl(base + 0xa8))
		return -EINVAL;
	writel(0, base + 0xa8);
	if (readl(base + 0xa8))
		return -EIO;
	writel(1, base + 0xa8);
	mode_default = readl(base);
	frame_default = readl(base + 0x10);
	if (mode_default != 0x10000020 || frame_default != 0x100000 ||
	    readl(base + 0xec) || readl(base + 0x8c) || readl(base + 0x90)) {
		writel(0, base + 0xa8);
		readl(base + 0xa8);
		return -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(fields); i++)
		before[i] = readl(base + fields[i].off);
	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		writel(fields[i].value, base + fields[i].off);
		seen[i] = readl(base + fields[i].off);
		writes++;
	}

	mode_word = readl(base);
	frame_word = readl(base + 0x10);
	for (i = 0; i < (geometry->width == 1920 ? 64 : 1000); i++) {
		traffic |= busy(regs);
		ec_sweeps++;
		if (traffic || readl(base + 0x5c) || readl(base + 0x98) ||
		    readl(base + 0x8c) || readl(base + 0x90)) {
			wait_failure = 1;
			return -EIO;
		}
		udelay(2);
	}
	if (quiet_window(regs))
		return -ETIMEDOUT;
	ec_read = readl(base + 0xec);
	/* All writes must reproduce the command-free readbacks. No RC mapping. */
	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		u32 expected = fields[i].value;

		if (fields[i].off == 0)
			expected = (frame_index ? 0x1200ffe1 : 0x1208ffe1);
		if (fields[i].off == 0xa4)
			expected = 0x9f;
		if (seen[i] != expected)
			mismatch++;
	}
	if (!mismatch && ec_read == 1 &&
	    mode_word == (frame_index ? 0x1200ffe1 : 0x1208ffe1) &&
	    frame_word == (frame_index > 1 ? 0x8100 :
			   frame_index	   ? 0x8000 :
					     0x800e) &&
	    !readl(base + 0x8c) && !readl(base + 0x90) && !busy(regs)) {
		if (single_frame(base, irq) || quiet_window(regs) || traffic ||
		    readl(base + 0x5c) || readl(base + 0x98) != produced ||
		    readl(base + 0x8c) || readl(base + 0x90)) {
			wait_failure = 1;
			return -EIO;
		}
	}
	writel(0, base + 0xec);
	ec_clear = readl(base + 0xec);
	writel(0, base + 0xa8);
	readl(base + 0xa8);
	writel(1, base + 0xa8);
	readl(base + 0xa8);
	for (i = ARRAY_SIZE(fields) - 1; i >= 0; i--) {
		for (j = 0; j < i; j++)
			if (fields[j].off == fields[i].off)
				break;
		if (j == i && readl(base + fields[i].off) != before[i])
			writel(before[i], base + fields[i].off);
	}
	for (i = 0; i < ARRAY_SIZE(fields); i++)
		if (readl(base + fields[i].off) != before[i])
			restored++;
	count_reset = readl(base + 0x98);
	status = readl(base + 0x5c) | (count_reset && count_reset != produced) |
		 readl(base + 0x8c) | readl(base + 0x90) | readl(base + 0xec);
	writel(0, base + 0xa8);
	status |= readl(base + 0xa8);
	return mismatch || status || restored || ec_read != 1 || ec_clear ?
		       -EIO :
		       0;
}

static int guarded_stage(void __iomem *base, const u32 *addr,
			 struct platform_device *larb, int irq)
{
	struct resource *res = platform_get_resource(larb, IORESOURCE_MEM, 0);
	void __iomem *regs;
	int ret;

	if (!res || res->start != 0x17010000 || resource_size(res) < SZ_4K)
		return -EINVAL;
	regs = ioremap(res->start, SZ_4K);
	if (!regs)
		return -ENOMEM;
	ret = quiet_window(regs);
	/* LARB4 port 0 is RCPU. Require translation even in fixed QP mode. */
	if (readl(regs + 0x380) != 1)
		ret = -EIO;
	if (!ret)
		ret = job_hevc ? hevc_stage(base, addr, regs, irq) :
				 stage(base, addr, regs, irq);
	if (!timeout_phase && quiet_window(regs))
		ret = -ETIMEDOUT;
	iounmap(regs);
	return ret;
}

/* IRQ is synchronously disabled. Keep both sets of mappings untouched
 * until the final isolation check. Restage only after a full normal stop.
 */
static int next_picture(void)
{
	if (interrupts != 1 || irq_snapshot != 4 || !acked || !produced ||
	    count_reset || count_final || traffic || windows != 6 ||
	    samples != 1048 || preserved != 0xfffa || cleared != 5 ||
	    capacity != 8192 || reset_delta != 7 || extra_reset != 0x41 ||
	    local_clean != 0x19f || next_crc != 2449162148U ||
	    power_sample(&between_power) || between_power != 0x3000d)
		return -EIO;
	first_bytes = produced;
	first_status = irq_snapshot;
	first_wait_us = wait_us;
	first_interrupts = interrupts;
	input_crc = next_crc;
	reinit_completion(&idle_irq);
	interrupts = launched = irq_snapshot = acked = produced = line_open = 0;
	post_bytes = wait_us = address_checks = writes = extra_writes = 0;
	preserved = cleared = reset_delta = extra_reset = extra_defaults = 0;
	return 0;
}

static int with_power(void __iomem *base, const u32 *addr, int irq,
		      struct iommu_domain *dom, dma_addr_t dma, size_t size)
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/soc/memory-controller@17010000");
	struct platform_device *larb;
	struct regmap *gates;
	int ret = -EBUSY, put;

	gates = syscon_regmap_lookup_by_compatible("mediatek,mt6768-vencsys");
	if (IS_ERR(gates))
		return PTR_ERR(gates);
	larb = np ? of_find_device_by_node(np) : NULL;
	if (!larb)
		return -ENODEV;
	/* mtk_iommu adds a PM link. The bus holds the supplier across probe. */
	supplier_users = atomic_read(&larb->dev.power.usage_count);
	if (!larb->dev.driver ||
	    strcmp(larb->dev.driver->name, "mtk-smi-larb") ||
	    (isolate ? (supplier_users || !pm_runtime_suspended(&larb->dev)) :
		       (supplier_users != 1 || !pm_runtime_active(&larb->dev))))
		goto out;
	if (isolate &&
	    (power_sample(&power_initial) || power_initial != 0xc1112))
		goto out;
	ret = codec_resume(&larb->dev);
	if (ret < 0)
		goto out;
	ret = regmap_read(gates, 0, &gate);
	if (isolate && (power_sample(&power_active) || power_active != 0x3000d))
		ret = -EIO;
	if (!ret && !(gate & BIT(4)))
		ret = -EIO;
	if (!ret && guarded) {
		LAP(resume);
		ret = guarded_stage(base, addr, larb, irq);
		if (!ret && guarded == 18) {
			ret = next_picture();
			if (!ret)
				ret = guarded_stage(base, addr + SLOTS, larb,
						    irq);
			else
				wait_failure = 1;
		}
		if (guarded == 21 && launched &&
		    (ret || interrupts || traffic || count_reset ||
		     count_final || readl(base + 0xec) || check_mask(irq)))
			wait_failure = 1;
		if (timeout_phase || wait_failure || restored ||
		    extra_restored || status) {
			retained = 1;
			__module_get(THIS_MODULE);
			return ret;
		}
	} else if (!ret) {
		ret = control >= 2 && control != 10 ?
			      idle_stop(base, larb, irq) :
			      stage(base, addr, NULL, irq);
	}
	LAP(stage);
	put = codec_suspend(&larb->dev);
	if (!ret && put < 0)
		ret = put;
	if (isolate && (put < 0 || verify_stop(&larb->dev, dom, dma, size))) {
		retained = 1;
		__module_get(THIS_MODULE);
		return -EIO;
	}
out:
	platform_device_put(larb);
	return ret;
}

static irqreturn_t unexpected(int irq, void *data)
{
	interrupts++;
	return IRQ_NONE;
}

static int check_mask(int irq)
{
	bool masked, pending, active;

	if (irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked) ||
	    irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &pending) ||
	    irq_get_irqchip_state(irq, IRQCHIP_STATE_ACTIVE, &active))
		return -EIO;
	masked_samples |= (u32)masked << mask_checks;
	pending_samples |= (u32)pending << mask_checks;
	active_samples |= (u32)active << mask_checks;
	if (!masked || pending || active)
		return -EBUSY;
	mask_checks++;
	return 0;
}

/* Hash the virtual coded I420 picture before mapping, then construct it
 * directly in the guarded input slot. Keep the independent slot CRC.
 */
static u32 stage_i420(u8 *dst, const u8 *src, unsigned int width,
		      unsigned int visible, unsigned int coded)
{
	u32 crc = ~0U;
	unsigned int i;

	for (i = 0; i < 3; i++) {
		unsigned int div = i ? 2 : 1;
		unsigned int pitch = width / div;
		unsigned int bytes = pitch * (visible / div);
		unsigned int tail = (coded - visible) / div;

		if (dst) {
			memcpy(dst, src, bytes);
			dst += bytes;
		} else {
			crc = crc32_le(crc, src, bytes);
		}
		src += bytes;
		while (tail--) {
			if (dst) {
				memcpy(dst, src - pitch, pitch);
				dst += pitch;
			} else {
				crc = crc32_le(crc, src - pitch, pitch);
			}
		}
	}
	return crc ^ ~0U;
}

static unsigned int job_visible;

/* Serialized by the shared codec lock. Drop this pointer on return.
 * On uncertain stop the allocation stays owned by the pinned module.
 */
static struct picture_storage **job_storage;
static struct staged_input *job_ahead;

static void free_storage(struct picture_storage *p)
{
	if (!p)
		return;
	sg_free_table(&p->table);
	vfree(p->cpu);
	kfree(p);
}

static int prepare_storage(struct picture_storage **slot, u32 size)
{
	struct picture_storage *p = *slot;
	struct page **pages;
	unsigned int i, nr = size / PAGE_SIZE;
	int ret = -ENOMEM;

	if (p && p->size == size)
		return 0;
	free_storage(p);
	*slot = NULL;
	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->cpu = vmalloc(size);
	if (!p->cpu)
		goto failed;
	pages = kvmalloc_array(nr, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		goto failed;
	for (i = 0; i < nr; i++)
		pages[i] = vmalloc_to_page(p->cpu + i * PAGE_SIZE);
	ret = sg_alloc_table_from_pages(&p->table, pages, nr, 0, size, GFP_KERNEL);
	kvfree(pages);
	if (ret)
		goto failed;
	p->size = size;
	*slot = p;
	return 0;
failed:
	vfree(p->cpu);
	kfree(p);
	return ret;
}

static void source_work(struct work_struct *work)
{
	job_crc = stage_i420(NULL, job_input, geometry->width,
			     job_visible, geometry->height);
}

struct reference_work {
	struct work_struct work;
	u8 *chroma, *motion;
	u32 chroma_crc, motion_crc;
};

static void prepare_chroma_motion(struct work_struct *work)
{
	struct reference_work *p = container_of(work, struct reference_work, work);
	const u8 *src = reference + sizes[Y1];

	memcpy(p->chroma, src, sizes[C1]);
	memcpy(p->motion, src + sizes[C1], sizes[M0]);
	p->motion_crc = crc32_le(~0U, p->motion, sizes[M0]);
	p->chroma_crc = crc32_le(~0U, p->chroma, sizes[C1]);
}

/* The job owns the reference and geometry under codec_lock. Join the
 * disjoint plane writes and checks before the DMA mapping can start.
 */
static void prepare_reference(u8 *buf, const u32 *addr, u32 *crc)
{
	struct reference_work peer = {
		.chroma = buf + addr[C1],
		.motion = buf + addr[M0],
	};

	INIT_WORK_ONSTACK(&peer.work, prepare_chroma_motion);
	queue_peer(&peer.work);
	memcpy(buf + addr[Y1], reference, sizes[Y1]);
	crc[Y1] = crc32_le(~0U, buf + addr[Y1], sizes[Y1]);
	flush_work(&peer.work);
	destroy_work_on_stack(&peer.work);
	crc[C1] = peer.chroma_crc;
	crc[M0] = peer.motion_crc;
}

static int stage_probe(struct platform_device *pdev)
{
	static const u32 ids[] = { 0x80, 0x81, 0x82, 0x83, 0x84,
				   0x87, 0x88, 0x89, 0x8a };
	struct device *dev = &pdev->dev;
	struct iommu_fwspec *spec = dev_iommu_fwspec_get(dev);
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct irq_data *irqdata;
	void __iomem *base;
	dma_addr_t dma = 0;
	struct sg_table *arena;
	struct work_struct source;
	struct scatterlist *sg;
	unsigned int span = 0;
	u8 *cpu;
	u32 addr[2 * SLOTS], crc[2 * SLOTS], size = PAGE_SIZE, stride;
	int n, frames = guarded == 18 ? 2 : 1;
	int i, irq, ret = -EIO;

	if (!codec_board_allowed() || !res ||
	    res->start != 0x17020000 || resource_size(res) != SZ_64K || !dom ||
	    dom->type != IOMMU_DOMAIN_DMA || !spec ||
	    spec->num_ids != ARRAY_SIZE(ids) || PAGE_SIZE != SZ_4K ||
	    !dev->coherent_dma_mask ||
	    dev->coherent_dma_mask > DMA_BIT_MASK(32))
		return -ENODEV;
	for (i = 0; i < ARRAY_SIZE(ids); i++)
		if (spec->ids[i] != ids[i])
			return -EINVAL;
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	irqdata = irq_get_irq_data(irq);
	if (irqdata)
		dev_dbg(dev, "hwirq %lu trigger %x\n", irqd_to_hwirq(irqdata),
			irq_get_trigger_type(irq));
	if (!irqdata || irq_get_trigger_type(irq) != IRQ_TYPE_LEVEL_LOW)
		return -EINVAL;
	hwirq = irqd_to_hwirq(irqdata);
	if (!irqdata->parent_data)
		return -EINVAL;
	gic = irqd_to_hwirq(irqdata->parent_data);
	if (hwirq != 243 || gic != 243 + 32)
		return -EINVAL;
	base = engine_base;
	if (IS_ERR(base))
		return PTR_ERR(base);
	if (control > 17)
		return -EINVAL;
	if (control >= 2 && control != 10)
		goto masked;
	/* A page of mapped sentinel bytes between each slot and at both ends. */
	for (i = 0; i < SLOTS; i++) {
		addr[i] = size;
		size += PAGE_ALIGN(sizes[i]) + PAGE_SIZE;
	}
	stride = size;
	size *= frames;
	LAP(setup);
	if (job_ahead && (direct_input || frames != 1 ||
			  !*job_storage || (*job_storage)->size != size))
		return -EINVAL;
	ret = prepare_storage(job_storage, size);
	if (ret)
		return ret;
	cpu = (*job_storage)->cpu;
	arena = &(*job_storage)->table;
	LAP(allocate);
	if (job_ahead) {
		job_crc = job_ahead->crc;
	} else if (!direct_input) {
		INIT_WORK_ONSTACK(&source, source_work);
		queue_peer(&source);
		/* The complete IN slot is overwritten by stage_i420(). */
		memset(cpu, 0xa5, addr[IN]);
		memset(cpu + addr[IN] + sizes[IN], 0xa5,
		       size - addr[IN] - sizes[IN]);
	} else {
		memset(cpu, 0xa5, size);
	}
	for (n = 0; n < frames; n++) {
		u8 *buf = cpu + n * stride;

		if (!direct_input && !job_ahead)
			stage_i420(buf + addr[IN], job_input, geometry->width,
				   job_visible, geometry->height);
		memset(buf + addr[RC_INFO], 0, sizes[RC_INFO]);
		memset(buf + addr[FR_INFO], 0, sizes[FR_INFO]);
		LAP(fill);
		memcpy(crc, initial_crc, sizeof(initial_crc));
		if (frame_index && job_ahead && job_hevc) {
			prepare_reference(buf, addr, crc);
		} else if (frame_index) {
			memcpy(buf + addr[Y1], reference, sizes[Y1]);
			memcpy(buf + addr[C1], reference + sizes[Y1],
			       sizes[C1]);
			memcpy(buf + addr[M0],
			       reference + sizes[Y1] + sizes[C1], sizes[M0]);
			crc[M0] = crc32_le(~0U, buf + addr[M0], sizes[M0]);
			crc[Y1] = crc32_le(~0U, buf + addr[Y1], sizes[Y1]);
			crc[C1] = crc32_le(~0U, buf + addr[C1], sizes[C1]);
		}
		crc[IN] = job_ahead ? job_crc ^ ~0U :
				crc32_le(~0U, buf + addr[IN], sizes[IN]);
	}
	if (!direct_input && !job_ahead) {
		flush_work(&source);
		destroy_work_on_stack(&source);
		if (job_crc != (crc[IN] ^ ~0U))
			return -EIO;
	}
	input_crc = direct_input ? job_crc : crc[IN] ^ ~0U;
	LAP(hash_before);
	flush_kernel_vmap_range(cpu, size);
	ret = dma_map_sgtable(dev, arena, DMA_BIDIRECTIONAL, 0);
	if (ret)
		return ret;
	ret = -EIO;
	dma = sg_dma_address(arena->sgl);
	for_each_sgtable_dma_sg(arena, sg, i) {
		if (sg_dma_address(sg) != dma + span ||
		    sg_dma_len(sg) > size - span)
			goto release;
		span += sg_dma_len(sg);
	}
	if (span != size)
		goto release;
	if (!IS_ALIGNED(dma, PAGE_SIZE) || dma > DMA_BIT_MASK(32) - (size - 1))
		goto release;
	for (i = 0; i < size; i += PAGE_SIZE) {
		phys_addr_t phys = iommu_iova_to_phys(dom, dma + i);

		if (!phys || !IS_ALIGNED(phys, PAGE_SIZE) ||
		    iommu_iova_to_phys(dom, dma + i + PAGE_SIZE - 1) !=
			    phys + PAGE_SIZE - 1)
			goto release;
		mapped++;
	}
	for (i = 0; i < SZ_64K; i += PAGE_SIZE)
		if (iommu_iova_to_phys(dom, i) ||
		    iommu_iova_to_phys(dom, i + PAGE_SIZE - 1))
			goto release;
	LAP(to_device);
	for (i = 0; i < frames * SLOTS; i++)
		addr[i] += dma;
masked:
	ret = request_irq(irq,
			  guarded >= 16 ? frame_event :
			  guarded >= 9	? idle_event :
					  unexpected,
			  IRQF_NO_AUTOEN, "rephone-venc-stage", base);
	if (!ret) {
		/* Require hardware masking before the power reference is dropped.
		 * free_irq clears this per-line setting on the last handler.
		 */
		if (guarded >= 9)
			irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
		ret = check_mask(irq);
		if (!ret) {
			LAP(request);

			dma_wmb();
			ret = with_power(base, addr, irq, dom, dma, size);
			if (retained) {
				failure = EIO;
				return 0;
			}
			LAP(suspend);
			if (check_mask(irq))
				ret = -EIO;
		}
		LAP(suspend);
		free_irq(irq, base);
		if (interrupts != (guarded >= 16 && guarded <= 18))
			ret = -EIO;
	}
	if (control >= 2 && control != 10)
		goto report;
	LAP(free_irq);
release:
	scoped_guard(mutex, &rephone_codec_iova_lock) {
		dma_unmap_sgtable(dev, arena, DMA_BIDIRECTIONAL, 0);
		invalidate_kernel_vmap_range(cpu, size);
		LAP(to_cpu);
		for (i = 0; i < size; i += PAGE_SIZE)
			if (!iommu_iova_to_phys(dom, dma + i))
				unmapped++;
	}
	if (unmapped != size / PAGE_SIZE) {
		retained = 1;
		__module_get(THIS_MODULE);
		failure = EIO;
		return 0;
	}
	LAP(unmap);
	for (n = 0; !ret && guarded >= 15 && n < frames; n++)
		ret = inspect_slots(n + 1 < frames, cpu + n * stride,
				    addr + n * SLOTS, dma + n * stride, stride,
				    crc + n * SLOTS);
	/* Every byte is covered by a slot CRC or a gap sentinel check. */
	changed = slot_changes || guard_errors;
	LAP(inspect);
report:
	failure = -ret;
	aborted = !ret && guarded == 21 && launched && isolated &&
		  mapped == unmapped;
	completed = !ret && guarded != 21 && changed == (guarded >= 16) &&
		    mapped == unmapped;
	/* Keep readback evidence available until the runner removes us. */
	return 0;
}

static const u8 small_headers[] = {
	0,    0,    0,	  1, 0x67, 0x42, 0xc0, 0x14, 0x8d, 0x8d, 0x40,
	0xa0, 0xcc, 0x80, 0, 0,	   0,	 1,    0x68, 0xce, 0x3c, 0x80,
};
static const u8 vga_headers[] = {
	0,    0,    0,	  1, 0x67, 0x42, 0xc0, 0x1e, 0x8d, 0x8d, 0x40,
	0x50, 0x1e, 0xc8, 0, 0,	   0,	 1,    0x68, 0xce, 0x3c, 0x80,
};
static_assert(sizeof(small_headers) == sizeof(vga_headers));
static const struct venc_geometry hd_picture = {
	1280,
	720,
	31,
	1774,
	{
		1382400,
		2097152,
		942080,
		471040,
		235520,
		235520,
		235520,
		942080,
		471040,
		29440,
		29440,
		29440,
		29440,
		2048,
		2048,
		32832,
	},
};
static const u8 hd_headers[] = { 0,   0,   0,  1,   103, 66,  192, 31,
				 141, 141, 64, 40,  2,	 220, 128, 0,
				 0,   0,   1,  104, 206, 60,  128 };
static const struct venc_geometry full_picture = {
	1920,
	1088,
	40,
	3795,
	{
		3133440,
		4194304,
		2088960,
		1044480,
		522240,
		522240,
		522240,
		2088960,
		1044480,
		65280,
		65280,
		65280,
		65280,
		2048,
		2048,
		32832,
	},
};
static const u8 full_headers[] = { 0,	0,   0,	 1,  103, 66,  192, 40,
				   141, 141, 64, 60, 1,	  19,  242, 160,
				   0,	0,   0,	 1,  104, 206, 60,  128 };

/* Main profile, level 4.1, 8-bit 4:2:0. Full HD crops eight coded rows. */
static const u8 hevc_hd_headers[] = {
	0,   0,	  0,   1,   64,	 1,   12,  1,	255, 255, 1,   96,  0,	0,
	3,   0,	  176, 0,   0,	 3,   0,   0,	3,   0,	  123, 172, 9,	0,
	0,   0,	  1,   66,  1,	 1,   1,   96,	0,   0,	  3,   0,   0,	3,
	0,   0,	  3,   0,   0,	 3,   0,   123, 160, 2,	  128, 128, 45, 31,
	229, 173, 36,  148, 146, 239, 0,   106, 10,  12,  10,  1,   0,	0,
	0,   1,	  68,  1,   193, 113, 129, 216, 66
};
static const u8 hevc_full_headers[] = {
	0,   0,	  0,   1,   64, 1,   12,  1,   255, 255, 1,   96,  0,  0,
	3,   0,	  176, 0,   0,	3,   0,	  0,   3,   0,	 123, 172, 9,  0,
	0,   0,	  1,   66,  1,	1,   1,	  96,  0,   0,	 3,   0,   0,  3,
	0,   0,	  3,   0,   0,	3,   0,	  123, 160, 3,	 192, 128, 17, 7,
	203, 150, 180, 146, 82, 75,  188, 1,   168, 40,	 48,  40,  4,  0,
	0,   0,	  1,   68,  1,	193, 113, 129, 216, 66
};

struct picture_mode {
	const struct venc_geometry *g;
	const u8 *headers;
	u32 header_size, visible, level;
};
#define MODE(n, h, l)                                        \
	{ &n##_picture, n##_headers, sizeof(n##_headers), h, \
	  V4L2_MPEG_VIDEO_H264_LEVEL_##l }
static const struct picture_mode modes[] = { MODE(small, 192, 2_0),
					     MODE(vga, 480, 3_0),
					     MODE(hd, 720, 3_1),
					     MODE(full, 1080, 4_0) };
static const struct picture_mode hevc_modes[] = {
	{ &hd_picture, hevc_hd_headers, sizeof(hevc_hd_headers), 720, 0 },
	{ &full_picture, hevc_full_headers, sizeof(hevc_full_headers), 1080,
	  0 },
};

static const struct picture_mode *lookup(const struct venc_geometry *g)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(modes); i++)
		if (modes[i].g == g)
			return &modes[i];
	return modes;
}
static u32 visible_bytes(const struct picture_mode *m)
{
	return m->g->width * m->visible * 3 / 2;
}

/* The RAM device is unbound. Skip v4l2_device_register driver-name lookup. */
static struct v4l2_device video = { .name = "rephone-venc" };
static struct v4l2_m2m_dev *scheduler;
static DEFINE_MUTEX(queue_lock);
static atomic_t opened = ATOMIC_INIT(0);
REPORT(jobs);
module_param_cb(jobs, &read_count, &jobs, 0400);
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
module_param_cb(clients, &read_count, &clients, 0400);
REPORT(releases);
module_param_cb(releases, &read_count, &releases, 0400);
REPORT(cancel_running);
REPORT(cancel_launched);
REPORT(cancel_irq);
REPORT(cancel_release);
REPORT(dropped_inputs);
REPORT(dropped_captures);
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
/* The temporary device has no bound driver's system PM callbacks.
 * Protect the context pointer cached by v4l2_m2m_suspend() against
 * concurrent release. job_finish() never takes this mutex.
 */
static DEFINE_MUTEX(context_lock);
static bool paused;

static int system_sleep(struct notifier_block *nb, unsigned long event,
			void *data)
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
		if (!v4l2_m2m_get_curr_priv(scheduler) && isolated &&
		    completed && !retained && !failure &&
		    live_pages == mapped && mapped == unmapped)
			pm_drained++;
		if (retained) {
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

static int subscribe(struct v4l2_fh *fh,
		     const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static void end_event(struct encoder_client *ec)
{
	const struct v4l2_event event = { .type = V4L2_EVENT_EOS };

	eos++;
	v4l2_event_queue_fh(&ec->fh, &event);
}

static void fixed_control(struct encoder_client *ec, u32 id, int value,
			  bool menu)
{
	struct v4l2_ctrl *ctrl;

	if (menu)
		ctrl = v4l2_ctrl_new_std_menu(&ec->controls, NULL, id, value,
					      BIT(value) - 1, value);
	else
		ctrl = v4l2_ctrl_new_std(&ec->controls, NULL, id, value, value,
					 1, value);
	if (ctrl && !menu)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
}

static int interval(struct file *file, void *priv, struct v4l2_streamparm *parm)
{
	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	parm->parm.output = (struct v4l2_outputparm){
		.capability = V4L2_CAP_TIMEPERFRAME,
		.timeperframe = { 1, 30 },
	};
	return 0;
}

static int query(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "rephone-venc", sizeof(cap->driver));
	strscpy(cap->card, hevc ? "Rephone video trial" : "Rephone H.264 trial",
		sizeof(cap->card));
	strscpy(cap->bus_info, "platform:17020000.video-codec",
		sizeof(cap->bus_info));
	return 0;
}

static int enumerate(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = V4L2_PIX_FMT_YUV420;
	} else {
		if (f->index > (hevc ? 1 : 0))
			return -EINVAL;
		f->pixelformat = f->index ? V4L2_PIX_FMT_HEVC :
					    V4L2_PIX_FMT_H264;
	}
	return 0;
}

static u32 frame_size(struct encoder_client *ec, enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ?
		       visible_bytes(ec->mode) :
		       ec->mode->g->slot[OUT] + ec->mode->header_size;
}

static const struct picture_mode *requested(struct encoder_client *ec,
					    struct v4l2_format *f)
{
	bool use_hevc = V4L2_TYPE_IS_OUTPUT(f->type) ?
				ec->use_hevc :
				hevc && f->fmt.pix.pixelformat ==
						V4L2_PIX_FMT_HEVC;
	const struct picture_mode *table = use_hevc ? hevc_modes : modes;
	unsigned int n = use_hevc ? ARRAY_SIZE(hevc_modes) : ARRAY_SIZE(modes);
	unsigned int i;

	for (i = 0; i < n; i++)
		if (f->fmt.pix.width == table[i].g->width &&
		    f->fmt.pix.height == table[i].visible)
			return &table[i];
	return table;
}

/* Mode-dependent sentinel CRCs never depend on the stream. */
static void select_geometry(const struct venc_geometry *g)
{
	static u32 crc[ARRAY_SIZE(modes)][SLOTS];
	static bool valid[ARRAY_SIZE(modes)];
	unsigned int i = lookup(g) - modes;

	geometry = g;
	sizes = g->slot;
	if (valid[i]) {
		memcpy(initial_crc, crc[i], sizeof(initial_crc));
	} else {
		init_slot_crcs();
		memcpy(crc[i], initial_crc, sizeof(initial_crc));
		valid[i] = true;
	}
}

static int framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *f)
{
	const struct picture_mode *m;
	struct encoder_client *ec = client(file);

	if (hevc &&
	    (f->pixel_format == V4L2_PIX_FMT_HEVC ||
	     (f->pixel_format == V4L2_PIX_FMT_YUV420 && ec->use_hevc))) {
		if (f->index >= ARRAY_SIZE(hevc_modes))
			return -EINVAL;
		m = &hevc_modes[f->index];
	} else {
		if (f->index >= ARRAY_SIZE(modes) ||
		    (f->pixel_format != V4L2_PIX_FMT_YUV420 &&
		     f->pixel_format != V4L2_PIX_FMT_H264))
			return -EINVAL;
		m = &modes[f->index];
	}
	f->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	f->discrete.width = m->g->width;
	f->discrete.height = m->visible;
	return 0;
}

static bool is_hevc(const struct picture_mode *m)
{
	return m == &hevc_modes[0] || m == &hevc_modes[1];
}

static int fill_format(struct encoder_client *ec, struct v4l2_format *f,
		       const struct picture_mode *m)
{
	bool src = V4L2_TYPE_IS_OUTPUT(f->type);
	const struct v4l2_pix_format *color = src ? &f->fmt.pix : &ec->color;
	const struct venc_geometry *g = m->g;

	f->fmt.pix = (struct v4l2_pix_format){
		.width = g->width,
		.height = m->visible,
		.field = V4L2_FIELD_NONE,
		.pixelformat = src ? V4L2_PIX_FMT_YUV420 :
				     (is_hevc(m) ? V4L2_PIX_FMT_HEVC :
						   V4L2_PIX_FMT_H264),
		.bytesperline = src ? g->width : 0,
		.sizeimage = src ? visible_bytes(m) :
				   g->slot[OUT] + m->header_size,
		.colorspace = color->colorspace,
		.ycbcr_enc = color->ycbcr_enc,
		.xfer_func = color->xfer_func,
		.quantization = color->quantization,
	};
	if (!f->fmt.pix.colorspace || f->fmt.pix.colorspace > V4L2_COLORSPACE_DCI_P3)
		f->fmt.pix.colorspace = V4L2_COLORSPACE_SMPTE170M;
	return 0;
}

static int format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct encoder_client *ec = client(file);

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		f->fmt.pix = ec->color;
	return fill_format(ec, f, ec->mode);
}

static int try_format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct encoder_client *ec = client(file);

	return fill_format(ec, f, requested(ec, f));
}

/* Called with the per-file control handler locked. */
static void codec_controls(struct encoder_client *ec)
{
	struct v4l2_ctrl *ctrl;
	list_for_each_entry(ctrl, &ec->controls.ctrls, node) {
		switch (ctrl->id) {
		case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
		case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
			v4l2_ctrl_activate(ctrl, !ec->use_hevc);
			break;
		case V4L2_CID_MPEG_VIDEO_HEVC_PROFILE:
		case V4L2_CID_MPEG_VIDEO_HEVC_LEVEL:
		case V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP:
		case V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP:
			v4l2_ctrl_activate(ctrl, ec->use_hevc);
			break;
		}
	}
}

static int set_format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct encoder_client *ec = client(file);
	const struct picture_mode *m = requested(ec, f);
	bool next = is_hevc(m);
	struct v4l2_m2m_ctx *ctx = ec->fh.m2m_ctx;
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx, f->type)))
		return -EBUSY;
	if (m != ec->mode || !ec->format_known) {
		const struct picture_mode *old = ec->mode;
		bool known = ec->format_known;

		/* A source-only allocation can survive a codec switch at
         * identical geometry. A capture allocation pins its header size.
         */
		if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx)) ||
		    (m->g != old->g && vb2_is_busy(v4l2_m2m_get_src_vq(ctx))))
			return -EBUSY;
		ec->mode = m;
		ec->format_known = true;
		if (!next) {
			ret = v4l2_ctrl_s_ctrl(
				ec->level_control,
				ec->high_level ?
					V4L2_MPEG_VIDEO_H264_LEVEL_4_0 :
					m->level);
			if (ret)
				goto undo;
		}
		if (ec->use_hevc != next) {
			struct v4l2_ctrl *gop = v4l2_ctrl_find(
				&ec->controls, V4L2_CID_MPEG_VIDEO_GOP_SIZE);
			v4l2_ctrl_lock(gop);
			ec->use_hevc = next;
			codec_controls(ec);
			v4l2_ctrl_unlock(gop);
		}
		goto selected;
undo:
		ec->mode = old;
		ec->format_known = known;
		return ret;
	}
selected:
	ret = fill_format(ec, f, m);
	if (!ret && V4L2_TYPE_IS_OUTPUT(f->type))
		ec->color = f->fmt.pix;
	return ret;
}

/* The last source remains on the ready list until its job completes.
 * Serialize STOP with removal so a pending frame always precedes LAST.
 */
static int command(struct file *file, void *priv, struct v4l2_encoder_cmd *cmd)
{
	struct encoder_client *ec = client(file);
	struct v4l2_m2m_ctx *ctx = ec->fh.m2m_ctx;
	bool stopped;
	int ret;

	mutex_lock(&drain_lock);
	stopped = v4l2_m2m_has_stopped(ctx);
	if (cmd->cmd == V4L2_ENC_CMD_STOP)
		stops++;
	ret = v4l2_m2m_encoder_cmd(file, ctx, cmd);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_START) {
		WRITE_ONCE(ec->force_key, 1);
		restarts++;
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx));
		v4l2_m2m_try_schedule(ctx);
	} else if (!ret && !stopped && v4l2_m2m_has_stopped(ctx)) {
		/* The helper completed an already queued empty capture buffer. */
		last_flags++;
		end_event(ec);
	}
	mutex_unlock(&drain_lock);
	return ret;
}

static int create_buffers(struct file *file, void *priv,
			  struct v4l2_create_buffers *b)
{
	int ret = v4l2_m2m_ioctl_create_bufs(file, priv, b);

	if (!ret)
		b->max_num_buffers = 8;
	return ret;
}
static const struct v4l2_ioctl_ops ioctls = {
	.vidioc_create_bufs = create_buffers,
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
	struct encoder_client *ec = vb2_get_drv_priv(q);
	unsigned int used = vb2_get_num_buffers(q);
	unsigned int budget = 0, i;
	struct vb2_buffer *vb;

	if (used >= 8)
		return -ENOBUFS;
	*count = min(*count, 8U - used);
	if (*planes) {
		if (*planes != 1 || lengths[0] < frame_size(ec, q->type))
			return -EINVAL;
		for (i = 0; i < (ec->use_hevc ? ARRAY_SIZE(hevc_modes) :
						ARRAY_SIZE(modes));
		     i++) {
			const struct picture_mode *m =
				ec->use_hevc ? &hevc_modes[i] : &modes[i];
			unsigned int limit =
				V4L2_TYPE_IS_OUTPUT(q->type) ?
					visible_bytes(m) :
					m->g->slot[OUT] + m->header_size;

			budget = max(budget, limit * 8);
		}
		for (i = 0; i < q->max_num_buffers; i++) {
			vb = vb2_get_buffer(q, i);
			if (!vb)
				continue;
			if (vb2_plane_size(vb, 0) > budget)
				return -ENOMEM;
			budget -= vb2_plane_size(vb, 0);
		}
		if (!*count || lengths[0] > budget / *count)
			return -ENOMEM;
	} else {
		*planes = 1;
		lengths[0] = frame_size(ec, q->type);
	}
	if (!ec->allocated) {
		if (!atomic_add_unless(&allocated, 1, MAX_ENCODERS))
			return -EBUSY;
		ec->allocated = true;
	}
	return 0;
}

static int prepare(struct vb2_buffer *b)
{
	struct encoder_client *ec = vb2_get_drv_priv(b->vb2_queue);

	if (!vb2_plane_vaddr(b, 0) ||
	    vb2_plane_size(b, 0) < frame_size(ec, b->type))
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(b->type)) {
		if (vb2_get_plane_payload(b, 0) != visible_bytes(ec->mode)) {
			short_inputs++;
			return -EINVAL;
		}
	} else {
		vb2_set_plane_payload(b, 0, 0);
	}
	to_vb2_v4l2_buffer(b)->field = V4L2_FIELD_NONE;
	return 0;
}

/* Do not use the running job's geometry, phase timers or DMA state. */
static void stage_ahead(struct work_struct *work)
{
	struct staged_input *p = container_of(work, struct staged_input, work);
	const struct venc_geometry *g = &full_picture;
	u32 size = g->pages * PAGE_SIZE;
	u8 *cpu;

	p->error = prepare_storage(&p->storage, size);
	if (p->error)
		return;
	cpu = p->storage->cpu;
	memset(cpu, 0xa5, PAGE_SIZE);
	memset(cpu + PAGE_SIZE + g->slot[IN], 0xa5,
	       size - PAGE_SIZE - g->slot[IN]);
	stage_i420(cpu + PAGE_SIZE, p->input, g->width, 1080, g->height);
	p->crc = stage_i420(NULL, p->input, g->width, 1080, g->height);
	if (p->crc != (crc32_le(~0U, cpu + PAGE_SIZE, g->slot[IN]) ^ ~0U))
		p->error = -EIO;
}

static struct staged_input *ahead_slot(struct encoder_client *ec,
				       struct vb2_buffer *b)
{
	if (b->index >= ARRAY_SIZE(ec->ahead) || b->memory != VB2_MEMORY_MMAP ||
	    !b->vb2_queue->non_coherent_mem || ec->mode->g != &full_picture ||
	    ec->mode->visible != 1080)
		return NULL;
	return &ec->ahead[b->index];
}

static void drain_ahead(struct encoder_client *ec)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ec->ahead); i++) {
		cancel_work_sync(&ec->ahead[i].work);
		ec->ahead[i].input = NULL;
	}
}

static void enqueue(struct vb2_buffer *b)
{
	struct encoder_client *ec = vb2_get_drv_priv(b->vb2_queue);

	if (V4L2_TYPE_IS_OUTPUT(b->type)) {
		struct staged_input *p = ahead_slot(ec, b);

		if (p) {
			p->error = -EINPROGRESS;
			p->input = vb2_plane_vaddr(b, 0);
			queue_peer(&p->work);
		}
		source_queued++;
	} else {
		capture_queued++;
		if (v4l2_m2m_dst_buf_is_last(ec->fh.m2m_ctx)) {
			end_event(ec);
			v4l2_m2m_last_buffer_done(ec->fh.m2m_ctx,
						  to_vb2_v4l2_buffer(b));
			last_flags++;
			return;
		}
	}
	v4l2_m2m_buf_queue(ec->fh.m2m_ctx, to_vb2_v4l2_buffer(b));
}

static int start(struct vb2_queue *q, unsigned int count)
{
	struct encoder_client *ec = vb2_get_drv_priv(q);

	ec->last_target = ec->next_index = 0;
	v4l2_m2m_update_start_streaming_state(ec->fh.m2m_ctx, q);
	return 0;
}

static void stop(struct vb2_queue *q)
{
	struct encoder_client *ec = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *b;

	/* The scheduler already waited for job_finish(). Source queue
	 * teardown must also join buffers that never reached process().
	 */
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		drain_ahead(ec);
	v4l2_m2m_update_stop_streaming_state(ec->fh.m2m_ctx, q);
	for (;;) {
		b = V4L2_TYPE_IS_OUTPUT(q->type) ?
			    v4l2_m2m_src_buf_remove(ec->fh.m2m_ctx) :
			    v4l2_m2m_dst_buf_remove(ec->fh.m2m_ctx);
		if (!b)
			break;
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			dropped_inputs++;
		else
			dropped_captures++;
		v4l2_m2m_buf_done(b, VB2_BUF_STATE_ERROR);
	}
	ec->sequence_id = ec->next_index = 0;
	kvfree(ec->history);
	ec->history = NULL;
}

static const struct vb2_ops ops = {
	.queue_setup = setup,
	.buf_prepare = prepare,
	.buf_queue = enqueue,
	.start_streaming = start,
	.stop_streaming = stop,
};

static int init_queue(void *priv, struct vb2_queue *q, enum v4l2_buf_type type)
{
	q->type = type;
	q->io_modes = VB2_MMAP | (V4L2_TYPE_IS_OUTPUT(type) ? VB2_DMABUF : 0);
	q->dev = &engine->dev;
	q->drv_priv = priv;
	q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	q->ops = &ops;
	q->mem_ops = rephone_codec_memops();
	q->allow_cache_hints = V4L2_TYPE_IS_OUTPUT(type);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->lock = &queue_lock;
	return vb2_queue_init(q);
}

static int queues(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	int ret = init_queue(priv, src, V4L2_BUF_TYPE_VIDEO_OUTPUT);

	return ret ?: init_queue(priv, dst, V4L2_BUF_TYPE_VIDEO_CAPTURE);
}

static bool valid_nal(const struct encoder_client *ec, const u8 *nal)
{
	u8 type;
	if (!ec->use_hevc)
		return (nal[4] & 31) == (frame_index ? 1 : 5);
	if (produced < 7 || nal[4] & 0x81 || nal[5] != 1)
		return false;
	type = nal[4] >> 1;
	return frame_index ? type == 1 : type == 19 || type == 20;
}

static int encode_padded(struct encoder_client *ec, u8 *input, u8 *output)
{
	ktime_t begin = ktime_get();
	unsigned long elapsed;
	int ret;

	if (retained || errors)
		return -EIO;
	stamp = begin;
	mask_checks = 0;
	interrupts = 0;
	hwirq = 0;
	gic = 0;
	gate = 0;
	supplier_users = 0;
	mapped = 0;
	unmapped = 0;
	input_crc = 0;
	changed = 0;
	capacity = 0;
	mismatch = 0;
	restored = 0;
	status = 0;
	completed = 0;
	aborted = 0;
	failure = 0;
	frame_word = 0;
	mode_word = 0;
	frame_default = 0;
	mode_default = 0;
	mode_low = 0;
	mode_post = 0;
	address_checks = 0;
	control = 0;
	polls = 0;
	pause_status = 0;
	pause_read = 0;
	pause_post = 0;
	reset_status = 0;
	larb_start = 0;
	larb_stop = 0;
	larb_end = 0;
	samples = 0;
	local_default = 0;
	local_read = 0;
	local_post = 0;
	pending = 0;
	pre_status = 0;
	frame_post = 0;
	local_low = 0;
	mode_at_stop = 0;
	frame_at_stop = 0;
	frame_clean = 0;
	mode_clean = 0;
	local_clean = 0;
	held = 0;
	preserved = 0;
	cleared = 0;
	seq48 = 0;
	seq4c = 0;
	seq50 = 0;
	seq1078 = 0;
	seq54 = 0;
	reset_delta = 0;
	writes = 0;
	grid_read = 0;
	pitch_read = 0;
	blocks_read = 0;
	seq30 = 0;
	seq12c = 0;
	frame16c = 0;
	frame14 = 0;
	frame18 = 0;
	frame1c = 0;
	frame20 = 0;
	frame124 = 0;
	frame128 = 0;
	extra_writes = 0;
	extra_mismatch = 0;
	extra_restored = 0;
	extra_reset = 0;
	extra_defaults = 0;
	info8_immediate = 0;
	info8_staged = 0;
	info8_low = 0;
	info8_reset = 0;
	info4 = 0;
	info8 = 0;
	infoc = 0;
	default4 = 0;
	default8 = 0;
	defaultc = 0;
	guarded = 0;
	windows = 0;
	traffic = 0;
	timeout_phase = 0;
	wait_us = 0;
	masked_samples = 0;
	pending_samples = 0;
	active_samples = 0;
	wait_expired = 0;
	irq_snapshot = 0;
	line_open = 0;
	wait_failure = 0;
	ec_initial = 0;
	ec_read = 0;
	ec_late = 0;
	ec_clear = 0;
	ec_reset = 0;
	ec_sweeps = 0;
	launched = 0;
	produced = 0;
	acked = 0;
	post_bytes = 0;
	post_status = 0;
	count_reset = 0;
	count_final = 0;
	slot_changes = 0;
	guard_checks = 0;
	guard_errors = 0;
	input_after = 0;
	output_crc = 0;
	exported = 0;
	first_bytes = 0;
	first_crc = 0;
	first_wait_us = 0;
	first_status = 0;
	first_changes = 0;
	first_input = 0;
	first_interrupts = 0;
	between_power = 0;
	request_us = 0;
	pause_late = 0;
	bytes_late = 0;
	masked_late = 0;
	active_polls = 0;
	active_ports = 0;
	break_attempted = 0;
	break_status = 0;
	break_count = 0;
	break_mask = 0;
	break_ec = 0;
	break_late = 0;
	break_traffic = 0;
	retained = 0;
	power_initial = 0;
	power_active = 0;
	power_stop = 0;
	power_late = 0;
	live_pages = 0;
	isolated = 0;
	isolate = true;
	guarded = 16;
	control = 10;
	reinit_completion(&idle_irq);
	job_input = input;
	job_output = output + ec->mode->header_size;
	job_ahead = ec->active;
	job_storage = job_ahead ? &job_ahead->storage : &ec->storage;
	job_hevc = ec->use_hevc;
	ret = isolated_probe(stage_probe);
	job_hevc = false;
	if (retained)
		*job_storage = NULL;
	job_ahead = NULL;
	job_storage = NULL;
	job_input = job_output = NULL;
	if (ret || failure || retained || !isolated || guard_checks != 17 ||
	    guard_errors || mapped != geometry->pages || live_pages != mapped ||
	    unmapped != mapped || traffic)
		return -EIO;
	if (aborted) {
		ec->next_index = 0;
		if (completed || exported || interrupts || acked ||
		    !wait_expired || mask_checks != 7 || !break_mask ||
		    !break_attempted || windows != 9)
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
		if (!completed || mask_checks != 4 || !exported ||
		    exported != produced || produced < 5 ||
		    memcmp(output + ec->mode->header_size, "\x00\x00\x00\x01",
			   4) ||
		    !valid_nal(ec, output + ec->mode->header_size))
			return -EIO;
		if (frame_index)
			memmove(output, output + ec->mode->header_size,
				exported);
		else {
			memcpy(output, ec->mode->headers,
			       ec->mode->header_size);
			if (!ec->use_hevc && ec->high_level)
				output[7] = 40;
		}
		account_frame(ec,
			      exported + (frame_index ? 0 :
							ec->mode->header_size));
		ec->next_index = reference ? frame_index + 1 : 0;
	}
	LAP(release);
	elapsed = ktime_us_delta(stamp, begin);
	us_total += elapsed;
	us_max = max(us_max, elapsed);
	us_irq_wait += wait_us;
	return aborted ? -ECANCELED : 0;
}

static int encode(struct encoder_client *ec, u8 *input, u8 *output)
{
	unsigned int gop = READ_ONCE(ec->period);
	u32 target = READ_ONCE(ec->rate_active) ? READ_ONCE(ec->bitrate) : 0;

	if (gop > 1 && !ec->history) {
		ec->history =
			kvzalloc(sizes[Y0] + sizes[C0] + sizes[M1], GFP_KERNEL);
		if (!ec->history)
			return -ENOMEM;
	}
	reference = ec->history;
	frame_index = xchg(&ec->force_key, 0) || ec->next_index >= gop ||
				      gop == 1 ?
			      0 :
			      ec->next_index;
	picture_word = frame_index ? 0x03108400 : 0x0310b406;
	if (ec->use_hevc)
		job_qp = frame_index ? READ_ONCE(ec->hevc_p) :
				       READ_ONCE(ec->hevc_i);
	else
		job_qp = frame_index ? READ_ONCE(ec->qp_p) :
				       READ_ONCE(ec->qp_i);
	if (ec->last_target != target) {
		ec->rate_qp = ec->use_hevc ? 18 : 30;
		ec->group_bits = ec->group_frames = 0;
		ec->debt = 0;
		ec->last_target = target;
	}
	if (ec->last_target)
		job_qp = ec->rate_qp;
	job_visible = ec->mode->visible;
	return encode_padded(ec, input, output);
}

/* Keep a distinct attachment until hardware quiesces, independent of
 * vb2 teardown. Producer completes its writes before QBUF. No padding
 * or format conversion may be required on this path.
 */
REPORT(direct_jobs);
REPORT(direct_attaches);
REPORT(direct_detaches);
static int encode_import(struct encoder_client *ec, struct dma_buf *db, u8 *in,
			 u8 *out)
{
	struct dma_buf_attachment *a;
	struct sg_table *sg;
	struct scatterlist *segment;
	u64 span = 0;
	struct iommu_domain *dom;
	dma_addr_t addr;
	u32 off;
	int ret;

	if (!in || !out || db->size < sizes[IN] || retained || direct_buf)
		return -EINVAL;
	ret = dma_buf_begin_cpu_access(db, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	job_crc = crc32_le(~0U, in, sizes[IN]) ^ ~0U;
	ret = dma_buf_end_cpu_access(db, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	a = dma_buf_attach(db, &engine->dev);
	if (IS_ERR(a))
		return PTR_ERR(a);
	get_dma_buf(db);
	direct_attaches++;
	sg = dma_buf_map_sgt_unlocked(a, DMA_TO_DEVICE);
	if (IS_ERR(sg)) {
		ret = PTR_ERR(sg);
		goto detach;
	}
	ret = -EINVAL;
	addr = sg_dma_address(sg->sgl);
	dom = iommu_get_domain_for_dev(&engine->dev);
	if (!addr || !dom || !IS_ALIGNED(addr, PAGE_SIZE) ||
	    addr > U32_MAX - sizes[IN])
		goto unmap;
	/* As in vb2_dc_get_contiguous_size (90b08177e463), a contiguous
	 * DMA range can span multiple adjacent device segments.
	 */
	for_each_sgtable_dma_sg(sg, segment, off) {
		if (sg_dma_address(segment) != addr + span)
			break;
		span += sg_dma_len(segment);
		if (span >= sizes[IN])
			break;
	}
	if (span < sizes[IN])
		goto unmap;
	for (off = 0; off < sizes[IN]; off += PAGE_SIZE)
		if (!iommu_iova_to_phys(dom, addr + off))
			goto unmap;
	direct_input = addr;
	direct_buf = db;
	ret = encode(ec, in, out);
	if (retained)
		return -EIO;
	direct_input = 0;
	direct_buf = NULL;
	if (!ret)
		direct_jobs++;
unmap:
	dma_buf_unmap_sgt_unlocked(a, sg, DMA_TO_DEVICE);
detach:
	dma_buf_detach(db, a);
	dma_buf_put(db);
	direct_detaches++;
	return ret;
}

REPORT(imports);
static int encode_buffer(struct encoder_client *ec, struct vb2_buffer *src,
			 struct vb2_buffer *dst)
{
	struct dma_buf *db = src->planes[0].dbuf;
	int ret;

	if (db && !ec->use_hevc && ec->mode->visible == geometry->height) {
		imports++;
		return encode_import(ec, db, vb2_plane_vaddr(src, 0),
				     vb2_plane_vaddr(dst, 0));
	}
	if (db) {
		ret = dma_buf_begin_cpu_access(db, DMA_FROM_DEVICE);
		if (ret)
			return ret;
		imports++;
	}
	ret = encode(ec, vb2_plane_vaddr(src, 0), vb2_plane_vaddr(dst, 0));
	if (db && dma_buf_end_cpu_access(db, DMA_FROM_DEVICE))
		return -EIO;
	return ret;
}

REPORT(worker_cpu);
static void process(struct work_struct *work)
{
	struct encoder_client *ec =
		container_of(work, struct encoder_client, job);
	struct v4l2_m2m_ctx *ctx = ec->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx);
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	int ret;

	if (geometry != ec->mode->g)
		select_geometry(ec->mode->g);
	worker_cpu = raw_smp_processor_id();
	ec->active = src ? ahead_slot(ec, &src->vb2_buf) : NULL;
	if (ec->active)
		flush_work(&ec->active->work);
	if (!src || !dst || (ec->active &&
	    (ec->active->error || ec->active->input != vb2_plane_vaddr(&src->vb2_buf, 0))))
		ret = -EIO;
	else
		ret = encode_buffer(ec, &src->vb2_buf, &dst->vb2_buf);
	if (ec->active)
		ec->active->input = NULL;
	ec->active = NULL;
	reference = NULL;

	if (!ret || ret == -ECANCELED) {
		v4l2_m2m_buf_copy_metadata(src, dst);
		dst->sequence = src->sequence = ec->sequence_id++;
		if (!ret) {
			dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME |
					V4L2_BUF_FLAG_PFRAME);
			dst->flags |= frame_index ? V4L2_BUF_FLAG_PFRAME :
						    V4L2_BUF_FLAG_KEYFRAME;
			vb2_set_plane_payload(
				&dst->vb2_buf, 0,
				exported + (frame_index ?
						    0 :
						    ec->mode->header_size));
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
			dst->flags |= V4L2_BUF_FLAG_LAST;
			last_flags++;
			v4l2_m2m_mark_stopped(ctx);
			/* Publish EOS before either buffer wakes a poll waiter. */
			end_event(ec);
		}
		v4l2_m2m_buf_done(src, state);
	}
	if (dst)
		v4l2_m2m_buf_done(dst, state);
	mutex_unlock(&drain_lock);
	v4l2_m2m_job_finish(scheduler, ctx);
}

static void run(void *priv)
{
	struct encoder_client *ec = priv;
	unsigned long best = 0;
	int cpu, target = WORK_CPU_UNBOUND;

	/* HD auditing is memory intensive. Keep small jobs on the submitting
	 * CPU. No change to governors, thermal caps or the shared codec lock.
	 */
	if (ec->mode->g->width >= 1280) {
		for_each_online_cpu(cpu) {
			unsigned long capacity = arch_scale_cpu_capacity(cpu);

			if (capacity > best) {
				best = capacity;
				target = cpu;
			}
		}
	}
	schedule_work_on(target, &ec->job);
}

/* The scheduler waits for job_finish() before releasing either queue.
 * Let the bounded worker drain and isolate the device. Never reset from
 * a second thread while the IRQ handler or worker owns the engine.
 */
static void cancel_job(void *priv)
{
	struct encoder_client *ec = priv;

	cancel_running++;
	if (READ_ONCE(ec->closing))
		cancel_release++;
	if (READ_ONCE(launched) && !READ_ONCE(isolated)) {
		cancel_launched++;
		if (READ_ONCE(interrupts))
			cancel_irq++;
	}
}

static const struct v4l2_m2m_ops scheduling = {
	.device_run = run,
	.job_abort = cancel_job,
};

static int init_controls(struct encoder_client *ec);

static int acquire(struct file *file)
{
	struct encoder_client *ec;
	int ret;

	if (!codec_open_allowed())
		return -EACCES;
	ec = kzalloc_obj(*ec);
	if (!ec)
		return -ENOMEM;
	INIT_WORK(&ec->job, process);
	for (unsigned int i = 0; i < ARRAY_SIZE(ec->ahead); i++)
		INIT_WORK(&ec->ahead[i].work, stage_ahead);
	ec->color.colorspace = V4L2_COLORSPACE_SMPTE170M;
	ec->mode = modes;
	ec->period = 1;
	ec->bitrate = 2000000;
	ec->qp_i = ec->qp_p = 22;
	ec->hevc_i = ec->hevc_p = 18;
	v4l2_fh_init(&ec->fh, video_devdata(file));
	ret = init_controls(ec);
	if (ret)
		goto fail;
	ec->fh.ctrl_handler = &ec->controls;
	ec->fh.m2m_ctx = v4l2_m2m_ctx_init(scheduler, ec, queues);
	if (IS_ERR(ec->fh.m2m_ctx)) {
		ret = PTR_ERR(ec->fh.m2m_ctx);
		goto fail;
	}
	mutex_lock(&context_lock);
	atomic_inc(&opened);
	clients++;
	v4l2_fh_add(&ec->fh, file);
	mutex_unlock(&context_lock);
	return 0;
fail:
	v4l2_ctrl_handler_free(&ec->controls);
	v4l2_fh_exit(&ec->fh);
	kfree(ec);
	return ret;
}

static int release_client(struct file *file)
{
	struct encoder_client *ec = client(file);

	mutex_lock(&context_lock);
	WRITE_ONCE(ec->closing, true);
	v4l2_fh_del(&ec->fh, file);
	v4l2_m2m_ctx_release(ec->fh.m2m_ctx);
	flush_work(&ec->job);
	drain_ahead(ec);
	for (unsigned int i = 0; i < ARRAY_SIZE(ec->ahead); i++)
		free_storage(ec->ahead[i].storage);
	free_storage(ec->storage);
	kvfree(ec->history);
	if (ec->allocated)
		atomic_dec(&allocated);
	releases++;
	v4l2_ctrl_handler_free(&ec->controls);
	v4l2_fh_exit(&ec->fh);
	kfree(ec);
	atomic_dec(&opened);
	mutex_unlock(&context_lock);
	return 0;
}

static const struct v4l2_file_operations files = {
	.owner = THIS_MODULE,
	.open = acquire,
	.release = release_client,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static struct video_device node = {
	.name = "Rephone H.264 trial",
	.vfl_dir = VFL_DIR_M2M,
	.v4l2_dev = &video,
	.fops = &files,
	.ioctl_ops = &ioctls,
	.release = video_device_release_empty,
	.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
	.lock = &queue_lock,
};

static int configure(struct v4l2_ctrl *ctrl)
{
	struct encoder_client *ec =
		container_of(ctrl->handler, struct encoder_client, controls);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		if (ec->format_known &&
		    ctrl->val != (ec->high_level ?
					  V4L2_MPEG_VIDEO_H264_LEVEL_4_0 :
					  ec->mode->level))
			return -EINVAL;
		if (!ec->format_known)
			ec->high_level = ctrl->val ==
					 V4L2_MPEG_VIDEO_H264_LEVEL_4_0;
		return 0;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		WRITE_ONCE(ec->rate_active, ctrl->val);
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		WRITE_ONCE(ec->bitrate, ctrl->val);
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		WRITE_ONCE(ec->period, ctrl->val);
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		WRITE_ONCE(ec->force_key, 1);
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP:
		WRITE_ONCE(ec->hevc_i, ctrl->val);
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP:
		WRITE_ONCE(ec->hevc_p, ctrl->val);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
		WRITE_ONCE(ec->qp_i, ctrl->val);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
		WRITE_ONCE(ec->qp_p, ctrl->val);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}
/* Before S_FMT, negotiate a level covering all supported sizes
 * when the peer offers a level below the supported range. Return the
 * selected value to V4L2 and emit the same level_idc in every SPS.
 */
static int try_level(struct v4l2_ctrl *ctrl)
{
	struct encoder_client *ec =
		container_of(ctrl->handler, struct encoder_client, controls);

	if (ctrl->val < V4L2_MPEG_VIDEO_H264_LEVEL_2_0)
		ctrl->val = ec->format_known && !ec->high_level ?
				    ec->mode->level :
				    V4L2_MPEG_VIDEO_H264_LEVEL_4_0;
	return 0;
}
static const struct v4l2_ctrl_ops level_ops = { .try_ctrl = try_level,
						.s_ctrl = configure };
static const struct v4l2_ctrl_ops control_ops = { .s_ctrl = configure };

static int init_controls(struct encoder_client *ec)
{
	v4l2_ctrl_handler_init(&ec->controls, hevc ? 15 : 11);
	fixed_control(ec, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT, 1, false);
	fixed_control(ec, V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, false);
	v4l2_ctrl_new_std(&ec->controls, &control_ops,
			  V4L2_CID_MPEG_VIDEO_GOP_SIZE, 1, 120, 1, 1);
	v4l2_ctrl_new_std(&ec->controls, &control_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	v4l2_ctrl_new_std(&ec->controls, &control_ops,
			  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&ec->controls, &control_ops,
			  V4L2_CID_MPEG_VIDEO_BITRATE, 64000, 64000000, 1000,
			  2000000);
	v4l2_ctrl_new_std(&ec->controls, &control_ops,
			  V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 12, 42, 1, 22);
	v4l2_ctrl_new_std(&ec->controls, &control_ops,
			  V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP, 12, 42, 1, 22);
	fixed_control(ec, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		      V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE, true);
	ec->level_control = v4l2_ctrl_new_std_menu(
		&ec->controls, &level_ops, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		V4L2_MPEG_VIDEO_H264_LEVEL_4_0,
		GENMASK(V4L2_MPEG_VIDEO_H264_LEVEL_4_0 - 1, 0) &
			~(BIT(V4L2_MPEG_VIDEO_H264_LEVEL_1_0) |
			  BIT(V4L2_MPEG_VIDEO_H264_LEVEL_2_0) |
			  BIT(V4L2_MPEG_VIDEO_H264_LEVEL_3_0) |
			  BIT(V4L2_MPEG_VIDEO_H264_LEVEL_3_1)),
		V4L2_MPEG_VIDEO_H264_LEVEL_2_0);
	if (hevc) {
		const int level = V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1;
		struct v4l2_ctrl *level_ctrl;
		int ret;

		v4l2_ctrl_new_std(&ec->controls, &control_ops,
				  V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP, 18, 28,
				  1, 18);
		v4l2_ctrl_new_std(&ec->controls, &control_ops,
				  V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP, 18, 28,
				  1, 18);
		fixed_control(ec, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			      V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN, true);
		/* Some clients enumerate the whole range without QUERYMENU.
		 * The headers always signal Main level 4.1.
		 */
		level_ctrl = v4l2_ctrl_new_std_menu(&ec->controls, NULL,
						   V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
						   level, 0, level);
		if (!level_ctrl)
			return ec->controls.error;
		ret = v4l2_ctrl_modify_range(level_ctrl, level, level, 0, level);
		if (ret)
			return ret;
		mutex_lock(ec->controls.lock);
		codec_controls(ec);
		mutex_unlock(ec->controls.lock);
	}
	return ec->controls.error;
}

static int __init register_encoder(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	int ret;

	if (!np || !of_device_is_compatible(np, "mediatek,mt6768-vcodec-enc") ||
	    !codec_board_allowed())
		return -EINVAL;
	picture_word = 0x0310b406;
	job_qp = 22;
	if (hevc)
		strscpy(node.name, "Rephone video trial", sizeof(node.name));
	select_geometry(&small_picture);
	codec_memops = vb2_dma_contig_memops;
	codec_memops.alloc = codec_alloc;
	ret = venc_clocks_init(&pdev->dev);
	if (ret)
		return ret;
	ret = codec_bind(pdev);
	if (ret)
		return ret;
	ret = v4l2_device_register(&engine->dev, &video);
	if (ret)
		return ret;
	scheduler = v4l2_m2m_init(&scheduling);
	if (IS_ERR(scheduler)) {
		ret = PTR_ERR(scheduler);
		goto unregister;
	}
	ret = register_pm_notifier(&sleep_notifier);
	if (!ret) {
		ret = video_register_device(&node, VFL_TYPE_VIDEO, -1);
		if (!ret)
			return 0;
		unregister_pm_notifier(&sleep_notifier);
	}
	v4l2_m2m_release(scheduler);
unregister:
	v4l2_device_unregister(&video);

	return ret;
}

static void unregister_encoder(struct platform_device *pdev)
{
	video_unregister_device(&node);
	unregister_pm_notifier(&sleep_notifier);
	v4l2_m2m_release(scheduler);
	v4l2_device_unregister(&video);
}

static const struct of_device_id codec_match[] = {
	{ .compatible = "mediatek,mt6768-vcodec-enc" },
	{}
};

static struct platform_driver codec_driver = {
	.driver = {
		.name = "rephone-venc",
		.of_match_table = codec_match,
		.suppress_bind_attrs = true,
	},
	.remove = unregister_encoder,
};
module_platform_driver_probe(codec_driver, register_encoder);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Temporary UART handset fixed-format V4L2 H.264 encoder trial");
