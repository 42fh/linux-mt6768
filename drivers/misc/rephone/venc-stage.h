/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6768 Rephone temporary I420 staging. Guards 16–18 encode synthetic IDRs.
 * Offset provenance and branch selection in codec-work.md.
 */
#include <crypto/sha2.h>
#include <linux/completion.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#ifndef REPHONE_M2M
#define LAP(...) do { } while (0)
#endif
#define REPORT(name) static unsigned int name; module_param(name, uint, 0400)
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

enum { IN, OUT, Y0, C0, A0, A1, A2, Y1, C1, M0, M1, M2, M3, RC_INFO, FR_INFO, RC_SPACE, SLOTS };

/*
 * H264_AllocWorkBuf b56ac..b5b6c, ordinary 16x32-aligned pictures.
 * The two modes have explicit per-slot limits and page counts.
 */
struct venc_geometry {
	u32 width, height, level, pages, slot[SLOTS];
};

static const struct venc_geometry small_picture = {
	320, 192, 20, 369, {
		92160, SZ_1M, 61440, 30720, 15360, 15360, 15360,
		61440, 30720, 2304, 2304, 2304, 2304, 2048, 2048, 32832,
	},
};
#ifdef REPHONE_M2M
static const struct venc_geometry vga_picture = {
	640, 480, 30, 692, {
		460800, SZ_1M, 307200, 153600, 76800, 76800, 76800,
		307200, 153600, 9600, 9600, 9600, 9600, 2048, 2048, 32832,
	},
};
#endif
static const struct venc_geometry *geometry = &small_picture;
static const u32 *sizes = small_picture.slot;
REPORT(grid_read);
REPORT(pitch_read);
REPORT(blocks_read);

/* Private diagnostic only. The ordinary UART handset RC object travels
 * through a temporary descriptor, never through the module or its logs.
 */
static int program_fd = -1;
module_param(program_fd, int, 0);
REPORT(program_loaded);
REPORT(program_intact);

#ifdef REPHONE_M2M
static u8 *job_input, *job_output;
static u8 job_program[32832];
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
		if (i == RC_SPACE) {
			initial_crc[i] = crc32_le(crc, job_program, remaining);
			continue;
		}
		memset(pattern, i == RC_INFO || i == FR_INFO ? 0 : 0xa5, sizeof(pattern));
		while (remaining) {
			u32 span = min_t(u32, remaining, sizeof(pattern));

			crc = crc32_le(crc, pattern, span);
			remaining -= span;
		}
		initial_crc[i] = crc;
	}
}
#endif

static bool program_matches(const u8 *data)
{
	static const u8 expected[SHA256_DIGEST_SIZE] = {
		0x09, 0x52, 0xc4, 0x3f, 0xad, 0x7c, 0x2c, 0xa3,
		0x0f, 0xf3, 0x75, 0x7f, 0x2d, 0xc2, 0x9b, 0x58,
		0x61, 0x25, 0x8f, 0x4c, 0xec, 0xdf, 0xe5, 0xe1,
		0x5f, 0x64, 0x51, 0x45, 0xa4, 0xdd, 0x63, 0x48,
	};
	u8 hash[SHA256_DIGEST_SIZE];

	sha256(data, sizes[RC_SPACE], hash);
	return !memcmp(hash, expected, sizeof(hash));
}

static int load_program(u8 *dest)
{
	struct file *file = fget(program_fd);
	loff_t pos = 0;
	ssize_t count = -EINVAL;

	if (!file)
		return -EBADF;
	if (S_ISREG(file_inode(file)->i_mode) && i_size_read(file_inode(file)) == sizes[RC_SPACE])
		count = kernel_read(file, dest, sizes[RC_SPACE], &pos);
	fput(file);
	if (count != sizes[RC_SPACE] || !program_matches(dest))
		return -EINVAL;
	program_loaded = 1;
	return 0;
}

static void __maybe_unused bars(u8 *p, bool reverse)
{
	static const u8 colors[][4] = {
		{ 81, 145, 41, 210 }, { 90, 54, 240, 16 }, { 240, 34, 110, 146 },
	};
	int plane, row, stripe;

	for (plane = 0; plane < 3; plane++) {
		int width = plane ? 40 : 80;

		for (row = 0; row < (plane ? 96 : 192); row++)
			for (stripe = 0; stripe < 4; stripe++) {
				memset(p, colors[plane][reverse ? 3 - stripe : stripe], width);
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

/*
 * One serialized encoder. An uncertain stop retains both the mapping
 * and IRQ registration, so the handler context must outlive the job.
 */
struct venc_irq_context {
	void __iomem *base;
	struct completion done;
};

static struct venc_irq_context venc_irq = {
	.done = COMPLETION_INITIALIZER(venc_irq.done),
};

static int check_mask(int irq);

static irqreturn_t idle_event(int irq, void *data)
{
	struct venc_irq_context *ctx = data;
	void __iomem *base = ctx->base;

	disable_irq_nosync(irq);
	irq_snapshot = readl(base + 0x5c);
	interrupts++;
	complete(&ctx->done);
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
	if (!irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked) && !masked)
		line_open = 1;
	wait_expired = !wait_for_completion_timeout(&venc_irq.done, msecs_to_jiffies(500));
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
static int output_fd = -1;
module_param(output_fd, int, 0);

static irqreturn_t frame_event(int irq, void *data)
{
	struct venc_irq_context *ctx = data;
	void __iomem *base = ctx->base;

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
	complete(&ctx->done);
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
	if (!irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked) && !masked &&
	    !irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &pending) && !pending &&
	    !READ_ONCE(interrupts) && !readl(base + 0x5c) && !readl(base + 0x98)) {
		line_open = 1;
		WRITE_ONCE(launched, 1);
		writel(4, base + 0x58);
#ifdef REPHONE_M2M
		wait_expired = !wait_frame_irq(&venc_irq.done);
#else
		wait_expired = !wait_for_completion_timeout(&venc_irq.done, msecs_to_jiffies(500));
#endif
	}
	disable_irq(irq);
	wait_us = ktime_us_delta(ktime_get(), start);
	post_status = readl(base + 0x5c);
	post_bytes = readl(base + 0x98);
	if (check_mask(irq) || !launched)
		return -EIO;
#ifdef REPHONE_M2M
	/* disable_irq() synchronized with the handler. Only consume a
	 * completion it actually delivered. Pending or mixed status fails.
	 */
	if (wait_expired && try_wait_for_completion(&venc_irq.done)) {
		final_irqs++;
		wait_expired = 0;
	}
	if (wait_expired && !interrupts && !acked && !post_status)
		return -ETIMEDOUT;
#endif
	if (wait_expired || interrupts != 1 ||
	    !acked || irq_snapshot != 4 || post_status || !produced ||
	    produced > sizes[OUT] || post_bytes != produced)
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

static int inspect_slots(bool first, u8 *cpu, const u32 *addr, u32 dma, u32 size, const u32 *crc)
{
	struct file *file;
	loff_t pos = first ? 0 : first_bytes;
	u32 end = 0, bytes = first ? first_bytes : produced;
	u32 changes = 0, after = 0, checksum;
	u8 *out = cpu + (addr[OUT] - dma);
	int i;

	for (i = 0; i <= SLOTS; i++) {
		u32 off = i == SLOTS ? size : addr[i] - dma;

		guard_checks++;
		if (memchr_inv(cpu + end, 0xa5, off - end))
			guard_errors |= BIT(i);
		if (i == SLOTS)
			break;
		checksum = crc32_le(~0U, cpu + off, sizes[i]);
		if (i == IN)
			after = checksum ^ ~0U;
		if (crc[i] != checksum)
			changes |= BIT(i);
		end = off + sizes[i];
	}
	if (first) {
		first_changes = changes;
		first_input = after;
	} else {
		slot_changes = changes;
		input_after = after;
	}
	if (guard_errors || after != (first ? 61476448 : input_crc) || !program_intact)
		return -EIO;
	if (!launched)
		return changes ? -EIO : 0;
	/* Aborted work may touch a subset of the usual output slots.
	 * Never export partial data or report it as a completed picture.
	 */
	if (guarded == 21)
		return changes & ~(BIT(OUT) | BIT(Y0) | BIT(C0)) ? -EIO : 0;
	if (changes != (BIT(OUT) | BIT(Y0) | BIT(C0)) || !bytes || bytes > sizes[OUT])
		return -EIO;
	checksum = crc32_le(~0U, out, bytes) ^ ~0U;
	if (first)
		first_crc = checksum;
	else
		output_crc = checksum;
#ifdef REPHONE_M2M
	if (job_output) {
		memcpy(job_output, out, bytes);
		exported = bytes;
		return 0;
	}
#endif
	file = fget(output_fd);
	if (!file)
		return -EBADF;
	if (S_ISREG(file_inode(file)->i_mode) && i_size_read(file_inode(file)) == pos &&
	    kernel_write(file, out, bytes, &pos) == bytes)
		exported += bytes;
	fput(file);
	return exported == bytes + (first ? 0 : first_bytes) ? 0 : -EIO;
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
static int observe_pause(void __iomem *base, void __iomem *regs, int irq, bool running)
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
	pending = irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &state) ? 2 : state;
	quiet_window(regs);
	usleep_range(1000, 1200);
	post_status = readl(base + 0x5c);
	post_bytes = readl(base + 0x98);
	larb_end = busy(regs);
	usleep_range(10000, 11000);
	pause_late = readl(base + 0x5c);
	bytes_late = readl(base + 0x98);
	pause_post = readl(base + 0xac);
	masked_late = irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &state) ? 2 : state;
	quiet_window(regs);
	if (guarded < 20 || !(active_ports & 0x79f) || (active_ports & 0x60) ||
	    pre_status || pause_status != BIT(4) || post_status != BIT(4) ||
	    pause_late != BIT(4) || pending != 1 || masked_late != 1 || interrupts ||
	    produced != post_bytes || produced != bytes_late || produced > sizes[OUT] ||
	    timeout_phase || larb_end || busy(regs) || readl(base + 0x5c) != BIT(4))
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
	if (guarded != 21 || reset_status || break_status || break_count || break_late ||
	    break_traffic || !break_mask || break_ec != 1 || traffic || timeout_phase ||
	    interrupts || larb_stop || readl(base + 0x98) || readl(base + 0xac))
		return -EIO;
	/* +ec stays set across the pause reset on UART handset. Confirm the
	 * explicit clear before joining the normal restore and isolation.
	 */
	ec_late = readl(base + 0xec);
	writel(0, base + 0xec);
	ec_clear = readl(base + 0xec);
	return ec_late != 1 || ec_clear || quiet_window(regs) ||
	       readl(base + 0x5c) || readl(base + 0x98) ? -EIO : 0;
}

static bool input_crc_matches(void)
{
#ifdef REPHONE_M2M
	return input_crc == job_crc;
#else
	return input_crc == (guarded == 17 || first_bytes ? 2449162148U : 61476448);
#endif
}

static int ec_wait(void __iomem *base, void __iomem *regs, int irq)
{
	u32 active = guarded == 12 || guarded >= 14;
	unsigned int i;
	int ret;

	ec_initial = readl(base + 0xec);
	if (ec_initial || traffic || address_checks != 3 || mode_word != 0x1200bf60 ||
	    frame_word != 0x0310b406 || readl(base + 0x5c) || readl(base + 0x98))
		return -EBUSY;
	if (active)
		writel(1, base + 0xec);
	ec_read = readl(base + 0xec);
	for (i = 0; i < 1000; i++) {
		traffic |= busy(regs);
		ec_sweeps++;
		if (traffic || readl(base + 0x5c) || readl(base + 0x98))
			return -EBUSY;
		udelay(2);
	}
	if (guarded >= 15 &&
	    (ec_read != 1 || !program_loaded || !input_crc_matches() ||
	     mapped != (guarded == 18 ? 738 : geometry->pages) ||
	     writes != 8 || extra_writes != 9 || local_read != 0x1f))
		return -EIO;
#ifndef REPHONE_M2M
	if (guarded >= 19)
		return observe_pause(base, regs, irq, false);
#endif
	ret = guarded >= 16 ? single_frame(base, irq) : idle_wait(base, irq);
#ifdef REPHONE_M2M
	if (ret == -ETIMEDOUT) {
		guarded = 21;
		return observe_pause(base, regs, irq, true);
	}
#endif
	if (ret ||
	    quiet_window(regs) || traffic || readl(base + 0x5c) || readl(base + 0x98) != produced)
		return -EIO;
	ec_late = readl(base + 0xec);
	if (active)
		writel(0, base + 0xec);
	ec_clear = readl(base + 0xec);
	if (ec_clear || ec_read != active || ec_late != active)
		mismatch |= BIT(29);
	return ec_clear ? -EIO : 0;
}

static int stage(void __iomem *base, const u32 *addr, void __iomem *regs, int irq)
{
	/* Baseline sequence, then ordinary first picture counters. No hooks. */
	const struct { u32 off, value, *readback; } extra[] = {
		{ 0x30, (guarded == 8 ? 21 : geometry->level) << 22, &seq30 },
		{ 0x12c, 0x200, &seq12c },
		{ 0x16c, 0, &frame16c },
		{ 0x14, 0, &frame14 }, { 0x18, 0, &frame18 }, { 0x1c, 0, &frame1c },
		{ 0x20, 0xff, &frame20 }, { 0x124, 0, &frame124 }, { 0x128, 0, &frame128 },
	};
	u32 saved[ARRAY_SIZE(extra)];
	bool write_seq = guarded >= 3 && guarded != 6;
	/* EncInfo before hooks, ordinary QP limits and fixed QP 22 or 24. */
	static const u32 offsets[] = { 4, 8, 12, 0x48, 0x4c, 0x50, 0x1078, 0x54 };
	const u32 values[] = {
		guarded == 5 ? 0x6007801e : 0x5807801e,
		guarded == 5 ? 0x626e63ae : 0x626e5bae,
		0x104f8000, 0x403e8, 0x1e0503, 0x3003300, 6, 0x808,
	};
	u32 *reads[] = { &info4, &info8, &infoc, &seq48, &seq4c, &seq50, &seq1078, &seq54 };
	u32 initial[ARRAY_SIZE(offsets)];
	/* I420, pitch equals width. H264_SeqLvlMMRSetting bc5fa..bc6c0. */
	u32 cols = geometry->width / 16, rows = geometry->height / 16;
	u32 luma = geometry->width * geometry->height;
	/* Even parity, regular reference selection. All offsets are bytes. */
	const struct { u32 off, value; } fields[] = {
		{ 0x24, rows << 16 | cols }, { 0x28, 3U << 29 | cols << 20 | cols << 11 },
		{ 0x2c, cols * rows },
		{ 0x68, sizes[OUT] >> 7 }, { 0x64, addr[OUT] >> 4 },
		{ 0x6c, addr[IN] >> 4 }, { 0x70, (addr[IN] + luma) >> 4 },
		{ 0x94, (addr[IN] + luma + luma / 4) >> 4 },
		{ 0x74, addr[Y1] >> 4 }, { 0x78, addr[C1] >> 4 },
		{ 0x7c, addr[Y0] >> 4 }, { 0x80, addr[C0] >> 4 },
		{ 0x84, addr[M0] >> 4 }, { 0x88, addr[M1] >> 4 },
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
					writel(extra[0].value, base + extra[0].off);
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
		writel(0x0310b406, base + 0x10);
		if (guarded >= 7)
			for (i = 2; i < ARRAY_SIZE(extra); i++) {
				writel(extra[i].value, base + extra[i].off);
				extra_writes++;
			}
		writel(addr[RC_SPACE] >> 4, base + 0x8c);
		writel(addr[RC_INFO] >> 4, base + 0x90);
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
		if (readl(base + 0x8c) == addr[RC_SPACE] >> 4)
			address_checks |= BIT(0);
		if (readl(base + 0x90) == addr[RC_INFO] >> 4)
			address_checks |= BIT(1);
		frame_word = readl(base + 0x10);
		mode_word = readl(base);
		if (control == 10) {
			if (quiet_window(regs))
				return -ETIMEDOUT;
			if (guarded >= 2)
				for (i = 0; i < ARRAY_SIZE(offsets); i++) {
					u32 expected = writes ? values[i] : initial[i];

					/* Check the low half separately. */
					if (guarded >= 4 && i == 1)
						expected &= 0xffff;
					*reads[i] = readl(base + offsets[i]);
					if (*reads[i] != expected)
						mismatch |= BIT(17 + i);
				}
			if (guarded >= 6)
				for (i = 0; i < ARRAY_SIZE(extra); i++) {
					u32 expected = extra_writes ? extra[i].value : saved[i];

					*extra[i].readback = readl(base + extra[i].off);
					if (*extra[i].readback != expected)
						extra_mismatch |= BIT(i);
				}
			if (guarded >= 9) {
				if (mismatch || extra_mismatch || local_default != 0x19f ||
				    local_read != (guarded >= 10 ? 0x1f : 0x19f) ||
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
			if ((preserved | cleared) != 0xffff || frame_post != frame_word)
				mismatch |= BIT(16);
		} else {
			writel(0x20, base);
		}
		mode_post = readl(base);
		if (address_checks != 3 || mode_word != 0x1200bf60 ||
		    mode_low != mode_default || mode_post != mode_default ||
		    frame_word != 0x0310b406)
			mismatch |= BIT(14);
		writel(mode_default, base);
		writel(0, base + 0x90);
		writel(0, base + 0x8c);
		writel(frame_default, base + 0x10);
		if (readl(base) != mode_default || readl(base + 0x10) != frame_default ||
		    readl(base + 0x8c) || readl(base + 0x90))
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
	return mismatch || restored || extra_mismatch || extra_restored || status ? -EIO : 0;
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
	       larb_stop || larb_end ? -EIO : 0;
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
		writel(0x0310b406, base + 0x10);
		writel(0x0200bf60, base);
		frame_word = readl(base + 0x10);
		mode_word = readl(base);
	} else if (control >= 4) {
		writel(0x3f, base + 0xa4);
	}
	local_read = readl(base + 0xa4);
	pre_status = readl(base + 0x5c);
	if (control >= 6 && (local_low != BIT(4) || frame_word != 0x0310b406 ||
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
		  2 : asserted;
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
		if (mode_clean != mode_default || frame_clean != frame_default ||
		    local_clean != local_default)
			restored = 1;
		if (mode_post != mode_default || frame_post != frame_word ||
		    local_post != local_read)
			mismatch = 1;
	}
	larb_end = busy(regs);
	ret = !mismatch && !restored && !pre_status &&
	      (control >= 6 || local_default == local_post) &&
	      pending <= 1 && pause_status == (pause ? BIT(4) : 0) &&
	      !(reset_status & ~pause_status) && !status && !pause_post &&
	      !larb_stop && !larb_end ? 0 : -EIO;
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
static const bool encoder = true;
#include "codec-isolation.h"

static int guarded_stage(void __iomem *base, const u32 *addr, struct platform_device *larb, int irq)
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
	if (!ret)
		ret = stage(base, addr, regs, irq);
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
	    count_reset || count_final || traffic || windows != 6 || samples != 1048 ||
	    preserved != 0xfffa || cleared != 5 || capacity != 8192 ||
	    reset_delta != 7 || extra_reset != 0x41 || local_clean != 0x19f ||
	    next_crc != 2449162148U || power_sample(&between_power) || between_power != 0x3000d)
		return -EIO;
	first_bytes = produced;
	first_status = irq_snapshot;
	first_wait_us = wait_us;
	first_interrupts = interrupts;
	input_crc = next_crc;
	reinit_completion(&venc_irq.done);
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
	if (!larb->dev.driver || strcmp(larb->dev.driver->name, "mtk-smi-larb") ||
	    (isolate ? (supplier_users || !pm_runtime_suspended(&larb->dev)) :
		       (supplier_users != 1 || !pm_runtime_active(&larb->dev))))
		goto out;
	if (isolate && (power_sample(&power_initial) || power_initial != 0xc1112))
		goto out;
	ret = pm_runtime_resume_and_get(&larb->dev);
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
				ret = guarded_stage(base, addr + SLOTS, larb, irq);
			else
				wait_failure = 1;
		}
		if (guarded == 21 && launched && (ret || interrupts || traffic ||
		    count_reset || count_final || readl(base + 0xec) || check_mask(irq)))
			wait_failure = 1;
		if (timeout_phase || wait_failure || restored || extra_restored || status) {
			retained = 1;
			__module_get(THIS_MODULE);
			return ret;
		}
	} else if (!ret) {
		ret = control >= 2 && control != 10 ? idle_stop(base, larb, irq) :
			stage(base, addr, NULL, irq);
	}
	LAP(stage);
	put = pm_runtime_put_sync_suspend(&larb->dev);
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

static int stage_probe(struct platform_device *pdev)
{
	static const u32 ids[] = { 0x80, 0x81, 0x82, 0x83, 0x84, 0x87, 0x88, 0x89, 0x8a };
	struct device *dev = &pdev->dev;
	struct iommu_fwspec *spec = dev_iommu_fwspec_get(dev);
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct irq_data *irqdata;
	irq_handler_t handler;
	void __iomem *base;
	const char *serial;
	dma_addr_t dma = 0;
	u8 *cpu;
	u32 addr[2 * SLOTS], crc[2 * SLOTS], size = PAGE_SIZE, stride;
#ifndef REPHONE_M2M
	u32 before;
#endif
	int n, frames = guarded == 18 ? 2 : 1;
	int i, irq, ret = -EIO;

	if (venc_irq.base)
		return -EBUSY;
	if (!of_machine_is_compatible("gigaset,rephone") ||
	    of_property_read_string(of_root, "serial-number", &serial) ||
	    strcmp(serial, "REPHONE_UART") || !res || res->start != 0x17020000 ||
	    resource_size(res) != SZ_64K || !dom || dom->type != IOMMU_DOMAIN_DMA ||
	    !spec || spec->num_ids != ARRAY_SIZE(ids) || PAGE_SIZE != SZ_4K ||
	    !dev->coherent_dma_mask || dev->coherent_dma_mask > DMA_BIT_MASK(32))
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
	base = devm_platform_ioremap_resource(pdev, 0);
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
	cpu = dma_alloc_coherent(dev, size, &dma, GFP_KERNEL);
	if (!cpu)
		return -ENOMEM;
	if (!IS_ALIGNED(dma, PAGE_SIZE) || dma > DMA_BIT_MASK(32) - (size - 1))
		goto release;
	for (i = 0; i < size; i += PAGE_SIZE) {
		phys_addr_t phys = iommu_iova_to_phys(dom, dma + i);

		if (!phys || !IS_ALIGNED(phys, PAGE_SIZE) ||
		    iommu_iova_to_phys(dom, dma + i + PAGE_SIZE - 1) != phys + PAGE_SIZE - 1)
			goto release;
		mapped++;
	}
	LAP(allocate);
	memset(cpu, 0xa5, size);
	for (n = 0; n < frames; n++) {
		u8 *buf = cpu + n * stride;

#ifdef REPHONE_M2M
		memcpy(buf + addr[IN], job_input, sizes[IN]);
#else
		bars(buf + addr[IN], guarded == 17 || n);
#endif
		memset(buf + addr[RC_INFO], 0, sizes[RC_INFO]);
		memset(buf + addr[FR_INFO], 0, sizes[FR_INFO]);
		memset(buf + addr[RC_SPACE], 0, sizes[RC_SPACE]);
		if (guarded >= 13) {
#ifdef REPHONE_M2M
			memcpy(buf + addr[RC_SPACE], job_program, sizeof(job_program));
			program_loaded = program_matches(buf + addr[RC_SPACE]);
			ret = program_loaded ? 0 : -EINVAL;
#else
			ret = load_program(buf + addr[RC_SPACE]);
#endif
			if (ret)
				goto release;
		}
		LAP(fill);
#ifdef REPHONE_M2M
		memcpy(crc, initial_crc, sizeof(initial_crc));
		crc[IN] = crc32_le(~0U, buf + addr[IN], sizes[IN]);
#else
		for (i = 0; i < SLOTS; i++) {
			if (guarded >= 15)
				crc[n * SLOTS + i] = crc32_le(~0U, buf + addr[i], sizes[i]);
			if (n)
				addr[SLOTS + i] = stride + addr[i];
		}
#endif
	}
#ifdef REPHONE_M2M
	input_crc = crc[IN] ^ ~0U;
#else
	input_crc = crc32_le(~0U, cpu + addr[IN], sizes[IN]) ^ ~0U;
	if (frames == 2)
		next_crc = crc[SLOTS + IN] ^ ~0U;
	before = crc32_le(~0U, cpu, size);
#endif
	for (i = 0; i < frames * SLOTS; i++)
		addr[i] += dma;
masked:
	LAP(hash_before);
	handler = guarded >= 16 ? frame_event : guarded >= 9 ? idle_event : unexpected;
	venc_irq.base = base;
	ret = request_irq(irq, handler, IRQF_NO_AUTOEN, "rephone-venc-stage",
			  &venc_irq);
	if (!ret) {
		/* Require hardware masking before the power reference is dropped.
		 * free_irq clears this per-line setting on the last handler.
		 */
		if (guarded >= 9)
			irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
		ret = check_mask(irq);
		if (!ret) {
			LAP(request);
			ret = with_power(base, addr, irq, dom, dma, size);
			if (retained) {
				failure = EIO;
				return 0;
			}
			if (check_mask(irq))
				ret = -EIO;
		}
		LAP(suspend);
		free_irq(irq, &venc_irq);
		if (interrupts != (guarded >= 16 && guarded <= 18))
			ret = -EIO;
	}
	venc_irq.base = NULL;
	if (control >= 2 && control != 10)
		goto report;
	if (guarded >= 13) {
		program_intact = program_matches(cpu + (addr[RC_SPACE] - dma));
		if (frames == 2)
			program_intact &= program_matches(cpu + (addr[SLOTS + RC_SPACE] - dma));
		if (!program_intact)
			ret = -EIO;
	}
	LAP(free_irq);
#ifndef REPHONE_M2M
	changed = before != crc32_le(~0U, cpu, size);
#endif
	for (n = 0; !ret && guarded >= 15 && n < frames; n++)
		ret = inspect_slots(n + 1 < frames, cpu + n * stride, addr + n * SLOTS,
				    dma + n * stride, stride, crc + n * SLOTS);
#ifdef REPHONE_M2M
	/* Every byte is covered by a slot CRC or a gap sentinel check. */
	changed = slot_changes || guard_errors;
#endif
release:
	LAP(inspect);
	dma_free_coherent(dev, size, cpu, dma);
	for (i = 0; i < size; i += PAGE_SIZE)
		if (!iommu_iova_to_phys(dom, dma + i))
			unmapped++;
report:
	LAP(unmap);
	failure = -ret;
	aborted = !ret && guarded == 21 && launched && isolated && mapped == unmapped;
	completed = !ret && guarded != 21 && changed == (guarded >= 16) && mapped == unmapped;
	/* Keep readback evidence available until the runner removes us. */
	return 0;
}

#ifndef REPHONE_M2M
static const struct of_device_id match[] = {
	{ .compatible = "mediatek,mt6768-vcodec-enc" }, {}
};
static struct platform_driver stage_driver = {
	.driver = { .name = "rephone-venc-stage", .of_match_table = match },
};
static int __init test_init(void)
{
	if (guarded > 21 || ((guarded >= 16 && guarded <= 18) != (output_fd >= 0)) ||
	    (guarded && !isolate) || ((guarded >= 13) != (program_fd >= 0)))
		return -EINVAL;
	if (!isolate)
		return platform_driver_probe(&stage_driver, stage_probe);
	if (control != 10)
		return -EINVAL;
	return isolated_probe(stage_probe);
}
module_init(test_init);

static void __exit test_exit(void)
{
	if (!isolate)
		platform_driver_unregister(&stage_driver);
}
module_exit(test_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Temporary Rephone VENC I420 staging and single or paired IDRs");
#endif
