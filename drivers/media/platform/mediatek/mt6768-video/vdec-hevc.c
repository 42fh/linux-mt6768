// SPDX-License-Identifier: GPL-2.0-only
/* MT6768 Main 8-bit single-slice pictures. Adapted from the Rephone
 * HEVC diagnostic job47 and rotating short-term list trials.
 */
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

#include "vdec-hevc-hw.h"

#define MISC 0x5000
#define HEVC 0x8000

static const u16 reset_regs[] = {
	0x1208, 0x120c, 0x1224, 0x1228, 0x1260, 0x1264, 0x122c, 0x1850,
	0x1854, 0x1560, 0x155c, 0x1980, 0x320c, 0x1a20, 0x1a24, 0x503c,
	0x5040, 0x5054, 0x5058, 0xb4, 0xb8, 0x828, 0xb0, 0x110,
};

static const u16 picture_regs[] = {
	0x320c, 0x1224, 0x1228, 0x1208, 0x120c, 0x122c, 0x1260, 0x1264,
};

struct hevc_reg {
	u32 offset, old, value;
};

/* Serialized under engine_lock. No client pointers survive quarantine. */
static struct {
	struct hevc_layout mem;
	struct hevc_lists lists;
	struct hevc_reg list[130];
	u32 defaults[ARRAY_SIZE(reset_regs)];
	u32 old[ARRAY_SIZE(picture_regs)];
	u32 crc[3], width, height, count, offset, nal, qp, across;
	u32 misc, lcu, mask, errors;
	bool issued, drained, staged, listed;
} job;

static bool busy(void)
{
	unsigned int i;

	if (readl(vdec.larb))
		return true;
	for (i = 0; i < 9; i++)
		if (readl(vdec.larb + 0x280 + i * 4))
			return true;
	return false;
}

static bool pending(void)
{
	bool state;

	return irq_get_irqchip_state(vdec.irq, IRQCHIP_STATE_PENDING, &state) || state;
}

static bool status(void __iomem *b)
{
	return readl(b + MISC + 0xa4) || (readl(b + 0x8278) & BIT(31));
}

static void snapshot(void __iomem *b)
{
	job.misc = readl(b + MISC + 0xa4);
	job.lcu = readl(b + 0x812c);
	job.mask = readl(b + 0x80e0);
	job.errors = (readl(b + 0x80e8) | readl(b + 0x80e4)) & job.mask;
}

static int command(void __iomem *b)
{
	u32 value, gate;
	int i, quiet = 0;

	if (busy() || pending() || status(b) || vdec.irqs)
		return -EIO;
	enable_irq(vdec.irq);
	if (READ_ONCE(vdec.irqs) || status(b)) {
		disable_irq(vdec.irq);
		return -EIO;
	}
	dma_wmb();
	writel(1, b + 0x8090);
	if (!wait_for_completion_timeout(&vdec.done, msecs_to_jiffies(100))) {
		disable_irq(vdec.irq);
		return -ETIMEDOUT;
	}
	synchronize_irq(vdec.irq);
	if (vdec.irqs != 1 || job.misc != BIT(16) ||
	    regmap_read(vdec.clocks, 0, &gate) || gate != 1)
		return -EIO;
	value = readl(b + MISC + 0xa4);
	writel(value | 0x11, b + MISC + 0xa4);
	writel(readl(b + MISC + 0xa4) & ~0x10U, b + MISC + 0xa4);
	if ((readl(b + MISC + 0xa4) & BIT(16)) || pending())
		return -EIO;
	for (i = 0; i < 2000 && quiet < 8; i++) {
		quiet = busy() ? 0 : quiet + 1;
		udelay(2);
	}
	if (quiet != 8 || !pm_runtime_active(&vdec.pdev->dev) ||
	    !atomic_read(&vdec.pdev->dev.power.usage_count) || vdec.gate != 0x111 ||
	    regmap_read(vdec.clocks, 0, &gate) || gate != 1)
		return -EBUSY;
	for (i = 0; i < 32; i++) {
		if (busy())
			return -EBUSY;
		udelay(2);
	}
	if (regmap_write(vdec.clocks, 0, BIT(8) | BIT(4)) ||
	    regmap_read(vdec.clocks, 0, &gate) || gate != vdec.gate)
		return -EIO;
	return 0;
}

static void list_word(void __iomem *b, unsigned int i, u32 offset, u32 value)
{
	job.list[i] = (struct hevc_reg){ offset, readl(b + offset), value };
}

static int stage_lists(void __iomem *b, u32 base)
{
	const struct hevc_layout *m = &job.mem;
	int i;

	list_word(b, 0, 0x3320, job.nal == 1);
	list_word(b, 1, 0x3324, 0);
	for (i = 0; i < 32; i++) {
		u32 k = job.lists.slot[i], bank = i / 16 * 128 + i % 16 * 4;
		u32 y = base + m->reference[k];

		list_word(b, 2 + i, 0x3338 + i * 4,
			  ((k + 1) << 8) | (u8)job.lists.delta[i]);
		list_word(b, 34 + i * 3, 0x3000 + i * 4,
			  (base + m->motion + (k + 1) * m->mv_pitch) >> 4);
		list_word(b, 35 + i * 3, 0x145c + bank, y);
		list_word(b, 36 + i * 3, 0x1be0 + bank, y + m->luma);
	}
	job.listed = true;
	for (i = 0; i < ARRAY_SIZE(job.list); i++)
		writel(job.list[i].value, b + job.list[i].offset);
	return readl(b + 0x3320) ? -EIO : 0;
}

static int program(void __iomem *b, u32 base)
{
	const struct hevc_layout *m = &job.mem;
	u32 x = m->columns, y = m->rows, dest = base + m->surface;
	u32 values[] = { (base + m->motion) >> 4, dest >> 9,
			 (dest + m->luma) >> 8, job.width, job.height,
			 x * 4, x * 4 - 1, y * 4 - 1 };
	u32 type = !job.count ? 0xa0000000 : job.nal << 28;
	u32 flags = !job.count ? 0x080000ff : job.nal ? 0x080020f0 : 0x08002000;
	u64 end = BIT_ULL(x - 1);
	int i;

	if (busy() || status(b) || pending() || vdec.irqs)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(picture_regs); i++)
		job.old[i] = readl(b + picture_regs[i]);
	job.staged = true;
	writel(0, b + 0x1a60);
	if (job.count) {
		if (stage_lists(b, base))
			return -EIO;
	} else {
		writel(0, b + 0x3320);
	}
	writel(values[0], b + 0x320c);
	writel(readl(b + 0x1b5c) | 1, b + 0x1b5c);
	writel(readl(b + 0x1af8) | BIT(8), b + 0x1af8);
	writel(job.width, b + 0x1208);
	writel(job.height, b + 0x120c);
	writel(x * 4, b + 0x1980);
	writel(1, b + 0x1220);
	writel(values[1], b + 0x1224);
	writel(values[2], b + 0x1228);
	writel(x * 4, b + 0x122c);
	writel(3, b + 0x1238);
	writel(1, b + 0x1250);
	writel(x * 4 - 1, b + 0x1260);
	writel(y * 4 - 1, b + 0x1264);
	writel(0, b + 0x4630);
	writel(type | (fls(x * y - 1) << 20), b + 0x80bc);
	writel((job.qp << 8) | 0x60, b + 0x80c0);
	writel(flags | (job.across << 29), b + 0x80c4);
	writel(job.count << 8, b + 0x80c8);
	writel(job.count ? 1 + 17 * (job.count - 1) : 0, b + 0x80cc);
	writel(0xffff0015 | (job.nal << 8), b + 0x80f4);
	writel(((y - 1) << 16) | (x - 1), b + 0x868);
	writel((job.height << 16) | job.width, b + 0x870);
	writel((y << 16) | x, b + 0x894);
	writel(0, b + 0x900);
	writel(0x7721, b + 0x80a0);
	writel(0x11108, b + 0x80a4);
	writel(0x575263, b + 0x80a8);
	writel(0x2000001, b + 0x80ac);
	writel(0x1a51, b + 0x80b0);
	writel(0x1000000, b + 0x80b4);
	writel(1, b + 0x80b8);
	for (i = 0; i < 16; i++)
		writel(!i ? lower_32_bits(end) : i == 1 ? upper_32_bits(end) : 0,
		       b + 0x8140 + i * 4);
	writel(0, b + 0x81c0);
	for (i = 0; i < 16; i++)
		writel(i ? 0 : BIT(y - 1), b + 0x8180 + i * 4);
	writel(0, b + 0x81d0);
	for (i = 0; i < ARRAY_SIZE(picture_regs); i++)
		if (readl(b + picture_regs[i]) != values[i])
			return -EIO;
	/* The low-delay flag reads as zero even for a P picture. */
	if (job.listed)
		for (i = 0; i < ARRAY_SIZE(job.list); i++)
			if (readl(b + job.list[i].offset) != (i ? job.list[i].value : 0))
				return -EIO;
	return 0;
}

static bool lists_restored(void __iomem *b)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(job.list); i++)
		if (readl(b + job.list[i].offset) != job.list[i].old)
			return false;
	return true;
}

static int drain(void __iomem *b, bool completed)
{
	u32 value;
	int i;

	writel(1, b + MISC + 0x100);
	if (readl_poll_timeout(b + MISC + 0x104, value, (value & 0x11) == 0x11, 5, 20000))
		return -ETIMEDOUT;
	if (value != 0x11 || busy())
		return -EBUSY;
	if (job.listed) {
		for (i = 0; i < ARRAY_SIZE(job.list); i++)
			writel(job.list[i].old, b + job.list[i].offset);
		if (!lists_restored(b))
			return -EIO;
	}
	writel(1, b + 0x108);
	writel(0, b + 0x108);
	if (readl(b + MISC + 0xa4) != completed || readl(b + MISC + 0x104) ||
	    readl(b + 0xe8) != 0x411 || (readl(b + 0x8278) & BIT(31)) || busy())
		return -EIO;
	if (job.listed) {
		bool ok;
		u32 old = readl(b + 0x8084);

		writel(1, b + 0x8084);
		ok = lists_restored(b);
		usleep_range(25, 50);
		ok &= lists_restored(b);
		writel(old, b + 0x8084);
		if (!ok || readl(b + 0x8084) != old)
			return -EIO;
	}
	if (job.staged) {
		for (i = 0; i < ARRAY_SIZE(picture_regs); i++) {
			if (readl(b + picture_regs[i]) != job.old[i])
				writel(job.old[i], b + picture_regs[i]);
			if (readl(b + picture_regs[i]) != job.old[i])
				return -EIO;
		}
	}
	writel(job.defaults[21], b + 0x828);
	for (i = 0; i < ARRAY_SIZE(reset_regs); i++)
		if (readl(b + reset_regs[i]) != job.defaults[i])
			return -EIO;
	if (readl(b + MISC + 0xa4) != completed || readl(b + MISC + 0x104) ||
	    readl(b + 0xe8) != 0x411 || (readl(b + 0x8278) & BIT(31)) ||
	    busy() || pending())
		return -EIO;
	job.drained = true;
	return 0;
}

static int run(struct vdec_ctx *ctx)
{
	void __iomem *b = vdec.base;
	u32 base = ctx->pool.dma, start = base + job.mem.input;
	u32 end = start + SZ_128K, value, shift;
	int i, ret;

	if (busy() || readl(b + MISC + 0xa4) || (readl(b + 0x2278) & BIT(31)) ||
	    (readl(b + 0xe8) & 1) || readl(b + MISC + 0x100) ||
	    readl(b + MISC + 0x104) || readl(b + 0x108))
		return -EBUSY;
	if ((readl(b + 0xf4) & BIT(15)) &&
	    readl_poll_timeout(b + 0xf4, value, value & 1, 2, 20000))
		return -ETIMEDOUT;
	writel(0x101, b + 0x108);
	writel(0, b + MISC + 0xf4);
	writel(0x101, b + 0x108);
	writel(0xfeff, b + MISC + 0xc8);
	writel(0x77e30180, b + MISC + 0xcc);
	writel(0xfffdfa60, b + MISC + 0x178);
	writel(2, b + MISC + 0x84);
	writel(0, b + 0x108);
	writel(1, b + MISC + 0xec);
	writel(0x100, b + MISC + 4);
	writel(1, b + HEVC + 0x84);
	for (i = 0; i < ARRAY_SIZE(reset_regs); i++)
		job.defaults[i] = readl(b + reset_regs[i]);
	writel(BIT(28), b + 0xec);
	writel(start >> 6, b + 0xb4);
	writel(end >> 6, b + 0xb8);
	if ((readl(b + 0xf4) & BIT(15)) &&
	    readl_poll_timeout(b + 0xf4, value, value & 1, 2, 20000))
		return -ETIMEDOUT;
	writel(start, b + 0xb0);
	writel(end, b + 0x110);
	writel(0x100, b + 0x108);
	writel(0, b + 0x108);
	if (readl(b + 0xb4) != start >> 6 || readl(b + 0xb8) != end >> 6 ||
	    readl(b + 0xb0) != start || readl(b + 0x110) != end ||
	    readl(b + 0xe8) != 0x411 || status(b))
		return -EIO;
	job.issued = true;
	writel(BIT(20), b + 0x8c);
	if (readl_poll_timeout(b + 0xe8, value, (value & 1) && value != 0x411, 2, 20000))
		return -ETIMEDOUT;
	writel(BIT(23), b + 0x8c);
	if (readl(b + HEVC) != get_unaligned_be32(ctx->packet))
		goto abort;
	for (shift = job.offset; shift >= 4; shift -= 4)
		readl(b + HEVC + 128);
	if (shift)
		readl(b + HEVC + shift * 32);
	if (readl(b + HEVC) != get_unaligned_be32(ctx->packet + job.offset))
		goto abort;
	if (program(b, base) ||
	    readl(b + HEVC) != get_unaligned_be32(ctx->packet + job.offset))
		goto abort;
	ret = command(b);
	if (ret)
		return ret;
	return drain(b, true);
abort:
	drain(b, false);
	return -EIO;
}

static bool issued(void)
{
	return job.issued;
}

static bool drained(void)
{
	return job.drained;
}

static u32 reference_crc(u8 *cpu, int slot)
{
	const struct hevc_layout *m = &job.mem;
	u32 crc = crc32_le(~0U, cpu + m->reference[slot], m->picture);

	return crc32_le(crc, cpu + m->motion + (slot + 1) * m->mv_pitch, m->mv_pitch);
}

static int guards(u8 *cpu, bool check)
{
	const struct hevc_layout *m = &job.mem;
	u32 ends[] = { m->input, m->aux, m->surface, m->motion, m->large_work,
		       m->small_work, m->bytes, m->reference[0] + m->picture + SZ_4K,
		       m->reference[1] + m->picture + SZ_4K,
		       m->reference[2] + m->picture + SZ_4K };
	int i;

	for (i = 0; i < ARRAY_SIZE(ends); i++) {
		u8 *p = cpu + ends[i] - SZ_4K;

		if (!check)
			memset(p, 0xa5, SZ_4K);
		else if (memchr_inv(p, 0xa5, SZ_4K))
			return -EIO;
	}
	return 0;
}

static int prepare(struct vdec_ctx *ctx)
{
	const struct hevc_layout *m = &job.mem;
	u8 *cpu = ctx->pool.cpu;
	int i;

	if (ctx->pool.dma < SZ_64K || ctx->pool.dma > U32_MAX - m->bytes ||
	    ctx->pool.bytes != m->bytes)
		return -EINVAL;
	if (!job.count) {
		memset(cpu, 0, m->bytes);
	} else {
		memset(cpu, 0, m->reference[0]);
		memset(cpu + m->aux, 0, m->motion + m->mv_pitch - m->aux);
		memset(cpu + m->motion + 4 * m->mv_pitch, 0,
		       m->bytes - m->motion - 4 * m->mv_pitch);
	}
	for (i = 0; i < 3; i++)
		job.crc[i] = reference_crc(cpu, i);
	memcpy(cpu + m->input, ctx->packet, SZ_128K);
	return guards(cpu, false);
}

static int finish(struct vdec_ctx *ctx)
{
	const struct hevc_layout *m = &job.mem;
	u8 *cpu = ctx->pool.cpu;
	int i;

	if (!job.drained || job.errors || job.mask != ~0U ||
	    job.lcu != (((m->rows - 1) << 16) | (m->columns - 1)) ||
	    guards(cpu, true) || memcmp(cpu + m->input, ctx->packet, SZ_128K) ||
	    memchr_inv(cpu + m->input + SZ_128K, 0, SZ_128K) ||
	    memchr_inv(cpu + m->aux, 0, SZ_32K) ||
	    memchr_inv(cpu + m->surface + m->picture, 0, SZ_4K) ||
	    memchr_inv(cpu + m->motion + 4 * m->mv_pitch, 0, 16 * m->mv_pitch) ||
	    memchr_inv(cpu + m->large_work, 0, 30 * SZ_4K) ||
	    memchr_inv(cpu + m->small_work, 0, 31 * SZ_4K) ||
	    !memchr_inv(cpu + m->surface, 0, m->picture))
		return -EIO;
	for (i = 0; i < 3; i++)
		if (reference_crc(cpu, i) != job.crc[i])
			return -EIO;
	return 0;
}

static const struct vdec_ops hevc_ops = {
	.prepare = prepare,
	.snapshot = snapshot,
	.run = run,
	.issued = issued,
	.drained = drained,
	.finish = finish,
};

static void untile(u8 *dst, const u8 *src, u32 width, u32 height, u32 rows)
{
	u32 x, y;

	for (y = 0; y < height; y++) {
		const u8 *row = src + (y / rows) * rows * width + (y % rows) * 16;

		for (x = 0; x < width; x += 16)
			memcpy(dst + y * width + x, row + x * rows, 16);
	}
}

int hevc_decode(struct vdec_ctx *ctx, const struct hevc_layout *layout,
		const struct v4l2_ctrl_hevc_slice_params *slice,
		const struct hevc_lists *lists, u32 count, u8 *dst)
{
	u32 w = ctx->coded.w, h = ctx->coded.h;
	u8 *cpu;
	int ret;

	memset(&job, 0, sizeof(job));
	job.mem = *layout;
	job.width = w;
	job.height = h;
	job.count = count;
	if (count)
		job.lists = *lists;
	job.qp = 26 + slice->slice_qp_delta;
	job.nal = slice->nal_unit_type;
	job.offset = slice->data_byte_offset;
	job.across = !!(slice->flags &
			V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED);
	ret = vdec_execute(ctx, layout->bytes, &hevc_ops);
	if (ret)
		return ret;

	cpu = ctx->pool.cpu;
	if (job.nal) {
		u32 slot = (slice->slice_pic_order_cnt / 2) % 3;

		memcpy(cpu + layout->reference[slot], cpu + layout->surface, layout->picture);
		memcpy(cpu + layout->motion + (slot + 1) * layout->mv_pitch,
		       cpu + layout->motion, layout->mv_pitch);
	}
	untile(dst, cpu + layout->surface, w, h, 32);
	untile(dst + w * h, cpu + layout->surface + layout->luma, w, h / 2, 16);
	return 0;
}
