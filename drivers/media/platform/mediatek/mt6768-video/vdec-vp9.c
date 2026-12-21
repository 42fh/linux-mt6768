// SPDX-License-Identifier: GPL-2.0-only
/* MT6768 single-tile VP9 profile 0. Adapted from the Rephone 720p
 * rotation trial (job49) and the shared HEVC transaction.
 */
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/unaligned.h>

#include "vdec-vp9-hw.h"
#include "vdec-vp9-probs.h"

#define MISC 0x5000
#define VP9_BASE 0x8400
#define LUMA_BYTES (1280 * 768)

static const u16 reset_regs[] = {
	0x1208, 0x120c, 0x1224, 0x1228, 0x1260, 0x1264, 0x122c, 0x1850,
	0x1854, 0x1560, 0x155c, 0x1980, 0x320c, 0x1a20, 0x1a24, 0x503c,
	0x5040, 0x5054, 0x5058, 0xb4, 0xb8, 0x828, 0xb0, 0x110,
};

static const u16 picture_regs[] = {
	0x33c0, 0x320c, 0x1d28, 0x1d34, 0x1d2c, 0x1d38, 0x1d30, 0x1d3c,
	0x1224, 0x1228, 0x1220, 0x122c, 0x1238, 0x1250, 0x1260, 0x1264,
	0x1208, 0x120c, 0x1a60, 0x1d88, 0x33c4,
	0x1d80, 0x1d4c, 0x1d70, 0x1d50, 0x1d74, 0x1d54, 0x1d78, 0x1d7c,
};

/* Serialized under engine_lock. No client pointers in IRQ state. */
static struct {
	struct vp9_packet packet;
	u32 len, misc, errors;
	u32 defaults[ARRAY_SIZE(reset_regs)], saved[ARRAY_SIZE(picture_regs)];
	bool issued, staged, drained;
} job;

static bool status(void __iomem *b)
{
	return readl(b + MISC + 0xa4);
}

static void snapshot(void __iomem *b)
{
	job.misc = readl(b + MISC + 0xa4);
	job.errors = readl(b + 0x855c);
}

static int compressed_header(void __iomem *b, const u8 *data)
{
	void __iomem *vp = b + VP9_BASE;
	u32 prefix = job.packet.prefix, value, mode, mask, i;
	bool inter = prefix == 13;

	writel(1, vp + 0x144);
	writel(0, vp + 0x144);
	if (readl(vp + 0x138) || readl(vp) != get_unaligned_be32(data))
		return -EIO;
	readl(vp + 32);
	if (readl(vp) != get_unaligned_be32(data + 1) || readl(vp + 0x138) != 8)
		return -EIO;
	for (i = 1; i + 1 < prefix; i += 2)
		readl(vp + 64);
	if (i < prefix)
		readl(vp + 32);
	if (readl(vp + 0x138) != prefix * 8 ||
	    readl(vp) != get_unaligned_be32(data + prefix))
		return -EIO;

	writel(0x2d00500, b + 0x870);
	writel(0xb0013, b + 0x868);
	writel(1, vp + 0xa4);
	writel(inter ? 0x84000019 : 24, vp + 0xa8);
	writel(0, vp + 0xac);
	writel(job.packet.filter, b + 0x40d8);
	writel(0xffff0001, b + 0x40dc);
	writel(0, b + 0x40e0);
	vp9_load_defaults(b);
	writel(1, vp + 0x144);
	writel(0, vp + 0x144);
	if (readl(vp + 0x138))
		return -EIO;
	writel(1, vp + 0x110);
	if (readl_poll_timeout(vp + 0x110, value, value & BIT(16), 2, 20000))
		return -ETIMEDOUT;
	mode = readl(vp + 0x88);
	if (mode == 3) {
		value = readl(vp + 0x84);
		if (value > 1)
			return -EINVAL;
		mode += value;
	}
	if (mode > 4)
		return -EINVAL;
	writel(mode, vp + 0xb4);
	for (mask = mode == 4 ? 1 : 2; mask <= (inter ? 0x2000 : 4); mask <<= 1) {
		if (mask == 0x40 || mask == 0x100)
			continue;
		writel(mask, vp + 0xc8);
		writel(0, vp + 0xc8);
		if (readl_poll_timeout(vp + 0xcc, value, value & mask, 2, 20000))
			return -ETIMEDOUT;
	}
	value = readl(vp + 0x138);
	if (!value || value > 8 * (job.packet.tile - prefix))
		return -EINVAL;
	return 0;
}

static int program(void __iomem *b, u32 base)
{
	static const u32 config[] = {
		0, 0x50002d0, 80, 0x50002d0, 80, 0x50002d0, 80, 0x7770777,
	};
	u32 y = base + VP9_SURFACE, uv = y + LUMA_BYTES;
	u32 mv = base + VP9_MOTION;
	u32 addresses[] = { mv >> 4, mv >> 4, y, uv, y, uv, y, uv, y >> 9, uv >> 8 };
	bool inter = job.packet.prefix == 13;
	u32 tile = job.packet.tile, aligned = tile & ~15U;
	u32 i, value;

	if (status(b) || readl(b + 0x855c) || vdec.irqs)
		return -EIO;
	if (inter) {
		for (i = 0; i < 3; i++) {
			u32 ref = base + VP9_PRIOR + i * VP9_STRIDE;

			addresses[2 + 2 * i] = ref;
			addresses[3 + 2 * i] = ref + LUMA_BYTES;
		}
	}
	for (i = 0; i < ARRAY_SIZE(picture_regs); i++)
		job.saved[i] = readl(b + picture_regs[i]);
	job.staged = true;
	writel(0, b + 0x84b0);
	writel(readl(b + 0x33c4) & ~1U, b + 0x33c4);
	for (i = 0; i < 8; i++)
		writel(addresses[i], b + picture_regs[i]);
	if (inter)
		for (i = 0; i < ARRAY_SIZE(config); i++)
			writel(config[i], b + picture_regs[21 + i]);
	writel(0xa0005a, b + 0x1d88);
	writel(1, b + 0x1220);
	writel(y >> 9, b + 0x1224);
	writel(uv >> 8, b + 0x1228);
	writel(80, b + 0x122c);
	writel(3, b + 0x1238);
	writel(1, b + 0x1250);
	writel(79, b + 0x1260);
	writel(47, b + 0x1264);
	writel(0x2d00500, b + 0x40f0);
	writel(1, b + 0x4504);
	for (i = 0; i < 16; i++) {
		writel(i, b + 0x260);
		writel(i < 2 ? job.packet.quant : 0, b + 0x264);
	}
	writel(0, b + 0x4504);
	writel(0, b + 0x1a60);
	writel(1280, b + 0x1208);
	writel(720, b + 0x120c);
	writel(0, b + 0x84c4);
	writel(0, b + 0x8500);
	writel((job.len - aligned) * 8, b + 0x8504);
	writel(base + VP9_INPUT + aligned, b + 0x8504);
	writel((tile & 15) * 8, b + 0x8504);
	writel(0x2d3, b + 0x8504);
	writel(0x100014, b + 0x140);
	writel(0x100014, b + 0x6940);
	writel(0x10111, b + 0x84bc);
	writel(1, b + 0x85a8);
	if (readl_poll_timeout(b + 0x85a8, value, !(value & 1), 2, 20000))
		return -ETIMEDOUT;
	writel((readl(b + 0x924) & 0xffff0000) | 16, b + 0x924);
	for (i = 0; i < ARRAY_SIZE(addresses); i++)
		if (readl(b + picture_regs[i]) != addresses[i])
			return -EIO;
	if (inter)
		for (i = 0; i < ARRAY_SIZE(config); i++)
			if (readl(b + picture_regs[21 + i]) != config[i])
				return -EIO;
	return 0;
}

static int drain(void __iomem *b, bool completed)
{
	u32 value, i;

	writel(1, b + MISC + 0x100);
	if (readl_poll_timeout(b + MISC + 0x104, value, (value & 0x11) == 0x11, 5, 20000))
		return -ETIMEDOUT;
	if (value != 0x11 || vdec_busy())
		return -EBUSY;
	writel(1, b + 0x108);
	writel(0, b + 0x108);
	if (readl(b + MISC + 0xa4) != completed || readl(b + MISC + 0x104) ||
	    readl(b + 0xe8) != 0x411 || vdec_busy())
		return -EIO;
	if (job.staged) {
		for (i = 0; i < ARRAY_SIZE(picture_regs); i++) {
			if (readl(b + picture_regs[i]) != job.saved[i])
				writel(job.saved[i], b + picture_regs[i]);
			if (readl(b + picture_regs[i]) != job.saved[i])
				return -EIO;
		}
	}
	writel(job.defaults[21], b + 0x828);
	for (i = 0; i < ARRAY_SIZE(reset_regs); i++)
		if (readl(b + reset_regs[i]) != job.defaults[i])
			return -EIO;
	if (readl(b + MISC + 0xa4) != completed || readl(b + MISC + 0x104) ||
	    readl(b + 0xe8) != 0x411 || vdec_busy() || vdec_pending())
		return -EIO;
	job.drained = true;
	return job.errors ? -EIO : 0;
}

static int run(struct vdec_ctx *ctx)
{
	void __iomem *b = vdec.base, *vp = b + VP9_BASE;
	u32 base = ctx->pool.dma, start = base + VP9_INPUT, end = start + SZ_64K;
	u32 i, value;
	int ret;

	if (vdec_busy() || status(b) || (readl(b + 0x2278) & BIT(31)) ||
	    (readl(b + 0xe8) & 1) || readl(b + MISC + 0x100) ||
	    readl(b + MISC + 0x104) || readl(b + 0x108))
		return -EBUSY;
	if ((readl(b + 0xf4) & BIT(15)) &&
	    readl_poll_timeout(b + 0xf4, value, value & 1, 2, 20000))
		return -ETIMEDOUT;

	writel(0, b + MISC + 0xf4);
	writel(1, b + MISC + 0xec);
	writel(0x101, b + 0x108);
	writel(0xfdff, b + MISC + 0xc8);
	writel(0x71e31182, b + MISC + 0xcc);
	writel(0xfffff041, b + MISC + 0x178);
	writel(2, b + MISC + 0x84);
	writel(0, b + 0x108);
	writel(3, b + MISC + 4);
	writel(1, vp + 0xa4);
	writel(1, vp + 0x1a8);
	for (i = 0; i < ARRAY_SIZE(reset_regs); i++)
		job.defaults[i] = readl(b + reset_regs[i]);
	if (readl_poll_timeout(vp + 0x1a8, value, !(value & 1), 2, 20000))
		return -ETIMEDOUT;
	for (i = 0; i < 2; i++) {
		void __iomem *v = i ? b + 0x6800 : b;

		writel(start >> 6, v + 0xb4);
		writel(end >> 6, v + 0xb8);
		if (readl(v + 0xb4) != start >> 6 || readl(v + 0xb8) != end >> 6)
			return -EIO;
	}
	writel(readl(b + 0xec) | BIT(28), b + 0xec);
	writel(readl(b + 0x68ec) | BIT(28), b + 0x68ec);
	if ((readl(b + 0xf4) & BIT(15)) &&
	    readl_poll_timeout(b + 0xf4, value, value & 1, 2, 20000))
		return -ETIMEDOUT;
	writel(start, b + 0xb0);
	writel(end, b + 0x110);
	for (i = 0; i < 5; i++)
		writel(0x100, b + 0x108);
	writel(0, b + 0x108);
	if (readl(b + 0xb0) != start || readl(b + 0x110) != end ||
	    readl(b + 0xe8) != 0x411 || status(b))
		return -EIO;
	job.issued = true;
	writel(BIT(20), b + 0x8c);
	if (readl_poll_timeout(b + 0xe8, value, (value & 1) && value != 0x411, 2, 20000))
		return -ETIMEDOUT;
	writel(BIT(23), b + 0x8c);
	ret = compressed_header(b, ctx->packet);
	if (!ret)
		ret = program(b, base);
	if (ret) {
		drain(b, false);
		return ret;
	}
	ret = vdec_command(b, 0x84b8, &job.misc, status);
	if (ret)
		return ret;
	return drain(b, true);
}

static bool issued(void)
{
	return job.issued;
}

static bool drained(void)
{
	return job.drained;
}

static int prepare(struct vdec_ctx *ctx)
{
	if (ctx->pool.dma < SZ_64K || ctx->pool.dma > U32_MAX - VP9_BYTES)
		return -EINVAL;
	return vp9_stage(ctx->vp9, &job.packet, ctx->packet, job.len,
			 ctx->pool.cpu, ctx->pool.bytes);
}

static int finish(struct vdec_ctx *ctx)
{
	return vp9_check_pool(ctx->vp9, &job.packet, ctx->packet,
			      job.len, ctx->pool.cpu);
}

static const struct vdec_ops vp9_ops = {
	.prepare = prepare,
	.snapshot = snapshot,
	.run = run,
	.issued = issued,
	.drained = drained,
	.finish = finish,
};

int vp9_decode(struct vdec_ctx *ctx, const struct vp9_packet *packet, u32 len,
	       u64 timestamp, u8 *dst)
{
	int ret;

	memset(&job, 0, sizeof(job));
	job.packet = *packet;
	job.len = len;
	ret = vdec_execute(ctx, VP9_BYTES, &vp9_ops);
	if (!ret)
		vp9_publish(ctx->vp9, packet, timestamp, ctx->pool.cpu, dst);
	return ret;
}
