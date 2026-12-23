/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6293 Gen93 shared rings. Only the CCIF worker touches the mapping. */
#define SPH_PARAMS 3280
#define SPH_CODEC_SIZE 194

static bool md1_sph_layout(void __iomem *p)
{
	return readl(p) == 0x0a0a0a0a && (readl(p + 0x20) & 1) &&
	       readl(p + 0x7c) == 0x7c && readl(p + 0xcffc) == 0x0a0a0a0a;
}

/* Called once the worker has reserved space for SpeechOn. */
static int md1_sph_params(void __iomem *p, const u8 *data, u32 *index)
{
	u32 r = readl(p + 0x30), w = readl(p + 0x34), first;

	if (!md1_sph_layout(p) || readl(p + 0x28) != 0x80 ||
	    readl(p + 0x2c) != 0x3000 || w >= 0x3000 || w != r)
		return -EINVAL;
	first = 0x3000 - w;
	if (first > SPH_PARAMS)
		first = SPH_PARAMS;
	memcpy_toio(p + 0x80 + w, data, first);
	if (first < SPH_PARAMS)
		memcpy_toio(p + 0x80, data + first, SPH_PARAMS - first);
	/* Finish both halves of a wrapped profile before updating the cursor. */
	wmb();
	writel((w + SPH_PARAMS) % 0x3000, p + 0x34);
	*index = w;
	return 0;
}

/* Shared AF90 only. Consume exactly one checked network codec record. */
static bool md1_sph_codec(void __iomem *p, const u32 *h)
{
	u32 r = readl(p + 0x50), w = readl(p + 0x54);
	u8 hdr[10];
	unsigned int i;

	if (h[1] != 0xaf900000 + SPH_CODEC_SIZE || !md1_sph_layout(p) ||
	    readl(p + 0x48) != 0x5080 || readl(p + 0x4c) != 0x7f60 ||
	    r != h[3] || r >= 0x7f60 || w >= 0x7f60 ||
	    (w + 0x7f60 - r) % 0x7f60 < SPH_CODEC_SIZE)
		return false;
	for (i = 0; i < sizeof(hdr); i++)
		hdr[i] = readb(p + 0x5080 + (r + i) % 0x7f60);
	if (md1_u32(hdr) != 0x00141234 || hdr[4] != 184 || hdr[5] ||
	    hdr[6] != hdr[8] || hdr[7] != hdr[9])
		return false;
	/* Finish reading the codec record before returning space to the modem. */
	mb();
	writel((r + SPH_CODEC_SIZE) % 0x7f60, p + 0x50);
	return true;
}
