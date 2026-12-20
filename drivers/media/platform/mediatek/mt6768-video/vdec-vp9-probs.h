/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_VDEC_VP9_PROBS_H
#define MT6768_VDEC_VP9_PROBS_H

#include <linux/io.h>
#include <linux/string.h>
#include <media/v4l2-vp9.h>

/* MT6768 has two auto-increment ports. Coefficient rows are split
 * across them after byte 16. Pad short rows with zeroes, independently
 * of host byte order or alignment.
 */
static inline void vp9_prob_row(void __iomem *port, const void *src,
				unsigned int len, unsigned int width)
{
	const u8 *bytes = src;
	unsigned int i;
	u32 word = 0;

	for (i = 0; i < width; i++) {
		if (i < len)
			word |= (u32)bytes[i] << (8 * (i % 4));
		if (i % 4 == 3) {
			writel(word, port + 4);
			word = 0;
		}
	}
}

static inline void vp9_prob_rows(void __iomem *port, u32 offset, const void *src,
				 unsigned int count, unsigned int len,
				 unsigned int width)
{
	unsigned int i;

	writel(0x10000 + offset, port);
	for (i = 0; i < count; i++)
		vp9_prob_row(port, (const u8 *)src + i * len, len, width);
}

/* v4l2_vp9_default_probs, Copyright (C) 2021 Collabora, Ltd.
 * Author: Andrzej Pietrasiewicz <andrzej.p@collabora.com>
 * Load the defaults for every error resilient picture.
 */
static inline void vp9_load_defaults(void __iomem *base)
{
	const struct v4l2_vp9_frame_context *p = &v4l2_vp9_default_probs;
	const struct v4l2_vp9_frame_mv_context *mv = &p->mv;
	const u8 *coef = (const u8 *)&p->coef;
	void __iomem *a = base + 0x8598;
	void __iomem *b = base + 0x85a0;
	u8 row[11];
	unsigned int i;

	writel(0x10000, a);
	for (i = 0; i < sizeof(p->coef); i += 18)
		vp9_prob_row(a, coef + i, 16, 16);
	vp9_prob_rows(a, 0x1d0, p->uv_mode, 10, 9, 16);
	vp9_prob_rows(a, 0x180, p->y_mode, 4, 9, 16);
	vp9_prob_rows(a, 0x190, p->interp_filter, 4, 2, 16);
	vp9_prob_rows(a, 0x1a8, p->comp_mode, 1, 5, 8);
	vp9_prob_rows(a, 0x1ac, p->comp_ref, 1, 5, 8);
	vp9_prob_rows(a, 0x1b0, p->single_ref, 1, 10, 12);
	vp9_prob_rows(a, 0x1b4, mv->joint, 1, 3, 4);

	writel(0x101b8, a);
	for (i = 0; i < 2; i++) {
		row[0] = mv->sign[i];
		memcpy(row + 1, mv->classes[i], 10);
		vp9_prob_row(a, row, sizeof(row), 16);
	}
	for (i = 0; i < 2; i++) {
		row[0] = mv->class0_bit[i];
		memcpy(row + 1, mv->bits[i], 10);
		vp9_prob_row(a, row, sizeof(row), 16);
	}
	for (i = 0; i < 2; i++) {
		memcpy(row, mv->class0_fr[i], 6);
		memcpy(row + 6, mv->fr[i], 3);
		row[9] = mv->class0_hp[i];
		row[10] = mv->hp[i];
		vp9_prob_row(a, row, sizeof(row), 16);
	}

	writel(0x10000, b);
	for (i = 0; i < sizeof(p->coef); i += 18)
		vp9_prob_row(b, coef + i + 16, 2, 4);
	vp9_prob_rows(b, 0x60, p->partition, 16, 3, 4);
	vp9_prob_rows(b, 0x7e, p->is_inter, 1, 4, 4);
	vp9_prob_rows(b, 0x78, p->tx8, 2, 1, 4);
	for (i = 0; i < 2; i++)
		vp9_prob_row(b, p->tx16[i], 2, 4);
	for (i = 0; i < 2; i++)
		vp9_prob_row(b, p->tx32[i], 3, 4);
	vp9_prob_rows(b, 0x77, p->skip, 1, 3, 4);
	vp9_prob_rows(b, 0x70, p->inter_mode, 7, 3, 4);
}

#endif
