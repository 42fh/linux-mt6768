/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_VDEC_VP9_FRAME_H
#define MT6768_VDEC_VP9_FRAME_H

#include <linux/sizes.h>
#include <linux/string.h>
#include "vdec-vp9-refs.h"

struct vp9_packet {
	struct vp9_refs refs;
	u32 prefix, tile, quant, filter;
};

/* Checked 1280x720 single-tile headers from the local parse49 trial.
 * Use only measured DC/AC register pairs. The engine consumes the
 * compressed header itself. Leave room for the bit reader tail.
 */
static inline int vp9_parse_packet(const struct vp9_slots *slots,
				   const struct v4l2_ctrl_vp9_frame *f,
				   const u8 *p, u32 len, u64 ts,
				   struct vp9_packet *packet)
{
	static const u8 key[] = {
		0x83, 0x49, 0x83, 0x42, 0, 0x4f, 0xf0, 0x2c,
		0xf0, 0x18, 0xe0, 0x90, 0x70, 0x61, 0x28,
	};
	const u32 subsampling = V4L2_VP9_FRAME_FLAG_X_SUBSAMPLING |
				V4L2_VP9_FRAME_FLAG_Y_SUBSAMPLING;
	const struct v4l2_vp9_loop_filter *lf = &f->lf;
	struct vp9_packet next;
	u32 count;
	int ret;

	if (len < 24 || len > SZ_64K - 512)
		return -EINVAL;
	ret = vp9_select_refs(slots, f, p, len, ts, &next.refs);
	if (ret)
		return ret;
	if (f->frame_width_minus_1 != 1279 || f->frame_height_minus_1 != 719 ||
	    f->render_width_minus_1 != 1279 || f->render_height_minus_1 != 719 ||
	    (f->flags & subsampling) != subsampling ||
	    (f->flags & V4L2_VP9_FRAME_FLAG_COLOR_RANGE_FULL_SWING) ||
	    !(f->flags & V4L2_VP9_FRAME_FLAG_PARALLEL_DEC_MODE) ||
	    f->reset_frame_context != V4L2_VP9_RESET_FRAME_CTX_NONE ||
	    f->reference_mode != V4L2_VP9_REFERENCE_MODE_SINGLE_REFERENCE ||
	    f->seg.flags || f->frame_context_idx || f->quant.delta_q_y_dc ||
	    f->quant.delta_q_uv_dc || f->quant.delta_q_uv_ac || lf->sharpness ||
	    lf->flags != (V4L2_VP9_LOOP_FILTER_FLAG_DELTA_ENABLED |
			  V4L2_VP9_LOOP_FILTER_FLAG_DELTA_UPDATE) ||
	    lf->ref_deltas[0] != 1 || lf->ref_deltas[1] ||
	    lf->ref_deltas[2] != -1 || lf->ref_deltas[3] != -1 ||
	    lf->mode_deltas[0] || lf->mode_deltas[1])
		return -EOPNOTSUPP;

	if (p[0] == 0x83) {
		if (memcmp(p, key, sizeof(key)) || (p[15] & 0xe0) ||
		    (p[17] & 31) || f->quant.base_q_idx != 37 || lf->level != 3 ||
		    (f->flags & V4L2_VP9_FRAME_FLAG_ALLOW_HIGH_PREC_MV))
			return -EINVAL;
		count = (p[15] << 11) | (p[16] << 3) | (p[17] >> 5);
		next.prefix = 18;
		next.quant = 0x2c0026;
	} else {
		if (p[4] > 63 || memcmp(p + 5, "\x1c\x12\x0e\x0c", 4) ||
		    (p[10] & 0xfc) || (p[12] & 3) ||
		    lf->level != p[4] || f->quant.base_q_idx != p[9])
			return -EINVAL;
		count = (p[10] << 14) | (p[11] << 6) | (p[12] >> 2);
		next.prefix = 13;
		switch (p[9]) {
		case 81:
			next.quant = 0x58004a;
			break;
		case 106:
			next.quant = 0x7c0066;
			break;
		case 119:
			next.quant = 0x960079;
			break;
		case 128:
			next.quant = 0xb0008c;
			break;
		default:
			return -EOPNOTSUPP;
		}
	}
	next.filter = (lf->level << 16) | 1;
	next.tile = next.prefix + count;
	if (count < 4 || next.tile + 4 > len || (p[next.prefix] & 128) ||
	    f->uncompressed_header_size != next.prefix ||
	    f->compressed_header_size != count)
		return -EINVAL;
	*packet = next;
	return 0;
}

#endif
