/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_VDEC_HEVC_SLICE_H
#define MT6768_VDEC_HEVC_SLICE_H

#include "vdec-hevc.h"

/* One unprefixed VCL NAL. The verified headers fit in nine bytes and
 * have no emulation prevention bytes. Never scan into the CABAC payload.
 */
struct hevc_bits {
	const u8 *nal;
	u32 pos;
};

static inline bool hevc_match(struct hevc_bits *bits, u32 width, u32 expected)
{
	u32 value = 0;

	if (width > 32 || bits->pos + width > 72)
		return false;
	while (width--) {
		u32 pos = bits->pos++;

		value = (value << 1) | ((bits->nal[pos / 8] >> (7 - pos % 8)) & 1);
	}
	return value == expected;
}

static inline bool hevc_match_ue(struct hevc_bits *bits, u32 value)
{
	u32 n = 1, code = value + 1;

	while (code >>= 1)
		n += 2;
	return hevc_match(bits, n, value + 1);
}

static inline bool hevc_parameters(const struct v4l2_ctrl_hevc_sps *s,
				   const struct v4l2_ctrl_hevc_pps *p)
{
	u64 sps = V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET |
		  V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED;
	u64 pps = V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED |
		  V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED |
		  V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED;
	u64 unused = V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED |
		     V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING;

	return s->flags == sps && !s->video_parameter_set_id && !s->seq_parameter_set_id &&
	       s->log2_max_pic_order_cnt_lsb_minus4 == 4 &&
	       s->sps_max_dec_pic_buffering_minus1 == 3 && s->sps_max_num_reorder_pics == 1 &&
	       !s->log2_min_luma_transform_block_size_minus2 &&
	       s->log2_diff_max_min_luma_transform_block_size == 3 &&
	       !s->max_transform_hierarchy_depth_intra && !s->max_transform_hierarchy_depth_inter &&
	       !s->num_short_term_ref_pic_sets && !s->num_long_term_ref_pics_sps &&
	       !s->sps_max_sub_layers_minus1 && (p->flags & ~unused) == pps &&
	       !p->pic_parameter_set_id && !p->num_extra_slice_header_bits &&
	       !p->num_ref_idx_l0_default_active_minus1 &&
	       !p->num_ref_idx_l1_default_active_minus1 &&
	       !p->init_qp_minus26 && p->diff_cu_qp_delta_depth == 1 &&
	       !p->pps_cb_qp_offset && !p->pps_cr_qp_offset &&
	       !p->num_tile_columns_minus1 && !p->num_tile_rows_minus1 &&
	       !p->pps_beta_offset_div2 && !p->pps_tc_offset_div2 &&
	       !p->log2_parallel_merge_level_minus2;
}

static inline int hevc_slice(const u8 *nal, u32 len,
			     const struct v4l2_ctrl_hevc_slice_params *s,
			     const struct v4l2_ctrl_hevc_decode_params *d,
			     const struct hevc_reference *refs, struct hevc_lists *lists)
{
	const u64 sao = V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_LUMA |
			V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_CHROMA;
	u64 across = V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED;
	u64 ignore = V4L2_HEVC_SLICE_PARAMS_FLAG_COLLOCATED_FROM_L0;
	struct hevc_bits b = { .nal = nal };
	bool idr = s->slice_type == V4L2_HEVC_SLICE_TYPE_I;
	bool bi = s->slice_type == V4L2_HEVC_SLICE_TYPE_B;
	int delta = s->slice_qp_delta;
	u32 i, offset = s->data_byte_offset;

	if (len < 16 || len > SZ_128K - 512 || s->bit_size != len * 8 ||
	    offset < 4 || offset > 9 || s->nuh_temporal_id_plus1 != 1 ||
	    s->num_entry_point_offsets || s->slice_segment_addr || s->colour_plane_id ||
	    s->pic_struct || s->slice_cb_qp_offset || s->slice_cr_qp_offset ||
	    s->slice_beta_offset_div2 || s->slice_tc_offset_div2 ||
	    s->long_term_ref_pic_set_size || d->long_term_ref_pic_set_size ||
	    (s->flags & ~(across | ignore)) != sao || delta < -5 || delta > 15)
		return -EINVAL;

	for (i = 2; i < len; i++)
		if (!nal[i - 2] && !nal[i - 1] &&
		    (nal[i] <= 2 || (i < offset && nal[i] == 3)))
			return -EINVAL;

	if (!hevc_match(&b, 16, (s->nal_unit_type << 9) | 1) ||
	    !hevc_match(&b, 1, 1) || (idr && !hevc_match(&b, 1, 0)) ||
	    !hevc_match_ue(&b, 0) || !hevc_match_ue(&b, s->slice_type))
		return -EINVAL;
	if (idr) {
		if (s->nal_unit_type != 20 || s->slice_pic_order_cnt || d->pic_order_cnt_val ||
		    d->num_active_dpb_entries || d->num_poc_st_curr_before ||
		    d->num_poc_st_curr_after || d->num_poc_lt_curr ||
		    d->flags != (V4L2_HEVC_DECODE_PARAM_FLAG_IRAP_PIC |
				 V4L2_HEVC_DECODE_PARAM_FLAG_IDR_PIC))
			return -EINVAL;
	} else {
		u32 before = d->num_poc_st_curr_before;
		int ret = hevc_inter_lists(refs, d, s, lists);

		if (ret)
			return ret;
		if (d->pic_order_cnt_val <= 0 || d->pic_order_cnt_val > 254 ||
		    !hevc_match(&b, 8, d->pic_order_cnt_val) || !hevc_match(&b, 1, 0) ||
		    !hevc_match_ue(&b, before) || !hevc_match_ue(&b, bi))
			return -EINVAL;
		for (i = 0; i < before; i++)
			if (!hevc_match_ue(&b, !bi || i) || !hevc_match(&b, 1, 1))
				return -EINVAL;
		if (bi && !hevc_match(&b, 2, 3))
			return -EINVAL;
	}
	if (!hevc_match(&b, 2, 3) ||
	    (!idr && (!hevc_match(&b, 1 + bi, 0) || !hevc_match_ue(&b, 3))) ||
	    !hevc_match_ue(&b, delta > 0 ? 2 * delta - 1 : -2 * delta) ||
	    !hevc_match(&b, 1, !!(s->flags & across)) || !hevc_match(&b, 1, 1) ||
	    !hevc_match(&b, -b.pos & 7, 0) || b.pos != offset * 8)
		return -EINVAL;
	return 0;
}

#endif
