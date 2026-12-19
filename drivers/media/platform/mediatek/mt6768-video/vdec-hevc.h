/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_VDEC_HEVC_H
#define MT6768_VDEC_HEVC_H

#include <linux/align.h>
#include <linux/errno.h>
#include <linux/sizes.h>
#include <linux/v4l2-controls.h>

/* Byte offsets into the per-client pool, independent of its DMA address. */
struct hevc_layout {
	u32 columns, rows;
	u32 luma, picture, mv_pitch;
	u32 input, reference[3], aux, surface, motion;
	u32 large_work, small_work, bytes;
};

static inline int hevc_layout_init(struct hevc_layout *layout,
				   const struct v4l2_ctrl_hevc_sps *sps,
				   u32 width, u32 height)
{
	u32 luma, picture, stride, prior, aux, surface, motion, pitch, large;

	if (width != sps->pic_width_in_luma_samples ||
	    height != sps->pic_height_in_luma_samples)
		return -EINVAL;

	/* Only the verified 8-bit 4:2:0, 8..64 coding block layout. */
	if (sps->chroma_format_idc != 1 || sps->bit_depth_luma_minus8 ||
	    sps->bit_depth_chroma_minus8 ||
	    sps->log2_min_luma_coding_block_size_minus3 ||
	    sps->log2_diff_max_min_luma_coding_block_size != 3 ||
	    sps->sps_max_dec_pic_buffering_minus1 > 3 ||
	    (sps->flags & V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE))
		return -EOPNOTSUPP;

	if (!((width == 1280 && height == 720) ||
	      (width == 1920 && height == 1080) ||
	      (width == 2560 && height == 1440)))
		return -EOPNOTSUPP;

	/* Keep full CTUs even when the last visible MM21 tile is partial. */
	luma = width * ALIGN(height, 64);
	picture = luma * 3 / 2;
	stride = picture + SZ_4K;
	pitch = ALIGN(luma / 4 + 512, SZ_4K);
	prior = SZ_4K + 2 * SZ_128K;
	aux = prior + 3 * stride + SZ_4K;
	surface = aux + SZ_32K + SZ_4K;
	motion = surface + picture + 2 * SZ_4K;
	large = motion + 20 * pitch + SZ_4K;

	*layout = (struct hevc_layout) {
		.columns = width / 64,
		.rows = ALIGN(height, 64) / 64,
		.luma = luma,
		.picture = picture,
		.mv_pitch = pitch,
		.input = SZ_4K,
		.reference = { prior, prior + stride, prior + 2 * stride },
		.aux = aux,
		.surface = surface,
		.motion = motion,
		.large_work = large,
		/* The small workspace address is aligned after DMA mapping. */
		.small_work = large + 31 * SZ_4K,
		.bytes = large + 63 * SZ_4K,
	};
	return 0;
}

struct hevc_reference {
	u64 timestamp;
	s32 poc;
	bool valid;
};

struct hevc_lists {
	u8 slot[32];
	s8 delta[32];
};

/*
 * Resolve only live pictures in this client's pool. The request DPB order
 * is independent of the three hardware slots. The verified streams have
 * one active reference per list and use the default short-term ordering.
 */
static inline int
hevc_inter_lists(const struct hevc_reference *refs,
		 const struct v4l2_ctrl_hevc_decode_params *dec,
		 const struct v4l2_ctrl_hevc_slice_params *slice,
		 struct hevc_lists *lists)
{
	u32 before = dec->num_poc_st_curr_before;
	u32 after = dec->num_poc_st_curr_after;
	u32 count = before + after;
	bool bi = slice->slice_type == V4L2_HEVC_SLICE_TYPE_B;
	u8 slots[3];
	s8 deltas[3];
	u32 i, j;

	if (!(bi || slice->slice_type == V4L2_HEVC_SLICE_TYPE_P) ||
	    slice->nal_unit_type != (bi ? 0 : 1) ||
	    slice->num_ref_idx_l0_active_minus1 ||
	    (bi && slice->num_ref_idx_l1_active_minus1) ||
	    slice->five_minus_max_num_merge_cand != 3 ||
	    dec->flags || dec->num_poc_lt_curr || !before ||
	    after != bi || count > 3 || dec->num_active_dpb_entries != count)
		return -EOPNOTSUPP;

	if (slice->slice_pic_order_cnt != dec->pic_order_cnt_val ||
	    slice->ref_idx_l0[0] != dec->poc_st_curr_before[0] ||
	    (bi && slice->ref_idx_l1[0] != dec->poc_st_curr_after[0]))
		return -EINVAL;

	for (i = 0; i < count; i++) {
		u32 idx = i < before ? dec->poc_st_curr_before[i] :
				       dec->poc_st_curr_after[0];
		const struct v4l2_hevc_dpb_entry *entry;
		s64 delta;

		if (idx >= count)
			return -EINVAL;
		entry = &dec->dpb[idx];
		if (entry->flags || entry->field_pic)
			return -EOPNOTSUPP;
		delta = (s64)dec->pic_order_cnt_val - entry->pic_order_cnt_val;
		if (delta != (i < before ? 2 * (int)i + 2 - bi : -1))
			return -EINVAL;

		for (j = 0; j < 3; j++)
			if (refs[j].valid && refs[j].timestamp == entry->timestamp &&
			    refs[j].poc == entry->pic_order_cnt_val)
				break;
		if (j == 3)
			return -EINVAL;
		slots[i] = j;
		deltas[i] = delta;
		for (j = 0; j < i; j++)
			if (refs[slots[j]].timestamp == entry->timestamp)
				return -EINVAL;
	}

	for (i = 0; i < 32; i++) {
		j = i % 16;
		if (bi && i >= 16)
			j += before;
		lists->slot[i] = slots[j % count];
		lists->delta[i] = deltas[j % count];
	}
	return 0;
}

#endif
