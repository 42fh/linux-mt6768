/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_VDEC_VP9_REFS_H
#define MT6768_VDEC_VP9_REFS_H

#include <linux/errno.h>
#include <linux/v4l2-controls.h>

/* Eight VP9 slot indices, three active references. Timestamp zero is valid.
 * Keep this state per file and clear it on streamoff or failed decode.
 */
struct vp9_slots {
	u64 timestamp[8];
	bool ready;
};

struct vp9_refs {
	u8 index[3];
	u8 refresh;
};

/* Parse just the reference prefix of the tested resilient profile 0 subset.
 * Validate the rest of the header and controls before issuing any job.
 * The V4L2 control carries timestamps but no refresh mask or slot indices.
 */
static inline int vp9_select_refs(const struct vp9_slots *slots,
				  const struct v4l2_ctrl_vp9_frame *f,
				  const u8 *data, u32 len, u64 timestamp,
				  struct vp9_refs *refs)
{
	const u64 expected[] = {
		f->last_frame_ts, f->golden_frame_ts, f->alt_frame_ts,
	};
	const u32 required = V4L2_VP9_FRAME_FLAG_SHOW_FRAME |
			     V4L2_VP9_FRAME_FLAG_ERROR_RESILIENT;
	struct vp9_refs next = {};
	unsigned int i;

	if (len < 4)
		return -EINVAL;
	if (f->profile || f->bit_depth != 8 || f->ref_frame_sign_bias ||
	    f->tile_cols_log2 || f->tile_rows_log2 ||
	    (f->flags & required) != required ||
	    (f->flags & (V4L2_VP9_FRAME_FLAG_REFRESH_FRAME_CTX |
			 V4L2_VP9_FRAME_FLAG_INTRA_ONLY)))
		return -EOPNOTSUPP;

	if (f->flags & V4L2_VP9_FRAME_FLAG_KEY_FRAME) {
		if (data[0] != 0x83 || data[1] != 0x49 ||
		    data[2] != 0x83 || data[3] != 0x42)
			return -EINVAL;
		next.refresh = 0xff;
	} else {
		/* Three unbiased references, dimensions from LAST, same
		 * render size, high precision motion and switchable filter.
		 */
		if (data[0] != 0x87 || !data[1] || (data[2] & 0x11) ||
		    (data[3] & 0x1f) != 0x0b ||
		    !(f->flags & V4L2_VP9_FRAME_FLAG_ALLOW_HIGH_PREC_MV) ||
		    f->interpolation_filter != V4L2_VP9_INTERP_FILTER_SWITCHABLE)
			return -EOPNOTSUPP;
		if (!slots->ready)
			return -EINVAL;
		next.refresh = data[1];
		next.index[0] = data[2] >> 5;
		next.index[1] = (data[2] >> 1) & 7;
		next.index[2] = data[3] >> 5;
		for (i = 0; i < 3; i++)
			if (slots->timestamp[next.index[i]] != expected[i])
				return -EINVAL;
		for (i = 0; i < 8; i++)
			if (slots->timestamp[i] == timestamp)
				return -EINVAL;
	}
	*refs = next;
	return 0;
}

/* Commit only after all refreshed backing surfaces are valid. */
static inline void vp9_commit_refs(struct vp9_slots *slots,
				   const struct vp9_refs *refs, u64 timestamp)
{
	unsigned int i;

	for (i = 0; i < 8; i++)
		if (refs->refresh & (1U << i))
			slots->timestamp[i] = timestamp;
	slots->ready = true;
}

#endif
