/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_VDEC_HEVC_HW_H
#define MT6768_VDEC_HEVC_HW_H

#include "vdec-core.h"
#include "vdec-hevc.h"

int hevc_decode(struct vdec_ctx *ctx, const struct hevc_layout *layout,
		const struct v4l2_ctrl_hevc_slice_params *slice,
		const struct hevc_lists *lists, u32 count, u8 *dst);
#endif
