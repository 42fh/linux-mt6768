/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_VDEC_VP9_HW_H
#define MT6768_VDEC_VP9_HW_H

#include "vdec-core.h"
#include "vdec-vp9-pool.h"

int vp9_decode(struct vdec_ctx *ctx, const struct vp9_packet *packet, u32 len,
	       u64 timestamp, u8 *dst);
#endif
