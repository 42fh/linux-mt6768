/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_CONSYS_MEMORY_TYPES_H
#define REPHONE_CONSYS_MEMORY_TYPES_H

/* MT6768-only permission/remap lease. READ/SET ABI validated on Rephone.
 * No LOCK/CLEAR command; the caller must stop CONN before restoration.
 */
#define CONSYS_MPU_REGION 26
#define CONSYS_APC0 0x00b6da28U
#define CONSYS_APC1 0x00b6db6dU

struct consys_memory {
	u64 base, size;
	u32 original[32][4], programmed[32][4], restored[32][4];
	bool before_valid, programmed_valid, restored_valid;
	u32 last_remap[2];
	u32 saved_remap[2];
	bool mpu_dirty, remap_dirty[2];
};

static const u32 remap_offsets[] = { 0x380, 0x388 };
static const u32 remap_masks[] = { 0x00000fff, 0x0fff0000 };

#endif
