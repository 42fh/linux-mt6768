/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_CONSYS_MEMORY_TYPES_H
#define REPHONE_CONSYS_MEMORY_TYPES_H

/*
 * Use only the READ and SET commands verified on Rephone. The driver
 * issues neither LOCK nor CLEAR.
 * The caller must stop CONN before restoring permissions and remapping.
 */
#define CONSYS_MPU_REGION 26
#define CONSYS_APC0 0x00b6da28U
#define CONSYS_APC1 0x00b6db6dU

struct consys_memory {
	u64 base;
	u64 size;
	u32 original[32][4];
	u32 programmed[32][4];
	u32 restored[32][4];
	bool before_valid;
	bool programmed_valid;
	bool restored_valid;
	u32 last_remap[2];
	u32 saved_remap[2];
	bool mpu_dirty;
	bool remap_dirty[2];
};

static const u32 remap_offsets[] = { 0x380, 0x388 };
static const u32 remap_masks[] = { 0x00000fff, 0x0fff0000 };

#endif
