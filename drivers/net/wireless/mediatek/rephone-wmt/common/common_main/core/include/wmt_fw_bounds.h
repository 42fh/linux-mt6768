/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _WMT_FW_BOUNDS_H
#define _WMT_FW_BOUNDS_H
#include <linux/types.h>

#ifdef REPHONE_NATIVE_CONSYS
#include <linux/string.h>
#include <linux/unaligned.h>

#define WMT_NATIVE_MCU_IMAGE "rephone/soc1_0_patch_mcu_1a_1_hdr.bin"

static inline bool wmt_native_patch_valid(const u8 *data, size_t size)
{
	/* A 28-byte header and two checksum bytes must precede the payload. */
	return size > 30 && size <= 0x7000 && !memcmp(data + 16, "ALPS", 4) &&
	       get_unaligned_be16(data + 20) == 0x8a00 &&
	       get_unaligned_be16(data + 22) == 0x8a00 &&
	       get_unaligned_le32(data + 24) == 0x0001c011;
}
#endif

/* Subtraction avoids overflow; an empty firmware transfer is never valid. */
static inline bool wmt_fw_range_valid(unsigned long long window,
                                     unsigned long long offset,
                                     unsigned long long length)
{
	return length && offset < window && length <= window - offset;
}
#endif
