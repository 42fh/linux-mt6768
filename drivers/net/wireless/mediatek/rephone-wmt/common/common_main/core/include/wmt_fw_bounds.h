/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _WMT_FW_BOUNDS_H
#define _WMT_FW_BOUNDS_H
#include <linux/types.h>

/* Subtraction avoids overflow; an empty firmware transfer is never valid. */
static inline bool wmt_fw_range_valid(unsigned long long window,
                                     unsigned long long offset,
                                     unsigned long long length)
{
	return length && offset < window && length <= window - offset;
}
#endif
