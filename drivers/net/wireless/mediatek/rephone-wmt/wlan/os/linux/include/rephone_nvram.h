/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _REPHONE_NVRAM_H
#define _REPHONE_NVRAM_H
#include <linux/types.h>

/* Rephone's audited CONNAC1x record, not the newer three-byte fragment tags.
 * Interpret only framing; factory calibration values remain opaque/unchanged.
 */
static inline bool rephone_nvram_valid(const unsigned char *data,
                                      unsigned long length)
{
	unsigned long pos = 256;
	unsigned int tag = 0;

	if (!data || length != 2048 || (data[4] & 1) ||
	    !(data[4] | data[5] | data[6] | data[7] | data[8] | data[9]))
		return false;
	while (pos + 2 <= length) {
		unsigned int id = data[pos], size = data[pos + 1];

		if (!id && !size) {
			if (tag != 10)
				return false;
			for (; pos < length; pos++)
				if (data[pos])
					return false;
			return true;
		}
		if (!size || id != tag || tag >= 10 || size > length - pos - 2)
			return false;
		pos += 2 + size;
		tag++;
	}
	return false;
}
#endif
