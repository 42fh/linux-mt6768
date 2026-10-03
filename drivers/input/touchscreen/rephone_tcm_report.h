/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_TCM_REPORT_H
#define REPHONE_TCM_REPORT_H

#include <linux/errno.h>

#define REPHONE_TCM_SLOTS 10

struct rephone_tcm_contact {
	unsigned int slot;
	unsigned int classification;
	unsigned int x;
	unsigned int y;
	unsigned int pressure;
	unsigned int width_x;
	unsigned int width_y;
};

struct rephone_tcm_frame {
	unsigned int count;
	struct rephone_tcm_contact contacts[REPHONE_TCM_SLOTS];
};

/* The exact TD4321-12.0.13 layout observed on this board, not a generic parser. */
static inline int rephone_tcm_decode(const unsigned char *data, unsigned int len,
				     struct rephone_tcm_frame *frame)
{
	unsigned int pos, used = 0, count = 0;

	frame->count = 0;
	if (!len || (len - 1) % 11 || (len - 1) / 11 > REPHONE_TCM_SLOTS)
		return -EPROTO;
	for (pos = 1; pos < len; pos += 11) {
		struct rephone_tcm_contact *c = &frame->contacts[count];
		unsigned int xy = data[pos + 1] | data[pos + 2] << 8 |
				  data[pos + 3] << 16;

		c->slot = data[pos] & 15;
		c->classification = data[pos] >> 4;
		c->x = xy & 4095;
		c->y = xy >> 12;
		c->pressure = data[pos + 4];
		c->width_x = data[pos + 5];
		c->width_y = data[pos + 6];
		if (c->slot >= REPHONE_TCM_SLOTS || used & (1U << c->slot) ||
		    ((c->classification == 1 || c->classification == 2) &&
		     (c->x > 1079 || c->y > 2339)))
			return -EPROTO;
		used |= 1U << c->slot;
		count++;
	}
	frame->count = count;
	return 0;
}

#endif
