/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_VDEC_VP9_POOL_H
#define MT6768_VDEC_VP9_POOL_H

#include <linux/array_size.h>
#include "vdec-vp9-frame.h"

/* Fixed 720p layout from the MT6768 rotation trial. Offsets in bytes.
 * Keep eight private CPU copies. The device sees only three references.
 */
enum {
	VP9_INPUT = SZ_4K,
	VP9_PRIOR = VP9_INPUT + 2 * SZ_64K,
	VP9_PICTURE = 1280 * 768 * 3 / 2,
	VP9_VISIBLE = 1280 * 720 * 3 / 2,
	VP9_STRIDE = VP9_PICTURE + SZ_4K,
	VP9_AUX = VP9_PRIOR + 3 * VP9_STRIDE + SZ_4K,
	VP9_SURFACE = VP9_AUX + SZ_32K + SZ_4K,
	VP9_MOTION = VP9_SURFACE + VP9_PICTURE + 2 * SZ_4K,
	VP9_LARGE = VP9_MOTION + 20 * 61 * SZ_4K + SZ_4K,
	VP9_SMALL = VP9_LARGE + 31 * SZ_4K,
	VP9_BYTES = VP9_SMALL + 32 * SZ_4K,
};

struct vp9_store {
	struct vp9_slots slots;
	u8 picture[8][VP9_PICTURE];
};

static const u32 vp9_guards[] = {
	0, VP9_PRIOR + VP9_PICTURE, VP9_PRIOR + VP9_STRIDE + VP9_PICTURE,
	VP9_PRIOR + 2 * VP9_STRIDE + VP9_PICTURE, VP9_AUX - SZ_4K,
	VP9_SURFACE - SZ_4K, VP9_MOTION - SZ_4K, VP9_LARGE - SZ_4K,
	VP9_SMALL - SZ_4K, VP9_BYTES - SZ_4K,
};

/* Call after parsing against store->slots. Invalidate before any command.
 * Only a successful finish makes the next inter request admissible.
 */
static inline int vp9_stage(struct vp9_store *store, const struct vp9_packet *pkt,
			    const u8 *data, u32 len, u8 *pool, size_t bytes)
{
	bool ready = store->slots.ready;
	unsigned int i;

	store->slots.ready = false;
	if (bytes != VP9_BYTES || len < 24 || len > SZ_64K - 512 ||
	    (pkt->prefix != 18 && pkt->prefix != 13) || !pkt->refs.refresh ||
	    (pkt->prefix == 18 && pkt->refs.refresh != 0xff))
		return -EINVAL;
	memset(pool, 0, bytes);
	for (i = 0; i < ARRAY_SIZE(vp9_guards); i++)
		memset(pool + vp9_guards[i], 0xa5, SZ_4K);
	memcpy(pool + VP9_INPUT, data, len);
	if (pkt->prefix == 13) {
		for (i = 0; i < 3; i++) {
			u8 slot = pkt->refs.index[i];

			if (!ready || slot >= 8)
				return -EINVAL;
			memcpy(pool + VP9_PRIOR + i * VP9_STRIDE,
			       store->picture[slot], VP9_PICTURE);
		}
	}
	return 0;
}

/* The caller has stopped the engine and synchronized the DMA mapping.
 * Match the hardware trial's untouched ranges, including the MV tail.
 * Use the same parsed packet and private input copy as vp9_stage().
 */
static inline int vp9_check_pool(const struct vp9_store *store, const struct vp9_packet *pkt,
				 const u8 *data, u32 len, const u8 *pool)
{
	unsigned int i;

	if (len < 24 || len > SZ_64K - 512)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(vp9_guards); i++)
		if (memchr_inv(pool + vp9_guards[i], 0xa5, SZ_4K))
			return -EIO;
	if (memcmp(pool + VP9_INPUT, data, len) ||
	    memchr_inv(pool + VP9_INPUT + len, 0, VP9_PRIOR - VP9_INPUT - len) ||
	    memchr_inv(pool + VP9_AUX, 0, SZ_32K) ||
	    memchr_inv(pool + VP9_SURFACE + VP9_PICTURE, 0, SZ_4K) ||
	    memchr_inv(pool + VP9_MOTION + 278784, 0,
		       VP9_LARGE - SZ_4K - VP9_MOTION - 278784) ||
	    memchr_inv(pool + VP9_LARGE, 0, VP9_SMALL - SZ_4K - VP9_LARGE) ||
	    memchr_inv(pool + VP9_SMALL, 0, VP9_BYTES - SZ_4K - VP9_SMALL))
		return -EIO;
	for (i = 0; i < 3; i++) {
		const u8 *src = pool + VP9_PRIOR + i * VP9_STRIDE;

		if (pkt->prefix == 13) {
			u8 slot = pkt->refs.index[i];

			if (slot >= 8 || memcmp(src, store->picture[slot], VP9_PICTURE))
				return -EIO;
		} else if (memchr_inv(src, 0, VP9_PICTURE)) {
			return -EIO;
		}
	}
	return 0;
}

/* Called only after all checks pass. Preserve the padded MM21 references
 * even if userspace requeues a visible NV12 capture buffer immediately.
 */
static inline void vp9_publish(struct vp9_store *store, const struct vp9_packet *pkt,
			       u64 ts, const u8 *pool, u8 *dst)
{
	const u8 *src = pool + VP9_SURFACE;
	unsigned int i, row, x, line;

	for (i = 0; i < 8; i++)
		if (pkt->refs.refresh & (1U << i))
			memcpy(store->picture[i], src, VP9_PICTURE);

	for (i = 0; i < 2; i++) {
		unsigned int height = 32 >> i;

		for (row = 0; row < 24 * height; row += height)
			for (x = 0; x < 1280; x += 16)
				for (line = 0; line < height; line++, src += 16)
					if (row + line < (720U >> i))
						memcpy(dst + (row + line) * 1280 + x, src, 16);
		dst += 1280 * (720U >> i);
	}
	vp9_commit_refs(&store->slots, &pkt->refs, ts);
}
#endif
