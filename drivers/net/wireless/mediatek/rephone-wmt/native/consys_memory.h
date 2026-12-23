/* SPDX-License-Identifier: GPL-2.0-only */
#include "consys_memory_types.h"

static int memory_validate(struct consys_memory *m, const u32 table[32][4])
{
	unsigned int r;
	u64 last;

	if (m->size != 0x400000 || m->base < 0x40000000 ||
	    m->base > 0xc0000000ULL - m->size || (m->base & 0xffffff))
		return -EINVAL;
	last = m->base + m->size - 1;
	for (r = 0; r < 32; r++) {
		u64 first = 0x40000000ULL + ((u64)table[r][0] << 16);
		u64 end = 0x40000000ULL + ((u64)table[r][1] << 16) + 0xffff;
		bool zero = !(table[r][0] | table[r][1] | table[r][2] | table[r][3]);

		if (r == CONSYS_MPU_REGION && !zero)
			return -EBUSY;
		if (zero)
			continue;
		if (table[r][0] > 0xffffff || table[r][1] > 0xffffff || end < first)
			return -EINVAL;
		if (first <= last && end >= m->base)
			return -EBUSY;
	}
	return 0;
}

static int memory_acquire(struct consys_native *d)
{
	struct consys_memory *m = &d->memory;
	u32 expected[32][4], actual[32][4], value;
	unsigned int i;
	int group, ret;

	if (m->mpu_dirty || m->remap_dirty[0] || m->remap_dirty[1])
		return -EBUSY;
	m->before_valid = m->programmed_valid = m->restored_valid = false;
	ret = native_mpu_read(m->original);
	if (ret)
		return ret;
	m->before_valid = true;
	if (d->retained) {
		if (memcmp(m->original, d->policy, sizeof(d->policy)))
			return -EIO;
	} else {
		ret = memory_validate(m, m->original);
		if (ret)
			return ret;
	}
	/* Snapshot both fields before the first write. */
	for (i = 0; i < 2; i++) {
		ret = native_remap_read(d, remap_offsets[i], &m->saved_remap[i]);
		if (ret)
			return ret;
	}
	memcpy(expected, m->original, sizeof(expected));
	expected[26][0] = (m->base - 0x40000000ULL) >> 16;
	expected[26][1] = (m->base + m->size - 1 - 0x40000000ULL) >> 16;
	expected[26][2] = CONSYS_APC0;
	expected[26][3] = CONSYS_APC1;
	m->mpu_dirty = true; /* A failed secure SET can still have taken effect. */
	for (group = 1; !d->retained && group >= 0; group--) {
		ret = native_mpu_set(m->base, m->base + m->size - 1,
				     group, group ? CONSYS_APC1 : CONSYS_APC0);
		if (ret)
			return ret;
	}
	ret = native_mpu_read(actual);
	if (ret)
		return ret;
	memcpy(m->programmed, actual, sizeof(actual));
	m->programmed_valid = true;
	if (memcmp(expected, actual, sizeof(actual)))
		return -EIO;
	for (i = 0; i < 2; i++) {
		u32 wanted = i ? 0x00100000 : (m->base >> 24) & 0xfff;

		m->remap_dirty[i] = true;
		ret = native_remap_update(d, remap_offsets[i], remap_masks[i], wanted);
		if (ret)
			return ret;
		ret = native_remap_read(d, remap_offsets[i], &value);
		if (ret)
			return ret;
		if ((value & remap_masks[i]) != wanted)
			return -EIO;
	}
	return 0;
}

static int memory_release(struct consys_native *d)
{
	struct consys_memory *m = &d->memory;
	u32 actual[32][4], value;
	int i, ret, first = 0;

	for (i = 1; i >= 0; i--) {
		if (!m->remap_dirty[i])
			continue;
		ret = native_remap_update(d, remap_offsets[i], remap_masks[i],
					  m->saved_remap[i] & remap_masks[i]);
		if (!ret)
			ret = native_remap_read(d, remap_offsets[i], &value);
		if (!ret && (value & remap_masks[i]) !=
		    (m->saved_remap[i] & remap_masks[i]))
			ret = -EIO;
		if (ret) {
			if (!first)
				first = ret;
		} else {
			m->remap_dirty[i] = false;
		}
	}
	if (!m->mpu_dirty)
		return first;
	if (d->retained) {
		ret = retained_verify(d, m->restored);
		if (!ret) {
			m->restored_valid = true;
			m->mpu_dirty = false;
		}
		return first ?: ret;
	}
	for (i = 1; i >= 0; i--) {
		/* Original region26 is required to be all-zero at acquisition. */
		ret = native_mpu_set(0x40000000ULL, 0x4000ffffULL, i, 0);
		if (ret && !first)
			first = ret;
	}
	ret = native_mpu_read(actual);
	if (!ret) {
		memcpy(m->restored, actual, sizeof(actual));
		m->restored_valid = true;
	}
	if (!ret && memcmp(actual, m->original, sizeof(actual)))
		ret = -EIO;
	if (ret) {
		if (!first)
			first = ret;
	} else {
		m->mpu_dirty = false;
	}
	return first;
}
