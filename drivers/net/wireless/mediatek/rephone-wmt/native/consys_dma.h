/* SPDX-License-Identifier: GPL-2.0-only */
#include "consys_dma_types.h"

static int dma_permission_validate(struct consys_native *d, const u32 table[32][4])
{
	struct consys_dma *m = &d->dma;
	unsigned int r;
	u64 last;

	if (m->size != SZ_4M || m->base < 0x40000000ULL || m->base > 0xc0000000ULL - m->size ||
	    !IS_ALIGNED(m->base, SZ_64K))
		return -EINVAL;
	last = m->base + m->size - 1;
	if (m->base < d->memory.base + d->memory.size && last >= d->memory.base)
		return -EINVAL;
	for (r = 0; r < 32; r++) {
		u64 first = 0x40000000ULL + ((u64)table[r][0] << 16);
		u64 end = 0x40000000ULL + ((u64)table[r][1] << 16) + 0xffff;
		bool zero = !(table[r][0] | table[r][1] | table[r][2] | table[r][3]);

		if (r == CONSYS_DMA_MPU_REGION && !zero)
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

static int dma_permission_acquire(struct consys_native *d)
{
	struct consys_dma *m = &d->dma;
	u32 expected[32][4];
	int group, ret;

	if (!m->size)
		return -EOPNOTSUPP;
	if (m->dirty || d->wlan_dma_active)
		return -EBUSY;
	m->before_valid = false;
	m->programmed_valid = false;
	m->after_valid = false;
	ret = native_mpu_read(m->before);
	if (ret)
		return ret;
	m->before_valid = true;
	if (d->retained) {
		if (memcmp(m->before, d->policy, sizeof(d->policy)))
			return -EIO;
		memcpy(m->programmed, m->before, sizeof(m->before));
		m->programmed_valid = true;
		m->dirty = true;
		return 0;
	}
	if (d->staged && (!d->memory.programmed_valid || !d->memory.mpu_dirty ||
			  memcmp(m->before, d->memory.programmed, sizeof(m->before))))
		return -EIO;
	ret = dma_permission_validate(d, m->before);
	if (ret)
		return ret;
	memcpy(expected, m->before, sizeof(expected));
	expected[27][0] = (m->base - 0x40000000ULL) >> 16;
	expected[27][1] = (m->base + m->size - 1 - 0x40000000ULL) >> 16;
	expected[27][2] = CONSYS_APC0;
	expected[27][3] = CONSYS_APC1;
	m->dirty = true; /* Secure errors do not prove no partial write. */
	for (group = 1; group >= 0; group--) {
		ret = native_dma_mpu_set(m->base, m->base + m->size - 1, group,
					 group ? CONSYS_APC1 : CONSYS_APC0);
		if (ret)
			return ret;
	}
	ret = native_mpu_read(m->programmed);
	if (ret)
		return ret;
	m->programmed_valid = true;
	if (memcmp(expected, m->programmed, sizeof(expected)))
		return -EIO;
	if (d->staged) {
		memcpy(d->policy, expected, sizeof(expected));
		d->retained = true;
		dev_info(d->dev,
			 "Retaining CONSYS MPU protections and owner for MD1 until reboot\n");
	}
	return 0;
}

/* Caller must hold MCU reset with no prior DMA, or prove all WLAN DMA quiescent.
 * This private routine is not a shortcut around the live client's stop protocol.
 */
static int dma_permission_restore(struct consys_native *d)
{
	struct consys_dma *m = &d->dma;
	int group, ret, first = 0;

	if (d->wlan_dma_active)
		return -EBUSY;
	if (!m->dirty)
		return 0;
	if (d->retained) {
		ret = retained_verify(d, m->after);
		if (!ret) {
			m->after_valid = true;
			m->dirty = false;
		}
		return ret;
	}
	for (group = 1; group >= 0; group--) {
		ret = native_dma_mpu_set(0x40000000ULL, 0x4000ffffULL, group, 0);
		if (ret && !first)
			first = ret;
	}
	ret = native_mpu_read(m->after);
	if (!ret) {
		m->after_valid = true;
		if (memcmp(m->before, m->after, sizeof(m->before)))
			ret = -EIO;
	}
	if (ret && !first)
		first = ret;
	if (!first)
		m->dirty = false;
	return first;
}
