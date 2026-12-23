/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6358 full-mode selection follows MediaTek MT6768 mtk_clkbuf_hw.c
 * Copyright (C) MediaTek Inc. Host diagnostic adds readback/rollback gates.
 */
#define MD1_PMIC_CW23 0x7be
struct md1_pmic_clock_control {
	struct regmap *map;
	u32 before, after;
	bool touched;
};

static int md1_pmic_clock_begin(struct md1_pmic_clock_control *s)
{
	int ret;

	s->touched = false;
	ret = regmap_read(s->map, MD1_PMIC_CW23, &s->before);
	if (ret)
		return ret;
	s->touched = true; /* A failed bus write can have reached the PMIC. */
	ret = regmap_update_bits(s->map, MD1_PMIC_CW23, 1, 0);
	if (ret)
		return ret;
	ret = regmap_read(s->map, MD1_PMIC_CW23, &s->after);
	if (ret)
		return ret;
	return s->after == (s->before & ~1U) ? 0 : -EIO;
}

static int md1_pmic_clock_restore(struct md1_pmic_clock_control *s)
{
	u32 value;
	int ret;

	if (!s->touched)
		return 0;
	ret = regmap_update_bits(s->map, MD1_PMIC_CW23, 1, s->before & 1);
	if (ret)
		return ret;
	ret = regmap_read(s->map, MD1_PMIC_CW23, &value);
	if (ret)
		return ret;
	if ((value & 1) != (s->before & 1))
		return -EIO;
	s->touched = false;
	s->after = value;
	return 0;
}
