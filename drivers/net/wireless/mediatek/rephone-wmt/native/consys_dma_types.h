/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_CONSYS_DMA_TYPES_H
#define REPHONE_CONSYS_DMA_TYPES_H

/* Separate host-DMA permission lease. Never cover ordinary kernel allocations. */
#define CONSYS_DMA_MPU_REGION 27

struct consys_dma {
	u64 base;
	u64 size;
	u32 before[32][4];
	u32 programmed[32][4];
	u32 after[32][4];
	bool before_valid;
	bool programmed_valid;
	bool after_valid;
	bool dirty;
	bool armed;
	unsigned int tests;
	int error;
};

#endif
