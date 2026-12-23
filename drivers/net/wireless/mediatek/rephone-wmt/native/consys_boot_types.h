/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_CONSYS_BOOT_TYPES_H
#define REPHONE_CONSYS_BOOT_TYPES_H

#define CONSYS_BOOT_REGS 5

struct consys_boot {
	u32 before[CONSYS_BOOT_REGS], programmed[CONSYS_BOOT_REGS];
	u32 after[CONSYS_BOOT_REGS], dirty;
	u32 ready_before, ready_after;
	unsigned int runs;
	int start_error, error;
	bool released, stopped;
};

#endif
