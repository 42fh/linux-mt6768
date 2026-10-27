/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_CONSYS_NATIVE_H
#define REPHONE_CONSYS_NATIVE_H
#include <linux/types.h>
/* Exclusive board-local resource lease. MCU reset is never released by this API.
 * WMT must not invoke its legacy platform/MMIO owner alongside this provider.
 */
int rephone_consys_get(void);
int rephone_consys_put(void);
int rephone_consys_memory_info(phys_addr_t *base, u64 *size);
#endif
