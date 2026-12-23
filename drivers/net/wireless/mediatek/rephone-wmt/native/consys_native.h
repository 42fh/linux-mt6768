/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_CONSYS_NATIVE_H
#define REPHONE_CONSYS_NATIVE_H

#include <linux/types.h>

struct device;

/*
 * Exclusive board-local resource lease. This API keeps MCU reset asserted.
 * WMT must not invoke its legacy platform/MMIO owner alongside this provider.
 */
int rephone_consys_get(void);
int rephone_consys_put(void);
int rephone_consys_memory_info(phys_addr_t *base, u64 *size);

/*
 * A consumer must stop IRQs, work, transport and DMA before ending a
 * firmware session. Never mix sessions with get/put. The memory accessors
 * serialize against power-off and keep the raw mapping private.
 */
int rephone_consys_session_start(void);
int rephone_consys_session_stop(void);
int rephone_consys_session_state(void);

/* Cached identity sampled by the owner during this live firmware lease. */
int rephone_consys_identity(u32 *ip, u32 *hw, u32 *fw);
int rephone_consys_msbc(const u8 tx[180], u8 rx[180]);
int rephone_consys_memory_read(u32 offset, void *data, size_t size);
int rephone_consys_memory_write(u32 offset, const void *data, size_t size);

/*
 * A single WLAN client can borrow the parent's 1 MiB AP register aperture.
 * The borrower pins the parent module and device link until put. Access
 * requires an active WMT firmware and function lease.
 */
int rephone_consys_mmio_get(struct device *consumer, void __iomem **base, size_t *size);
int rephone_consys_mmio_put(struct device *consumer);

/*
 * Host DMA has a separate permission lease. Arm precedes engine enable and
 * quiesce follows engine disable while its registers are still accessible.
 * Put never reads a powered-down WLAN bank and refuses an armed engine.
 * On a staged MD1 boot, the first verified two-pool policy keeps this
 * provider loaded until reboot. Put still drops the WLAN DMA lease.
 */
int rephone_consys_wlan_dma_info(struct device *consumer, phys_addr_t *base, u64 *size);
int rephone_consys_wlan_dma_get(struct device *consumer);
int rephone_consys_wlan_dma_arm(struct device *consumer);
int rephone_consys_wlan_dma_quiesce(struct device *consumer);
int rephone_consys_wlan_dma_put(struct device *consumer);

#endif
