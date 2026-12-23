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

/* Persistent MCU runtime lease. Consumer must stop its IRQ/work/transport/DMA
 * before stop. Never mix with get/put. Accessors serialize against power-off;
 * no raw mapped pointer escapes the owner. Firmware files use fixed descriptors.
 */
int rephone_consys_session_start(void);
int rephone_consys_session_stop(void);
int rephone_consys_session_state(void);

/* Cached identity sampled by the owner during this live firmware lease. */
int rephone_consys_identity(u32 *ip, u32 *hw, u32 *fw);
int rephone_consys_msbc(const u8 tx[180], u8 rx[180]);
int rephone_consys_memory_read(u32 offset, void *data, size_t size);
int rephone_consys_memory_write(u32 offset, const void *data, size_t size);

struct device;

/* Single WLAN borrower of the parent's AP1MiB register aperture. The borrower
 * pins the parent module and device link until put; access is legal only while
 * its WMT firmware/function lease is active. This does not grant DMA access.
 */
int rephone_consys_mmio_get(struct device *consumer, void __iomem **base, size_t *size);
int rephone_consys_mmio_put(struct device *consumer);

/* Host DMA is a separate permission lease. Arm precedes engine enable;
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
