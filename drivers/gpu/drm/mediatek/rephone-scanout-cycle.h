/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __REPHONE_SCANOUT_CYCLE_H
#define __REPHONE_SCANOUT_CYCLE_H

/* Private, builtin diagnostic interface; no generic display ABI. */
enum rephone_scanout_operation {
	REPHONE_SCANOUT_CAPTURE,
	REPHONE_SCANOUT_STOP_MEMORY,
	REPHONE_SCANOUT_STOP_INHERITED,
	REPHONE_SCANOUT_STOP_ENGINE,
	REPHONE_SCANOUT_RESTORE_ENGINE,
	REPHONE_SCANOUT_RESTORE_MEMORY,
	REPHONE_SCANOUT_VERIFY,
};

struct rephone_scanout_context {
	u32 enable, source, ext, datapath, roi, size1;
	u32 addr[4], pitch[4], rdma_enable[4];
	u32 con[4], src_size[4], offset[4], clip[4], tile[4];
	u32 sta, flow, debug[4], counters[4];
	unsigned int layers;
	bool captured;
	bool memory_changed, engine_changed;
};

struct rephone_scanout_cycle_test {
	bool attempted, restored, drained;
	int result, stage;
	u32 larb_before, larb_stopped, larb_after;
	u64 stopped_ns, restored_ns;
	struct rephone_scanout_context before[3], stopped[3], after[3];
};

/* Caller retains allocation until a later guarded drain and restore complete. */
struct rephone_scanout_buffer {
	u64 address, size;
	/* Sticky: a later rejected operation must not erase prior exposure. */
	bool touched;
};

#ifdef CONFIG_DRM_REPHONE_DMA_SCANOUT_TEST
struct rephone_dma_scanout_test {
	struct rephone_scanout_cycle_test cycles[2];
	struct rephone_scanout_buffer submit, restore;
	struct device *owner;
	void *cpu;
	bool attempted, allocated, shown, restored, freed, retained;
	bool translated, mapping_checked;
	phys_addr_t first_physical;
	size_t granules_checked;
	int result;
};
#endif

int mtk_ovl_rephone_set_buffer(struct device *dev, struct rephone_scanout_context *context,
			     struct rephone_scanout_buffer *buffer);
int mtk_ovl_rephone_operation(struct device *dev, enum rephone_scanout_operation op,
			     struct rephone_scanout_context *context);
int mtk_rdma_rephone_operation(struct device *dev, enum rephone_scanout_operation op,
			      struct rephone_scanout_context *context);
int rephone_larb_cycle_status(struct device *dev, u32 *status);

#endif
