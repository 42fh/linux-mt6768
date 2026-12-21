/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_VDEC_CORE_H
#define MT6768_VDEC_CORE_H

#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/platform_device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fh.h>

struct geometry {
	u32 w, h;
};

/* The allocation size belongs to the mapping, not the current request. */
struct vdec_pool {
	struct sg_table *arena;
	u8 *cpu;
	dma_addr_t dma;
	size_t bytes;
};

struct vdec_ctx {
	struct v4l2_fh handle;
	struct v4l2_ctrl_handler controls;
	struct work_struct job;
	unsigned int sequence_id;
	u32 serial;
	u32 colorspace, xfer_func, quantization, ycbcr_enc;
	struct geometry coded;
	u32 coded_height;
	bool tiled, nv12;
	bool allocated;
	u8 *packet;
	struct vdec_pool pool;
	struct vp9_store *vp9;
};

/*
 * One engine, serialized by the decoder scheduler and codec owner.
 * The IRQ cookie must outlive a file close after an uncertain drain.
 */
struct vdec_hw {
	struct platform_device *pdev;
	void __iomem *base;
	void __iomem *larb;
	struct regmap *clocks;
	struct iommu_domain *domain;
	struct completion done;
	int irq;
	unsigned int irqs;
	u32 gate;
	void (*snapshot)(void __iomem *base);
};

struct vdec_ops {
	int (*prepare)(struct vdec_ctx *ctx);
	void (*snapshot)(void __iomem *base);
	int (*run)(struct vdec_ctx *ctx);
	bool (*issued)(void);
	bool (*drained)(void);
	int (*finish)(struct vdec_ctx *ctx);
};

bool vdec_busy(void);
bool vdec_pending(void);
int vdec_command(void __iomem *b, u32 offset, const u32 *misc,
		 bool (*status)(void __iomem *b));

extern struct vdec_hw vdec;
extern unsigned int vdec_retained;
int vdec_bind(struct platform_device *pdev);
bool vdec_open_allowed(void);
int vdec_execute(struct vdec_ctx *ctx, size_t bytes, const struct vdec_ops *ops);
int vdec_pool_release(struct vdec_ctx *ctx);

#endif
