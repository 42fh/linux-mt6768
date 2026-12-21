/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6768_CODEC_DMA_H
#define MT6768_CODEC_DMA_H

#include <linux/mutex.h>

/*
 * Hardware transactions and pool cleanup take codec_lock first.
 * Queue mappings take only the IOVA lock. Never acquire codec_lock
 * or a V4L2 queue lock while holding the IOVA lock.
 */
extern struct mutex rephone_codec_iova_lock;
const struct vb2_mem_ops *rephone_codec_memops(void);

#endif
