// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/mailbox_controller.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/soc/mediatek/mtk-mmsys.h>
#include <linux/soc/mediatek/mtk-mutex.h>

#include <asm/barrier.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/drm_drv.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_drm_drv.h"
#include "mtk_plane.h"

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
struct mtk_crtc_buffer {
	struct drm_gem_object *active;
	struct drm_gem_object *pending;
	bool updated;
};

/* The channel, packet and its backing must outlive a failed hardware stop. */
struct mtk_crtc_cmdq {
	struct cmdq_client client;
	struct cmdq_pkt pkt;
	struct mtk_crtc *crtc;
	struct drm_atomic_commit *retained;
	struct mtk_crtc_buffer buffers[];
};
#endif

/*
 * struct mtk_crtc - MediaTek specific crtc structure.
 * @base: crtc object.
 * @enabled: records whether crtc_enable succeeded
 * @planes: array of 4 drm_plane structures, one for each overlay plane
 * @pending_planes: whether any plane has pending changes to be applied
 * @mmsys_dev: pointer to the mmsys device for configuration registers
 * @mutex: handle to one of the ten disp_mutex streams
 * @ddp_comp_nr: number of components in ddp_comp
 * @ddp_comp: array of pointers the mtk_ddp_comp structures used by this crtc
 *
 * TODO: Needs update: this header is missing a bunch of member descriptions.
 */
struct mtk_crtc {
	struct drm_crtc			base;
	bool				enabled;
	bool				native_stopping;
	/* Failed native DMA drain: retain old framebuffer backing until reboot. */
	struct drm_atomic_commit	*failed_commit;

	bool				sync_cmdq_vblank;
	u64				cmdq_submit_seq;
	bool				pending_needs_vblank;
	struct drm_pending_vblank_event	*event;

	struct drm_plane		*planes;
	unsigned int			layer_nr;
	bool				pending_planes;
	bool				pending_async_planes;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct mtk_crtc_cmdq		*cmdq;
	bool				cmdq_needs_flush;
	u32				cmdq_event;
	struct mtk_crtc_buffer		*cmdq_buffers;
	bool				cmdq_submitted;
	/* Only the callback or a rejected send ends a pending packet. */
	int				cmdq_status;
	u32				cmdq_vblank_cnt;
	wait_queue_head_t		cb_blocking_queue;
#endif

	struct device			*mmsys_dev;
	struct mtk_drm_private		*mmsys_priv;
	struct device			*dma_dev;
	struct mtk_mutex		*mutex;
	struct icc_path			**icc_paths;
	u32				*icc_bw;
	unsigned int			ddp_comp_nr;
	unsigned int			num_conn_routes;
	const struct mtk_drm_route	*conn_routes;

	/* lock for display hardware access */
	struct mutex			hw_lock;
	bool				config_updating;
	/* lock for config_updating to cmd buffer */
	spinlock_t			config_lock;

	struct mtk_ddp_comp		*ddp_comp[];
};

struct mtk_crtc_state {
	struct drm_crtc_state		base;

	bool				pending_config;
	unsigned int			pending_width;
	unsigned int			pending_height;
	unsigned int			pending_vrefresh;
};

static inline struct mtk_crtc *to_mtk_crtc(struct drm_crtc *c)
{
	return container_of(c, struct mtk_crtc, base);
}

static inline struct mtk_crtc_state *to_mtk_crtc_state(struct drm_crtc_state *s)
{
	return container_of(s, struct mtk_crtc_state, base);
}

static void mtk_crtc_finish_page_flip(struct mtk_crtc *mtk_crtc, bool cmdq)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (mtk_crtc->event) {
		/*
		 * MT6768 CMDQ waits for frame completion. Its IRQ can beat
		 * OVL to event_lock. If the count hasn't advanced since
		 * submission, hand the event and its reference to DRM for
		 * that pending vblank. Otherwise report it immediately.
		 */
		if (cmdq && mtk_crtc->sync_cmdq_vblank && !READ_ONCE(mtk_crtc->native_stopping) &&
		    drm_crtc_vblank_count(crtc) == READ_ONCE(mtk_crtc->cmdq_submit_seq)) {
			drm_crtc_arm_vblank_event(crtc, mtk_crtc->event);
		} else {
			drm_crtc_send_vblank_event(crtc, mtk_crtc->event);
			drm_crtc_vblank_put(crtc);
		}
		mtk_crtc->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void mtk_drm_finish_page_flip(struct mtk_crtc *mtk_crtc)
{
	unsigned long flags;

	drm_crtc_handle_vblank(&mtk_crtc->base);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq)
		return;
#endif

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	if (!mtk_crtc->config_updating && mtk_crtc->pending_needs_vblank) {
		mtk_crtc_finish_page_flip(mtk_crtc, false);
		mtk_crtc->pending_needs_vblank = false;
	}
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
}

static struct drm_crtc_state *mtk_crtc_create_state(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state;

	state = kzalloc_obj(*state);
	if (!state)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_crtc_state_init(&state->base, crtc);

	return &state->base;
}

static struct drm_crtc_state *mtk_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state;

	state = kmalloc_obj(*state);
	if (!state)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(crtc, &state->base);

	WARN_ON(state->base.crtc != crtc);
	state->base.crtc = crtc;
	state->pending_config = false;

	return &state->base;
}

static void mtk_crtc_destroy_state(struct drm_crtc *crtc,
				   struct drm_crtc_state *state)
{
	__drm_atomic_helper_crtc_destroy_state(state);
	kfree(to_mtk_crtc_state(state));
}

static enum drm_mode_status
mtk_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *mode)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	enum drm_mode_status status = MODE_OK;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		status = mtk_ddp_comp_mode_valid(mtk_crtc->ddp_comp[i], mode);
		if (status != MODE_OK)
			break;
	}
	return status;
}

static bool mtk_crtc_mode_fixup(struct drm_crtc *crtc,
				const struct drm_display_mode *mode,
				struct drm_display_mode *adjusted_mode)
{
	/* Nothing to do here, but this callback is mandatory. */
	return true;
}

static void mtk_crtc_mode_set_nofb(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state = to_mtk_crtc_state(crtc->state);

	state->pending_width = crtc->mode.hdisplay;
	state->pending_height = crtc->mode.vdisplay;
	state->pending_vrefresh = drm_mode_vrefresh(&crtc->mode);
	wmb();	/* Make sure the above parameters are set before update */
	state->pending_config = true;
}

static int mtk_crtc_ddp_clk_enable(struct mtk_crtc *mtk_crtc)
{
	struct drm_device *dev = mtk_crtc->base.dev;
	int ret;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		ret = mtk_ddp_comp_clk_enable(mtk_crtc->ddp_comp[i]);
		if (ret) {
			drm_err(dev, "Failed to enable clock %d: %d\n", i, ret);
			goto err;
		}
	}

	return 0;
err:
	while (--i >= 0)
		mtk_ddp_comp_clk_disable(mtk_crtc->ddp_comp[i]);
	return ret;
}

static void mtk_crtc_ddp_clk_disable(struct mtk_crtc *mtk_crtc)
{
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		mtk_ddp_comp_clk_disable(mtk_crtc->ddp_comp[i]);
}

static
struct mtk_ddp_comp *mtk_ddp_comp_for_plane(struct drm_crtc *crtc,
					    struct drm_plane *plane,
					    unsigned int *local_layer)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp;
	int i, count = 0;
	unsigned int local_index = plane - mtk_crtc->planes;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		comp = mtk_crtc->ddp_comp[i];
		if (local_index < (count + mtk_ddp_comp_layer_nr(comp))) {
			*local_layer = local_index - count;
			return comp;
		}
		count += mtk_ddp_comp_layer_nr(comp);
	}

	WARN(1, "Failed to find component for plane %d\n", plane->index);
	return NULL;
}

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
static void mtk_crtc_clear_pending(struct mtk_crtc *mtk_crtc)
{
	struct mtk_crtc_state *state;
	unsigned int i;

	state = to_mtk_crtc_state(mtk_crtc->base.state);
	state->pending_config = false;

	if (mtk_crtc->pending_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			plane_state->pending.config = false;
		}
		mtk_crtc->pending_planes = false;
	}

	if (mtk_crtc->pending_async_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			plane_state->pending.async_config = false;
		}
		mtk_crtc->pending_async_planes = false;
	}
}

static void ddp_cmdq_cb(struct mbox_client *cl, void *mssg)
{
	struct cmdq_cb_data *data = mssg;
	struct mtk_crtc_cmdq *cmdq = container_of(cl, struct mtk_crtc_cmdq, client.client);
	struct mtk_crtc *mtk_crtc = cmdq->crtc;
	unsigned long flags;
	bool completed;

	/* release GCE HW usage and start autosuspend */
	pm_runtime_mark_last_busy(cmdq->client.chan->mbox->dev);
	pm_runtime_put_autosuspend(cmdq->client.chan->mbox->dev);

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	completed = data->sta >= 0 && !READ_ONCE(mtk_crtc->native_stopping);
	if (completed && !mtk_crtc->config_updating && !mtk_crtc->cmdq_buffers)
		mtk_crtc_clear_pending(mtk_crtc);

	/* Even an aborted packet has returned ownership to the client. */
	if (mtk_crtc->pending_needs_vblank) {
		mtk_crtc_finish_page_flip(mtk_crtc, completed);
		mtk_crtc->pending_needs_vblank = false;
	}

	mtk_crtc->cmdq_vblank_cnt = 0;
	WRITE_ONCE(mtk_crtc->cmdq_status, data->sta);
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
	wake_up(&mtk_crtc->cb_blocking_queue);
}
#endif

static int mtk_crtc_ddp_hw_init(struct mtk_crtc *mtk_crtc)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct drm_connector *connector;
	struct drm_encoder *encoder;
	struct drm_connector_list_iter conn_iter;
	struct drm_device *dev = mtk_crtc->base.dev;
	unsigned int width, height, vrefresh, bpc = MTK_MAX_BPC;
	int ret;
	int i;

	if (WARN_ON(!crtc->state))
		return -EINVAL;

	width = crtc->state->adjusted_mode.hdisplay;
	height = crtc->state->adjusted_mode.vdisplay;
	vrefresh = drm_mode_vrefresh(&crtc->state->adjusted_mode);

	drm_for_each_encoder(encoder, crtc->dev) {
		if (encoder->crtc != crtc)
			continue;

		drm_connector_list_iter_begin(crtc->dev, &conn_iter);
		drm_for_each_connector_iter(connector, &conn_iter) {
			if (connector->encoder != encoder)
				continue;
			if (connector->display_info.bpc != 0 &&
			    bpc > connector->display_info.bpc)
				bpc = connector->display_info.bpc;
		}
		drm_connector_list_iter_end(&conn_iter);
	}

	ret = pm_runtime_resume_and_get(crtc->dev->dev);
	if (ret < 0) {
		drm_err(dev, "Failed to enable power domain: %d\n", ret);
		return ret;
	}

	ret = mtk_mutex_prepare(mtk_crtc->mutex);
	if (ret < 0) {
		drm_err(dev, "Failed to enable mutex clock: %d\n", ret);
		goto err_pm_runtime_put;
	}

	ret = mtk_crtc_ddp_clk_enable(mtk_crtc);
	if (ret < 0) {
		drm_err(dev, "Failed to enable component clocks: %d\n", ret);
		goto err_mutex_unprepare;
	}

	/* No native route, mutex membership or configuration writes before handoff. */
	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		ret = mtk_ddp_comp_handoff(mtk_crtc->ddp_comp[i]);
		if (ret)
			goto err_disable_clocks;
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr - 1; i++) {
		if (!mtk_ddp_comp_connect(mtk_crtc->ddp_comp[i], mtk_crtc->mmsys_dev,
					  mtk_crtc->ddp_comp[i + 1]->id))
			mtk_mmsys_ddp_connect(mtk_crtc->mmsys_dev,
					      mtk_crtc->ddp_comp[i]->id,
					      mtk_crtc->ddp_comp[i + 1]->id);
		if (!mtk_ddp_comp_add(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
			mtk_mutex_add_comp(mtk_crtc->mutex,
					   mtk_crtc->ddp_comp[i]->id);
	}
	if (!mtk_ddp_comp_add(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
		mtk_mutex_add_comp(mtk_crtc->mutex, mtk_crtc->ddp_comp[i]->id);
	mtk_mutex_enable(mtk_crtc->mutex);

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

		if (i == 1)
			mtk_ddp_comp_bgclr_in_on(comp);

		mtk_ddp_comp_config(comp, width, height, vrefresh, bpc, NULL);
		ret = mtk_ddp_comp_start(comp);
		if (ret) {
			drm_err(dev, "Failed to start component %d: %d\n", comp->id, ret);
			goto err_stop_components;
		}
	}

	/* Initially configure all planes */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;
		struct mtk_ddp_comp *comp;
		unsigned int local_layer;

		plane_state = to_mtk_plane_state(plane->state);

		/* should not enable layer before crtc enabled */
		plane_state->pending.enable = false;
		comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);
		if (comp)
			mtk_ddp_comp_layer_config(comp, local_layer,
						  plane_state, NULL);
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		ret = mtk_ddp_comp_handoff_complete(mtk_crtc->ddp_comp[i]);
		if (ret)
			goto err_stop_all_components;
	}

	return 0;

err_stop_all_components:
	i = mtk_crtc->ddp_comp_nr;
	goto err_stop_started;
err_stop_components:
	/* The failing component owns its partial-start cleanup. */
	if (i == 1)
		mtk_ddp_comp_bgclr_in_off(mtk_crtc->ddp_comp[i]);
err_stop_started:
	while (--i >= 0) {
		mtk_ddp_comp_stop(mtk_crtc->ddp_comp[i]);
		if (i == 1)
			mtk_ddp_comp_bgclr_in_off(mtk_crtc->ddp_comp[i]);
	}
	mtk_mutex_disable(mtk_crtc->mutex);
	for (i = 0; i < mtk_crtc->ddp_comp_nr - 1; i++)
		if (!mtk_ddp_comp_disconnect(mtk_crtc->ddp_comp[i], mtk_crtc->mmsys_dev,
					     mtk_crtc->ddp_comp[i + 1]->id))
			mtk_mmsys_ddp_disconnect(mtk_crtc->mmsys_dev,
						mtk_crtc->ddp_comp[i]->id,
						mtk_crtc->ddp_comp[i + 1]->id);
	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
			mtk_mutex_remove_comp(mtk_crtc->mutex,
					      mtk_crtc->ddp_comp[i]->id);
err_disable_clocks:
	mtk_crtc_ddp_clk_disable(mtk_crtc);
err_mutex_unprepare:
	mtk_mutex_unprepare(mtk_crtc->mutex);
err_pm_runtime_put:
	pm_runtime_put(crtc->dev->dev);
	return ret;
}

static void mtk_crtc_ddp_hw_fini(struct mtk_crtc *mtk_crtc,
				 struct drm_crtc_state *crtc_state)
{
	struct drm_device *drm = mtk_crtc->base.dev;
	struct drm_crtc *crtc = &mtk_crtc->base;
	unsigned long flags;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		mtk_ddp_comp_stop(mtk_crtc->ddp_comp[i]);
		if (i == 1)
			mtk_ddp_comp_bgclr_in_off(mtk_crtc->ddp_comp[i]);
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
			mtk_mutex_remove_comp(mtk_crtc->mutex,
					      mtk_crtc->ddp_comp[i]->id);
	mtk_mutex_disable(mtk_crtc->mutex);
	for (i = 0; i < mtk_crtc->ddp_comp_nr - 1; i++) {
		if (!mtk_ddp_comp_disconnect(mtk_crtc->ddp_comp[i], mtk_crtc->mmsys_dev,
					     mtk_crtc->ddp_comp[i + 1]->id))
			mtk_mmsys_ddp_disconnect(mtk_crtc->mmsys_dev,
						 mtk_crtc->ddp_comp[i]->id,
						 mtk_crtc->ddp_comp[i + 1]->id);
		if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
			mtk_mutex_remove_comp(mtk_crtc->mutex,
					      mtk_crtc->ddp_comp[i]->id);
	}
	if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
		mtk_mutex_remove_comp(mtk_crtc->mutex, mtk_crtc->ddp_comp[i]->id);
	mtk_crtc_ddp_clk_disable(mtk_crtc);
	mtk_mutex_unprepare(mtk_crtc->mutex);

	pm_runtime_put(drm->dev);

	if (crtc_state->event && !crtc_state->active) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, crtc_state->event);
		crtc_state->event = NULL;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

static void mtk_crtc_ddp_config(struct drm_crtc *crtc,
				struct cmdq_pkt *cmdq_handle)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_crtc_state *state = to_mtk_crtc_state(mtk_crtc->base.state);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	unsigned int i;
	unsigned int local_layer;

	if (READ_ONCE(mtk_crtc->native_stopping))
		return;

	/*
	 * TODO: instead of updating the registers here, we should prepare
	 * working registers in atomic_commit and let the hardware command
	 * queue update module registers on vblank.
	 */
	if (state->pending_config) {
		mtk_ddp_comp_config(comp, state->pending_width,
				    state->pending_height,
				    state->pending_vrefresh, 0,
				    cmdq_handle);

		if (!cmdq_handle)
			state->pending_config = false;
	}

	if (mtk_crtc->pending_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			if (!plane_state->pending.config)
				continue;

			comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);

			if (comp)
				mtk_ddp_comp_layer_config(comp, local_layer,
							  plane_state,
							  cmdq_handle);
			if (!cmdq_handle)
				plane_state->pending.config = false;
		}

		if (!cmdq_handle)
			mtk_crtc->pending_planes = false;
	}

	if (mtk_crtc->pending_async_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			if (!plane_state->pending.async_config)
				continue;

			comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);

			if (comp)
				mtk_ddp_comp_layer_config(comp, local_layer,
							  plane_state,
							  cmdq_handle);
			if (!cmdq_handle)
				plane_state->pending.async_config = false;
		}

		if (!cmdq_handle)
			mtk_crtc->pending_async_planes = false;
	}
}

/* hw_lock excludes other submissions while we inspect and flush the channel. */
static int mtk_crtc_flush_cmdq(struct mtk_crtc *mtk_crtc, unsigned long timeout)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct mbox_chan *chan;
	unsigned long flags;
	unsigned int queued;
	bool active;
	int ret;

	if (!mtk_crtc->cmdq)
		return 0;

	chan = mtk_crtc->cmdq->client.chan;
	/* mbox_flush() calls tx_tick() on error: it must have no next TX to send. */
	spin_lock_irqsave(&chan->lock, flags);
	queued = chan->msg_count;
	active = chan->active_req != MBOX_NO_MSG;
	spin_unlock_irqrestore(&chan->lock, flags);
	if (queued || active) {
		drm_err(mtk_crtc->base.dev,
			"CMDQ client pending: queued=%u active=%u\n", queued, active);
		return -EBUSY;
	}
	ret = mbox_flush(chan, timeout);
	/* A stopped thread must have returned the previous packet too. */
	if (!ret && READ_ONCE(mtk_crtc->cmdq_status) == -EINPROGRESS)
		return -EBUSY;
	if (!ret)
		mtk_crtc->cmdq_needs_flush = false;

	return ret;
#else
	return 0;
#endif
}

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
/*
 * The MT6768 pipeline has one reusable packet. Vblank may precede its
 * execution, or a cursor update may skip the vblank wait altogether.
 * Hold both possible scanout addresses until the next checked flush or
 * stop. Drop references under hw_lock, never in the mailbox IRQ.
 */
static void mtk_crtc_unpin_buffers(struct mtk_crtc *mtk_crtc, bool stop)
{
	struct mtk_crtc_buffer *buffers = mtk_crtc->cmdq_buffers;
	unsigned int i;

	if (!buffers)
		return;

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		drm_gem_object_put(buffers[i].pending);
		buffers[i].pending = NULL;
		buffers[i].updated = false;
		if (stop) {
			drm_gem_object_put(buffers[i].active);
			buffers[i].active = NULL;
		}
	}
	mtk_crtc->cmdq_submitted = false;
}

static int mtk_crtc_pin_buffers(struct mtk_crtc *mtk_crtc)
{
	struct mtk_crtc_buffer *buffers = mtk_crtc->cmdq_buffers;
	unsigned int i;

	if (!buffers)
		return 0;

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane_state *state = mtk_crtc->planes[i].state;
		struct mtk_plane_pending_state *pending = &to_mtk_plane_state(state)->pending;

		/* A cursor update must leave unrelated scanout addresses alone. */
		if (!(mtk_crtc->pending_planes && pending->config) &&
		    !(mtk_crtc->pending_async_planes && pending->async_config))
			continue;

		buffers[i].updated = true;
		if (!pending->enable)
			continue;

		if (!state->fb) {
			mtk_crtc_unpin_buffers(mtk_crtc, false);
			return -EINVAL;
		}

		/* Both addresses in mtk_plane_update_new_state() use obj[0]. */
		buffers[i].pending = state->fb->obj[0];
		drm_gem_object_get(buffers[i].pending);
	}
	mtk_crtc->cmdq_submitted = true;
	return 0;
}

static int mtk_crtc_retire_buffers(struct mtk_crtc *mtk_crtc)
{
	struct mtk_crtc_buffer *buffers = mtk_crtc->cmdq_buffers;
	int status = READ_ONCE(mtk_crtc->cmdq_status);
	unsigned int i;

	if (!mtk_crtc->cmdq_submitted)
		return 0;

	if (!status) {
		mtk_crtc_clear_pending(mtk_crtc);
		for (i = 0; i < mtk_crtc->layer_nr; i++)
			if (buffers[i].updated)
				swap(buffers[i].active, buffers[i].pending);
	} else if (status != -ECONNABORTED) {
		/* A partially executed packet requires a checked stop. */
		return -EIO;
	}

	/* A flush can only abort at the WFE preceding all layer writes. */
	mtk_crtc_unpin_buffers(mtk_crtc, false);
	return 0;
}

static int mtk_crtc_submit_cmdq(struct mtk_crtc *mtk_crtc, bool needs_vblank,
				bool disabling)
{
	struct mbox_chan *chan = mtk_crtc->cmdq->client.chan;
	struct cmdq_pkt *pkt = &mtk_crtc->cmdq->pkt;
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct device *dev = chan->mbox->dev;
	unsigned long flags;
	int ret;

	dma_sync_single_for_cpu(dev, pkt->pa_base, pkt->buf_size, DMA_TO_DEVICE);
	pkt->cmd_buf_size = 0;
	ret = cmdq_pkt_clear_event(pkt, mtk_crtc->cmdq_event);
	if (ret)
		return ret;
	ret = cmdq_pkt_wfe(pkt, mtk_crtc->cmdq_event, false);
	if (ret)
		return ret;
	mtk_crtc_ddp_config(crtc, pkt);
	/* An overflow in a component also leaves no space for the final EOC. */
	ret = cmdq_pkt_eoc(pkt);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	/* A disable packet adds no new addresses. Keep both sets until stop. */
	if (!disabling) {
		ret = mtk_crtc_pin_buffers(mtk_crtc);
		if (ret) {
			pm_runtime_put_autosuspend(dev);
			return ret;
		}
	}

	dma_sync_single_for_device(dev, pkt->pa_base, pkt->cmd_buf_size, DMA_TO_DEVICE);

	/* A completion can arrive before the send returns. */
	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	WRITE_ONCE(mtk_crtc->cmdq_status, -EINPROGRESS);
	mtk_crtc->cmdq_vblank_cnt = 3;
	mtk_crtc->pending_needs_vblank |= needs_vblank;
	mtk_crtc->config_updating = false;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

	if (mtk_crtc->sync_cmdq_vblank)
		WRITE_ONCE(mtk_crtc->cmdq_submit_seq, drm_crtc_vblank_count(crtc));
	/* Never leave a rejected packet queued for a later software ACK. */
	ret = mbox_send_message_direct(chan, pkt);
	if (ret < 0) {
		spin_lock_irqsave(&mtk_crtc->config_lock, flags);
		mtk_crtc->cmdq_vblank_cnt = 0;
		WRITE_ONCE(mtk_crtc->cmdq_status, ret);
		spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
		if (!disabling)
			mtk_crtc_unpin_buffers(mtk_crtc, false);
		pm_runtime_put_autosuspend(dev);
		wake_up(&mtk_crtc->cb_blocking_queue);
		return ret;
	}

	mtk_crtc->cmdq_needs_flush = true;
	mbox_client_txdone(chan, 0);
	return 0;
}
#endif

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
static int mtk_crtc_init_cmdq(struct mtk_crtc *mtk_crtc, struct mtk_drm_private *priv)
{
	unsigned int layers = mtk_crtc->sync_cmdq_vblank ? mtk_crtc->layer_nr : 0;
	struct mtk_crtc_cmdq *cmdq __free(kfree) = kzalloc_flex(*cmdq, buffers, layers);
	unsigned int index = priv->mbox_index++;
	int ret;

	if (!cmdq)
		return -ENOMEM;

	cmdq->crtc = mtk_crtc;
	cmdq->client.client.dev = mtk_crtc->mmsys_dev;
	cmdq->client.client.knows_txdone = true;
	cmdq->client.client.rx_callback = ddp_cmdq_cb;
	cmdq->client.chan = mbox_request_channel(&cmdq->client.client, index);
	if (IS_ERR(cmdq->client.chan)) {
		ret = PTR_ERR(cmdq->client.chan);
		/* Do not drive the same pipeline over a retained MT6768 channel. */
		if (ret == -EBUSY && mtk_crtc->sync_cmdq_vblank)
			return ret;
		goto fallback;
	}

	ret = of_property_read_u32_index(priv->mutex_node, "mediatek,gce-events",
					 index, &mtk_crtc->cmdq_event);
	if (ret)
		goto free_channel;

	ret = cmdq_pkt_create(&cmdq->client, &cmdq->pkt, PAGE_SIZE);
	if (ret)
		goto free_channel;

	init_waitqueue_head(&mtk_crtc->cb_blocking_queue);
	if (layers)
		mtk_crtc->cmdq_buffers = cmdq->buffers;
	mtk_crtc->cmdq = no_free_ptr(cmdq);
	return 0;

free_channel:
	mbox_free_channel(cmdq->client.chan);
fallback:
	drm_dbg_driver(mtk_crtc->base.dev, "CRTC %d using CPU updates (CMDQ error %d)\n",
		       drm_crtc_index(&mtk_crtc->base), ret);
	return 0;
}

static void mtk_crtc_release_cmdq(struct mtk_crtc *mtk_crtc)
{
	struct mtk_crtc_cmdq *cmdq = mtk_crtc->cmdq;
	struct mbox_chan *chan;
	unsigned long flags;
	int ret = 0;

	if (!cmdq)
		return;

	guard(mutex)(&mtk_crtc->hw_lock);
	chan = cmdq->client.chan;
	WRITE_ONCE(mtk_crtc->native_stopping, true);
	if (mtk_crtc->cmdq_needs_flush)
		ret = mtk_crtc_flush_cmdq(mtk_crtc, 100);

	if (ret || mtk_crtc->failed_commit) {
		/*
		 * A void mailbox shutdown cannot report a failed stop. Keep the
		 * channel claimed until reboot. The GCE provider delivers every
		 * callback under chan->lock, so detaching here also drains any
		 * callback that was already using the CRTC.
		 */
		spin_lock_irqsave(&chan->lock, flags);
		cmdq->client.client.rx_callback = NULL;
		cmdq->crtc = NULL;
		cmdq->retained = mtk_crtc->failed_commit;
		/* An outstanding submission already owns a runtime PM vote. */
		if (READ_ONCE(mtk_crtc->cmdq_status) != -EINPROGRESS)
			pm_runtime_get_noresume(chan->mbox->dev);
		spin_unlock_irqrestore(&chan->lock, flags);
		get_device(cmdq->client.client.dev);
		get_device(chan->mbox->dev);
		drm_err(mtk_crtc->base.dev, "Retaining CMDQ after unconfirmed display stop\n");
	} else {
		cmdq_pkt_destroy(&cmdq->client, &cmdq->pkt);
		mbox_free_channel(chan);
		kfree(cmdq);
	}
	mtk_crtc->cmdq = NULL;
	mtk_crtc->cmdq_buffers = NULL;
}
#endif

static void mtk_crtc_destroy(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	int i;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	mtk_crtc_release_cmdq(mtk_crtc);
#endif
	mtk_mutex_put(mtk_crtc->mutex);

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp;

		comp = mtk_crtc->ddp_comp[i];
		/* The connector route slot is empty until the first enable */
		if (!comp)
			continue;

		mtk_ddp_comp_unregister_vblank_cb(comp);
	}

	drm_crtc_cleanup(crtc);
}

static void mtk_crtc_update_config(struct mtk_crtc *mtk_crtc, bool needs_vblank)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	int ret;
#endif
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct mtk_drm_private *priv = crtc->dev->dev_private;
	unsigned int pending_planes = 0, pending_async_planes = 0;
	int i;
	unsigned long flags;

	guard(mutex)(&mtk_crtc->hw_lock);
	if (!mtk_crtc->enabled || READ_ONCE(mtk_crtc->native_stopping))
		return;

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	mtk_crtc->config_updating = true;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq) {
		ret = mtk_crtc_flush_cmdq(mtk_crtc, 2000);
		if (ret)
			goto err_cmdq;
		ret = mtk_crtc_retire_buffers(mtk_crtc);
		if (ret)
			goto err_cmdq;
	}
#endif

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;

		plane_state = to_mtk_plane_state(plane->state);
		if (plane_state->pending.dirty) {
			plane_state->pending.config = true;
			plane_state->pending.dirty = false;
			pending_planes |= BIT(i);
		} else if (plane_state->pending.async_dirty) {
			plane_state->pending.async_config = true;
			plane_state->pending.async_dirty = false;
			pending_async_planes |= BIT(i);
		}
	}
	if (pending_planes)
		mtk_crtc->pending_planes = true;
	if (pending_async_planes)
		mtk_crtc->pending_async_planes = true;

	if (priv->data->shadow_register) {
		mtk_mutex_acquire(mtk_crtc->mutex);
		mtk_crtc_ddp_config(crtc, NULL);
		mtk_mutex_release(mtk_crtc->mutex);
	}
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq) {
		ret = mtk_crtc_submit_cmdq(mtk_crtc, needs_vblank, false);
		if (ret)
			goto err_cmdq;
		return;
	}
#endif
	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	mtk_crtc->pending_needs_vblank |= needs_vblank;
	mtk_crtc->config_updating = false;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
	return;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
err_cmdq:
	drm_err(crtc->dev, "Failed to submit display command: %d\n", ret);
	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	mtk_crtc->config_updating = false;
	if (needs_vblank) {
		mtk_crtc_finish_page_flip(mtk_crtc, false);
		mtk_crtc->pending_needs_vblank = false;
	}
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
#endif
}

static void mtk_crtc_ddp_irq(void *data)
{
	struct drm_crtc *crtc = data;
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_private *priv = crtc->dev->dev_private;

	if (READ_ONCE(mtk_crtc->native_stopping))
		return;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq) {
		unsigned long flags;
		bool timed_out;

		spin_lock_irqsave(&mtk_crtc->config_lock, flags);
		timed_out = mtk_crtc->cmdq_vblank_cnt && --mtk_crtc->cmdq_vblank_cnt == 0;
		spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
		if (timed_out)
			drm_err(crtc->dev, "mtk_crtc %d CMDQ execute command timeout!\n",
				drm_crtc_index(crtc));
	} else if (!priv->data->shadow_register) {
		mtk_crtc_ddp_config(crtc, NULL);
	}
#else
	if (!priv->data->shadow_register)
		mtk_crtc_ddp_config(crtc, NULL);
#endif
	mtk_drm_finish_page_flip(mtk_crtc);
}

static int mtk_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];

	if (READ_ONCE(mtk_crtc->failed_commit))
		return -EIO;
	mtk_ddp_comp_enable_vblank(comp);

	return 0;
}

static void mtk_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];

	if (READ_ONCE(mtk_crtc->failed_commit))
		return;
	mtk_ddp_comp_disable_vblank(comp);
}

static void mtk_crtc_update_output(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	int crtc_index = drm_crtc_index(crtc);
	int i;
	struct device *dev;
	struct drm_crtc_state *crtc_state = state->crtcs[crtc_index].new_state;
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_private *priv;
	unsigned int encoder_mask = crtc_state->encoder_mask;

	if (!mtk_crtc->num_conn_routes)
		return;

	priv = mtk_crtc->mmsys_priv;
	dev = priv->dev;

	for (i = 0; i < mtk_crtc->num_conn_routes; i++) {
		unsigned int comp_id = mtk_crtc->conn_routes[i].route_ddp;
		struct mtk_ddp_comp *comp = &priv->ddp_comp[comp_id];

		if (comp->encoder_index >= 0 &&
		    (encoder_mask & BIT(comp->encoder_index))) {
			mtk_crtc->ddp_comp[mtk_crtc->ddp_comp_nr - 1] = comp;
			dev_dbg(dev, "Add comp_id: %d at path index %d\n",
				comp->id, mtk_crtc->ddp_comp_nr - 1);
			break;
		}
	}
}

int mtk_crtc_plane_check(struct drm_crtc *crtc, struct drm_plane *plane,
			 struct mtk_plane_state *state)
{
	unsigned int local_layer;
	struct mtk_ddp_comp *comp;

	comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);
	if (comp)
		return mtk_ddp_comp_layer_check(comp, local_layer, state);
	return 0;
}

void mtk_crtc_plane_disable(struct drm_crtc *crtc, struct drm_plane *plane)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_plane_state *plane_state = to_mtk_plane_state(plane->state);
	int i;

	/* no need to wait for disabling the plane by CPU */
	if (!mtk_crtc->cmdq)
		return;

	if (!mtk_crtc->enabled)
		return;

	/* Pin a consistent set of layers at the final atomic_flush. */
	if (mtk_crtc->cmdq_buffers)
		return;

	/* set pending plane state to disabled */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *mtk_plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *mtk_plane_state = to_mtk_plane_state(mtk_plane->state);

		if (mtk_plane->index == plane->index) {
			memcpy(mtk_plane_state, plane_state, sizeof(*plane_state));
			break;
		}
	}
	mtk_crtc_update_config(mtk_crtc, false);

	/* wait for planes to be disabled by CMDQ */
	wait_event_timeout(mtk_crtc->cb_blocking_queue,
			   READ_ONCE(mtk_crtc->cmdq_status) != -EINPROGRESS,
			   msecs_to_jiffies(500));
#endif
}

void mtk_crtc_async_update(struct drm_crtc *crtc, struct drm_plane *plane,
			   struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	if (!mtk_crtc->enabled)
		return;

	mtk_crtc_update_config(mtk_crtc, false);
}

static int mtk_crtc_num_comp_planes(struct mtk_crtc *mtk_crtc, int comp_idx);

static u32 mtk_crtc_calc_comp_bw(struct mtk_crtc *mtk_crtc,
				 unsigned int start_plane,
				 unsigned int num_planes)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	unsigned int vrefresh = drm_mode_vrefresh(&crtc->state->adjusted_mode);
	u64 total_bw = 0;
	unsigned int i;

	if (!vrefresh)
		return 0;

	for (i = start_plane; i < start_plane + num_planes; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct drm_plane_state *state = plane->state;
		struct mtk_plane_state *mtk_state;
		u64 bw;

		if (!state || !state->visible || !state->fb)
			continue;

		mtk_state = to_mtk_plane_state(state);
		if (!mtk_state->pending.enable)
			continue;

		/*
		 * Scale raw scanout bytes/s by 2.5x (1 / 0.40) to account for
		 * blanking burst rate, EMI efficiency, and real-time display
		 * headroom (matching MediaTek's 40% HRT EMI occupancy limit).
		 */
		bw = (u64)mtk_state->pending.width * mtk_state->pending.height *
		     state->fb->format->cpp[0] * vrefresh;
		total_bw += DIV_ROUND_UP_ULL(bw * 5, 2 * 1000);
	}

	return min_t(u64, total_bw, U32_MAX);
}

static void mtk_crtc_update_bw(struct mtk_crtc *mtk_crtc, bool scale_up)
{
	unsigned int plane_idx = 0;
	unsigned int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		unsigned int num_planes = mtk_crtc_num_comp_planes(mtk_crtc, i);

		if (!num_planes)
			continue;

		if (mtk_crtc->icc_paths[i]) {
			u32 new_bw = mtk_crtc_calc_comp_bw(mtk_crtc, plane_idx,
							   num_planes);
			int ret;

			if ((scale_up && new_bw > mtk_crtc->icc_bw[i]) ||
			    (!scale_up && new_bw < mtk_crtc->icc_bw[i])) {
				ret = icc_set_bw(mtk_crtc->icc_paths[i],
						 new_bw, 0);
				if (ret)
					drm_err(mtk_crtc->base.dev,
						"Failed to set comp %u bw %u: %d\n",
						i, new_bw, ret);
				else
					mtk_crtc->icc_bw[i] = new_bw;
			}
		}

		plane_idx += num_planes;
	}
}

static void mtk_crtc_clear_bw(struct mtk_crtc *mtk_crtc)
{
	unsigned int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		if (!mtk_crtc->icc_paths[i] || !mtk_crtc->icc_bw[i])
			continue;

		icc_set_bw(mtk_crtc->icc_paths[i], 0, 0);
		mtk_crtc->icc_bw[i] = 0;
	}
}

static void mtk_crtc_icc_put(void *data)
{
	icc_put(data);
}

static void mtk_crtc_finish_events(struct mtk_crtc *mtk_crtc,
				   struct drm_atomic_commit *state)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	unsigned long flags;

	mtk_crtc_finish_page_flip(mtk_crtc, false);
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (crtc_state->event) {
		drm_crtc_send_vblank_event(crtc, crtc_state->event);
		crtc_state->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

/* Vblank worker completion may need hw_lock; writers reject native_stopping. */
static void mtk_crtc_native_vblank_off(struct mtk_crtc *mtk_crtc)
{
	mutex_unlock(&mtk_crtc->hw_lock);
	drm_crtc_vblank_off(&mtk_crtc->base);
	mutex_lock(&mtk_crtc->hw_lock);
}

static struct mtk_ddp_comp *mtk_crtc_native_dsi(struct mtk_crtc *mtk_crtc)
{
	unsigned int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

		/* The optional output slot is empty until the first modeset. */
		if (comp && comp->id == DDP_COMPONENT_DSI0 &&
		    of_property_read_bool(comp->dev->of_node, "gigaset,native-scanout-handoff"))
			return comp;
	}

	return NULL;
}

/* Returns zero for the ordinary path, one after native stop, or an error. */
static int mtk_crtc_native_disable(struct mtk_crtc *mtk_crtc,
				 struct drm_atomic_commit *state)
{
	static const enum mtk_ddp_comp_id path[] = {
		DDP_COMPONENT_OVL0, DDP_COMPONENT_OVL_2L0,
		DDP_COMPONENT_RDMA0, DDP_COMPONENT_DSI0,
	};
	struct mtk_ddp_comp *dsi;
	struct drm_atomic_commit *held;
	const char *stage = "pipeline";
	int component = -1;
	unsigned int i;
	int ret;

	dsi = mtk_crtc_native_dsi(mtk_crtc);
	if (!dsi)
		return 0;
	mutex_lock(&mtk_crtc->hw_lock);
	if (READ_ONCE(mtk_crtc->failed_commit)) {
		ret = -EIO;
		goto unlock;
	}
	/* No allocation is needed to retain the old plane states and GEM backing. */
	held = drm_atomic_commit_get(state);
	WRITE_ONCE(mtk_crtc->native_stopping, true);
	ret = -EOPNOTSUPP;
	if (mtk_crtc->ddp_comp_nr != ARRAY_SIZE(path))
		goto fail;
	stage = "callbacks";
	for (i = 0; i < ARRAY_SIZE(path); i++) {
		struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

		component = comp->id;
		if (comp->id != path[i] || !comp->funcs || !comp->funcs->native_quiesce ||
		    (i < 3 && !comp->funcs->native_mask_irqs))
			goto fail;
	}
	if (!dsi->funcs->native_shutdown_abort)
		goto fail;
	stage = "cmdq-flush";
	component = -1;
	ret = mtk_crtc_flush_cmdq(mtk_crtc, 100);
	if (ret)
		goto fail;
	/* Complete every in-flight IRQ callback before touching any fetcher. */
	stage = "irq-mask";
	for (i = 0; i < 3; i++) {
		struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

		component = comp->id;
		ret = comp->funcs->native_mask_irqs(comp->dev);
		if (ret)
			goto fail;
	}
	mtk_crtc_native_vblank_off(mtk_crtc);
	stage = "quiesce";
	for (i = 0; i < ARRAY_SIZE(path); i++) {
		struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

		/* DSI is last: stop it, then require the owning SMI drain check. */
		component = comp->id;
		ret = comp->funcs->native_quiesce(comp->dev);
		if (ret)
			goto fail;
	}
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	mtk_crtc_unpin_buffers(mtk_crtc, true);
	WRITE_ONCE(mtk_crtc->cmdq_status, 0);
#endif
	mtk_crtc_ddp_hw_fini(mtk_crtc,
			drm_atomic_get_new_crtc_state(state, &mtk_crtc->base));
	mtk_ddp_comp_power_off(mtk_crtc->ddp_comp[0]);
	mtk_drm_update_mm_opp(mtk_crtc->base.dev, mtk_crtc->mmsys_dev);
	mtk_crtc_clear_bw(mtk_crtc);
	mtk_crtc->enabled = false;
	/* hw_fini sent any disable event. Keep active modesets for atomic_begin. */
	mtk_crtc_finish_page_flip(mtk_crtc, false);
	drm_atomic_commit_put(held);
	ret = 1;
	goto unlock;
fail:
	/* Quarantine until recovery reboot. Atomic cleanup must not free old DMA. */
	WRITE_ONCE(mtk_crtc->failed_commit, held);
	mtk_crtc->enabled = false;
	drm_err(mtk_crtc->base.dev,
		"Native shutdown failed at %s component %d: %d; retaining DMA and power\n",
		stage, component, ret);
	mtk_crtc_native_vblank_off(mtk_crtc);
	mtk_crtc_finish_events(mtk_crtc, state);
	if (dsi->funcs && dsi->funcs->native_shutdown_abort)
		dsi->funcs->native_shutdown_abort(dsi->dev);
	else
		mtk_ddp_comp_handoff_abort(dsi);
unlock:
	mutex_unlock(&mtk_crtc->hw_lock);
	return ret;
}

static void mtk_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	struct drm_device *dev = mtk_crtc->base.dev;
	int ret, i;

	drm_dbg_driver(dev, "%s %d\n", __func__, crtc->base.id);
	if (READ_ONCE(mtk_crtc->failed_commit))
		return;
	WRITE_ONCE(mtk_crtc->native_stopping, false);

	ret = mtk_ddp_comp_power_on(comp);
	if (ret < 0) {
		DRM_DEV_ERROR(comp->dev, "Failed to enable power domain: %d\n", ret);
		goto err_handoff;
	}

	mtk_drm_update_mm_opp(dev, mtk_crtc->mmsys_dev);

	mtk_crtc_update_output(crtc, state);

	ret = mtk_crtc_ddp_hw_init(mtk_crtc);
	if (ret) {
		mtk_ddp_comp_power_off(comp);
		goto err_handoff;
	}

	drm_crtc_vblank_on(crtc);
	mtk_crtc->enabled = true;
	return;

err_handoff:
	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		mtk_ddp_comp_handoff_abort(mtk_crtc->ddp_comp[i]);
}

static void mtk_crtc_disable_layers(struct mtk_crtc *mtk_crtc)
{
	unsigned int i;

	/* Set all pending plane state to disabled */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;

		plane_state = to_mtk_plane_state(plane->state);
		plane_state->pending.enable = false;
		plane_state->pending.config = true;
	}
	mtk_crtc->pending_planes = true;
}

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
/* The normal MT6768 path has no inherited DSI scanout to quiesce. */
static int mtk_crtc_stop_cmdq(struct mtk_crtc *mtk_crtc)
{
	int ret;

	lockdep_assert_held(&mtk_crtc->hw_lock);
	ret = mtk_crtc_flush_cmdq(mtk_crtc, 100);
	if (ret)
		return ret;

	mtk_crtc_disable_layers(mtk_crtc);
	ret = mtk_crtc_submit_cmdq(mtk_crtc, false, true);
	if (!ret) {
		wait_event_timeout(mtk_crtc->cb_blocking_queue,
				   READ_ONCE(mtk_crtc->cmdq_status) != -EINPROGRESS,
				   msecs_to_jiffies(500));
		ret = mtk_crtc_flush_cmdq(mtk_crtc, 100);
		if (ret)
			return ret;
		ret = READ_ONCE(mtk_crtc->cmdq_status);
	}

	/* A refused or aborted disable is safe to repeat once GCE is idle. */
	if (ret) {
		drm_warn(mtk_crtc->base.dev, "Disabling layers by CPU after CMDQ error %d\n",
			 ret);
		mtk_crtc_ddp_config(&mtk_crtc->base, NULL);
	}

	mtk_crtc_clear_pending(mtk_crtc);
	WRITE_ONCE(mtk_crtc->cmdq_status, 0);
	return 0;
}
#endif

static int mtk_crtc_stop_planes(struct mtk_crtc *mtk_crtc, struct drm_atomic_commit *state)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_buffers) {
		int ret;

		guard(mutex)(&mtk_crtc->hw_lock);
		mtk_crtc->enabled = false;
		ret = mtk_crtc_stop_cmdq(mtk_crtc);
		if (ret) {
			/* The thread may still be fetching the packet or writing layers. */
			WRITE_ONCE(mtk_crtc->native_stopping, true);
			WRITE_ONCE(mtk_crtc->failed_commit, drm_atomic_commit_get(state));
			drm_err(mtk_crtc->base.dev,
				"CMDQ stop failed (%d), retaining scanout and power\n", ret);
			mtk_crtc_native_vblank_off(mtk_crtc);
			mtk_crtc_finish_events(mtk_crtc, state);
		}
		return ret;
	}
#endif
	mtk_crtc_disable_layers(mtk_crtc);
	mtk_crtc_update_config(mtk_crtc, false);
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	/* Wait for planes to be disabled by cmdq */
	if (mtk_crtc->cmdq)
		wait_event_timeout(mtk_crtc->cb_blocking_queue,
				   READ_ONCE(mtk_crtc->cmdq_status) != -EINPROGRESS,
				   msecs_to_jiffies(500));
#endif
	return 0;
}

static void mtk_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	struct drm_device *dev = mtk_crtc->base.dev;

	drm_dbg_driver(dev, "%s %d\n", __func__, crtc->base.id);
	if (!mtk_crtc->enabled) {
		if (!crtc->state->active)
			mtk_crtc_finish_events(mtk_crtc, state);
		return;
	}
	if (mtk_crtc_native_disable(mtk_crtc, state))
		return;

	if (mtk_crtc_stop_planes(mtk_crtc, state))
		return;

	/* Wait for planes to be disabled */
	drm_crtc_wait_one_vblank(crtc);

	drm_crtc_vblank_off(crtc);
	mtk_crtc_ddp_hw_fini(mtk_crtc, drm_atomic_get_new_crtc_state(state, crtc));
	mtk_ddp_comp_power_off(comp);
	mtk_drm_update_mm_opp(dev, mtk_crtc->mmsys_dev);
	mtk_crtc_clear_bw(mtk_crtc);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_buffers) {
		guard(mutex)(&mtk_crtc->hw_lock);
		mtk_crtc_unpin_buffers(mtk_crtc, true);
	}
#endif
	mtk_crtc->enabled = false;
}

static int mtk_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_property_blob *gamma_lut = crtc_state->gamma_lut;

	if (READ_ONCE(to_mtk_crtc(crtc)->failed_commit))
		return -EIO;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (to_mtk_crtc(crtc)->cmdq_buffers &&
	    READ_ONCE(to_mtk_crtc(crtc)->cmdq_status) == -ENOEXEC &&
	    !drm_atomic_crtc_needs_modeset(crtc_state))
		return -EIO;
#endif

	if (gamma_lut && drm_color_lut_size(gamma_lut) != crtc->gamma_size)
		return -EINVAL;

	return 0;
}

static void mtk_crtc_atomic_begin(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct drm_device *dev = crtc->dev;
	unsigned long flags;

	/* commit_tail_rpm enables the CRTC before committing planes. */
	if (!mtk_crtc->enabled || READ_ONCE(mtk_crtc->native_stopping)) {
		mtk_crtc_finish_events(mtk_crtc, state);
		return;
	}
	if (!crtc_state->event)
		return;

	spin_lock_irqsave(&dev->event_lock, flags);
	crtc_state->event->pipe = drm_crtc_index(crtc);
	if (mtk_crtc->event) {
		drm_err(dev, "new event while there is still a pending event\n");
		drm_crtc_send_vblank_event(crtc, crtc_state->event);
	} else if (drm_crtc_vblank_get(crtc)) {
		drm_crtc_send_vblank_event(crtc, crtc_state->event);
	} else {
		mtk_crtc->event = crtc_state->event;
	}
	crtc_state->event = NULL;
	spin_unlock_irqrestore(&dev->event_lock, flags);
}

static void mtk_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	unsigned long flags;
	bool needs_vblank;
	int i;

	if (!mtk_crtc->enabled || READ_ONCE(mtk_crtc->native_stopping))
		return;
	if (crtc->state->mode_changed)
		mtk_drm_update_mm_opp(crtc->dev, mtk_crtc->mmsys_dev);
	if (crtc->state->color_mgmt_changed)
		for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
			mtk_ddp_gamma_set(mtk_crtc->ddp_comp[i], crtc->state);
			mtk_ddp_ctm_set(mtk_crtc->ddp_comp[i], crtc->state);
		}
	mtk_crtc_update_bw(mtk_crtc, true);
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	needs_vblank = !!mtk_crtc->event;
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	mtk_crtc_update_config(mtk_crtc, needs_vblank);
	mtk_crtc_update_bw(mtk_crtc, false);
}

/* Private diagnostic for the opt-in Rephone native pipeline only. */
static int mtk_crtc_native_snapshot_show(struct seq_file *m, void *unused)
{
	struct drm_crtc *crtc = m->private;
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	int i, idx, ret = 0;

	if (!drm_dev_enter(crtc->dev, &idx))
		return -ENODEV;
	drm_modeset_lock_all(crtc->dev);
	if (!mtk_crtc->enabled || !crtc->state || !crtc->state->active) {
		ret = -EHOSTDOWN;
		goto out;
	}
	/* Modeset locks alone do not wait for a nonblocking commit's tail. */
	if (crtc->state->commit &&
	    !wait_for_completion_timeout(&crtc->state->commit->hw_done,
					 msecs_to_jiffies(1000))) {
		ret = -ETIMEDOUT;
		goto out;
	}
	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

		if (!comp->funcs || !comp->funcs->native_snapshot) {
			ret = -EOPNOTSUPP;
			break;
		}
		seq_printf(m, "component=%s id=%u\n", dev_name(comp->dev), comp->id);
		ret = comp->funcs->native_snapshot(comp->dev, m);
		if (ret)
			break;
	}
out:
	drm_modeset_unlock_all(crtc->dev);
	drm_dev_exit(idx);
	return ret;
}
DEFINE_SHOW_ATTRIBUTE(mtk_crtc_native_snapshot);

static int mtk_crtc_late_register(struct drm_crtc *crtc)
{
	if (mtk_crtc_native_dsi(to_mtk_crtc(crtc)))
		debugfs_create_file("rephone_native_snapshot", 0400,
				    crtc->debugfs_entry, crtc,
				    &mtk_crtc_native_snapshot_fops);

	return 0;
}

static const struct drm_crtc_funcs mtk_crtc_funcs = {
	.late_register		= mtk_crtc_late_register,
	.set_config		= drm_atomic_helper_set_config,
	.page_flip		= drm_atomic_helper_page_flip,
	.destroy		= mtk_crtc_destroy,
	.atomic_create_state	= mtk_crtc_create_state,
	.atomic_duplicate_state	= mtk_crtc_duplicate_state,
	.atomic_destroy_state	= mtk_crtc_destroy_state,
	.enable_vblank		= mtk_crtc_enable_vblank,
	.disable_vblank		= mtk_crtc_disable_vblank,
};

static const struct drm_crtc_helper_funcs mtk_crtc_helper_funcs = {
	.mode_fixup	= mtk_crtc_mode_fixup,
	.mode_set_nofb	= mtk_crtc_mode_set_nofb,
	.mode_valid	= mtk_crtc_mode_valid,
	.atomic_check	= mtk_crtc_atomic_check,
	.atomic_begin	= mtk_crtc_atomic_begin,
	.atomic_flush	= mtk_crtc_atomic_flush,
	.atomic_enable	= mtk_crtc_atomic_enable,
	.atomic_disable	= mtk_crtc_atomic_disable,
};

static int mtk_crtc_init(struct drm_device *drm, struct mtk_crtc *mtk_crtc,
			 unsigned int pipe)
{
	struct drm_plane *primary = NULL;
	struct drm_plane *cursor = NULL;
	int i, ret;

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		if (mtk_crtc->planes[i].type == DRM_PLANE_TYPE_PRIMARY)
			primary = &mtk_crtc->planes[i];
		else if (mtk_crtc->planes[i].type == DRM_PLANE_TYPE_CURSOR)
			cursor = &mtk_crtc->planes[i];
	}

	ret = drm_crtc_init_with_planes(drm, &mtk_crtc->base, primary, cursor,
					&mtk_crtc_funcs, NULL);
	if (ret)
		goto err_cleanup_crtc;

	drm_crtc_helper_add(&mtk_crtc->base, &mtk_crtc_helper_funcs);

	return 0;

err_cleanup_crtc:
	drm_crtc_cleanup(&mtk_crtc->base);
	return ret;
}

static int mtk_crtc_num_comp_planes(struct mtk_crtc *mtk_crtc, int comp_idx)
{
	struct mtk_ddp_comp *comp;

	if (comp_idx > 1)
		return 0;

	comp = mtk_crtc->ddp_comp[comp_idx];
	if (!comp->funcs)
		return 0;

	if (comp_idx == 1 && !comp->funcs->bgclr_in_on)
		return 0;

	return mtk_ddp_comp_layer_nr(comp);
}

static inline
enum drm_plane_type mtk_crtc_plane_type(unsigned int plane_idx,
					unsigned int num_planes)
{
	if (plane_idx == 0)
		return DRM_PLANE_TYPE_PRIMARY;
	else if (plane_idx == (num_planes - 1))
		return DRM_PLANE_TYPE_CURSOR;
	else
		return DRM_PLANE_TYPE_OVERLAY;

}

static int mtk_crtc_init_comp_planes(struct drm_device *drm_dev,
				     struct mtk_crtc *mtk_crtc,
				     int comp_idx, int pipe)
{
	int num_planes = mtk_crtc_num_comp_planes(mtk_crtc, comp_idx);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[comp_idx];
	int i, ret;

	for (i = 0; i < num_planes; i++) {
		ret = mtk_plane_init(drm_dev,
				&mtk_crtc->planes[mtk_crtc->layer_nr],
				BIT(pipe),
				mtk_crtc_plane_type(mtk_crtc->layer_nr, num_planes),
				mtk_ddp_comp_supported_rotations(comp),
				mtk_ddp_comp_get_blend_modes(comp),
				mtk_ddp_comp_get_formats(comp),
				mtk_ddp_comp_get_num_formats(comp),
				mtk_ddp_comp_is_afbc_supported(comp), i);
		if (ret)
			return ret;

		mtk_crtc->layer_nr++;
	}
	return 0;
}

struct device *mtk_crtc_dma_dev_get(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = NULL;

	if (!crtc)
		return NULL;

	mtk_crtc = to_mtk_crtc(crtc);
	if (!mtk_crtc)
		return NULL;

	return mtk_crtc->dma_dev;
}

struct device *mtk_crtc_mmsys_dev_get(struct drm_crtc *crtc)
{
	if (!crtc)
		return NULL;

	return to_mtk_crtc(crtc)->mmsys_dev;
}

int mtk_crtc_create(struct drm_device *drm_dev, const unsigned int *path,
		    unsigned int path_len, int priv_data_index,
		    const struct mtk_drm_route *conn_routes,
		    unsigned int num_conn_routes)
{
	struct mtk_drm_private *priv = drm_dev->dev_private;
	unsigned int num_comps = path_len + !!conn_routes;
	struct device *dev = drm_dev->dev;
	struct mtk_crtc *mtk_crtc;
	unsigned int num_comp_planes = 0;
	int ret;
	int i;
	bool has_ctm = false;
	uint gamma_lut_size = 0;
	struct drm_crtc *tmp;
	int crtc_i = 0;

	if (!path)
		return 0;

	priv = priv->all_drm_private[priv_data_index];

	drm_for_each_crtc(tmp, drm_dev)
		crtc_i++;

	for (i = 0; i < path_len; i++) {
		enum mtk_ddp_comp_id comp_id = path[i];
		struct device_node *node;
		struct mtk_ddp_comp *comp;

		node = priv->comp_node[comp_id];
		comp = &priv->ddp_comp[comp_id];

		/* Not all drm components have a DTS device node, such as ovl_adaptor,
		 * which is the drm bring up sub driver
		 */
		if (!node && comp_id != DDP_COMPONENT_DRM_OVL_ADAPTOR) {
			dev_info(dev,
				"Not creating crtc %d because component %d is disabled or missing\n",
				crtc_i, comp_id);
			return 0;
		}

		if (!comp->dev) {
			dev_err(dev, "Component %pOF not initialized\n", node);
			return -ENODEV;
		}
	}

	mtk_crtc = devm_kzalloc_flex(dev, *mtk_crtc, ddp_comp, num_comps);
	if (!mtk_crtc)
		return -ENOMEM;

	mtk_crtc->ddp_comp_nr = path_len;
	mtk_crtc->mmsys_dev = priv->mmsys_dev;
	mtk_crtc->mmsys_priv = priv;
	mtk_crtc->sync_cmdq_vblank = path[0] == DDP_COMPONENT_OVL0 &&
		of_device_is_compatible(priv->mmsys_dev->of_node, "mediatek,mt6768-mmsys");

	mtk_crtc->icc_paths = devm_kcalloc(dev, num_comps,
					   sizeof(*mtk_crtc->icc_paths),
					   GFP_KERNEL);
	if (!mtk_crtc->icc_paths)
		return -ENOMEM;

	mtk_crtc->icc_bw = devm_kcalloc(dev, num_comps,
					sizeof(*mtk_crtc->icc_bw),
					GFP_KERNEL);
	if (!mtk_crtc->icc_bw)
		return -ENOMEM;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp = &priv->ddp_comp[path[i]];
		struct icc_path *icc_path;

		mtk_crtc->ddp_comp[i] = comp;

		if (!mtk_crtc_num_comp_planes(mtk_crtc, i) || !comp->dev->of_node)
			continue;

		icc_path = of_icc_get_by_index(comp->dev, 0);
		if (IS_ERR(icc_path))
			return dev_err_probe(dev, PTR_ERR(icc_path),
					     "Failed to get icc path for comp %d\n",
					     i);

		if (icc_path) {
			ret = devm_add_action_or_reset(dev, mtk_crtc_icc_put,
						       icc_path);
			if (ret)
				return ret;

			mtk_crtc->icc_paths[i] = icc_path;
		}
	}

	mtk_crtc->mutex = mtk_mutex_get(priv->mutex_dev);
	if (IS_ERR(mtk_crtc->mutex)) {
		ret = PTR_ERR(mtk_crtc->mutex);
		dev_err(dev, "Failed to get mutex: %d\n", ret);
		return ret;
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		unsigned int comp_id = path[i];
		struct mtk_ddp_comp *comp;

		comp = &priv->ddp_comp[comp_id];
		mtk_crtc->ddp_comp[i] = comp;

		if (comp->funcs) {
			if (comp->funcs->gamma_set && comp->funcs->gamma_get_lut_size) {
				unsigned int lut_sz = mtk_ddp_gamma_get_lut_size(comp);

				if (lut_sz)
					gamma_lut_size = lut_sz;
			}

			if (comp->funcs->ctm_set)
				has_ctm = true;
		}

		mtk_ddp_comp_register_vblank_cb(comp, mtk_crtc_ddp_irq,
						&mtk_crtc->base);
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		num_comp_planes += mtk_crtc_num_comp_planes(mtk_crtc, i);

	mtk_crtc->planes = devm_kzalloc_objs(dev, struct drm_plane,
					     num_comp_planes);
	if (!mtk_crtc->planes)
		return -ENOMEM;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		ret = mtk_crtc_init_comp_planes(drm_dev, mtk_crtc, i, crtc_i);
		if (ret)
			return ret;
	}

	/*
	 * Default to use the first component as the dma dev.
	 * In the case of ovl_adaptor sub driver, it needs to use the
	 * dma_dev_get function to get representative dma dev.
	 */
	mtk_crtc->dma_dev = mtk_ddp_comp_dma_dev_get(&priv->ddp_comp[path[0]]);

	ret = mtk_crtc_init(drm_dev, mtk_crtc, crtc_i);
	if (ret < 0)
		return ret;

	if (gamma_lut_size)
		drm_mode_crtc_set_gamma_size(&mtk_crtc->base, gamma_lut_size);
	drm_crtc_enable_color_mgmt(&mtk_crtc->base, 0, has_ctm, gamma_lut_size);
	mutex_init(&mtk_crtc->hw_lock);
	spin_lock_init(&mtk_crtc->config_lock);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = mtk_crtc_init_cmdq(mtk_crtc, priv);
	if (ret)
		return ret;
#endif

	if (conn_routes) {
		for (i = 0; i < num_conn_routes; i++) {
			unsigned int comp_id = conn_routes[i].route_ddp;
			struct device_node *node = priv->comp_node[comp_id];
			struct mtk_ddp_comp *comp = &priv->ddp_comp[comp_id];

			if (!comp->dev) {
				dev_dbg(dev, "comp_id:%d, Component %pOF not initialized\n",
					comp_id, node);
				/* mark encoder_index to -1, if route comp device is not enabled */
				comp->encoder_index = -1;
				continue;
			}

			mtk_ddp_comp_encoder_index_set(&priv->ddp_comp[comp_id]);
		}

		mtk_crtc->num_conn_routes = num_conn_routes;
		mtk_crtc->conn_routes = conn_routes;

		/* increase ddp_comp_nr at the end of mtk_crtc_create */
		mtk_crtc->ddp_comp_nr++;
	}

	return 0;
}
