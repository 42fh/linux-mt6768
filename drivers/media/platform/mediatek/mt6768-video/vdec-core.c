// SPDX-License-Identifier: GPL-2.0-only
/* Common MT6768 decoder transaction and stream DMA lifetime. */
#include <dt-bindings/clock/mediatek,mt6768-vdecsys.h>
#include <linux/cacheflush.h>
#include <linux/delay.h>
#include <linux/highmem.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/vmalloc.h>

#include "codec-dma.h"
#include "codec-owner.h"
#include "vdec-core.h"

struct vdec_hw vdec;
unsigned int vdec_retained;
module_param_named(retained, vdec_retained, uint, 0400);

static unsigned int allocations, freed, released_pages;

int vdec_bind(struct platform_device *pdev)
{
	int ret;

	if (!codec_board_allowed())
		return -ENODEV;
	ret = codec_bind(pdev);
	if (ret)
		return ret;
	vdec.pdev = pdev;
	vdec.base = engine_base;
	init_completion(&vdec.done);
	return 0;
}

bool vdec_open_allowed(void)
{
	return codec_open_allowed();
}

static int check_pages(struct iommu_domain *dom, dma_addr_t dma, size_t size)
{
	size_t i;

	for (i = 0; i < size; i += PAGE_SIZE) {
		phys_addr_t phys = iommu_iova_to_phys(dom, dma + i);

		if (!phys || !IS_ALIGNED(phys, PAGE_SIZE) ||
		    iommu_iova_to_phys(dom, dma + i + PAGE_SIZE - 1) !=
			    phys + PAGE_SIZE - 1)
			return -EFAULT;
	}
	return 0;
}

static void pool_for_cpu(struct device *dev, struct vdec_pool *pool)
{
	dma_sync_sgtable_for_cpu(dev, pool->arena, DMA_BIDIRECTIONAL);
	invalidate_kernel_vmap_range(pool->cpu, pool->bytes);
}

static int pool_get(struct device *dev, struct vdec_pool *pool, size_t bytes)
{
	struct sg_table *sgt;
	dma_addr_t dma;
	u8 *cpu;

	if (!bytes || bytes > U32_MAX || !PAGE_ALIGNED(bytes))
		return -EINVAL;
	if (pool->cpu)
		return pool->bytes == bytes ? 0 : -EINVAL;

	sgt = dma_alloc_noncontiguous(dev, bytes, DMA_BIDIRECTIONAL, GFP_KERNEL, 0);
	if (!sgt)
		return -ENOMEM;
	dma = sg_dma_address(sgt->sgl);
	if (sgt->nents != 1 || sg_dma_len(sgt->sgl) < bytes ||
	    !PAGE_ALIGNED(dma) || dma > DMA_BIT_MASK(32) - (bytes - 1))
		goto free;
	cpu = dma_vmap_noncontiguous(dev, bytes, sgt);
	if (!cpu)
		goto free;
	*pool = (struct vdec_pool) {
		.arena = sgt, .cpu = cpu, .dma = dma, .bytes = bytes,
	};
	pool_for_cpu(dev, pool);
	allocations++;
	return 0;
free:
	dma_free_noncontiguous(dev, bytes, sgt, DMA_BIDIRECTIONAL);
	return -ENOMEM;
}

static int release_pool_locked(struct vdec_ctx *ctx)
{
	struct device *dev = &engine->dev;
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	struct vdec_pool *pool = &ctx->pool;
	unsigned int unmapped = 0;
	size_t i;

	if (vdec_retained)
		return -EBUSY;
	dma_vunmap_noncontiguous(dev, pool->cpu);
	dma_free_noncontiguous(dev, pool->bytes, pool->arena, DMA_BIDIRECTIONAL);
	freed++;
	for (i = 0; dom && i < pool->bytes; i += PAGE_SIZE)
		if (!iommu_iova_to_phys(dom, pool->dma + i))
			unmapped++;
	i = pool->bytes / PAGE_SIZE;
	*pool = (struct vdec_pool){};
	if (unmapped != i)
		return -EIO;
	released_pages += unmapped;
	return 0;
}

int vdec_pool_release(struct vdec_ctx *ctx)
{
	int ret;

	if (!ctx->pool.cpu)
		return 0;

	/*
	 * The encoder shares our IOVA space. Keep its next mapping out
	 * of the interval between freeing the pool and checking that
	 * every old translation has gone away.
	 */
	rephone_codec_lock_cleanup();
	scoped_guard(mutex, &rephone_codec_iova_lock)
		ret = release_pool_locked(ctx);
	rephone_codec_leave(vdec_retained);

	return ret;
}

static int check_mask(int irq)
{
	bool masked, pending, active;

	if (irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked) ||
	    irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &pending) ||
	    irq_get_irqchip_state(irq, IRQCHIP_STATE_ACTIVE, &active))
		return -EIO;
	return masked && !pending && !active ? 0 : -EBUSY;
}

bool vdec_busy(void)
{
	unsigned int i;

	if (readl(vdec.larb))
		return true;
	for (i = 0; i < 9; i++)
		if (readl(vdec.larb + 0x280 + i * 4))
			return true;
	return false;
}

bool vdec_pending(void)
{
	bool state;

	return irq_get_irqchip_state(vdec.irq, IRQCHIP_STATE_PENDING, &state) || state;
}

int vdec_command(void __iomem *b, u32 offset, const u32 *misc,
		 bool (*status)(void __iomem *b))
{
	u32 value, gate;
	int i, quiet = 0;

	if (vdec_busy() || vdec_pending() || status(b) || vdec.irqs)
		return -EIO;
	enable_irq(vdec.irq);
	if (READ_ONCE(vdec.irqs) || status(b)) {
		disable_irq(vdec.irq);
		return -EIO;
	}
	dma_wmb();
	writel(1, b + offset);
	if (!wait_for_completion_timeout(&vdec.done, msecs_to_jiffies(100))) {
		disable_irq(vdec.irq);
		return -ETIMEDOUT;
	}
	synchronize_irq(vdec.irq);
	if (vdec.irqs != 1 || *misc != BIT(16) ||
	    regmap_read(vdec.clocks, 0, &gate) || gate != 1)
		return -EIO;
	value = readl(b + 0x50a4);
	writel(value | 0x11, b + 0x50a4);
	writel(readl(b + 0x50a4) & ~0x10U, b + 0x50a4);
	if ((readl(b + 0x50a4) & BIT(16)) || vdec_pending())
		return -EIO;
	for (i = 0; i < 2000 && quiet < 8; i++) {
		quiet = vdec_busy() ? 0 : quiet + 1;
		udelay(2);
	}
	if (quiet != 8 || !pm_runtime_active(&vdec.pdev->dev) ||
	    !atomic_read(&vdec.pdev->dev.power.usage_count) || vdec.gate != 0x111 ||
	    regmap_read(vdec.clocks, 0, &gate) || gate != 1)
		return -EBUSY;
	for (i = 0; i < 32; i++) {
		if (vdec_busy())
			return -EBUSY;
		udelay(2);
	}
	if (regmap_write(vdec.clocks, 0, BIT(8) | BIT(4)) ||
	    regmap_read(vdec.clocks, 0, &gate) || gate != vdec.gate)
		return -EIO;
	return 0;
}

static irqreturn_t picture_irq(int irq, void *data)
{
	struct vdec_hw *hw = data;

	disable_irq_nosync(irq);
	hw->irqs++;
	hw->snapshot(hw->base);
	complete(&hw->done);
	return IRQ_HANDLED;
}

static struct regmap *spm_map, *infra_map, *smi_map;

static int power_sample(u32 *out)
{
	u32 ctl, sta, sta2, ack, clamp;

	if (regmap_read(spm_map, 0x370, &ctl) ||
	    regmap_read(spm_map, 0x180, &sta) ||
	    regmap_read(spm_map, 0x184, &sta2) ||
	    regmap_read(infra_map, 0x258, &ack) ||
	    regmap_read(smi_map, 0x3c0, &clamp))
		return -EIO;
	*out = (ctl & 0x111f) |
	       ((sta & BIT(8)) ? BIT(16) : 0) |
	       ((sta2 & BIT(8)) ? BIT(17) : 0) |
	       ((ack & BIT(30)) ? BIT(18) : 0) |
	       ((clamp & BIT(1)) ? BIT(19) : 0);
	return 0;
}

static int verify_stop(struct device *larb, struct iommu_domain *dom,
		       dma_addr_t dma, size_t size)
{
	u32 power_stop, power_late;

	if (power_sample(&power_stop) || power_stop != 0xc1112)
		return -EIO;
	if (power_sample(&power_late) || power_late != power_stop ||
	    !pm_runtime_suspended(larb) ||
	    atomic_read(&larb->power.usage_count))
		return -EBUSY;
	if (check_pages(dom, dma, size))
		return -EFAULT;
	if (power_sample(&power_late) || power_late != power_stop ||
	    !pm_runtime_suspended(larb) ||
	    atomic_read(&larb->power.usage_count))
		return -EBUSY;
	return 0;
}

/*
 * The power domain keeps its votes throughout a frame. Completion
 * clears ACTIVE and EN_ENG in hardware without consuming a CCF vote.
 * Use the same provider as the LARB, including on earlier Rephone DTs
 * which predate the explicit decoder reference.
 */
static struct regmap *decoder_syscon(struct device_node *decoder,
				     struct device_node *larb)
{
	struct of_phandle_args clock;
	struct regmap *map;
	int idx, ret;

	idx = of_property_match_string(larb, "clock-names", "smi");
	if (idx < 0)
		return ERR_PTR(idx);
	ret = of_parse_phandle_with_args(larb, "clocks", "#clock-cells",
					  idx, &clock);
	if (ret)
		return ERR_PTR(ret);
	if (clock.args_count != 1 || clock.args[0] != CLK_VDEC_LARB1 ||
	    !of_device_is_compatible(clock.np, "mediatek,mt6768-vdecsys")) {
		of_node_put(clock.np);
		return ERR_PTR(-EINVAL);
	}
	if (of_property_present(decoder, "mediatek,vdecsys")) {
		struct device_node *sys = of_parse_phandle(decoder, "mediatek,vdecsys", 0);

		ret = sys == clock.np ? 0 : -EINVAL;
		of_node_put(sys);
		if (ret) {
			of_node_put(clock.np);
			return ERR_PTR(ret);
		}
	}
	map = syscon_node_to_regmap(clock.np);
	of_node_put(clock.np);
	return map;
}

static int check_ports(struct iommu_domain *dom)
{
	unsigned int i;

	for (i = 0; i < 9; i++)
		if (readl(vdec.larb + 0x380 + i * 4) != 1)
			return -EIO;
	for (i = 0; i < SZ_64K; i += PAGE_SIZE)
		if (iommu_iova_to_phys(dom, i) ||
		    iommu_iova_to_phys(dom, i + PAGE_SIZE - 1))
			return -EIO;
	return 0;
}

static int run_picture(struct vdec_ctx *ctx, size_t bytes,
		       const struct vdec_ops *ops)
{
	struct device *dev = &engine->dev;
	struct iommu_fwspec *spec = dev_iommu_fwspec_get(dev);
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	struct resource *res = platform_get_resource(engine, IORESOURCE_MEM, 0);
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/soc/memory-controller@16010000");
	struct platform_device *larb;
	struct vdec_pool *pool = &ctx->pool;
	struct irq_data *data;
	struct resource *lr;
	u32 power, gate_post;
	bool masked;
	int irq, ret, i;

	if (!codec_board_allowed() || !res || res->start != 0x16020000 ||
	    resource_size(res) != SZ_64K || !dom || dom->type != IOMMU_DOMAIN_DMA ||
	    !spec || spec->num_ids != 9 || !np || PAGE_SIZE != SZ_4K ||
	    !dev->coherent_dma_mask || dev->coherent_dma_mask > DMA_BIT_MASK(32))
		return -ENODEV;
	for (i = 0; i < 9; i++)
		if (spec->ids[i] != 0x20 + i)
			return -EINVAL;
	irq = platform_get_irq(engine, 0);
	if (irq < 0)
		return irq;
	data = irq_get_irq_data(irq);
	if (!data || !data->parent_data ||
	    irq_get_trigger_type(irq) != IRQ_TYPE_LEVEL_LOW ||
	    irqd_to_hwirq(data) != 246 || irqd_to_hwirq(data->parent_data) != 278)
		return -EINVAL;
	vdec.clocks = decoder_syscon(dev->of_node, np);
	if (IS_ERR(vdec.clocks))
		return PTR_ERR(vdec.clocks);
	larb = of_find_device_by_node(np);
	if (!larb)
		return -ENODEV;
	ret = -EBUSY;
	if (!larb->dev.driver || strcmp(larb->dev.driver->name, "mtk-smi-larb") ||
	    atomic_read(&larb->dev.power.usage_count) || !pm_runtime_suspended(&larb->dev))
		goto out;
	ret = -ENODEV;
	lr = platform_get_resource(larb, IORESOURCE_MEM, 0);
	if (!lr || lr->start != 0x16010000 || resource_size(lr) < SZ_4K)
		goto out;
	vdec.larb = devm_ioremap(dev, lr->start, SZ_4K);
	if (!vdec.larb)
		goto out;
	ret = pool_get(dev, pool, bytes);
	if (ret)
		goto out;
	ret = check_pages(dom, pool->dma, bytes);
	if (ret)
		goto out;
	ret = ops->prepare(ctx);
	if (ret)
		goto out;
	vdec.irq = irq;
	vdec.irqs = 0;
	vdec.snapshot = ops->snapshot;
	vdec.domain = dom;
	reinit_completion(&vdec.done);
	ret = request_irq(irq, picture_irq, IRQF_NO_AUTOEN, "rephone-vdec-fifo", &vdec);
	if (ret)
		goto out;
	irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
	ret = check_mask(irq);
	if (ret)
		goto free;
	if (power_sample(&power) || power != 0xc1112) {
		ret = -EBUSY;
		goto free;
	}
	ret = codec_resume(&larb->dev);
	if (ret < 0)
		goto free;
	if (regmap_read(vdec.clocks, 0, &vdec.gate) ||
	    power_sample(&power) || power != 0x3000d || check_ports(dom) ||
	    (vdec.gate & 0x111) != 0x111) {
		ret = -EIO;
	} else {
		flush_kernel_vmap_range(pool->cpu, bytes);
		dma_sync_sgtable_for_device(dev, pool->arena, DMA_BIDIRECTIONAL);
		dma_wmb();
		ret = ops->run(ctx);
	}
	masked = !check_mask(irq);
	if (regmap_read(vdec.clocks, 0, &gate_post) || gate_post != 0x111 || !masked)
		ret = -EIO;
	if (ops->issued() && (!ops->drained() || !masked))
		goto quarantine;
	if (codec_suspend(&larb->dev) < 0 ||
	    verify_stop(&larb->dev, dom, pool->dma, bytes)) {
		ret = -EIO;
		if (ops->issued())
			goto quarantine;
	}
	dma_rmb();
	pool_for_cpu(dev, pool);
	if (!ret)
		ret = ops->finish(ctx);
free:
	free_irq(irq, &vdec);
out:
	platform_device_put(larb);
	return ret;
quarantine:
	/* Pin IRQ cookie, mappings, supplier and module until reboot. */
	__module_get(THIS_MODULE);
	vdec_retained = 1;
	return -EIO;
}

static int guarded_run(struct vdec_ctx *ctx, size_t bytes,
		       const struct vdec_ops *ops)
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/soc/video-codec@16020000");
	struct device_node *sp __free(device_node) =
		of_find_node_by_path("/soc/smi@14002000");
	struct platform_device *pdev, *common;
	void *group;
	int ret = -ENODEV;

	if (!np || !sp ||
	    !of_device_is_compatible(np,
				     "mediatek,mt6768-vcodec-dec") ||
	    !of_device_is_compatible(sp, "mediatek,mt6768-smi-common"))
		return -EINVAL;
	pdev = of_find_device_by_node(np);
	common = of_find_device_by_node(sp);
	if (!pdev || !common || !common->dev.driver ||
	    strcmp(common->dev.driver->name, "mtk-smi-common"))
		goto out;
	spm_map = syscon_regmap_lookup_by_compatible("mediatek,mt6768-scpsys");
	infra_map = syscon_regmap_lookup_by_compatible(
		"mediatek,mt6768-infracfg-ao");
	smi_map = device_node_to_regmap(sp);
	if (IS_ERR(spm_map) || IS_ERR(infra_map) || IS_ERR(smi_map))
		goto out;
	device_lock(&pdev->dev);
	if (pdev != engine || !pdev->dev.driver)
		goto unlock;
	group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	if (!group)
		goto unlock;
	ret = pm_runtime_resume_and_get(&common->dev);
	if (ret >= 0) {
		ret = run_picture(ctx, bytes, ops);
		if (vdec_retained) {
			device_unlock(&pdev->dev);
			return -EIO;
		}
		if (pm_runtime_put_sync(&common->dev) < 0)
			ret = -EIO;
	}
	devres_release_group(&pdev->dev, group);
unlock:
	device_unlock(&pdev->dev);
out:
	if (common)
		platform_device_put(common);
	if (pdev)
		platform_device_put(pdev);
	return ret;
}

/* VENC owns the shared lock. Neither engine may run after an unsafe drain. */
int vdec_execute(struct vdec_ctx *ctx, size_t bytes, const struct vdec_ops *ops)
{
	int ret = rephone_codec_enter();

	if (ret)
		return ret;
	ret = guarded_run(ctx, bytes, ops);
	rephone_codec_leave(vdec_retained);
	return ret;
}
