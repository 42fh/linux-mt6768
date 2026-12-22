/* SPDX-License-Identifier: GPL-2.0-only */
/* Shared by the two single-engine temporary diagnostics. */
/* Direct LARB PM mode. Keep common powered to read its clamp while
 * the codec is off. No protection or power register writes in this monitor.
 */
static bool isolate;
module_param(isolate, bool, 0400);
REPORT(power_initial);
REPORT(power_active);
REPORT(power_stop);
REPORT(power_late);
REPORT(live_pages);
REPORT(isolated);
static struct regmap *spm_map, *infra_map, *smi_map;

static int power_sample(u32 *out)
{
	u32 ctl, sta, sta2, ack, clamp;

	if (regmap_read(spm_map, encoder ? 0x304 : 0x370, &ctl) ||
	    regmap_read(spm_map, 0x180, &sta) ||
	    regmap_read(spm_map, 0x184, &sta2) ||
	    regmap_read(infra_map, 0x258, &ack) ||
	    regmap_read(smi_map, 0x3c0, &clamp))
		return -EIO;
	*out = (ctl & 0x111f) |
		((sta & (encoder ? BIT(9) : BIT(8))) ? BIT(16) : 0) |
		((sta2 & (encoder ? BIT(9) : BIT(8))) ? BIT(17) : 0) |
		((ack & (encoder ? BIT(31) : BIT(30))) ? BIT(18) : 0) |
		((clamp & (encoder ? BIT(4) : BIT(1))) ? BIT(19) : 0);
	return 0;
}

static int verify_stop(struct device *larb, struct iommu_domain *dom, dma_addr_t dma, size_t size)
{
	unsigned int i;

	if (power_sample(&power_stop) || power_stop != 0xc1112)
		return -EIO;
	usleep_range(5000, 6000);
	if (power_sample(&power_late) || power_late != power_stop ||
	    !pm_runtime_suspended(larb) || atomic_read(&larb->power.usage_count))
		return -EBUSY;
	for (i = 0; i < size; i += PAGE_SIZE) {
		phys_addr_t phys = iommu_iova_to_phys(dom, dma + i);

		if (!phys || !IS_ALIGNED(phys, PAGE_SIZE) ||
		    iommu_iova_to_phys(dom, dma + i + PAGE_SIZE - 1) != phys + PAGE_SIZE - 1)
			return -EFAULT;
		live_pages++;
	}
	isolated = 1;
	return 0;
}

/* Binding the platform driver keeps an extra supplier reference, so
 * use the unbound device under its lock for the isolation modes only.
 * Keep devres and the PM reference on any uncertain issued-command path.
 */
static int isolated_probe(int (*probe)(struct platform_device *))
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path(encoder ?
		"/soc/video-codec@17020000" : "/soc/video-codec@16020000");
	struct device_node *sp __free(device_node) =
		of_find_node_by_path("/soc/smi@14002000");
	struct platform_device *pdev, *common;
	void *group;
	int ret = -ENODEV;

	if (!np || !sp || !of_device_is_compatible(np, encoder ? "mediatek,mt6768-vcodec-enc" :
						    "mediatek,mt6768-vcodec-dec") ||
	    !of_device_is_compatible(sp, "mediatek,mt6768-smi-common"))
		return -EINVAL;
	pdev = of_find_device_by_node(np);
	common = of_find_device_by_node(sp);
	if (!pdev || !common || !common->dev.driver ||
	    strcmp(common->dev.driver->name, "mtk-smi-common"))
		goto out;
	spm_map = syscon_regmap_lookup_by_compatible("mediatek,mt6768-scpsys");
	infra_map = syscon_regmap_lookup_by_compatible("mediatek,mt6768-infracfg-ao");
	smi_map = device_node_to_regmap(sp);
	if (IS_ERR(spm_map) || IS_ERR(infra_map) || IS_ERR(smi_map))
		goto out;
	device_lock(&pdev->dev);
	if (pdev->dev.driver)
		goto unlock;
	group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	if (!group)
		goto unlock;
	ret = pm_runtime_resume_and_get(&common->dev);
	if (ret >= 0) {
		ret = probe(pdev);
		if (retained) {
			device_unlock(&pdev->dev);
			return 0;
		}
		if (pm_runtime_put_sync(&common->dev) < 0)
			failure = EIO;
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
