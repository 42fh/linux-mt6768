/* SPDX-License-Identifier: GPL-2.0-only */
/* Private two-boundary test; never release a possibly referenced DMA buffer. */
#define REPHONE_DMA_SCANOUT_PITCH 4352UL
#define REPHONE_DMA_SCANOUT_HEIGHT 2340
#define REPHONE_DMA_SCANOUT_BYTES (REPHONE_DMA_SCANOUT_PITCH * REPHONE_DMA_SCANOUT_HEIGHT)
#define REPHONE_DMA_SCANOUT_SIZE PAGE_ALIGN(REPHONE_DMA_SCANOUT_BYTES)

static void rephone_dma_scanout_fill(u32 *row)
{
	static const u32 colors[] = { 0xffff0000, 0xff00ff00, 0xff0000ff, 0xffffffff };
	const unsigned int stride = REPHONE_DMA_SCANOUT_PITCH / sizeof(*row);
	const unsigned int width = 1080;
	const unsigned int band = width / ARRAY_SIZE(colors);
	unsigned int i, y;

	/* Write the WC buffer once, including row padding and the page tail. */
	for (y = 0; y < REPHONE_DMA_SCANOUT_HEIGHT; y++) {
		for (i = 0; i < ARRAY_SIZE(colors); i++)
			memset32(row + i * band, colors[i], band);
		memset32(row + width, 0, stride - width);
		row += stride;
	}
	memset(row, 0, REPHONE_DMA_SCANOUT_SIZE - REPHONE_DMA_SCANOUT_BYTES);
}

static int rephone_dma_scanout_run(struct device *dev, struct rephone_dsi_native *test)
{
	struct rephone_dma_scanout_test *s = &test->dma_scanout;
	struct device_node *node;
	struct resource framebuffer;
	dma_addr_t address;
	bool translated = of_property_read_bool(dev->of_node, "gigaset,translated-dma-scanout-test");
	int ret;

	if (s->attempted)
		return -EALREADY;
	if (!of_property_read_bool(dev->of_node, "gigaset,dma-scanout-test") ||
	    test->scanout.attempted || test->attempted || test->cycle_attempted ||
	    test->command_attempted || test->recovering || !pm_runtime_active(dev))
		return -EPERM;
	s->attempted = true;
	s->translated = translated;
	s->owner = rephone_cycle_device(dev, "gigaset,scanout-engines", 0, 0x1400b000,
					"mediatek-disp-ovl");
	if (IS_ERR(s->owner)) {
		ret = PTR_ERR(s->owner);
		s->owner = NULL;
		return ret;
	}
	ret = -EPERM;
	if (!s->owner->dma_mask || dma_get_mask(s->owner) != DMA_BIT_MASK(32) ||
	    s->owner->coherent_dma_mask != DMA_BIT_MASK(32))
		goto out;
	if (translated) {
		if (!device_iommu_mapped(s->owner) ||
		    !of_property_read_bool(s->owner->of_node, "gigaset,translated-buffer-test"))
			goto out;
	} else if (device_iommu_mapped(s->owner) || get_dma_ops(s->owner) ||
		   s->owner->dma_range_map) {
		goto out;
	}
	/* Use LK's existing reservation; never introduce a duplicate static node. */
	node = of_find_compatible_node(NULL, NULL, "mediatek,framebuffer");
	ret = -ENODEV;
	if (!node)
		goto out;
	ret = of_address_to_resource(node, 0, &framebuffer);
	of_node_put(node);
	if (ret)
		goto out;
	ret = -EINVAL;
	if (framebuffer.start != 0x7cfb0000 || framebuffer.end < framebuffer.start ||
	    framebuffer.end > DMA_BIT_MASK(32) ||
	    resource_size(&framebuffer) < REPHONE_DMA_SCANOUT_SIZE)
		goto out;
	s->cpu = dma_alloc_wc(s->owner, REPHONE_DMA_SCANOUT_SIZE, &address,
			      GFP_KERNEL | __GFP_NOWARN | __GFP_NORETRY);
	ret = -ENOMEM;
	if (!s->cpu)
		goto out;
	s->allocated = true;
	s->submit.address = address;
	s->submit.size = REPHONE_DMA_SCANOUT_SIZE;
	ret = -ERANGE;
	if ((address & 0xfff) || address > DMA_BIT_MASK(32) - (REPHONE_DMA_SCANOUT_SIZE - 1) ||
	    (address <= framebuffer.end &&
	     address + REPHONE_DMA_SCANOUT_SIZE - 1 >= framebuffer.start))
		goto free;
	if (translated) {
		ret = rephone_scanout_dma_mapping(s->owner, s->cpu, address,
					 REPHONE_DMA_SCANOUT_SIZE, &framebuffer,
					 &s->first_physical, &s->granules_checked);
		if (ret)
			goto free;
		s->mapping_checked = true;
	}
	rephone_dma_scanout_fill(s->cpu);
	/* Complete WC writes before the first possible engine address write. */
	wmb();
	ret = rephone_dsi_scanout_transition(dev, test, &s->cycles[0], 0x7cfb0000,
					    &s->submit);
	if (ret) {
		if (s->submit.touched || test->recovering)
			goto retain;
		goto free;
	}
	s->shown = true;
	dev_info(dev, "DMA pattern address=%#llx size=%lu; restoring after1500ms\n",
		 (unsigned long long)s->submit.address, REPHONE_DMA_SCANOUT_SIZE);
	msleep(1500);
	s->restore.address = framebuffer.start;
	s->restore.size = REPHONE_DMA_SCANOUT_SIZE;
	ret = rephone_dsi_scanout_transition(dev, test, &s->cycles[1], address, &s->restore);
	if (ret)
		goto retain;
	/* Second drain, original address readback and resumed original stream passed. */
	s->restored = true;
free:
	dma_free_wc(s->owner, REPHONE_DMA_SCANOUT_SIZE, s->cpu, address);
	s->cpu = NULL;
	s->freed = true;
out:
	put_device(s->owner);
	s->owner = NULL;
	return ret;
retain:
	/* Keep both allocation and owner reference until recovery; no managed free. */
	s->retained = true;
	if (!test->recovering) {
		writel(0, test->regs + REPHONE_DSI_START);
		test->recovering = true;
		orderly_reboot();
	}
	dev_crit(dev, "DMA scanout failed=%d; retaining buffer%#llx through recovery\n",
		 ret, (unsigned long long)s->submit.address);
	return ret;
}

static ssize_t dma_scanout_test_store(struct device *dev, struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "pattern-restore"))
		return -EINVAL;
	mutex_lock(&test->lock);
	ret = rephone_dma_scanout_run(dev, test);
	test->dma_scanout.result = ret;
	mutex_unlock(&test->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(dma_scanout_test);

static ssize_t dma_scanout_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	struct rephone_dma_scanout_test *s = &test->dma_scanout;
	int length;

	mutex_lock(&test->lock);
	length = sysfs_emit(buf,
		"attempted=%u allocated=%u shown=%u restored=%u freed=%u retained=%u result=%d address=%#llx submit_touched=%u restore_touched=%u first_drained=%u second_drained=%u first_result=%d second_result=%d translated=%u mapping_checked=%u first_physical=%#llx granules_checked=%zu\n",
		s->attempted, s->allocated, s->shown, s->restored, s->freed, s->retained,
		s->result, (unsigned long long)s->submit.address, s->submit.touched,
		s->restore.touched, s->cycles[0].drained, s->cycles[1].drained,
		s->cycles[0].result, s->cycles[1].result, s->translated, s->mapping_checked,
		(unsigned long long)s->first_physical, s->granules_checked);
	mutex_unlock(&test->lock);
	return length;
}
static DEVICE_ATTR_RO(dma_scanout_state);
