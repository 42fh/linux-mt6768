/* SPDX-License-Identifier: GPL-2.0-only */
/* Included by the private DSI owner after its clock/lock context definition. */

static int rephone_cycle_engine(struct device *dev, unsigned int index,
			       enum rephone_scanout_operation op,
			       struct rephone_scanout_context *context)
{
	return index == 2 ? mtk_rdma_rephone_operation(dev, op, context) :
		mtk_ovl_rephone_operation(dev, op, context);
}

static struct device *rephone_cycle_device(struct device *owner, const char *property,
					 unsigned int index, u32 address, const char *driver)
{
	struct device_node *node = of_parse_phandle(owner->of_node, property, index);
	struct platform_device *pdev;
	struct resource *res;

	if (!node)
		return ERR_PTR(-EINVAL);
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != address || resource_size(res) != 0x1000 ||
	    !pdev->dev.driver || strcmp(pdev->dev.driver->name, driver) ||
	    !pm_runtime_active(&pdev->dev)) {
		put_device(&pdev->dev);
		return ERR_PTR(-EINVAL);
	}
	return &pdev->dev;
}

static void rephone_cycle_log(struct device *dev, const char *phase,
			     struct rephone_scanout_context *c)
{
	unsigned int i;

	for (i = 0; i < 3; i++)
		dev_info(dev, "Scanout %s engine%u en=%#x src=%#x ext=%#x sta=%#x flow=%#x debug0=%#x addr0=%#x pitch0=%#x counters=%#x/%#x/%#x/%#x\n",
			 phase, i, c[i].enable, c[i].source, c[i].ext, c[i].sta, c[i].flow,
			 c[i].debug[0], c[i].addr[0], c[i].pitch[0], c[i].counters[0],
			 c[i].counters[1], c[i].counters[2], c[i].counters[3]);
}

static int rephone_cycle_quiet(struct device *larb, u32 *status)
{
	u64 deadline = ktime_get_ns() + 100000000;
	unsigned int quiet = 0;
	int ret;

	do {
		ret = rephone_larb_cycle_status(larb, status);
		if (ret)
			return ret;
		quiet = *status ? 0 : quiet + 1;
		if (quiet == 5)
			return 0;
		usleep_range(1000, 1500);
	} while (ktime_get_ns() < deadline);
	return -ETIMEDOUT;
}

static int rephone_dsi_scanout_transition(struct device *dev, struct rephone_dsi_native *test,
		struct rephone_scanout_cycle_test *cycle, u32 expected_address,
		struct rephone_scanout_buffer *buffer)
{
	struct rephone_scanout_context running;
	struct device *engines[3] = {}, *larb = NULL;
	static const u32 addresses[] = { 0x1400b000, 0x1400c000, 0x1400d000 };
	unsigned int i;
	u32 status;
	u64 deadline;
	bool dsi_stopped = false, changed = false;
	int ret = 0, result = 0;

	if (cycle->attempted)
		return -EALREADY;
	if (!of_property_read_bool(dev->of_node, "gigaset,scanout-cycle-test") ||
	    test->attempted || test->cycle_attempted || test->command_attempted ||
	    test->recovering || !pm_runtime_active(dev))
		return -EPERM;
	cycle->attempted = true;
	cycle->stage = 1;
	for (i = 0; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		if (readl(test->regs + rephone_dsi_offsets[i]) != test->inherited[i]) {
			ret = -EAGAIN;
			goto out;
		}
	if (test->inherited[0] != 1) {
		ret = -EINVAL;
		goto out;
	}
	for (i = 0; i < 3; i++) {
		engines[i] = rephone_cycle_device(dev, "gigaset,scanout-engines", i,
			addresses[i], i == 2 ? "mediatek-disp-rdma" : "mediatek-disp-ovl");
		if (IS_ERR(engines[i])) {
			ret = PTR_ERR(engines[i]);
			engines[i] = NULL;
			goto out;
		}
		ret = rephone_cycle_engine(engines[i], i, REPHONE_SCANOUT_CAPTURE, &cycle->before[i]);
		if (ret)
			goto out;
	}
	larb = rephone_cycle_device(dev, "gigaset,scanout-larb", 0, 0x14003000,
			 of_property_read_bool(dev->of_node, "gigaset,translated-dma-scanout-test") ?
			 "mtk-smi-larb" : "rephone-larb-state-capture");
	if (IS_ERR(larb)) {
		ret = PTR_ERR(larb);
		larb = NULL;
		goto out;
	}
	ret = rephone_larb_cycle_status(larb, &cycle->larb_before);
	if (ret)
		goto out;
	/* First cycle deliberately accepts only the measured firmware arrangement. */
	if (cycle->before[0].layers != 4 || cycle->before[1].layers != 2 ||
	    cycle->before[2].layers || cycle->before[0].source != 1 ||
	    cycle->before[1].source || cycle->before[0].ext || cycle->before[1].ext ||
	    cycle->before[0].addr[0] != expected_address || cycle->before[0].pitch[0] != 4352 ||
	    cycle->before[0].roi != 0x09240438 || cycle->before[1].roi != 0x09240438 ||
	    cycle->before[0].enable != 1 || cycle->before[1].enable != 1 ||
	    (cycle->before[2].enable & ~GENMASK(12, 8)) != 1 ||
	    cycle->before[2].roi != 1080 || cycle->before[2].size1 != 2340 ||
	    cycle->before[2].addr[0] || cycle->before[2].pitch[0]) {
		ret = -EINVAL;
		goto out;
	}
	rephone_cycle_log(dev, "before", cycle->before);
	cycle->stage = 2;
	ret = rephone_cycle_engine(engines[0], 0, REPHONE_SCANOUT_STOP_MEMORY, &cycle->before[0]);
	if (ret)
		goto restore;
	for (i = 0; i < 3; i++) {
		cycle->stage = 3 + i;
		ret = rephone_cycle_engine(engines[i], i, REPHONE_SCANOUT_STOP_ENGINE, &cycle->before[i]);
		if (ret)
			goto restore;
	}
	cycle->stage = 6;
	dsi_stopped = true;
	writel(0, test->regs + REPHONE_DSI_START);
	if (readl(test->regs + REPHONE_DSI_START)) {
		ret = -EIO;
		goto restore;
	}
	ret = readl_poll_timeout(test->regs + REPHONE_DSI_INTSTA, status,
				 !(status & REPHONE_DSI_BUSY), 1000, 100000);
	if (ret)
		goto restore;
	cycle->stage = 7;
	ret = rephone_cycle_quiet(larb, &cycle->larb_stopped);
	if (ret)
		goto restore;
	cycle->drained = true;
	cycle->stopped_ns = ktime_get_ns();
	cycle->stage = 8;
	if (buffer) {
		ret = mtk_ovl_rephone_set_buffer(engines[0], &cycle->before[0], buffer);
		if (ret && buffer->touched)
			goto recover;
		if (ret)
			goto restore;
		/* Verification now expects the new address; original is held by caller. */
		cycle->before[0].addr[0] = buffer->address;
	}
	usleep_range(20000, 21000);
restore:
	result = ret;
	/* Capture even failed predicates before restoration changes the evidence. */
	for (i = 0; i < 3; i++) {
		rephone_cycle_engine(engines[i], i, REPHONE_SCANOUT_CAPTURE, &cycle->stopped[i]);
		changed |= cycle->before[i].engine_changed || cycle->before[i].memory_changed;
	}
	rephone_cycle_log(dev, "stopped", cycle->stopped);
	dev_info(dev, "Scanout stop result=%d stage=%d drained=%u larb=%#x\n",
		 result, cycle->stage, cycle->drained, cycle->larb_stopped);
	if (!changed && !dsi_stopped)
		goto out;
	/* Downstream first, while DSI is stopped if that stage was reached. */
	for (i = 3; i-- > 0; )
		if (cycle->before[i].engine_changed) {
			ret = rephone_cycle_engine(engines[i], i, REPHONE_SCANOUT_RESTORE_ENGINE,
					   &cycle->before[i]);
			if (ret)
				goto recover;
		}
	if (cycle->before[0].memory_changed) {
		ret = rephone_cycle_engine(engines[0], 0, REPHONE_SCANOUT_RESTORE_MEMORY, &cycle->before[0]);
		if (ret)
			goto recover;
	}
	if (dsi_stopped) {
		writel(0, test->regs + REPHONE_DSI_START);
		writel(1, test->regs + REPHONE_DSI_START);
	}
	for (i = 0; i < 3; i++) {
		ret = rephone_cycle_engine(engines[i], i, REPHONE_SCANOUT_VERIFY, &cycle->before[i]);
		if (ret)
			goto recover;
		ret = rephone_cycle_engine(engines[i], i, REPHONE_SCANOUT_CAPTURE, &cycle->after[i]);
		if (ret)
			goto recover;
	}
	for (i = 0; i < ARRAY_SIZE(rephone_dsi_offsets); i++)
		if (readl(test->regs + rephone_dsi_offsets[i]) != test->inherited[i]) {
			ret = -EIO;
			goto recover;
		}
	/* Prove streaming resumed; a restored enable bit alone is insufficient. */
	deadline = ktime_get_ns() + 100000000;
	do {
		usleep_range(1000, 1500);
		ret = rephone_cycle_engine(engines[2], 2, REPHONE_SCANOUT_CAPTURE, &running);
		if (ret)
			goto recover;
		if (memcmp(running.counters, cycle->after[2].counters, sizeof(running.counters)))
			break;
	} while (ktime_get_ns() < deadline);
	if (!memcmp(running.counters, cycle->after[2].counters, sizeof(running.counters))) {
		ret = -ETIMEDOUT;
		goto recover;
	}
	ret = rephone_larb_cycle_status(larb, &cycle->larb_after);
	if (ret)
		goto recover;
	cycle->restored = true;
	cycle->restored_ns = ktime_get_ns();
	rephone_cycle_log(dev, "restored", cycle->after);
	ret = result;
	goto out;
recover:
	/* Unknown restoration state: stop transport and use the existing recovery guard. */
	writel(0, test->regs + REPHONE_DSI_START);
	test->recovering = true;
	dev_crit(dev, "Scanout restoration failed=%d stage=%d; recovery reboot\n", ret, cycle->stage);
	orderly_reboot();
out:
	cycle->result = ret;
	for (i = 0; i < 3; i++)
		if (engines[i])
			put_device(engines[i]);
	if (larb)
		put_device(larb);
	return ret;
}

static int rephone_dsi_scanout_cycle(struct device *dev, struct rephone_dsi_native *test)
{
	return rephone_dsi_scanout_transition(dev, test, &test->scanout, 0x7cfb0000, NULL);
}

static ssize_t scanout_cycle_test_store(struct device *dev, struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "stop-restore"))
		return -EINVAL;
	mutex_lock(&test->lock);
	ret = rephone_dsi_scanout_cycle(dev, test);
	test->scanout.result = ret;
	mutex_unlock(&test->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(scanout_cycle_test);

static ssize_t scanout_cycle_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rephone_dsi_native *test = dev_get_drvdata(dev);
	struct rephone_scanout_cycle_test *s = &test->scanout;
	int length;

	mutex_lock(&test->lock);
	length = sysfs_emit(buf,
		"attempted=%u restored=%u drained=%u result=%d stage=%d larb_before=%#x larb_stopped=%#x larb_after=%#x stopped_ns=%llu restored_ns=%llu\n",
		s->attempted, s->restored, s->drained, s->result, s->stage,
		s->larb_before, s->larb_stopped, s->larb_after, s->stopped_ns, s->restored_ns);
	mutex_unlock(&test->lock);
	return length;
}
static DEVICE_ATTR_RO(scanout_cycle_state);
