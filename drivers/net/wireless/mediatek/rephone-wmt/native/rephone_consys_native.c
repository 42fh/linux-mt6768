// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6768 CONSYS power, firmware and DMA resource owner. The resource
 * sequence follows the reset-held identity diagnostic verified on Rephone.
 * The MPU and remap ABI follows MediaTek mt6768.c (pinned in ../SOURCE.json),
 * the vendor kernel-4.14 mpu_v1.c and the read/SET/restore hardware trial.
 */
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#include "consys_boot_types.h"
#include "consys_dma_types.h"
#include "consys_memory_types.h"
#include "consys_native.h"
#include "consys_rom.h"

/* Protect owner publication and serialize resource transitions with sleep. */
static DEFINE_MUTEX(owner_lock);
static bool sleep_preparing;
static struct device_node *held_node;
static struct reset_control *held_reset;

struct consys_native {
	struct device *dev;
	void __iomem *mcu;
	void __iomem *misc;
	void __iomem *misc_on;
	void __iomem *afe;
	void __iomem *shared_mmio;
	struct device *mmio_consumer;
	struct device_link *mmio_link;
	bool wlan_dma_active;
	struct clk *clock;
	struct regulator_bulk_data rails[3];
	struct pinctrl *pinctrl;
	struct pinctrl_state *active_pins;
	struct pinctrl_state *sleep_pins;
	struct regmap *infra;
	struct consys_memory memory;
	struct consys_dma dma;
	struct consys_boot boot;
	void __iomem *rom_map;
	u8 *rom_check;
	bool active;
	bool quarantined;
	bool pinned;
	bool staged;
	bool retained;
	u32 policy[32][4];
	bool rails_on;
	bool clock_on;
	bool pins_dirty;
	bool domain_on;
	u32 ip;
	u32 hw;
	u32 fw;
	unsigned int cycles;
	unsigned int staging_runs;
	unsigned int staged_images;
	int staging_error;
	int last_error;
};

static struct consys_native *owner;

static int native_mpu_read(u32 table[32][4])
{
	unsigned int r, f;

	for (r = 0; r < 32; r++) {
		for (f = 0; f < 4; f++) {
			struct arm_smccc_res res;

			arm_smccc_smc(0xc2000261UL, 0x100 + f * 0x100 + r * 4, 0, 0, 0, 0, 0, 0,
				      &res);
			if (res.a0 > U32_MAX || res.a0 >= 0xfffffff0UL)
				return -EOPNOTSUPP;
			table[r][f] = res.a0;
		}
	}
	return 0;
}

static int native_mpu_set(u64 start, u64 end, unsigned int group, u32 apc)
{
	struct arm_smccc_res res;

	if (group > 1 || (apc & 0xff000000U))
		return -EINVAL;
	arm_smccc_smc(0xc2000262UL, (start >> 16) | (26UL << 24),
		      (end >> 16) | ((unsigned long)group << 24), apc, 0, 0, 0, 0, &res);
	return res.a0 ? -EIO : 0;
}

static int native_dma_mpu_set(u64 start, u64 end, unsigned int group, u32 apc)
{
	struct arm_smccc_res res;

	if (group > 1 || (apc & 0xff000000U))
		return -EINVAL;
	arm_smccc_smc(0xc2000262UL, (start >> 16) | (27UL << 24),
		      (end >> 16) | ((unsigned long)group << 24), apc, 0, 0, 0, 0, &res);
	return res.a0 ? -EIO : 0;
}

static int native_remap_read(struct consys_native *d, u32 offset, u32 *value)
{
	int ret = regmap_read(d->infra, offset, value);

	if (!ret)
		d->memory.last_remap[offset == 0x388] = *value;
	return ret;
}

static int native_remap_update(struct consys_native *d, u32 offset, u32 mask, u32 value)
{
	return regmap_update_bits(d->infra, offset, mask, value);
}

/* The UART MD1 firmware requires these two fixed no-map pools to stay
 * protected even with CONSYS off. Only retain a complete policy that
 * this instance established and read back. Never adopt inherited slots.
 */
static int retained_verify(struct consys_native *d, u32 table[32][4])
{
	int ret = native_mpu_read(table);

	if (ret)
		return ret;
	return memcmp(table, d->policy, sizeof(d->policy)) ? -EIO : 0;
}

static int retained_check(struct consys_native *d)
{
	u32 table[32][4];

	return d->retained ? retained_verify(d, table) : 0;
}

#include "consys_memory.h"
#include "consys_dma.h"

static int quarantine(struct consys_native *d, int error)
{
	d->quarantined = true;
	if (!d->pinned && !d->retained) {
		__module_get(THIS_MODULE);
		d->pinned = true;
	}
	dev_err(d->dev, "CONSYS restoration unverified (%d); recovery required\n", error);
	return error;
}

/* Must be called with owner_lock held, including during failed acquisition. */
static int quiesce_resources(struct consys_native *d)
{
	int ret;

	ret = reset_control_assert(held_reset);
	if (ret)
		return quarantine(d, ret);
	if (d->domain_on) {
		ret = pm_runtime_put_sync_suspend(d->dev);
		if (ret < 0) {
			pm_runtime_get_noresume(d->dev);
			return quarantine(d, ret);
		}
		d->domain_on = false;
	}
	return 0;
}

static int release_resources(struct consys_native *d)
{
	int ret = quiesce_resources(d);

	if (ret)
		return ret;
	/* Never remove memory access while CONN could still be a bus master. */
	ret = memory_release(d);
	if (ret)
		return quarantine(d, ret);
	if (d->pins_dirty) {
		ret = pinctrl_select_state(d->pinctrl, d->sleep_pins);
		if (ret)
			return quarantine(d, ret);
		d->pins_dirty = false;
	}
	if (d->clock_on) {
		clk_disable_unprepare(d->clock);
		d->clock_on = false;
	}
	if (d->rails_on) {
		ret = regulator_bulk_disable(ARRAY_SIZE(d->rails), d->rails);
		if (ret)
			return quarantine(d, ret);
		d->rails_on = false;
	}
	d->active = false;
	/*
	 * On the first verified staged DMA acquisition the session reference
	 * becomes the retained policy's reference. Firmware can refuse to
	 * clear the slots while MD1 is live, and a new instance cannot prove
	 * ownership of inherited slots. Keep the verifier until reboot.
	 */
	if (d->pinned) {
		d->pinned = false;
		if (!d->retained)
			module_put(THIS_MODULE);
	}
	return 0;
}

static int acquire_resources(struct consys_native *d)
{
	int ret, cleanup;

	if (sleep_preparing)
		return -EBUSY;
	if (d->quarantined)
		return -EUCLEAN;
	if (d->active)
		return -EALREADY;
	if (d->staged && !d->retained) {
		bool bound;

		/* Child devices can look up the owner before probe completes.
		 * Never retain a policy for an incomplete binding. The driver
		 * core can already hold the device lock while taking owner_lock.
		 */
		if (!device_trylock(d->dev))
			return -EBUSY;
		bound = device_is_bound(d->dev);
		device_unlock(d->dev);
		if (!bound)
			return -ENODEV;
	}
	if (!d->retained && !try_module_get(THIS_MODULE))
		return -ENODEV;
	d->pinned = true;
	ret = regulator_bulk_enable(ARRAY_SIZE(d->rails), d->rails);
	if (ret)
		return quarantine(d, ret);
	d->rails_on = true;
	ret = clk_prepare_enable(d->clock);
	if (ret)
		goto restore;
	d->clock_on = true;
	d->pins_dirty = true;
	ret = pinctrl_select_state(d->pinctrl, d->active_pins);
	if (ret)
		goto restore;
	ret = reset_control_assert(held_reset);
	if (ret)
		goto restore;
	ret = pm_runtime_resume_and_get(d->dev);
	if (ret < 0)
		goto restore;
	d->domain_on = true;
	ret = readl_poll_timeout(d->misc + 0x10, d->ip, d->ip == 0x10020501, 20000, 200000);
	if (ret)
		goto restore;
	d->hw = readl(d->mcu);
	d->fw = readl(d->mcu + 4);
	ret = memory_acquire(d);
	if (ret)
		goto restore;
	d->active = true;
	return 0;
restore:
	cleanup = release_resources(d);
	return cleanup ? cleanup : ret;
}

int rephone_consys_get(void)
{
	int ret;

	mutex_lock(&owner_lock);
	ret = owner ? acquire_resources(owner) : -EPROBE_DEFER;
	if (owner)
		owner->last_error = ret;
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_get);

int rephone_consys_put(void)
{
	int ret;

	mutex_lock(&owner_lock);
	ret = !owner ? -ENODEV :
	      owner->quarantined ? -EUCLEAN :
	      owner->rom_map || owner->wlan_dma_active || owner->dma.dirty ? -EBUSY :
	      owner->active ? release_resources(owner) : 0;
	if (owner)
		owner->last_error = ret;
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_put);

int rephone_consys_memory_info(phys_addr_t *base, u64 *size)
{
	int ret = 0;

	if (!base || !size)
		return -EINVAL;
	mutex_lock(&owner_lock);
	if (!owner)
		ret = -EPROBE_DEFER;
	else if (owner->quarantined)
		ret = -EUCLEAN;
	else {
		*base = owner->memory.base;
		*size = owner->memory.size;
	}
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_memory_info);

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);
	ssize_t size;

	mutex_lock(&owner_lock);
	size = sysfs_emit(buf,
			  "active=%u quarantined=%u cycles=%u error=%d ip=%08x hw=%08x fw=%08x mpu_dirty=%u remap0_dirty=%u remap1_dirty=%u\n",
			  d->active, d->quarantined, d->cycles, d->last_error, d->ip, d->hw, d->fw,
			  d->memory.mpu_dirty, d->memory.remap_dirty[0], d->memory.remap_dirty[1]);
	mutex_unlock(&owner_lock);
	return size;
}
static DEVICE_ATTR_RO(state);

static ssize_t remap_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);
	ssize_t size;

	mutex_lock(&owner_lock);
	size = sysfs_emit(buf,
			  "base=%llx size=%llx before0=%08x before1=%08x last0=%08x last1=%08x\n",
			  d->memory.base, d->memory.size, d->memory.saved_remap[0],
			  d->memory.saved_remap[1], d->memory.last_remap[0],
			  d->memory.last_remap[1]);
	mutex_unlock(&owner_lock);
	return size;
}
static DEVICE_ATTR_RO(remap);

static ssize_t emit_mpu_table(char *buf, const u32 table[][4], const bool *valid)
{
	unsigned int r;
	ssize_t size;

	guard(mutex)(&owner_lock);
	size = sysfs_emit(buf, "valid=%u\n", *valid);
	if (!*valid)
		return size;

	for (r = 0; r < 32; r++)
		size += sysfs_emit_at(buf, size, "%u %08x %08x %08x %08x\n",
				      r, table[r][0], table[r][1], table[r][2], table[r][3]);
	return size;
}

static ssize_t before_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);

	return emit_mpu_table(buf, d->memory.original, &d->memory.before_valid);
}
static DEVICE_ATTR_RO(before);

static ssize_t programmed_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);

	return emit_mpu_table(buf, d->memory.programmed, &d->memory.programmed_valid);
}
static DEVICE_ATTR_RO(programmed);

static ssize_t after_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);

	return emit_mpu_table(buf, d->memory.restored, &d->memory.restored_valid);
}
static DEVICE_ATTR_RO(after);

static ssize_t dma_before_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);

	return emit_mpu_table(buf, d->dma.before, &d->dma.before_valid);
}
static DEVICE_ATTR_RO(dma_before);

static ssize_t dma_programmed_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);

	return emit_mpu_table(buf, d->dma.programmed, &d->dma.programmed_valid);
}
static DEVICE_ATTR_RO(dma_programmed);

static ssize_t dma_after_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);

	return emit_mpu_table(buf, d->dma.after, &d->dma.after_valid);
}
static DEVICE_ATTR_RO(dma_after);

/* All files are validated before power/MPU acquisition. Stage-only keeps MCU
 * reset held; the separately triggered start test runs a bounded MCU handshake.
 * No BTIF/WLAN client or host DMA engine is started.
 */
#include "consys_mcu.h"

/* Caller serializes transport shutdown before this. No host DMA belongs to this
 * provider. A failed stop keeps the entire firmware/permission lease quarantined.
 */
static int finish_roms(struct consys_native *d, void __iomem *emi, u8 *check, bool start)
{
	size_t offset;
	int ret = 0, cleanup;

	if (start) {
		cleanup = native_mcu_stop(d);
		if (cleanup) {
			/* Keep live EMI mapped until recovery. */
			d->rom_map = emi;
			return cleanup;
		}
	}
	if (emi) {
		memset_io(emi, 0, d->memory.size);
		for (offset = 0; offset < d->memory.size; offset += SZ_1K) {
			memcpy_fromio(check, emi + offset, SZ_1K);
			if (memchr_inv(check, 0, SZ_1K))
				ret = -EIO;
		}
		iounmap(emi);
	}
	d->rom_map = NULL;
	cleanup = release_resources(d);
	return cleanup ?: ret;
}

static int stage_roms(struct consys_native *d, bool start, bool keep)
{
	const struct firmware *images[CONSYS_ROM_COUNT] = { NULL };
	void __iomem *emi = NULL;
	u8 *check;
	unsigned int i;
	size_t offset, size, chunk;
	int ret = 0, cleanup;

	d->staged_images = 0;
	check = kmalloc(SZ_1K, GFP_KERNEL);
	if (!check)
		return -ENOMEM;
	for (i = 0; i < CONSYS_ROM_COUNT; i++) {
		/* No userspace fallback: missing files must fail promptly before power-on. */
		ret = request_firmware_direct(&images[i], consys_roms[i].name, d->dev);
		if (ret)
			goto free;
		ret = consys_rom_validate(images[i]->data, images[i]->size, i, d->memory.size);
		if (ret)
			goto free;
	}
	ret = acquire_resources(d);
	if (ret)
		goto free;
	if (d->hw != 0x8a00 || d->fw != 0x8a00) {
		ret = -ENODEV;
		goto restore;
	}
	/* no-map reservation: use only this uncached I/O alias while leased. */
	emi = ioremap(d->memory.base, d->memory.size);
	if (!emi) {
		ret = -ENOMEM;
		goto restore;
	}
	memset_io(emi, 0, d->memory.size);
	for (i = 0; i < CONSYS_ROM_COUNT; i++) {
		size = images[i]->size - CONSYS_ROM_HEADER;
		memcpy_toio(emi + consys_roms[i].offset, images[i]->data + CONSYS_ROM_HEADER, size);
		/* Readback orders posted writes and checks every copied byte. */
		for (offset = 0; offset < size; offset += chunk) {
			chunk = min_t(size_t, SZ_1K, size - offset);
			memcpy_fromio(check, emi + consys_roms[i].offset + offset, chunk);
			if (memcmp(check, images[i]->data + CONSYS_ROM_HEADER + offset, chunk)) {
				ret = -EIO;
				goto restore;
			}
		}
		d->staged_images++;
	}
	if (start) {
		static const u32 buildtime_offsets[] = { 0x68320, 0x68300, 0x68310 };

		for (i = 0; i < CONSYS_ROM_COUNT; i++) {
			memcpy_toio(emi + buildtime_offsets[i], images[i]->data, 15);
			memcpy_fromio(check, emi + buildtime_offsets[i], 16);
			if (memcmp(check, images[i]->data, 15) || check[15]) {
				ret = -EIO;
				goto restore;
			}
		}
		ret = native_mcu_start(d);
		d->boot.start_error = ret;
		if (!ret && keep) {
			/* Only session_stop() can release the live firmware. */
			d->rom_map = emi;
			d->rom_check = check;
			check = NULL;
			goto free;
		}
	}
restore:
	cleanup = finish_roms(d, emi, check, start);
	if (cleanup)
		ret = cleanup;
free:
	for (i = 0; i < CONSYS_ROM_COUNT; i++)
		release_firmware(images[i]);
	kfree(check);
	return ret;
}

int rephone_consys_session_start(void)
{
	unsigned int runs;
	int ret;

	mutex_lock(&owner_lock);
	if (!owner) {
		ret = -EPROBE_DEFER;
		goto out;
	}
	if (owner->quarantined) {
		ret = -EUCLEAN;
		goto out;
	}
	if (owner->active) {
		ret = -EBUSY;
		goto out;
	}
	runs = owner->boot.runs + 1;
	memset(&owner->boot, 0, sizeof(owner->boot));
	owner->boot.runs = runs;
	ret = stage_roms(owner, true, true);
	owner->boot.error = ret;
	owner->last_error = ret;
out:
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_session_start);

int rephone_consys_session_stop(void)
{
	int ret;

	mutex_lock(&owner_lock);
	if (!owner) {
		ret = -ENODEV;
		goto out;
	}
	if (owner->quarantined) {
		ret = -EUCLEAN;
		goto out;
	}
	if (!owner->rom_map || !owner->rom_check) {
		ret = -ENOTCONN;
		goto out;
	}
	if (owner->wlan_dma_active || owner->dma.dirty) {
		ret = -EBUSY;
		goto out;
	}
	ret = finish_roms(owner, owner->rom_map, owner->rom_check, true);
	if (!owner->quarantined) {
		kfree(owner->rom_check);
		owner->rom_check = NULL;
	}
	owner->boot.error = ret;
	owner->last_error = ret;
out:
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_session_stop);

int rephone_consys_session_state(void)
{
	int ret;

	mutex_lock(&owner_lock);
	ret = !owner ? -EPROBE_DEFER :
	      owner->quarantined ? -EUCLEAN :
	      owner->rom_map ? 1 :
	      owner->active ? -EBUSY : 0;
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_session_state);

int rephone_consys_identity(u32 *ip, u32 *hw, u32 *fw)
{
	int ret = 0;

	if (!ip || !hw || !fw)
		return -EINVAL;
	mutex_lock(&owner_lock);
	if (!owner || !owner->active || !owner->rom_map || owner->quarantined)
		ret = -ENOTCONN;
	else {
		*ip = owner->ip;
		*hw = owner->hw;
		*fw = owner->fw;
	}
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_identity);

/*
 * MT6768 BTCVSD packet registers and bank 2 share the CONSYS aperture.
 * Adapted from sound/soc/mediatek/common/mtk-btcvsd.c
 * Copyright (c) 2019 MediaTek Inc., KaiChieh Chuang.
 * Only packet type 1 (three contiguous 60-byte frames) is supported.
 * Called from a threaded IRQ with WMT BT held. Return RX validity bits.
 */
int rephone_consys_msbc(const u8 tx[180], u8 rx[180])
{
	void __iomem *pkv, *bank;
	u32 ctl, r, w;
	int i;

	guard(mutex)(&owner_lock);
	if (!owner || !owner->active || !owner->rom_map || owner->quarantined ||
	    !owner->shared_mmio || sleep_preparing)
		return -ENOTCONN;
	pkv = owner->shared_mmio + 0x50000;
	bank = owner->shared_mmio + 0x80000;
	ctl = readl(pkv + 0x148);
	if (ctl == 0xdeadfeed || !(ctl & BIT(31)))
		return -EAGAIN;
	r = readl(pkv + 0x140);
	w = readl(pkv + 0x144);
	/* Reject sleeping firmware, other SRAM banks and overlapping slots. */
	if (((ctl >> 18) & 7) != 1 || (r | w) & 3 || r < 0x40d000 || r > 0x40ff4c || w < r + 180 ||
	    w > 0x40ff4c) {
		pr_warn_ratelimited("btcvsd: unexpected layout %08x %08x %08x\n", ctl, r, w);
		return -EPROTO;
	}
	for (i = 0; i < 180; i += 4) {
		put_unaligned_le32(readl_relaxed(bank + (r & 0xffff) + i), rx + i);
		writel_relaxed(get_unaligned_le32(tx + i), bank + (w & 0xffff) + i);
	}
	writel(ctl & ~(BIT(31) | GENMASK(24, 21)), pkv + 0x148);
	return ctl & 7;
}
EXPORT_SYMBOL_GPL(rephone_consys_msbc);

int rephone_consys_mmio_get(struct device *consumer, void __iomem **base, size_t *size)
{
	struct device_node *node;
	int ret = 0;

	if (!consumer || !base || !size)
		return -EINVAL;
	node = of_parse_phandle(consumer->of_node, "mediatek,consys", 0);
	if (!node)
		return -EINVAL;
	mutex_lock(&owner_lock);
	if (!owner || owner->dev->of_node != node)
		ret = -EPROBE_DEFER;
	else if (owner->quarantined)
		ret = -EUCLEAN;
	else if (!owner->shared_mmio)
		ret = -EOPNOTSUPP;
	else if (owner->mmio_consumer)
		ret = -EBUSY;
	else if (!try_module_get(THIS_MODULE))
		ret = -ENODEV;
	else {
		owner->mmio_link = device_link_add(consumer, owner->dev, DL_FLAG_STATELESS);
		if (!owner->mmio_link) {
			module_put(THIS_MODULE);
			ret = -ENOMEM;
		} else {
			owner->mmio_consumer = consumer;
			*base = owner->shared_mmio;
			*size = SZ_1M;
		}
	}
	mutex_unlock(&owner_lock);
	of_node_put(node);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_mmio_get);

int rephone_consys_mmio_put(struct device *consumer)
{
	int ret = 0;

	mutex_lock(&owner_lock);
	if (!owner || !consumer || owner->mmio_consumer != consumer)
		ret = -EINVAL;
	else if (owner->wlan_dma_active || owner->dma.dirty || owner->quarantined)
		ret = -EBUSY;
	else {
		device_link_del(owner->mmio_link);
		owner->mmio_link = NULL;
		owner->mmio_consumer = NULL;
		module_put(THIS_MODULE);
	}
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_mmio_put);

/* All client helpers are serialized by owner_lock; the MMIO borrower pins
 * the provider and its device link. No pointer into firmware memory escapes.
 */
static int dma_client_ready(struct device *consumer, bool running)
{
	if (!owner || !consumer || owner->mmio_consumer != consumer)
		return -ENODEV;
	if (owner->quarantined)
		return -EUCLEAN;
	if (!owner->shared_mmio || !owner->dma.size)
		return -EOPNOTSUPP;
	if (running && (!owner->active || !owner->rom_map))
		return -ENOTCONN;
	return 0;
}

int rephone_consys_wlan_dma_info(struct device *consumer, phys_addr_t *base, u64 *size)
{
	int ret;

	if (!base || !size)
		return -EINVAL;
	mutex_lock(&owner_lock);
	ret = dma_client_ready(consumer, false);
	if (!ret) {
		*base = owner->dma.base;
		*size = owner->dma.size;
	}
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_wlan_dma_info);

int rephone_consys_wlan_dma_get(struct device *consumer)
{
	int ret, cleanup;

	mutex_lock(&owner_lock);
	ret = dma_client_ready(consumer, true);
	if (ret)
		goto out;
	if (owner->wlan_dma_active || owner->dma.dirty) {
		ret = -EBUSY;
		goto out;
	}
	ret = dma_permission_acquire(owner);
	if (ret) {
		cleanup = dma_permission_restore(owner);
		if (cleanup)
			ret = quarantine(owner, cleanup);
	} else {
		owner->wlan_dma_active = true;
		owner->dma.armed = false;
	}
	owner->dma.error = ret;
out:
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_wlan_dma_get);

int rephone_consys_wlan_dma_arm(struct device *consumer)
{
	int ret;

	mutex_lock(&owner_lock);
	ret = dma_client_ready(consumer, true);
	if (!ret) {
		if (!owner->wlan_dma_active || !owner->dma.dirty)
			ret = -ENOTCONN;
		else
			owner->dma.armed = true;
	}
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_wlan_dma_arm);

int rephone_consys_wlan_dma_quiesce(struct device *consumer)
{
	u32 value;
	int ret;

	mutex_lock(&owner_lock);
	ret = dma_client_ready(consumer, true);
	if (ret)
		goto out;
	if (!owner->wlan_dma_active || !owner->dma.dirty) {
		ret = -ENOTCONN;
		goto out;
	}
	if (!owner->dma.armed)
		goto out;
	/*
	 * WPDMA_GLO_CFG bits 0 through 3 indicate DMA enable and busy.
	 * Poll immediately after disabling DMA, while the bank is accessible.
	 * Firmware shutdown and sleep protection can close the bus.
	 */
	ret = readl_poll_timeout(owner->shared_mmio + 0x4208, value, !(value & 0xf), 10, 100000);
	if (ret)
		ret = quarantine(owner, ret);
	else
		owner->dma.armed = false;
	owner->dma.error = ret;
out:
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_wlan_dma_quiesce);

int rephone_consys_wlan_dma_put(struct device *consumer)
{
	int ret;

	mutex_lock(&owner_lock);
	ret = dma_client_ready(consumer, true);
	if (ret)
		goto out;
	if (!owner->wlan_dma_active || !owner->dma.dirty) {
		ret = -ENOTCONN;
		goto out;
	}
	if (owner->dma.armed) {
		ret = quarantine(owner, -EBUSY);
		goto out;
	}
	owner->wlan_dma_active = false;
	ret = dma_permission_restore(owner);
	if (ret) {
		owner->wlan_dma_active = true;
		ret = quarantine(owner, ret);
	}
	owner->dma.error = ret;
out:
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_wlan_dma_put);

int rephone_consys_memory_read(u32 offset, void *data, size_t size)
{
	int ret = 0;

	mutex_lock(&owner_lock);
	if (!owner || !owner->active || !owner->rom_map || owner->quarantined)
		ret = -ENOTCONN;
	else if (!data || offset > owner->memory.size || size > owner->memory.size - offset)
		ret = -EINVAL;
	else if (size == sizeof(u32) && IS_ALIGNED(offset, sizeof(u32))) {
		u32 value = readl(owner->rom_map + offset);

		memcpy(data, &value, sizeof(value));
	} else
		memcpy_fromio(data, owner->rom_map + offset, size);
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_memory_read);

int rephone_consys_memory_write(u32 offset, const void *data, size_t size)
{
	int ret = 0;

	mutex_lock(&owner_lock);
	if (!owner || !owner->active || !owner->rom_map || owner->quarantined)
		ret = -ENOTCONN;
	else if (!data || offset > owner->memory.size || size > owner->memory.size - offset)
		ret = -EINVAL;
	else if (size == sizeof(u32) && IS_ALIGNED(offset, sizeof(u32))) {
		u32 value;

		memcpy(&value, data, sizeof(value));
		writel(value, owner->rom_map + offset);
	} else {
		memcpy_toio(owner->rom_map + offset, data, size);
		wmb();
	}
	mutex_unlock(&owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rephone_consys_memory_write);

static ssize_t startup_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);
	ssize_t size;

	mutex_lock(&owner_lock);
	size = sysfs_emit(buf,
			  "runs=%u released=%u stopped=%u ready_before=%08x ready_after=%08x dirty=%08x start_error=%d error=%d\n",
			  d->boot.runs, d->boot.released, d->boot.stopped, d->boot.ready_before,
			  d->boot.ready_after, d->boot.dirty, d->boot.start_error, d->boot.error);
	mutex_unlock(&owner_lock);
	return size;
}
static DEVICE_ATTR_RO(startup);

static ssize_t prelude_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);
	unsigned int i;
	ssize_t size = 0;

	mutex_lock(&owner_lock);
	for (i = 0; i < CONSYS_BOOT_REGS; i++)
		size += sysfs_emit_at(buf, size, "%u %08x %08x %08x %08x %08x\n", i,
				      boot_regs[i].mask, boot_regs[i].read_mask, d->boot.before[i],
				      d->boot.programmed[i], d->boot.after[i]);
	mutex_unlock(&owner_lock);
	return size;
}
static DEVICE_ATTR_RO(prelude);

static ssize_t start_store(struct device *dev, struct device_attribute *attr, const char *buf,
			   size_t count)
{
	struct consys_native *d = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "start"))
		return -EINVAL;
	if (!mutex_trylock(&owner_lock))
		return -EBUSY;
	if (d->active || d->quarantined || d->boot.runs) {
		mutex_unlock(&owner_lock);
		return -EBUSY;
	}
	memset(&d->boot, 0, sizeof(d->boot));
	d->boot.runs = 1; /* one shot; no retry after a failed or successful MCU boot */
	ret = stage_roms(d, true, false);
	d->boot.error = ret;
	d->last_error = ret;
	mutex_unlock(&owner_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(start);

static ssize_t staging_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);
	ssize_t size;

	mutex_lock(&owner_lock);
	size = sysfs_emit(buf, "runs=%u images=%u error=%d\n", d->staging_runs, d->staged_images,
			  d->staging_error);
	mutex_unlock(&owner_lock);
	return size;
}
static DEVICE_ATTR_RO(staging);

static ssize_t stage_store(struct device *dev, struct device_attribute *attr, const char *buf,
			   size_t count)
{
	struct consys_native *d = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "stage"))
		return -EINVAL;
	if (!mutex_trylock(&owner_lock))
		return -EBUSY;
	if (d->active || d->quarantined) {
		mutex_unlock(&owner_lock);
		return -EBUSY;
	}
	d->staging_runs++;
	ret = stage_roms(d, false, false);
	d->staging_error = ret;
	d->last_error = ret;
	mutex_unlock(&owner_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(stage);

static ssize_t cycle_store(struct device *dev, struct device_attribute *attr, const char *buf,
			   size_t count)
{
	struct consys_native *d = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "cycle"))
		return -EINVAL;
	if (!mutex_trylock(&owner_lock))
		return -EBUSY;
	if (d->quarantined || d->active) {
		mutex_unlock(&owner_lock);
		return -EBUSY;
	}
	d->cycles++;
	ret = acquire_resources(d);
	if (!ret)
		ret = release_resources(d);
	d->last_error = ret;
	mutex_unlock(&owner_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(cycle);

static ssize_t dma_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct consys_native *d = dev_get_drvdata(dev);
	ssize_t size;

	mutex_lock(&owner_lock);
	size = sysfs_emit(buf,
			  "base=%llx size=%llx tests=%u dirty=%u active=%u error=%d before=%u programmed=%u after=%u armed=%u\n",
			  d->dma.base, d->dma.size, d->dma.tests, d->dma.dirty, d->wlan_dma_active,
			  d->dma.error, d->dma.before_valid, d->dma.programmed_valid,
			  d->dma.after_valid, d->dma.armed);
	mutex_unlock(&owner_lock);
	return size;
}
static DEVICE_ATTR_RO(dma_state);

static ssize_t dma_cycle_store(struct device *dev, struct device_attribute *attr, const char *buf,
			       size_t count)
{
	struct consys_native *d = dev_get_drvdata(dev);
	int ret, cleanup;

	if (!sysfs_streq(buf, "test"))
		return -EINVAL;
	if (!mutex_trylock(&owner_lock))
		return -EBUSY;
	if (d->active || d->quarantined || d->dma.tests || !d->dma.size) {
		ret = -EBUSY;
		goto out;
	}
	d->dma.tests++;
	ret = acquire_resources(d); /* MCU reset remains held throughout. */
	if (!ret)
		ret = dma_permission_acquire(d);
	cleanup = dma_permission_restore(d);
	if (cleanup) {
		ret = quarantine(d, cleanup);
	} else if (!d->quarantined && d->active) {
		cleanup = release_resources(d);
		if (cleanup)
			ret = cleanup;
	}
	d->dma.error = ret;
	d->last_error = ret;
out:
	mutex_unlock(&owner_lock);
	return ret ?: count;
}
static DEVICE_ATTR_WO(dma_cycle);

static struct attribute *native_attrs[] = {
	&dev_attr_dma_before.attr,
	&dev_attr_dma_programmed.attr,
	&dev_attr_dma_after.attr,
	&dev_attr_dma_state.attr,
	&dev_attr_dma_cycle.attr,
	&dev_attr_start.attr,
	&dev_attr_startup.attr,
	&dev_attr_prelude.attr,
	&dev_attr_stage.attr,
	&dev_attr_staging.attr,
	&dev_attr_state.attr,
	&dev_attr_cycle.attr,
	&dev_attr_remap.attr,
	&dev_attr_before.attr,
	&dev_attr_programmed.attr,
	&dev_attr_after.attr,
	NULL,
};
ATTRIBUTE_GROUPS(native);

/* Children borrow the parent's register aperture; never create overlapping
 * independent MMIO owners. Publish the provider before any child can probe.
 */
static int populate_wlan(struct consys_native *d)
{
	int ret;

	if (d->quarantined)
		return 0;
	ret = of_platform_populate(d->dev->of_node, NULL, NULL, d->dev);
	if (ret)
		of_platform_depopulate(d->dev);
	return ret;
}

static int native_probe(struct platform_device *pdev)
{
	struct consys_native *d;
	struct device_node *node;
	struct reserved_mem *mem;
	int ret;

	d = devm_kzalloc(&pdev->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = &pdev->dev;
	if (d->dev->of_node != held_node || !held_reset)
		return -ENODEV;
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "conn")) {
		struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "conn");

		if (res->start != 0x18000000 || resource_size(res) != SZ_1M)
			return -EINVAL;
		d->shared_mmio = devm_ioremap_resource(d->dev, res);
		if (IS_ERR(d->shared_mmio))
			return PTR_ERR(d->shared_mmio);
		d->mcu = d->shared_mmio + 0x2000;
		d->misc = d->shared_mmio + 0xb1000;
		d->misc_on = d->shared_mmio + 0xc1000;
		d->afe = d->shared_mmio + 0xb3000;
	} else {
		d->mcu = devm_platform_ioremap_resource_byname(pdev, "mcu");
		if (IS_ERR(d->mcu))
			return PTR_ERR(d->mcu);
		d->misc = devm_platform_ioremap_resource_byname(pdev, "misc-off");
		if (IS_ERR(d->misc))
			return PTR_ERR(d->misc);
		d->misc_on = devm_platform_ioremap_resource_byname(pdev, "misc-on");
		if (IS_ERR(d->misc_on))
			return PTR_ERR(d->misc_on);
		d->afe = devm_platform_ioremap_resource_byname(pdev, "afe");
		if (IS_ERR(d->afe))
			return PTR_ERR(d->afe);
	}
	d->infra = syscon_regmap_lookup_by_phandle(d->dev->of_node, "mediatek,infracfg");
	if (IS_ERR(d->infra))
		return PTR_ERR(d->infra);
	d->clock = devm_clk_get(d->dev, "reference");
	if (IS_ERR(d->clock))
		return PTR_ERR(d->clock);
	if (clk_get_rate(d->clock) != 26000000)
		return -EINVAL;
	d->rails[0].supply = "vcn18";
	d->rails[1].supply = "vcn28";
	d->rails[2].supply = "vcn33";
	ret = devm_regulator_bulk_get(d->dev, ARRAY_SIZE(d->rails), d->rails);
	if (ret)
		return ret;
	ret = regulator_set_voltage(d->rails[2].consumer, 3300000, 3300000);
	if (ret)
		return ret;
	d->pinctrl = devm_pinctrl_get(d->dev);
	if (IS_ERR(d->pinctrl))
		return PTR_ERR(d->pinctrl);
	d->active_pins = pinctrl_lookup_state(d->pinctrl, "active");
	if (IS_ERR(d->active_pins))
		return PTR_ERR(d->active_pins);
	d->sleep_pins = pinctrl_lookup_state(d->pinctrl, "sleep");
	if (IS_ERR(d->sleep_pins))
		return PTR_ERR(d->sleep_pins);
	ret = pinctrl_select_state(d->pinctrl, d->sleep_pins);
	if (ret)
		return ret;
	node = of_parse_phandle(d->dev->of_node, "memory-region", 0);
	if (!node)
		return -EINVAL;
	mem = of_reserved_mem_lookup(node);
	if (!mem || !of_property_read_bool(node, "no-map")) {
		of_node_put(node);
		return -EINVAL;
	}
	d->memory.base = mem->base;
	d->memory.size = mem->size;
	of_node_put(node);
	if (mem->size != SZ_4M || !IS_ALIGNED(mem->base, SZ_16M) || mem->base < 0x40000000 ||
	    mem->base > 0xc0000000ULL - mem->size)
		return -EINVAL;
	node = of_parse_phandle(d->dev->of_node, "memory-region", 1);
	if (node) {
		mem = of_reserved_mem_lookup(node);
		if (!mem || !of_property_read_bool(node, "no-map") ||
		    !of_device_is_compatible(node, "shared-dma-pool") || mem->size != SZ_4M ||
		    !IS_ALIGNED(mem->base, SZ_64K) || mem->base < 0x40000000 ||
		    mem->base > 0xc0000000ULL - mem->size ||
		    (mem->base < d->memory.base + d->memory.size &&
		     mem->base + mem->size > d->memory.base)) {
			of_node_put(node);
			return -EINVAL;
		}
		d->dma.base = mem->base;
		d->dma.size = mem->size;
		of_node_put(node);
	}
	node = of_find_node_by_path("/chosen");
	d->staged = node && d->memory.base == 0xbf000000 && d->dma.base == 0xbf800000 &&
		    of_property_count_u32_elems(node, "rephone,md1-staged-v1") == 14;
	of_node_put(node);
	platform_set_drvdata(pdev, d);
	ret = devm_pm_runtime_set_active_enabled(d->dev);
	if (ret)
		return ret;
	pm_runtime_get_noresume(d->dev);
	ret = pm_runtime_put_sync_suspend(d->dev);
	if (ret < 0) {
		pm_runtime_get_noresume(d->dev);
		d->domain_on = true;
		d->last_error = quarantine(d, ret);
	}
	/* A failed initial idle remains bound/quarantined for recovery inspection. */
	mutex_lock(&owner_lock);
	owner = d;
	mutex_unlock(&owner_lock);
	ret = populate_wlan(d);
	if (ret) {
		mutex_lock(&owner_lock);
		owner = NULL;
		mutex_unlock(&owner_lock);
		return ret;
	}

	return 0;
}

static void native_remove(struct platform_device *pdev)
{
	of_platform_depopulate(&pdev->dev);
	mutex_lock(&owner_lock);
	owner = NULL;
	mutex_unlock(&owner_lock);
}

/* No live-firmware retention/resume protocol has been validated yet. Refuse
 * system sleep with any live/uncertain lease instead of silently suspending a
 * DMA-capable owner. For an idle owner, block new acquisitions until complete.
 * This guards all system-sleep variants, not ordinary display blanking.
 */
static int native_prepare(struct device *dev)
{
	struct consys_native *d = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&owner_lock);
	if (d->active || d->quarantined || d->pinned || d->rom_map || d->wlan_dma_active ||
	    d->dma.dirty || d->dma.armed || d->memory.mpu_dirty || d->memory.remap_dirty[0] ||
	    d->memory.remap_dirty[1] || d->rails_on || d->clock_on || d->pins_dirty ||
	    d->domain_on) {
		dev_err(dev,
			"System sleep requires verified radio shutdown; live retention is unsupported\n");
		ret = -EBUSY;
	} else {
		ret = retained_check(d);
		if (ret)
			quarantine(d, ret);
		else
			sleep_preparing = true;
	}
	mutex_unlock(&owner_lock);
	return ret;
}

static void native_complete(struct device *dev)
{
	struct consys_native *d = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&owner_lock);
	ret = retained_check(d);
	if (ret)
		quarantine(d, ret);
	sleep_preparing = false;
	mutex_unlock(&owner_lock);
}

static const struct dev_pm_ops native_pm_ops = {
	.prepare = native_prepare,
	.complete = native_complete,
};

static const struct of_device_id native_of_match[] = {
	{ .compatible = "mediatek,mt6768-consys" },
	{ }
};
MODULE_DEVICE_TABLE(of, native_of_match);

static struct platform_driver native_driver = {
	.probe = native_probe,
	.remove = native_remove,
	.driver = {
		.name = "rephone-consys-native",
		.pm = &native_pm_ops,
		.of_match_table = native_of_match,
		.dev_groups = native_groups,
		.suppress_bind_attrs = true,
	},
};

static int __init native_init(void)
{
	struct platform_device *pdev;
	struct device_node *other;
	int ret;

	held_node = of_find_compatible_node(NULL, NULL, "mediatek,mt6768-consys");
	if (!held_node)
		return -ENODEV;
	other = of_find_compatible_node(of_node_get(held_node), NULL, "mediatek,mt6768-consys");
	if (other) {
		of_node_put(other);
		ret = -EINVAL;
		goto put_node;
	}
	pdev = of_find_device_by_node(held_node);
	if (!pdev) {
		ret = -ENODEV;
		goto put_node;
	}
	held_reset = reset_control_get_exclusive(&pdev->dev, "mcu");
	put_device(&pdev->dev);
	if (IS_ERR(held_reset)) {
		ret = PTR_ERR(held_reset);
		held_reset = NULL;
		goto put_node;
	}
	ret = reset_control_assert(held_reset);
	if (ret)
		goto put_reset;
	ret = platform_driver_register(&native_driver);
	if (!ret)
		return 0;
put_reset:
	reset_control_put(held_reset);
	held_reset = NULL;
put_node:
	of_node_put(held_node);
	held_node = NULL;
	return ret;
}

static void __exit native_exit(void)
{
	platform_driver_unregister(&native_driver);
	/* Leave MCU reset asserted with CONN off; never start it during teardown. */
	reset_control_put(held_reset);
	held_reset = NULL;
	of_node_put(held_node);
	held_node = NULL;
}

module_init(native_init);
module_exit(native_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MT6768 CONSYS owner with staged MD1 protections retained until reboot");
