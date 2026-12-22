// SPDX-License-Identifier: GPL-2.0-only
/* Temporary, explicitly opted-in workaround for LK's unannotated reservation. */
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/libfdt.h>
#include <linux/of.h>
#include <linux/types.h>

#include "of_private.h"
#include "rephone-bootfb.h"

static bool __init rephone_unique_handle(const void *fdt, u32 handle)
{
	int node, matches = 0;

	if (!handle || handle == (u32)~0)
		return false;
	for (node = fdt_next_node(fdt, -1, NULL); node >= 0;
	     node = fdt_next_node(fdt, node, NULL))
		if (fdt_get_phandle(fdt, node) == handle)
			matches++;
	return node == -FDT_ERR_NOTFOUND && matches == 1;
}

static bool __init rephone_fb_cells(const void *fdt, int node)
{
	const fdt32_t *prop;
	int len;

	/* libfdt defaults to two address cells even when the property is absent. */
	prop = fdt_getprop(fdt, node, "#address-cells", &len);
	if (!prop || len != sizeof(*prop) || fdt32_to_cpu(*prop) != 2)
		return false;

	prop = fdt_getprop(fdt, node, "#size-cells", &len);
	return prop && len == sizeof(*prop) && fdt32_to_cpu(*prop) == 2;
}

static int __init rephone_fb_range(const void *fdt, int node, u32 *base, u32 *size)
{
	const fdt32_t *reg;
	int len;

	reg = fdt_getprop(fdt, node, "reg", &len);
	if (!reg || len != 16 || fdt32_to_cpu(reg[0]) || fdt32_to_cpu(reg[2]))
		return -EINVAL;
	*base = fdt32_to_cpu(reg[1]);
	*size = fdt32_to_cpu(reg[3]);
	if (!*size || *size - 1 > (u32)~0 - *base)
		return -EINVAL;
	return 0;
}

/* Caller owns a disposable writable copy. Never publish a failed partial edit. */
int __init of_rephone_annotate_bootfb(void *fdt)
{
	static const char * const paths[] = {
		"/soc/ovl@1400b000", "/soc/ovl@1400c000", "/soc/rdma@1400d000",
	};
	static const char * const compatibles[] = {
		"mediatek,mt6768-disp-ovl", "mediatek,mt6768-disp-ovl-2l",
		"mediatek,mt6768-disp-rdma",
	};
	static const u32 addresses[] = { 0x1400b000, 0x1400c000, 0x1400d000 };
	fdt32_t maps[15], handle_cell;
	const fdt32_t *prop;
	const void *flag;
	u32 base, size, fb_base, fb_size, handle, provider = 0;
	char reserved_path[256];
	int chosen, reserved, fb, node, found = -1, len, ret, i;

	if (fdt_check_header(fdt))
		return -EINVAL;
	if (fdt_node_check_compatible(fdt, 0, "gigaset,rephone"))
		return 0;
	chosen = fdt_path_offset(fdt, "/chosen");
	if (chosen < 0)
		return 0;
	flag = fdt_getprop(fdt, chosen, "gigaset,annotate-bootloader-framebuffer", &len);
	if (!flag)
		return 0;
	if (len)
		return -EINVAL;
	/* Match the cell counts required by the early reservation scan. */
	reserved = fdt_path_offset(fdt, "/reserved-memory");
	if (reserved < 0 || !rephone_fb_cells(fdt, 0) || !rephone_fb_cells(fdt, reserved))
		return -EINVAL;
	prop = fdt_getprop(fdt, reserved, "ranges", &len);
	if (!prop || len)
		return -EINVAL;
	fdt_for_each_subnode(node, fdt, reserved) {
		if (fdt_node_check_compatible(fdt, node, "mediatek,framebuffer"))
			continue;
		if (found >= 0)
			return -EINVAL;
		found = node;
	}
	if (found < 0 || !of_fdt_device_is_available(fdt, found) ||
	    rephone_fb_range(fdt, found, &base, &size) ||
	    ((base | size) & 0xfff) || !fdt_getprop(fdt, found, "no-map", &len) || len ||
	    fdt_getprop(fdt, found, "iommu-addresses", NULL) ||
	    fdt_getprop(fdt, found, "reusable", NULL))
		return -EINVAL;
	if (fdt_get_path(fdt, found, reserved_path, sizeof(reserved_path)))
		return -EINVAL;
	fb = fdt_node_offset_by_compatible(fdt, -1, "simple-framebuffer");
	if (fb < 0 || fdt_parent_offset(fdt, fb) != chosen ||
	    fdt_node_offset_by_compatible(fdt, fb, "simple-framebuffer") >= 0 ||
	    fdt_address_cells(fdt, chosen) != 2 || fdt_size_cells(fdt, chosen) != 2 ||
	    rephone_fb_range(fdt, fb, &fb_base, &fb_size) || fb_base != base || fb_size > size)
		return -EINVAL;
	prop = fdt_getprop(fdt, chosen, "ranges", &len);
	if (!prop || len)
		return -EINVAL;
	for (i = 0; i < 3; i++) {
		u32 address, length, client_handle;
		int parent;

		node = fdt_path_offset(fdt, paths[i]);
		if (node < 0 || fdt_node_check_compatible(fdt, node, compatibles[i]) ||
		    rephone_fb_range(fdt, node, &address, &length) ||
		    address != addresses[i] || length != 0x1000 ||
		    fdt_getprop(fdt, node, "memory-region", NULL))
			return -EINVAL;
		parent = fdt_parent_offset(fdt, node);
		if (fdt_address_cells(fdt, parent) != 2 || fdt_size_cells(fdt, parent) != 2)
			return -EINVAL;
		prop = fdt_getprop(fdt, parent, "ranges", &len);
		if (!prop || len)
			return -EINVAL;
		prop = fdt_getprop(fdt, parent, "dma-ranges", &len);
		if (prop && len)
			return -EINVAL;
		prop = fdt_getprop(fdt, node, "iommus", &len);
		if (!prop || len != 8 || fdt32_to_cpu(prop[1]) != i)
			return -EINVAL;
		if (!i)
			provider = fdt32_to_cpu(prop[0]);
		if (!provider || fdt32_to_cpu(prop[0]) != provider)
			return -EINVAL;
		client_handle = fdt_get_phandle(fdt, node);
		if (!rephone_unique_handle(fdt, client_handle))
			return -EINVAL;
		maps[i * 5] = cpu_to_fdt32(client_handle);
		maps[i * 5 + 1] = 0;
		maps[i * 5 + 2] = cpu_to_fdt32(base);
		maps[i * 5 + 3] = 0;
		maps[i * 5 + 4] = cpu_to_fdt32(size);
	}
	node = fdt_node_offset_by_phandle(fdt, provider);
	if (node < 0 || !rephone_unique_handle(fdt, provider) ||
	    fdt_node_check_compatible(fdt, node, "mediatek,mt6768-m4u"))
		return -EINVAL;
	handle = fdt_get_phandle(fdt, found);
	if (handle && !rephone_unique_handle(fdt, handle))
		return -EINVAL;
	if (!handle) {
		ret = fdt_generate_phandle(fdt, &handle);
		if (ret)
			return ret;
		ret = fdt_setprop_u32(fdt, found, "phandle", handle);
		if (ret)
			return ret;
	}
	/* Every setprop can move structure offsets: resolve paths again each time. */
	node = fdt_path_offset(fdt, reserved_path);
	ret = fdt_setprop(fdt, node, "iommu-addresses", maps, sizeof(maps));
	if (ret)
		return ret;
	handle_cell = cpu_to_fdt32(handle);
	for (i = 0; i < 3; i++) {
		node = fdt_path_offset(fdt, paths[i]);
		ret = fdt_setprop(fdt, node, "memory-region", &handle_cell, sizeof(handle_cell));
		if (ret)
			return ret;
	}
	return 1;
}
