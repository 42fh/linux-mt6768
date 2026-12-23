/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * RPC envelope and GET_EINT_ATTR behavior adapted from MediaTek port_rpc.c.
 * Copyright (C) MediaTek Inc. Fixed archived UART handset hardware description;
 * no pin configuration, live SIM query, NVRAM write or subscriber logging.
 */
#include "sim_eint.h"
static u32 md1_u32(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) |
	       ((u32)p[3] << 24);
}

static void md1_put32(u8 *p, u32 value)
{
	u32 i;

	for (i = 0; i < 4; i++)
		p[i] = value >> (8 * i);
}

static int md1_rpc_eint_reply(const u8 *request, u32 bytes, u8 response[40],
			      u32 *socket, u32 *kind)
{
	const u8 *arg[3];
	u32 sizes[3], pos = 24, i, type, sim, result = 0;
	static const char * const names[] = {
		"MD1_SIM1_HOT_PLUG_EINT",
		"MD1_SIM2_HOT_PLUG_EINT",
	};

	if (bytes < 24 || bytes > 2072 || md1_u32(request + 8) % 65536 != 32 ||
	    md1_u32(request + 4) != bytes || md1_u32(request + 12) > 1)
		return -EINVAL;
	if (md1_u32(request + 16) != 0x4005)
		return -EOPNOTSUPP;
	if (md1_u32(request + 20) != 3)
		return -EINVAL;
	for (i = 0; i < 3; i++) {
		if (pos > bytes || bytes - pos < 4)
			return -EINVAL;
		sizes[i] = md1_u32(request + pos);
		pos += 4;
		if (sizes[i] > bytes - pos || ALIGN(sizes[i], 4) > bytes - pos)
			return -EINVAL;
		arg[i] = request + pos;
		pos += ALIGN(sizes[i], 4);
	}
	if (pos != bytes || sizes[1] != 4 || sizes[2] != 4)
		return -EINVAL;
	type = md1_u32(arg[2]);
	if (type >= 7)
		return -EOPNOTSUPP;
	for (sim = 0; sim < 2; sim++) {
		u32 len = strlen(names[sim]);

		if ((sizes[0] == len ||
		     (sizes[0] == len + 1 && arg[0][len] == 0)) &&
		    !memcmp(arg[0], names[sim], len))
			break;
	}
	if (sim == 2)
		result = (u32)-11; /* vendor ERR_SIM_HOT_PLUG_QUERY_STRING */
	memset(response, 0, 40);
	md1_put32(response + 4, 40);
	md1_put32(response + 8, 33);
	md1_put32(response + 12, md1_u32(request + 12));
	md1_put32(response + 16, 0xffff4005);
	md1_put32(response + 20, 2);
	md1_put32(response + 24, 4);
	md1_put32(response + 28, result);
	md1_put32(response + 32, 4);
	md1_put32(response + 36, result ? result : md1_sim_eint[sim][type]);
	*socket = sim < 2 ? sim + 1 : 0;
	*kind = type;
	return 0;
}

#define MD1_RPC_MAX_REPLY 104

/* Return the generated reply size or the error for an invalid request. */
static int md1_rpc_reply(struct device *dev, const u8 *request, u32 bytes,
			 u8 reply[MD1_RPC_MAX_REPLY], u32 *socket, u32 *kind)
{
	static const char model[] = "mediatek,md_product_name_model_id";
	static const char drdi[] = "mediatek,md_drdi_rf_set_idx";
	u32 op;
	int ret;

	ret = md1_rpc_eint_reply(request, bytes, reply, socket, kind);
	if (!ret)
		return 40;
	if (ret != -EOPNOTSUPP)
		return ret;

	/* The common envelope was checked before dispatching the EINT op. */
	op = md1_u32(request + 16);
	if (op == 0x4005)
		return ret;
	if (op > 0xffff)
		return -EPROTO;

	*socket = md1_u32(request + 12);
	*kind = op;
	memset(reply, 0, MD1_RPC_MAX_REPLY);
	md1_put32(reply + 8, 33);
	md1_put32(reply + 12, *socket);
	md1_put32(reply + 16, 0xffff0000U | op);
	md1_put32(reply + 24, 4);
	if (op == 0x400e && bytes >= 94 && md1_u32(request + 20) == 1 &&
	    md1_u32(request + 24) == 66 && request[28] == 1) {
		const char *name = "missing";

		/*
		 * MediaTek port_rpc.c returns status, a packed u32 and 64
		 * characters. Both properties in the captured md_attr_node
		 * match the vendor's 0x0f fallback for an absent property.
		 */
		if (!memcmp(request + 30, model, sizeof(model)))
			name = "model_id";
		else if (!memcmp(request + 30, drdi, sizeof(drdi)))
			name = "drdi_rf_set_idx";

		md1_put32(reply + 4, MD1_RPC_MAX_REPLY);
		md1_put32(reply + 20, 2);
		md1_put32(reply + 32, 68);
		memset(reply + 36, 0x0f, 68);
		dev_dbg(dev, "MD1 DTSI query property=%s value=0f0f0f0f\n", name);
		return MD1_RPC_MAX_REPLY;
	}

	/* Unsupported AP service, vendor port_rpc FS_NO_OP envelope. */
	md1_put32(reply + 4, 32);
	md1_put32(reply + 20, 1);
	md1_put32(reply + 28, (u32)-1);
	dev_dbg(dev, "MD1 RPC unsupported op=%x reply=FS_NO_OP\n", op);
	return 32;
}

static void md1_ring_put(void __iomem *buffer, u32 at, u32 length,
			 const u8 *data, u32 bytes)
{
	u32 i;

	for (i = 0; i < bytes; i++)
		writeb(data[i], buffer + ((at + i) % length));
}

/*
 * The worker is the sole AP producer. The modem can only free more
 * space between preparation and publication of the same frame.
 */
static int md1_ring_prepare(void __iomem *ap, struct md1_ring *ring, u32 q,
			    u32 bytes, u32 *cursor)
{
	void __iomem *b = ring->base;
	u32 read = readl(b + 20), write = readl(b + 24);
	u32 total = ALIGN(bytes + 16, 8), space;

	if (q >= 8 || !ring->tx || bytes < 16 || bytes > ring->tx - 16 ||
	    readl(b + 28) != ring->tx || readl(b + 16) != ring->rx ||
	    write >= ring->tx || (write & 7))
		return -EINVAL;
	/* On multipart FS replies the modem can be advancing its read
	 * cursor while we sample it. Never use an invalid sample. Queue 4
	 * has bounded retries before publishing any part of the frame.
	 */
	if (read >= ring->tx || (read & 7))
		return q == 4 ? -EBUSY : -EINVAL;
	space = (read + ring->tx - write - 1) % ring->tx;
	if (total > space)
		return -ENOSPC;
	if (readl(ap + 4) & BIT(q))
		return -EBUSY;
	*cursor = write;
	return 0;
}

static void md1_ring_publish(void __iomem *ap, struct md1_ring *ring, u32 q,
			     const u8 *packet, u32 bytes, u32 write)
{
	void __iomem *b = ring->base, *data = b + 32 + ring->rx;
	u8 prefix[8], suffix[8], zero[8] = {};
	u32 total = ALIGN(bytes + 16, 8);

	md1_put32(prefix, 0xaabbaabb);
	md1_put32(prefix + 4, bytes);
	md1_put32(suffix, 0xccddeeff);
	md1_put32(suffix + 4, 0xccddeeff);
	md1_ring_put(data, write, ring->tx, prefix, 8);
	md1_ring_put(data, write + 8, ring->tx, packet, bytes);
	if (ALIGN(bytes, 8) != bytes)
		md1_ring_put(data, write + 8 + bytes, ring->tx, zero,
			     ALIGN(bytes, 8) - bytes);
	md1_ring_put(data, write + total - 8, ring->tx, suffix, 8);
	/* Publish the complete frame before advancing the producer cursor. */
	wmb();
	writel((write + total) % ring->tx, b + 24);
	writel(BIT(q), ap + 4);
	writel(q, ap + 0x0c);
}

static int md1_ring_send(void __iomem *ap, struct md1_ring *ring, u32 q,
			 const u8 *packet, u32 bytes)
{
	u32 write;
	int ret;

	ret = md1_ring_prepare(ap, ring, q, bytes, &write);
	if (ret)
		return ret;

	md1_ring_publish(ap, ring, q, packet, bytes, write);
	return 0;
}
