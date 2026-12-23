/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/net.h>
#include <linux/un.h>
#include <net/net_namespace.h>
#include <net/sock.h>

static int md1_port_connect(struct socket **result, bool at)
{
	struct sockaddr_un address = { .sun_family = AF_UNIX,
				       .sun_path = "/run/md1-fs/port" };
	struct socket *socket;
	int ret;

	if (at)
		memcpy(address.sun_path, "/run/md1-fs/at",
		       sizeof("/run/md1-fs/at"));

	ret = sock_create_kern(&init_net, AF_UNIX, SOCK_SEQPACKET, 0, &socket);
	if (ret)
		return ret;
	socket->sk->sk_rcvtimeo = msecs_to_jiffies(3000);
	socket->sk->sk_sndtimeo = msecs_to_jiffies(3000);
	ret = kernel_connect(socket, (struct sockaddr_unsized *)&address,
			     sizeof(address), 0);
	if (ret) {
		sock_release(socket);
		return ret;
	}
	*result = socket;
	return 0;
}

/* The worker reassembles multipart requests and sends one or more reply frames. */
static int md1_fs_exchange(struct device *dev, struct socket *socket,
			   void __iomem *ap, struct md1_ring *ring,
			   struct md1_sequence *sequence, u8 *frame, u32 bytes)
{
	u32 flags = md1_u32(frame), operation = md1_u32(frame + 16),
	    buffer = md1_u32(frame + 12);
	struct msghdr message = { .msg_flags = MSG_NOSIGNAL };
	struct kvec data = { .iov_base = frame, .iov_len = bytes };
	int ret;

	if (buffer >= 5 || flags & BIT(30) || md1_u32(frame + 4) != bytes)
		return -EPROTO;
	dev_dbg(dev, "MD1 FS RX op=%x bytes=%u buffer=%u more=%u\n", operation,
		bytes, buffer, flags >> 31);
	ret = kernel_sendmsg(socket, &message, &data, 1, bytes);
	if (ret != bytes) {
		dev_err(dev, "MD1 FS send op=%x ret=%d bytes=%u\n", operation, ret, bytes);
		return ret < 0 ? ret : -EIO;
	}
	if (flags & BIT(31))
		return 0;
	for (unsigned int part = 0; part < 16; part++) {
		message = (struct msghdr){ 0 };
		data.iov_len = 8192;
		ret = kernel_recvmsg(socket, &message, &data, 1, data.iov_len,
				     0);
		if (ret < 0) {
			dev_err(dev, "MD1 FS receive op=%x ret=%d\n", operation, ret);
			return ret;
		}
		bytes = ret;
		if (bytes < 20 || message.msg_flags & MSG_TRUNC ||
		    md1_u32(frame + 4) != bytes || md1_u32(frame + 8) != 15 ||
		    md1_u32(frame + 12) != buffer ||
		    md1_u32(frame + 16) != (0xffff0000U | operation))
			return -EPROTO;
		flags = md1_u32(frame);
		ret = md1_sequence_tx(sequence, frame, bytes);
		if (ret)
			return ret;
		/*
		 * A multipart response may arrive before the previous doorbell clears.
		 * Both transient errors precede all writes in md1_ring_send. Retry only
		 * the unsent frame, never the userspace operation or sequence commit.
		 */
		for (unsigned int attempt = 0;; attempt++) {
			ret = md1_ring_send(ap, ring, 4, frame, bytes);
			if ((ret != -EBUSY && ret != -ENOSPC) ||
			    attempt == 200) {
				if (attempt)
					dev_dbg(dev,
						"MD1 FS part=%u retries=%u ret=%d\n",
						part, attempt, ret);
				break;
			}
			usleep_range(500, 1000);
		}
		if (ret) {
			dev_err(dev, "MD1 FS reply op=%x ret=%d bytes=%u tx=%u/%u rx=%u/%u cursors=%u/%u\n",
				operation, ret, bytes, ring->tx, readl(ring->base + 28),
				ring->rx, readl(ring->base + 16), readl(ring->base + 20),
				readl(ring->base + 24));
			return ret;
		}
		md1_sequence_tx_commit(sequence, frame);
		dev_dbg(dev, "MD1 FS TX op=%x bytes=%u buffer=%u more=%u\n",
			md1_u32(frame + 16), bytes, buffer, flags >> 31);
		if (!(flags & BIT(31)))
			return 0;
	}
	return -E2BIG;
}
