// SPDX-License-Identifier: GPL-2.0-only
#include <dt-bindings/clock/mediatek,mt6768-vdecsys.h>
#include <media/v4l2-event.h>
/* MT6768 Rephone: one guarded H.264 picture per request.
 * See codec-fifo.md for local driver evidence and guard conditions.
 */
#include <linux/crc32.h>
#include <linux/dma-buf.h>
MODULE_IMPORT_NS("DMA_BUF");
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

static const struct kernel_param_ops read_count = {
	.get = param_get_uint,
};
#define REPORT(name) static unsigned int name
REPORT(hwirq);
REPORT(gic);
REPORT(gate);
REPORT(gate_post);
REPORT(mapped);
REPORT(unmapped);
REPORT(input_crc);
REPORT(changed);
REPORT(mask_checks);
REPORT(interrupts);
REPORT(failure);
REPORT(supplier_users);
REPORT(ready);
REPORT(mismatch);
REPORT(pre_reset);
REPORT(nonzero);
REPORT(vld_config);
REPORT(vld_control);
REPORT(avc_config);
REPORT(top_config);
REPORT(mc_config);
REPORT(misc_before);
REPORT(power_before);
REPORT(power_after);
REPORT(setup);
REPORT(end_units);
REPORT(short_units);
REPORT(padded_units);
REPORT(cancelled);
REPORT(layout);
REPORT(staged);
REPORT(survey);
REPORT(configure);
REPORT(refs);
REPORT(ref_writes);
REPORT(ref_mask);
REPORT(ref_errors);
REPORT(ref_late);
REPORT(ref_post);
REPORT(ref_restore);
REPORT(ref_final);
REPORT(ref_initial_nonzero);
REPORT(ref_reset_nonzero);
REPORT(ref_reset_delta);
REPORT(ref_reset_unstable);
REPORT(ref_reset_staged);
REPORT(ref_rewrite);
REPORT(ref_reset_equal);
REPORT(ref_cfg_reset);

REPORT(mask_word);
REPORT(mask_copy);
REPORT(error_word);
REPORT(top_word);
REPORT(avc_c8);
REPORT(avc_d0);
REPORT(avc_d4);
REPORT(avc_d0_first);
REPORT(avc_b4);
REPORT(avc_b8);
REPORT(scans);
REPORT(baseline_changes);
REPORT(pp_changes);
REPORT(pp_restore);
REPORT(pp_exact);
REPORT(vld_changes);
REPORT(vld_restore);
REPORT(vld_first);
REPORT(vld_exact);
REPORT(scan_status);
REPORT(reset_nonzero);
REPORT(reset_same);
REPORT(reset_other);
REPORT(reset_count);
REPORT(clean_errors);
REPORT(clean_bus);
REPORT(clean_count);
REPORT(clean_delta);
REPORT(default_nonzero);
REPORT(default_delta);
REPORT(field_errors);
REPORT(field_post);
REPORT(aux_matches);
REPORT(aux_zero);
REPORT(aux_shift);
REPORT(aux_low_diff);
REPORT(aux_high_diff);
REPORT(aux_equal);
REPORT(mode_checks);
REPORT(syntax);
REPORT(sps_reg);
REPORT(top_size);
REPORT(top_depth);
REPORT(pps_reg);
REPORT(quant_reg);
REPORT(first_reg);
REPORT(slice_reg);
REPORT(last_reg);
REPORT(syntax_errors);
REPORT(before_first);
REPORT(before_slice);
REPORT(checked_bytes);
REPORT(shifter_crc);
REPORT(shifter_us);
REPORT(refill_status);
REPORT(larb_before);
REPORT(larb_after);
REPORT(larb_busy);
REPORT(larb_samples);
REPORT(port_hits);
REPORT(port_before);
REPORT(port_after);
REPORT(port_peak);
REPORT(port_samples);
REPORT(refill_hits);
REPORT(refill_first);
REPORT(refill_last);
REPORT(port_on_cancel);
REPORT(port_at_ack);
REPORT(larb_at_ack);
REPORT(paired);
REPORT(paired_zero);
REPORT(fetch_first);
REPORT(sps_body);
REPORT(tick);
REPORT(scale);
REPORT(sps_tail);
REPORT(next_prefix);
REPORT(pps);
REPORT(pps_tail);
REPORT(idr);
REPORT(payload);
REPORT(sps_id);
REPORT(frame_bits_minus4);
REPORT(poc_type);
REPORT(references);
REPORT(width_minus1);
REPORT(height_minus1);
REPORT(pps_id);
REPORT(pps_sps);
REPORT(groups);
REPORT(ref0);
REPORT(ref1);
REPORT(qp_offset);
REPORT(qs_offset);
REPORT(chroma_offset);
REPORT(first_mb);
REPORT(slice_type);
REPORT(slice_pps);
REPORT(idr_id);
REPORT(qp_delta);
REPORT(deblock);
REPORT(fetch_before);
REPORT(fetch_after);
REPORT(fetch_reset);
REPORT(preview);
REPORT(elapsed_us);
REPORT(ack);
REPORT(ack_post);
REPORT(status);
REPORT(issued);
REPORT(retained);
module_param_cb(retained, &read_count, &retained, 0400);

static unsigned int action;

#include <linux/unaligned.h>
#include <linux/suspend.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/media-device.h>

struct geometry {
	u32 w, h;
};
struct anchor {
	bool long_term;
	u64 stamp;
	u32 slot, capture, number, poc, crc, mv_crc;
};
struct decoder_client {
	bool allocated;
	u32 colorspace, xfer_func, quantization, ycbcr_enc;
	struct v4l2_fh handle;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *sps_ctrl, *pps_ctrl, *decode_ctrl;
	struct work_struct job;
	unsigned int sequence_id;
	u32 serial;
	struct geometry coded;
	u32 coded_height;
	bool tiled, nv12;
	u8 *pool, *packet;
	struct sg_table *arena;
	dma_addr_t pool_dma;
	u32 zero_crc;
	bool zero_valid;
	u32 previous_num, previous_profile;
	bool have_reference;
	struct anchor dpb[4]; /* newest first */
	u32 depth, saved_depth, ref_count, poc_bits, frame_width;
	bool direct_8x8;
	u32 last_crc, slot;
};

#define TOP 0x800
#define MC 0x1000
#define AVC 0x2000
#define AVCMV 0x3000
#define MISC 0x5000
#define INPUT SZ_4K
#define AUX (INPUT + PRIOR_SPAN + SZ_4K)
#define SURFACE          \
	(EXTRA_SURFACE + \
	 (dc->ref_count > 1 ? (dc->ref_count - 1) * DPB_SPAN : 0))
#define MOTION (SURFACE + ALIGN(PICTURE, SZ_4K) + 2 * SZ_4K)
#define LARGE_WORK (MOTION + 20 * MV_PITCH + SZ_4K)
#define SMALL_WORK (LARGE_WORK + 31 * SZ_4K)
#define ALTERNATE (SMALL_WORK + 32 * SZ_4K)
#define TOTAL (survey ? ALTERNATE + 31 * SZ_4K : (layout ? ALTERNATE : SURFACE))

REPORT(index_gop);
REPORT(wraps);
REPORT(last_pic_num);
REPORT(last_ref_frame);
REPORT(last_ref_poc);
REPORT(last_poc);
REPORT(max_slice);
REPORT(peak_gop);
REPORT(ref_crc);
REPORT(ref_unchanged);
/* Two page-aligned DPB slots, both outside the input FIFO. */
/* Macroblock-aligned coded dimensions. Crop in the SPS-aware client.
 * Avoid changing any offset while queues or a DMA pool are live.
 */
#define FIFO_FOR(w)              \
	((w) == 320  ? SZ_32K :  \
	 (w) == 1280 ? SZ_64K :  \
	 (w) == 1920 ? SZ_256K : \
		       SZ_128K)
#define FIFO_BYTES FIFO_FOR(VW)
#define PRIOR (INPUT + 2 * FIFO_BYTES)
#define VW (dc->coded.w)
#define VH (dc->coded.h)
REPORT(audit_coded);
REPORT(coded_crc);
REPORT(size_changes);
REPORT(coded_w);
REPORT(coded_h);
static unsigned long long coded_bytes;
REPORT(released_pages);
REPORT(sps_flags);
REPORT(pps_flags);
REPORT(pps_offsets);
REPORT(stream_level);
REPORT(actual_type);
static bool filter_present;
static int chroma_qp, second_qp;
#define MBX (VW / 16 - 1)
#define MBY (VH / 16 - 1)
#define LUMA (VW * ALIGN(VH, 32))
#define DISPLAY_H VH
#define VISIBLE (VW * DISPLAY_H)
#define LINE_BYTES (dc->nv12 ? ALIGN(VW, 64) : VW)
#define CAPTURE_BYTES (LINE_BYTES * DISPLAY_H * 3 / 2)
#define PICTURE (LUMA * 3 / 2)
#define MV_BYTES (LUMA / 4 + 512)
#define MV_PITCH ALIGN(MV_BYTES, SZ_4K)
#define PRIOR_SPAN                \
	(VW == 320 && VH <= 192 ? \
		 SZ_256K :        \
		 2 * FIFO_BYTES + ALIGN(PICTURE, SZ_4K) + SZ_4K)
#include <linux/vmalloc.h>
#include <linux/highmem.h>
#include <asm/cacheflush.h>
REPORT(to_device_us);
REPORT(to_cpu_us);
REPORT(handovers);
REPORT(returns);
static unsigned int baseline;
REPORT(map_us);
REPORT(ref_us);
REPORT(clear_us);
REPORT(prepare_us);
REPORT(wake_us);
REPORT(run_us);
REPORT(stop_us);
REPORT(check_us);
REPORT(read_us);
REPORT(cycles);
static u64 phase;
static void timed(unsigned int *total)
{
	u64 now = ktime_get_ns();

	*total += (now - phase) / 1000;
	phase = now;
}

static u32 picture_crc(struct decoder_client *dc, const u8 *ptr)
{
	return crc32_le(~0U, ptr, PICTURE) ^ ~0U;
}

static int initial_qp;
REPORT(expected_id);
REPORT(expected_filter);
REPORT(expected_delta);
REPORT(header_bits);
REPORT(profile_idc);
REPORT(cabac_init);
REPORT(init_mask);
REPORT(cabac_ready);
REPORT(cabac_jobs);
REPORT(cabac_bit14);
REPORT(transform_jobs);
static bool entropy, transform8;
static unsigned int hw_init;
REPORT(header_mask_lo);
REPORT(header_mask_hi);
REPORT(alternate_ids);
REPORT(idrs);
#define PARSED_AVC (0xc600c007U | (((header_bits + 8) & 31) << 16))
static struct direct_surface {
	struct dma_buf *pin[2];
	struct sg_table alias;
	bool allocated, mapped;
	u8 *cpu, *uv;
	u32 dma;
} live_dst, live_ref;

static u32 tiled_crc(struct decoder_client *dc, struct direct_surface *v)
{
	u32 crc = crc32_le(~0U, v->cpu, LUMA);

	return crc32_le(crc, v->uv, LUMA / 2) ^ ~0U;
}
REPORT(tiled_jobs);
REPORT(tiled_pins);
REPORT(tiled_puts);
REPORT(reject_step);
REPORT(reject_flags);
REPORT(reject_size);
static unsigned long engine_us, export_us;
static u32 expected_head, expected_payload, expected_input;
/* Progressive sliding window. Hardware references stay private. */
static bool mark_long;
REPORT(long_jobs);
REPORT(mark2);
REPORT(mark6);

static u32 active_l0, skip_header;
static bool bidir, spatial, implicit_weight;
REPORT(temporal_jobs);
REPORT(weighted_jobs);
REPORT(b_jobs);
REPORT(two_l0);
REPORT(poc_wrap);
REPORT(between);
REPORT(order_crc);
REPORT(second_checks);
REPORT(mv_errors);
REPORT(request_frame);
REPORT(request_lsb);
REPORT(request_bits);
REPORT(request_mark);
REPORT(request_dpb);
REPORT(request_sps);
REPORT(request_pps);
REPORT(request_entry);
#define FRAME_NUM request_frame
#define FRAME_LIMIT (1U << dc->frame_width)
#define EXTRA_SURFACE (AUX + SZ_32K + SZ_4K)
#define DPB_SPAN (ALIGN(PICTURE, SZ_4K) + SZ_4K)
#define SLOT_OFFSET(x)                                     \
	((x) >= 2 ? EXTRA_SURFACE + ((x) - 2) * DPB_SPAN : \
	 (x)	  ? PRIOR :                                \
		    SURFACE)
#define DEST_OFFSET SLOT_OFFSET(dc->slot)
#define REF_OFFSET (dc->depth ? SLOT_OFFSET(dc->dpb[0].slot) : DEST_OFFSET)
#define MV_OFFSET(x) (MOTION + (x) * MV_PITCH)

static bool intact(struct decoder_client *dc, u8 *cpu)
{
	unsigned int i;

	for (i = 0; i < dc->depth; i++) {
		struct anchor *a = dc->dpb + i;

		if (picture_crc(dc, cpu + SLOT_OFFSET(a->slot)) != a->crc ||
		    crc32_le(~0U, cpu + MV_OFFSET(a->slot), MV_PITCH) !=
			    a->mv_crc)
			return false;
	}
	return true;
}

static void clear_work(struct decoder_client *dc, u8 *cpu)
{
	unsigned int i, j;

	memset(cpu, 0, PRIOR);
	memset(cpu + PRIOR + PICTURE, 0, EXTRA_SURFACE - PRIOR - PICTURE);
	for (i = 0; i <= dc->ref_count; i++) {
		u32 off = SLOT_OFFSET(i);

		for (j = 0; j < dc->depth; j++)
			if (dc->dpb[j].slot == i)
				break;
		if (j == dc->depth) {
			memset(cpu + off, 0, PICTURE);
			memset(cpu + MV_OFFSET(i), 0, MV_PITCH);
		}
		if (i != 1)
			memset(cpu + off + PICTURE, 0, DPB_SPAN - PICTURE);
	}
	memset(cpu + MV_OFFSET(dc->ref_count + 1), 0,
	       TOTAL - MV_OFFSET(dc->ref_count + 1));
	for (i = 2; i <= dc->ref_count; i++)
		memset(cpu + SLOT_OFFSET(i) - PAGE_SIZE, 0xa5, PAGE_SIZE);
}

/* Frame-only short-term lists. Each entry is an index into the live DPB.
 * Keep marking separate from list construction until isolation succeeds.
 */
static u32 order[3][6], remove_mask, changes, nal_priority, default_l0,
	active_l1;
REPORT(ref_b);
REPORT(mmco1);
REPORT(list_changes);
REPORT(list_crc);
REPORT(max_depth);
REPORT(max_l0);
REPORT(max_l1);
REPORT(header_mask_ext);
REPORT(last_remove);
REPORT(last_l0);
REPORT(last_l1);
REPORT(last_priority);

static bool earlier(struct decoder_client *dc, u32 bank, u32 x, u32 y)
{
	u32 a = dc->dpb[x].poc, b = dc->dpb[y].poc;

	if (!bank)
		return x < y; /* newest PicNum first */
	if ((a < last_poc) != (b < last_poc))
		return bank == 1 ? a < last_poc : a > last_poc;
	return a < last_poc ? a > b : a < b;
}

static void default_lists(struct decoder_client *dc)
{
	u32 i, j, bank;

	for (bank = 0; bank < 3; bank++) {
		for (i = 0; i < dc->depth; i++) {
			for (j = i;
			     j && earlier(dc, bank, i, order[bank][j - 1]); j--)
				order[bank][j] = order[bank][j - 1];
			order[bank][j] = i;
		}
	}
	if (dc->depth > 1 &&
	    !memcmp(order[1], order[2], dc->depth * sizeof(u32)))
		swap(order[2][0], order[2][1]);
}

static struct anchor *anchor_at(struct decoder_client *dc, unsigned int bank,
				unsigned int i)
{
	if (i >= (!bank && !bidir ? max(dc->depth, active_l0) : dc->depth) ||
	    (!bidir && bank))
		return NULL;
	if (bank >= ARRAY_SIZE(order) || i >= ARRAY_SIZE(order[0]) ||
	    order[bank][i] >= dc->depth)
		return NULL;
	return dc->dpb + order[bank][i];
}
static u32 plane_addr(struct decoder_client *dc, u32 y, unsigned int i)
{
	struct anchor *a = anchor_at(dc, (i / 32) % 3, i % 32);

	if (a && !dc->tiled)
		y = y - REF_OFFSET + SLOT_OFFSET(a->slot);
	return y + (i < 96 ? 0 : LUMA);
}
REPORT(masked_at_stop);
REPORT(pending_at_stop);
REPORT(active_at_stop);
static int check_mask(int irq)
{
	bool masked, pending, active;

	if (irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked) ||
	    irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &pending) ||
	    irq_get_irqchip_state(irq, IRQCHIP_STATE_ACTIVE, &active))
		return -EIO;
	if (mask_checks) {
		masked_at_stop = masked;
		pending_at_stop = pending;
		active_at_stop = active;
	}
	if (!masked || pending || active)
		return -EBUSY;
	mask_checks++;
	return 0;
}

REPORT(ack_latch);
static u32 picture_status(void __iomem *b)
{
	u32 misc = readl(b + MISC + 0xa4);

	/* The vendor ACK sets bits 4 and 0, then clears bit 4 only.
	 * Exclude exactly the observed configuration bit after reset.
	 * Preserve every other bit, including DEC_SUCCESS at bit 16.
	 */
	return (misc & ~ack_latch) | (readl(b + AVC + 0x278) & BIT(31));
}

static unsigned int addresses(void __iomem *b, u32 start, u32 end, u32 aux)
{
	const u32 want[] = { start >> 6, end >> 6, aux, start, end };
	const u32 reg[] = { 0xb4, 0xb8, TOP + 0x28, 0xb0, 0x110 };
	unsigned int i, bad = 0;

	nonzero = 0;
	for (i = 0; i < ARRAY_SIZE(reg); i++) {
		u32 val = readl(b + reg[i]);

		if (val)
			nonzero |= BIT(i);
		if (val != want[i])
			bad |= BIT(i);
	}
	return bad;
}

/* H264_HAL_GetBitStreamShift, fixed 8-bit steps. */
static u32 next_word(void __iomem *b)
{
	int i;

	for (i = 0; i < 4; i++)
		readl(b + AVC + 8 * 4);
	return readl(b + AVC);
}

static bool explicit_p, explicit_b;
REPORT(weight_head);
REPORT(weight_next);
REPORT(weight_start);
REPORT(weight_end);
REPORT(weight_before);
REPORT(weight_after);
REPORT(weight_status);
REPORT(weight_fault);
REPORT(weight_p_jobs);
REPORT(weight_b_jobs);
REPORT(luma_entries);
REPORT(chroma_entries);
REPORT(header_crc);
REPORT(longest_header);
REPORT(weight_bits);

static u32 pps_bits(void)
{
	return entropy | (explicit_p << 2) | (explicit_b << 3) |
	       (implicit_weight << 4) | (transform8 << 18) |
	       ((initial_qp & 63) << 5) | ((chroma_qp & 31) << 11) |
	       (filter_present << 16) | ((second_qp & 31) << 19);
}

static u32 slice_bits_reg(u32 original)
{
	return (original & GENMASK(12, 0)) | (slice_type << 13) |
	       ((bidir && spatial) << 19) |
	       ((active_l0 ? active_l0 - 1 : 0) << 20) |
	       ((active_l1 ? active_l1 - 1 : 0) << 25);
}

/* UART handset H264_HAL_PredWeightTable 88b3c. No picture command unless
 * the hardware reader and independent preflight end at the same bit.
 */
static int load_weights(void __iomem *b)
{
	void __iomem *v = b + AVC;
	u32 slice = slice_bits_reg(readl(v + 0x98));

	weight_before = readl(v);
	if (weight_before != weight_head || first_mb ||
	    slice_type != actual_type || slice_pps || chroma_offset != (u32)-2)
		return -EINVAL;
	writel(pps_bits(), v + 0x90);
	writel(slice, v + 0x98);
	if (readl(v + 0x90) != pps_bits() || readl(v + 0x98) != slice)
		return -EIO;
	writel(1, v + 0x230);
	if (readl_poll_timeout(v + 0x230, weight_status, weight_status, 2,
			       2000))
		return -ETIMEDOUT;
	weight_after = readl(v);
	if (weight_after != weight_next)
		return -EIO;
	weight_p_jobs += !bidir;
	weight_b_jobs += bidir;
	weight_bits += weight_end - weight_start;
	return 0;
}

static void fields(struct decoder_client *dc, void __iomem *b)
{
	void __iomem *ue = b + AVC + 0x23c;
	void __iomem *se = b + AVC + 0x240;
	void __iomem *shift = b + AVC;

	sps_body = next_word(b);
	sps_id = readl(ue);
	frame_bits_minus4 = readl(ue);
	poc_type = readl(ue);
	references = readl(ue);
	readl(shift + 4);
	width_minus1 = readl(ue);
	height_minus1 = readl(ue);
	readl(shift + 7 * 4);
	tick = readl(shift);
	scale = next_word(b);
	sps_tail = next_word(b);
	next_prefix = next_word(b);
	pps = next_word(b);
	readl(shift + 8 * 4);
	pps_id = readl(ue);
	pps_sps = readl(ue);
	readl(shift + 2 * 4);
	groups = readl(ue);
	ref0 = readl(ue);
	ref1 = readl(ue);
	readl(shift + 3 * 4);
	qp_offset = readl(se);
	qs_offset = readl(se);
	chroma_offset = readl(se);
	readl(shift + 7 * 4);
	readl(shift + 24 * 4);
	idr = readl(shift);
	readl(shift + 8 * 4);
	first_mb = readl(ue);
	slice_type = readl(ue);
	slice_pps = readl(ue);
	readl(shift + dc->frame_width * 4);
	if (!index_gop)
		idr_id = readl(ue);
	{
		u32 remaining =
			skip_header -
			(weight_end ? weight_end - weight_start + request_mark :
				      0);

		while (remaining > 31) {
			readl(shift + 31 * 4);
			remaining -= 31;
		}
		readl(shift + remaining * 4);
	}
	if (weight_end) {
		weight_fault = -load_weights(b);
		if (weight_fault)
			return;
		{
			u32 left = request_mark;

			while (left > 31) {
				readl(shift + 31 * 4);
				left -= 31;
			}
			readl(shift + left * 4);
		}
	}
	hw_init = entropy && index_gop ? readl(ue) : 0;
	qp_delta = readl(se);
	deblock = filter_present ? readl(ue) : 0;
	if (filter_present && !deblock && (readl(se) || readl(se)))
		deblock = 3;
	payload = readl(shift);
}

/* H264_HAL_ReadCheckSum 885a6..885ba scans MC words [0, 0x1000).
 * Keep values private. Report only differential counts and an offset.
 */
static u32 mc_before[SZ_4K / sizeof(u32)];

static unsigned int compare_mc(void __iomem *b, bool baseline, bool vld)
{
	unsigned int i, diff = 0;

	for (i = 0; i < ARRAY_SIZE(mc_before); i++) {
		u32 val = readl(b + MC + 4 * i);

		if (baseline)
			mc_before[i] = val;
		else if (val != mc_before[i]) {
			if (vld && !diff)
				vld_first = 4 * i;
			diff++;
		}
	}
	scans++;
	scan_status |= picture_status(b);
	return diff;
}

static int survey_mc(struct decoder_client *dc, void __iomem *b, u32 base)
{
	u32 pp = base + LARGE_WORK, alt = base + ALTERNATE;
	u32 vld = ALIGN(base + SMALL_WORK, SZ_64K);

	writel(pp, b + MC + 0xa24);
	if (survey == 2)
		writel(vld, b + MC + 0xa20);
	compare_mc(b, true, false);
	baseline_changes = compare_mc(b, false, false);
	writel(alt, b + MC + 0xa24);
	pp_changes = compare_mc(b, false, false);
	pp_exact = mc_before[0xa24 / 4] == pp && readl(b + MC + 0xa24) == alt;
	writel(pp, b + MC + 0xa24);
	pp_restore = compare_mc(b, false, false);
	if (survey == 2) {
		writel(alt, b + MC + 0xa20);
		vld_changes = compare_mc(b, false, true);
		vld_exact = mc_before[0xa20 / 4] == vld &&
			    readl(b + MC + 0xa20) == alt;
		writel(vld, b + MC + 0xa20);
		vld_restore = compare_mc(b, false, false);
	}
	return scan_status || baseline_changes || pp_changes != 1 ||
			       pp_restore || !pp_exact ||
			       (survey == 2 && (!vld_exact || vld_restore)) ?
		       -EIO :
		       0;
}

/* Same order as the staged fields, then the five FIFO registers. */
static const u32 reset_regs[] = {
	MC + 0x208,  MC + 0x20c,  MC + 0x224,	 MC + 0x228,  MC + 0x260,
	MC + 0x264,  MC + 0x22c,  MC + 0x850,	 MC + 0x854,  MC + 0x560,
	MC + 0x55c,  MC + 0x980,  AVCMV + 0x20c, MC + 0xa20,  MC + 0xa24,
	MISC + 0x3c, MISC + 0x40, MISC + 0x54,	 MISC + 0x58, 0xb4,
	0xb8,	     TOP + 0x28,  0xb0,		 0x110,
};
#define PICTURE_ADDR (GENMASK(3, 2) | GENMASK(9, 7) | GENMASK(18, 12))
#define TOP_WORK 21
static u32 at_stop[ARRAY_SIZE(reset_regs)];
static u32 defaults[ARRAY_SIZE(reset_regs)];

static void initial_snapshot(void __iomem *b)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(reset_regs); i++) {
		defaults[i] = readl(b + reset_regs[i]);
		if (defaults[i])
			default_nonzero |= BIT(i);
	}
}

static void reset_snapshot(void __iomem *b, bool after)
{
	unsigned int i;

	BUILD_BUG_ON(ARRAY_SIZE(reset_regs) > 32);
	for (i = 0; i < ARRAY_SIZE(reset_regs); i++) {
		u32 val = readl(b + reset_regs[i]);

		if (!after) {
			at_stop[i] = val;
			if (val)
				reset_nonzero |= BIT(i);
		} else {
			reset_count++;
			if (val != defaults[i])
				default_delta |= BIT(i);
			if (val && val == at_stop[i])
				reset_same |= BIT(i);
			else if (val)
				reset_other |= BIT(i);
		}
	}
}

/* DecStart 8b1de..8b1f6 and 8b292..8b2ac. Keep MISC+28 and
 * the picture command untouched. Never export raw DMA addresses.
 */
REPORT(tail_fetch);
REPORT(tail_parsed);
REPORT(tail_lists);
REPORT(tail_syntax);
REPORT(tail_before);
REPORT(tail_restored_avc);
REPORT(tail_top);
REPORT(tail_top_saved);
REPORT(tail_avc);
REPORT(tail_late);
REPORT(tail_restore);
REPORT(tail_samples);
REPORT(tail_vld);
REPORT(tail_zero);
REPORT(tail_pp);
REPORT(tail_fault);

static void tail_sample(struct decoder_client *dc, void __iomem *b, u32 base)
{
	u32 vld = readl(b + MC + 0xa20);
	u32 pp = readl(b + MC + 0xa24);
	u32 bit = BIT(tail_samples++);

	if (vld == ALIGN(base + SMALL_WORK, SZ_64K))
		tail_vld |= bit;
	if (!vld)
		tail_zero |= bit;
	if (pp == base + LARGE_WORK)
		tail_pp |= bit;
	tail_fault |= picture_status(b) | readl(b + AVC + 0x284);
}

static void tail_top_setup(void __iomem *b)
{
	tail_top_saved = readl(b + TOP + 0x9c);
	writel((tail_top_saved & ~GENMASK(12, 0)) | 0x500, b + TOP + 0x9c);
	tail_top = readl(b + TOP + 0x9c);
}

static int tail_config(struct decoder_client *dc, void __iomem *b, u32 base)
{
	u32 flag = refs == 11 ? 0 : BIT(23);

	if (refs == 10)
		tail_top_setup(b);
	else
		tail_sample(dc, b, base);
	tail_before = readl(b + AVC + 0x84);
	/* AVC+84 changes during parsing of the fixed IDR on UART handset. */
	if (!tail_fault && !picture_status(b) && !readl(b + AVC + 0x284) &&
	    tail_fetch == 0x4600c007 && tail_parsed == PARSED_AVC &&
	    tail_lists == tail_parsed && tail_syntax == tail_lists &&
	    tail_before == tail_syntax &&
	    tail_top == ((tail_top_saved & ~GENMASK(12, 0)) | 0x500)) {
		writel(0x6600e007 | flag, b + AVC + 0x84);
		tail_avc = readl(b + AVC + 0x84);
		if (refs != 10)
			tail_sample(dc, b, base);
		usleep_range(baseline ? 1000 : 25, baseline ? 1200 : 50);
		tail_late = readl(b + AVC + 0x84);
		if (refs != 10)
			tail_sample(dc, b, base);
		tail_fault |= picture_status(b) | readl(b + AVC + 0x284);
		writel(0x6600e007, b + AVC + 0x84);
	} else {
		tail_fault = 1;
	}
	writel(tail_top_saved, b + TOP + 0x9c);
	tail_restored_avc = readl(b + AVC + 0x84);
	tail_restore = readl(b + TOP + 0x9c) == tail_top_saved &&
		       tail_restored_avc == tail_syntax;
	return !tail_restore || tail_fault ||
			       tail_avc != (tail_syntax | flag) ||
			       tail_late != tail_avc ?
		       -EIO :
		       0;
}

/* Address and geometry subset only. No picture trigger or output enable.
 * Layouts 1 and 2 use the first and last of 20 motion slots.
 * Layout 3 checks the first slot after parsing the fixture.
 */
static unsigned int outstanding(void);
static void __iomem *larb_regs;
REPORT(port_mmu);
REPORT(low_live);
REPORT(ready_poll);
REPORT(misc28);
REPORT(misc4);
REPORT(top58);
REPORT(tail_payload);
REPORT(after_vld);
REPORT(after_pp);
REPORT(preflight);
static int stage_picture(struct decoder_client *dc, void __iomem *b, u32 base)
{
	u32 y = dc->tiled ? live_dst.dma : base + DEST_OFFSET,
	    mv = base + MOTION;
	u32 small = ALIGN(base + SMALL_WORK, SZ_64K);
	u32 first = 0;
	u32 selected = mv + (dc->ref_count > 1 ? dc->slot * MV_PITCH : 0);
	const struct {
		u32 reg, value;
	} fields[] = {
		{ MC + 0x208, VW },
		{ MC + 0x20c, VH },
		{ MC + 0x224, y >> 9 },
		{ MC + 0x228, (y + LUMA) >> 8 },
		{ MC + 0x260, MBX },
		{ MC + 0x264, MBY },
		{ MC + 0x22c, VW / 16 },
		{ MC + 0x850, (y + PICTURE) >> 4 },
		{ MC + 0x854, y >> 4 },
		{ MC + 0x560, y },
		{ MC + 0x55c, LUMA },
		{ MC + 0x980, VW / 16 },
		{ AVCMV + 0x20c, selected >> 4 },
		{ MC + 0xa20, small },
		{ MC + 0xa24, base + LARGE_WORK },
		{ MISC + 0x3c, y },
		{ MISC + 0x40, y + ALIGN(3 * LUMA / 4, 512) },
		{ MISC + 0x54, mv },
		{ MISC + 0x58, mv + 19 * MV_PITCH + MV_BYTES },
	};
	unsigned int i;
	int scan_ret = 0;

	if (survey == 1)
		return survey_mc(dc, b, base);
	BUILD_BUG_ON(ARRAY_SIZE(fields) > 32);
	/* DecStart 8ab82..8abc8. CRC and MISC both use bank +0x10. */
	if (refs == 12) {
		writel(3, b + MISC + 4);
		writel(4, b + MC + 0x90);
		writel(~0U, b + TOP + 0x58);
		top58 = readl(b + TOP + 0x58);
	} else {
		writel(4, b + MC + 0x90);
	}
	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		if (fields[i].reg == MC + 0x224) {
			if (refs == 12) {
				writel(0x10, b + MISC + 4);
				misc4 = readl(b + MISC + 4);
			}
			writel(VW | (VH << 16), b + TOP + 0x70);
			if (configure) {
				/* DecStart 8abdc..8abf8. */
				writel(0x7fffbcb7, b + AVC + 0x280);
				writel(0x7fffbcb7, b + AVC + 0x26c);
				mask_word = readl(b + AVC + 0x280);
				mask_copy = readl(b + AVC + 0x26c);
			}
			writel(1, b + MC + 0x220);
		}
		if (fields[i].reg == MC + 0x260) {
			writel(1, b + MC + 0x250);
			writel(3, b + MC + 0x238);
		}
		if (fields[i].reg == MC + 0x560) {
			writel(1, b + MC + 0x858);
			writel(0x20000, b + MC + 0x5e4);
		}
		if (configure && fields[i].reg == AVCMV + 0x20c) {
			/* DecStart 8afca..8b00a. */
			writel(0xf900a03b, b + AVC + 0x2c8);
			writel(0x08009101, b + AVC + 0x2d0);
			writel(~0U, b + AVC + 0x2b4);
			writel(~0U, b + AVC + 0x2b8);
			avc_c8 = readl(b + AVC + 0x2c8);
			avc_d0_first = readl(b + AVC + 0x2d0);
			avc_b4 = readl(b + AVC + 0x2b4);
			avc_b8 = readl(b + AVC + 0x2b8);
		}
		if (fields[i].reg == MC + 0xa20) {
			unsigned int j;

			if (refs == 12 &&
			    readl_poll_timeout(b + AVC + 0x25c, ready_poll,
					       !(ready_poll & BIT(25)), 2,
					       20000))
				return -ETIMEDOUT;
			writel(readl(b + MC + 0x5e4) | BIT(12), b + MC + 0x5e4);
			writel(readl(b + MC + 0x920) | BIT(24), b + MC + 0x920);
			writel((readl(b + MC + 0x768) & ~7U) | 4,
			       b + MC + 0x768);
			writel((MBX + 1) * (MBY + 1), b + TOP + 0x6c);
			if (configure) {
				writel(~0U, b + TOP + 0x50);
				top_word = readl(b + TOP + 0x50);
			}
			if (readl(b + MC + 0x90) == 4)
				mode_checks |= BIT(0);
			if (readl(b + MC + 0x5e4) == 0x21000)
				mode_checks |= BIT(1);
			if (readl(b + MC + 0x920) & BIT(24))
				mode_checks |= BIT(2);
			if ((readl(b + MC + 0x768) & 7) == 4)
				mode_checks |= BIT(3);
			/* Parsed list run uses the two stock addresses once. */
			if (refs < 9) {
				/* Same full-sized allocation on both ports as an idle
				 * readback control. Restore distinct values below.
				 */
				writel(base + LARGE_WORK, b + MC + 0xa24);
				writel(base + LARGE_WORK, b + MC + 0xa20);
				if (readl(b + MC + 0xa24) == base + LARGE_WORK)
					paired |= BIT(0);
				if (readl(b + MC + 0xa20) == base + LARGE_WORK)
					paired |= BIT(1);
				if (!readl(b + MC + 0xa20))
					paired_zero = 1;
				/* Each candidate has the full 60 KiB available. */
				for (j = 0; j <= 16; j++) {
					u32 addr = base + SMALL_WORK +
						   j * SZ_4K,
					    val;

					writel(addr, b + MC + 0xa20);
					val = readl(b + MC + 0xa20);
					if (!j)
						first = val;
					if (val == first)
						aux_equal |= BIT(j);
					if (val == addr)
						aux_matches |= BIT(j);
					if (!val)
						aux_zero |= BIT(j);
					if (val == (addr >> 11))
						aux_shift |= BIT(j);
					if (val && val != addr) {
						aux_low_diff |= (val ^ addr) &
								0xffff;
						aux_high_diff |=
							(val ^ addr) >> 16 != 0;
					}
				}
			}
		}
		if (configure && fields[i].reg == MISC + 0x3c) {
			/* DecStart 8b19c..8b1b6, after both wrappers. */
			writel(0x08001201, b + AVC + 0x2d0);
			writel(0x00204008, b + AVC + 0x2d4);
			avc_d0 = readl(b + AVC + 0x2d0);
			avc_d4 = readl(b + AVC + 0x2d4);
			error_word = readl(b + AVC + 0x284);
			if (refs >= 11)
				tail_top_setup(b);
			if (refs == 12) {
				writel(readl(b + MISC + 0x28) | 1,
				       b + MISC + 0x28);
				misc28 = readl(b + MISC + 0x28);
			}
		}
		if (fields[i].reg != reset_regs[i])
			return -EINVAL;
		writel(fields[i].value, b + fields[i].reg);
		if (readl(b + fields[i].reg) != fields[i].value)
			field_errors |= BIT(i);
		staged++;
	}
	if (refs >= 11)
		scan_ret = tail_config(dc, b, base);
	else if (survey == 2)
		scan_ret = survey_mc(dc, b, base);
	usleep_range(baseline ? 1000 : 25, baseline ? 1200 : 50);
	for (i = 0; i < ARRAY_SIZE(fields); i++)
		if (readl(b + fields[i].reg) != fields[i].value)
			field_post |= BIT(i);
	if (refs == 12 && !scan_ret) {
		tail_payload = readl(b + AVC);
		after_vld = readl(b + MC + 0xa20) == small;
		after_pp = readl(b + MC + 0xa24) == base + LARGE_WORK;
		preflight = tail_payload == payload && after_pp &&
			    (misc28 & 1) && !picture_status(b) &&
			    !outstanding() && !readl(larb_regs);
	}
	return scan_ret || field_errors || field_post ? -EIO : 0;
}

/* Baseline 8-bit 4:2:0, no scaling lists, frame IDR only.
 * Translate the already checked shifter fields. No AVC+0x238 write.
 */
static bool fixture_ready(void __iomem *b)
{
	if (preview != 0x6742c014 || sps_body != 0xda050668 ||
	    pps != 0x68ce0232 || idr != expected_head ||
	    payload != expected_payload || width_minus1 != 19 ||
	    height_minus1 != 11 || poc_type != 2 || references != 1 ||
	    frame_bits_minus4 || sps_id || pps_id || pps_sps || groups ||
	    ref0 || ref1 || qp_offset != (u32)-8 || qs_offset ||
	    chroma_offset != (u32)-2 || first_mb || slice_type != actual_type ||
	    slice_pps || hw_init != cabac_init || idr_id != expected_id ||
	    qp_delta != expected_delta || deblock != expected_filter ||
	    picture_status(b))
		return false;
	return true;
}

static int stage_syntax(struct decoder_client *dc, void __iomem *b)
{
	u32 sps, pps_word, first, slice, last;

	if (!fixture_ready(b))
		return -EINVAL;
	sps = 1 | ((dc->frame_width - 4) << 2) |
	      (dc->poc_bits ? (dc->poc_bits - 4) << 8 : 2 << 6) |
	      (dc->ref_count << 13) | BIT(18) | (dc->direct_8x8 << 20) |
	      BIT(21);
	/* VLD checks the immutable staging prefix. Use the validated request
	 * PPS for reconstruction.
	 */
	pps_word = pps_bits();
	writel(sps, b + AVC + 0x88);
	writel(MBX | (MBY << 16), b + TOP + 0x68);
	writel(0, b + TOP + 0x100);
	writel(pps_word, b + AVC + 0x90);
	writel(0, b + AVC + 0x94);
	before_first = readl(b + AVC + 0x8c);
	first = (before_first & GENMASK(31, 17)) | first_mb;
	writel(first, b + AVC + 0x8c);
	before_slice = readl(b + AVC + 0x98);
	slice = slice_bits_reg(before_slice);
	writel(slice, b + AVC + 0x98);
	last = (qp_delta & 127) | (deblock << 7) | (((idr >> 29) & 3) << 17) |
	       (!index_gop << 19) | (cabac_init << 20);
	writel(last, b + AVC + 0x9c);
	usleep_range(baseline ? 1000 : 25, baseline ? 1200 : 50);
	sps_reg = readl(b + AVC + 0x88);
	top_size = readl(b + TOP + 0x68);
	top_depth = readl(b + TOP + 0x100);
	pps_reg = readl(b + AVC + 0x90);
	quant_reg = readl(b + AVC + 0x94);
	first_reg = readl(b + AVC + 0x8c);
	slice_reg = readl(b + AVC + 0x98);
	last_reg = readl(b + AVC + 0x9c);
	syntax_errors = (sps_reg != (sps & ~(dc->ref_count << 13))) |
			((top_size != (MBX | (MBY << 16))) << 1) |
			(!!top_depth << 2) | ((pps_reg != pps_word) << 3) |
			(!!quant_reg << 4) | ((first_reg != first) << 5) |
			((slice_reg != slice) << 6) | ((last_reg != last) << 7);
	return syntax_errors ? -EIO : 0;
}

static void __iomem *larb_regs;

/* Address portion of InitPRefList 89000..89030 and InitBRefList
 * 8b898..8b8ee. Both take byte addresses from the current DPB record.
 * Modes 1-3 only stage MC addresses. No fetch or picture.
 */
static const u16 ref_start[] = { 0x3dc, 0x45c, 0x4dc, 0xb60, 0xbe0, 0xc60 };
#define REF_WORDS (ARRAY_SIZE(ref_start) * 32)
static u32 ref_saved[REF_WORDS];

static void __iomem *ref_reg(void __iomem *b, unsigned int i)
{
	return b + MC + ref_start[i / 32] + (i % 32) * 4;
}

static unsigned int check_refs(struct decoder_client *dc, void __iomem *b,
			       u32 y)
{
	unsigned int i, errors = 0;

	for (i = 0; i < REF_WORDS; i++) {
		u32 expected = y ? plane_addr(dc, y, i) : ref_saved[i];

		if (readl(ref_reg(b, i)) != expected) {
			if (y)
				ref_mask |= BIT(i / 32);
			errors++;
		}
	}
	return errors;
}

/* H264_HAL_InitPRefList 88fa2..88ffc. AVC+228 is a separate
 * list initialization handshake. AVC+238 is never written here.
 */
REPORT(list_fetch);
REPORT(list_fetch_late);
REPORT(list_before);
REPORT(list_commands);
REPORT(list_first);
REPORT(list_done);
REPORT(list_late);
REPORT(list_busy);
REPORT(list_limit);
REPORT(list_number);
REPORT(list_errors);
REPORT(list_mv);
REPORT(list_poc);
REPORT(list_reset);
static unsigned int outstanding(void);

static int init_lists(struct decoder_client *dc, void __iomem *b)
{
	u32 val;

	list_fetch = readl(b + 0xe8);
	if (gate != 0x111 || mc_config != 6 || avc_config != 0x4600c007 ||
	    (action ? !(list_fetch & 1) || !fixture_ready(b) :
		      list_fetch != 0x411) ||
	    picture_status(b) || outstanding() || readl(larb_regs))
		return -EBUSY;
	list_before = readl(b + AVC + 0x228);
	if (list_before || refs == 4)
		return list_before ? -EBUSY : 0;
	writel(0, b + MC + 0x564);
	if (readl(b + MC + 0x564))
		return -EIO;
	list_commands++;
	writel(1, b + AVC + 0x228);
	list_first = readl(b + AVC + 0x228);
	if (readl_poll_timeout(b + AVC + 0x228, val, !(val & BIT(0)), 2, 20000))
		return -ETIMEDOUT;
	list_done = 1;
	usleep_range(baseline ? 1000 : 25, baseline ? 1200 : 50);
	list_late = readl(b + AVC + 0x228);
	list_busy = picture_status(b) | outstanding() | readl(larb_regs);
	list_fetch_late = readl(b + 0xe8);
	if (list_first & ~1U || val || list_late || list_busy ||
	    list_fetch_late != list_fetch)
		return -EIO;
	if (refs == 5)
		return 0;
	/* MaxFrameNum and current PicNum for frame pictures. */
	writel(FRAME_LIMIT, b + AVC + 0xa0);
	writel(FRAME_NUM, b + AVC + 0xa4);
	list_limit = readl(b + AVC + 0xa0);
	list_number = readl(b + AVC + 0xa4);
	return list_limit == FRAME_LIMIT && list_number == FRAME_NUM ? 0 : -EIO;
}

/* Frame entries use two MV words, one MC plane pair and one PicNum.
 * SetPRefPicListReg 892f8, SetBRefPicListReg 89c58 on UART handset.
 */
static u32 mv_word(struct decoder_client *dc, unsigned int i)
{
	struct anchor *a = anchor_at(dc, i / 32, (i % 32) / 2);

	if (!a)
		return 0;
	return a->poc | (a->long_term << 20) | ((i & 1) << 22) |
	       (dc->ref_count > 1 ? a->slot << 23 : 0);
}

static u32 number_word(struct decoder_client *dc, unsigned int i)
{
	struct anchor *a = anchor_at(dc, i / 32, i % 32);

	return a->long_term ? BIT(19) : a->number;
}

static u32 col_word(struct decoder_client *dc, unsigned int i)
{
	struct anchor *a = anchor_at(dc, 2, i / 2);

	return ((dc->pool_dma + MV_OFFSET(a->slot)) >> 4) + (i & 1) * 4;
}

static u32 col_saved[8];
static bool col_live;
static void restore_col(struct decoder_client *dc, void __iomem *b)
{
	unsigned int i;

	if (!col_live)
		return;
	for (i = 0; i < 2 * dc->depth; i++) {
		writel(col_saved[i], b + AVCMV + 0x180 + 4 * i);
		if (readl(b + AVCMV + 0x180 + 4 * i) != col_saved[i])
			mv_errors++;
	}
	col_live = false;
}

static void fill_lists(struct decoder_client *dc, void __iomem *b, u32 y)
{
	unsigned int i;

	writel(0, b + MC + 0x568);
	writel(0, b + MC + 0x56c);
	for (i = 0; i < REF_WORDS; i++) {
		writel(plane_addr(dc, y, i), ref_reg(b, i));
		ref_writes++;
	}
	for (i = 0; i < 96; i++) {
		writel(mv_word(dc, i), b + AVCMV + 4 * i);
		list_mv++;
		if (anchor_at(dc, i / 32, i % 32))
			writel(number_word(dc, i), b + AVC + 0xa8 + 4 * i);
	}
	if (bidir) {
		for (i = 0; i < 2 * dc->depth; i++) {
			col_saved[i] = readl(b + AVCMV + 0x180 + 4 * i);
			writel(col_word(dc, i), b + AVCMV + 0x180 + 4 * i);
		}
		col_live = true;
	}
	writel(last_poc, b + AVCMV + 0x204);
	writel(last_poc, b + AVCMV + 0x208);
	writel(last_poc, b + AVCMV + 0x200);
	list_poc = 3;
}

static void check_lists(struct decoder_client *dc, void __iomem *b)
{
	unsigned int i;

	for (i = 0; i < 96; i++) {
		if (anchor_at(dc, i / 32, i % 32))
			list_errors += readl(b + AVC + 0xa8 + 4 * i) !=
				       number_word(dc, i);
		list_errors += readl(b + AVCMV + i * 4) != mv_word(dc, i);
	}
	if (bidir)
		for (i = 0; i < 2 * dc->depth; i++)
			list_errors += readl(b + AVCMV + 0x180 + 4 * i) !=
				       col_word(dc, i);
	for (i = 0; i < 3; i++) {
		list_errors += readl(b + AVCMV + 0x200 + i * 4) != last_poc;
		list_errors += !!readl(b + MC + 0x564 + i * 4);
	}
	list_errors += readl(b + AVC + 0xa0) != FRAME_LIMIT;
	list_errors += readl(b + AVC + 0xa4) != FRAME_NUM;
	list_errors += !!readl(b + AVC + 0x228);
}
static void sample_bus(void);
/* UART handset only, one fixed progressive IDR, non-UFO. No caller-supplied DMA data. */
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/completion.h>
static DECLARE_COMPLETION(frame_event);
static struct iommu_domain *picture_domain;
static struct regmap *frame_clocks;
static void __iomem *frame_base;
static int frame_irq;
REPORT(armed);
REPORT(command);
REPORT(frame_irqs);
REPORT(frame_gate);
REPORT(frame_misc);
REPORT(frame_pic);
REPORT(frame_mask);
REPORT(frame_errors);
REPORT(frame_x);
REPORT(frame_y);
REPORT(frame_timeout);
REPORT(frame_acked);
REPORT(frame_quiet);
REPORT(frame_prebreak);
REPORT(frame_rearmed);
REPORT(frame_reset_misc);
REPORT(frame_reset_pic);
REPORT(frame_still);
REPORT(frame_pending);
REPORT(frame_guard);
REPORT(frame_crc);
REPORT(frame_exported);
REPORT(frame_small);
REPORT(frame_large);
REPORT(frame_mv);
REPORT(frame_aux);
REPORT(frame_bad);

static irqreturn_t picture_irq(int irq, void *data)
{
	void __iomem *b = frame_base;

	disable_irq_nosync(irq);
	frame_irqs++;
	frame_misc = readl(b + MISC + 0xa4);
	frame_pic = readl(b + AVC + 0x278);
	frame_mask = readl(b + AVC + 0x280);
	frame_errors = readl(b + AVC + 0x284);
	frame_x = readl(b + MC + 0x28);
	frame_y = readl(b + MC + 0x2c);
	complete(&frame_event);
	return IRQ_HANDLED;
}

static int single_picture(struct decoder_client *dc, void __iomem *b, u32 base)
{
	u32 i, word;
	bool pending;
	ktime_t start;

	/* The zero read is explicitly recorded. Limit this experiment to the
	 * exact v34 signature. Require full translation, no zero-based target,
	 * and the original nonzero 64K-aligned wrapper wholly in our arena.
	 */
	if (refs != 12 || !preflight || staged != 19 || mode_checks != 15 ||
	    field_errors != BIT(13) || field_post != BIT(13) ||
	    tail_zero != 7 || tail_pp != 7 || tail_fault || !tail_restore ||
	    tail_avc != (PARSED_AVC | BIT(23)) || tail_top != 0x5000500 ||
	    ready_poll != 0x201 || misc4 != 16 || misc28 != 1 || top58 != ~0U ||
	    !fixture_ready(b) || syntax_errors || list_errors || ref_errors ||
	    ref_late || ref_writes != 192 || list_commands != 1 ||
	    list_done != 1 || mask_word != 0x7fffbcb7 ||
	    mask_copy != mask_word || error_word || avc_c8 != 0xf900a03b ||
	    avc_d0 != 0x08001201 || avc_d4 != 0x00204008 ||
	    input_crc != expected_input || mapped != TOTAL / PAGE_SIZE ||
	    base < SZ_64K ||
	    ALIGN(base + SMALL_WORK, SZ_64K) - base + 0xf000 >
		    TOTAL - PAGE_SIZE ||
	    port_mmu != 511 || low_live || frame_irqs || armed || command ||
	    check_refs(dc, b, (dc->tiled ? live_ref.dma : base + REF_OFFSET)) ||
	    readl(b + MC + 0xa20) || readl(b + MC + 0xa24) != base + LARGE_WORK)
		return -EINVAL;
	for (i = 0; i < 9; i++)
		if (readl(larb_regs + 0x380 + i * 4) != 1)
			return -EIO;
	for (i = 0; i < SZ_64K; i += PAGE_SIZE)
		if (iommu_iova_to_phys(picture_domain, i + PAGE_SIZE - 1))
			return -EFAULT;
	for (i = 0; i < TOTAL; i += PAGE_SIZE)
		if (!iommu_iova_to_phys(picture_domain, base + i))
			return -EFAULT;
	writel(tail_top, b + TOP + 0x9c);
	writel(0x6680e007, b + AVC + 0x84);
	if (readl(b + AVC + 0x84) != tail_avc ||
	    readl(b + TOP + 0x9c) != tail_top || readl(b + AVC) != payload ||
	    readl(b + AVC + 0x284) || picture_status(b) || outstanding() ||
	    readl(larb_regs) ||
	    irq_get_irqchip_state(frame_irq, IRQCHIP_STATE_PENDING, &pending) ||
	    pending)
		return -EBUSY;
	/* UART handset DecStart 8b076..8b09c. Delay the shifter change until
	 * the last payload comparison. Never reuse on uncertain drain.
	 */
	if (entropy) {
		writel(1, b + AVC + 0x234);
		if (readl_poll_timeout(b + AVC + 0x25c, cabac_ready,
				       !(cabac_ready & BIT(25)), 2, 20000) ||
		    picture_status(b) || readl(b + AVC + 0x284)) {
			frame_bad = 1;
			return -EIO;
		}
	}
	armed = 1;
	enable_irq(frame_irq);
	if (READ_ONCE(frame_irqs) || picture_status(b)) {
		disable_irq(frame_irq);
		frame_bad = 1;
		return -EIO;
	}
	dma_wmb();
	command = 1;
	writel(1, b + AVC + 0x238);
	start = ktime_get();
	while (!completion_done(&frame_event) &&
	       ktime_us_delta(ktime_get(), start) < 1000)
		sample_bus();
	frame_timeout = !wait_for_completion_timeout(&frame_event,
						     msecs_to_jiffies(100));
	if (frame_timeout)
		disable_irq(frame_irq);
	synchronize_irq(frame_irq);
	if (regmap_read(frame_clocks, 0, &frame_gate))
		frame_bad = 1;
	/* mt6768/mtk_vcodec_intr.c. Require a completed picture before ack. */
	if (!frame_bad && frame_irqs == 1 && !frame_timeout &&
	    (frame_misc & BIT(16)) && !(frame_gate & BIT(4))) {
		word = readl(b + MISC + 0xa4);
		writel(word | 0x11, b + MISC + 0xa4);
		writel(readl(b + MISC + 0xa4) & ~0x10U, b + MISC + 0xa4);
		frame_acked = !(readl(b + MISC + 0xa4) & BIT(16));
	}
	if (irq_get_irqchip_state(frame_irq, IRQCHIP_STATE_PENDING, &pending) ||
	    pending)
		frame_pending = 1;
	for (i = 0; i < 2000 && frame_quiet < 8; i++) {
		if (readl(larb_regs) || outstanding())
			frame_quiet = 0;
		else
			frame_quiet++;
		udelay(2);
	}
	frame_bad |= !frame_acked || frame_pending || frame_quiet != 8 ||
		     !(frame_pic & BIT(31)) || frame_mask != 0x7fffbcb7 ||
		     (frame_mask & frame_errors) || frame_x != MBX ||
		     frame_y != MBY;
	return frame_bad ? -EIO : 0;
}

/* Called only after power-off and live translation checks. */
static int export_surface(struct decoder_client *dc, u8 *cpu, dma_addr_t dma)
{
	const u32 guards[] = { 0,
			       AUX - PAGE_SIZE,
			       SURFACE - PAGE_SIZE,
			       MOTION - PAGE_SIZE,
			       LARGE_WORK - PAGE_SIZE,
			       SMALL_WORK - PAGE_SIZE,
			       TOTAL - PAGE_SIZE };
	/* Slot padding and both ends of each allocation are checked below. */
	int i;
	u32 off = ALIGN(dma + SMALL_WORK, SZ_64K) - dma;

	for (i = 0; i < ARRAY_SIZE(guards); i++)
		if (!memchr_inv(cpu + guards[i], 0xa5, PAGE_SIZE))
			frame_guard++;
	for (i = 2; i <= dc->ref_count; i++)
		if (memchr_inv(cpu + SLOT_OFFSET(i) - PAGE_SIZE, 0xa5,
			       PAGE_SIZE) ||
		    memchr_inv(cpu + SLOT_OFFSET(i) + PICTURE, 0,
			       DPB_SPAN - PICTURE - PAGE_SIZE))
			return -EIO;
	ref_unchanged =
		dc->ref_count > 1 ?
			intact(dc, cpu) :
			!index_gop ||
				ref_crc ==
					(dc->tiled ?
						 tiled_crc(dc, &live_ref) :
						 picture_crc(dc,
							     cpu + REF_OFFSET));
	if (!ref_unchanged || frame_guard != ARRAY_SIZE(guards) ||
	    memcmp(cpu + INPUT, dc->packet + 4, FIFO_BYTES - 4) ||
	    memchr_inv(cpu + INPUT + FIFO_BYTES - 4, 0,
		       PRIOR - INPUT - FIFO_BYTES + 4) ||
	    memchr_inv(cpu + PRIOR + PICTURE, 0,
		       AUX - PAGE_SIZE - PRIOR - PICTURE) ||
	    memchr_inv(cpu + SURFACE + PICTURE, 0,
		       MOTION - PAGE_SIZE - SURFACE - PICTURE) ||
	    memchr_inv(cpu + SMALL_WORK, 0, off - SMALL_WORK) ||
	    memchr_inv(cpu + off + 0xf000, 0, TOTAL - PAGE_SIZE - off - 0xf000))
		return -EIO;
	frame_small = !!memchr_inv(cpu + off, 0, 0xf000);
	frame_large = !!memchr_inv(cpu + LARGE_WORK, 0, 0x1e000);
	frame_mv = !!memchr_inv(cpu + MOTION, 0, 20 * MV_PITCH);
	frame_aux = !!memchr_inv(cpu + AUX, 0, SZ_32K);
	timed(&check_us);
	if (dc->tiled && (memchr_inv(live_dst.uv + LUMA / 2, 0xa5, PAGE_SIZE) ||
			  memchr_inv(live_ref.uv + LUMA / 2, 0xa5, PAGE_SIZE)))
		return -EIO;
	frame_crc = (dc->tiled ? tiled_crc(dc, &live_dst) :
				 picture_crc(dc, cpu + DEST_OFFSET));
	changed = frame_crc != (dc->zero_crc ^ ~0U);
	timed(&read_us);
	return 0;
}

static int stage_refs(struct decoder_client *dc, void __iomem *b, u32 base)
{
	u32 y = (dc->tiled ? live_ref.dma : base + REF_OFFSET);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < REF_WORDS; i++)
		ref_saved[i] = readl(ref_reg(b, i));
	for (i = 0; i < REF_WORDS; i++)
		ref_initial_nonzero += !!ref_saved[i];
	if (check_refs(dc, b, 0) || picture_status(b))
		return -EBUSY;
	if (refs == 3)
		return 0;
	if (refs >= 4) {
		ret = init_lists(dc, b);
		if (ret || refs < 6)
			return ret;
		fill_lists(dc, b, y);
		check_lists(dc, b);
	} else {
		for (i = 0; i < REF_WORDS; i++) {
			writel(y + (i < 96 ? 0 : LUMA), ref_reg(b, i));
			ref_writes++;
		}
	}
	ref_errors = check_refs(dc, b, y);
	usleep_range(baseline ? 1000 : 25, baseline ? 1200 : 50);
	ref_late = check_refs(dc, b, y);
	if (refs >= 6)
		check_lists(dc, b);
	if (list_errors || ref_errors || ref_late || picture_status(b))
		ret = -EIO;
	else if (refs >= 8) {
		tail_lists = readl(b + AVC + 0x84);
		ret = stage_syntax(dc, b);
		tail_syntax = readl(b + AVC + 0x84);
		if (!ret && refs == 10)
			ret = tail_config(dc, b, base);
		else if (!ret && (refs == 9 || refs >= 11))
			ret = stage_picture(dc, b, base);
		check_lists(dc, b);
		if (list_errors)
			ret = -EIO;
	} else if (refs == 2 || refs == 7)
		ret = stage_picture(dc, b, base);
	if (ret == -EIO && !list_errors && !tail_fault) {
		ret = single_picture(dc, b, base);
		if (armed)
			return ret; /* Do not touch the live tables before break. */
	}
	ref_post = check_refs(dc, b, y);
	for (i = 0; i < REF_WORDS; i++)
		writel(ref_saved[i], ref_reg(b, i));
	restore_col(dc, b);
	ref_restore = check_refs(dc, b, 0) | mv_errors;
	return ref_restore || ref_post ? -EIO : ret;
}

/* Vendor smi_reg.h and smi_conf_dbg.h. Read-only, under LARB1 PM.
 * These are instantaneous samples, not bandwidth counters.
 */
static unsigned int outstanding(void)
{
	unsigned int i, bits = 0;

	for (i = 0; i < 9; i++) {
		u32 val = readl(larb_regs + 0x280 + i * 4);

		if (val) {
			bits |= BIT(i);
			port_peak = max(port_peak, val);
		}
	}
	return bits;
}

static void sample_bus(void)
{
	larb_busy += !!readl(larb_regs);
	larb_samples++;
	port_hits |= outstanding();
	port_samples++;
}

static void setup_h264(void __iomem *b)
{
	/* H264_HAL_ResetHW, no UFO or SYS clock writes. */
	writel(0, b + MISC + 0xf4);
	writel(0x101, b + 0x108);
	writel(2, b + MISC + 0x84);
	writel((readl(b + MISC) & 0xff400000) | 0x801ff0, b + MISC);
	readl(b + MISC);
	writel(0xfff7, b + MISC + 0xc8);
	writel(0x51e30182, b + MISC + 0xcc);
	writel(0xfffffe60, b + MISC + 0x178);
	writel(2, b + MISC + 0x84);
	writel(0, b + 0x108);
	writel(1, b + MISC + 0xec);
	writel(0x10, b + MISC + 4);
	writel(0x65ff10, b + MISC + 0x160);
}

/* Count words equal to the first, without exporting any address. */
REPORT(ref_setup);
REPORT(ref_top);
REPORT(ref_c0);
REPORT(ref_84);
REPORT(ref_after_c0);
REPORT(ref_after_84);
REPORT(ref_after_top);
REPORT(ref_idle);
REPORT(ref_closed);
REPORT(ref_opened);
REPORT(ref_mc);
REPORT(ref_fifo);
REPORT(ref_aux);
REPORT(ref_avc);
REPORT(ref_pointers);
REPORT(ref_aligned);
REPORT(ref_break);
REPORT(ref_pre_stop);

static u32 equal_refs(void __iomem *b)
{
	u32 first = readl(ref_reg(b, 0)), same = 1;
	unsigned int i;

	for (i = 1; i < REF_WORDS; i++)
		same += readl(ref_reg(b, i)) == first;
	return same;
}

/* Reopen only the three configuration fields before MC+24. No
 * pointer, barrel-shifter or picture commands. Restore in reverse.
 */
static int verify_refs(struct decoder_client *dc, void __iomem *b)
{
	u32 c0 = readl(b + 0xc0);
	u32 avc = readl(b + AVC + 0x84);
	u32 top = readl(b + TOP + 0x54);

	ref_opened = 1;
	writel(0x40000, b + 0xc0);
	ref_after_c0 = check_refs(dc, b, 0);
	writel(0x6600e007, b + AVC + 0x84);
	ref_after_84 = check_refs(dc, b, 0);
	writel(top | 1, b + TOP + 0x54);
	ref_after_top = check_refs(dc, b, 0);
	usleep_range(baseline ? 1000 : 25, baseline ? 1200 : 50);
	ref_final = check_refs(dc, b, 0);
	ref_idle = !picture_status(b) && !outstanding() && !readl(larb_regs);
	writel(top, b + TOP + 0x54);
	writel(avc, b + AVC + 0x84);
	writel(c0, b + 0xc0);
	ref_closed = readl(b + TOP + 0x54) == top &&
		     readl(b + AVC + 0x84) == avc && readl(b + 0xc0) == c0 &&
		     readl(b + 0xe8) == 0x411 && !readl(b + MISC + 0x104);
	return !ref_closed || !ref_idle || ref_final ? -EIO : 0;
}

static int fifo(struct decoder_client *dc, void __iomem *b, u32 start, u32 aux)
{
	u32 span = FIFO_BYTES;
	u32 end = start + span;
	ktime_t begin;
	int ret = 0;

	status = picture_status(b);
	fetch_before = readl(b + 0xe8);
	if (status || (fetch_before & 1) || readl(b + MISC + 0x100) ||
	    readl(b + MISC + 0x104) || readl(b + 0x108))
		return -EBUSY;
	ready = readl(b + 0xf4);
	if ((ready & BIT(15)) &&
	    readl_poll_timeout(b + 0xf4, ready, ready & 1, 2, 20000))
		return -ETIMEDOUT;

	misc_before = readl(b + MISC);
	power_before = readl(b + MISC + 0x178);
	if (setup)
		setup_h264(b);
	power_after = readl(b + MISC + 0x178);

	initial_snapshot(b);
	if (refs)
		ref_setup = equal_refs(b);
	if (default_nonzero != (BIT(20) | BIT(23)))
		return -EBUSY;
	/* H264_HAL_InitH264BarrelShift: aligned non-UFO input. */
	writel(0x40000, b + 0xc0);
	if (refs)
		ref_c0 = equal_refs(b);
	writel(0x6600e007, b + AVC + 0x84);
	if (refs)
		ref_84 = equal_refs(b);
	writel(readl(b + TOP + 0x54) | 1, b + TOP + 0x54);
	if (refs)
		ref_top = equal_refs(b);
	writel(6, b + MC + 0x24);
	if (refs)
		ref_mc = equal_refs(b);
	writel(start >> 6, b + 0xb4);
	writel(end >> 6, b + 0xb8);
	end_units = readl(b + 0xb8) - (start >> 6);
	writel(readl(b + 0xec) | BIT(28), b + 0xec);
	if (refs)
		ref_fifo = equal_refs(b);
	writel(aux, b + TOP + 0x28);
	if (refs)
		ref_aux = equal_refs(b);
	writel(1, b + AVC + 0x28c);
	writel(0, b + AVC + 0x28c);
	if (refs)
		ref_avc = equal_refs(b);

	/* H264_HAL_InitH264BarrelShifterAlign */
	ready = readl(b + 0xf4);
	if ((ready & BIT(15)) &&
	    readl_poll_timeout(b + 0xf4, ready, ready & 1, 2, 20000)) {
		ret = -ETIMEDOUT;
		goto stop;
	}
	writel(readl(b + 0x110) | 1, b + 0x110);
	writel(start, b + 0xb0);
	writel(start, b + 0xb0);
	writel(end, b + 0x110);
	writel(1, b + AVC + 0x28c);
	pre_reset = addresses(b, start, end, aux);
	if (refs)
		ref_pointers = equal_refs(b);
	writel(0x100, b + 0x108);
	writel(0, b + 0x108);
	writel(0, b + 0xcc);
	if (refs)
		ref_aligned = equal_refs(b);

	mismatch = addresses(b, start, end, aux);
	vld_config = readl(b + 0xc0);
	vld_control = readl(b + 0xec);
	avc_config = readl(b + AVC + 0x84);
	top_config = readl(b + TOP + 0x54);
	mc_config = readl(b + MC + 0x24);
	fetch_before |= readl(b + 0xe8);
	status |= picture_status(b);
	if (pre_reset || mismatch || status || fetch_before != 0x411 ||
	    power_after != 0xfffffe60 || end_units != span / 64) {
		ret = -EIO;
		goto stop;
	}
	if (larb_regs) {
		larb_before = readl(larb_regs);
		port_before = outstanding();
		if (larb_before || port_before) {
			ret = -EBUSY;
			goto stop;
		}
	}
	begin = ktime_get();
	if (action) {
		issued = 1;
		writel(BIT(20), b + 0x8c);
		fetch_first = readl(b + 0xe8);
		if (larb_regs)
			sample_bus();
		ret = readl_poll_timeout(b + 0xe8, fetch_after,
					 (fetch_after & 1) &&
						 fetch_after != fetch_before,
					 2, 20000);
	} else {
		if (larb_regs) {
			unsigned int sample;

			for (sample = 0; sample < 2001; sample++)
				sample_bus();
		}
		if (refs)
			ret = stage_refs(dc, b, start - INPUT);
		else if (layout)
			ret = stage_picture(dc, b, start - INPUT);
		else
			usleep_range(baseline ? 1000 : 25,
				     baseline ? 1200 : 50);
		fetch_after = readl(b + 0xe8);
	}
	elapsed_us = ktime_us_delta(ktime_get(), begin);
	if (!ret && action >= 2) {
		if (refs >= 8)
			tail_fetch = readl(b + AVC + 0x84);
		writel(BIT(23), b + 0x8c);
		writel(0, b + AVC + 0x28c);
		preview = readl(b + AVC);
		if (action == 5 && preview == 0x6742c014) {
			fields(dc, b);
			if (weight_fault) {
				ret = -EIO;
				goto stop;
			}
			if (refs >= 8)
				tail_parsed = readl(b + AVC + 0x84);
			if (refs)
				ret = stage_refs(dc, b, start - INPUT);
			else if (syntax)
				ret = stage_syntax(dc, b);
			if (!ret && layout == 3 && !refs) {
				if (payload != 0x118a0002 ||
				    width_minus1 != 19 || height_minus1 != 11 ||
				    idr != 0x6588843a || slice_type != 7 ||
				    picture_status(b))
					ret = -EIO;
				else
					ret = stage_picture(dc, b,
							    start - INPUT);
			}
		}
	}
stop:
	if (refs && !armed)
		ref_pre_stop = equal_refs(b);
	if (!armed)
		status |= picture_status(b);
	else if (!frame_acked || frame_quiet != 8)
		frame_bad = 1;
	if (armed) {
		unsigned int i;

		/* The hardware clears ACTIVE and CKEN_ENG at frame done.
		 * Both belong to the still powered domain. Restore only
		 * their enable votes through the existing SET register.
		 */
		if (frame_bad || frame_gate != 1 || frame_irqs != 1 ||
		    regmap_read(frame_clocks, 0, &frame_prebreak) ||
		    frame_prebreak != 1)
			return -EBUSY;
		for (i = 0; i < 32; i++) {
			if (outstanding() || readl(larb_regs))
				return -EBUSY;
			frame_still++;
			udelay(2);
		}
		if (regmap_write(frame_clocks, 0, BIT(8) | BIT(4)) ||
		    regmap_read(frame_clocks, 0, &frame_rearmed) ||
		    frame_rearmed != gate)
			return -EIO;
	}
	/* Fresh MISC break acknowledgment before the vendor PM reset.
	 * Keep all mappings until a verified drain, including on timeout.
	 */
	writel(1, b + MISC + 0x100);
	if (readl_poll_timeout(b + MISC + 0x104, ack, (ack & 0x11) == 0x11, 5,
			       20000))
		return -ETIMEDOUT;
	if (larb_regs) {
		port_at_ack = outstanding();
		larb_at_ack = readl(larb_regs);
	}
	if (armed && (frame_bad || port_at_ack || larb_at_ack))
		return -EBUSY;
	if (armed) {
		unsigned int i;

		for (i = 0; i < REF_WORDS; i++)
			writel(ref_saved[i], ref_reg(b, i));
		restore_col(dc, b);
		ref_restore = check_refs(dc, b, 0) | mv_errors;
	}
	reset_snapshot(b, false);
	if (refs)
		ref_break = equal_refs(b);
	writel(1, b + 0x108);
	writel(0, b + 0x108);
	frame_reset_misc = readl(b + MISC + 0xa4);
	frame_reset_pic = readl(b + AVC + 0x278);
	if (armed && frame_acked && !frame_bad && frame_misc == BIT(16) &&
	    frame_reset_misc == 1 && frame_reset_pic == 1)
		ack_latch = 1;
	ack_post = readl(b + MISC + 0x104);
	fetch_reset = readl(b + 0xe8);
	if (larb_regs) {
		larb_after = readl(larb_regs);
		port_after = outstanding();
		if (larb_after || port_after)
			ret = -EBUSY;
	}
	status |= picture_status(b);
	if (!ack_post && fetch_reset == 0x411 && !status && !port_at_ack &&
	    !larb_at_ack && !port_after && !larb_after) {
		unsigned int i;

		reset_snapshot(b, true);
		/* Restore TOP+28 and picture address fields after a clean
		 * break only. Never replay a VLD pointer command here.
		 */
		for (i = 0; i < ARRAY_SIZE(reset_regs); i++) {
			bool picture = i < staged && (BIT(i) & PICTURE_ADDR);

			if (i == TOP_WORK || picture ||
			    (survey == 1 && scans && i == 14)) {
				writel(defaults[i], b + reset_regs[i]);
				clean_count++;
				if (readl(b + reset_regs[i]) != defaults[i])
					clean_errors |= BIT(i);
			}
		}
		for (i = 0; i < ARRAY_SIZE(reset_regs); i++)
			if (readl(b + reset_regs[i]) != defaults[i])
				clean_delta |= BIT(i);
		status |= picture_status(b);
		clean_bus = outstanding() | readl(larb_regs);
		if (refs >= 4)
			list_reset = readl(b + AVC + 0x228);
		if (refs &&
		    (ref_writes || refs == 3 || refs == 4 || refs == 5)) {
			u32 y = (dc->tiled ? live_ref.dma :
					     start - INPUT + REF_OFFSET);
			u32 first = readl(ref_reg(b, 0));

			ref_cfg_reset = readl(b + MC + 0x24);

			for (i = 0; i < REF_WORDS; i++) {
				u32 val = readl(ref_reg(b, i));

				ref_reset_equal += val == first;
				ref_reset_nonzero += !!val;
				ref_reset_delta += val != ref_saved[i];
				ref_reset_unstable += val !=
						      readl(ref_reg(b, i));
				ref_reset_staged += val == plane_addr(dc, y, i);
			}
			if (clean_errors || clean_bus || clean_delta ||
			    status || ref_reset_staged || ref_reset_unstable ||
			    verify_refs(dc, b))
				clean_errors |= BIT(31);
			for (i = 0; i < ARRAY_SIZE(reset_regs); i++)
				if (readl(b + reset_regs[i]) != defaults[i])
					clean_delta |= BIT(i);
			clean_bus |= outstanding() | readl(larb_regs);
			status |= picture_status(b);
		}
		if (ref_final || clean_errors || clean_bus || clean_delta ||
		    status)
			ret = -EIO;
	} else {
		ret = -EBUSY;
	}
	return ret;
}

static const bool encoder;
/* Shared by the two single-engine temporary diagnostics. */
/* Direct LARB PM mode. Keep common powered to read its clamp while
 * the codec is off. No protection or power register writes in this monitor.
 */
static bool isolate;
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

static int verify_stop(struct device *larb, struct iommu_domain *dom,
		       dma_addr_t dma, size_t size)
{
	unsigned int i;

	if (power_sample(&power_stop) || power_stop != 0xc1112)
		return -EIO;
	if (baseline)
		usleep_range(5000, 6000);
	if (power_sample(&power_late) || power_late != power_stop ||
	    !pm_runtime_suspended(larb) ||
	    atomic_read(&larb->power.usage_count))
		return -EBUSY;
	for (i = 0; i < size; i += PAGE_SIZE) {
		phys_addr_t phys = iommu_iova_to_phys(dom, dma + i);

		if (!phys || !IS_ALIGNED(phys, PAGE_SIZE) ||
		    iommu_iova_to_phys(dom, dma + i + PAGE_SIZE - 1) !=
			    phys + PAGE_SIZE - 1)
			return -EFAULT;
		live_pages++;
	}
	if (!baseline &&
	    (power_sample(&power_late) || power_late != power_stop ||
	     !pm_runtime_suspended(larb) ||
	     atomic_read(&larb->power.usage_count)))
		return -EBUSY;
	cycles++;
	isolated = 1;
	return 0;
}

#include "codec-owner.h"

/* VENC owns the lock. The VDEC symbol dependency pins its lifetime.
 * Never issue another job on either engine after an uncertain drain.
 */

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

static int fifo_probe(struct decoder_client *dc, struct platform_device *pdev);
static int guarded_probe(struct decoder_client *dc);
static int isolated_probe(struct decoder_client *dc)
{
	int ret = rephone_codec_enter();

	if (ret)
		return ret;
	ret = guarded_probe(dc);
	rephone_codec_leave(retained);
	return ret;
}

static int guarded_probe(struct decoder_client *dc)
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path(encoder ? "/soc/video-codec@17020000" :
					       "/soc/video-codec@16020000");
	struct device_node *sp __free(device_node) =
		of_find_node_by_path("/soc/smi@14002000");
	struct platform_device *pdev, *common;
	void *group;
	int ret = -ENODEV;

	if (!np || !sp ||
	    !of_device_is_compatible(np,
				     encoder ? "mediatek,mt6768-vcodec-enc" :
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
		ret = fifo_probe(dc, pdev);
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

static unsigned int allocations;
static int fifo_probe(struct decoder_client *dc, struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iommu_fwspec *spec = dev_iommu_fwspec_get(dev);
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/soc/memory-controller@16010000");
	struct platform_device *larb;
	struct irq_data *data;
	struct regmap *gates;
	const char *serial;
	void __iomem *base;
	dma_addr_t dma;
	u8 *cpu;
	u32 before, skip = action >= 3 && action <= 5 ? 4 : 0;
	int i, irq, ret = -EIO;

	if (index_gop > 1023 || refs != 12 || !isolate || survey ||
	    layout != 3 || syntax != 1 || configure != 1 || setup != 1 ||
	    action != 5 || !of_machine_is_compatible("gigaset,rephone") ||
	    of_property_read_string(of_root, "serial-number", &serial) ||
	    strcmp(serial, "REPHONE_UART") || !res ||
	    res->start != 0x16020000 || resource_size(res) != SZ_64K || !dom ||
	    dom->type != IOMMU_DOMAIN_DMA || !spec || spec->num_ids != 9 ||
	    !np || PAGE_SIZE != SZ_4K || !dev->coherent_dma_mask ||
	    dev->coherent_dma_mask > DMA_BIT_MASK(32))
		return -ENODEV;
	for (i = 0; i < 9; i++)
		if (spec->ids[i] != 0x20 + i)
			return -EINVAL;
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	data = irq_get_irq_data(irq);
	if (!data || !data->parent_data ||
	    irq_get_trigger_type(irq) != IRQ_TYPE_LEVEL_LOW)
		return -EINVAL;
	hwirq = irqd_to_hwirq(data);
	gic = irqd_to_hwirq(data->parent_data);
	if (hwirq != 246 || gic != 278)
		return -EINVAL;
	base = engine_base;
	if (IS_ERR(base))
		return PTR_ERR(base);
	gates = decoder_syscon(dev->of_node, np);
	if (IS_ERR(gates))
		return PTR_ERR(gates);
	larb = of_find_device_by_node(np);
	if (!larb)
		return -ENODEV;
	supplier_users = atomic_read(&larb->dev.power.usage_count);
	if (!larb->dev.driver ||
	    strcmp(larb->dev.driver->name, "mtk-smi-larb") ||
	    (isolate ?
		     (supplier_users || !pm_runtime_suspended(&larb->dev)) :
		     (supplier_users != 1 || !pm_runtime_active(&larb->dev)))) {
		ret = -EBUSY;
		goto out;
	}
	{
		struct resource *lr =
			platform_get_resource(larb, IORESOURCE_MEM, 0);

		if (!lr || lr->start != 0x16010000 || resource_size(lr) < SZ_4K)
			goto out;
		larb_regs = devm_ioremap(dev, lr->start, SZ_4K);
		if (!larb_regs)
			goto out;
	}
	phase = ktime_get_ns();
	if (!dc->pool) {
		dc->arena = dma_alloc_noncontiguous(
			dev, TOTAL, DMA_BIDIRECTIONAL, GFP_KERNEL, 0);
		if (dc->arena) {
			dc->pool_dma = sg_dma_address(dc->arena->sgl);
			if (dc->arena->nents == 1 &&
			    sg_dma_len(dc->arena->sgl) >= TOTAL)
				dc->pool = dma_vmap_noncontiguous(dev, TOTAL,
								  dc->arena);
			if (!dc->pool) {
				dma_free_noncontiguous(dev, TOTAL, dc->arena,
						       DMA_BIDIRECTIONAL);
				dc->arena = NULL;
			} else {
				dma_sync_sgtable_for_cpu(dev, dc->arena,
							 DMA_BIDIRECTIONAL);
				invalidate_kernel_vmap_range(dc->pool, TOTAL);
				allocations++;
			}
		}
	}
	cpu = dc->pool;
	dma = dc->pool_dma;
	if (!cpu) {
		ret = -ENOMEM;
		goto out;
	}
	if (!IS_ALIGNED(dma, PAGE_SIZE) || dma > DMA_BIT_MASK(32) - (TOTAL - 1))
		goto release;
	for (i = 0; i < TOTAL; i += PAGE_SIZE) {
		phys_addr_t phys = iommu_iova_to_phys(dom, dma + i);

		if (!phys || !IS_ALIGNED(phys, PAGE_SIZE) ||
		    iommu_iova_to_phys(dom, dma + i + PAGE_SIZE - 1) !=
			    phys + PAGE_SIZE - 1)
			goto release;
		mapped++;
	}
	timed(&map_us);
	if (dc->ref_count > 1) {
		if (!intact(dc, cpu))
			goto release;
		timed(&ref_us);
		clear_work(dc, cpu);
	} else if (index_gop) {
		ref_crc = dc->tiled ? tiled_crc(dc, &live_ref) :
				      picture_crc(dc, cpu + REF_OFFSET);
		if (ref_crc != dc->last_crc)
			goto release;
		timed(&ref_us);
		memset(cpu, 0, REF_OFFSET);
		memset(cpu + REF_OFFSET + PICTURE, 0,
		       TOTAL - REF_OFFSET - PICTURE);
	} else {
		memset(cpu, 0, TOTAL);
	}
	memset(cpu, 0xa5, PAGE_SIZE);
	memset(cpu + AUX - PAGE_SIZE, 0xa5, PAGE_SIZE);
	memset(cpu + SURFACE - PAGE_SIZE, 0xa5, PAGE_SIZE);
	if (layout) {
		memset(cpu + MOTION - PAGE_SIZE, 0xa5, PAGE_SIZE);
		memset(cpu + LARGE_WORK - PAGE_SIZE, 0xa5, PAGE_SIZE);
		memset(cpu + SMALL_WORK - PAGE_SIZE, 0xa5, PAGE_SIZE);
		if (survey)
			memset(cpu + ALTERNATE - PAGE_SIZE, 0xa5, PAGE_SIZE);
		memset(cpu + TOTAL - PAGE_SIZE, 0xa5, PAGE_SIZE);
	}
	timed(&clear_us);
	memcpy(cpu + INPUT, dc->packet + skip, FIFO_BYTES - skip);
	input_crc = crc32_le(~0U, cpu + INPUT, FIFO_BYTES) ^ ~0U;
	/* The destination was just zeroed. Compute its zero CRC once
	 * per pool geometry and reuse the known pattern.
	 */
	if (baseline || !dc->zero_valid)
		dc->zero_crc = crc32_le(~0U, cpu + DEST_OFFSET, PICTURE);
	dc->zero_valid = true;
	before = dc->zero_crc;
	timed(&prepare_us);
	frame_irq = irq;
	frame_base = base;
	frame_clocks = gates;
	picture_domain = dom;
	ret = request_irq(irq, picture_irq, IRQF_NO_AUTOEN, "rephone-vdec-fifo",
			  dev);
	if (ret)
		goto release;
	/* Exclusive IRQ. The last free_irq clears this descriptor flag. */
	irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
	ret = check_mask(irq);
	if (ret)
		goto free;
	if (isolate &&
	    (power_sample(&power_initial) || power_initial != 0xc1112)) {
		ret = -EBUSY;
		goto free;
	}
	ret = codec_resume(&larb->dev);
	if (ret < 0)
		goto free;
	ret = regmap_read(gates, 0, &gate);
	if (isolate && (power_sample(&power_active) || power_active != 0x3000d))
		ret = -EIO;
	if (!ret && refs == 12) {
		/* Gen2 SMI translation and bank, independent of MC readback.
		 * Check all pages covering a zero-based wrapper, without
		 * installing, changing or removing any low mapping.
		 */
		for (i = 0; i < 9; i++)
			if (readl(larb_regs + 0x380 + i * 4) == 1)
				port_mmu |= BIT(i);
		for (i = 0; i < SZ_64K; i += PAGE_SIZE)
			if (iommu_iova_to_phys(dom, i) ||
			    iommu_iova_to_phys(dom, i + PAGE_SIZE - 1))
				low_live |= BIT(i / PAGE_SIZE);
		if (port_mmu != 0x1ff || low_live)
			ret = -EIO;
	}
	timed(&wake_us);
	flush_kernel_vmap_range(cpu, TOTAL);
	dma_sync_sgtable_for_device(dev, dc->arena, DMA_BIDIRECTIONAL);
	dma_wmb();
	handovers++;
	timed(&to_device_us);
	if (!ret && (gate & 0x111) == 0x111)
		ret = fifo(dc, base, dma + INPUT, dma + AUX);
	else
		ret = -EIO;
	timed(&run_us);
	if (regmap_read(gates, 0, &gate_post) || check_mask(irq))
		ret = -EIO;
	if ((issued || list_commands || ref_writes || ref_opened) &&
	    ((list_commands &&
	      (!list_done || list_late || list_busy || list_reset)) ||
	     frame_bad || tail_fault || ref_restore || ref_final ||
	     (ack & 0x11) != 0x11 || ack_post || fetch_reset != 0x411 ||
	     port_at_ack || larb_at_ack || larb_after || port_after ||
	     clean_errors || clean_bus || clean_delta || status || interrupts ||
	     mask_checks != 2)) {
		/* No reuse after uncertain drain. Only reboot the temporary system. */
		__module_get(THIS_MODULE);
		retained = 1;
		failure = ret ? -ret : EIO;
		return 0;
	}
	if (codec_suspend(&larb->dev) < 0 ||
	    (isolate && verify_stop(&larb->dev, dom, dma, TOTAL))) {
		ret = -EIO;
		if (isolate &&
		    (issued || list_commands || ref_writes || ref_opened)) {
			__module_get(THIS_MODULE);
			retained = 1;
			failure = EIO;
			return 0;
		}
	}
	dma_rmb();
	timed(&stop_us);
	dma_sync_sgtable_for_cpu(dev, dc->arena, DMA_BIDIRECTIONAL);
	invalidate_kernel_vmap_range(cpu, TOTAL);
	returns++;
	timed(&to_cpu_us);
	changed = !baseline ||
		  before != crc32_le(~0U, cpu + DEST_OFFSET, PICTURE);
	if (!ret && command && !frame_bad && isolated && changed)
		ret = export_surface(dc, cpu, dma);
free:
	free_irq(irq, dev);
release:
out:
	platform_device_put(larb);
	failure = -ret;
	return 0;
}

static void reset_picture(void)
{
	hwirq = 0;
	gic = 0;
	gate = 0;
	gate_post = 0;
	mapped = 0;
	input_crc = 0;
	changed = 0;
	mask_checks = 0;
	interrupts = 0;
	failure = 0;
	supplier_users = 0;
	ready = 0;
	mismatch = 0;
	pre_reset = 0;
	nonzero = 0;
	vld_config = 0;
	vld_control = 0;
	avc_config = 0;
	top_config = 0;
	mc_config = 0;
	misc_before = 0;
	power_before = 0;
	power_after = 0;
	setup = 0;
	end_units = 0;
	short_units = 0;
	padded_units = 0;
	cancelled = 0;
	layout = 0;
	staged = 0;
	survey = 0;
	configure = 0;
	refs = 0;
	ref_writes = 0;
	ref_mask = 0;
	ref_errors = 0;
	ref_late = 0;
	ref_post = 0;
	ref_restore = 0;
	ref_final = 0;
	ref_initial_nonzero = 0;
	ref_reset_nonzero = 0;
	ref_reset_delta = 0;
	ref_reset_unstable = 0;
	ref_reset_staged = 0;
	ref_rewrite = 0;
	ref_reset_equal = 0;
	ref_cfg_reset = 0;
	mask_word = 0;
	mask_copy = 0;
	error_word = 0;
	top_word = 0;
	avc_c8 = 0;
	avc_d0 = 0;
	avc_d4 = 0;
	avc_d0_first = 0;
	avc_b4 = 0;
	avc_b8 = 0;
	scans = 0;
	baseline_changes = 0;
	pp_changes = 0;
	pp_restore = 0;
	pp_exact = 0;
	vld_changes = 0;
	vld_restore = 0;
	vld_first = 0;
	vld_exact = 0;
	scan_status = 0;
	reset_nonzero = 0;
	reset_same = 0;
	reset_other = 0;
	reset_count = 0;
	clean_errors = 0;
	clean_bus = 0;
	clean_count = 0;
	clean_delta = 0;
	default_nonzero = 0;
	default_delta = 0;
	field_errors = 0;
	field_post = 0;
	aux_matches = 0;
	aux_zero = 0;
	aux_shift = 0;
	aux_low_diff = 0;
	aux_high_diff = 0;
	aux_equal = 0;
	mode_checks = 0;
	syntax = 0;
	sps_reg = 0;
	top_size = 0;
	top_depth = 0;
	pps_reg = 0;
	quant_reg = 0;
	first_reg = 0;
	slice_reg = 0;
	last_reg = 0;
	syntax_errors = 0;
	before_first = 0;
	before_slice = 0;
	checked_bytes = 0;
	shifter_crc = 0;
	shifter_us = 0;
	refill_status = 0;
	larb_before = 0;
	larb_after = 0;
	larb_busy = 0;
	larb_samples = 0;
	port_hits = 0;
	port_before = 0;
	port_after = 0;
	port_peak = 0;
	port_samples = 0;
	refill_hits = 0;
	refill_first = 0;
	refill_last = 0;
	port_on_cancel = 0;
	port_at_ack = 0;
	larb_at_ack = 0;
	paired = 0;
	paired_zero = 0;
	fetch_first = 0;
	sps_body = 0;
	tick = 0;
	scale = 0;
	sps_tail = 0;
	next_prefix = 0;
	pps = 0;
	pps_tail = 0;
	idr = 0;
	payload = 0;
	sps_id = 0;
	frame_bits_minus4 = 0;
	poc_type = 0;
	references = 0;
	width_minus1 = 0;
	height_minus1 = 0;
	pps_id = 0;
	pps_sps = 0;
	groups = 0;
	ref0 = 0;
	ref1 = 0;
	qp_offset = 0;
	qs_offset = 0;
	chroma_offset = 0;
	first_mb = 0;
	slice_type = 0;
	slice_pps = 0;
	idr_id = 0;
	qp_delta = 0;
	deblock = 0;
	fetch_before = 0;
	fetch_after = 0;
	fetch_reset = 0;
	preview = 0;
	elapsed_us = 0;
	ack = 0;
	ack_post = 0;
	status = 0;
	issued = 0;
	index_gop = 0;
	ref_crc = 0;
	ref_unchanged = 0;
	masked_at_stop = 0;
	pending_at_stop = 0;
	active_at_stop = 0;
	ack_latch = 0;
	tail_fetch = 0;
	tail_parsed = 0;
	tail_lists = 0;
	tail_syntax = 0;
	tail_before = 0;
	tail_restored_avc = 0;
	tail_top = 0;
	tail_top_saved = 0;
	tail_avc = 0;
	tail_late = 0;
	tail_restore = 0;
	tail_samples = 0;
	tail_vld = 0;
	tail_zero = 0;
	tail_pp = 0;
	tail_fault = 0;
	port_mmu = 0;
	low_live = 0;
	ready_poll = 0;
	misc28 = 0;
	misc4 = 0;
	top58 = 0;
	tail_payload = 0;
	after_vld = 0;
	after_pp = 0;
	preflight = 0;
	list_fetch = 0;
	list_fetch_late = 0;
	list_before = 0;
	list_commands = 0;
	list_first = 0;
	list_done = 0;
	list_late = 0;
	list_busy = 0;
	list_limit = 0;
	list_number = 0;
	list_errors = 0;
	list_mv = 0;
	list_poc = 0;
	list_reset = 0;
	armed = 0;
	command = 0;
	frame_irqs = 0;
	frame_gate = 0;
	frame_misc = 0;
	frame_pic = 0;
	frame_mask = 0;
	frame_errors = 0;
	frame_x = 0;
	frame_y = 0;
	frame_timeout = 0;
	frame_acked = 0;
	frame_quiet = 0;
	frame_prebreak = 0;
	frame_rearmed = 0;
	frame_reset_misc = 0;
	frame_reset_pic = 0;
	frame_still = 0;
	frame_pending = 0;
	frame_guard = 0;
	frame_crc = 0;
	frame_exported = 0;
	frame_small = 0;
	frame_large = 0;
	frame_mv = 0;
	frame_aux = 0;
	frame_bad = 0;
	ref_setup = 0;
	ref_top = 0;
	ref_c0 = 0;
	ref_84 = 0;
	ref_after_c0 = 0;
	ref_after_84 = 0;
	ref_after_top = 0;
	ref_idle = 0;
	ref_closed = 0;
	ref_opened = 0;
	ref_mc = 0;
	ref_fifo = 0;
	ref_aux = 0;
	ref_avc = 0;
	ref_pointers = 0;
	ref_aligned = 0;
	ref_break = 0;
	ref_pre_stop = 0;
	power_initial = 0;
	power_active = 0;
	power_stop = 0;
	power_late = 0;
	live_pages = 0;
	isolated = 0;
	action = 5;
	layout = 3;
	setup = syntax = configure = 1;
	refs = 12;
	isolate = true;
	reinit_completion(&frame_event);
}

/* One scheduled engine with per-file reference and mapping ownership.
 * Keep userspace mappings independent of the retained-DMA failure path.
 */
static bool poisoned;
#define COUNT(name) static unsigned int name
COUNT(jobs);
module_param_cb(jobs, &read_count, &jobs, 0400);
COUNT(predicted);
COUNT(slot0);
COUNT(slot1);
COUNT(releases);
COUNT(freed);
COUNT(rejected);
COUNT(hw_errors);
COUNT(masked_raw);
COUNT(completions);
COUNT(checked_refs);
COUNT(opens);
COUNT(missing_controls);

static void free_pool(struct decoder_client *dc)
{
	struct device *dev = &engine->dev;
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	unsigned int i;

	dc->have_reference = false;
	dc->zero_valid = false;

	if (!dc->pool || retained)
		return;
	dma_vunmap_noncontiguous(dev, dc->pool);
	dma_free_noncontiguous(dev, TOTAL, dc->arena, DMA_BIDIRECTIONAL);
	dc->arena = NULL;
	dc->pool = NULL;
	freed++;
	unmapped = 0;
	for (i = 0; dom && i < TOTAL; i += PAGE_SIZE)
		if (!iommu_iova_to_phys(dom, dc->pool_dma + i))
			unmapped++;
	if (unmapped != TOTAL / PAGE_SIZE)
		hw_errors++;
	else
		released_pages += unmapped;
}

/* MM21 luma tiles are 16x32, interleaved chroma tiles 16x16. */
static void copy_i420(struct decoder_client *dc, u8 *dst, const u8 *src)
{
	unsigned int x, y, j, stride = LINE_BYTES;

	if (stride != VW)
		for (y = 0; y < DISPLAY_H * 3 / 2; y++)
			memset(dst + y * stride + VW, 0, stride - VW);
	for (y = 0; y < DISPLAY_H; y++)
		for (x = 0; x < VW; x += 16)
			memcpy(dst + y * stride + x,
			       src + (y / 32) * (VW * 32) + x * 32 +
				       (y % 32) * 16,
			       16);
	for (y = 0; y < DISPLAY_H / 2; y++)
		for (x = 0; x < VW; x += 16) {
			const u8 *uv = src + LUMA + (y / 16) * (VW * 16) +
				       x * 16 + (y % 16) * 16;
			if (dc->nv12) {
				memcpy(dst + (DISPLAY_H + y) * stride + x, uv,
				       16);
				continue;
			}
			for (j = 0; j < 8; j++) {
				dst[VISIBLE + y * (VW / 2) + x / 2 + j] =
					uv[2 * j];
				dst[(5 * VISIBLE / 4) + y * (VW / 2) + x / 2 +
				    j] = uv[2 * j + 1];
			}
		}
}

/* Fixed negotiated parameter sets only. Never accept userspace addresses.
 * The VLD parser needs SPS/PPS before the first slice NAL.
 */
static const u8 prefix[] = { 0,	   0,	 0,    1,    0x67, 0x42, 0xc0, 0x14,
			     0xda, 0x05, 0x06, 0x68, 0x40, 0,	 0,    3,
			     0,	   0x40, 0,    0,    0x0c, 0x83, 0xc5, 0x0a,
			     0xa8, 0,	 0,    0,    1,	   0x68, 0xce, 0x02,
			     0x32, 0xc8, 0,    0,    1 };

static const struct v4l2_ctrl_h264_sps supported_sps = {
	.profile_idc = 66,
	.constraint_set_flags = 3,
	.level_idc = 20,
	.chroma_format_idc = 1,
	.pic_order_cnt_type = 2,
	.max_num_ref_frames = 1,
	.pic_width_in_mbs_minus1 = 19,
	.pic_height_in_map_units_minus1 = 11,
	.flags = V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY |
		 V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE,
};
static const struct v4l2_ctrl_h264_pps supported_pps = {
	.pic_init_qp_minus26 = -8,
	.chroma_qp_index_offset = -2,
	.second_chroma_qp_index_offset = -2,
	.flags = V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT,
};

/* Bounded RBSP preflight, leaving the VLD input untouched. */
struct slice_reader {
	const u8 *nal;
	unsigned int bit, limit;
	bool invalid;
};

static unsigned int slice_bits(struct slice_reader *r, unsigned int n)
{
	unsigned int v = 0;

	if (r->bit + n > r->limit) {
		r->invalid = true;
		return 0;
	}
	while (n--) {
		v = (v << 1) | ((r->nal[r->bit / 8] >> (7 - r->bit % 8)) & 1);
		r->bit++;
	}
	return v;
}

static unsigned int slice_ue(struct slice_reader *r)
{
	unsigned int zeros = 0;

	while (!slice_bits(r, 1)) {
		if (++zeros > 8) {
			r->invalid = true;
			return 0;
		}
	}
	return (1U << zeros) - 1 + slice_bits(r, zeros);
}

static int short_index(struct decoder_client *dc, u32 num)
{
	u32 j;

	for (j = 0; j < dc->depth; j++)
		if (!dc->dpb[j].long_term && dc->dpb[j].number == num)
			return j;
	return -EINVAL;
}

static int modify_list(struct decoder_client *dc, struct slice_reader *r,
		       u32 bank, u32 count)
{
	u32 pred = FRAME_NUM, pos = 0, *list = order[bank];

	if (!slice_bits(r, 1))
		return 0;
	for (;;) {
		u32 code = slice_ue(r), diff, j;
		int idx;

		if (code == 3)
			return 0;
		if (code > 1 || pos >= count || r->invalid)
			return -EINVAL;
		diff = slice_ue(r) + 1;
		if (diff > FRAME_LIMIT)
			return -EINVAL;
		pred = (code ? pred + diff : pred - diff) & (FRAME_LIMIT - 1);
		idx = short_index(dc, pred);
		if (idx < 0)
			return -EINVAL;
		/* Insert, removing the later duplicate or dropping the tail. */
		for (j = pos; j + 1 < count && list[j] != idx; j++)
			;
		for (; j > pos; j--)
			list[j] = list[j - 1];
		list[pos++] = idx;
		changes++;
	}
}

/* Validate every signed value before the VLD is allowed to consume the
 * table. The packed syntax stays in the FIFO, including escape bytes.
 */
static bool weight_value(struct slice_reader *r)
{
	u32 code = slice_ue(r);

	/* se(v) in [-128,127] excludes code 255 (+128). */
	return !r->invalid && code <= 256 && code != 255;
}

static int read_weights(struct slice_reader *r)
{
	struct slice_reader peek = *r;
	u32 bank, i, j;

	weight_start = r->bit;
	weight_head = slice_bits(&peek, 32);
	if (slice_ue(r) > 7 || slice_ue(r) > 7)
		return -EINVAL;
	for (bank = 0; bank <= bidir; bank++) {
		u32 count = bank ? active_l1 : active_l0;

		for (i = 0; i < count; i++) {
			if (slice_bits(r, 1)) {
				if (!weight_value(r) || !weight_value(r))
					return -EINVAL;
				luma_entries++;
			}
			if (slice_bits(r, 1)) {
				for (j = 0; j < 4; j++)
					if (!weight_value(r))
						return -EINVAL;
				chroma_entries++;
			}
		}
	}
	weight_end = r->bit;
	peek = *r;
	weight_next = slice_bits(&peek, 32);
	if (r->invalid || peek.invalid)
		return -EINVAL;
	return 0;
}

static int reference_fields(struct decoder_client *dc, struct slice_reader *r,
			    bool idr_pic)
{
	u32 start;
	bool adaptive = false;

	mark_long = false;
	remove_mask = changes = active_l0 = active_l1 = 0;
	memset(order, 0xff, sizeof(order));
	default_lists(dc);
	weight_end = weight_start = 0;
	if (!idr_pic) {
		spatial = bidir && slice_bits(r, 1);
		active_l0 = default_l0;
		active_l1 = bidir;
		if (slice_bits(r, 1)) {
			active_l0 = 1 + slice_ue(r);
			if (bidir)
				active_l1 = 1 + slice_ue(r);
		}
		if (active_l0 > (!bidir && explicit_p ? 6 : dc->depth) ||
		    active_l1 > dc->depth ||
		    modify_list(dc, r, bidir ? 1 : 0, active_l0) ||
		    (bidir && modify_list(dc, r, 2, active_l1)))
			return -EINVAL;
	}
	if (!idr_pic) {
		u32 j;

		for (j = 0; j < active_l0; j++)
			if (order[bidir ? 1 : 0][j] >= dc->depth)
				return -EINVAL;
		for (j = 0; j < active_l1; j++)
			if (order[2][j] >= dc->depth)
				return -EINVAL;
		if ((bidir ? explicit_b : explicit_p) && read_weights(r))
			return -EINVAL;
	}
	start = r->bit;
	if (idr_pic) {
		if (slice_bits(r, 1))
			return -EINVAL;
		mark_long = slice_bits(r, 1);
		if (mark_long && (profile_idc != 66 || dc->ref_count != 1))
			return -EINVAL;
	} else if (nal_priority) {
		adaptive = slice_bits(r, 1);
		if (adaptive) {
			u32 op;
			bool allow_zero = false;

			while ((op = slice_ue(r))) {
				u32 diff;
				int idx;

				if (op != 1 &&
				    (profile_idc != 66 || dc->ref_count != 1 ||
				     dc->depth != 1))
					return -EINVAL;
				if (mark_long)
					return -EINVAL;
				if (op == 2) {
					if (remove_mask ||
					    !dc->dpb[0].long_term ||
					    slice_ue(r))
						return -EINVAL;
					remove_mask = 1;
					continue;
				}
				if (op == 4) {
					if (allow_zero || !remove_mask ||
					    slice_ue(r) != 1)
						return -EINVAL;
					allow_zero = true;
					continue;
				}
				if (op == 6) {
					if (!allow_zero || slice_ue(r))
						return -EINVAL;
					mark_long = true;
					continue;
				}
				diff = 1 + slice_ue(r);
				idx = short_index(dc,
						  (FRAME_NUM - diff) &
							  (FRAME_LIMIT - 1));

				if (op != 1 || diff > FRAME_LIMIT || idx < 0 ||
				    (remove_mask & BIT(idx)))
					return -EINVAL;
				remove_mask |= BIT(idx);
			}
			if (dc->depth - hweight32(remove_mask) >= dc->ref_count)
				return -EINVAL;
		} else if (dc->depth == dc->ref_count) {
			if (dc->dpb[dc->depth - 1].long_term)
				return -EINVAL;
			remove_mask = BIT(dc->depth - 1);
		}
	}
	last_remove = remove_mask;
	last_l0 = active_l0;
	last_l1 = active_l1;
	last_priority = nal_priority;
	if (r->invalid || request_mark != r->bit - start)
		return -EINVAL;
	if (adaptive && !dc->dpb[0].long_term)
		mmco1 += hweight32(remove_mask);
	return 0;
}

static int slice_header(struct decoder_client *dc, const u8 *nal,
			unsigned int n, unsigned int id, unsigned int size,
			u32 *start_mb)
{
	u8 rbsp[144];
	struct slice_reader r = { .nal = rbsp };
	unsigned int code, i, bytes = 0;
	int delta;

	for (i = 0; i < size && bytes < sizeof(rbsp); i++) {
		if (i >= 2 && !nal[i - 2] && !nal[i - 1] && nal[i] == 3) {
			if (i + 1 == size || nal[i + 1] > 3)
				return -EINVAL;
			continue;
		}
		rbsp[bytes++] = nal[i];
	}
	r.limit = bytes * 8;
	if (slice_bits(&r, 8) != (!n ? 0x65 : 1 | (nal_priority << 5)))
		return -EINVAL;
	/* first_mb_in_slice may exceed the small syntax fields' UE limit. */
	code = 0;
	while (!slice_bits(&r, 1))
		if (++code > 13)
			return -EINVAL;
	*start_mb = BIT(code) - 1 + slice_bits(&r, code);
	if (r.invalid || *start_mb >= (MBX + 1) * (MBY + 1))
		return -EINVAL;
	actual_type = slice_ue(&r);
	if (actual_type > 9 ||
	    actual_type % 5 != (!n    ? 2 :
				bidir ? 1 :
					0) ||
	    slice_ue(&r) || slice_bits(&r, dc->frame_width) != FRAME_NUM)
		return -EINVAL;
	if (n ? !!id : slice_ue(&r) != id)
		return -EINVAL;
	skip_header = r.bit;
	if (slice_bits(&r, dc->poc_bits) != request_lsb)
		return -EINVAL;
	if (reference_fields(dc, &r, !n))
		return -EINVAL;
	skip_header = r.bit - skip_header;
	cabac_init = entropy && n ? slice_ue(&r) : 0;
	if (cabac_init > 2)
		return -EINVAL;
	code = slice_ue(&r);
	delta = code & 1 ? (int)(code + 1) / 2 : -(int)(code / 2);
	if (26 + initial_qp + delta < 1 || 26 + initial_qp + delta > 51)
		return -EINVAL;
	expected_filter = filter_present ? slice_ue(&r) : 0;
	if (expected_filter > 1 || (filter_present && !expected_filter &&
				    (slice_ue(&r) || slice_ue(&r))))
		return -EINVAL;
	expected_id = id;
	expected_delta = delta;
	header_bits = r.bit;
	expected_head = get_unaligned_be32(rbsp);
	/* The hardware initialiser consumes alignment_one_bit. Check
	 * every alignment bit without moving the preflight payload.
	 */
	if (entropy) {
		struct slice_reader check = r;

		while (check.bit & 7)
			if (!slice_bits(&check, 1))
				return -EINVAL;
	}
	if (!*start_mb)
		expected_payload = slice_bits(&r, 32);
	return r.invalid || header_bits > 1024 ? -EINVAL : 0;
}

REPORT(multi_jobs);
REPORT(extra_slices);
static u32 picture_slices;

/* Retain subsequent start codes in the VLD FIFO. Validate all headers
 * before DMA. Parse slice zero last to leave the hardware preflight
 * state, including the first payload word, pointing at that slice.
 * Bound multi-slice to progressive one-reference Baseline I/P for now.
 */
static int picture_headers(struct decoder_client *dc, u8 *nal, u32 size, u32 n,
			   u32 id, bool annex_b)
{
	u32 i, end = size, next = (MBX + 1) * (MBY + 1), mb;

	picture_slices = 1;
	for (i = size - 1; i >= 2; i--) {
		u32 start;

		if (nal[i - 2] || nal[i - 1] || nal[i] > 2)
			continue;
		if (!annex_b || nal[i] != 1 || profile_idc != 66 ||
		    dc->ref_count != 1 || bidir || entropy ||
		    request_mark != (n ? 1 : 2) || ++picture_slices > 64 ||
		    end < i + 1 + 6)
			return -EINVAL;
		start = i - 2;
		if (start && !nal[start - 1])
			start--;
		if (start < 6 ||
		    slice_header(dc, nal + i + 1, n, id, end - i - 1, &mb) ||
		    !mb || mb >= next || mark_long || changes)
			return -EINVAL;
		next = mb;
		end = start;
		i = start;
	}
	if (slice_header(dc, nal, n, id, end, &mb) || mb ||
	    (picture_slices > 1 && (mark_long || changes)))
		return -EINVAL;
	return 0;
}

static int parse_job(struct decoder_client *dc, struct vb2_buffer *src,
		     struct vb2_buffer *dst, const struct v4l2_ctrl_h264_sps *s,
		     const struct v4l2_ctrl_h264_pps *p,
		     const struct v4l2_ctrl_h264_decode_params *d)
{
	unsigned int i, active = 0;
	unsigned int n = d->flags == V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC ?
				 0 :
				 dc->previous_num + 1;
	unsigned int size = vb2_get_plane_payload(src, 0);
	u8 *nal = dc->packet + sizeof(prefix);
	const u8 *input = vb2_plane_vaddr(src, 0);
	u32 skip = 0;

	struct v4l2_ctrl_h264_pps allowed = supported_pps;
	struct v4l2_ctrl_h264_sps sequence = supported_sps;

	sequence.pic_width_in_mbs_minus1 = MBX;
	sequence.pic_height_in_map_units_minus1 = MBY;
	sps_flags = s->flags | (s->constraint_set_flags << 16);
	pps_flags = p->flags;
	pps_offsets = (u8)p->chroma_qp_index_offset |
		      ((u8)p->second_chroma_qp_index_offset << 8);
	stream_level = s->level_idc;
	if (stream_level < 10 || stream_level > 52)
		return -EINVAL;
	sequence.level_idc = stream_level;
	/* Rephone VENC all-intra stream. No predicted references at this width. */
	if (s->profile_idc == 66 && s->max_num_ref_frames == 1 &&
	    s->log2_max_frame_num_minus4 == 12 && !s->pic_order_cnt_type &&
	    s->log2_max_pic_order_cnt_lsb_minus4 == 12 && !n &&
	    d->flags == V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC) {
		sequence.pic_order_cnt_type = 0;
		sequence.log2_max_pic_order_cnt_lsb_minus4 = 12;
	} else if (s->log2_max_frame_num_minus4 &&
		   (s->profile_idc != 66 || s->log2_max_frame_num_minus4 > 11))
		return -EINVAL;
	if (n &&
	    (dc->frame_width != 4 + s->log2_max_frame_num_minus4 ||
	     dc->direct_8x8 !=
		     !!(s->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE)))
		return -EINVAL;
	dc->frame_width = 4 + s->log2_max_frame_num_minus4;
	dc->direct_8x8 = !!(s->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE);
	sequence.log2_max_frame_num_minus4 = s->log2_max_frame_num_minus4;
	if (!dc->direct_8x8 && s->profile_idc == 66)
		sequence.flags &= ~V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE;
	if (s->profile_idc == 66 && s->constraint_set_flags == 1)
		sequence.constraint_set_flags = 1;
	filter_present =
		!!(p->flags &
		   V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT);
	if (!filter_present)
		allowed.flags &=
			~V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT;
	chroma_qp = p->chroma_qp_index_offset;
	second_qp = p->second_chroma_qp_index_offset;
	if (abs(chroma_qp) > 12 || abs(second_qp) > 12)
		return -EINVAL;
	allowed.chroma_qp_index_offset = chroma_qp;
	allowed.second_chroma_qp_index_offset = second_qp;
	explicit_p = explicit_b = implicit_weight = false;
	if (s->profile_idc == 77 || s->profile_idc == 100) {
		explicit_p = !!(p->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED);
		if (explicit_p)
			allowed.flags |= V4L2_H264_PPS_FLAG_WEIGHTED_PRED;
	}
	request_sps = s->max_num_ref_frames | (s->pic_order_cnt_type << 8) |
		      (s->log2_max_pic_order_cnt_lsb_minus4 << 16);
	request_pps = p->flags |
		      (p->num_ref_idx_l0_default_active_minus1 << 16);
	if (s->max_num_ref_frames >= 2 && s->max_num_ref_frames <= 4 &&
	    (s->profile_idc == 77 || s->profile_idc == 100)) {
		sequence.max_num_ref_frames = s->max_num_ref_frames;
		if (p->num_ref_idx_l0_default_active_minus1 > 3)
			return -EINVAL;
		allowed.num_ref_idx_l0_default_active_minus1 =
			p->num_ref_idx_l0_default_active_minus1;
		if (!s->pic_order_cnt_type &&
		    s->log2_max_pic_order_cnt_lsb_minus4 <= 2) {
			explicit_b = p->weighted_bipred_idc == 1;
			if (explicit_b)
				allowed.weighted_bipred_idc = 1;
			implicit_weight = p->weighted_bipred_idc == 2;
			if (implicit_weight)
				allowed.weighted_bipred_idc = 2;
			sequence.pic_order_cnt_type = 0;
			sequence.log2_max_pic_order_cnt_lsb_minus4 =
				s->log2_max_pic_order_cnt_lsb_minus4;
		}
	}
	/* Keep the allocated DMA layout invariant until free. */
	if (dc->pool &&
	    (dc->ref_count != sequence.max_num_ref_frames ||
	     dc->poc_bits !=
		     (sequence.pic_order_cnt_type ?
			      0 :
			      4 + sequence.log2_max_pic_order_cnt_lsb_minus4)))
		return -EINVAL;
	default_l0 = 1 + allowed.num_ref_idx_l0_default_active_minus1;
	dc->ref_count = sequence.max_num_ref_frames;
	dc->poc_bits = sequence.pic_order_cnt_type ?
			       0 :
			       4 + sequence.log2_max_pic_order_cnt_lsb_minus4;
	profile_idc = s->profile_idc;
	entropy = p->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE;
	transform8 = p->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE;
	if (profile_idc == 77 || profile_idc == 100) {
		sequence.profile_idc = profile_idc;
		sequence.constraint_set_flags = profile_idc == 100 ? 0 : 2;
		if (entropy)
			allowed.flags |= V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE;
		if (profile_idc == 100 && transform8)
			allowed.flags |= V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE;
	}
	initial_qp = allowed.pic_init_qp_minus26 = p->pic_init_qp_minus26;
	last_poc = d->top_field_order_cnt;
	reject_flags = d->flags;
	reject_size = size;
	reject_step = 1;
	if ((n && dc->previous_profile != profile_idc) ||
	    dc->coded_height != VH || memcmp(s, &sequence, sizeof(*s)))
		return -EINVAL;
	reject_step++;
	if (initial_qp < -26 || initial_qp > 25 ||
	    memcmp(p, &allowed, sizeof(*p)))
		return -EINVAL;
	reject_step++;
	request_frame = d->frame_num;
	request_lsb = d->pic_order_cnt_lsb;
	request_bits = d->pic_order_cnt_bit_size;
	request_mark = d->dec_ref_pic_marking_bit_size;
	nal_priority = d->nal_ref_idc;
	bidir = !!(d->flags & V4L2_H264_DECODE_PARAM_FLAG_BFRAME);
	dc->depth = n ? dc->saved_depth : 0;
	if (n > 1023 || (n && (!dc->have_reference || !dc->depth)) ||
	    d->frame_num !=
		    (n ? (dc->dpb[0].number + 1) & (FRAME_LIMIT - 1) : 0) ||
	    d->flags != (!n    ? V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC :
			 bidir ? V4L2_H264_DECODE_PARAM_FLAG_BFRAME :
				 V4L2_H264_DECODE_PARAM_FLAG_PFRAME) ||
	    (bidir ? nal_priority > 2 :
	     !n	   ? nal_priority != 3 :
		     nal_priority < 1 || nal_priority > 3) ||
	    d->idr_pic_id > 63 || d->slice_group_change_cycle ||
	    d->delta_pic_order_cnt_bottom || d->delta_pic_order_cnt0 ||
	    d->delta_pic_order_cnt1 || size < 12 ||
	    size > vb2_plane_size(src, 0) ||
	    (!dc->tiled && vb2_plane_size(dst, 0) < CAPTURE_BYTES) ||
	    size > FIFO_BYTES - sizeof(prefix) - 384)
		return -EINVAL;
	reject_step = 30;
	if (request_bits != dc->poc_bits ||
	    last_poc != d->bottom_field_order_cnt || (last_poc & 1) ||
	    last_poc > 4094 || (!n && last_poc) ||
	    request_lsb != (last_poc & (BIT(dc->poc_bits) - 1)) ||
	    (!dc->poc_bits && last_poc != 2 * n))
		return -EINVAL;
	if (dc->depth && dc->poc_bits &&
	    abs((int)last_poc - (int)dc->dpb[0].poc) >= BIT(dc->poc_bits - 1))
		return -EINVAL;
	if (bidir) {
		bool past = false, future = false;

		for (i = 0; i < dc->depth; i++) {
			past |= last_poc > dc->dpb[i].poc;
			future |= last_poc < dc->dpb[i].poc;
			if (last_poc == dc->dpb[i].poc)
				return -EINVAL;
		}
		if (!dc->poc_bits || !past || !future)
			return -EINVAL;
	} else {
		for (i = 0; i < dc->depth; i++)
			if (last_poc <= dc->dpb[i].poc)
				return -EINVAL;
	}
	reject_step = 4;
	request_dpb = 0;
	for (i = 0; i < ARRAY_SIZE(d->dpb); i++) {
		const struct v4l2_h264_dpb_entry *e = &d->dpb[i];
		unsigned int j;
		struct anchor *a;

		if (!e->flags)
			continue;
		request_dpb++;
		request_entry = e->flags | (e->fields << 8);
		last_pic_num = e->pic_num;
		last_ref_frame = e->frame_num;
		last_ref_poc = e->top_field_order_cnt;
		if ((e->flags & ~V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM) !=
			    (V4L2_H264_DPB_ENTRY_FLAG_ACTIVE |
			     V4L2_H264_DPB_ENTRY_FLAG_VALID) ||
		    e->fields != V4L2_H264_FRAME_REF)
			return -EINVAL;
		for (j = 0; j < dc->depth; j++)
			if (e->reference_ts == dc->dpb[j].stamp)
				break;
		if (j == dc->depth || (active & BIT(j)))
			return -EINVAL;
		a = dc->dpb + j;
		if (!!(e->flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM) !=
			    a->long_term ||
		    e->frame_num != (a->long_term ? 0 : a->number) ||
		    e->pic_num != (a->long_term ?
					   0 :
					   a->number - (a->number > FRAME_NUM ?
								FRAME_LIMIT :
								0U)) ||
		    e->top_field_order_cnt != a->poc ||
		    e->bottom_field_order_cnt != a->poc ||
		    src->timestamp == a->stamp || dst->index == a->capture)
			return -EINVAL;
		active |= BIT(j);
	}
	reject_step++;
	if (active != BIT(dc->depth) - 1)
		return -EINVAL;
	memset(dc->packet, 0, FIFO_BYTES);
	memcpy(dc->packet, prefix, sizeof(prefix));
	/* Keep legacy prefix-free single-NAL requests working. */
	if (!input[0] && !input[1]) {
		skip = input[2] == 1 ? 3 : 4;
		if (skip == 4 && (input[2] || input[3] != 1))
			return -EINVAL;
	}
	size -= skip;
	memcpy(nal, input + skip, size);
	reject_step++;
	if (picture_headers(dc, nal, size, n, d->idr_pic_id, skip != 0) ||
	    (nal_priority &&
	     dc->depth - hweight32(remove_mask) >= dc->ref_count))
		return -EINVAL;
	expected_input = crc32_le(~0U, dc->packet + 4, FIFO_BYTES - 4);
	expected_input = crc32_le(expected_input, (const u8[4]) { 0 }, 4) ^ ~0U;
	index_gop = n;
	for (dc->slot = 0; dc->slot <= dc->ref_count; dc->slot++) {
		for (i = 0; i < dc->depth && dc->dpb[i].slot != dc->slot; i++)
			;
		if (i == dc->depth)
			break;
	}
	if (dc->slot > dc->ref_count)
		return -EINVAL;
	return 0;
}

static void unpin_surface(struct direct_surface *v)
{
	unsigned int i;

	if (v->mapped)
		dma_unmap_sgtable(&engine->dev, &v->alias, DMA_BIDIRECTIONAL,
				  DMA_ATTR_SKIP_CPU_SYNC);
	if (v->allocated)
		sg_free_table(&v->alias);
	for (i = 0; i < 2; i++) {
		if (v->pin[i]) {
			dma_buf_put(v->pin[i]);
			tiled_puts++;
		}
	}
	*v = (struct direct_surface){};
}

/* MM21 has two independently exportable planes. The MC range registers
 * describe one linear DMA interval. Alias exactly those coherent pages
 * in plane order, then check every translation before enabling clocks.
 */
static int pin_surface(struct decoder_client *dc, struct vb2_buffer *vb,
		       struct direct_surface *v)
{
	struct device *dev = &engine->dev;
	struct iommu_domain *dom = iommu_get_domain_for_dev(dev);
	u32 sizes[] = { PAGE_ALIGN(LUMA), PAGE_ALIGN(LUMA / 2 + PAGE_SIZE) };
	u32 span = sizes[0] + sizes[1], offset = sizes[0] - LUMA;
	unsigned int i, n = 0, count = span / PAGE_SIZE;
	u32 alias_bytes = 0;
	struct page **pages;
	dma_addr_t base;
	struct scatterlist *sg;
	int ret = -EINVAL;

	if (!dom || !vb || vb->memory != VB2_MEMORY_MMAP || vb->num_planes != 2)
		return -EINVAL;
	pages = kvmalloc_array(count, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return -ENOMEM;
	for (i = 0; i < 2; i++) {
		dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, i);
		void *cpu = vb2_plane_vaddr(vb, i);
		struct sg_table sgt;
		struct sg_page_iter it;
		unsigned int start = n;

		ret = -EINVAL;
		if (!addr || !cpu || !IS_ALIGNED(addr, PAGE_SIZE) ||
		    PAGE_ALIGN(vb2_plane_size(vb, i)) < sizes[i])
			goto fail;
		v->pin[i] = vb->vb2_queue->mem_ops->get_dmabuf(
			vb, vb->planes[i].mem_priv, O_RDWR);
		if (IS_ERR_OR_NULL(v->pin[i])) {
			v->pin[i] = NULL;
			ret = -ENOMEM;
			goto fail;
		}
		tiled_pins++;
		ret = dma_get_sgtable(dev, &sgt, cpu, addr,
				      PAGE_ALIGN(vb2_plane_size(vb, i)));
		if (ret)
			goto fail;
		for_each_sgtable_page(&sgt, &it, 0) {
			if (n - start == sizes[i] / PAGE_SIZE)
				break;
			pages[n++] = sg_page_iter_page(&it);
		}
		sg_free_table(&sgt);
		if (n - start != sizes[i] / PAGE_SIZE) {
			ret = -EIO;
			goto fail;
		}
	}
	ret = sg_alloc_table_from_pages(&v->alias, pages, count, 0, span,
					GFP_KERNEL);
	if (ret)
		goto fail;
	v->allocated = true;
	ret = dma_map_sgtable(dev, &v->alias, DMA_BIDIRECTIONAL,
			      DMA_ATTR_SKIP_CPU_SYNC);
	if (ret)
		goto fail;
	v->mapped = true;
	ret = -EIO;
	base = sg_dma_address(v->alias.sgl);
	if (!base || base > U32_MAX - span || !IS_ALIGNED(base, PAGE_SIZE))
		goto fail;
	/* Segment limits can split an otherwise contiguous IOVA range. */
	for_each_sgtable_dma_sg(&v->alias, sg, i) {
		if (sg_dma_address(sg) != base + alias_bytes ||
		    sg_dma_len(sg) > span - alias_bytes)
			goto fail;
		alias_bytes += sg_dma_len(sg);
	}
	if (alias_bytes != span)
		goto fail;
	for (i = 0; i < count; i++) {
		if (iommu_iova_to_phys(dom, base + i * PAGE_SIZE) !=
		    page_to_phys(pages[i]))
			goto fail;
	}
	v->dma = base + offset;
	v->cpu = vb2_plane_vaddr(vb, 0) + offset;
	v->uv = vb2_plane_vaddr(vb, 1);
	kvfree(pages);
	return 0;
fail:
	kvfree(pages);
	unpin_surface(v);
	return ret;
}

static int direct_job(struct decoder_client *dc, struct vb2_buffer *dst,
		      bool *submitted)
{
	int ret;

	if (dc->ref_count != 1 || profile_idc != 66 || bidir || dc->depth > 1)
		return -EINVAL;
	ret = pin_surface(dc, dst, &live_dst);
	if (ret)
		return ret;
	memset(live_dst.uv + LUMA / 2, 0xa5, PAGE_SIZE);
	if (dc->depth) {
		ret = pin_surface(
			dc, vb2_get_buffer(dst->vb2_queue, dc->dpb[0].capture),
			&live_ref);
		if (ret || live_ref.cpu == live_dst.cpu) {
			ret = -EINVAL;
			goto out;
		}
	} else {
		live_ref = live_dst;
		live_ref.pin[0] = live_ref.pin[1] = NULL;
	}
	dma_wmb();
	*submitted = true;
	ret = isolated_probe(dc);
	dma_rmb();
	if (retained)
		return -EIO;
out:
	if (live_ref.pin[0])
		unpin_surface(&live_ref);
	else
		live_ref = (struct direct_surface){};
	unpin_surface(&live_dst);
	return ret;
}

static int session_job(struct decoder_client *dc, struct vb2_buffer *src,
		       struct vb2_buffer *dst,
		       const struct v4l2_ctrl_h264_sps *s,
		       const struct v4l2_ctrl_h264_pps *p,
		       const struct v4l2_ctrl_h264_decode_params *d)
{
	bool submitted = !dc->tiled;
	int ret;

	if (poisoned || retained)
		return -EIO;
	reset_picture();
	ret = parse_job(dc, src, dst, s, p, d);
	if (ret) {
		rejected++;
		return ret;
	}
	u64 start = ktime_get_ns();

	ret = dc->tiled ? direct_job(dc, dst, &submitted) : isolated_probe(dc);
	if (!submitted) {
		dc->have_reference = false;
		rejected++;
		return ret;
	}
	engine_us += (ktime_get_ns() - start) / 1000;
	start = ktime_get_ns();
	if (ret || failure || retained || !isolated ||
	    live_pages != TOTAL / PAGE_SIZE || !command || frame_bad ||
	    frame_irqs != 1 || frame_timeout || frame_guard != 7 ||
	    !ref_unchanged || !changed ||
	    frame_errors & ~(entropy ? 0x4008U : 8U) || !masked_at_stop ||
	    active_at_stop || pending_at_stop || frame_misc != BIT(16) ||
	    frame_pic != 0x80000001 || !ack_latch || !ref_closed || !ref_idle ||
	    frame_gate != 1 || gate_post != 0x111 || frame_rearmed != 0x111 ||
	    frame_reset_pic != 1 || frame_reset_misc != 1) {
		hw_errors++;
		poisoned = true;
		return -EIO;
	}
	if (frame_errors & BIT(14))
		cabac_bit14++;
	if (frame_errors)
		masked_raw++;
	if (index_gop) {
		predicted++;
		checked_refs++;
	}
	if (dc->slot)
		slot1++;
	else
		slot0++;
	if (dc->tiled)
		tiled_jobs++;
	else
		copy_i420(dc, vb2_plane_vaddr(dst, 0), dc->pool + DEST_OFFSET);
	frame_exported = CAPTURE_BYTES;
	if (audit_coded && !dc->tiled)
		coded_crc = crc32_le(coded_crc, vb2_plane_vaddr(dst, 0),
				     CAPTURE_BYTES);
	coded_w = VW;
	coded_h = VH;
	coded_bytes += CAPTURE_BYTES;
	export_us += (ktime_get_ns() - start) / 1000;
	dc->last_crc = frame_crc;
	if (header_bits < 32)
		header_mask_lo |= BIT(header_bits);
	else if (header_bits < 64)
		header_mask_hi |= BIT(header_bits - 32);
	else if (header_bits < 96)
		header_mask_ext |= BIT(header_bits - 64);
	header_crc = crc32_le(header_crc, (const u8 *)&header_bits,
			      sizeof(header_bits));
	longest_header = max(longest_header, header_bits);
	if (!index_gop) {
		idrs++;
		alternate_ids += !!idr_id;
	}
	{
		u32 k, out = 1,
		       words[14] = { last_poc, nal_priority, active_l0,
				     active_l1 };

		for (k = 0; k < active_l0; k++)
			words[k < 4 ? 4 + k : 8 + k] =
				anchor_at(dc, bidir ? 1 : 0, k)->poc;
		for (k = 0; k < active_l1; k++)
			words[8 + k] = anchor_at(dc, 2, k)->poc;
		list_crc = crc32_le(list_crc, (const u8 *)words,
				    (explicit_p || explicit_b) ?
					    sizeof(words) :
					    12 * sizeof(u32));
		list_changes += changes;
		max_depth = max(max_depth, dc->depth);
		max_l0 = max(max_l0, active_l0);
		max_l1 = max(max_l1, active_l1);
		if (dc->depth >= 2)
			second_checks++;
		if (active_l0 == 2)
			two_l0++;
		if (bidir) {
			temporal_jobs += !spatial;
			weighted_jobs += implicit_weight;
			b_jobs++;
			ref_b += !!nal_priority;
			between++;
		}
		if (nal_priority) {
			struct anchor next[4] = {
				{ .stamp = src->timestamp,
				  .slot = dc->slot,
				  .capture = dst->index,
				  .long_term = mark_long,
				  .number = FRAME_NUM,
				  .poc = last_poc,
				  .crc = frame_crc,
				  .mv_crc =
					  dc->ref_count > 1 ?
						  crc32_le(
							  ~0U,
							  dc->pool +
								  MV_OFFSET(
									  dc->slot),
							  MV_PITCH) :
						  0 }
			};

			if (dc->depth && dc->poc_bits &&
			    (dc->dpb[0].poc >> dc->poc_bits) !=
				    (last_poc >> dc->poc_bits))
				poc_wrap++;
			for (k = 0; k < dc->depth; k++)
				if (!(remove_mask & BIT(k)))
					next[out++] = dc->dpb[k];
			if (dc->depth && dc->dpb[0].long_term) {
				long_jobs++;
				if (remove_mask & 1)
					mark2++;
			}
			if (dc->depth && mark_long)
				mark6++;
			memcpy(dc->dpb, next, sizeof(next));
			dc->saved_depth = out;
			if (index_gop && !FRAME_NUM)
				wraps++;
		}
	}
	order_crc =
		crc32_le(order_crc, (const u8 *)&last_poc, sizeof(last_poc));
	max_slice = max(max_slice, reject_size);
	peak_gop = max(peak_gop, index_gop + 1);
	dc->previous_profile = profile_idc;
	if (entropy) {
		cabac_jobs++;
		if (index_gop)
			init_mask |= BIT(cabac_init);
	}
	if (transform8)
		transform_jobs++;
	dc->previous_num = index_gop;

	dc->have_reference = true;
	if (picture_slices > 1) {
		multi_jobs++;
		extra_slices += picture_slices - 1;
	}
	jobs++;
	return 0;
}
/* GPL-2.0-only. Queue lifecycle adapted from the local venc-m2m.c.
 * Request lifecycle follows rc5 visl and hantro (90b08177e463).
 */
static struct media_device media;
static struct v4l2_device video = { .name = "rephone-vdec" };
static struct v4l2_m2m_dev *scheduler;

static atomic_t allocated_clients = ATOMIC_INIT(0);
static DEFINE_MUTEX(engine_lock);
static DEFINE_MUTEX(queue_lock);
static DEFINE_MUTEX(client_lock);
static unsigned int opened;
static bool sleeping;
REPORT(peak_clients);
REPORT(switches);
static u32 last_serial;

static const u32 required_ids[] = { V4L2_CID_STATELESS_H264_SPS,
				    V4L2_CID_STATELESS_H264_PPS,
				    V4L2_CID_STATELESS_H264_DECODE_PARAMS };

static int validate_request(struct media_request *req)
{
	struct v4l2_ctrl_handler *hdl;
	struct media_request_object *obj;
	struct decoder_client *c = NULL;
	int i;

	list_for_each_entry(obj, &req->objects, list) {
		struct vb2_buffer *vb;

		if (!vb2_request_object_is_buffer(obj))
			continue;
		vb = container_of(obj, struct vb2_buffer, req_obj);
		if (c || !V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
			return -EINVAL;
		c = vb2_get_drv_priv(vb->vb2_queue);
	}
	if (!c)
		return -EINVAL;
	hdl = v4l2_ctrl_request_hdl_find(req, &c->controls);
	if (!hdl)
		goto missing;
	for (i = 1; i < ARRAY_SIZE(required_ids); i++)
		if (!v4l2_ctrl_request_hdl_ctrl_find(hdl, required_ids[i]))
			break;
	v4l2_ctrl_request_hdl_put(hdl);
	if (i == ARRAY_SIZE(required_ids))
		return vb2_request_validate(req);
missing:
	missing_controls++;
	return -ENOENT;
}
static const struct media_device_ops media_ops = {
	.req_validate = validate_request,
	.req_queue = v4l2_m2m_request_queue,
};

static int query(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "rephone-vdec");
	strscpy(cap->card, "Rephone stateless H264");
	strscpy(cap->bus_info, media.bus_info);
	return 0;
}
static int enumerate(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index > 2 * !V4L2_TYPE_IS_OUTPUT(f->type))
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		f->pixelformat = V4L2_PIX_FMT_H264_SLICE;
		f->flags = V4L2_FMT_FLAG_COMPRESSED;
	} else {
		f->pixelformat = f->index == 2 ? V4L2_PIX_FMT_MM21 :
				 f->index      ? V4L2_PIX_FMT_YUV420 :
						 V4L2_PIX_FMT_NV12;
	}
	return 0;
}
static int sizes(struct file *file, void *priv, struct v4l2_frmsizeenum *f)
{
	if (f->index || (f->pixel_format != V4L2_PIX_FMT_H264_SLICE &&
			 f->pixel_format != V4L2_PIX_FMT_MM21 &&
			 f->pixel_format != V4L2_PIX_FMT_NV12 &&
			 f->pixel_format != V4L2_PIX_FMT_YUV420))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise = (struct v4l2_frmsize_stepwise){
		.min_width = 160,
		.max_width = 1920,
		.step_width = 16,
		.min_height = 128,
		.max_height = 1088,
		.step_height = 16,
	};
	return 0;
}
static int format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct decoder_client *c = container_of(file_to_v4l2_fh(file),
						struct decoder_client, handle);
	bool out = V4L2_TYPE_IS_OUTPUT(f->type);
	u32 w = out ? ALIGN(clamp_t(u32, f->fmt.pix_mp.width, 160, 1920), 16) :
		      c->coded.w;
	u32 h = out ? ALIGN(clamp_t(u32, f->fmt.pix_mp.height, 128, 1088), 16) :
		      c->coded.h;
	bool direct = !out && f->fmt.pix_mp.pixelformat == V4L2_PIX_FMT_MM21;
	u32 pitch = f->fmt.pix_mp.pixelformat == V4L2_PIX_FMT_YUV420 ?
			    w :
			    ALIGN(w, 64);

	struct v4l2_pix_format_mplane *mp = &f->fmt.pix_mp;
	u32 y = w * ALIGN(h, 32);

	*mp = (struct v4l2_pix_format_mplane){
		.width = w, .height = direct ? ALIGN(h, 32) : h, .field = V4L2_FIELD_NONE,
		.pixelformat = out ? V4L2_PIX_FMT_H264_SLICE : direct ? V4L2_PIX_FMT_MM21 :
			(mp->pixelformat == V4L2_PIX_FMT_YUV420 ?
			 V4L2_PIX_FMT_YUV420 : V4L2_PIX_FMT_NV12),
		.num_planes = direct ? 2 : 1,
		.plane_fmt[0] = {
			.bytesperline = out ? 0 : direct ? w : pitch,
			.sizeimage = out ? FIFO_FOR(w) :
				direct ? PAGE_ALIGN(y) : pitch * h * 3 / 2,
		},
		.plane_fmt[1] = {
			.bytesperline = direct ? w : 0,
			.sizeimage = direct ? y / 2 + PAGE_SIZE : 0,
		},
		.colorspace = out && f->fmt.pix_mp.colorspace &&
			f->fmt.pix_mp.colorspace <= V4L2_COLORSPACE_DCI_P3 ?
			f->fmt.pix_mp.colorspace : c->colorspace,
		.ycbcr_enc = out ? f->fmt.pix_mp.ycbcr_enc : c->ycbcr_enc,
		.quantization = out ? f->fmt.pix_mp.quantization : c->quantization,
		.xfer_func = out ? f->fmt.pix_mp.xfer_func : c->xfer_func,
	};
	return 0;
}
static int set_format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct decoder_client *c = container_of(file_to_v4l2_fh(file),
						struct decoder_client, handle);
	struct vb2_queue *q = v4l2_m2m_get_vq(c->handle.m2m_ctx, f->type);

	if (vb2_is_busy(q))
		return -EBUSY;
	format(file, priv, f);
	if (!V4L2_TYPE_IS_OUTPUT(f->type)) {
		c->tiled = f->fmt.pix_mp.pixelformat == V4L2_PIX_FMT_MM21;
		c->nv12 = f->fmt.pix_mp.pixelformat == V4L2_PIX_FMT_NV12;
		return 0;
	}
	if (vb2_is_busy(v4l2_m2m_get_dst_vq(c->handle.m2m_ctx)) || poisoned ||
	    retained)
		return -EBUSY;
	if (c->pool) {
		mutex_lock(&engine_lock);
		free_pool(c);
		mutex_unlock(&engine_lock);
		if (c->pool || hw_errors)
			return -EIO;
		size_changes++;
	}
	c->saved_depth = c->depth = 0;
	c->xfer_func = f->fmt.pix_mp.xfer_func;
	c->quantization = f->fmt.pix_mp.quantization;
	c->ycbcr_enc = f->fmt.pix_mp.ycbcr_enc;
	c->colorspace = f->fmt.pix_mp.colorspace;
	c->coded.w = f->fmt.pix_mp.width;
	c->coded_height = c->coded.h = f->fmt.pix_mp.height;
	return 0;
}
static int get_output(struct file *file, void *priv, struct v4l2_format *f)
{
	struct decoder_client *c = container_of(file_to_v4l2_fh(file),
						struct decoder_client, handle);

	f->fmt.pix_mp.xfer_func = c->xfer_func;
	f->fmt.pix_mp.quantization = c->quantization;
	f->fmt.pix_mp.ycbcr_enc = c->ycbcr_enc;
	f->fmt.pix_mp.colorspace = c->colorspace;
	f->fmt.pix_mp.width = c->coded.w;
	f->fmt.pix_mp.height = c->coded_height;
	return format(file, priv, f);
}
static int get_capture(struct file *file, void *priv, struct v4l2_format *f)
{
	struct decoder_client *c = container_of(file_to_v4l2_fh(file),
						struct decoder_client, handle);

	f->fmt.pix_mp.pixelformat = c->tiled ? V4L2_PIX_FMT_MM21 :
				    c->nv12  ? V4L2_PIX_FMT_NV12 :
					       V4L2_PIX_FMT_YUV420;
	return format(file, priv, f);
}
/* vb2 requires room for at least 32 indices internally. Advertise the
 * actual per-queue limit, including on zero-count capability queries.
 */
static int create_buffers(struct file *file, void *priv,
			  struct v4l2_create_buffers *b)
{
	int ret = v4l2_m2m_ioctl_create_bufs(file, priv, b);

	if (!ret && V4L2_TYPE_IS_OUTPUT(b->format.type))
		b->max_num_buffers = 8;
	return ret;
}
static const struct v4l2_ioctl_ops ioctls = {
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_querycap = query,
	.vidioc_enum_framesizes = sizes,
	.vidioc_enum_fmt_vid_out = enumerate,
	.vidioc_enum_fmt_vid_cap = enumerate,
	.vidioc_try_fmt_vid_out_mplane = format,
	.vidioc_try_fmt_vid_cap_mplane = format,
	.vidioc_g_fmt_vid_out_mplane = get_output,
	.vidioc_g_fmt_vid_cap_mplane = get_capture,
	.vidioc_create_bufs = create_buffers,
	/* Require REQBUFS(0) so old exports can outlive a format change. */
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_s_fmt_vid_out_mplane = set_format,
	.vidioc_s_fmt_vid_cap_mplane = set_format,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static u32 capture_size(const struct decoder_client *c)
{
	u32 pitch = c->nv12 ? ALIGN(c->coded.w, 64) : c->coded.w;

	if (c->tiled)
		return PAGE_ALIGN(pitch * ALIGN(c->coded.h, 32));
	return pitch * c->coded.h * 3 / 2;
}

static int alloc_queue(struct vb2_queue *q, unsigned int *count,
		       unsigned int *planes, unsigned int size[],
		       struct device *devs[])
{
	struct decoder_client *c = vb2_get_drv_priv(q);
	bool out = V4L2_TYPE_IS_OUTPUT(q->type);
	unsigned int used = vb2_get_num_buffers(q);
	unsigned int num = !out && c->tiled ? 2 : 1;
	unsigned int first = out ? FIFO_FOR(c->coded.w) : capture_size(c);
	unsigned int second =
		num == 2 ? c->coded.w * ALIGN(c->coded.h, 32) / 2 + PAGE_SIZE :
			   0;
	unsigned int budget =
		out ? SZ_256K * 8 :
		      (1920 * 1088 * 3 / 2 + PAGE_SIZE) * VB2_MAX_FRAME;
	unsigned int i, j;

	if (out) {
		if (used >= 8)
			return -ENOBUFS;
		*count = min(*count, 8U - used);
	}
	if (*planes && (*planes != num || size[0] < first ||
			(num == 2 && size[1] < second)))
		return -EINVAL;
	if (!*planes) {
		size[0] = first;
		if (num == 2)
			size[1] = second;
	}
	for (i = 0; i < q->max_num_buffers; i++) {
		struct vb2_buffer *vb = vb2_get_buffer(q, i);

		if (!vb)
			continue;
		for (j = 0; j < vb->num_planes; j++) {
			if (vb2_plane_size(vb, j) > budget)
				return -ENOMEM;
			budget -= vb2_plane_size(vb, j);
		}
	}
	if (!*count ||
	    (u64)size[0] + (num == 2 ? size[1] : 0) > budget / *count)
		return -ENOMEM;
	/* The queue lock serializes setup on a handle. Keep the reservation
	 * until close because a client may retain a reference pool.
	 */
	if (!c->allocated) {
		if (!atomic_add_unless(&allocated_clients, 1, 8))
			return -EBUSY;
		c->packet = kvzalloc(SZ_256K, GFP_KERNEL);
		if (!c->packet) {
			atomic_dec(&allocated_clients);
			return -ENOMEM;
		}
		c->allocated = true;
	}
	*planes = num;
	return 0;
}
static int prepare(struct vb2_buffer *b)
{
	struct decoder_client *c = vb2_get_drv_priv(b->vb2_queue);

	if (!vb2_plane_vaddr(b, 0) || (!V4L2_TYPE_IS_OUTPUT(b->type) &&
				       vb2_plane_size(b, 0) < capture_size(c)))
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(b->type)) {
		unsigned int n = vb2_get_plane_payload(b, 0);

		if (b->planes[0].data_offset || n < 12 ||
		    n > vb2_plane_size(b, 0) ||
		    n > FIFO_FOR(c->coded.w) - sizeof(prefix) - 384)
			return -EINVAL;
	} else {
		vb2_set_plane_payload(b, 0, 0);
		b->planes[0].data_offset = 0;
		if (c->tiled) {
			u32 y = c->coded.w * ALIGN(c->coded.h, 32);

			if (b->num_planes != 2 || !vb2_plane_vaddr(b, 1) ||
			    vb2_plane_size(b, 1) < y / 2 + PAGE_SIZE)
				return -EINVAL;
			b->planes[0].data_offset = PAGE_ALIGN(y) - y;
			b->planes[1].data_offset = 0;
			vb2_set_plane_payload(b, 1, 0);
		}
	}
	return 0;
}
static void enqueue(struct vb2_buffer *b)
{
	struct decoder_client *c = vb2_get_drv_priv(b->vb2_queue);

	v4l2_m2m_buf_queue(c->handle.m2m_ctx, to_vb2_v4l2_buffer(b));
}
static void complete_buffer(struct vb2_buffer *b)
{
	struct decoder_client *c = vb2_get_drv_priv(b->vb2_queue);

	if (b->req_obj.req && V4L2_TYPE_IS_OUTPUT(b->type))
		v4l2_ctrl_request_complete(b->req_obj.req, &c->controls);
}
static void stop(struct vb2_queue *q)
{
	struct decoder_client *c = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *b;

	for (;;) {
		b = V4L2_TYPE_IS_OUTPUT(q->type) ?
			    v4l2_m2m_src_buf_remove(c->handle.m2m_ctx) :
			    v4l2_m2m_dst_buf_remove(c->handle.m2m_ctx);
		if (!b)
			break;
		complete_buffer(&b->vb2_buf);
		v4l2_m2m_buf_done(b, VB2_BUF_STATE_ERROR);
	}
	c->have_reference = false;
	c->sequence_id = 0;
}
/* Progressive only, like hantro_buf_out_validate in rc5. */
static int validate_field(struct vb2_buffer *b)
{
	struct vb2_v4l2_buffer *v = to_vb2_v4l2_buffer(b);

	if (v->field != V4L2_FIELD_ANY && v->field != V4L2_FIELD_NONE)
		return -EINVAL;
	v->field = V4L2_FIELD_NONE;
	return 0;
}
static const struct vb2_ops ops = {
	.buf_out_validate = validate_field,
	.queue_setup = alloc_queue,
	.buf_prepare = prepare,
	.buf_queue = enqueue,
	.buf_request_complete = complete_buffer,
	.stop_streaming = stop,
};
static int init_queue(struct decoder_client *c, struct vb2_queue *q,
		      enum v4l2_buf_type type)
{
	q->type = type;
	q->io_modes = VB2_MMAP;
	q->dev = &engine->dev;
	q->drv_priv = c;
	q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	q->ops = &ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->lock = &queue_lock;
	q->supports_requests = V4L2_TYPE_IS_OUTPUT(type);
	q->requires_requests = q->supports_requests;
	return vb2_queue_init(q);
}
static int queues(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	int ret = init_queue(priv, src, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

	return ret ?: init_queue(priv, dst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
}

REPORT(big_jobs);
static void process(struct work_struct *work)
{
	struct decoder_client *c =
		container_of(work, struct decoder_client, job);
	struct v4l2_m2m_ctx *ctx = c->handle.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_src_buf_remove(ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx);
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	int ret = -EINVAL;

	if (raw_smp_processor_id() == 7)
		big_jobs++;
	if (src && dst && src->vb2_buf.req_obj.req) {
		src->sequence = dst->sequence = c->sequence_id++;
		dst->field = V4L2_FIELD_NONE;
		dst->vb2_buf.timestamp = src->vb2_buf.timestamp;
		ret = v4l2_ctrl_request_setup(src->vb2_buf.req_obj.req,
					      &c->controls);
		if (!ret) {
			mutex_lock(c->controls.lock);
			mutex_lock(&engine_lock);
			if (last_serial && last_serial != c->serial)
				switches++;
			last_serial = c->serial;
			ret = session_job(c, &src->vb2_buf, &dst->vb2_buf,
					  c->sps_ctrl->p_cur.p,
					  c->pps_ctrl->p_cur.p,
					  c->decode_ctrl->p_cur.p);
			memzero_explicit(c->packet, FIFO_FOR(c->coded.w));
			mutex_unlock(&engine_lock);
			mutex_unlock(c->controls.lock);
		}
		if (!ret) {
			vb2_set_plane_payload(&dst->vb2_buf, 0,
					      capture_size(c));
			if (c->tiled)
				vb2_set_plane_payload(
					&dst->vb2_buf, 1,
					c->coded.w * ALIGN(c->coded.h, 32) / 2);
			state = VB2_BUF_STATE_DONE;
		}
	}
	/* Publish capture before completing the request on OUTPUT. */
	if (dst)
		v4l2_m2m_buf_done(dst, state);
	if (src) {
		complete_buffer(&src->vb2_buf);
		completions++;
		v4l2_m2m_buf_done(src, state);
	}
	v4l2_m2m_job_finish(scheduler, ctx);
}

static void run_job(void *priv)
{
	struct decoder_client *c = priv;
	/* On UART handset CPUs 6 and 7 report capacity 1024, others 445.
	 * Keep the same bound workqueue and leave CPU 6 for userspace.
	 */
	if (c->coded.w * c->coded.h > 320 * 192 && nr_cpu_ids > 7 &&
	    cpu_online(7))
		schedule_work_on(7, &c->job);
	else
		schedule_work(&c->job);
}
static const struct v4l2_m2m_ops scheduling = { .device_run = run_job };

static bool desktop;
/* Keep the existing desktop access restriction in local testing. */
module_param(desktop, bool, 0);

static int acquire(struct file *file)
{
	struct decoder_client *c;
	int ret = -EBUSY;

	if (!(desktop && uid_eq(current_euid(), KUIDT_INIT(1000))) &&
	    !capable(CAP_SYS_ADMIN))
		return -EACCES;
	mutex_lock(&client_lock);
	if (sleeping || poisoned || retained)
		goto out;
	c = kzalloc_obj(*c, GFP_KERNEL);
	if (!c) {
		ret = -ENOMEM;
		goto out;
	}
	INIT_WORK(&c->job, process);
	c->colorspace = V4L2_COLORSPACE_SMPTE170M;
	c->frame_width = 4;
	c->direct_8x8 = true;
	c->nv12 = true;
	c->coded = (struct geometry){ 320, 192 };
	c->coded_height = c->coded.h;
	v4l2_fh_init(&c->handle, video_devdata(file));
	v4l2_ctrl_handler_init(&c->controls, 5);
	c->sps_ctrl = v4l2_ctrl_new_std_compound(
		&c->controls, NULL, required_ids[0], v4l2_ctrl_ptr_create(NULL),
		v4l2_ctrl_ptr_create(NULL), v4l2_ctrl_ptr_create(NULL));
	c->pps_ctrl = v4l2_ctrl_new_std_compound(
		&c->controls, NULL, required_ids[1], v4l2_ctrl_ptr_create(NULL),
		v4l2_ctrl_ptr_create(NULL), v4l2_ctrl_ptr_create(NULL));
	c->decode_ctrl = v4l2_ctrl_new_std_compound(
		&c->controls, NULL, required_ids[2], v4l2_ctrl_ptr_create(NULL),
		v4l2_ctrl_ptr_create(NULL), v4l2_ctrl_ptr_create(NULL));
	v4l2_ctrl_new_std_menu(&c->controls, NULL,
			       V4L2_CID_STATELESS_H264_DECODE_MODE, 1, 1, 1);
	v4l2_ctrl_new_std_menu(&c->controls, NULL,
			       V4L2_CID_STATELESS_H264_START_CODE, 1, 1, 1);
	ret = c->controls.error;
	if (ret)
		goto fail;
	c->handle.ctrl_handler = &c->controls;
	c->handle.m2m_ctx = v4l2_m2m_ctx_init(scheduler, c, queues);
	if (IS_ERR(c->handle.m2m_ctx)) {
		ret = PTR_ERR(c->handle.m2m_ctx);
		goto fail;
	}
	c->serial = ++opens;
	opened++;
	peak_clients = max(peak_clients, opened);
	v4l2_fh_add(&c->handle, file);
	goto out;
fail:
	v4l2_ctrl_handler_free(&c->controls);
	v4l2_fh_exit(&c->handle);
	kfree(c);
out:
	mutex_unlock(&client_lock);
	return ret;
}
static int release_client(struct file *file)
{
	struct decoder_client *c = container_of(file_to_v4l2_fh(file),
						struct decoder_client, handle);
	mutex_lock(&client_lock);
	v4l2_fh_del(&c->handle, file);
	v4l2_m2m_ctx_release(c->handle.m2m_ctx);
	flush_work(&c->job);

	mutex_lock(&engine_lock);
	free_pool(c);
	mutex_unlock(&engine_lock);
	v4l2_ctrl_handler_free(&c->controls);
	v4l2_fh_exit(&c->handle);
	if (c->allocated) {
		kvfree_sensitive(c->packet, SZ_256K);
		atomic_dec(&allocated_clients);
	}
	kfree(c);
	opened--;
	releases++;
	mutex_unlock(&client_lock);
	return 0;
}
static const struct v4l2_file_operations files = {
	.owner = THIS_MODULE,
	.open = acquire,
	.release = release_client,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};
static struct video_device node = {
	.name = "Rephone stateless H264",
	.vfl_dir = VFL_DIR_M2M,
	.v4l2_dev = &video,
	.fops = &files,
	.ioctl_ops = &ioctls,
	.release = video_device_release_empty,
	.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING,
	.lock = &queue_lock,
};
static int pm_event(struct notifier_block *nb, unsigned long event,
		    void *unused)
{
	int ret = NOTIFY_OK;

	mutex_lock(&client_lock);
	if (event == PM_SUSPEND_PREPARE || event == PM_HIBERNATION_PREPARE) {
		if (opened || retained)
			ret = NOTIFY_BAD;
		else
			sleeping = true;
	} else if (event == PM_POST_SUSPEND || event == PM_POST_HIBERNATION) {
		sleeping = false;
	}
	mutex_unlock(&client_lock);
	return ret;
}
static struct notifier_block sleep_notifier = { .notifier_call = pm_event };

static int __init register_decoder(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	const char *serial;
	int ret;

	if (!np || !of_device_is_compatible(np, "mediatek,mt6768-vcodec-dec") ||
	    of_property_read_string(of_root, "serial-number", &serial) ||
	    strcmp(serial, "REPHONE_UART"))
		return -ENODEV;
	if (desktop && (baseline || audit_coded || action || survey || isolate))
		return -EINVAL;
	ret = codec_bind(pdev);
	if (ret)
		return ret;
	media.dev = &engine->dev;
	strscpy(media.driver_name, "rephone-vdec");
	strscpy(media.model, "Rephone stateless H264");
	strscpy(media.bus_info, "platform:16020000.video-codec");
	media_device_init(&media);
	media.ops = &media_ops;
	video.mdev = &media;
	ret = v4l2_device_register(&engine->dev, &video);
	if (ret)
		goto cleanup;
	scheduler = v4l2_m2m_init(&scheduling);
	if (IS_ERR(scheduler)) {
		ret = PTR_ERR(scheduler);
		goto unregister;
	}
	ret = register_pm_notifier(&sleep_notifier);
	if (ret)
		goto destroy;
	ret = video_register_device(&node, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto unnotify;
	ret = v4l2_m2m_register_media_controller(
		scheduler, &node, MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto unvideo;
	ret = media_device_register(&media);
	if (!ret)
		return 0;
	v4l2_m2m_unregister_media_controller(scheduler);
unvideo:
	video_unregister_device(&node);
unnotify:
	unregister_pm_notifier(&sleep_notifier);
destroy:
	v4l2_m2m_release(scheduler);
unregister:
	v4l2_device_unregister(&video);
cleanup:
	media_device_cleanup(&media);
	return ret;
}

static void unregister_decoder(struct platform_device *pdev)
{
	media_device_unregister(&media);
	v4l2_m2m_unregister_media_controller(scheduler);
	video_unregister_device(&node);
	unregister_pm_notifier(&sleep_notifier);
	v4l2_m2m_release(scheduler);
	v4l2_device_unregister(&video);
	media_device_cleanup(&media);
}

static const struct of_device_id codec_match[] = {
	{ .compatible = "mediatek,mt6768-vcodec-dec" },
	{}
};

static struct platform_driver codec_driver = {
	.driver = {
		.name = "rephone-vdec",
		.of_match_table = codec_match,
		.suppress_bind_attrs = true,
	},
	.remove = unregister_decoder,
};
module_platform_driver_probe(codec_driver, register_decoder);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Rephone rc5 RAM-only stateless H264 session");
