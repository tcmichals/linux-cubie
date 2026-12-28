// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Allwinner A733 / T527 Hardware Image Signal Processor (ISP 602) Driver
 *
 * Supports dual virtual channels (ch0 / ch1) time-multiplexed through
 * TDM200 offline mode with per-channel hardware AHB banks, params, and stats.
 *
 * Copyright (c) 2026 Tim Michals <tcmichals@gmail.com>
 */

#include <kunit/static_stub.h>
#include <kunit/visibility.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/spinlock.h>

#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#include "sun60i_isp.h"
#include "sun60i_isp_reg.h"
#include "sun60i_isp_tbl.h"

#define SUN60I_ISP_NAME "sun60i-isp"

VISIBLE_IF_KUNIT
u32 sun60i_isp_readl(void __iomem *addr)
{
	KUNIT_STATIC_STUB_REDIRECT(sun60i_isp_readl, addr);
	return readl(addr);
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_readl);

VISIBLE_IF_KUNIT
void sun60i_isp_writel(u32 val, void __iomem *addr)
{
	KUNIT_STATIC_STUB_REDIRECT(sun60i_isp_writel, val, addr);
	writel(val, addr);
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_writel);

/* The stats buffer is the hardware save area */
static_assert(sizeof(struct sun60i_isp_stat_buffer) == ISP_SAVE_DRAM_SIZE);
static_assert(offsetof(struct sun60i_isp_stat_buffer, ae) ==
	      ISP_SAVE_STAT_AE_OFS);
static_assert(offsetof(struct sun60i_isp_stat_buffer, awb) ==
	      ISP_SAVE_STAT_AWB_OFS);
static_assert(offsetof(struct sun60i_isp_stat_buffer, hist0) ==
	      ISP_SAVE_STAT_HIST0_OFS);

/* Longest wait at stream stop for the ISP or TDM to finish a frame */
#define SUN60I_ISP_STOP_TIMEOUT_US	100000

static const struct sun60i_isp_event {
	u32 mask;
	const char *name;
} sun60i_isp_errors[SUN60I_ISP_NUM_ERRORS] = {
	{ ISP_IRQ_HB_SHORT, "hb_short" },
	{ ISP_IRQ_CFG_ERROR, "cfg_error" },
	{ ISP_IRQ_FRAME_LOST, "frame_lost" },
	{ ISP_IRQ_INTER_FIFO_FULL, "inter_fifo_full" },
	{ ISP_IRQ_WDMA_FIFO_FULL, "wdma_fifo_full" },
	{ ISP_IRQ_WDMA_OVER_BND, "wdma_over_bnd" },
	{ ISP_IRQ_RDMA_FIFO_FULL, "rdma_fifo_full" },
	{ ISP_IRQ_LBC_ERROR, "lbc_error" },
	{ ISP_IRQ_DDR_RW_ERROR, "ddr_rw_error" },
	{ ISP_IRQ_AHB_MBUS_W, "ahb_mbus_w" },
}, sun60i_isp_tdm_errors[SUN60I_ISP_TDM_NUM_ERRORS] = {
	{ TDM_IRQ_RX_FRM_LOST, "rx_frm_lost" },
	{ TDM_IRQ_RX_FRM_ERR, "rx_frm_err" },
	{ TDM_IRQ_RX_BTYPE_ERR, "rx_btype_err" },
	{ TDM_IRQ_RX_BUF_FULL, "rx_buf_full" },
	{ TDM_IRQ_RX_COMP_ERR, "rx_comp_err" },
	{ TDM_IRQ_RX_FIFO_FULL, "rx_fifo_full" },
	{ TDM_IRQ_LBC_ERR, "lbc_err" },
	{ TDM_IRQ_TX_FIFO_UNDER, "tx_fifo_under" },
	{ TDM_IRQ_SPEED_DN_FIFO_FULL, "speed_dn_fifo_full" },
	{ TDM_IRQ_SPEED_DN_HSYNC, "speed_dn_hsync" },
	{ TDM_IRQ_LBC_FIFO_FULL, "lbc_fifo_full" },
};

static bool tdm_offline = true;
module_param(tdm_offline, bool, 0644);
MODULE_PARM_DESC(tdm_offline,
		 "Enable TDM200 offline mode pacing (default: true)");

VISIBLE_IF_KUNIT
const struct sun60i_isp_variant sun60i_a733_isp_var = {
	.name = "sun60i-a733-isp",
	.ahb_stride = ISP_AHB_STRIDE_A733,
	.has_save_load_reg = true,
};
EXPORT_SYMBOL_IF_KUNIT(sun60i_a733_isp_var);

VISIBLE_IF_KUNIT
const struct sun60i_isp_variant sun55i_a523_isp_var = {
	.name = "sun55i-a523-isp",
	.ahb_stride = ISP_AHB_STRIDE_A523,
	.has_override = true,
	/* isp_default_tbl.h, row at load +0x160 for other SoCs (SUN55IW3) */
	.override_words = {
		0x120c1212, 0x002400c0, 0x24120c12, 0x000c00c0,
	},
};
EXPORT_SYMBOL_IF_KUNIT(sun55i_a523_isp_var);

/* Blocks with a config struct, and all blocks that can be switched */
#define SUN60I_ISP_MOD_CFG_ALL	(SUN60I_ISP_MOD_BLC | SUN60I_ISP_MOD_WB | \
				 SUN60I_ISP_MOD_CCM | SUN60I_ISP_MOD_GAMMA)
#define SUN60I_ISP_MOD_ALL	(SUN60I_ISP_MOD_CFG_ALL | \
				 SUN60I_ISP_MOD_STAT_AE | \
				 SUN60I_ISP_MOD_STAT_AWB | \
				 SUN60I_ISP_MOD_STAT_HIST0)

/* Widths of the load-buffer fields the params are written to */
#define SUN60I_ISP_BLC_BITS		13
#define SUN60I_ISP_WB_GAIN_MAX		GENMASK(11, 0)
#define SUN60I_ISP_CCM_COEFF_BITS	12
#define SUN60I_ISP_CCM_OFFSET_BITS	13
#define SUN60I_ISP_GAMMA_MAX		GENMASK(9, 0)

static bool sun60i_isp_fits_signed(s32 val, unsigned int bits)
{
	return val >= -(1 << (bits - 1)) && val < (1 << (bits - 1));
}

/*
 * Check the kernel copy of a params buffer. Only the blocks selected in
 * module_cfg_update are checked. The hardware fields are narrower than the
 * uAPI types, so values that do not fit are rejected instead of truncated.
 */
VISIBLE_IF_KUNIT
int sun60i_isp_params_validate(const struct sun60i_isp_params_cfg *cfg)
{
	unsigned int i;

	if (cfg->version != SUN60I_ISP_PARAM_API_V1)
		return -EINVAL;

	if ((cfg->module_en_update | cfg->module_ens) & ~SUN60I_ISP_MOD_ALL ||
	    cfg->module_cfg_update & ~SUN60I_ISP_MOD_CFG_ALL)
		return -EINVAL;

	if (cfg->module_cfg_update & SUN60I_ISP_MOD_BLC) {
		if (!sun60i_isp_fits_signed(cfg->blc.r, SUN60I_ISP_BLC_BITS) ||
		    !sun60i_isp_fits_signed(cfg->blc.gr, SUN60I_ISP_BLC_BITS) ||
		    !sun60i_isp_fits_signed(cfg->blc.gb, SUN60I_ISP_BLC_BITS) ||
		    !sun60i_isp_fits_signed(cfg->blc.b, SUN60I_ISP_BLC_BITS))
			return -EINVAL;
	}

	if (cfg->module_cfg_update & SUN60I_ISP_MOD_WB) {
		if (cfg->wb.r > SUN60I_ISP_WB_GAIN_MAX ||
		    cfg->wb.gr > SUN60I_ISP_WB_GAIN_MAX ||
		    cfg->wb.gb > SUN60I_ISP_WB_GAIN_MAX ||
		    cfg->wb.b > SUN60I_ISP_WB_GAIN_MAX)
			return -EINVAL;
	}

	if (cfg->module_cfg_update & SUN60I_ISP_MOD_CCM) {
		for (i = 0; i < ARRAY_SIZE(cfg->ccm.coeff); i++)
			if (!sun60i_isp_fits_signed(cfg->ccm.coeff[i],
						    SUN60I_ISP_CCM_COEFF_BITS))
				return -EINVAL;
		for (i = 0; i < ARRAY_SIZE(cfg->ccm.offset); i++)
			if (!sun60i_isp_fits_signed(cfg->ccm.offset[i],
						    SUN60I_ISP_CCM_OFFSET_BITS))
				return -EINVAL;
	}

	if (cfg->module_cfg_update & SUN60I_ISP_MOD_GAMMA) {
		for (i = 0; i < SUN60I_ISP_GAMMA_LUT_SIZE; i++)
			if (cfg->gamma.lut_r[i] > SUN60I_ISP_GAMMA_MAX ||
			    cfg->gamma.lut_g[i] > SUN60I_ISP_GAMMA_MAX ||
			    cfg->gamma.lut_b[i] > SUN60I_ISP_GAMMA_MAX)
				return -EINVAL;
	}

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_params_validate);

/* Two signed or unsigned fields packed as lo | hi << 16 */
static u32 sun60i_isp_pack2(s32 lo, s32 hi, u32 mask)
{
	return (((u32)hi & mask) << 16) | ((u32)lo & mask);
}

/* Compute the load-buffer values of a validated params buffer */
VISIBLE_IF_KUNIT
void sun60i_isp_params_compute(const struct sun60i_isp_params_cfg *cfg,
			       struct sun60i_isp_params_hw *hw)
{
	static const struct {
		u32 mod;
		u32 en;
	} en_map[] = {
		{ SUN60I_ISP_MOD_BLC, ISP_MOD1_BLC_EN },
		{ SUN60I_ISP_MOD_WB, ISP_MOD1_WB_EN },
		{ SUN60I_ISP_MOD_CCM, ISP_MOD1_CCM_EN },
		{ SUN60I_ISP_MOD_GAMMA, ISP_MOD1_GAMMA_EN },
		{ SUN60I_ISP_MOD_STAT_AE, ISP_MOD1_AE_EN },
		{ SUN60I_ISP_MOD_STAT_AWB, ISP_MOD1_AWB_EN },
		{ SUN60I_ISP_MOD_STAT_HIST0, ISP_MOD1_HIST0_EN },
	};
	const s16 *c = cfg->ccm.coeff;
	const s16 *o = cfg->ccm.offset;
	unsigned int i;

	hw->en_mask = 0;
	hw->en_val = 0;
	for (i = 0; i < ARRAY_SIZE(en_map); i++) {
		if (!(cfg->module_en_update & en_map[i].mod))
			continue;
		hw->en_mask |= en_map[i].en;
		if (cfg->module_ens & en_map[i].mod)
			hw->en_val |= en_map[i].en;
	}

	hw->cfg_update = cfg->module_cfg_update;

	hw->blc[0] = sun60i_isp_pack2(cfg->blc.r, cfg->blc.gr, 0x1fff);
	hw->blc[1] = sun60i_isp_pack2(cfg->blc.gb, cfg->blc.b, 0x1fff);

	hw->wb[0] = sun60i_isp_pack2(cfg->wb.r, cfg->wb.gr, 0xfff);
	hw->wb[1] = sun60i_isp_pack2(cfg->wb.gb, cfg->wb.b, 0xfff);

	hw->ccm[0] = sun60i_isp_pack2(c[0], c[1], 0xfff);
	hw->ccm[1] = sun60i_isp_pack2(c[2], c[3], 0xfff);
	hw->ccm[2] = sun60i_isp_pack2(c[4], c[5], 0xfff);
	hw->ccm[3] = sun60i_isp_pack2(c[6], c[7], 0xfff);
	hw->ccm[4] = (((u32)o[0] & 0x1fff) << 16) | ((u32)c[8] & 0xfff);
	hw->ccm[5] = sun60i_isp_pack2(o[1], o[2], 0x1fff);

	if (cfg->module_cfg_update & SUN60I_ISP_MOD_GAMMA) {
		for (i = 0; i < SUN60I_ISP_GAMMA_LUT_SIZE; i++)
			hw->gamma[i] = cfg->gamma.lut_r[i] |
				       (cfg->gamma.lut_g[i] << 10) |
				       (cfg->gamma.lut_b[i] << 20);
	}
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_params_compute);

static void sun60i_isp_img_update(u32 *img, unsigned int offset, u32 keep,
				  u32 val)
{
	img[offset / 4] = (img[offset / 4] & keep) | val;
}

/*
 * Apply precomputed params to a load-buffer image. Returns true when the
 * gamma table changed, so that the ISP must be told to reload it.
 */
VISIBLE_IF_KUNIT
bool sun60i_isp_params_apply(u32 *img,
			     const struct sun60i_isp_params_hw *hw)
{
	if (hw->en_mask)
		sun60i_isp_img_update(img, ISP_LOAD_MODULE_BYPASS1,
				      ~hw->en_mask, hw->en_val);

	if (hw->cfg_update & SUN60I_ISP_MOD_BLC) {
		sun60i_isp_img_update(img, ISP_LOAD_BLC_OFFSET0, 0xe000e000,
				      hw->blc[0]);
		sun60i_isp_img_update(img, ISP_LOAD_BLC_OFFSET1, 0xe000e000,
				      hw->blc[1]);
	}

	if (hw->cfg_update & SUN60I_ISP_MOD_WB) {
		sun60i_isp_img_update(img, ISP_LOAD_WB_GAIN0, 0xf000f000,
				      hw->wb[0]);
		sun60i_isp_img_update(img, ISP_LOAD_WB_GAIN1, 0xf000f000,
				      hw->wb[1]);
	}

	if (hw->cfg_update & SUN60I_ISP_MOD_CCM) {
		sun60i_isp_img_update(img, ISP_LOAD_CCM_M0, 0xf000f000,
				      hw->ccm[0]);
		sun60i_isp_img_update(img, ISP_LOAD_CCM_M1, 0xf000f000,
				      hw->ccm[1]);
		sun60i_isp_img_update(img, ISP_LOAD_CCM_M2, 0xf000f000,
				      hw->ccm[2]);
		sun60i_isp_img_update(img, ISP_LOAD_CCM_M3, 0xf000f000,
				      hw->ccm[3]);
		sun60i_isp_img_update(img, ISP_LOAD_CCM_M4, 0xe000f000,
				      hw->ccm[4]);
		sun60i_isp_img_update(img, ISP_LOAD_CCM_OFF, 0xe000e000,
				      hw->ccm[5]);
	}

	if (hw->cfg_update & SUN60I_ISP_MOD_GAMMA) {
		memcpy(&img[ISP_LOAD_GAMMA_OFFSET / 4], hw->gamma,
		       sizeof(hw->gamma));
		return true;
	}

	return false;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_params_apply);

/* Must be called with isp->lock held */
VISIBLE_IF_KUNIT
int sun60i_isp_free_load_idx(struct sun60i_isp_ch *ch)
{
	int i;

	for (i = 0; i < SUN60I_ISP_LOAD_BUF_NUM; i++)
		if (i != ch->active_load_idx && i != ch->retire_load_idx &&
		    i != ch->ready_load_idx)
			return i;

	return -1;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_free_load_idx);

/*
 * Build the next load buffer from the first queued params buffer, in process
 * context. The PARA_LOAD interrupt then only switches the load address.
 */
static void sun60i_isp_params_work(struct work_struct *work)
{
	struct sun60i_isp_ch *ch = container_of(work, struct sun60i_isp_ch,
						params_work);
	struct sun60i_isp_dev *isp = ch->isp;
	struct sun60i_isp_meta_buf *mbuf;
	unsigned long flags;
	bool gamma;
	int idx;

	spin_lock_irqsave(&isp->lock, flags);
	if (!ch->streaming || !ch->params.streaming ||
	    ch->ready_load_idx >= 0 || list_empty(&ch->params.buf_list)) {
		spin_unlock_irqrestore(&isp->lock, flags);
		return;
	}

	idx = sun60i_isp_free_load_idx(ch);
	if (idx < 0) {
		/* The PARA_LOAD interrupt frees one and queues the work */
		spin_unlock_irqrestore(&isp->lock, flags);
		return;
	}

	mbuf = list_first_entry(&ch->params.buf_list,
				struct sun60i_isp_meta_buf, list);
	list_del(&mbuf->list);
	spin_unlock_irqrestore(&isp->lock, flags);

	gamma = sun60i_isp_params_apply(ch->load_img, &mbuf->shadow->hw);
	memcpy(ch->load_buf[idx], ch->load_img, ISP_LOAD_DRAM_SIZE);

	spin_lock_irqsave(&isp->lock, flags);
	if (ch->streaming && ch->params.streaming) {
		ch->ready_load_idx = idx;
		ch->ready_gamma = gamma;
		ch->ready_params = mbuf;
		mbuf = NULL;
	} else if (ch->params.streaming) {
		/* The ISP stopped meanwhile: keep it for the next start */
		list_add(&mbuf->list, &ch->params.buf_list);
		mbuf = NULL;
	}
	spin_unlock_irqrestore(&isp->lock, flags);

	if (mbuf)
		vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
}

/*
 * Take back the built but not yet used params buffer, if any. While the
 * params queue streams, it goes back to the head of the queue to be applied
 * at the next stream start; otherwise it is returned with an error.
 */
static void sun60i_isp_params_drop_ready(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_meta_buf *mbuf;
	unsigned long flags;

	spin_lock_irqsave(&ch->isp->lock, flags);
	mbuf = ch->ready_params;
	ch->ready_params = NULL;
	ch->ready_load_idx = -1;
	if (mbuf && ch->params.streaming) {
		list_add(&mbuf->list, &ch->params.buf_list);
		mbuf = NULL;
	}
	spin_unlock_irqrestore(&ch->isp->lock, flags);

	if (mbuf)
		vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
}

/*
 * Start of a frame: advance the frame sequence shared by the params and stats
 * buffers of the channel and send V4L2_EVENT_FRAME_SYNC, as rkisp1_isp_sof()
 * does. Called with isp->lock held.
 */
static void sun60i_isp_frame_start(struct sun60i_isp_ch *ch)
{
	struct v4l2_event event = {
		.type = V4L2_EVENT_FRAME_SYNC,
	};

	ch->frame_sequence++;
	ch->frame_error = false;

	event.u.frame_sync.frame_sequence = ch->frame_sequence;
	v4l2_event_queue(ch->subdev.devnode, &event);
}

/*
 * Statistics are written by the ISP straight into the vb2 buffers, as in
 * c3_isp_stats_isr(), with the three-stage rotation of the vendor driver
 * (vin_h3a.c, ISP 600): SAVE_ADDR written at the PARA_LOAD of frame N is
 * taken at the start of frame N + 1, and the statistics of that frame are
 * complete at its PARA_SAVE. ch->stats_next is the buffer programmed at
 * the last PARA_LOAD, ch->stats_cur the buffer the ISP writes. When no
 * buffer is queued, the scratch save buffer is programmed, so that the ISP
 * never writes a buffer that was returned to userspace.
 */

/* Must be called with isp->lock held */
static void sun60i_isp_stats_load(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_meta_buf *buf = NULL;
	dma_addr_t addr = ch->save_dma;

	/* PARA_SAVE missed: keep the programmed buffer, as the vendor does */
	if (ch->stats_next)
		return;

	if (ch->stats.streaming) {
		buf = list_first_entry_or_null(&ch->stats.buf_list,
					       struct sun60i_isp_meta_buf, list);
		if (buf) {
			list_del(&buf->list);
			addr = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
		}
	}

	ch->stats_next = buf;
	sun60i_isp_writel(addr >> 2, ch->ahb + ISP_AHB_SAVE_ADDR);
}

/* Must be called with isp->lock held */
static void sun60i_isp_stats_save(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_meta_buf *buf = ch->stats_cur;

	if (buf) {
		buf->vb.sequence = ch->frame_sequence;
		buf->vb.vb2_buf.timestamp = ktime_get_ns();
		vb2_buffer_done(&buf->vb.vb2_buf, ch->frame_error ?
				VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	}

	ch->stats_cur = ch->stats_next;
	ch->stats_next = NULL;
	ch->stats_saves++;
	wake_up(&ch->stats_wq);
}

/*
 * Take back the stats buffers the ISP owns once it no longer writes them:
 * to the head of the queue while the stats queue streams, otherwise they
 * are returned with an error.
 */
static void sun60i_isp_stats_reclaim(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_meta_buf *bufs[2];
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&ch->isp->lock, flags);
	bufs[0] = ch->stats_cur;
	bufs[1] = ch->stats_next;
	ch->stats_cur = NULL;
	ch->stats_next = NULL;
	if (ch->stats.streaming) {
		for (i = 0; i < ARRAY_SIZE(bufs); i++) {
			if (!bufs[i])
				continue;
			list_add(&bufs[i]->list, &ch->stats.buf_list);
			bufs[i] = NULL;
		}
	}
	spin_unlock_irqrestore(&ch->isp->lock, flags);

	for (i = 0; i < ARRAY_SIZE(bufs); i++)
		if (bufs[i])
			vb2_buffer_done(&bufs[i]->vb.vb2_buf,
					VB2_BUF_STATE_ERROR);
}

VISIBLE_IF_KUNIT
irqreturn_t sun60i_isp_irq_handler(int irq, void *dev_id)
{
	struct sun60i_isp_ch *ch = dev_id;
	struct sun60i_isp_dev *isp = ch->isp;
	unsigned int id = ch->id;
	unsigned int i;
	u32 status;

	spin_lock(&isp->lock);

	/*
	 * The block is powered and its registers are accessible only while
	 * the channel streams. Stop clears ch->streaming under the lock
	 * before it masks the interrupt and powers the block down.
	 */
	if (!ch->streaming) {
		spin_unlock(&isp->lock);
		return IRQ_NONE;
	}

	status = sun60i_isp_readl(ch->ahb + ISP_AHB_INT_STATUS);
	if (!status) {
		spin_unlock(&isp->lock);
		return IRQ_NONE;
	}

	sun60i_isp_writel(status, ch->ahb + ISP_AHB_INT_STATUS);

	/*
	 * PARA_SAVE ends frame ch->frame_sequence: its statistics are in the
	 * save buffer. It is handled before PARA_LOAD, which starts the next
	 * frame when both are pending.
	 */
	/* An error marks the statistics of the current frame */
	if (status & ISP_IRQ_ERRORS)
		ch->frame_error = true;

	if (status & ISP_IRQ_PARA_SAVE)
		sun60i_isp_stats_save(ch);

	/*
	 * PARA_LOAD: the ISP has loaded the parameters of a new frame and
	 * starts it. A load address written now applies to the frame after
	 * it, so a params buffer switched in here gets frame_sequence + 1, as
	 * in rkisp1_params_isr().
	 */
	if (status & ISP_IRQ_PARA_LOAD) {
		struct sun60i_isp_meta_buf *mbuf = ch->ready_params;
		u32 val = sun60i_isp_readl(ch->ahb + ISP_AHB_CFG0);

		sun60i_isp_frame_start(ch);
		sun60i_isp_stats_load(ch);

		/*
		 * The ISP has loaded the active buffer for this frame, so the
		 * buffer it used before the previous switch is free again.
		 */
		ch->retire_load_idx = -1;

		if (mbuf) {
			sun60i_isp_writel(ch->load_dma[ch->ready_load_idx] >> 2,
					  ch->ahb + ISP_AHB_LOAD_ADDR);
			ch->retire_load_idx = ch->active_load_idx;
			ch->active_load_idx = ch->ready_load_idx;
			ch->ready_load_idx = -1;
			ch->ready_params = NULL;
			if (ch->ready_gamma)
				val |= ISP_AHB_GAMMA_UPDATE;

			mbuf->vb.sequence = ch->frame_sequence + 1;
			mbuf->vb.vb2_buf.timestamp = ktime_get_ns();
			vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
		val |= ISP_AHB_PARA_READY;
		sun60i_isp_writel(val, ch->ahb + ISP_AHB_CFG0);

		if (!list_empty(&ch->params.buf_list))
			queue_work(system_highpri_wq, &ch->params_work);
	}

	if (unlikely(status & ISP_IRQ_ERRORS)) {
		for (i = 0; i < ARRAY_SIZE(sun60i_isp_errors); i++)
			if (status & sun60i_isp_errors[i].mask)
				ch->errors[i]++;

		dev_warn_ratelimited(isp->dev,
				     "ISP ch%u IRQ error status: 0x%08x (inter0: 0x%08x, inter1: 0x%08x, inter2: 0x%08x)\n",
				     id, status,
				     sun60i_isp_readl(ch->ahb + ISP_AHB_INTER_STAT0),
				     sun60i_isp_readl(ch->ahb + ISP_AHB_INTER_STAT1),
				     sun60i_isp_readl(ch->ahb + ISP_AHB_INTER_STAT2));
	}

	spin_unlock(&isp->lock);

	return IRQ_HANDLED;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_irq_handler);

/* Sink formats: 10-bit Bayer, the only input the driver sets up */
static const struct {
	u32 code;
	u32 bayer;
} sun60i_isp_sink_formats[] = {
	{ MEDIA_BUS_FMT_SBGGR10_1X10, ISP_BGGR },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, ISP_GBRG },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, ISP_GRBG },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, ISP_RGGB },
};

#define SUN60I_ISP_SRC_CODE	MEDIA_BUS_FMT_UYVY8_1X16

/*
 * Input size limits: ISP602 minimum 320x192, width a multiple of 8, height
 * of 2 (Allwinner Linux ISP guide, table 2-1); maximum 5664x4248 in offline
 * mode, the only mode the driver uses (A733 user manual, CSIC features).
 */
#define SUN60I_ISP_MIN_WIDTH	320
#define SUN60I_ISP_MIN_HEIGHT	192
#define SUN60I_ISP_MAX_WIDTH	5664
#define SUN60I_ISP_MAX_HEIGHT	4248
#define SUN60I_ISP_WIDTH_ALIGN	8
#define SUN60I_ISP_HEIGHT_ALIGN	2
#define SUN60I_ISP_DEF_WIDTH	1920
#define SUN60I_ISP_DEF_HEIGHT	1080

VISIBLE_IF_KUNIT
int sun60i_isp_sink_format_index(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sun60i_isp_sink_formats); i++)
		if (sun60i_isp_sink_formats[i].code == code)
			return i;

	return -EINVAL;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_sink_format_index);

/* @code is a validated sink format */
VISIBLE_IF_KUNIT
u32 sun60i_isp_mbus_to_bayer(u32 code)
{
	int i = sun60i_isp_sink_format_index(code);

	if (WARN_ON(i < 0))
		i = 0;

	return sun60i_isp_sink_formats[i].bayer;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_mbus_to_bayer);

VISIBLE_IF_KUNIT
irqreturn_t sun60i_isp_tdm_irq_handler(int irq, void *dev_id)
{
	struct sun60i_isp_dev *isp = dev_id;
	u32 status, st0 = 0, st1 = 0;
	unsigned int i;

	spin_lock(&isp->lock);

	/* TDM registers are accessible only while TDM200 runs */
	if (!isp->tdm_active) {
		spin_unlock(&isp->lock);
		return IRQ_NONE;
	}

	status = sun60i_isp_readl(isp->tdm_regs + TDM_INT_STATUS0_REG);
	if (!status) {
		spin_unlock(&isp->lock);
		return IRQ_NONE;
	}

	sun60i_isp_writel(status, isp->tdm_regs + TDM_INT_STATUS0_REG);

	if (status & TDM_IRQ_RX0_FRM_DONE)
		isp->ch[0].tdm_rx_frames++;
	if (status & TDM_IRQ_RX1_FRM_DONE)
		isp->ch[1].tdm_rx_frames++;
	if (status & TDM_IRQ_TX_FRM_DONE) {
		isp->tdm_tx_frames++;
		wake_up(&isp->tdm_wq);
	}

	if (unlikely(status & TDM_IRQ_ERRORS)) {
		for (i = 0; i < ARRAY_SIZE(sun60i_isp_tdm_errors); i++)
			if (status & sun60i_isp_tdm_errors[i].mask)
				isp->tdm_errors[i]++;

		st0 = sun60i_isp_readl(isp->tdm_regs + TDM_INTERNAL_STATUS0_REG);
		st1 = sun60i_isp_readl(isp->tdm_regs + TDM_INTERNAL_STATUS1_REG);
		if (st0)
			sun60i_isp_writel(st0, isp->tdm_regs + TDM_INTERNAL_STATUS0_REG);
		if (st1)
			sun60i_isp_writel(st1, isp->tdm_regs + TDM_INTERNAL_STATUS1_REG);

		dev_warn_ratelimited(isp->dev,
				     "TDM IRQ error status=0x%08x st0=0x%08x st1=0x%08x rx0_fe=0x%08x rx1_fe=0x%08x\n",
				     status, st0, st1,
				     sun60i_isp_readl(isp->tdm_regs + TDM_RX_FRAME_ERR_REG(0)),
				     sun60i_isp_readl(isp->tdm_regs + TDM_RX_FRAME_ERR_REG(1)));
	}

	spin_unlock(&isp->lock);

	return IRQ_HANDLED;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_tdm_irq_handler);

static void sun60i_isp_tdm_free_ch_bufs(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_dev *isp = ch->isp;
	int i;

	for (i = 0; i < TDM_OFFLINE_BUF_NUM; i++) {
		if (ch->tdm_buf[i]) {
			dma_free_coherent(isp->dev, ch->tdm_buf_size,
					  ch->tdm_buf[i], ch->tdm_dma[i]);
			ch->tdm_buf[i] = NULL;
			ch->tdm_dma[i] = 0;
		}
	}
	ch->tdm_buf_size = 0;
}

static int sun60i_isp_tdm_alloc_ch_bufs(struct sun60i_isp_ch *ch,
					u32 width, u32 height)
{
	struct sun60i_isp_dev *isp = ch->isp;
	size_t stride, size;
	int i;

	/* Match vin_tdm.c TDM_RX_PKG_EN packed 10-bit buffer sizing */
	stride = ALIGN(DIV_ROUND_UP(width * 10, 8), 32);
	size = PAGE_ALIGN(stride * height + 4096);
	ch->tdm_buf_size = size;

	for (i = 0; i < TDM_OFFLINE_BUF_NUM; i++) {
		ch->tdm_buf[i] = dma_alloc_coherent(isp->dev, size,
						    &ch->tdm_dma[i],
						    GFP_KERNEL);
		if (!ch->tdm_buf[i]) {
			dev_err(isp->dev,
				"TDM ch%u failed to allocate buffer %d (%zu bytes)\n",
				ch->id, i, size);
			sun60i_isp_tdm_free_ch_bufs(ch);
			return -ENOMEM;
		}
	}

	return 0;
}

/* Must be called with isp->lock held */
VISIBLE_IF_KUNIT
void sun60i_isp_tdm_global_start(struct sun60i_isp_dev *isp)
{
	/* Global TDM200 offline mode configuration (staged enable per vendor BSP) */
	sun60i_isp_writel(TDM_TOP_EN, isp->tdm_regs + TDM_GLOBAL_CFG0_REG);
	sun60i_isp_writel(TDM_TOP_EN | TDM_EN,
			  isp->tdm_regs + TDM_GLOBAL_CFG0_REG);
	sun60i_isp_writel(TDM_TOP_EN | TDM_EN | TDM_RX_WORK_MODE_OFFLINE |
			  (TDM_RX_CHN_LINEARX4 << TDM_RX_CHN_CFG_MODE_SHIFT) |
			  (TDM_TX_CHN_NONE << TDM_TX_CHN_CFG_MODE_SHIFT),
			  isp->tdm_regs + TDM_GLOBAL_CFG0_REG);

	/* TDM TX blanking, cycle timing, and FIFO depths */
	sun60i_isp_writel(TDM_TX_HBLANK_OFFLINE & TDM_TX_H_BLANK_MASK,
			  isp->tdm_regs + TDM_TX_CFG1_REG);
	sun60i_isp_writel((TDM_TX_VBLANK_FE_OFFLINE << TDM_TX_V_BLANK_FE_SHIFT) |
			  (TDM_TX_VBLANK_BE_OFFLINE << TDM_TX_V_BLANK_BE_SHIFT),
			  isp->tdm_regs + TDM_TX_CFG2_REG);
	sun60i_isp_writel(TDM_TX_T1_CYCLE_DEFAULT,
			  isp->tdm_regs + TDM_TX_TIME1_CYCLE_REG);
	sun60i_isp_writel(TDM_TX_T2_CYCLE_OFFLINE,
			  isp->tdm_regs + TDM_TX_TIME2_CYCLE_REG);
	sun60i_isp_writel((TDM_OFFLINE_HEAD_FIFO_DEPTH << TDM_TX_HEAD_FIFO_SHIFT) |
			  (TDM_OFFLINE_DATA_FIFO_DEPTH << TDM_TX_DATA_FIFO_SHIFT),
			  isp->tdm_regs + TDM_TX_FIFO_DEPTH_REG);
	/*
	 * Like TDM_RX_CFG0_REG, TDM_TX_CAP_EN (bit 1) must be written in a
	 * separate write after TDM_TX_EN (bit 0) is already asserted.
	 */
	sun60i_isp_writel(TDM_TX_EN, isp->tdm_regs + TDM_TX_CFG0_REG);
	sun60i_isp_writel(TDM_TX_EN | TDM_TX_CAP_EN,
			  isp->tdm_regs + TDM_TX_CFG0_REG);

	/* Clear and unmask TDM interrupts */
	sun60i_isp_writel(TDM_IRQ_ALL, isp->tdm_regs + TDM_INT_STATUS0_REG);
	sun60i_isp_writel(0xffffffff, isp->tdm_regs + TDM_INTERNAL_STATUS0_REG);
	sun60i_isp_writel(0xffffffff, isp->tdm_regs + TDM_INTERNAL_STATUS1_REG);
	if (isp->tdm_irq > 0)
		sun60i_isp_writel(TDM_IRQ_ENABLE_MASK,
				  isp->tdm_regs + TDM_INT_BYPASS0_REG);

	isp->tdm_tx_frames = 0;
	isp->tdm_active = true;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_tdm_global_start);

/* Must be called with isp->lock held */
VISIBLE_IF_KUNIT
void sun60i_isp_tdm_global_stop(struct sun60i_isp_dev *isp)
{
	sun60i_isp_writel(0, isp->tdm_regs + TDM_INT_BYPASS0_REG);
	sun60i_isp_writel(TDM_IRQ_ALL, isp->tdm_regs + TDM_INT_STATUS0_REG);
	sun60i_isp_writel(0, isp->tdm_regs + TDM_TX_CFG0_REG);
	sun60i_isp_writel(0, isp->tdm_regs + TDM_GLOBAL_CFG0_REG);
	sun60i_isp_writel(0xffffffff, isp->tdm_regs + TDM_INTERNAL_STATUS0_REG);
	sun60i_isp_writel(0xffffffff, isp->tdm_regs + TDM_INTERNAL_STATUS1_REG);
	isp->tdm_active = false;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_tdm_global_stop);

/* Must be called with isp->lock held */
VISIBLE_IF_KUNIT
void sun60i_isp_tdm_rx_start(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_dev *isp = ch->isp;
	unsigned int id = ch->id;
	u32 width = ch->format.width;
	u32 height = ch->format.height;
	u32 bayer = sun60i_isp_mbus_to_bayer(ch->format.code);
	u32 line_words = ALIGN(DIV_ROUND_UP(width * 10, 32), 8);
	u32 cfg0;
	int i;

	/* TDM RX[id] geometry, FIFO depths, and packed line words */
	sun60i_isp_writel(((height << TDM_RX_HEIGHT_SHIFT) & TDM_RX_HEIGHT_MASK) |
			  ((width << TDM_RX_WIDTH_SHIFT) & TDM_RX_WIDTH_MASK),
			  isp->tdm_regs + TDM_RX_CFG1_REG(id));
	sun60i_isp_writel((TDM_OFFLINE_DATA_FIFO_DEPTH << TDM_RX_DATA_FIFO_DEPTH_SHIFT) |
			  (TDM_OFFLINE_HEAD_FIFO_DEPTH << TDM_RX_HEAD_FIFO_DEPTH_SHIFT) |
			  (line_words & TDM_RX_PKG_LINE_WORDS_MASK),
			  isp->tdm_regs + TDM_RX_FIFO_DEPTH_REG(id));

	/* Configure RX[id] and enable RX before pushing DMA buffer addresses */
	cfg0 = (TDM_INPUT_10BIT << TDM_RX_INPUT_BIT_SHIFT) |
	       (bayer << TDM_RX_INPUT_FMT_SHIFT) |
	       (TDM_DDRSIZE_512B << TDM_RX_MIN_DDR_SIZE_SHIFT) |
	       ((TDM_OFFLINE_BUF_NUM - 1) << TDM_RX_BUF_NUM_SHIFT) |
	       TDM_RX_PKG_EN | TDM_RX_TX_EN;
	sun60i_isp_writel(cfg0 | TDM_RX_EN,
			  isp->tdm_regs + TDM_RX_CFG0_REG(id));

	/*
	 * TDM_RX_CFG2 feeds a 16-entry address ring whose write pointer is
	 * reset only by the CSIC bus reset, which stays deasserted while any
	 * camera runs. Push all 16 entries, the real buffers followed by
	 * zeros, as the vendor driver does (vin_tdm.c), so that the ring
	 * pointer returns to the same place and a restart never uses the
	 * addresses of a previous session's freed buffers.
	 */
	for (i = 0; i < TDM_RX_ADDR_RING_LEN; i++)
		sun60i_isp_writel(i < TDM_OFFLINE_BUF_NUM ? ch->tdm_dma[i] >> 2 : 0,
				  isp->tdm_regs + TDM_RX_CFG2_REG(id));

	/*
	 * TDM200 requires TDM_RX_CAP_EN (bit 1) to be set in a separate write
	 * after TDM_RX_EN (bit 0) is already asserted; writing both together
	 * drops CAP_EN on A733 silicon.
	 */
	sun60i_isp_writel(cfg0 | TDM_RX_EN | TDM_RX_CAP_EN,
			  isp->tdm_regs + TDM_RX_CFG0_REG(id));

	ch->tdm_rx_frames = 0;
	ch->tdm_rx_active = true;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_tdm_rx_start);

/* Must be called with isp->lock held */
static void sun60i_isp_tdm_rx_stop(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_dev *isp = ch->isp;
	unsigned int id = ch->id;

	dev_dbg(isp->dev,
		"TDM ch%u stop: gcfg=0x%08x ist=0x%08x rx_cfg=0x%08x rx_fe=0x%08x rx_st=0x%08x tx_cfg=0x%08x tx_st=0x%08x rx_f=%lu tx_f=%llu isp_f=%llu\n",
		id,
		sun60i_isp_readl(isp->tdm_regs + TDM_GLOBAL_CFG0_REG),
		sun60i_isp_readl(isp->tdm_regs + TDM_INT_STATUS0_REG),
		sun60i_isp_readl(isp->tdm_regs + TDM_RX_CFG0_REG(id)),
		sun60i_isp_readl(isp->tdm_regs + TDM_RX_FRAME_ERR_REG(id)),
		sun60i_isp_readl(isp->tdm_regs + TDM_RX_STATUS_REG(id)),
		sun60i_isp_readl(isp->tdm_regs + TDM_TX_CFG0_REG),
		sun60i_isp_readl(isp->tdm_regs + TDM_TX_CTRL_ST_REG),
		ch->tdm_rx_frames, isp->tdm_tx_frames,
		(u64)ch->frame_sequence + 1);

	sun60i_isp_writel(0, isp->tdm_regs + TDM_RX_CFG0_REG(id));
	ch->tdm_rx_active = false;
}

/*
 * Fit a grid of cols x rows statistics windows into the frame and centre it,
 * as the vendor library does for AWB (__isp_set_awb_win()): one window is
 * the frame size divided by the grid, at most max_w x max_h pixels.
 */
static void sun60i_isp_set_stat_grid(u32 *load, unsigned int start_reg,
				     unsigned int size_reg, u32 width,
				     u32 height, u32 cols, u32 rows,
				     u32 max_w, u32 max_h, u32 *win_w,
				     u32 *win_h)
{
	u32 w = min(width / cols, max_w);
	u32 h = min(height / rows, max_h);

	sun60i_isp_img_update(load, start_reg,
			      (u32)~(ISP_STAT_WIN_HSTART | ISP_STAT_WIN_VSTART),
			      FIELD_PREP(ISP_STAT_WIN_HSTART,
					 (width - w * cols) / 2) |
			      FIELD_PREP(ISP_STAT_WIN_VSTART,
					 (height - h * rows) / 2));
	sun60i_isp_img_update(load, size_reg,
			      (u32)~(ISP_STAT_WIN_WIDTH | ISP_STAT_WIN_HEIGHT),
			      FIELD_PREP(ISP_STAT_WIN_WIDTH, w) |
			      FIELD_PREP(ISP_STAT_WIN_HEIGHT, h));
	*win_w = w;
	*win_h = h;
}

/*
 * Statistics windows for the frame size. The default table has an AE grid of
 * 24 x 18 windows of 80x60 pixels (1920x1080) and a HIST0 window of
 * 1920x1080, but an AWB grid of 32 x 24 windows of 80x60 pixels, which
 * covers 2560x1440. AWB and HIST0 enabled with these defaults on a 1920x1080
 * frame stopped the ISP in WRITE_SDRAM, where it writes the statistics out;
 * the AWB grid is the setting that does not fit the frame. The width and
 * height limits of set_fmt keep every window within its register field.
 */
VISIBLE_IF_KUNIT
void sun60i_isp_init_stat_windows(struct sun60i_isp_ch *ch, u32 *load,
				  u32 width, u32 height)
{
	u32 ae_w, ae_h, awb_w, awb_h;

	/* AE: 24 x 18 windows, and the pixel count of one window */
	sun60i_isp_set_stat_grid(load, ISP_LOAD_AE_WIN_START,
				 ISP_LOAD_AE_WIN_SIZE, width, height,
				 ISP_AE_WIN_COLS, ISP_AE_WIN_ROWS,
				 ISP_AE_WIN_MAX, ISP_AE_WIN_MAX, &ae_w, &ae_h);
	sun60i_isp_img_update(load, ISP_LOAD_AE_WIN_PIXELS,
			      (u32)~ISP_AE_WIN_PIXELS,
			      FIELD_PREP(ISP_AE_WIN_PIXELS, ae_w * ae_h));

	/* AWB: 32 x 24 windows */
	sun60i_isp_set_stat_grid(load, ISP_LOAD_AWB_WIN_START,
				 ISP_LOAD_AWB_WIN_SIZE, width, height,
				 ISP_AWB_WIN_COLS, ISP_AWB_WIN_ROWS,
				 ISP_AWB_WIN_MAX_WIDTH, ISP_AWB_WIN_MAX_HEIGHT,
				 &awb_w, &awb_h);

	/* HIST0: the whole frame */
	sun60i_isp_img_update(load, ISP_LOAD_HIST0_WIN_START,
			      (u32)~(ISP_STAT_WIN_HSTART | ISP_STAT_WIN_VSTART),
			      0);
	sun60i_isp_img_update(load, ISP_LOAD_HIST0_WIN_SIZE,
			      (u32)~(ISP_HIST_WIN_WIDTH | ISP_HIST_WIN_HEIGHT),
			      FIELD_PREP(ISP_HIST_WIN_WIDTH, width) |
			      FIELD_PREP(ISP_HIST_WIN_HEIGHT, height));

	/*
	 * AWB from the raw data after lens shading (ST_LSC), the tap AE and
	 * HIST0 use, instead of the default ST_LTM after PLTM, a block the
	 * driver does not enable.
	 *
	 * Shifts: the vendor library sets them from the data width at the tap
	 * (isp_manage.c): AE and AWB st_msc - 12, HIST st_msc - 8. The
	 * pipeline is 12 bits wide here (step 6), so AE and AWB give 12-bit
	 * means with shift 0 and HIST0 gives 256 bins with shift 4. The
	 * default table (AE and AWB 4) is for a 16-bit tap: on the A733 it
	 * gave 8-bit AE means and only 16 used histogram bins.
	 */
	sun60i_isp_img_update(load, ISP_LOAD_STAT_SRC,
			      (u32)~ISP_STAT_SRC_AWB_SEL,
			      FIELD_PREP(ISP_STAT_SRC_AWB_SEL,
					 ISP_STAT_AWB_SEL_LSC));
	sun60i_isp_img_update(load, ISP_LOAD_AE_CFG, (u32)~ISP_AE_SHIFT0,
			      FIELD_PREP(ISP_AE_SHIFT0, 0));
	sun60i_isp_img_update(load, ISP_LOAD_AWB_CFG, (u32)~ISP_STAT_SHIFT,
			      FIELD_PREP(ISP_STAT_SHIFT, 0));
	sun60i_isp_img_update(load, ISP_LOAD_HIST0_CFG, (u32)~ISP_STAT_SHIFT,
			      FIELD_PREP(ISP_STAT_SHIFT, 4));

	dev_dbg(ch->isp->dev,
		"ch%u stats: AE %ux%u windows, AWB %ux%u windows, HIST0 %ux%u\n",
		ch->id, ae_w, ae_h, awb_w, awb_h, width, height);
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_init_stat_windows);

/*
 * Build the default load image in ch->load_img for the current format. Each
 * stream start begins from these defaults; parameters of an earlier session
 * are not kept, as in rkisp1_params_pre_configure() and
 * c3_isp_params_pre_cfg(). BLC stays disabled (default MODULE_BYPASS1 has
 * only WB): userspace sends the sensor black level in a params buffer.
 */
VISIBLE_IF_KUNIT
void sun60i_isp_init_load_image(struct sun60i_isp_ch *ch,
				u32 width, u32 height)
{
	struct sun60i_isp_dev *isp = ch->isp;
	u32 bayer = sun60i_isp_mbus_to_bayer(ch->format.code);
	u32 *load = ch->load_img;
	u32 *gamma;
	u32 *seed;
	u32 i;

	/* 1. Copy default register values */
	memcpy(load, isp602_default_reg, ISP_LOAD_REG_SIZE);
	memset((u8 *)load + ISP_LOAD_REG_SIZE, 0,
	       ISP_LOAD_DRAM_SIZE - ISP_LOAD_REG_SIZE);

	/* 2. Apply SoC variant table overrides if present */
	if (isp->variant->has_override)
		memcpy((u8 *)load + ISP_LOAD_SOC_CFG,
		       isp->variant->override_words,
		       sizeof(isp->variant->override_words));

	/* A523 takes the save-load buffer address from the load buffer */
	if (!isp->variant->has_save_load_reg)
		load[ISP_LOAD_SAVE_LOAD_ADDR_A523 / 4] = ch->save_load_dma >> 2;

	/* 3. Input Bayer format, also in the save-load random seed */
	sun60i_isp_img_update(load, ISP_LOAD_GLOBAL_CFG0, ~0x7, bayer);

	seed = (u32 *)ch->save_load_buf + ISP_SAVE_LOAD_RANDOM_SEED / 4;
	*seed = (*seed & ~(0x7 << 28)) | (bayer << 28);

	/* 4. Frame dimensions */
	load[ISP_LOAD_INPUT_SIZE / 4] = (height << 16) | width;
	load[ISP_LOAD_VALID_SIZE / 4] = (height << 16) | width;
	load[ISP_LOAD_VALID_START / 4] = 0;

	/* 4b. Statistics windows and sources for this frame size */
	sun60i_isp_init_stat_windows(ch, load, width, height);

	/* 5. Speed mode 3, last blank cycle 5, as the vendor driver sets */
	sun60i_isp_img_update(load, ISP_LOAD_GLOBAL_CFG1,
			      (u32)~(ISP_CFG1_SPEED_MODE |
				     ISP_CFG1_LAST_BLANK_CYCLE),
			      FIELD_PREP(ISP_CFG1_SPEED_MODE, 3) |
			      FIELD_PREP(ISP_CFG1_LAST_BLANK_CYCLE, 5));

	/* 6. Channel 0: 10-bit input (bits 8:4 = 10) -> 12-bit internal (bits 20:16 = 12) */
	load[ISP_LOAD_CH0_EXPAND_CFG0 / 4] = 0x000c00a0;

	/*
	 * 7. Disable D3D (no reference buffers), enable gamma and the AE, AWB
	 * and HIST0 statistics, whose windows step 4b fitted to the frame.
	 * The default table enables only WB gain (MODULE_BYPASS1 = 0x80). The
	 * other statistics blocks stay off: a block enabled without its
	 * configuration can stop the ISP after the first frame (seen on the
	 * A733 with AFS, and with AWB before its windows were set).
	 */
	sun60i_isp_img_update(load, ISP_LOAD_MODULE_BYPASS1,
			      (u32)~ISP_MOD1_D3D_EN,
			      ISP_MOD1_GAMMA_EN | ISP_MOD1_AE_EN |
			      ISP_MOD1_AWB_EN | ISP_MOD1_HIST0_EN);

	/* 7b. Populate 10-bit packed RGB Gamma LUT (gamma ~2.0 via int_sqrt) */
	gamma = &load[ISP_LOAD_GAMMA_OFFSET / 4];
	for (i = 0; i < ISP_GAMMA_TBL_LEN; i++) {
		u32 v = min_t(u32, int_sqrt(i * 1023), 1023);

		gamma[i] = v | (v << 10) | (v << 20);
	}
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_init_load_image);

static int sun60i_isp_hw_power_on(struct sun60i_isp_dev *isp)
{
	int ret;

	ret = pm_runtime_resume_and_get(isp->dev);
	if (ret < 0)
		return ret;

	ret = clk_prepare_enable(isp->clk_bus);
	if (ret)
		goto err_pm;

	ret = clk_prepare_enable(isp->clk_ram);
	if (ret)
		goto err_clk_bus;

	ret = clk_prepare_enable(isp->clk_mod);
	if (ret)
		goto err_clk_ram;

	if (isp->rst) {
		ret = reset_control_deassert(isp->rst);
		if (ret)
			goto err_clk_mod;
	}

	return 0;

err_clk_mod:
	clk_disable_unprepare(isp->clk_mod);
err_clk_ram:
	clk_disable_unprepare(isp->clk_ram);
err_clk_bus:
	clk_disable_unprepare(isp->clk_bus);
err_pm:
	pm_runtime_put(isp->dev);
	return ret;
}

static void sun60i_isp_hw_power_off(struct sun60i_isp_dev *isp)
{
	if (isp->rst)
		reset_control_assert(isp->rst);

	clk_disable_unprepare(isp->clk_mod);
	clk_disable_unprepare(isp->clk_ram);
	clk_disable_unprepare(isp->clk_bus);
	pm_runtime_put(isp->dev);
}

/*
 * Wait until the ISP is no longer processing a frame of channel @id, as the
 * vendor driver does before it stops an offline channel (sunxi_isp.c): the
 * ISP still reads the TDM buffers and writes the save buffer of a frame it
 * has started.
 */
VISIBLE_IF_KUNIT
bool sun60i_isp_ch_busy(u32 inter1, unsigned int id)
{
	u32 state = FIELD_GET(ISP_INTER1_STATUS, inter1);

	if (FIELD_GET(ISP_INTER1_CUR_ID, inter1) != id)
		return false;

	return state == ISP_INTER1_ISP_PRO0 || state == ISP_INTER1_ISP_PRO1 ||
	       state == ISP_INTER1_WRITE_SDRAM ||
	       state == ISP_INTER1_FINISH_END_WAIT;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_ch_busy);

VISIBLE_IF_KUNIT
void sun60i_isp_wait_idle(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_dev *isp = ch->isp;
	u32 val;
	int ret;

	ret = readx_poll_timeout(sun60i_isp_readl,
				 ch->ahb + ISP_AHB_INTER_STAT1, val,
				 !sun60i_isp_ch_busy(val, ch->id),
				 500, SUN60I_ISP_STOP_TIMEOUT_US);
	if (ret)
		dev_warn(isp->dev, "ch%u: ISP still busy at stop (0x%08x)\n",
			 ch->id, val);
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_wait_idle);

/*
 * After a TDM RX channel is disabled, TX may still read its last frame from
 * the RX buffers. When other channels keep TDM200 running, wait for the next
 * TX frame done, as the vendor driver does (vin_tdm.c), before the buffers
 * are freed.
 */
static void sun60i_isp_tdm_wait_tx_done(struct sun60i_isp_dev *isp)
{
	unsigned long timeout = usecs_to_jiffies(SUN60I_ISP_STOP_TIMEOUT_US);
	unsigned long flags;
	u64 frames;
	u32 val;
	int ret;

	if (isp->tdm_irq > 0) {
		spin_lock_irqsave(&isp->lock, flags);
		frames = isp->tdm_tx_frames;
		spin_unlock_irqrestore(&isp->lock, flags);

		ret = wait_event_timeout(isp->tdm_wq,
					 READ_ONCE(isp->tdm_tx_frames) != frames,
					 timeout) ? 0 : -ETIMEDOUT;
	} else {
		sun60i_isp_writel(TDM_IRQ_TX_FRM_DONE,
				  isp->tdm_regs + TDM_INT_STATUS0_REG);
		ret = readx_poll_timeout(sun60i_isp_readl,
					 isp->tdm_regs + TDM_INT_STATUS0_REG,
					 val, val & TDM_IRQ_TX_FRM_DONE,
					 1000, SUN60I_ISP_STOP_TIMEOUT_US);
	}

	if (ret)
		dev_warn(isp->dev, "TDM TX frame done timeout at stop\n");
}

/* Called with isp->stream_lock held */
static void sun60i_isp_stream_stop(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_dev *isp = ch->isp;
	unsigned long flags;
	bool last;

	/*
	 * Stop the input first: TDM RX of this channel, then ISP capture of
	 * this channel and its interrupts. Clearing ch->streaming under the
	 * lock keeps the interrupt handler away from the registers from here.
	 */
	spin_lock_irqsave(&isp->lock, flags);
	if (ch->tdm_rx_active)
		sun60i_isp_tdm_rx_stop(ch);
	sun60i_isp_writel(0, ch->ahb + ISP_AHB_CFG0);
	sun60i_isp_writel(0, ch->ahb + ISP_AHB_INT_BYPASS);
	sun60i_isp_writel(0xffffffff, ch->ahb + ISP_AHB_INT_STATUS);
	ch->streaming = false;
	isp->stream_count--;
	last = isp->stream_count == 0;
	spin_unlock_irqrestore(&isp->lock, flags);

	synchronize_irq(ch->irq);

	if (isp->tdm_active)
		sun60i_isp_wait_idle(ch);

	if (!last) {
		if (ch->tdm_buf[0])
			sun60i_isp_tdm_wait_tx_done(isp);
	} else {
		spin_lock_irqsave(&isp->lock, flags);
		sun60i_isp_writel(0, isp->regs + ISP_TOP_CFG0_REG);
		if (isp->tdm_active)
			sun60i_isp_tdm_global_stop(isp);
		spin_unlock_irqrestore(&isp->lock, flags);

		if (isp->tdm_irq > 0)
			synchronize_irq(isp->tdm_irq);

		/* TX stops at once with TDM200; let a burst in flight end */
		usleep_range(1000, 1100);
		sun60i_isp_hw_power_off(isp);
	}

	/* ch->streaming is false: the worker cannot make a buffer ready */
	cancel_work_sync(&ch->params_work);
	sun60i_isp_params_drop_ready(ch);

	/* The channel is idle: the ISP writes no stats buffer any more */
	sun60i_isp_stats_reclaim(ch);
	wake_up(&ch->stats_wq);

	sun60i_isp_tdm_free_ch_bufs(ch);
}

/*
 * The version register reads 0 unless the CSI has enabled the CSIC ISP
 * clock gate, which it does only for streaming, so read it at stream start
 * as the vendor driver does (sunxi_isp_subdev_init()). Keep the first
 * non-zero value. Called with stream_lock held and the ISP powered.
 */
VISIBLE_IF_KUNIT
void sun60i_isp_read_version(struct sun60i_isp_dev *isp)
{
	u32 ver;

	if (isp->isp_ver)
		return;

	sun60i_isp_writel(ISP_TOP_VER_RD_EN, isp->regs + ISP_TOP_CFG0_REG);
	ver = sun60i_isp_readl(isp->regs + ISP_VER_CFG_REG);
	sun60i_isp_writel(0, isp->regs + ISP_TOP_CFG0_REG);

	if (!ver) {
		dev_dbg(isp->dev, "ISP version reads 0\n");
		return;
	}

	isp->isp_ver = ver;
	dev_info(isp->dev, "ISP version 0x%08x (%lx.%lx)\n", ver,
		 FIELD_GET(ISP_VER_BIG_MASK, ver),
		 FIELD_GET(ISP_VER_SMALL_MASK, ver));
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_read_version);

static int sun60i_isp_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct sun60i_isp_ch *ch = to_sun60i_isp_ch(sd);
	struct sun60i_isp_dev *isp = ch->isp;
	struct v4l2_subdev_state *state;
	struct sun60i_isp_meta_buf *mbuf;
	unsigned long flags;
	u32 val;
	int ret;

	mutex_lock(&isp->stream_lock);

	if (enable) {
		bool use_tdm = isp->tdm_regs && tdm_offline;
		bool first_stream = (isp->stream_count == 0);

		if (ch->streaming) {
			mutex_unlock(&isp->stream_lock);
			return 0;
		}

		/* Latch the validated sink format for this session */
		state = v4l2_subdev_lock_and_get_active_state(sd);
		ch->format = *v4l2_subdev_state_get_format(state,
							   SUN60I_ISP_PAD_SINK);
		v4l2_subdev_unlock_state(state);

		if (use_tdm) {
			ret = sun60i_isp_tdm_alloc_ch_bufs(ch, ch->format.width,
							   ch->format.height);
			if (ret) {
				mutex_unlock(&isp->stream_lock);
				return ret;
			}
		}

		if (first_stream) {
			ret = sun60i_isp_hw_power_on(isp);
			if (ret) {
				if (use_tdm)
					sun60i_isp_tdm_free_ch_bufs(ch);
				mutex_unlock(&isp->stream_lock);
				return ret;
			}
			sun60i_isp_read_version(isp);
		}

		/*
		 * Write the defaults, then apply the first queued params
		 * buffer, if any, before frame 0. The channel interrupt and the
		 * params worker are not running yet.
		 */
		sun60i_isp_init_load_image(ch, ch->format.width,
					   ch->format.height);

		spin_lock_irqsave(&isp->lock, flags);
		mbuf = NULL;
		if (ch->params.streaming)
			mbuf = list_first_entry_or_null(&ch->params.buf_list,
							struct sun60i_isp_meta_buf,
							list);
		if (mbuf)
			list_del(&mbuf->list);
		spin_unlock_irqrestore(&isp->lock, flags);

		if (mbuf) {
			sun60i_isp_params_apply(ch->load_img, &mbuf->shadow->hw);
			mbuf->vb.sequence = 0;
			mbuf->vb.vb2_buf.timestamp = ktime_get_ns();
			vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
		memcpy(ch->load_buf[0], ch->load_img, ISP_LOAD_DRAM_SIZE);

		spin_lock_irqsave(&isp->lock, flags);

		ch->stats_cur = NULL;
		ch->stats_next = NULL;
		ch->active_load_idx = 0;
		ch->retire_load_idx = -1;
		ch->ready_load_idx = -1;
		ch->ready_params = NULL;

		/* Configure per-channel base physical addresses (>> 2 shift) */
		sun60i_isp_writel(ch->save_dma >> 2, ch->ahb + ISP_AHB_SAVE_ADDR);
		sun60i_isp_writel(ch->load_dma[0] >> 2,
				  ch->ahb + ISP_AHB_LOAD_ADDR);
		if (isp->variant->has_save_load_reg)
			sun60i_isp_writel(ch->save_load_dma >> 2,
					  ch->ahb + ISP_AHB_SAVE_LOAD_ADDR);

		/* Clear pending IRQs and unmask operational and error interrupts */
		sun60i_isp_writel(0xffffffff, ch->ahb + ISP_AHB_INT_STATUS);
		sun60i_isp_writel(ISP_IRQ_ENABLE_MASK, ch->ahb + ISP_AHB_INT_BYPASS);

		/* Start global TDM200, then this channel's TDM200 RX, then ISP TOP */
		if (first_stream && use_tdm)
			sun60i_isp_tdm_global_start(isp);

		if (use_tdm)
			sun60i_isp_tdm_rx_start(ch);

		if (first_stream) {
			val = ISP_TOP_EN;
			sun60i_isp_writel(val, isp->regs + ISP_TOP_CFG0_REG);
			if (use_tdm) {
				val |= ISP_TOP_MODE_OFFLINE;
				sun60i_isp_writel(val,
						  isp->regs + ISP_TOP_CFG0_REG);
			}
			val |= ISP_TOP_CAP_EN;
			sun60i_isp_writel(val, isp->regs + ISP_TOP_CFG0_REG);
		}

		/* Arm Gamma LUT and trigger per-channel capture start */
		val = ISP_AHB_GAMMA_UPDATE | ISP_AHB_PARA_READY | ISP_AHB_CAP_EN;
		sun60i_isp_writel(val, ch->ahb + ISP_AHB_CFG0);

		ch->streaming = true;
		/* The first PARA_LOAD starts frame 0 */
		ch->frame_sequence = -1;
		isp->stream_count++;

		spin_unlock_irqrestore(&isp->lock, flags);
		mutex_unlock(&isp->stream_lock);

		/* Build the next queued params buffer, if any */
		queue_work(system_highpri_wq, &ch->params_work);
		return 0;
	}

	if (!ch->streaming) {
		mutex_unlock(&isp->stream_lock);
		return 0;
	}

	sun60i_isp_stream_stop(ch);
	mutex_unlock(&isp->stream_lock);

	return 0;
}

static bool sun60i_isp_is_meta_pad(unsigned int pad)
{
	return pad == SUN60I_ISP_PAD_PARAMS || pad == SUN60I_ISP_PAD_STATS;
}

VISIBLE_IF_KUNIT
int sun60i_isp_enum_mbus_code(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad == SUN60I_ISP_PAD_SINK) {
		if (code->index >= ARRAY_SIZE(sun60i_isp_sink_formats))
			return -EINVAL;
		code->code = sun60i_isp_sink_formats[code->index].code;
		return 0;
	}

	if (code->index > 0)
		return -EINVAL;

	code->code = sun60i_isp_is_meta_pad(code->pad) ?
		     MEDIA_BUS_FMT_METADATA_FIXED : SUN60I_ISP_SRC_CODE;

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_enum_mbus_code);

VISIBLE_IF_KUNIT
int sun60i_isp_enum_frame_size(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_frame_size_enum *fse)
{
	/* The params and stats pads carry no frame size, as rkisp1 */
	if (sun60i_isp_is_meta_pad(fse->pad))
		return -ENOTTY;

	if (fse->index > 0)
		return -EINVAL;

	if (fse->pad == SUN60I_ISP_PAD_SINK) {
		if (sun60i_isp_sink_format_index(fse->code) < 0)
			return -EINVAL;
	} else if (fse->code != SUN60I_ISP_SRC_CODE) {
		return -EINVAL;
	}

	fse->min_width = SUN60I_ISP_MIN_WIDTH;
	fse->min_height = SUN60I_ISP_MIN_HEIGHT;
	fse->max_width = SUN60I_ISP_MAX_WIDTH;
	fse->max_height = SUN60I_ISP_MAX_HEIGHT;

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_enum_frame_size);

/* The source has the sink size: the ISP has no scaler or crop here */
static void sun60i_isp_propagate(struct v4l2_subdev_state *state)
{
	const struct v4l2_mbus_framefmt *sink;
	struct v4l2_mbus_framefmt *src;

	sink = v4l2_subdev_state_get_format(state, SUN60I_ISP_PAD_SINK);
	src = v4l2_subdev_state_get_format(state, SUN60I_ISP_PAD_SOURCE);

	src->width = sink->width;
	src->height = sink->height;
	src->code = SUN60I_ISP_SRC_CODE;
	src->field = V4L2_FIELD_NONE;
	src->colorspace = V4L2_COLORSPACE_SRGB;
	src->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	src->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	src->quantization = V4L2_QUANTIZATION_DEFAULT;
}

VISIBLE_IF_KUNIT
int sun60i_isp_set_fmt(struct v4l2_subdev *sd,
		       struct v4l2_subdev_state *state,
		       struct v4l2_subdev_format *fmt)
{
	struct sun60i_isp_ch *ch = to_sun60i_isp_ch(sd);
	struct v4l2_mbus_framefmt *sink;

	/* Only the sink format can be set; other pads follow from it */
	if (fmt->pad != SUN60I_ISP_PAD_SINK)
		return v4l2_subdev_get_fmt(sd, state, fmt);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && READ_ONCE(ch->streaming))
		return -EBUSY;

	sink = v4l2_subdev_state_get_format(state, SUN60I_ISP_PAD_SINK);

	if (sun60i_isp_sink_format_index(fmt->format.code) < 0)
		fmt->format.code = sun60i_isp_sink_formats[0].code;

	fmt->format.width = clamp_t(u32, ALIGN(fmt->format.width,
					       SUN60I_ISP_WIDTH_ALIGN),
				    SUN60I_ISP_MIN_WIDTH, SUN60I_ISP_MAX_WIDTH);
	fmt->format.height = clamp_t(u32, ALIGN(fmt->format.height,
						SUN60I_ISP_HEIGHT_ALIGN),
				     SUN60I_ISP_MIN_HEIGHT,
				     SUN60I_ISP_MAX_HEIGHT);
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;

	*sink = fmt->format;
	sun60i_isp_propagate(state);

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_set_fmt);

VISIBLE_IF_KUNIT
int sun60i_isp_init_state(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt *fmt;
	unsigned int pad;

	fmt = v4l2_subdev_state_get_format(state, SUN60I_ISP_PAD_SINK);
	*fmt = (struct v4l2_mbus_framefmt) {
		.width = SUN60I_ISP_DEF_WIDTH,
		.height = SUN60I_ISP_DEF_HEIGHT,
		.code = sun60i_isp_sink_formats[0].code,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.xfer_func = V4L2_XFER_FUNC_NONE,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
	sun60i_isp_propagate(state);

	for (pad = SUN60I_ISP_PAD_PARAMS; pad <= SUN60I_ISP_PAD_STATS; pad++) {
		fmt = v4l2_subdev_state_get_format(state, pad);
		*fmt = (struct v4l2_mbus_framefmt) {
			.code = MEDIA_BUS_FMT_METADATA_FIXED,
			.field = V4L2_FIELD_NONE,
		};
	}

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(sun60i_isp_init_state);

static int sun60i_isp_subscribe_event(struct v4l2_subdev *sd,
				      struct v4l2_fh *fh,
				      struct v4l2_event_subscription *sub)
{
	if (sub->type != V4L2_EVENT_FRAME_SYNC || sub->id != 0)
		return -EINVAL;

	return v4l2_event_subscribe(fh, sub, 0, NULL);
}

/*
 * Error and frame counters, for VIDIOC_LOG_STATUS and debugfs, as
 * imx-mipi-csis (mipi_csis_log_counters()) and rkisp1-debug.c do.
 */
static int sun60i_isp_log_status(struct v4l2_subdev *sd)
{
	struct sun60i_isp_ch *ch = to_sun60i_isp_ch(sd);
	struct sun60i_isp_dev *isp = ch->isp;
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&isp->lock, flags);

	dev_info(isp->dev, "ISP version 0x%08x\n", isp->isp_ver);
	dev_info(isp->dev, "ch%u: streaming %u, frame sequence %u\n",
		 ch->id, ch->streaming, ch->frame_sequence);
	for (i = 0; i < ARRAY_SIZE(sun60i_isp_errors); i++)
		if (ch->errors[i])
			dev_info(isp->dev, "ch%u: %s: %lu\n", ch->id,
				 sun60i_isp_errors[i].name, ch->errors[i]);

	dev_info(isp->dev, "tdm: rx%u frames %lu, tx frames %llu\n", ch->id,
		 ch->tdm_rx_frames, isp->tdm_tx_frames);
	for (i = 0; i < ARRAY_SIZE(sun60i_isp_tdm_errors); i++)
		if (isp->tdm_errors[i])
			dev_info(isp->dev, "tdm: %s: %lu\n",
				 sun60i_isp_tdm_errors[i].name,
				 isp->tdm_errors[i]);

	spin_unlock_irqrestore(&isp->lock, flags);

	return 0;
}

static void sun60i_isp_debugfs_init(struct sun60i_isp_dev *isp)
{
	struct dentry *dir;
	unsigned int i, c;
	char name[8];

	isp->debugfs_dir = debugfs_create_dir(dev_name(isp->dev), NULL);
	debugfs_create_x32("isp_version", 0444, isp->debugfs_dir,
			   &isp->isp_ver);

	for (c = 0; c < SUN60I_ISP_MAX_CH; c++) {
		struct sun60i_isp_ch *ch = &isp->ch[c];

		if (!ch->registered)
			continue;

		snprintf(name, sizeof(name), "ch%u", c);
		dir = debugfs_create_dir(name, isp->debugfs_dir);
		for (i = 0; i < ARRAY_SIZE(sun60i_isp_errors); i++)
			debugfs_create_ulong(sun60i_isp_errors[i].name, 0444,
					     dir, &ch->errors[i]);
		debugfs_create_ulong("tdm_rx_frames", 0444, dir,
				     &ch->tdm_rx_frames);
		/* Last frame started, 0xffffffff before the first one */
		debugfs_create_u32("frame_sequence", 0444, dir,
				   &ch->frame_sequence);
		/* Frames whose statistics the ISP has written (PARA_SAVE) */
		debugfs_create_u64("stats_saves", 0444, dir, &ch->stats_saves);
		/*
		 * MODULE_BYPASS1 of the last load image built: the defaults of
		 * the last stream start with the last params buffer applied,
		 * 0 before the first stream start
		 */
		debugfs_create_x32("module_bypass1", 0444, dir,
				   &ch->load_img[ISP_LOAD_MODULE_BYPASS1 / 4]);
	}

	if (!isp->tdm_regs)
		return;

	dir = debugfs_create_dir("tdm", isp->debugfs_dir);
	for (i = 0; i < ARRAY_SIZE(sun60i_isp_tdm_errors); i++)
		debugfs_create_ulong(sun60i_isp_tdm_errors[i].name, 0444, dir,
				     &isp->tdm_errors[i]);
	debugfs_create_u64("tx_frames", 0444, dir, &isp->tdm_tx_frames);
}

static const struct v4l2_subdev_core_ops sun60i_isp_core_ops = {
	.log_status = sun60i_isp_log_status,
	.subscribe_event = sun60i_isp_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops sun60i_isp_video_ops = {
	.s_stream = sun60i_isp_s_stream,
};

static const struct v4l2_subdev_pad_ops sun60i_isp_pad_ops = {
	.enum_mbus_code = sun60i_isp_enum_mbus_code,
	.enum_frame_size = sun60i_isp_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sun60i_isp_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
};

/*
 * The params pad is fed by a metadata video device, which has no media bus
 * format to compare: skip it, as c3-isp-core.c and mali-c55-isp.c do.
 */
static int sun60i_isp_link_validate(struct media_link *link)
{
	if (link->sink->index == SUN60I_ISP_PAD_PARAMS)
		return 0;

	return v4l2_subdev_link_validate(link);
}

static const struct media_entity_operations sun60i_isp_entity_ops = {
	.link_validate = sun60i_isp_link_validate,
};

static const struct v4l2_subdev_ops sun60i_isp_subdev_ops = {
	.core = &sun60i_isp_core_ops,
	.video = &sun60i_isp_video_ops,
	.pad = &sun60i_isp_pad_ops,
};

/* --- Metadata Video Nodes: Parameters (META_OUTPUT) & Statistics (META_CAPTURE) --- */

static int sun60i_isp_meta_querycap(struct file *file, void *priv,
				    struct v4l2_capability *cap)
{
	struct video_device *vdev = video_devdata(file);

	strscpy(cap->driver, SUN60I_ISP_NAME, sizeof(cap->driver));
	strscpy(cap->card, vdev->name, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 SUN60I_ISP_NAME);
	return 0;
}

static int sun60i_isp_params_enum_fmt(struct file *file, void *priv,
				      struct v4l2_fmtdesc *f)
{
	if (f->index > 0 || f->type != V4L2_BUF_TYPE_META_OUTPUT)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_SUN60I_ISP_PARAMS;
	return 0;
}

static int sun60i_isp_params_g_fmt(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	if (f->type != V4L2_BUF_TYPE_META_OUTPUT)
		return -EINVAL;
	f->fmt.meta.dataformat = V4L2_META_FMT_SUN60I_ISP_PARAMS;
	f->fmt.meta.buffersize = sizeof(struct sun60i_isp_params_cfg);
	return 0;
}

static int sun60i_isp_stats_enum_fmt(struct file *file, void *priv,
				     struct v4l2_fmtdesc *f)
{
	if (f->index > 0 || f->type != V4L2_BUF_TYPE_META_CAPTURE)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_SUN60I_ISP_STAT;
	return 0;
}

static int sun60i_isp_stats_g_fmt(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	if (f->type != V4L2_BUF_TYPE_META_CAPTURE)
		return -EINVAL;
	f->fmt.meta.dataformat = V4L2_META_FMT_SUN60I_ISP_STAT;
	f->fmt.meta.buffersize = sizeof(struct sun60i_isp_stat_buffer);
	return 0;
}

static const struct v4l2_ioctl_ops sun60i_isp_params_ioctl_ops = {
	.vidioc_querycap = sun60i_isp_meta_querycap,
	.vidioc_enum_fmt_meta_out = sun60i_isp_params_enum_fmt,
	.vidioc_g_fmt_meta_out = sun60i_isp_params_g_fmt,
	.vidioc_s_fmt_meta_out = sun60i_isp_params_g_fmt,
	.vidioc_try_fmt_meta_out = sun60i_isp_params_g_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_ioctl_ops sun60i_isp_stats_ioctl_ops = {
	.vidioc_querycap = sun60i_isp_meta_querycap,
	.vidioc_enum_fmt_meta_cap = sun60i_isp_stats_enum_fmt,
	.vidioc_g_fmt_meta_cap = sun60i_isp_stats_g_fmt,
	.vidioc_s_fmt_meta_cap = sun60i_isp_stats_g_fmt,
	.vidioc_try_fmt_meta_cap = sun60i_isp_stats_g_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations sun60i_isp_meta_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static int sun60i_isp_meta_queue_setup(struct vb2_queue *q,
				       unsigned int *num_buffers,
				       unsigned int *num_planes,
				       unsigned int sizes[],
				       struct device *alloc_devs[])
{
	unsigned int size = (q->type == V4L2_BUF_TYPE_META_OUTPUT) ?
			    sizeof(struct sun60i_isp_params_cfg) :
			    sizeof(struct sun60i_isp_stat_buffer);

	if (*num_planes)
		return sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int sun60i_isp_stats_buf_prepare(struct vb2_buffer *vb)
{
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int size = sizeof(struct sun60i_isp_stat_buffer);
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;

	/* SAVE_ADDR holds a word address of 32 bits */
	if (!IS_ALIGNED(addr, 4) || (u64)addr + size > BIT_ULL(34)) {
		dev_dbg(ch->isp->dev, "stats buffer at %pad not usable\n",
			&addr);
		return -EINVAL;
	}

	vb2_set_plane_payload(vb, 0, size);

	return 0;
}

static void sun60i_isp_stats_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct sun60i_isp_meta_buf *mbuf =
		container_of(vbuf, struct sun60i_isp_meta_buf, vb);
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(vb->vb2_queue);
	unsigned long flags;

	spin_lock_irqsave(&ch->isp->lock, flags);
	list_add_tail(&mbuf->list, &ch->stats.buf_list);
	spin_unlock_irqrestore(&ch->isp->lock, flags);
}

static void sun60i_isp_meta_return_all(struct sun60i_isp_ch *ch,
				       struct list_head *head)
{
	struct sun60i_isp_meta_buf *mbuf, *tmp;
	unsigned long flags;
	LIST_HEAD(bufs);

	spin_lock_irqsave(&ch->isp->lock, flags);
	list_splice_init(head, &bufs);
	spin_unlock_irqrestore(&ch->isp->lock, flags);

	list_for_each_entry_safe(mbuf, tmp, &bufs, list) {
		list_del(&mbuf->list);
		vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

static int sun60i_isp_stats_start_streaming(struct vb2_queue *q,
					    unsigned int count)
{
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(q);
	unsigned long flags;

	spin_lock_irqsave(&ch->isp->lock, flags);
	ch->stats.streaming = true;
	spin_unlock_irqrestore(&ch->isp->lock, flags);

	return 0;
}

static void sun60i_isp_stats_stop_streaming(struct vb2_queue *q)
{
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(q);
	struct sun60i_isp_meta_buf *next;
	unsigned long flags;
	bool streaming;
	u64 saves;

	/*
	 * While the ISP runs, point SAVE_ADDR at the scratch buffer and let two
	 * frames end, so that the ISP no longer writes the buffers it owns.
	 * The buffer programmed last is detached at once: SAVE_ADDR no longer
	 * points at it, so it must not complete with data.
	 */
	spin_lock_irqsave(&ch->isp->lock, flags);
	ch->stats.streaming = false;
	streaming = ch->streaming;
	if (streaming)
		sun60i_isp_writel(ch->save_dma >> 2,
				  ch->ahb + ISP_AHB_SAVE_ADDR);
	next = ch->stats_next;
	ch->stats_next = NULL;
	saves = ch->stats_saves;
	spin_unlock_irqrestore(&ch->isp->lock, flags);

	if (streaming &&
	    !wait_event_timeout(ch->stats_wq,
				READ_ONCE(ch->stats_saves) - saves >= 2 ||
				!READ_ONCE(ch->streaming),
				usecs_to_jiffies(2 * SUN60I_ISP_STOP_TIMEOUT_US)))
		dev_warn(ch->isp->dev, "ch%u: stats stop timeout\n", ch->id);

	if (next)
		vb2_buffer_done(&next->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	sun60i_isp_stats_reclaim(ch);
	sun60i_isp_meta_return_all(ch, &ch->stats.buf_list);
}

static int sun60i_isp_params_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct sun60i_isp_meta_buf *mbuf =
		container_of(vbuf, struct sun60i_isp_meta_buf, vb);

	mbuf->shadow = kvzalloc_obj(*mbuf->shadow);
	if (!mbuf->shadow)
		return -ENOMEM;

	return 0;
}

static void sun60i_isp_params_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct sun60i_isp_meta_buf *mbuf =
		container_of(vbuf, struct sun60i_isp_meta_buf, vb);

	kvfree(mbuf->shadow);
	mbuf->shadow = NULL;
}

/*
 * Copy the params buffer into a kernel shadow and validate it there, so that
 * userspace cannot change it after the check, as rkisp1 does in
 * rkisp1_params_prepare_ext_params(). The load-buffer values are computed
 * here too, so that applying them later is a plain copy.
 */
static int sun60i_isp_params_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct sun60i_isp_meta_buf *mbuf =
		container_of(vbuf, struct sun60i_isp_meta_buf, vb);
	struct sun60i_isp_params_shadow *shadow = mbuf->shadow;
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(vb->vb2_queue);
	size_t size = sizeof(shadow->cfg);
	void *vaddr;
	int ret;

	if (vb2_get_plane_payload(vb, 0) < size) {
		dev_dbg(ch->isp->dev, "params size %lu, expected %zu\n",
			vb2_get_plane_payload(vb, 0), size);
		return -EINVAL;
	}

	vaddr = vb2_plane_vaddr(vb, 0);
	if (!vaddr)
		return -EINVAL;

	memcpy(&shadow->cfg, vaddr, size);

	ret = sun60i_isp_params_validate(&shadow->cfg);
	if (ret) {
		dev_dbg(ch->isp->dev, "invalid params buffer\n");
		return ret;
	}

	sun60i_isp_params_compute(&shadow->cfg, &shadow->hw);

	return 0;
}

static void sun60i_isp_params_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct sun60i_isp_meta_buf *mbuf =
		container_of(vbuf, struct sun60i_isp_meta_buf, vb);
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(vb->vb2_queue);
	unsigned long flags;
	bool kick;

	spin_lock_irqsave(&ch->isp->lock, flags);
	list_add_tail(&mbuf->list, &ch->params.buf_list);
	kick = ch->streaming;
	spin_unlock_irqrestore(&ch->isp->lock, flags);

	if (kick)
		queue_work(system_highpri_wq, &ch->params_work);
}

static int sun60i_isp_params_start_streaming(struct vb2_queue *q,
					     unsigned int count)
{
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(q);
	unsigned long flags;

	spin_lock_irqsave(&ch->isp->lock, flags);
	ch->params.streaming = true;
	spin_unlock_irqrestore(&ch->isp->lock, flags);

	queue_work(system_highpri_wq, &ch->params_work);

	return 0;
}

static void sun60i_isp_params_stop_streaming(struct vb2_queue *q)
{
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(q);
	unsigned long flags;

	spin_lock_irqsave(&ch->isp->lock, flags);
	ch->params.streaming = false;
	spin_unlock_irqrestore(&ch->isp->lock, flags);

	/* params.streaming is false: the worker cannot make a buffer ready */
	cancel_work_sync(&ch->params_work);
	sun60i_isp_params_drop_ready(ch);

	sun60i_isp_meta_return_all(ch, &ch->params.buf_list);
}

static const struct vb2_ops sun60i_isp_params_vb2_ops = {
	.queue_setup = sun60i_isp_meta_queue_setup,
	.buf_init = sun60i_isp_params_buf_init,
	.buf_cleanup = sun60i_isp_params_buf_cleanup,
	.buf_prepare = sun60i_isp_params_buf_prepare,
	.buf_queue = sun60i_isp_params_buf_queue,
	.start_streaming = sun60i_isp_params_start_streaming,
	.stop_streaming = sun60i_isp_params_stop_streaming,
};

static const struct vb2_ops sun60i_isp_stats_vb2_ops = {
	.queue_setup = sun60i_isp_meta_queue_setup,
	.buf_prepare = sun60i_isp_stats_buf_prepare,
	.buf_queue = sun60i_isp_stats_buf_queue,
	.start_streaming = sun60i_isp_stats_start_streaming,
	.stop_streaming = sun60i_isp_stats_stop_streaming,
};

static int sun60i_isp_register_meta_node(struct sun60i_isp_ch *ch,
					 struct sun60i_isp_meta_node *node,
					 bool is_params)
{
	struct video_device *vdev = &node->vdev;
	struct vb2_queue *q = &node->queue;
	int ret;

	q->type = is_params ? V4L2_BUF_TYPE_META_OUTPUT :
			      V4L2_BUF_TYPE_META_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = ch;
	q->ops = is_params ? &sun60i_isp_params_vb2_ops :
			     &sun60i_isp_stats_vb2_ops;
	if (is_params) {
		q->mem_ops = &vb2_vmalloc_memops;
	} else {
		/* The ISP writes the statistics into the buffer itself */
		q->mem_ops = &vb2_dma_contig_memops;
		q->dev = ch->isp->dev;
	}
	q->buf_struct_size = sizeof(struct sun60i_isp_meta_buf);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &node->lock;

	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	node->pad.flags = is_params ? MEDIA_PAD_FL_SOURCE : MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &node->pad);
	if (ret)
		return ret;

	if (ch->id == 0)
		strscpy(vdev->name,
			is_params ? "sun60i-isp-params" : "sun60i-isp-stats",
			sizeof(vdev->name));
	else
		snprintf(vdev->name, sizeof(vdev->name), "sun60i-isp%u-%s",
			 ch->id, is_params ? "params" : "stats");

	vdev->vfl_type = VFL_TYPE_VIDEO;
	vdev->vfl_dir = is_params ? VFL_DIR_TX : VFL_DIR_RX;
	vdev->device_caps = (is_params ? V4L2_CAP_META_OUTPUT :
					 V4L2_CAP_META_CAPTURE) |
			    V4L2_CAP_STREAMING;
	vdev->release = video_device_release_empty;
	vdev->fops = &sun60i_isp_meta_fops;
	vdev->ioctl_ops = is_params ? &sun60i_isp_params_ioctl_ops :
				      &sun60i_isp_stats_ioctl_ops;
	vdev->v4l2_dev = ch->subdev.v4l2_dev;
	vdev->queue = q;
	vdev->lock = &node->lock;
	video_set_drvdata(vdev, ch);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		media_entity_cleanup(&vdev->entity);
		return ret;
	}

	if (is_params)
		ret = media_create_pad_link(&vdev->entity, 0,
					    &ch->subdev.entity,
					    SUN60I_ISP_PAD_PARAMS,
					    MEDIA_LNK_FL_ENABLED |
					    MEDIA_LNK_FL_IMMUTABLE);
	else
		ret = media_create_pad_link(&ch->subdev.entity,
					    SUN60I_ISP_PAD_STATS,
					    &vdev->entity, 0,
					    MEDIA_LNK_FL_ENABLED |
					    MEDIA_LNK_FL_IMMUTABLE);
	if (ret) {
		video_unregister_device(vdev);
		media_entity_cleanup(&vdev->entity);
		return ret;
	}

	node->registered = true;
	return 0;
}

static int sun60i_isp_subdev_registered(struct v4l2_subdev *sd)
{
	struct sun60i_isp_ch *ch = to_sun60i_isp_ch(sd);
	int ret;

	ret = sun60i_isp_register_meta_node(ch, &ch->params, true);
	if (ret)
		return ret;

	ret = sun60i_isp_register_meta_node(ch, &ch->stats, false);
	if (ret) {
		video_unregister_device(&ch->params.vdev);
		media_entity_cleanup(&ch->params.vdev.entity);
		ch->params.registered = false;
		return ret;
	}

	return 0;
}

static void sun60i_isp_subdev_unregistered(struct v4l2_subdev *sd)
{
	struct sun60i_isp_ch *ch = to_sun60i_isp_ch(sd);

	if (ch->stats.registered) {
		video_unregister_device(&ch->stats.vdev);
		media_entity_cleanup(&ch->stats.vdev.entity);
		ch->stats.registered = false;
	}
	if (ch->params.registered) {
		video_unregister_device(&ch->params.vdev);
		media_entity_cleanup(&ch->params.vdev.entity);
		ch->params.registered = false;
	}
}

static const struct v4l2_subdev_internal_ops sun60i_isp_internal_ops = {
	.init_state = sun60i_isp_init_state,
	.registered = sun60i_isp_subdev_registered,
	.unregistered = sun60i_isp_subdev_unregistered,
};

static void sun60i_isp_free_ch_dma(struct sun60i_isp_ch *ch)
{
	struct device *dev = ch->isp->dev;
	unsigned int i;

	sun60i_isp_tdm_free_ch_bufs(ch);
	for (i = 0; i < SUN60I_ISP_LOAD_BUF_NUM; i++) {
		if (!ch->load_buf[i])
			continue;
		dma_free_coherent(dev, ISP_LOAD_DRAM_SIZE, ch->load_buf[i],
				  ch->load_dma[i]);
		ch->load_buf[i] = NULL;
	}
	if (ch->save_buf) {
		dma_free_coherent(dev, ISP_SAVE_DRAM_SIZE, ch->save_buf,
				  ch->save_dma);
		ch->save_buf = NULL;
	}
	if (ch->save_load_buf) {
		dma_free_coherent(dev, ISP_SAVE_LOAD_DRAM_SIZE,
				  ch->save_load_buf, ch->save_load_dma);
		ch->save_load_buf = NULL;
	}
}

static int sun60i_isp_setup_channel(struct platform_device *pdev,
				    struct sun60i_isp_dev *isp,
				    unsigned int id)
{
	struct device *dev = isp->dev;
	struct sun60i_isp_ch *ch = &isp->ch[id];
	struct fwnode_handle *fwnode = NULL;
	unsigned int i;
	int ret;

	ch->isp = isp;
	ch->id = id;
	ch->ahb = isp->regs + ISP_AHB_BASE + id * isp->variant->ahb_stride;
	mutex_init(&ch->params.lock);
	mutex_init(&ch->stats.lock);
	INIT_LIST_HEAD(&ch->params.buf_list);
	INIT_LIST_HEAD(&ch->stats.buf_list);
	INIT_WORK(&ch->params_work, sun60i_isp_params_work);
	init_waitqueue_head(&ch->stats_wq);

	if (id == 0) {
		fwnode = dev_fwnode(dev);
	} else {
		struct device_node *np;

		np = of_get_child_by_name(dev->of_node, "channel");
		if (!np)
			return 0;
		fwnode = of_fwnode_handle(np);
	}

	if (id == 0)
		ch->irq = platform_get_irq(pdev, 0);
	else
		ch->irq = platform_get_irq_byname_optional(pdev, "isp1");

	if (ch->irq < 0) {
		if (id > 0)
			fwnode_handle_put(fwnode);
		if (id > 0 && ch->irq == -ENXIO)
			return 0;
		return ch->irq;
	}

	ret = devm_request_irq(dev, ch->irq, sun60i_isp_irq_handler, 0,
			       dev_name(dev), ch);
	if (ret) {
		if (id > 0)
			fwnode_handle_put(fwnode);
		return dev_err_probe(dev, ret, "failed to request isp ch%u irq\n", id);
	}

	for (i = 0; i < SUN60I_ISP_LOAD_BUF_NUM; i++)
		ch->load_buf[i] = dma_alloc_coherent(dev, ISP_LOAD_DRAM_SIZE,
						     &ch->load_dma[i],
						     GFP_KERNEL);
	ch->load_img = devm_kzalloc(dev, ISP_LOAD_DRAM_SIZE, GFP_KERNEL);
	ch->save_buf = dma_alloc_coherent(dev, ISP_SAVE_DRAM_SIZE,
					  &ch->save_dma, GFP_KERNEL);
	ch->save_load_buf = dma_alloc_coherent(dev, ISP_SAVE_LOAD_DRAM_SIZE,
					       &ch->save_load_dma, GFP_KERNEL);
	if (!ch->load_buf[0] || !ch->load_buf[1] || !ch->load_buf[2] ||
	    !ch->load_img || !ch->save_buf || !ch->save_load_buf) {
		if (id > 0)
			fwnode_handle_put(fwnode);
		sun60i_isp_free_ch_dma(ch);
		return -ENOMEM;
	}

	v4l2_subdev_init(&ch->subdev, &sun60i_isp_subdev_ops);
	ch->subdev.internal_ops = &sun60i_isp_internal_ops;
	ch->subdev.owner = THIS_MODULE;
	ch->subdev.dev = dev;
	ch->subdev.fwnode = fwnode;
	if (id == 0)
		strscpy(ch->subdev.name, SUN60I_ISP_NAME, sizeof(ch->subdev.name));
	else
		snprintf(ch->subdev.name, sizeof(ch->subdev.name), "%s-ch%u",
			 SUN60I_ISP_NAME, id);
	ch->subdev.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;

	ch->pads[SUN60I_ISP_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	ch->pads[SUN60I_ISP_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ch->pads[SUN60I_ISP_PAD_PARAMS].flags = MEDIA_PAD_FL_SINK;
	ch->pads[SUN60I_ISP_PAD_STATS].flags = MEDIA_PAD_FL_SOURCE;
	ch->subdev.entity.function = MEDIA_ENT_F_PROC_VIDEO_ISP;
	ch->subdev.entity.ops = &sun60i_isp_entity_ops;

	ret = media_entity_pads_init(&ch->subdev.entity, SUN60I_ISP_NUM_PADS,
				     ch->pads);
	if (ret) {
		if (id > 0)
			fwnode_handle_put(fwnode);
		sun60i_isp_free_ch_dma(ch);
		return ret;
	}

	ret = v4l2_subdev_init_finalize(&ch->subdev);
	if (ret) {
		media_entity_cleanup(&ch->subdev.entity);
		if (id > 0)
			fwnode_handle_put(fwnode);
		sun60i_isp_free_ch_dma(ch);
		return ret;
	}

	ret = v4l2_async_register_subdev(&ch->subdev);
	if (ret) {
		dev_err(dev, "failed to register v4l2 async subdev ch%u: %d\n",
			id, ret);
		v4l2_subdev_cleanup(&ch->subdev);
		media_entity_cleanup(&ch->subdev.entity);
		if (id > 0)
			fwnode_handle_put(fwnode);
		sun60i_isp_free_ch_dma(ch);
		return ret;
	}

	ch->registered = true;
	return 0;
}

static void sun60i_isp_cleanup_channel(struct sun60i_isp_ch *ch)
{
	if (!ch->registered)
		return;

	v4l2_async_unregister_subdev(&ch->subdev);
	v4l2_subdev_cleanup(&ch->subdev);
	media_entity_cleanup(&ch->subdev.entity);
	if (ch->subdev.fwnode && ch->subdev.fwnode != dev_fwnode(ch->isp->dev))
		fwnode_handle_put(ch->subdev.fwnode);
	sun60i_isp_free_ch_dma(ch);
	ch->registered = false;
}

static int sun60i_isp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sun60i_isp_dev *isp;
	struct resource *res;
	int ret, i;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;

	isp->dev = dev;
	spin_lock_init(&isp->lock);
	mutex_init(&isp->stream_lock);
	init_waitqueue_head(&isp->tdm_wq);

	isp->variant = of_device_get_match_data(dev);

	isp->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(isp->regs))
		return PTR_ERR(isp->regs);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "tdm");
	if (res) {
		isp->tdm_regs = devm_ioremap_resource(dev, res);
		if (IS_ERR(isp->tdm_regs))
			return PTR_ERR(isp->tdm_regs);
	}

	isp->clk_bus = devm_clk_get_optional(dev, "bus");
	if (IS_ERR(isp->clk_bus))
		return dev_err_probe(dev, PTR_ERR(isp->clk_bus),
				     "failed to get bus clock\n");

	isp->clk_mod = devm_clk_get(dev, "mod");
	if (IS_ERR(isp->clk_mod))
		return dev_err_probe(dev, PTR_ERR(isp->clk_mod),
				     "failed to get mod clock\n");

	isp->clk_ram = devm_clk_get(dev, "ram");
	if (IS_ERR(isp->clk_ram))
		return dev_err_probe(dev, PTR_ERR(isp->clk_ram),
				     "failed to get ram clock\n");

	isp->rst = devm_reset_control_get_optional_shared(dev, NULL);
	if (IS_ERR(isp->rst))
		return PTR_ERR(isp->rst);

	isp->tdm_irq = -ENXIO;
	if (isp->tdm_regs) {
		isp->tdm_irq = platform_get_irq_byname_optional(pdev, "tdm");
		if (isp->tdm_irq > 0) {
			ret = devm_request_irq(dev, isp->tdm_irq,
					       sun60i_isp_tdm_irq_handler, 0,
					       dev_name(dev), isp);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to request tdm irq\n");
		} else if (isp->tdm_irq < 0 && isp->tdm_irq != -ENXIO) {
			return dev_err_probe(dev, isp->tdm_irq,
					     "failed to get tdm irq\n");
		}
		dev_info(dev, "TDM200 offline mode available (tdm_offline=%d)\n",
			 tdm_offline);
	}

	/* Restrict DMA mask to 32 bits for physical address reachability */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set 32-bit DMA mask\n");

	platform_set_drvdata(pdev, isp);
	pm_runtime_enable(dev);

	for (i = 0; i < SUN60I_ISP_MAX_CH; i++) {
		ret = sun60i_isp_setup_channel(pdev, isp, i);
		if (ret)
			goto err_cleanup_ch;
	}

	sun60i_isp_debugfs_init(isp);

	return 0;

err_cleanup_ch:
	while (--i >= 0)
		sun60i_isp_cleanup_channel(&isp->ch[i]);
	pm_runtime_disable(dev);
	return ret;
}

static void sun60i_isp_remove(struct platform_device *pdev)
{
	struct sun60i_isp_dev *isp = platform_get_drvdata(pdev);
	int i;

	debugfs_remove_recursive(isp->debugfs_dir);

	for (i = SUN60I_ISP_MAX_CH - 1; i >= 0; i--)
		sun60i_isp_cleanup_channel(&isp->ch[i]);

	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id sun60i_isp_of_match[] = {
	{
		.compatible = "allwinner,sun60i-a733-isp",
		.data = &sun60i_a733_isp_var,
	},
	{
		.compatible = "allwinner,sun55i-a523-isp",
		.data = &sun55i_a523_isp_var,
	},
	{},
};
MODULE_DEVICE_TABLE(of, sun60i_isp_of_match);

static struct platform_driver sun60i_isp_driver = {
	.probe = sun60i_isp_probe,
	.remove = sun60i_isp_remove,
	.driver = {
		.name = SUN60I_ISP_NAME,
		.of_match_table = sun60i_isp_of_match,
	},
};
module_platform_driver(sun60i_isp_driver);

MODULE_AUTHOR("Tim Michals <tcmichals@gmail.com>");
MODULE_DESCRIPTION("Allwinner A733 / T527 Hardware ISP 602 Driver");
MODULE_LICENSE("GPL");
