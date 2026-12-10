// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Allwinner A733 / T527 Hardware Image Signal Processor (ISP 602) Driver
 *
 * Supports dual virtual channels (ch0 / ch1) time-multiplexed through
 * TDM200 offline mode with per-channel hardware AHB banks, params, and stats.
 *
 * Copyright (c) 2026 Tim Michals <tcmichals@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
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
#include <media/videobuf2-vmalloc.h>

#include "sun60i_isp.h"
#include "sun60i_isp_reg.h"
#include "sun60i_isp_tbl.h"

#define SUN60I_ISP_NAME "sun60i-isp"

/* Longest wait at stream stop for the ISP or TDM to finish a frame */
#define SUN60I_ISP_STOP_TIMEOUT_US	100000

static bool tdm_offline = true;
module_param(tdm_offline, bool, 0644);
MODULE_PARM_DESC(tdm_offline,
		 "Enable TDM200 offline mode pacing (default: true)");

static const struct sun60i_isp_variant sun60i_a733_isp_var = {
	.name = "sun60i-a733-isp",
	.ahb_stride = ISP_AHB_STRIDE_A733,
	.has_save_load_reg = true,
};

static const struct sun60i_isp_variant sun55i_a523_isp_var = {
	.name = "sun55i-a523-isp",
	.ahb_stride = ISP_AHB_STRIDE_A523,
	.has_override = true,
	/* isp_default_tbl.h, row at load +0x160 for other SoCs (SUN55IW3) */
	.override_words = {
		0x120c1212, 0x002400c0, 0x24120c12, 0x000c00c0,
	},
};

static void sun60i_isp_apply_params(void *load,
				    const struct sun60i_isp_params_cfg *cfg,
				    bool *gamma_updated)
{
	u32 val;

	if (cfg->version != SUN60I_ISP_PARAM_API_V1)
		return;

	if (cfg->module_en_update) {
		val = readl((u8 *)load + ISP_LOAD_MODULE_BYPASS1);
		if (cfg->module_en_update & SUN60I_ISP_MOD_BLC) {
			if (cfg->module_ens & SUN60I_ISP_MOD_BLC)
				val |= ISP_MOD1_BLC_EN;
			else
				val &= ~ISP_MOD1_BLC_EN;
		}
		if (cfg->module_en_update & SUN60I_ISP_MOD_WB) {
			if (cfg->module_ens & SUN60I_ISP_MOD_WB)
				val |= ISP_MOD1_WB_EN;
			else
				val &= ~ISP_MOD1_WB_EN;
		}
		if (cfg->module_en_update & SUN60I_ISP_MOD_CCM) {
			if (cfg->module_ens & SUN60I_ISP_MOD_CCM)
				val |= ISP_MOD1_CCM_EN;
			else
				val &= ~ISP_MOD1_CCM_EN;
		}
		if (cfg->module_en_update & SUN60I_ISP_MOD_GAMMA) {
			if (cfg->module_ens & SUN60I_ISP_MOD_GAMMA)
				val |= ISP_MOD1_GAMMA_EN;
			else
				val &= ~ISP_MOD1_GAMMA_EN;
		}
		writel(val, (u8 *)load + ISP_LOAD_MODULE_BYPASS1);
	}

	if (cfg->module_cfg_update & SUN60I_ISP_MOD_BLC) {
		val = readl((u8 *)load + ISP_LOAD_BLC_OFFSET0) & 0xe000e000;
		val |= ((u32)(cfg->blc.gr & 0x1fff) << 16) | (cfg->blc.r & 0x1fff);
		writel(val, (u8 *)load + ISP_LOAD_BLC_OFFSET0);

		val = readl((u8 *)load + ISP_LOAD_BLC_OFFSET1) & 0xe000e000;
		val |= ((u32)(cfg->blc.b & 0x1fff) << 16) | (cfg->blc.gb & 0x1fff);
		writel(val, (u8 *)load + ISP_LOAD_BLC_OFFSET1);
	}

	if (cfg->module_cfg_update & SUN60I_ISP_MOD_WB) {
		val = readl((u8 *)load + ISP_LOAD_WB_GAIN0) & 0xf000f000;
		val |= ((u32)(cfg->wb.gr & 0xfff) << 16) | (cfg->wb.r & 0xfff);
		writel(val, (u8 *)load + ISP_LOAD_WB_GAIN0);

		val = readl((u8 *)load + ISP_LOAD_WB_GAIN1) & 0xf000f000;
		val |= ((u32)(cfg->wb.b & 0xfff) << 16) | (cfg->wb.gb & 0xfff);
		writel(val, (u8 *)load + ISP_LOAD_WB_GAIN1);
	}

	if (cfg->module_cfg_update & SUN60I_ISP_MOD_CCM) {
		const s16 *c = cfg->ccm.coeff;
		const s16 *o = cfg->ccm.offset;

		val = readl((u8 *)load + ISP_LOAD_CCM_M0) & 0xf000f000;
		val |= ((u32)(c[1] & 0xfff) << 16) | (c[0] & 0xfff);
		writel(val, (u8 *)load + ISP_LOAD_CCM_M0);

		val = readl((u8 *)load + ISP_LOAD_CCM_M1) & 0xf000f000;
		val |= ((u32)(c[3] & 0xfff) << 16) | (c[2] & 0xfff);
		writel(val, (u8 *)load + ISP_LOAD_CCM_M1);

		val = readl((u8 *)load + ISP_LOAD_CCM_M2) & 0xf000f000;
		val |= ((u32)(c[5] & 0xfff) << 16) | (c[4] & 0xfff);
		writel(val, (u8 *)load + ISP_LOAD_CCM_M2);

		val = readl((u8 *)load + ISP_LOAD_CCM_M3) & 0xf000f000;
		val |= ((u32)(c[7] & 0xfff) << 16) | (c[6] & 0xfff);
		writel(val, (u8 *)load + ISP_LOAD_CCM_M3);

		val = readl((u8 *)load + ISP_LOAD_CCM_M4) & 0xe000f000;
		val |= ((u32)(o[0] & 0x1fff) << 16) | (c[8] & 0xfff);
		writel(val, (u8 *)load + ISP_LOAD_CCM_M4);

		val = readl((u8 *)load + ISP_LOAD_CCM_OFF) & 0xe000e000;
		val |= ((u32)(o[2] & 0x1fff) << 16) | (o[1] & 0x1fff);
		writel(val, (u8 *)load + ISP_LOAD_CCM_OFF);
	}

	if (cfg->module_cfg_update & SUN60I_ISP_MOD_GAMMA) {
		u32 *gamma = (u32 *)((u8 *)load + ISP_LOAD_GAMMA_OFFSET);
		u32 i;

		for (i = 0; i < ISP_GAMMA_TBL_LEN; i++) {
			u32 r = min_t(u32, cfg->gamma.lut_r[i], 1023);
			u32 g = min_t(u32, cfg->gamma.lut_g[i], 1023);
			u32 b = min_t(u32, cfg->gamma.lut_b[i], 1023);

			gamma[i] = r | (g << 10) | (b << 20);
		}
		*gamma_updated = true;
	}
}

/* Must be called with isp->lock held */
static void sun60i_isp_stage_next_params(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_meta_buf *mbuf;
	struct sun60i_isp_params_cfg *cfg;
	bool gamma_updated = false;
	int next;

	if (ch->params_pending || list_empty(&ch->params.buf_list))
		return;

	mbuf = list_first_entry(&ch->params.buf_list,
				struct sun60i_isp_meta_buf, list);
	list_del(&mbuf->list);

	cfg = vb2_plane_vaddr(&mbuf->vb.vb2_buf, 0);
	if (cfg && vb2_get_plane_payload(&mbuf->vb.vb2_buf, 0) >= sizeof(*cfg)) {
		next = ch->active_load_idx ^ 1;
		memcpy(ch->load_buf[next], ch->load_buf[ch->active_load_idx],
		       ISP_LOAD_DRAM_SIZE);
		sun60i_isp_apply_params(ch->load_buf[next], cfg, &gamma_updated);
		ch->params_pending = true;
		ch->gamma_pending = gamma_updated;
	}

	mbuf->vb.sequence = ch->frame_count;
	mbuf->vb.vb2_buf.timestamp = ktime_get_ns();
	vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

static irqreturn_t sun60i_isp_irq_handler(int irq, void *dev_id)
{
	struct sun60i_isp_ch *ch = dev_id;
	struct sun60i_isp_dev *isp = ch->isp;
	unsigned int id = ch->id;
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

	status = readl(ch->ahb + ISP_AHB_INT_STATUS);
	if (!status) {
		spin_unlock(&isp->lock);
		return IRQ_NONE;
	}

	writel(status, ch->ahb + ISP_AHB_INT_STATUS);

	if (status & ISP_IRQ_PARA_SAVE) {
		ch->frame_count++;

		if (!list_empty(&ch->stats.buf_list)) {
			struct sun60i_isp_meta_buf *sbuf;
			struct sun60i_isp_stat_buffer *dst;

			sbuf = list_first_entry(&ch->stats.buf_list,
						struct sun60i_isp_meta_buf, list);
			list_del(&sbuf->list);

			dst = vb2_plane_vaddr(&sbuf->vb.vb2_buf, 0);
			if (dst) {
				dst->version = SUN60I_ISP_STAT_API_V1;
				dst->frame_id = (u32)ch->frame_count;
				memcpy(dst->ae,
				       (u8 *)ch->save_buf + ISP_SAVE_STAT_AE_OFS,
				       SUN60I_ISP_STAT_AE_SIZE);
				memcpy(dst->awb,
				       (u8 *)ch->save_buf + ISP_SAVE_STAT_AWB_OFS,
				       SUN60I_ISP_STAT_AWB_SIZE);
				memcpy(dst->hist0,
				       (u8 *)ch->save_buf + ISP_SAVE_STAT_HIST0_OFS,
				       SUN60I_ISP_STAT_HIST0_SIZE);
				vb2_set_plane_payload(&sbuf->vb.vb2_buf, 0,
						      sizeof(*dst));
			}
			sbuf->vb.sequence = ch->frame_count - 1;
			sbuf->vb.vb2_buf.timestamp = ktime_get_ns();
			vb2_buffer_done(&sbuf->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
	}

	if (status & ISP_IRQ_PARA_LOAD) {
		u32 val = readl(ch->ahb + ISP_AHB_CFG0);

		sun60i_isp_stage_next_params(ch);
		if (ch->params_pending) {
			int next = ch->active_load_idx ^ 1;

			writel(ch->load_dma[next] >> 2,
			       ch->ahb + ISP_AHB_LOAD_ADDR);
			ch->active_load_idx = next;
			ch->params_pending = false;
			if (ch->gamma_pending) {
				val |= ISP_AHB_GAMMA_UPDATE;
				ch->gamma_pending = false;
			}
		}
		val |= ISP_AHB_PARA_READY;
		writel(val, ch->ahb + ISP_AHB_CFG0);
	}

	if (unlikely(status & ISP_IRQ_ERRORS)) {
		dev_warn_ratelimited(isp->dev,
				     "ISP ch%u IRQ error status: 0x%08x (inter0: 0x%08x, inter1: 0x%08x, inter2: 0x%08x)\n",
				     id, status,
				     readl(ch->ahb + ISP_AHB_INTER_STAT0),
				     readl(ch->ahb + ISP_AHB_INTER_STAT1),
				     readl(ch->ahb + ISP_AHB_INTER_STAT2));
	}

	spin_unlock(&isp->lock);

	return IRQ_HANDLED;
}

static u32 sun60i_isp_mbus_to_bayer(u32 code)
{
	switch (code) {
	case MEDIA_BUS_FMT_SBGGR10_1X10:
		return ISP_BGGR;
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		return ISP_RGGB;
	case MEDIA_BUS_FMT_SGRBG10_1X10:
		return ISP_GRBG;
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	default:
		return ISP_GBRG;
	}
}

static irqreturn_t sun60i_isp_tdm_irq_handler(int irq, void *dev_id)
{
	struct sun60i_isp_dev *isp = dev_id;
	u32 status, st0 = 0, st1 = 0;

	spin_lock(&isp->lock);

	/* TDM registers are accessible only while TDM200 runs */
	if (!isp->tdm_active) {
		spin_unlock(&isp->lock);
		return IRQ_NONE;
	}

	status = readl(isp->tdm_regs + TDM_INT_STATUS0_REG);
	if (!status) {
		spin_unlock(&isp->lock);
		return IRQ_NONE;
	}

	writel(status, isp->tdm_regs + TDM_INT_STATUS0_REG);

	if (status & TDM_IRQ_RX0_FRM_DONE)
		isp->ch[0].tdm_rx_frames++;
	if (status & TDM_IRQ_RX1_FRM_DONE)
		isp->ch[1].tdm_rx_frames++;
	if (status & TDM_IRQ_TX_FRM_DONE) {
		isp->tdm_tx_frames++;
		wake_up(&isp->tdm_wq);
	}

	if (unlikely(status & TDM_IRQ_ERRORS)) {
		st0 = readl(isp->tdm_regs + TDM_INTERNAL_STATUS0_REG);
		st1 = readl(isp->tdm_regs + TDM_INTERNAL_STATUS1_REG);
		if (st0)
			writel(st0, isp->tdm_regs + TDM_INTERNAL_STATUS0_REG);
		if (st1)
			writel(st1, isp->tdm_regs + TDM_INTERNAL_STATUS1_REG);

		dev_warn_ratelimited(isp->dev,
				     "TDM IRQ error status=0x%08x st0=0x%08x st1=0x%08x rx0_fe=0x%08x rx1_fe=0x%08x\n",
				     status, st0, st1,
				     readl(isp->tdm_regs + TDM_RX_FRAME_ERR_REG(0)),
				     readl(isp->tdm_regs + TDM_RX_FRAME_ERR_REG(1)));
	}

	spin_unlock(&isp->lock);

	return IRQ_HANDLED;
}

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
static void sun60i_isp_tdm_global_start(struct sun60i_isp_dev *isp)
{
	/* Global TDM200 offline mode configuration (staged enable per vendor BSP) */
	writel(TDM_TOP_EN, isp->tdm_regs + TDM_GLOBAL_CFG0_REG);
	writel(TDM_TOP_EN | TDM_EN, isp->tdm_regs + TDM_GLOBAL_CFG0_REG);
	writel(TDM_TOP_EN | TDM_EN | TDM_RX_WORK_MODE_OFFLINE |
	       (TDM_RX_CHN_LINEARX4 << TDM_RX_CHN_CFG_MODE_SHIFT) |
	       (TDM_TX_CHN_NONE << TDM_TX_CHN_CFG_MODE_SHIFT),
	       isp->tdm_regs + TDM_GLOBAL_CFG0_REG);

	/* TDM TX blanking, cycle timing, and FIFO depths */
	writel(TDM_TX_HBLANK_OFFLINE & TDM_TX_H_BLANK_MASK,
	       isp->tdm_regs + TDM_TX_CFG1_REG);
	writel((TDM_TX_VBLANK_FE_OFFLINE << TDM_TX_V_BLANK_FE_SHIFT) |
	       (TDM_TX_VBLANK_BE_OFFLINE << TDM_TX_V_BLANK_BE_SHIFT),
	       isp->tdm_regs + TDM_TX_CFG2_REG);
	writel(TDM_TX_T1_CYCLE_DEFAULT,
	       isp->tdm_regs + TDM_TX_TIME1_CYCLE_REG);
	writel(TDM_TX_T2_CYCLE_OFFLINE,
	       isp->tdm_regs + TDM_TX_TIME2_CYCLE_REG);
	writel((TDM_OFFLINE_HEAD_FIFO_DEPTH << TDM_TX_HEAD_FIFO_SHIFT) |
	       (TDM_OFFLINE_DATA_FIFO_DEPTH << TDM_TX_DATA_FIFO_SHIFT),
	       isp->tdm_regs + TDM_TX_FIFO_DEPTH_REG);
	/*
	 * Like TDM_RX_CFG0_REG, TDM_TX_CAP_EN (bit 1) must be written in a
	 * separate write after TDM_TX_EN (bit 0) is already asserted.
	 */
	writel(TDM_TX_EN, isp->tdm_regs + TDM_TX_CFG0_REG);
	writel(TDM_TX_EN | TDM_TX_CAP_EN, isp->tdm_regs + TDM_TX_CFG0_REG);

	/* Clear and unmask TDM interrupts */
	writel(TDM_IRQ_ALL, isp->tdm_regs + TDM_INT_STATUS0_REG);
	writel(0xffffffff, isp->tdm_regs + TDM_INTERNAL_STATUS0_REG);
	writel(0xffffffff, isp->tdm_regs + TDM_INTERNAL_STATUS1_REG);
	if (isp->tdm_irq > 0)
		writel(TDM_IRQ_ENABLE_MASK,
		       isp->tdm_regs + TDM_INT_BYPASS0_REG);

	isp->tdm_tx_frames = 0;
	isp->tdm_active = true;
}

/* Must be called with isp->lock held */
static void sun60i_isp_tdm_global_stop(struct sun60i_isp_dev *isp)
{
	writel(0, isp->tdm_regs + TDM_INT_BYPASS0_REG);
	writel(TDM_IRQ_ALL, isp->tdm_regs + TDM_INT_STATUS0_REG);
	writel(0, isp->tdm_regs + TDM_TX_CFG0_REG);
	writel(0, isp->tdm_regs + TDM_GLOBAL_CFG0_REG);
	writel(0xffffffff, isp->tdm_regs + TDM_INTERNAL_STATUS0_REG);
	writel(0xffffffff, isp->tdm_regs + TDM_INTERNAL_STATUS1_REG);
	isp->tdm_active = false;
}

/* Must be called with isp->lock held */
static void sun60i_isp_tdm_rx_start(struct sun60i_isp_ch *ch)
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
	writel(((height << TDM_RX_HEIGHT_SHIFT) & TDM_RX_HEIGHT_MASK) |
	       ((width << TDM_RX_WIDTH_SHIFT) & TDM_RX_WIDTH_MASK),
	       isp->tdm_regs + TDM_RX_CFG1_REG(id));
	writel((TDM_OFFLINE_DATA_FIFO_DEPTH << TDM_RX_DATA_FIFO_DEPTH_SHIFT) |
	       (TDM_OFFLINE_HEAD_FIFO_DEPTH << TDM_RX_HEAD_FIFO_DEPTH_SHIFT) |
	       (line_words & TDM_RX_PKG_LINE_WORDS_MASK),
	       isp->tdm_regs + TDM_RX_FIFO_DEPTH_REG(id));

	/* Configure RX[id] and enable RX before pushing DMA buffer addresses */
	cfg0 = (TDM_INPUT_10BIT << TDM_RX_INPUT_BIT_SHIFT) |
	       (bayer << TDM_RX_INPUT_FMT_SHIFT) |
	       (TDM_DDRSIZE_512B << TDM_RX_MIN_DDR_SIZE_SHIFT) |
	       ((TDM_OFFLINE_BUF_NUM - 1) << TDM_RX_BUF_NUM_SHIFT) |
	       TDM_RX_PKG_EN | TDM_RX_TX_EN;
	writel(cfg0 | TDM_RX_EN, isp->tdm_regs + TDM_RX_CFG0_REG(id));

	/*
	 * TDM_RX_CFG2 feeds a 16-entry address ring whose write pointer is
	 * reset only by the CSIC bus reset, which stays deasserted while any
	 * camera runs. Push all 16 entries, the real buffers followed by
	 * zeros, as the vendor driver does (vin_tdm.c), so that the ring
	 * pointer returns to the same place and a restart never uses the
	 * addresses of a previous session's freed buffers.
	 */
	for (i = 0; i < TDM_RX_ADDR_RING_LEN; i++)
		writel(i < TDM_OFFLINE_BUF_NUM ? ch->tdm_dma[i] >> 2 : 0,
		       isp->tdm_regs + TDM_RX_CFG2_REG(id));

	/*
	 * TDM200 requires TDM_RX_CAP_EN (bit 1) to be set in a separate write
	 * after TDM_RX_EN (bit 0) is already asserted; writing both together
	 * drops CAP_EN on A733 silicon.
	 */
	writel(cfg0 | TDM_RX_EN | TDM_RX_CAP_EN,
	       isp->tdm_regs + TDM_RX_CFG0_REG(id));

	ch->tdm_rx_frames = 0;
	ch->tdm_rx_active = true;
}

/* Must be called with isp->lock held */
static void sun60i_isp_tdm_rx_stop(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_dev *isp = ch->isp;
	unsigned int id = ch->id;

	dev_dbg(isp->dev,
		"TDM ch%u stop: gcfg=0x%08x ist=0x%08x rx_cfg=0x%08x rx_fe=0x%08x rx_st=0x%08x tx_cfg=0x%08x tx_st=0x%08x rx_f=%llu tx_f=%llu isp_f=%llu\n",
		id,
		readl(isp->tdm_regs + TDM_GLOBAL_CFG0_REG),
		readl(isp->tdm_regs + TDM_INT_STATUS0_REG),
		readl(isp->tdm_regs + TDM_RX_CFG0_REG(id)),
		readl(isp->tdm_regs + TDM_RX_FRAME_ERR_REG(id)),
		readl(isp->tdm_regs + TDM_RX_STATUS_REG(id)),
		readl(isp->tdm_regs + TDM_TX_CFG0_REG),
		readl(isp->tdm_regs + TDM_TX_CTRL_ST_REG),
		ch->tdm_rx_frames, isp->tdm_tx_frames, ch->frame_count);

	writel(0, isp->tdm_regs + TDM_RX_CFG0_REG(id));
	ch->tdm_rx_active = false;
}

static void sun60i_isp_init_load_buffer(struct sun60i_isp_ch *ch,
					u32 width, u32 height)
{
	struct sun60i_isp_dev *isp = ch->isp;
	u32 *load = ch->load_buf[0];
	u32 val;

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
		writel(ch->save_load_dma >> 2,
		       (u8 *)load + ISP_LOAD_SAVE_LOAD_ADDR_A523);

	/* 3. Input Bayer format */
	val = readl((u8 *)load + ISP_LOAD_GLOBAL_CFG0);
	val = (val & ~0x7) | sun60i_isp_mbus_to_bayer(ch->format.code);
	writel(val, (u8 *)load + ISP_LOAD_GLOBAL_CFG0);

	/* Save-load buffer random seed format */
	if (ch->save_load_buf) {
		u32 *save_load = ch->save_load_buf;
		u32 bayer = sun60i_isp_mbus_to_bayer(ch->format.code);

		val = readl((u8 *)save_load + ISP_SAVE_LOAD_RANDOM_SEED);
		val = (val & ~(0x7 << 28)) | (bayer << 28);
		writel(val, (u8 *)save_load + ISP_SAVE_LOAD_RANDOM_SEED);
	}

	/* 4. Frame dimensions */
	writel((height << 16) | width, (u8 *)load + ISP_LOAD_INPUT_SIZE);
	writel((height << 16) | width, (u8 *)load + ISP_LOAD_VALID_SIZE);
	writel(0, (u8 *)load + ISP_LOAD_VALID_START);

	/* 5. Speed mode 3, last blank cycle 5, as the vendor driver sets */
	val = readl((u8 *)load + ISP_LOAD_GLOBAL_CFG1);
	val &= ~(ISP_CFG1_SPEED_MODE | ISP_CFG1_LAST_BLANK_CYCLE);
	val |= FIELD_PREP(ISP_CFG1_SPEED_MODE, 3) |
	       FIELD_PREP(ISP_CFG1_LAST_BLANK_CYCLE, 5);
	writel(val, (u8 *)load + ISP_LOAD_GLOBAL_CFG1);

	/* 6. Channel 0: 10-bit input (bits 8:4 = 10) -> 12-bit internal (bits 20:16 = 12) */
	writel(0x000c00a0, (u8 *)load + ISP_LOAD_CH0_EXPAND_CFG0);

	/*
	 * 7. Disable D3D (no reference buffers), enable gamma and the AE, AWB
	 * and HIST0 statistics the stats buffer carries. The default table
	 * enables only WB gain (MODULE_BYPASS1 = 0x80).
	 */
	val = readl((u8 *)load + ISP_LOAD_MODULE_BYPASS1);
	val &= ~ISP_MOD1_D3D_EN;
	val |= ISP_MOD1_GAMMA_EN | ISP_MOD1_AE_EN | ISP_MOD1_AWB_EN |
	       ISP_MOD1_HIST0_EN;
	writel(val, (u8 *)load + ISP_LOAD_MODULE_BYPASS1);

	/* 7b. Populate 10-bit packed RGB Gamma LUT (gamma ~2.0 via int_sqrt) */
	{
		u32 *gamma = (u32 *)((u8 *)load + ISP_LOAD_GAMMA_OFFSET);
		u32 i;

		for (i = 0; i < ISP_GAMMA_TBL_LEN; i++) {
			u32 v = min_t(u32, int_sqrt(i * 1023), 1023);

			gamma[i] = v | (v << 10) | (v << 20);
		}
	}

	/* 8. Clone into second load buffer for ping-pong safety */
	memcpy(ch->load_buf[1], load, ISP_LOAD_DRAM_SIZE);
}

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
static bool sun60i_isp_ch_busy(u32 inter1, unsigned int id)
{
	u32 state = FIELD_GET(ISP_INTER1_STATUS, inter1);

	if (FIELD_GET(ISP_INTER1_CUR_ID, inter1) != id)
		return false;

	return state == ISP_INTER1_ISP_PRO0 || state == ISP_INTER1_ISP_PRO1 ||
	       state == ISP_INTER1_WRITE_SDRAM ||
	       state == ISP_INTER1_FINISH_END_WAIT;
}

static void sun60i_isp_wait_idle(struct sun60i_isp_ch *ch)
{
	struct sun60i_isp_dev *isp = ch->isp;
	u32 val;
	int ret;

	ret = readl_poll_timeout(ch->ahb + ISP_AHB_INTER_STAT1, val,
				 !sun60i_isp_ch_busy(val, ch->id),
				 500, SUN60I_ISP_STOP_TIMEOUT_US);
	if (ret)
		dev_warn(isp->dev, "ch%u: ISP still busy at stop (0x%08x)\n",
			 ch->id, val);
}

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
		writel(TDM_IRQ_TX_FRM_DONE, isp->tdm_regs + TDM_INT_STATUS0_REG);
		ret = readl_poll_timeout(isp->tdm_regs + TDM_INT_STATUS0_REG,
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
	writel(0, ch->ahb + ISP_AHB_CFG0);
	writel(0, ch->ahb + ISP_AHB_INT_BYPASS);
	writel(0xffffffff, ch->ahb + ISP_AHB_INT_STATUS);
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
		writel(0, isp->regs + ISP_TOP_CFG0_REG);
		if (isp->tdm_active)
			sun60i_isp_tdm_global_stop(isp);
		spin_unlock_irqrestore(&isp->lock, flags);

		if (isp->tdm_irq > 0)
			synchronize_irq(isp->tdm_irq);

		/* TX stops at once with TDM200; let a burst in flight end */
		usleep_range(1000, 1100);
		sun60i_isp_hw_power_off(isp);
	}

	sun60i_isp_tdm_free_ch_bufs(ch);
}

static int sun60i_isp_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct sun60i_isp_ch *ch = to_sun60i_isp_ch(sd);
	struct sun60i_isp_dev *isp = ch->isp;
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
		}

		spin_lock_irqsave(&isp->lock, flags);

		sun60i_isp_init_load_buffer(ch, ch->format.width,
					    ch->format.height);
		ch->active_load_idx = 0;
		ch->params_pending = false;
		ch->gamma_pending = false;

		/* Apply any pre-queued params buffer before frame 0 */
		if (!list_empty(&ch->params.buf_list)) {
			struct sun60i_isp_meta_buf *mbuf;
			struct sun60i_isp_params_cfg *cfg;
			bool dummy = false;

			mbuf = list_first_entry(&ch->params.buf_list,
						struct sun60i_isp_meta_buf, list);
			list_del(&mbuf->list);
			cfg = vb2_plane_vaddr(&mbuf->vb.vb2_buf, 0);
			if (cfg && vb2_get_plane_payload(&mbuf->vb.vb2_buf, 0) >= sizeof(*cfg))
				sun60i_isp_apply_params(ch->load_buf[0], cfg, &dummy);
			mbuf->vb.sequence = 0;
			mbuf->vb.vb2_buf.timestamp = ktime_get_ns();
			vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}

		/* Configure per-channel base physical addresses (>> 2 shift) */
		writel(ch->save_dma >> 2, ch->ahb + ISP_AHB_SAVE_ADDR);
		writel(ch->load_dma[0] >> 2, ch->ahb + ISP_AHB_LOAD_ADDR);
		if (isp->variant->has_save_load_reg)
			writel(ch->save_load_dma >> 2,
			       ch->ahb + ISP_AHB_SAVE_LOAD_ADDR);

		/* Clear pending IRQs and unmask operational and error interrupts */
		writel(0xffffffff, ch->ahb + ISP_AHB_INT_STATUS);
		writel(ISP_IRQ_ENABLE_MASK, ch->ahb + ISP_AHB_INT_BYPASS);

		/* Start global TDM200, then this channel's TDM200 RX, then ISP TOP */
		if (first_stream && use_tdm)
			sun60i_isp_tdm_global_start(isp);

		if (use_tdm)
			sun60i_isp_tdm_rx_start(ch);

		if (first_stream) {
			val = ISP_TOP_EN;
			writel(val, isp->regs + ISP_TOP_CFG0_REG);
			if (use_tdm) {
				val |= ISP_TOP_MODE_OFFLINE;
				writel(val, isp->regs + ISP_TOP_CFG0_REG);
			}
			val |= ISP_TOP_CAP_EN;
			writel(val, isp->regs + ISP_TOP_CFG0_REG);
		}

		/* Arm Gamma LUT and trigger per-channel capture start */
		val = ISP_AHB_GAMMA_UPDATE | ISP_AHB_PARA_READY | ISP_AHB_CAP_EN;
		writel(val, ch->ahb + ISP_AHB_CFG0);

		ch->streaming = true;
		ch->frame_count = 0;
		isp->stream_count++;

		spin_unlock_irqrestore(&isp->lock, flags);
		mutex_unlock(&isp->stream_lock);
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

static int sun60i_isp_enum_mbus_code(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad == SUN60I_ISP_PAD_SINK) {
		switch (code->index) {
		case 0:
			code->code = MEDIA_BUS_FMT_SGBRG10_1X10;
			break;
		case 1:
			code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
			break;
		case 2:
			code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
			break;
		case 3:
			code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
			break;
		default:
			return -EINVAL;
		}
	} else if (code->pad == SUN60I_ISP_PAD_SOURCE) {
		switch (code->index) {
		case 0:
			code->code = MEDIA_BUS_FMT_UYVY8_1X16;
			break;
		case 1:
			code->code = MEDIA_BUS_FMT_YUYV8_1_5X8;
			break;
		default:
			return -EINVAL;
		}
	} else {
		return -EINVAL;
	}

	return 0;
}

static int sun60i_isp_get_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	struct sun60i_isp_ch *ch = to_sun60i_isp_ch(sd);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		struct v4l2_mbus_framefmt *try_fmt;

		try_fmt = v4l2_subdev_state_get_format(state, fmt->pad);
		if (!try_fmt)
			return -EINVAL;
		fmt->format = *try_fmt;
	} else {
		fmt->format = ch->format;
		if (fmt->pad == SUN60I_ISP_PAD_SOURCE)
			fmt->format.code = MEDIA_BUS_FMT_UYVY8_1X16;
	}

	return 0;
}

static int sun60i_isp_set_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	struct sun60i_isp_ch *ch = to_sun60i_isp_ch(sd);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		struct v4l2_mbus_framefmt *try_fmt;

		try_fmt = v4l2_subdev_state_get_format(state, fmt->pad);
		if (!try_fmt)
			return -EINVAL;
		*try_fmt = fmt->format;
	} else {
		if (fmt->pad == SUN60I_ISP_PAD_SINK) {
			ch->format = fmt->format;
		} else {
			fmt->format = ch->format;
			fmt->format.code = MEDIA_BUS_FMT_UYVY8_1X16;
		}
	}

	return 0;
}

static const struct v4l2_subdev_video_ops sun60i_isp_video_ops = {
	.s_stream = sun60i_isp_s_stream,
};

static const struct v4l2_subdev_pad_ops sun60i_isp_pad_ops = {
	.enum_mbus_code = sun60i_isp_enum_mbus_code,
	.get_fmt = sun60i_isp_get_fmt,
	.set_fmt = sun60i_isp_set_fmt,
};

static const struct v4l2_subdev_ops sun60i_isp_subdev_ops = {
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

static int sun60i_isp_meta_buf_prepare(struct vb2_buffer *vb)
{
	unsigned int size = (vb->vb2_queue->type == V4L2_BUF_TYPE_META_OUTPUT) ?
			    sizeof(struct sun60i_isp_params_cfg) :
			    sizeof(struct sun60i_isp_stat_buffer);

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;

	if (vb->vb2_queue->type == V4L2_BUF_TYPE_META_CAPTURE)
		vb2_set_plane_payload(vb, 0, size);

	return 0;
}

static void sun60i_isp_params_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct sun60i_isp_meta_buf *mbuf =
		container_of(vbuf, struct sun60i_isp_meta_buf, vb);
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(vb->vb2_queue);
	unsigned long flags;

	spin_lock_irqsave(&ch->isp->lock, flags);
	list_add_tail(&mbuf->list, &ch->params.buf_list);
	spin_unlock_irqrestore(&ch->isp->lock, flags);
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

static void sun60i_isp_meta_stop_streaming(struct vb2_queue *q)
{
	struct sun60i_isp_ch *ch = vb2_get_drv_priv(q);
	struct list_head *head = (q->type == V4L2_BUF_TYPE_META_OUTPUT) ?
				 &ch->params.buf_list : &ch->stats.buf_list;
	struct sun60i_isp_meta_buf *mbuf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&ch->isp->lock, flags);
	list_for_each_entry_safe(mbuf, tmp, head, list) {
		list_del(&mbuf->list);
		vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	spin_unlock_irqrestore(&ch->isp->lock, flags);
}

static const struct vb2_ops sun60i_isp_params_vb2_ops = {
	.queue_setup = sun60i_isp_meta_queue_setup,
	.buf_prepare = sun60i_isp_meta_buf_prepare,
	.buf_queue = sun60i_isp_params_buf_queue,
	.stop_streaming = sun60i_isp_meta_stop_streaming,
};

static const struct vb2_ops sun60i_isp_stats_vb2_ops = {
	.queue_setup = sun60i_isp_meta_queue_setup,
	.buf_prepare = sun60i_isp_meta_buf_prepare,
	.buf_queue = sun60i_isp_stats_buf_queue,
	.stop_streaming = sun60i_isp_meta_stop_streaming,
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
	q->mem_ops = &vb2_vmalloc_memops;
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
	.registered = sun60i_isp_subdev_registered,
	.unregistered = sun60i_isp_subdev_unregistered,
};

static void sun60i_isp_free_ch_dma(struct sun60i_isp_ch *ch)
{
	struct device *dev = ch->isp->dev;

	sun60i_isp_tdm_free_ch_bufs(ch);
	if (ch->load_buf[0]) {
		dma_free_coherent(dev, ISP_LOAD_DRAM_SIZE, ch->load_buf[0],
				  ch->load_dma[0]);
		ch->load_buf[0] = NULL;
	}
	if (ch->load_buf[1]) {
		dma_free_coherent(dev, ISP_LOAD_DRAM_SIZE, ch->load_buf[1],
				  ch->load_dma[1]);
		ch->load_buf[1] = NULL;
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
	int ret;

	ch->isp = isp;
	ch->id = id;
	ch->ahb = isp->regs + ISP_AHB_BASE + id * isp->variant->ahb_stride;
	mutex_init(&ch->params.lock);
	mutex_init(&ch->stats.lock);
	INIT_LIST_HEAD(&ch->params.buf_list);
	INIT_LIST_HEAD(&ch->stats.buf_list);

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

	ch->load_buf[0] = dma_alloc_coherent(dev, ISP_LOAD_DRAM_SIZE,
					     &ch->load_dma[0], GFP_KERNEL);
	ch->load_buf[1] = dma_alloc_coherent(dev, ISP_LOAD_DRAM_SIZE,
					     &ch->load_dma[1], GFP_KERNEL);
	ch->save_buf = dma_alloc_coherent(dev, ISP_SAVE_DRAM_SIZE,
					  &ch->save_dma, GFP_KERNEL);
	ch->save_load_buf = dma_alloc_coherent(dev, ISP_SAVE_LOAD_DRAM_SIZE,
					       &ch->save_load_dma, GFP_KERNEL);
	if (!ch->load_buf[0] || !ch->load_buf[1] ||
	    !ch->save_buf || !ch->save_load_buf) {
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
	ch->subdev.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;

	ch->pads[SUN60I_ISP_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	ch->pads[SUN60I_ISP_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ch->pads[SUN60I_ISP_PAD_PARAMS].flags = MEDIA_PAD_FL_SINK;
	ch->pads[SUN60I_ISP_PAD_STATS].flags = MEDIA_PAD_FL_SOURCE;
	ch->subdev.entity.function = MEDIA_ENT_F_PROC_VIDEO_ISP;

	ret = media_entity_pads_init(&ch->subdev.entity, SUN60I_ISP_NUM_PADS,
				     ch->pads);
	if (ret) {
		if (id > 0)
			fwnode_handle_put(fwnode);
		sun60i_isp_free_ch_dma(ch);
		return ret;
	}

	/* Default 1080p format */
	ch->format.width = 1920;
	ch->format.height = 1080;
	ch->format.code = MEDIA_BUS_FMT_SGBRG10_1X10;
	ch->format.field = V4L2_FIELD_NONE;

	ret = v4l2_async_register_subdev(&ch->subdev);
	if (ret) {
		dev_err(dev, "failed to register v4l2 async subdev ch%u: %d\n",
			id, ret);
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

	/* Probe silicon hardware version */
	ret = sun60i_isp_hw_power_on(isp);
	if (!ret) {
		writel(ISP_TOP_VER_RD_EN, isp->regs + ISP_TOP_CFG0_REG);
		isp->isp_ver = readl(isp->regs + ISP_VER_CFG_REG);
		writel(0, isp->regs + ISP_TOP_CFG0_REG);
		sun60i_isp_hw_power_off(isp);

		dev_info(dev, "Allwinner Hardware ISP version: 0x%08x (rev %x.%x)\n",
			 isp->isp_ver,
			 (isp->isp_ver >> 12) & 0xfff,
			 isp->isp_ver & 0xfff);
	}

	for (i = 0; i < SUN60I_ISP_MAX_CH; i++) {
		ret = sun60i_isp_setup_channel(pdev, isp, i);
		if (ret)
			goto err_cleanup_ch;
	}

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
