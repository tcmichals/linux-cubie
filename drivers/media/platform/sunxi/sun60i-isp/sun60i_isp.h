/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Allwinner A733 / T527 Hardware ISP 602 Driver
 *
 * Copyright (c) 2026 Tim Michals <tcmichals@gmail.com>
 */

#ifndef _SUN60I_ISP_H_
#define _SUN60I_ISP_H_

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <media/media-entity.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <linux/sun60i-isp-config.h>
#include <linux/wait.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-v4l2.h>

#include "sun60i_isp_tdm.h"

#define SUN60I_ISP_MAX_CH	2

#define SUN60I_ISP_PAD_SINK	0
#define SUN60I_ISP_PAD_SOURCE	1
#define SUN60I_ISP_PAD_PARAMS	2
#define SUN60I_ISP_PAD_STATS	3
#define SUN60I_ISP_NUM_PADS	4

struct sun60i_isp_dev;

struct sun60i_isp_meta_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct sun60i_isp_meta_node {
	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	struct mutex lock;
	struct list_head buf_list;
	bool registered;
};

struct sun60i_isp_variant {
	const char *name;
	unsigned int ahb_stride;
	bool has_save_load_reg;
	u32 override_words[4];
	bool has_override;
};

struct sun60i_isp_ch {
	struct sun60i_isp_dev		*isp;
	unsigned int			id;
	void __iomem			*ahb;
	int				irq;
	bool				registered;

	struct v4l2_subdev		subdev;
	struct media_pad		pads[SUN60I_ISP_NUM_PADS];
	struct v4l2_mbus_framefmt	format;

	/* Coherent DMA parameter buffers */
	void				*load_buf[2];
	dma_addr_t			load_dma[2];
	void				*save_buf;
	dma_addr_t			save_dma;
	void				*save_load_buf;
	dma_addr_t			save_load_dma;
	int				active_load_idx;
	bool				params_pending;
	bool				gamma_pending;

	struct sun60i_isp_meta_node	params;
	struct sun60i_isp_meta_node	stats;

	/* Per-channel TDM200 RX coherent DMA buffers */
	void				*tdm_buf[TDM_OFFLINE_BUF_NUM];
	dma_addr_t			tdm_dma[TDM_OFFLINE_BUF_NUM];
	size_t				tdm_buf_size;
	bool				tdm_rx_active;
	u64				tdm_rx_frames;

	u64				frame_count;
	bool				streaming;
};

struct sun60i_isp_dev {
	struct device			*dev;
	void __iomem			*regs;
	void __iomem			*tdm_regs;
	struct clk			*clk_bus;
	struct clk			*clk_mod;
	struct clk			*clk_ram;
	struct reset_control		*rst;
	int				tdm_irq;

	const struct sun60i_isp_variant	*variant;
	struct sun60i_isp_ch		ch[SUN60I_ISP_MAX_CH];

	u32				isp_ver;
	int				stream_count;
	bool				tdm_active;
	u64				tdm_tx_frames;
	wait_queue_head_t		tdm_wq;

	struct mutex			stream_lock;
	spinlock_t			lock;
};

static inline struct sun60i_isp_ch *to_sun60i_isp_ch(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sun60i_isp_ch, subdev);
}

#endif /* _SUN60I_ISP_H_ */
