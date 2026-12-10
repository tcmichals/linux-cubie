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
#include <linux/workqueue.h>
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

#define SUN60I_ISP_NUM_ERRORS		10
#define SUN60I_ISP_TDM_NUM_ERRORS	11

/*
 * Three load buffers: the one the ISP loads from (active), the one it loaded
 * from before the last switch (retiring, kept until the next PARA_LOAD) and
 * one the params worker fills with the next parameters.
 */
#define SUN60I_ISP_LOAD_BUF_NUM	3

struct sun60i_isp_dev;

/**
 * struct sun60i_isp_params_hw - load-buffer values of one params buffer
 * @en_mask: ISP_MOD1_* enable bits to change in ISP_LOAD_MODULE_BYPASS1
 * @en_val: new value of the bits in @en_mask
 * @cfg_update: SUN60I_ISP_MOD_* blocks whose values below are valid
 * @blc: ISP_LOAD_BLC_OFFSET0/1 fields
 * @wb: ISP_LOAD_WB_GAIN0/1 fields
 * @ccm: ISP_LOAD_CCM_M0..M4 and ISP_LOAD_CCM_OFF fields
 * @gamma: packed RGB gamma table (10 bits per colour)
 */
struct sun60i_isp_params_hw {
	u32 en_mask;
	u32 en_val;
	u32 cfg_update;
	u32 blc[2];
	u32 wb[2];
	u32 ccm[6];
	u32 gamma[SUN60I_ISP_GAMMA_LUT_SIZE];
};

/**
 * struct sun60i_isp_params_shadow - kernel copy of a params buffer
 * @cfg: copy of the userspace buffer, taken and validated in buf_prepare
 * @hw: load-buffer values computed from @cfg in buf_prepare
 */
struct sun60i_isp_params_shadow {
	struct sun60i_isp_params_cfg cfg;
	struct sun60i_isp_params_hw hw;
};

/**
 * struct sun60i_isp_meta_buf - params or stats buffer
 * @vb: vb2 buffer
 * @list: entry in the queue's buf_list
 * @shadow: params buffers only: kernel copy, allocated in buf_init
 */
struct sun60i_isp_meta_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	struct sun60i_isp_params_shadow *shadow;
};

struct sun60i_isp_meta_node {
	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	struct mutex lock;
	struct list_head buf_list;
	bool registered;
	/* Between start_streaming and stop_streaming, under isp->lock */
	bool streaming;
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
	/* Active sink format, latched at stream start */
	struct v4l2_mbus_framefmt	format;

	/* Coherent DMA parameter buffers */
	void				*load_buf[SUN60I_ISP_LOAD_BUF_NUM];
	dma_addr_t			load_dma[SUN60I_ISP_LOAD_BUF_NUM];
	void				*save_buf;
	dma_addr_t			save_dma;
	void				*save_load_buf;
	dma_addr_t			save_load_dma;

	/*
	 * Latest load-buffer contents. Changed only by the params worker and
	 * at stream start, while the worker cannot run.
	 */
	u32				*load_img;
	struct work_struct		params_work;
	/* Load buffer indexes (-1: none) and ready params, under isp->lock */
	int				active_load_idx;
	int				retire_load_idx;
	int				ready_load_idx;
	bool				ready_gamma;
	struct sun60i_isp_meta_buf	*ready_params;

	struct sun60i_isp_meta_node	params;
	struct sun60i_isp_meta_node	stats;

	/* Stats buffers owned by the ISP, under isp->lock */
	struct sun60i_isp_meta_buf	*stats_cur;
	struct sun60i_isp_meta_buf	*stats_next;
	u64				stats_saves;
	wait_queue_head_t		stats_wq;

	/* Per-channel TDM200 RX coherent DMA buffers */
	void				*tdm_buf[TDM_OFFLINE_BUF_NUM];
	dma_addr_t			tdm_dma[TDM_OFFLINE_BUF_NUM];
	size_t				tdm_buf_size;
	bool				tdm_rx_active;
	unsigned long			tdm_rx_frames;

	/* Interrupt error counters, index of sun60i_isp_errors[] */
	unsigned long			errors[SUN60I_ISP_NUM_ERRORS];
	/* An error interrupt came during the current frame */
	bool				frame_error;

	/*
	 * Sequence number of the current frame, shared by the params and
	 * stats buffers and the FRAME_SYNC event. Under isp->lock.
	 */
	u32				frame_sequence;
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

	/* ISP_VER_CFG_REG, read at the first stream start; 0 until then */
	u32				isp_ver;
	int				stream_count;
	bool				tdm_active;
	u64				tdm_tx_frames;
	unsigned long			tdm_errors[SUN60I_ISP_TDM_NUM_ERRORS];
	struct dentry			*debugfs_dir;
	wait_queue_head_t		tdm_wq;

	struct mutex			stream_lock;
	spinlock_t			lock;
};

static inline struct sun60i_isp_ch *to_sun60i_isp_ch(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sun60i_isp_ch, subdev);
}

#endif /* _SUN60I_ISP_H_ */
