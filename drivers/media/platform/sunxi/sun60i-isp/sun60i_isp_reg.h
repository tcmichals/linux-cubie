/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Allwinner A733 / T527 Hardware ISP 602 Register Definitions
 *
 * Copyright (c) 2026 Tim Michals <tcmichals@gmail.com>
 */

#ifndef _SUN60I_ISP_REG_H_
#define _SUN60I_ISP_REG_H_

#include <linux/types.h>
#include <linux/bits.h>

/* Top Configuration Registers (Base: 0x05900000) */
#define ISP_TOP_CFG0_REG		0x0000
#define ISP_TOP_EN			BIT(0)
#define ISP_TOP_MODE_OFFLINE		BIT(1)
#define ISP_TOP_CAP_EN			BIT(2)
#define ISP_TOP_VER_RD_EN		BIT(3)

#define ISP_TOP_CFG1_REG		0x0004
#define ISP_TOP_LUT_LOAD_EN		BIT(0)

#define ISP_VER_CFG_REG			0x0010
#define ISP_VER_SMALL_MASK		GENMASK(11, 0)
#define ISP_VER_BIG_MASK		GENMASK(23, 12)

/*
 * Per-channel AHB register banks, ISP_AHB_BASE + ch * stride. The stride is
 * 0x30 on A733 and 0x20 on A523/T527, which has no SAVE_LOAD_ADDR register
 * in the bank (isp600_reg.h, CONFIG_ARCH_SUN55IW3).
 */
#define ISP_AHB_BASE			0x0020
#define ISP_AHB_STRIDE_A733		0x0030
#define ISP_AHB_STRIDE_A523		0x0020

#define ISP_AHB_CFG0			0x00
#define ISP_AHB_CAP_EN			BIT(0)
#define ISP_AHB_PARA_READY		BIT(1)
#define ISP_AHB_RSC_UPDATE		BIT(8)
#define ISP_AHB_GAMMA_UPDATE		BIT(9)
#define ISP_AHB_DRC_UPDATE		BIT(10)
#define ISP_AHB_D3D_UPDATE		BIT(13)
#define ISP_AHB_PLTM_UPDATE		BIT(14)
#define ISP_AHB_CEM_UPDATE		BIT(15)
#define ISP_AHB_MSC_UPDATE		BIT(16)
#define ISP_AHB_NR_MSC_UPDATE		BIT(18)

#define ISP_AHB_LOAD_ADDR		0x04
#define ISP_AHB_INT_BYPASS		0x08
#define ISP_AHB_INT_STATUS		0x0c
#define ISP_AHB_INTER_STAT0		0x10
#define ISP_AHB_INTER_STAT1		0x14
#define ISP_AHB_INTER_STAT2		0x18
#define ISP_AHB_SAVE_ADDR		0x1c
#define ISP_AHB_SAVE_LOAD_ADDR		0x20

/*
 * ISP_AHB_INTER_STAT1: one-hot processing state and the channel the ISP works
 * on (isp600_reg_cfg.h ISP_STATUS_*, ISP_CUR_ID)
 */
#define ISP_INTER1_STATUS		GENMASK(15, 0)
#define ISP_INTER1_ISP_PRO0		BIT(7)
#define ISP_INTER1_ISP_PRO1		BIT(8)
#define ISP_INTER1_WRITE_SDRAM		BIT(9)
#define ISP_INTER1_FINISH_END_WAIT	BIT(10)
#define ISP_INTER1_CUR_ID		GENMASK(17, 16)


/* Interrupt bits for ISP_INT_BYPASS_REG and ISP_INT_STATUS_REG */
#define ISP_IRQ_FINISH			BIT(0)
#define ISP_IRQ_START			BIT(1)
#define ISP_IRQ_PARA_SAVE		BIT(2)
#define ISP_IRQ_PARA_LOAD		BIT(3)
#define ISP_IRQ_N_LINE_START		BIT(4)
#define ISP_IRQ_HB_SHORT		BIT(9)
#define ISP_IRQ_CFG_ERROR		BIT(10)
#define ISP_IRQ_FRAME_LOST		BIT(11)
#define ISP_IRQ_INTER_FIFO_FULL		BIT(16)
#define ISP_IRQ_WDMA_FIFO_FULL		BIT(17)
#define ISP_IRQ_WDMA_OVER_BND		BIT(18)
#define ISP_IRQ_RDMA_FIFO_FULL		BIT(19)
#define ISP_IRQ_LBC_ERROR		BIT(20)
#define ISP_IRQ_DDR_RW_ERROR		BIT(21)
#define ISP_IRQ_AHB_MBUS_W		BIT(22)

#define ISP_IRQ_ERRORS \
	(ISP_IRQ_HB_SHORT | ISP_IRQ_CFG_ERROR | ISP_IRQ_FRAME_LOST | \
	 ISP_IRQ_INTER_FIFO_FULL | ISP_IRQ_WDMA_FIFO_FULL | \
	 ISP_IRQ_WDMA_OVER_BND | ISP_IRQ_RDMA_FIFO_FULL | \
	 ISP_IRQ_LBC_ERROR | ISP_IRQ_DDR_RW_ERROR | ISP_IRQ_AHB_MBUS_W)

#define ISP_IRQ_ENABLE_MASK \
	(ISP_IRQ_PARA_LOAD | ISP_IRQ_PARA_SAVE | ISP_IRQ_ERRORS)

/*
 * Load Buffer DRAM Layout (Base: load_para[0/1])
 * Offset +0x0100 is ISP_LOAD_REG_OFFSET.
 */
#define ISP_LOAD_GLOBAL_CFG0		0x0100
#define ISP_LOAD_GLOBAL_CFG1		0x0104
#define ISP_CFG1_SPEED_MODE		GENMASK(2, 0)
#define ISP_CFG1_LAST_BLANK_CYCLE	GENMASK(6, 4)
#define ISP_CFG1_DBG_OUT_SEL		GENMASK(12, 8)
#define ISP_LOAD_SAVE_LOAD_ADDR_A523	0x0114
#define ISP_LOAD_INPUT_SIZE		0x0120
#define ISP_LOAD_VALID_SIZE		0x0124
#define ISP_LOAD_VALID_START		0x0128
#define ISP_LOAD_MODULE_BYPASS0		0x0130
#define ISP_LOAD_MODULE_BYPASS1		0x0134

/*
 * Statistics source select (vendor libisp bsp_isp_set_ae_src(),
 * bsp_isp_set_awb_src(), bsp_isp_set_hist_src()). The taps are named in the
 * Allwinner Linux ISP guide 3.8.2: AE 0 ST_FEMSC, 1 ST_LSC, 2 ST_CNR,
 * 3 ST_DRC, 4 ST_CSC; HIST 0 ST_LSC, 1 ST_CNR, 2 ST_DRC, 3 ST_CSC; AWB
 * 0 ST_LSC (raw, after lens shading), 1 ST_LTM (RGB, after PLTM).
 */
#define ISP_LOAD_STAT_SRC		0x013c
#define ISP_STAT_SRC_AE_MODE		GENMASK(1, 0)
#define ISP_STAT_SRC_AE_SEL		GENMASK(6, 4)
#define ISP_STAT_SRC_AWB_SEL		BIT(8)
#define ISP_STAT_SRC_AF_SEL		BIT(12)
#define ISP_STAT_SRC_HIST0_SEL		GENMASK(17, 16)
#define ISP_STAT_SRC_HIST1_SEL		GENMASK(21, 20)
#define ISP_STAT_AWB_SEL_LSC		0
#define ISP_LOAD_SOC_CFG		0x0160
#define ISP_LOAD_VIN_CFG0		0x0170
#define ISP_LOAD_CH0_EXPAND_CFG0	0x0198

/* BLC, WB, and CCM offsets within load buffer */
#define ISP_LOAD_BLC_OFFSET0		0x0398
#define ISP_LOAD_BLC_OFFSET1		0x039c
#define ISP_LOAD_WB_GAIN0		0x03a0
#define ISP_LOAD_WB_GAIN1		0x03a4
#define ISP_LOAD_CCM_M0			0x04d0
#define ISP_LOAD_CCM_M1			0x04d4
#define ISP_LOAD_CCM_M2			0x04d8
#define ISP_LOAD_CCM_M3			0x04dc
#define ISP_LOAD_CCM_M4			0x04e0
#define ISP_LOAD_CCM_OFF		0x04e4

/* ISP_LOAD_MODULE_BYPASS1 (+0x0134) enable bits (isp600_reg_cfg.h) */
#define ISP_MOD1_D3D_EN			BIT(5)
#define ISP_MOD1_BLC_EN			BIT(6)
#define ISP_MOD1_WB_EN			BIT(7)
#define ISP_MOD1_CCM_EN			BIT(14)
#define ISP_MOD1_GAMMA_EN		BIT(17)
#define ISP_MOD1_AE_EN			BIT(24)
#define ISP_MOD1_AF_EN			BIT(25)
#define ISP_MOD1_AWB_EN			BIT(26)
#define ISP_MOD1_AFS_EN			BIT(27)
#define ISP_MOD1_HIST0_EN		BIT(28)
#define ISP_MOD1_HIST1_EN		BIT(29)

/*
 * Statistics windows in the load image (isp600_reg_cfg.h ISP_AE_REG_OFS,
 * ISP_AWB_REG_OFS, ISP_HIST_REG_OFS; fields from vendor libisp
 * bsp_isp_set_ae_win(), bsp_isp_set_awb_win(), bsp_isp_set_hist_win() and
 * bsp_isp_set_awb_satur_lim()). AE has a fixed grid of 24 x 18 windows and
 * AWB one of 32 x 24; the registers give the size of one window and the
 * start of the grid. HIST counts one window given by its start and size.
 */
#define ISP_STAT_WIN_HSTART		GENMASK(12, 0)
#define ISP_STAT_WIN_VSTART		GENMASK(28, 16)
#define ISP_STAT_WIN_WIDTH		GENMASK(7, 0)
#define ISP_STAT_WIN_HEIGHT		GENMASK(23, 16)
#define ISP_STAT_SHIFT			GENMASK(3, 0)

#define ISP_LOAD_AE_WIN_START		0x0650
#define ISP_LOAD_AE_WIN_SIZE		0x0654
#define ISP_LOAD_AE_CFG			0x0658
#define ISP_AE_SHIFT0			GENMASK(11, 8)
#define ISP_AE_SHIFT2			GENMASK(19, 16)
#define ISP_LOAD_AE_WIN_PIXELS		0x065c
#define ISP_AE_WIN_PIXELS		GENMASK(15, 0)
#define ISP_AE_WIN_COLS			24
#define ISP_AE_WIN_ROWS			18
#define ISP_AE_WIN_MAX			255

#define ISP_LOAD_AWB_WIN_START		0x06e0
#define ISP_LOAD_AWB_WIN_SIZE		0x06e4
#define ISP_LOAD_AWB_CFG		0x06e8
#define ISP_AWB_B_SAT_LIM		GENMASK(27, 16)
#define ISP_LOAD_AWB_SAT_LIM		0x06ec
#define ISP_AWB_R_SAT_LIM		GENMASK(11, 0)
#define ISP_AWB_G_SAT_LIM		GENMASK(27, 16)
#define ISP_AWB_WIN_COLS		32
#define ISP_AWB_WIN_ROWS		24
/* Window size limits of the vendor library (__isp_set_awb_win()) */
#define ISP_AWB_WIN_MAX_WIDTH		132
#define ISP_AWB_WIN_MAX_HEIGHT		176

#define ISP_LOAD_HIST0_WIN_START	0x0710
#define ISP_LOAD_HIST0_WIN_SIZE		0x0714
#define ISP_HIST_WIN_WIDTH		GENMASK(12, 0)
#define ISP_HIST_WIN_HEIGHT		GENMASK(28, 16)
#define ISP_LOAD_HIST0_CFG		0x0718

/* Load Buffer Table Offsets (within ISP_LOAD_DRAM_SIZE = 0x7700) */
#define ISP_LOAD_GAMMA_OFFSET		0x5000
#define ISP_GAMMA_TBL_LEN		1024

/* Save Buffer Statistics Offsets (within ISP_SAVE_DRAM_SIZE = 0x6a00) */
#define ISP_SAVE_STAT_AE_OFS		0x0100
#define ISP_SAVE_STAT_AWB_OFS		0x4080
#define ISP_SAVE_STAT_HIST0_OFS		0x5a80

/* Save-Load Buffer DRAM Layout */
#define ISP_SAVE_LOAD_RANDOM_SEED	0x0030

/* Input formats (Bayer order) */
#define ISP_BGGR			4
#define ISP_RGGB			5
#define ISP_GBRG			6
#define ISP_GRBG			7

#endif /* _SUN60I_ISP_REG_H_ */
