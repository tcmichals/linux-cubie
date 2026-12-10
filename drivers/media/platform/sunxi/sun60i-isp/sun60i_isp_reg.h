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

/* AHB Configuration Registers (ch0: +0x0020, ch1: +0x0050, stride 0x30) */
#define ISP_AHB_STRIDE			0x0030
#define ISP_AHB_BASE(ch)		(0x0020 + (ch) * ISP_AHB_STRIDE)
#define ISP_CH_AHB_CFG0(ch)		(ISP_AHB_BASE(ch) + 0x00)
#define ISP_CH_LOAD_ADDR(ch)		(ISP_AHB_BASE(ch) + 0x04)
#define ISP_CH_INT_BYPASS(ch)		(ISP_AHB_BASE(ch) + 0x08)
#define ISP_CH_INT_STATUS(ch)		(ISP_AHB_BASE(ch) + 0x0c)
#define ISP_CH_INTER_STAT0(ch)		(ISP_AHB_BASE(ch) + 0x10)
#define ISP_CH_INTER_STAT1(ch)		(ISP_AHB_BASE(ch) + 0x14)
#define ISP_CH_INTER_STAT2(ch)		(ISP_AHB_BASE(ch) + 0x18)
#define ISP_CH_SAVE_ADDR(ch)		(ISP_AHB_BASE(ch) + 0x1c)
#define ISP_CH_SAVE_LOAD_ADDR(ch)	(ISP_AHB_BASE(ch) + 0x20)

#define ISP_AHB_CFG0_REG		0x0020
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

#define ISP_LOAD_ADDR_REG		0x0024
#define ISP_INT_BYPASS_REG		0x0028
#define ISP_INT_STATUS_REG		0x002c

#define ISP_INTER_STATUS0_REG		0x0030
#define ISP_INTER_STATUS1_REG		0x0034
#define ISP_INTER_STATUS2_REG		0x0038

/*
 * ISP_CH_INTER_STAT1: one-hot processing state and the channel the ISP works
 * on (isp600_reg_cfg.h ISP_STATUS_*, ISP_CUR_ID)
 */
#define ISP_INTER1_STATUS		GENMASK(15, 0)
#define ISP_INTER1_ISP_PRO0		BIT(7)
#define ISP_INTER1_ISP_PRO1		BIT(8)
#define ISP_INTER1_WRITE_SDRAM		BIT(9)
#define ISP_INTER1_FINISH_END_WAIT	BIT(10)
#define ISP_INTER1_CUR_ID		GENMASK(17, 16)

#define ISP_SAVE_ADDR_REG		0x003c
#define ISP_SAVE_LOAD_ADDR_REG		0x0040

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
#define ISP_LOAD_INPUT_SIZE		0x0120
#define ISP_LOAD_VALID_SIZE		0x0124
#define ISP_LOAD_VALID_START		0x0128
#define ISP_LOAD_MODULE_BYPASS0		0x0130
#define ISP_LOAD_MODULE_BYPASS1		0x0134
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
