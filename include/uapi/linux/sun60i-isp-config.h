/* SPDX-License-Identifier: GPL-2.0-or-later WITH Linux-syscall-note */
/*
 * Allwinner A733 / T527 Hardware ISP 602 Userspace API
 *
 * Copyright (c) 2026 Tim Michals <tcmichals@gmail.com>
 */

#ifndef _UAPI_SUN60I_ISP_CONFIG_H
#define _UAPI_SUN60I_ISP_CONFIG_H

#include <linux/types.h>

#define SUN60I_ISP_PARAM_API_V1		1

/* Module enable / config update bitmasks */
#define SUN60I_ISP_MOD_BLC		(1U << 0)
#define SUN60I_ISP_MOD_WB		(1U << 1)
#define SUN60I_ISP_MOD_CCM		(1U << 2)
#define SUN60I_ISP_MOD_GAMMA		(1U << 3)

/*
 * Statistics blocks: only in module_en_update and module_ens (no config
 * struct, the driver sets the windows from the frame size)
 */
#define SUN60I_ISP_MOD_STAT_AE		(1U << 4)
#define SUN60I_ISP_MOD_STAT_AWB		(1U << 5)
#define SUN60I_ISP_MOD_STAT_HIST0	(1U << 6)

#define SUN60I_ISP_GAMMA_LUT_SIZE	1024

/**
 * struct sun60i_isp_blc_config - Black Level Correction (13-bit signed)
 * @r: Red channel offset (13-bit two's complement, e.g. -64)
 * @gr: Green-Red channel offset
 * @gb: Green-Blue channel offset
 * @b: Blue channel offset
 */
struct sun60i_isp_blc_config {
	__s16 r;
	__s16 gr;
	__s16 gb;
	__s16 b;
};

/**
 * struct sun60i_isp_wb_config - White Balance Gains (Q8, 256 = 1.0x, max 4095)
 * @r: Red channel gain
 * @gr: Green-Red channel gain
 * @gb: Green-Blue channel gain
 * @b: Blue channel gain
 */
struct sun60i_isp_wb_config {
	__u16 r;
	__u16 gr;
	__u16 gb;
	__u16 b;
};

/**
 * struct sun60i_isp_ccm_config - 3x3 Color Correction Matrix (Q8, 256 = 1.0)
 * @coeff: Row-major 3x3 matrix coefficients (12-bit signed)
 * @offset: Post-matrix R, G, B offsets (13-bit signed)
 */
struct sun60i_isp_ccm_config {
	__s16 coeff[9];
	__s16 offset[3];
};

/**
 * struct sun60i_isp_gamma_config - 1024-entry 10-bit RGB Gamma LUT
 * @lut_r: Red channel LUT entries (0..1023)
 * @lut_g: Green channel LUT entries (0..1023)
 * @lut_b: Blue channel LUT entries (0..1023)
 */
struct sun60i_isp_gamma_config {
	__u16 lut_r[SUN60I_ISP_GAMMA_LUT_SIZE];
	__u16 lut_g[SUN60I_ISP_GAMMA_LUT_SIZE];
	__u16 lut_b[SUN60I_ISP_GAMMA_LUT_SIZE];
};

/**
 * struct sun60i_isp_params_cfg - ISP 602 per-frame userspace parameters
 * @version: API version (must be SUN60I_ISP_PARAM_API_V1)
 * @module_en_update: Bitmask of SUN60I_ISP_MOD_* to enable/disable
 * @module_ens: Target enable state for bits in @module_en_update
 * @module_cfg_update: Bitmask of SUN60I_ISP_MOD_* whose config struct is
 *	valid; the SUN60I_ISP_MOD_STAT_* bits have no config struct and are
 *	rejected here
 * @blc: Black Level Correction config
 * @wb: White Balance gain config
 * @ccm: Color Correction Matrix config
 * @gamma: Gamma LUT config
 */
struct sun60i_isp_params_cfg {
	__u32 version;
	__u32 module_en_update;
	__u32 module_ens;
	__u32 module_cfg_update;
	struct sun60i_isp_blc_config blc;
	struct sun60i_isp_wb_config wb;
	struct sun60i_isp_ccm_config ccm;
	struct sun60i_isp_gamma_config gamma;
};

#define SUN60I_ISP_STAT_REGS_SIZE	0x0100
#define SUN60I_ISP_STAT_AE_SIZE		0x0360
#define SUN60I_ISP_STAT_RES_SIZE	0x0020
#define SUN60I_ISP_STAT_AF_SIZE		0x0c00
#define SUN60I_ISP_STAT_AWB_SIZE	0x1800
#define SUN60I_ISP_STAT_AFS_SIZE	0x0200
#define SUN60I_ISP_STAT_HIST0_SIZE	0x0400
#define SUN60I_ISP_STAT_HIST1_SIZE	0x0400
#define SUN60I_ISP_STAT_PLTM_SIZE	0x0780

/**
 * struct sun60i_isp_stat_buffer - ISP 602 per-frame statistics
 *
 * The ISP writes this buffer itself: the layout is the hardware save area
 * (27136 bytes, vendor isp600_reg_cfg.h ISP_STAT_*_SIZE). The driver
 * enables the AE, AWB and HIST0 blocks at stream start; a params buffer can
 * switch them (SUN60I_ISP_MOD_STAT_*). Blocks that are off are not written:
 * their bytes keep what the buffer held before. The frame the statistics
 * belong to is the vb2 buffer sequence, which is shared with the params
 * buffers and the ISP FRAME_SYNC event. All values are little endian.
 *
 * The driver fits the statistics windows to the frame at stream start: a
 * grid is centred in the frame, one window is the frame size divided by the
 * grid (rounded down), so up to cols - 1 columns and rows - 1 rows of pixels
 * at the edges are not counted.
 *
 * @regs: save registers
 * @ae: AE statistics (offset 0x0100): 24 x 18 windows, row-major from the
 *	top left, one __u16 per window (432 entries, 864 bytes). Bits 11:0
 *	are the mean of the window in the raw domain after lens shading
 *	(Allwinner ST_LSC), 12 bits full scale.
 * @reserved: reserved
 * @af_iir_acc: AF IIR accumulators
 * @af_fir_acc: AF FIR accumulators
 * @af_iir_cnt: AF IIR counters
 * @af_fir_cnt: AF FIR counters
 * @af_hl_cnt: AF highlight counters
 * @awb: AWB statistics (offset 0x4080): 32 x 24 windows, row-major from the
 *	top left, 8 bytes per window (768 entries, 6144 bytes): __u16 R,
 *	__u16 G, __u16 B, __u16 not used. Bits 11:0 of R, G and B are the
 *	means of the window in the raw domain after lens shading (ST_LSC),
 *	12 bits full scale, after the WB gains (the vendor library divides
 *	the means by the WB gains of the frame).
 * @afs: anti-flicker statistics
 * @hist0: histogram 0 (offset 0x5a80): 256 bins of 8-bit luminance, one
 *	__u32 count per bin (1024 bytes), over the whole frame, from the raw
 *	data after lens shading (ST_LSC, the AE tap). The input is shifted 4
 *	bits more than for AE, as the vendor library does: bin n is AE scale
 *	16 n to 16 n + 15.
 * @hist1: histogram 1
 * @pltm: PLTM luminance statistics
 */
struct sun60i_isp_stat_buffer {
	__u8 regs[SUN60I_ISP_STAT_REGS_SIZE];
	__u8 ae[SUN60I_ISP_STAT_AE_SIZE];
	__u8 reserved[SUN60I_ISP_STAT_RES_SIZE];
	__u8 af_iir_acc[SUN60I_ISP_STAT_AF_SIZE];
	__u8 af_fir_acc[SUN60I_ISP_STAT_AF_SIZE];
	__u8 af_iir_cnt[SUN60I_ISP_STAT_AF_SIZE];
	__u8 af_fir_cnt[SUN60I_ISP_STAT_AF_SIZE];
	__u8 af_hl_cnt[SUN60I_ISP_STAT_AF_SIZE];
	__u8 awb[SUN60I_ISP_STAT_AWB_SIZE];
	__u8 afs[SUN60I_ISP_STAT_AFS_SIZE];
	__u8 hist0[SUN60I_ISP_STAT_HIST0_SIZE];
	__u8 hist1[SUN60I_ISP_STAT_HIST1_SIZE];
	__u8 pltm[SUN60I_ISP_STAT_PLTM_SIZE];
};

#endif /* _UAPI_SUN60I_ISP_CONFIG_H */
