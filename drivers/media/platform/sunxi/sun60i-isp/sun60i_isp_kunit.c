// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * KUnit tests for the Allwinner A733 / T527 Hardware ISP 602 driver.
 *
 * Copyright (c) 2026 Tim Michals <tcmichals@gmail.com>
 */

#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/media-bus-format.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "sun60i_isp.h"
#include "sun60i_isp_reg.h"
#include "sun60i_isp_tbl.h"
#include "sun60i_isp_tdm.h"

#define KUNIT_ISP_TOP_BASE	((void __iomem *)0x10000000UL)
#define KUNIT_ISP_AHB0_BASE	((void __iomem *)0x20000000UL)
#define KUNIT_ISP_AHB1_BASE	((void __iomem *)0x20000030UL)
#define KUNIT_ISP_TDM_BASE	((void __iomem *)0x30000000UL)
#define KUNIT_ISP_MMIO_SPAN	0x400UL
#define KUNIT_ISP_MAX_WRITES	128

struct isp_mmio_write {
	void __iomem *addr;
	u32 val;
};

struct isp_kunit_ctx {
	struct sun60i_isp_dev isp;
	u32 top_regs[KUNIT_ISP_MMIO_SPAN / 4];
	u32 ahb_regs[SUN60I_ISP_MAX_CH][0x40 / 4];
	u32 tdm_regs[KUNIT_ISP_MMIO_SPAN / 4];

	struct isp_mmio_write writes[KUNIT_ISP_MAX_WRITES];
	unsigned int num_writes;
	unsigned int num_reads;

	/* Optional scripted INTER_STAT1 poll behavior for wait_idle test */
	unsigned int idle_poll_target;
	unsigned int idle_polls_left;
	u32 idle_busy_val;
	u32 idle_done_val;
};

static struct isp_kunit_ctx *g_isp_ctx;

static void isp_kunit_reset_log(struct isp_kunit_ctx *ctx)
{
	ctx->num_writes = 0;
	ctx->num_reads = 0;
}

static u32 *isp_kunit_reg_ptr(struct isp_kunit_ctx *ctx, void __iomem *addr)
{
	uintptr_t p = (uintptr_t)addr;
	uintptr_t top = (uintptr_t)KUNIT_ISP_TOP_BASE;
	uintptr_t ahb0 = (uintptr_t)KUNIT_ISP_AHB0_BASE;
	uintptr_t ahb1 = (uintptr_t)KUNIT_ISP_AHB1_BASE;
	uintptr_t tdm = (uintptr_t)KUNIT_ISP_TDM_BASE;

	if (p >= top && p < top + KUNIT_ISP_MMIO_SPAN)
		return &ctx->top_regs[(p - top) / 4];
	if (p >= ahb0 && p < ahb0 + 0x30)
		return &ctx->ahb_regs[0][(p - ahb0) / 4];
	if (p >= ahb1 && p < ahb1 + 0x30)
		return &ctx->ahb_regs[1][(p - ahb1) / 4];
	if (p >= tdm && p < tdm + KUNIT_ISP_MMIO_SPAN)
		return &ctx->tdm_regs[(p - tdm) / 4];

	return NULL;
}

static u32 mock_isp_readl(void __iomem *addr)
{
	struct isp_kunit_ctx *ctx = g_isp_ctx;
	u32 *reg;

	ctx->num_reads++;

	if (ctx->idle_poll_target &&
	    addr == ctx->isp.ch[ctx->idle_poll_target - 1].ahb + ISP_AHB_INTER_STAT1) {
		if (ctx->idle_polls_left > 0) {
			ctx->idle_polls_left--;
			return ctx->idle_busy_val;
		}
		return ctx->idle_done_val;
	}

	reg = isp_kunit_reg_ptr(ctx, addr);
	return reg ? *reg : 0;
}

static void mock_isp_writel(u32 val, void __iomem *addr)
{
	struct isp_kunit_ctx *ctx = g_isp_ctx;
	u32 *reg;

	if (ctx->num_writes < KUNIT_ISP_MAX_WRITES) {
		ctx->writes[ctx->num_writes].addr = addr;
		ctx->writes[ctx->num_writes].val = val;
	}
	ctx->num_writes++;

	reg = isp_kunit_reg_ptr(ctx, addr);
	if (reg)
		*reg = val;
}

static void isp_kunit_cleanup(void *data)
{
	g_isp_ctx = NULL;
}

static struct isp_kunit_ctx *isp_kunit_init_ctx(struct kunit *test)
{
	struct isp_kunit_ctx *ctx;
	struct device *dev;
	int i, ret;

	dev = kunit_device_register(test, "sun60i-isp-kunit");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	ctx->isp.dev = dev;
	ctx->isp.regs = KUNIT_ISP_TOP_BASE;
	ctx->isp.tdm_regs = KUNIT_ISP_TDM_BASE;
	ctx->isp.variant = &sun60i_a733_isp_var;
	ctx->isp.tdm_irq = 42;
	spin_lock_init(&ctx->isp.lock);
	mutex_init(&ctx->isp.stream_lock);
	init_waitqueue_head(&ctx->isp.tdm_wq);

	for (i = 0; i < SUN60I_ISP_MAX_CH; i++) {
		struct sun60i_isp_ch *ch = &ctx->isp.ch[i];

		ch->isp = &ctx->isp;
		ch->id = i;
		ch->ahb = i == 0 ? KUNIT_ISP_AHB0_BASE : KUNIT_ISP_AHB1_BASE;
		ch->irq = 50 + i;
		ch->active_load_idx = 0;
		ch->retire_load_idx = -1;
		ch->ready_load_idx = -1;
		ch->save_dma = 0x41000000ULL + i * 0x100000ULL;
		ch->save_load_dma = 0x42000000ULL + i * 0x100000ULL;
		ch->tdm_dma[0] = 0x43000000ULL + i * 0x100000ULL;
		ch->tdm_dma[1] = 0x43040000ULL + i * 0x100000ULL;
		INIT_LIST_HEAD(&ch->params.buf_list);
		INIT_LIST_HEAD(&ch->stats.buf_list);
		init_waitqueue_head(&ch->stats_wq);
		mutex_init(&ch->params.lock);
		mutex_init(&ch->stats.lock);
		ch->subdev.entity.num_pads = SUN60I_ISP_NUM_PADS;
		ch->subdev.entity.pads = ch->pads;
	}

	g_isp_ctx = ctx;
	ret = kunit_add_action_or_reset(test, isp_kunit_cleanup, ctx);
	KUNIT_ASSERT_EQ(test, ret, 0);

	kunit_activate_static_stub(test, sun60i_isp_readl, mock_isp_readl);
	kunit_activate_static_stub(test, sun60i_isp_writel, mock_isp_writel);

	return ctx;
}

static void test_uapi_abi_layout(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, sizeof(struct sun60i_isp_stat_buffer),
			(size_t)ISP_SAVE_DRAM_SIZE);
	KUNIT_EXPECT_EQ(test, offsetof(struct sun60i_isp_stat_buffer, ae),
			(size_t)ISP_SAVE_STAT_AE_OFS);
	KUNIT_EXPECT_EQ(test, offsetof(struct sun60i_isp_stat_buffer, awb),
			(size_t)ISP_SAVE_STAT_AWB_OFS);
	KUNIT_EXPECT_EQ(test, offsetof(struct sun60i_isp_stat_buffer, hist0),
			(size_t)ISP_SAVE_STAT_HIST0_OFS);

	KUNIT_EXPECT_EQ(test, sizeof(struct sun60i_isp_blc_config), (size_t)8);
	KUNIT_EXPECT_EQ(test, sizeof(struct sun60i_isp_wb_config), (size_t)8);
	KUNIT_EXPECT_EQ(test, sizeof(struct sun60i_isp_ccm_config), (size_t)24);
	KUNIT_EXPECT_EQ(test, sizeof(struct sun60i_isp_gamma_config),
			(size_t)(3 * SUN60I_ISP_GAMMA_LUT_SIZE * 2));
	KUNIT_EXPECT_EQ(test, offsetof(struct sun60i_isp_params_cfg, blc),
			(size_t)16);
}

static void test_params_validate_rejects_bad_version_and_masks(struct kunit *test)
{
	struct sun60i_isp_params_cfg *cfg;

	cfg = kunit_kzalloc(test, sizeof(*cfg), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cfg);

	/* Version must be exactly SUN60I_ISP_PARAM_API_V1 (1) */
	cfg->version = 0;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);

	cfg->version = 2;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);

	/* Valid v1 no-op buffer */
	cfg->version = SUN60I_ISP_PARAM_API_V1;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), 0);

	/* Unknown bits in module_en_update / module_ens */
	cfg->module_en_update = BIT(31);
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->module_en_update = 0;

	cfg->module_ens = BIT(30);
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->module_ens = 0;

	/* Stats bits are valid for enable masks, invalid in module_cfg_update */
	cfg->module_en_update = SUN60I_ISP_MOD_STAT_AE | SUN60I_ISP_MOD_STAT_AWB |
				SUN60I_ISP_MOD_STAT_HIST0;
	cfg->module_ens = SUN60I_ISP_MOD_STAT_AE;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), 0);

	cfg->module_cfg_update = SUN60I_ISP_MOD_STAT_AE;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
}

static void test_params_validate_field_bounds(struct kunit *test)
{
	struct sun60i_isp_params_cfg *cfg;

	cfg = kunit_kzalloc(test, sizeof(*cfg), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cfg);
	cfg->version = SUN60I_ISP_PARAM_API_V1;

	/* Out-of-range values in unselected blocks must not fail validation */
	cfg->blc.r = 9999;
	cfg->wb.b = 9999;
	cfg->ccm.coeff[0] = -9999;
	cfg->gamma.lut_r[0] = 2000;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), 0);

	/* Reset all and verify BLC signed 13-bit bounds [-4096, 4095] */
	memset(&cfg->blc, 0, sizeof(cfg->blc));
	memset(&cfg->wb, 0, sizeof(cfg->wb));
	memset(&cfg->ccm, 0, sizeof(cfg->ccm));
	memset(&cfg->gamma, 0, sizeof(cfg->gamma));

	cfg->module_cfg_update = SUN60I_ISP_MOD_BLC;
	cfg->blc.r = -4096;
	cfg->blc.gr = 4095;
	cfg->blc.gb = -4096;
	cfg->blc.b = 4095;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), 0);

	cfg->blc.r = -4097;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->blc.r = 4096;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->blc.r = 0;

	cfg->blc.b = 4096;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->blc.b = 0;

	/* WB unsigned 12-bit bounds [0, 4095] */
	cfg->module_cfg_update = SUN60I_ISP_MOD_WB;
	cfg->wb.r = 4095;
	cfg->wb.b = 4095;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), 0);
	cfg->wb.gr = 4096;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->wb.gr = 0;

	/* CCM coeff 12-bit signed [-2048, 2047], offset 13-bit signed [-4096, 4095] */
	cfg->module_cfg_update = SUN60I_ISP_MOD_CCM;
	cfg->ccm.coeff[0] = -2048;
	cfg->ccm.coeff[8] = 2047;
	cfg->ccm.offset[0] = -4096;
	cfg->ccm.offset[2] = 4095;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), 0);

	cfg->ccm.coeff[8] = 2048;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->ccm.coeff[8] = -2049;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->ccm.coeff[8] = 0;

	cfg->ccm.offset[2] = -4097;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->ccm.offset[2] = 4096;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
	cfg->ccm.offset[2] = 0;

	/* Gamma 10-bit unsigned [0, 1023] across all three LUTs */
	cfg->module_cfg_update = SUN60I_ISP_MOD_GAMMA;
	cfg->gamma.lut_r[1023] = 1023;
	cfg->gamma.lut_g[512] = 1023;
	cfg->gamma.lut_b[0] = 1023;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), 0);

	cfg->gamma.lut_b[1023] = 1024;
	KUNIT_EXPECT_EQ(test, sun60i_isp_params_validate(cfg), -EINVAL);
}

static void test_params_compute_and_apply_packing(struct kunit *test)
{
	struct sun60i_isp_params_cfg *cfg;
	struct sun60i_isp_params_hw *hw;
	u32 *img;
	bool gamma_changed;

	cfg = kunit_kzalloc(test, sizeof(*cfg), GFP_KERNEL);
	hw = kunit_kzalloc(test, sizeof(*hw), GFP_KERNEL);
	img = kunit_kzalloc(test, ISP_LOAD_DRAM_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cfg);
	KUNIT_ASSERT_NOT_NULL(test, hw);
	KUNIT_ASSERT_NOT_NULL(test, img);

	/* Seed reserved upper bits and unrelated enable bits that must survive */
	img[ISP_LOAD_MODULE_BYPASS1 / 4] = BIT(10) | ISP_MOD1_D3D_EN | ISP_MOD1_WB_EN;
	img[ISP_LOAD_BLC_OFFSET0 / 4] = 0xa000c000U;
	img[ISP_LOAD_BLC_OFFSET1 / 4] = 0x80004000U;
	img[ISP_LOAD_WB_GAIN0 / 4] = 0x50007000U;
	img[ISP_LOAD_CCM_M4 / 4] = 0xc0003000U;
	img[ISP_LOAD_CCM_OFF / 4] = 0x40008000U;

	cfg->version = SUN60I_ISP_PARAM_API_V1;
	cfg->module_en_update = SUN60I_ISP_MOD_BLC | SUN60I_ISP_MOD_WB;
	cfg->module_ens = SUN60I_ISP_MOD_BLC; /* enable BLC, disable WB */
	cfg->module_cfg_update = SUN60I_ISP_MOD_BLC | SUN60I_ISP_MOD_WB |
				 SUN60I_ISP_MOD_CCM;

	cfg->blc.r = -1;
	cfg->blc.gr = 100;
	cfg->blc.gb = -4096;
	cfg->blc.b = 4095;

	cfg->wb.r = 512;
	cfg->wb.gr = 256;
	cfg->wb.gb = 300;
	cfg->wb.b = 400;

	cfg->ccm.coeff[0] = 256;
	cfg->ccm.coeff[1] = -2048;
	cfg->ccm.coeff[8] = 256;
	cfg->ccm.offset[0] = -1;
	cfg->ccm.offset[1] = -4096;
	cfg->ccm.offset[2] = 4095;

	KUNIT_ASSERT_EQ(test, sun60i_isp_params_validate(cfg), 0);
	sun60i_isp_params_compute(cfg, hw);
	gamma_changed = sun60i_isp_params_apply(img, hw);
	KUNIT_EXPECT_FALSE(test, gamma_changed);

	/* BLC enabled, WB disabled, unrelated BIT(10) and D3D_EN preserved */
	KUNIT_EXPECT_EQ(test, img[ISP_LOAD_MODULE_BYPASS1 / 4],
			BIT(10) | ISP_MOD1_D3D_EN | ISP_MOD1_BLC_EN);

	/* Signed 13-bit BLC packing + reserved bit preservation (0xe000e000) */
	KUNIT_EXPECT_EQ(test, img[ISP_LOAD_BLC_OFFSET0 / 4],
			0xa000c000U | ((100U << 16) | 0x1fffU));
	KUNIT_EXPECT_EQ(test, img[ISP_LOAD_BLC_OFFSET1 / 4],
			0x80004000U | ((4095U << 16) | 0x1000U));

	/* 12-bit WB packing + reserved bit preservation (0xf000f000) */
	KUNIT_EXPECT_EQ(test, img[ISP_LOAD_WB_GAIN0 / 4],
			0x50007000U | ((256U << 16) | 512U));

	/* CCM mixed 12-bit coeff + 13-bit offset and reserved bits */
	KUNIT_EXPECT_EQ(test, img[ISP_LOAD_CCM_M0 / 4],
			(0x0800U << 16) | 256U);
	KUNIT_EXPECT_EQ(test, img[ISP_LOAD_CCM_M4 / 4],
			0xc0003000U | ((0x1fffU << 16) | 256U));
	KUNIT_EXPECT_EQ(test, img[ISP_LOAD_CCM_OFF / 4],
			0x40008000U | ((4095U << 16) | 0x1000U));

	/* Now include Gamma LUT and confirm true return + 10-bit R/G/B pack */
	cfg->module_cfg_update = SUN60I_ISP_MOD_GAMMA;
	cfg->gamma.lut_r[7] = 11;
	cfg->gamma.lut_g[7] = 22;
	cfg->gamma.lut_b[7] = 33;
	KUNIT_ASSERT_EQ(test, sun60i_isp_params_validate(cfg), 0);
	sun60i_isp_params_compute(cfg, hw);
	gamma_changed = sun60i_isp_params_apply(img, hw);
	KUNIT_EXPECT_TRUE(test, gamma_changed);
	KUNIT_EXPECT_EQ(test, img[ISP_LOAD_GAMMA_OFFSET / 4 + 7],
			11U | (22U << 10) | (33U << 20));
}

static void test_stat_windows_fitting_and_shifts(struct kunit *test)
{
	struct isp_kunit_ctx *ctx = isp_kunit_init_ctx(test);
	u32 *load;
	u32 awb_size, awb_start, ae_size, ae_pix;

	load = kunit_kzalloc(test, ISP_LOAD_DRAM_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, load);

	/* Seed wrong defaults to prove init_stat_windows clears/rewrites them */
	load[ISP_LOAD_STAT_SRC / 4] = ISP_STAT_SRC_AWB_SEL;
	load[ISP_LOAD_AE_CFG / 4] = FIELD_PREP(ISP_AE_SHIFT0, 4);
	load[ISP_LOAD_AWB_CFG / 4] = FIELD_PREP(ISP_STAT_SHIFT, 4);
	load[ISP_LOAD_HIST0_CFG / 4] = FIELD_PREP(ISP_STAT_SHIFT, 1);

	/* 1920x1080: AE 80x60, AWB 60x45 */
	sun60i_isp_init_stat_windows(&ctx->isp.ch[0], load, 1920, 1080);

	ae_size = load[ISP_LOAD_AE_WIN_SIZE / 4];
	ae_pix = load[ISP_LOAD_AE_WIN_PIXELS / 4];
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_WIDTH, ae_size), 80U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_HEIGHT, ae_size), 60U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_AE_WIN_PIXELS, ae_pix), 4800U);

	awb_size = load[ISP_LOAD_AWB_WIN_SIZE / 4];
	awb_start = load[ISP_LOAD_AWB_WIN_START / 4];
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_WIDTH, awb_size), 60U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_HEIGHT, awb_size), 45U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_HSTART, awb_start), 0U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_VSTART, awb_start), 0U);
	KUNIT_EXPECT_LE(test,
			FIELD_GET(ISP_STAT_WIN_WIDTH, awb_size) * ISP_AWB_WIN_COLS,
			1920U);

	/* Shifts for 12-bit ST_LSC pipeline */
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_SRC_AWB_SEL,
					load[ISP_LOAD_STAT_SRC / 4]),
			(u32)ISP_STAT_AWB_SEL_LSC);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_AE_SHIFT0,
					load[ISP_LOAD_AE_CFG / 4]),
			0U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_SHIFT,
					load[ISP_LOAD_AWB_CFG / 4]),
			0U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_SHIFT,
					load[ISP_LOAD_HIST0_CFG / 4]),
			4U);

	/* 5664x4248 max size: AWB clamps to 132x176 and centers the grid */
	sun60i_isp_init_stat_windows(&ctx->isp.ch[0], load, 5664, 4248);
	awb_size = load[ISP_LOAD_AWB_WIN_SIZE / 4];
	awb_start = load[ISP_LOAD_AWB_WIN_START / 4];
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_WIDTH, awb_size),
			(u32)ISP_AWB_WIN_MAX_WIDTH);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_HEIGHT, awb_size),
			(u32)ISP_AWB_WIN_MAX_HEIGHT);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_HSTART, awb_start),
			(5664U - ISP_AWB_WIN_MAX_WIDTH * ISP_AWB_WIN_COLS) / 2);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_VSTART, awb_start),
			(4248U - ISP_AWB_WIN_MAX_HEIGHT * ISP_AWB_WIN_ROWS) / 2);

	/* 320x192 min size: window counts stay within bounds */
	sun60i_isp_init_stat_windows(&ctx->isp.ch[0], load, 320, 192);
	ae_size = load[ISP_LOAD_AE_WIN_SIZE / 4];
	awb_size = load[ISP_LOAD_AWB_WIN_SIZE / 4];
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_WIDTH, ae_size), 13U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_HEIGHT, ae_size), 10U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_WIDTH, awb_size), 10U);
	KUNIT_EXPECT_EQ(test, FIELD_GET(ISP_STAT_WIN_HEIGHT, awb_size), 8U);
}

static void test_init_load_image_a733_vs_a523(struct kunit *test)
{
	struct isp_kunit_ctx *ctx = isp_kunit_init_ctx(test);
	struct sun60i_isp_ch *ch = &ctx->isp.ch[0];
	u32 *seed;
	int i;

	ch->load_img = kunit_kzalloc(test, ISP_LOAD_DRAM_SIZE, GFP_KERNEL);
	ch->save_load_buf = kunit_kzalloc(test, ISP_SAVE_LOAD_DRAM_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ch->load_img);
	KUNIT_ASSERT_NOT_NULL(test, ch->save_load_buf);

	/* Part 1: A733 variant (no override words, save_load via AHB reg) */
	ctx->isp.variant = &sun60i_a733_isp_var;
	ch->format.code = MEDIA_BUS_FMT_SRGGB10_1X10;
	sun60i_isp_init_load_image(ch, 1920, 1080);

	KUNIT_EXPECT_EQ(test, ch->load_img[0], isp602_default_reg[0]);
	KUNIT_EXPECT_EQ(test, ch->load_img[8], isp602_default_reg[8]);
	KUNIT_EXPECT_EQ(test, ch->load_img[ISP_LOAD_INPUT_SIZE / 4],
			(1080U << 16) | 1920U);
	KUNIT_EXPECT_EQ(test, ch->load_img[ISP_LOAD_VALID_SIZE / 4],
			(1080U << 16) | 1920U);
	KUNIT_EXPECT_EQ(test, ch->load_img[ISP_LOAD_CH0_EXPAND_CFG0 / 4],
			0x000c00a0U);
	KUNIT_EXPECT_EQ(test, ch->load_img[ISP_LOAD_GLOBAL_CFG0 / 4] & 0x7U,
			(u32)ISP_RGGB);

	seed = (u32 *)ch->save_load_buf + ISP_SAVE_LOAD_RANDOM_SEED / 4;
	KUNIT_EXPECT_EQ(test, (*seed >> 28) & 0x7U, (u32)ISP_RGGB);

	KUNIT_EXPECT_FALSE(test, ch->load_img[ISP_LOAD_MODULE_BYPASS1 / 4] &
				 ISP_MOD1_D3D_EN);
	KUNIT_EXPECT_TRUE(test, (ch->load_img[ISP_LOAD_MODULE_BYPASS1 / 4] &
				 (ISP_MOD1_GAMMA_EN | ISP_MOD1_AE_EN |
				  ISP_MOD1_AWB_EN | ISP_MOD1_HIST0_EN)) ==
				(ISP_MOD1_GAMMA_EN | ISP_MOD1_AE_EN |
				 ISP_MOD1_AWB_EN | ISP_MOD1_HIST0_EN));
	KUNIT_EXPECT_NE(test, ch->load_img[ISP_LOAD_SAVE_LOAD_ADDR_A523 / 4],
			(u32)(ch->save_load_dma >> 2));

	/* Verify default gamma LUT starts at 0 and saturates cleanly at 1023 */
	KUNIT_EXPECT_EQ(test, ch->load_img[ISP_LOAD_GAMMA_OFFSET / 4], 0U);
	KUNIT_EXPECT_EQ(test, ch->load_img[ISP_LOAD_GAMMA_OFFSET / 4 + 1023],
			1023U | (1023U << 10) | (1023U << 20));

	/* Part 2: A523/T527 variant (override words + DRAM save_load addr) */
	ctx->isp.variant = &sun55i_a523_isp_var;
	ch->format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	sun60i_isp_init_load_image(ch, 1280, 720);

	for (i = 0; i < 4; i++)
		KUNIT_EXPECT_EQ(test, ch->load_img[ISP_LOAD_SOC_CFG / 4 + i],
				sun55i_a523_isp_var.override_words[i]);
	KUNIT_EXPECT_EQ(test, ch->load_img[ISP_LOAD_SAVE_LOAD_ADDR_A523 / 4],
			(u32)(ch->save_load_dma >> 2));
	KUNIT_EXPECT_EQ(test, (*seed >> 28) & 0x7U, (u32)ISP_GRBG);
}

static void test_subdev_formats_and_clamping(struct kunit *test)
{
	struct isp_kunit_ctx *ctx = isp_kunit_init_ctx(test);
	struct sun60i_isp_ch *ch = &ctx->isp.ch[0];
	struct v4l2_subdev_pad_config *pads;
	struct v4l2_subdev_state *state;
	struct v4l2_subdev_mbus_code_enum mbus_enum = {};
	struct v4l2_subdev_frame_size_enum fse = {};
	struct v4l2_subdev_format fmt = {};
	struct v4l2_mbus_framefmt *src_fmt;
	static const u32 expected_codes[] = {
		MEDIA_BUS_FMT_SBGGR10_1X10,
		MEDIA_BUS_FMT_SGBRG10_1X10,
		MEDIA_BUS_FMT_SGRBG10_1X10,
		MEDIA_BUS_FMT_SRGGB10_1X10,
	};
	int i;

	pads = kunit_kzalloc(test, sizeof(*pads) * SUN60I_ISP_NUM_PADS,
			     GFP_KERNEL);
	state = kunit_kzalloc(test, sizeof(*state), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pads);
	KUNIT_ASSERT_NOT_NULL(test, state);

	mutex_init(&state->_lock);
	state->lock = &state->_lock;
	state->sd = &ch->subdev;
	state->pads = pads;

	KUNIT_ASSERT_EQ(test, sun60i_isp_init_state(&ch->subdev, state), 0);
	src_fmt = v4l2_subdev_state_get_format(state, SUN60I_ISP_PAD_SOURCE);
	KUNIT_ASSERT_NOT_NULL(test, src_fmt);
	KUNIT_EXPECT_EQ(test, src_fmt->width, 1920U);
	KUNIT_EXPECT_EQ(test, src_fmt->height, 1080U);
	KUNIT_EXPECT_EQ(test, src_fmt->code, (u32)MEDIA_BUS_FMT_UYVY8_1X16);

	for (i = 0; i < ARRAY_SIZE(expected_codes); i++) {
		mbus_enum.pad = SUN60I_ISP_PAD_SINK;
		mbus_enum.index = i;
		KUNIT_EXPECT_EQ(test,
				sun60i_isp_enum_mbus_code(&ch->subdev, state,
							  &mbus_enum),
				0);
		KUNIT_EXPECT_EQ(test, mbus_enum.code, expected_codes[i]);
	}
	mbus_enum.index = 4;
	KUNIT_EXPECT_EQ(test, sun60i_isp_enum_mbus_code(&ch->subdev, state,
							&mbus_enum), -EINVAL);

	mbus_enum.pad = SUN60I_ISP_PAD_PARAMS;
	mbus_enum.index = 0;
	KUNIT_EXPECT_EQ(test, sun60i_isp_enum_mbus_code(&ch->subdev, state,
							&mbus_enum), 0);
	KUNIT_EXPECT_EQ(test, mbus_enum.code,
			(u32)MEDIA_BUS_FMT_METADATA_FIXED);

	/* Frame size enumeration constraints */
	fse.pad = SUN60I_ISP_PAD_STATS;
	KUNIT_EXPECT_EQ(test, sun60i_isp_enum_frame_size(&ch->subdev, state,
							 &fse), -ENOTTY);

	fse.pad = SUN60I_ISP_PAD_SINK;
	fse.code = MEDIA_BUS_FMT_UYVY8_1X16;
	KUNIT_EXPECT_EQ(test, sun60i_isp_enum_frame_size(&ch->subdev, state,
							 &fse), -EINVAL);

	fse.code = MEDIA_BUS_FMT_SRGGB10_1X10;
	KUNIT_EXPECT_EQ(test, sun60i_isp_enum_frame_size(&ch->subdev, state,
							 &fse), 0);
	KUNIT_EXPECT_EQ(test, fse.min_width, 320U);
	KUNIT_EXPECT_EQ(test, fse.max_width, 5664U);
	KUNIT_EXPECT_EQ(test, fse.min_height, 192U);
	KUNIT_EXPECT_EQ(test, fse.max_height, 4248U);

	/* Sink set_fmt clamps, aligns (width x8, height x2), propagates */
	fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.pad = SUN60I_ISP_PAD_SINK;
	fmt.format.code = 0xdeadbeef;
	fmt.format.width = 100;
	fmt.format.height = 101;
	KUNIT_EXPECT_EQ(test, sun60i_isp_set_fmt(&ch->subdev, state, &fmt), 0);
	KUNIT_EXPECT_EQ(test, fmt.format.code, expected_codes[0]);
	KUNIT_EXPECT_EQ(test, fmt.format.width, 320U);
	KUNIT_EXPECT_EQ(test, fmt.format.height, 192U);

	fmt.format.code = MEDIA_BUS_FMT_SGBRG10_1X10;
	fmt.format.width = 1921;
	fmt.format.height = 1081;
	KUNIT_EXPECT_EQ(test, sun60i_isp_set_fmt(&ch->subdev, state, &fmt), 0);
	KUNIT_EXPECT_EQ(test, fmt.format.width, 1928U);
	KUNIT_EXPECT_EQ(test, fmt.format.height, 1082U);
	KUNIT_EXPECT_EQ(test, src_fmt->width, 1928U);
	KUNIT_EXPECT_EQ(test, src_fmt->height, 1082U);

	/* ACTIVE set_fmt while streaming fails with -EBUSY, TRY still works */
	ch->streaming = true;
	KUNIT_EXPECT_EQ(test, sun60i_isp_set_fmt(&ch->subdev, state, &fmt),
			-EBUSY);
	fmt.which = V4L2_SUBDEV_FORMAT_TRY;
	fmt.format.width = 9000;
	fmt.format.height = 9000;
	KUNIT_EXPECT_EQ(test, sun60i_isp_set_fmt(&ch->subdev, state, &fmt), 0);
	KUNIT_EXPECT_EQ(test, fmt.format.width, 5664U);
	KUNIT_EXPECT_EQ(test, fmt.format.height, 4248U);
}

static void test_free_load_idx_rotation(struct kunit *test)
{
	struct isp_kunit_ctx *ctx = isp_kunit_init_ctx(test);
	struct sun60i_isp_ch *ch = &ctx->isp.ch[0];

	ch->active_load_idx = 0;
	ch->retire_load_idx = -1;
	ch->ready_load_idx = -1;
	KUNIT_EXPECT_EQ(test, sun60i_isp_free_load_idx(ch), 1);

	ch->ready_load_idx = 1;
	KUNIT_EXPECT_EQ(test, sun60i_isp_free_load_idx(ch), 2);

	ch->retire_load_idx = 2;
	KUNIT_EXPECT_EQ(test, sun60i_isp_free_load_idx(ch), -1);

	ch->active_load_idx = 1;
	ch->retire_load_idx = 0;
	ch->ready_load_idx = -1;
	KUNIT_EXPECT_EQ(test, sun60i_isp_free_load_idx(ch), 2);
}

static void test_ch_busy_and_wait_idle(struct kunit *test)
{
	struct isp_kunit_ctx *ctx = isp_kunit_init_ctx(test);
	u32 cur_ch1 = FIELD_PREP(ISP_INTER1_CUR_ID, 1);

	KUNIT_EXPECT_TRUE(test, sun60i_isp_ch_busy(ISP_INTER1_ISP_PRO0, 0));
	KUNIT_EXPECT_TRUE(test, sun60i_isp_ch_busy(ISP_INTER1_ISP_PRO1, 0));
	KUNIT_EXPECT_TRUE(test, sun60i_isp_ch_busy(ISP_INTER1_WRITE_SDRAM, 0));
	KUNIT_EXPECT_TRUE(test,
			  sun60i_isp_ch_busy(ISP_INTER1_FINISH_END_WAIT, 0));
	KUNIT_EXPECT_FALSE(test, sun60i_isp_ch_busy(ISP_INTER1_ISP_PRO0, 1));
	KUNIT_EXPECT_TRUE(test,
			  sun60i_isp_ch_busy(cur_ch1 | ISP_INTER1_WRITE_SDRAM,
					     1));
	KUNIT_EXPECT_FALSE(test, sun60i_isp_ch_busy(BIT(0), 0));

	/* Poll transitions from busy (2 polls) to idle on poll 3 */
	ctx->idle_poll_target = 1;
	ctx->idle_polls_left = 2;
	ctx->idle_busy_val = ISP_INTER1_WRITE_SDRAM;
	ctx->idle_done_val = BIT(0);
	isp_kunit_reset_log(ctx);
	sun60i_isp_wait_idle(&ctx->isp.ch[0]);
	KUNIT_EXPECT_EQ(test, ctx->num_reads, 3U);
	KUNIT_EXPECT_EQ(test, ctx->idle_polls_left, 0U);
}

static void test_tdm_global_and_rx_start_ordering(struct kunit *test)
{
	struct isp_kunit_ctx *ctx = isp_kunit_init_ctx(test);
	struct sun60i_isp_ch *ch = &ctx->isp.ch[1];
	unsigned long flags;
	int i, rx_cfg_idx = -1, rx_cap_idx = -1;
	int tx_cfg_idx = -1, tx_cap_idx = -1;
	int ring_writes = 0;
	u32 expected_words;

	ch->format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	ch->format.width = 1920;
	ch->format.height = 1080;

	spin_lock_irqsave(&ctx->isp.lock, flags);
	isp_kunit_reset_log(ctx);
	sun60i_isp_tdm_global_start(&ctx->isp);
	KUNIT_EXPECT_TRUE(test, ctx->isp.tdm_active);

	/* Staged TDM_GLOBAL_CFG0_REG enable and TX_EN before TX_CAP_EN */
	KUNIT_ASSERT_GE(test, ctx->num_writes, 10U);
	KUNIT_EXPECT_EQ(test, ctx->writes[0].val, (u32)TDM_TOP_EN);
	KUNIT_EXPECT_EQ(test, ctx->writes[1].val,
			(u32)(TDM_TOP_EN | TDM_EN));
	KUNIT_EXPECT_TRUE(test, ctx->writes[2].val & TDM_RX_WORK_MODE_OFFLINE);

	for (i = 0; i < ctx->num_writes; i++) {
		if (ctx->writes[i].addr ==
		    ctx->isp.tdm_regs + TDM_TX_CFG0_REG) {
			if (tx_cfg_idx < 0) {
				tx_cfg_idx = i;
				KUNIT_EXPECT_EQ(test, ctx->writes[i].val,
						(u32)TDM_TX_EN);
			} else if (tx_cap_idx < 0) {
				tx_cap_idx = i;
				KUNIT_EXPECT_EQ(test, ctx->writes[i].val,
						(u32)(TDM_TX_EN | TDM_TX_CAP_EN));
			}
		}
	}
	KUNIT_EXPECT_GT(test, tx_cap_idx, tx_cfg_idx);
	KUNIT_EXPECT_GE(test, tx_cfg_idx, 0);

	/* TDM RX[1] programming: 16-entry ring must lie strictly between RX_EN and CAP_EN */
	isp_kunit_reset_log(ctx);
	sun60i_isp_tdm_rx_start(ch);
	KUNIT_EXPECT_TRUE(test, ch->tdm_rx_active);

	for (i = 0; i < ctx->num_writes; i++) {
		void __iomem *addr = ctx->writes[i].addr;
		u32 val = ctx->writes[i].val;

		if (addr == ctx->isp.tdm_regs + TDM_RX_CFG0_REG(1)) {
			if (!(val & TDM_RX_CAP_EN)) {
				KUNIT_EXPECT_TRUE(test, val & TDM_RX_EN);
				rx_cfg_idx = i;
			} else {
				rx_cap_idx = i;
			}
		} else if (addr == ctx->isp.tdm_regs + TDM_RX_CFG2_REG(1)) {
			if (ring_writes == 0)
				KUNIT_EXPECT_EQ(test, val,
						(u32)(ch->tdm_dma[0] >> 2));
			else if (ring_writes == 1)
				KUNIT_EXPECT_EQ(test, val,
						(u32)(ch->tdm_dma[1] >> 2));
			else
				KUNIT_EXPECT_EQ(test, val, 0U);
			ring_writes++;
		}
	}

	KUNIT_EXPECT_GE(test, rx_cfg_idx, 0);
	KUNIT_EXPECT_EQ(test, ring_writes, TDM_RX_ADDR_RING_LEN);
	KUNIT_EXPECT_GT(test, rx_cap_idx, rx_cfg_idx + TDM_RX_ADDR_RING_LEN);

	expected_words = ALIGN(DIV_ROUND_UP(1920 * 10, 32), 8);
	KUNIT_EXPECT_EQ(test,
			FIELD_GET(TDM_RX_PKG_LINE_WORDS_MASK,
				  mock_isp_readl(ctx->isp.tdm_regs +
						 TDM_RX_FIFO_DEPTH_REG(1))),
			expected_words);

	sun60i_isp_tdm_global_stop(&ctx->isp);
	KUNIT_EXPECT_FALSE(test, ctx->isp.tdm_active);
	KUNIT_EXPECT_EQ(test,
			mock_isp_readl(ctx->isp.tdm_regs + TDM_INT_BYPASS0_REG),
			0U);
	KUNIT_EXPECT_EQ(test,
			mock_isp_readl(ctx->isp.tdm_regs + TDM_GLOBAL_CFG0_REG),
			0U);
	spin_unlock_irqrestore(&ctx->isp.lock, flags);
}

static void test_isp_and_tdm_irq_handlers(struct kunit *test)
{
	struct isp_kunit_ctx *ctx = isp_kunit_init_ctx(test);
	struct sun60i_isp_ch *ch = &ctx->isp.ch[0];

	/* 1. Idle channel must return IRQ_NONE without touching AHB registers */
	isp_kunit_reset_log(ctx);
	ch->streaming = false;
	KUNIT_EXPECT_EQ(test, sun60i_isp_irq_handler(ch->irq, ch), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, ctx->num_reads, 0U);

	/* 2. Error + PARA_SAVE without PARA_LOAD leaves frame_error=true */
	ch->streaming = true;
	ch->frame_sequence = 4;
	ch->retire_load_idx = 2;
	mock_isp_writel(ISP_IRQ_PARA_SAVE | ISP_IRQ_FRAME_LOST |
			ISP_IRQ_DDR_RW_ERROR, ch->ahb + ISP_AHB_INT_STATUS);
	KUNIT_EXPECT_EQ(test, sun60i_isp_irq_handler(ch->irq, ch), IRQ_HANDLED);
	KUNIT_EXPECT_TRUE(test, ch->frame_error);
	KUNIT_EXPECT_EQ(test, ch->stats_saves, 1ULL);
	KUNIT_EXPECT_EQ(test, ch->errors[2], 1UL); /* frame_lost */
	KUNIT_EXPECT_EQ(test, ch->errors[8], 1UL); /* ddr_rw_error */

	/* 3. PARA_LOAD advances sequence, clears retire_load_idx and frame_error */
	mock_isp_writel(ISP_AHB_CAP_EN, ch->ahb + ISP_AHB_CFG0);
	mock_isp_writel(ISP_IRQ_PARA_LOAD, ch->ahb + ISP_AHB_INT_STATUS);
	KUNIT_EXPECT_EQ(test, sun60i_isp_irq_handler(ch->irq, ch), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, ch->frame_sequence, 5U);
	KUNIT_EXPECT_FALSE(test, ch->frame_error);
	KUNIT_EXPECT_EQ(test, ch->retire_load_idx, -1);
	KUNIT_EXPECT_EQ(test, mock_isp_readl(ch->ahb + ISP_AHB_CFG0),
			(u32)(ISP_AHB_CAP_EN | ISP_AHB_PARA_READY));
	KUNIT_EXPECT_EQ(test, mock_isp_readl(ch->ahb + ISP_AHB_SAVE_ADDR),
			(u32)(ch->save_dma >> 2));

	/* 4. TDM IRQ: inactive returns IRQ_NONE; active updates frame & error counters */
	isp_kunit_reset_log(ctx);
	ctx->isp.tdm_active = false;
	KUNIT_EXPECT_EQ(test,
			sun60i_isp_tdm_irq_handler(ctx->isp.tdm_irq, &ctx->isp),
			IRQ_NONE);
	KUNIT_EXPECT_EQ(test, ctx->num_reads, 0U);

	ctx->isp.tdm_active = true;
	mock_isp_writel(TDM_IRQ_RX0_FRM_DONE | TDM_IRQ_RX1_FRM_DONE |
			TDM_IRQ_TX_FRM_DONE | TDM_IRQ_LBC_ERR,
			ctx->isp.tdm_regs + TDM_INT_STATUS0_REG);
	mock_isp_writel(0x55U, ctx->isp.tdm_regs + TDM_INTERNAL_STATUS0_REG);
	KUNIT_EXPECT_EQ(test,
			sun60i_isp_tdm_irq_handler(ctx->isp.tdm_irq, &ctx->isp),
			IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, ctx->isp.ch[0].tdm_rx_frames, 1UL);
	KUNIT_EXPECT_EQ(test, ctx->isp.ch[1].tdm_rx_frames, 1UL);
	KUNIT_EXPECT_EQ(test, ctx->isp.tdm_tx_frames, 1ULL);
	KUNIT_EXPECT_EQ(test, ctx->isp.tdm_errors[6], 1UL); /* lbc_err */
}

static void test_read_version_latch(struct kunit *test)
{
	struct isp_kunit_ctx *ctx = isp_kunit_init_ctx(test);

	/* 1. Version 0 (CSIC clock gate off): not latched */
	mock_isp_writel(0, ctx->isp.regs + ISP_VER_CFG_REG);
	sun60i_isp_read_version(&ctx->isp);
	KUNIT_EXPECT_EQ(test, ctx->isp.isp_ver, 0U);
	KUNIT_EXPECT_EQ(test, mock_isp_readl(ctx->isp.regs + ISP_TOP_CFG0_REG),
			0U);

	/* 2. Non-zero version read enables VER_RD_EN, latches, clears TOP_CFG0 */
	isp_kunit_reset_log(ctx);
	mock_isp_writel(0x00602001U, ctx->isp.regs + ISP_VER_CFG_REG);
	isp_kunit_reset_log(ctx);
	sun60i_isp_read_version(&ctx->isp);
	KUNIT_EXPECT_EQ(test, ctx->isp.isp_ver, 0x00602001U);
	KUNIT_EXPECT_GE(test, ctx->num_writes, 2U);
	KUNIT_EXPECT_EQ(test, ctx->writes[0].val, (u32)ISP_TOP_VER_RD_EN);
	KUNIT_EXPECT_EQ(test, ctx->writes[1].val, 0U);

	/* 3. Once latched, subsequent calls skip MMIO reads/writes */
	isp_kunit_reset_log(ctx);
	sun60i_isp_read_version(&ctx->isp);
	KUNIT_EXPECT_EQ(test, ctx->num_reads, 0U);
	KUNIT_EXPECT_EQ(test, ctx->num_writes, 0U);
}

static struct kunit_case sun60i_isp_test_cases[] = {
	KUNIT_CASE(test_uapi_abi_layout),
	KUNIT_CASE(test_params_validate_rejects_bad_version_and_masks),
	KUNIT_CASE(test_params_validate_field_bounds),
	KUNIT_CASE(test_params_compute_and_apply_packing),
	KUNIT_CASE(test_stat_windows_fitting_and_shifts),
	KUNIT_CASE(test_init_load_image_a733_vs_a523),
	KUNIT_CASE(test_subdev_formats_and_clamping),
	KUNIT_CASE(test_free_load_idx_rotation),
	KUNIT_CASE(test_ch_busy_and_wait_idle),
	KUNIT_CASE(test_tdm_global_and_rx_start_ordering),
	KUNIT_CASE(test_isp_and_tdm_irq_handlers),
	KUNIT_CASE(test_read_version_latch),
	{}
};

static struct kunit_suite sun60i_isp_test_suite = {
	.name = "sun60i-isp",
	.test_cases = sun60i_isp_test_cases,
};

kunit_test_suite(sun60i_isp_test_suite);

MODULE_AUTHOR("Tim Michals <tcmichals@gmail.com>");
MODULE_DESCRIPTION("KUnit tests for Allwinner sun60i-isp driver");
MODULE_LICENSE("GPL");
