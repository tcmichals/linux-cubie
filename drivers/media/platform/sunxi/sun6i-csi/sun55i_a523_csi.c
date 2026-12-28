// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner A523 CSI capture backend
 *
 * Base A523 CSIC backend: Nick Sl (github.com/nickslkr/orangepi-4a-imx219)
 * A733 dual-BK/VIPP, ISP 602 bridge and DMA recovery extensions: Tim Michals
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/reset.h>
#include <linux/spinlock.h>

#include <media/videobuf2-dma-contig.h>

#include "sun6i_csi.h"

#include "sun6i_csi_bridge.h"
#define SUN55I_A523_CSI_CCU_MODE			0x000
#define SUN55I_A523_CSI_CCU_MCSI_CLK_MODE		BIT(0)
#define SUN55I_A523_CSI_CCU_MCSI_POST_CLK_MODE	BIT(1)
#define SUN55I_A523_CSI_CCU_CLK_GATING_DISABLE	BIT(31)

#define SUN55I_A523_CSI_CCU_PARSER_CLK_EN		0x004
#define SUN55I_A523_CSI_CCU_MCSI_PARSER0_CLK_EN	BIT(0)
#define SUN55I_A523_CSI_CCU_MCSI_PARSER1_CLK_EN	BIT(1)
#define SUN55I_A523_CSI_CCU_MCSI_COMBO0_CLK_EN	BIT(8)
#define SUN55I_A523_CSI_CCU_MCSI_COMBO1_CLK_EN	BIT(9)
#define SUN55I_A523_CSI_CCU_MCSI_MIPI0_CLK_EN	BIT(16)
#define SUN55I_A523_CSI_CCU_MCSI_MIPI1_CLK_EN	BIT(17)

#define SUN55I_A523_CSI_CCU_ISP_CLK_EN		0x008
#define SUN55I_A523_CSI_CCU_MISP0_CLK_EN	BIT(0)
#define SUN55I_A523_CSI_CCU_MISP0_BRIDGE_CLK_EN	BIT(4)
#define SUN55I_A523_CSI_CCU_MISP0_F2S0_BRIDGE_CH_CLK_EN(n)	BIT(12 + (n))
#define SUN55I_A523_CSI_CCU_MISP0_S2F0_BRIDGE_CH_CLK_EN(n)	BIT(16 + (n))
#define SUN55I_A523_CSI_CCU_MISP_BRIDGE_GATING_DISABLE	BIT(20)

#define SUN55I_A523_CSI_CCU_POST0_CLK_EN	0x00c
#define SUN55I_A523_CSI_CCU_POST1_CLK_EN	0x010
#define SUN55I_A523_CSI_CCU_MCSI_BK0_CLK_EN	BIT(0)
#define SUN55I_A523_CSI_CCU_MCSI_BK1_CLK_EN	BIT(1)
#define SUN55I_A523_CSI_CCU_MCSI_VIPP0_CLK_EN	BIT(8)
#define SUN55I_A523_CSI_CCU_MCSI_VIPP1_CLK_EN	BIT(9)
#define SUN55I_A523_CSI_CCU_MCSI_POST_CLK_EN	BIT(16)

#define SUN55I_A523_CSI_DMA_CH0_EN		0x200
#define SUN55I_A523_CSI_DMA_EN			BIT(0)

#define SUN55I_A523_CSI_DMA_CH0_INT_EN		0x250
#define SUN55I_A523_CSI_DMA_CH0_INT_STA		0x254

/* CSIC_DMA_CH0_INT_EN/STA bits (A733 user manual 16.1.14.36/37) */
#define SUN55I_A523_CSI_DMA_INT_CAPTURE_DONE	BIT(0)
#define SUN55I_A523_CSI_DMA_INT_FRAME_DONE      BIT(1)
#define SUN55I_A523_CSI_DMA_INT_FIFO_OF		BIT(2)
#define SUN55I_A523_CSI_DMA_INT_LI_OF		BIT(6)
#define SUN55I_A523_CSI_DMA_INT_VSYNC_TRIG	BIT(7)
#define SUN55I_A523_CSI_DMA_INT_FRM_LOST	BIT(15)
#define SUN55I_A523_CSI_DMA_INT_LBC_HBLKMIN	BIT(16)
#define SUN55I_A523_CSI_DMA_INT_ADDR_UNDERFLOW	BIT(17)
#define SUN55I_A523_CSI_DMA_INT_ADDR_OVERFLOW	BIT(18)
#define SUN55I_A523_CSI_DMA_INT_PIXEL_MISS	BIT(19)
#define SUN55I_A523_CSI_DMA_INT_PIXEL_REDUNDANT	BIT(20)
#define SUN55I_A523_CSI_DMA_INT_LINE_MISS	BIT(21)
#define SUN55I_A523_CSI_DMA_INT_LINE_REDUNDANT	BIT(22)
#define SUN55I_A523_CSI_DMA_INT_LACK_HBLANK	BIT(23)
#define SUN55I_A523_CSI_DMA_INT_ALL		0xffffffff

/* Errors that need a DMA restart, as the vendor __sunxi_bk_reset() */
#define SUN55I_A523_CSI_DMA_INT_RESET \
	(SUN55I_A523_CSI_DMA_INT_FIFO_OF | SUN55I_A523_CSI_DMA_INT_LI_OF)

/*
 * Errors that damage the image of the frame being written. FRM_LOST and the
 * address underflow and overflow concern the buffer address of a frame
 * that is not written, or of the next one: the vendor driver only
 * clears them (vin_core.c vin_isr(), addr_no_ready, addr_overflow).
 */
#define SUN55I_A523_CSI_DMA_INT_BAD_FRAME \
	(SUN55I_A523_CSI_DMA_INT_FIFO_OF | SUN55I_A523_CSI_DMA_INT_LI_OF | \
	 SUN55I_A523_CSI_DMA_INT_PIXEL_MISS | \
	 SUN55I_A523_CSI_DMA_INT_PIXEL_REDUNDANT | \
	 SUN55I_A523_CSI_DMA_INT_LINE_MISS | \
	 SUN55I_A523_CSI_DMA_INT_LINE_REDUNDANT)

#define SUN55I_A523_CSI_DMA_INT_VIDEO \
	(SUN55I_A523_CSI_DMA_INT_CAPTURE_DONE | \
	 SUN55I_A523_CSI_DMA_INT_FRAME_DONE | \
	 SUN55I_A523_CSI_DMA_INT_VSYNC_TRIG | \
	 SUN55I_A523_CSI_DMA_INT_ERRORS)

#define SUN55I_A523_CSI_DMA_CH0_FRM_LOST_CNT	0x208
#define SUN55I_A523_CSI_DMA_FRM_LOST_CNT_EN	BIT(31)
#define SUN55I_A523_CSI_DMA_FRM_LOST_CNT	GENMASK(7, 0)

static const struct {
	u32 mask;
	const char *name;
} sun55i_a523_csi_dma_errors[] = {
	{ SUN55I_A523_CSI_DMA_INT_FIFO_OF, "fifo_overflow" },
	{ SUN55I_A523_CSI_DMA_INT_LI_OF, "line_info_overflow" },
	{ SUN55I_A523_CSI_DMA_INT_FRM_LOST, "frame_lost" },
	{ SUN55I_A523_CSI_DMA_INT_ADDR_UNDERFLOW, "addr_underflow" },
	{ SUN55I_A523_CSI_DMA_INT_ADDR_OVERFLOW, "addr_overflow" },
	{ SUN55I_A523_CSI_DMA_INT_PIXEL_MISS, "pixel_miss" },
	{ SUN55I_A523_CSI_DMA_INT_PIXEL_REDUNDANT, "pixel_redundant" },
	{ SUN55I_A523_CSI_DMA_INT_LINE_MISS, "line_miss" },
	{ SUN55I_A523_CSI_DMA_INT_LINE_REDUNDANT, "line_redundant" },
	{ SUN55I_A523_CSI_DMA_INT_LACK_HBLANK, "lack_hblank" },
};

#define SUN55I_A523_CSI_DMA_NUM_ERRORS	ARRAY_SIZE(sun55i_a523_csi_dma_errors)

#define SUN55I_A523_CSI_DMA_INT_ERRORS \
	(SUN55I_A523_CSI_DMA_INT_FIFO_OF | SUN55I_A523_CSI_DMA_INT_LI_OF | \
	 SUN55I_A523_CSI_DMA_INT_FRM_LOST | \
	 SUN55I_A523_CSI_DMA_INT_ADDR_UNDERFLOW | \
	 SUN55I_A523_CSI_DMA_INT_ADDR_OVERFLOW | \
	 SUN55I_A523_CSI_DMA_INT_PIXEL_MISS | \
	 SUN55I_A523_CSI_DMA_INT_PIXEL_REDUNDANT | \
	 SUN55I_A523_CSI_DMA_INT_LINE_MISS | \
	 SUN55I_A523_CSI_DMA_INT_LINE_REDUNDANT | \
	 SUN55I_A523_CSI_DMA_INT_LACK_HBLANK)

struct sun55i_a523_csi {
	void __iomem		*ccu_base;
	void __iomem		*top_base;
	void __iomem		*parser_base;
	void __iomem		*dma_base;
	void __iomem		*vipp_base;

	unsigned int		parser_id;
	unsigned int		dma_id;
	unsigned int		vipp_ch;
	unsigned int		dma_ch_off;
	bool			use_isp;

	struct clk		*clock_bus;
	struct clk		*clock_top;
	struct clk		*clock_mbus;
	struct reset_control	*reset;

	/* DMA error counters, index of sun55i_a523_csi_dma_errors[] */
	unsigned long		errors[SUN55I_A523_CSI_DMA_NUM_ERRORS];
	/* Frames dropped by the DMA (FRM_LOST_CNT, added up at stop) */
	unsigned long		frames_lost;
	unsigned long		dma_resets;
	struct dentry		*debugfs_dir;
};

static irqreturn_t
sun55i_a523_csi_interrupt(int irq, void *private)
{
	struct sun6i_csi_device *csi_dev = private;
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	u32 ch_off = a523->dma_ch_off;
	u32 status;

	unsigned int i;

	status = readl(a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_INT_STA);
	if (!status)
		return IRQ_NONE;

	writel(status, a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_INT_STA);
	readl(a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_INT_STA);

	/*
	 * Count the exceptions (A733 user manual 16.1.6.6) and mark the frame
	 * being captured as bad when its image is damaged. A FIFO or line
	 * information FIFO overflow stops the DMA: restart it, as the vendor
	 * driver does (__sunxi_bk_reset()).
	 */
	if (unlikely(status & SUN55I_A523_CSI_DMA_INT_ERRORS)) {
		u32 count = status;

		/*
		 * A frame that starts while no buffer is queued has no new
		 * address either: the DMA raises the address underflow and
		 * writes the frame over the current buffer again. That frame is
		 * counted in frames_no_buffer (the consumer held every buffer),
		 * so addr_underflow counts only frames that started while an
		 * address was programmed, which the DMA did not take.
		 */
		if ((status & SUN55I_A523_CSI_DMA_INT_ADDR_UNDERFLOW) &&
		    !sun6i_csi_capture_buffer_pending(csi_dev))
			count &= ~SUN55I_A523_CSI_DMA_INT_ADDR_UNDERFLOW;

		for (i = 0; i < SUN55I_A523_CSI_DMA_NUM_ERRORS; i++)
			if (count & sun55i_a523_csi_dma_errors[i].mask)
				a523->errors[i]++;

		if (status & SUN55I_A523_CSI_DMA_INT_BAD_FRAME)
			sun6i_csi_capture_frame_error(csi_dev);

		if (status & SUN55I_A523_CSI_DMA_INT_RESET) {
			void __iomem *en = a523->dma_base + ch_off +
					   SUN55I_A523_CSI_DMA_CH0_EN;

			writel(readl(en) & ~SUN55I_A523_CSI_DMA_EN, en);
			writel(readl(en) | SUN55I_A523_CSI_DMA_EN, en);
			a523->dma_resets++;
			dev_warn_ratelimited(csi_dev->dev,
					     "DMA overflow (0x%08x), restarted\n",
					     status);
		}
	}

	if (status & SUN55I_A523_CSI_DMA_INT_FRAME_DONE)
		sun6i_csi_capture_frame_done(csi_dev);

	if (status & SUN55I_A523_CSI_DMA_INT_VSYNC_TRIG)
		sun6i_csi_capture_sync(csi_dev);

	return IRQ_HANDLED;
}

static void sun55i_a523_csi_irq_enable(struct sun6i_csi_device *csi_dev)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	u32 ch_off = a523->dma_ch_off;
	u32 value;

	value = readl(a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_INT_EN);
	value |= SUN55I_A523_CSI_DMA_INT_VIDEO;
	writel(value, a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_INT_EN);

	/* Count the frames the DMA drops (cleared while the enable is 0) */
	writel(0, a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_FRM_LOST_CNT);
	writel(SUN55I_A523_CSI_DMA_FRM_LOST_CNT_EN,
	       a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_FRM_LOST_CNT);
}

static void sun55i_a523_csi_irq_disable(struct sun6i_csi_device *csi_dev)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	u32 ch_off = a523->dma_ch_off;
	u32 value;

	value = readl(a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_INT_EN);
	value &= ~SUN55I_A523_CSI_DMA_INT_ALL;
	writel(value, a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_INT_EN);

	value = readl(a523->dma_base + ch_off +
		      SUN55I_A523_CSI_DMA_CH0_FRM_LOST_CNT);
	a523->frames_lost += FIELD_GET(SUN55I_A523_CSI_DMA_FRM_LOST_CNT, value);
	writel(0, a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_FRM_LOST_CNT);
}

static void sun55i_a523_csi_irq_clear(struct sun6i_csi_device *csi_dev)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	u32 ch_off = a523->dma_ch_off;

	writel(SUN55I_A523_CSI_DMA_INT_ALL,
	       a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_INT_STA);
	readl(a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_INT_STA);
}

static int
sun55i_a523_csi_resources_setup(struct sun6i_csi_device *csi_dev,
				struct platform_device *platform_dev)
{
	struct sun55i_a523_csi *a523;
	struct device *dev = csi_dev->dev;
	struct resource *res;
	unsigned int i;
	int ret;
	int irq;

	a523 = devm_kzalloc(dev, sizeof(*a523), GFP_KERNEL);
	if (!a523)
		return -ENOMEM;

	/* Shared CSIC top (0x05800800) and CCU (0x05800000) across CSI channels */
	res = platform_get_resource_byname(platform_dev, IORESOURCE_MEM, "top");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "missing top resource\n");
	a523->top_base = devm_ioremap(dev, res->start, resource_size(res));
	if (!a523->top_base)
		return -ENOMEM;

	res = platform_get_resource_byname(platform_dev, IORESOURCE_MEM, "parser");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "missing parser resource\n");
	a523->parser_id = (res->start >= 0x05820000) ?
			  ((res->start - 0x05820000) / 0x1000) : 1;
	a523->parser_base =
		devm_platform_ioremap_resource_byname(platform_dev, "parser");
	if (IS_ERR(a523->parser_base))
		return PTR_ERR(a523->parser_base);

	res = platform_get_resource_byname(platform_dev, IORESOURCE_MEM, "dma");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "missing dma resource\n");
	a523->dma_id = (res->start >= 0x05830000) ?
		       ((res->start - 0x05830000) / 0x1000) : 0;
	a523->dma_base =
		devm_platform_ioremap_resource_byname(platform_dev, "dma");
	if (IS_ERR(a523->dma_base))
		return PTR_ERR(a523->dma_base);

	res = platform_get_resource_byname(platform_dev, IORESOURCE_MEM, "ccu");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "missing ccu resource\n");
	a523->ccu_base = devm_ioremap(dev, res->start, resource_size(res));
	if (!a523->ccu_base)
		return -ENOMEM;

	/* VIPP is optional; used for online scaler/bypass in YUV pipelines */
	a523->vipp_base =
		devm_platform_ioremap_resource_byname(platform_dev, "vipp");
	if (IS_ERR(a523->vipp_base))
		a523->vipp_base = NULL;

	a523->clock_bus = devm_clk_get(dev, "bus");
	if (IS_ERR(a523->clock_bus))
		return dev_err_probe(dev, PTR_ERR(a523->clock_bus),
				     "failed to acquire bus clock\n");

	a523->clock_top = devm_clk_get(dev, "top");
	if (IS_ERR(a523->clock_top))
		return dev_err_probe(dev, PTR_ERR(a523->clock_top),
				     "failed to acquire top clock\n");

	a523->clock_mbus = devm_clk_get(dev, "mbus");
	if (IS_ERR(a523->clock_mbus))
		return dev_err_probe(dev, PTR_ERR(a523->clock_mbus),
				     "failed to acquire MBUS clock\n");

	a523->reset = devm_reset_control_get_shared(dev, NULL);
	if (IS_ERR(a523->reset))
		return dev_err_probe(dev, PTR_ERR(a523->reset),
				     "failed to acquire reset\n");

	csi_dev->priv = a523;

	irq = platform_get_irq(platform_dev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, sun55i_a523_csi_interrupt, 0,
			       dev_name(dev), csi_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request DMA IRQ\n");

	/* Error counters for tests, as rkisp1-debug.c */
	a523->debugfs_dir = debugfs_create_dir(dev_name(dev), NULL);
	for (i = 0; i < SUN55I_A523_CSI_DMA_NUM_ERRORS; i++)
		debugfs_create_ulong(sun55i_a523_csi_dma_errors[i].name, 0444,
				     a523->debugfs_dir, &a523->errors[i]);
	debugfs_create_ulong("frames_lost", 0444, a523->debugfs_dir,
			     &a523->frames_lost);
	debugfs_create_ulong("dma_resets", 0444, a523->debugfs_dir,
			     &a523->dma_resets);
	debugfs_create_ulong("frames_no_buffer", 0444, a523->debugfs_dir,
			     &csi_dev->capture.state.no_buffer);

	return 0;
}

static void
sun55i_a523_csi_resources_cleanup(struct sun6i_csi_device *csi_dev)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;

	debugfs_remove_recursive(a523->debugfs_dir);
}

static atomic_t sun55i_a523_csi_ccu_refcount = ATOMIC_INIT(0);

static int
sun55i_a523_csi_runtime_resume(struct sun6i_csi_device *csi_dev)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	struct device *dev = csi_dev->dev;
	u32 value;
	int ret;

	ret = reset_control_deassert(a523->reset);
	if (ret) {
		dev_err(dev, "failed to deassert CSI reset\n");
		return ret;
	}

	ret = clk_prepare_enable(a523->clock_bus);
	if (ret) {
		dev_err(dev, "failed to enable CSI bus clock\n");
		goto error_reset;
	}

	ret = clk_prepare_enable(a523->clock_mbus);
	if (ret) {
		dev_err(dev, "failed to enable CSI MBUS clock\n");
		goto error_clock_bus;
	}

	ret = clk_prepare_enable(a523->clock_top);
	if (ret) {
		dev_err(dev, "failed to enable CSI top clock\n");
		goto error_clock_mbus;
	}

	/*
	 * Match the SUN55IW3 vendor VIN CCU bring-up:
	 * clocks -> 100 us delay -> CCU mode/gates -> combo clocks.
	 */
	usleep_range(100, 120);

	if (atomic_inc_return(&sun55i_a523_csi_ccu_refcount) > 1)
		return 0;

	value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_MODE);
	value |= SUN55I_A523_CSI_CCU_CLK_GATING_DISABLE |
		 SUN55I_A523_CSI_CCU_MCSI_CLK_MODE |
		 SUN55I_A523_CSI_CCU_MCSI_POST_CLK_MODE;
	writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_MODE);
	readl(a523->ccu_base + SUN55I_A523_CSI_CCU_MODE);

	/* The bridge channel clocks are enabled per ISP input at stream on */
	value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_ISP_CLK_EN);
	value |= SUN55I_A523_CSI_CCU_MISP0_CLK_EN |
		 SUN55I_A523_CSI_CCU_MISP0_BRIDGE_CLK_EN;
	value &= ~SUN55I_A523_CSI_CCU_MISP_BRIDGE_GATING_DISABLE;
	writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_ISP_CLK_EN);

	value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_POST0_CLK_EN);
	value |= SUN55I_A523_CSI_CCU_MCSI_BK0_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_BK1_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_VIPP0_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_VIPP1_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_POST_CLK_EN;
	writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_POST0_CLK_EN);

	value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_POST1_CLK_EN);
	value |= SUN55I_A523_CSI_CCU_MCSI_BK0_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_BK1_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_VIPP0_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_VIPP1_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_POST_CLK_EN;
	writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_POST1_CLK_EN);

	/*
	 * Enable clocks for parsers, combo modules, and MIPI receivers.
	 */
	value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_PARSER_CLK_EN);
	value |= SUN55I_A523_CSI_CCU_MCSI_PARSER0_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_PARSER1_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_COMBO0_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_COMBO1_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_MIPI0_CLK_EN |
		 SUN55I_A523_CSI_CCU_MCSI_MIPI1_CLK_EN;
	writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_PARSER_CLK_EN);
	readl(a523->ccu_base + SUN55I_A523_CSI_CCU_PARSER_CLK_EN);

	return 0;

error_clock_mbus:
	clk_disable_unprepare(a523->clock_mbus);

error_clock_bus:
	clk_disable_unprepare(a523->clock_bus);

error_reset:
	reset_control_assert(a523->reset);

	return ret;
}

static void
sun55i_a523_csi_runtime_suspend(struct sun6i_csi_device *csi_dev)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	u32 value;

	if (atomic_dec_return(&sun55i_a523_csi_ccu_refcount) == 0) {
		value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_PARSER_CLK_EN);
		value &= ~(SUN55I_A523_CSI_CCU_MCSI_PARSER0_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_PARSER1_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_COMBO0_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_COMBO1_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_MIPI0_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_MIPI1_CLK_EN);
		writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_PARSER_CLK_EN);

		value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_POST1_CLK_EN);
		value &= ~(SUN55I_A523_CSI_CCU_MCSI_BK0_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_BK1_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_VIPP0_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_VIPP1_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_POST_CLK_EN);
		writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_POST1_CLK_EN);

		value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_POST0_CLK_EN);
		value &= ~(SUN55I_A523_CSI_CCU_MCSI_BK0_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_BK1_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_VIPP0_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_VIPP1_CLK_EN |
			   SUN55I_A523_CSI_CCU_MCSI_POST_CLK_EN);
		writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_POST0_CLK_EN);

		value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_ISP_CLK_EN);
		value &= ~(SUN55I_A523_CSI_CCU_MISP0_CLK_EN |
			   SUN55I_A523_CSI_CCU_MISP0_BRIDGE_CLK_EN);
		writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_ISP_CLK_EN);

		value = readl(a523->ccu_base + SUN55I_A523_CSI_CCU_MODE);
		value &= ~(SUN55I_A523_CSI_CCU_MCSI_CLK_MODE |
			   SUN55I_A523_CSI_CCU_MCSI_POST_CLK_MODE);
		value |= SUN55I_A523_CSI_CCU_CLK_GATING_DISABLE;
		writel(value, a523->ccu_base + SUN55I_A523_CSI_CCU_MODE);
		readl(a523->ccu_base + SUN55I_A523_CSI_CCU_MODE);
	}

	clk_disable_unprepare(a523->clock_top);
	clk_disable_unprepare(a523->clock_mbus);
	clk_disable_unprepare(a523->clock_bus);
	reset_control_assert(a523->reset);
}

#define SUN55I_A523_CSI_DMA_CH0_CFG		0x204
#define SUN55I_A523_CSI_DMA_CH0_HSIZE		0x210
#define SUN55I_A523_CSI_DMA_CH0_VSIZE		0x214
#define SUN55I_A523_CSI_DMA_CH0_F0_BUFA		0x220
#define SUN55I_A523_CSI_DMA_CH0_F1_BUFA		0x228
#define SUN55I_A523_CSI_DMA_CH0_BUF_LEN	0x238
#define SUN55I_A523_CSI_DMA_CH0_FLIP_SIZE	0x23c

#define SUN55I_A523_CSI_DMA_CFG_FIELD_EITHER	(2 << 10)
#define SUN55I_A523_CSI_DMA_CFG_RAW10		(1 << 16)
#define SUN55I_A523_CSI_DMA_CFG_NV12		(5 << 16)

#define SUN55I_A523_VIPP_TOP_EN			0x000
#define SUN55I_A523_VIPP_CLK_GATING_EN		BIT(0)
#define SUN55I_A523_VIPP_CAP_EN			BIT(1)
#define SUN55I_A523_VIPP_WORK_MODE_OFFLINE	BIT(4)

#define SUN55I_A523_VIPP_CH_CTRL(ch)		(0x040 + (ch) * 0x40)
#define SUN55I_A523_VIPP_CHN_CAP_EN		BIT(0)
#define SUN55I_A523_VIPP_BYPASS_MODE		BIT(4)

static void
sun55i_a523_csi_capture_configure(struct sun6i_csi_device *csi_dev)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	unsigned int width, height;
	u32 pixelformat;
	u32 ch_off;
	u32 stride;
	u32 value;

	sun6i_csi_capture_dimensions(csi_dev, &width, &height);
	sun6i_csi_capture_format(csi_dev, &pixelformat, NULL);

	/*
	 * In TDM200 offline NV12 mode, ISP0 tags virtual channel 0 (CSI-R) and
	 * virtual channel 1 (CSI-L), which VIPP[dma_id] and BK[dma_id] demux
	 * using virtual channel register bank ch = dma_id (stride 0x200 in BK,
	 * 0x40 in VIPP). RAW10 bypass always uses ch = 0.
	 */
	a523->vipp_ch = (pixelformat == V4L2_PIX_FMT_NV12) ? a523->dma_id : 0;
	a523->dma_ch_off = a523->vipp_ch * 0x200;
	ch_off = a523->dma_ch_off;

	switch (pixelformat) {
	case V4L2_PIX_FMT_SBGGR10:
	case V4L2_PIX_FMT_SGBRG10:
	case V4L2_PIX_FMT_SGRBG10:
	case V4L2_PIX_FMT_SRGGB10:
		stride = width * 2;
		value = SUN55I_A523_CSI_DMA_CFG_FIELD_EITHER |
			SUN55I_A523_CSI_DMA_CFG_RAW10;
		break;
	case V4L2_PIX_FMT_NV12:
		stride = width;
		value = SUN55I_A523_CSI_DMA_CFG_FIELD_EITHER |
			SUN55I_A523_CSI_DMA_CFG_NV12;
		break;
	default:
		dev_warn(csi_dev->dev,
			 "unsupported A523 capture format: %p4cc\n",
			 &pixelformat);
		return;
	}

	writel(value, a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_CFG);

	writel(width << 16,
	       a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_HSIZE);
	writel(height << 16,
	       a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_VSIZE);

	writel((stride << 16) | stride,
	       a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_BUF_LEN);
	writel((height << 16) | width,
	       a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_FLIP_SIZE);
}

static void
sun55i_a523_csi_buffer_configure(struct sun6i_csi_device *csi_dev,
				 struct sun6i_csi_buffer *csi_buffer)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	struct vb2_buffer *vb2_buffer = &csi_buffer->v4l2_buffer.vb2_buf;
	unsigned int width, height;
	u32 pixelformat;
	u32 ch_off;
	dma_addr_t address;

	sun6i_csi_capture_dimensions(csi_dev, &width, &height);
	sun6i_csi_capture_format(csi_dev, &pixelformat, NULL);
	ch_off = (pixelformat == V4L2_PIX_FMT_NV12) ? (a523->dma_id * 0x200) : 0;

	address = vb2_dma_contig_plane_dma_addr(vb2_buffer, 0);

	writel(address >> 2,
	       a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_F0_BUFA);

	if (pixelformat == V4L2_PIX_FMT_NV12) {
		dma_addr_t uv_address = address + width * height;

		writel(uv_address >> 2,
		       a523->dma_base + ch_off + SUN55I_A523_CSI_DMA_CH0_F1_BUFA);
	}
}

#define SUN55I_A523_CSI_TOP_EN_REG		0x000
#define SUN55I_A523_CSI_TOP_EN			BIT(0)
#define SUN55I_A523_CSI_TOP_ISP_BRIDGE_EN	BIT(3)
#define SUN55I_A523_CSI_TOP_ISP_F2S0_BRIDGE_EN(n)	BIT(12 + (n))
#define SUN55I_A523_CSI_TOP_ISP_S2F0_BRIDGE_EN(n)	BIT(16 + (n))
#define SUN55I_A523_CSI_TOP_ISP0_IN0		0x030
#define SUN55I_A523_CSI_TOP_VIPP0_IN		0x0a0
#define SUN55I_A523_CSI_TOP_MBUS_REQ_MAX	0x0f0
#define SUN55I_A523_CSI_TOP_MISP_MEM_REQ_MAX	GENMASK(20, 16)
#define SUN55I_A523_CSI_TOP_MCSI_MEM_1_REQ_MAX	GENMASK(12, 8)
#define SUN55I_A523_CSI_TOP_MCSI_MEM_REQ_MAX	GENMASK(4, 0)
#define SUN55I_A523_CSI_TOP_MBUS_REQ_MASK \
	(SUN55I_A523_CSI_TOP_MISP_MEM_REQ_MAX | \
	 SUN55I_A523_CSI_TOP_MCSI_MEM_1_REQ_MAX | \
	 SUN55I_A523_CSI_TOP_MCSI_MEM_REQ_MAX)
/* 16 outstanding requests for each (N + 1) */
#define SUN55I_A523_CSI_TOP_MBUS_REQ_VAL \
	(FIELD_PREP(SUN55I_A523_CSI_TOP_MISP_MEM_REQ_MAX, 0xf) | \
	 FIELD_PREP(SUN55I_A523_CSI_TOP_MCSI_MEM_1_REQ_MAX, 0xf) | \
	 FIELD_PREP(SUN55I_A523_CSI_TOP_MCSI_MEM_REQ_MAX, 0xf))

#define SUN55I_A523_CSI_PRS_EN			0x000
#define SUN55I_A523_CSI_PRS_MCSI_IF_CFG	0x008
#define SUN55I_A523_CSI_PRS_CH0_INFMT		0x024
#define SUN55I_A523_CSI_PRS_CH0_HSIZE		0x028
#define SUN55I_A523_CSI_PRS_CH0_VSIZE		0x02c

#define SUN55I_A523_CSI_TOP_PARSER0_CH0	0
#define SUN55I_A523_CSI_TOP_PARSER1_CH0	4
#define SUN55I_A523_CSI_TOP_PARSER2_CH0	8
#define SUN55I_A523_CSI_TOP_PARSER3_CH0	12

#define SUN55I_A523_CSI_DMA_TOP_EN		0x000
#define SUN55I_A523_CSI_DMA_MUL_CH_CFG		0x004
#define SUN55I_A523_CSI_DMA_MUL_CH_EN		BIT(0)

#define SUN55I_A523_CSI_PRS_CAP			0x00c
#define SUN55I_A523_CSI_PRS_EN_MCSI		0x80008003
#define SUN55I_A523_CSI_PRS_CAP_CH0_VCAP	BIT(1)

static void
sun55i_a523_csi_bridge_configure(struct sun6i_csi_device *csi_dev,
				 struct sun6i_csi_bridge_source *source)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	unsigned int width, height;
	unsigned int isp_id;
	u32 pixelformat;
	u32 mbus_code;

	if (source != &csi_dev->bridge.source_mipi_csi2) {
		dev_warn(csi_dev->dev, "A523 CSI only supports MIPI CSI-2 input\n");
		return;
	}

	sun6i_csi_bridge_dimensions(csi_dev, &width, &height);
	sun6i_csi_bridge_format(csi_dev, &mbus_code, NULL);
	sun6i_csi_capture_format(csi_dev, &pixelformat, NULL);
	switch (mbus_code) {
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		break;
	default:
		dev_warn(csi_dev->dev,
			 "unsupported A523 media bus format: 0x%04x\n",
			 mbus_code);
		return;
	}

	/*
	 * ISP0 (0x05900000) is the real hardware ISP 602 (requires CLK_ISP).
	 * In TDM200 offline mode, dma_id 0 routes parser -> ISP0_IN0 (TDM RX0)
	 * -> VIPP0 (ISP0 ch0), and dma_id 1 routes parser -> ISP0_IN1 (TDM RX1)
	 * -> VIPP1 (ISP0 ch1).
	 * ISP1..ISP3 are direct RAW bypass channels in CSIC TOP, so RAW capture
	 * uses ISP[dma_id + 1] (ISP1 for BK0, ISP2 for BK1) and stays decoupled
	 * from sun60i-isp clock gating.
	 */
	if (pixelformat == V4L2_PIX_FMT_NV12) {
		writel(a523->parser_id * 4,
		       a523->top_base + SUN55I_A523_CSI_TOP_ISP0_IN0 +
		       a523->dma_id * 4);
		/* Both VIPP0 and VIPP1 receive ISP0 TX0 (0); virtual ch is demuxed in VIPP/BK */
		writel(0,
		       a523->top_base + SUN55I_A523_CSI_TOP_VIPP0_IN +
		       a523->dma_id * 4);
	} else {
		isp_id = a523->dma_id + 1;
		writel(a523->parser_id * 4,
		       a523->top_base + SUN55I_A523_CSI_TOP_ISP0_IN0 +
		       isp_id * 0x10);
		writel(isp_id * 4,
		       a523->top_base + SUN55I_A523_CSI_TOP_VIPP0_IN +
		       a523->dma_id * 4);
	}

	/* Progressive RAW input on MCSI channel 0. */
	writel(0, a523->parser_base + SUN55I_A523_CSI_PRS_MCSI_IF_CFG);
	writel(0, a523->parser_base + SUN55I_A523_CSI_PRS_CH0_INFMT);
	writel(width << 16,
	       a523->parser_base + SUN55I_A523_CSI_PRS_CH0_HSIZE);
	writel(height << 16,
	       a523->parser_base + SUN55I_A523_CSI_PRS_CH0_VSIZE);
}

/*
 * CSIC top and CCU registers shared by both CSI instances: TOP_EN, the async
 * bridge channel bits and MBUS_REQ_MAX.
 */
static DEFINE_SPINLOCK(sun55i_a523_csi_top_lock);
static unsigned int sun55i_a523_csi_top_users;
static unsigned int sun55i_a523_csi_isp_users;

static void sun55i_a523_csi_update_bits(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/*
 * The parser and post stages always run on CLK_CSI, with the async bridge
 * between them and the ISP, which runs on CLK_ISP (A733 user manual
 * 16.1.6.1: bypassing the bridge requires CLK_ISP equal to the parser and
 * post clock; the vendor driver never bypasses it on this SoC). CLK_ISP has
 * its own rate, set in the device tree. The bridge channel from the parser
 * to the ISP is the ISP input (TDM RX) of this CSI, dma_id; the ISP output
 * to the post stage is channel 0, which both VIPPs read (vin.c
 * vin_bridge_ch_en()).
 */
static void sun55i_a523_csi_bridge_ch_enable(struct sun55i_a523_csi *a523,
					     bool enable)
{
	u32 f2s0 = SUN55I_A523_CSI_TOP_ISP_F2S0_BRIDGE_EN(a523->dma_id);
	u32 s2f0 = SUN55I_A523_CSI_TOP_ISP_S2F0_BRIDGE_EN(0);
	u32 ccu_f2s0 = SUN55I_A523_CSI_CCU_MISP0_F2S0_BRIDGE_CH_CLK_EN(a523->dma_id);
	u32 ccu_s2f0 = SUN55I_A523_CSI_CCU_MISP0_S2F0_BRIDGE_CH_CLK_EN(0);
	void __iomem *top = a523->top_base + SUN55I_A523_CSI_TOP_EN_REG;
	void __iomem *ccu = a523->ccu_base + SUN55I_A523_CSI_CCU_ISP_CLK_EN;

	if (enable) {
		sun55i_a523_csi_update_bits(ccu, 0, ccu_f2s0 | ccu_s2f0);
		sun55i_a523_csi_update_bits(top, 0, f2s0 | s2f0);
		sun55i_a523_csi_isp_users++;
		return;
	}

	if (--sun55i_a523_csi_isp_users == 0) {
		f2s0 |= s2f0;
		ccu_f2s0 |= ccu_s2f0;
	}
	sun55i_a523_csi_update_bits(top, f2s0, 0);
	sun55i_a523_csi_update_bits(ccu, ccu_f2s0, 0);
}

static void sun55i_a523_csi_bridge_enable(struct sun6i_csi_device *csi_dev)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	unsigned long flags;
	u32 pixelformat;
	u32 value;

	sun6i_csi_capture_format(csi_dev, &pixelformat, NULL);
	a523->use_isp = pixelformat == V4L2_PIX_FMT_NV12;

	spin_lock_irqsave(&sun55i_a523_csi_top_lock, flags);

	/*
	 * CSI TOP with the async bridge (bit 20 = 0: per-channel bridge bits
	 * take effect), and the MCSI_MEM, MCSI_MEM_1 and MISP_MEM request
	 * limits, read-modify-write as the vendor does (top_reg.c): the
	 * MISP_MEM_LNUM limit keeps its default.
	 */
	if (sun55i_a523_csi_top_users++ == 0) {
		writel(SUN55I_A523_CSI_TOP_EN |
		       SUN55I_A523_CSI_TOP_ISP_BRIDGE_EN,
		       a523->top_base + SUN55I_A523_CSI_TOP_EN_REG);
		sun55i_a523_csi_update_bits(a523->top_base +
					    SUN55I_A523_CSI_TOP_MBUS_REQ_MAX,
					    SUN55I_A523_CSI_TOP_MBUS_REQ_MASK,
					    SUN55I_A523_CSI_TOP_MBUS_REQ_VAL);
	}

	if (a523->use_isp)
		sun55i_a523_csi_bridge_ch_enable(a523, true);

	spin_unlock_irqrestore(&sun55i_a523_csi_top_lock, flags);

	value = readl(a523->dma_base + SUN55I_A523_CSI_DMA_TOP_EN);
	value |= SUN55I_A523_CSI_DMA_EN;
	writel(value, a523->dma_base + SUN55I_A523_CSI_DMA_TOP_EN);

	/* Enable multi-channel virtual-channel demux in TDM200 offline NV12 mode */
	writel(pixelformat == V4L2_PIX_FMT_NV12 ? SUN55I_A523_CSI_DMA_MUL_CH_EN : 0,
	       a523->dma_base + SUN55I_A523_CSI_DMA_MUL_CH_CFG);

	value = readl(a523->dma_base + a523->dma_ch_off + SUN55I_A523_CSI_DMA_CH0_EN);
	value |= SUN55I_A523_CSI_DMA_EN;
	writel(value, a523->dma_base + a523->dma_ch_off + SUN55I_A523_CSI_DMA_CH0_EN);

	/*
	 * The first buffer address is written with CAP_EN clear, and every
	 * stream start raised one BUF_ADDR_UNDERFLOW ("new frame comes but
	 * buffer address is not ready", A733 user manual 16.1.14.37) beyond
	 * the frames started without a queued buffer, as if the DMA did not
	 * take that write as a ready address. Write the address again with
	 * the channel enabled, before the parser and the sensor start.
	 */
	writel(readl(a523->dma_base + a523->dma_ch_off +
		     SUN55I_A523_CSI_DMA_CH0_F0_BUFA),
	       a523->dma_base + a523->dma_ch_off + SUN55I_A523_CSI_DMA_CH0_F0_BUFA);
	if (pixelformat == V4L2_PIX_FMT_NV12)
		writel(readl(a523->dma_base + a523->dma_ch_off +
			     SUN55I_A523_CSI_DMA_CH0_F1_BUFA),
		       a523->dma_base + a523->dma_ch_off +
		       SUN55I_A523_CSI_DMA_CH0_F1_BUFA);

	/* Enable VIPP in offline bypass mode for ISP NV12 path (RAW10 bypasses ISP/VIPP) */
	if (a523->vipp_base && pixelformat == V4L2_PIX_FMT_NV12) {
		writel(SUN55I_A523_VIPP_CLK_GATING_EN | SUN55I_A523_VIPP_CAP_EN |
		       SUN55I_A523_VIPP_WORK_MODE_OFFLINE,
		       a523->vipp_base + SUN55I_A523_VIPP_TOP_EN);
		writel(SUN55I_A523_VIPP_CHN_CAP_EN | SUN55I_A523_VIPP_BYPASS_MODE,
		       a523->vipp_base + SUN55I_A523_VIPP_CH_CTRL(a523->vipp_ch));
	}

	/* Tina/vendor parser reset toggle sequence */
	writel(BIT(15) | BIT(0), a523->parser_base + SUN55I_A523_CSI_PRS_EN);
	writel(BIT(15), a523->parser_base + SUN55I_A523_CSI_PRS_EN);
	writel(BIT(15) | BIT(0), a523->parser_base + SUN55I_A523_CSI_PRS_EN);
	writel(SUN55I_A523_CSI_PRS_EN_MCSI,
	       a523->parser_base + SUN55I_A523_CSI_PRS_EN);
	writel(SUN55I_A523_CSI_PRS_CAP_CH0_VCAP,
	       a523->parser_base + SUN55I_A523_CSI_PRS_CAP);
}

static void sun55i_a523_csi_bridge_disable(struct sun6i_csi_device *csi_dev)
{
	struct sun55i_a523_csi *a523 = csi_dev->priv;
	unsigned long flags;
	u32 value;

	value = readl(a523->dma_base + a523->dma_ch_off + SUN55I_A523_CSI_DMA_CH0_EN);
	value &= ~SUN55I_A523_CSI_DMA_EN;
	writel(value, a523->dma_base + a523->dma_ch_off + SUN55I_A523_CSI_DMA_CH0_EN);

	writel(0, a523->dma_base + SUN55I_A523_CSI_DMA_MUL_CH_CFG);

	value = readl(a523->dma_base + SUN55I_A523_CSI_DMA_TOP_EN);
	value &= ~SUN55I_A523_CSI_DMA_EN;
	writel(value, a523->dma_base + SUN55I_A523_CSI_DMA_TOP_EN);

	if (a523->vipp_base) {
		writel(0, a523->vipp_base + SUN55I_A523_VIPP_CH_CTRL(a523->vipp_ch));
		writel(0, a523->vipp_base + SUN55I_A523_VIPP_TOP_EN);
	}

	writel(0, a523->parser_base + SUN55I_A523_CSI_PRS_CAP);
	writel(0, a523->parser_base + SUN55I_A523_CSI_PRS_EN);

	spin_lock_irqsave(&sun55i_a523_csi_top_lock, flags);
	if (a523->use_isp)
		sun55i_a523_csi_bridge_ch_enable(a523, false);
	if (--sun55i_a523_csi_top_users == 0)
		writel(0, a523->top_base + SUN55I_A523_CSI_TOP_EN_REG);
	spin_unlock_irqrestore(&sun55i_a523_csi_top_lock, flags);
}

static const struct sun6i_csi_hw_ops sun55i_a523_csi_hw_ops = {
	.resources_setup	= sun55i_a523_csi_resources_setup,
	.resources_cleanup	= sun55i_a523_csi_resources_cleanup,
	.runtime_resume		= sun55i_a523_csi_runtime_resume,
	.runtime_suspend	= sun55i_a523_csi_runtime_suspend,
	.irq_enable		= sun55i_a523_csi_irq_enable,
	.irq_disable		= sun55i_a523_csi_irq_disable,
	.irq_clear		= sun55i_a523_csi_irq_clear,
	.bridge_enable		= sun55i_a523_csi_bridge_enable,
	.bridge_disable		= sun55i_a523_csi_bridge_disable,
	.bridge_configure	= sun55i_a523_csi_bridge_configure,
	.capture_configure	= sun55i_a523_csi_capture_configure,
	.buffer_configure	= sun55i_a523_csi_buffer_configure,
};

const struct sun6i_csi_variant sun55i_a523_csi_variant = {
	.hw_ops			= &sun55i_a523_csi_hw_ops,
	.source_stream_last	= true,
};
