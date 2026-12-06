// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner sun60i (A733) UFS Host Controller driver
 *
 * Synopsys UFS 3.0 / UniPro 1.8 / M-PHY 4.1 platform glue for Allwinner A733.
 *
 * Copyright (C) 2026 Tim Michals <tcmichals@gmail.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reset.h>

#include <ufs/ufshcd.h>
#include <ufs/unipro.h>
#include "ufshcd-dwc.h"
#include "ufshcd-pltfrm.h"
#include "ufshci-dwc.h"

/* Allwinner sun60i UFS wrapper registers (offset from 0x04520000) */
#define REG_UFS_CFG			0x200
#define MPHY_SRAM_INIT_DONE_BIT		BIT(24)
#define MPHY_SRAM_BYPASS_BIT		BIT(20)
#define MPHY_SRAM_EXT_LD_DONE_BIT	BIT(19)
#define CFG_CLK_FREQ_MASK		GENMASK(13, 8)
#define CFG_CLK_19_2M			(0x13 << 8)
#define REF_CLK_UNIPRO_SEL_BIT		BIT(5)
#define REF_CLK_APP_SEL_BIT		BIT(4)
#define SUNXI_UFS_REF_CLK_EN_APP_EN	BIT(3)
#define HW_RST_N			BIT(2)
#define REF_CLK_FREQ_SEL_MASK		GENMASK(1, 0)
#define REF_CLK_FREQ_SEL_26M		0x1

#define REG_UFS_CLK_GATE		0x204
#define CLK24M_GATE_BIT			BIT(17)
#define MPHY_CFGCLK_GATE_BIT		BIT(16)
#define UFS_CLK_AUTO_GATE_DISABLE	0x800003ff

#define REG_UFS_PPU_ACTIVE		0x32c
#define PPU_ACTIVE_EN			BIT(0)

#define SUNXI_UFS_CARD_INT_BIT		GENMASK(31, 29)
#define SUNXI_UFS_AXI_CLK_HZ		200000000UL

/* RTC DCXO registers for UFS 26 MHz reference clock gating (0x07090000) */
#define SUNXI_RTC_DCXO_BASE		0x0709015c
#define SUNXI_RTC_DCXO_SIZE		0x18
#define SUNXI_XO_CTRL_WP_OFF		0x00
#define SUNXI_XO_CTRL_OFF		0x04
#define SUNXI_XO_CTRL1_OFF		0x10
#define SUNXI_XO_WP_KEY			0x16aa
#define SUNXI_XO_CLK_REQ_EN		BIT(31) /* 0 = enable, 1 = disable */
#define SUNXI_DCXO_UFS_GATING		BIT(0)

/* Synopsys M-PHY 4.1 RMMI / C10 indirect CR DME attributes */
#define RMMI_RXSQCONTROL		0x8009
#define RMMI_RXRHOLDCTRLOPT		0x8013
#define CBRATSEL			0x8114
#define TC_CBC_REG_ADDR_LSB		0x8116
#define TC_CBC_REG_ADDR_MSB		0x8117
#define TC_CBC_REG_WR_LSB		0x8118
#define TC_CBC_REG_WR_MSB		0x8119
#define TC_CBC_REG_RD_LSB		0x811a
#define TC_CBC_REG_RD_MSB		0x811b
#define CBC_REG_RD_WR_SEL		0x811c
#define RMMI_CBCRCTRL			0x811f
#define RMMI_CBREFCLKCTRL2		0x8132
#define EXT_COARSE_TUNE_RATEA		0x814d
#define EXT_COARSE_TUNE_RATEB		0x814e

#define VS_DEBUG_SAVE_CONFIG_TIME	0xd0a0
#define VS_MPHY_DISABLE			0xd0c1
#define VS_CLK_MUX_SWITCHING_TIMER	0xd0fb

/* M-PHY C10 internal CR registers */
#define MPLL_PWR_CTL_CAL_CTRL		0x0020
#define RAWAONLANEN_DIG_FAST_FLAGS0	0x401c
#define RAWAONLANEN_DIG_FAST_FLAGS1	0x411c
#define RAWMEM_DIG_RAM_CMN0_B0_R0	0xc000

struct ufs_sun60i_host {
	struct ufs_hba *hba;
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst_ctrl;
	struct reset_control *rst_phy;
	struct reset_control *rst_axi;
	struct reset_control *rst_ahb;
	void __iomem *rtc_dcxo;
};

static void ufs_sun60i_dcxo_enable(struct ufs_sun60i_host *host, bool en)
{
	u32 val;

	if (!host->rtc_dcxo)
		return;

	val = readl(host->rtc_dcxo + SUNXI_XO_CTRL_WP_OFF);
	writel(val | SUNXI_XO_WP_KEY, host->rtc_dcxo + SUNXI_XO_CTRL_WP_OFF);

	val = readl(host->rtc_dcxo + SUNXI_XO_CTRL_OFF);
	if (en)
		val &= ~SUNXI_XO_CLK_REQ_EN;
	else
		val |= SUNXI_XO_CLK_REQ_EN;
	writel(val, host->rtc_dcxo + SUNXI_XO_CTRL_OFF);

	val = readl(host->rtc_dcxo + SUNXI_XO_CTRL1_OFF);
	if (en)
		val |= SUNXI_DCXO_UFS_GATING;
	else
		val &= ~SUNXI_DCXO_UFS_GATING;
	writel(val, host->rtc_dcxo + SUNXI_XO_CTRL1_OFF);
}

static int ufs_sun60i_cr_read(struct ufs_hba *hba, u16 reg, u16 *val)
{
	struct ufshcd_dme_attr_val data[] = {
		{ UIC_ARG_MIB(TC_CBC_REG_ADDR_LSB), reg & 0xff, DME_LOCAL },
		{ UIC_ARG_MIB(TC_CBC_REG_ADDR_MSB), (reg >> 8) & 0xff, DME_LOCAL },
		{ UIC_ARG_MIB(CBC_REG_RD_WR_SEL), 0x0, DME_LOCAL },
		{ UIC_ARG_MIB(VS_MPHYCFGUPDT), 0x1, DME_LOCAL },
	};
	u32 lsb = 0, msb = 0;
	int ret;

	ret = ufshcd_dwc_dme_set_attrs(hba, data, ARRAY_SIZE(data));
	if (ret)
		return ret;

	ret = ufshcd_dme_get(hba, UIC_ARG_MIB(TC_CBC_REG_RD_LSB), &lsb);
	if (ret)
		return ret;

	ret = ufshcd_dme_get(hba, UIC_ARG_MIB(TC_CBC_REG_RD_MSB), &msb);
	if (ret)
		return ret;

	*val = ((msb & 0xff) << 8) | (lsb & 0xff);
	return 0;
}

static int ufs_sun60i_cr_write(struct ufs_hba *hba, u16 reg, u16 val)
{
	struct ufshcd_dme_attr_val data[] = {
		{ UIC_ARG_MIB(TC_CBC_REG_ADDR_LSB), reg & 0xff, DME_LOCAL },
		{ UIC_ARG_MIB(TC_CBC_REG_ADDR_MSB), (reg >> 8) & 0xff, DME_LOCAL },
		{ UIC_ARG_MIB(TC_CBC_REG_WR_LSB), val & 0xff, DME_LOCAL },
		{ UIC_ARG_MIB(TC_CBC_REG_WR_MSB), (val >> 8) & 0xff, DME_LOCAL },
		{ UIC_ARG_MIB(CBC_REG_RD_WR_SEL), 0x1, DME_LOCAL },
		{ UIC_ARG_MIB(VS_MPHYCFGUPDT), 0x1, DME_LOCAL },
	};

	return ufshcd_dwc_dme_set_attrs(hba, data, ARRAY_SIZE(data));
}

static int ufs_sun60i_host_top_init(struct ufs_hba *hba)
{
	struct ufs_sun60i_host *host = ufshcd_get_variant(hba);
	u32 val;

	/* 1. Hold controller core & M-PHY in reset while configuring wrapper */
	reset_control_assert(host->rst_phy);
	reset_control_assert(host->rst_ctrl);

	/* 2. Configure SRAM mode, 19.2 MHz cfg clock, 26 MHz internal refclk */
	val = ufshcd_readl(hba, REG_UFS_CFG);
	val &= ~(MPHY_SRAM_BYPASS_BIT | MPHY_SRAM_EXT_LD_DONE_BIT |
		 CFG_CLK_FREQ_MASK | REF_CLK_FREQ_SEL_MASK |
		 REF_CLK_UNIPRO_SEL_BIT | REF_CLK_APP_SEL_BIT);
	val |= CFG_CLK_19_2M | REF_CLK_FREQ_SEL_26M | SUNXI_UFS_REF_CLK_EN_APP_EN;
	ufshcd_writel(hba, val, REG_UFS_CFG);

	/* 3. Open M-PHY cfgclk & 24 MHz clock gates */
	val = ufshcd_readl(hba, REG_UFS_CLK_GATE);
	val &= ~(MPHY_CFGCLK_GATE_BIT | CLK24M_GATE_BIT);
	ufshcd_writel(hba, val, REG_UFS_CLK_GATE);

	/* 4. Keep PPU active so hibernate does not freeze register reads */
	val = ufshcd_readl(hba, REG_UFS_PPU_ACTIVE);
	val &= ~PPU_ACTIVE_EN;
	ufshcd_writel(hba, val, REG_UFS_PPU_ACTIVE);

	/* 5. Disable clock auto-gating */
	val = ufshcd_readl(hba, REG_UFS_CLK_GATE);
	ufshcd_writel(hba, val | UFS_CLK_AUTO_GATE_DISABLE, REG_UFS_CLK_GATE);

	/* 6. Deassert controller core reset (keep PHY reset asserted until RMMI) */
	return reset_control_deassert(host->rst_ctrl);
}

static int ufs_sun60i_device_reset(struct ufs_hba *hba)
{
	u32 val;

	val = ufshcd_readl(hba, REG_UFS_CFG);
	ufshcd_writel(hba, val & ~HW_RST_N, REG_UFS_CFG);
	udelay(15);
	ufshcd_writel(hba, val | HW_RST_N, REG_UFS_CFG);
	udelay(15);

	return 0;
}

static int ufs_sun60i_phy_init(struct ufs_hba *hba)
{
	struct ufs_sun60i_host *host = ufshcd_get_variant(hba);
	static const struct ufshcd_dme_attr_val rmmi_config[] = {
		{ UIC_ARG_MIB(CBRATSEL), 0x1, DME_LOCAL },
		{ UIC_ARG_MIB(RMMI_CBREFCLKCTRL2), 0x90, DME_LOCAL },
		{ UIC_ARG_MIB_SEL(RMMI_RXSQCONTROL, SELIND_LN0_RX), 0x01, DME_LOCAL },
		{ UIC_ARG_MIB_SEL(RMMI_RXSQCONTROL, SELIND_LN1_RX), 0x01, DME_LOCAL },
		{ UIC_ARG_MIB_SEL(RMMI_RXRHOLDCTRLOPT, SELIND_LN0_RX), 0x02, DME_LOCAL },
		{ UIC_ARG_MIB_SEL(RMMI_RXRHOLDCTRLOPT, SELIND_LN1_RX), 0x02, DME_LOCAL },
		{ UIC_ARG_MIB(EXT_COARSE_TUNE_RATEA), 0x02, DME_LOCAL },
		{ UIC_ARG_MIB(EXT_COARSE_TUNE_RATEB), 0x80, DME_LOCAL },
		{ UIC_ARG_MIB(RMMI_CBCRCTRL), 0x01, DME_LOCAL },
		{ UIC_ARG_MIB(VS_MPHYCFGUPDT), 0x01, DME_LOCAL },
	};
	u32 reg;
	u16 sram_val = 0;
	int ret;

	/* Ensure PHY is held in reset before initial RMMI config */
	reset_control_assert(host->rst_phy);

	ret = ufshcd_dwc_dme_set_attrs(hba, rmmi_config, ARRAY_SIZE(rmmi_config));
	if (ret) {
		dev_err(hba->dev, "RMMI config failed: %d\n", ret);
		return ret;
	}

	/* Deassert M-PHY reset and wait for internal SRAM init done */
	ret = reset_control_deassert(host->rst_phy);
	if (ret)
		return ret;

	ret = readl_poll_timeout(hba->mmio_base + REG_UFS_CFG, reg,
				 reg & MPHY_SRAM_INIT_DONE_BIT, 10, 20000);
	if (ret) {
		dev_err(hba->dev, "M-PHY SRAM init done timeout (REG_UFS_CFG=0x%08x)\n",
			reg);
		return ret;
	}

	/* Verify SRAM indirect access and configure AFE fast flags + auto PLL cal */
	ret = ufs_sun60i_cr_read(hba, RAWMEM_DIG_RAM_CMN0_B0_R0 + 2, &sram_val);
	if (ret)
		return ret;
	ret = ufs_sun60i_cr_write(hba, RAWMEM_DIG_RAM_CMN0_B0_R0 + 2, sram_val);
	if (ret)
		return ret;

	ret = ufs_sun60i_cr_write(hba, RAWAONLANEN_DIG_FAST_FLAGS0, 0x0004);
	if (ret)
		return ret;
	ret = ufs_sun60i_cr_write(hba, RAWAONLANEN_DIG_FAST_FLAGS1, 0x0004);
	if (ret)
		return ret;
	ret = ufs_sun60i_cr_write(hba, MPLL_PWR_CTL_CAL_CTRL, 0x0008);
	if (ret)
		return ret;

	/* Signal SRAM external load done and update M-PHY config */
	ufshcd_writel(hba, ufshcd_readl(hba, REG_UFS_CFG) | MPHY_SRAM_EXT_LD_DONE_BIT,
		      REG_UFS_CFG);

	ret = ufshcd_dme_set(hba, UIC_ARG_MIB(VS_MPHYCFGUPDT), 0x01);
	if (ret)
		return ret;

	/* Enable M-PHY and configure Synopsys UniPro timing */
	ret = ufshcd_dme_set(hba, UIC_ARG_MIB(VS_MPHY_DISABLE), 0x00);
	if (ret)
		return ret;

	ret = ufshcd_dme_set(hba, UIC_ARG_MIB(VS_DEBUG_SAVE_CONFIG_TIME), 0x1b);
	if (ret)
		return ret;

	return ufshcd_dme_set(hba, UIC_ARG_MIB(VS_CLK_MUX_SWITCHING_TIMER), 0x0a);
}

static int ufs_sun60i_init(struct ufs_hba *hba)
{
	struct device *dev = hba->dev;
	struct ufs_sun60i_host *host;
	int i, ret;

	host = devm_kzalloc(dev, sizeof(*host), GFP_KERNEL);
	if (!host)
		return -ENOMEM;

	host->hba = hba;
	host->rtc_dcxo = devm_ioremap(dev, SUNXI_RTC_DCXO_BASE, SUNXI_RTC_DCXO_SIZE);

	host->num_clks = devm_clk_bulk_get_all(dev, &host->clks);
	if (host->num_clks < 0)
		return dev_err_probe(dev, host->num_clks,
				     "failed to get clocks\n");

	host->rst_ctrl = devm_reset_control_get_optional_exclusive(dev, "controller");
	if (IS_ERR(host->rst_ctrl))
		return dev_err_probe(dev, PTR_ERR(host->rst_ctrl),
				     "failed to get controller reset\n");

	host->rst_phy = devm_reset_control_get_optional_exclusive(dev, "phy");
	if (IS_ERR(host->rst_phy))
		return dev_err_probe(dev, PTR_ERR(host->rst_phy),
				     "failed to get phy reset\n");

	host->rst_axi = devm_reset_control_get_optional_exclusive(dev, "axi");
	if (IS_ERR(host->rst_axi))
		return dev_err_probe(dev, PTR_ERR(host->rst_axi),
				     "failed to get axi reset\n");

	host->rst_ahb = devm_reset_control_get_optional_exclusive(dev, "ahb");
	if (IS_ERR(host->rst_ahb))
		return dev_err_probe(dev, PTR_ERR(host->rst_ahb),
				     "failed to get ahb reset\n");

	for (i = 0; i < host->num_clks; i++) {
		if (!strcmp(host->clks[i].id, "axi"))
			clk_set_rate(host->clks[i].clk, SUNXI_UFS_AXI_CLK_HZ);
	}

	ret = reset_control_deassert(host->rst_ahb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert ahb reset\n");

	ret = reset_control_deassert(host->rst_axi);
	if (ret)
		goto err_ahb;

	ret = clk_bulk_prepare_enable(host->num_clks, host->clks);
	if (ret)
		goto err_axi;

	ufs_sun60i_dcxo_enable(host, true);
	ufshcd_set_variant(hba, host);

	ret = ufs_sun60i_host_top_init(hba);
	if (ret)
		goto err_clks;

	/* Mask and clear vendor card interrupt bits */
	ufshcd_writel(hba,
		      ufshcd_readl(hba, REG_INTERRUPT_ENABLE) & ~SUNXI_UFS_CARD_INT_BIT,
		      REG_INTERRUPT_ENABLE);
	ufshcd_writel(hba, SUNXI_UFS_CARD_INT_BIT, REG_INTERRUPT_STATUS);

	return 0;

err_clks:
	ufs_sun60i_dcxo_enable(host, false);
	clk_bulk_disable_unprepare(host->num_clks, host->clks);
err_axi:
	reset_control_assert(host->rst_axi);
err_ahb:
	reset_control_assert(host->rst_ahb);
	return ret;
}

static void ufs_sun60i_exit(struct ufs_hba *hba)
{
	struct ufs_sun60i_host *host = ufshcd_get_variant(hba);

	if (!host)
		return;

	reset_control_assert(host->rst_ctrl);
	reset_control_assert(host->rst_phy);
	ufs_sun60i_dcxo_enable(host, false);
	clk_bulk_disable_unprepare(host->num_clks, host->clks);
	reset_control_assert(host->rst_axi);
	reset_control_assert(host->rst_ahb);
}

static int ufs_sun60i_link_startup_notify(struct ufs_hba *hba,
					  enum ufs_notify_change_status status)
{
	static const struct ufshcd_dme_attr_val conn_attrs[] = {
		{ UIC_ARG_MIB(T_CONNECTIONSTATE), 0, DME_LOCAL },
		{ UIC_ARG_MIB(T_CPORTFLAGS), 0x6, DME_LOCAL },
		{ UIC_ARG_MIB(T_CONNECTIONSTATE), 1, DME_LOCAL },
	};
	u32 pwr = 0;
	int ret;

	if (status == PRE_CHANGE)
		return ufs_sun60i_phy_init(hba);

	ret = ufshcd_dme_get(hba, UIC_ARG_MIB(VS_POWERSTATE), &pwr);
	if (ret || pwr != UFSHCD_LINK_IS_UP) {
		dev_err(hba->dev, "UFS link not up (pwr=0x%x, ret=%d)\n", pwr, ret);
		return ret ? ret : -EIO;
	}
	ufshcd_set_link_active(hba);

	return ufshcd_dwc_dme_set_attrs(hba, conn_attrs, ARRAY_SIZE(conn_attrs));
}

static int ufs_sun60i_pwr_change_notify(struct ufs_hba *hba,
					enum ufs_notify_change_status stage,
					struct ufs_pa_layer_attr *final_params)
{
	struct ufs_host_params host_cap;
	int ret;

	if (stage != PRE_CHANGE)
		return 0;

	ufshcd_init_host_params(&host_cap);
	host_cap.hs_rx_gear = UFS_HS_G4;
	host_cap.hs_tx_gear = UFS_HS_G4;
	host_cap.hs_rate = PA_HS_MODE_B;

	ret = ufshcd_negotiate_pwr_params(&host_cap, &hba->max_pwr_info.info,
					  final_params);
	if (ret)
		return ret;

	return ufshcd_dme_configure_adapt(hba, final_params->gear_tx,
					  PA_INITIAL_ADAPT);
}

static const struct ufs_hba_variant_ops ufs_hba_sun60i_vops = {
	.name			= "sun60i-ufs",
	.init			= ufs_sun60i_init,
	.exit			= ufs_sun60i_exit,
	.link_startup_notify	= ufs_sun60i_link_startup_notify,
	.pwr_change_notify	= ufs_sun60i_pwr_change_notify,
	.phy_initialization	= ufs_sun60i_phy_init,
	.device_reset		= ufs_sun60i_device_reset,
};

static const struct of_device_id ufs_sun60i_of_match[] = {
	{ .compatible = "allwinner,sun60i-a733-ufs", .data = &ufs_hba_sun60i_vops },
	{ }
};
MODULE_DEVICE_TABLE(of, ufs_sun60i_of_match);

static int ufs_sun60i_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct ufs_hba_variant_ops *vops;
	int err;

	vops = of_device_get_match_data(dev);
	if (!vops)
		return -EINVAL;

	err = ufshcd_pltfrm_init(pdev, vops);
	if (err)
		return dev_err_probe(dev, err, "ufshcd_pltfrm_init failed\n");

	return 0;
}

static void ufs_sun60i_remove(struct platform_device *pdev)
{
	ufshcd_pltfrm_remove(pdev);
}

static const struct dev_pm_ops ufs_sun60i_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(ufshcd_system_suspend, ufshcd_system_resume)
	SET_RUNTIME_PM_OPS(ufshcd_runtime_suspend, ufshcd_runtime_resume, NULL)
	.prepare	 = ufshcd_suspend_prepare,
	.complete	 = ufshcd_resume_complete,
};

static struct platform_driver ufs_sun60i_pltfrm = {
	.probe	= ufs_sun60i_probe,
	.remove	= ufs_sun60i_remove,
	.driver	= {
		.name	= "ufshcd-sun60i",
		.pm	= &ufs_sun60i_pm_ops,
		.of_match_table = ufs_sun60i_of_match,
	},
};

module_platform_driver(ufs_sun60i_pltfrm);

MODULE_AUTHOR("Tim Michals <tcmichals@gmail.com>");
MODULE_DESCRIPTION("Allwinner sun60i (A733) UFS Host Controller driver");
MODULE_LICENSE("GPL");
