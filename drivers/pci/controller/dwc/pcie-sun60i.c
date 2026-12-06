// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner sun60i (A733) PCIe Gen 3 Root Complex driver
 *
 * Copyright (C) 2026 Tim Michals <tcmichals@gmail.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>

#include "pcie-designware.h"

/* Allwinner sun60i (A733) PCIe v300 user-defined wrapper registers */
#define PCIE_USER_DEFINED_OFF		0x400000
#define PCIE_LTSSM_CTRL			0xc00
#define PCIE_LINK_TRAINING		BIT(0)
#define DEVICE_TYPE_MASK		GENMASK(7, 4)
#define DEVICE_TYPE_RC			BIT(6)
#define PCIE_INT_ENABLE_CLR		0xe04
#define PCIE_LINK_INT_EN		(BIT(0) | BIT(1))
#define PCIE_LINK_STAT			0xe0c
#define RDLH_LINK_UP			BIT(1)
#define SMLH_LINK_UP			BIT(0)
#define SUN60I_PCIE_SLV_CLK_HZ		400000000UL

struct sun60i_pcie {
	struct dw_pcie pci;
	void __iomem *app_base;
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst;
	struct phy *phy;
	struct gpio_desc *perst_gpio;
	struct regulator *vpcie3v3;
};

#define to_sun60i_pcie(x)	container_of((x), struct sun60i_pcie, pci)

static bool sun60i_pcie_link_up(struct dw_pcie *pci)
{
	struct sun60i_pcie *pcie = to_sun60i_pcie(pci);
	u32 val;

	if (pcie->app_base) {
		val = readl(pcie->app_base + PCIE_LINK_STAT);
		return (val & (RDLH_LINK_UP | SMLH_LINK_UP)) ==
		       (RDLH_LINK_UP | SMLH_LINK_UP);
	}

	val = dw_pcie_readl_dbi(pci, PCIE_PORT_DEBUG1);
	return (val & PCIE_PORT_DEBUG1_LINK_UP) &&
	       !(val & PCIE_PORT_DEBUG1_LINK_IN_TRAINING);
}

static int sun60i_pcie_start_link(struct dw_pcie *pci)
{
	struct sun60i_pcie *pcie = to_sun60i_pcie(pci);
	u32 val;

	if (pcie->perst_gpio) {
		/* T_PVPERL: wait 100 ms for power/refclk before deasserting PERST# */
		msleep(100);
		gpiod_set_value_cansleep(pcie->perst_gpio, 0);
	}

	if (pcie->app_base) {
		val = readl(pcie->app_base + PCIE_LTSSM_CTRL);
		val |= PCIE_LINK_TRAINING;
		writel(val, pcie->app_base + PCIE_LTSSM_CTRL);
	}

	return 0;
}

static void sun60i_pcie_stop_link(struct dw_pcie *pci)
{
	struct sun60i_pcie *pcie = to_sun60i_pcie(pci);
	u32 val;

	if (pcie->app_base) {
		val = readl(pcie->app_base + PCIE_LTSSM_CTRL);
		val &= ~PCIE_LINK_TRAINING;
		writel(val, pcie->app_base + PCIE_LTSSM_CTRL);
	}

	if (pcie->perst_gpio)
		gpiod_set_value_cansleep(pcie->perst_gpio, 1);
}

static int sun60i_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct sun60i_pcie *pcie = to_sun60i_pcie(pci);
	struct device *dev = pci->dev;
	int ret;

	if (pcie->perst_gpio)
		gpiod_set_value_cansleep(pcie->perst_gpio, 1);

	if (pcie->vpcie3v3) {
		ret = regulator_enable(pcie->vpcie3v3);
		if (ret) {
			dev_err(dev, "failed to enable vpcie3v3 supply: %d\n", ret);
			return ret;
		}
	}

	for (int i = 0; i < pcie->num_clks; i++) {
		if (!strcmp(pcie->clks[i].id, "axi_slv"))
			clk_set_rate(pcie->clks[i].clk, SUN60I_PCIE_SLV_CLK_HZ);
	}

	ret = clk_bulk_prepare_enable(pcie->num_clks, pcie->clks);
	if (ret) {
		dev_err(dev, "failed to enable clocks: %d\n", ret);
		goto err_regulator;
	}

	ret = reset_control_deassert(pcie->rst);
	if (ret) {
		dev_err(dev, "failed to deassert resets: %d\n", ret);
		goto err_clks;
	}

	ret = phy_init(pcie->phy);
	if (ret) {
		dev_err(dev, "failed to initialize phy: %d\n", ret);
		goto err_reset;
	}

	ret = phy_power_on(pcie->phy);
	if (ret) {
		dev_err(dev, "failed to power on phy: %d\n", ret);
		goto err_phy_init;
	}

	if (pci->dbi_base) {
		u32 val;

		pcie->app_base = pci->dbi_base + PCIE_USER_DEFINED_OFF;
		val = readl(pcie->app_base + PCIE_LTSSM_CTRL);
		val = (val & ~DEVICE_TYPE_MASK) | DEVICE_TYPE_RC;
		writel(val, pcie->app_base + PCIE_LTSSM_CTRL);

		val = readl(pcie->app_base + PCIE_INT_ENABLE_CLR);
		val |= PCIE_LINK_INT_EN;
		writel(val, pcie->app_base + PCIE_INT_ENABLE_CLR);
	}

	return 0;

err_phy_init:
	phy_exit(pcie->phy);
err_reset:
	reset_control_assert(pcie->rst);
err_clks:
	clk_bulk_disable_unprepare(pcie->num_clks, pcie->clks);
err_regulator:
	if (pcie->vpcie3v3)
		regulator_disable(pcie->vpcie3v3);
	return ret;
}

static void sun60i_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct sun60i_pcie *pcie = to_sun60i_pcie(pci);

	if (pcie->perst_gpio)
		gpiod_set_value_cansleep(pcie->perst_gpio, 1);

	phy_power_off(pcie->phy);
	phy_exit(pcie->phy);
	reset_control_assert(pcie->rst);
	clk_bulk_disable_unprepare(pcie->num_clks, pcie->clks);

	if (pcie->vpcie3v3)
		regulator_disable(pcie->vpcie3v3);
}

static const struct dw_pcie_ops sun60i_dw_pcie_ops = {
	.start_link	= sun60i_pcie_start_link,
	.stop_link	= sun60i_pcie_stop_link,
	.link_up	= sun60i_pcie_link_up,
};

static const struct dw_pcie_host_ops sun60i_pcie_host_ops = {
	.init		= sun60i_pcie_host_init,
	.deinit		= sun60i_pcie_host_deinit,
};

static int sun60i_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sun60i_pcie *pcie;
	struct dw_pcie_rp *pp;
	int ret;

	pcie = devm_kzalloc(dev, sizeof(*pcie), GFP_KERNEL);
	if (!pcie)
		return -ENOMEM;

	pcie->pci.dev = dev;
	pcie->pci.ops = &sun60i_dw_pcie_ops;

	pcie->num_clks = devm_clk_bulk_get_all(dev, &pcie->clks);
	if (pcie->num_clks < 0)
		return dev_err_probe(dev, pcie->num_clks,
				     "failed to get clocks\n");

	pcie->rst = devm_reset_control_array_get_optional_exclusive(dev);
	if (IS_ERR(pcie->rst))
		return dev_err_probe(dev, PTR_ERR(pcie->rst),
				     "failed to get resets\n");

	pcie->phy = devm_phy_optional_get(dev, "pcie-phy");
	if (IS_ERR(pcie->phy))
		return dev_err_probe(dev, PTR_ERR(pcie->phy),
				     "failed to get phy\n");

	pcie->perst_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(pcie->perst_gpio))
		return dev_err_probe(dev, PTR_ERR(pcie->perst_gpio),
				     "failed to get reset gpio\n");

	pcie->vpcie3v3 = devm_regulator_get_optional(dev, "vpcie3v3");
	if (IS_ERR(pcie->vpcie3v3)) {
		if (PTR_ERR(pcie->vpcie3v3) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(pcie->vpcie3v3),
					     "failed to get vpcie3v3 supply\n");
		pcie->vpcie3v3 = NULL;
	}

	platform_set_drvdata(pdev, pcie);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	pp = &pcie->pci.pp;
	pp->ops = &sun60i_pcie_host_ops;

	ret = dw_pcie_host_init(pp);
	if (ret) {
		pm_runtime_put_sync(dev);
		return dev_err_probe(dev, ret, "failed to initialize host\n");
	}

	return 0;
}

static void sun60i_pcie_remove(struct platform_device *pdev)
{
	struct sun60i_pcie *pcie = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&pcie->pci.pp);
	pm_runtime_put_sync(&pdev->dev);
}

static const struct of_device_id sun60i_pcie_of_match[] = {
	{ .compatible = "allwinner,sun60i-a733-pcie" },
	{ }
};
MODULE_DEVICE_TABLE(of, sun60i_pcie_of_match);

static struct platform_driver sun60i_pcie_driver = {
	.probe	= sun60i_pcie_probe,
	.remove	= sun60i_pcie_remove,
	.driver	= {
		.name	= "sun60i-pcie",
		.of_match_table = sun60i_pcie_of_match,
	},
};
module_platform_driver(sun60i_pcie_driver);

MODULE_AUTHOR("Tim Michals <tcmichals@gmail.com>");
MODULE_DESCRIPTION("Allwinner sun60i PCIe Gen 3 Root Complex driver");
MODULE_LICENSE("GPL");
