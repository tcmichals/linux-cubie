// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner sun60i (A733) UFS Host Controller driver
 *
 * Copyright (C) 2026 Tim Michals <tcmichals@gmail.com>
 */

#include <linux/clk.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reset.h>

#include <ufs/ufshcd.h>
#include "ufshcd-pltfrm.h"

struct ufs_sun60i_host {
	struct ufs_hba *hba;
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst_ctrl;
	struct reset_control *rst_phy;
	struct reset_control *rst_axi;
	struct reset_control *rst_ahb;
};

static int ufs_sun60i_deassert_resets(struct ufs_sun60i_host *host)
{
	int ret;

	ret = reset_control_deassert(host->rst_ahb);
	if (ret)
		return ret;

	ret = reset_control_deassert(host->rst_axi);
	if (ret)
		goto err_ahb;

	ret = reset_control_deassert(host->rst_phy);
	if (ret)
		goto err_axi;

	ret = reset_control_deassert(host->rst_ctrl);
	if (ret)
		goto err_phy;

	return 0;

err_phy:
	reset_control_assert(host->rst_phy);
err_axi:
	reset_control_assert(host->rst_axi);
err_ahb:
	reset_control_assert(host->rst_ahb);
	return ret;
}

static void ufs_sun60i_assert_resets(struct ufs_sun60i_host *host)
{
	reset_control_assert(host->rst_ctrl);
	reset_control_assert(host->rst_phy);
	reset_control_assert(host->rst_axi);
	reset_control_assert(host->rst_ahb);
}

static int ufs_sun60i_init(struct ufs_hba *hba)
{
	struct device *dev = hba->dev;
	struct ufs_sun60i_host *host;
	int ret;

	host = devm_kzalloc(dev, sizeof(*host), GFP_KERNEL);
	if (!host)
		return -ENOMEM;

	host->hba = hba;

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

	ret = clk_bulk_prepare_enable(host->num_clks, host->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable clocks\n");

	ret = ufs_sun60i_deassert_resets(host);
	if (ret) {
		clk_bulk_disable_unprepare(host->num_clks, host->clks);
		return dev_err_probe(dev, ret, "failed to deassert resets\n");
	}

	ufshcd_set_variant(hba, host);

	return 0;
}

static void ufs_sun60i_exit(struct ufs_hba *hba)
{
	struct ufs_sun60i_host *host = ufshcd_get_variant(hba);

	if (!host)
		return;

	ufs_sun60i_assert_resets(host);
	clk_bulk_disable_unprepare(host->num_clks, host->clks);
}

static int ufs_sun60i_hce_enable_notify(struct ufs_hba *hba,
					enum ufs_notify_change_status status)
{
	/* Hook for SoC-specific HCE / M-PHY bring-up sequencing if required. */
	return 0;
}

static int ufs_sun60i_link_startup_notify(struct ufs_hba *hba,
					  enum ufs_notify_change_status status)
{
	/* Hook for SoC-specific UniPro link startup configuration if required. */
	return 0;
}

static const struct ufs_hba_variant_ops ufs_hba_sun60i_vops = {
	.name			= "sun60i-ufs",
	.init			= ufs_sun60i_init,
	.exit			= ufs_sun60i_exit,
	.hce_enable_notify	= ufs_sun60i_hce_enable_notify,
	.link_startup_notify	= ufs_sun60i_link_startup_notify,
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

	vops = device_get_match_data(dev);
	if (!vops)
		return dev_err_probe(dev, -ENODATA,
				     "ufs_hba_variant_ops not defined\n");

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
	.prepare	= ufshcd_suspend_prepare,
	.complete	= ufshcd_resume_complete,
};

static struct platform_driver ufs_sun60i_pltform = {
	.probe	= ufs_sun60i_probe,
	.remove	= ufs_sun60i_remove,
	.driver	= {
		.name	= "ufshcd-sun60i",
		.pm	= &ufs_sun60i_pm_ops,
		.of_match_table = ufs_sun60i_of_match,
	},
};
module_platform_driver(ufs_sun60i_pltform);

MODULE_AUTHOR("Tim Michals <tcmichals@gmail.com>");
MODULE_DESCRIPTION("Allwinner sun60i UFS Host Controller driver");
MODULE_LICENSE("GPL");
