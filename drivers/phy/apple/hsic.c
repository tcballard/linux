// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple S5L8960X / T7000 HSIC PHY driver
 *
 * Drives the on-SoC HSIC PHY inside the Apple USB complex (used for internal
 * HSIC peripherals such as the cellular baseband on T7000 iPhones and Wi-Fi on
 * S5L8960X iPads).
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#define HSIC_CTL		0x00
#define HSIC_CFG		0x08

/* Exact transitions from AppleS5L8960XUSBHSICPort */
#define HSIC_CTL_RESET		BIT(0)
#define HSIC_CTL_INIT_SET	(BIT(0) | BIT(1))		/* 0x03 */
#define HSIC_CTL_INIT_CLR	(BIT(1) | BIT(2) | BIT(5))	/* 0x26 */
#define HSIC_CTL_OFF_SET	(BIT(0) | BIT(1) | BIT(2))	/* 0x07 */

struct apple_hsic_phy {
	struct device *dev;
	void __iomem *base;
	struct phy *phy;
	bool has_cfg;
	u32 cfg;
};

static int apple_hsic_phy_power_on(struct phy *phy)
{
	struct apple_hsic_phy *hphy = phy_get_drvdata(phy);
	u32 ctl_before, cfg_before, ctl_after, cfg_after;
	int ret;

	ret = pm_runtime_resume_and_get(hphy->dev);
	if (ret < 0)
		return ret;

	ctl_before = readl(hphy->base + HSIC_CTL);
	cfg_before = readl(hphy->base + HSIC_CFG);

	writel(ctl_before | HSIC_CTL_INIT_SET, hphy->base + HSIC_CTL);
	if (hphy->has_cfg)
		writel(hphy->cfg, hphy->base + HSIC_CFG);
	writel(readl(hphy->base + HSIC_CTL) & ~HSIC_CTL_INIT_CLR,
	       hphy->base + HSIC_CTL);
	udelay(20);
	writel(readl(hphy->base + HSIC_CTL) & ~HSIC_CTL_RESET,
	       hphy->base + HSIC_CTL);
	udelay(1000);

	ctl_after = readl(hphy->base + HSIC_CTL);
	cfg_after = readl(hphy->base + HSIC_CFG);

	dev_info(hphy->dev, "HSIC PHY on: ctl %#x->%#x cfg %#x->%#x\n",
		 ctl_before, ctl_after, cfg_before, cfg_after);

	return 0;
}

static int apple_hsic_phy_power_off(struct phy *phy)
{
	struct apple_hsic_phy *hphy = phy_get_drvdata(phy);

	writel(readl(hphy->base + HSIC_CTL) | HSIC_CTL_OFF_SET,
	       hphy->base + HSIC_CTL);
	pm_runtime_put(hphy->dev);

	return 0;
}

static const struct phy_ops apple_hsic_phy_ops = {
	.owner = THIS_MODULE,
	.power_on = apple_hsic_phy_power_on,
	.power_off = apple_hsic_phy_power_off,
};

static int apple_hsic_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct apple_hsic_phy *hphy;
	int ret;

	hphy = devm_kzalloc(dev, sizeof(*hphy), GFP_KERNEL);
	if (!hphy)
		return -ENOMEM;

	hphy->dev = dev;
	hphy->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(hphy->base))
		return PTR_ERR(hphy->base);

	if (!of_property_read_u32(dev->of_node, "apple,hsic-cfg", &hphy->cfg))
		hphy->has_cfg = true;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	hphy->phy = devm_phy_create(dev, NULL, &apple_hsic_phy_ops);
	if (IS_ERR(hphy->phy))
		return PTR_ERR(hphy->phy);

	phy_set_drvdata(hphy->phy, hphy);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id apple_hsic_phy_of_match[] = {
	{ .compatible = "apple,t7000-hsic-phy" },
	{ .compatible = "apple,s5l8960x-hsic-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_hsic_phy_of_match);

static struct platform_driver apple_hsic_phy_driver = {
	.probe = apple_hsic_phy_probe,
	.driver = {
		.name = "phy-apple-hsic",
		.of_match_table = apple_hsic_phy_of_match,
	},
};
module_platform_driver(apple_hsic_phy_driver);

MODULE_DESCRIPTION("Apple S5L8960X/T7000 HSIC PHY driver");
MODULE_LICENSE("Dual MIT/GPL");
