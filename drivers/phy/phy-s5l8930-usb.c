// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A4 USB2 PHY. The S5L8930 sequence reported by the apple-n90
 * port uses a 0x44 tuning register and does not use the A5 PMGR gates.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>

#define S5L_POWER	0x00
#define S5L_RESET	0x08
#define S5L_MODE	0x1c
#define S5L_TUNE	0x44

static int s5l8930_usb_power_on(struct phy *phy)
{
	void __iomem *base = phy_get_drvdata(phy);
	u32 power = readl(base + S5L_POWER);

	writel(power & ~0x19, base + S5L_POWER);
	usleep_range(10000, 11000);
	writel(0x6, base + S5L_MODE);
	writel(0x733, base + S5L_TUNE);
	usleep_range(10000, 11000);
	writel(1, base + S5L_RESET);
	usleep_range(10000, 11000);
	writel(0, base + S5L_RESET);
	msleep(400);
	return 0;
}

static int s5l8930_usb_power_off(struct phy *phy)
{
	void __iomem *base = phy_get_drvdata(phy);

	writel(0xff, base + S5L_POWER);
	usleep_range(10000, 11000);
	writel(0xff, base + S5L_RESET);
	usleep_range(10000, 11000);
	writel(4, base + S5L_MODE);
	return 0;
}

static const struct phy_ops s5l8930_usb_ops = {
	.power_on = s5l8930_usb_power_on,
	.power_off = s5l8930_usb_power_off,
	.owner = THIS_MODULE,
};

static int s5l8930_usb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	void __iomem *base;
	struct phy *phy;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	phy = devm_phy_create(dev, NULL, &s5l8930_usb_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	phy_set_drvdata(phy, base);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id s5l8930_usb_match[] = {
	{ .compatible = "apple,s5l8930-usb-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5l8930_usb_match);

static struct platform_driver s5l8930_usb_driver = {
	.probe = s5l8930_usb_probe,
	.driver = {
		.name = "s5l8930-usb-phy",
		.of_match_table = s5l8930_usb_match,
	},
};
module_platform_driver(s5l8930_usb_driver);

MODULE_DESCRIPTION("Apple A4 USB2 PHY");
MODULE_LICENSE("GPL");
