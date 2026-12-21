// SPDX-License-Identifier: GPL-2.0-only
/* Firmware-configured inputs on Apple's A4. Each pad occupies one word. */
#include <linux/gpio/driver.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

struct s5l8930_gpio {
	struct gpio_chip chip;
	void __iomem *base;
};

static int s5l8930_get(struct gpio_chip *chip, unsigned int offset)
{
	struct s5l8930_gpio *gpio = gpiochip_get_data(chip);

	return readl(gpio->base + offset * sizeof(u32)) & BIT(0);
}

static int s5l8930_get_direction(struct gpio_chip *chip, unsigned int offset)
{
	return GPIO_LINE_DIRECTION_IN;
}

static int s5l8930_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s5l8930_gpio *gpio;

	gpio = devm_kzalloc(dev, sizeof(*gpio), GFP_KERNEL);
	if (!gpio)
		return -ENOMEM;

	gpio->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gpio->base))
		return PTR_ERR(gpio->base);

	/* Only expose inputs left configured by firmware. No mux or IRQ writes. */
	gpio->chip.label = dev_name(dev);
	gpio->chip.parent = dev;
	gpio->chip.base = -1;
	gpio->chip.ngpio = 176;
	gpio->chip.get = s5l8930_get;
	gpio->chip.get_direction = s5l8930_get_direction;

	return devm_gpiochip_add_data(dev, &gpio->chip, gpio);
}

static const struct of_device_id s5l8930_gpio_match[] = {
	{ .compatible = "apple,s5l8930-gpio" },
	{ }
};

static struct platform_driver s5l8930_gpio_driver = {
	.probe = s5l8930_gpio_probe,
	.driver = {
		.name = "s5l8930-gpio",
		.of_match_table = s5l8930_gpio_match,
	},
};
builtin_platform_driver(s5l8930_gpio_driver);
