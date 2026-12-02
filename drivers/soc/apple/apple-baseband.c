// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple HSIC cellular baseband platform control driver (iPhone 6 / N61, N56)
 *
 * Sequences the Qualcomm MDM9625M (Mav10) baseband PMU power, radio_on pulse,
 * reset line, and HSIC host_ready/hsic_ready handshake pins following the
 * AppleBasebandN61 / AppleBasebandPlatform sequences.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>

static bool auto_on;
module_param(auto_on, bool, 0444);
MODULE_PARM_DESC(auto_on, "Automatically power on the baseband at probe (default: false)");

struct apple_baseband {
	struct device *dev;
	struct mutex lock;

	struct gpio_desc *bb_on;
	struct gpio_desc *bb_rst;
	struct gpio_desc *radio_on;
	struct gpio_desc *reset_det;
	struct gpio_desc *hsic_ready;
	struct gpio_desc *host_ready;
	struct gpio_desc *device_ready;
	struct gpio_desc *coredump;
	struct gpio_desc *backpowering;

	u32 power_cycle_ms;
	u32 radio_on_ms;

	atomic_t reset_det_irqs;
	atomic_t device_ready_irqs;
	bool powered;
};

static int gpio_state_str(struct gpio_desc *gpiod, char *buf, size_t len)
{
	int dir, val;

	if (!gpiod)
		return scnprintf(buf, len, "absent");

	dir = gpiod_get_direction(gpiod);
	val = gpiod_get_value_cansleep(gpiod);
	return scnprintf(buf, len, "%s=%d",
			 dir == 0 ? "out" : (dir == 1 ? "in" : "err"),
			 val);
}

static void apple_baseband_log_state(struct apple_baseband *bb, const char *tag)
{
	char s_on[16], s_rst[16], s_ron[16], s_rdet[16];
	char s_hr[16], s_host[16], s_dev[16], s_cd[16];

	gpio_state_str(bb->bb_on, s_on, sizeof(s_on));
	gpio_state_str(bb->bb_rst, s_rst, sizeof(s_rst));
	gpio_state_str(bb->radio_on, s_ron, sizeof(s_ron));
	gpio_state_str(bb->reset_det, s_rdet, sizeof(s_rdet));
	gpio_state_str(bb->hsic_ready, s_hr, sizeof(s_hr));
	gpio_state_str(bb->host_ready, s_host, sizeof(s_host));
	gpio_state_str(bb->device_ready, s_dev, sizeof(s_dev));
	gpio_state_str(bb->coredump, s_cd, sizeof(s_cd));

	dev_info(bb->dev,
		 "%s: bb_on(%s) bb_rst(%s) radio_on(%s) reset_det(%s) hsic_ready(%s) host_ready(%s) device_ready(%s) coredump(%s)\n",
		 tag, s_on, s_rst, s_ron, s_rdet, s_hr, s_host, s_dev, s_cd);
}

static irqreturn_t apple_baseband_reset_det_irq(int irq, void *data)
{
	struct apple_baseband *bb = data;
	int val = gpiod_get_value_cansleep(bb->reset_det);

	atomic_inc(&bb->reset_det_irqs);
	dev_info(bb->dev, "reset_det IRQ #%d: %s (val=%d)\n",
		 atomic_read(&bb->reset_det_irqs),
		 val ? "baseband in reset" : "radio alive", val);
	return IRQ_HANDLED;
}

static irqreturn_t apple_baseband_device_ready_irq(int irq, void *data)
{
	struct apple_baseband *bb = data;
	int val = gpiod_get_value_cansleep(bb->device_ready);

	atomic_inc(&bb->device_ready_irqs);
	dev_info(bb->dev, "device_ready IRQ #%d: val=%d\n",
		 atomic_read(&bb->device_ready_irqs), val);
	return IRQ_HANDLED;
}

static void apple_baseband_quiesce_pins(struct apple_baseband *bb)
{
	if (bb->coredump)
		gpiod_direction_input(bb->coredump);
	if (bb->backpowering)
		gpiod_direction_input(bb->backpowering);
}

/*
 * AppleBasebandN61 cold power-on sequence:
 * 1. Assert bb_on (PMIC GPIO 2 HIGH) to enable BBPMU
 * 2. Ensure bb_rst is released (inactive)
 * 3. Wait 100 ms, then pulse radio_on asserted (LOW) for radio_on_ms (500 ms)
 * 4. Release radio_on (high-Z / inactive)
 * 5. Raise hsic_ready and host_ready so the MDM9625M enumerates over EHCI2
 */
static int apple_baseband_power_on_locked(struct apple_baseband *bb)
{
	dev_info(bb->dev, "powering on baseband (radio_on=%u ms)\n",
		 bb->radio_on_ms);

	apple_baseband_quiesce_pins(bb);

	if (bb->bb_on)
		gpiod_direction_output(bb->bb_on, 1);

	if (bb->bb_rst)
		gpiod_direction_output(bb->bb_rst, 0);

	msleep(100);

	if (bb->radio_on) {
		gpiod_direction_output(bb->radio_on, 1);
		msleep(bb->radio_on_ms);
		gpiod_set_value_cansleep(bb->radio_on, 0);
	}

	msleep(100);

	if (bb->hsic_ready)
		gpiod_direction_output(bb->hsic_ready, 1);
	if (bb->host_ready)
		gpiod_direction_output(bb->host_ready, 1);

	bb->powered = true;
	apple_baseband_log_state(bb, "after power_on");
	return 0;
}

/*
 * AppleBasebandN61::powerCycleModemGated sequence:
 * Drop host_ready/hsic_ready, assert radio_on, drop bb_on for power_cycle_ms
 * (250 ms), restore bb_on, release radio_on, then raise hsic_ready/host_ready.
 */
static int apple_baseband_power_cycle_locked(struct apple_baseband *bb)
{
	dev_info(bb->dev, "power-cycling baseband (off=%u ms)\n",
		 bb->power_cycle_ms);

	if (bb->host_ready)
		gpiod_direction_output(bb->host_ready, 0);
	if (bb->hsic_ready)
		gpiod_direction_output(bb->hsic_ready, 0);

	apple_baseband_quiesce_pins(bb);

	if (bb->radio_on)
		gpiod_direction_output(bb->radio_on, 1);

	if (bb->bb_on)
		gpiod_direction_output(bb->bb_on, 0);

	msleep(bb->power_cycle_ms);

	if (bb->bb_on)
		gpiod_set_value_cansleep(bb->bb_on, 1);

	if (bb->radio_on)
		gpiod_set_value_cansleep(bb->radio_on, 0);

	msleep(100);

	if (bb->hsic_ready)
		gpiod_set_value_cansleep(bb->hsic_ready, 1);
	if (bb->host_ready)
		gpiod_set_value_cansleep(bb->host_ready, 1);

	bb->powered = true;
	apple_baseband_log_state(bb, "after power_cycle");
	return 0;
}

static int apple_baseband_power_off_locked(struct apple_baseband *bb)
{
	dev_info(bb->dev, "powering off baseband\n");

	if (bb->host_ready)
		gpiod_direction_output(bb->host_ready, 0);
	if (bb->hsic_ready)
		gpiod_direction_output(bb->hsic_ready, 0);
	if (bb->radio_on)
		gpiod_direction_output(bb->radio_on, 0);
	if (bb->bb_on)
		gpiod_direction_output(bb->bb_on, 0);

	bb->powered = false;
	apple_baseband_log_state(bb, "after power_off");
	return 0;
}

static int apple_baseband_reset_locked(struct apple_baseband *bb)
{
	if (!bb->bb_rst)
		return -ENODEV;

	dev_info(bb->dev, "pulsing bb_rst (200 ms)\n");
	gpiod_direction_output(bb->bb_rst, 1);
	msleep(200);
	gpiod_set_value_cansleep(bb->bb_rst, 0);
	apple_baseband_log_state(bb, "after reset");
	return 0;
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct apple_baseband *bb = dev_get_drvdata(dev);
	char s_on[16], s_rst[16], s_ron[16], s_rdet[16];
	char s_hr[16], s_host[16], s_dev[16], s_cd[16];

	mutex_lock(&bb->lock);
	gpio_state_str(bb->bb_on, s_on, sizeof(s_on));
	gpio_state_str(bb->bb_rst, s_rst, sizeof(s_rst));
	gpio_state_str(bb->radio_on, s_ron, sizeof(s_ron));
	gpio_state_str(bb->reset_det, s_rdet, sizeof(s_rdet));
	gpio_state_str(bb->hsic_ready, s_hr, sizeof(s_hr));
	gpio_state_str(bb->host_ready, s_host, sizeof(s_host));
	gpio_state_str(bb->device_ready, s_dev, sizeof(s_dev));
	gpio_state_str(bb->coredump, s_cd, sizeof(s_cd));
	mutex_unlock(&bb->lock);

	return sysfs_emit(buf,
			  "powered=%u\n"
			  "bb_on=%s\n"
			  "bb_rst=%s\n"
			  "radio_on=%s\n"
			  "reset_det=%s (irqs=%d)\n"
			  "hsic_ready=%s\n"
			  "host_ready=%s\n"
			  "device_ready=%s (irqs=%d)\n"
			  "coredump=%s\n",
			  bb->powered, s_on, s_rst, s_ron,
			  s_rdet, atomic_read(&bb->reset_det_irqs),
			  s_hr, s_host,
			  s_dev, atomic_read(&bb->device_ready_irqs),
			  s_cd);
}
static DEVICE_ATTR_RO(status);

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct apple_baseband *bb = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&bb->lock);
	if (sysfs_streq(buf, "on"))
		ret = apple_baseband_power_on_locked(bb);
	else if (sysfs_streq(buf, "off"))
		ret = apple_baseband_power_off_locked(bb);
	else if (sysfs_streq(buf, "cycle"))
		ret = apple_baseband_power_cycle_locked(bb);
	else if (sysfs_streq(buf, "reset"))
		ret = apple_baseband_reset_locked(bb);
	else
		ret = -EINVAL;
	mutex_unlock(&bb->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(control);

static ssize_t host_ready_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct apple_baseband *bb = dev_get_drvdata(dev);
	bool val;
	int ret;

	if (!bb->host_ready)
		return -ENODEV;
	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	mutex_lock(&bb->lock);
	gpiod_direction_output(bb->host_ready, val);
	mutex_unlock(&bb->lock);
	dev_info(dev, "host_ready=%u\n", val);
	return count;
}
static DEVICE_ATTR_WO(host_ready);

static ssize_t hsic_ready_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct apple_baseband *bb = dev_get_drvdata(dev);
	bool val;
	int ret;

	if (!bb->hsic_ready)
		return -ENODEV;
	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	mutex_lock(&bb->lock);
	gpiod_direction_output(bb->hsic_ready, val);
	mutex_unlock(&bb->lock);
	dev_info(dev, "hsic_ready=%u\n", val);
	return count;
}
static DEVICE_ATTR_WO(hsic_ready);

static struct attribute *apple_baseband_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_control.attr,
	&dev_attr_host_ready.attr,
	&dev_attr_hsic_ready.attr,
	NULL,
};
ATTRIBUTE_GROUPS(apple_baseband);

static int apple_baseband_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_baseband *bb;
	int irq, ret;

	bb = devm_kzalloc(dev, sizeof(*bb), GFP_KERNEL);
	if (!bb)
		return -ENOMEM;

	bb->dev = dev;
	mutex_init(&bb->lock);
	bb->power_cycle_ms = 250;
	bb->radio_on_ms = 500;
	of_property_read_u32(dev->of_node, "apple,power-cycle-ms",
			     &bb->power_cycle_ms);
	of_property_read_u32(dev->of_node, "apple,radio-on-ms",
			     &bb->radio_on_ms);

	/* Acquire every pin ASIS first so we observe and log iBoot's state. */
	bb->bb_on = devm_gpiod_get_optional(dev, "bb-on", GPIOD_ASIS);
	if (IS_ERR(bb->bb_on))
		return dev_err_probe(dev, PTR_ERR(bb->bb_on), "bb-on gpio\n");

	bb->bb_rst = devm_gpiod_get_optional(dev, "bb-rst", GPIOD_ASIS);
	if (IS_ERR(bb->bb_rst))
		return dev_err_probe(dev, PTR_ERR(bb->bb_rst), "bb-rst gpio\n");

	bb->radio_on = devm_gpiod_get_optional(dev, "radio-on", GPIOD_ASIS);
	if (IS_ERR(bb->radio_on))
		return dev_err_probe(dev, PTR_ERR(bb->radio_on), "radio-on gpio\n");

	bb->reset_det = devm_gpiod_get_optional(dev, "reset-det", GPIOD_IN);
	if (IS_ERR(bb->reset_det))
		return dev_err_probe(dev, PTR_ERR(bb->reset_det), "reset-det gpio\n");

	bb->hsic_ready = devm_gpiod_get_optional(dev, "hsic-ready", GPIOD_ASIS);
	if (IS_ERR(bb->hsic_ready))
		return dev_err_probe(dev, PTR_ERR(bb->hsic_ready), "hsic-ready gpio\n");

	bb->host_ready = devm_gpiod_get_optional(dev, "host-ready", GPIOD_ASIS);
	if (IS_ERR(bb->host_ready))
		return dev_err_probe(dev, PTR_ERR(bb->host_ready), "host-ready gpio\n");

	bb->device_ready = devm_gpiod_get_optional(dev, "device-ready", GPIOD_IN);
	if (IS_ERR(bb->device_ready))
		return dev_err_probe(dev, PTR_ERR(bb->device_ready), "device-ready gpio\n");

	bb->coredump = devm_gpiod_get_optional(dev, "coredump", GPIOD_ASIS);
	if (IS_ERR(bb->coredump))
		return dev_err_probe(dev, PTR_ERR(bb->coredump), "coredump gpio\n");

	bb->backpowering = devm_gpiod_get_optional(dev, "backpowering", GPIOD_ASIS);
	if (IS_ERR(bb->backpowering))
		return dev_err_probe(dev, PTR_ERR(bb->backpowering), "backpowering gpio\n");

	platform_set_drvdata(pdev, bb);
	apple_baseband_log_state(bb, "initial (iBoot)");

	if (bb->reset_det) {
		irq = gpiod_to_irq(bb->reset_det);
		if (irq > 0) {
			ret = devm_request_threaded_irq(dev, irq, NULL,
							apple_baseband_reset_det_irq,
							IRQF_TRIGGER_RISING |
							IRQF_TRIGGER_FALLING |
							IRQF_ONESHOT,
							"bb-reset-det", bb);
			if (ret)
				dev_warn(dev, "reset_det irq failed: %d\n", ret);
		}
	}

	if (bb->device_ready) {
		irq = gpiod_to_irq(bb->device_ready);
		if (irq > 0) {
			ret = devm_request_threaded_irq(dev, irq, NULL,
							apple_baseband_device_ready_irq,
							IRQF_TRIGGER_RISING |
							IRQF_TRIGGER_FALLING |
							IRQF_ONESHOT,
							"bb-device-ready", bb);
			if (ret)
				dev_warn(dev, "device_ready irq failed: %d\n", ret);
		}
	}

	if (auto_on) {
		mutex_lock(&bb->lock);
		apple_baseband_power_on_locked(bb);
		mutex_unlock(&bb->lock);
	}

	return 0;
}

static const struct of_device_id apple_baseband_of_match[] = {
	{ .compatible = "apple,n61-baseband" },
	{ .compatible = "apple,n41-baseband" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_baseband_of_match);

static struct platform_driver apple_baseband_driver = {
	.probe = apple_baseband_probe,
	.driver = {
		.name = "apple-baseband",
		.of_match_table = apple_baseband_of_match,
		.dev_groups = apple_baseband_groups,
	},
};
module_platform_driver(apple_baseband_driver);

MODULE_DESCRIPTION("Apple HSIC cellular baseband platform control driver");
MODULE_LICENSE("Dual MIT/GPL");
