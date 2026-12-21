// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A4 system counter and one-shot timer. Register layout and reload
 * sequence documented by the iDroid and apple-n90 Linux ports (Richard
 * Ian Taylor, Alexey Makhalov and Joey Hewitt).
 */
#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/of.h>

#include "timer-of.h"

#define S5L_COUNT_LO	0x00
#define S5L_COUNT_HI	0x04
#define S5L_RELOAD	0x08
#define S5L_CONTROL	0x10
#define S5L_RUN		BIT(0)
#define S5L_UPDATE	BIT(1)

static struct timer_of s5l8930_timer;

static u64 s5l8930_read(struct clocksource *cs)
{
	void __iomem *base = timer_of_base(&s5l8930_timer);
	u32 hi, lo;

	/* The counter can cross a 32-bit boundary between bus reads. */
	do {
		hi = readl_relaxed(base + S5L_COUNT_HI);
		lo = readl_relaxed(base + S5L_COUNT_LO);
	} while (hi != readl_relaxed(base + S5L_COUNT_HI));

	return ((u64)hi << 32) | lo;
}

static int s5l8930_stop(struct clock_event_device *evt)
{
	void __iomem *base = timer_of_base(to_timer_of(evt));

	writel(S5L_UPDATE, base + S5L_CONTROL);
	writel(0, base + S5L_CONTROL);
	return 0;
}

static int s5l8930_next(unsigned long delta, struct clock_event_device *evt)
{
	void __iomem *base = timer_of_base(to_timer_of(evt));

	/* Latch a distant expiry before installing the new deadline. */
	writel(U32_MAX, base + S5L_RELOAD);
	writel(S5L_RUN | S5L_UPDATE, base + S5L_CONTROL);
	writel(delta, base + S5L_RELOAD);
	writel(S5L_RUN, base + S5L_CONTROL);
	return 0;
}

static irqreturn_t s5l8930_interrupt(int irq, void *data)
{
	struct clock_event_device *evt = data;

	s5l8930_stop(evt);
	if (evt->event_handler)
		evt->event_handler(evt);
	return IRQ_HANDLED;
}

static struct timer_of s5l8930_timer = {
	.flags = TIMER_OF_BASE | TIMER_OF_CLOCK | TIMER_OF_IRQ,
	.of_irq.handler = s5l8930_interrupt,
	.clkevt = {
		.rating = 200,
		.features = CLOCK_EVT_FEAT_ONESHOT,
		.set_state_shutdown = s5l8930_stop,
		.set_state_oneshot = s5l8930_stop,
		.set_next_event = s5l8930_next,
	},
};

static struct clocksource s5l8930_counter = {
	.name = "s5l8930",
	.rating = 250,
	.read = s5l8930_read,
	.mask = CLOCKSOURCE_MASK(64),
	.flags = CLOCK_SOURCE_IS_CONTINUOUS,
};

static int __init s5l8930_timer_init(struct device_node *np)
{
	struct timer_of *to = &s5l8930_timer;
	int ret;

	ret = timer_of_init(np, to);
	if (ret)
		return ret;

	s5l8930_stop(&to->clkevt);
	ret = clocksource_register_hz(&s5l8930_counter, timer_of_rate(to));
	if (ret) {
		timer_of_cleanup(to);
		return ret;
	}

	to->clkevt.cpumask = cpumask_of(0);
	clockevents_config_and_register(&to->clkevt, timer_of_rate(to),
					1, 0xf0000000);
	return 0;
}
TIMER_OF_DECLARE(s5l8930, "apple,s5l8930-timer", s5l8930_timer_init);
