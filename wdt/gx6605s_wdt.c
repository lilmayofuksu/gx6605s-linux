// SPDX-License-Identifier: GPL-2.0
/*
 * NationalChip GX6605S watchdog (also the SoC's only reset path).
 *
 * Registers (vendor gxloader rtc.c wdt_reboot(), xboot wdt-gx6605s.c):
 *   CTRL  0x00  bit 0 enable, bit 1 reset the chip on timeout
 *   MATCH 0x04  [31:16] clock divider (input / tick - 1),
 *               [15:0]  counter start value: the counter runs up from here
 *                       and fires at the 16-bit overflow, so it holds
 *                       0x10000 - timeout_in_ticks
 *   COUNT 0x08  current count
 *   WSR   0x0C  feed: write 0x5555 then 0xAAAA into the low half
 * With a 1 kHz tick from the 27 MHz oscillator the longest timeout is 65 s.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/watchdog.h>

#define WDT_CTRL		0x00
#define WDT_MATCH		0x04
#define WDT_COUNT		0x08
#define WDT_WSR			0x0c

#define WDT_CTRL_ENABLE		BIT(0)
#define WDT_CTRL_RESET		BIT(1)

#define WDT_TICK_HZ		1000
#define WDT_MAX_TIMEOUT		65	/* s: 16-bit counter at 1 kHz */
#define WDT_DEFAULT_TIMEOUT	30
#define WDT_DEFAULT_CLK		27000000

static bool nowayout = WATCHDOG_NOWAYOUT;
module_param(nowayout, bool, 0);
MODULE_PARM_DESC(nowayout, "Watchdog cannot be stopped once started");

struct gx6605s_wdt {
	struct watchdog_device wdd;
	void __iomem *base;
	u32 div;
};

static void gx6605s_wdt_feed(struct gx6605s_wdt *w)
{
	u32 hi = readl(w->base + WDT_WSR) & 0xffff0000;

	writel(hi | 0x5555, w->base + WDT_WSR);
	writel(hi | 0xaaaa, w->base + WDT_WSR);
}

static void gx6605s_wdt_load(struct gx6605s_wdt *w, u32 ticks)
{
	writel((w->div << 16) | (0x10000 - ticks), w->base + WDT_MATCH);
}

static int gx6605s_wdt_start(struct watchdog_device *wdd)
{
	struct gx6605s_wdt *w = watchdog_get_drvdata(wdd);

	writel(0, w->base + WDT_CTRL);
	gx6605s_wdt_load(w, wdd->timeout * WDT_TICK_HZ);
	gx6605s_wdt_feed(w);
	writel(WDT_CTRL_ENABLE | WDT_CTRL_RESET, w->base + WDT_CTRL);
	return 0;
}

static int gx6605s_wdt_stop(struct watchdog_device *wdd)
{
	struct gx6605s_wdt *w = watchdog_get_drvdata(wdd);

	writel(0, w->base + WDT_CTRL);
	return 0;
}

static int gx6605s_wdt_ping(struct watchdog_device *wdd)
{
	gx6605s_wdt_feed(watchdog_get_drvdata(wdd));
	return 0;
}

static int gx6605s_wdt_set_timeout(struct watchdog_device *wdd, unsigned int t)
{
	wdd->timeout = t;
	if (watchdog_active(wdd))
		gx6605s_wdt_start(wdd);
	return 0;
}

static int gx6605s_wdt_restart(struct watchdog_device *wdd, unsigned long action, void *data)
{
	struct gx6605s_wdt *w = watchdog_get_drvdata(wdd);

	/* the loader's "reboot" command: 10 ticks, then reset */
	writel(0, w->base + WDT_CTRL);
	gx6605s_wdt_load(w, 10);
	gx6605s_wdt_feed(w);
	writel(WDT_CTRL_ENABLE | WDT_CTRL_RESET, w->base + WDT_CTRL);
	mdelay(1000);
	return 0;
}

static const struct watchdog_info gx6605s_wdt_info = {
	.options	= WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE,
	.identity	= "GX6605S watchdog",
};

static const struct watchdog_ops gx6605s_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= gx6605s_wdt_start,
	.stop		= gx6605s_wdt_stop,
	.ping		= gx6605s_wdt_ping,
	.set_timeout	= gx6605s_wdt_set_timeout,
	.restart	= gx6605s_wdt_restart,
};

static int gx6605s_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gx6605s_wdt *w;
	unsigned long rate = WDT_DEFAULT_CLK;
	struct clk *clk;
	int ret;

	w = devm_kzalloc(dev, sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	w->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(w->base))
		return PTR_ERR(w->base);

	clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	if (clk)
		rate = clk_get_rate(clk);
	w->div = rate / WDT_TICK_HZ - 1;

	w->wdd.info = &gx6605s_wdt_info;
	w->wdd.ops = &gx6605s_wdt_ops;
	w->wdd.min_timeout = 1;
	w->wdd.max_timeout = WDT_MAX_TIMEOUT;
	w->wdd.timeout = WDT_DEFAULT_TIMEOUT;
	w->wdd.parent = dev;
	watchdog_set_drvdata(&w->wdd, w);
	watchdog_init_timeout(&w->wdd, 0, dev);
	watchdog_set_nowayout(&w->wdd, nowayout);
	watchdog_set_restart_priority(&w->wdd, 128);
	watchdog_stop_on_unregister(&w->wdd);

	if (readl(w->base + WDT_CTRL) & WDT_CTRL_ENABLE) {
		/* left running by the boot loader: keep it fed until userspace opens it */
		gx6605s_wdt_start(&w->wdd);
		set_bit(WDOG_HW_RUNNING, &w->wdd.status);
	}

	ret = devm_watchdog_register_device(dev, &w->wdd);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, w);
	dev_info(dev, "timeout %u s (max %u s), restart handler registered\n",
		 w->wdd.timeout, WDT_MAX_TIMEOUT);
	return 0;
}

static const struct of_device_id gx6605s_wdt_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-wdt" },
	{ }
};
MODULE_DEVICE_TABLE(of, gx6605s_wdt_of_match);

static struct platform_driver gx6605s_wdt_driver = {
	.probe = gx6605s_wdt_probe,
	.driver = {
		.name = "gx6605s-wdt",
		.of_match_table = gx6605s_wdt_of_match,
	},
};
module_platform_driver(gx6605s_wdt_driver);

MODULE_DESCRIPTION("NationalChip GX6605S watchdog");
MODULE_LICENSE("GPL");
