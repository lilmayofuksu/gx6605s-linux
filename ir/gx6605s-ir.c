// SPDX-License-Identifier: GPL-2.0
/*
 * NationalChip GX6605S infrared receiver ("IRR", the GX3201-class block).
 *
 * The block runs in its "universal" mode: it times every level of the IR
 * receiver output with a 1 MHz clock and queues one 16-bit entry per level
 * in a 64-entry FIFO (bits 14:0 = duration in us, bit 15 = level, 1 =
 * pulse). TIME_OUT us after the last edge it raises the timeout status and
 * drops the level in progress, so the space after a frame never reaches the
 * FIFO; the driver adds it. The entries go to rc-core as raw pulse/space
 * events, so the kernel's protocol decoders (NEC, RC-5, ...) and keymaps
 * apply. The register sequence follows the vendor eCos driver (gx3201_irr.c,
 * IRR_WORK_UNIVER).
 *
 * Interrupt sources used (measured, the vendor headers only name them; the
 * register the vendor calls the interrupt mask is an enable, 1 = on):
 * THRESHOLD is a level, set while more than FIFO_THRESHOLD entries are
 * queued (a 67-entry NEC frame does not fit the FIFO, so it is drained
 * mid-frame); TIMEOUT ends a frame; OVERFLOW means entries were lost.
 * Without an interrupt in the DT, or with poll=1, the FIFO is polled.
 */
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <media/rc-core.h>

#define DRIVER_NAME	"gx6605s-ir"

#define IRR_CNTL	0x00
#define IRR_DIV		0x04
#define IRR_FILTER	0x10
#define IRR_LEVEL_TIME	0x18
#define IRR_TIME_OUT	0x2c
#define IRR_INT_STATUS	0x30	/* INT_RAW & INT_EN */
#define IRR_INT_EN	0x34	/* 1 = enabled (vendor name: mask) */
#define IRR_INT_RAW	0x38
#define IRR_INT_CLR	0x3c
#define IRR_FIFO_CTRL	0x40
#define IRR_FIFO_DATA	0x4c
#define IRR_VERSION	0x50

#define CNTL_FIFO_RST	BIT(3)
#define CNTL_FILTER_EN	BIT(4)
#define CNTL_REVERSE	BIT(8)
#define CNTL_ENABLE	BIT(9)
#define CNTL_DEFAULT	(CNTL_REVERSE | CNTL_FILTER_EN)	/* mode 0: universal */

#define INT_OVERFLOW	BIT(1)
#define INT_THRESHOLD	BIT(2)
#define INT_TIMEOUT	BIT(4)
#define INT_USED	(INT_OVERFLOW | INT_THRESHOLD | INT_TIMEOUT)
/* the clear register has its own layout */
#define CLR_OVERFLOW	BIT(1)
#define CLR_TIMEOUT	BIT(2)
#define CLR_ALL		GENMASK(2, 0)

#define FIFO_COUNT	GENMASK(6, 0)
#define FIFO_THRESHOLD(n)	((n) << 16)
#define FIFO_LEVEL	BIT(15)
#define FIFO_US		GENMASK(14, 0)

#define IRR_RATE	1000000		/* 1 us per count */
#define IRR_TIMEOUT_US	10000		/* silence that ends a frame */
#define IRR_THRESHOLD	32		/* of 64 entries */
#define STORM_IRQS	2000		/* per second, then fall back to polling */

static bool poll;
module_param(poll, bool, 0444);
MODULE_PARM_DESC(poll, "poll the FIFO instead of using the interrupt");

static unsigned int poll_ms = 10;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "FIFO poll interval in ms when polling (default 10)");

struct gx6605s_ir {
	void __iomem *base;
	struct rc_dev *rc;
	struct device *dev;
	struct delayed_work poll_work;
	spinlock_t lock;		/* FIFO and status registers */
	unsigned int irqs;		/* interrupt-storm guard */
	unsigned long irqs_since;
	bool polling;
};

/* empty the FIFO and handle frame end/overflow; called with ir->lock held */
static void gx6605s_ir_service(struct gx6605s_ir *ir)
{
	struct ir_raw_event ev = {};
	unsigned int n;
	u32 raw, v;

	/* status first: TIMEOUT set means the whole frame is in the FIFO */
	raw = readl(ir->base + IRR_INT_RAW);

	if (raw & INT_OVERFLOW) {
		writel(CNTL_DEFAULT | CNTL_ENABLE | CNTL_FIFO_RST,
		       ir->base + IRR_CNTL);
		writel(CNTL_DEFAULT | CNTL_ENABLE, ir->base + IRR_CNTL);
		writel(CLR_ALL, ir->base + IRR_INT_CLR);
		ir_raw_event_overflow(ir->rc);
		return;
	}

	while ((n = readl(ir->base + IRR_FIFO_CTRL) & FIFO_COUNT)) {
		while (n--) {
			v = readl(ir->base + IRR_FIFO_DATA);
			if (!(v & FIFO_US))	/* zero-length glitch */
				continue;
			ev.pulse = !!(v & FIFO_LEVEL);
			ev.duration = v & FIFO_US;
			ir_raw_event_store_with_filter(ir->rc, &ev);
		}
	}

	if (raw & INT_TIMEOUT) {
		writel(CLR_TIMEOUT, ir->base + IRR_INT_CLR);
		/*
		 * Add the trailing space the block drops. It flushes the last
		 * pulse, still pending in the filter, and being as long as
		 * the timeout it ends the frame (rc-core goes idle); spaces
		 * are ignored while idle, so a repeated timeout is harmless.
		 */
		ev.pulse = false;
		ev.duration = IRR_TIMEOUT_US;
		ir_raw_event_store_with_filter(ir->rc, &ev);
		if (!ir->rc->idle)
			ir_raw_event_set_idle(ir->rc, true);
	}
	ir_raw_event_handle(ir->rc);
}

static irqreturn_t gx6605s_ir_irq(int irq, void *data)
{
	struct gx6605s_ir *ir = data;

	if (!(readl(ir->base + IRR_INT_STATUS) & INT_USED))
		return IRQ_NONE;

	spin_lock(&ir->lock);
	gx6605s_ir_service(ir);

	/* a source that cannot be cleared would hang the box: back off */
	if (time_after(jiffies, ir->irqs_since + HZ)) {
		ir->irqs_since = jiffies;
		ir->irqs = 0;
	}
	if (++ir->irqs > STORM_IRQS && !ir->polling) {
		writel(0, ir->base + IRR_INT_EN);
		ir->polling = true;
		dev_err(ir->dev, "interrupt storm (raw %#x), polling instead\n",
			readl(ir->base + IRR_INT_RAW));
		schedule_delayed_work(&ir->poll_work, 0);
	}
	spin_unlock(&ir->lock);
	return IRQ_HANDLED;
}

static void gx6605s_ir_poll(struct work_struct *work)
{
	struct gx6605s_ir *ir = container_of(to_delayed_work(work),
					     struct gx6605s_ir, poll_work);

	spin_lock_irq(&ir->lock);
	gx6605s_ir_service(ir);
	spin_unlock_irq(&ir->lock);
	schedule_delayed_work(&ir->poll_work,
			      msecs_to_jiffies(max(poll_ms, 1U)));
}

static void gx6605s_ir_hw_init(struct gx6605s_ir *ir, unsigned long rate)
{
	writel(CNTL_DEFAULT, ir->base + IRR_CNTL);
	writel(0, ir->base + IRR_INT_EN);
	writel(DIV_ROUND_CLOSEST(rate, IRR_RATE) - 1, ir->base + IRR_DIV);
	writel(0x1f, ir->base + IRR_FILTER);		/* glitch filter, us */
	writel(0x01d701d9, ir->base + IRR_LEVEL_TIME);	/* vendor default */
	writel(IRR_TIMEOUT_US, ir->base + IRR_TIME_OUT);
	writel(FIFO_THRESHOLD(IRR_THRESHOLD), ir->base + IRR_FIFO_CTRL);
	writel(CNTL_DEFAULT | CNTL_FIFO_RST, ir->base + IRR_CNTL);
	writel(CNTL_DEFAULT, ir->base + IRR_CNTL);
	writel(CLR_ALL, ir->base + IRR_INT_CLR);
	writel(CNTL_DEFAULT | CNTL_ENABLE, ir->base + IRR_CNTL);
}

static void gx6605s_ir_stop(void *data)
{
	struct gx6605s_ir *ir = data;

	writel(0, ir->base + IRR_INT_EN);
	cancel_delayed_work_sync(&ir->poll_work);
	writel(CNTL_DEFAULT, ir->base + IRR_CNTL);
	writel(CLR_ALL, ir->base + IRR_INT_CLR);
}

static int gx6605s_ir_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	unsigned long rate = 27000000;
	struct gx6605s_ir *ir;
	struct clk *clk;
	int irq, ret;

	ir = devm_kzalloc(dev, sizeof(*ir), GFP_KERNEL);
	if (!ir)
		return -ENOMEM;
	ir->dev = dev;
	spin_lock_init(&ir->lock);
	INIT_DELAYED_WORK(&ir->poll_work, gx6605s_ir_poll);

	ir->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ir->base))
		return PTR_ERR(ir->base);

	clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	if (clk && clk_get_rate(clk))
		rate = clk_get_rate(clk);

	ir->rc = devm_rc_allocate_device(dev, RC_DRIVER_IR_RAW);
	if (!ir->rc)
		return -ENOMEM;
	ir->rc->priv = ir;
	ir->rc->device_name = "GX6605S IR receiver";
	ir->rc->input_phys = DRIVER_NAME "/input0";
	ir->rc->input_id.bustype = BUS_HOST;
	ir->rc->driver_name = DRIVER_NAME;
	ir->rc->allowed_protocols = RC_PROTO_BIT_ALL_IR_DECODER;
	ir->rc->map_name = of_get_property(dev->of_node, "linux,rc-map-name",
					   NULL) ?: RC_MAP_EMPTY;
	ir->rc->rx_resolution = 1;
	ir->rc->timeout = IRR_TIMEOUT_US;
	ir->rc->min_timeout = IRR_TIMEOUT_US;
	ir->rc->max_timeout = IRR_TIMEOUT_US;

	ret = devm_rc_register_device(dev, ir->rc);
	if (ret)
		return ret;

	gx6605s_ir_hw_init(ir, rate);
	/* devm unwinds in reverse: IRQ, then this, then the rc device */
	ret = devm_add_action_or_reset(dev, gx6605s_ir_stop, ir);
	if (ret)
		return ret;

	irq = poll ? -ENXIO : platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		ret = devm_request_irq(dev, irq, gx6605s_ir_irq, 0,
				       DRIVER_NAME, ir);
		if (ret)
			return ret;
		writel(INT_USED, ir->base + IRR_INT_EN);
	} else {
		ir->polling = true;
		schedule_delayed_work(&ir->poll_work, 0);
	}

	dev_info(dev, "version %08x, input clock %lu Hz, %s\n",
		 readl(ir->base + IRR_VERSION), rate,
		 ir->polling ? "polled" : "interrupt");
	return 0;
}

static const struct of_device_id gx6605s_ir_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-ir" },
	{ }
};
MODULE_DEVICE_TABLE(of, gx6605s_ir_of_match);

static struct platform_driver gx6605s_ir_driver = {
	.probe = gx6605s_ir_probe,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = gx6605s_ir_of_match,
	},
};
module_platform_driver(gx6605s_ir_driver);

MODULE_DESCRIPTION("NationalChip GX6605S IR receiver");
MODULE_LICENSE("GPL");
