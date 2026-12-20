// SPDX-License-Identifier: GPL-2.0
/*
 * NationalChip GX6605S SPI controller (the boot flash, at 0x302000).
 *
 * A transfer moves 1 to 4 bytes (CR width field), packed big-endian in the
 * TX/RX registers: write TX, set GO, wait for SR bit 0, clear GO, read RX.
 * The controller holds chip select 0 active while CS is forced, so a whole
 * message (command, address, data) is one selection. Single-bit transfers,
 * mode 0, the clock divider left at the boot loader's value. Programming
 * model from the vendor loader's gx_spi.c, as in our U-Boot driver.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define GX_SPI_CR		0x00
#define GX_SPI_SR		0x04
#define GX_SPI_TX		0x08
#define GX_SPI_RX		0x0c

#define CR_DEFAULT		0x8420c002	/* boot loader value: clock, mode, 4-byte width */
#define CR_CSPOL		BIT(10)
#define CR_GO			BIT(12)
#define CR_WIDTH		GENMASK(15, 14)	/* bytes per transfer - 1 */
#define CR_CSFORCE		BIT(16)
#define CR_CSEN			BIT(17)
#define SR_DONE			BIT(0)

#define GX_SPI_TIMEOUT_US	100000

struct gx6605s_spi {
	void __iomem *base;
	u32 cr;			/* shadow of GX_SPI_CR without GO */
};

static void gx6605s_spi_write_cr(struct gx6605s_spi *gs, u32 cr)
{
	gs->cr = cr;
	writel(cr, gs->base + GX_SPI_CR);
}

/* the core passes the line level: low selects the flash */
static void gx6605s_spi_set_cs(struct spi_device *spi, bool level)
{
	struct gx6605s_spi *gs = spi_controller_get_devdata(spi->controller);

	if (level)
		gx6605s_spi_write_cr(gs, gs->cr & ~(CR_CSPOL | CR_CSFORCE | CR_CSEN));
	else
		gx6605s_spi_write_cr(gs, (gs->cr & ~CR_CSPOL) | CR_CSFORCE | CR_CSEN);
}

/* one transfer of the width in gs->cr; returns what was clocked in */
static int gx6605s_spi_word(struct gx6605s_spi *gs, bool send, u32 *val)
{
	u32 sr;
	int ret;

	if (send)
		writel(*val, gs->base + GX_SPI_TX);
	writel(gs->cr | CR_GO, gs->base + GX_SPI_CR);
	ret = readl_poll_timeout_atomic(gs->base + GX_SPI_SR, sr, sr & SR_DONE,
					0, GX_SPI_TIMEOUT_US);
	writel(gs->cr, gs->base + GX_SPI_CR);
	if (ret)
		return ret;
	*val = readl(gs->base + GX_SPI_RX);

	return 0;
}

static int gx6605s_spi_transfer_one(struct spi_controller *ctlr,
				    struct spi_device *spi,
				    struct spi_transfer *t)
{
	struct gx6605s_spi *gs = spi_controller_get_devdata(ctlr);
	const u8 *tx = t->tx_buf;
	u8 *rx = t->rx_buf;
	unsigned int len = t->len;
	unsigned int done = 0;
	int ret;

	while (len) {
		/* whole words where possible; full duplex goes byte by byte */
		unsigned int n = (len >= 4 && !(tx && rx)) ? 4 : 1;
		u32 width = FIELD_PREP(CR_WIDTH, n - 1);
		u32 val = ~0u;

		if ((gs->cr & CR_WIDTH) != width)
			gx6605s_spi_write_cr(gs, (gs->cr & ~CR_WIDTH) | width);
		if (tx)
			val = n == 4 ? get_unaligned_be32(tx) : *tx;
		/* receive only: the controller clocks out the latched TX word */
		ret = gx6605s_spi_word(gs, tx || !rx, &val);
		if (ret) {
			dev_err(&ctlr->dev, "transfer timed out\n");
			return ret;
		}
		if (rx) {
			if (n == 4)
				put_unaligned_be32(val, rx);
			else
				*rx = val;
			rx += n;
		}
		if (tx)
			tx += n;
		len -= n;
		/* polled: a whole-flash read takes seconds */
		done += n;
		if (done >= 4096) {
			done = 0;
			cond_resched();
		}
	}

	return 0;
}

static int gx6605s_spi_probe(struct platform_device *pdev)
{
	struct spi_controller *ctlr;
	struct gx6605s_spi *gs;

	ctlr = devm_spi_alloc_host(&pdev->dev, sizeof(*gs));
	if (!ctlr)
		return -ENOMEM;
	gs = spi_controller_get_devdata(ctlr);
	gs->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gs->base))
		return PTR_ERR(gs->base);
	gx6605s_spi_write_cr(gs, CR_DEFAULT);

	ctlr->dev.of_node = pdev->dev.of_node;
	ctlr->bus_num = -1;
	ctlr->num_chipselect = 1;
	ctlr->mode_bits = 0;			/* mode 0 only */
	ctlr->bits_per_word_mask = SPI_BPW_MASK(8);
	ctlr->set_cs = gx6605s_spi_set_cs;
	ctlr->transfer_one = gx6605s_spi_transfer_one;

	return devm_spi_register_controller(&pdev->dev, ctlr);
}

static const struct of_device_id gx6605s_spi_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, gx6605s_spi_of_match);

static struct platform_driver gx6605s_spi_driver = {
	.probe = gx6605s_spi_probe,
	.driver = {
		.name = "gx6605s-spi",
		.of_match_table = gx6605s_spi_of_match,
	},
};
module_platform_driver(gx6605s_spi_driver);

MODULE_DESCRIPTION("NationalChip GX6605S SPI controller");
MODULE_LICENSE("GPL");
