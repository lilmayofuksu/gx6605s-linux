// SPDX-License-Identifier: GPL-2.0-only
/*
 * FD650 4-digit 7-segment LED controller on a bit-banged 2-wire bus
 *
 * The Fuda Hisi FD650 (and the TM1650-like parts it copies) talks over an
 * I2C-like 2-wire bus where the first byte is a command instead of an
 * address: 0x48 system parameters, 0x68/0x6a/0x6c/0x6e digits 0-3, 0x4f key
 * read, each followed by one data byte. The NationalChip GX6605S set-top box
 * this was written for has one on its front-panel board (FD650B-S), wired to
 * two SoC GPIOs; the decimal-point bits of digits 1-3 drive the clock colon,
 * a red and a green LED.
 *
 * The digits are an auxdisplay line display ("message" in sysfs, scrolling
 * longer text); decimal points named by child nodes (reg = digit) are LEDs,
 * honouring default-state = "on". Key scanning is not supported.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/leds.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#include "line-display.h"

#define FD650_CMD_SYSTEM	0x48
#define  FD650_SYS_ON		BIT(0)
#define FD650_CMD_DIGIT(n)	(0x68 + 2 * (n))
#define FD650_DIGITS		4
#define FD650_DP		BIT(7)
#define FD650_HALF_BIT_US	5

struct fd650;

struct fd650_led {
	struct led_classdev	cdev;
	struct fd650		*fd;
	unsigned int		digit;
};

struct fd650 {
	struct device		*dev;
	struct gpio_desc	*clk;
	struct gpio_desc	*dat;		/* open drain */
	struct mutex		lock;		/* bus, dp, dead */
	struct linedisp		linedisp;
	struct work_struct	work;
	u8			dp;		/* decimal points, bit n = digit n */
	bool			dead;
	unsigned int		nleds;
	struct fd650_led	leds[FD650_DIGITS];
};

static void fd650_delay(void)
{
	udelay(FD650_HALF_BIT_US);
}

static void fd650_start(struct fd650 *fd)
{
	gpiod_set_value_cansleep(fd->dat, 1);
	gpiod_set_value_cansleep(fd->clk, 1);
	fd650_delay();
	gpiod_set_value_cansleep(fd->dat, 0);
	fd650_delay();
	gpiod_set_value_cansleep(fd->clk, 0);
	fd650_delay();
}

static void fd650_stop(struct fd650 *fd)
{
	gpiod_set_value_cansleep(fd->dat, 0);
	fd650_delay();
	gpiod_set_value_cansleep(fd->clk, 1);
	fd650_delay();
	gpiod_set_value_cansleep(fd->dat, 1);
	fd650_delay();
}

/* MSB first; true if the FD650 pulled the data line low for the ACK */
static bool fd650_write_byte(struct fd650 *fd, u8 v)
{
	bool ack;
	int i;

	for (i = 7; i >= 0; i--) {
		gpiod_set_value_cansleep(fd->dat, (v >> i) & 1);
		fd650_delay();
		gpiod_set_value_cansleep(fd->clk, 1);
		fd650_delay();
		gpiod_set_value_cansleep(fd->clk, 0);
	}
	gpiod_set_value_cansleep(fd->dat, 1);	/* release the line */
	fd650_delay();
	gpiod_set_value_cansleep(fd->clk, 1);
	fd650_delay();
	ack = !gpiod_get_value_cansleep(fd->dat);
	gpiod_set_value_cansleep(fd->clk, 0);
	fd650_delay();
	return ack;
}

static int fd650_command(struct fd650 *fd, u8 cmd, u8 data)
{
	bool ack;

	fd650_start(fd);
	ack = fd650_write_byte(fd, cmd);
	ack = fd650_write_byte(fd, data) && ack;
	fd650_stop(fd);
	return ack ? 0 : -EIO;
}

/* write the display state: system on (full brightness), then all digits */
static int fd650_refresh(struct fd650 *fd)
{
	struct linedisp_map *map = fd->linedisp.map;
	unsigned int i;
	int err, seg;

	lockdep_assert_held(&fd->lock);
	err = fd650_command(fd, FD650_CMD_SYSTEM, FD650_SYS_ON);
	for (i = 0; i < FD650_DIGITS && !err; i++) {
		seg = map ? map_to_seg7(&map->map.seg7, fd->linedisp.buf[i]) : 0;
		if (seg < 0)
			seg = 0;
		if (fd->dp & BIT(i))
			seg |= FD650_DP;
		err = fd650_command(fd, FD650_CMD_DIGIT(i), seg);
	}
	if (err)
		dev_err_ratelimited(fd->dev, "no ACK from the FD650\n");
	return err;
}

static void fd650_work(struct work_struct *work)
{
	struct fd650 *fd = container_of(work, struct fd650, work);

	mutex_lock(&fd->lock);
	if (!fd->dead)
		fd650_refresh(fd);
	mutex_unlock(&fd->lock);
}

static int fd650_get_map_type(struct linedisp *linedisp)
{
	return LINEDISP_MAP_SEG7;
}

/* called from the line display's scroll timer: no sleeping here */
static void fd650_update(struct linedisp *linedisp)
{
	struct fd650 *fd = container_of(linedisp, struct fd650, linedisp);

	schedule_work(&fd->work);
}

static const struct linedisp_ops fd650_linedisp_ops = {
	.get_map_type	= fd650_get_map_type,
	.update		= fd650_update,
};

static int fd650_led_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct fd650_led *led = container_of(cdev, struct fd650_led, cdev);
	struct fd650 *fd = led->fd;
	int err = 0;

	mutex_lock(&fd->lock);
	if (value)
		fd->dp |= BIT(led->digit);
	else
		fd->dp &= ~BIT(led->digit);
	if (!fd->dead)
		err = fd650_refresh(fd);
	mutex_unlock(&fd->lock);
	return err;
}

static void fd650_unregister_leds(struct fd650 *fd)
{
	while (fd->nleds)
		led_classdev_unregister(&fd->leds[--fd->nleds].cdev);
}

/*
 * LEDs with default-state = "on" start lit; read this before the first
 * display write so an LED the boot loader turned on stays on. ("keep" can't
 * be honoured: the FD650 can't be read back. It counts as off.)
 */
static void fd650_default_dp(struct fd650 *fd)
{
	struct fwnode_handle *child;
	u32 digit;

	device_for_each_child_node(fd->dev, child)
		if (!fwnode_property_read_u32(child, "reg", &digit) && digit < FD650_DIGITS &&
		    led_init_default_state_get(child) == LEDS_DEFSTATE_ON)
			fd->dp |= BIT(digit);
}

static int fd650_register_leds(struct fd650 *fd)
{
	struct device *dev = fd->dev;
	struct fwnode_handle *child;
	int err;

	device_for_each_child_node(dev, child) {
		struct led_init_data init = { .fwnode = child };
		struct fd650_led *led;
		u32 digit;

		if (fwnode_property_read_u32(child, "reg", &digit) ||
		    digit >= FD650_DIGITS || fd->nleds == ARRAY_SIZE(fd->leds)) {
			dev_warn(dev, "ignoring LED node %pfw\n", child);
			continue;
		}
		led = &fd->leds[fd->nleds];
		led->fd = fd;
		led->digit = digit;
		led->cdev.max_brightness = 1;
		led->cdev.brightness = !!(fd->dp & BIT(digit));
		led->cdev.brightness_set_blocking = fd650_led_set;
		fwnode_property_read_string(child, "linux,default-trigger",
					    &led->cdev.default_trigger);
		err = led_classdev_register_ext(dev, &led->cdev, &init);
		if (err) {
			fwnode_handle_put(child);
			fd650_unregister_leds(fd);
			return dev_err_probe(dev, err, "LED %pfw\n", child);
		}
		fd->nleds++;
	}
	return 0;
}

static void fd650_shutdown_display(struct fd650 *fd)
{
	mutex_lock(&fd->lock);
	fd->dead = true;
	fd650_command(fd, FD650_CMD_SYSTEM, 0);	/* display off */
	mutex_unlock(&fd->lock);
}

static int fd650_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fd650 *fd;
	int err;

	fd = devm_kzalloc(dev, sizeof(*fd), GFP_KERNEL);
	if (!fd)
		return -ENOMEM;
	fd->dev = dev;
	mutex_init(&fd->lock);
	INIT_WORK(&fd->work, fd650_work);

	fd->clk = devm_gpiod_get(dev, "clk", GPIOD_OUT_LOW);
	if (IS_ERR(fd->clk))
		return dev_err_probe(dev, PTR_ERR(fd->clk), "clk gpio\n");
	/* open drain (flag in the device tree): "high" releases the line */
	fd->dat = devm_gpiod_get(dev, "dat", GPIOD_OUT_HIGH);
	if (IS_ERR(fd->dat))
		return dev_err_probe(dev, PTR_ERR(fd->dat), "dat gpio\n");

	mutex_lock(&fd->lock);
	err = fd650_command(fd, FD650_CMD_SYSTEM, FD650_SYS_ON);
	mutex_unlock(&fd->lock);
	if (err)
		return dev_err_probe(dev, err, "no FD650 on the bus (wiring, or pads not muxed to GPIO?)\n");

	fd650_default_dp(fd);

	err = linedisp_register(&fd->linedisp, dev, FD650_DIGITS, &fd650_linedisp_ops);
	if (err)
		return err;

	err = fd650_register_leds(fd);
	if (err)
		goto unregister;

	platform_set_drvdata(pdev, fd);
	dev_info(dev, "%u digits, %u LEDs\n", FD650_DIGITS, fd->nleds);
	return 0;

unregister:
	fd650_shutdown_display(fd);
	linedisp_unregister(&fd->linedisp);
	cancel_work_sync(&fd->work);
	return err;
}

static void fd650_remove(struct platform_device *pdev)
{
	struct fd650 *fd = platform_get_drvdata(pdev);

	fd650_unregister_leds(fd);
	fd650_shutdown_display(fd);
	linedisp_unregister(&fd->linedisp);
	cancel_work_sync(&fd->work);
}

static const struct of_device_id fd650_of_match[] = {
	{ .compatible = "fdhisi,fd650" },
	{ }
};
MODULE_DEVICE_TABLE(of, fd650_of_match);

static struct platform_driver fd650_driver = {
	.probe	= fd650_probe,
	.remove	= fd650_remove,
	.driver	= {
		.name		= "fd650",
		.of_match_table	= fd650_of_match,
	},
};
module_platform_driver(fd650_driver);

MODULE_DESCRIPTION("FD650 4-digit 7-segment LED controller (bit-banged)");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS(LINEDISP);
