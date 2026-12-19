/*
 * fd650ctl: drive the GX6605S front panel (FD650B-S: 4 x 7-segment digits plus
 * two LEDs on decimal-point bits) from userspace through /dev/mem.
 *
 *   fd650ctl text "12.34"        digits/letters, '.' sets the previous digit's DP
 *   fd650ctl raw 3f 06 5b 4f     segment bytes for digits 0..3 (bit 7 = DP)
 *   fd650ctl off                 display off
 *   fd650ctl key                 read the key register
 *
 * Bus: clock GPIO 1, data GPIO 2 (what the Redline firmware uses). Both pads
 * are switched to GPIO in the config block (0x30a13c, one bit per pin), which
 * our U-Boot does not do yet.
 *
 * GPIO block @0x00305000: +0 direction (1 = output), +4 pin levels, +8 set,
 * +0xc clear. FD650 commands are 16-bit words as in the vendor tables: the
 * first byte sent is ((cmd >> 7) & 0x3e) | 0x40, then the low byte.
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define GPIO_BASE	0x00305000
#define CFG_BASE	0x0030a000
#define CFG_GPIO_SEL	(0x13c / 4)
#define G_DIR		0
#define G_DAT		1
#define G_SET		2
#define G_CLR		3
#define SCL		1
#define SDA		2

static volatile uint32_t *g;

static void dly(void)
{
	int i;

	for (i = 0; i < 40; i++)
		(void)g[G_DAT];
}

static void out(int pin, int level) { g[level ? G_SET : G_CLR] = 1u << pin; }
static void dir_out(int pin) { g[G_DIR] |= 1u << pin; }
static void dir_in(int pin) { g[G_DIR] &= ~(1u << pin); }
static int in(int pin) { return (g[G_DAT] >> pin) & 1; }

static void start(void)
{
	dir_out(SDA);
	out(SDA, 1); out(SCL, 1); dly();
	out(SDA, 0); dly();
	out(SCL, 0); dly();
}

static void stop(void)
{
	dir_out(SDA);
	out(SDA, 0); dly();
	out(SCL, 1); dly();
	out(SDA, 1); dly();
}

static int wbyte(uint8_t v)
{
	int i, ack;

	dir_out(SDA);
	for (i = 0; i < 8; i++) {
		out(SDA, v & 0x80); dly();
		out(SCL, 1); dly();
		out(SCL, 0); dly();
		v <<= 1;
	}
	dir_in(SDA); dly();
	out(SCL, 1); dly();
	ack = !in(SDA);
	out(SCL, 0); dly();
	return ack;
}

static uint8_t rbyte(void)
{
	uint8_t v = 0;
	int i;

	dir_in(SDA);
	for (i = 0; i < 8; i++) {
		v <<= 1;
		out(SCL, 1); dly();
		v |= in(SDA);
		out(SCL, 0); dly();
	}
	dir_out(SDA);
	out(SDA, 1); dly();
	out(SCL, 1); dly();
	out(SCL, 0); dly();
	return v;
}

static int cmd(uint16_t c)
{
	int ok;

	start();
	ok = wbyte(((c >> 7) & 0x3e) | 0x40);
	ok &= wbyte(c & 0xff);
	stop();
	return ok;
}

static uint8_t seg_of(char c)
{
	static const uint8_t digit[10] = { 0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f };
	static const struct { char c; uint8_t s; } letter[] = {
		{ 'A', 0x77 }, { 'b', 0x7c }, { 'C', 0x39 }, { 'c', 0x58 }, { 'd', 0x5e }, { 'E', 0x79 },
		{ 'F', 0x71 }, { 'G', 0x3d }, { 'H', 0x76 }, { 'h', 0x74 }, { 'I', 0x06 }, { 'J', 0x1e },
		{ 'L', 0x38 }, { 'n', 0x54 }, { 'o', 0x5c }, { 'O', 0x3f }, { 'P', 0x73 }, { 'r', 0x50 },
		{ 'S', 0x6d }, { 't', 0x78 }, { 'U', 0x3e }, { 'u', 0x1c }, { 'y', 0x6e }, { '-', 0x40 },
		{ '_', 0x08 }, { ' ', 0x00 },
	};
	unsigned int i;

	if (c >= '0' && c <= '9')
		return digit[c - '0'];
	for (i = 0; i < sizeof(letter) / sizeof(letter[0]); i++)
		if (letter[i].c == c)
			return letter[i].s;
	return 0x00;
}

static int show(const uint8_t s[4])
{
	int i, ok = cmd(0x0401);	/* system on, 8-segment mode, brightness 8/8 */

	for (i = 0; i < 4; i++)
		ok &= cmd(0x1400 + (i << 8) + s[i]);
	return ok;
}

static void *map(int fd, off_t base)
{
	void *p = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, base);

	if (p == MAP_FAILED) {
		perror("mmap");
		exit(1);
	}
	return p;
}

int main(int argc, char **argv)
{
	uint8_t s[4] = { 0 };
	volatile uint32_t *cfg;
	int fd, n, ok;

	if (argc < 2) {
		fprintf(stderr, "usage: fd650ctl text STR | raw B0 B1 B2 B3 | off | key\n");
		return 2;
	}
	fd = open("/dev/mem", O_RDWR | O_SYNC);
	if (fd < 0) {
		perror("/dev/mem");
		return 1;
	}
	g = map(fd, GPIO_BASE);
	cfg = map(fd, CFG_BASE);
	cfg[CFG_GPIO_SEL] |= (1u << SCL) | (1u << SDA);	/* pads -> GPIO */
	dir_out(SCL);
	out(SCL, 0);

	if (!strcmp(argv[1], "text") && argc > 2) {
		const char *p = argv[2];

		for (n = 0; *p && n < 4; p++) {
			if (*p == '.' && n > 0)
				s[n - 1] |= 0x80;
			else
				s[n++] = seg_of(*p);
		}
		if (*p == '.' && n > 0)
			s[n - 1] |= 0x80;
		ok = show(s);
	} else if (!strcmp(argv[1], "raw") && argc > 5) {
		for (n = 0; n < 4; n++)
			s[n] = strtoul(argv[2 + n], NULL, 16);
		ok = show(s);
	} else if (!strcmp(argv[1], "off")) {
		ok = cmd(0x0400);
	} else if (!strcmp(argv[1], "key")) {
		start();
		ok = wbyte(0x4f);
		n = rbyte();
		stop();
		printf("key 0x%02x\n", n);
	} else {
		fprintf(stderr, "bad arguments\n");
		return 2;
	}
	if (!ok)
		fprintf(stderr, "no ACK from the FD650\n");
	return ok ? 0 : 1;
}
