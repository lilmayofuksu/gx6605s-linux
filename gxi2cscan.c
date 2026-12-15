/*
 * gxi2cscan: probe the GX6605S's NationalChip I2C controllers from user space
 * via /dev/mem (I2CON/I2DATA/I2DIV, as in the vendor eCos gx3110_i2c.c).
 * usage: gxi2cscan [bus-base-hex ...]   (default 0x205000 0x206000 0x203000)
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <unistd.h>

#define I2CON	0x0
#define I2DATA	0x4
#define I2DIV	0x8
#define W_ACK	(1u << 1)	/* set = no ACK received */
#define R_ACK	(1u << 2)
#define SI	(1u << 3)
#define STO	(1u << 4)
#define STA	(1u << 5)
#define I2EN	(1u << 6)

static volatile uint32_t *map(int fd, unsigned long base)
{
	void *p = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, base);
	return p == MAP_FAILED ? NULL : (volatile uint32_t *)p;
}

/* 0 = SI set and ACK, 1 = SI set but NACK, 2 = timeout */
static int wait_si(volatile uint32_t *r)
{
	for (int i = 0; i < 200000; i++) {
		uint32_t s = r[I2CON / 4];
		if (s & SI)
			return (s & W_ACK) ? 1 : 0;
	}
	return 2;
}

static int xfer_byte(volatile uint32_t *r, uint32_t con, uint32_t data)
{
	r[I2DATA / 4] = data;
	r[I2CON / 4] = con;
	return wait_si(r);
}

static void stop(volatile uint32_t *r)
{
	r[I2CON / 4] = I2EN | STO;
	wait_si(r);
	r[I2CON / 4] = 0;
}

/* gxi2cscan r <base> <addr7> <reg> [count]: register read (write reg, STOP,
 * then read), the same "none-restart" sequence the vendor driver uses */
static int do_read(int fd, int argc, char **argv)
{
	unsigned long base = strtoul(argv[2], NULL, 16);
	unsigned a = strtoul(argv[3], NULL, 16), reg = strtoul(argv[4], NULL, 16);
	int n = argc > 5 ? atoi(argv[5]) : 1;
	volatile uint32_t *r = map(fd, base);

	if (!r)
		return 1;
	r[I2DIV / 4] = (66u << 16) | 66u;
	if (xfer_byte(r, I2EN | STA, a << 1) || xfer_byte(r, I2EN, reg)) {
		printf("no ACK writing reg address\n");
		stop(r);
		return 1;
	}
	stop(r);
	if (xfer_byte(r, I2EN | STA, (a << 1) | 1)) {
		printf("no ACK on read address\n");
		stop(r);
		return 1;
	}
	printf("0x%02x@0x%06lx reg 0x%02x:", a, base, reg);
	for (int i = 0; i < n; i++) {
		r[I2CON / 4] = (i == n - 1) ? (I2EN | R_ACK) : I2EN;
		if (wait_si(r) == 2) {
			printf(" timeout");
			break;
		}
		printf(" %02x", r[I2DATA / 4] & 0xff);
	}
	printf("\n");
	stop(r);
	return 0;
}

int main(int argc, char **argv)
{
	unsigned long bases[8] = { 0x205000, 0x206000, 0x203000 };
	int nb = 3, fd;

	if (argc > 4 && argv[1][0] == 'r') {
		fd = open("/dev/mem", O_RDWR | O_SYNC);
		return fd < 0 ? 1 : do_read(fd, argc, argv);
	}
	if (argc > 1) {
		nb = 0;
		for (int i = 1; i < argc && nb < 8; i++)
			bases[nb++] = strtoul(argv[i], NULL, 16);
	}
	fd = open("/dev/mem", O_RDWR | O_SYNC);
	if (fd < 0) {
		perror("/dev/mem");
		return 1;
	}
	for (int b = 0; b < nb; b++) {
		volatile uint32_t *r = map(fd, bases[b]);
		int found = 0, timeouts = 0;

		if (!r) {
			printf("bus 0x%06lx: mmap failed\n", bases[b]);
			continue;
		}
		printf("bus 0x%06lx: CON=%08x DIV=%08x ->", bases[b], r[I2CON / 4], r[I2DIV / 4]);
		r[I2DIV / 4] = (66u << 16) | 66u;	/* 27 MHz / 100 kHz / 4 - 1 */
		r[I2CON / 4] = 0;
		for (int a = 0x08; a <= 0x77; a++) {
			int st;

			r[I2DATA / 4] = (uint32_t)(a << 1);	/* write direction */
			r[I2CON / 4] = I2EN | STA;
			st = wait_si(r);
			r[I2CON / 4] = I2EN | STO;
			wait_si(r);
			r[I2CON / 4] = 0;
			if (st == 0) {
				printf(" 0x%02x", a);
				found++;
			} else if (st == 2) {
				timeouts++;
			}
			usleep(200);
		}
		printf("%s (found %d, timeouts %d)\n", found ? "" : " none", found, timeouts);
		munmap((void *)r, 0x1000);
	}
	close(fd);
	return 0;
}
