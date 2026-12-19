// SPDX-License-Identifier: GPL-2.0
/*
 * irraw: dump raw IR frames from the GX6605S IR receiver ("IRR", the
 * GX3201-class block at 0x00204800) through /dev/mem.
 *
 * Universal mode: the block times every level of the receiver output with a
 * 1 MHz clock (27 MHz / 27) and pushes one 16-bit entry per level into a
 * FIFO: bits 14:0 = duration in us, bit 15 = level. A frame ends after
 * 10 ms without an edge. The register sequence follows the vendor eCos
 * driver (gx3201_irr.c, IRR_WORK_UNIVER); the block's interrupt sources
 * are off and the FIFO is polled. The FIFO holds 64 entries.
 *
 * usage: irraw [seconds]     (default 60)
 * output: one line per frame, "+us" for level-1 entries, "-us" for level 0.
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define IRR_PAGE	0x00204000
#define IRR_OFF		0x800

#define CNTL		0x00
#define DIV		0x04
#define FILTER		0x10
#define LEVEL_TIME	0x18
#define TIME_OUT	0x2c
#define INTR_STATUS	0x30
#define INTR_MASK	0x34	/* really an enable: 1 = enabled */
#define INTR_RAW	0x38
#define INTR_CLR	0x3c
#define FIFO_CTRL	0x40
#define FIFO_DATA	0x4c
#define VERSION		0x50

#define CNTL_FILTER_EN	(1 << 4)
#define CNTL_REVERSE	(1 << 8)
#define CNTL_ENABLE	(1 << 9)

static volatile uint32_t *irr;

static uint32_t rd(unsigned int off) { return irr[off / 4]; }
static void wr(unsigned int off, uint32_t v) { irr[off / 4] = v; }

static double now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

int main(int argc, char **argv)
{
	double end, last = 0, t0;
	int secs = argc > 1 ? atoi(argv[1]) : 60;
	int fd, n, i, len = 0;
	static int frame[1024];
	void *map;

	fd = open("/dev/mem", O_RDWR | O_SYNC);
	if (fd < 0) {
		perror("/dev/mem");
		return 1;
	}
	map = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
		   IRR_PAGE);
	if (map == MAP_FAILED) {
		perror("mmap");
		return 1;
	}
	irr = (volatile uint32_t *)((char *)map + IRR_OFF);

	printf("IRR version %08x\n", rd(VERSION));
	wr(CNTL, CNTL_REVERSE | CNTL_FILTER_EN);	/* universal, disabled */
	wr(DIV, 27 - 1);				/* 1 MHz */
	wr(FILTER, 0x1f);
	wr(LEVEL_TIME, 0x01d701d9);
	wr(TIME_OUT, 10000);				/* 10 ms ends a frame */
	wr(FIFO_CTRL, 32 << 16);
	wr(INTR_MASK, 0);				/* interrupt sources off (1 = enabled) */
	wr(INTR_CLR, 0x7);
	while (rd(FIFO_CTRL) & 0x7f)			/* drain stale entries */
		(void)rd(FIFO_DATA);
	wr(CNTL, CNTL_REVERSE | CNTL_FILTER_EN | CNTL_ENABLE);
	fflush(stdout);

	t0 = now();
	end = t0 + secs;
	while (now() < end) {
		uint32_t raw = rd(INTR_RAW);

		n = rd(FIFO_CTRL) & 0x7f;
		for (i = 0; i < n; i++) {
			uint32_t v = rd(FIFO_DATA) & 0xffff;
			int us = v & 0x7fff;

			if (len < 1024)
				frame[len++] = (v & 0x8000) ? us : -us;
		}
		if (n)
			last = now();
		if (raw & 0x12)			/* timeout / overflow */
			wr(INTR_CLR, 0x7);
		if (len && (raw & 0x10 || now() - last > 0.05)) {
			printf("%8.3f n=%d%s:", last - t0, len,
			       raw & 0x02 ? " OVERFLOW" : "");
			for (i = 0; i < len; i++)
				printf(" %+d", frame[i]);
			printf("\n");
			fflush(stdout);
			len = 0;
		}
		usleep(2000);
	}
	wr(CNTL, CNTL_REVERSE | CNTL_FILTER_EN);
	return 0;
}
