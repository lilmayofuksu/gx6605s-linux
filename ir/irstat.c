// SPDX-License-Identifier: GPL-2.0
/*
 * irstat: watch the GX6605S IR block's raw interrupt status against the
 * FIFO fill level, to work out when each status bit sets. Busy-polls through
 * /dev/mem (interrupt sources off) and prints every change of INT_RAW or
 * the FIFO count with a timestamp in us. The FIFO is only drained once it
 * has been quiet for 50 ms; the status is cleared (CLR = 7) right after.
 *
 * usage: irstat [seconds [time_out [clr_mode]]]
 *   time_out: TIME_OUT register value (default 10000)
 *   clr_mode: 0 = clear status after draining (default), 1 = never clear
 * Unload gx6605s-ir first.
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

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

static volatile uint32_t *irr;
static uint32_t rd(unsigned int off) { return irr[off / 4]; }
static void wr(unsigned int off, uint32_t v) { irr[off / 4] = v; }

static uint64_t now_us(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000000ull + ts.tv_nsec / 1000;
}

int main(int argc, char **argv)
{
	int secs = argc > 1 ? atoi(argv[1]) : 60;
	uint32_t tmo = argc > 2 ? strtoul(argv[2], NULL, 0) : 10000;
	int noclr = argc > 3 ? atoi(argv[3]) : 0;
	uint32_t raw, cnt, praw = ~0u, pcnt = ~0u;
	uint64_t t0, t, end, lastchange;
	int fd = open("/dev/mem", O_RDWR | O_SYNC);
	void *map;

	setvbuf(stdout, NULL, _IOLBF, 0);
	if (fd < 0) { perror("/dev/mem"); return 1; }
	map = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x00204000);
	if (map == MAP_FAILED) { perror("mmap"); return 1; }
	irr = (volatile uint32_t *)((char *)map + 0x800);

	wr(CNTL, 0x110);
	wr(DIV, 26);
	wr(FILTER, 0x1f);
	wr(LEVEL_TIME, 0x01d701d9);
	wr(TIME_OUT, tmo);
	wr(FIFO_CTRL, 32 << 16);
	wr(INTR_MASK, 0);				/* interrupt sources off (1 = enabled) */
	while (rd(FIFO_CTRL) & 0x7f)
		(void)rd(FIFO_DATA);
	wr(INTR_CLR, 7);
	wr(CNTL, 0x310);
	printf("time_out %u, clr %s; columns: t_us raw status fifo_count\n",
	       tmo, noclr ? "never" : "after drain");

	t0 = lastchange = now_us();
	end = t0 + secs * 1000000ull;
	while ((t = now_us()) < end) {
		raw = rd(INTR_RAW);
		cnt = rd(FIFO_CTRL) & 0x7f;
		if (raw != praw || cnt != pcnt) {
			printf("%10llu raw=%02x st=%02x n=%u\n",
			       (unsigned long long)(t - t0), raw,
			       rd(INTR_STATUS), cnt);
			praw = raw;
			pcnt = cnt;
			lastchange = t;
		}
		if (cnt && t - lastchange > 50000) {
			unsigned int i, d[128];

			for (i = 0; i < cnt && i < 128; i++)
				d[i] = rd(FIFO_DATA) & 0xffff;
			printf("%10llu drained %u:", (unsigned long long)(now_us() - t0), cnt);
			for (i = 0; i < cnt && i < 128; i++)
				printf(" %c%u", d[i] & 0x8000 ? '+' : '-', d[i] & 0x7fff);
			printf("\n");
			if (!noclr) {
				wr(INTR_CLR, 7);
				printf("%10llu cleared, raw now %02x\n",
				       (unsigned long long)(now_us() - t0), rd(INTR_RAW));
			}
			fflush(stdout);
			lastchange = now_us();
		}
	}
	wr(CNTL, 0x110);
	return 0;
}
