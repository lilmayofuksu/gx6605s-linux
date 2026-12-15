/*
 * gxdmx: user-space bring-up of the GX6605S transport demux TS-write path,
 * following the vendor avcore gx3201 demux HAL step by step (via /dev/mem).
 *
 *   gxdmx [-t secs] [-s slot] pid [pid...]
 *
 * Demux 0, source TS1 (internal demod), parallel. Each PID gets a TS-type
 * slot with TS_OUT_EN into TSW buffer 0, a DMA ring in a spare part of the
 * reserved OSD framebuffer region (phys 0x13C00000). The ring's write pointer
 * is polled; packets are checked (sync byte, PID, continuity) and counted.
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define DMX_PHYS	0x04001B00u
#define MAP_PHYS	0x04001000u
#define MAP_SIZE	0x4000u
#define RING_PHYS	0x13C00000u
#define RING_SIZE	(188u * 5000u)
#define IN_PHYS		0x13D00000u
#define IN_PKTS		2000u
#define RTS_ADDR	0x1bf0
#define RTS_SIZE	0x1bf4
#define RTS_WPTR	0x1bf8
#define RTS_RPTR	0x1bfc
#define RTS_AEGATE	0x1c00
#define RTS_CTRL	0x1c04

/* offsets in struct reg_demux (computed from the vendor header) */
/* GX6605S ("gx3211") layout, from the stock firmware's record path
 * (ecos.elf sub_9022FABA / sub_9022EF98); differs from the gx3201 header */
#define PID_EN0_L	0x0500			/* demux 0 slot enables (1 reg) */
#define PID_L(i)	(0x050c + (i) * 4)	/* PID bit-plane i (MSB first) */
#define CFG_SEL(s)	(0x0540 + (s) * 8)	/* pid_cfg of slot s */
#define INT_TS_IF	0x1500
#define DEMUX_BIGEND	0x1a04
#define DMUX_CFG	0x1a08
#define WEN_MASK	0x1a0c
#define STC_CTRL_1	0x1a94
#define STC_CNT		0x1bc0
#define TS_IF_CFG	0x1bd4
#define TSW_EN0_L	0x1c0c
#define TS_WRITE_CTRL	0x1c18
#define TSW(n)		(0x1cf0 + (n) * 0x20)	/* start, len, wptr, rptr, almost-full */

#define NUM_PID_SRAM	1343
#define NUM_PID_BIT	13

static volatile uint32_t *R;
static int src, loop;
static long tifcfg = -1;
static int dumpn;
static uint32_t xoff[8], xval[8];
static int nx;
static int hpid[128];
static uint32_t hcnt[128];
static int nh;
static uint8_t *ring;

static uint32_t rd(uint32_t off) { return R[(DMX_PHYS - MAP_PHYS + off) / 4]; }
static void wr(uint32_t off, uint32_t v) { R[(DMX_PHYS - MAP_PHYS + off) / 4] = v; }
static void setb(uint32_t off, int b) { wr(off, rd(off) | (1u << b)); }
static void clrb(uint32_t off, int b) { wr(off, rd(off) & ~(1u << b)); }

/* masked write into the slot SRAM: only bits in @mask change */
static void wmask(uint32_t off, uint32_t mask, uint32_t val)
{
	wr(WEN_MASK, rd(WEN_MASK) | mask);
	wr(off, val);
	wr(WEN_MASK, rd(WEN_MASK) & ~mask);
}

static void dmx_init(void)
{
	int i;

	/* gx3201_set_clock: STC counters */
	wr(STC_CNT, (rd(STC_CNT) & ~0xffffu) | 600 | (1u << 16));
	wr(STC_CTRL_1, (rd(STC_CTRL_1) & ~0xffffu) | 600 | (1u << 16));
	/* gx3201_clear_sram */
	wr(WEN_MASK, 0xffffffff);
	for (i = 0; i < NUM_PID_SRAM; i++)
		wr(i * 4, 0);
	wr(WEN_MASK, 0);
	wr(DEMUX_BIGEND, 0);
	/* gx3201_set_start */
	setb(DMUX_CFG, 29);
	setb(TS_IF_CFG, 12);
	setb(TS_IF_CFG, 15);		/* stock gx3211 init (sub_900C9668) */
	wr(0x2cf0, 1);			/* stock: if chip flag set */
	wr(0x17f4, 0);			/* df/av full-stop thresholds as stock */
	wr(0x17f0, 0);
	/* gx3201_dmx_config: gates timing F / count 3 / loss 3 / lock 3, TS1, parallel */
	wr(DMUX_CFG, (rd(DMUX_CFG) & ~0xffffu & ~(3u << 18)) | 0x333f | ((uint32_t)src << 18));
	clrb(DMUX_CFG, 26);
}

static void slot_ts(int s, int pid, int tsw)
{
	int i;

	/* stock sequence (sub_9022FABA, demux 0 path) */
	wmask(CFG_SEL(s), 1u << 9, 0);			/* stop per unit off */
	wmask(CFG_SEL(s), 1u << 10, 1u << 10);		/* int per unit */
	wmask(CFG_SEL(s), 1u << 22, 0);			/* STORE_TS off */
	wmask(CFG_SEL(s), 1u << 19, 0);			/* CRC disable off */
	wmask(CFG_SEL(s), 1u << 21, 0);			/* ERR_DISCARD off */
	wmask(CFG_SEL(s), 1u << 8, 1u << 8);		/* FILTER_PSI */
	wmask(CFG_SEL(s), 1u << 3, 1u << 3);		/* TYPE_SEL */
	wr(WEN_MASK, rd(WEN_MASK) | (1u << s));		/* PID bit-planes */
	for (i = 0; i < NUM_PID_BIT; i++)
		wr(PID_L(i), ((pid >> (NUM_PID_BIT - i - 1)) & 1u) << s);
	wr(WEN_MASK, rd(WEN_MASK) & ~(1u << s));
	wmask(CFG_SEL(s), 1u << 29, 1u << 29);		/* AV_OUT_EN (as stock) */
	wmask(CFG_SEL(s), 0x0f800000, 0);		/* bits 23-27 */
	wr(TS_WRITE_CTRL, (rd(TS_WRITE_CTRL) & ~0x700u) | 0x301);
	wmask(CFG_SEL(s), 0xc0000000, 0xc0000000);	/* TS_OUT_EN | TS_DES_OUT_EN */
	wmask(CFG_SEL(s), 1u << 21, 1u << 21);		/* ERR_DISCARD */
	(void)tsw;
}

static void slot_enable(int s)
{
	wmask(PID_EN0_L, 1u << s, 1u << s);
}

static void tsw_link(int t, uint32_t phys, uint32_t len)
{
	wr(0x157c, 1u << t);		/* clear almost-full / full status, ints off */
	wr(0x158c, 1u << t);
	clrb(0x1584, t);
	clrb(0x1594, t);
	wr(TSW(t) + 0x00, phys);
	wr(TSW(t) + 0x04, len);
	wr(TSW(t) + 0x08, 0);
	wr(TSW(t) + 0x0c, 0);
	wr(TSW(t) + 0x10, len * 2 / 3);
	setb(TSW_EN0_L, t);
}

int main(int argc, char **argv)
{
	int fd, i, n = 0, secs = 5, slot0 = 0, pids[32];
	uint32_t last = 0, total = 0, bad = 0, ccerr = 0, cnt[32] = { 0 };
	int lastcc[32];
	struct timespec t0, t;

	while ((i = getopt(argc, argv, "t:s:S:LT:D:X:")) != -1) {
		if (i == 'X' && nx < 8) {
			char *e;

			xoff[nx] = strtoul(optarg, &e, 0);
			xval[nx++] = strtoul(e + 1, NULL, 0);
		}
		if (i == 'S')
			src = atoi(optarg);
		if (i == 'D')
			dumpn = atoi(optarg);
		if (i == 'T')
			tifcfg = strtol(optarg, NULL, 0);
		if (i == 'L')
			loop = 1, src = 3;
		if (i == 't')
			secs = atoi(optarg);
		else if (i == 's')
			slot0 = atoi(optarg);
	}
	for (; optind < argc && n < 32; optind++)
		pids[n++] = strtol(argv[optind], NULL, 0);
	if (!n && !nx) {
		fprintf(stderr, "usage: gxdmx [-t secs] [-s slot] [-X off=val] pid [pid...]\n");
		return 1;
	}
	fd = open("/dev/mem", O_RDWR | O_SYNC);
	if (fd < 0) {
		perror("/dev/mem");
		return 1;
	}
	R = mmap(NULL, MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, MAP_PHYS);
	ring = mmap(NULL, RING_SIZE + 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, RING_PHYS);
	if (R == MAP_FAILED || ring == MAP_FAILED) {
		perror("mmap");
		return 1;
	}
	memset(ring, 0xee, RING_SIZE);

	dmx_init();
	if (tifcfg >= 0)
		wr(TS_IF_CFG, tifcfg);
	tsw_link(0, RING_PHYS, RING_SIZE);
	if (loop) {
		/* SDRAM input: synthetic packets for the first PID, CC counting */
		uint8_t *in = mmap(NULL, IN_PKTS * 188 + 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, IN_PHYS);
		uint32_t k;

		if (in == MAP_FAILED) {
			perror("mmap in");
			return 1;
		}
		for (k = 0; k < IN_PKTS; k++) {
			uint8_t *pk = in + k * 188;

			memset(pk, 0xff, 188);
			pk[0] = 0x47;
			pk[1] = 0x40 | ((pids[0] >> 8) & 0x1f);
			pk[2] = pids[0] & 0xff;
			pk[3] = 0x10 | (k & 0xf);
			pk[4] = 0;
		}
		wr(RTS_CTRL, 0);
		wr(RTS_AEGATE, 128);
		wr(RTS_ADDR, IN_PHYS);
		wr(RTS_SIZE, IN_PKTS * 188);
		wr(RTS_RPTR, 0);
		wr(RTS_WPTR, IN_PKTS * 188 - 188);
		wr(RTS_CTRL, (1u << 24) | 20);
		printf("loopback: %u packets of pid 0x%x at 0x%08x, RTS ctrl %08x wptr %u rptr %u\n",
		       IN_PKTS, pids[0], IN_PHYS, rd(RTS_CTRL), rd(RTS_WPTR), rd(RTS_RPTR));
	}
	for (i = 0; i < n; i++) {
		slot_ts(slot0 + i, pids[i], 0);
		slot_enable(slot0 + i);
		lastcc[i] = -1;
	}
	for (i = 0; i < nx; i++) {
		wr(xoff[i], xval[i]);
		printf("wrote [0x%04x] = 0x%08x, reads 0x%08x\n", xoff[i], xval[i], rd(xoff[i]));
	}
	printf("DMUX_CFG %08x TS_IF_CFG %08x TS_WRITE_CTRL %08x TSW_EN0 %08x INT_TS_IF %08x\n",
	       rd(DMUX_CFG), rd(TS_IF_CFG), rd(TS_WRITE_CTRL), rd(TSW_EN0_L), rd(INT_TS_IF));

	clock_gettime(CLOCK_MONOTONIC, &t0);
	for (;;) {
		uint32_t w = rd(TSW(0) + 0x08), p;

		w -= w % 188;	/* the DMA pointer moves in bursts: whole packets only */
		if (w >= RING_SIZE)
			w = 0;

		clock_gettime(CLOCK_MONOTONIC, &t);
		if (t.tv_sec - t0.tv_sec >= secs)
			break;
		if (w == last) {
			usleep(10000);
			continue;
		}
		/* consume [last, w) */
		for (p = last; p != w; p = (p + 188) % RING_SIZE) {
			uint8_t *pk = ring + p;
			int pid = ((pk[1] & 0x1f) << 8) | pk[2], cc = pk[3] & 0x0f, k;

			if (pk[0] == 0x47) {
				int h;

				for (h = 0; h < nh && hpid[h] != pid; h++)
					;
				if (h == nh && nh < 128)
					hpid[nh++] = pid;
				if (h < 128)
					hcnt[h]++;
			}

			total++;
			if (pk[0] != 0x47) {
				if (bad++ < 5)
					printf("bad sync at %u: %02x %02x %02x %02x\n", p, pk[0], pk[1], pk[2], pk[3]);
				continue;
			}
			for (k = 0; k < n; k++) {
				if (pids[k] != pid)
					continue;
				cnt[k]++;
				if ((pk[3] & 0x10) && lastcc[k] >= 0 && cc != ((lastcc[k] + 1) & 0xf))
					ccerr++;
				if (pk[3] & 0x10)
					lastcc[k] = cc;
			}
			if (total <= 3)
				printf("pkt %u @%u: %02x %02x %02x %02x %02x %02x %02x %02x\n", total, p,
				       pk[0], pk[1], pk[2], pk[3], pk[4], pk[5], pk[6], pk[7]);
		}
		last = w;
		wr(TSW(0) + 0x0c, w);	/* free what we consumed */
	}
	if (loop)
		printf("RTS rptr now %u\n", rd(RTS_RPTR));
	{
		/* adjacent-equal byte pairs in what was written: ~33% = doubled samples */
		uint32_t k, eq = 0, len = last ? last : 0;

		for (k = 1; k < len; k++)
			eq += ring[k] == ring[k - 1] && ring[k] != 0xff && ring[k] != 0x00;
		printf("dup-pairs %u of %u bytes (%.1f%%)\n", eq, len, len ? 100.0 * eq / len : 0.0);
	}
	printf("wptr %u rptr %u INT_TS_IF %08x | packets %u bad-sync %u cc-errors %u\n",
	       rd(TSW(0) + 0x08), rd(TSW(0) + 0x0c), rd(INT_TS_IF), total, bad, ccerr);
	printf("distinct PIDs in ring: %d:", nh);
	for (i = 0; i < nh && i < 24; i++)
		printf(" %x(%u)", hpid[i], hcnt[i]);
	printf("\n");
	for (i = 0; i < n; i++)
		printf("  pid 0x%04x: %u packets (%.1f kbit/s)\n", pids[i], cnt[i],
		       cnt[i] * 188.0 * 8 / 1000 / secs);

	if (dumpn) {
		uint32_t k;

		for (k = 0; k < (uint32_t)dumpn && k < RING_SIZE; k++)
			printf("%s%02x", (k % 32) ? " " : (k ? "\n" : ""), ring[k]);
		printf("\n");
	}
	/* disable our slots + ring again */
	for (i = 0; i < n; i++)
		wmask(PID_EN0_L, 1u << (slot0 + i), 0);
	clrb(TSW_EN0_L, 0);
	return 0;
}
