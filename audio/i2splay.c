// SPDX-License-Identifier: GPL-2.0
/*
 * i2splay: play a test tone through the GX6605S audio output (I2S play block,
 * which also feeds the HDMI transmitter) from a ring buffer in DRAM, CPU-fed
 * through /dev/mem. Bring-up tool.
 *
 * Sequence from the box's own eCos audio-out driver (ops at *0x90614A14:
 * init 0x900DAA54, config_port 0x900D8164, run 0x900DA210, frame setup
 * 0x900D8E10, post 0x900D875C, ISR 0x900D9F5C); the old gx3201 SDK differs on
 * the 6605: frames are committed through SDC +0x30 (bit 1 before the frame
 * registers, bit 2 after) instead of INDATA bit 13, the audio top block at
 * 0x04C00000 selects the output source, 16-bit samples are INDATA[12:8]=0xF.
 *
 *   i2splay tone [seconds] [hz] [-x] [w=N n=N s=N e=N]   sine, 48 kHz 16-bit stereo
 *       (-x: probe; w/n/s/e: INDATA sample bit size, channel count, planar, endianness)
 *   i2splay play [file|-]   raw s16le 48 kHz stereo PCM (stdin with -)
 *   i2splay regs | stop
 */
#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define CFG		0x0030a000
#define PLAY		0x04a00000
#define SDC		0x04b00000
#define ATOP		0x04c00000	/* audio top / SPDIF block */
#define HDMI		0x04f00000

/* play block */
#define DACINFO		0x00
#define INDATA		0x04
#define OUTDATA		0x08
#define CHANNELSEL	0x0c
#define VOLUME		0x10
#define FIFOCTRL	0x14
#define INTEN		0x1c
#define INT		0x20
/* SDC */
#define BUF_START	0x00
#define BUF_SIZE	0x04
#define HW_RD		0x08
#define NEW_START	0x0c
#define NEW_END		0x10
#define NEW_PCMLEN	0x1c
#define PLAY_PCMLEN	0x20
#define COMMIT		0x30	/* 6605: bit1 before, bit2 after a frame */

#define RATE		48000
#define FRAME_BYTES	(32 * RATE / 1000 * 2 * 2)	/* 32 ms, 16-bit stereo */
#define NFRAMES		4
#define RING_BYTES	(FRAME_BYTES * NFRAMES)
#define RING_PHYS	0x13df8000	/* reserved: tail of the OSD framebuffer region */
#define DTO_48K_256FS	0x00a97782

static volatile uint32_t *cfg, *play, *sdc, *atop, *hdmi;
static int probe;
static FILE *src;	/* play: raw s16le 48 kHz stereo PCM */
static unsigned int opt_w = 16, opt_n = 1, opt_s, opt_e = 1;	/* INDATA: 16-bit, little endian (verified on HDMI) */

static volatile uint32_t *map(int fd, uint32_t phys, size_t len)
{
	void *p = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, phys);

	if (p == MAP_FAILED) {
		perror("mmap");
		exit(1);
	}
	return p;
}

#define R(b, o)		((b)[(o) / 4])
#define W(b, o, v)	((b)[(o) / 4] = (v))

static void setf(volatile uint32_t *b, unsigned int o, uint32_t mask, unsigned int sh, uint32_t v)
{
	W(b, o, (R(b, o) & ~mask) | ((v << sh) & mask));
}

static void regs(void)
{
	printf("play: DACINFO %08x INDATA %08x OUTDATA %08x CHSEL %08x FIFO %08x INTEN %08x INT %08x\n",
	       R(play, DACINFO), R(play, INDATA), R(play, OUTDATA), R(play, CHANNELSEL),
	       R(play, FIFOCTRL), R(play, INTEN), R(play, INT));
	printf("sdc: start %08x size %08x rd %08x new %08x-%08x len %08x played %08x commit %08x\n",
	       R(sdc, BUF_START), R(sdc, BUF_SIZE), R(sdc, HW_RD), R(sdc, NEW_START),
	       R(sdc, NEW_END), R(sdc, NEW_PCMLEN), R(sdc, PLAY_PCMLEN), R(sdc, COMMIT));
	printf("atop: +0 %08x +4 %08x +c %08x  cfg: DTO1 %08x src_sel %08x inhibit %08x\n",
	       R(atop, 0), R(atop, 4), R(atop, 0xc), R(cfg, 0x28), R(cfg, 0x170), R(cfg, 0x18));
}

static void stop(void)
{
	setf(play, FIFOCTRL, 1 << 2, 2, 1);	/* forbid read requests */
	setf(play, INTEN, 1 << 1, 1, 0);
	setf(atop, 0, 7, 0, 0);			/* output source off */
}

static double now(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec / 1e9;
}

/*
 * eCos frame post (0x900D875C), 6605 branch.  With the S/PDIF source set to
 * PCM the audio top block has its own DMA over the same ring (ATOP +0x40
 * base, +0x44 size): every frame is posted to it as well (+0x38 start,
 * +0x3c end, +0x6c length, +4[12:8] width, +4 bit 30 commit).  That path,
 * not the I2S play block, feeds the HDMI transmitter.
 */
static void post(uint32_t start, uint32_t len)
{
	W(atop, 4, (R(atop, 4) & 0xbfffe0ff) | (0xf << 8));	/* 16-bit */
	W(atop, 0x38, start);
	W(atop, 0x3c, start + len - 1);
	setf(atop, 0x6c, 0xffff, 0, len / 4);
	W(atop, 4, R(atop, 4) | (1u << 30));

	setf(sdc, COMMIT, 1 << 1, 1, 1);
	setf(play, INDATA, 0x1f << 8, 8, opt_w);		/* sample bit size */
	W(sdc, NEW_START, start);
	W(sdc, NEW_END, start + len - 1);
	setf(sdc, NEW_PCMLEN, 0xffff, 0, len / 4);
	setf(play, INTEN, 1 << 1, 1, 1);
	setf(sdc, COMMIT, 1 << 2, 2, 1);
	hdmi[0x10b7] |= 1;					/* HDMI audio packet flag */
}

static void tone(double secs, double hz)
{
	int fd = open("/dev/mem", O_RDWR | O_SYNC);
	int16_t *ring = (int16_t *)map(fd, RING_PHYS, RING_BYTES);
	unsigned int i, k = 0, posted = 0, timeouts = 0;
	double t0, end;

	for (i = 0; i < RING_BYTES / 4; i++) {
		int16_t s = src ? 0 : (int16_t)(8000 * sin(2 * M_PI * hz * i / RATE));

		ring[2 * i] = s;
		ring[2 * i + 1] = s;
	}
	msync(ring, RING_BYTES, MS_SYNC);

	/* module init (0x900DAA54) */
	W(play, CHANNELSEL, 0x76543210);
	setf(atop, 0, 0x707, 0, 0);
	W(atop, 4, (R(atop, 4) & 0xbff0ffff) | (1 << 20));
	setf(play, INDATA, 0xf, 0, 1);
	W(play, VOLUME, 0);

	/* config_port I2S: 256fs MCLK, 64fs BCLK, I2S; 24-bit words */
	setf(play, DACINFO, 0x7f, 0, (0 << 4) | (2 << 2) | 0);
	setf(play, OUTDATA, 0x7, 0, (3 << 1) | 1);

	/* clock: DTO1, source select, clock gate on (frame setup 0x900D8E10) */
	W(cfg, 0x28, 0);
	W(cfg, 0x28, 0x80000000 | DTO_48K_256FS);
	W(cfg, 0x28, 0xc0000000 | DTO_48K_256FS);
	W(cfg, 0x28, 0x80000000 | DTO_48K_256FS);
	W(cfg, 0x170, R(cfg, 0x170) | 3);
	W(cfg, 0x20, 1);
	/* S/PDIF+HDMI side clock (eCos clock module 8): DTO2, source bit 2, gate bit 1 */
	W(cfg, 0x2c, 0);
	W(cfg, 0x2c, 0x80000000 | DTO_48K_256FS);
	W(cfg, 0x2c, 0xc0000000 | DTO_48K_256FS);
	W(cfg, 0x2c, 0x80000000 | DTO_48K_256FS);
	W(cfg, 0x170, R(cfg, 0x170) | 4);
	W(cfg, 0x20, 2);

	/* link: ring buffer */
	W(sdc, BUF_START, RING_PHYS);
	W(sdc, BUF_SIZE, RING_BYTES);
	W(atop, 0x40, RING_PHYS);				/* S/PDIF+HDMI DMA */
	W(atop, 0x44, RING_BYTES);

	/* run (0x900DA210), PCM only, no SPDIF mirror */
	setf(atop, 0, 0x3f << 16, 16, 0);
	setf(play, INDATA, 1 << 4, 4, opt_s);			/* 0 interleaved, 1 planar */
	setf(play, INDATA, 3 << 5, 5, opt_e);			/* endianness */
	setf(play, OUTDATA, 3 << 6, 6, 0);
	setf(play, FIFOCTRL, 7 << 5, 5, 1);
	setf(play, FIFOCTRL, 1 << 3, 3, 1);
	setf(play, FIFOCTRL, 1 << 4, 4, 1);
	W(play, INT, 2);
	setf(play, INTEN, 1 << 1, 1, 1);
	setf(play, FIFOCTRL, 1 << 2, 2, 0);
	setf(atop, 0, 1u << 31, 31, 0);
	setf(atop, 4, 1 << 4, 4, 1);
	setf(atop, 4, 3 << 5, 5, 0);
	W(atop, 0xc, 0x200);
	setf(atop, 0, 7, 0, 3);					/* source: PCM via own DMA */
	setf(play, OUTDATA, 1 << 3, 3, 0);			/* no 2x upsampling */
	setf(play, INDATA, 0xf, 0, opt_n);			/* channel count field */

	if (probe == 2) {	/* queue test: post 0, then 1 and 2 as soon as INT bit 1 */
		double w = now();
		uint32_t lint = ~0u;

		W(play, INT, 0xf);
		post(0, FRAME_BYTES);
		for (k = 1; now() - w < 0.15; ) {
			uint32_t in = R(play, INT);

			if ((in & 2) != (lint & 2))
				printf("  %6.1f ms INT %x rd %x\n", (now() - w) * 1000, in, R(sdc, HW_RD));
			lint = in;
			if ((in & 2) && k < 3) {
				W(play, INT, 2);
				post(k * FRAME_BYTES, FRAME_BYTES);
				printf("  %6.1f ms posted frame %u (rd %x)\n", (now() - w) * 1000, k, R(sdc, HW_RD));
				k++;
				lint = 0;
			}
			usleep(100);
		}
		stop();
		return;
	}
	if (probe) {
		for (k = 0; k < 3; k++) {
			uint32_t last[4] = { ~0u, ~0u, ~0u, ~0u };
			double w;

			W(play, INT, 0xf);
			post(k * FRAME_BYTES, FRAME_BYTES);
			w = now();
			printf("posted frame %u\n", k);
			while (now() - w < 0.1) {
				uint32_t v[4] = { R(play, INT), R(sdc, HW_RD), R(sdc, PLAY_PCMLEN),
						  R(sdc, COMMIT) };

				if (memcmp(v, last, sizeof(v))) {
					printf("  %6.1f ms INT %x rd %x played %08x commit %x\n",
					       (now() - w) * 1000, v[0], v[1], v[2], v[3]);
					memcpy(last, v, sizeof(v));
				}
				usleep(200);
			}
		}
		stop();
		regs();
		return;
	}

	t0 = now();
	end = t0 + secs;
	while (now() < end) {
		double w;

		if (src) {				/* next frame from stdin */
			uint8_t *f = (uint8_t *)ring + k * FRAME_BYTES;
			size_t got = fread(f, 1, FRAME_BYTES, src);

			if (!got)
				break;
			memset(f + got, 0, FRAME_BYTES - got);
		}
		W(play, INT, 2);
		post(k * FRAME_BYTES, FRAME_BYTES);
		posted++;
		k = (k + 1) % NFRAMES;
		w = now();
		while (!(R(play, INT) & 2) && now() - w < 0.2)
			usleep(500);
		if (!(R(play, INT) & 2) && ++timeouts <= 2) {
			printf("frame %u not taken after 200 ms\n", posted);
			regs();
		}
	}
	stop();
	printf("posted %u frames (%.1f s of audio) in %.1f s, %u timeouts\n", posted,
	       posted * 0.032, now() - t0, timeouts);
}

int main(int argc, char **argv)
{
	int fd = open("/dev/mem", O_RDWR | O_SYNC), i;
	uint8_t *h;

	if (fd < 0) {
		perror("/dev/mem");
		return 1;
	}
	cfg = map(fd, CFG, 0x1000);
	play = map(fd, PLAY, 0x1000);
	sdc = map(fd, SDC, 0x1000);
	atop = map(fd, ATOP, 0x1000);
	h = (uint8_t *)map(fd, HDMI, 0x20000);
	hdmi = (volatile uint32_t *)h;		/* byte registers at index*4 */
	for (i = 1; i < argc; i++)
		if (!strcmp(argv[i], "-x"))
			probe = 1;
		else if (!strcmp(argv[i], "-q"))
			probe = 2;
		else if (argv[i][0] && argv[i][1] == '=') {
			unsigned int v = strtoul(argv[i] + 2, NULL, 0);

			switch (argv[i][0]) {
			case 'w': opt_w = v; break;
			case 'n': opt_n = v; break;
			case 's': opt_s = v; break;
			case 'e': opt_e = v; break;
			}
		}

	if (argc >= 2 && !strcmp(argv[1], "regs"))
		regs();
	else if (argc >= 2 && !strcmp(argv[1], "stop"))
		stop();
	else if (argc >= 2 && !strcmp(argv[1], "play")) {
		src = argc > 2 && strcmp(argv[2], "-") ? fopen(argv[2], "rb") : stdin;
		if (!src) {
			perror(argv[2]);
			return 1;
		}
		setvbuf(src, NULL, _IOFBF, 1 << 20);
		tone(1e9, 0);
	} else if (argc >= 2 && !strcmp(argv[1], "tone"))
		tone(argc > 2 && argv[2][0] != '-' ? atof(argv[2]) : 5,
		     argc > 3 && argv[3][0] != '-' ? atof(argv[3]) : 1000);
	else {
		fprintf(stderr, "usage: i2splay tone [seconds] [hz] [-x] | regs | stop\n");
		return 2;
	}
	return 0;
}
