// SPDX-License-Identifier: GPL-2.0
/*
 * ppshow: put an NV12 frame on the GX6605S video plane ("PP"/VPP layer of
 * the VPU at 0x04800000) through /dev/mem, scaled to the full 1920x1080
 * output. Register sequence from the vendor AV SDK (gx3201_vpu_layer.c
 * gx3201vpp_view_port/enable, gx3200_video_disp.c display descriptors).
 *
 *   ppshow load frame.nv12 W H [phys]  copy the frame to phys (default the
 *                                       top of the video pool) and show it
 *   ppshow show phys W H [stride]       show a frame already in memory
 *   ppshow osd on|off                   console OSD layer on/off
 *   ppshow off                          video plane off, OSD back on
 *   ppshow regs                         dump the layer registers
 *
 * The video plane reads frames through a ring of 8 display descriptors
 * (DISPn_CTRL: Y top/bottom field, CbCr top/bottom field, flags); all 8 get
 * the same frame, so the picture holds without anyone feeding the ring.
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#define VPU		0x04800000
#define PP_CTRL		0x000
#define PP_V_PHASE	0x004
#define PP_POSITION	0x008
#define PP_SOURCE_SIZE	0x00c
#define PP_VIEW_SIZE	0x010
#define PP_ZOOM		0x014
#define PP_FRAME_STRIDE	0x018
#define PP_FILTER_SIGN	0x01c
#define PP_PHASE_0_H	0x020
#define PP_PHASE_0_V	0x024
#define PP_DISP_CTRL	0x028
#define PP_DISP_R_PTR	0x02c
#define PP_BACK_COLOR	0x030
#define PIC_CTRL	0x040
#define OSD_CTRL	0x090
#define MIX_CTRL	0x0dc
#define SCAN_LINE	0x0e4
#define SYS_PARA	0x0e8
#define BUFF_CTRL1	0x0ec
#define PP_PARA_H	0x200
#define PP_PARA_V	0x300
#define DISP0_CTRL	0x500

#define OUT_W		1920
#define OUT_H		1080
#define POOL_TOP	0x12700000	/* last MB of the video pool */

static const uint32_t phase_normal[64] = {	/* sPhaseNomal */
	0x10909010, 0x00ff0100, 0x01ff0200, 0x02ff0300,
	0x03ff0400, 0x04ff0500, 0x05fe0700, 0x06fe0800,
	0x07fd0a00, 0x07fc0b00, 0x08fc0c00, 0x09fb0e00,
	0x09fa1001, 0x0af91201, 0x0bf81401, 0x0bf71501,
	0x0cf61701, 0x0cf51801, 0x0df41b02, 0x0df31c02,
	0x0ef11f02, 0x0ef02002, 0x0fef2303, 0x0fed2503,
	0x10ec2703, 0x10ea2903, 0x10e92b04, 0x10e72d04,
	0x11e53004, 0x11e33305, 0x11e13505, 0x11df3705,
	0x12de3a06, 0x12dc3c06, 0x12da3e06, 0x12d74106,
	0x12d54407, 0x12d34607, 0x12d14807, 0x12cf4b08,
	0x12cd4d08, 0x12ca5008, 0x12c85309, 0x12c65509,
	0x12c35809, 0x12c15b0a, 0x12bf5d0a, 0x12bc600a,
	0x12ba630b, 0x12b7660b, 0x12b5680b, 0x12b26b0b,
	0x12b06e0c, 0x12ad710c, 0x12aa750d, 0x11a8760d,
	0x11a5790d, 0x11a27d0e, 0x11a07f0e, 0x119d820e,
	0x109a840e, 0x1098870f, 0x10958a0f, 0x10928d0f,
};

static volatile uint32_t *vpu;
static int memfd;

static uint32_t rd(unsigned int o) { return vpu[o / 4]; }
static void wr(unsigned int o, uint32_t v) { vpu[o / 4] = v; }
static void setf(unsigned int o, uint32_t mask, unsigned int shift, uint32_t v)
{
	wr(o, (rd(o) & ~mask) | ((v << shift) & mask));
}

static void regs(void)
{
	printf("PP_CTRL %08x DISP_CTRL %08x (queued %u) R_PTR %08x SCAN %08x\n",
	       rd(PP_CTRL), rd(PP_DISP_CTRL), (rd(PP_DISP_CTRL) >> 16) & 0xff,
	       rd(PP_DISP_R_PTR), rd(SCAN_LINE));
	printf("SRC %08x VIEW %08x POS %08x ZOOM %08x STRIDE %08x VPH %08x BUFF1 %08x\n",
	       rd(PP_SOURCE_SIZE), rd(PP_VIEW_SIZE), rd(PP_POSITION), rd(PP_ZOOM),
	       rd(PP_FRAME_STRIDE), rd(PP_V_PHASE), rd(BUFF_CTRL1));
	printf("OSD_CTRL %08x PIC_CTRL %08x MIX_CTRL %08x SYS_PARA %08x\n",
	       rd(OSD_CTRL), rd(PIC_CTRL), rd(MIX_CTRL), rd(SYS_PARA));
	printf("DISP0 %08x %08x %08x %08x .. %08x\n", rd(DISP0_CTRL), rd(DISP0_CTRL + 4),
	       rd(DISP0_CTRL + 8), rd(DISP0_CTRL + 12), rd(DISP0_CTRL + 28));
}

static void show(uint32_t phys, unsigned int w, unsigned int h, unsigned int stride)
{
	uint32_t uv = phys + stride * ((h + 15) & ~15u);
	unsigned int hzoom = ((w - 1) << 12) / (OUT_W - 1);
	unsigned int vzoom = ((h - 1) << 12) / (OUT_H - 1);
	unsigned int req = (w / 4) / 128 * 128, i;

	if (req < 128)
		req = 128;
	if (req > 896)
		req = 896;

	setf(PP_CTRL, 1, 0, 0);				/* plane off */
	setf(PP_DISP_CTRL, 1 << 12, 12, 1);		/* queue reset */
	for (i = 0; i < 100000 && (rd(SCAN_LINE) & 0x3ff) < 50; i++)
		;
	setf(PP_DISP_CTRL, 1 << 12, 12, 0);

	setf(PP_FRAME_STRIDE, 0x3fff, 0, stride);
	setf(PP_CTRL, 3 << 6, 6, 3);			/* frame play mode */
	setf(BUFF_CTRL1, 0x7ff << 16, 16, req);
	wr(PP_POSITION, 0);
	wr(PP_VIEW_SIZE, (OUT_H << 16) | OUT_W);
	wr(PP_ZOOM, (vzoom << 16) | hzoom);		/* as the vendor calls it */
	wr(PP_SOURCE_SIZE, (h << 16) | (w & ~7u));
	wr(PP_V_PHASE, 0);				/* progressive out, frame */
	setf(PP_CTRL, 3 << 2, 2, 0);			/* no 2:1 downscale */
	wr(PP_FILTER_SIGN, 0x99999);
	wr(PP_PHASE_0_H, hzoom == 4096 ? 0x00ff0000 : 0x00ff0100);
	wr(PP_PHASE_0_V, vzoom == 4096 ? 0x00ff0000 : 0x00ff0100);
	for (i = 0; i < 64; i++) {
		wr(PP_PARA_H + 4 * i, phase_normal[i]);
		wr(PP_PARA_V + 4 * i, phase_normal[i]);
	}

	for (i = 0; i < 8; i++) {			/* same frame everywhere */
		unsigned int d = DISP0_CTRL + 32 * i;

		wr(d + 0, phys);			/* Y top field */
		wr(d + 4, phys + stride);		/* Y bottom field */
		wr(d + 8, uv);				/* CbCr top */
		wr(d + 12, uv + stride);		/* CbCr bottom */
		wr(d + 28, 1 << 1);			/* DISP_MODE_FRAME */
	}
	setf(PP_CTRL, 1, 0, 1);				/* plane on */
	printf("showing %ux%u (stride %u) at %#x, zoom h %u v %u\n", w, h, stride,
	       phys, hzoom, vzoom);
}

int main(int argc, char **argv)
{
	memfd = open("/dev/mem", O_RDWR | O_SYNC);
	if (memfd < 0) {
		perror("/dev/mem");
		return 1;
	}
	vpu = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, memfd, VPU);
	if (vpu == MAP_FAILED) {
		perror("mmap vpu");
		return 1;
	}
	if (argc >= 2 && !strcmp(argv[1], "regs")) {
		regs();
	} else if (argc >= 3 && !strcmp(argv[1], "osd")) {
		setf(OSD_CTRL, 1, 0, !strcmp(argv[2], "on"));
	} else if (argc >= 5 && !strcmp(argv[1], "dump")) {
		size_t size = strtoul(argv[3], NULL, 0);
		void *src = mmap(NULL, size, PROT_READ, MAP_SHARED, memfd,
				 strtoul(argv[2], NULL, 0));
		FILE *f = fopen(argv[4], "wb");

		if (src == MAP_FAILED || !f) {
			perror("dump");
			return 1;
		}
		fwrite(src, 1, size, f);
		fclose(f);
	} else if (argc >= 2 && !strcmp(argv[1], "off")) {
		setf(PP_CTRL, 1, 0, 0);
		setf(OSD_CTRL, 1, 0, 1);
	} else if (argc >= 5 && !strcmp(argv[1], "show")) {
		unsigned int w = strtoul(argv[3], NULL, 0);

		show(strtoul(argv[2], NULL, 0), w, strtoul(argv[4], NULL, 0),
		     argc > 5 ? strtoul(argv[5], NULL, 0) : (w + 15) & ~15u);
		regs();
	} else if (argc >= 5 && !strcmp(argv[1], "load")) {
		unsigned int w = strtoul(argv[3], NULL, 0), h = strtoul(argv[4], NULL, 0);
		uint32_t phys = argc > 5 ? strtoul(argv[5], NULL, 0) : POOL_TOP;
		unsigned int stride = (w + 15) & ~15u;
		size_t size = stride * ((h + 15) & ~15u) * 3 / 2;
		int fd = open(argv[2], O_RDONLY);
		void *dst;

		if (fd < 0) {
			perror(argv[2]);
			return 1;
		}
		dst = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, memfd, phys);
		if (dst == MAP_FAILED) {
			perror("mmap frame");
			return 1;
		}
		if (read(fd, dst, size) != (ssize_t)size)
			fprintf(stderr, "short read\n");
		msync(dst, size, MS_SYNC);
		show(phys, w, h, stride);
		regs();
	} else {
		fprintf(stderr, "usage: ppshow load f.nv12 W H [phys] | show phys W H [stride] | osd on|off | off | regs\n");
		return 2;
	}
	return 0;
}
