// SPDX-License-Identifier: GPL-2.0
/*
 * vdectest: drive the gx6605s-vdec V4L2 stateful decoder with an
 * elementary stream split into frames by an index file ("pos size" per
 * line, e.g. from ffprobe -show_packets), the way a player would: OUTPUT
 * frames in, source-change event, CAPTURE setup, drain with DECODER_CMD
 * STOP, stop at the LAST buffer.
 *
 * usage: vdectest [-d] /dev/videoN mpeg2|h264 stream.es stream.idx [out.nv12]
 * out.nv12 receives every decoded frame (coded size, NV12) in display order.
 * -d plays the frames on the video plane (VPU "PP" layer, scaled to
 * 1920x1080) at 25 fps straight from the capture buffers: one display
 * descriptor per frame, the frame on screen is held (not queued back to
 * the decoder) until the next one has replaced it. Needs /dev/mem.
 */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <linux/videodev2.h>

#ifndef V4L2_PIX_FMT_MPEG2
#define V4L2_PIX_FMT_MPEG2 v4l2_fourcc('M', 'P', 'G', '2')
#endif
#ifndef V4L2_EVENT_SOURCE_CHANGE
#define V4L2_EVENT_SOURCE_CHANGE 5
#endif
#ifndef V4L2_CID_MIN_BUFFERS_FOR_CAPTURE
#define V4L2_CID_MIN_BUFFERS_FOR_CAPTURE (V4L2_CID_BASE + 39)
#endif
#ifndef V4L2_DEC_CMD_STOP
#define V4L2_DEC_CMD_STOP 1
#endif

#define NOUT 4
#define MAXCAP 32

static int fd;
static const uint8_t *es;
static long *fpos, *fsize;
static int nframes, next_in;

struct mbuf { void *p; size_t len; };
static struct mbuf outb[NOUT], capb[MAXCAP];
static int ncap, cap_on;

static double now(void);
static void die(const char *what);

/* ---- display on the video plane (see ppshow.c) ---- */
#define VPU		0x04800000
static int disp;
static volatile uint32_t *vpu;
static uint32_t capphys[MAXCAP];
static unsigned int capw, caph, capstride;
static int shown = -1, wi;
static double next_t;

static const uint32_t phase_normal[64] = {	/* vendor sPhaseNomal */
	0x10909010, 0x00ff0100, 0x01ff0200, 0x02ff0300, 0x03ff0400, 0x04ff0500, 0x05fe0700, 0x06fe0800,
	0x07fd0a00, 0x07fc0b00, 0x08fc0c00, 0x09fb0e00, 0x09fa1001, 0x0af91201, 0x0bf81401, 0x0bf71501,
	0x0cf61701, 0x0cf51801, 0x0df41b02, 0x0df31c02, 0x0ef11f02, 0x0ef02002, 0x0fef2303, 0x0fed2503,
	0x10ec2703, 0x10ea2903, 0x10e92b04, 0x10e72d04, 0x11e53004, 0x11e33305, 0x11e13505, 0x11df3705,
	0x12de3a06, 0x12dc3c06, 0x12da3e06, 0x12d74106, 0x12d54407, 0x12d34607, 0x12d14807, 0x12cf4b08,
	0x12cd4d08, 0x12ca5008, 0x12c85309, 0x12c65509, 0x12c35809, 0x12c15b0a, 0x12bf5d0a, 0x12bc600a,
	0x12ba630b, 0x12b7660b, 0x12b5680b, 0x12b26b0b, 0x12b06e0c, 0x12ad710c, 0x12aa750d, 0x11a8760d,
	0x11a5790d, 0x11a27d0e, 0x11a07f0e, 0x119d820e, 0x109a840e, 0x1098870f, 0x10958a0f, 0x10928d0f,
};

static uint32_t vrd(unsigned int o) { return vpu[o / 4]; }
static void vwr(unsigned int o, uint32_t v) { vpu[o / 4] = v; }
static void vsetf(unsigned int o, uint32_t mask, unsigned int sh, uint32_t v)
{
	vwr(o, (vrd(o) & ~mask) | ((v << sh) & mask));
}

/* physical addresses of the capture buffers, from the driver (sysfs) */
static void read_phys(void)
{
	FILE *f = fopen("/sys/bus/platform/devices/4200000.video-decoder/frame_phys", "r");
	unsigned int idx;
	unsigned long a;
	int n = 0;

	if (!f)
		die("frame_phys");
	while (fscanf(f, "%u %li", &idx, (long *)&a) == 2)
		if (idx < MAXCAP) {
			capphys[idx] = a;
			n++;
		}
	fclose(f);
	if (n < ncap)
		die("frame_phys: buffers missing");
}

static void pp_setup(void)
{
	unsigned int hzoom = ((capw - 1) << 12) / (1920 - 1);
	unsigned int vzoom = ((caph - 1) << 12) / (1080 - 1);
	unsigned int req = (capw / 4) / 128 * 128, i;
	int m = open("/dev/mem", O_RDWR | O_SYNC);

	vpu = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, m, VPU);
	if (m < 0 || vpu == MAP_FAILED)
		die("/dev/mem vpu");
	if (req < 128)
		req = 128;
	if (req > 896)
		req = 896;
	vsetf(0x000, 1, 0, 0);				/* plane off */
	vsetf(0x028, 1 << 12, 12, 1);			/* descriptor queue reset */
	for (i = 0; i < 100000 && (vrd(0x0e4) & 0x3ff) < 50; i++)
		;
	vsetf(0x028, 1 << 12, 12, 0);
	vsetf(0x018, 0x3fff, 0, capstride);		/* frame stride */
	vsetf(0x000, 3 << 6, 6, 3);			/* frame play mode */
	vsetf(0x0ec, 0x7ff << 16, 16, req);
	vwr(0x008, 0);					/* position */
	vwr(0x010, (1080 << 16) | 1920);		/* view */
	vwr(0x014, (vzoom << 16) | hzoom);
	vwr(0x00c, (caph << 16) | (capw & ~7u));	/* source */
	vwr(0x004, 0);
	vsetf(0x000, 3 << 2, 2, 0);
	vwr(0x01c, 0x99999);
	vwr(0x020, 0x00ff0100);
	vwr(0x024, 0x00ff0100);
	for (i = 0; i < 64; i++) {
		vwr(0x200 + 4 * i, phase_normal[i]);
		vwr(0x300 + 4 * i, phase_normal[i]);
	}
	vsetf(0x090, 1, 0, 0);				/* console OSD off */
	wi = 0;
	next_t = now();
}

/* queue one frame; returns once the plane has taken it */
static void pp_show(int idx)
{
	uint32_t y = capphys[idx], uv = y + capstride * caph;
	unsigned int d = 0x500 + 32 * wi, i;
	double t = now();

	if (next_t > t)
		usleep((next_t - t) * 1e6);
	next_t += 0.040;
	if (next_t < now() - 0.2)
		next_t = now();			/* fell behind: resync */
	vwr(d + 0, y);
	vwr(d + 4, y + capstride);
	vwr(d + 8, uv);
	vwr(d + 12, uv + capstride);
	vwr(d + 28, 1 << 1);				/* frame mode */
	wi = (wi + 1) & 7;
	vsetf(0x000, 1, 0, 1);				/* plane on */
	for (i = 0; i < 100 && ((vrd(0x028) >> 16) & 0xff); i++)
		usleep(1000);				/* consumed at the next vsync */
}

static void pp_off(void)
{
	vsetf(0x000, 1, 0, 0);
	vsetf(0x090, 1, 0, 1);
}

static double now(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec / 1e9;
}

static void die(const char *what)
{
	fprintf(stderr, "%s: %s\n", what, strerror(errno));
	exit(1);
}

static void xioctl(unsigned long req, void *arg, const char *what)
{
	if (ioctl(fd, req, arg) < 0)
		die(what);
}

static void queue_out(int idx)
{
	struct v4l2_plane pl = {};
	struct v4l2_buffer b = {};
	long len = fsize[next_in];

	if (len > (long)outb[idx].len) {
		fprintf(stderr, "frame %d too big (%ld)\n", next_in, len);
		exit(1);
	}
	memcpy(outb[idx].p, es + fpos[next_in], len);
	b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	b.memory = V4L2_MEMORY_MMAP;
	b.index = idx;
	b.m.planes = &pl;
	b.length = 1;
	pl.bytesused = len;
	b.timestamp.tv_sec = next_in / 25;		/* frame number as time */
	b.timestamp.tv_usec = (next_in % 25) * 40000;
	xioctl(VIDIOC_QBUF, &b, "QBUF out");
	next_in++;
}

static void setup_capture(void)
{
	struct v4l2_format f = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE };
	struct v4l2_control c = { .id = V4L2_CID_MIN_BUFFERS_FOR_CAPTURE };
	struct v4l2_requestbuffers rb = {};
	struct v4l2_selection sel = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
				      .target = V4L2_SEL_TGT_COMPOSE };
	int i, type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

	xioctl(VIDIOC_G_FMT, &f, "G_FMT cap");
	xioctl(VIDIOC_G_CTRL, &c, "G_CTRL min bufs");
	ioctl(fd, VIDIOC_G_SELECTION, &sel);
	printf("capture: %.4s %ux%u stride %u size %u, visible %ux%u+%d+%d, min %d buffers\n",
	       (char *)&f.fmt.pix_mp.pixelformat, f.fmt.pix_mp.width,
	       f.fmt.pix_mp.height, f.fmt.pix_mp.plane_fmt[0].bytesperline,
	       f.fmt.pix_mp.plane_fmt[0].sizeimage, sel.r.width, sel.r.height,
	       sel.r.left, sel.r.top, c.value);
	rb.type = type;
	rb.memory = V4L2_MEMORY_MMAP;
	rb.count = c.value;
	xioctl(VIDIOC_REQBUFS, &rb, "REQBUFS cap");
	ncap = rb.count;
	capw = f.fmt.pix_mp.width;
	caph = f.fmt.pix_mp.height;
	capstride = f.fmt.pix_mp.plane_fmt[0].bytesperline;
	for (i = 0; i < ncap; i++) {
		struct v4l2_plane pl = {};
		struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_MMAP,
					 .index = i, .m.planes = &pl, .length = 1 };

		xioctl(VIDIOC_QUERYBUF, &b, "QUERYBUF cap");
		capb[i].len = pl.length;
		capb[i].p = mmap(NULL, pl.length, PROT_READ, MAP_SHARED, fd,
				 pl.m.mem_offset);
		if (capb[i].p == MAP_FAILED)
			die("mmap cap");
		xioctl(VIDIOC_QBUF, &b, "QBUF cap");
	}
	xioctl(VIDIOC_STREAMON, &type, "STREAMON cap");
	cap_on = 1;
	if (disp) {
		read_phys();
		pp_setup();
	}
}

int main(int argc, char **argv)
{
	struct v4l2_format f = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE };
	struct v4l2_requestbuffers rb = {};
	struct v4l2_event_subscription sub = {};
	int type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, i, done = 0, got = 0,
	    stop_sent = 0, efd, out_free[NOUT], nfree = 0;
	FILE *idx, *out = NULL;
	struct stat st;
	double t0 = 0;
	long a, b;

	if (argc > 1 && !strcmp(argv[1], "-d")) {
		disp = 1;
		argv++;
		argc--;
	}
	if (argc < 5) {
		fprintf(stderr, "usage: %s [-d] /dev/videoN mpeg2|h264 stream.es stream.idx [out.nv12]\n", argv[0]);
		return 2;
	}
	efd = open(argv[3], O_RDONLY);
	if (efd < 0 || fstat(efd, &st))
		die(argv[3]);
	es = mmap(NULL, st.st_size, PROT_READ, MAP_PRIVATE, efd, 0);
	idx = fopen(argv[4], "r");
	if (es == MAP_FAILED || !idx)
		die("input");
	fpos = calloc(100000, sizeof(long));
	fsize = calloc(100000, sizeof(long));
	while (nframes < 100000 && fscanf(idx, "%ld %ld", &a, &b) == 2) {
		fpos[nframes] = a;
		fsize[nframes++] = b;
	}
	if (argc > 5 && !(out = fopen(argv[5], "wb")))
		die(argv[5]);

	fd = open(argv[1], O_RDWR | O_NONBLOCK);
	if (fd < 0)
		die(argv[1]);
	f.fmt.pix_mp.pixelformat = strcmp(argv[2], "h264") ? V4L2_PIX_FMT_MPEG2
							    : V4L2_PIX_FMT_H264;
	f.fmt.pix_mp.num_planes = 1;
	f.fmt.pix_mp.plane_fmt[0].sizeimage = 512 * 1024;
	xioctl(VIDIOC_S_FMT, &f, "S_FMT out");
	sub.type = V4L2_EVENT_SOURCE_CHANGE;
	xioctl(VIDIOC_SUBSCRIBE_EVENT, &sub, "SUBSCRIBE src change");
	sub.type = V4L2_EVENT_EOS;
	xioctl(VIDIOC_SUBSCRIBE_EVENT, &sub, "SUBSCRIBE eos");

	rb.type = type;
	rb.memory = V4L2_MEMORY_MMAP;
	rb.count = NOUT;
	xioctl(VIDIOC_REQBUFS, &rb, "REQBUFS out");
	for (i = 0; i < NOUT; i++) {
		struct v4l2_plane pl = {};
		struct v4l2_buffer qb = { .type = type, .memory = V4L2_MEMORY_MMAP,
					  .index = i, .m.planes = &pl, .length = 1 };

		xioctl(VIDIOC_QUERYBUF, &qb, "QUERYBUF out");
		outb[i].len = pl.length;
		outb[i].p = mmap(NULL, pl.length, PROT_READ | PROT_WRITE,
				 MAP_SHARED, fd, pl.m.mem_offset);
		if (outb[i].p == MAP_FAILED)
			die("mmap out");
		if (next_in < nframes)
			queue_out(i);
		else
			out_free[nfree++] = i;
	}
	printf("%s: %d frames, %ld bytes\n", argv[3], nframes, (long)st.st_size);
	t0 = now();
	xioctl(VIDIOC_STREAMON, &type, "STREAMON out");

	while (!done) {
		struct pollfd p = { .fd = fd, .events = POLLIN | POLLOUT | POLLPRI };
		int r = poll(&p, 1, 3000);

		if (r == 0) {
			fprintf(stderr, "timeout: %d frames in, %d out\n", next_in, got);
			break;
		}
		if (p.revents & POLLPRI) {
			struct v4l2_event ev;

			while (!ioctl(fd, VIDIOC_DQEVENT, &ev)) {
				if (ev.type == V4L2_EVENT_SOURCE_CHANGE && !cap_on)
					setup_capture();
				else if (ev.type == V4L2_EVENT_EOS)
					printf("EOS event\n");
			}
		}
		for (;;) {		/* consumed OUTPUT buffers */
			struct v4l2_plane pl = {};
			struct v4l2_buffer qb = { .type = type, .memory = V4L2_MEMORY_MMAP,
						  .m.planes = &pl, .length = 1 };

			if (ioctl(fd, VIDIOC_DQBUF, &qb))
				break;
			out_free[nfree++] = qb.index;
		}
		while (nfree && next_in < nframes)
			queue_out(out_free[--nfree]);
		if (next_in == nframes && !stop_sent) {
			struct v4l2_decoder_cmd dc = { .cmd = V4L2_DEC_CMD_STOP };

			xioctl(VIDIOC_DECODER_CMD, &dc, "DECODER_CMD stop");
			stop_sent = 1;
		}
		while (cap_on) {	/* decoded frames */
			struct v4l2_plane pl = {};
			struct v4l2_buffer qb = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
						  .memory = V4L2_MEMORY_MMAP,
						  .m.planes = &pl, .length = 1 };

			if (ioctl(fd, VIDIOC_DQBUF, &qb))
				break;
			if (pl.bytesused) {
				if (got < 5 || (qb.flags & V4L2_BUF_FLAG_ERROR))
					printf("frame %d: buffer %u ts %ld.%06ld%s\n", got,
					       qb.index, (long)qb.timestamp.tv_sec,
					       (long)qb.timestamp.tv_usec,
					       qb.flags & V4L2_BUF_FLAG_ERROR ? " ERROR" : "");
				if (out)
					fwrite(capb[qb.index].p, 1, pl.bytesused, out);
				got++;
			}
			if (qb.flags & V4L2_BUF_FLAG_LAST) {
				done = 1;
				break;
			}
			if (disp && pl.bytesused) {
				int prev = shown;

				pp_show(qb.index);
				shown = qb.index;
				if (prev < 0)
					continue;
				qb.index = prev;	/* off screen now */
			}
			xioctl(VIDIOC_QBUF, &qb, "QBUF cap");
		}
	}
	t0 = now() - t0;
	printf("decoded %d of %d frames in %.2f s (%.1f fps)%s\n", got, nframes,
	       t0, got / t0, done ? ", LAST seen" : "");
	if (out)
		fclose(out);
	if (disp) {
		sleep(1);
		pp_off();
	}
	return done ? 0 : 1;
}
