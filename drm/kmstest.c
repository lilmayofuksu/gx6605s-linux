// SPDX-License-Identifier: GPL-2.0
/*
 * kmstest: minimal KMS mode-set test on raw DRM ioctls (no libdrm).
 *   kmstest                 list the connector's modes
 *   kmstest <idx> [s] [565] [flip]
 *                           set mode <idx> with a colour-bar dumb buffer for
 *                           s seconds (default 10), XRGB8888 or RGB565; flip:
 *                           instead time s seconds of WAIT_VBLANK, then s
 *                           seconds of page flips (events) between the bars
 *                           and their mirror image
 * On exit the fbdev console restores its own mode.
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <drm/drm.h>
#include <drm/drm_mode.h>

#ifndef DRM_FORMAT_XRGB8888
#define fourcc(a, b, c, d) ((uint32_t)(a) | ((uint32_t)(b) << 8) | ((uint32_t)(c) << 16) | ((uint32_t)(d) << 24))
#define DRM_FORMAT_XRGB8888 fourcc('X', 'R', '2', '4')
#define DRM_FORMAT_RGB565 fourcc('R', 'G', '1', '6')
#endif

static int fd;

static void *xcalloc(size_t n, size_t s)
{
	void *p = calloc(n ? n : 1, s);

	if (!p)
		exit(1);
	return p;
}

static int io(unsigned long req, void *arg)
{
	int r = ioctl(fd, req, arg);

	if (r)
		perror("ioctl");
	return r;
}

int main(int argc, char **argv)
{
	struct drm_mode_card_res res = { 0 };
	struct drm_mode_get_connector conn = { 0 };
	struct drm_mode_modeinfo *modes;
	uint32_t *conns, *crtcs, *encs;
	int i, secs = 10, bpp = 32, flip = 0;

	fd = open("/dev/dri/card0", O_RDWR);
	if (fd < 0) {
		perror("card0");
		return 1;
	}
	if (io(DRM_IOCTL_MODE_GETRESOURCES, &res))
		return 1;
	conns = xcalloc(res.count_connectors, 4);
	crtcs = xcalloc(res.count_crtcs, 4);
	encs = xcalloc(res.count_encoders, 4);
	res.connector_id_ptr = (uintptr_t)conns;
	res.crtc_id_ptr = (uintptr_t)crtcs;
	res.encoder_id_ptr = (uintptr_t)encs;
	res.count_fbs = 0;
	if (io(DRM_IOCTL_MODE_GETRESOURCES, &res))
		return 1;

	conn.connector_id = conns[0];
	if (io(DRM_IOCTL_MODE_GETCONNECTOR, &conn))
		return 1;
	modes = xcalloc(conn.count_modes, sizeof(*modes));
	conn.modes_ptr = (uintptr_t)modes;
	conn.count_props = 0;
	conn.count_encoders = 0;
	if (io(DRM_IOCTL_MODE_GETCONNECTOR, &conn))
		return 1;

	if (argc < 2) {
		printf("connector %u: %s, %u modes\n", conn.connector_id,
		       conn.connection == 1 ? "connected" : "not connected", conn.count_modes);
		for (i = 0; i < (int)conn.count_modes; i++) {
			struct drm_mode_modeinfo *m = &modes[i];

			printf("%2d %s %uHz clk %u h %u/%u/%u/%u v %u/%u/%u/%u flags 0x%x type 0x%x\n",
			       i, m->name, m->vrefresh, m->clock, m->hdisplay, m->hsync_start,
			       m->hsync_end, m->htotal, m->vdisplay, m->vsync_start,
			       m->vsync_end, m->vtotal, m->flags, m->type);
		}
		return 0;
	}

	i = atoi(argv[1]);
	if (argc > 2)
		secs = atoi(argv[2]);
	for (int a = 3; a < argc; a++) {
		if (!strcmp(argv[a], "565"))
			bpp = 16;
		else if (!strcmp(argv[a], "flip"))
			flip = 1;
	}
	if (i < 0 || i >= (int)conn.count_modes)
		return 1;
	struct drm_mode_modeinfo *m = &modes[i];

	struct drm_mode_create_dumb cd = { .width = m->hdisplay, .height = m->vdisplay, .bpp = bpp };
	if (io(DRM_IOCTL_MODE_CREATE_DUMB, &cd))
		return 1;
	struct drm_mode_fb_cmd2 fb = {
		.width = m->hdisplay, .height = m->vdisplay,
		.pixel_format = bpp == 32 ? DRM_FORMAT_XRGB8888 : DRM_FORMAT_RGB565,
		.handles = { cd.handle }, .pitches = { cd.pitch },
	};
	if (io(DRM_IOCTL_MODE_ADDFB2, &fb))
		return 1;
	struct drm_mode_map_dumb md = { .handle = cd.handle };
	if (io(DRM_IOCTL_MODE_MAP_DUMB, &md))
		return 1;
	uint8_t *px = mmap(0, cd.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, md.offset);
	if (px == MAP_FAILED) {
		perror("mmap");
		return 1;
	}

	/* 8 colour bars, white 4-px frame, red 64x64 top-left marker */
	static const uint32_t bars[8] = { 0xffffff, 0xffff00, 0x00ffff, 0x00ff00,
					  0xff00ff, 0xff0000, 0x0000ff, 0x000000 };
	uint32_t *row = xcalloc(m->hdisplay, 4);
	for (int y = 0; y < m->vdisplay; y++) {
		for (int x = 0; x < m->hdisplay; x++) {
			uint32_t c = bars[x * 8 / m->hdisplay];

			if (x < 4 || y < 4 || x >= m->hdisplay - 4 || y >= m->vdisplay - 4)
				c = 0xffffff;
			else if (x < 64 && y < 64)
				c = 0xff0000;
			row[x] = c;
		}
		if (bpp == 32) {
			memcpy(px + y * cd.pitch, row, m->hdisplay * 4);
		} else {
			uint16_t *p = (uint16_t *)(px + y * cd.pitch);

			for (int x = 0; x < m->hdisplay; x++)
				p[x] = ((row[x] >> 8) & 0xf800) | ((row[x] >> 5) & 0x07e0) |
				       ((row[x] >> 3) & 0x001f);
		}
	}

	struct drm_mode_crtc sc = {
		.crtc_id = crtcs[0], .fb_id = fb.fb_id, .set_connectors_ptr = (uintptr_t)&conn.connector_id,
		.count_connectors = 1, .mode = *m, .mode_valid = 1,
	};
	if (io(DRM_IOCTL_MODE_SETCRTC, &sc))
		return 1;
	printf("set %s@%u (%d bpp) for %d s\n", m->name, m->vrefresh, bpp, secs);
	fflush(stdout);
	if (!flip) {
		sleep(secs);
		return 0;
	}

	/* second buffer: the bars mirrored, to make flips visible */
	struct drm_mode_create_dumb cd2 = { .width = m->hdisplay, .height = m->vdisplay, .bpp = bpp };
	if (io(DRM_IOCTL_MODE_CREATE_DUMB, &cd2))
		return 1;
	struct drm_mode_fb_cmd2 fb2 = fb;
	fb2.handles[0] = cd2.handle;
	fb2.pitches[0] = cd2.pitch;
	if (io(DRM_IOCTL_MODE_ADDFB2, &fb2))
		return 1;
	struct drm_mode_map_dumb md2 = { .handle = cd2.handle };
	if (io(DRM_IOCTL_MODE_MAP_DUMB, &md2))
		return 1;
	uint8_t *px2 = mmap(0, cd2.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, md2.offset);
	if (px2 == MAP_FAILED)
		return 1;
	int bypp = bpp / 8;
	for (int y = 0; y < m->vdisplay; y++)
		for (int x = 0; x < m->hdisplay; x++)
			memcpy(px2 + y * cd2.pitch + x * bypp,
			       px + y * cd.pitch + (m->hdisplay - 1 - x) * bypp, bypp);

	/* vblank waits: interval statistics over `secs` seconds */
	int nv = secs * m->vrefresh;
	unsigned int seq0 = 0, seq = 0;
	double t0 = 0, prev = 0, mn = 1e9, mx = 0;
	for (i = 0; i < nv; i++) {
		union drm_wait_vblank wv = { .request = { .type = _DRM_VBLANK_RELATIVE, .sequence = 1 } };

		if (io(DRM_IOCTL_WAIT_VBLANK, &wv))
			return 1;
		double t = wv.reply.tval_sec + wv.reply.tval_usec / 1e6;
		seq = wv.reply.sequence;
		if (i == 0) {
			t0 = t;
			seq0 = wv.reply.sequence;
		} else {
			double d = (t - prev) * 1e3;

			if (d < mn)
				mn = d;
			if (d > mx)
				mx = d;
		}
		prev = t;
	}
	printf("wait_vblank: %d waits, seq +%u, %.3f Hz, interval %.3f..%.3f ms\n", nv,
	       seq - seq0, (nv - 1) / (prev - t0), mn, mx);

	/* page flips with events, alternating the two buffers */
	uint32_t fbs[2] = { fb.fb_id, fb2.fb_id };
	int nf = secs * m->vrefresh;
	mn = 1e9;
	mx = 0;
	for (i = 0; i < nf; i++) {
		struct drm_mode_crtc_page_flip pf = {
			.crtc_id = crtcs[0], .fb_id = fbs[(i + 1) & 1],
			.flags = DRM_MODE_PAGE_FLIP_EVENT,
		};
		char buf[256];

		if (io(DRM_IOCTL_MODE_PAGE_FLIP, &pf))
			return 1;
		if (read(fd, buf, sizeof(buf)) < (ssize_t)sizeof(struct drm_event_vblank))
			return 1;
		struct drm_event_vblank *ev = (struct drm_event_vblank *)buf;
		double t = ev->tv_sec + ev->tv_usec / 1e6;

		if (i == 0) {
			t0 = t;
		} else {
			double d = (t - prev) * 1e3;

			if (d < mn)
				mn = d;
			if (d > mx)
				mx = d;
		}
		prev = t;
	}
	printf("page_flip: %d flips, %.3f flips/s, interval %.3f..%.3f ms\n", nf,
	       (nf - 1) / (prev - t0), mn, mx);
	return 0;
}
