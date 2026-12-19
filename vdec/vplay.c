// SPDX-License-Identifier: GPL-2.0
/*
 * vplay: play an elementary stream through the gx6605s-vdec V4L2 decoder
 * onto the DRM video plane, zero copy: the decoder's capture buffers are
 * exported as dma-bufs (VIDIOC_EXPBUF) and imported as NV12 framebuffers;
 * one atomic commit (page-flip event, non-blocking) per frame. A buffer goes
 * back to the decoder once the event says the next frame has replaced it.
 * Raw ioctls only (no libdrm).
 *
 * usage: vplay [-r fps] [-n loops] [-m hz | -I hz] [-a] [-c] [-u] [-w] /dev/videoN mpeg2|h264 stream.es stream.idx
 *   stream.idx  "pos size" per frame (ffprobe -show_entries packet=pos,size)
 *   -r fps      presentation rate (default 25)
 *   -n loops    feed the stream this many times back to back (one decoding
 *               session; the stream's own headers start each pass)
 *   -a          keep the aspect ratio of the visible picture (square pixels)
 *   -c          keep the console (OSD) on top instead of hiding it
 *   -u          UI test: an ARGB8888 OSD over the video (transparent, with a
 *               half-transparent banner, an alpha ramp and an opaque box)
 *   -m hz       switch the output to the mode of the current size at this
 *               refresh rate first (e.g. 50 for 25 fps / 50i material)
 *   -I hz       switch the output to CEA 1080i at this field rate (50 or 60),
 *               whether or not the display's EDID lists it
 *   -t file     per-frame trace: dequeue, commit and flip times (ms)
 *   -F          swap the field order the decoder reports (test aid)
 *   -w          show interlaced frames woven (default: bob, both fields in
 *               turn, from the field order the decoder reports)
 * Prints the presentation statistics at the end; the console comes back
 * when the DRM device is closed.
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
#include <drm/drm.h>
#include <drm/drm_mode.h>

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
#define V4L2_DEC_CMD_START 0
#endif
#ifndef DRM_FORMAT_ARGB8888
#define DRM_FORMAT_ARGB8888 0x34325241
#endif
#ifndef DRM_FORMAT_NV12
#define DRM_FORMAT_NV12 0x3231564e
#endif
#ifndef DRM_CLIENT_CAP_UNIVERSAL_PLANES
#define DRM_CLIENT_CAP_UNIVERSAL_PLANES 2
#endif
#ifndef DRM_CLIENT_CAP_ATOMIC
#define DRM_CLIENT_CAP_ATOMIC 3
#endif

#define NOUT 4
#define MAXCAP 32
#define CAPT V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
#define OUTT V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE

static int vfd, dfd;
static const uint8_t *es;
static long *fpos, *fsize;
static int nframes, next_in, total_in;
static void *outp[NOUT];
static size_t outlen[NOUT];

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

static void vio(unsigned long req, void *arg, const char *what)
{
	if (ioctl(vfd, req, arg) < 0)
		die(what);
}

static void dio(unsigned long req, void *arg, const char *what)
{
	if (ioctl(dfd, req, arg) < 0)
		die(what);
}

/* ---- DRM ---- */

static uint32_t crtc_id, conn_id, vplane, pplane, crtc_w, crtc_h, prop_interlace;
static double period;				/* one frame of the output mode, s */
static struct {
	uint32_t fb_id, crtc_id, src_x, src_y, src_w, src_h, crtc_x, crtc_y, crtc_w, crtc_h;
} vp, pp;				/* property ids: video plane, primary plane */

static uint32_t prop_id(uint32_t obj, uint32_t type, const char *name, uint64_t *val)
{
	struct drm_mode_obj_get_properties gp = { .obj_id = obj, .obj_type = type };
	uint32_t ids[64];
	uint64_t vals[64];
	unsigned int i;

	dio(DRM_IOCTL_MODE_OBJ_GETPROPERTIES, &gp, "GETPROPERTIES");
	if (gp.count_props > 64)
		gp.count_props = 64;
	gp.props_ptr = (uintptr_t)ids;
	gp.prop_values_ptr = (uintptr_t)vals;
	dio(DRM_IOCTL_MODE_OBJ_GETPROPERTIES, &gp, "GETPROPERTIES");
	for (i = 0; i < gp.count_props; i++) {
		struct drm_mode_get_property p = { .prop_id = ids[i] };

		dio(DRM_IOCTL_MODE_GETPROPERTY, &p, "GETPROPERTY");
		if (!strcmp(p.name, name)) {
			if (val)
				*val = vals[i];
			return ids[i];
		}
	}
	fprintf(stderr, "property %s not found\n", name);
	exit(1);
}

#define PROPS(s, obj) do { \
	(s).fb_id = prop_id(obj, DRM_MODE_OBJECT_PLANE, "FB_ID", NULL); \
	(s).crtc_id = prop_id(obj, DRM_MODE_OBJECT_PLANE, "CRTC_ID", NULL); \
	(s).src_x = prop_id(obj, DRM_MODE_OBJECT_PLANE, "SRC_X", NULL); \
	(s).src_y = prop_id(obj, DRM_MODE_OBJECT_PLANE, "SRC_Y", NULL); \
	(s).src_w = prop_id(obj, DRM_MODE_OBJECT_PLANE, "SRC_W", NULL); \
	(s).src_h = prop_id(obj, DRM_MODE_OBJECT_PLANE, "SRC_H", NULL); \
	(s).crtc_x = prop_id(obj, DRM_MODE_OBJECT_PLANE, "CRTC_X", NULL); \
	(s).crtc_y = prop_id(obj, DRM_MODE_OBJECT_PLANE, "CRTC_Y", NULL); \
	(s).crtc_w = prop_id(obj, DRM_MODE_OBJECT_PLANE, "CRTC_W", NULL); \
	(s).crtc_h = prop_id(obj, DRM_MODE_OBJECT_PLANE, "CRTC_H", NULL); \
} while (0)

static void drm_init(void)
{
	struct drm_set_client_cap cap = { DRM_CLIENT_CAP_UNIVERSAL_PLANES, 1 };
	struct drm_mode_card_res res = { 0 };
	struct drm_mode_get_plane_res pr = { 0 };
	struct drm_mode_crtc gc = { 0 };
	uint32_t crtcs[4], planes[8];
	unsigned int i;

	dfd = open("/dev/dri/card0", O_RDWR | O_CLOEXEC);
	if (dfd < 0)
		die("/dev/dri/card0");
	dio(DRM_IOCTL_SET_CLIENT_CAP, &cap, "universal planes");
	cap.capability = DRM_CLIENT_CAP_ATOMIC;
	dio(DRM_IOCTL_SET_CLIENT_CAP, &cap, "atomic");

	dio(DRM_IOCTL_MODE_GETRESOURCES, &res, "GETRESOURCES");
	res.count_fbs = res.count_encoders = 0;
	res.count_crtcs = 1;
	res.crtc_id_ptr = (uintptr_t)crtcs;
	res.count_connectors = 1;
	res.connector_id_ptr = (uintptr_t)&conn_id;
	dio(DRM_IOCTL_MODE_GETRESOURCES, &res, "GETRESOURCES");
	crtc_id = crtcs[0];
	gc.crtc_id = crtc_id;
	dio(DRM_IOCTL_MODE_GETCRTC, &gc, "GETCRTC");
	if (!gc.mode_valid) {
		fprintf(stderr, "CRTC not active\n");
		exit(1);
	}
	crtc_w = gc.mode.hdisplay;
	crtc_h = gc.mode.vdisplay;
	period = (double)gc.mode.htotal * gc.mode.vtotal / (gc.mode.clock * 1000.0);

	dio(DRM_IOCTL_MODE_GETPLANERESOURCES, &pr, "GETPLANERESOURCES");
	if (pr.count_planes > 8)
		pr.count_planes = 8;
	pr.plane_id_ptr = (uintptr_t)planes;
	dio(DRM_IOCTL_MODE_GETPLANERESOURCES, &pr, "GETPLANERESOURCES");
	for (i = 0; i < pr.count_planes; i++) {
		uint64_t type;

		prop_id(planes[i], DRM_MODE_OBJECT_PLANE, "type", &type);
		if (type == 0 && !vplane)		/* overlay */
			vplane = planes[i];
		else if (type == 1)			/* primary */
			pplane = planes[i];
	}
	if (!vplane || !pplane) {
		fprintf(stderr, "no overlay/primary plane\n");
		exit(1);
	}
	PROPS(vp, vplane);
	PROPS(pp, pplane);
	prop_interlace = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "interlace", NULL);
	printf("DRM: crtc %u %ux%u@%u, video plane %u, primary %u\n", crtc_id, crtc_w,
	       crtc_h, gc.mode.vrefresh, vplane, pplane);
}

static void a_add(uint32_t obj, uint32_t prop, uint64_t val);
static int a_commit(uint32_t flags);

static void modeset(struct drm_mode_modeinfo *m)
{
	struct drm_mode_create_blob blob = { .data = (uintptr_t)m, .length = sizeof(*m) };

	dio(DRM_IOCTL_MODE_CREATEPROPBLOB, &blob, "CREATEPROPBLOB");
	a_add(crtc_id, prop_id(crtc_id, DRM_MODE_OBJECT_CRTC, "MODE_ID", NULL), blob.blob_id);
	a_add(crtc_id, prop_id(crtc_id, DRM_MODE_OBJECT_CRTC, "ACTIVE", NULL), 1);
	a_add(conn_id, prop_id(conn_id, DRM_MODE_OBJECT_CONNECTOR, "CRTC_ID", NULL), crtc_id);
	if (a_commit(DRM_MODE_ATOMIC_ALLOW_MODESET))
		die("modeset");
	/* one vblank per field on an interlaced output */
	period = (double)m->htotal * m->vtotal / (m->clock * 1000.0) /
		 (m->flags & DRM_MODE_FLAG_INTERLACE ? 2 : 1);
	crtc_w = m->hdisplay;
	crtc_h = m->vdisplay;
	printf("output %s@%u%s\n", m->name, m->vrefresh,
	       m->flags & DRM_MODE_FLAG_INTERLACE ? " (interlaced)" : "");
}

/* CEA 1080i50 (VIC 20) / 1080i60 (VIC 5) */
static void set_1080i(int hz)
{
	struct drm_mode_modeinfo m = {
		.clock = 74250, .hdisplay = 1920, .vdisplay = 1080, .vsync_start = 1084,
		.vsync_end = 1094, .vtotal = 1125, .vrefresh = hz,
		.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC | DRM_MODE_FLAG_INTERLACE,
		.type = DRM_MODE_TYPE_DRIVER, .name = "1920x1080i",
	};

	if (hz == 50) {
		m.hsync_start = 2448; m.hsync_end = 2492; m.htotal = 2640;
	} else {
		m.hsync_start = 2008; m.hsync_end = 2052; m.htotal = 2200;
	}
	modeset(&m);
}

/* switch to the connector's mode of the current size at refresh rate hz */
static void set_refresh(int hz)
{
	struct drm_mode_get_connector gc = { .connector_id = conn_id };
	struct drm_mode_modeinfo modes[64];
	unsigned int i;

	dio(DRM_IOCTL_MODE_GETCONNECTOR, &gc, "GETCONNECTOR");
	if (gc.count_modes > 64)
		gc.count_modes = 64;
	gc.modes_ptr = (uintptr_t)modes;
	gc.count_props = gc.count_encoders = 0;
	dio(DRM_IOCTL_MODE_GETCONNECTOR, &gc, "GETCONNECTOR");
	for (i = 0; i < gc.count_modes; i++)
		if (modes[i].hdisplay == crtc_w && modes[i].vdisplay == crtc_h &&
		    (int)modes[i].vrefresh == hz &&
		    !(modes[i].flags & DRM_MODE_FLAG_INTERLACE))
			break;
	if (i == gc.count_modes) {
		fprintf(stderr, "no %ux%u@%d mode\n", crtc_w, crtc_h, hz);
		exit(1);
	}
	modeset(&modes[i]);
}

/* ---- atomic commit ---- */

static uint32_t a_objs[4], a_cnt[4], a_props[32];
static uint64_t a_vals[32];	/* two planes x 10 properties at most */
static int a_nobj, a_np;

static void a_add(uint32_t obj, uint32_t prop, uint64_t val)
{
	if (!a_nobj || a_objs[a_nobj - 1] != obj) {
		a_objs[a_nobj] = obj;
		a_cnt[a_nobj++] = 0;
	}
	a_cnt[a_nobj - 1]++;
	a_props[a_np] = prop;
	a_vals[a_np++] = val;
}

static int a_commit(uint32_t flags)
{
	struct drm_mode_atomic a = {
		.flags = flags, .count_objs = a_nobj,
		.objs_ptr = (uintptr_t)a_objs, .count_props_ptr = (uintptr_t)a_cnt,
		.props_ptr = (uintptr_t)a_props, .prop_values_ptr = (uintptr_t)a_vals,
	};
	int r = ioctl(dfd, DRM_IOCTL_MODE_ATOMIC, &a);

	a_nobj = a_np = 0;
	return r;
}

/* ---- decoder ---- */

static int ncap, cap_on;
static uint32_t capfb[MAXCAP];
static int capfield[MAXCAP];	/* V4L2 field of the frame in each buffer */
static int weave, swap_fields;
static unsigned int capw, caph, capstride;
static struct v4l2_rect vis;

static void queue_out(int idx)
{
	struct v4l2_plane pl = { 0 };
	struct v4l2_buffer b = { .type = OUTT, .memory = V4L2_MEMORY_MMAP, .index = idx,
				 .m.planes = &pl, .length = 1 };
	long len = fsize[next_in % nframes];

	if (len > (long)outlen[idx]) {
		fprintf(stderr, "frame %d too big (%ld)\n", next_in, len);
		exit(1);
	}
	memcpy(outp[idx], es + fpos[next_in % nframes], len);
	{
		/* start reading the next 1 MB now, not when the copy faults */
		long ahead = fpos[next_in % nframes] & ~4095L;

		madvise((void *)(es + ahead), 1 << 20, MADV_WILLNEED);
	}
	pl.bytesused = len;
	b.timestamp.tv_sec = next_in / 1000;
	b.timestamp.tv_usec = next_in % 1000;
	vio(VIDIOC_QBUF, &b, "QBUF out");
	next_in++;
}

static void qbuf_cap(int idx)
{
	struct v4l2_plane pl = { 0 };
	struct v4l2_buffer b = { .type = CAPT, .memory = V4L2_MEMORY_MMAP, .index = idx,
				 .m.planes = &pl, .length = 1 };

	vio(VIDIOC_QBUF, &b, "QBUF cap");
}

static void setup_capture(void)
{
	struct v4l2_format f = { .type = CAPT };
	struct v4l2_control c = { .id = V4L2_CID_MIN_BUFFERS_FOR_CAPTURE };
	struct v4l2_requestbuffers rb = { .type = CAPT, .memory = V4L2_MEMORY_MMAP };
	struct v4l2_selection sel = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
				      .target = V4L2_SEL_TGT_COMPOSE };
	int i, type = CAPT;

	vio(VIDIOC_G_FMT, &f, "G_FMT cap");
	vio(VIDIOC_G_CTRL, &c, "G_CTRL");
	vio(VIDIOC_G_SELECTION, &sel, "G_SELECTION");
	vis = sel.r;
	capw = f.fmt.pix_mp.width;
	caph = f.fmt.pix_mp.height;
	capstride = f.fmt.pix_mp.plane_fmt[0].bytesperline;
	rb.count = c.value + 4;		/* on screen, in flight, decoded ahead */
	/*
	 * Contiguous memory comes from CMA, whose movable tenants (page cache
	 * under writeback, say) can refuse to move for a moment: retry.
	 */
	for (i = 0; ioctl(vfd, VIDIOC_REQBUFS, &rb) < 0; i++) {
		if (errno != ENOMEM || i == 10)
			die("REQBUFS cap");
		sync();
		usleep(200000);
		rb.count = c.value + 4;
	}
	ncap = rb.count;
	printf("capture %ux%u stride %u, visible %ux%u+%d+%d, %d buffers\n", capw, caph,
	       capstride, vis.width, vis.height, vis.left, vis.top, ncap);
	for (i = 0; i < ncap; i++) {
		struct v4l2_exportbuffer eb = { .type = CAPT, .index = i, .flags = O_RDWR };
		struct drm_prime_handle ph = { 0 };
		struct drm_mode_fb_cmd2 fb = {
			.width = capw, .height = caph, .pixel_format = DRM_FORMAT_NV12,
			.pitches = { capstride, capstride },
			.offsets = { 0, capstride * caph },
		};

		vio(VIDIOC_EXPBUF, &eb, "EXPBUF");
		ph.fd = eb.fd;
		dio(DRM_IOCTL_PRIME_FD_TO_HANDLE, &ph, "PRIME_FD_TO_HANDLE");
		close(eb.fd);
		fb.handles[0] = fb.handles[1] = ph.handle;
		dio(DRM_IOCTL_MODE_ADDFB2, &fb, "ADDFB2");
		capfb[i] = fb.fb_id;
		qbuf_cap(i);
	}
	vio(VIDIOC_STREAMON, &type, "STREAMON cap");
	cap_on = 1;
}

/* ---- presentation ---- */

/*
 * Paced in vblanks: every DRM event (page flip done, or a vblank event asked
 * for while waiting) carries the vblank time t; a commit made then is shown
 * at t + period. A frame goes up at the vblank nearest to its due time.
 */
static int ready[MAXCAP], nready, rhead;	/* decoded, waiting for their turn */
static int shown = -1, flying = -1;		/* on screen / commit in flight */
static int vbl_wait;				/* vblank event requested */
static int keep_console, keep_aspect, ui_test, first_commit = 1;
static uint32_t ui_fb;

/* ARGB8888 overlay for the OSD: what a UI over live video would look like */
static void make_ui(void)
{
	struct drm_mode_create_dumb cd = { .width = crtc_w, .height = crtc_h, .bpp = 32 };
	struct drm_mode_fb_cmd2 fb = { .width = crtc_w, .height = crtc_h,
				       .pixel_format = DRM_FORMAT_ARGB8888 };
	struct drm_mode_map_dumb md = { 0 };
	uint32_t *px, x, y;

	dio(DRM_IOCTL_MODE_CREATE_DUMB, &cd, "CREATE_DUMB");
	fb.handles[0] = cd.handle;
	fb.pitches[0] = cd.pitch;
	dio(DRM_IOCTL_MODE_ADDFB2, &fb, "ADDFB2 ui");
	ui_fb = fb.fb_id;
	md.handle = cd.handle;
	dio(DRM_IOCTL_MODE_MAP_DUMB, &md, "MAP_DUMB");
	px = mmap(NULL, cd.size, PROT_READ | PROT_WRITE, MAP_SHARED, dfd, md.offset);
	if (px == MAP_FAILED)
		die("mmap ui");
	for (y = 0; y < crtc_h; y++)
		for (x = 0; x < crtc_w; x++) {
			uint32_t c = 0;				/* transparent */

			if (y >= crtc_h * 4 / 5)		/* banner: blue, alpha 50% */
				c = 0x800000c0;
			if (y >= crtc_h / 10 && y < crtc_h / 10 + 60)	/* alpha ramp, white */
				c = ((x * 255 / crtc_w) << 24) | 0xffffff;
			if (x >= 64 && x < 264 && y >= crtc_h / 10 + 100 &&
			    y < crtc_h / 10 + 300)		/* opaque red box */
				c = 0xffff0000;
			px[y * (cd.pitch / 4) + x] = c;
		}
	munmap(px, cd.size);
}
static double fps = 25, t_start, t_last_flip;
static int presented, late, stutters;
static double t_first_flip;
static FILE *trace;
static double tr_dq[4096], tr_commit[4096], tr_flip[4096];
static int tr_ready[4096], tr_ndq, tr_n;
static double iv_min = 1e9, iv_max;

static void present(int idx)
{
	uint32_t dx = 0, dy = 0, dw = crtc_w, dh = crtc_h;

	if (keep_aspect) {
		if (vis.width * crtc_h > vis.height * crtc_w) {
			dh = crtc_w * vis.height / vis.width & ~1;
			dy = (crtc_h - dh) / 2;
		} else {
			dw = crtc_h * vis.width / vis.height & ~1;
			dx = (crtc_w - dw) / 2;
		}
	}
	a_add(vplane, vp.fb_id, capfb[idx]);
	a_add(vplane, vp.crtc_id, crtc_id);
	a_add(vplane, vp.src_x, (uint64_t)vis.left << 16);
	a_add(vplane, vp.src_y, (uint64_t)vis.top << 16);
	a_add(vplane, vp.src_w, (uint64_t)vis.width << 16);
	a_add(vplane, vp.src_h, (uint64_t)vis.height << 16);
	a_add(vplane, vp.crtc_x, dx);
	a_add(vplane, vp.crtc_y, dy);
	a_add(vplane, vp.crtc_w, dw);
	a_add(vplane, vp.crtc_h, dh);
	a_add(vplane, prop_interlace, weave ? 0 :
	      capfield[idx] == V4L2_FIELD_INTERLACED_TB ? 1 + swap_fields :
	      capfield[idx] == V4L2_FIELD_INTERLACED_BT ? 2 - swap_fields : 0);
	if (first_commit && ui_test) {
		a_add(pplane, pp.fb_id, ui_fb);
		a_add(pplane, pp.crtc_id, crtc_id);
		a_add(pplane, pp.src_x, 0);
		a_add(pplane, pp.src_y, 0);
		a_add(pplane, pp.src_w, (uint64_t)crtc_w << 16);
		a_add(pplane, pp.src_h, (uint64_t)crtc_h << 16);
		a_add(pplane, pp.crtc_x, 0);
		a_add(pplane, pp.crtc_y, 0);
		a_add(pplane, pp.crtc_w, crtc_w);
		a_add(pplane, pp.crtc_h, crtc_h);
	} else if (first_commit && !keep_console) {
		a_add(pplane, pp.fb_id, 0);
		a_add(pplane, pp.crtc_id, 0);
	}
	if (a_commit(DRM_MODE_PAGE_FLIP_EVENT | DRM_MODE_ATOMIC_NONBLOCK))
		die("ATOMIC");
	first_commit = 0;
	flying = idx;
}

static void want_vblank(void)
{
	union drm_wait_vblank wv = { .request = {
		.type = _DRM_VBLANK_RELATIVE | _DRM_VBLANK_EVENT, .sequence = 1 } };

	if (vbl_wait || flying >= 0)
		return;		/* an event is coming anyway */
	dio(DRM_IOCTL_WAIT_VBLANK, &wv, "WAIT_VBLANK");
	vbl_wait = 1;
}

static double busy_until;	/* what is on screen or queued shows until then */

/*
 * At vblank time t: put the next frame up if it is due at the first vblank
 * that is free - the next one, or for a bob frame (its second field still
 * queued in the driver) the one after.
 */
static void schedule(double t)
{
	double due, next;

	if (flying >= 0 || !nready)
		return;
	next = t + period;
	if (busy_until > next)
		next = busy_until;
	if (!presented)
		t_start = next;
	due = t_start + presented / fps;
	if (due > next + period * 0.5) {
		want_vblank();		/* not yet */
		return;
	}
	if (due < next - 1.0 / fps)
		late++;			/* more than a frame behind */
	if (presented < 4096) {
		tr_commit[presented] = now();
		tr_ready[presented] = nready;
	}
	present(ready[rhead]);
	rhead = (rhead + 1) % MAXCAP;
	nready--;
	presented++;
}

static void drm_events(void)
{
	char buf[1024];
	ssize_t n = read(dfd, buf, sizeof(buf)), o;

	for (o = 0; o + (ssize_t)sizeof(struct drm_event) <= n; ) {
		struct drm_event_vblank *ev = (struct drm_event_vblank *)(buf + o);
		double t = ev->tv_sec + ev->tv_usec / 1e6;

		o += ev->base.length;
		if (ev->base.type == DRM_EVENT_FLIP_COMPLETE) {
			if (presented > 1) {
				double d = (t - t_last_flip) * 1e3;
				/* a frame lasts ceil(refresh / fps) vblanks at most */
				int vbl = (int)(1.0 / (fps * period) + 0.999);

				if (d < iv_min)
					iv_min = d;
				if (d > iv_max)
					iv_max = d;
				if (d > (vbl + 0.5) * period * 1e3)
					stutters++;
			} else {
				t_first_flip = t;
			}
			t_last_flip = t;
			if (tr_n < 4096)
				tr_flip[tr_n++] = now();
			if (shown >= 0)
				qbuf_cap(shown);	/* replaced: back to the decoder */
			shown = flying;
			flying = -1;
			/* shown from t; a bob frame's second field follows a vblank later */
			busy_until = t + period *
				(!weave && capfield[shown] != V4L2_FIELD_NONE ? 2 : 1);
		} else if (ev->base.type == DRM_EVENT_VBLANK) {
			vbl_wait = 0;
		} else {
			continue;
		}
		schedule(t);
	}
}

/* a decoded frame arrived: make sure a vblank will look at it */
static void frame_ready(void)
{
	if (flying < 0)
		want_vblank();
}

static int play_once(void)
{
	int type = OUTT, done = 0, stop_sent = 0, got = 0, out_free[NOUT], nfree = 0, i;

	next_in = 0;
	for (i = 0; i < NOUT; i++)
		if (next_in < total_in)
			queue_out(i);
		else
			out_free[nfree++] = i;
	vio(VIDIOC_STREAMON, &type, "STREAMON out");

	while (!done) {
		struct pollfd p[2] = { { .fd = vfd, .events = POLLIN | POLLOUT | POLLPRI },
				       { .fd = dfd, .events = POLLIN } };
		int r = poll(p, 2, 3000);

		if (r == 0) {
			fprintf(stderr, "timeout: %d frames in, %d decoded\n", next_in, got);
			return -1;
		}
		if (p[1].revents & POLLIN)
			drm_events();
		if (p[0].revents & POLLPRI) {
			struct v4l2_event ev;

			while (!ioctl(vfd, VIDIOC_DQEVENT, &ev))
				if (ev.type == V4L2_EVENT_SOURCE_CHANGE && !cap_on)
					setup_capture();
		}
		for (;;) {
			struct v4l2_plane pl = { 0 };
			struct v4l2_buffer b = { .type = OUTT, .memory = V4L2_MEMORY_MMAP,
						 .m.planes = &pl, .length = 1 };

			if (ioctl(vfd, VIDIOC_DQBUF, &b))
				break;
			out_free[nfree++] = b.index;
		}
		while (nfree && next_in < total_in)
			queue_out(out_free[--nfree]);
		if (next_in == total_in && !stop_sent) {
			struct v4l2_decoder_cmd dc = { .cmd = V4L2_DEC_CMD_STOP };

			vio(VIDIOC_DECODER_CMD, &dc, "DECODER_CMD stop");
			stop_sent = 1;
		}
		while (cap_on) {
			struct v4l2_plane pl = { 0 };
			struct v4l2_buffer b = { .type = CAPT, .memory = V4L2_MEMORY_MMAP,
						 .m.planes = &pl, .length = 1 };

			if (ioctl(vfd, VIDIOC_DQBUF, &b))
				break;
			if (pl.bytesused) {
				static int fields_seen;

				capfield[b.index] = b.field;
				if (!fields_seen++)
					printf("first frame: field %d (%s)\n", b.field,
					       b.field == V4L2_FIELD_INTERLACED_TB ? "interlaced, top first" :
					       b.field == V4L2_FIELD_INTERLACED_BT ? "interlaced, bottom first" :
					       "progressive");
				ready[(rhead + nready) % MAXCAP] = b.index;
				nready++;
				got++;
				if (tr_ndq < 4096)
					tr_dq[tr_ndq++] = now();
				frame_ready();
			} else if (!(b.flags & V4L2_BUF_FLAG_LAST)) {
				qbuf_cap(b.index);
			}
			if (b.flags & V4L2_BUF_FLAG_LAST) {
				done = 1;
				break;
			}
		}
	}
	/* show what is left */
	while (nready || flying >= 0) {
		struct pollfd p = { .fd = dfd, .events = POLLIN };

		if (poll(&p, 1, 1000) <= 0)
			break;
		drm_events();
	}
	return got;
}

int main(int argc, char **argv)
{
	struct v4l2_format f = { .type = OUTT };
	struct v4l2_requestbuffers rb = { .type = OUTT, .memory = V4L2_MEMORY_MMAP, .count = NOUT };
	struct v4l2_event_subscription sub = { .type = V4L2_EVENT_SOURCE_CHANGE };
	int loops = 1, i, efd, total, refresh = 0;
	struct stat st;
	double t0, elapsed;
	FILE *idx;
	long a, b;

	for (; argc > 1 && argv[1][0] == '-'; argc--, argv++) {
		if (!strcmp(argv[1], "-r") && argc > 2) {
			fps = atof(argv[2]);
			argc--, argv++;
		} else if (!strcmp(argv[1], "-n") && argc > 2) {
			loops = atoi(argv[2]);
			argc--, argv++;
		} else if (!strcmp(argv[1], "-a")) {
			keep_aspect = 1;
		} else if (!strcmp(argv[1], "-c")) {
			keep_console = 1;
		} else if (!strcmp(argv[1], "-u")) {
			ui_test = 1;
		} else if (!strcmp(argv[1], "-t") && argc > 2) {
			trace = fopen(argv[2], "w");
			argc--, argv++;
		} else if (!strcmp(argv[1], "-F")) {
			swap_fields = 1;
		} else if (!strcmp(argv[1], "-w")) {
			weave = 1;
		} else if (!strcmp(argv[1], "-m") && argc > 2) {
			refresh = atoi(argv[2]);
			argc--, argv++;
		} else if (!strcmp(argv[1], "-I") && argc > 2) {
			refresh = -atoi(argv[2]);
			argc--, argv++;
		}
	}
	if (argc < 5) {
		fprintf(stderr, "usage: vplay [-r fps] [-n loops] [-m hz | -I hz] [-a] [-c] [-u] [-w] /dev/videoN mpeg2|h264 stream.es stream.idx\n");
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

	drm_init();
	if (refresh > 0)
		set_refresh(refresh);
	else if (refresh < 0)
		set_1080i(-refresh);
	if (ui_test)
		make_ui();
	vfd = open(argv[1], O_RDWR | O_NONBLOCK);
	if (vfd < 0)
		die(argv[1]);
	f.fmt.pix_mp.pixelformat = strcmp(argv[2], "h264") ? V4L2_PIX_FMT_MPEG2 : V4L2_PIX_FMT_H264;
	f.fmt.pix_mp.num_planes = 1;
	f.fmt.pix_mp.plane_fmt[0].sizeimage = 512 * 1024;
	vio(VIDIOC_S_FMT, &f, "S_FMT out");
	vio(VIDIOC_SUBSCRIBE_EVENT, &sub, "SUBSCRIBE");
	vio(VIDIOC_REQBUFS, &rb, "REQBUFS out");
	for (i = 0; i < NOUT; i++) {
		struct v4l2_plane pl = { 0 };
		struct v4l2_buffer qb = { .type = OUTT, .memory = V4L2_MEMORY_MMAP, .index = i,
					  .m.planes = &pl, .length = 1 };

		vio(VIDIOC_QUERYBUF, &qb, "QUERYBUF out");
		outlen[i] = pl.length;
		outp[i] = mmap(NULL, pl.length, PROT_READ | PROT_WRITE, MAP_SHARED, vfd,
			       pl.m.mem_offset);
		if (outp[i] == MAP_FAILED)
			die("mmap out");
	}

	total_in = nframes * loops;
	t0 = now();
	total = play_once();
	elapsed = now() - t0;
	if (trace) {
		fprintf(trace, "# frame dq commit flip ready_at_commit (ms from start)\n");
		for (i = 0; i < presented && i < 4096; i++)
			fprintf(trace, "%d %.1f %.1f %.1f %d\n", i,
				i < tr_ndq ? (tr_dq[i] - t0) * 1e3 : -1,
				(tr_commit[i] - t0) * 1e3, i < tr_n ? (tr_flip[i] - t0) * 1e3 : -1,
				tr_ready[i]);
		fclose(trace);
	}
	printf("%d frames decoded, %d presented in %.2f s; steady %.2f fps (target %.2f), %d stutters, flip interval %.2f..%.2f ms\n",
	       total, presented, elapsed,
	       presented > 2 ? (presented - 2) / (t_last_flip - t_first_flip) : 0.0, fps,
	       stutters, iv_min, iv_max);
	return 0;
}
