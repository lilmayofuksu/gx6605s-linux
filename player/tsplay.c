// SPDX-License-Identifier: GPL-2.0
/*
 * tsplay: play one program of an MPEG transport stream with audio and video
 * in sync. Video (H.264 or MPEG-2) goes through the gx6605s-vdec V4L2
 * decoder onto the DRM video plane (zero copy: capture buffers exported as
 * dma-bufs, imported as NV12 framebuffers, one atomic commit per frame);
 * audio (MPEG-1/2 layer I-III, AC-3, E-AC-3, AAC) through the gx6605s-adec
 * hardware decoder (/dev/gxadec) to ALSA (the HDMI output). Raw ioctls only
 * (static uClibc build, no libdrm/alsa-lib).
 *
 * The audio is the master clock: the PTS of the sample being played now is
 * the PTS after the last sample handed to ALSA minus ALSA's delay. A decoded
 * video frame carries its PES PTS through the decoder (V4L2 timestamp
 * copy); it goes up at the vblank at which that clock reaches its PTS,
 * frames that fell behind are dropped. Audio PTS: gxadec reports the input
 * offset of the frame each read() starts in; a frame takes the PTS of the
 * PES packet it starts in (the first one that starts in it), later ones
 * count on by samples. At the start, whichever of audio and video begins
 * earlier is trimmed to the later one's first PTS.
 *
 * With -O the audio goes to the ALSA compress-offload device instead: the
 * decoder's output is played by the I2S in place, no PCM passes through
 * here. Decoded audio can't be trimmed, so the start trims the ES instead:
 * until the first picture, only the newest audio PES are kept; then the
 * audio starts with the last PES at or before the start (at most one PES
 * ahead of the picture), and the clock is that PES's PTS plus the frames
 * played (SNDRV_COMPRESS_TSTAMP).
 *
 * It runs SCHED_FIFO (below the threaded IRQ handlers): the frame for the
 * next vblank must be committed within one refresh of the vblank event,
 * and at normal priority kswapd, usb-storage, an SSH login's key exchange
 * etc. preempted the loop for long enough (16-30 ms) to miss that several
 * times a second. Its loop only ever waits in poll(), and the kernel's RT
 * throttling (95%) leaves the rest of the system some CPU in any case.
 *
 * usage: tsplay [-p program] [-V pid] [-A pid] [-D] [-m hz | -I hz] [-o ms] [-O]
 *               [-d alsa-dev] [-b n] [-t trace] [-R prio] [-c] [-k] [-w] [-n] [-v]
 *               [file.ts|-]
 *   -p program  program_number to play (default: the first one in the PAT)
 *   -V/-A pid   video/audio PID (default: from the PMT); -A 0 / -V 0: none
 *   -D          live: set demux0 filters and read dvr0 (tune first, gxfe)
 *   -m hz       switch the output to the current size at this refresh rate
 *   -I hz       switch the output to CEA 1080i at this field rate (50/60)
 *   -o ms       audio output latency to compensate (video is held back by
 *               this much; for a sink that delays sound more than picture)
 *   -O          audio through compress offload (-d: its device, default
 *               /dev/snd/comprC1D0)
 *   -b n        capture buffers beyond the decoder's minimum (default 1, if
 *               free memory allows: 1080 frames take 3.5 MB of CMA each)
 *   -t file     event trace: time, I(nput)/D(ecoded)/P(resented)/F(lip)/
 *               X (dropped), PTS and clock in ms from the first PTS
 *   -R prio     SCHED_FIFO priority (default 10; 0: normal scheduling)
 *   -c          keep the console (OSD) on top
 *   -k          keep the picture's aspect ratio
 *   -w          show interlaced frames woven (default: bob)
 *   -n          no audio clock: present video by the system clock
 *   -v          statistics once a second (-vv: + the first audio frames)
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <limits.h>
#include <math.h>
#include <poll.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <linux/dvb/dmx.h>
#include <linux/videodev2.h>
#include <sound/asound.h>
#include <sound/compress_params.h>
#include <sound/compress_offload.h>
#include <drm/drm.h>
#include <drm/drm_mode.h>

#include "gx6605s-adec.h"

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
#ifndef DRM_FORMAT_NV12
#define DRM_FORMAT_NV12 0x3231564e
#endif
#ifndef DRM_CLIENT_CAP_UNIVERSAL_PLANES
#define DRM_CLIENT_CAP_UNIVERSAL_PLANES 2
#endif
#ifndef DRM_CLIENT_CAP_ATOMIC
#define DRM_CLIENT_CAP_ATOMIC 3
#endif

#define NOPTS INT64_MIN
#define CAPT V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
#define OUTT V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
/*
 * Memory: the box has 51 MB, 40 MB of it CMA, where 1080 H.264 takes 8 or 9
 * x 3.5 MB of capture buffers (+ the decoders' rings); what is left for the
 * kernel, page cache and this program is ~10 MB (see free_cma and
 * capture_fit for how the buffers are made room for). Buffers stay small: the
 * video decoder's 1 MB ring holds most of the video ahead, the audio
 * decoder's 64 KiB ring seconds of audio.
 */
#define NOUT 6			/* once playing, PES are assembled in these directly */
#define OUT_SIZE (128 * 1024)		/* V4L2 OUTPUT buffers are kernel vmalloc */
#define MAXCAP 32
#define VQ_MAX 512			/* video PES units queued */
#define VQ_BYTES (768 * 1024)		/* ... and their bytes */
#define VUNIT_MAX (1 << 20)		/* split a PES unit beyond this */
#define AFIFO (64 * 1024)		/* audio ES */
#define APES_MAX 1024
#define PF_FRAMES 16384			/* PCM, stereo frames (340 ms at 48 kHz) */
#define PSEG_MAX 512
#define ALSA_PERIOD 1024
#define ALSA_PERIODS 8			/* 170 ms: rides out a slow input read */

/*
 * Time: one integer base for media and wall-clock times, 70.56 MHz, in
 * which a 90 kHz PTS tick (784) and a sample at every audio rate (48 kHz
 * 1470, 44.1 kHz 1600, 32 kHz 2205, ... 8 kHz 8820) are whole numbers.
 * The CK610 has no FPU: every double operation is a library call.
 */
typedef int64_t tb_t;
#define TB 70560000LL
#define TB_PTS 784			/* one 90 kHz tick */
#define TB_MS 70560
#define NOTB INT64_MIN

static uint32_t spf(unsigned int rate)	/* one sample at rate */
{
	return 70560000u / rate;
}

static volatile sig_atomic_t stop;
static int verbose, live, keep_console, keep_aspect, weave, sysclock, extra_cap = 1;
static tb_t av_off;			/* -o */
static FILE *trace;
static tb_t t_origin;
static tb_t trace_base = NOTB;

static void tr(char ev, tb_t pts, tb_t clk, int a, int b);

static tb_t now_tb(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return (tb_t)t.tv_sec * TB + (uint32_t)t.tv_nsec / 12500 * 882 +
	       (uint32_t)t.tv_nsec % 12500 * 882 / 12500;
}

static void die(const char *what)
{
	fprintf(stderr, "%s: %s\n", what, strerror(errno));
	exit(1);
}

static void on_signal(int sig)
{
	stop = 1;
}

/* ---- PTS (90 kHz, unwrapped from 33 bits against the last one seen) ---- */

static int64_t pts_last = NOPTS;

static int64_t pts_unwrap(uint64_t p)
{
	int64_t d;

	if (pts_last == NOPTS) {
		pts_last = p;
		return p;
	}
	d = ((int64_t)p - pts_last) & ((1LL << 33) - 1);
	if (d >= 1LL << 32)
		d -= 1LL << 33;
	pts_last += d;
	return pts_last;
}

/* PTS <-> V4L2 timestamp (0 = none): microseconds + 1 s */
static void pts_to_tv(int64_t pts, struct timeval *tv)
{
	if (pts == NOPTS || pts < 0) {
		tv->tv_sec = tv->tv_usec = 0;
		return;
	}
	tv->tv_sec = pts / 90000 + 1;
	tv->tv_usec = pts % 90000 * 100 / 9;
}

static int64_t tv_to_pts(const struct timeval *tv)
{
	if (!tv->tv_sec && !tv->tv_usec)
		return NOPTS;
	return (int64_t)(tv->tv_sec - 1) * 90000 + (tv->tv_usec * 9 + 99) / 100;
}

/* trace line: wall s, event, PTS and clock in ms from the first PTS */
static void tr(char ev, tb_t pts, tb_t clk, int a, int b)
{
	if (!trace)
		return;
	if (trace_base == NOTB && pts != NOTB)
		trace_base = pts;
	fprintf(trace, "%.4f %c %.1f %.1f %d %d\n", (double)(now_tb() - t_origin) / TB, ev,
		pts == NOTB || trace_base == NOTB ? -1.0 : (double)(pts - trace_base) / TB_MS,
		clk == NOTB || trace_base == NOTB ? -1.0 : (double)(clk - trace_base) / TB_MS, a, b);
}

/* ================= clock ================= */

static int afd = -1;			/* ALSA */
static unsigned int arate;
static int a_running;			/* ALSA playing (start threshold reached) */
static long a_since_prepare;		/* frames written since PREPARE */
static uint32_t a_spf;			/* one sample at ALSA's rate */
static tb_t a_end_pts = NOTB;		/* media time after the last frame given to ALSA */
static tb_t clk_pts = NOTB, clk_t;	/* last clock reading: media time heard at clk_t */
static int underruns;

/* -O: compress offload */
static int offload, cfd = -1;
static int o_clk;			/* its clock runs (started, not played out) */
static const char *cdev = "/dev/snd/comprC1D0";
static struct snd_compr_tstamp o_ts;	/* last reading */
static tb_t o_anchor = NOTB;		/* PTS of the first sample: its PES's */
static int o_need_start;		/* START once something is written */
static unsigned long o_written;
static volatile int o_drained;		/* the drain thread came back */

/* offload clock: 1 = *raw read, 0 = nothing yet, -1 = played out or failed */
static int o_clock(tb_t *raw)
{
	if (ioctl(cfd, SNDRV_COMPRESS_TSTAMP, &o_ts) < 0)
		return -1;
	if (o_drained && o_ts.pcm_io_frames >= o_ts.pcm_frames)
		return -1;
	if (!o_ts.sampling_rate || o_anchor == NOTB)
		return 0;
	*raw = o_anchor + (tb_t)o_ts.pcm_io_frames * spf(o_ts.sampling_rate);
	return 1;
}

/*
 * Media time heard at wall time t, NOTB while no clock runs. ALSA's delay
 * moves in steps on this hardware (the I2S position is partly period
 * granular), so a reading only nudges the running clock (1/8); a jump of
 * more than 100 ms (start, underrun, discontinuity) resets it. At most one
 * reading per 2 ms.
 */
static int clk_fresh = 1;

static tb_t clock_at(tb_t t)
{
	if ((offload ? o_clk : a_running) && !sysclock) {
		tb_t tn = now_tb(), raw = NOTB;
		int ok = 0;

		if (!clk_fresh && tn - clk_t < 2 * TB_MS) {
			;			/* read just now: extrapolate */
		} else if (offload) {
			ok = o_clock(&raw);
		} else {
			snd_pcm_sframes_t d;

			ok = ioctl(afd, SNDRV_PCM_IOCTL_DELAY, &d) < 0 ? -1 : 1;
			if (ok > 0)
				raw = a_end_pts - (tb_t)d * a_spf;
		}
		if (ok > 0) {
			tb_t pred = clk_pts + (tn - clk_t);

			if (clk_fresh || clk_pts == NOTB || raw - pred > 100 * TB_MS ||
			    pred - raw > 100 * TB_MS)
				clk_pts = raw;
			else
				clk_pts = pred + (raw - pred) / 8;
			clk_t = tn;
			clk_fresh = 0;
		} else if (ok < 0) {
			/* played out (xrun, drained) or failed: extrapolate */
			if (offload)
				o_clk = 0;
			else
				a_running = 0;
			clk_fresh = 1;
		}
	}
	if (clk_pts == NOTB)
		return NOTB;
	return clk_pts + (t - clk_t) - av_off;
}

/* ================= ALSA (raw ioctls) ================= */

static void mask_set(struct snd_pcm_hw_params *p, int param, unsigned int bit)
{
	struct snd_mask *m = &p->masks[param - SNDRV_PCM_HW_PARAM_FIRST_MASK];

	memset(m, 0, sizeof(*m));
	m->bits[bit >> 5] |= 1u << (bit & 31);
}

static void interval_set(struct snd_pcm_hw_params *p, int param, unsigned int v)
{
	struct snd_interval *i = &p->intervals[param - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL];

	i->min = i->max = v;
	i->integer = 1;
	i->openmin = i->openmax = i->empty = 0;
}

static const char *adev = "/dev/snd/pcmC0D0p";

static int alsa_open(unsigned int rate)
{
	struct snd_pcm_hw_params hp;
	struct snd_pcm_sw_params sp;
	unsigned long boundary;
	int fd = open(adev, O_RDWR | O_NONBLOCK), i;

	if (fd < 0) {
		perror(adev);
		return -1;
	}
	memset(&hp, 0, sizeof(hp));
	for (i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_MASK - SNDRV_PCM_HW_PARAM_FIRST_MASK; i++)
		memset(&hp.masks[i], 0xff, sizeof(hp.masks[i]));
	for (i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; i++)
		hp.intervals[i].max = UINT_MAX;
	hp.rmask = ~0u;
	hp.info = ~0u;
	mask_set(&hp, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
	mask_set(&hp, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S16_LE);
	mask_set(&hp, SNDRV_PCM_HW_PARAM_SUBFORMAT, SNDRV_PCM_SUBFORMAT_STD);
	interval_set(&hp, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
	interval_set(&hp, SNDRV_PCM_HW_PARAM_RATE, rate);
	interval_set(&hp, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, ALSA_PERIOD);
	interval_set(&hp, SNDRV_PCM_HW_PARAM_PERIODS, ALSA_PERIODS);
	if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hp) < 0) {
		fprintf(stderr, "%s: HW_PARAMS %u Hz: %s\n", adev, rate, strerror(errno));
		close(fd);
		return -1;
	}
	memset(&sp, 0, sizeof(sp));
	for (boundary = ALSA_PERIOD * ALSA_PERIODS; boundary * 2 <= LONG_MAX / 4; )
		boundary *= 2;
	sp.tstamp_mode = SNDRV_PCM_TSTAMP_NONE;
	sp.period_step = 1;
	/*
	 * Woken when half the buffer is free: every write makes the core write
	 * the whole (cached) buffer back, so fewer, bigger writes.
	 */
	sp.avail_min = ALSA_PERIOD * ALSA_PERIODS / 2;
	sp.start_threshold = ALSA_PERIOD * ALSA_PERIODS;
	sp.stop_threshold = ALSA_PERIOD * ALSA_PERIODS;
	sp.boundary = boundary;
	if (ioctl(fd, SNDRV_PCM_IOCTL_SW_PARAMS, &sp) < 0 ||
	    ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0) {
		perror("SW_PARAMS/PREPARE");
		close(fd);
		return -1;
	}
	return fd;
}

/* ================= audio: ES -> gxadec -> PCM FIFO -> ALSA ================= */

static int adec = -1, acodec = -1, a_eof, a_failed;
static uint8_t afifo[AFIFO];
static size_t af_h, af_n;		/* ring: head, bytes */
static uint64_t a_in;			/* ES bytes queued = the decoder's input offset */
static struct { uint64_t off; int64_t pts; } apes[APES_MAX];
static unsigned int apes_h, apes_n;
static int16_t pf[PF_FRAMES * 2];	/* PCM FIFO, stereo frames */
static unsigned int pf_h, pf_n;
static struct { unsigned int n, rate; tb_t pts; } pseg[PSEG_MAX];
static unsigned int ps_h, ps_n;
static uint64_t cur_pos = UINT64_MAX, prev_pos = UINT64_MAX;
static tb_t cur_pts = NOTB, a_next = NOTB;	/* head frame's PTS, expected next */
static unsigned long a_frames, a_discont, a_dropped;

static const char *const codec_names[] = { "MPEG audio", "AC-3", "AAC (ADTS)", "AAC (LATM)", "E-AC-3" };

static void apes_add(int64_t pts)
{
	if (apes_n == APES_MAX) {	/* nobody reads them: drop the oldest */
		apes_h = (apes_h + 1) % APES_MAX;
		apes_n--;
	}
	apes[(apes_h + apes_n) % APES_MAX].off = a_in;
	apes[(apes_h + apes_n) % APES_MAX].pts = pts;
	apes_n++;
}

static void afifo_put(const uint8_t *p, size_t n)
{
	if (a_failed)
		return;			/* nobody takes it: don't block the input */
	if (n > AFIFO - af_n) {
		fprintf(stderr, "audio ES FIFO full, %zu bytes dropped\n", n);
		return;
	}
	a_in += n;
	while (n) {
		size_t t = (af_h + af_n) % AFIFO, k = AFIFO - t < n ? AFIFO - t : n;

		memcpy(afifo + t, p, k);
		af_n += k;
		p += k;
		n -= k;
	}
}

/*
 * The first frame header decides between related codecs (AC-3 / E-AC-3 by
 * bsid, ADTS / LATM), or for an unknown stream type (-1) between all.
 */
static int audio_sniff(int codec)
{
	int ac3 = codec < 0 || codec == GXADEC_CODEC_AC3 || codec == GXADEC_CODEC_EAC3;
	int aac = codec < 0 || codec == GXADEC_CODEC_AAC_ADTS || codec == GXADEC_CODEC_AAC_LATM;
	size_t i;

	if (codec == GXADEC_CODEC_MPEG)
		return codec;
	for (i = 0; i + 6 < af_n; i++) {
		uint8_t b0 = afifo[(af_h + i) % AFIFO], b1 = afifo[(af_h + i + 1) % AFIFO];

		if (ac3 && b0 == 0x0b && b1 == 0x77)
			return (afifo[(af_h + i + 5) % AFIFO] >> 3) > 10 ? GXADEC_CODEC_EAC3 : GXADEC_CODEC_AC3;
		if (aac && b0 == 0xff && (b1 & 0xf6) == 0xf0)
			return GXADEC_CODEC_AAC_ADTS;
		if (aac && b0 == 0x56 && (b1 & 0xe0) == 0xe0)
			return GXADEC_CODEC_AAC_LATM;
		if (codec < 0 && b0 == 0xff && (b1 & 0xe0) == 0xe0 && (b1 & 0x06))
			return GXADEC_CODEC_MPEG;
	}
	return -1;
}

static void audio_feed(void)
{
	int fd = offload ? cfd : adec;

	if (fd < 0 || a_failed)
		return;
	if (acodec < 0)
		return;
	while (af_n) {
		size_t k = AFIFO - af_h < af_n ? AFIFO - af_h : af_n;
		ssize_t n = write(fd, afifo + af_h, k);

		if (n <= 0) {
			if (n < 0 && errno != EAGAIN) {
				/* offload: EBADFD = the stream stopped with an error (rate?) */
				perror(offload ? "write (compress offload)" : "write /dev/gxadec");
				a_failed = 1;
				o_clk = 0;
				clk_fresh = 1;
			}
			return;
		}
		af_h = (af_h + n) % AFIFO;
		af_n -= n;
		o_written += n;
	}
}

/* offload, before the audio starts: drop the oldest audio PES */
static void o_drop_pes(void)
{
	size_t k = apes[(apes_h + 1) % APES_MAX].off - (a_in - af_n);

	af_h = (af_h + k) % AFIFO;
	af_n -= k;
	apes_h = (apes_h + 1) % APES_MAX;
	apes_n--;
}

#define O_PREROLL (16 * 1024)		/* audio ES kept until the first picture */

/*
 * Offload, started: the audio starts with the last PES at or before start.
 * The mux may carry the audio later than the video (by 0.4 s on Turksat
 * TV NET): drop PES until the one after it has been read, or the head is
 * already past the start. The first sample decoded is the first frame
 * starting in that PES, whose PTS the PES's is (the decoder skips a partial
 * frame before it). 1: the audio can go.
 */
static int o_start_at(tb_t start)
{
	while (apes_n >= 2 && apes[(apes_h + 1) % APES_MAX].pts != NOPTS &&
	       apes[(apes_h + 1) % APES_MAX].pts * TB_PTS <= start)
		o_drop_pes();
	if (apes_n < 2 && !(apes_n && apes[apes_h].pts != NOPTS && apes[apes_h].pts * TB_PTS >= start))
		return 0;
	o_anchor = apes[apes_h].pts != NOPTS ? apes[apes_h].pts * TB_PTS : start;
	o_need_start = 1;
	return 1;
}

static void pcm_drop(unsigned int frames)
{
	while (frames && ps_n) {
		unsigned int k = pseg[ps_h].n < frames ? pseg[ps_h].n : frames;

		pseg[ps_h].n -= k;
		pseg[ps_h].pts += (tb_t)k * spf(pseg[ps_h].rate);
		pf_h = (pf_h + k) % PF_FRAMES;
		pf_n -= k;
		frames -= k;
		a_dropped += k;
		if (!pseg[ps_h].n) {
			ps_h = (ps_h + 1) % PSEG_MAX;
			ps_n--;
		}
	}
}

static void pcm_put(const int16_t *s, unsigned int n, tb_t pts, unsigned int rate)
{
	unsigned int last = (ps_h + ps_n - 1) % PSEG_MAX, i;
	tb_t gap = ps_n ? pseg[last].pts + (tb_t)pseg[last].n * spf(rate) - pts : 0;

	if (ps_n && pseg[last].rate == rate && gap < 2 * TB_PTS && gap > -2 * TB_PTS) {
		pseg[last].n += n;		/* continues the last segment */
	} else {
		if (ps_n == PSEG_MAX)
			return;
		pseg[(ps_h + ps_n) % PSEG_MAX].n = n;
		pseg[(ps_h + ps_n) % PSEG_MAX].rate = rate;
		pseg[(ps_h + ps_n) % PSEG_MAX].pts = pts;
		ps_n++;
	}
	i = (pf_h + pf_n) % PF_FRAMES;
	if (n <= PF_FRAMES - i) {
		memcpy(pf + 2 * i, s, n * 4);
	} else {
		memcpy(pf + 2 * i, s, (PF_FRAMES - i) * 4);
		memcpy(pf, s + 2 * (PF_FRAMES - i), (n - (PF_FRAMES - i)) * 4);
	}
	pf_n += n;
}

static int started;			/* A/V start decided */

/* decoded PCM, one frame (or the rest of one) per read, with its PTS */
static void audio_read(void)
{
	static int16_t buf[2048 * 2];

	while (adec >= 0 && !a_eof && !a_failed) {
		struct gxadec_info info;
		unsigned int want;
		ssize_t n;
		tb_t pts;

		if (ioctl(adec, GXADEC_GET_INFO, &info) < 0) {
			perror("GXADEC_GET_INFO");
			a_failed = 1;
			return;
		}
		if (info.state == GXADEC_FAILED) {
			fprintf(stderr, "audio decoder failed\n");
			a_failed = 1;
			return;
		}
		if (!info.head_len) {
			if (info.state == GXADEC_DONE)
				a_eof = 1;
			return;
		}
		want = info.head_len - info.head_off;
		if (want > sizeof(buf))
			want = sizeof(buf);
		if (PF_FRAMES - pf_n < want / 4) {
			if (started)
				return;			/* ALSA takes it in time */
			pcm_drop(want / 4 - (PF_FRAMES - pf_n));	/* pre-roll */
		}
		n = read(adec, buf, want);
		if (n <= 0) {
			if (n == 0)
				a_eof = 1;
			else if (errno != EAGAIN) {
				perror("read /dev/gxadec");
				a_failed = 1;
			}
			return;
		}
		if (info.head_pos != cur_pos) {
			/* a new frame: the PES packet that starts in it gives its PTS */
			int64_t anchor = NOPTS;

			prev_pos = cur_pos;
			cur_pos = info.head_pos;
			while (apes_n && apes[apes_h].off <= cur_pos) {
				if ((prev_pos == UINT64_MAX || apes[apes_h].off > prev_pos) &&
				    apes[apes_h].pts != NOPTS)
					anchor = apes[apes_h].pts;
				apes_h = (apes_h + 1) % APES_MAX;
				apes_n--;
			}
			cur_pts = anchor != NOPTS ? anchor * TB_PTS : a_next;
			if (anchor != NOPTS && a_next != NOTB &&
			    (cur_pts - a_next > 10 * TB_MS || a_next - cur_pts > 10 * TB_MS)) {
				a_discont++;
				if (verbose)
					fprintf(stderr, "audio PTS jump %+.1f ms\n",
						(double)(cur_pts - a_next) / TB_MS);
			}
			a_frames++;
			if (verbose > 1 && a_frames <= 8)
				fprintf(stderr, "audio frame %lu: pos %llu len %u anchor %s, pts %.1f ms, %u PES queued\n",
					a_frames, (unsigned long long)cur_pos, info.head_len,
					anchor != NOPTS ? "yes" : "no", (double)cur_pts / TB_MS, apes_n);
		}
		if (cur_pts == NOTB)
			continue;		/* no PTS yet: nothing to sync to */
		pts = cur_pts + (tb_t)(info.head_off / 4) * spf(info.rate);
		pcm_put(buf, n / 4, pts, info.rate);
		a_next = pts + (tb_t)(n / 4) * spf(info.rate);
	}
}

static tb_t start_pts = NOTB;

/* PCM FIFO -> ALSA */
static void audio_play(void)
{
	while (ps_n && !stop) {
		unsigned int rate = pseg[ps_h].rate, k;
		struct snd_xferi x;

		if (start_pts != NOTB && pseg[ps_h].pts < start_pts - TB_PTS) {
			/* before the start: trim */
			tb_t ahead = (start_pts - pseg[ps_h].pts) / spf(rate);

			pcm_drop(ahead < 1 ? 1 : (unsigned int)ahead);
			continue;
		}
		if (rate != arate) {
			if (afd >= 0)
				close(afd);
			afd = alsa_open(rate);
			arate = rate;
			a_spf = spf(rate);
			a_running = 0;
			a_since_prepare = 0;
			if (afd < 0) {
				a_failed = 1;
				return;
			}
			fprintf(stderr, "audio: %u Hz\n", rate);
		}
		k = pseg[ps_h].n;
		if (k > PF_FRAMES - pf_h)
			k = PF_FRAMES - pf_h;
		x.buf = pf + 2 * pf_h;
		x.frames = k;
		x.result = 0;
		if (ioctl(afd, SNDRV_PCM_IOCTL_WRITEI_FRAMES, &x) < 0) {
			if (errno == EPIPE) {
				underruns++;
				ioctl(afd, SNDRV_PCM_IOCTL_PREPARE);
				a_running = 0;
				a_since_prepare = 0;
				continue;
			}
			if (errno != EAGAIN && errno != EINTR)
				perror("WRITEI_FRAMES");
			return;
		}
		if (!x.result)
			return;
		a_end_pts = pseg[ps_h].pts + (tb_t)x.result * spf(rate);
		pseg[ps_h].n -= x.result;
		pseg[ps_h].pts = a_end_pts;
		pf_h = (pf_h + x.result) % PF_FRAMES;
		pf_n -= x.result;
		if (!pseg[ps_h].n) {
			ps_h = (ps_h + 1) % PSEG_MAX;
			ps_n--;
		}
		a_since_prepare += x.result;
		if (!a_running && a_since_prepare >= ALSA_PERIOD * ALSA_PERIODS) {
			a_running = 1;		/* the start threshold: playing */
			clk_fresh = 1;
		}
		/*
		 * Short write: the buffer is full. Writing on until EAGAIN chased
		 * the I2S position, which moves with time through the playing
		 * period: ~10 frames per 0.2 ms call (the core writes back the
		 * whole cached buffer on each), until the end of the period.
		 * That held the loop 21-64 ms several times a second and
		 * vblanks were missed (1-3% of the frames dropped at 1080p30).
		 * poll() reports room again at avail_min (half the buffer).
		 */
		if (x.result < k)
			return;
	}
}

static void audio_open(int codec)
{
	adec = open("/dev/gxadec", O_RDWR | O_NONBLOCK);
	if (adec < 0) {
		perror("/dev/gxadec (insmod gx6605s-adec.ko?)");
		a_failed = 1;
		return;
	}
	if (codec != GXADEC_CODEC_MPEG && ioctl(adec, GXADEC_SET_CODEC, codec) < 0) {
		perror("GXADEC_SET_CODEC (firmware in /lib/firmware/gx6605s?)");
		a_failed = 1;
		return;
	}
	acodec = codec;
	fprintf(stderr, "audio: %s\n", codec_names[codec]);
}

/* -O: the compress-offload device for this codec */
static void offload_open(int codec)
{
	struct snd_compr_params p;

	cfd = open(cdev, O_WRONLY | O_NONBLOCK);
	if (cfd < 0) {
		fprintf(stderr, "%s (insmod snd-compress.ko gx6605s-adec.ko?): %s\n", cdev,
			strerror(errno));
		a_failed = 1;
		return;
	}
	memset(&p, 0, sizeof(p));
	p.buffer.fragment_size = 4096;		/* 60 KiB: the decoder's input ring */
	p.buffer.fragments = 15;
	p.codec.ch_in = p.codec.ch_out = 2;
	switch (codec) {
	case GXADEC_CODEC_MPEG:
		p.codec.id = SND_AUDIOCODEC_MP3;
		break;
	case GXADEC_CODEC_AAC_ADTS:
		p.codec.id = SND_AUDIOCODEC_AAC;
		p.codec.format = SND_AUDIOSTREAMFORMAT_MP4ADTS;
		break;
	case GXADEC_CODEC_AAC_LATM:
		p.codec.id = SND_AUDIOCODEC_AAC;
		p.codec.format = SND_AUDIOSTREAMFORMAT_MP4LATM;
		break;
	case GXADEC_CODEC_AC3:
		p.codec.id = SND_AUDIOCODEC_BESPOKE;
		p.codec.profile = GXADEC_BESPOKE_AC3;
		break;
	default:
		p.codec.id = SND_AUDIOCODEC_BESPOKE;
		p.codec.profile = GXADEC_BESPOKE_EAC3;
		break;
	}
	if (ioctl(cfd, SNDRV_COMPRESS_SET_PARAMS, &p) < 0) {
		perror("SNDRV_COMPRESS_SET_PARAMS");
		close(cfd);
		cfd = -1;
		a_failed = 1;
		return;
	}
	acodec = codec;
	fprintf(stderr, "audio: %s, compress offload (%s)\n", codec_names[codec], cdev);
}

/* the drain blocks until the last sample is played: not in the main loop */
static void *o_drain(void *arg)
{
	if (ioctl(cfd, SNDRV_COMPRESS_DRAIN) < 0)
		perror("SNDRV_COMPRESS_DRAIN");
	o_drained = 1;
	return arg;
}

/* ================= DRM ================= */

static int dfd = -1;
static uint32_t crtc_id, conn_id, vplane, pplane, crtc_w, crtc_h, prop_interlace;
static tb_t period = 20 * TB_MS;		/* one vblank of the output mode */
static struct {
	uint32_t fb_id, crtc_id, src_x, src_y, src_w, src_h, crtc_x, crtc_y, crtc_w, crtc_h;
} vp;

static void dio(unsigned long req, void *arg, const char *what)
{
	if (ioctl(dfd, req, arg) < 0)
		die(what);
}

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

static void modeset(struct drm_mode_modeinfo *m);

/*
 * The connector's preferred mode (else its first one). For a display
 * nothing has switched on yet: without the DRM console (fbdev emulation off,
 * which gives its 4 MB back to the system) no mode is set at boot.
 */
static int preferred_mode(struct drm_mode_modeinfo *out)
{
	struct drm_mode_get_connector gc = { .connector_id = conn_id };
	struct drm_mode_modeinfo modes[64];
	unsigned int i;

	dio(DRM_IOCTL_MODE_GETCONNECTOR, &gc, "GETCONNECTOR");
	if (gc.connection != 1 || !gc.count_modes)
		return 0;
	if (gc.count_modes > 64)
		gc.count_modes = 64;
	gc.modes_ptr = (uintptr_t)modes;
	gc.count_props = gc.count_encoders = 0;
	dio(DRM_IOCTL_MODE_GETCONNECTOR, &gc, "GETCONNECTOR");
	*out = modes[0];
	for (i = 0; i < gc.count_modes; i++)
		if (modes[i].type & DRM_MODE_TYPE_PREFERRED) {
			*out = modes[i];
			break;
		}
	return 1;
}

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
		if (!preferred_mode(&gc.mode)) {
			fprintf(stderr, "display off and no display connected\n");
			exit(1);
		}
		modeset(&gc.mode);	/* sets crtc_w/h, period */
	} else {
		crtc_w = gc.mode.hdisplay;
		crtc_h = gc.mode.vdisplay;
		period = (tb_t)gc.mode.htotal * gc.mode.vtotal * (TB / 1000) / gc.mode.clock /
			 (gc.mode.flags & DRM_MODE_FLAG_INTERLACE ? 2 : 1);
	}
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
	vp.fb_id = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "FB_ID", NULL);
	vp.crtc_id = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "CRTC_ID", NULL);
	vp.src_x = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "SRC_X", NULL);
	vp.src_y = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "SRC_Y", NULL);
	vp.src_w = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "SRC_W", NULL);
	vp.src_h = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "SRC_H", NULL);
	vp.crtc_x = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "CRTC_X", NULL);
	vp.crtc_y = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "CRTC_Y", NULL);
	vp.crtc_w = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "CRTC_W", NULL);
	vp.crtc_h = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "CRTC_H", NULL);
	prop_interlace = prop_id(vplane, DRM_MODE_OBJECT_PLANE, "interlace", NULL);
	fprintf(stderr, "display: %ux%u%s, %.2f Hz\n", crtc_w, crtc_h,
		gc.mode.flags & DRM_MODE_FLAG_INTERLACE ? "i" : "p", (double)TB / period);
}

static uint32_t a_objs[4], a_cnt[4], a_props[32];
static uint64_t a_vals[32];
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

static void modeset(struct drm_mode_modeinfo *m)
{
	struct drm_mode_create_blob blob = { .data = (uintptr_t)m, .length = sizeof(*m) };

	dio(DRM_IOCTL_MODE_CREATEPROPBLOB, &blob, "CREATEPROPBLOB");
	a_add(crtc_id, prop_id(crtc_id, DRM_MODE_OBJECT_CRTC, "MODE_ID", NULL), blob.blob_id);
	a_add(crtc_id, prop_id(crtc_id, DRM_MODE_OBJECT_CRTC, "ACTIVE", NULL), 1);
	a_add(conn_id, prop_id(conn_id, DRM_MODE_OBJECT_CONNECTOR, "CRTC_ID", NULL), crtc_id);
	if (a_commit(DRM_MODE_ATOMIC_ALLOW_MODESET))
		die("modeset");
	period = (tb_t)m->htotal * m->vtotal * (TB / 1000) / m->clock /
		 (m->flags & DRM_MODE_FLAG_INTERLACE ? 2 : 1);
	crtc_w = m->hdisplay;
	crtc_h = m->vdisplay;
	fprintf(stderr, "output %s@%u%s\n", m->name, m->vrefresh,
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
		    (int)modes[i].vrefresh == hz && !(modes[i].flags & DRM_MODE_FLAG_INTERLACE))
			break;
	if (i == gc.count_modes) {
		fprintf(stderr, "no %ux%u@%d mode\n", crtc_w, crtc_h, hz);
		exit(1);
	}
	modeset(&modes[i]);
}

/* ================= video decoder ================= */

static int vfd = -1, vcodec_pix, v_failed;
static void *outp[NOUT];
static size_t outlen[NOUT];
static int out_free[NOUT], n_out_free;
static int out_on, stop_sent, v_eof;
static struct { uint8_t *data; size_t len, off; int64_t pts; } vq[VQ_MAX];
static unsigned int vq_h, vq_n;
static size_t vq_bytes;
static uint8_t *vcur;			/* PES being assembled (pre-roll: queued) */
static size_t vcur_len, vcur_cap;
static int64_t vcur_pts = NOPTS;
/*
 * Once playing, PES go straight into OUTPUT buffers (one copy less): the
 * input waits for a free buffer instead of queueing.
 */
static int v_direct, vbuf = -1;
static size_t vbuf_len;
static int64_t vbuf_pts = NOPTS;	/* 90 kHz */
static int ncap, cap_on, cap_queued;
static uint32_t capfb[MAXCAP];
static int capfield[MAXCAP];
static tb_t cappts[MAXCAP];
static unsigned int capw, caph, capstride;
static struct v4l2_rect vis;
static unsigned long v_units, v_decoded, v_shown, v_dropped, v_late_shown;
/* frames flow: the clock runs (offload: and a picture is up; its clock may start before) */
#define FLOWING (clk_pts != NOTB && (!offload || v_shown))

static void vio(unsigned long req, void *arg, const char *what)
{
	if (ioctl(vfd, req, arg) < 0)
		die(what);
}

static void vunit_push(uint8_t *data, size_t len, int64_t pts)
{
	/* a file waits at VQ_BYTES (want_in); live input cannot */
	if (vq_n == VQ_MAX || vq_bytes + len > (live ? VQ_BYTES : 4 * VQ_BYTES)) {
		free(data);
		if (verbose)
			fprintf(stderr, "video queue full, PES dropped\n");
		return;
	}
	vq[(vq_h + vq_n) % VQ_MAX].data = data;
	vq[(vq_h + vq_n) % VQ_MAX].len = len;
	vq[(vq_h + vq_n) % VQ_MAX].off = 0;
	vq[(vq_h + vq_n) % VQ_MAX].pts = pts;
	vq_n++;
	vq_bytes += len;
}

static void out_streamon(void)
{
	int type = OUTT;

	if (!out_on) {
		vio(VIDIOC_STREAMON, &type, "STREAMON out");
		out_on = 1;
	}
}

/* the direct buffer to the decoder (an empty one goes back to the free list) */
static void vbuf_queue(void)
{
	struct v4l2_plane pl = { .bytesused = vbuf_len };
	struct v4l2_buffer b = { .type = OUTT, .memory = V4L2_MEMORY_MMAP, .index = vbuf,
				 .m.planes = &pl, .length = 1 };

	if (vbuf < 0)
		return;
	if (vbuf_len) {
		pts_to_tv(vbuf_pts, &b.timestamp);
		vio(VIDIOC_QBUF, &b, "QBUF out");
		tr('I', vbuf_pts == NOPTS ? NOTB : vbuf_pts * TB_PTS, NOTB, vbuf, (int)vbuf_len);
		out_streamon();
	} else {
		out_free[n_out_free++] = vbuf;
	}
	vbuf = -1;
	vbuf_len = 0;
}

static void vpes_end(void)
{
	vbuf_queue();
	if (vcur_len) {
		vunit_push(vcur, vcur_len, vcur_pts);
		vcur = NULL;
		vcur_len = vcur_cap = 0;
	}
	vcur_pts = NOPTS;
}

static int vpid;				/* defined with the TS state below */

/* would this video packet find no room? (direct mode: then the input waits) */
static int video_blocked(const uint8_t *p)
{
	int pid = (p[1] & 0x1f) << 8 | p[2];

	if (pid != vpid || !v_direct)
		return 0;
	if (p[1] & 0x40 || vbuf < 0 || outlen[vbuf] - vbuf_len < 184)
		return !n_out_free;	/* a new PES, or the rest of a full buffer */
	return 0;
}

static void vpes_data(const uint8_t *p, size_t n)
{
	while (v_direct && n) {
		size_t k;

		if (vbuf < 0 || vbuf_len == outlen[vbuf]) {
			int64_t pts = vbuf_pts;	/* a split PES: same PTS on the rest */

			vbuf_queue();
			if (!n_out_free)
				return;		/* cannot happen: video_blocked() */
			vbuf = out_free[--n_out_free];
			vbuf_pts = pts;
		}
		k = n < outlen[vbuf] - vbuf_len ? n : outlen[vbuf] - vbuf_len;
		memcpy((uint8_t *)outp[vbuf] + vbuf_len, p, k);
		vbuf_len += k;
		p += k;
		n -= k;
	}
	if (v_direct)
		return;
	if (vcur_len + n > VUNIT_MAX)		/* huge PES: hand over what we have */
		vpes_end();
	if (vcur_len + n > vcur_cap) {
		size_t cap = vcur_cap ? vcur_cap * 2 : 65536;

		while (cap < vcur_len + n)
			cap *= 2;
		vcur = realloc(vcur, cap);
		if (!vcur)
			die("realloc");
		vcur_cap = cap;
	}
	memcpy(vcur + vcur_len, p, n);
	vcur_len += n;
}

static void qbuf_cap(int idx)
{
	struct v4l2_plane pl = { 0 };
	struct v4l2_buffer b = { .type = CAPT, .memory = V4L2_MEMORY_MMAP, .index = idx,
				 .m.planes = &pl, .length = 1 };

	vio(VIDIOC_QBUF, &b, "QBUF cap");
	cap_queued++;
}

/* queued PES units -> free OUTPUT buffers */
static void video_feed(void)
{
	while (vfd >= 0 && n_out_free && vq_n) {
		int idx = out_free[--n_out_free];
		struct v4l2_plane pl = { 0 };
		struct v4l2_buffer b = { .type = OUTT, .memory = V4L2_MEMORY_MMAP, .index = idx,
					 .m.planes = &pl, .length = 1 };
		size_t k = vq[vq_h].len - vq[vq_h].off;

		if (k > outlen[idx])
			k = outlen[idx];
		memcpy(outp[idx], vq[vq_h].data + vq[vq_h].off, k);
		pl.bytesused = k;
		pts_to_tv(vq[vq_h].pts, &b.timestamp);
		vio(VIDIOC_QBUF, &b, "QBUF out");
		tr('I', vq[vq_h].pts == NOPTS ? NOTB : vq[vq_h].pts * TB_PTS, NOTB, idx, (int)k);
		vq[vq_h].off += k;
		if (vq[vq_h].off == vq[vq_h].len) {
			vq_bytes -= vq[vq_h].len;
			free(vq[vq_h].data);
			vq_h = (vq_h + 1) % VQ_MAX;
			vq_n--;
		}
		out_streamon();
	}
}

/*
 * Make room in CMA before taking ~30 MB of it (root only; harmless
 * otherwise). Page cache and program pages in the CMA area have to move
 * out to the ~11 MB of normal memory, which the kernel mostly fills: with
 * a few MB of page cache in CMA (a box that has been up a while) the
 * migration ran normal memory dry and the OOM killer killed this program
 * in REQBUFS, or the system crawled for a minute before playback got
 * going. Dropping the clean page cache (and compacting) first leaves
 * almost nothing to move.
 */
static void free_cma(void)
{
	static const char *const knobs[][2] = {
		{ "/proc/sys/vm/drop_caches", "3" },
		{ "/proc/sys/vm/compact_memory", "1" },
	};
	unsigned int i;

	sync();
	for (i = 0; i < sizeof(knobs) / sizeof(knobs[0]); i++) {
		int fd = open(knobs[i][0], O_WRONLY);

		if (fd < 0)
			continue;
		if (write(fd, knobs[i][1], 1) < 0)
			;
		close(fd);
	}
}

/* a /proc/meminfo field in kB, -1 if not found */
static long meminfo_kb(const char *field)
{
	char line[128];
	size_t n = strlen(field);
	long kb = -1;
	FILE *f = fopen("/proc/meminfo", "r");

	if (!f)
		return -1;
	while (fgets(line, sizeof(line), f))
		if (!strncmp(line, field, n) && line[n] == ':') {
			kb = strtol(line + n + 1, NULL, 10);
			break;
		}
	fclose(f);
	return kb;
}

/*
 * How many capture buffers of `size` bytes the system can give up. They
 * come from CMA; whatever else sits there (page cache, program pages) moves
 * to free memory elsewhere, so the budget is the free memory as a whole
 * (measured here, after the decoders took their rings), less a reserve
 * above the kernel's watermarks (high: 1.35 MB on the box) for what is
 * allocated while playing. 1080 H.264: 8 buffers need ~30.7 MB free, 9 ~34.
 */
#define MEM_RESERVE_KB 2048

static int capture_fit(unsigned int size)
{
	long kb = meminfo_kb("MemFree");
	unsigned long per = (size + 0xffff) & ~0xffffUL;	/* CMA 64 KB alignment */

	if (kb < 0 || !per)
		return MAXCAP;
	kb -= MEM_RESERVE_KB;
	return kb > 0 ? (int)((unsigned long)kb * 1024 / per) : 0;
}

static void setup_capture(void)
{
	struct v4l2_format f = { .type = CAPT };
	struct v4l2_control c = { .id = V4L2_CID_MIN_BUFFERS_FOR_CAPTURE };
	struct v4l2_requestbuffers rb = { .type = CAPT, .memory = V4L2_MEMORY_MMAP };
	struct v4l2_selection sel = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
				      .target = V4L2_SEL_TGT_COMPOSE };
	int i, type = CAPT, want, fit;

	vio(VIDIOC_G_FMT, &f, "G_FMT cap");
	vio(VIDIOC_G_CTRL, &c, "G_CTRL");
	vio(VIDIOC_G_SELECTION, &sel, "G_SELECTION");
	vis = sel.r;
	capw = f.fmt.pix_mp.width;
	caph = f.fmt.pix_mp.height;
	capstride = f.fmt.pix_mp.plane_fmt[0].bytesperline;
	/*
	 * The decoder's minimum (its frame store + 2: on screen, in flight)
	 * + extra_cap decoded ahead. 1080 H.264 needs 8; a 9th fits only
	 * when little else is in memory. Make room first (free_cma), take
	 * the extra buffers only if they fit (capture_fit), and stop here
	 * if not even the minimum does: asking anyway runs the box out of
	 * memory and the OOM killer takes its services down with us.
	 */
	free_cma();
	want = c.value + extra_cap;
	fit = capture_fit(f.fmt.pix_mp.plane_fmt[0].sizeimage);
	if (fit < c.value) {
		fprintf(stderr, "video: not enough free memory for the decoder's %d buffers of %u KB "
			"(%ld KB free)\n", c.value, f.fmt.pix_mp.plane_fmt[0].sizeimage / 1024,
			meminfo_kb("MemFree"));
		exit(1);
	}
	if (want > fit)
		want = fit;
	for (i = 0; ; i++) {
		rb.count = want;
		if (!ioctl(vfd, VIDIOC_REQBUFS, &rb))
			break;
		if (errno != ENOMEM || i == 12)
			die("REQBUFS cap");
		if (want > c.value) {
			want--;
		} else {
			usleep(200000);
			free_cma();
		}
	}
	ncap = rb.count > MAXCAP ? MAXCAP : rb.count;
	fprintf(stderr, "video: %ux%u (visible %ux%u), %d buffers (decoder needs %d)\n", capw,
		caph, vis.width, vis.height, ncap, c.value);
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

static void video_open(int stype)
{
	struct v4l2_format f = { .type = OUTT };
	struct v4l2_requestbuffers rb = { .type = OUTT, .memory = V4L2_MEMORY_MMAP, .count = NOUT };
	struct v4l2_event_subscription sub = { .type = V4L2_EVENT_SOURCE_CHANGE };
	int i;

	vcodec_pix = stype == 0x1b ? V4L2_PIX_FMT_H264 : V4L2_PIX_FMT_MPEG2;
	vfd = open("/dev/video0", O_RDWR | O_NONBLOCK);
	if (vfd < 0) {
		perror("/dev/video0 (vdec modules loaded?)");
		v_failed = 1;
		return;
	}
	f.fmt.pix_mp.pixelformat = vcodec_pix;
	f.fmt.pix_mp.num_planes = 1;
	f.fmt.pix_mp.plane_fmt[0].sizeimage = OUT_SIZE;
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
		out_free[n_out_free++] = i;
	}
	fprintf(stderr, "video: %s\n", stype == 0x1b ? "H.264" : "MPEG-2");
}

/* ================= presentation ================= */

static int ready[MAXCAP], nready, rhead;	/* decoded, in display order */
static int shown = -1, flying = -1, vbl_wait, first_commit = 1;
static tb_t busy_until, frame_dur = 40 * TB_MS;
static tb_t last_vpts = NOTB;
static tb_t av_sum, av_min = INT64_MAX, av_max = INT64_MIN;
static unsigned long av_n;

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
	      capfield[idx] == V4L2_FIELD_INTERLACED_TB ? 1 :
	      capfield[idx] == V4L2_FIELD_INTERLACED_BT ? 2 : 0);
	if (first_commit && !keep_console) {
		a_add(pplane, prop_id(pplane, DRM_MODE_OBJECT_PLANE, "FB_ID", NULL), 0);
		a_add(pplane, prop_id(pplane, DRM_MODE_OBJECT_PLANE, "CRTC_ID", NULL), 0);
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

	if (vbl_wait || flying >= 0 || dfd < 0)
		return;
	dio(DRM_IOCTL_WAIT_VBLANK, &wv, "WAIT_VBLANK");
	vbl_wait = 1;
}

static void drop_head(void)
{
	tr('X', cappts[ready[rhead]], NOTB, ready[rhead], nready);
	qbuf_cap(ready[rhead]);
	rhead = (rhead + 1) % MAXCAP;
	nready--;
	v_dropped++;
}

/*
 * At vblank time t: a commit now is shown from "next" (the next vblank, or
 * after the second field of a bob frame still queued). Show the newest
 * frame that is due by then, drop older due ones; wait if none is due.
 */
static void schedule(tb_t t)
{
	tb_t next, c, half;

	if (flying >= 0 || !nready || !started)
		return;
	next = t + period;
	if (busy_until > next)
		next = busy_until;
	c = clock_at(next);
	if (c == NOTB) {
		/* no clock yet (ALSA filling): frames before the start go */
		while (nready > 1 && cappts[ready[(rhead + 1) % MAXCAP]] <= start_pts + frame_dur / 2)
			drop_head();
		want_vblank();
		return;
	}
	/* due: at the vblank nearest to its PTS (within half a vblank) */
	half = period / 2;
	while (nready > 1 && cappts[ready[(rhead + 1) % MAXCAP]] <= c + half)
		drop_head();
	if (cappts[ready[rhead]] > c + half) {
		want_vblank();		/* not yet */
		return;
	}
	if (cappts[ready[rhead]] < c - frame_dur - frame_dur / 2)
		v_late_shown++;
	tr('P', cappts[ready[rhead]], c, ready[rhead], nready);
	present(ready[rhead]);
	rhead = (rhead + 1) % MAXCAP;
	nready--;
}

static void drm_events(void)
{
	char buf[1024];
	ssize_t n = read(dfd, buf, sizeof(buf)), o;

	for (o = 0; o + (ssize_t)sizeof(struct drm_event) <= n; ) {
		struct drm_event_vblank *ev = (struct drm_event_vblank *)(buf + o);
		/* CLOCK_MONOTONIC like now_tb(); x 70.56 */
		tb_t t = (tb_t)ev->tv_sec * TB + ev->tv_usec * 70 + ev->tv_usec * 56 / 100;

		o += ev->base.length;
		if (ev->base.type == DRM_EVENT_FLIP_COMPLETE) {
			tb_t c = clock_at(t);

			if (shown >= 0)
				qbuf_cap(shown);	/* replaced: back to the decoder */
			shown = flying;
			flying = -1;
			tr('F', cappts[shown], c, shown, trace ? (int)((now_tb() - t) / 71) : 0);
			v_shown++;
			if (c != NOTB) {
				/* > 0: the picture is late against the sound */
				tb_t d = c - cappts[shown];

				av_sum += d;
				av_n++;
				if (d < av_min)
					av_min = d;
				if (d > av_max)
					av_max = d;
			}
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

static void video_poll(short revents)
{
	if (revents & POLLPRI) {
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
		out_free[n_out_free++] = b.index;
	}
	while (cap_on) {
		struct v4l2_plane pl = { 0 };
		struct v4l2_buffer b = { .type = CAPT, .memory = V4L2_MEMORY_MMAP,
					 .m.planes = &pl, .length = 1 };
		int64_t pts;
		tb_t t;

		if (ioctl(vfd, VIDIOC_DQBUF, &b))
			break;
		cap_queued--;
		if (pl.bytesused && nready < MAXCAP) {
			pts = tv_to_pts(&b.timestamp);
			t = pts == NOPTS ? NOTB : pts * TB_PTS;
			if (t == NOTB && last_vpts != NOTB)
				t = last_vpts + frame_dur;
			if (t != NOTB && last_vpts != NOTB && t > last_vpts &&
			    t - last_vpts < 100 * TB_MS)
				frame_dur = t - last_vpts;
			if (t != NOTB)
				last_vpts = t;
			capfield[b.index] = b.field;
			cappts[b.index] = t == NOTB ? 0 : t;
			tr('D', cappts[b.index], NOTB, b.index, b.field);
			ready[(rhead + nready) % MAXCAP] = b.index;
			nready++;
			v_decoded++;
			if (flying < 0)
				want_vblank();
		} else if (!(b.flags & V4L2_BUF_FLAG_LAST)) {
			qbuf_cap(b.index);
		}
		if (b.flags & V4L2_BUF_FLAG_LAST) {
			v_eof = 1;
			break;
		}
	}
}

/* ================= transport stream ================= */

static int prog_num = -1, vpid = -1, apid = -1, pmt_pid = -1;
static int vtype, atype = -1, pmt_done;
static struct sect { int pid, len, need; uint8_t buf[1024]; } pat_s = { .pid = 0 }, pmt_s;
static int vcc = -1, acc = -1, v_synced, a_synced;	/* seen a PES start */
static unsigned long ts_packets, cc_errors;
static int dmx_fd[4], n_dmx;

static void dmx_add(int pid)
{
	struct dmx_pes_filter_params f = {
		.pid = pid, .input = DMX_IN_FRONTEND, .output = DMX_OUT_TS_TAP,
		.pes_type = DMX_PES_OTHER, .flags = DMX_IMMEDIATE_START,
	};
	int fd;

	if (!live || n_dmx == 4)
		return;
	fd = open("/dev/dvb/adapter0/demux0", O_RDWR);
	if (fd < 0 || ioctl(fd, DMX_SET_PES_FILTER, &f) < 0)
		die("demux0 filter");
	dmx_fd[n_dmx++] = fd;
}

static int audio_codec_of(int stype, const uint8_t *desc, int dlen)
{
	int i;

	switch (stype) {
	case 0x03: case 0x04: return GXADEC_CODEC_MPEG;
	case 0x0f: return GXADEC_CODEC_AAC_ADTS;
	case 0x11: return GXADEC_CODEC_AAC_LATM;
	case 0x81: return GXADEC_CODEC_AC3;
	case 0x87: return GXADEC_CODEC_EAC3;
	case 0x06:
		for (i = 0; i + 2 <= dlen; i += 2 + desc[i + 1]) {
			if (desc[i] == 0x6a)
				return GXADEC_CODEC_AC3;
			if (desc[i] == 0x7a)
				return GXADEC_CODEC_EAC3;
			if (desc[i] == 0x7c)
				return GXADEC_CODEC_AAC_LATM;
		}
	}
	return -1;
}

static void parse_pmt(const uint8_t *s, int len)
{
	int pil = (s[10] & 0x0f) << 8 | s[11], i;

	if (s[0] != 2 || ((s[3] << 8) | s[4]) != prog_num)
		return;
	for (i = 12 + pil; i + 5 <= len - 4; ) {
		int st = s[i], pid = (s[i + 1] & 0x1f) << 8 | s[i + 2];
		int il = (s[i + 3] & 0x0f) << 8 | s[i + 4];

		if (vpid == -1 && (st == 0x1b || st == 0x02)) {
			vpid = pid;
			vtype = st;
		}
		if (apid == -1 && audio_codec_of(st, s + i + 5, il) >= 0) {
			apid = pid;
			atype = audio_codec_of(st, s + i + 5, il);
		}
		if (pid == vpid && !vtype)
			vtype = st;
		if (pid == apid && atype < 0)
			atype = audio_codec_of(st, s + i + 5, il);
		i += 5 + il;
	}
	pmt_done = 1;
	fprintf(stderr, "program %d: video pid %d (type 0x%02x), audio pid %d\n", prog_num,
		vpid, vtype, apid);
	if (vpid > 0)
		dmx_add(vpid);
	if (apid > 0)
		dmx_add(apid);
}

static void parse_pat(const uint8_t *s, int len)
{
	int i;

	if (s[0] != 0 || pmt_pid >= 0)
		return;
	for (i = 8; i + 4 <= len - 4; i += 4) {
		int pn = s[i] << 8 | s[i + 1], pid = (s[i + 2] & 0x1f) << 8 | s[i + 3];

		if (pn && (prog_num < 0 || pn == prog_num)) {
			prog_num = pn;
			pmt_pid = pid;
			pmt_s.pid = pid;
			dmx_add(pid);
			return;
		}
	}
}

/* PSI section reassembly (one section at a time is enough here) */
static void psi_packet(struct sect *ps, const uint8_t *p, int off, int pusi)
{
	int n;

	if (pusi) {
		off += 1 + p[off];		/* pointer field */
		ps->len = 0;
		ps->need = -1;
	} else if (ps->need <= 0) {
		return;
	}
	if (off >= 188)
		return;
	n = 188 - off;
	if (ps->len + n > (int)sizeof(ps->buf))
		n = sizeof(ps->buf) - ps->len;
	memcpy(ps->buf + ps->len, p + off, n);
	ps->len += n;
	if (ps->need < 0 && ps->len >= 3)
		ps->need = 3 + ((ps->buf[1] & 0x0f) << 8 | ps->buf[2]);
	if (ps->need > 0 && ps->len >= ps->need) {
		if (ps == &pat_s)
			parse_pat(ps->buf, ps->need);
		else
			parse_pmt(ps->buf, ps->need);
		ps->need = 0;
	}
}

static int64_t pes_pts(const uint8_t *h)
{
	if (!(h[7] & 0x80))
		return NOPTS;
	return pts_unwrap((uint64_t)(h[9] & 0x0e) << 29 | h[10] << 22 | (h[11] & 0xfe) << 14 |
			  h[12] << 7 | h[13] >> 1);
}

static void ts_packet(const uint8_t *p)
{
	int pid = (p[1] & 0x1f) << 8 | p[2], af = p[3] >> 4 & 3, pusi = p[1] & 0x40;
	int off = 4, *cc;

	ts_packets++;
	if (p[1] & 0x80 || !(af & 1))
		return;
	if (af & 2)
		off += 1 + p[4];
	if (off >= 188)
		return;
	if (pid == 0) {
		psi_packet(&pat_s, p, off, pusi);
		return;
	}
	if (pid == pmt_pid && !pmt_done) {
		psi_packet(&pmt_s, p, off, pusi);
		return;
	}
	if (pid != vpid && pid != apid)
		return;
	cc = pid == vpid ? &vcc : &acc;
	if (*cc >= 0 && (p[3] & 15) != ((*cc + 1) & 15) && (p[3] & 15) != *cc)
		cc_errors++;
	*cc = p[3] & 15;
	if (pusi) {
		const uint8_t *h = p + off;
		int64_t pts;

		if (off + 9 > 188 || h[0] || h[1] || h[2] != 1)
			return;
		pts = off + 14 <= 188 ? pes_pts(h) : NOPTS;
		off += 9 + h[8];
		if (off > 188)
			return;
		if (pid == vpid) {
			vpes_end();
			if (!v_direct && started && FLOWING && vfd >= 0) {
				/*
				 * Playing (the clock runs, frames go out and come
				 * back): drain the queue, then PES go straight in.
				 * Not before: the decoder may hold every buffer
				 * until the clock starts, which needs more input.
				 */
				video_feed();
				if (!vq_n && n_out_free)
					v_direct = 1;
			}
			if (v_direct) {
				vbuf = out_free[--n_out_free];	/* video_blocked() made sure */
				vbuf_pts = pts;
			} else {
				vcur_pts = pts;
			}
			v_synced = 1;
			v_units++;
		} else {
			apes_add(pts);
			a_synced = 1;
		}
	} else if (!(pid == vpid ? v_synced : a_synced)) {
		return;			/* before the first PES start */
	}
	if (pid == vpid)
		vpes_data(p + off, 188 - off);
	else
		afifo_put(p + off, 188 - off);
}

/* ================= main ================= */

static tb_t tm_loop, tm_read, tm_video, tm_audio, tm_drm;	/* slowest */
static unsigned long loops;

static void tmax(tb_t *m, tb_t t0)
{
	tb_t d;

	if (!verbose)
		return;
	d = now_tb() - t0;

	if (d > *m)
		*m = d;
}

static void stats(tb_t t0)
{
	struct gxadec_info info = { 0 };
	tb_t c = clock_at(now_tb());
	char a[96];

	if (adec >= 0)
		ioctl(adec, GXADEC_GET_INFO, &info);
	if (offload)
		snprintf(a, sizeof(a), "A offload %u in, %u dec, %u played, fifo %zu", o_ts.copied_total,
			 o_ts.pcm_frames, o_ts.pcm_io_frames, af_n);
	else
		snprintf(a, sizeof(a), "A %lu fr %u err %lu disc, es %u pcm %u fifo %u, %d xrun", a_frames,
			 info.errors, a_discont, info.es_level, info.pcm_level, pf_n, underruns);
	fprintf(stderr, "%6.1f s | %s | "
		"V %lu dec %lu shown %lu drop %lu late, q %u/%zuK ready %d | A-V %+.1f ms (%+.1f..%+.1f)%s"
		" | %lu loops, max ms: loop %.0f read %.0f video %.0f audio %.0f drm %.0f\n",
		(double)(now_tb() - t0) / TB, a, v_decoded, v_shown, v_dropped, v_late_shown, vq_n,
		vq_bytes / 1024, nready, av_n ? (double)av_sum / av_n / TB_MS : 0.0,
		av_n ? (double)av_min / TB_MS : 0.0, av_n ? (double)av_max / TB_MS : 0.0,
		c == NOTB ? " (no clock)" : "", loops, (double)tm_loop / TB_MS,
		(double)tm_read / TB_MS, (double)tm_video / TB_MS, (double)tm_audio / TB_MS,
		(double)tm_drm / TB_MS);
	tm_loop = tm_read = tm_video = tm_audio = tm_drm = 0;
	loops = 0;
	av_sum = 0;
	av_n = 0;
	av_min = INT64_MAX;
	av_max = INT64_MIN;
}

static uint8_t raw[188 * 174];		/* input read, not yet demuxed: 32 KB */
static size_t r_have;

/* demux what was read, as far as the video decoder can take it (1: waiting) */
static int ts_process(void)
{
	size_t o = 0;
	int blocked = 0;

	while (o + 188 <= r_have) {
		if (raw[o] != 0x47) {
			o++;
			continue;
		}
		if (video_blocked(raw + o)) {
			blocked = 1;
			break;
		}
		ts_packet(raw + o);
		o += 188;
	}
	memmove(raw, raw + o, r_have - o);
	r_have -= o;
	return blocked;
}

int main(int argc, char **argv)
{
	const char *path = "-";
	int in, opt, refresh = 0, in_eof = 0, eos_audio = 0, ts_blocked = 0, flushed = 0, dset = 0;
	pthread_t o_thr;
	tb_t t0, tstat, tl, tp;
	int rt_prio = 10;

	while ((opt = getopt(argc, argv, "p:V:A:Dm:I:o:Od:b:t:R:ckwnv")) != -1) {
		switch (opt) {
		case 'p': prog_num = strtol(optarg, NULL, 0); break;
		case 'V': vpid = strtol(optarg, NULL, 0); break;
		case 'A': apid = strtol(optarg, NULL, 0); break;
		case 'D': live = 1; break;
		case 'm': refresh = atoi(optarg); break;
		case 'I': refresh = -atoi(optarg); break;
		case 'o': av_off = (tb_t)(atof(optarg) * TB_MS); break;
		case 'O': offload = 1; break;
		case 'd': adev = optarg; dset = 1; break;
		case 'b': extra_cap = atoi(optarg); break;
		case 't':
			trace = fopen(optarg, "w");
			if (!trace)
				die(optarg);
			break;
		case 'R': rt_prio = atoi(optarg); break;
		case 'c': keep_console = 1; break;
		case 'k': keep_aspect = 1; break;
		case 'w': weave = 1; break;
		case 'n': sysclock = 1; break;
		case 'v': verbose++; break;
		default:
			fprintf(stderr, "usage: tsplay [-p program] [-V pid] [-A pid] [-D] [-m hz | -I hz] "
				"[-o ms] [-O] [-d alsa-dev] [-b n] [-t trace] [-R prio] [-c] [-k] [-w] [-n] [-v] "
				"[file.ts|-]\n");
			return 2;
		}
	}
	if (rt_prio > 0) {
		struct sched_param sp = { .sched_priority = rt_prio };

		if (sched_setscheduler(0, SCHED_FIFO, &sp)) {
			fprintf(stderr, "SCHED_FIFO %d: %s (playing at normal priority)\n",
				rt_prio, strerror(errno));
			rt_prio = 0;
		}
	}
	if (offload && dset)
		cdev = adev;
	if (optind < argc)
		path = argv[optind];
	if (vpid == 0)
		vpid = -2;		/* none */
	if (apid == 0)
		apid = -2;
	if (vpid != -1 && apid != -1)
		pmt_done = 1;		/* both given: no PSI needed */
	if (live) {
		if (pmt_done) {
			if (vpid > 0)
				dmx_add(vpid);
			if (apid > 0)
				dmx_add(apid);
		} else {
			dmx_add(0);
		}
		path = "/dev/dvb/adapter0/dvr0";
	}
	in = strcmp(path, "-") ? open(path, O_RDONLY | O_NONBLOCK) : 0;
	if (in < 0)
		die(path);
	if (live && ioctl(in, DMX_SET_BUFFER_SIZE, 1 << 20) < 0)
		perror("dvr0 buffer size");
	if (!live)
		posix_fadvise(in, 0, 0, POSIX_FADV_DONTNEED);
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	t0 = tstat = t_origin = now_tb();

	while (!stop) {
		struct pollfd p[5];
		int np = 0, pi_in = -1, pi_v = -1, pi_d = -1, pi_a = -1, pi_s = -1, got_in = 0;
		/*
		 * Input while there is room for it everywhere: before the start
		 * video PES queue up (3x more during pre-roll); playing, the
		 * queue drains first and PES go straight into OUTPUT buffers.
		 */
		int want_in = !in_eof && !ts_blocked && sizeof(raw) - r_have >= 188 * 16 &&
			      AFIFO - af_n >= sizeof(raw) &&
			      (v_direct || (vq_n < VQ_MAX && !(FLOWING && vq_n) &&
					    vq_bytes < (started ? VQ_BYTES : 3 * VQ_BYTES)));

		/*
		 * Streams known: open the decoders, audio first (when its codec
		 * is clear from the data; its buffers must not be squeezed out
		 * by the video decoder's).
		 */
		if (pmt_done && apid > 0 && adec < 0 && cfd < 0 && !a_failed && af_n >= 16) {
			int c = audio_sniff(atype);

			if (c >= 0 || af_n > 8192) {
				c = c >= 0 ? c : atype >= 0 ? atype : GXADEC_CODEC_MPEG;
				if (offload)
					offload_open(c);
				else
					audio_open(c);
			}
		}
		if (pmt_done && vpid > 0 && vfd < 0 && !v_failed &&
		    (apid <= 0 || adec >= 0 || cfd >= 0 || a_failed || v_units > 50)) {
			if (!vtype)
				vtype = 0x1b;
			drm_init();
			if (refresh > 0)
				set_refresh(refresh);
			else if (refresh < 0)
				set_1080i(-refresh);
			video_open(vtype);
		}
		if (!live && in_eof && !pmt_done) {
			fprintf(stderr, "no PMT found\n");
			return 1;
		}

		/*
		 * Start once the first video frame and the first audio PCM are
		 * there - or the video alone when no audio came for 3 s after it.
		 */
		if (!started && pmt_done) {
			int need_v = vpid > 0 && !v_failed && !v_eof;
			int need_a = apid > 0 && !a_failed && !a_eof && !sysclock;
			tb_t v0 = nready ? cappts[ready[rhead]] : NOTB;
			tb_t a0 = ps_n ? pseg[ps_h].pts : NOTB;
			static tb_t t_v0;

			if (offload) {
				/* before the start the audio waits as ES: the newest PES only */
				while (af_n > O_PREROLL && apes_n >= 2)
					o_drop_pes();
				a0 = cfd >= 0 && apes_n && apes[apes_h].pts != NOPTS ?
				     apes[apes_h].pts * TB_PTS : NOTB;
			}

			if (v0 != NOTB && !t_v0)
				t_v0 = now_tb();
			if (need_a && a0 == NOTB && v0 != NOTB && now_tb() - t_v0 > 3 * TB) {
				fprintf(stderr, "no audio: %lu frames read, %u PES queued, fifo %u, %s\n",
					a_frames, apes_n, pf_n, adec >= 0 ? "decoder open" : "no decoder");
				need_a = 0;
				sysclock = 1;
			}

			if ((!need_v || v0 != NOTB) && (!need_a || a0 != NOTB) &&
			    (v0 != NOTB || a0 != NOTB)) {
				start_pts = v0 == NOTB ? a0 : a0 == NOTB ? v0 : v0 > a0 ? v0 : a0;
				started = 1;
				if (!need_a) {
					clk_pts = start_pts;
					clk_t = now_tb() + TB / 10;
				}
				fprintf(stderr, "start: video %+.3f s, audio %+.3f s (first PTS vs start)\n",
					v0 == NOTB ? 0 : (double)(v0 - start_pts) / TB,
					a0 == NOTB ? 0 : (double)(a0 - start_pts) / TB);
				if (nready)
					want_vblank();
			}
		}

		if (want_in) {
			pi_in = np;
			p[np++] = (struct pollfd){ .fd = in, .events = POLLIN };
		}
		/* (after the LAST buffer the decoder stays readable: not polled) */
		if (vfd >= 0 && !v_eof && ((out_on && n_out_free < NOUT) || (cap_on && cap_queued))) {
			pi_v = np;
			p[np++] = (struct pollfd){ .fd = vfd, .events = POLLIN | POLLOUT | POLLPRI };
		}
		if (dfd >= 0) {
			pi_d = np;
			p[np++] = (struct pollfd){ .fd = dfd, .events = POLLIN };
		}
		/*
		 * Not after its end: the decoder stays readable (EOF) and the loop
		 * would spin. At SCHED_FIFO a spinning loop starves the kworkers,
		 * the one that carries out DRM's nonblocking commits among them
		 * (the last frames went up ~0.8 s late).
		 */
		if (adec >= 0 && !a_failed && !a_eof) {
			pi_a = np;
			p[np++] = (struct pollfd){ .fd = adec,
				.events = (af_n ? POLLOUT : 0) | (PF_FRAMES - pf_n >= 2048 || !started ? POLLIN : 0) };
		}
		if (cfd >= 0 && !a_failed && af_n && o_anchor != NOTB) {
			pi_a = np;		/* (SETUP state: POLLERR too, until the first write) */
			p[np++] = (struct pollfd){ .fd = cfd, .events = POLLOUT };
		}
		if (afd >= 0 && ps_n && started) {
			pi_s = np;
			p[np++] = (struct pollfd){ .fd = afd, .events = POLLOUT };
		}
		if (poll(p, np, 50) < 0) {
			if (errno == EINTR)
				continue;
			die("poll");
		}
		tl = verbose ? now_tb() : 0;
		loops++;
		if (rt_prio > 0) {
			/* a loop that never waits must not keep the CPU from everything else */
			static tb_t spin_t;
			static unsigned int spin_n;
			tb_t nw = now_tb();

			if (nw - spin_t > TB) {
				spin_t = nw;
				spin_n = 0;
			} else if (++spin_n > 5000) {
				struct sched_param sp = { .sched_priority = 0 };

				sched_setscheduler(0, SCHED_OTHER, &sp);
				fprintf(stderr, "main loop not waiting: back to normal priority\n");
				rt_prio = 0;
			}
		}
		/* syscalls below only for what poll() reported (each costs ~10 us here) */

		if (pi_in >= 0 && p[pi_in].revents & (POLLIN | POLLHUP | POLLERR)) {
			tb_t t_rd = verbose ? now_tb() : 0;
			ssize_t n = read(in, raw + r_have, sizeof(raw) - r_have);

			tmax(&tm_read, t_rd);
			got_in = n > 0;

			if (n == 0 && !live) {
				in_eof = 1;
			} else if (n > 0) {
				static off_t done_off;

				if (!live && (done_off += n) % (256 << 10) < (off_t)n)
					posix_fadvise(in, 0, done_off, POSIX_FADV_DONTNEED);
				r_have += n;
				ts_blocked = ts_process();
			} else if (n < 0 && errno != EAGAIN && errno != EOVERFLOW) {
				die("read input");
			}
		}
		tp = verbose ? now_tb() : 0;
		if (pi_d >= 0 && p[pi_d].revents & POLLIN)
			drm_events();
		tmax(&tm_drm, tp);
		tp = verbose ? now_tb() : 0;
		if (vfd >= 0 && ((pi_v >= 0 && p[pi_v].revents) || !cap_on || pi_v < 0))
			video_poll((pi_v >= 0 ? p[pi_v].revents : 0) | (cap_on ? 0 : POLLPRI));
		video_feed();
		if (ts_blocked && n_out_free) {		/* buffers came back: go on */
			ts_blocked = ts_process();
			got_in = 1;
		}
		if (in_eof && !ts_blocked && !flushed) {
			vpes_end();			/* the last PES */
			flushed = 1;
		}
		tmax(&tm_video, tp);
		if (flushed && !vq_n && vbuf < 0 && vfd >= 0 && out_on && !stop_sent) {
			struct v4l2_decoder_cmd dc = { .cmd = V4L2_DEC_CMD_STOP };

			vio(VIDIOC_DECODER_CMD, &dc, "DECODER_CMD stop");
			stop_sent = 1;
		}
		tp = verbose ? now_tb() : 0;
		if (offload && started && cfd >= 0 && !a_failed && o_anchor == NOTB && o_start_at(start_pts)) {
			fprintf(stderr, "audio from %+.3f s\n", (double)(o_anchor - start_pts) / TB);
			got_in = 1;		/* feed it now */
		}
		if (af_n && (!offload || o_anchor != NOTB) &&
		    (got_in || (pi_a >= 0 && p[pi_a].revents & POLLOUT)))
			audio_feed();
		if (o_need_start && o_written) {
			/* the I2S itself starts once the decoder knows the rate */
			o_need_start = 0;
			if (ioctl(cfd, SNDRV_COMPRESS_START) < 0) {
				perror("SNDRV_COMPRESS_START");
				a_failed = 1;
			} else {
				o_clk = 1;
				clk_fresh = 1;
			}
		}
		if (offload && started && a_failed && clk_pts == NOTB) {
			clk_pts = start_pts;	/* no sound: the system clock */
			clk_t = now_tb() + TB / 10;
		}
		if (flushed && !af_n && adec >= 0 && !eos_audio) {
			ioctl(adec, GXADEC_EOS);
			eos_audio = 1;
		}
		if (flushed && !af_n && cfd >= 0 && o_clk && !eos_audio) {
			if (pthread_create(&o_thr, NULL, o_drain, NULL)) {
				fprintf(stderr, "drain thread: %s\n", strerror(errno));
				o_drained = 1;
			}
			eos_audio = 1;
		}
		if (o_drained)
			a_eof = 1;
		if (adec >= 0 && (pi_a < 0 || p[pi_a].revents & (POLLIN | POLLERR) || !started))
			audio_read();
		if (started && ps_n && (afd < 0 || !a_running || pi_s < 0 || p[pi_s].revents))
			audio_play();
		tmax(&tm_audio, tp);
		tmax(&tm_loop, tl);

		/* the end: everything decoded, shown and heard */
		if (flushed && (vfd < 0 || v_eof || v_failed) && !nready && flying < 0 &&
		    ((adec < 0 && cfd < 0) || a_eof || a_failed) && !ps_n) {
			snd_pcm_sframes_t d = 0;

			if (afd < 0 || !a_running || ioctl(afd, SNDRV_PCM_IOCTL_DELAY, &d) < 0 || d <= 0)
				break;
		}
		if (verbose && tl - tstat >= TB) {
			tstat = tl;
			stats(t0);
		}
	}
	if (verbose)
		stats(t0);
	if (trace)
		fclose(trace);
	if (offload)
		fprintf(stderr, "%.1f s: video %lu PES, %lu decoded, %lu shown, %lu dropped; audio offload "
			"%u bytes in, %u samples decoded, %u played; %lu TS packets, %lu CC errors\n",
			(double)(now_tb() - t0) / TB, v_units, v_decoded, v_shown, v_dropped,
			o_ts.copied_total, o_ts.pcm_frames, o_ts.pcm_io_frames, ts_packets, cc_errors);
	else
		fprintf(stderr, "%.1f s: video %lu PES, %lu decoded, %lu shown, %lu dropped; audio %lu frames, "
			"%lu PTS jumps, %d underruns; %lu TS packets, %lu CC errors\n",
			(double)(now_tb() - t0) / TB, v_units, v_decoded, v_shown, v_dropped, a_frames,
			a_discont, underruns, ts_packets, cc_errors);
	return 0;
}
