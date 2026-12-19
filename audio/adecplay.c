// SPDX-License-Identifier: GPL-2.0
/*
 * adecplay: play MPEG audio (MP1/MP2/MP3), AC-3, E-AC-3 or AAC through the GX6605S
 * hardware audio decoder (/dev/gxadec, gx6605s-adec) and ALSA (the HDMI
 * output), with only kernel ioctls (static uClibc build, no alsa-lib).
 *
 *   adecplay [-d /dev/snd/pcmC0D0p] [-o out.s16] [-c mpeg|ac3|aac|latm|eac3]
 *            [-p pid] [-D] [-v] [file|-]
 *
 * The codec is taken from the first sync word of the input unless -c says.
 * The input is an elementary stream, or with -p a transport stream of which
 * that PID's PES payload is decoded (a recording, or live TV with -D: sets
 * a demux0 filter for the PID and reads dvr0; tune first, e.g. gxfe tune).
 * -o writes the decoded PCM (s16 stereo at the stream's rate) to a file
 * instead of playing it. Rates below 32 kHz (MPEG-2/2.5 "LSF") are
 * upsampled by 2 or 4 for the HDMI output, which takes 32/44.1/48 kHz.
 */
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#include <sound/asound.h>
#include <linux/dvb/dmx.h>

#include "gx6605s-adec.h"

/* --- ALSA, raw ioctls --- */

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

static unsigned int interval_get(struct snd_pcm_hw_params *p, int param)
{
	return p->intervals[param - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].min;
}

static void params_any(struct snd_pcm_hw_params *p)
{
	int i;

	memset(p, 0, sizeof(*p));
	for (i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_MASK - SNDRV_PCM_HW_PARAM_FIRST_MASK; i++)
		memset(&p->masks[i], 0xff, sizeof(p->masks[i]));
	for (i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; i++) {
		p->intervals[i].min = 0;
		p->intervals[i].max = UINT_MAX;
	}
	p->rmask = ~0u;
	p->info = ~0u;
}

static int alsa_open(const char *dev, unsigned int rate)
{
	unsigned int period = 1024, periods = 4;
	struct snd_pcm_hw_params hp;
	struct snd_pcm_sw_params sp;
	unsigned long boundary;
	int fd = open(dev, O_RDWR);

	if (fd < 0) {
		perror(dev);
		return -1;
	}
	params_any(&hp);
	mask_set(&hp, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
	mask_set(&hp, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S16_LE);
	mask_set(&hp, SNDRV_PCM_HW_PARAM_SUBFORMAT, SNDRV_PCM_SUBFORMAT_STD);
	interval_set(&hp, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
	interval_set(&hp, SNDRV_PCM_HW_PARAM_RATE, rate);
	interval_set(&hp, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, period);
	interval_set(&hp, SNDRV_PCM_HW_PARAM_PERIODS, periods);
	if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hp) < 0) {
		fprintf(stderr, "%s: HW_PARAMS %u Hz: %s\n", dev, rate, strerror(errno));
		close(fd);
		return -1;
	}
	period = interval_get(&hp, SNDRV_PCM_HW_PARAM_PERIOD_SIZE);
	periods = interval_get(&hp, SNDRV_PCM_HW_PARAM_PERIODS);
	memset(&sp, 0, sizeof(sp));
	for (boundary = (unsigned long)period * periods; boundary * 2 <= LONG_MAX / 4; )
		boundary *= 2;
	sp.tstamp_mode = SNDRV_PCM_TSTAMP_NONE;
	sp.period_step = 1;
	sp.avail_min = period;
	sp.start_threshold = (unsigned long)period * periods;
	sp.stop_threshold = (unsigned long)period * periods;
	sp.boundary = boundary;
	if (ioctl(fd, SNDRV_PCM_IOCTL_SW_PARAMS, &sp) < 0 ||
	    ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0) {
		perror("SW_PARAMS/PREPARE");
		close(fd);
		return -1;
	}
	return fd;
}

static int xruns;

static int alsa_write(int fd, const int16_t *s, size_t frames)
{
	struct snd_xferi x = { .buf = (void *)s, .frames = frames };

	while (x.frames) {
		x.result = 0;
		if (ioctl(fd, SNDRV_PCM_IOCTL_WRITEI_FRAMES, &x) < 0) {
			if (errno == EPIPE) {
				xruns++;
				ioctl(fd, SNDRV_PCM_IOCTL_PREPARE);
				continue;
			}
			if (errno == EINTR)
				continue;
			perror("WRITEI_FRAMES");
			return -1;
		}
		x.buf = (char *)x.buf + x.result * 4;
		x.frames -= x.result;
	}
	return 0;
}

/* --- TS -> PES payload --- */

struct ts {
	int pid;
	unsigned char pkt[188];
	int have;
	int in_pes;		/* seen a payload unit start */
	unsigned long packets, cc_errors;
	int cc;
};

/* append the ES bytes of TS data in to out (capacity cap), return the count */
static size_t ts_feed(struct ts *t, const unsigned char *in, size_t len,
		      unsigned char *out, size_t cap)
{
	size_t n = 0;

	while (len) {
		const unsigned char *p;
		int pid, af, off;

		if (!t->have && *in != 0x47) {	/* resync */
			in++;
			len--;
			continue;
		}
		while (len && t->have < 188) {
			t->pkt[t->have++] = *in++;
			len--;
		}
		if (t->have < 188)
			break;
		t->have = 0;
		p = t->pkt;
		pid = (p[1] & 0x1f) << 8 | p[2];
		if (pid != t->pid || (p[1] & 0x80))
			continue;
		t->packets++;
		af = p[3] >> 4 & 3;
		if (!(af & 1))
			continue;		/* no payload */
		if (t->cc >= 0 && (p[3] & 15) != ((t->cc + 1) & 15))
			t->cc_errors++;
		t->cc = p[3] & 15;
		off = 4;
		if (af & 2)
			off += 1 + p[4];
		if (p[1] & 0x40) {		/* PES header */
			if (off + 9 > 188 || p[off] || p[off + 1] || p[off + 2] != 1)
				continue;
			off += 9 + p[off + 8];
			t->in_pes = 1;
		}
		if (!t->in_pes || off >= 188)
			continue;
		if (n + 188 - off > cap) {
			fprintf(stderr, "TS demux: output full\n");
			break;
		}
		memcpy(out + n, p + off, 188 - off);
		n += 188 - off;
	}
	return n;
}

/* --- codec from the first sync word --- */

static const char *const codec_names[] = { "mpeg", "ac3", "aac", "latm", "eac3" };
#define NCODECS (int)(sizeof(codec_names) / sizeof(codec_names[0]))

static int sniff(const unsigned char *b, size_t n)
{
	size_t i = 0;

	if (n >= 10 && !memcmp(b, "ID3", 3))	/* ID3v2 tag in front of an MP3 */
		i = 10 + ((b[6] & 0x7f) << 21 | (b[7] & 0x7f) << 14 | (b[8] & 0x7f) << 7 | (b[9] & 0x7f));
	for (; i + 1 < n; i++) {
		if (b[i] == 0x0b && b[i + 1] == 0x77 && i + 5 < n)	/* bsid > 10: E-AC-3 */
			return (b[i + 5] >> 3) > 10 ? GXADEC_CODEC_EAC3 : GXADEC_CODEC_AC3;
		if (b[i] == 0xff && (b[i + 1] & 0xf6) == 0xf0)	/* 12-bit sync, layer 0 */
			return GXADEC_CODEC_AAC_ADTS;
		if (b[i] == 0xff && (b[i + 1] & 0xe0) == 0xe0 && (b[i + 1] & 0x06))
			return GXADEC_CODEC_MPEG;
		if (b[i] == 0x56 && (b[i + 1] & 0xe0) == 0xe0)	/* LOAS sync 0x2b7 */
			return GXADEC_CODEC_AAC_LATM;
	}
	return -1;
}

/* --- linear upsampling by f (2 or 4) for the rates HDMI can't take --- */

static size_t upsample(const int16_t *in, size_t frames, int f, int16_t *last, int16_t *out)
{
	size_t i;
	int k, c;

	for (i = 0; i < frames; i++)
		for (k = 1; k <= f; k++)
			for (c = 0; c < 2; c++) {
				int a = last[c], b = in[2 * i + c];

				*out++ = a + (b - a) * k / f;
				if (k == f)
					last[c] = b;
			}
	return frames * f;
}

static volatile sig_atomic_t stop;

static void on_signal(int sig)
{
	stop = 1;
}

static double now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int main(int argc, char **argv)
{
	const char *adev = "/dev/snd/pcmC0D0p", *path = "-", *outpath = NULL;
	static unsigned char inbuf[65536], raw[16384];
	static int16_t pcm[8192], up[8192 * 4];
	struct ts ts = { .pid = -1, .cc = -1 };
	size_t inlen = 0, inoff = 0, played = 0;
	unsigned int rate = 0, verbose = 0;
	int dec, in, out = -1, opt, eof = 0, eos = 0, factor = 1, live = 0, dmx = -1;
	int codec = -1, codec_set = 0, i;
	int16_t last[2] = { 0, 0 };
	struct gxadec_info info;
	double t0 = now(), tlast = 0;

	while ((opt = getopt(argc, argv, "d:o:c:p:Dv")) != -1) {
		switch (opt) {
		case 'c':
			for (i = 0; i < NCODECS && strcmp(optarg, codec_names[i]); i++)
				;
			if (i == NCODECS) {
				fprintf(stderr, "codec: mpeg, ac3, aac, latm or eac3\n");
				return 2;
			}
			codec = i;
			break;
		case 'd': adev = optarg; break;
		case 'o': outpath = optarg; break;
		case 'p': ts.pid = strtol(optarg, NULL, 0); break;
		case 'D': live = 1; break;
		case 'v': verbose++; break;
		default:
			fprintf(stderr, "usage: %s [-d alsa-dev] [-o out.s16] [-c mpeg|ac3|aac|latm|eac3] "
				"[-p ts-pid [-D]] [-v] [file|-]\n", argv[0]);
			return 2;
		}
	}
	if (optind < argc)
		path = argv[optind];
	if (live) {
		struct dmx_pes_filter_params f = {
			.pid = ts.pid, .input = DMX_IN_FRONTEND, .output = DMX_OUT_TS_TAP,
			.pes_type = DMX_PES_OTHER, .flags = DMX_IMMEDIATE_START,
		};

		if (ts.pid < 0) {
			fprintf(stderr, "-D needs -p pid\n");
			return 2;
		}
		dmx = open("/dev/dvb/adapter0/demux0", O_RDWR);
		if (dmx < 0 || ioctl(dmx, DMX_SET_BUFFER_SIZE, 256 * 1024) < 0 ||
		    ioctl(dmx, DMX_SET_PES_FILTER, &f) < 0) {
			perror("demux0");
			return 1;
		}
		path = "/dev/dvb/adapter0/dvr0";
	}
	in = strcmp(path, "-") ? open(path, O_RDONLY) : 0;
	if (in < 0) {
		perror(path);
		return 1;
	}
	dec = open("/dev/gxadec", O_RDWR | O_NONBLOCK);
	if (dec < 0) {
		perror("/dev/gxadec");
		return 1;
	}
	if (outpath) {
		out = open(outpath, O_WRONLY | O_CREAT | O_TRUNC, 0644);
		if (out < 0) {
			perror(outpath);
			return 1;
		}
	}
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);

	while (!stop) {
		struct pollfd p[2] = {
			{ .fd = dec, .events = POLLIN },
			{ .fd = in, .events = POLLIN },
		};
		int np = 1;
		ssize_t n;

		if (inoff < inlen)
			p[0].events |= POLLOUT;
		else if (!eof)
			np = 2;
		if (poll(p, np, 1000) < 0) {
			if (errno == EINTR)
				continue;
			perror("poll");
			break;
		}
		if (p[0].revents & POLLERR) {
			fprintf(stderr, "decoder failed\n");
			break;
		}
		/* input */
		if (np == 2 && (p[1].revents & (POLLIN | POLLHUP))) {
			n = read(in, ts.pid >= 0 ? raw : inbuf, ts.pid >= 0 ? sizeof(raw) : sizeof(inbuf));
			if (n <= 0) {
				eof = 1;
			} else if (ts.pid >= 0) {
				inlen = ts_feed(&ts, raw, n, inbuf, sizeof(inbuf));
				inoff = 0;
			} else {
				inlen = n;
				inoff = 0;
			}
		}
		if (!codec_set && inoff < inlen) {
			if (codec < 0)
				codec = sniff(inbuf + inoff, inlen - inoff);
			if (codec < 0) {
				fprintf(stderr, "no known sync word in the first %zu bytes, trying MPEG\n",
					inlen - inoff);
				codec = GXADEC_CODEC_MPEG;
			}
			fprintf(stderr, "codec: %s\n", codec_names[codec]);
			if (codec != GXADEC_CODEC_MPEG && ioctl(dec, GXADEC_SET_CODEC, codec) < 0) {
				perror("GXADEC_SET_CODEC (firmware in /lib/firmware/gx6605s?)");
				break;
			}
			codec_set = 1;
		}
		if (inoff < inlen && (p[0].revents & POLLOUT || np == 2)) {
			n = write(dec, inbuf + inoff, inlen - inoff);
			if (n > 0)
				inoff += n;
			else if (n < 0 && errno != EAGAIN) {
				perror("write /dev/gxadec");
				break;
			}
		}
		if (eof && inoff >= inlen && !eos) {
			ioctl(dec, GXADEC_EOS);
			eos = 1;
		}
		/* output */
		if (p[0].revents & POLLIN) {
			if (ioctl(dec, GXADEC_GET_INFO, &info) < 0) {
				perror("GXADEC_GET_INFO");
				break;
			}
			n = read(dec, pcm, sizeof(pcm));
			if (n == 0)
				break;		/* end of stream */
			if (n < 0) {
				if (errno == EAGAIN)
					continue;
				perror("read /dev/gxadec");
				break;
			}
			if (info.rate != rate) {
				rate = info.rate;
				factor = rate < 16000 ? 4 : rate < 32000 ? 2 : 1;
				fprintf(stderr, "%u Hz, %u channels, %u bit/s%s\n", rate, info.channels,
					info.bitrate, out < 0 && factor > 1 ? " (upsampled)" : "");
				if (!outpath) {
					if (out >= 0) {
						ioctl(out, SNDRV_PCM_IOCTL_DRAIN);
						close(out);
					}
					out = alsa_open(adev, rate * factor);
					if (out < 0)
						break;
				}
			}
			if (outpath) {
				if (write(out, pcm, n) != n) {
					perror(outpath);
					break;
				}
			} else if (factor > 1) {
				size_t fr = upsample(pcm, n / 4, factor, last, up);

				if (alsa_write(out, up, fr) < 0)
					break;
			} else if (alsa_write(out, pcm, n / 4) < 0) {
				break;
			}
			played += n / 4;
		}
		if (verbose && now() - tlast >= 1) {
			tlast = now();
			ioctl(dec, GXADEC_GET_INFO, &info);
			fprintf(stderr, "%6.1f s: %u frames, %u errors, %u Hz, %u bit/s, es %u, pcm %u, state %u%s\n",
				played / (double)(rate ? rate : 1), info.frames, info.errors, info.rate,
				info.bitrate, info.es_level, info.pcm_level, info.state,
				ts.pid >= 0 ? "" : "");
			if (ts.pid >= 0)
				fprintf(stderr, "        TS: %lu packets, %lu CC errors\n", ts.packets,
					ts.cc_errors);
		}
	}
	if (!outpath && out >= 0)
		ioctl(out, SNDRV_PCM_IOCTL_DRAIN);
	ioctl(dec, GXADEC_GET_INFO, &info);
	fprintf(stderr, "%zu samples (%.2f s audio) in %.2f s, %u frames, %u errors, %d underruns\n",
		played, rate ? (double)played / rate : 0.0, now() - t0, info.frames, info.errors, xruns);
	return 0;
}
