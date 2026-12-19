// SPDX-License-Identifier: GPL-2.0
/*
 * pcmplay: minimal ALSA player using only the PCM ioctls (no alsa-lib, no
 * mmap of the status/control pages, no SYNC_PTR).
 *
 *   pcmplay [-d /dev/snd/pcmC0D0p] [-r rate] [-p period_frames] [-n periods] [file|-]
 *
 * Plays 16-bit little-endian stereo. A RIFF/WAVE header is parsed (rate
 * taken from it); anything else is raw PCM at -r (default 48000).
 */
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <sound/asound.h>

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

/* skip a WAVE header, returning the sample rate (0 if not a WAVE file) */
static unsigned int wav_header(FILE *f, unsigned char *pre, size_t *npre)
{
	unsigned char h[12], ch[8];
	unsigned int rate = 0;

	*npre = fread(h, 1, 12, f);
	if (*npre < 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) {
		memcpy(pre, h, *npre);
		return 0;
	}
	*npre = 0;
	while (fread(ch, 1, 8, f) == 8) {
		uint32_t len = ch[4] | ch[5] << 8 | ch[6] << 16 | (uint32_t)ch[7] << 24;

		if (!memcmp(ch, "data", 4))
			break;
		if (!memcmp(ch, "fmt ", 4)) {
			unsigned char fmt[16];

			if (len < 16 || fread(fmt, 1, 16, f) != 16)
				break;
			rate = fmt[4] | fmt[5] << 8 | fmt[6] << 16 | (uint32_t)fmt[7] << 24;
			if (fmt[2] != 2 || fmt[14] != 16)
				fprintf(stderr, "warning: %u channels, %u bits (expecting 2, 16)\n",
					fmt[2], fmt[14]);
			len -= 16;
		}
		while (len--)
			fgetc(f);
	}
	return rate;
}

int main(int argc, char **argv)
{
	const char *dev = "/dev/snd/pcmC0D0p", *path = "-";
	unsigned int rate = 48000, period = 1024, periods = 4, wrate;
	struct snd_pcm_hw_params hp;
	struct snd_pcm_sw_params sp;
	unsigned char pre[12];
	size_t npre, total = 0;
	unsigned long boundary;
	int fd, opt, xruns = 0;
	char *buf;
	FILE *f;

	while ((opt = getopt(argc, argv, "d:r:p:n:")) != -1) {
		switch (opt) {
		case 'd': dev = optarg; break;
		case 'r': rate = strtoul(optarg, NULL, 0); break;
		case 'p': period = strtoul(optarg, NULL, 0); break;
		case 'n': periods = strtoul(optarg, NULL, 0); break;
		default:
			fprintf(stderr, "usage: %s [-d dev] [-r rate] [-p period] [-n periods] [file|-]\n",
				argv[0]);
			return 2;
		}
	}
	if (optind < argc)
		path = argv[optind];
	f = strcmp(path, "-") ? fopen(path, "rb") : stdin;
	if (!f) {
		perror(path);
		return 1;
	}
	wrate = wav_header(f, pre, &npre);
	if (wrate)
		rate = wrate;

	fd = open(dev, O_RDWR);
	if (fd < 0) {
		perror(dev);
		return 1;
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
		perror("HW_PARAMS");
		return 1;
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
	if (ioctl(fd, SNDRV_PCM_IOCTL_SW_PARAMS, &sp) < 0) {
		perror("SW_PARAMS");
		return 1;
	}
	if (ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0) {
		perror("PREPARE");
		return 1;
	}
	fprintf(stderr, "%s: %u Hz, period %u x %u frames\n", dev, rate, periods, period);

	buf = malloc(period * 4);
	memcpy(buf, pre, npre);
	for (;;) {
		size_t got = npre + fread(buf + npre, 1, period * 4 - npre, f);
		struct snd_xferi x;

		npre = 0;
		if (got < 4)
			break;
		x.buf = buf;
		x.frames = got / 4;
		x.result = 0;
		while (ioctl(fd, SNDRV_PCM_IOCTL_WRITEI_FRAMES, &x) < 0) {
			if (errno == EPIPE) {
				xruns++;
				ioctl(fd, SNDRV_PCM_IOCTL_PREPARE);
				continue;
			}
			perror("WRITEI_FRAMES");
			return 1;
		}
		total += x.frames;
	}
	ioctl(fd, SNDRV_PCM_IOCTL_DRAIN);
	fprintf(stderr, "played %zu frames (%.1f s), %d underruns\n", total, (double)total / rate, xruns);
	return 0;
}
