// SPDX-License-Identifier: GPL-2.0
/*
 * compplay: play an audio elementary stream through an ALSA compress-offload
 * device with the plain kernel API (what tinycompress wraps), e.g. the
 * GX6605S audio decoder's "GX6605S Offload" card: MP3/MP2, AAC (ADTS or
 * LATM), AC-3 and E-AC-3 decoded and played to HDMI without the PCM
 * passing through user space. Prints the timestamps once a second.
 *
 *   compplay [-d /dev/snd/comprC1D0] [-c mp3|aac|latm|ac3|eac3] [-f bytes]
 *            [-n fragments] [-q] file
 */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#include <sound/compress_params.h>
#include <sound/compress_offload.h>

#include "gx6605s-adec.h"

static double now(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

static const char *const names[] = { "mp3", "aac", "latm", "ac3", "eac3" };

/* codec from the first sync word (ID3 skipped), as adecplay does */
static int sniff(const unsigned char *b, size_t n)
{
	size_t i = 0;

	if (n >= 10 && !memcmp(b, "ID3", 3))
		i = 10 + ((b[6] & 0x7f) << 21 | (b[7] & 0x7f) << 14 | (b[8] & 0x7f) << 7 | (b[9] & 0x7f));
	for (; i + 6 < n; i++) {
		if (b[i] == 0x0b && b[i + 1] == 0x77)
			return (b[i + 5] >> 3) > 10 ? 4 : 3;
		if (b[i] == 0xff && (b[i + 1] & 0xf6) == 0xf0)
			return 1;
		if (b[i] == 0xff && (b[i + 1] & 0xe0) == 0xe0 && (b[i + 1] & 0x06))
			return 0;
		if (b[i] == 0x56 && (b[i + 1] & 0xe0) == 0xe0)
			return 2;
	}
	return -1;
}

static void tstamp(int fd, const char *what, double t0)
{
	struct snd_compr_tstamp ts;

	if (ioctl(fd, SNDRV_COMPRESS_TSTAMP, &ts) < 0) {
		perror("SNDRV_COMPRESS_TSTAMP");
		return;
	}
	if (ts.sampling_rate)
		fprintf(stderr, "%6.2f s %s: %u bytes consumed, %u decoded, %u played (%.3f s) at %u Hz\n",
			now() - t0, what, ts.copied_total, ts.pcm_frames, ts.pcm_io_frames,
			(double)ts.pcm_io_frames / ts.sampling_rate, ts.sampling_rate);
	else
		fprintf(stderr, "%6.2f s %s: %u bytes consumed, %u decoded, %u played (rate not known yet)\n",
			now() - t0, what, ts.copied_total, ts.pcm_frames, ts.pcm_io_frames);
}

/* the driver stopped the stream (XRUN state): writes fail with EBADFD, drain with EPIPE */
static void stream_error(const char *what)
{
	if (errno == EBADFD || errno == EPIPE)
		fprintf(stderr, "%s: the driver stopped the stream (sample rate not playable?)\n", what);
	else
		perror(what);
}

int main(int argc, char **argv)
{
	const char *dev = "/dev/snd/comprC1D0";
	static unsigned char buf[16384];
	struct snd_compr_params p = { 0 };
	struct snd_compr_caps caps;
	unsigned int frag = 4096, nfrag = 8;
	int opt, codec = -1, quiet = 0, fd, in, started = 0, ver, i, failed = 0;
	size_t have = 0, off = 0, total = 0;
	double t0, tlast = 0;

	while ((opt = getopt(argc, argv, "d:c:f:n:q")) != -1) {
		switch (opt) {
		case 'd': dev = optarg; break;
		case 'c':
			for (codec = 0; codec < 5 && strcmp(optarg, names[codec]); codec++)
				;
			if (codec == 5) {
				fprintf(stderr, "codec: mp3, aac, latm, ac3 or eac3\n");
				return 2;
			}
			break;
		case 'f': frag = strtoul(optarg, NULL, 0); break;
		case 'n': nfrag = strtoul(optarg, NULL, 0); break;
		case 'q': quiet = 1; break;
		default:
			fprintf(stderr, "usage: compplay [-d dev] [-c mp3|aac|latm|ac3|eac3] [-f bytes] [-n fragments] [-q] file\n");
			return 2;
		}
	}
	if (optind >= argc) {
		fprintf(stderr, "no file\n");
		return 2;
	}
	in = open(argv[optind], O_RDONLY);
	if (in < 0) {
		perror(argv[optind]);
		return 1;
	}
	have = read(in, buf, sizeof(buf));
	if (codec < 0)
		codec = sniff(buf, have);
	if (codec < 0) {
		fprintf(stderr, "no known sync word: use -c\n");
		return 1;
	}

	fd = open(dev, O_WRONLY);
	if (fd < 0) {
		perror(dev);
		return 1;
	}
	if (ioctl(fd, SNDRV_COMPRESS_IOCTL_VERSION, &ver) < 0 || ioctl(fd, SNDRV_COMPRESS_GET_CAPS, &caps) < 0) {
		perror("VERSION/GET_CAPS");
		return 1;
	}
	fprintf(stderr, "%s: API %d.%d.%d, %u codecs:", dev, ver >> 16, (ver >> 8) & 0xff, ver & 0xff,
		caps.num_codecs);
	for (i = 0; i < (int)caps.num_codecs; i++)
		fprintf(stderr, " %u", caps.codecs[i]);
	fprintf(stderr, ", fragments %u..%u x %u..%u bytes; playing %s\n", caps.min_fragments,
		caps.max_fragments, caps.min_fragment_size, caps.max_fragment_size, names[codec]);

	p.buffer.fragment_size = frag;
	p.buffer.fragments = nfrag;
	p.codec.ch_in = p.codec.ch_out = 2;
	switch (codec) {
	case 0: p.codec.id = SND_AUDIOCODEC_MP3; break;
	case 1: p.codec.id = SND_AUDIOCODEC_AAC; p.codec.format = SND_AUDIOSTREAMFORMAT_MP4ADTS; break;
	case 2: p.codec.id = SND_AUDIOCODEC_AAC; p.codec.format = SND_AUDIOSTREAMFORMAT_MP4LATM; break;
	case 3: p.codec.id = SND_AUDIOCODEC_BESPOKE; p.codec.profile = GXADEC_BESPOKE_AC3; break;
	case 4: p.codec.id = SND_AUDIOCODEC_BESPOKE; p.codec.profile = GXADEC_BESPOKE_EAC3; break;
	}
	if (ioctl(fd, SNDRV_COMPRESS_SET_PARAMS, &p) < 0) {
		perror("SNDRV_COMPRESS_SET_PARAMS");
		return 1;
	}

	t0 = now();
	for (;;) {
		struct pollfd pf = { .fd = fd, .events = POLLOUT };
		ssize_t n;

		if (off == have) {
			n = read(in, buf, sizeof(buf));
			if (n <= 0)
				break;
			have = n;
			off = 0;
		}
		if (poll(&pf, 1, 2000) <= 0) {
			fprintf(stderr, "poll: %s\n", errno ? strerror(errno) : "timeout");
			break;
		}
		n = write(fd, buf + off, have - off);
		if (n < 0) {
			stream_error("write");
			failed = 1;
			break;
		}
		off += n;
		total += n;
		/* start once the buffer is full */
		if (!started && (n == 0 || total >= (size_t)frag * nfrag)) {
			if (ioctl(fd, SNDRV_COMPRESS_START) < 0) {
				perror("SNDRV_COMPRESS_START");
				return 1;
			}
			started = 1;
			tstamp(fd, "start", t0);
		}
		if (!quiet && now() - tlast >= 1) {
			tlast = now();
			tstamp(fd, "playing", t0);
		}
	}
	if (!failed) {
		if (!started && ioctl(fd, SNDRV_COMPRESS_START) < 0)
			perror("SNDRV_COMPRESS_START");
		tstamp(fd, "end of file", t0);
		if (ioctl(fd, SNDRV_COMPRESS_DRAIN) < 0) {
			stream_error("SNDRV_COMPRESS_DRAIN");
			failed = 1;
		}
	}
	tstamp(fd, failed ? "stopped" : "drained", t0);
	fprintf(stderr, "%zu bytes in %.2f s\n", total, now() - t0);
	close(fd);
	return failed;
}
