// SPDX-License-Identifier: GPL-2.0
/*
 * irwatch: show IR activity live from an rc-core receiver (/dev/lirc0):
 * the raw pulse/space timings, one line per frame, and what the kernel's
 * decoders made of it (protocol, scancode, repeat/toggle, keycode).
 *
 * usage: irwatch [-r | -s] [/dev/lircN]
 *   -r  raw timings only     -s  decoded scancodes only
 * Decoders are chosen in /sys/class/rc/rc0/protocols ("+nec +rc-5 ...").
 *
 * The C-SKY toolchain's kernel headers predate LIRC_MODE_SCANCODE (4.16),
 * so the ABI bits are defined here.
 */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#define LIRC_MODE_MODE2		0x00000004
#define LIRC_MODE_SCANCODE	0x00000008
#define LIRC_SET_REC_MODE	_IOW('i', 0x00000012, uint32_t)

#define LIRC_VALUE(v)		((v) & 0x00ffffff)
#define LIRC_TYPE(v)		((v) >> 24)
#define LIRC_TYPE_SPACE		0
#define LIRC_TYPE_PULSE		1
#define LIRC_TYPE_TIMEOUT	3
#define LIRC_TYPE_OVERFLOW	4

#define LIRC_SCANCODE_FLAG_TOGGLE	1
#define LIRC_SCANCODE_FLAG_REPEAT	2

struct lirc_scancode {
	uint64_t timestamp;
	uint16_t flags;
	uint16_t rc_proto;
	uint32_t keycode;
	uint64_t scancode;
};

static const char *const protos[] = {
	"unknown", "other", "rc-5", "rc-5x-20", "rc-5-sz", "jvc", "sony-12",
	"sony-15", "sony-20", "nec", "necx", "nec-32", "sanyo", "mce-kbd",
	"mce-mouse", "rc-6-0", "rc-6-6a-20", "rc-6-6a-24", "rc-6-6a-32",
	"rc-6-mce", "sharp", "xmp", "cec", "imon", "rc-mm-12", "rc-mm-24",
	"rc-mm-32", "xbox-dvd",
};

static void stamp(void)
{
	struct timespec ts;
	struct tm tm;

	clock_gettime(CLOCK_REALTIME, &ts);
	localtime_r(&ts.tv_sec, &tm);
	printf("%02d:%02d:%02d.%03ld ", tm.tm_hour, tm.tm_min, tm.tm_sec,
	       ts.tv_nsec / 1000000);
}

static int open_mode(const char *dev, uint32_t mode)
{
	int fd = open(dev, O_RDONLY | O_NONBLOCK);

	if (fd < 0) {
		fprintf(stderr, "%s: %s\n", dev, strerror(errno));
		return -1;
	}
	if (ioctl(fd, LIRC_SET_REC_MODE, &mode) < 0) {
		fprintf(stderr, "%s: set mode %#x: %s\n", dev, mode, strerror(errno));
		close(fd);
		return -1;
	}
	return fd;
}

int main(int argc, char **argv)
{
	const char *dev = "/dev/lirc0";
	int want_raw = 1, want_sc = 1, inframe = 0, nraw = 0, i;
	struct pollfd pfd[2];

	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-r"))
			want_sc = 0;
		else if (!strcmp(argv[i], "-s"))
			want_raw = 0;
		else if (argv[i][0] == '/')
			dev = argv[i];
		else {
			fprintf(stderr, "usage: irwatch [-r | -s] [/dev/lircN]\n");
			return 2;
		}
	}
	setvbuf(stdout, NULL, _IOLBF, 0);

	pfd[0].fd = want_raw ? open_mode(dev, LIRC_MODE_MODE2) : -1;
	pfd[1].fd = want_sc ? open_mode(dev, LIRC_MODE_SCANCODE) : -1;
	if ((want_raw && pfd[0].fd < 0) || (want_sc && pfd[1].fd < 0))
		return 1;
	pfd[0].events = pfd[1].events = POLLIN;
	fprintf(stderr, "watching %s (Ctrl-C to stop)\n", dev);

	for (;;) {
		if (poll(pfd, 2, -1) < 0) {
			if (errno == EINTR)
				continue;
			perror("poll");
			return 1;
		}
		if (pfd[0].revents & POLLIN) {
			uint32_t s[64];
			ssize_t n = read(pfd[0].fd, s, sizeof(s));

			for (i = 0; i < n / 4; i++) {
				uint32_t t = LIRC_TYPE(s[i]), v = LIRC_VALUE(s[i]);

				if (t == LIRC_TYPE_PULSE || t == LIRC_TYPE_SPACE) {
					if (!inframe) {
						if (t == LIRC_TYPE_SPACE)
							continue;	/* gap before the frame */
						stamp();
						printf("raw:");
						inframe = 1;
						nraw = 0;
					}
					printf(" %c%u", t == LIRC_TYPE_PULSE ? '+' : '-', v);
					nraw++;
				} else if (t == LIRC_TYPE_TIMEOUT) {
					if (inframe)
						printf("  (%d)\n", nraw);
					inframe = 0;
				} else if (t == LIRC_TYPE_OVERFLOW) {
					printf("%s[overflow]\n", inframe ? " " : "");
					inframe = 0;
				}
			}
		}
		if (pfd[1].revents & POLLIN) {
			struct lirc_scancode sc;

			while (read(pfd[1].fd, &sc, sizeof(sc)) == sizeof(sc)) {
				if (inframe) {		/* decoded before the timeout */
					printf("\n");
					inframe = 0;
				}
				stamp();
				printf("%-8s 0x%llx%s%s", sc.rc_proto < sizeof(protos) / sizeof(*protos) ?
				       protos[sc.rc_proto] : "?", (unsigned long long)sc.scancode,
				       sc.flags & LIRC_SCANCODE_FLAG_REPEAT ? " repeat" : "",
				       sc.flags & LIRC_SCANCODE_FLAG_TOGGLE ? " toggle" : "");
				if (sc.keycode)
					printf(" key %u", sc.keycode);
				printf("\n");
			}
		}
	}
}
