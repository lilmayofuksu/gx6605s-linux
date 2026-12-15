/*
 * gxts: read a PID-filtered transport stream from /dev/dvb/adapter0/dvr0
 * (Linux DVB demux API) and report per-PID packet counts, continuity errors
 * and bit rate; optionally save the stream.
 *   gxts [-t secs] [-o file.ts] [-n] [-i ms] pid [pid...]
 *   -n      leave null packets (0x1FFF) out of the -o file
 *   -x      just read and discard (no per-packet work; for CPU measurements)
 *   -L s    PIDs given after a "+" argument are added at s seconds and
 *           removed at 2s seconds (tests filter changes while streaming)
 *   -i ms   whole-TS mode (pid 8192): print a per-interval kbit/s table
 *           for every PID above 500 kbit/s plus the total
 * The frontend must be tuned and held (e.g. "gxfe tune ... 60 &").
 */
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#include <linux/dvb/dmx.h>

#define MAXP 64
#define MAXI 1200	/* intervals kept for -i */
#define MAXT 64		/* PIDs tracked for -i */

static int open_filter(int *fd, int pid)
{
	struct dmx_pes_filter_params f = {
		.pid = pid, .input = DMX_IN_FRONTEND, .output = DMX_OUT_TS_TAP,
		.pes_type = DMX_PES_OTHER, .flags = DMX_IMMEDIATE_START,
	};

	*fd = open("/dev/dvb/adapter0/demux0", O_RDWR);
	if (*fd < 0 || ioctl(*fd, DMX_SET_BUFFER_SIZE, 188 * 1024) < 0 ||
	    ioctl(*fd, DMX_SET_PES_FILTER, &f) < 0) {
		fprintf(stderr, "pid 0x%04x: ", pid);
		perror("demux0 filter");
		return 1;
	}
	return 0;
}

static double now(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec / 1e9;
}

int main(int argc, char **argv)
{
	int secs = 5, n = 0, i, fd[MAXP], dvr, out = -1, opt, nonull = 0, ivl_ms = 0;
	int pids[MAXP], lastcc[MAXP];
	unsigned long cnt[MAXP] = { 0 }, ccerr[MAXP] = { 0 }, total = 0, bad = 0, other = 0;
	/* whole-TS (pid 8192) bookkeeping: per-PID counts + continuity */
	static unsigned long acnt[8192];
	static signed char acc[8192];
	static short slot[8192];		/* -i: PID -> tracked index + 1 */
	static unsigned short ser[MAXI][MAXT + 1];	/* -i: packets per interval */
	int tpid[MAXT], nt = 0, cur = 0;
	unsigned long accerr = 0;
	int all = 0;
	static uint8_t buf[188 * 512], obuf[188 * 512];
	size_t have = 0;
	double t0, t, el;

	int discard = 0;
	unsigned long long bytes = 0;

	int late = -1, late_state = 0, late_s = 5;

	while ((opt = getopt(argc, argv, "t:o:ni:xL:")) != -1) {
		if (opt == 'x')
			discard = 1;	/* read and drop: measures the kernel side */
		if (opt == 'L')
			late_s = atoi(optarg);
		if (opt == 't')
			secs = atoi(optarg);
		else if (opt == 'o')
			out = open(optarg, O_WRONLY | O_CREAT | O_TRUNC, 0644);
		else if (opt == 'n')
			nonull = 1;
		else if (opt == 'i')
			ivl_ms = atoi(optarg);
	}
	for (; optind < argc && n < MAXP; optind++) {
		if (!strcmp(argv[optind], "+")) {	/* PIDs after "+": added at L s, removed at 2L s */
			late = n;
			continue;
		}
		pids[n++] = strtol(argv[optind], NULL, 0);
	}
	for (i = 0; i < n; i++)
		all |= pids[i] == 8192;
	memset(acc, -1, sizeof(acc));
	if (!n) {
		fprintf(stderr, "usage: gxts [-t secs] [-o file.ts] [-n] [-i ms] pid [pid...]\n");
		return 1;
	}
	dvr = open("/dev/dvb/adapter0/dvr0", O_RDONLY | O_NONBLOCK);
	if (dvr < 0) {
		perror("dvr0");
		return 1;
	}
	ioctl(dvr, DMX_SET_BUFFER_SIZE, 188 * 8192);
	for (i = 0; i < (late < 0 ? n : late); i++)
		if (open_filter(&fd[i], pids[i]))
			return 1;
	for (i = 0; i < n; i++)
		lastcc[i] = -1;

	t0 = now();
	for (;;) {
		ssize_t r;
		size_t p, ob = 0;

		t = now();
		el = t - t0;
		if (el >= secs)
			break;
		if (late >= 0 && late_state == 0 && el >= late_s) {
			for (i = late; i < n; i++)
				if (open_filter(&fd[i], pids[i]))
					return 1;
			late_state = 1;
			fprintf(stderr, "%.1f s: added %d PIDs\n", el, n - late);
		} else if (late_state == 1 && el >= 2 * late_s) {
			for (i = late; i < n; i++)
				close(fd[i]);
			late_state = 2;
			fprintf(stderr, "%.1f s: removed them\n", el);
		}
		if (ivl_ms && all) {
			cur = (int)(el * 1000 / ivl_ms);
			if (cur >= MAXI)
				cur = MAXI - 1;
		}
		r = read(dvr, buf + have, sizeof(buf) - have);
		if (r <= 0) {
			/* block until the demux delivers (a sleep loop costs ~5% CPU here) */
			struct pollfd pfd = { .fd = dvr, .events = POLLIN };

			poll(&pfd, 1, 100);
			continue;
		}
		if (discard) {
			bytes += r;
			continue;
		}
		have += r;
		for (p = 0; p + 188 <= have; p += 188) {
			uint8_t *pk = buf + p;
			int pid = ((pk[1] & 0x1f) << 8) | pk[2], k;

			total++;
			if (pk[0] != 0x47) {
				bad++;
				continue;
			}
			if (out >= 0 && !(nonull && pid == 0x1fff)) {
				memcpy(obuf + ob, pk, 188);
				ob += 188;
			}
			if (all) {
				acnt[pid]++;
				if (ivl_ms) {
					if (!slot[pid] && nt < MAXT) {
						tpid[nt] = pid;
						slot[pid] = ++nt;
					}
					if (slot[pid])
						ser[cur][slot[pid] - 1]++;
					ser[cur][MAXT]++;
				}
				if ((pk[3] & 0x10) && pid != 0x1fff) {
					if (acc[pid] >= 0 && (pk[3] & 0xf) != ((acc[pid] + 1) & 0xf))
						accerr++;
					acc[pid] = pk[3] & 0xf;
				}
				continue;
			}
			for (k = 0; k < n && pids[k] != pid; k++)
				;
			if (k == n) {
				other++;
				continue;
			}
			cnt[k]++;
			if (pk[3] & 0x10) {
				if (lastcc[k] >= 0 && (pk[3] & 0xf) != ((lastcc[k] + 1) & 0xf))
					ccerr[k]++;
				lastcc[k] = pk[3] & 0xf;
			}
		}
		if (ob)
			write(out, obuf, ob);
		memmove(buf, buf + p, have - p);
		have -= p;
	}
	el = now() - t0;
	if (discard) {
		printf("%llu bytes in %.3f s (%.3f Mbit/s), discarded\n", bytes, el, bytes * 8 / 1e6 / el);
		return 0;
	}
	printf("%lu packets in %.3f s (%.3f Mbit/s), bad sync %lu, unexpected pid %lu\n",
	       total, el, total * 188.0 * 8 / 1e6 / el, bad, other);
	if (all) {
		int d = 0, j, nint;

		for (i = 0; i < 8192; i++)
			d += acnt[i] != 0;
		printf("whole TS: %d distinct PIDs, cc errors %lu (all PIDs except null)\n", d, accerr);
		for (i = 0; i < 8192; i++)
			if (acnt[i] * 188.0 * 8 / 1000 / el >= 500)
				printf("  pid 0x%04x: %8lu packets %8.1f kbit/s\n", i, acnt[i],
				       acnt[i] * 188.0 * 8 / 1000 / el);
		if (!ivl_ms)
			return 0;
		/* per-interval table: big PIDs as columns, kbit/s */
		nint = (int)(el * 1000 / ivl_ms);	/* complete intervals only */
		if (nint > MAXI)
			nint = MAXI;
		printf("t_ms");
		for (j = 0; j < nt; j++)
			if (acnt[tpid[j]] * 188.0 * 8 / 1000 / el >= 500)
				printf(",%04x", tpid[j]);
		printf(",total\n");
		for (i = 0; i < nint; i++) {
			printf("%d", i * ivl_ms);
			for (j = 0; j < nt; j++)
				if (acnt[tpid[j]] * 188.0 * 8 / 1000 / el >= 500)
					printf(",%.0f", ser[i][j] * 188.0 * 8 / ivl_ms);
			printf(",%.0f\n", ser[i][MAXT] * 188.0 * 8 / ivl_ms);
		}
		return 0;
	}
	for (i = 0; i < n; i++)
		printf("  pid 0x%04x: %8lu packets %8.1f kbit/s  cc errors %lu\n", pids[i], cnt[i],
		       cnt[i] * 188.0 * 8 / 1000 / el, ccerr[i]);
	return 0;
}
