/*
 * gxmon: satellite signal logger for the GX6605S box.
 *
 *   gxmon [-o dir] [-p live_s] [-s sweep_s] [-t lock_ms] [-1] [TP...]
 *
 * TP = <MHz><V|H><kS/s>, e.g. 11225V30000 (Ku band, universal LNB:
 * LO 9750 below 11700 MHz, 10600 with the 22 kHz tone above).
 *
 * Every sweep_s seconds (aligned to the clock), if nothing else has the
 * frontend open, tune each reference TP in turn and log lock time, SNR
 * (mean/min over 1 s), AGC signal level and uncorrected blocks. The
 * frontend is closed between TPs so a SAT>IP client is locked out for at
 * most one TP (~1-4 s); minisatip simply retries on its next request.
 * While another program (minisatip) has the tuner, every live_s seconds log
 * what it is tuned to, read-only (status, SNR, level, UCB).
 *
 * Lines go to dir/YYYY-MM-DD.log (UTC), or stdout with -1 (one sweep, exit):
 *   2026-12-15T11:20:00Z sweep 11225V 30000 lock 185 snr 16.2 min 16.0 sig 40960 ucb 0
 *   2026-12-15T11:20:03Z sweep 12458H 27500 nolock - st 03 snr - sig 12000
 *   2026-12-15T11:21:00Z live 11794V 30000 lock - snr 12.3 min 12.1 sig 41500 ucb 0
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <linux/dvb/frontend.h>

#define FE "/dev/dvb/adapter0/frontend0"
#define DEMOD_PAGE 0x04E3C000UL	/* demod page 0xF2 = 0x04E3C800 + reg * 4 */
#define DISEQC_MODE 0x840	/* reg 0x10: bit6 = 18 V, [2:0] = 1 tone on */

struct tp {
	unsigned mhz, ksps;
	char pol;
};

static const char *outdir = "/var/log/gxmon";
static int once;
static volatile sig_atomic_t quit;

static void on_sig(int s)
{
	(void)s;
	quit = 1;
}

static double now_ms(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

static void msleep(int ms)
{
	struct timespec t = { ms / 1000, (ms % 1000) * 1000000L };

	while (nanosleep(&t, &t) && errno == EINTR && !quit)
		;
}

static void logline(const char *fmt, ...)
{
	char path[PATH_MAX], ts[32], day[16];
	time_t now = time(NULL);
	struct tm tm;
	FILE *f = stdout;
	va_list ap;

	gmtime_r(&now, &tm);
	strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%SZ", &tm);
	strftime(day, sizeof(day), "%Y-%m-%d", &tm);
	if (!once) {
		snprintf(path, sizeof(path), "%s/%s.log", outdir, day);
		f = fopen(path, "a");
		if (!f)
			return;
	}
	fprintf(f, "%s ", ts);
	va_start(ap, fmt);
	vfprintf(f, fmt, ap);
	va_end(ap);
	fputc('\n', f);
	if (f != stdout)
		fclose(f);
	else
		fflush(f);
}

/* does any other process have the frontend open? */
static int fe_busy(void)
{
	char p[64], l[64];
	struct dirent *d, *e;
	DIR *proc = opendir("/proc"), *fds;
	pid_t self = getpid();
	int busy = 0;

	if (!proc)
		return 0;
	while (!busy && (d = readdir(proc))) {
		if (d->d_name[0] < '0' || d->d_name[0] > '9' || atoi(d->d_name) == self)
			continue;
		snprintf(p, sizeof(p), "/proc/%s/fd", d->d_name);
		if (!(fds = opendir(p)))
			continue;
		while ((e = readdir(fds))) {
			char lp[96];
			ssize_t n;

			snprintf(lp, sizeof(lp), "%s/%s", p, e->d_name);
			n = readlink(lp, l, sizeof(l) - 1);
			if (n > 0) {
				l[n] = 0;
				if (!strcmp(l, FE)) {
					busy = 1;
					break;
				}
			}
		}
		closedir(fds);
	}
	closedir(proc);
	return busy;
}

/* SNR (0.1 dB) mean/min and signal level over n reads, step ms apart */
static void sample(int fd, int n, int step, int *mean, int *min, unsigned *sig)
{
	int i, cnt = 0, sum = 0, lo = INT_MAX;
	unsigned s = 0;

	for (i = 0; i < n && !quit; i++) {
		uint16_t snr = 0, str = 0;

		ioctl(fd, FE_READ_SNR, &snr);
		ioctl(fd, FE_READ_SIGNAL_STRENGTH, &str);
		s += str;
		if (snr && snr < 300) {
			sum += snr;
			cnt++;
			if (snr < lo)
				lo = snr;
		}
		if (i + 1 < n)
			msleep(step);
	}
	*mean = cnt ? (sum + cnt / 2) / cnt : -1;
	*min = cnt ? lo : -1;
	*sig = n ? s / n : 0;
}

static void fmt_db(char *b, size_t len, int v)
{
	if (v < 0)
		snprintf(b, len, "-");
	else
		snprintf(b, len, "%d.%d", v / 10, v % 10);
}

static int measure_tp(const struct tp *t, int lock_ms)
{
	int hi = t->mhz >= 11700, fd, i, mean, min, ms = -1;
	unsigned lo = hi ? 10600 : 9750, sig;
	uint32_t ucb0 = 0, ucb1 = 0;
	fe_status_t st = 0;
	char a[16], b[16];
	struct dtv_property p[8];
	struct dtv_properties ps = { .num = 0, .props = p };
	double t0;

	fd = open(FE, O_RDWR | O_NONBLOCK);
	if (fd < 0)
		return -1;	/* someone took the tuner */
	i = 0;
	p[i].cmd = DTV_CLEAR; p[i++].u.data = 0;
	p[i].cmd = DTV_DELIVERY_SYSTEM; p[i++].u.data = SYS_DVBS2;
	p[i].cmd = DTV_FREQUENCY; p[i++].u.data = (t->mhz - lo) * 1000;
	p[i].cmd = DTV_SYMBOL_RATE; p[i++].u.data = t->ksps * 1000;
	p[i].cmd = DTV_INVERSION; p[i++].u.data = INVERSION_AUTO;
	p[i].cmd = DTV_VOLTAGE; p[i++].u.data = t->pol == 'H' ? SEC_VOLTAGE_18 : SEC_VOLTAGE_13;
	p[i].cmd = DTV_TONE; p[i++].u.data = hi ? SEC_TONE_ON : SEC_TONE_OFF;
	p[i].cmd = DTV_TUNE; p[i++].u.data = 0;
	ps.num = i;
	t0 = now_ms();
	if (ioctl(fd, FE_SET_PROPERTY, &ps) < 0) {
		logline("sweep %u%c %u error tune %s", t->mhz, t->pol, t->ksps, strerror(errno));
		close(fd);
		return 0;
	}
	while (now_ms() - t0 < lock_ms && !quit) {
		st = 0;
		ioctl(fd, FE_READ_STATUS, &st);
		if (st & FE_HAS_LOCK) {
			ms = (int)(now_ms() - t0);
			break;
		}
		msleep(20);
	}
	if (ms >= 0) {
		msleep(500);	/* the noise estimate reads 0 right after lock */
		ioctl(fd, FE_READ_UNCORRECTED_BLOCKS, &ucb0);
		sample(fd, 10, 100, &mean, &min, &sig);
		ioctl(fd, FE_READ_UNCORRECTED_BLOCKS, &ucb1);
		st = 0;
		ioctl(fd, FE_READ_STATUS, &st);
		fmt_db(a, sizeof(a), mean);
		fmt_db(b, sizeof(b), min);
		logline("sweep %u%c %u %s %d snr %s min %s sig %u ucb %u", t->mhz, t->pol, t->ksps,
			st & FE_HAS_LOCK ? "lock" : "lost", ms, a, b, sig, ucb1 - ucb0);
	} else {
		sample(fd, 3, 50, &mean, &min, &sig);
		fmt_db(a, sizeof(a), mean);
		logline("sweep %u%c %u nolock - st %02x snr %s sig %u", t->mhz, t->pol, t->ksps,
			st, a, sig);
	}
	close(fd);
	return 0;
}

static void sweep(const struct tp *tps, int n, int lock_ms)
{
	int i;

	for (i = 0; i < n && !quit; i++) {
		if (fe_busy() || measure_tp(&tps[i], lock_ms) < 0) {
			logline("sweep busy - %d of %d TPs done", i, n);
			return;
		}
	}
}

/* read-only look at what another program has tuned */
static void live(void)
{
	static volatile uint32_t *demod;
	struct dtv_property p[3] = {
		{ .cmd = DTV_FREQUENCY }, { .cmd = DTV_SYMBOL_RATE }, { .cmd = DTV_DELIVERY_SYSTEM },
	};
	struct dtv_properties ps = { .num = 3, .props = p };
	fe_status_t st = 0;
	uint32_t ucb0 = 0, ucb1 = 0, mode = 0;
	unsigned sig, mhz = 0;
	int fd, mean, min;
	char a[16], b[16], pol = '?';

	if (!demod) {
		int m = open("/dev/mem", O_RDONLY | O_SYNC);

		if (m >= 0) {
			void *v = mmap(NULL, 4096, PROT_READ, MAP_SHARED, m, DEMOD_PAGE);

			if (v != MAP_FAILED)
				demod = v;
			close(m);
		}
	}
	fd = open(FE, O_RDONLY | O_NONBLOCK);
	if (fd < 0)
		return;
	ioctl(fd, FE_READ_STATUS, &st);
	if (demod) {
		mode = demod[DISEQC_MODE / 4];
		pol = mode & 0x40 ? 'H' : 'V';
	}
	if (ioctl(fd, FE_GET_PROPERTY, &ps) == 0 && p[0].u.data)
		mhz = (p[0].u.data + 500) / 1000 + ((mode & 7) == 1 ? 10600 : 9750);
	ioctl(fd, FE_READ_UNCORRECTED_BLOCKS, &ucb0);
	sample(fd, 5, 100, &mean, &min, &sig);
	ioctl(fd, FE_READ_UNCORRECTED_BLOCKS, &ucb1);
	fmt_db(a, sizeof(a), mean);
	fmt_db(b, sizeof(b), min);
	logline("live %u%c %u %s - snr %s min %s sig %u ucb %u", mhz, pol, p[1].u.data / 1000,
		st & FE_HAS_LOCK ? "lock" : "nolock", a, b, sig, ucb1 - ucb0);
	close(fd);
}

static const char *default_tps[] = {
	"11225V30000", "11012H30000", "11996V27500", "12245H27500",
	"12423V27500", "12458V30000", "12458H27500",
};

int main(int argc, char **argv)
{
	struct tp tps[32];
	int ntp = 0, live_s = 60, sweep_s = 600, lock_ms = 3000, c, i;
	time_t next_sweep, next_live;

	while ((c = getopt(argc, argv, "o:p:s:t:1")) != -1) {
		switch (c) {
		case 'o': outdir = optarg; break;
		case 'p': live_s = atoi(optarg); break;
		case 's': sweep_s = atoi(optarg); break;
		case 't': lock_ms = atoi(optarg); break;
		case '1': once = 1; break;
		default:
			fprintf(stderr, "usage: gxmon [-o dir] [-p live_s] [-s sweep_s] [-t lock_ms] [-1] [TP...]\n");
			return 2;
		}
	}
	const char **list = optind < argc ? (const char **)argv + optind : default_tps;
	int nlist = optind < argc ? argc - optind : (int)(sizeof(default_tps) / sizeof(*default_tps));

	for (i = 0; i < nlist; i++) {
		const char *s = list[i];
		char pol;
		unsigned f, sr;

		if (ntp == 32 || sscanf(s, "%u%c%u", &f, &pol, &sr) != 3 || (pol != 'V' && pol != 'H')) {
			fprintf(stderr, "bad TP '%s' (want e.g. 11225V30000)\n", s);
			return 2;
		}
		tps[ntp++] = (struct tp){ f, sr, pol };
	}
	signal(SIGTERM, on_sig);
	signal(SIGINT, on_sig);
	if (once) {
		sweep(tps, ntp, lock_ms);
		return 0;
	}
	/* no RTC: wait for NTP (via the phone) so log dates are real */
	while (time(NULL) < 1767225600 && !quit)	/* 2026-01-01 */
		msleep(5000);
	mkdir(outdir, 0755);
	logline("start gxmon live %d s sweep %d s, %d TPs", live_s, sweep_s, ntp);
	next_sweep = (time(NULL) / sweep_s + 1) * sweep_s;
	next_live = time(NULL);
	while (!quit) {
		time_t now = time(NULL);

		if (now >= next_sweep) {
			if (!fe_busy())
				sweep(tps, ntp, lock_ms);
			next_sweep = (time(NULL) / sweep_s + 1) * sweep_s;
		}
		if (now >= next_live) {
			if (fe_busy())
				live();
			next_live = now + live_s;
		}
		msleep(1000);
	}
	logline("stop");
	return 0;
}
