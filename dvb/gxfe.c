/*
 * gxfe: minimal DVB-S/S2 frontend test tool (Linux DVB API v5).
 *   gxfe info
 *   gxfe status
 *   gxfe tune <freq_kHz> <srate_sps> [13|18|off] [tone] [secs] [d=e0,10,38,f0] [burst=a|b]
 *        freq is the tuner (IF/L-band) frequency, 950000..2150000 kHz
 *   gxfe volt 13|18|off      gxfe tone on|off
 *   gxfe diseqc [13|18] [tone] <hex>...   gxfe burst a|b
 *   gxfe scan [13|18] [tone] [from=kHz] [to=kHz] [win=kS/s] [step=kHz] [lo=kHz]
 *             [all] [v] [nolock] [skip]      blind scan one band/polarity
 * The frontend stays open (and the settings in force) only while gxfe runs;
 * "tune ... secs" keeps it open for that long while printing status.
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#include <linux/dvb/frontend.h>

#define FE "/dev/dvb/adapter0/frontend0"

static void status(int fd)
{
	fe_status_t st = 0;
	uint16_t str = 0, snr = 0;
	uint32_t ucb = 0;

	ioctl(fd, FE_READ_STATUS, &st);
	ioctl(fd, FE_READ_SIGNAL_STRENGTH, &str);
	ioctl(fd, FE_READ_SNR, &snr);
	ioctl(fd, FE_READ_UNCORRECTED_BLOCKS, &ucb);
	printf("status %02x%s%s%s%s%s | signal %5u | snr %u.%u dB | ucb %u\n", st,
	       st & FE_HAS_SIGNAL ? " SIGNAL" : "", st & FE_HAS_CARRIER ? " CARRIER" : "",
	       st & FE_HAS_VITERBI ? " VITERBI" : "", st & FE_HAS_SYNC ? " SYNC" : "",
	       st & FE_HAS_LOCK ? " LOCK" : "", str, snr / 10, snr % 10, ucb);
}

static double now_ms(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

static unsigned print_lo;	/* kHz; nonzero: print RF instead of IF */

/* what the driver says it locked (get_frontend) */
static void locked_params(int fd)
{
	static const char *mod[] = { "QPSK", "16QAM", "32QAM", "64QAM", "128QAM", "256QAM",
		"AUTO", "8VSB", "16VSB", "8PSK", "16APSK", "32APSK", "DQPSK", "4QAM-NR",
		"64APSK", "128APSK", "256APSK" };
	static const char *fec[] = { "none", "1/2", "2/3", "3/4", "4/5", "5/6", "6/7", "7/8",
		"8/9", "auto", "3/5", "9/10", "2/5", "1/3", "1/4", "5/9", "7/9", "8/15", "11/15",
		"13/18", "9/20", "11/20", "23/36", "25/36", "13/45", "26/45", "28/45", "32/45",
		"77/90", "11/45", "4/15", "14/45", "7/15" };
	static const char *ro[] = { "0.35", "0.20", "0.25", "auto", "0.15", "0.10", "0.05" };
	struct dtv_property p[8] = {
		{ .cmd = DTV_DELIVERY_SYSTEM }, { .cmd = DTV_FREQUENCY }, { .cmd = DTV_SYMBOL_RATE },
		{ .cmd = DTV_MODULATION }, { .cmd = DTV_INNER_FEC }, { .cmd = DTV_PILOT },
		{ .cmd = DTV_ROLLOFF }, { .cmd = DTV_STREAM_ID },
	};
	struct dtv_properties ps = { .num = 8, .props = p };
	unsigned m, f, r;

	if (ioctl(fd, FE_GET_PROPERTY, &ps) < 0) {
		perror("FE_GET_PROPERTY");
		return;
	}
	m = p[3].u.data; f = p[4].u.data; r = p[6].u.data;
	if (print_lo)
		printf("locked: %s %.3f MHz", p[0].u.data == SYS_DVBS2 ? "DVB-S2" :
		       p[0].u.data == SYS_DVBS ? "DVB-S" : "?", (print_lo + p[1].u.data) / 1000.0);
	else
		printf("locked: %s %u kHz", p[0].u.data == SYS_DVBS2 ? "DVB-S2" :
		       p[0].u.data == SYS_DVBS ? "DVB-S" : "?", p[1].u.data);
	printf(" %u kS/s %s %s pilots %s rolloff %s", p[2].u.data / 1000,
	       m < sizeof(mod) / sizeof(*mod) ? mod[m] : "?", f < sizeof(fec) / sizeof(*fec) ? fec[f] : "?",
	       p[5].u.data == PILOT_ON ? "on" : p[5].u.data == PILOT_OFF ? "off" : "auto",
	       r < sizeof(ro) / sizeof(*ro) ? ro[r] : "?");
	if (p[7].u.data != NO_STREAM_ID_FILTER)
		printf(" isi %u", p[7].u.data & 0xff);
	printf("\n");
}

/* tune and wait up to ms for lock; returns ms to lock or -1 */
static int tune_wait(int fd, unsigned f, unsigned sr, int volt, int tone, int ms)
{
	struct dtv_property p[8];
	struct dtv_properties ps = { .props = p };
	int n = 0;
	double t0;

	p[n].cmd = DTV_CLEAR; p[n++].u.data = 0;
	p[n].cmd = DTV_DELIVERY_SYSTEM; p[n++].u.data = SYS_DVBS2;
	p[n].cmd = DTV_FREQUENCY; p[n++].u.data = f;
	p[n].cmd = DTV_SYMBOL_RATE; p[n++].u.data = sr;
	p[n].cmd = DTV_INVERSION; p[n++].u.data = INVERSION_AUTO;
	p[n].cmd = DTV_VOLTAGE; p[n++].u.data = volt;
	p[n].cmd = DTV_TONE; p[n++].u.data = tone ? SEC_TONE_ON : SEC_TONE_OFF;
	p[n].cmd = DTV_TUNE; p[n++].u.data = 0;
	ps.num = n;
	t0 = now_ms();
	if (ioctl(fd, FE_SET_PROPERTY, &ps) < 0) {
		perror("FE_SET_PROPERTY");
		return -1;
	}
	while (now_ms() - t0 < ms) {
		fe_status_t st = 0;

		ioctl(fd, FE_READ_STATUS, &st);
		if (st & FE_HAS_LOCK)
			return (int)(now_ms() - t0);
		usleep(10000);
	}
	return -1;
}

/*
 * Blind scan through the driver's sysfs window search: write "<centre kHz>
 * <window kS/s>", read back the carriers found ("<kHz> <kS/s> <power
 * class> <raw>" lines after a header line).
 */
#define BS_SYSFS "/sys/bus/platform/devices/4e00000.dvb/blindscan"

struct cand {
	unsigned f, sr, pc, n;
};

static int bs_window(unsigned fc, unsigned win, struct cand *out, int max, int verbose)
{
	char buf[4096], *s;
	int fd, n, k = 0;
	unsigned f, sr, pc, raw, hf, hw;
	int hn;

	fd = open(BS_SYSFS, O_WRONLY);
	if (fd < 0) {
		perror(BS_SYSFS);
		return -1;
	}
	n = snprintf(buf, sizeof(buf), "%u %u\n", fc, win);
	if (write(fd, buf, n) != n) {
		perror("blindscan write");
		close(fd);
		return -1;
	}
	close(fd);
	fd = open(BS_SYSFS, O_RDONLY);
	n = fd < 0 ? -1 : read(fd, buf, sizeof(buf) - 1);
	if (fd >= 0)
		close(fd);
	if (n <= 0)
		return -1;
	buf[n] = 0;
	if (sscanf(buf, "%u %u %d", &hf, &hw, &hn) != 3)
		return -1;
	if (verbose)
		printf("  window %u kHz +-%u: %d found\n", hf, hw, hn);
	s = strchr(buf, '\n');
	while (s && *++s && k < max) {
		if (sscanf(s, "%u %u %u %x", &f, &sr, &pc, &raw) != 4)
			break;
		if (verbose)
			printf("    %u kHz %u kS/s power %u\n", f, sr, pc);
		out[k].f = f;
		out[k].sr = sr;
		out[k].pc = pc;
		out[k].n = 1;
		k++;
		s = strchr(s, '\n');
	}
	return k;
}

static int cand_cmp(const void *a, const void *b)
{
	const struct cand *x = a, *y = b;

	return x->f < y->f ? -1 : x->f > y->f;
}

static int voltage(const char *s)
{
	if (!strcmp(s, "13"))
		return SEC_VOLTAGE_13;
	if (!strcmp(s, "18"))
		return SEC_VOLTAGE_18;
	return SEC_VOLTAGE_OFF;
}

int main(int argc, char **argv)
{
	int fd;

	if (argc < 2) {
		fprintf(stderr, "usage: gxfe info|status|tune|volt|tone ...\n");
		return 1;
	}
	fd = open(FE, O_RDWR);
	if (fd < 0) {
		perror(FE);
		return 1;
	}

	if (!strcmp(argv[1], "info")) {
		struct dvb_frontend_info fi;

		if (ioctl(fd, FE_GET_INFO, &fi) < 0) {
			perror("FE_GET_INFO");
			return 1;
		}
		printf("%s\nfreq %u..%u (step %u), srate %u..%u, caps %08x\n", fi.name,
		       fi.frequency_min, fi.frequency_max, fi.frequency_stepsize,
		       fi.symbol_rate_min, fi.symbol_rate_max, fi.caps);
	} else if (!strcmp(argv[1], "status")) {
		fe_status_t st = 0;

		status(fd);
		if (ioctl(fd, FE_READ_STATUS, &st) == 0 && (st & FE_HAS_LOCK))
			locked_params(fd);
	} else if (!strcmp(argv[1], "volt") && argc > 2) {
		if (ioctl(fd, FE_SET_VOLTAGE, voltage(argv[2])) < 0)
			perror("FE_SET_VOLTAGE");
		sleep(argc > 3 ? atoi(argv[3]) : 0);
	} else if (!strcmp(argv[1], "tone") && argc > 2) {
		if (ioctl(fd, FE_SET_TONE, strcmp(argv[2], "on") ? SEC_TONE_OFF : SEC_TONE_ON) < 0)
			perror("FE_SET_TONE");
		sleep(argc > 3 ? atoi(argv[3]) : 0);
	} else if (!strcmp(argv[1], "tune") && argc > 3) {
		struct dtv_property p[8];
		struct dtv_properties ps = { .props = p };
		int n = 0, secs = 5, i, burst = -1;
		double t0;
		int tone = 0, volt = SEC_VOLTAGE_13;
		struct dvb_diseqc_master_cmd m = { .msg_len = 0 };

		for (i = 4; i < argc; i++) {
			if (!strcmp(argv[i], "tone"))
				tone = 1;
			else if (!strcmp(argv[i], "13") || !strcmp(argv[i], "18") || !strcmp(argv[i], "off"))
				volt = voltage(argv[i]);
			else if (!strncmp(argv[i], "d=", 2)) {	/* d=e0,10,38,f4 */
				char *s = argv[i] + 2;

				while (*s && m.msg_len < 6) {
					m.msg[m.msg_len++] = strtoul(s, &s, 16);
					if (*s == ',')
						s++;
				}
			} else if (!strncmp(argv[i], "burst=", 6))
				burst = argv[i][6] == 'b' ? SEC_MINI_B : SEC_MINI_A;
			else
				secs = atoi(argv[i]);
		}
		/* DiSEqC in the same open session: the LNB supply (and with it any
		 * switch) is switched off when the frontend is closed */
		if (m.msg_len || burst >= 0) {
			ioctl(fd, FE_SET_TONE, SEC_TONE_OFF);
			ioctl(fd, FE_SET_VOLTAGE, volt);
			usleep(100000);			/* let a switch power up */
			if (m.msg_len && ioctl(fd, FE_DISEQC_SEND_MASTER_CMD, &m) < 0)
				perror("FE_DISEQC_SEND_MASTER_CMD");
			usleep(15000);
			if (burst >= 0 && ioctl(fd, FE_DISEQC_SEND_BURST, burst) < 0)
				perror("FE_DISEQC_SEND_BURST");
			usleep(15000);
		}
		p[n].cmd = DTV_CLEAR; p[n++].u.data = 0;
		p[n].cmd = DTV_DELIVERY_SYSTEM; p[n++].u.data = SYS_DVBS2;
		p[n].cmd = DTV_FREQUENCY; p[n++].u.data = strtoul(argv[2], NULL, 0);
		p[n].cmd = DTV_SYMBOL_RATE; p[n++].u.data = strtoul(argv[3], NULL, 0);
		p[n].cmd = DTV_INVERSION; p[n++].u.data = INVERSION_AUTO;
		p[n].cmd = DTV_VOLTAGE; p[n++].u.data = volt;
		p[n].cmd = DTV_TONE; p[n++].u.data = tone ? SEC_TONE_ON : SEC_TONE_OFF;
		p[n].cmd = DTV_TUNE; p[n++].u.data = 0;
		ps.num = n;
		t0 = now_ms();
		if (ioctl(fd, FE_SET_PROPERTY, &ps) < 0) {
			perror("FE_SET_PROPERTY");
			return 1;
		}
		/* time to lock: poll every 10 ms for up to 5 s (or secs) */
		for (;;) {
			fe_status_t st = 0;
			double el = now_ms() - t0;

			ioctl(fd, FE_READ_STATUS, &st);
			if (st & FE_HAS_LOCK) {
				printf("lock after %.0f ms\n", el);
				locked_params(fd);
				break;
			}
			if (el > (secs < 5 ? secs : 5) * 1000.0) {
				printf("no lock after %.0f ms\n", el);
				break;
			}
			usleep(10000);
		}
		while (now_ms() - t0 < secs * 1000.0) {
			usleep(500000);
			status(fd);
		}
	} else if (!strcmp(argv[1], "scan")) {
		/*
		 * gxfe scan [13|18] [tone] [from=kHz] [to=kHz] [win=kS/s] [step=kHz]
		 *           [lo=kHz] [all] [v] [nolock]
		 * Steps the driver's blind-scan window across the IF band, merges the
		 * carriers seen from several windows, then tunes each to confirm.
		 */
		static struct cand c[1024];
		unsigned from = 950000, to = 2150000, win = 30000, step = 4000, lo = 0, fc, next, nwin;
		int volt = SEC_VOLTAGE_13, tone = 0, all = 0, verbose = 0, nolock = 0, skip = 0;
		int nc = 0, i, j, k, locked = 0;
		double t0 = now_ms(), t1;

		for (i = 2; i < argc; i++) {
			if (!strcmp(argv[i], "13") || !strcmp(argv[i], "18"))
				volt = voltage(argv[i]);
			else if (!strcmp(argv[i], "tone"))
				tone = 1;
			else if (!strncmp(argv[i], "from=", 5))
				from = strtoul(argv[i] + 5, NULL, 0);
			else if (!strncmp(argv[i], "to=", 3))
				to = strtoul(argv[i] + 3, NULL, 0);
			else if (!strncmp(argv[i], "win=", 4))
				win = strtoul(argv[i] + 4, NULL, 0);
			else if (!strncmp(argv[i], "step=", 5))
				step = strtoul(argv[i] + 5, NULL, 0);
			else if (!strncmp(argv[i], "lo=", 3))
				lo = strtoul(argv[i] + 3, NULL, 0);
			else if (!strcmp(argv[i], "all"))
				all = 1;
			else if (!strcmp(argv[i], "v"))
				verbose = 1;
			else if (!strcmp(argv[i], "nolock"))
				nolock = 1;
			else if (!strcmp(argv[i], "skip"))
				skip = 1;
		}
		if (!lo)
			lo = tone ? 10600000 : 9750000;	/* universal LNB */
		ioctl(fd, FE_SET_TONE, tone ? SEC_TONE_ON : SEC_TONE_OFF);
		ioctl(fd, FE_SET_VOLTAGE, volt);
		usleep(200000);

		for (fc = from, nwin = 0; fc <= to; fc = next, nwin++) {
			struct cand w[32];
			int n = bs_window(fc, win, w, 32, verbose);

			if (n < 0)
				return 1;
			/*
			 * The search reports the carrier nearest the window centre, so
			 * the step must stay below half the closest carrier spacing.
			 * "skip": once a carrier is found at or above the centre, jump
			 * to its upper edge (~0.6 x SR above its centre). Only ~15%
			 * faster on 42E, and windows centred on a strong carrier's edge
			 * report phantom carriers, so it is off by default.
			 */
			next = fc + step;
			for (i = 0; skip && i < n; i++)
				if (w[i].f >= fc && w[i].sr >= 1000 && w[i].f + w[i].sr * 6 / 10 > next)
					next = w[i].f + w[i].sr * 6 / 10;
			for (i = 0; i < n && nc < 1024; i++) {
				/* vendor app's power threshold */
				if (!all && w[i].pc < (w[i].sr > 5000 ? 2 : 3))
					continue;
				if (w[i].sr < 1000 || w[i].sr > 45000 || w[i].f < 950000 || w[i].f > 2150000)
					continue;
				c[nc++] = w[i];
			}
		}
		t1 = now_ms();
		/* merge sightings of one carrier from overlapping windows */
		qsort(c, nc, sizeof(*c), cand_cmp);
		for (i = 0, k = 0; i < nc; i++) {
			if (k) {
				struct cand *p = &c[k - 1];
				unsigned avg = p->sr / p->n, msr = avg < c[i].sr ? avg : c[i].sr;
				unsigned df = c[i].f - p->f / p->n;
				int dsr = (int)c[i].sr - (int)avg;

				if (df <= (msr / 4 > 500 ? msr / 4 : 500) && abs(dsr) <= (int)(msr / 32 + 50)) {
					p->f += c[i].f;
					p->sr += c[i].sr;
					if (c[i].pc > p->pc)
						p->pc = c[i].pc;
					p->n++;
					continue;
				}
			}
			c[k] = c[i];
			k++;
		}
		for (i = 0; i < k; i++) {
			c[i].f /= c[i].n;
			c[i].sr /= c[i].n;
		}
		printf("%d carriers from %u windows (%u..%u kHz, win %u, step %u) in %.1f s\n", k,
		       nwin, from, to, win, step, (t1 - t0) / 1000);
		print_lo = lo;
		for (j = 0; j < k; j++) {
			int ms;

			printf("%9.3f MHz (IF %7u) %5u kS/s pwr %u x%u", (lo + c[j].f) / 1000.0, c[j].f,
			       c[j].sr, c[j].pc, c[j].n);
			if (nolock) {
				printf("\n");
				continue;
			}
			ms = tune_wait(fd, c[j].f, c[j].sr * 1000, volt, tone, 1500);
			if (ms < 0) {
				printf("  -> no lock\n");
				continue;
			}
			{
				uint16_t snr = 0;

				/* the SNR estimate needs time to settle, longer at low SR */
				usleep(500000);
				ioctl(fd, FE_READ_SNR, &snr);
				if (!snr || snr > 250) {
					usleep(500000);
					ioctl(fd, FE_READ_SNR, &snr);
				}
				printf("  -> %d ms snr %u.%u  ", ms, snr / 10, snr % 10);
			}
			locked_params(fd);
			locked++;
		}
		printf("%d of %d locked, total %.1f s\n", locked, k, (now_ms() - t0) / 1000);
	} else if (!strcmp(argv[1], "diseqc") && argc > 2) {
		/* gxfe diseqc [13|18] [tone] <hex byte>...  (DVB API order: tone off,
		 * voltage, 15 ms, message, 15 ms, tone) - prints how long the send took */
		struct dvb_diseqc_master_cmd m = { .msg_len = 0 };
		int volt = SEC_VOLTAGE_13, tone = 0, i, r;
		struct timespec a, b;

		for (i = 2; i < argc; i++) {
			if (!strcmp(argv[i], "13") || !strcmp(argv[i], "18"))
				volt = voltage(argv[i]);
			else if (!strcmp(argv[i], "tone"))
				tone = 1;
			else if (m.msg_len < 6)
				m.msg[m.msg_len++] = strtoul(argv[i], NULL, 16);
		}
		ioctl(fd, FE_SET_TONE, SEC_TONE_OFF);
		ioctl(fd, FE_SET_VOLTAGE, volt);
		usleep(15000);
		clock_gettime(CLOCK_MONOTONIC, &a);
		r = ioctl(fd, FE_DISEQC_SEND_MASTER_CMD, &m);
		clock_gettime(CLOCK_MONOTONIC, &b);
		printf("diseqc");
		for (i = 0; i < m.msg_len; i++)
			printf(" %02x", m.msg[i]);
		printf(": %s, %ld ms\n", r < 0 ? "FAILED" : "ok",
		       (b.tv_sec - a.tv_sec) * 1000 + (b.tv_nsec - a.tv_nsec) / 1000000);
		usleep(15000);
		ioctl(fd, FE_SET_TONE, tone ? SEC_TONE_ON : SEC_TONE_OFF);
	} else if (!strcmp(argv[1], "burst") && argc > 2) {
		struct timespec a, b;
		int r;

		clock_gettime(CLOCK_MONOTONIC, &a);
		r = ioctl(fd, FE_DISEQC_SEND_BURST, argv[2][0] == 'b' ? SEC_MINI_B : SEC_MINI_A);
		clock_gettime(CLOCK_MONOTONIC, &b);
		printf("burst %c: %s, %ld ms\n", argv[2][0] == 'b' ? 'B' : 'A', r < 0 ? "FAILED" : "ok",
		       (b.tv_sec - a.tv_sec) * 1000 + (b.tv_nsec - a.tv_nsec) / 1000000);
	} else {
		fprintf(stderr, "bad command\n");
		return 1;
	}
	close(fd);
	return 0;
}
