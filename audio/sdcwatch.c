// SPDX-License-Identifier: GPL-2.0
/*
 * sdcwatch: sample the audio SDC DMA registers (read pointer, posted and
 * current frame) through /dev/mem every ~200 us and print the changes, to
 * see how the read pointer moves against the posted frames.
 *
 *   sdcwatch [ms]
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static long us(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1000000L + t.tv_nsec / 1000;
}

int main(int argc, char **argv)
{
	int ms = argc > 1 ? atoi(argv[1]) : 200, fd = open("/dev/mem", O_RDONLY | O_SYNC);
	volatile uint32_t *sdc;
	static uint32_t log[20000][7];
	char sb[512];
	long t0, t, end;
	int n = 0, i;

	if (fd < 0)
		return 1;
	sdc = mmap(NULL, 4096, PROT_READ, MAP_SHARED, fd, 0x04B00000);
	if (sdc == MAP_FAILED)
		return 1;
	t0 = us();
	end = t0 + ms * 1000L;
	while ((t = us()) < end && n < 20000) {
		uint32_t v[5] = { sdc[2], sdc[3], sdc[5], sdc[6], 0 };
		int sf = open("/proc/asound/card0/pcm0p/sub0/status", O_RDONLY);
		ssize_t k = sf >= 0 ? read(sf, sb, sizeof(sb) - 1) : 0;
		char *h;

		if (sf >= 0)
			close(sf);
		sb[k > 0 ? k : 0] = 0;
		h = strstr(sb, "hw_ptr");
		if (h)
			v[4] = strtoul(strchr(h, ':') + 1, NULL, 10);
		log[n][6] = sdc[2];	/* read pointer again after hw_ptr: bounds the DMA then */
		if (!n || v[0] != log[n - 1][1] || v[1] != log[n - 1][2] || v[2] != log[n - 1][3] ||
		    v[4] != log[n - 1][5]) {
			log[n][0] = t - t0;
			for (i = 0; i < 5; i++)
				log[n][i + 1] = v[i];
			n++;
		}
		while (us() - t < 200)
			;
	}
	printf("size %#x\n", sdc[1]);
	for (i = 0; i < n; i++)
		printf("%7u us rd %05x  new %05x  cur %05x-%05x  hw_ptr %u (%05x)  rd2 %05x\n",
		       log[i][0], log[i][1], log[i][2], log[i][3], log[i][4], log[i][5],
		       log[i][5] % 4096 * 4, log[i][6]);
	return 0;
}
