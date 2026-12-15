/* spin <secs>: count loop iterations for <secs> seconds; run at nice 19 next to
 * a load, the rate relative to an idle run = CPU fraction left over (not
 * fooled by tick-sampled accounting) */
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec / 1e9; }
int main(int argc, char **argv)
{
	double secs = argc > 1 ? atof(argv[1]) : 10, t0 = now(), t;
	volatile unsigned long n = 0;
	unsigned long k;
	do {
		for (k = 0; k < 100000; k++)
			n++;
		t = now();
	} while (t - t0 < secs);
	printf("%.0f\n", n / (t - t0));
	return 0;
}
