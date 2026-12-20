/*
 * Regression test for gcc-16.2.0-0012 (every inline asm clobbers C).
 *
 * The ABIV1 kernel's atomic_dec_and_test(): IRQs off, decrement, restore
 * PSR (which puts back the C bit of that moment), then test the result.
 * Without 0012, GCC 15+'s late-combine turned "subi; ...; cmpnei" into
 * "decne" before the PSR restore, so the branch read the restored C.
 *
 * Compile check (the kernel's version needs mtcr psr, privileged):
 *   csky-*-gcc -O2 -S asm-clobbers-cc.c  ->  in dec_and_test the compare
 *   (cmpnei/decne/...) must come after "mtcr".
 * Run check (user space, under qemu-cskyv1 or on the box): the same shape
 * with an asm that sets C=1 behind GCC's back ("cmphs r,r"), so a test
 * hoisted above it reads 1 instead of the real result.
 */
static inline unsigned long irq_save(void)
{
	unsigned long flags;
	__asm__ volatile("mfcr %0, psr\n\tpsrclr ie" : "=r"(flags) : : "memory");
	return flags;
}

static inline void irq_restore(unsigned long flags)
{
	__asm__ volatile("mtcr %0, psr" : : "r"(flags) : "memory");
}

int dec_and_test(int *v)	/* kernel shape: compile check only */
{
	unsigned long flags = irq_save();
	int r = --*v;
	irq_restore(flags);
	return r == 0;
}

#ifdef RUN
#include <stdio.h>
__attribute__((noinline)) int dec_and_test_user(volatile int *v)
{
	int r = *v - 1;
	*v = r;
	__asm__ volatile("cmphs %0, %0" : : "r"(r) : "memory");	/* C := 1, undeclared */
	return r == 0;
}

int main(void)
{
	volatile int v = 2;
	int bad = 0;
	if (dec_and_test_user(&v)) { puts("FAIL: 2-1 tested as zero"); bad = 1; }
	if (!dec_and_test_user(&v)) { puts("FAIL: 1-1 tested as non-zero"); bad = 1; }
	if (!bad) puts("ok");
	return bad;
}
#endif
