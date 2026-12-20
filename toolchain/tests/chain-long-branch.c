/* Regression test: the static chain (r1) of a nested function must not be
   live across a jbt/jbf/jbr.  In PIC/PIE code gas expands an out-of-range
   branch through r1 (bsr; lrw r1; addu r1, r15; jmp r1), so a chain still
   in r1 at the branch target is garbage.  The two arms are padded past the
   2 KB branch range.  Expected output: "ok".  */
#include <stdio.h>
#include <stdlib.h>

#define PAD asm volatile (".rept 1100\n\tnop\n\t.endr" ::: "memory")

__attribute__((noipa)) int
call (int (*f) (int, int), int a, int b)
{
  return f (a, b);
}

int
main (void)
{
  volatile int seed = 1000;
  int base = seed;

  int nested (int a, int b)
  {
    int r;
    if (a < b)
      {
        PAD;
        r = b - a;
      }
    else
      {
        PAD;
        r = a - b;
      }
    return r + base;
  }

  int x = call (nested, 3, 10);
  int y = call (nested, 10, 3);
  if (x != 1007 || y != 1007)
    {
      printf ("FAIL: %d %d\n", x, y);
      return 1;
    }
  puts ("ok");
  return 0;
}
