# GCC 16 toolchain for the CK610 (C-SKY ABIV1)

GCC 16.2, binutils 2.47 and uClibc-ng 1.0.60 for `csky-linux-uclibc`, with
C and C++ (up to C++26). Upstream GCC only supports C-SKY ABIV2; the ABIV1
back end here is the one from C-SKY's GCC 6 fork
([c-sky/gcc](https://github.com/c-sky/gcc), `gcc-6-branch-csky`), ported to
GCC 16.

```sh
./build-toolchain.sh all      # fetch, patch and build into ./ck610-toolchain/install
./build-toolchain.sh qemu     # optional: user-mode QEMU (qemu-cskyv1) for testing
```

`TOP`, `PREFIX` and `JOBS` override the work directory, the install prefix
and the parallelism. `csky-ck610.cmake` is a CMake toolchain file for it
(`-DCSKY_TOOLCHAIN=<PREFIX>`).

## Patches

| Patch | What |
|---|---|
| `gcc-16.2.0-0001` | The ABIV1 back end, forward-ported; plus fixes found by the testsuite (a varargs ABI bug inherited from GCC 6, crti/crtn, unwinding through signal frames, option handling) |
| `gcc-16.2.0-0002` | gcse moved a trapping division above a call that may not return (PR38819) |
| `gcc-16.2.0-0003` | The C and C++ front ends folded `register ... asm("r2")` variables away |
| `gcc-16.2.0-0004` | Library calls passed narrow constants unpromoted |
| `gcc-16.2.0-0005` | Weak pthread references are wrong with uClibc-ng ≥ 1.0.18 |
| `gcc-16.2.0-0006` | libstdc++ atomic waits passed a 64-bit `timespec` to the 32-bit futex call |
| `gcc-16.2.0-0007` | CK610 pipeline description (measured on the GX6605S), sibling calls, and back-end bugs they exposed (`divs`/`xtrb`/`__read_tp` clobber r1, frame accesses, alignment padding) |
| `gcc-16.2.0-0008` | Locals grow downward, so `-fstack-protector*` works (libssp) |
| `gcc-16.2.0-0009` | Unsigned comparisons with zero: an internal compiler error (found by csmith) and an always-true `>= 0` compare that tested `!= 0` |
| `binutils-2.47-*` | gas emitted absolute instead of PC-relative `.eh_frame` pointers for V1 |
| `uClibc-ng-1.0.60-*` | `O_LARGEFILE` had `O_NOFOLLOW`'s value (every `open` of a symlink failed); named struct in `setjmp.h`; the library config (NPTL, TLS, shared, wide chars, IPv6) |
| `xuantie-qemu-8.0-*` | QEMU linux-user fixes for CK610: atomic trap 2, TLS on clone, 31-bit address space, signal return |

## Status

- DejaGnu (`--target_board=unix` under QEMU): gcc 159,046 passes / 75
  failures, g++ 253,327 / 36, libstdc++ 17,548 / 6, libatomic 44 / 0. The
  remaining failures are uClibc gaps (libm, fortify,
  `__cxa_thread_atexit_impl`), ABIV2-only `gcc.target/csky` tests, strict
  DWARF 3, QEMU limitations (old signal-frame layout, timing) and dump scans.
  `30_threads/async/async.cc` is timing-dependent and fails now and then, on
  the box too.
- csmith differential testing against the host compiler: 6,000 programs at
  12 option sets each (including the stack protector), no wrong code; the
  one compiler crash it found is fixed by 0009.
- On the box: libstdc++'s thread tests and the signal/unwinding tests (262
  programs) pass except the two that must abort and `thread_local-order2`
  (uClibc).
- Speed, against the same compiler without the pipeline description:
  CoreMark +19%, zlib inflate +12%, crc32 +32%, lz4 +6%/+9%. The CK610's
  instruction pairing depends on code alignment, so single measurements vary
  by a few percent.

## Notes

- Threaded programs need kernel patches 0007 and 0008 (`../patches/`):
  uClibc-ng's atomics use the kernel's `trap 2` compare-and-swap, which could
  sleep with interrupts off and hang the box.
- uClibc-ng's dynamic linker ignores symbol versions, so libstdc++ is built
  with `--disable-symvers`.
- Scheduling before register allocation relies on strict aliasing, as on
  other GCC targets; code that type-puns through pointers needs
  `-fno-strict-aliasing`.
- The kernel is still built with NationalChip's GCC 6.3; building it with
  this compiler has not been tried.
