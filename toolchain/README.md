# GCC 16 toolchain for the CK610 (C-SKY ABIV1)

GCC 16.2 and binutils 2.47 with uClibc-ng 1.0.60 (`csky-linux-uclibc`) or
musl 1.2.6 (`csky-linux-musl`), C and C++ (up to C++26). Upstream GCC only
supports C-SKY ABIV2; the ABIV1 back end here is the one from C-SKY's GCC 6
fork ([c-sky/gcc](https://github.com/c-sky/gcc), `gcc-6-branch-csky`), ported
to GCC 16. Upstream musl has no C-SKY port; `patches/musl-1.2.6-csky-abiv1.patch`
adds one for ABIV1.

```sh
./build-toolchain.sh all              # uClibc-ng: fetch, patch and build into ./ck610-toolchain/install
LIBC=musl ./build-toolchain.sh all    # musl (PIE by default)
./build-toolchain.sh qemu             # optional: user-mode QEMU (qemu-cskyv1) for testing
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
| `gcc-16.2.0-0010` | No more text relocations in PIE code: gas gets `-pic` for PIE too (out-of-range `jbr`/`jbt`/`jbf` became `jmpi` through an absolute literal), default-PIE links pick `Scrt1.o`/`crtbeginS.o` (gnu-user.h's start-file specs), exception-handling data is pc-relative (the personality pointer in `.eh_frame` was an absolute relocation in every C++ object, `libstdc++.so` included); the `csky-*-linux-musl*` target |
| `gcc-16.2.0-0011` | libgcc's C-SKY unwinder takes `__NR_rt_sigreturn` from the C library's `<sys/syscall.h>`, not the kernel headers (a cross sysroot may not have those yet; Alpine's bootstrap) |
| `gcc-16.2.0-0012` | Every inline asm clobbers the condition bit (`TARGET_MD_ASM_ADJUST`, as x86 does with its flags). C is bit 0 of PSR, and asm changes it without saying so; the kernel's `arch_local_irq_restore` (`mtcr %0, psr`, only a `"memory"` clobber) puts back the C of the moment interrupts went off. GCC 15's late-combine merged `subi; cmpnei` into `decne` ahead of it, so ABIV1's `atomic_dec_and_test()` branched on the restored C: `bio_put()` freed bios still in use and a GCC 16 kernel corrupted memory at boot (found by booting kernels mixed from GCC 6 and GCC 16 objects, then `-fno-…` passes, then the changed functions) |
| `gcc-16.2.0-0013` | The static chain (r1) is dead after the function's entry. r1 is the ABI's scratch register, and gas widens an out-of-range PIC `jbt`/`jbf`/`jbr` (PIE included) through it; GCC 15's late-combine treats fixed registers as stable and read the chain from r1 after branches, so a nested function with a branch over 2 KB read its parent's variables through the branch target. An empty volatile asm clobbering r1 after the entry copy (a bare `CLOBBER` does not survive dead code elimination after register allocation). GCC 6 did not have the bug |
| `musl-1.2.6-csky-abiv1` | musl for C-SKY ABIV1: `arch/csky` (system calls through `trap 0`, compare-and-swap through the kernel's `trap 2`, thread pointer through `trap 3`, 64-bit arguments in even register pairs as the kernel expects, the kernel's signal context), `__read_tp` for GCC's TLS code, setjmp/clone/cancellation in ABIV1 assembly (cross-object jumps through PC-relative words: branches reach only 2 KB), the dynamic linker `/lib/ld-musl-cskyv1.so.1` (ignores the PLT addend of `R_CKCORE_JUMP_SLOT` and the `R_CKCORE_PCRELJSR_IMM11BY2` hint) |
| `binutils-2.47-csky-v1-eh-frame-pcrel` | gas emitted absolute instead of PC-relative `.eh_frame` pointers for V1 |
| `binutils-2.47-csky-pie-relative` | ld resolved a PIE's direct references to its own data at link time (an absolute address plus an `R_CKCORE_NONE` where the `R_CKCORE_RELATIVE` belonged) |
| `binutils-2.47-csky-static-pie` | Static PIE (`-static-pie`, and `-static` with Alpine's GCC): ld crashed on undefined weak symbols in the GOT, and reserved too few GOT relocations for hidden weak symbols the linker script defines later (`__init_array_start`), so they overwrote the start of the GOT |
| `uClibc-ng-1.0.60-*` | `O_LARGEFILE` had `O_NOFOLLOW`'s value (every `open` of a symlink failed); named struct in `setjmp.h`; the library config (NPTL, TLS, shared, wide chars, IPv6) |
| `xuantie-qemu-8.0-*` | QEMU linux-user fixes for CK610: atomic trap 2, TLS on clone, 31-bit address space, signal return; `set_thread_area` returning 0, `rt_sigreturn`/`getppid` numbers (they were swapped), the mainline signal-frame layout with the return code in a trampoline page (thread stacks are not executable), 64-bit syscall arguments in register pairs; `uname -m` is `csky` as on the kernel (was `cskyv2`) |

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

- musl: [libc-test](https://repo.or.cz/libc-test.git) on the box (static and
  dynamic, about 480 programs) shows no failure of the port. What fails also
  fails with musl 1.2.6 on x86-64 (this libc-test is newer: `strptime`,
  `wordexp`, regex back-references, `fmaf`, the API test), is musl's own on
  targets whose `long double` is `double` (hexadecimal `strtod` rounding;
  `acoshl` and the like, which are the `double` functions held to
  `long double` limits), or comes from running as root on a small machine
  (`RLIMIT_NPROC`, the pending-signal limit, a timeout).

- What none of that covered: inline asm, and kernel code. A GCC 16 kernel
  corrupted memory at boot (patch 0012). It was found by booting kernels
  linked from GCC 6 and GCC 16 objects (object bisection: `block/bio.o`),
  then `-fno-<pass>` bisection (`-flate-combine-instructions`), then the
  assembly of the functions it changed.
- Kernel self-tests on the box (KUnit plus the boot-time `lib/test_*`
  tests, with lockdep, SLUB debugging, page poisoning and debug objects; a
  device tree without the CMA pool): GCC 16 with 0012 passes all boot-time
  tests (XArray's 91 million checks, atomic64, div64, crc32, bitmap…) and
  182 KUnit cases; 7 fail, 6 for memory (a 1 MB bulk page allocation on a
  51 MB box) and `DEFINE_FLEX_test`, which expects Clang's `counted_by`
  answer (x86 GCC 15 gives the same as ours). The same run found a U-Boot
  bug: page poisoning caught its OHCI controllers writing into memory Linux
  had reused.

## Tests (`tests/`)

| File | What |
|---|---|
| `check-cc-clobbers.py` | Audits the ABIV1 machine description: patterns whose emitted instructions write or read C without declaring it, helper calls and the registers they clobber (r1 for `divs`/`xtrb`, `__read_tp`). `python3 check-cc-clobbers.py <gcc/config/csky> [--helper-src f.S ...] [-v] [--table]`; exit 1 on a finding. Clean on the current port. It cannot see what gas does to r1 (PIC long branches); `r1live.py` and `binr1.py` cover that |
| `asm-clobbers-cc.c` | Regression test for 0012: the kernel's IRQ-off decrement-and-test (compile check: the compare must follow `mtcr`) and a user-space version that runs under QEMU or on the box |
| `chain-long-branch.c` | Regression test for 0013: a nested function whose static chain is used after branches over 2 KB; build it `-O2 -fPIC` (or PIE) and run it, it prints `ok` |
| `r1live.py` | Reads GCC's `.s` output, builds each function's control flow graph and reports r1 live at the target of a `jbt`/`jbf`/`jbr` (whatever the branch distance). `python3 r1live.py file.s ...`; exit 1 on a finding |
| `binr1.py` | Scans linked ABIV1 binaries for gas's PIC long-branch sequence and reports code at its target that reads r1 before writing it. `python3 binr1.py --objdump <csky objdump> file ...`; exit 1 on a finding. Every binary of the Alpine packages built before 0013 (381 files, 343,341 long branches) came out clean |
| `kernel-selftest.config` | Config fragment for the self-test kernel (KUnit, the boot-time `lib/test_*` tests, lockdep, SLUB debugging, page poisoning, debug objects, lockup detectors; no CMA pool or video): merge it into the board config, boot with `init=/bin/cat` and a read-only root |

## Notes

- Threaded programs need kernel patches 0007 and 0008 (`../patches/`):
  uClibc-ng's atomics use the kernel's `trap 2` compare-and-swap, which could
  sleep with interrupts off and hang the box.
- uClibc-ng's dynamic linker ignores symbol versions, so libstdc++ is built
  with `--disable-symvers`.
- ABIV1 has no PLT for non-PIC code: a non-PIE program calling into a shared
  library gets text relocations (the address in each call's literal pool),
  and musl's dynamic linker does not apply those to the main program. The
  musl toolchain therefore builds PIE by default.
- Scheduling before register allocation relies on strict aliasing, as on
  other GCC targets; code that type-puns through pointers needs
  `-fno-strict-aliasing`.
- The kernel is still built with NationalChip's GCC 6.3; building it with
  this compiler has not been tried.
