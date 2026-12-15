# Mainline Linux on the NationalChip GX6605S

Linux 6.12 LTS on a GX6605S satellite set-top box (Redline G50 board, C-SKY
CK610 / ABIv1 CPU, 64 MB RAM), with a working DVB-S/S2 front end and
transport demux, a small BusyBox userspace, and SAT>IP streaming through
upstream minisatip. The box's boot loader is in a separate repo,
[gxloader](https://github.com/lilmayofuksu/gxloader) (branch `hdmi`); it
boots the kernel and dtb from a USB stick (`bootusb mlr.img mlr.dtb`).

## What works

| Area | State |
|---|---|
| Boot | Loader autoboots mainline from the USB stick to a login in ~14 s; 1080p HDMI console (loader-made OSD framebuffer + `simple-framebuffer`) and serial `ttyS0` 115200 |
| CPU caches | Fine once the loader hands over CCR 0x7d / hint 0x1c (the loader's own CCR bit 18 corrupts memory under mainline) |
| USB | EHCI/OHCI: the stick (rootfs on `sda3`), RTL8152 Ethernet, Android USB tethering (rndis) |
| I2C | `i2c-gx6605s` (patch 0006) |
| Watchdog / reboot | `gx6605s_wdt`: `/dev/watchdog` and the restart handler |
| DVB front end | `gx6605s-dvb`: internal demod + Airoha AV2018 tuner (`av201x`, from TBS, PLL fix), 13/18 V + 22 kHz LNB control, DiSEqC send, DVB-S/S2 1.8–30 MS/s, real `get_frontend` parameters, sysfs blind scan |
| Demux | SoC TS demux as `dvb_demux` + `dvr0`: 32 hardware PID slots, whole-TS mode (66 Mbit/s muxes, 0 CC errors), IRQ + NAPI-style polling, more than 32 PIDs by falling back to whole-TS |
| SAT>IP | Upstream minisatip (C++23) backported to the C-SKY GCC 6.3: HTTP and RTSP, one 4K HEVC channel (26 Mbit/s) at ~54% CPU |
| Toolchain | GCC 16.2 for ABIV1 (`toolchain/`): C/C++ up to C++26, CK610 instruction scheduling, tail calls, `-fstack-protector`; upstream minisatip builds with it unmodified |
| Not done | Video/audio decoders, OSD/2D engine, real HDMI modes + audio, DiSEqC receive (not wired on this board) |

## Layout

The top level mirrors `~/mainline/src` on the build machine, which the build
scripts expect.

| Path | Contents |
|---|---|
| `prepare_kernel.sh` | Patched kernel tree from the 6.12.122 tarball: `patches/` in order, the watchdog driver, then `dvb/apply_dvb.sh` |
| `patches/` | 0001 csky ABIv1 alignment sysctl fix, 0005 csky `renameat` for old C-SKY libcs, 0006 I2C driver, 0007–0008 csky ABIv1 `trap 2` (compare-and-swap) and alignment-fault fixes: SIGSEGV instead of an oops on a bad pointer, and faults handled with interrupts on (they could sleep with interrupts off and hang the box; uClibc-ng 1.0.60's atomics hit this all the time); 0002–0004 are debug aids (earlycon, early memtest, cache-config report), applied in the running kernel, skipped with `NODEBUG=1` |
| `toolchain/` | GCC 16.2 / binutils 2.47 / uClibc-ng 1.0.60 for ABIV1: `build-toolchain.sh` and its patches (see `toolchain/README.md`) |
| `wdt/`, `dvb/` | Watchdog driver; DVB front end + demux driver, AV2018 tuner, and the box tools `gxfe` (tune/status/blind scan/DiSEqC), `gxts` (dvr0 capture + PID/CC stats), `gxmon` (signal logger), `spin` (leftover-CPU meter) |
| `gx6605s.dts` | Device tree (compile with `dtc`; the build scripts do not) |
| `config/` | Kernel `.config` of the running kernel; BusyBox `.config` |
| `build_variant.sh` | Kernel build used since the DVB work: `build_variant.sh <name> <initramfs yes/no> <trim yes/no>` → `~/serve/<name>.img` (uImage) |
| `build.sh`, `init`, `initramfs.list` | The first bring-up build (defconfig + `scripts/config`, initramfs console) |
| `build_rootfs.sh`, `S05watchdog`, `S10network`, `netwatch` | Userspace: static uClibc-ng BusyBox + dropbear + e2fsprogs, BusyBox init, DHCP on every interface as it appears, NTP, watchdog daemon |
| `S60gxmon` | Optional init script that runs the `gxmon` signal logger at boot. Not installed by `build_rootfs.sh`: its sweeps switch LNB power on every 10 minutes, so only install it while the box sits on a dish |
| `gxi2cscan.c`, `dmx/gxdmx.c` | Register-level tools (I2C scan; demux registers via `/dev/mem`) |
| `minisatip/patches/` | GCC 6.3 backport of minisatip (see below) |
| `host/` | PC-side scripts (see below) |

## Building

Toolchain: NationalChip's C-SKY GCC 6.3 for ABIv1 with uClibc-ng 1.0.29
("C-SKY Tools V3.10.7", installed as `~/gxtools_ck610`); upstream GCC ≥ 9
and LLVM only target ABIv2, and 6.12 is the newest LTS that still builds with
GCC < 8. The kernel and the userspace below are still built with it.
`toolchain/` has a GCC 16 port for ABIv1 (C++26, CK610 scheduling); programs
built with it need kernel patches 0007 and 0008 if they use threads.

```sh
cd ~/mainline && git clone <this repo> src
./src/prepare_kernel.sh            # ~/mainline/linux-6.12.122.tar.xz -> ~/mainline/linux-6.12.122
./src/build_variant.sh mls no no   # -> ~/serve/mls.img
dtc -I dts -O dtb -o ~/serve/mlr.dtb src/gx6605s.dts
./src/build_rootfs.sh              # -> ~/serve/rootfs.tar.gz (unpack onto the stick's ext4 partition)
```

The kernel and dtb go onto the stick's FAT partition as `mlr.img` and
`mlr.dtb`. `build_rootfs.sh` needs BusyBox 1.36.1 (`config/busybox-1.36.1.config`)
and, built once:

- dropbear 2026.95: `./configure --host=csky-linux-uclibc CC=csky-linux-uclibc-gcc --disable-zlib --disable-lastlog --disable-utmp --disable-wtmp --disable-pututline --disable-pututxline --disable-harden ac_cv_func_openpty=no`, then a static multi-binary build (`dropbearmulti`). `openpty` must stay off, so it uses `/dev/ptmx`.
- e2fsprogs 1.47.1: `./configure --host=csky-linux-uclibc --disable-nls --disable-elf-shlibs --disable-fuse2fs --disable-uuidd --disable-defrag --disable-imager --disable-tdb --without-libarchive LDFLAGS=-static`

Box tools: `csky-linux-gcc -static -O2 -Wall -o gxfe dvb/gxfe.c` (same for
the others), copied to `/usr/bin`.

## minisatip

`minisatip/patches/` applies to upstream
[minisatip](https://github.com/catalinii/minisatip) c810d6f (2026-12-12).
It does not rewrite the code to C++17. 0001 adds a compatibility layer:
shim headers for `string_view`, `optional`, `span`, `charconv`, `ranges` and
`concepts`, a force-included `compat.h`, a CMake toolchain file and
`contrib/gcc6/backport.sh`. 0002 is the output of `backport.sh` (mechanical
rewrites such as `__VA_OPT__` and `inline constexpr`). 0003 has the few hand
fixes. To move to a newer upstream: rebase 0001 and 0003, run `backport.sh`
again instead of rebasing 0002, then fix what no longer compiles.

```sh
cmake -B build-csky -DCMAKE_TOOLCHAIN_FILE=contrib/gcc6/csky-abiv1.cmake -DSTATIC=ON
cmake --build build-csky -j4
```

Run it on the box with `minisatip -f`. HTTP streaming:
`http://<box>:8080/?msys=dvbs2&freq=11794&pol=v&sr=30000&pids=0,33,1601,1701`.
VLC needs the PMT PID in the list. It also needs PIDs 17, 18 and 20 to show
its programme guide.

## Host scripts (`host/`, Python 3.10)

| Script | Purpose |
|---|---|
| `m3u42e.py` | Free-to-air playlist for Türksat 42E. Reads PAT/SDT/PMT of every transponder in `data/blindscan-*.txt` through minisatip; names, numbers and categories come from TKGS (`data/tkgs_channels.csv`). Keeps its tables in `42E-tables.json`; `--only 12458H` tops up, `--only none` rebuilds without scanning |
| `epg42e.py` | XMLTV from the DVB EIT (channel ids = playlist `tvg-id`) |
| `tkgs.py` | Decoder for Türksat's TKGS channel-list tables (PID 0x1FF5, table 0xA7) |
| `gxmon_report.py` | Pulls the box's `gxmon` logs (`--ssh "<command that runs a shell command on the box>"`, or `--file`) and prints lock rate and SNR per transponder plus an hourly grid |

`m3u42e.py` and `epg42e.py` talk to minisatip at `--host` (default
`127.0.0.1:18080`, e.g. an SSH port forward to the box's port 8080). Their
outputs (`42E-tables.json`, `42E-FTA.m3u8`, `42E-epg.xml`, `epg-cache.json`)
are written next to them and not tracked.
