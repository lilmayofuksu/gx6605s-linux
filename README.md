# Mainline Linux on the NationalChip GX6605S

Linux 6.12 LTS on a GX6605S satellite set-top box (Redline G50 board, C-SKY
CK610 / ABIv1 CPU, 64 MB RAM), with a working DVB-S/S2 front end and
transport demux, a small BusyBox userspace, and SAT>IP streaming through
upstream minisatip. The box boots U-Boot from its SPI flash (own SPL and
U-Boot port: [u-boot-gx6605s](https://github.com/lilmayofuksu/u-boot-gx6605s),
branch `gx6605s`), which boots from the USB stick: one ext4 partition holds
the root file system with `/boot/boot.scr`, `/boot/uImage` and
`/boot/gx6605s.dtb` (see below). The loader it replaced, a recreation of the
vendor's gxloader, is in [gxloader](https://github.com/lilmayofuksu/gxloader)
(branch `hdmi`).

## What works

| Area | State |
|---|---|
| Boot | U-Boot autoboots mainline from the USB stick (3 s countdown) and stops its USB controllers before starting the kernel (its OHCI controllers otherwise kept writing their frame counter into memory Linux had reused); 1080p HDMI console (U-Boot's OSD framebuffer via `simple-framebuffer`, then the DRM driver's fbdev) and serial `ttyS0` 115200. The drivers built as modules (decoders, IR, front panel) load at boot (`modules-load.d` on Alpine; `S03modules`, `S99panel` on the BusyBox system) |
| CPU caches | Fine with CCR 0x7d / hint 0x1c, as U-Boot hands over (the old loader's own CCR bit 18 corrupted memory under mainline) |
| USB | EHCI/OHCI: the stick (the whole of it one ext4 root, `sda1`), RTL8152 Ethernet, Android USB tethering (rndis) |
| I2C | `i2c-gx6605s` (patch 0006) |
| Watchdog / reboot | `gx6605s_wdt`: `/dev/watchdog` and the restart handler |
| Boot flash | `spi-gx6605s`: the SPI controller (polled, 1–4 bytes per transfer) under the kernel's SPI NOR layer, which finds the Zbit ZB25VQ32 from its SFDP table; MTD partitions `u-boot`, `u-boot-env`, `u-boot-env-redund`, `free`. Whole flash read in ~3 s; `gx-update-uboot` (checks the image, then `flashcp -p`) updates U-Boot from Linux |
| Crypto engine | `gx6605s-mtc`: `ecb`/`cbc` `des` and `des3_ede` on the SoC's M2M engine (crypto API, AF_ALG); passes the kernel self-tests, 4–10× the generic code. The 6605 has no working AES (fused off on this part) and no hardware RNG |
| Front panel | `fd650` (auxdisplay): the FD650B-S 4-digit display as a line display, its colon and red/green LEDs as LED class devices; `S99panel` shows red while booting, green once the box is up |
| IR receiver | `gx6605s-ir` (rc-core, raw): the SoC's IR block feeds the kernel's protocol decoders (NEC verified), interrupt-driven (FIFO threshold + frame timeout), polling as a fallback |
| DVB front end | `gx6605s-dvb`: internal demod + Airoha AV2018 tuner (`av201x`, from TBS, PLL fix), 13/18 V + 22 kHz LNB control, DiSEqC send, DVB-S/S2 1.8–30 MS/s, real `get_frontend` parameters, sysfs blind scan |
| Demux | SoC TS demux as `dvb_demux` + `dvr0`: 32 hardware PID slots, whole-TS mode (66 Mbit/s muxes, 0 CC errors), IRQ + NAPI-style polling, more than 32 PIDs by falling back to whole-TS |
| SAT>IP | Upstream minisatip (C++23) backported to the C-SKY GCC 6.3: HTTP and RTSP, one 4K HEVC channel (26 Mbit/s) at ~54% CPU |
| Toolchain | GCC 16.2 for ABIV1 (`toolchain/`): C/C++ up to C++26, CK610 instruction scheduling, tail calls, `-fstack-protector`; upstream minisatip builds with it unmodified. With uClibc-ng (the BusyBox system's) or musl 1.2.6, ported to ABIV1 here (`csky-linux-musl`, PIE by default; libc-test on the box shows no port failures), which the Alpine port uses. Two GCC 15+ miscompiles fixed (0012, 0013), with tests for both kinds (`toolchain/tests/`) |
| Distribution | Alpine Linux edge ported to ABIV1 (`alpine/`: architecture `cskyv1`, `csky-alpine-linux-musl`, GCC 16.2 + musl 1.2.6): the cross bootstrap builds the toolchain and Alpine's base system (busybox, openrc, apk-tools, abuild, openssl, openssh, …), and `alpine/gx6605s/` the board packages: `linux-gx6605s` (this kernel from source, built with GCC 16), `gx6605s-firmware`, `gx6605s-tools`, `minisatip`, `gx6605s-base` (services, settings). Alpine is the stick's root file system (40 packages, 20 MB): openrc, apk against the build machine's repositories, OpenSSH, DHCP/NTP/watchdog/front panel as services, A/V playback checked; 31 s from reset to login. The BusyBox system stays bootable from `/old-busybox` (`/boot/uEnv.txt.busybox`) |
| Video decoder | `gx6605s-vdec`: V4L2 stateful (mem2mem) decoder on the Chips&Media BODA core, MPEG-2 and H.264 (Main), NV12 out; 720×576 at ~155 fps (MPEG-2) / ~135 fps (H.264); output matches ffmpeg (H.264 bit-exact, MPEG-2 > 71 dB). Firmware from the box (`/lib/firmware/gx6605s/`), buffers from the default CMA area (40 MB, reusable: costs nothing while idle; 1080i H.264 decodes bit-exact at ~30 ms per frame). Each decoded frame carries the timestamp of the input buffer its picture starts in (the firmware reports where in the bitstream ring the decoded picture began; its read pointer runs ahead), so PES PTS come out with the right frames in display order |
| Display | `gx6605s-drm`: KMS driver. CRTC = the DVE timing generator (mode code + software line/vsync registers, 1188 MHz / N pixel clock), primary plane = the VPU OSD layer (XRGB8888, RGB565, ARGB8888 over video), overlay plane = the VPU video (PP) layer (NV12 straight from the decoder's buffers via dma-buf, scaling, an `interlace` property: field-parity-locked bob for interlaced streams; `vdec/vplay` plays an H.264/MPEG-2 stream on it), CMA GEM buffers, fbdev console, vblank events from the VPU field-start interrupt (it fires every second frame; an hrtimer marks the frame in between: 60.000/50.000 Hz, page flips complete one per frame); the HDMI transmitter is mainline `dw-hdmi` (EDID, hotplug, AVI InfoFrame) with this driver's PHY ops. Modes: 1080p60/50, 720p60/50, checked on the wire with an FPGA HDMI receiver (exact CEA timing) and on a monitor. U-Boot ([u-boot-gx6605s](https://github.com/lilmayofuksu/u-boot-gx6605s)) brings up 1080p60 for the boot console |
| HDMI audio | ALSA card "GX6605S HDMI" (ASoC): `gx6605s-i2s` (I2S play block + its DMA, 32/44.1/48 kHz S16_LE stereo, interrupt per period) into dw-hdmi's `hdmi-codec` (I2S, automatic CTS), joined by `simple-audio-card`; verified with a 4.5-minute WAV, 0 underruns, and with an FPGA HDMI packet sniffer. The reported position is the playing period (from the interrupts) plus the time since its interrupt, held 1 ms back: the DMA read pointer can't be used (it stalls through the frame at the start of the ring and shows the ring size at the wrap, which ALSA took for steps back or lost interrupts: xruns, or playback at the wrong speed), and the interrupt comes up to a DMA burst before the DMA reaches the new period, so a position counted from it without the margin ran up to 10 frames ahead of the DMA and writers overwrote samples not yet read (constant crackling). Monotonic, so a player can ask for the delay at any time. The buffer is cached (the core writes it back after each write; status/control mmap is off) |
| Audio decoder | `gx6605s-adec`: the SoC's audio MCU (an OpenCores OR1200 at 237 MHz with 16 KB I / 4 KB D cache and no MMU) running the vendor codec firmwares, as `/dev/gxadec`: write the elementary stream, read interleaved S16 stereo; `poll`, codec, end-of-stream and reset ioctls. MP1/MP2/MP3 including MPEG-2 LSF (within 1 LSB of ffmpeg), AC-3 (≤ 5 LSB per channel on 5.1), E-AC-3 / Dolby Digital Plus (≤ 2 LSB, 72 dB, stereo and 5.1; the SDK's `dolby51` firmware, driven through its options block) and AAC-LC in ADTS/LATM (≤ 17 LSB), multichannel downmixed to stereo (Lo/Ro) by the firmware; interrupt-driven, 3–9× real time (5.1 E-AC-3: ~1.3–1.5×). For A/V sync, `GXADEC_GET_INFO` tells which input offset the PCM being read was decoded from. Its input and PCM buffers are cached (synced per write/read). While open it uses 0.4–1 MB of CMA (the firmware's stack is moved down so the window is 256–640 KB instead of the vendor's 2 MB), which fits beside 1080i video playback. `adecplay` picks the codec from the stream and plays a file, a PID of a TS file or live from `dvr0` to the HDMI audio card. **Compress offload:** the driver also registers ALSA card "GX6605S Offload" with the compress device `comprC1D0` (the API tinycompress and PipeWire/GStreamer offload sinks use): MP1/2/3, AAC (ADTS, LATM/LOAS), AC-3 and E-AC-3 (`SND_AUDIOCODEC_BESPOKE`, profile 1/2) are decoded and played by the I2S straight from the decoder's output ring (planar 32-bit big-endian, as the vendor's audio-out driver does), no PCM through user space; the HDMI card's PCM device is opened in the kernel meanwhile so its setup configures the clocks and dw-hdmi. Timestamps (bytes consumed, frames decoded, frames played) and drain work. 16–24 kHz streams (MPEG-2 LSF) play through the I2S's 2× upsampler with the link at 32–48 kHz, as the vendor does; a rate the link can't carry even so (8–12 kHz) stops the stream with an error (XRUN: poll reports it, write fails with EBADFD, drain with EPIPE) instead of hanging |
| A/V playback | `player/tsplay`: one program of a transport stream (a file, or live from `dvr0`; PAT/PMT or given PIDs) with picture and sound in sync. Video through `gx6605s-vdec` onto the DRM video plane (zero copy, bob for interlaced), audio through `gx6605s-adec` to the HDMI audio card; the sound is the master clock (ALSA delay, smoothed) and each frame goes up at the vblank nearest its PTS, late ones are dropped. 60 s of 1080p25 H.264 with MP2 or E-AC-3: 1500/1500 frames shown, 0 underruns, picture within −3…−5 ms of the sound (±1 ms), no drift; a 1080i broadcast recording (H.264 PAFF + MP2): 0 underruns, ±10 ms; 1080p30 H.264 + MP2 at 8 Mbit/s from the USB stick: 0 drops, −2 ms, the CPU 64% idle (profiled with `pcprof`: no floating point in the loop — the CK610 has no FPU — integer time base of 70.56 MHz, in which PTS ticks and every audio rate's samples are whole; once playing, PES go straight into the decoder's OUTPUT buffers; syscalls only for what `poll()` reports; ALSA woken at half a buffer). Memory is the limit: 1080 H.264 gets 9 capture buffers (10 would leave the system no RAM). With `-O` the audio goes through compress offload instead: the clock is the PTS of the PES the audio starts with plus the frames the I2S has played; decoded audio can't be trimmed, so the start trims the ES (until the first picture only the newest audio PES are kept, then the audio starts with the last PES at or before the start, waiting for it when the mux carries audio late). Same clips: 0 drops, picture within +2…+7 ms of the sound, steady to ±0.1 ms; the GI cutscene with 74% of the CPU idle instead of 51% (`/proc/stat`) |
| Not done | Live TV playback (box not on a dish), lip sync checked by eye and ear on a TV, AC-3 5.1 with the Dolby firmware (it hangs; `ac3.bin` is used for AC-3), HE-AAC untested, SD/480p/576p modes, 1080i on a TV, 2D engine, DiSEqC receive (not wired on this board) |

## Layout

The top level mirrors `~/mainline/src` on the build machine, which the build
scripts expect.

| Path | Contents |
|---|---|
| `prepare_kernel.sh` | Patched kernel tree from the 6.12.122 tarball: `patches/` in order, the watchdog, crypto, panel, IR and SPI drivers, `dvb/apply_dvb.sh`, then the video decoder, audio and display drivers |
| `patches/` | 0001 csky ABIv1 alignment sysctl fix, 0005 csky `renameat` for old C-SKY libcs, 0006 I2C driver, 0009 csky ABIv1 export `dcache_wbinv_all` (modules using `flush_kernel_vmap_range`, e.g. videobuf2-dma-contig, failed modpost), 0010 csky ABIv1 cache maintenance walks ranges below 64 KiB line by line (a page or more used to write back and invalidate the whole data cache: every ALSA buffer sync, every decoded audio frame), 0007–0008 csky ABIv1 `trap 2` (compare-and-swap) and alignment-fault fixes: SIGSEGV instead of an oops on a bad pointer, and faults handled with interrupts on (they could sleep with interrupts off and hang the box; uClibc-ng 1.0.60's atomics hit this all the time); 0002–0004 are debug aids (earlycon, early memtest, cache-config report), applied in the running kernel, skipped with `NODEBUG=1` |
| `toolchain/` | GCC 16.2 / binutils 2.47 / uClibc-ng 1.0.60 for ABIV1: `build-toolchain.sh` and its patches (see `toolchain/README.md`) |
| `alpine/` | The Alpine port: aports changes, build container, the board packages (`gx6605s/`), root file system script, `promote.sh` / `init-busybox` (see `alpine/README.md`) |
| `wdt/`, `dvb/` | Watchdog driver; DVB front end + demux driver, AV2018 tuner, and the box tools `gxfe` (tune/status/blind scan/DiSEqC), `gxts` (dvr0 capture + PID/CC stats), `gxmon` (signal logger), `spin` (leftover-CPU meter) |
| `mtc/` | DES/3DES engine driver (`CONFIG_CRYPTO_DEV_GX6605S_MTC`) and `mtctest`, an AF_ALG check of every mode against the kernel's generic DES, with a speed comparison |
| `panel/` | FD650 front-panel driver (`CONFIG_FD650`) and `fd650ctl`, a `/dev/mem` tool for kernels without it |
| `spi/` | SPI controller driver (`CONFIG_SPI_GX6605S`; the flash partitions are in `gx6605s.dts`) and `gx-update-uboot`, which writes a U-Boot flash image after checking its boot ROM magic and image CRCs |
| `ir/` | IR receiver driver (`CONFIG_IR_GX6605S`); `irwatch` (live raw timings + decoded scancodes from `/dev/lirc0`); `irraw`/`irstat`, `/dev/mem` tools used to work out the block |
| `vdec/` | Video decoder driver (`CONFIG_VIDEO_GX6605S_VDEC`); `vdectest`, a V4L2 client that decodes an elementary stream split by an index file (`ffprobe -show_packets`) and can save the frames; `vplay`, the same onto the DRM video plane at a fixed frame rate |
| `player/` | `tsplay` (`[-p program] [-V pid] [-A pid] [-D] [-m hz \| -I hz] [-o ms] [-O] [-b n] [-t trace] [-v] file.ts`): synchronised TS playback, see above; `-O` audio through compress offload; `-t` writes a per-frame trace (input, decoded, presented, flipped, dropped with PTS and clock). Build: `csky-linux-uclibc-gcc -O2 -static -I../audio tsplay.c -lm -lpthread` (the offload drain waits in a thread). `pcprof`, a profiling module for a kernel without perf: an hrtimer samples the interrupted PC/task/context at 1 kHz and chosen IRQ handlers are timed; results in `/proc/pcprof`, symbols from `/proc/kallsyms` |
| `audio/` | Audio decoder driver `gx6605s-adec` (`CONFIG_SND_SOC_GX6605S_ADEC`, uapi `gx6605s-adec.h`; firmware in `/lib/firmware/gx6605s/`: `adec-mpeg12a.bin`, `adec-ac3.bin`, `adec-mpeg4-aac.bin`, `adec-dolby51.bin` = the gx3201 SDK's `mpeg12a.bin`, `ac3.bin`, `mpeg4_aac.bin`, `dolby51.bin`, vendor binaries, not in this repo) and `adecplay` (`[-o out.s16] [-c mpeg\|ac3\|aac\|latm\|eac3] [-p pid [-D]] [-v] file`); bring-up modules `adec_test` (polling decode of a file, IRQ check, `fill=` window-usage map, `win_kb=`, `dolby=` + Dolby options, `raw=` all planes as s32) and `or_probe` (hand-assembled OR1K program: dumps the CPU's SPRs, times its clock); ASoC driver `gx6605s-i2s` (`CONFIG_SND_SOC_GX6605S_I2S`); `compplay` (`[-d dev] [-c mp3|aac|latm|ac3|eac3] [-f bytes] [-n fragments] [-q] file`), a compress-offload player using the plain kernel API; `sdcwatch`, samples the audio DMA registers and the ALSA position through `/dev/mem` (how the position compares with the DMA); `pcmplay`, a minimal ALSA player using only the PCM ioctls (tinyalsa's `tinyplay` resets the application pointer through `SYNC_PTR` here and underruns every period); `i2splay`, the `/dev/mem` bring-up tool (tone, raw PCM from stdin, register probes); `hdmi_pixclk.sh` (1080p at 148.5/74.25/27 MHz pixel clock, for capturing the link with slow receivers) |
| `drm/` | Display driver `gx6605s_drm.c` (`CONFIG_DRM_GX6605S`: VPU/DVE CRTC + OSD plane, dw-hdmi glue with the vendor PHY sequence) and `kmstest`, a libdrm-free mode-set test (lists modes; sets one with colour bars, XRGB8888 or RGB565; `flip` times WAIT_VBLANK and page flips) |
| `video/` | `vmode.sh`: the mode-switch register sequence as a script, with what each DVE register does (bring-up record for the DRM driver). Decoder bring-up: `boda_dec` (register-level decode test with the findings in its header comment), `boda_probe`; `fw/` = firmware pieces taken from the box (4 KB boot section + per-codec code chunks; vendor binaries) |
| `gx6605s.dts` | Device tree (compile with `dtc`; the build scripts do not) |
| `config/` | Kernel `.config` of the running kernel; BusyBox `.config` |
| `build_variant.sh` | Kernel build used since the DVB work: `build_variant.sh <name> <initramfs yes/no> <trim yes/no>` → `~/serve/<name>.img` (uImage) |
| `build.sh`, `init`, `initramfs.list` | The first bring-up build (defconfig + `scripts/config`, initramfs console) |
| `build_rootfs.sh`, `S03modules`, `S05watchdog`, `S10network`, `netwatch`, `S99panel` | Userspace: static uClibc-ng BusyBox + dropbear + e2fsprogs, BusyBox init, DHCP on every interface as it appears, NTP, watchdog daemon, front-panel LEDs. The kernel's modules (`modules_install` from its build dir, `KBUILD=`, default `~/mainline/build-mlk`) go to `/lib/modules/6.12.122`; `S03modules` loads the video decoder, the audio decoder and the IR receiver at boot (and makes BusyBox modprobe's index, `modules.dep.bb`, when it is missing or older than a module), `S99panel` the front panel. Firmwares go to `/lib/firmware/gx6605s`: the video decoder's from `video/fw`, the audio decoder's from the gx3201 SDK (`ADEC_FW=<dir>`) |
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
./src/build_variant.sh mlk no no   # -> ~/serve/mlk.img, modules in ~/mainline/build-mlk
dtc -I dts -O dtb -o ~/serve/mlr.dtb src/gx6605s.dts
ADEC_FW=<SDK>/gxavdev/firmware/gx3201 ./src/build_rootfs.sh
                                   # -> ~/serve/rootfs.tar.gz (unpack onto the stick's ext4 partition)
```

The stick is a single ext4 partition (`mkfs.ext4 -L gx6605s`), the root
file system. U-Boot's `usbboot` runs the first `/boot/boot.scr` it finds on
partitions 1-4 (`boot.cmd`, compiled with `mkimage -A csky -O linux -T script
-C none -d boot.cmd boot.scr`), with `${bootpart}` set to that partition: the
script loads `/boot/uImage` and `/boot/gx6605s.dtb` from it and boots with
`root=/dev/sda${bootpart}`; an optional `/boot/uEnv.txt` (`name=value`
lines) overrides `bootkernel`, `bootfdt` and adds `bootargs_extra` (see
`alpine/README.md`). Without a boot script U-Boot falls back to the
old layout, `mlr.img` and `mlr.dtb` on a FAT partition 1. Installing a
kernel is copying it to `/boot/uImage` (and the dtb to `/boot/gx6605s.dtb`);
`/boot/u-boot-gx6605s-flash.bin` is what U-Boot's `run update_uboot` flashes.
`build_rootfs.sh` needs BusyBox 1.36.1 (`config/busybox-1.36.1.config`)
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
