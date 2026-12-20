# Alpine Linux for C-SKY ABIV1 (`cskyv1`)

Alpine Linux edge (3.25, aports `c175f7a1` of 2026-12-19) ported to the
GX6605S's CK610: architecture `cskyv1`, triplet `csky-alpine-linux-musl`,
GCC 16.2 and binutils 2.45.1 with the patches from `../toolchain/patches`,
musl 1.2.6 with its ABIV1 port. Alpine's `scripts/bootstrap.sh` cross-builds
the toolchain and the base system; a root file system made from those
packages runs on the box.

## Build environment

A docker container on the build machine: `docker/Dockerfile` (alpine:edge +
alpine-sdk, user `builder` uid 1000, abuild taught the `cskyv1` ↔
`csky-alpine-linux-musl` mapping), image `alpine-abuild-cskyv1`. Its home is
a host directory (`~/alpine/home`): `aports/`, `packages/` (REPODEST),
`distfiles/` (SRCDEST), `.config/abuild/` (abuild.conf + signing key, made
with `abuild-keygen`; `~/.abuild` is a symlink to it for bootstrap.sh).
`abrun <command>` runs a command in the container (interactive without one).

```sh
docker build -t alpine-abuild-cskyv1 docker/
git clone https://gitlab.alpinelinux.org/alpine/aports ~/alpine/home/aports
git -C ~/alpine/home/aports checkout -b cskyv1 c175f7a1
./apply-aports.sh ~/alpine/home/aports
docker run -d --name cskyv1-bootstrap -v ~/alpine/home:/home/builder alpine-abuild-cskyv1 \
  sh -c 'sudo cp ~/.config/abuild/*.pub /etc/apk/keys/; cd ~/aports && ./scripts/bootstrap.sh cskyv1 > ~/bootstrap.log 2>&1'
```

`bootstrap.sh cskyv1 <packages>` cross-builds more packages the same way:
`openssh mdev-conf community/tinyalsa gcc gx6605s/gx6605s-firmware
gx6605s/gx6605s-tools gx6605s/linux-gx6605s gx6605s/minisatip
gx6605s/gx6605s-base` (`gcc` in the list puts the target gcc, which holds
`libatomic.so`, into the sysroot for the packages after it; minisatip needs
64-bit atomics). Copy `gx6605s/` into the aports tree first and put the
`gx6605s-linux` snapshot (`mksnapshot.sh`) and the firmware tarball into
`distfiles/`. The packages end up in `packages/{main,community,gx6605s}/cskyv1`;
the build machine serves them over HTTP as `http://<build machine>:8099/alpine/<repo>`.

## The board packages (`gx6605s/`)

| Package | Contents |
|---|---|
| `linux-gx6605s` | The kernel from source: Linux 6.12.122 + `prepare_kernel.sh` (this repository's patches and drivers) + `config/`, built with the distribution's GCC 16; `/boot/uImage` (gzip, uImage arch 0x13: upstream mkimage has no C-SKY, this U-Boot takes the vendor's number), `/boot/gx6605s.dtb`, `/boot/boot.scr` (from `../boot.cmd`), modules in `/lib/modules/6.12.122-<pkgrel>-gx6605s` |
| `gx6605s-firmware` | Vendor firmware: video decoder (BODA) and audio decoder images, the capture EDID (tarball of the box's `/lib/firmware`; not redistributable) |
| `gx6605s-tools` | `gxfe gxts gxmon spin tsplay adecplay compplay pcmplay vdectest vplay kmstest irwatch mtctest fd650ctl`, built against musl; `gx-update-uboot` (see below; needs `mtd-utils-flash`); `-devmem`: the `/dev/mem` register tools |
| `minisatip` | Upstream 2.0.227 (Alpine's testing/ has 1.3.4): Linux DVB, SAT>IP client; no DVB-CSA, CA/DDCI, NetCeiver, SRT, stack traces; runs as root (no mdev: the DVB nodes are root's) |
| `gx6605s-base` | Pulls in the above + alpine-base + OpenSSH; `netwatch` and `panel` services, the module list (`/usr/lib/modules-load.d`), sysctl, sshd root login; `/etc/sysctl.d/00-alpine.conf`, Alpine's settings without `kernel.unprivileged_bpf_disabled` (no `bpf(2)` in this kernel; the key made the sysctl service report errors); its post-install sets the serial console, the watchdog (`-T 60 -t 10`) and the runlevels (see below) |

Building the kernel with GCC 16 found a compiler bug, fixed by
`../toolchain/patches/gcc-16.2.0-0012` (in the gcc package as
`cskyv1-0012`): every inline asm now clobbers the condition bit. The
packages built before it were rebuilt. `cskyv1-0013` (gcc pkgrel 1) keeps
the static chain of nested functions out of r1, which gas uses for long PIC
branches; a scan of every binary built without it (`binr1.py`) found no
affected code, so only gcc itself was rebuilt.

## Changes to aports (`aports-cskyv1.patch` + `apply-aports.sh`)

| Package | Change |
|---|---|
| `musl` | the ABIV1 port (`musl-1.2.6-csky-abiv1.patch`), `cskyv1` → `ARCH=csky` |
| `binutils` | `csky-v1-eh-frame-pcrel`, `csky-pie-relative` (as for 2.47) and `csky-static-pie` (ld crashed on, then corrupted the GOT of, every static PIE: Alpine's GCC links `-static` as static PIE); gold off; the cross binutils also handle the build machine's format (`--enable-targets=$CHOST`, libtool's relink step reads host libraries); pkgrel 2 |
| `gcc` | 16.2.0 for every architecture of the fork (Alpine's patches that no longer apply dropped: the Ada ones that fail, 0029 autolink-libatomic, 0037 loongarch multilib, 0039, 0042/0043 sanitizer, tree-object-size and LoongArch backports) + `cskyv1-0001..0013`; for `cskyv1`: `--with-cskyabi=abiv1 --with-cpu=ck610 --with-float=soft`, C and C++ only, no libitm/libgomp/libucontext, `--enable-host-pie` (the compiler's own programs would have text relocations), `CFLAGS_FOR_TARGET=-O2` in the cross build |
| `linux-headers` | `csky*` → `csky` |
| `openssl` | `cskyv1` → `linux-generic32` |
| `libbsd` | nlist: C-SKY in the ELF machine table |
| `libcap` | psx: C-SKY uses the asm-generic signal layout (no `SA_RESTORER`) |
| `mtd-utils` | build and host dependencies split (cross builds); for `cskyv1` without `mkfs.ubifs` (libuuid: util-linux), LZO and the unit tests (cmocka), none of them built for `cskyv1` yet |
| `scripts/bootstrap.sh` | no libucontext for `cskyv1` (no C-SKY port; only GDC needs it); `cskyv1` needs libatomic like riscv64 (no 64-bit atomics) |

ABIV1 has no PLT for non-PIC code, so a non-PIE dynamic executable always
has text relocations (musl doesn't apply them to the main program): GCC
builds PIE by default and abuild's textrel check stays on.

Running cskyv1 programs on the build machine (package scripts during a
root file system install, test programs): a static `qemu-cskyv1` (the
patched XuanTie QEMU, `../toolchain/patches/xuantie-qemu-8.0-csky-linux-user.patch`,
`configure --target-list=cskyv1-linux-user --static`) registered with
binfmt_misc with the `F` flag, so it works inside chroots and containers:
`/etc/binfmt.d/cskyv1.conf`:

```
:cskyv1:M::\x7f\x45\x4c\x46\x01\x01\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x02\x00\xfc\x00:\xff\xff\xff\xff\xff\xff\xff\x00\xff\xff\xff\xff\xff\xff\xff\xff\xfe\xff\xff\xff:/usr/local/bin/qemu-cskyv1-static:F
```

## Root file system (`mkrootfs.sh`)

`abrun env REPO_URL=http://<build machine>:8099/alpine sh mkrootfs.sh` installs
`alpine-base gx6605s-base minisatip minisatip-openrc tinyalsa
ca-certificates-bundle` from the local repositories into `~/rootfs-cskyv1`
(40 packages, 20 MB) and packs `~/alpine-rootfs.tar.gz` (12 MB); it adds
`/etc/apk/repositories` (`$REPO_URL/main`, `community` and `gx6605s`: the
build machine's, as the box reaches them), the hostname, root password `1`
and SSH host keys. The board
setup comes from `gx6605s-base`:

- openrc runlevels: sysinit `devfs dmesg sysfs`, boot `modules sysctl
  hostname bootmisc syslog swclock` (no RTC), default `netwatch sshd ntpd
  watchdog panel`, shutdown `mount-ro killprocs savecache`. No `mdev` and
  `hwdrivers`: devtmpfs makes the device nodes and `modules-load.d` loads the
  drivers, and their device scan cost 11 s; `devfs` provides `dev` instead
  (the watchdog service needs it). No `seedrng`: the kernel's RNG is ready
  ~6 s after boot from jitter entropy. Each openrc service costs 0.6–1.5 s on
  the CK610 (about 20 fork/exec of helpers each); `rc_parallel` doesn't help
  on one CPU.
- `netwatch`: DHCP on every network interface as it appears (Ethernet
  adapter, phone tethering), as a service that provides `net`; `panel`:
  front-panel LEDs red → green, last at boot
- watchdog `-T 60 -t 10 /dev/watchdog`, `vm.watermark_boost_factor = 0`,
  getty on `ttyS0` and `tty1`, `PermitRootLogin yes` (as dropbear on the
  BusyBox system)

Boot to the login prompt, measured on the serial console: 31 s from reset
(U-Boot 6.7 s with its 3 s countdown and USB scan, kernel 5.7 s, openrc
18.8 s); the BusyBox system took 14.4 s. Idle, the CPU is 98 % free and
10 MB of the 51 MB are in use.

## On the box

Alpine is the root file system of the stick (one ext4 partition, `sda1`).
U-Boot runs `/boot/boot.scr` from the `linux-gx6605s` package: it loads
`/boot/uImage` and `/boot/gx6605s.dtb` and boots with `root=/dev/sda1`.
An optional `/boot/uEnv.txt` (`name=value` lines) overrides `bootkernel`,
`bootfdt` and adds `bootargs_extra`, e.g. `bootkernel=/boot/mlk-27.img` for
an older kernel. U-Boot stops its USB controllers before starting the kernel
(board `board_quiesce_devices()`): left running, its two OHCI controllers
kept writing their frame counter into memory Linux had reused.

The previous BusyBox system is kept in `/old-busybox` with its kernel as
`/boot/uImage.busybox`; `/sbin/init-busybox` boots it (bind mount,
`pivot_root`, its own init as PID 1; the stick's root at `/media/stick`):

```sh
cp /boot/uEnv.txt.busybox /boot/uEnv.txt && reboot     # BusyBox system
rm /media/stick/boot/uEnv.txt && reboot                 # back, from there
```

The boot flash (SPI NOR, 4 MB) is visible in Linux as MTD partitions
(`/proc/mtd`): `u-boot` (0–1 MB: boot ROM header, SPL, U-Boot at 0x1000),
`u-boot-env` and `u-boot-env-redund` (64 KB each at 1 MB), `free` (the
rest). `gx-update-uboot [image]` (default `/boot/u-boot-gx6605s-flash.bin`)
updates U-Boot from Linux, e.g. over SSH: the same checks as U-Boot's
`run update_uboot` (boot ROM magic, image header and data CRC-32), the old
partition saved to `/boot/u-boot-flash-before-update.bin`, only the blocks
that differ rewritten (`flashcp -p`), then compared. A broken flash is
recovered over the serial port with the boot ROM's download mode.

How the stick got there (`promote.sh`, once, from the interim Alpine
install in `/alpine` that `init-alpine` booted): the BusyBox system's top
level moved to `/old-busybox`, the rootfs tarball unpacked to `/`, its
`/root` (user files) moved over, `/boot` merged (the old kernel, dtb and
boot script kept as `*.busybox`), the SSH host key carried over (the
BusyBox system's dropbear key, converted with `dropbearmulti dropbearconvert`,
so the fingerprint stays the same).

Measured on the box:

- boot to the login prompt 31 s from reset (U-Boot 6.7 s, kernel 5.7 s,
  openrc ~19 s; the BusyBox system took 14.4 s); idle, 98 % of the CPU is
  free and 10–13 MB of the 51 MB are in use
- A/V playback (`tsplay`, decoder firmwares), 64 MB block I/O checked by
  md5 after dropping the caches, reboot through the openrc shutdown with a
  clean ext4
- the first playback after a boot can fail to get its decoder buffers from
  CMA (`cma_alloc ... -EBUSY`: pages in the CMA area not migratable yet) and
  runs with fewer frames; later runs are normal (open)

Not built yet: util-linux and with it e2fsprogs (its dependencies,
libcap-ng first, are not cross-buildable as they stand: python bindings,
`makedepends` not split), native builds on the box (51 MB of RAM).
