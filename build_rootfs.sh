#!/bin/sh
# Build the mainline userspace for the GX6605S: static uClibc-ng (abiv1)
# BusyBox + dropbear + e2fsprogs, BusyBox init, DHCP, SSH.
# Output: ~/serve/rootfs.tar.gz (unpack onto the stick's ext4 root partition,
# then add /boot/uImage and /boot/gx6605s.dtb) + ~/serve/mke2fs
set -e
ML=$HOME/mainline
R=$ML/rootfs
TC=$HOME/gxtools_ck610/bin
STRIP=$TC/csky-linux-uclibc-strip
BB=$ML/busybox-1.36.1
DB=$HOME/dropbear-build/dropbear-2026.95
E2=$ML/e2fsprogs-1.47.1

# e2fsprogs: static mke2fs and resize2fs next to the existing e2fsck
( cd $E2 && PATH=$TC:$PATH make -C misc mke2fs >/dev/null &&
  PATH=$TC:$PATH make -C resize resize2fs >/dev/null )
cp $E2/misc/mke2fs $HOME/serve/mke2fs && $STRIP $HOME/serve/mke2fs

rm -rf $R && mkdir -p $R
make -C $BB CROSS_COMPILE=$TC/csky-linux-uclibc- CONFIG_PREFIX=$R install >/dev/null
rm -f $R/linuxrc

cd $R
mkdir -p dev proc sys tmp run root mnt etc/init.d etc/dropbear var/log \
	usr/share/udhcpc usr/sbin usr/bin lib home
chmod 1777 tmp
chmod 700 root
ln -s ../run var/run

# dropbear (built with HAVE_OPENPTY off + USE_DEV_PTMX for uClibc's ttyname)
cp $DB/dropbearmulti usr/sbin/dropbearmulti && $STRIP usr/sbin/dropbearmulti
ln -s dropbearmulti usr/sbin/dropbear
for p in dbclient dropbearkey scp; do ln -s ../sbin/dropbearmulti usr/bin/$p; done
ln -s dbclient usr/bin/ssh

# e2fsprogs (replace BusyBox's own mke2fs/fsck links: cp onto a symlink would
# write through it and overwrite bin/busybox)
rm -f sbin/mke2fs sbin/e2fsck sbin/fsck.ext4 sbin/mkfs.ext4
cp $E2/e2fsck/e2fsck.static sbin/e2fsck && $STRIP sbin/e2fsck
cp $HOME/serve/mke2fs sbin/mke2fs
cp $E2/resize/resize2fs sbin/resize2fs && $STRIP sbin/resize2fs
ln -s e2fsck sbin/fsck.ext4; ln -s mke2fs sbin/mkfs.ext4

# U-Boot boot script (/boot/boot.scr: kernel, dtb and root from this
# partition); mkimage from the U-Boot build (MKIMAGE=)
mkdir -p boot
cp $HOME/mainline/src/boot.cmd boot/boot.cmd
${MKIMAGE:-$HOME/u-boot-csky/tools/mkimage} -A csky -O linux -T script -C none \
	-n "GX6605S boot" -d boot/boot.cmd boot/boot.scr >/dev/null

# DHCP client script
cp $BB/examples/udhcp/simple.script usr/share/udhcpc/default.script
chmod 755 usr/share/udhcpc/default.script

echo gx6605s > etc/hostname
cat > etc/inittab <<'EOF'
::sysinit:/etc/init.d/rcS
ttyS0::respawn:/sbin/getty -L 115200 ttyS0 vt100
tty1::respawn:/sbin/getty 38400 tty1 linux
::ctrlaltdel:/sbin/reboot
::shutdown:/etc/init.d/rcK
::shutdown:/bin/umount -a -r
::restart:/sbin/init
EOF

cat > etc/init.d/rcS <<'EOF'
#!/bin/sh
mount -t proc proc /proc
mount -t sysfs sysfs /sys
mountpoint -q /dev || mount -t devtmpfs devtmpfs /dev
mkdir -p /dev/pts /dev/shm
mount -t devpts devpts /dev/pts -o gid=5,mode=620,ptmxmode=666
mount -t tmpfs tmpfs /dev/shm
mount -t tmpfs tmpfs /tmp
mount -t tmpfs -o mode=0755 tmpfs /run
mount -o remount,rw /
hostname -F /etc/hostname
# 64 MB with 40 MB of CMA: no watermark boosting (after a CMA compaction it
# raises the free-memory minimum by megabytes and wakes the OOM killer)
echo 0 > /proc/sys/vm/watermark_boost_factor
for s in /etc/init.d/S??*; do
	[ -x "$s" ] && "$s" start
done
EOF

cat > etc/init.d/rcK <<'EOF'
#!/bin/sh
for s in $(ls -r /etc/init.d/S??*); do
	[ -x "$s" ] && "$s" stop
done
EOF

cat > etc/init.d/S01syslog <<'EOF'
#!/bin/sh
case "$1" in
start) syslogd -C128 && klogd ;;
stop) killall klogd syslogd 2>/dev/null ;;
esac
EOF

cp $HOME/mainline/src/S10network etc/init.d/S10network
cp $HOME/mainline/src/netwatch usr/sbin/netwatch
chmod 755 usr/sbin/netwatch
cp $HOME/mainline/src/S05watchdog etc/init.d/S05watchdog
chmod 755 etc/init.d/S05watchdog

# kernel modules from the kernel's build dir (decoders, IR, front panel, DES
# engine), loaded at boot by S03modules; firmwares in /lib/firmware/gx6605s:
# the video decoder's from video/fw, the audio decoder's from the gx3201 SDK
# (vendor binaries, not in the repo: ADEC_FW=<dir with mpeg12a.bin, ac3.bin,
# mpeg4_aac.bin, dolby51.bin>)
make -C $ML/linux-6.12.122 O=${KBUILD:-$ML/build-mlk} ARCH=csky CROSS_COMPILE=$TC/csky-linux- \
	INSTALL_MOD_PATH=$R INSTALL_MOD_STRIP=1 modules_install >/dev/null
rm -f $R/lib/modules/*/build
cp $HOME/mainline/src/S03modules etc/init.d/S03modules
mkdir -p lib/firmware/gx6605s
cp $HOME/mainline/src/video/fw/bootcode.bin lib/firmware/gx6605s/boda-boot.bin
cp $HOME/mainline/src/video/fw/bitcode-res10-codec2.bin lib/firmware/gx6605s/boda-mpeg2.bin
cp $HOME/mainline/src/video/fw/bitcode-res0d-codec0.bin lib/firmware/gx6605s/boda-h264.bin
if [ -n "$ADEC_FW" ]; then
	cp $ADEC_FW/mpeg12a.bin lib/firmware/gx6605s/adec-mpeg12a.bin
	cp $ADEC_FW/ac3.bin lib/firmware/gx6605s/adec-ac3.bin
	cp $ADEC_FW/mpeg4_aac.bin lib/firmware/gx6605s/adec-mpeg4-aac.bin
	cp $ADEC_FW/dolby51.bin lib/firmware/gx6605s/adec-dolby51.bin
else
	echo "ADEC_FW not set: no audio decoder firmware in the rootfs"
fi

# front panel: red LED while booting, green when up (S99panel), fd650ctl
# as the fallback when the fd650 driver is not there
cp $HOME/mainline/src/S99panel etc/init.d/S99panel
$TC/csky-linux-uclibc-gcc -static -O2 -o usr/sbin/fd650ctl $HOME/mainline/src/panel/fd650ctl.c
$STRIP usr/sbin/fd650ctl

cat > etc/init.d/S30ntp <<'EOF'
#!/bin/sh
# no RTC battery on this box: get the time from the network
case "$1" in
start) ntpd -p pool.ntp.org ;;
stop) killall ntpd 2>/dev/null ;;
esac
EOF

cat > etc/init.d/S50dropbear <<'EOF'
#!/bin/sh
# -R: create host keys in /etc/dropbear on first connection
case "$1" in
start) mkdir -p /etc/dropbear && dropbear -R -p 22 ;;
stop) killall dropbear 2>/dev/null ;;
esac
EOF
chmod 755 etc/init.d/*

cat > etc/profile <<'EOF'
export PATH=/sbin:/bin:/usr/sbin:/usr/bin
export PS1='\u@\h:\w\$ '
export TERM=${TERM:-linux}
EOF

cat > etc/issue <<'EOF'

GX6605S - Linux \r (\l)

EOF
cat > etc/motd <<'EOF'
GX6605S (Redline G50, C-SKY CK610) - mainline Linux, BusyBox + dropbear (uClibc-ng)
EOF

echo 'root:x:0:0:root:/root:/bin/sh' > etc/passwd
printf 'root:x:0:\ntty:x:5:\n' > etc/group
echo "root:$(openssl passwd -1 1):19000:0:99999:7:::" > etc/shadow
chmod 600 etc/shadow
printf '/bin/sh\n/bin/ash\n' > etc/shells
printf 'ttyS0\ntty1\n' > etc/securetty
printf 'proc /proc proc defaults 0 0\n/dev/root / ext4 rw,noatime 0 1\n' > etc/fstab

cd $ML
tar --owner=0 --group=0 --numeric-owner -czf $HOME/serve/rootfs.tar.gz -C $R .
du -sh $R
ls -la $HOME/serve/rootfs.tar.gz $HOME/serve/mke2fs
md5sum $HOME/serve/rootfs.tar.gz $HOME/serve/mke2fs
file $R/bin/busybox $R/usr/sbin/dropbearmulti $R/sbin/e2fsck $R/sbin/mke2fs | sed 's/,.*statically/: static/'
