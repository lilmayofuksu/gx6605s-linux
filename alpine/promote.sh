#!/bin/sh
# One-time switch of the stick's root file system to the package-built Alpine.
# Run as root on the box from the Alpine system in /alpine (init-alpine): the
# stick's root is /media/stick there, and only top-level directories this
# system doesn't use are moved.
#   promote.sh <rootfs tarball URL> [init-busybox URL]
# Result on the stick:  / = new Alpine (alpine-base + gx6605s-base ...)
#   /old-busybox        the BusyBox system (bootable: init=/sbin/init-busybox)
#   /root               the BusyBox system's /root moved over (user files)
#   /boot               kept (old kernels, U-Boot image); the package's uImage,
#                       gx6605s.dtb, boot.scr replace the old ones, which stay
#                       as *.busybox
#   /alpine             the previous Alpine install, remove after the reboot
set -e
URL=${1:?usage: promote.sh <rootfs.tar.gz URL> [init-busybox URL]}
S=/media/stick
grep -q " $S ext4 " /proc/mounts && [ -d $S/boot ] && [ -x $S/alpine/sbin/init ] ||
	{ echo "not running on the /alpine system (stick root at $S)"; exit 1; }
[ ! -e $S/old-busybox ] || { echo "$S/old-busybox exists: done already?"; exit 1; }
cd $S

echo "unpacking the new root into $S/new"
rm -rf new; mkdir new
wget -q -O - "$URL" | tar xzf - -C new
[ -x new/sbin/init ] && [ -f new/boot/uImage ] || { echo "bad tarball"; exit 1; }
[ -n "$2" ] && wget -q -O new/sbin/init-busybox "$2" && chmod 755 new/sbin/init-busybox

echo "BusyBox system -> old-busybox"
mkdir old-busybox
for d in * .[!.]*; do
	case "$d" in
	boot|dev|proc|sys|run|tmp|lost+found|alpine|new|old-busybox|'.[!.]*') continue ;;
	esac
	mv "$d" old-busybox/
done
# its mount points stay here for the new root; give it its own (init-busybox)
mkdir -p old-busybox/dev old-busybox/proc old-busybox/sys old-busybox/run old-busybox/tmp
chmod 1777 old-busybox/tmp

echo "new root -> /"
for d in new/* new/.[!.]*; do
	n=${d#new/}
	case "$n" in
	dev|proc|sys|run|tmp|boot|'.[!.]*') continue ;;	# mount points stay, /boot is merged
	esac
	mv "$d" .
done
chmod 1777 tmp
for f in uImage gx6605s.dtb boot.scr boot.cmd; do
	[ -e boot/$f ] && mv boot/$f boot/$f.busybox
done
mv new/boot/* boot/
rm -f boot/alpine		# the old Alpine flag (boot.scr no longer reads it)

echo "BusyBox /root -> /root"
for f in old-busybox/root/* old-busybox/root/.[!.]*; do
	[ -e "$f" ] || continue
	n=root/${f#old-busybox/root/}
	[ -e "$n" ] && continue
	mv "$f" root/
done

# same SSH host key as before (the BusyBox system's dropbear key)
cp -p alpine/etc/ssh/ssh_host_ed25519_key alpine/etc/ssh/ssh_host_ed25519_key.pub etc/ssh/

rm -rf new
sync
echo "done; reboot to start the new root"
