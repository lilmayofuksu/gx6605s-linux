#!/bin/sh
# Build a variant kernel in its own build dir.
#   build_variant.sh <name> <initramfs: yes|no> <trim: yes|no>
# Output: ~/serve/<name>.img (uImage, load/entry = _start); the modules stay
# in the build dir (build_rootfs.sh installs them)
set -e
NAME=$1; INITRAMFS=$2; TRIM=$3
K=$HOME/mainline/linux-6.12.122
O=$HOME/mainline/build-$NAME
SRC=$HOME/mainline/src
OUT=$HOME/serve
MAKE="make -C $K O=$O ARCH=csky CROSS_COMPILE=$HOME/gxtools_ck610/bin/csky-linux-"
mkdir -p $O
[ -f $O/.config ] || cp $SRC/config/linux-6.12.122-gx6605s.config $O/.config	# the known config as a base
if [ "$INITRAMFS" = yes ]; then
	$K/scripts/config --file $O/.config --set-str INITRAMFS_SOURCE "$SRC/initramfs.list"
else
	$K/scripts/config --file $O/.config --set-str INITRAMFS_SOURCE ""
fi
if [ "$TRIM" = yes ]; then
	$K/scripts/config --file $O/.config \
		--disable NFS_FS --disable NTFS_FS --disable NTFS3_FS --disable CRAMFS \
		--disable ROMFS_FS --disable AUDIT --disable QUOTA --disable FSCACHE \
		--disable CACHEFILES --disable NETFS_SUPPORT --disable FANOTIFY \
		--disable BSD_PROCESS_ACCT --disable PM_DEVFREQ --disable CONFIGFS_FS \
		--disable SUNRPC --disable LOCKD --disable PROC_KCORE
fi
$MAKE olddefconfig >/dev/null
$MAKE -j"$(nproc)" Image modules > $O/build.log 2>&1 || { grep -E 'error' $O/build.log | head; exit 1; }
START=$(${HOME}/gxtools_ck610/bin/csky-linux-nm $O/vmlinux | awk '$NF == "_start" {print $1}')
END=$(${HOME}/gxtools_ck610/bin/csky-linux-nm $O/vmlinux | awk '$NF == "_end" {print $1}')
gzip -9 -n -c $O/arch/csky/boot/Image > $O/Image.gz
python3 $SRC/mkuimage.py $O/Image.gz $START "Linux-6.12.122-$NAME" $OUT/$NAME.img >/dev/null
echo "$NAME: Image $(stat -c %s $O/arch/csky/boot/Image) B, _end 0x$END, uImage $(stat -c %s $OUT/$NAME.img) B, md5 $(md5sum < $OUT/$NAME.img | cut -c1-32)"
