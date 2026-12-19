#!/bin/bash
# Build a GCC 16.2 / binutils 2.47 / uClibc-ng 1.0.60 toolchain for C-SKY
# ABIV1 (CK610, e.g. the NationalChip GX6605S), target csky-linux-uclibc.
#
# The ABIV1 back end is the one from C-SKY's GCC 6 fork
# (github.com/c-sky/gcc, branch gcc-6-branch-csky) ported to GCC 16.
# Optionally also builds a user-mode QEMU for running/testing CK610 Linux
# binaries on the build host.
#
# patches/gcc-16.2.0-0001 is the port; 0002-0006 fix generic GCC bugs the
# testsuite found (gcse PR38819, hard-register variables folded away by the
# C/C++ front ends, libcall constant promotion, weak pthread references with
# uClibc-ng, libstdc++ atomic waits with 64-bit time_t); 0007 adds a CK610
# pipeline description (measured on the GX6605S) and sibling calls; 0008
# makes the locals grow downward so that -fstack-protector works; 0009
# fixes unsigned comparisons with zero.
#
# usage: build-toolchain.sh [all|fetch|binutils|headers|gcc1|uclibc|gcc2|qemu]
#   TOP=<work dir>     (default ./ck610-toolchain)
#   PREFIX=<install>   (default $TOP/install)
#   JOBS=<n>           (default nproc)
#   LINUX=<version>    kernel headers version (default 6.12.122)
set -e

HERE=$(cd "$(dirname "$0")" && pwd)
PATCHES=$HERE/patches
TOP=${TOP:-$PWD/ck610-toolchain}
PREFIX=${PREFIX:-$TOP/install}
JOBS=${JOBS:-$(nproc)}
LINUX=${LINUX:-6.12.122}
TARGET=csky-linux-uclibc
SYSROOT=$PREFIX/$TARGET/sysroot

BINUTILS=binutils-2.47
GCC=gcc-16.2.0
UCLIBC=uClibc-ng-1.0.60
QEMU_REPO=https://github.com/XUANTIE-RV/qemu
QEMU_COMMIT=1f172a2c7cd5c2e7faedf797617ed8abce33bac3	# branch xuantie-qemu-8.0

export PATH=$PREFIX/bin:$PATH
SRC=$TOP/src
mkdir -p "$SRC" "$PREFIX"

fetch() {
	cd "$SRC"
	for u in https://ftp.gnu.org/gnu/binutils/$BINUTILS.tar.xz \
		 https://ftp.gnu.org/gnu/gcc/$GCC/$GCC.tar.xz \
		 https://downloads.uclibc-ng.org/releases/${UCLIBC#uClibc-ng-}/$UCLIBC.tar.xz \
		 https://cdn.kernel.org/pub/linux/kernel/v${LINUX%%.*}.x/linux-$LINUX.tar.xz; do
		[ -f "$(basename $u)" ] || curl -fsSLO "$u"
	done
	if [ ! -d $BINUTILS ]; then
		tar xf $BINUTILS.tar.xz
		patch -d $BINUTILS -p1 < "$PATCHES/binutils-2.47-csky-v1-eh-frame-pcrel.patch"
		patch -d $BINUTILS -p1 < "$PATCHES/binutils-2.47-csky-pie-relative.patch"
	fi
	if [ ! -d $GCC ]; then
		tar xf $GCC.tar.xz
		for p in "$PATCHES"/gcc-16.2.0-*.patch; do
			patch -d $GCC -p1 < "$p"
		done
		(cd $GCC && ./contrib/download_prerequisites)
	fi
	if [ ! -d $UCLIBC ]; then
		tar xf $UCLIBC.tar.xz
		patch -d $UCLIBC -p1 < "$PATCHES/uClibc-ng-1.0.60-csky-setjmp-named-struct.patch"
		patch -d $UCLIBC -p1 < "$PATCHES/uClibc-ng-1.0.60-csky-fcntl-flags.patch"
	fi
	[ -d linux-$LINUX ] || tar xf linux-$LINUX.tar.xz
}

binutils() {
	mkdir -p "$TOP/build-binutils" && cd "$TOP/build-binutils"
	"$SRC/$BINUTILS/configure" --target=$TARGET --prefix="$PREFIX" \
		--with-sysroot="$SYSROOT" --disable-nls --disable-werror \
		--disable-gdb --disable-gdbserver --disable-sim --disable-gprofng
	make -j"$JOBS"
	make install
}

headers() {
	mkdir -p "$SYSROOT/usr" "$TOP/build-headers"
	make -C "$SRC/linux-$LINUX" O="$TOP/build-headers" ARCH=csky \
		INSTALL_HDR_PATH="$SYSROOT/usr" headers_install
}

GCC_COMMON="--target=$TARGET --prefix=$PREFIX --with-sysroot=$SYSROOT
	--with-cskyabi=abiv1 --with-cpu=ck610 --with-float=soft
	--with-endian=little --disable-multilib --disable-nls
	--disable-bootstrap --disable-werror"

gcc1() {
	mkdir -p "$TOP/build-gcc1" && cd "$TOP/build-gcc1"
	"$SRC/$GCC/configure" $GCC_COMMON --enable-languages=c \
		--without-headers --with-newlib --disable-shared --disable-threads \
		--disable-libatomic --disable-libgomp --disable-libquadmath \
		--disable-libssp --disable-libsanitizer --disable-libstdcxx
	make -j"$JOBS" all-gcc all-target-libgcc
	make install-gcc install-target-libgcc
}

uclibc() {
	rm -rf "$TOP/build-uclibc"
	cp -a "$SRC/$UCLIBC" "$TOP/build-uclibc" && cd "$TOP/build-uclibc"
	sed -e "s|^KERNEL_HEADERS=.*|KERNEL_HEADERS=\"$SYSROOT/usr/include\"|" \
		"$PATCHES/uClibc-ng-1.0.60-ck610.config" > .config
	make olddefconfig
	make -j"$JOBS"
	make PREFIX="$SYSROOT" install
}

# --disable-symvers: uClibc-ng's ld.so ignores symbol versions, so a
# libstdc++ that also exports old compatibility versions (e.g. the noexcept
# condition_variable::wait@GLIBCXX_3.4.11) may get them bound instead of the
# defaults, which breaks thread cancellation in dynamically linked programs.
gcc2() {
	mkdir -p "$TOP/build-gcc2" && cd "$TOP/build-gcc2"
	"$SRC/$GCC/configure" $GCC_COMMON --enable-languages=c,c++ \
		--enable-shared --enable-threads=posix --enable-tls \
		--enable-__cxa_atexit --disable-symvers \
		--disable-libsanitizer --disable-libgomp \
		--disable-libquadmath --with-pkgversion="GX6605S ck610 port"
	make -j"$JOBS"
	make install
}

qemu() {
	cd "$SRC"
	if [ ! -d qemu-csky ]; then
		git init -q qemu-csky
		git -C qemu-csky fetch -q --depth 1 $QEMU_REPO $QEMU_COMMIT
		git -C qemu-csky checkout -q FETCH_HEAD
		git -C qemu-csky apply "$PATCHES/xuantie-qemu-8.0-csky-linux-user.patch"
	fi
	mkdir -p "$TOP/build-qemu" && cd "$TOP/build-qemu"
	"$SRC/qemu-csky/configure" --target-list=cskyv1-linux-user \
		--disable-system --disable-docs --disable-werror --prefix="$PREFIX"
	make -j"$JOBS"
	cp qemu-cskyv1 "$PREFIX/bin/qemu-cskyv1"
}

case ${1:-all} in
	all)	fetch; binutils; headers; gcc1; uclibc; gcc2 ;;
	fetch|binutils|headers|gcc1|uclibc|gcc2|qemu) $1 ;;
	*)	echo "usage: $0 [all|fetch|binutils|headers|gcc1|uclibc|gcc2|qemu]"; exit 1 ;;
esac
