#!/bin/sh
# Turn an aports checkout (upstream c175f7a1, 2026-12-19) into the cskyv1
# port: the APKBUILD and bootstrap changes from aports-cskyv1.patch, plus the
# GCC, musl and binutils patches from ../toolchain/patches (APKBUILD
# checksums are of these same files).
#   alpine/apply-aports.sh ~/alpine/home/aports
set -e
A=${1:?usage: $0 <aports checkout>}
here=$(cd "$(dirname "$0")" && pwd)
P=$here/../toolchain/patches

git -C "$A" apply --whitespace=nowarn "$here/aports-cskyv1.patch"
for p in "$P"/gcc-16.2.0-00*.patch; do
	n=$(basename "$p")
	cp "$p" "$A/main/gcc/cskyv1-${n#gcc-16.2.0-}"
done
cp "$P/musl-1.2.6-csky-abiv1.patch" "$A/main/musl/"
cp "$P/binutils-2.47-csky-v1-eh-frame-pcrel.patch" "$A/main/binutils/csky-v1-eh-frame-pcrel.patch"
cp "$P/binutils-2.47-csky-pie-relative.patch" "$A/main/binutils/csky-pie-relative.patch"
# csky-static-pie.patch is in aports-cskyv1.patch: the 2.47 one has other
# line offsets
