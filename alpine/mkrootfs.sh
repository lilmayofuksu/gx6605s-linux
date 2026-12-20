#!/bin/sh
# Build the Alpine cskyv1 root file system for the GX6605S from the local
# repositories (main, community, gx6605s): alpine-base + gx6605s-base (the
# kernel, firmware, box tools and board services; its post-install script
# sets up consoles, watchdog and runlevels) + minisatip + tinyalsa.
# Runs in the alpine-abuild-cskyv1 container (abrun); package scripts and the
# chroot steps run cskyv1 binaries through binfmt (static QEMU, F flag).
# Output: $R (~/rootfs-cskyv1) and ~/alpine-rootfs.tar.gz
#   abrun env REPO_URL=http://<build machine>:<port>/alpine sh mkrootfs.sh
# REPO_URL: the package repositories as the box reaches them (written to its
# /etc/apk/repositories as $REPO_URL/main etc.)
set -e
R=${R:-$HOME/rootfs-cskyv1}
P=$HOME/packages
: "${REPO_URL:?set REPO_URL to the repositories URL the box will use}"

sudo rm -rf $R
sudo mkdir -p $R/etc/apk/keys $R/dev
sudo cp $HOME/.config/abuild/*.rsa.pub $R/etc/apk/keys/
# device nodes for the package scripts and chroot steps (removed again; the
# box mounts devtmpfs on /dev)
sudo mknod -m 666 $R/dev/null c 1 3
sudo mknod -m 666 $R/dev/zero c 1 5
sudo mknod -m 666 $R/dev/random c 1 8
sudo mknod -m 666 $R/dev/urandom c 1 9

sudo apk add --root $R --arch cskyv1 --initdb --no-cache \
	--repository $P/main --repository $P/community --repository $P/gx6605s \
	alpine-base gx6605s-base minisatip minisatip-openrc tinyalsa ca-certificates-bundle

printf '%s/main\n%s/community\n%s/gx6605s\n' $REPO_URL $REPO_URL $REPO_URL |
	sudo tee $R/etc/apk/repositories >/dev/null
echo gx6605s | sudo tee $R/etc/hostname >/dev/null
printf '127.0.0.1\tgx6605s localhost localhost.localdomain\n::1\t\tlocalhost localhost.localdomain\n' |
	sudo tee $R/etc/hosts >/dev/null
echo 'root:1' | sudo chroot $R chpasswd
sudo chroot $R ssh-keygen -A

sudo rm -f $R/dev/null $R/dev/zero $R/dev/random $R/dev/urandom
sudo tar -C $R -czf $HOME/alpine-rootfs.tar.gz .
ls -la $HOME/alpine-rootfs.tar.gz
sudo du -sh $R
sudo chroot $R apk info | wc -l
ls $R/etc/runlevels/*
