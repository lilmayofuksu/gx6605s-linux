#!/bin/sh
# Build Linux 6.12 LTS for the GX6605S (C-SKY CK610 / ABIv1).
# Toolchain: NationalChip csky-linux-uclibc 6.3.0 abiv1 (gxtools PPA), the
# newest ABIv1 compiler we have; 6.12 is the newest LTS that accepts GCC < 8.
set -e
K=$HOME/mainline/linux-6.12.122
O=$HOME/mainline/build
SRC=$HOME/mainline/src			# dts + mkuimage.py
OUT=$HOME/serve				# served over HTTP to the box
MAKE="make -C $K O=$O ARCH=csky CROSS_COMPILE=$HOME/gxtools_ck610/bin/csky-linux-"

mkdir -p $O $OUT
if [ ! -f $O/.config ] || [ "$1" = "config" ]; then
	$MAKE defconfig
	$K/scripts/config --file $O/.config \
		--disable CPU_CK807 --enable CPU_CK610 \
		--set-val DRAM_BASE 0x10000000 \
		--enable CSKY_APB_INTC \
		--enable SERIAL_8250 --enable SERIAL_8250_CONSOLE \
		--enable SERIAL_OF_PLATFORM --enable SERIAL_EARLYCON \
		--enable USB_SUPPORT --enable USB \
		--enable USB_EHCI_HCD --enable USB_EHCI_HCD_PLATFORM \
		--enable USB_OHCI_HCD --enable USB_OHCI_HCD_PLATFORM \
		--enable SCSI --enable BLK_DEV_SD --enable USB_STORAGE \
		--enable NETDEVICES --enable USB_NET_DRIVERS --enable USB_RTL8152 \
		--enable GPIOLIB --enable GPIO_GENERIC_PLATFORM \
		--enable INPUT_KEYBOARD --enable KEYBOARD_GPIO_POLLED \
		--enable NEW_LEDS --enable LEDS_CLASS --enable LEDS_GPIO \
		--enable LEDS_TRIGGERS --enable LEDS_TRIGGER_HEARTBEAT \
		--enable LEDS_TRIGGER_TIMER --enable LEDS_TRIGGER_DEFAULT_ON \
		--enable KERNEL_GZIP \
		--enable EXT4_FS --enable VFAT_FS --enable DEVTMPFS --enable DEVTMPFS_MOUNT \
		--enable BLK_DEV_INITRD --set-str INITRAMFS_SOURCE "$SRC/initramfs.list"
	$MAKE olddefconfig
fi

$MAKE -j"$(nproc)" Image 2>&1 | tee $O/build.log | grep -E 'error|Error|warning: (implicit|unused)' | head -40 || true
test -f $O/arch/csky/boot/Image

START=$(${HOME}/gxtools_ck610/bin/csky-linux-nm $O/vmlinux | awk '$NF == "_start" {print $1}')
gzip -9 -n -c $O/arch/csky/boot/Image > $O/Image.gz
python3 $SRC/mkuimage.py $O/Image.gz $START "Linux-6.12.122" $OUT/ml.img
dtc -I dts -O dtb -o $OUT/ml.dtb $SRC/gx6605s.dts
ls -la $O/arch/csky/boot/Image $OUT/ml.img $OUT/ml.dtb
md5sum $OUT/ml.img $OUT/ml.dtb
