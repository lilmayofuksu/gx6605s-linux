#!/bin/sh
# Recreate the patched Linux 6.12.122 tree for the GX6605S from the release
# tarball: the patches in patches/ (in order), the watchdog driver, then the
# DVB front end + demux driver and the AV2018 tuner (dvb/apply_dvb.sh).
#
#   prepare_kernel.sh [tarball] [dest-dir]
#   defaults: ~/mainline/linux-6.12.122.tar.xz -> ~/mainline/linux-6.12.122
#
# Patches 0002-0004 are debug aids (earlycon on the CK610, early memtest, a
# boot report of the inherited cache configuration). They are in the kernel
# running on the box; NODEBUG=1 leaves them out.
set -e
SRC=$(cd "$(dirname "$0")" && pwd)
TAR=${1:-$HOME/mainline/linux-6.12.122.tar.xz}
DEST=${2:-$HOME/mainline/linux-6.12.122}

if [ -e "$DEST" ]; then
	echo "$DEST exists; remove it or give another destination" >&2
	exit 1
fi
mkdir -p "$DEST"
tar -xJf "$TAR" -C "$DEST" --strip-components=1
cd "$DEST"

for p in "$SRC"/patches/*.patch; do
	case "$(basename "$p")" in
	*-DEBUG-*)
		if [ -n "$NODEBUG" ]; then
			echo "skip  $(basename "$p")"
			continue
		fi ;;
	esac
	echo "apply $(basename "$p")"
	patch -p1 -s --no-backup-if-mismatch < "$p"
done

# watchdog: /dev/watchdog and the restart handler (the SoC has no other reset)
cp "$SRC/wdt/gx6605s_wdt.c" drivers/watchdog/
awk '/^config GPIO_WATCHDOG$/ && !done {
	print "config GX6605S_WATCHDOG"
	print "\ttristate \"NationalChip GX6605S watchdog\""
	print "\tdepends on CSKY || COMPILE_TEST"
	print "\tdepends on HAS_IOMEM && OF"
	print "\tselect WATCHDOG_CORE"
	print "\thelp"
	print "\t  Watchdog timer of the NationalChip GX6605S set-top-box SoC; also"
	print "\t  provides the restart handler (the SoC has no other reset path)."
	print ""
	done = 1 }
	{ print }' drivers/watchdog/Kconfig > drivers/watchdog/Kconfig.new
mv drivers/watchdog/Kconfig.new drivers/watchdog/Kconfig
echo 'obj-$(CONFIG_GX6605S_WATCHDOG) += gx6605s_wdt.o' >> drivers/watchdog/Makefile
echo "added gx6605s_wdt"

# DVB-S/S2 front end + demux (gx6605s-dvb) and the AV2018 tuner (av201x)
sh "$SRC/dvb/apply_dvb.sh" "$DEST" "$SRC/dvb" >/dev/null
echo "added gx6605s-dvb + av201x"
echo "tree ready: $DEST"
