#!/bin/sh
# Add the GX6605S DVB front end (gx6605s-dvb + av201x tuner) to a 6.12 tree.
# usage: apply_dvb.sh <kernel-tree> <dir-with-sources>
set -e
K=$1; S=$2
cd "$K"

cp "$S/av201x.c" "$S/av201x.h" "$S/av201x_priv.h" drivers/media/tuners/
mkdir -p drivers/media/platform/nationalchip
cp "$S/gx6605s-dvb.c" drivers/media/platform/nationalchip/

if ! grep -q MEDIA_TUNER_AV201X drivers/media/tuners/Kconfig; then
	awk '/^config MEDIA_TUNER_TDA18250$/ && !done {
		print "config MEDIA_TUNER_AV201X"
		print "\ttristate \"Airoha Technology AV201x silicon tuner\""
		print "\tdepends on MEDIA_SUPPORT && I2C"
		print "\tdefault m if !MEDIA_SUBDRV_AUTOSELECT"
		print "\thelp"
		print "\t  Airoha Technology AV2011/AV2012/AV2018 satellite silicon tuners."
		print ""
		done = 1 }
		{ print }' drivers/media/tuners/Kconfig > /tmp/k && mv /tmp/k drivers/media/tuners/Kconfig
	echo 'obj-$(CONFIG_MEDIA_TUNER_AV201X) += av201x.o' >> drivers/media/tuners/Makefile
fi

cat > drivers/media/platform/nationalchip/Kconfig <<'EOF'
# SPDX-License-Identifier: GPL-2.0-only

comment "NationalChip media platform drivers"

config DVB_GX6605S
	tristate "NationalChip GX6605S satellite front end"
	depends on DVB_PLATFORM_DRIVERS
	depends on DVB_CORE && I2C && OF
	depends on CSKY || COMPILE_TEST
	select MEDIA_TUNER_AV201X if MEDIA_SUBDRV_AUTOSELECT
	help
	  The DVB-S/S2 demodulator built into the NationalChip GX6605S
	  set-top-box SoC, with an Airoha AV2018 tuner on an SoC I2C bus.
EOF
cat > drivers/media/platform/nationalchip/Makefile <<'EOF'
# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_DVB_GX6605S) += gx6605s-dvb.o
EOF
grep -q nationalchip drivers/media/platform/Kconfig ||
	sed -i 's|^source "drivers/media/platform/microchip/Kconfig"|source "drivers/media/platform/microchip/Kconfig"\nsource "drivers/media/platform/nationalchip/Kconfig"|' drivers/media/platform/Kconfig
grep -q nationalchip drivers/media/platform/Makefile ||
	sed -i 's|^obj-y += microchip/|obj-y += microchip/\nobj-y += nationalchip/|' drivers/media/platform/Makefile
grep -n nationalchip drivers/media/platform/Kconfig drivers/media/platform/Makefile
grep -n AV201X drivers/media/tuners/Kconfig drivers/media/tuners/Makefile
