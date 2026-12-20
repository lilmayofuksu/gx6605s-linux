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

# M2M crypto engine: DES/3DES ECB/CBC skciphers (gx6605s-mtc)
cp "$SRC/mtc/gx6605s-mtc.c" drivers/crypto/
awk '/^endif # CRYPTO_HW$/ && !done {
	print "config CRYPTO_DEV_GX6605S_MTC"
	print "\ttristate \"NationalChip GX6605S DES/3DES engine\""
	print "\tdepends on CSKY || COMPILE_TEST"
	print "\tdepends on HAS_IOMEM && HAS_DMA && OF"
	print "\tselect CRYPTO_SKCIPHER"
	print "\tselect CRYPTO_ENGINE"
	print "\tselect CRYPTO_LIB_DES"
	print "\thelp"
	print "\t  DES and Triple DES (ECB and CBC) on the M2M crypto engine of the"
	print "\t  NationalChip GX6605S set-top-box SoC."
	print ""
	done = 1 }
	{ print }' drivers/crypto/Kconfig > drivers/crypto/Kconfig.new
mv drivers/crypto/Kconfig.new drivers/crypto/Kconfig
echo 'obj-$(CONFIG_CRYPTO_DEV_GX6605S_MTC) += gx6605s-mtc.o' >> drivers/crypto/Makefile
echo "added gx6605s-mtc"

# front panel: FD650 4-digit LED display on bit-banged GPIOs (auxdisplay)
cp "$SRC/panel/fd650.c" drivers/auxdisplay/
awk '/^endif # AUXDISPLAY$/ && !done {
	print "config FD650"
	print "\ttristate \"FD650 4-digit 7-segment LED controller (bit-banged GPIO)\""
	print "\tdepends on GPIOLIB || COMPILE_TEST"
	print "\tselect LINEDISP"
	print "\tselect NEW_LEDS"
	print "\tselect LEDS_CLASS"
	print "\thelp"
	print "\t  FD650 (TM1650-like) LED controller on two GPIOs, as on the front"
	print "\t  panel of NationalChip GX6605S set-top boxes: the digits as a line"
	print "\t  display, decimal points as LEDs."
	print ""
	done = 1 }
	{ print }' drivers/auxdisplay/Kconfig > drivers/auxdisplay/Kconfig.new
mv drivers/auxdisplay/Kconfig.new drivers/auxdisplay/Kconfig
echo 'obj-$(CONFIG_FD650) += fd650.o' >> drivers/auxdisplay/Makefile
echo "added fd650"

# IR receiver: rc-core raw driver
cp "$SRC/ir/gx6605s-ir.c" drivers/media/rc/
awk '/^endif #RC_DEVICES$/ && !done {
	print "config IR_GX6605S"
	print "\ttristate \"NationalChip GX6605S IR receiver\""
	print "\tdepends on CSKY || COMPILE_TEST"
	print "\tdepends on OF"
	print "\thelp"
	print "\t  The infrared receiver block of NationalChip GX6605S set-top"
	print "\t  box SoCs, as a raw pulse/space source for the IR decoders."
	print ""
	done = 1 }
	{ print }' drivers/media/rc/Kconfig > drivers/media/rc/Kconfig.new
mv drivers/media/rc/Kconfig.new drivers/media/rc/Kconfig
echo 'obj-$(CONFIG_IR_GX6605S) += gx6605s-ir.o' >> drivers/media/rc/Makefile
echo "added gx6605s-ir"

# SPI controller of the boot flash (U-Boot updates and its environment)
cp "$SRC/spi/spi-gx6605s.c" drivers/spi/
awk '/^config SPI_GXP$/ && !done {
	print "config SPI_GX6605S"
	print "\ttristate \"NationalChip GX6605S SPI controller\""
	print "\tdepends on CSKY || COMPILE_TEST"
	print "\tdepends on HAS_IOMEM && OF"
	print "\thelp"
	print "\t  The SPI controller of NationalChip GX6605S set-top-box SoCs,"
	print "\t  which holds the boot flash."
	print ""
	done = 1 }
	{ print }' drivers/spi/Kconfig > drivers/spi/Kconfig.new
mv drivers/spi/Kconfig.new drivers/spi/Kconfig
echo 'obj-$(CONFIG_SPI_GX6605S) += spi-gx6605s.o' >> drivers/spi/Makefile
echo "added spi-gx6605s"
# DVB-S/S2 front end + demux (gx6605s-dvb) and the AV2018 tuner (av201x)
sh "$SRC/dvb/apply_dvb.sh" "$DEST" "$SRC/dvb" >/dev/null
echo "added gx6605s-dvb + av201x"
# video decoder: V4L2 stateful decoder for the Chips&Media BODA core
# (after the DVB part: that one creates nationalchip/Kconfig and Makefile)
mkdir -p drivers/media/platform/nationalchip
cp "$SRC/vdec/gx6605s-vdec.c" drivers/media/platform/nationalchip/
cat >> drivers/media/platform/nationalchip/Kconfig <<'EOF'

config VIDEO_GX6605S_VDEC
	tristate "NationalChip GX6605S video decoder"
	depends on V4L_MEM2MEM_DRIVERS
	depends on VIDEO_DEV && OF
	depends on CSKY || COMPILE_TEST
	select V4L2_MEM2MEM_DEV
	select VIDEOBUF2_DMA_CONTIG
	select VIDEOBUF2_VMALLOC
	help
	  The Chips&Media BODA video decoder of NationalChip GX6605S
	  set-top box SoCs, as a V4L2 stateful decoder (MPEG-2, H.264).
EOF
echo 'obj-$(CONFIG_VIDEO_GX6605S_VDEC) += gx6605s-vdec.o' >> drivers/media/platform/nationalchip/Makefile
echo "added gx6605s-vdec"

# audio: ASoC I2S playback (CPU DAI + PCM); the HDMI side is dw-hdmi's
# hdmi-codec (see display below), joined by simple-audio-card in the dts
mkdir -p sound/soc/nationalchip
cp "$SRC/audio/gx6605s-i2s.c" "$SRC/audio/gx6605s-adec.c" "$SRC/audio/gx6605s-adec.h" \
	"$SRC/audio/gx6605s-offload.h" sound/soc/nationalchip/
cat > sound/soc/nationalchip/Kconfig <<'EOF'
# SPDX-License-Identifier: GPL-2.0-only
menu "NationalChip"

config SND_SOC_GX6605S_I2S
	tristate "NationalChip GX6605S I2S playback"
	depends on OF && HAS_DMA
	help
	  ASoC CPU DAI and PCM for the I2S play block of NationalChip
	  GX6605S set-top box SoCs. It feeds the SoC's HDMI transmitter.

config SND_SOC_GX6605S_ADEC
	tristate "NationalChip GX6605S audio decoder"
	depends on OF && HAS_DMA && SND_SOC_GX6605S_I2S
	select SND_COMPRESS_OFFLOAD
	help
	  The audio decoder of NationalChip GX6605S set-top box SoCs: an
	  OpenRISC (OR1200) MCU running vendor codec firmware. MPEG audio
	  (MP1/MP2/MP3), AC-3, E-AC-3 or AAC in, PCM out, through
	  /dev/gxadec, or as an ALSA compress-offload device whose output
	  the I2S block plays straight to HDMI.

endmenu
EOF
cat > sound/soc/nationalchip/Makefile <<'EOF'
# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_SND_SOC_GX6605S_I2S) += snd-soc-gx6605s-i2s.o
snd-soc-gx6605s-i2s-y := gx6605s-i2s.o
obj-$(CONFIG_SND_SOC_GX6605S_ADEC) += gx6605s-adec.o
EOF
sed -i 's|^source "sound/soc/mxs/Kconfig"|&\nsource "sound/soc/nationalchip/Kconfig"|' sound/soc/Kconfig
sed -i 's|^obj-$(CONFIG_SND_SOC)\t+= mxs/|&\nobj-$(CONFIG_SND_SOC)\t+= nationalchip/|' sound/soc/Makefile
echo "added gx6605s-i2s + gx6605s-adec"

# display: DRM/KMS driver (VPU OSD plane + DVE CRTC) with the mainline
# dw-hdmi bridge; dw-hdmi's own I2S audio replaces gx6605s-hdmi-audio
mkdir -p drivers/gpu/drm/nationalchip
cp "$SRC/drm/gx6605s_drm.c" drivers/gpu/drm/nationalchip/
cat > drivers/gpu/drm/nationalchip/Kconfig <<'EOF'
# SPDX-License-Identifier: GPL-2.0-only
config DRM_GX6605S
	tristate "NationalChip GX6605S display"
	depends on DRM && OF && COMMON_CLK
	select DRM_KMS_HELPER
	select DRM_GEM_DMA_HELPER
	select DRM_DW_HDMI
	select REGMAP_MMIO
	help
	  KMS driver for the NationalChip GX6605S: VPU OSD layer and DVE
	  timing generator, with the SoC's DesignWare HDMI transmitter
	  (1080p60/50, 720p60/50).
EOF
echo 'obj-$(CONFIG_DRM_GX6605S) += gx6605s_drm.o' > drivers/gpu/drm/nationalchip/Makefile
sed -i 's|^source "drivers/gpu/drm/tiny/Kconfig"|source "drivers/gpu/drm/nationalchip/Kconfig"\n&|' drivers/gpu/drm/Kconfig
echo 'obj-$(CONFIG_DRM_GX6605S) += nationalchip/' >> drivers/gpu/drm/Makefile
echo "added gx6605s-drm"

echo "tree ready: $DEST"
