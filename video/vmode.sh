#!/bin/sh
# Switch the running HDMI output between CEA modes (bring-up test for the
# DRM driver): VOUT (DVE) built-in timing code, pixel clock, HDMI PHY PLL,
# frame composer timing, AVI VIC and audio N/CTS. Values from the box's eCos
# (video-out 0x900DD1F8/0x900DB704, clock module 0x16 at 0x900AFD12).
#   vmode.sh 1080p60|1080p50|720p60|720p50 | measure
r() { devmem $((0x04f00000 + ($1 << 2))) 8; }
w() { devmem $((0x04f00000 + ($1 << 2))) 8 $2; }
m() { w $1 $(( ($(r $1) & ~$2) | $3 )); }
phyw() { w 0x3021 $1; w 0x3022 $(( $2 >> 8 )); w 0x3023 $(( $2 & 0xff )); w 0x3026 0x10; usleep 2000; }

measure() {
	# VPU scan line counter: [10:0] line; sample for ~0.2 s, keep the max
	max=0; i=0
	while [ $i -lt 400 ]; do
		l=$(( $(devmem 0x048000e4) & 0x7ff ))
		[ $l -gt $max ] && max=$l
		i=$((i + 1))
	done
	echo "VOUT_CTRL=$(devmem 0x04804000) CLKDIV=$(devmem 0x0030a024) max scan line $max"
}

case "$1" in
1080p60) CODE=0x0e; DIV=7;  HA=1920; HB=280; HD=88;  HW=44; VA=1080; VB=45; VD=4; VW=5; VIC=16 ;;
1080p50) CODE=0x2e; DIV=7;  HA=1920; HB=720; HD=528; HW=44; VA=1080; VB=45; VD=4; VW=5; VIC=31 ;;
720p60)  CODE=0x0d; DIV=15; HA=1280; HB=370; HD=110; HW=40; VA=720;  VB=30; VD=5; VW=5; VIC=4 ;;
720p50)  CODE=0x2d; DIV=15; HA=1280; HB=700; HD=440; HW=40; VA=720;  VB=30; VD=5; VW=5; VIC=19 ;;
measure) measure; exit 0 ;;
*) echo "usage: $0 1080p60|1080p50|720p60|720p50|measure"; exit 1 ;;
esac
# DVE line timing (the code only sets the active window and the vertical):
# +0x2c htotal - 1; +0x94 [23:16] hsync width / 2, [15:0] front porch * 8.
# +0x0c/44/48/88/98: vendor stack values per format (no effect on HDMI timing)
case "$CODE" in
0x0e|0x2e) D0C=0x0017683B; D44=0x0015E331; D48=0x0101F86B; D88=0x2B57; D98=0x00014460 ;;
*)         D0C=0x001F65FB; D44=0x00256331; D48=0x0101F62B; D88=0x274F; D98=0x0000BAE8 ;;
esac
# +0x98 [10:0] = vsync start line (vendor 720p 0x...AE7 is one line early: 4/5/21
# instead of CEA 5/5/20; HDMI mode then flashes), +0x8c = vsync width (lines).
# VOUT_CLK_CTRL (+0x70) [27:24]: vendor 4 for 1080p, 5 for 720p; [23:16] U-Boot's.
if [ $DIV = 7 ]; then K=4; else K=5; fi
HT=$((HA + HB - 1)); D94=$(( ((HW / 2) << 16) | (HD * 8) ))
CURR=0x06dc
if [ $DIV = 7 ]; then CPCE=0x00a0; GMP=0x000a; PIX=148500; else CPCE=0x0140; GMP=0x0005; PIX=74250; fi
if [ "$2" = 27 ]; then		# same timing at 27 MHz (for the FPGA sniffer)
	DIV=43; CPCE=0x01e0; CURR=0x091c; GMP=0x0000; PIX=27000
fi

w 0x1018 0x02				# FC_GCP: AV mute
# SoC: DVE timing code, pixel clock (1188 MHz / (DIV + 1), load strobe bit 7)
# (loader order: code with bit 31 clear, bits 17/18, then bit 31 = load)
v=$(( ($(devmem 0x04804000) & ~0x800000ff) | CODE ))
devmem 0x04804000 32 $v; devmem 0x04804000 32 $((v | 0x60000)); devmem 0x04804000 32 $((v | 0x80060000))
# VPU output clock ratio [23:16] (eCos sub_900C3054): 0x18 1080p, 0x30 720p/1080i
if [ $DIV = 7 ]; then R=0x18; else R=0x30; fi
f4=$(devmem 0x048000f4); devmem 0x048000f4 32 $(( (f4 & ~0xff0000) | (R << 16) ))
# pixel clock, eCos clock module 0x16 order: gate 0x30a170 bit 5, divider with
# load strobe bit 7, ungate, select bits 8-10 = 0, pulse bit 11 (video reset)
s=$(devmem 0x0030a170); devmem 0x0030a170 32 $((s & ~0x20))
c=$(( ($(devmem 0x0030a024) & ~0xbf) | 0x40 | DIV ))
devmem 0x0030a024 32 $c; devmem 0x0030a024 32 $((c | 0x80)); devmem 0x0030a024 32 $c
devmem 0x0030a170 32 $((s | 0x20))
c=$((c & ~0x700)); devmem 0x0030a024 32 $c
devmem 0x0030a024 32 $((c & ~0x800)); devmem 0x0030a024 32 $((c | 0x800))
# No resets: 0x30a000 bit 7 (loader "cold reset") resets the HDMI TX (loses
# U-Boot's CSC/AVI setup: pink picture), 0x30a00c bit 28 the SD path (SVPU).
devmem 0x04804004 32 0x5a
devmem 0x0480402c 32 $HT; devmem 0x04804094 32 $D94
devmem 0x0480400c 32 $D0C; devmem 0x04804044 32 $D44; devmem 0x04804048 32 $D48
devmem 0x04804088 32 $D88; devmem 0x04804098 32 $D98; devmem 0x0480408c 32 $VW
k=$(devmem 0x04804070); devmem 0x04804070 32 $(( (k & ~0x0f000000) | (K << 24) ))
# HDMI frame composer input timing
w 0x1001 $((HA & 0xff)); w 0x1002 $((HA >> 8))
w 0x1003 $((HB & 0xff)); w 0x1004 $((HB >> 8))
w 0x1005 $((VA & 0xff)); w 0x1006 $((VA >> 8))
w 0x1007 $VB
w 0x1008 $((HD & 0xff)); w 0x1009 $((HD >> 8))
w 0x100a $((HW & 0xff)); w 0x100b $((HW >> 8))
w 0x100c $VD; w 0x100d $VW
w 0x101c $VIC				# AVI: VIC
# HDMI PHY PLL for the pixel clock
m 0x3000 0x08 0x00; m 0x3000 0x10 0x10
w 0x4005 0x01; w 0x4005 0x00; w 0x4007 0x01
m 0x3001 0x20 0x20; w 0x3020 0x69; m 0x3001 0x20 0x00
phyw 0x1e 0x0070; phyw 0x13 0x0800; phyw 0x19 0x0006; phyw 0x17 0x0004
phyw 0x05 0x8000; phyw 0x06 $CPCE; phyw 0x10 $CURR; phyw 0x15 $GMP
phyw 0x09 0x8009; phyw 0x0e 0x0210
m 0x3000 0x04 0x04; m 0x3000 0x08 0x08; m 0x3000 0x10 0x00
i=0; while [ $(( $(r 0x3004) & 1 )) -eq 0 ] && [ $i -lt 100 ]; do usleep 10000; i=$((i + 1)); done
# audio clock regeneration at 48 kHz: N = 6144, CTS = pixel clock / 1000
w 0x3205 $(( 0x10 | (PIX >> 16) )); w 0x3204 $(( (PIX >> 8) & 0xff )); w 0x3203 $(( PIX & 0xff )); w 0x3200 0x00
w 0x1000 $(r 0x1000)			# latch the frame composer
usleep 50000
w 0x1018 0x01				# clear AV mute
echo "$1: PHY_STAT0=$(r 0x3004)"
measure
