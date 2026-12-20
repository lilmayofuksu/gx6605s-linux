#!/bin/sh
# Change the HDMI pixel clock of the running 1080p output (same 2200x1125
# timing): 148 = 148.5 MHz (60 Hz), 74 = 74.25 MHz (30 Hz), 27 = 27 MHz
# (~11 Hz). For capture with receivers that can't take 1.485 Gbit/s per lane. Sequence as U-Boot's gx6605s_video.c:
# pixel clock = 1188 MHz / (N + 1) in CLOCK_DIV_CONFIG0[5:0] (7 = 148.5 MHz,
# 15 = 74.25 MHz), then the HDMI PHY PLL for the new clock over the PHY I2C.
#   hdmi_pixclk.sh 148|74|27
r() { devmem $((0x04f00000 + ($1 << 2))) 8; }
w() { devmem $((0x04f00000 + ($1 << 2))) 8 $2; }
m() { w $1 $(( ($(r $1) & ~$2) | $3 )); }		# reg mask value
phyw() {						# PHY I2C register write
	w 0x3021 $1; w 0x3022 $(( $2 >> 8 )); w 0x3023 $(( $2 & 0xff )); w 0x3026 0x10
	usleep 2000
}

case "$1" in
148)	N=7; CPCE=0x00a0; CURR=0x06dc; GMP=0x000a; CTS=148500 ;;
74)	N=15; CPCE=0x0140; CURR=0x06dc; GMP=0x0005; CTS=74250 ;;
27)	N=43; CPCE=0x01e0; CURR=0x091c; GMP=0x0000; CTS=27000 ;;
*)	echo "usage: $0 148|74|27"; exit 1 ;;
esac

# SoC pixel clock divider (load strobe = bit 7)
c=0x30a024
v=$(( ($(devmem $c) & ~0xbf) | 0x40 | N ))
devmem $c 32 $v; devmem $c 32 $((v | 0x80)); devmem $c 32 $v

# HDMI PHY: power down, reset, I2C slave 0x69, PLL, power up
m 0x3000 0x08 0x00		# TXPWRON off
m 0x3000 0x10 0x10		# PDDQ
w 0x4005 0x01; w 0x4005 0x00	# MC_PHYRSTZ pulse
w 0x4007 0x01			# MC_HEACPHY_RST
m 0x3001 0x20 0x20		# PHY_TST0 TSTCLR
w 0x3020 0x69
m 0x3001 0x20 0x00
phyw 0x1e 0x0070
phyw 0x13 0x0800
phyw 0x19 0x0006
phyw 0x17 0x0004
phyw 0x05 0x8000
phyw 0x06 $CPCE
phyw 0x10 $CURR
phyw 0x15 $GMP
phyw 0x09 0x8009
phyw 0x0e 0x0210
m 0x3000 0x04 0x04
m 0x3000 0x08 0x08
m 0x3000 0x10 0x00
i=0
while [ $(( $(r 0x3004) & 1 )) -eq 0 ] && [ $i -lt 100 ]; do usleep 10000; i=$((i + 1)); done
echo "PHY_STAT0=$(r 0x3004) after ${i}0 ms"

# audio clock regeneration for the new TMDS clock: N = 6144, manual CTS
w 0x3205 $(( 0x10 | (CTS >> 16) )); w 0x3204 $(( (CTS >> 8) & 0xff )); w 0x3203 $(( CTS & 0xff ))
w 0x3200 0x00
echo "pixel clock divider $N, CTS $CTS"
