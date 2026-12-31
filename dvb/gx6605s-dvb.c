// SPDX-License-Identifier: GPL-2.0
/*
 * NationalChip GX6605S satellite front end: the SoC's internal GX1133-class
 * DVB-S/S2 demodulator plus an external tuner (Airoha AV2018 on the board
 * this was written for).
 *
 * The demodulator is the GX1133 core built into the SoC ("chip type 0x3211"
 * in the vendor firmware). It is not on I2C: its byte registers sit in 32-bit
 * slots of an MMIO window,
 *	reg(page, r) = base + (((page << 8) | r) << 2)
 * with page 0xF2 = the demodulator proper (same map as the stand-alone
 * GX1131/1132/1133; regs 0..2 read the chip ID 04 4c 80) and page 0xFF = a
 * small top/glue page (0xC2 bits 0-1 = TS output disable).
 *
 * Sequences follow the vendor gx113x.c (demod_20130826) and, where the
 * internal core differs, the stock eCos firmware's 0x3211 branches:
 *  - chip init: cool reset, ADC enable through SoC register 0x30A200, blind
 *    search off, equaliser/clock-out config, standby off, hot reset; no PLL
 *    programming and no init table (the external-chip PLL regs are unused);
 *  - the demodulator clocks come from SoC dividers in 0x30A178 (load strobes
 *    in 0x30A170) and are only reprogrammed when switching to and from the
 *    low-symbol-rate mode (< 1600 kS/s), together with the DiSEqC 22 kHz
 *    divider (regs 0x11/0x12);
 *  - 13/18 V select = DISEQC_MODE bit 6 (set = 18 V on this board),
 *    22 kHz/DiSEqC in DISEQC_MODE[2:0]; LNB supply on/off = a GPIO
 *    (lnb-power-gpios; GPIO 10 on the Redline G50);
 *  - 2-5 MS/s carriers are acquired with the tuner 3 MHz off centre; the
 *    sign of that offset depends on the board (nationalchip,iq-swap);
 *  - a lock is only reported when the carrier found matches the requested
 *    symbol rate and frequency (the search can lock a neighbour);
 *  - blind scan: sysfs "blindscan" runs one vendor search window and lists
 *    the carriers found (the DVB API has no blind-scan call).
 * Validated on Türksat 42E: every Ku transponder whose beam covers the dish
 * locks (DVB-S QPSK, DVB-S2 8PSK, 4.4-30 MS/s).
 */
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/int_log.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#include <media/dmxdev.h>
#include <media/dvb_demux.h>
#include <media/dvb_frontend.h>
#include <media/dvbdev.h>

#include "../../tuners/av201x.h"

DVB_DEFINE_MOD_OPT_ADAPTER_NR(adapter_nr);

/* demodulator page 0xF2 */
#define GX_CHIP_ID_H		0x00
#define GX_CHIP_ID_L		0x01
#define GX_CHIP_VERSION		0x02
#define GX_STBY_TSTRI		0x04
#define GX_PLL_ADC_RD		0x05
#define GX_I2C_REPEAT		0x06
#define GX_DISEQC_MODE		0x10
#define GX_DISEQC_RATIO_L	0x11
#define GX_DISEQC_RATIO_H	0x12
#define GX_DISEQC_RD_INT	0x16
#define GX_DISEQC_INS1		0x20
#define GX_RST			0x30
#define GX_ALL_OK		0x31
#define GX_MODULE_RST		0x34
#define GX_CLK_OK_SEL		0x35
#define GX_AUTO_RST		0x36
#define GX_AGC_CTRL_OUT_L	0x42
#define GX_AGC_CTRL_OUT_H	0x43
#define GX_SNR_DET_N_TIM_H	0x4B
#define GX_BCS_RST		0x56
#define GX_BCS_OUT_ADDR		0x58	/* [4:0] selects which found carrier 0x5A-0x5F show */
#define GX_VID_SIG_NUM		0x59	/* [4:0] carriers found by the blind search */
#define GX_BCS_FC_OFFSET_L	0x5A	/* found carrier vs tuner centre, kHz */
#define GX_BCS_FC_OFFSET_H	0x5B
#define GX_BCS_FS_L		0x5C	/* found symbol rate, kS/s */
#define GX_BCS_FS_H		0x5D
#define GX_BCS_SIG_POW		0x5F	/* [7:5] found carrier power class */
#define GX_SYMBOL_L		0x73
#define GX_SYMBOL_H		0x74
#define GX_FC_OFFSET_L		0x75
#define GX_FC_OFFSET_H		0x76
#define GX_TIM_LOOP_BW		0x79
#define GX_BW_PHASE_SEL		0x88
#define GX_FB_FSCAN		0x89
#define GX_FREQ_BACK_L		0x8C	/* carrier loop residual, fs/65536 units */
#define GX_FREQ_BACK_H		0x8D
#define GX_EQU_CTL		0x91
#define GX_SNR_DET_N_FINE_L	0x92
#define GX_SNR_DET_N_FINE_H	0x93
#define GX_ERR_OUT_0		0xD1
#define GX_PLS			0xE1	/* DVB-S2 PL header: [6] pilots, [4:0] MODCOD */
#define GX_CRC_ERR_SUM_L	0xEC
#define GX_CRC_ERR_SUM_H	0xED
#define GX_MODU_MODE		0xEE	/* [7:6] 0 DVB-S, 1 DSS, 2/3 DVB-S2; [2:0] DVB-S FEC */
#define GX_S2_MODE_CODE		0xEF
#define GX_MATYPE1		0xF0	/* BBHeader MATYPE-1: [5] SIS, [1:0] roll-off */
#define GX_MATYPE2		0xF1	/* ISI for multistream */

/* GX_ALL_OK lock bits */
#define LOCK_AGC		0x01
#define LOCK_BCS		0x03
#define LOCK_TIM		0x05
#define LOCK_CRL		0x15
#define LOCK_EQU		0x35
#define LOCK_FEC		0x75

/* top page 0xFF */
#define GX_TOP_TS_CTRL		0xC2	/* bits 0-1 set = TS output disabled */

#define GX_PAGE_DEMOD		0xF2
#define GX_PAGE_TOP		0xFF
#define GX_REG(page, r)		((((page) << 8) | (r)) << 2)

/* SoC clock/config registers, offsets from 0x0030A170 */
#define CFG_CLK_LOAD		0x00	/* 0x30A170 */
#define CFG_DEMOD_CLK		0x08	/* 0x30A178 */
#define CFG_DEMOD_ADC		0x90	/* 0x30A200 */

#define GX_LSR_THRESHOLD	1600	/* kS/s; below = low-symbol-rate mode */

enum { GX_CARRIER_UNCHECKED, GX_CARRIER_OK, GX_CARRIER_WRONG };

/*
 * Demux feeds/filters: 32 hardware PID slots, the rest filtered in
 * software from the whole TS. 128 = minisatip's PIDs per stream (a SAT>IP
 * client reading every PMT of a 94-service mux needed more than 64).
 */
#define GX_DMX_FEEDS		128

struct gx6605s_dvb {
	struct device *dev;
	void __iomem *demod;
	void __iomem *cfg;
	struct i2c_adapter *tuner_i2c;
	struct gpio_desc *lnb_power;
	bool polarity_inverted;
	bool iq_swap;

	struct dvb_adapter adapter;
	struct dvb_frontend fe;
	struct av201x_config tuner_cfg;

	bool inited;
	bool lsr;		/* low-symbol-rate clocks active */
	bool locked;		/* post-lock steps done for the current tune */
	u32 srate;		/* kS/s of the current tune */
	u32 freq;		/* kHz requested for the current tune */
	s32 tune_shift;		/* kHz the tuner sits above the requested frequency */
	u8 carrier;		/* GX_CARRIER_*: is the FEC lock on the requested carrier? */

	/*
	 * fe_lock keeps the frontend thread (tune/read_status/get_frontend)
	 * off the demodulator while a blind-scan window runs from sysfs;
	 * scan_mode makes them report nothing until the next real tune.
	 */
	struct mutex fe_lock;
	bool scan_mode;
	u32 bs_fc, bs_win;	/* last blind-scan window: centre kHz, width kS/s */
	int bs_n;
	struct {
		u32 freq;	/* kHz */
		u16 srate;	/* kS/s */
		u8 pow;		/* BCS_SIG_POW */
	} bs_res[32];

	/* transport demux: hardware PID slots -> TS-write DMA ring -> dvb_demux */
	void __iomem *dmx;
	struct dvb_demux demux;
	struct dmxdev dmxdev;
	struct dmx_frontend fe_hw, fe_mem;
	u8 *ring;
	dma_addr_t ring_dma;
	u32 ring_rp;
	struct mutex dmx_lock;		/* slot table + users */
	u16 slot_pid[32];
	u16 slot_refs[32];
	int dmx_users;
	int full_users;			/* feeds that need the whole TS written */
	DECLARE_BITMAP(soft_feeds, GX_DMX_FEEDS); /* feeds filtered in software only */
	struct delayed_work dmx_work;
	unsigned long dmx_last;		/* jiffies of the previous worker run */
	u64 dmx_packets;
	u32 dmx_overflows;
	int dmx_irq;			/* <= 0: poll */
};

static u8 gx_rd(struct gx6605s_dvb *gx, u8 reg)
{
	return readl(gx->demod + GX_REG(GX_PAGE_DEMOD, reg)) & 0xff;
}

static void gx_wr(struct gx6605s_dvb *gx, u8 reg, u8 val)
{
	writel(val, gx->demod + GX_REG(GX_PAGE_DEMOD, reg));
}

/* the vendor GX113x_REG_OR: reg = (reg & mask) | val */
static void gx_rmw(struct gx6605s_dvb *gx, u8 reg, u8 mask, u8 val)
{
	gx_wr(gx, reg, (gx_rd(gx, reg) & mask) | val);
}

static void gx_top_rmw(struct gx6605s_dvb *gx, u8 reg, u8 mask, u8 val)
{
	void __iomem *a = gx->demod + GX_REG(GX_PAGE_TOP, reg);

	writel((readl(a) & mask) | val, a);
}

static void gx_top_wr(struct gx6605s_dvb *gx, u8 reg, u8 val)
{
	writel(val, gx->demod + GX_REG(GX_PAGE_TOP, reg));
}

static void cfg_clr(struct gx6605s_dvb *gx, u32 off, u32 bits)
{
	writel(readl(gx->cfg + off) & ~bits, gx->cfg + off);
}

static void cfg_set(struct gx6605s_dvb *gx, u32 off, u32 bits)
{
	writel(readl(gx->cfg + off) | bits, gx->cfg + off);
}

static void cfg_field(struct gx6605s_dvb *gx, u32 off, u32 mask, u32 val)
{
	writel((readl(gx->cfg + off) & ~mask) | val, gx->cfg + off);
}

static void gx_hot_reset(struct gx6605s_dvb *gx)
{
	gx_rmw(gx, GX_RST, 0xff, 0x01);
}

static void gx_cool_reset(struct gx6605s_dvb *gx)
{
	gx_rmw(gx, GX_RST, 0xff, 0x02);
}

static void gx_ts_output(struct gx6605s_dvb *gx, bool on)
{
	gx_top_rmw(gx, GX_TOP_TS_CTRL, 0xfc, on ? 0x00 : 0x03);
}

/* stock firmware adc_init, 0x3211 branch */
static void gx_adc_init(struct gx6605s_dvb *gx)
{
	cfg_clr(gx, CFG_DEMOD_ADC, BIT(18) | BIT(19));
	cfg_clr(gx, CFG_DEMOD_ADC, BIT(29));
	cfg_set(gx, CFG_DEMOD_ADC, BIT(29));
	cfg_set(gx, CFG_DEMOD_ADC, BIT(18) | BIT(19));
}

/*
 * Stock firmware lowsymbolrate_switch, 0x3211 branch. Three 6-bit divider
 * fields in 0x30A178, each latched by toggling its strobe bits, with an
 * enable bit per field in 0x30A170. Normal mode = dividers 9/9/4, low
 * symbol rate = 19/19/9 (half the clock), plus the matching 22 kHz divider.
 */
static void gx_clock_switch(struct gx6605s_dvb *gx, bool lsr)
{
	u32 f1 = lsr ? 0x13 : 0x09, f2 = lsr ? 0x13 : 0x09, f3 = lsr ? 0x09 : 0x04;

	cfg_clr(gx, CFG_DEMOD_CLK, BIT(12));
	cfg_set(gx, CFG_DEMOD_CLK, BIT(12));
	cfg_field(gx, CFG_DEMOD_CLK, GENMASK(9, 4), f1 << 4);
	cfg_clr(gx, CFG_DEMOD_CLK, BIT(11));
	cfg_set(gx, CFG_DEMOD_CLK, BIT(11));
	cfg_set(gx, CFG_CLK_LOAD, BIT(30));

	cfg_clr(gx, CFG_DEMOD_CLK, BIT(21));
	cfg_set(gx, CFG_DEMOD_CLK, BIT(21));
	cfg_field(gx, CFG_DEMOD_CLK, GENMASK(18, 13), f2 << 13);
	cfg_clr(gx, CFG_DEMOD_CLK, BIT(20));
	cfg_set(gx, CFG_DEMOD_CLK, BIT(20));
	cfg_set(gx, CFG_CLK_LOAD, BIT(29));

	cfg_clr(gx, CFG_DEMOD_CLK, BIT(30));
	cfg_set(gx, CFG_DEMOD_CLK, BIT(30));
	cfg_field(gx, CFG_DEMOD_CLK, GENMASK(27, 22), f3 << 22);
	cfg_clr(gx, CFG_DEMOD_CLK, BIT(29));
	cfg_set(gx, CFG_DEMOD_CLK, BIT(29));
	cfg_set(gx, CFG_CLK_LOAD, BIT(27));

	/* 22 kHz divider: 0x2A3 (59.4 MHz / 88) or 0x546 (118.8 MHz / 88) */
	gx_wr(gx, GX_DISEQC_RATIO_L, lsr ? 0xA3 : 0x46);
	gx_rmw(gx, GX_DISEQC_RATIO_H, 0xf8, lsr ? 0x02 : 0x05);

	gx_adc_init(gx);
	gx_hot_reset(gx);
	dev_dbg(gx->dev, "%s clocks, 0x30A178 = %08x\n", lsr ? "low-symbol-rate" : "normal",
		readl(gx->cfg + CFG_DEMOD_CLK));
}

static void gx_blind_search_mode(struct gx6605s_dvb *gx, bool on)
{
	if (!on) {
		gx_rmw(gx, GX_BCS_RST, 0xff, 0x81);
		gx_rmw(gx, GX_PLL_ADC_RD, 0xf7, 0x00);
		gx_rmw(gx, GX_AUTO_RST, 0xbf, 0x00);
	} else {
		gx_rmw(gx, GX_BCS_RST, 0x7e, 0x01);
		gx_rmw(gx, GX_PLL_ADC_RD, 0xff, 0x08);
		gx_rmw(gx, GX_AUTO_RST, 0xff, 0x40);
	}
}

/* symbol rate in kS/s; the stock firmware offsets the centre by 3 MHz
 * for 2000..4999 kS/s */
static void gx_set_srate(struct gx6605s_dvb *gx, u32 srate)
{
	int shift = (srate >= 2000 && srate < 5000) ? 3000 : 0;

	if (gx->iq_swap)
		shift = -shift;
	gx_wr(gx, GX_SYMBOL_H, (srate >> 8) & 0xff);
	gx_wr(gx, GX_SYMBOL_L, srate & 0xff);
	gx_wr(gx, GX_FC_OFFSET_H, ((u16)shift >> 8) & 0xff);
	gx_wr(gx, GX_FC_OFFSET_L, (u16)shift & 0xff);
}

static s32 gx_rd_s16(struct gx6605s_dvb *gx, u8 reg_h, u8 reg_l)
{
	return (s16)((gx_rd(gx, reg_h) << 8) | gx_rd(gx, reg_l));
}

/* stock GX3211 driver, sub_900A71C4: demodulator register defaults */
static const u8 gx3211_regs[][2] = {
	{ 0xA0, 0x2C }, { 0xA1, 0x3F }, { 0xA2, 0x3C }, { 0xA5, 0x00 }, { 0xA7, 0x00 },
	{ 0xA8, 0x00 }, { 0xB0, 0x18 }, { 0xB3, 0x00 }, { 0xB4, 0x0A }, { 0xC0, 0x01 },
	{ 0xC1, 0x18 }, { 0xC2, 0x0F }, { 0xC3, 0x0B }, { 0xC4, 0x05 }, { 0xC5, 0x04 },
	{ 0xC6, 0x05 }, { 0xD0, 0x05 }, { 0xD1, 0x00 }, { 0xD2, 0x00 }, { 0xD3, 0x04 },
	{ 0xD4, 0x00 }, { 0xE0, 0x32 }, { 0xE3, 0x02 }, { 0xE4, 0x64 }, { 0xE5, 0x00 },
	{ 0xEF, 0x80 }, { 0xF5, 0x30 }, { 0xF6, 0x08 }, { 0xF7, 0x06 }, { 0xF8, 0x08 },
	{ 0xF9, 0x32 }, { 0xFA, 0xA4 }, { 0xFB, 0x01 }, { 0xFC, 0x02 }, { 0xFD, 0x3F },
	{ 0xFE, 0x6D },
};

/*
 * The stock firmware's board attach for the internal demodulator
 * (sub_900A635C, "GX3211" driver): ADC input config for the AV2018, the
 * top-page routing/power setup for demodulator #1, the full register init
 * (sub_900A7388) including the 118.8 MHz sample clock, an ADC reset and the
 * DiSEqC pin direction. Runs before the generic gx113x chip init.
 */
static void gx3211_attach_init(struct gx6605s_dvb *gx)
{
	int i;

	/* AV2018: ADC config bits [17:10] = 0x10 */
	cfg_field(gx, CFG_DEMOD_ADC, GENMASK(17, 10), BIT(14));

	/* top page, demodulator #1 (sub_900A6E2C(1)) */
	gx_top_wr(gx, 0xAD, 0xFF);
	gx_top_wr(gx, 0xBF, 0x00);
	gx_top_wr(gx, 0xAE, 0x01);
	gx_top_wr(gx, 0xC0, 0x10);
	gx_top_rmw(gx, 0xC4, 0xd0, 0x22);
	gx_top_rmw(gx, 0xD1, 0xff, BIT(1));
	usleep_range(1000, 2000);
	gx_top_rmw(gx, 0xD1, (u8)~BIT(1), 0x00);

	/* sub_900A7388 */
	gx_top_wr(gx, 0xFE, 0x00);
	gx_cool_reset(gx);
	for (i = 0; i < ARRAY_SIZE(gx3211_regs); i++)
		gx_wr(gx, gx3211_regs[i][0], gx3211_regs[i][1]);
	gx_rmw(gx, 0x46, 0x7f, 0x00);
	gx_wr(gx, 0x03, 0x11);
	gx_rmw(gx, GX_STBY_TSTRI, 0xfb, 0x00);
	gx_rmw(gx, GX_DISEQC_MODE, 0x7f, 0x00);

	/* sample clock: 0x30A178 field 2 = 9 (118.8 MHz), FSAMPLE = 118800 kHz */
	cfg_clr(gx, CFG_DEMOD_CLK, BIT(21));
	cfg_set(gx, CFG_DEMOD_CLK, BIT(21));
	cfg_field(gx, CFG_DEMOD_CLK, GENMASK(18, 13), 9 << 13);
	cfg_clr(gx, CFG_DEMOD_CLK, BIT(20));
	cfg_set(gx, CFG_DEMOD_CLK, BIT(20));
	gx_wr(gx, 0x0E, 0x0A);
	gx_wr(gx, 0x0F, 0x0A);
	gx_wr(gx, 0x70, 118800 & 0xff);
	gx_wr(gx, 0x71, (118800 >> 8) & 0xff);
	gx_wr(gx, 0x72, (118800 >> 16) & 0x01);

	gx_blind_search_mode(gx, true);
	gx_rmw(gx, GX_EQU_CTL, 0x7f, 0x00);
	gx_rmw(gx, 0x41, 0xc0, 0x1c);			/* AGC_STD */
	gx_rmw(gx, 0x46, 0xa0, 0x5c);			/* AGC_MODE */
	gx_wr(gx, GX_DISEQC_RATIO_L, 0x46);		/* 22 kHz: 118.8 MHz / (4 * 0x546) */
	gx_rmw(gx, GX_DISEQC_RATIO_H, 0xf8, 0x05);
	gx_rmw(gx, GX_MODULE_RST, 0xbf, 0x00);		/* DiSEqC out of reset */
	gx_rmw(gx, GX_BCS_OUT_ADDR, 0x1f, 0xa0);
	gx_wr(gx, 0x6A, 0x62);
	gx_wr(gx, 0x50, 0x64);				/* MIN_FS */
	gx_rmw(gx, 0x9E, 0xc0, 0x20);			/* FFE_CTRL2 */
	gx_rmw(gx, 0x9D, 0xff, 0x07);			/* FFE_CTRL1 */
	gx_rmw(gx, 0x49, 0x0f, 0x90);			/* AGC_AMP */
	gx_rmw(gx, 0x87, 0x0f, 0xa0);			/* BW_CTRL2 */
	gx_wr(gx, 0x90, 0x10);				/* EQU_SPEED */
	gx_rmw(gx, 0x9D, 0xff, 0x07);
	gx_rmw(gx, 0x9E, 0xc0, 0x20);
	gx_rmw(gx, GX_TIM_LOOP_BW, 0x8f, 0x10);
	gx_rmw(gx, 0x86, 0x1f, 0x20);			/* BBC_BW_CTRL */
	gx_wr(gx, 0x90, 0x02);
	gx_rmw(gx, 0x37, 0x1f, 0x60);			/* WAIT_LENGTH */
	gx_rmw(gx, GX_AUTO_RST, 0xf1, 0x06);
	gx_wr(gx, 0xD0, 0x37);				/* RSD_ERR_STATIC_CTRL */
	gx_wr(gx, 0xFA, 0xA5);
	gx_wr(gx, 0xFE, 0xE5);
	gx_wr(gx, 0xFC, 0x04);
	gx_rmw(gx, GX_BW_PHASE_SEL, 0x7f, 0x00);

	/* ADC reset, then the DiSEqC pin as output */
	cfg_clr(gx, CFG_DEMOD_ADC, BIT(18) | BIT(19));
	usleep_range(100, 200);
	cfg_set(gx, CFG_DEMOD_ADC, BIT(18) | BIT(19));
	gx_rmw(gx, 0x1F, 0xfe, 0x00);			/* DISEQC_IO_CTRL */
}

static int gx6605s_fe_init(struct dvb_frontend *fe)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;

	if (gx->inited)
		return 0;

	/*
	 * Stock order: the frontend .init op (gx113x_chip_init, 0x3211 branch)
	 * runs first, then the GX3211 attach wrapped around the first tune.
	 * The attach starts with a cool reset, which returns every demodulator
	 * register to its reset value (e.g. the 22 kHz divider and FSAMPLE), so
	 * its configuration is what remains; the chip init here mainly leaves
	 * the SoC-side ADC enable done.
	 */
	gx_cool_reset(gx);
	gx_adc_init(gx);
	gx_blind_search_mode(gx, false);
	gx_rmw(gx, GX_EQU_CTL, 0x0f, 0x00);
	gx_wr(gx, GX_CLK_OK_SEL, 0xf5);
	gx_rmw(gx, GX_STBY_TSTRI, 0x7f, 0x00);	/* standby off */
	gx_rmw(gx, GX_BW_PHASE_SEL, 0x7f, 0x00);
	gx_hot_reset(gx);
	gx_rmw(gx, GX_I2C_REPEAT, 0xff, 0x80);

	gx3211_attach_init(gx);

	/*
	 * TS output towards the SoC demux: the top page's cfg_TS_s_sel (0xC2)
	 * bit 3 resets to 1 = serial, but demux port 1 takes the parallel bus;
	 * left serial, the demux samples 4 times per 3 bytes. 0xCE is
	 * cfg_ts_mod_ctrl, set as TBS's gx1133 does.
	 */
	gx_top_rmw(gx, 0xC2, 0xf7, 0x00);
	gx_top_rmw(gx, 0xCE, 0xc0, 0x10);

	gx->inited = true;
	dev_info(gx->dev, "demodulator initialised\n");
	return 0;
}

static int gx6605s_fe_sleep(struct dvb_frontend *fe)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;

	gx_ts_output(gx, false);
	return 0;
}

static u32 gx_found_srate(struct gx6605s_dvb *gx)
{
	return (gx_rd(gx, GX_BCS_FS_H) << 8) | gx_rd(gx, GX_BCS_FS_L);
}

/*
 * Where the carrier the demodulator found sits, in kHz from the requested
 * frequency: tuner shift + the carrier search's coarse offset (relative to
 * the tuner centre) + the carrier loop's residual (FREQ_BACK, in units of
 * fs/65536). The coarse part differs from one acquisition to the next
 * (11225 V: -950 or -310 kHz) but the sum does not (-157 kHz both times).
 * Sign rule as in the vendor driver.
 */
static s32 gx_found_offset(struct gx6605s_dvb *gx)
{
	s32 bcs, fine;

	gx_rmw(gx, GX_BCS_OUT_ADDR, 0xe0, 0x00);	/* first search result */
	bcs = gx_rd_s16(gx, GX_BCS_FC_OFFSET_H, GX_BCS_FC_OFFSET_L);
	fine = gx_rd_s16(gx, GX_FREQ_BACK_H, GX_FREQ_BACK_L) * (s32)gx_found_srate(gx) / 65536;
	if (!gx->iq_swap) {
		bcs = -bcs;
		fine = -fine;
	}
	return gx->tune_shift + bcs + fine;
}

/*
 * The carrier search can lock onto a stronger neighbour inside the tuner
 * bandwidth (seen: 11825 V 4.444 MS/s -> 11833 V 7.5 MS/s). The vendor
 * driver rejects a lock whose symbol rate is off by more than 100 kS/s or
 * whose carrier is more than 5 MHz (8 MHz above 5 MS/s) away; here the
 * distance is measured from the requested frequency, not the tuner centre.
 */
static bool gx_carrier_ok(struct gx6605s_dvb *gx)
{
	u32 fs;
	s32 off;

	if (gx->lsr)
		return true;	/* vendor: no check in low-symbol-rate mode */
	fs = gx_found_srate(gx);
	off = gx_found_offset(gx);
	if (abs((s32)fs - (s32)gx->srate) > 100 || abs(off) > (fs >= 5000 ? 8000 : 5000)) {
		dev_info_ratelimited(gx->dev, "lock rejected: found %u kS/s at %+d kHz, wanted %u kS/s\n",
			 fs, off, gx->srate);
		return false;
	}
	return true;
}

/* caller holds fe_lock */
static int __gx6605s_read_status(struct gx6605s_dvb *gx, enum fe_status *status)
{
	u8 v;

	*status = 0;
	if (gx->scan_mode)
		return 0;
	v = gx_rd(gx, GX_ALL_OK);
	if (v & LOCK_AGC)
		*status |= FE_HAS_SIGNAL;
	if ((v & LOCK_BCS) == LOCK_BCS)
		*status |= FE_HAS_CARRIER;
	if ((v & LOCK_EQU) == LOCK_EQU)
		*status |= FE_HAS_VITERBI;
	if ((v & LOCK_FEC) == LOCK_FEC) {
		if (gx->carrier == GX_CARRIER_UNCHECKED)
			gx->carrier = gx_carrier_ok(gx) ? GX_CARRIER_OK : GX_CARRIER_WRONG;
		if (gx->carrier == GX_CARRIER_OK)
			*status |= FE_HAS_SYNC | FE_HAS_LOCK;
		else
			*status = FE_HAS_SIGNAL;	/* a carrier, but not ours */
	} else {
		gx->carrier = GX_CARRIER_UNCHECKED;	/* check again on the next lock */
	}

	/* vendor: timing lock with a bad SNR estimate is a false lock */
	if (!(*status & FE_HAS_LOCK) && (v & LOCK_TIM) == LOCK_TIM &&
	    (gx_rd(gx, GX_SNR_DET_N_TIM_H) & 0x0f) > 9)
		*status &= ~(FE_HAS_CARRIER | FE_HAS_VITERBI);
	return 0;
}

static int gx6605s_read_status(struct dvb_frontend *fe, enum fe_status *status)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;
	int ret;

	mutex_lock(&gx->fe_lock);
	ret = __gx6605s_read_status(gx, status);
	mutex_unlock(&gx->fe_lock);
	return ret;
}

/* 12-bit AGC control word; 0xfff = full gain = no signal */
static int gx6605s_read_signal_strength(struct dvb_frontend *fe, u16 *strength)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;
	u16 agc = ((gx_rd(gx, GX_AGC_CTRL_OUT_H) & 0xf0) << 4) | gx_rd(gx, GX_AGC_CTRL_OUT_L);

	*strength = min_t(u32, 16 * (4096 - agc), 0xffff);
	return 0;
}

/* noise estimate against a 2048 reference; reported in 0.1 dB */
static int gx6605s_read_snr(struct dvb_frontend *fe, u16 *snr)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;
	struct dtv_frontend_properties *c = &fe->dtv_property_cache;
	u32 n = ((gx_rd(gx, GX_SNR_DET_N_FINE_H) & 0x0f) << 8) | gx_rd(gx, GX_SNR_DET_N_FINE_L);
	s64 mdb;

	if (!n || n >= 2048) {
		*snr = 0;
		c->cnr.stat[0].scale = FE_SCALE_NOT_AVAILABLE;
		return 0;
	}
	/* 10 * log10(2048 / n) dB, intlog10 is log10 * 2^24 */
	mdb = div_s64(10000LL * (intlog10(2048) - intlog10(n)), 1 << 24);
	*snr = mdb / 100;
	c->cnr.len = 1;
	c->cnr.stat[0].scale = FE_SCALE_DECIBEL;
	c->cnr.stat[0].svalue = mdb;
	return 0;
}

static int gx6605s_read_ber(struct dvb_frontend *fe, u32 *ber)
{
	*ber = 0;	/* TODO: vendor gx113x_read_ber */
	return 0;
}

static int gx6605s_read_ucblocks(struct dvb_frontend *fe, u32 *ucb)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;
	int i;

	if ((gx_rd(gx, GX_MODU_MODE) >> 6) < 2) {
		*ucb = 0;
		for (i = 0; i < 4; i++)
			*ucb |= (u32)gx_rd(gx, GX_ERR_OUT_0 + i) << (8 * i);
		*ucb &= 0x03ffffff;
	} else {
		*ucb = (gx_rd(gx, GX_CRC_ERR_SUM_H) << 8) | gx_rd(gx, GX_CRC_ERR_SUM_L);
	}
	return 0;
}

static int gx6605s_set_voltage(struct dvb_frontend *fe, enum fe_sec_voltage v)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;
	bool sel18 = (v == SEC_VOLTAGE_18) ^ gx->polarity_inverted;

	if (v == SEC_VOLTAGE_OFF) {
		if (gx->lnb_power)
			gpiod_set_value_cansleep(gx->lnb_power, 0);
		return 0;
	}
	if (gx->lnb_power)
		gpiod_set_value_cansleep(gx->lnb_power, 1);
	/*
	 * Bit 6 set = 18 V, clear = 13 V (measured on the Redline G50: 19 V /
	 * 14 V unloaded; same as TBS's gx1133). The stock firmware's default
	 * is the opposite, with a per-board inversion flag.
	 */
	gx_rmw(gx, GX_DISEQC_MODE, 0xbf, sel18 ? 0x40 : 0x00);
	return 0;
}

static int gx6605s_set_tone(struct dvb_frontend *fe, enum fe_sec_tone_mode tone)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;

	if (tone != SEC_TONE_ON && tone != SEC_TONE_OFF)
		return -EINVAL;
	gx_rmw(gx, GX_MODULE_RST, 0xbf, 0x00);	/* DiSEqC block out of reset */
	gx_rmw(gx, GX_DISEQC_MODE, 0xf8, tone == SEC_TONE_ON ? 0x01 : 0x00);
	msleep(50);
	return 0;
}

static int gx6605s_diseqc_wait(struct gx6605s_dvb *gx)
{
	int i;

	for (i = 0; i < 300; i++) {
		if (gx_rd(gx, GX_DISEQC_RD_INT) & 0x10)
			return 0;
		msleep(10);
	}
	return -ETIMEDOUT;
}

static int gx6605s_send_master_cmd(struct dvb_frontend *fe, struct dvb_diseqc_master_cmd *m)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;
	u8 mode;
	int i, ret;

	if (m->msg_len < 1 || m->msg_len > 8)
		return -EINVAL;
	mode = gx_rd(gx, GX_DISEQC_MODE);
	gx_rmw(gx, GX_MODULE_RST, 0xbf, 0x00);
	for (i = 0; i < m->msg_len; i++)
		gx_wr(gx, GX_DISEQC_INS1 + i, m->msg[i]);
	gx_wr(gx, GX_DISEQC_MODE, mode & 0xf8);
	msleep(20);
	gx_wr(gx, GX_DISEQC_MODE, (mode & 0xc0) | ((m->msg_len - 1) << 3) | 0x04);
	ret = gx6605s_diseqc_wait(gx);
	gx_wr(gx, GX_DISEQC_MODE, mode);
	return ret;
}

static int gx6605s_send_burst(struct dvb_frontend *fe, enum fe_sec_mini_cmd burst)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;

	gx_rmw(gx, GX_DISEQC_MODE, 0xf8, burst == SEC_MINI_A ? 0x02 : 0x03);
	msleep(50);
	return 0;
}

/* everything up to the hot reset that starts acquisition (vendor gx113x_tune) */
static int gx6605s_start_tune(struct dvb_frontend *fe)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;
	struct dtv_frontend_properties *c = &fe->dtv_property_cache;
	u32 freq = c->frequency, srate_sps = c->symbol_rate;
	bool lsr;
	s32 shift;
	int ret = 0;

	gx->srate = c->symbol_rate / 1000;
	gx->freq = freq;
	gx->locked = false;
	gx->carrier = GX_CARRIER_UNCHECKED;
	if (!gx->srate)
		return -EINVAL;

	gx_ts_output(gx, false);

	lsr = gx->srate < GX_LSR_THRESHOLD;
	if (lsr != gx->lsr) {
		gx_clock_switch(gx, lsr);
		gx->lsr = lsr;
	}
	gx_rmw(gx, GX_AUTO_RST, lsr ? 0xfe : 0xff, lsr ? 0x00 : 0x01);
	gx_rmw(gx, GX_TIM_LOOP_BW, 0x8f, 0x10);
	gx_blind_search_mode(gx, true);
	gx_rmw(gx, GX_BCS_OUT_ADDR, 0xe0, 0x00);
	gx_set_srate(gx, gx->srate);

	/* tune the tuner to the shifted centre, with the shift added to its bandwidth */
	shift = gx_rd_s16(gx, GX_FC_OFFSET_H, GX_FC_OFFSET_L);
	if (gx->iq_swap)
		shift = -shift;
	gx->tune_shift = shift;
	if (fe->ops.tuner_ops.set_params) {
		c->frequency = freq + shift;
		c->symbol_rate = srate_sps + abs(shift) * 1000;
		ret = fe->ops.tuner_ops.set_params(fe);
		c->frequency = freq;
		c->symbol_rate = srate_sps;
	}

	gx_hot_reset(gx);
	dev_dbg(gx->dev, "tune %u kHz %u kS/s shift %d kHz%s: %d\n", freq, gx->srate,
		shift, lsr ? " (lsr)" : "", ret);
	return ret;
}

/* vendor gx1132_set_fb_gain */
static void gx6605s_fb_gain(struct gx6605s_dvb *gx)
{
	u8 fscan = gx_rd(gx, GX_FB_FSCAN), mode = gx_rd(gx, GX_S2_MODE_CODE) & 0x1f;
	u16 pow;

	if (mode == 0x0c || mode == 0x12 || mode == 0x18) {
		msleep(1000);
		pow = ((gx_rd(gx, GX_SNR_DET_N_FINE_H) & 0x0f) << 8) | gx_rd(gx, GX_SNR_DET_N_FINE_L);
		if ((mode == 0x0c && pow > 0x168) || (mode == 0x12 && pow > 0x9c) ||
		    (mode == 0x18 && pow > 0x4d))
			fscan &= 0x1f;
		else
			fscan |= 0x20;
	} else {
		fscan |= 0x20;
	}
	gx_wr(gx, GX_FB_FSCAN, fscan);
}

static int gx6605s_tune(struct dvb_frontend *fe, bool re_tune, unsigned int mode_flags,
			unsigned int *delay, enum fe_status *status)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;
	int ret = 0;

	mutex_lock(&gx->fe_lock);
	if (re_tune) {
		gx->scan_mode = false;
		ret = gx6605s_start_tune(fe);
		if (ret)
			goto out;
	}
	/*
	 * Poll faster while acquiring (the TS is enabled here, not on the
	 * FE_READ_STATUS path); slowly when idle: never tuned, or the
	 * demodulator belongs to a blind scan.
	 */
	*delay = (gx->scan_mode || !gx->srate) ? HZ : gx->locked ? HZ / 10 : HZ / 50;
	__gx6605s_read_status(gx, status);

	if ((*status & FE_HAS_LOCK) && !gx->locked) {
		u8 mc;

		/* vendor post-lock tweaks, then let the TS out */
		gx6605s_fb_gain(gx);
		mc = gx_rd(gx, GX_S2_MODE_CODE) & 0x1f;
		gx_rmw(gx, GX_BW_PHASE_SEL, 0x7f, (mc >= 1 && mc <= 3) ? 0x00 : 0x80);
		gx_ts_output(gx, true);
		gx->locked = true;
		dev_dbg(gx->dev, "locked, ALL_OK %02x mode code %02x\n", gx_rd(gx, GX_ALL_OK), mc);
	} else if (!(*status & FE_HAS_LOCK) && gx->locked) {
		gx_ts_output(gx, false);
		gx->locked = false;
	}
out:
	mutex_unlock(&gx->fe_lock);
	return ret;
}

static enum dvbfe_algo gx6605s_get_algo(struct dvb_frontend *fe)
{
	return DVBFE_ALGO_HW;
}

/* DVB-S2 MODCOD 1..28 (EN 302 307 table 12) */
static const struct { u8 mod, fec; } gx_s2_modcod[29] = {
	[1] = { QPSK, FEC_1_4 }, [2] = { QPSK, FEC_1_3 }, [3] = { QPSK, FEC_2_5 },
	[4] = { QPSK, FEC_1_2 }, [5] = { QPSK, FEC_3_5 }, [6] = { QPSK, FEC_2_3 },
	[7] = { QPSK, FEC_3_4 }, [8] = { QPSK, FEC_4_5 }, [9] = { QPSK, FEC_5_6 },
	[10] = { QPSK, FEC_8_9 }, [11] = { QPSK, FEC_9_10 },
	[12] = { PSK_8, FEC_3_5 }, [13] = { PSK_8, FEC_2_3 }, [14] = { PSK_8, FEC_3_4 },
	[15] = { PSK_8, FEC_5_6 }, [16] = { PSK_8, FEC_8_9 }, [17] = { PSK_8, FEC_9_10 },
	[18] = { APSK_16, FEC_2_3 }, [19] = { APSK_16, FEC_3_4 }, [20] = { APSK_16, FEC_4_5 },
	[21] = { APSK_16, FEC_5_6 }, [22] = { APSK_16, FEC_8_9 }, [23] = { APSK_16, FEC_9_10 },
	[24] = { APSK_32, FEC_3_4 }, [25] = { APSK_32, FEC_4_5 }, [26] = { APSK_32, FEC_5_6 },
	[27] = { APSK_32, FEC_8_9 }, [28] = { APSK_32, FEC_9_10 },
};

/* DVB-S code rate, MODU_MODE[2:0] */
static const u8 gx_s_fec[8] = {
	FEC_AUTO, FEC_1_2, FEC_2_3, FEC_3_4, FEC_4_5, FEC_5_6, FEC_6_7, FEC_7_8,
};

/*
 * What the demodulator actually locked: frequency (requested + tuner shift
 * + search offset + carrier loop residual), symbol rate, system, modulation, code rate,
 * pilots, roll-off and (multistream) ISI. Absolute values only: on a lock
 * event the core passes the live property cache, not a copy.
 */
static void __gx6605s_get_frontend(struct gx6605s_dvb *gx, struct dtv_frontend_properties *c)
{
	static const u8 rolloff[4] = { ROLLOFF_35, ROLLOFF_25, ROLLOFF_20, ROLLOFF_AUTO };
	u8 mode, pls, mat;

	if (gx->scan_mode || (gx_rd(gx, GX_ALL_OK) & LOCK_FEC) != LOCK_FEC ||
	    gx->carrier != GX_CARRIER_OK)
		return;
	c->frequency = gx->freq + gx_found_offset(gx);
	c->symbol_rate = gx_found_srate(gx) * 1000;
	c->inversion = INVERSION_AUTO;
	mode = gx_rd(gx, GX_MODU_MODE);
	if ((mode >> 6) < 2) {
		c->delivery_system = SYS_DVBS;
		c->modulation = QPSK;
		c->fec_inner = gx_s_fec[mode & 7];
		c->rolloff = ROLLOFF_35;
		c->pilot = PILOT_OFF;
		c->stream_id = NO_STREAM_ID_FILTER;
		return;
	}
	pls = gx_rd(gx, GX_PLS);
	mat = gx_rd(gx, GX_MATYPE1);
	c->delivery_system = SYS_DVBS2;
	if ((pls & 0x1f) >= 1 && (pls & 0x1f) <= 28) {
		c->modulation = gx_s2_modcod[pls & 0x1f].mod;
		c->fec_inner = gx_s2_modcod[pls & 0x1f].fec;
	} else {
		c->modulation = QPSK;	/* dummy frame / unknown */
		c->fec_inner = FEC_AUTO;
	}
	c->pilot = (pls & 0x40) ? PILOT_ON : PILOT_OFF;
	c->rolloff = rolloff[mat & 3];
	c->stream_id = (mat & 0x20) ? NO_STREAM_ID_FILTER : gx_rd(gx, GX_MATYPE2);
}

static int gx6605s_get_frontend(struct dvb_frontend *fe, struct dtv_frontend_properties *c)
{
	struct gx6605s_dvb *gx = fe->demodulator_priv;

	mutex_lock(&gx->fe_lock);
	__gx6605s_get_frontend(gx, c);
	mutex_unlock(&gx->fe_lock);
	return 0;
}

/*
 * Blind scan, one window (vendor gx113x_set_blindscan + get_blindscan): the
 * tuner sits at fc with its filter opened as for a win kS/s carrier, the
 * carrier search runs without a symbol rate to aim for (auto reset off),
 * and up to 31 carriers come back through the BCS_OUT_ADDR index: offset
 * from the tuner centre, symbol rate and a power class (the vendor app
 * drops power class < 2, or < 3 at <= 5 MS/s). Driven from sysfs because
 * the DVB API has no blind scan; the frontend must be held open with the
 * LNB voltage and tone set. A real tune afterwards restores everything
 * this changes.
 */
static int gx_blindscan_window(struct gx6605s_dvb *gx, u32 fc, u32 win)
{
	struct dvb_frontend *fe = &gx->fe;
	struct dtv_frontend_properties *c = &fe->dtv_property_cache;
	u32 sfreq = c->frequency, ssr = c->symbol_rate;
	unsigned long timeout;
	int i, n, ret = 0;

	if (!gx->inited)
		return -ENODEV;	/* frontend never opened: demodulator not set up */

	mutex_lock(&gx->fe_lock);
	gx->scan_mode = true;
	gx->bs_n = 0;
	gx->bs_fc = fc;
	gx->bs_win = win;
	gx_ts_output(gx, false);
	gx->locked = false;
	gx->carrier = GX_CARRIER_UNCHECKED;
	if (gx->lsr) {
		gx_clock_switch(gx, false);
		gx->lsr = false;
	}
	gx_rmw(gx, GX_AUTO_RST, 0xfe, 0x00);
	gx_blind_search_mode(gx, true);
	gx_rmw(gx, GX_BCS_RST, 0xfe, 0x00);
	gx_wr(gx, GX_SYMBOL_H, (win >> 8) & 0xff);
	gx_wr(gx, GX_SYMBOL_L, win & 0xff);
	gx_wr(gx, GX_FC_OFFSET_H, 0);
	gx_wr(gx, GX_FC_OFFSET_L, 0);
	gx->tune_shift = 0;
	if (fe->ops.tuner_ops.set_params) {
		c->frequency = fc;
		c->symbol_rate = win * 1000;
		ret = fe->ops.tuner_ops.set_params(fe);
		c->frequency = sfreq;
		c->symbol_rate = ssr;
		if (ret)
			goto out;
	}
	gx_hot_reset(gx);

	timeout = jiffies + msecs_to_jiffies(600);
	while ((gx_rd(gx, GX_ALL_OK) & LOCK_BCS) != LOCK_BCS) {
		if (time_after(jiffies, timeout))
			goto out;		/* nothing in this window */
		usleep_range(5000, 10000);
	}
	n = gx_rd(gx, GX_VID_SIG_NUM) & 0x1f;
	for (i = 0; i < n; i++) {
		s32 off;

		gx_rmw(gx, GX_BCS_OUT_ADDR, 0xe0, i);
		off = gx_rd_s16(gx, GX_BCS_FC_OFFSET_H, GX_BCS_FC_OFFSET_L);
		if (!gx->iq_swap)
			off = -off;
		gx->bs_res[i].freq = fc + off;
		gx->bs_res[i].srate = gx_found_srate(gx);
		gx->bs_res[i].pow = gx_rd(gx, GX_BCS_SIG_POW);
	}
	gx->bs_n = n;
out:
	gx_rmw(gx, GX_BCS_OUT_ADDR, 0xe0, 0x00);
	mutex_unlock(&gx->fe_lock);
	return ret;
}

/* write "<centre kHz> <window kS/s>" to scan; read "<centre> <window> <n>"
 * then one "<kHz> <kS/s> <power class> <SIG_POW>" line per carrier */
static ssize_t blindscan_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct gx6605s_dvb *gx = dev_get_drvdata(dev);
	u32 fc, win;
	int ret;

	if (sscanf(buf, "%u %u", &fc, &win) != 2 || fc < 950000 || fc > 2150000 ||
	    win < 5000 || win > 65000)
		return -EINVAL;
	ret = gx_blindscan_window(gx, fc, win);
	return ret ? ret : count;
}

static ssize_t blindscan_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gx6605s_dvb *gx = dev_get_drvdata(dev);
	int i, len;

	mutex_lock(&gx->fe_lock);
	len = sysfs_emit(buf, "%u %u %d\n", gx->bs_fc, gx->bs_win, gx->bs_n);
	for (i = 0; i < gx->bs_n; i++)
		len += sysfs_emit_at(buf, len, "%u %u %u %02x\n", gx->bs_res[i].freq,
				     gx->bs_res[i].srate, gx->bs_res[i].pow >> 5, gx->bs_res[i].pow);
	mutex_unlock(&gx->fe_lock);
	return len;
}
static DEVICE_ATTR_RW(blindscan);

static struct attribute *gx6605s_dvb_attrs[] = {
	&dev_attr_blindscan.attr,
	NULL
};
ATTRIBUTE_GROUPS(gx6605s_dvb);

static void gx6605s_fe_release(struct dvb_frontend *fe)
{
	/* embedded in struct gx6605s_dvb, freed by devm */
}

static const struct dvb_frontend_ops gx6605s_fe_ops = {
	.delsys = { SYS_DVBS, SYS_DVBS2 },
	.info = {
		.name			= "NationalChip GX6605S internal DVB-S/S2",
		.frequency_min_hz	= 950 * MHz,
		.frequency_max_hz	= 2150 * MHz,
		.symbol_rate_min	= 1000000,
		.symbol_rate_max	= 45000000,
		.caps = FE_CAN_INVERSION_AUTO |
			FE_CAN_FEC_1_2 | FE_CAN_FEC_2_3 | FE_CAN_FEC_3_4 |
			FE_CAN_FEC_4_5 | FE_CAN_FEC_5_6 | FE_CAN_FEC_6_7 |
			FE_CAN_FEC_7_8 | FE_CAN_FEC_AUTO |
			FE_CAN_QPSK | FE_CAN_2G_MODULATION | FE_CAN_RECOVER,
	},
	.release		= gx6605s_fe_release,
	.init			= gx6605s_fe_init,
	.sleep			= gx6605s_fe_sleep,
	.get_frontend_algo	= gx6605s_get_algo,
	.tune			= gx6605s_tune,
	.get_frontend		= gx6605s_get_frontend,
	.read_status		= gx6605s_read_status,
	.read_ber		= gx6605s_read_ber,
	.read_signal_strength	= gx6605s_read_signal_strength,
	.read_snr		= gx6605s_read_snr,
	.read_ucblocks		= gx6605s_read_ucblocks,
	.set_voltage		= gx6605s_set_voltage,
	.set_tone		= gx6605s_set_tone,
	.diseqc_send_master_cmd	= gx6605s_send_master_cmd,
	.diseqc_send_burst	= gx6605s_send_burst,
};

/*
 * ---- Transport demux ----
 *
 * The SoC demux (phys 0x04001B00) is used only for PID filtering: every
 * PID a dvb_demux feed asks for gets a hardware slot whose packets are
 * written, as whole TS packets, into one DMA ring (the "TS write" buffer 0),
 * and the ring is fed to the software dvb_demux, which does the section/PES
 * work. The register layout differs from the gx3201 SDK headers; it comes
 * from the GX6605S stock firmware (gx3211 demux driver at 0x900C8B0C and the
 * application's record path sub_9022FABA / sub_9022EF98). Three settings make
 * the internal demod's stream usable: TS_IF_CFG = 0x7007 (bit 0 routes/locks
 * input port 1 to the internal demod), the demod top page 0xC2 bit 3 =
 * parallel (see gx6605s_fe_init) and DMX_CFG source TS1 / parallel.
 *
 * Data arrival is signalled by the ring's PUSI interrupt (a packet with
 * payload_unit_start landed in TS-write buffer 0) on SoC IRQ 33 (found by
 * enabling it with the line masked in the intc and watching the intc's
 * masked-pending register; gx3201's DMX_INTERRUPT_NUMBER is 33 too). The
 * ring's almost-full interrupt never fires on this chip, at any gate value.
 * The IRQ only masks itself and kicks the worker; the worker acks and drains
 * the ring. Below ~24 Mbit/s it re-enables the IRQ (plus a slow backstop
 * timer); above that (whole TS, several channels) it stays in polling mode,
 * one run per jiffy with the IRQ masked, which bounds the work at HZ runs/s
 * however many PES packets start per second (the IRQ would fire ~2000/s on
 * a busy mux). Without an IRQ it polls every 10 ms.
 *
 * The ring is ordinary cached memory (dma_alloc_noncoherent): what the
 * hardware wrote is invalidated just before dvb_demux reads it. Reading it
 * uncached (dma_alloc_coherent) cost about 1% CPU per Mbit/s.
 *
 * Only 32 PIDs fit the hardware slots. A feed that finds none left switches
 * the TS writer to whole-TS mode, like a pid 0x2000 feed; dvb_demux then
 * filters every PID in software. The slots are disabled meanwhile so that
 * their packets are not written twice.
 */
#define DMX_PID_EN0		0x0500		/* demux 0 slot enables */
#define DMX_PID_BIT(i)		(0x050c + (i) * 4)	/* PID bit-plane i, MSB first */
#define DMX_SLOT_CFG(s)		(0x0540 + (s) * 8)
#define DMX_INT_TSW_PUSI	0x156c		/* status, write 1 to clear */
#define DMX_INT_TSW_PUSI_EN	0x1574
#define DMX_INT_TSW_AF		0x157c
#define DMX_INT_TSW_AF_EN	0x1584
#define DMX_INT_TSW_F		0x158c
#define DMX_INT_TSW_F_EN	0x1594
#define DMX_FSTOP_AV		0x17f0
#define DMX_FSTOP_DF		0x17f4
#define DMX_BIGENDIAN		0x1a04
#define DMX_CFG			0x1a08
#define DMX_WEN			0x1a0c		/* write-enable mask for the slot SRAM */
#define DMX_STC_CTRL_1		0x1a94
#define DMX_STC_CNT		0x1bc0
#define DMX_TS_IF_CFG		0x1bd4
#define DMX_PTS_MODE		0x1be8
#define DMX_TSW_EN0		0x1c0c
#define DMX_TS_WRITE_CTRL	0x1c18
#define DMX_TSW0_START		0x1cf0
#define DMX_TSW0_LEN		0x1cf4
#define DMX_TSW0_WPTR		0x1cf8
#define DMX_TSW0_RPTR		0x1cfc
#define DMX_TSW0_AFULL		0x1d00
#define DMX_CHIP_2CF0		0x2cf0

#define DMX_NUM_SRAM		1343		/* words cleared at init */
#define DMX_SLOTS		32
#define DMX_RING_PKTS		5577		/* 1048476 B: one order-8 block, ~125 ms at 66 Mbit/s */
#define DMX_RING_SIZE		(DMX_RING_PKTS * 188)
#define DMX_POLL_PKT_MS		16		/* >= 16 packets/ms (~24 Mbit/s): stay polling */

/*
 * TS_WRITE_CTRL[10:8]: what demux 0 writes into its TS-write buffer.
 * 3 = packets of the enabled PID slots (stock), 0 = every packet of the
 * input, i.e. the whole transport stream (found by sweeping; 1/2/4/5 write
 * nothing, 6 hangs the SoC). Bit 0 enables demux 0's TS writer.
 */
#define DMX_TSW_MODE_SLOTS	0x301
#define DMX_TSW_MODE_FULL	0x001

static u32 dmx_rd(struct gx6605s_dvb *gx, u32 off)
{
	return readl(gx->dmx + off);
}

static void dmx_wr(struct gx6605s_dvb *gx, u32 off, u32 val)
{
	writel(val, gx->dmx + off);
}

/* masked write into the slot SRAM: only the bits in @mask change */
static void dmx_wmask(struct gx6605s_dvb *gx, u32 off, u32 mask, u32 val)
{
	dmx_wr(gx, DMX_WEN, dmx_rd(gx, DMX_WEN) | mask);
	dmx_wr(gx, off, val);
	dmx_wr(gx, DMX_WEN, dmx_rd(gx, DMX_WEN) & ~mask);
}

static void gx_dmx_write_mode(struct gx6605s_dvb *gx)
{
	u32 mode = gx->full_users ? DMX_TSW_MODE_FULL : DMX_TSW_MODE_SLOTS;

	dmx_wr(gx, DMX_TS_WRITE_CTRL, (dmx_rd(gx, DMX_TS_WRITE_CTRL) & ~0x701u) | mode);
}

/*
 * Whole TS: all slots off (else their packets land twice); slots: back on.
 * Switch on the new source before switching off the old one, so a packet in
 * flight is at worst duplicated (legal in TS), never lost.
 */
static void gx_dmx_set_tsw_mode(struct gx6605s_dvb *gx)
{
	u32 en = 0;
	int s;

	if (gx->full_users) {
		gx_dmx_write_mode(gx);
		dmx_wmask(gx, DMX_PID_EN0, ~0u, 0);
		return;
	}
	for (s = 0; s < DMX_SLOTS; s++)
		if (gx->slot_refs[s])
			en |= BIT(s);
	dmx_wmask(gx, DMX_PID_EN0, ~0u, en);
	gx_dmx_write_mode(gx);
}

static void gx_dmx_hw_init(struct gx6605s_dvb *gx)
{
	int i;

	/* stock gx3211 demux init (sub_900C9668) */
	dmx_wr(gx, DMX_WEN, ~0u);
	for (i = 0; i < DMX_NUM_SRAM; i++)
		dmx_wr(gx, i * 4, 0);
	dmx_wr(gx, DMX_WEN, 0);
	dmx_wr(gx, DMX_BIGENDIAN, 0);
	dmx_wr(gx, DMX_STC_CNT, (dmx_rd(gx, DMX_STC_CNT) & ~0xffffu) | 600 | BIT(16));
	dmx_wr(gx, DMX_STC_CTRL_1, (dmx_rd(gx, DMX_STC_CTRL_1) & ~0xffffu) | 600 | BIT(16));
	dmx_wr(gx, DMX_PTS_MODE, dmx_rd(gx, DMX_PTS_MODE) & ~BIT(0));
	dmx_wr(gx, DMX_FSTOP_AV, 0);
	dmx_wr(gx, DMX_FSTOP_DF, 0);
	dmx_wr(gx, DMX_CHIP_2CF0, 1);

	/* input: port 1 = internal demod, parallel; gates as the vendor apps */
	dmx_wr(gx, DMX_TS_IF_CFG, 0x7007);
	dmx_wr(gx, DMX_CFG, BIT(29) | BIT(23) | 0x333f);

	/* TS-write ring 0; its PUSI interrupt is enabled by the worker */
	dmx_wr(gx, DMX_INT_TSW_PUSI_EN, dmx_rd(gx, DMX_INT_TSW_PUSI_EN) & ~BIT(0));
	dmx_wr(gx, DMX_INT_TSW_PUSI, BIT(0));
	dmx_wr(gx, DMX_INT_TSW_AF, BIT(0));
	dmx_wr(gx, DMX_INT_TSW_F, BIT(0));
	dmx_wr(gx, DMX_INT_TSW_AF_EN, dmx_rd(gx, DMX_INT_TSW_AF_EN) & ~BIT(0));
	dmx_wr(gx, DMX_INT_TSW_F_EN, dmx_rd(gx, DMX_INT_TSW_F_EN) & ~BIT(0));
	dmx_wr(gx, DMX_TSW0_START, gx->ring_dma);
	dmx_wr(gx, DMX_TSW0_LEN, DMX_RING_SIZE);
	dmx_wr(gx, DMX_TSW0_WPTR, 0);
	dmx_wr(gx, DMX_TSW0_RPTR, 0);
	dmx_wr(gx, DMX_TSW0_AFULL, DMX_RING_SIZE * 2 / 3);
	dmx_wr(gx, DMX_TSW_EN0, dmx_rd(gx, DMX_TSW_EN0) | BIT(0));
	gx_dmx_set_tsw_mode(gx);
	gx->ring_rp = 0;
}

/* stock TS-out slot sequence (sub_9022FABA, demux 0 path) */
static void gx_dmx_slot_set(struct gx6605s_dvb *gx, int s, u16 pid)
{
	u32 cfg = DMX_SLOT_CFG(s);
	int i;

	dmx_wmask(gx, cfg, BIT(9), 0);
	dmx_wmask(gx, cfg, BIT(10), BIT(10));
	dmx_wmask(gx, cfg, BIT(22), 0);
	dmx_wmask(gx, cfg, BIT(19), 0);
	dmx_wmask(gx, cfg, BIT(21), 0);
	dmx_wmask(gx, cfg, BIT(8), BIT(8));
	dmx_wmask(gx, cfg, BIT(3), BIT(3));
	dmx_wr(gx, DMX_WEN, dmx_rd(gx, DMX_WEN) | BIT(s));
	for (i = 0; i < 13; i++)
		dmx_wr(gx, DMX_PID_BIT(i), ((pid >> (12 - i)) & 1u) << s);
	dmx_wr(gx, DMX_WEN, dmx_rd(gx, DMX_WEN) & ~BIT(s));
	dmx_wmask(gx, cfg, BIT(29), BIT(29));
	dmx_wmask(gx, cfg, GENMASK(27, 23), 0);
	gx_dmx_write_mode(gx);
	dmx_wmask(gx, cfg, BIT(30) | BIT(31), BIT(30) | BIT(31));
	dmx_wmask(gx, cfg, BIT(21), BIT(21));
	if (!gx->full_users)		/* in whole-TS mode the slots stay off */
		dmx_wmask(gx, DMX_PID_EN0, BIT(s), BIT(s));
}

static void gx_dmx_slot_clear(struct gx6605s_dvb *gx, int s)
{
	dmx_wmask(gx, DMX_PID_EN0, BIT(s), 0);
	dmx_wmask(gx, DMX_SLOT_CFG(s), ~0u, 0);
}

static void gx_dmx_irq_enable(struct gx6605s_dvb *gx, bool on)
{
	u32 en = dmx_rd(gx, DMX_INT_TSW_PUSI_EN);

	dmx_wr(gx, DMX_INT_TSW_PUSI_EN, on ? en | BIT(0) : en & ~BIT(0));
}

static irqreturn_t gx_dmx_irq(int irq, void *data)
{
	struct gx6605s_dvb *gx = data;

	if (!(dmx_rd(gx, DMX_INT_TSW_PUSI) & dmx_rd(gx, DMX_INT_TSW_PUSI_EN) & BIT(0)))
		return IRQ_NONE;
	/* masked until the worker has drained the ring */
	gx_dmx_irq_enable(gx, false);
	mod_delayed_work(system_highpri_wq, &gx->dmx_work, 0);
	return IRQ_HANDLED;
}

/*
 * Invalidate the CPU cache over [off, off + len) of the ring before reading.
 * With the cachev1 range ops, ranges below 64 KiB are walked line by line
 * (a whole-cache operation is only used at 64 KiB and above), so sync in
 * 32 KiB pieces: 16x fewer dma_sync/spin_lock calls per ring drain than the
 * old PAGE_SIZE / 2 chunks while staying on the per-line path.
 */
#define GX_DMX_SYNC_CHUNK	32768u

static void gx_dmx_sync_for_cpu(struct gx6605s_dvb *gx, u32 off, u32 len)
{
	while (len) {
		u32 n = min_t(u32, len, GX_DMX_SYNC_CHUNK);

		dma_sync_single_for_cpu(gx->dev, gx->ring_dma + off, n, DMA_FROM_DEVICE);
		off += n;
		len -= n;
	}
}

static void gx_dmx_feed(struct gx6605s_dvb *gx, u32 off, u32 len)
{
	gx_dmx_sync_for_cpu(gx, off, len);
	dvb_dmx_swfilter_packets(&gx->demux, gx->ring + off, len / 188);
}

/* hand the packets the hardware wrote since the last run to dvb_demux */
static void gx_dmx_poll(struct work_struct *work)
{
	struct gx6605s_dvb *gx = container_of(to_delayed_work(work), struct gx6605s_dvb, dmx_work);
	u32 wp, rp = gx->ring_rp, n = 0;
	unsigned long now = jiffies, dt = max(1UL, now - gx->dmx_last);

	gx->dmx_last = now;
	if (gx->dmx_irq > 0)
		dmx_wr(gx, DMX_INT_TSW_PUSI, BIT(0));	/* ack before reading wptr */
	if (dmx_rd(gx, DMX_INT_TSW_F) & BIT(0)) {
		dmx_wr(gx, DMX_INT_TSW_F, BIT(0));
		gx->dmx_overflows++;
		dev_warn_ratelimited(gx->dev, "demux ring full (%u times)\n", gx->dmx_overflows);
	}
	wp = dmx_rd(gx, DMX_TSW0_WPTR);
	wp -= wp % 188;			/* the DMA pointer moves in bursts */
	if (wp >= DMX_RING_SIZE)
		wp = 0;
	if (wp != rp) {
		if (wp > rp) {
			gx_dmx_feed(gx, rp, wp - rp);
			n = (wp - rp) / 188;
		} else {
			gx_dmx_feed(gx, rp, DMX_RING_SIZE - rp);
			gx_dmx_feed(gx, 0, wp);
			n = (DMX_RING_SIZE - rp + wp) / 188;
		}
		gx->dmx_packets += n;
		gx->ring_rp = wp;
		dmx_wr(gx, DMX_TSW0_RPTR, wp);
	}
	if (!READ_ONCE(gx->dmx_users))
		return;
	if (gx->dmx_irq <= 0) {
		queue_delayed_work(system_highpri_wq, &gx->dmx_work, msecs_to_jiffies(10));
	} else if (n >= DMX_POLL_PKT_MS * jiffies_to_msecs(dt)) {
		/* high rate (whole TS, several channels): poll again next tick
		 * with the IRQ masked; cheaper than one IRQ per PES start */
		queue_delayed_work(system_highpri_wq, &gx->dmx_work, 1);
	} else {
		/* quiet: back to the IRQ (a PUSI that arrived meanwhile re-fires at once) */
		gx_dmx_irq_enable(gx, true);
		queue_delayed_work(system_highpri_wq, &gx->dmx_work, msecs_to_jiffies(100));
	}
}

static int gx_dmx_start_feed(struct dvb_demux_feed *feed)
{
	struct gx6605s_dvb *gx = feed->demux->priv;
	u16 pid = feed->pid;
	int s, free = -1, ret = 0;

	if (pid > 0x2000)
		return -EINVAL;

	mutex_lock(&gx->dmx_lock);
	if (pid == 0x2000)
		goto whole_ts;
	for (s = 0; s < DMX_SLOTS; s++) {
		if (gx->slot_refs[s] && gx->slot_pid[s] == pid)
			break;
		if (!gx->slot_refs[s] && free < 0)
			free = s;
	}
	if (s == DMX_SLOTS) {
		if (free < 0) {
			/* no slot left: filter this one in software from the whole TS */
			__set_bit(feed->index, gx->soft_feeds);
			dev_dbg(gx->dev, "pid 0x%04x: no free slot, software filter\n", pid);
			goto whole_ts;
		}
		s = free;
		gx->slot_pid[s] = pid;
		gx_dmx_slot_set(gx, s, pid);
	}
	gx->slot_refs[s]++;
	dev_dbg(gx->dev, "pid 0x%04x -> slot %d (refs %d)\n", pid, s, gx->slot_refs[s]);
	goto started;
whole_ts:
	/* the TS writer stores every packet of the input */
	if (gx->full_users++ == 0) {
		gx_dmx_set_tsw_mode(gx);
		dev_dbg(gx->dev, "whole-TS mode on\n");
	}
started:
	if (gx->dmx_users++ == 0) {
		/* drop whatever is left in the ring and start polling */
		u32 wp = dmx_rd(gx, DMX_TSW0_WPTR);

		wp -= wp % 188;
		gx->ring_rp = wp < DMX_RING_SIZE ? wp : 0;
		dmx_wr(gx, DMX_TSW0_RPTR, gx->ring_rp);
		queue_delayed_work(system_highpri_wq, &gx->dmx_work, msecs_to_jiffies(10));
	}
	mutex_unlock(&gx->dmx_lock);
	return ret;
}

static int gx_dmx_stop_feed(struct dvb_demux_feed *feed)
{
	struct gx6605s_dvb *gx = feed->demux->priv;
	u16 pid = feed->pid;
	int s;

	mutex_lock(&gx->dmx_lock);
	if (pid == 0x2000 || test_bit(feed->index, gx->soft_feeds)) {
		__clear_bit(feed->index, gx->soft_feeds);
		if (gx->full_users && --gx->full_users == 0)
			gx_dmx_set_tsw_mode(gx);
		s = 0;			/* counted in dmx_users like a slot */
	} else {
		for (s = 0; s < DMX_SLOTS; s++)
			if (gx->slot_refs[s] && gx->slot_pid[s] == pid)
				break;
		if (s < DMX_SLOTS && --gx->slot_refs[s] == 0)
			gx_dmx_slot_clear(gx, s);
	}
	if (s < DMX_SLOTS) {
		if (--gx->dmx_users == 0) {
			mutex_unlock(&gx->dmx_lock);
			if (gx->dmx_irq > 0)
				gx_dmx_irq_enable(gx, false);
			cancel_delayed_work_sync(&gx->dmx_work);
			if (gx->dmx_irq > 0)
				gx_dmx_irq_enable(gx, false);	/* the worker may have re-enabled it */
			return 0;
		}
	}
	mutex_unlock(&gx->dmx_lock);
	return 0;
}

static void gx_dmx_free_ring(void *data)
{
	struct gx6605s_dvb *gx = data;

	dma_free_noncoherent(gx->dev, DMX_RING_SIZE, gx->ring, gx->ring_dma, DMA_FROM_DEVICE);
}

static int gx_dmx_register(struct gx6605s_dvb *gx)
{
	struct dvb_demux *dvbdemux = &gx->demux;
	int ret;

	gx->ring = dma_alloc_noncoherent(gx->dev, DMX_RING_SIZE, &gx->ring_dma,
					 DMA_FROM_DEVICE, GFP_KERNEL);
	if (!gx->ring)
		return -ENOMEM;
	ret = devm_add_action_or_reset(gx->dev, gx_dmx_free_ring, gx);
	if (ret)
		return ret;
	/* hand it to the device: no dirty lines may be written back over DMA data */
	dma_sync_single_for_device(gx->dev, gx->ring_dma, DMX_RING_SIZE, DMA_FROM_DEVICE);
	mutex_init(&gx->dmx_lock);
	INIT_DELAYED_WORK(&gx->dmx_work, gx_dmx_poll);
	gx_dmx_hw_init(gx);

	gx->dmx_irq = platform_get_irq_optional(to_platform_device(gx->dev), 0);
	if (gx->dmx_irq > 0) {
		ret = devm_request_irq(gx->dev, gx->dmx_irq, gx_dmx_irq, 0, "gx6605s-demux", gx);
		if (ret) {
			dev_warn(gx->dev, "demux irq %d: %d, polling instead\n", gx->dmx_irq, ret);
			gx->dmx_irq = 0;
		}
	}

	dvbdemux->priv = gx;
	dvbdemux->filternum = GX_DMX_FEEDS;
	dvbdemux->feednum = GX_DMX_FEEDS;
	dvbdemux->start_feed = gx_dmx_start_feed;
	dvbdemux->stop_feed = gx_dmx_stop_feed;
	dvbdemux->dmx.capabilities = DMX_TS_FILTERING | DMX_SECTION_FILTERING |
				     DMX_MEMORY_BASED_FILTERING;
	ret = dvb_dmx_init(dvbdemux);
	if (ret)
		return ret;

	gx->dmxdev.filternum = GX_DMX_FEEDS;
	gx->dmxdev.demux = &dvbdemux->dmx;
	gx->dmxdev.capabilities = 0;
	ret = dvb_dmxdev_init(&gx->dmxdev, &gx->adapter);
	if (ret)
		goto err_dmx;

	gx->fe_hw.source = DMX_FRONTEND_0;
	ret = dvbdemux->dmx.add_frontend(&dvbdemux->dmx, &gx->fe_hw);
	if (ret)
		goto err_dmxdev;
	gx->fe_mem.source = DMX_MEMORY_FE;
	ret = dvbdemux->dmx.add_frontend(&dvbdemux->dmx, &gx->fe_mem);
	if (ret)
		goto err_hw;
	ret = dvbdemux->dmx.connect_frontend(&dvbdemux->dmx, &gx->fe_hw);
	if (ret)
		goto err_mem;

	if (gx->dmx_irq > 0)
		dev_info(gx->dev, "demux: %d PID slots (+ software), %u KiB cached ring at %pad, irq %d\n",
			 DMX_SLOTS, DMX_RING_SIZE / 1024, &gx->ring_dma, gx->dmx_irq);
	else
		dev_info(gx->dev, "demux: %d PID slots (+ software), %u KiB cached ring at %pad, polled\n",
			 DMX_SLOTS, DMX_RING_SIZE / 1024, &gx->ring_dma);
	return 0;

err_mem:
	dvbdemux->dmx.remove_frontend(&dvbdemux->dmx, &gx->fe_mem);
err_hw:
	dvbdemux->dmx.remove_frontend(&dvbdemux->dmx, &gx->fe_hw);
err_dmxdev:
	dvb_dmxdev_release(&gx->dmxdev);
err_dmx:
	dvb_dmx_release(dvbdemux);
	return ret;
}

static void gx_dmx_unregister(struct gx6605s_dvb *gx)
{
	struct dvb_demux *dvbdemux = &gx->demux;

	cancel_delayed_work_sync(&gx->dmx_work);
	dmx_wmask(gx, DMX_PID_EN0, ~0u, 0);
	dmx_wr(gx, DMX_TSW_EN0, dmx_rd(gx, DMX_TSW_EN0) & ~BIT(0));
	dvbdemux->dmx.disconnect_frontend(&dvbdemux->dmx);
	dvbdemux->dmx.remove_frontend(&dvbdemux->dmx, &gx->fe_mem);
	dvbdemux->dmx.remove_frontend(&dvbdemux->dmx, &gx->fe_hw);
	dvb_dmxdev_release(&gx->dmxdev);
	dvb_dmx_release(dvbdemux);
}

static int gx6605s_dvb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct gx6605s_dvb *gx;
	u32 addr = 0x63;
	u16 id;
	int ret;

	gx = devm_kzalloc(dev, sizeof(*gx), GFP_KERNEL);
	if (!gx)
		return -ENOMEM;
	gx->dev = dev;

	gx->demod = devm_platform_ioremap_resource_byname(pdev, "demod");
	if (IS_ERR(gx->demod))
		return PTR_ERR(gx->demod);
	gx->cfg = devm_platform_ioremap_resource_byname(pdev, "clkcfg");
	if (IS_ERR(gx->cfg))
		return PTR_ERR(gx->cfg);

	id = (gx_rd(gx, GX_CHIP_ID_H) << 8) | gx_rd(gx, GX_CHIP_ID_L);
	if (id != 0x044c || gx_rd(gx, GX_CHIP_VERSION) != 0x80) {
		dev_err(dev, "unexpected demodulator id %04x/%02x\n", id, gx_rd(gx, GX_CHIP_VERSION));
		return -ENODEV;
	}

	np = of_parse_phandle(dev->of_node, "nationalchip,tuner-i2c", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no nationalchip,tuner-i2c\n");
	gx->tuner_i2c = of_find_i2c_adapter_by_node(np);
	of_node_put(np);
	if (!gx->tuner_i2c)
		return -EPROBE_DEFER;
	of_property_read_u32(dev->of_node, "nationalchip,tuner-addr", &addr);

	gx->lnb_power = devm_gpiod_get_optional(dev, "lnb-power", GPIOD_OUT_LOW);
	if (IS_ERR(gx->lnb_power)) {
		ret = PTR_ERR(gx->lnb_power);
		goto err_i2c;
	}
	gx->polarity_inverted = of_property_read_bool(dev->of_node,
						      "nationalchip,lnb-polarity-inverted");
	gx->iq_swap = of_property_read_bool(dev->of_node, "nationalchip,iq-swap");

	ret = dvb_register_adapter(&gx->adapter, "GX6605S", THIS_MODULE, dev, adapter_nr);
	if (ret < 0)
		goto err_i2c;

	memcpy(&gx->fe.ops, &gx6605s_fe_ops, sizeof(gx6605s_fe_ops));
	gx->fe.demodulator_priv = gx;
	mutex_init(&gx->fe_lock);

	gx->tuner_cfg.i2c_address = addr;
	gx->tuner_cfg.id = ID_AV2018;
	gx->tuner_cfg.xtal_freq = 27000;	/* kHz */
	if (!av201x_attach(&gx->fe, &gx->tuner_cfg, gx->tuner_i2c)) {
		ret = -ENODEV;
		goto err_adapter;
	}

	ret = dvb_register_frontend(&gx->adapter, &gx->fe);
	if (ret)
		goto err_tuner;

	/* the demux is optional: without it the frontend still works */
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "demux")) {
		gx->dmx = devm_platform_ioremap_resource_byname(pdev, "demux");
		if (IS_ERR(gx->dmx) || gx_dmx_register(gx)) {
			dev_warn(dev, "demux not available\n");
			gx->dmx = NULL;
		}
	}

	platform_set_drvdata(pdev, gx);
	dev_info(dev, "GX1133 core (id %04x), tuner AV2018 at 0x%02x on %s\n",
		 id, addr, dev_name(&gx->tuner_i2c->dev));
	return 0;

err_tuner:
	if (gx->fe.ops.tuner_ops.release)
		gx->fe.ops.tuner_ops.release(&gx->fe);
err_adapter:
	dvb_unregister_adapter(&gx->adapter);
err_i2c:
	i2c_put_adapter(gx->tuner_i2c);
	return ret;
}

static void gx6605s_dvb_remove(struct platform_device *pdev)
{
	struct gx6605s_dvb *gx = platform_get_drvdata(pdev);

	if (gx->dmx)
		gx_dmx_unregister(gx);
	dvb_unregister_frontend(&gx->fe);
	dvb_frontend_detach(&gx->fe);
	dvb_unregister_adapter(&gx->adapter);
	i2c_put_adapter(gx->tuner_i2c);
}

static const struct of_device_id gx6605s_dvb_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-dvb" },
	{ }
};
MODULE_DEVICE_TABLE(of, gx6605s_dvb_of_match);

static struct platform_driver gx6605s_dvb_driver = {
	.probe = gx6605s_dvb_probe,
	.remove = gx6605s_dvb_remove,
	.driver = {
		.name = "gx6605s-dvb",
		.of_match_table = gx6605s_dvb_of_match,
		.dev_groups = gx6605s_dvb_groups,
	},
};
module_platform_driver(gx6605s_dvb_driver);

MODULE_DESCRIPTION("NationalChip GX6605S satellite front end");
MODULE_LICENSE("GPL");
