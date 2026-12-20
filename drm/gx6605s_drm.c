// SPDX-License-Identifier: GPL-2.0
/*
 * NationalChip GX6605S display: VPU OSD layer -> DVE ("VOUT0") timing
 * generator -> DesignWare HDMI TX v2.00a.
 *
 *   CRTC          DVE built-in mode code + software line timing, pixel clock
 *                 (1188 MHz / (N + 1) in the config block), VPU output ratio;
 *                 vblank from the VPU field-start interrupt (IRQ 46, every
 *                 second frame) plus an hrtimer for the frame in between
 *   primary plane OSD layer: one region (7-word head in DRAM), XRGB8888,
 *                 ARGB8888 (per-pixel alpha over the video) or RGB565, no
 *                 scaling; always above the video plane
 *   overlay plane video ("PP") layer: NV12, scaled (polyphase filter, 1/8..16x)
 *                 and positioned; frames go through the VPU's ring of 8
 *                 display descriptors, one taken per frame start. Property
 *                 "interlace" (progressive / top-first / bottom-first): an
 *                 interlaced frame is shown as its two fields on consecutive
 *                 frames (bob), as the vendor's player does
 *   bridge        "vpu-out": the VPU hands the HDMI TX YCbCr 4:4:4; this pins
 *                 dw-hdmi's input bus format (it converts to RGB)
 *   dw-hdmi       mainline bridge + connector (EDID over its I2C master, HPD,
 *                 I2S audio through hdmi-codec), with this file's PHY ops (the
 *                 vendor's sequence for its TSMC 40G Gen2 PHY; they also set
 *                 the frame composer to the VPU's active-low syncs) and regmap
 *
 * Supported modes: CEA 1080p60/50 and 720p60/50 (measured on the wire with an
 * FPGA HDMI receiver: exact CEA timing in all four). The DVE mode code sets the
 * active window and the vertical timing; the line (htotal, hsync) and the
 * vsync start/width are software registers.
 *
 * Register knowledge: the box's Redline firmware (loader + eCos), the vendor
 * generic stack's register dumps, and measurements; see gx6605s-linux/video.
 */

#include <linux/clk.h>
#include <linux/bitfield.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/media-bus-format.h>
#include <linux/module.h>
#include <linux/delay.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include <drm/bridge/dw_hdmi.h>
#include <drm/drm_aperture.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_client.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

/* ---- VPU (0x04800000) ---- */
#define VPU_PP_CTRL		0x000
#define  PP_CTRL_EN		BIT(0)
#define  PP_CTRL_V_DOWNSCALE	BIT(2)
#define  PP_CTRL_H_DOWNSCALE	BIT(3)
#define  PP_CTRL_MODE_UV	GENMASK(7, 6)	/* 3 = frame play */
#define VPU_PP_V_PHASE		0x004
#define VPU_PP_POSITION		0x008
#define VPU_PP_SOURCE_SIZE	0x00c
#define VPU_PP_VIEW_SIZE	0x010
#define VPU_PP_ZOOM		0x014	/* [30:16] v, [14:0] h: (src - 1) / (view - 1), 4.12 */
#define VPU_PP_FRAME_STRIDE	0x018
#define VPU_PP_FILTER_SIGN	0x01c
#define VPU_PP_PHASE_0_H	0x020
#define VPU_PP_PHASE_0_V	0x024
/*
 * PP_DISP_CTRL: bit 0 field-start status, bit 1 field-error status (write 1
 * to clear), 10/11 their interrupt enables, 12 descriptor queue reset,
 * [23:16] queued descriptors. Measured: the line (IRQ 46) only fires with
 * both enables set, once every second frame (status bit 0, at scan line 0
 * of the frames whose field flag, SCAN_LINE bit 11, is set; the DVE toggles
 * it every frame even for progressive output). Bit 1 never sets.
 */
#define VPU_PP_DISP_CTRL	0x028
#define  DISP_FIELD_STATUS	(BIT(0) | BIT(1))
#define  DISP_FIELD_INT_EN	(BIT(10) | BIT(11))
#define  DISP_QUEUE_RESET	BIT(12)
#define  DISP_QUEUED		GENMASK(23, 16)
#define VPU_PP_BACK_COLOR	0x030	/* Y Cb Cr */
#define VPU_PIC_CTRL		0x040
#define VPU_OSD_CTRL		0x090
#define  OSD_CTRL_EN		BIT(0)
#define  OSD_CTRL_ZOOM_MODE_EN_IPS BIT(25)
#define  OSD_CTRL_ANTI_FLICKER	BIT(29)
#define  OSD_CTRL_ZOOM_MODE	BIT(31)
#define VPU_OSD_FIRST_HEAD	0x094
#define VPU_OSD_VIEW_SIZE	0x098
#define VPU_OSD_ZOOM		0x09c
#define VPU_OSD_PHASE_0		0x0a8
#define VPU_OSD_POSITION	0x0ac
#define VPU_SCAN_LINE		0x0e4
#define VPU_SYS_PARA		0x0e8
#define VPU_BUFF_CTRL1		0x0ec	/* [26:16] video fetch request length */
#define VPU_BUFF_CTRL2		0x0f0
#define VPU_EMPTY_GATE_1	0x0f4	/* [23:16] output clock ratio */
#define VPU_PP_PARA_H		0x200	/* 64 horizontal filter phases */
#define VPU_PP_PARA_V		0x300	/* 64 vertical filter phases */
#define VPU_DISP_DESC(n)	(0x500 + 32 * (n))	/* 8 display descriptors */
#define  DESC_Y_TOP		0x00
#define  DESC_Y_BOTTOM		0x04
#define  DESC_C_TOP		0x08
#define  DESC_C_BOTTOM		0x0c
#define  DESC_FLAGS		0x1c	/* writing queues the descriptor */
#define   DESC_TOP		BIT(0)	/* field mode: show the top field */
#define   DESC_FRAME		BIT(1)	/* frame mode (else one field, line-doubled) */
#define PP_NUM_DESC		8

/*
 * Field display (bob) on a progressive output. The PP applies its vertical
 * phase per OUTPUT frame, from the DVE's field flag (SCAN_LINE bit 11, which
 * toggles every frame even in progressive modes): [14:0] on one parity,
 * [30:16] on the other - not per descriptor. A field is only at the right
 * height on the matching parity, so interlaced frames are queued in step
 * with the flag (pp_top_parity), holding the previous field one more frame
 * when a commit lands out of step.
 */
static int pp_top_parity = 1;	/* measured with the FPGA frame grabber */
module_param(pp_top_parity, int, 0644);
MODULE_PARM_DESC(pp_top_parity, "DVE field flag on which top fields are shown (0/1, -1 = don't lock)");
static uint pp_vphase = 0x00000800;
module_param(pp_vphase, uint, 0644);
MODULE_PARM_DESC(pp_vphase, "PP_V_PHASE in field mode: [14:0] one parity's phase, [30:16] the other's (4.12 lines)");
#define SCAN_FIELD		BIT(11)
/*
 * A woven frame on an interlaced output: the PP takes one descriptor per
 * output field and repeats the last, so a frame shows for the two fields from
 * the one it is taken at. That must be the top field (the one whose vsync
 * starts with a line), or each frame goes out bottom field first and motion
 * steps back and forth.
 */
static int pp_ilace_top = 1;	/* the ticker in a slow-motion video: no step back */
module_param(pp_ilace_top, int, 0644);
MODULE_PARM_DESC(pp_ilace_top, "interlaced output: DVE field flag of the top field (0/1, -1 = don't lock)");

enum { GX_PROGRESSIVE, GX_TOP_FIRST, GX_BOTTOM_FIRST };

#define PP_ZOOM_ONE		4096
#define PP_ZOOM_MAX		(4 * PP_ZOOM_ONE)	/* beyond: 2:1 pre-downscale */

/* DVE / VOUT0 at VPU + 0x4000 */
#define VOUT_CTRL		0x4000	/* [7:0] mode code, [29:25] DAC routing */
#define VOUT_KICK		0x4004
#define VOUT_ACTIVE		0x400c
#define VOUT_HTOTAL		0x402c	/* htotal - 1 */
#define VOUT_R44		0x4044
#define VOUT_R48		0x4048
#define VOUT_CLK_CTRL		0x4070	/* [27:24] per format; bits 3/4 break HDMI mode */
#define VOUT_R88		0x4088
#define VOUT_VSYNC_WIDTH	0x408c	/* lines */
#define VOUT_HSYNC		0x4094	/* [23:16] width / 2, [15:0] front porch * 8 */
#define VOUT_VSYNC_START	0x4098	/* [10:0] line; interlaced: the top field's */
/*
 * Interlaced output (the vendor's "lcd_botline_ctl" / "lcd_botfield_ctl",
 * GX3201 DVE table words 46/47): the bottom field's vsync line and its field
 * control. Zero for progressive modes; with them zero an interlaced mode code
 * puts out one 1125-line frame per vsync (1080p25 shaped), which no display
 * takes.
 */
#define VOUT_VSYNC_BOT		0x409c
#define VOUT_FIELD_BOT		0x40a0

/* config block (0x0030a000), shared with other drivers: not claimed */
#define CFG_CLOCK_DIV0		0x024	/* [5:0] video divider, 6 = ?, 7 = load, 8-10 sel, 11 reset */
#define CFG_SOURCE_SEL0		0x170	/* bit 5: video clock gate */

/* OSD region head colour modes and VPU byte sequences */
#define OSD_HEAD_WORDS		7
#define OSD_CM_RGB565		6
#define OSD_CM_TRUECOLOR	7
#define OSD_ARGB_CONVERT	BIT(26)
#define OSD_GLOBAL_ALPHA	BIT(23)		/* head word 0; [22:16] weight */
#define OSD_ALPHA_RATIO_EN	BIT(24)		/* head word 6; [23:16] ratio */
#define OSD_LIST_END		BIT(31)		/* head word 6 */
#define BYTESEQ_ABCD_EFGH	3
#define BYTESEQ_CDAB_GHEF	4

/* DesignWare HDMI TX registers used here (numbering as dw-hdmi.h) */
#define HDMI_FC_INVIDCONF	0x1000
#define  FC_INVIDCONF_VSYNC_HIGH BIT(6)
#define  FC_INVIDCONF_HSYNC_HIGH BIT(5)
#define HDMI_FC_DATAUTO0	0x10b3
#define HDMI_FC_DATAUTO1	0x10b4
#define HDMI_FC_DATAUTO2	0x10b5
#define HDMI_PHY_CONF0		0x3000
#define  PHY_CONF0_PDZ		BIT(7)
#define  PHY_CONF0_ENTMDS	BIT(6)
#define  PHY_CONF0_GEN2_PDDQ	BIT(4)
#define  PHY_CONF0_GEN2_TXPWRON	BIT(3)
#define  PHY_CONF0_GEN2_ENHPDRXSENSE BIT(2)
#define HDMI_PHY_STAT0		0x3004
#define  PHY_STAT0_TX_PHY_LOCK	BIT(0)
#define HDMI_MC_HEACPHY_RST	0x4007

#define GX_PHY_I2C_ADDR		0x69

/*
 * Debug aid for HDMI receivers that cannot take 1.485 Gbit/s (the FPGA frame
 * grabber): every mode keeps its timing but runs at a 27 MHz pixel clock
 * (1080p at ~9-11 Hz). Takes effect at the next modeset.
 */
static bool capture_27mhz;
module_param(capture_27mhz, bool, 0644);
MODULE_PARM_DESC(capture_27mhz, "pixel clock 27 MHz at every mode's timing (slow-receiver capture)");
#define GX_CAPTURE_CLOCK	27000
#define GX_CAPTURE_DIV		43	/* 1188 MHz / 44 */

struct gx_mode {
	u16 hdisplay, vdisplay, htotal, vtotal;
	u16 hsync_start, hsync_end, vsync_start, vsync_end;
	int clock;		/* kHz */
	u8 code;		/* VOUT_CTRL[7:0] */
	u8 div;			/* 1188 MHz / (div + 1) */
	u8 ratio;		/* VPU_EMPTY_GATE_1[23:16] */
	u8 clkctrl;		/* VOUT_CLK_CTRL[27:24] */
	bool interlaced;	/* fields: the DVE makes the field timing itself */
	u32 active, r44, r48, r88, vsync_start_line;
	u32 vsync_bot, field_bot;	/* interlaced only (0: progressive) */
};

/* vendor-stack register values per format; vsync line measured (CEA) */
#define GX_1080 .vdisplay = 1080, .vtotal = 1125, .vsync_start = 1084, .vsync_end = 1089, \
	.hdisplay = 1920, .clock = 148500, .div = 7, .ratio = 0x18, .clkctrl = 4, \
	.active = 0x0017683b, .r44 = 0x0015e331, .r48 = 0x0101f86b, .r88 = 0x2b57, \
	.vsync_start_line = 0x14460
#define GX_720 .vdisplay = 720, .vtotal = 750, .vsync_start = 725, .vsync_end = 730, \
	.hdisplay = 1280, .clock = 74250, .div = 15, .ratio = 0x30, .clkctrl = 5, \
	.active = 0x001f65fb, .r44 = 0x00256331, .r48 = 0x0101f62b, .r88 = 0x274f, \
	.vsync_start_line = 0xbae8

/*
 * 1080i: mode code, pixel clock (74.25 MHz) and VPU ratio differ from 1080p
 * (eCos video init traced in the emulator), and so do the field registers:
 * the vendor SDK's GX3201 1080i DVE table has top/bottom field vsync lines
 * 0x9a2e/0x123461 and field control 0x119464. Measured with the HDMI sniffer
 * at 27 MHz, both vsync lines 2 lower give CEA-861 VIC 20/5 exactly: fields
 * of 562.5 lines, 540 active, vsync 5, back porch 15, front porch 2 / 2.5,
 * the second field's vsync from the middle of a line. The line is the same
 * as 1080p's. DRM convention for the vertical values: frame lines, vsync
 * 1084..1094.
 */
#define GX_1080I .vdisplay = 1080, .vtotal = 1125, .vsync_start = 1084, .vsync_end = 1094, \
	.hdisplay = 1920, .clock = 74250, .div = 15, .ratio = 0x30, .clkctrl = 5, \
	.interlaced = true, \
	.active = 0x0017683b, .r44 = 0x0015e331, .r48 = 0x0101f86b, .r88 = 0x2b57, \
	.vsync_start_line = 0x9a2c, .vsync_bot = 0x12345f, .field_bot = 0x119464

static const struct gx_mode gx_modes[] = {
	{ GX_1080, .htotal = 2200, .hsync_start = 2008, .hsync_end = 2052, .code = 0x0e },
	{ GX_1080, .htotal = 2640, .hsync_start = 2448, .hsync_end = 2492, .code = 0x2e },
	{ GX_1080I, .htotal = 2200, .hsync_start = 2008, .hsync_end = 2052, .code = 0x06 },
	{ GX_1080I, .htotal = 2640, .hsync_start = 2448, .hsync_end = 2492, .code = 0x26 },
	{ GX_720,  .htotal = 1650, .hsync_start = 1390, .hsync_end = 1430, .code = 0x0d },
	{ GX_720,  .htotal = 1980, .hsync_start = 1720, .hsync_end = 1760, .code = 0x2d },
};

static const struct gx_mode *gx_find_mode(const struct drm_display_mode *m)
{
	int i;

	if (m->flags & DRM_MODE_FLAG_DBLSCAN)
		return NULL;
	for (i = 0; i < ARRAY_SIZE(gx_modes); i++) {
		const struct gx_mode *g = &gx_modes[i];

		if (!!(m->flags & DRM_MODE_FLAG_INTERLACE) == g->interlaced &&
		    m->hdisplay == g->hdisplay && m->vdisplay == g->vdisplay &&
		    m->htotal == g->htotal && m->vtotal == g->vtotal &&
		    m->hsync_start == g->hsync_start && m->hsync_end == g->hsync_end &&
		    m->vsync_start == g->vsync_start && m->vsync_end == g->vsync_end &&
		    m->clock == g->clock)	/* 1188 MHz / N: no 1000/1001 rates */
			return g;
	}
	return NULL;
}

/* ------------------------------------------------------------------------ */
/* HDMI glue: dw-hdmi with the vendor PHY sequence                          */
/* ------------------------------------------------------------------------ */

struct gx_hdmi {
	struct device *dev;
	struct regmap *regm;
	struct dw_hdmi *dw;
	struct dw_hdmi_plat_data pdata;
};

static const struct regmap_config gx_hdmi_regmap_config = {
	.reg_bits = 32,
	.val_bits = 8,
	.reg_stride = 1,
	.reg_shift = REGMAP_UPSHIFT(2),	/* byte registers on a 4-byte stride */
	.max_register = 0x7fff,
	.fast_io = true,
};

/* PLL settings per pixel clock: MPLL control, current, GMP (vendor values) */
static const struct {
	int clock;	/* kHz */
	u16 cpce, curr, gmp;
} gx_phy_pll[] = {
	{  27000, 0x01e0, 0x091c, 0x0000 },
	{  74250, 0x0140, 0x06dc, 0x0005 },
	{ 148500, 0x00a0, 0x06dc, 0x000a },
};

static int gx_phy_pll_index(int clock)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(gx_phy_pll); i++)
		if (clock == gx_phy_pll[i].clock)
			return i;
	return -1;
}

static int gx_hdmi_phy_init(struct dw_hdmi *dw, void *data,
			    const struct drm_display_info *display,
			    const struct drm_display_mode *mode)
{
	struct gx_hdmi *h = data;
	unsigned int stat;
	int i, ret;

	i = gx_phy_pll_index(capture_27mhz ? GX_CAPTURE_CLOCK : mode->clock);
	if (i < 0)
		return -EINVAL;

	/* power down, reset (active high on Gen2), test clear + I2C address */
	dw_hdmi_phy_gen2_txpwron(dw, 0);
	dw_hdmi_phy_gen2_pddq(dw, 1);
	dw_hdmi_phy_gen2_reset(dw);
	regmap_write(h->regm, HDMI_MC_HEACPHY_RST, 1);
	dw_hdmi_phy_i2c_set_addr(dw, GX_PHY_I2C_ADDR);

	dw_hdmi_phy_i2c_write(dw, 0x0070, 0x1e);
	dw_hdmi_phy_i2c_write(dw, 0x0800, 0x13);
	dw_hdmi_phy_i2c_write(dw, 0x0006, 0x19);
	dw_hdmi_phy_i2c_write(dw, 0x0004, 0x17);
	dw_hdmi_phy_i2c_write(dw, 0x8000, 0x05);
	dw_hdmi_phy_i2c_write(dw, gx_phy_pll[i].cpce, 0x06);
	dw_hdmi_phy_i2c_write(dw, gx_phy_pll[i].curr, 0x10);
	dw_hdmi_phy_i2c_write(dw, gx_phy_pll[i].gmp, 0x15);
	dw_hdmi_phy_i2c_write(dw, 0x8009, 0x09);
	dw_hdmi_phy_i2c_write(dw, 0x0210, 0x0e);

	/* HPD/RX sense on, power up */
	regmap_update_bits(h->regm, HDMI_PHY_CONF0, PHY_CONF0_GEN2_ENHPDRXSENSE,
			   PHY_CONF0_GEN2_ENHPDRXSENSE);
	dw_hdmi_phy_gen2_txpwron(dw, 1);
	dw_hdmi_phy_gen2_pddq(dw, 0);

	ret = regmap_read_poll_timeout(h->regm, HDMI_PHY_STAT0, stat,
				       stat & PHY_STAT0_TX_PHY_LOCK, 1000, 100000);
	if (ret) {
		dev_err(h->dev, "PHY PLL did not lock (%d kHz)\n", mode->clock);
		return ret;
	}

	/*
	 * The DVE drives active-low syncs in every mode; dw-hdmi set the frame
	 * composer's input polarity from the (CEA, positive) mode flags just
	 * before calling this. The mode itself stays untouched so dw-hdmi's
	 * AVI InfoFrame carries the right VIC. (Its HDCP-block polarity,
	 * A_VIDPOLCFG, is set the same way afterwards; with HDCP bypassed that
	 * makes no difference on the wire.)
	 */
	regmap_update_bits(h->regm, HDMI_FC_INVIDCONF,
			   FC_INVIDCONF_VSYNC_HIGH | FC_INVIDCONF_HSYNC_HIGH, 0);

	/* automatic packet scheduling, as the box's firmware sets it */
	regmap_write(h->regm, HDMI_FC_DATAUTO0, 0x10);
	regmap_write(h->regm, HDMI_FC_DATAUTO1, 0x01);
	regmap_write(h->regm, HDMI_FC_DATAUTO2, 0x11);
	return 0;
}

static void gx_hdmi_phy_disable(struct dw_hdmi *dw, void *data)
{
	dw_hdmi_phy_gen2_txpwron(dw, 0);
	dw_hdmi_phy_gen2_pddq(dw, 1);
}

static const struct dw_hdmi_phy_ops gx_hdmi_phy_ops = {
	.init		= gx_hdmi_phy_init,
	.disable	= gx_hdmi_phy_disable,
	.read_hpd	= dw_hdmi_phy_read_hpd,
	.update_hpd	= dw_hdmi_phy_update_hpd,
	.setup_hpd	= dw_hdmi_phy_setup_hpd,
};

static enum drm_mode_status gx_hdmi_mode_valid(struct dw_hdmi *dw, void *data,
					       const struct drm_display_info *info,
					       const struct drm_display_mode *mode)
{
	return gx_phy_pll_index(mode->clock) < 0 ? MODE_CLOCK_RANGE : MODE_OK;
}

static int gx_hdmi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *base;
	struct gx_hdmi *h;

	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	h->dev = dev;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);
	h->regm = devm_regmap_init_mmio(dev, base, &gx_hdmi_regmap_config);
	if (IS_ERR(h->regm))
		return PTR_ERR(h->regm);

	h->pdata.regm = h->regm;
	h->pdata.priv_data = h;
	h->pdata.mode_valid = gx_hdmi_mode_valid;
	h->pdata.phy_ops = &gx_hdmi_phy_ops;
	h->pdata.phy_name = "gx6605s-hdmi-phy";
	h->pdata.phy_data = h;
	h->pdata.phy_force_vendor = 1;
	h->pdata.disable_cec = 1;

	h->dw = dw_hdmi_probe(pdev, &h->pdata);
	if (IS_ERR(h->dw))
		return PTR_ERR(h->dw);

	platform_set_drvdata(pdev, h);
	return 0;
}

static void gx_hdmi_remove(struct platform_device *pdev)
{
	struct gx_hdmi *h = platform_get_drvdata(pdev);

	dw_hdmi_remove(h->dw);
}

static const struct of_device_id gx_hdmi_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-dw-hdmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, gx_hdmi_of_match);

static struct platform_driver gx_hdmi_driver = {
	.probe	= gx_hdmi_probe,
	.remove_new = gx_hdmi_remove,
	.driver	= {
		.name = "gx6605s-dw-hdmi",
		.of_match_table = gx_hdmi_of_match,
	},
};

/* ------------------------------------------------------------------------ */
/* VPU: CRTC, OSD primary plane, vpu-out bridge                             */
/* ------------------------------------------------------------------------ */

struct gx_drm {
	struct drm_device drm;
	struct device *dev;
	void __iomem *vpu;
	void __iomem *cfg;
	struct drm_plane plane;		/* OSD, primary */
	struct drm_plane vplane;	/* video, overlay */
	struct drm_property *interlace_prop;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_bridge bridge;	/* vpu-out */
	struct drm_bridge *hdmi_bridge;
	struct gx_hdmi *hdmi;

	u32 *heads;			/* 2 x OSD region head, coherent */
	dma_addr_t heads_dma;
	int head;

	/*
	 * vblank: IRQ 46 marks every second frame start; an hrtimer one frame
	 * period after it marks the frame in between
	 */
	struct hrtimer vbl_timer;
	ktime_t frame_period;
	bool vbl_on;

	/*
	 * Commit events go out at the first vblank at which the video plane's
	 * descriptor queue is empty, i.e. the VPU shows the new frame and no
	 * longer reads the old one; if a vblank finds it still queued, a short
	 * retry timer looks again.
	 */
	struct drm_pending_vblank_event *event;	/* under drm.event_lock */
	/*
	 * The new frame is on screen once its first descriptor is taken: for an
	 * interlaced frame its second field is still queued then (ev_left = 1).
	 * ev_left_next is set by the plane update, moved to ev_left with the event.
	 */
	unsigned int ev_left, ev_left_next;
	struct hrtimer retry_timer;

	struct dma_coherent_mem *boot_fb_pool;	/* holds the console's buffer */

	spinlock_t disp_lock;		/* PP_DISP_CTRL: status bits are W1C */
	unsigned int desc;		/* next display descriptor */
	u32 last_y, last_c, last_pitch, last_flags;	/* last descriptor queued */
	bool pp_on;
	bool out_ilace;			/* interlaced output mode */
	bool geom_ilace;		/* out_ilace when the plane geometry was set */
};

#define to_gx(x)	container_of(x, struct gx_drm, drm)

static inline u32 vrd(struct gx_drm *p, u32 off)
{
	return readl(p->vpu + off);
}

static inline void vwr(struct gx_drm *p, u32 off, u32 v)
{
	writel(v, p->vpu + off);
}

static inline void vrmw(struct gx_drm *p, u32 off, u32 clr, u32 set)
{
	vwr(p, off, (vrd(p, off) & ~clr) | set);
}

/* -- CRTC -- */

static enum drm_mode_status gx_crtc_mode_valid(struct drm_crtc *crtc,
					       const struct drm_display_mode *mode)
{
	return gx_find_mode(mode) ? MODE_OK : MODE_BAD;
}

static int gx_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	if (cs->enable && !gx_find_mode(&cs->adjusted_mode))
		return -EINVAL;
	return 0;
}

/* -- vblank -- */

static uint pp_debug;
module_param(pp_debug, uint, 0644);
MODULE_PARM_DESC(pp_debug, "1 = log interlaced commits' field-parity decisions, 2 = + every vblank tick");

/* the vblank timer fires this long after the nominal frame start */
#define VBL_LATE_NS		100000
#define VBL_RETRY_NS		500000

/* PP_DISP_CTRL read-modify-write that never acks a pending status by accident */
static void gx_disp_ctrl(struct gx_drm *p, u32 clr, u32 set)
{
	unsigned long flags;
	u32 v;

	spin_lock_irqsave(&p->disp_lock, flags);
	v = vrd(p, VPU_PP_DISP_CTRL) & ~DISP_FIELD_STATUS;
	vwr(p, VPU_PP_DISP_CTRL, (v & ~clr) | set);
	spin_unlock_irqrestore(&p->disp_lock, flags);
}

static unsigned int gx_pp_queued(struct gx_drm *p)
{
	return FIELD_GET(DISP_QUEUED, vrd(p, VPU_PP_DISP_CTRL));
}

/* send the pending commit event once the VPU has taken the queued frame */
static void gx_send_event(struct gx_drm *p, bool retry)
{
	struct drm_device *drm = &p->drm;
	unsigned long flags;

	spin_lock_irqsave(&drm->event_lock, flags);
	if (p->event) {
		/* a disabled plane takes nothing from the queue */
		if (!READ_ONCE(p->pp_on) || gx_pp_queued(p) <= p->ev_left) {
			drm_crtc_send_vblank_event(&p->crtc, p->event);
			drm_crtc_vblank_put(&p->crtc);
			p->event = NULL;
		} else if (retry) {
			hrtimer_start(&p->retry_timer, ns_to_ktime(VBL_RETRY_NS),
				      HRTIMER_MODE_REL_HARD);
		}
	}
	spin_unlock_irqrestore(&drm->event_lock, flags);
}

static void gx_vblank_tick(struct gx_drm *p)
{
	if (pp_debug & 2)
		dev_info(p->dev, "tick: scan %08x queued %u event %d\n", vrd(p, VPU_SCAN_LINE),
			 gx_pp_queued(p), !!p->event);
	drm_crtc_handle_vblank(&p->crtc);
	gx_send_event(p, true);
}

static irqreturn_t gx_vpu_irq(int irq, void *arg)
{
	struct gx_drm *p = arg;
	u32 v;

	spin_lock(&p->disp_lock);
	v = vrd(p, VPU_PP_DISP_CTRL);
	if (v & DISP_FIELD_STATUS)
		vwr(p, VPU_PP_DISP_CTRL, v);	/* acks exactly the bits that are set */
	spin_unlock(&p->disp_lock);
	if (!(v & DISP_FIELD_STATUS))
		return IRQ_NONE;

	/* the interrupt re-phases the free-running frame timer (see below) */
	if (READ_ONCE(p->vbl_on))
		hrtimer_start(&p->vbl_timer, ktime_add_ns(p->frame_period, VBL_LATE_NS),
			      HRTIMER_MODE_REL_HARD);
	gx_vblank_tick(p);
	return IRQ_HANDLED;
}

/*
 * One tick per frame: the field-start interrupt comes at most every second
 * frame (and in field play mode less often still), so the timer runs on its
 * own at the frame period and the interrupt, when it comes, re-phases it.
 */
static enum hrtimer_restart gx_vbl_timer(struct hrtimer *t)
{
	struct gx_drm *p = container_of(t, struct gx_drm, vbl_timer);

	if (!READ_ONCE(p->vbl_on) || !p->frame_period)
		return HRTIMER_NORESTART;
	gx_vblank_tick(p);
	hrtimer_forward_now(t, p->frame_period);
	return HRTIMER_RESTART;
}

static enum hrtimer_restart gx_retry_timer(struct hrtimer *t)
{
	struct gx_drm *rp = container_of(t, struct gx_drm, retry_timer);

	if (pp_debug & 2)
		dev_info(rp->dev, "retry: scan %08x queued %u\n", vrd(rp, VPU_SCAN_LINE),
			 gx_pp_queued(rp));
	gx_send_event(container_of(t, struct gx_drm, retry_timer), true);
	return HRTIMER_NORESTART;
}

static int gx_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct gx_drm *p = to_gx(crtc->dev);
	unsigned long flags;

	WRITE_ONCE(p->vbl_on, true);
	/* clear a stale status with the same write, so the first event is real */
	spin_lock_irqsave(&p->disp_lock, flags);
	vwr(p, VPU_PP_DISP_CTRL, vrd(p, VPU_PP_DISP_CTRL) | DISP_FIELD_STATUS |
				 DISP_FIELD_INT_EN);
	spin_unlock_irqrestore(&p->disp_lock, flags);
	if (p->frame_period)
		hrtimer_start(&p->vbl_timer, p->frame_period, HRTIMER_MODE_REL_HARD);
	return 0;
}

static void gx_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct gx_drm *p = to_gx(crtc->dev);

	WRITE_ONCE(p->vbl_on, false);
	gx_disp_ctrl(p, DISP_FIELD_INT_EN, 0);
	hrtimer_try_to_cancel(&p->vbl_timer);
}

/* DVE timing, pixel clock, VPU output ratio for one mode (no resets) */
static void gx_vout_set(struct gx_drm *p, const struct gx_mode *g,
			const struct drm_display_mode *m)
{
	void __iomem *cfg = p->cfg;
	u32 v, s, c;

	/* mode code, then bits 17/18 and bit 31 (the box's loader order) */
	v = (vrd(p, VOUT_CTRL) & ~0x800000ff) | g->code;
	vwr(p, VOUT_CTRL, v);
	vwr(p, VOUT_CTRL, v | BIT(17) | BIT(18));
	vwr(p, VOUT_CTRL, v | BIT(17) | BIT(18) | BIT(31));

	vrmw(p, VPU_EMPTY_GATE_1, 0x00ff0000, g->ratio << 16);

	/* pixel clock: gate, divider + load strobe, ungate, select, reset pulse */
	s = readl(cfg + CFG_SOURCE_SEL0);
	writel(s & ~BIT(5), cfg + CFG_SOURCE_SEL0);
	c = (readl(cfg + CFG_CLOCK_DIV0) & ~0xbf) | BIT(6) |
	    (capture_27mhz ? GX_CAPTURE_DIV : g->div);
	writel(c, cfg + CFG_CLOCK_DIV0);
	writel(c | BIT(7), cfg + CFG_CLOCK_DIV0);
	writel(c, cfg + CFG_CLOCK_DIV0);
	writel(s | BIT(5), cfg + CFG_SOURCE_SEL0);
	c &= ~0x700;
	writel(c, cfg + CFG_CLOCK_DIV0);
	writel(c & ~BIT(11), cfg + CFG_CLOCK_DIV0);
	writel(c | BIT(11), cfg + CFG_CLOCK_DIV0);

	vwr(p, VOUT_KICK, 0x5a);

	/* line and vsync: software registers (the code sets active + vertical) */
	vwr(p, VOUT_HTOTAL, m->htotal - 1);
	vwr(p, VOUT_HSYNC, ((m->hsync_end - m->hsync_start) / 2) << 16 |
			   (m->hsync_start - m->hdisplay) * 8);
	/* vertical: vsync per frame, or per field (DRM gives frame lines) */
	vwr(p, VOUT_VSYNC_START, g->vsync_start_line);
	vwr(p, VOUT_VSYNC_WIDTH, (m->vsync_end - m->vsync_start) / (g->interlaced ? 2 : 1));
	vwr(p, VOUT_VSYNC_BOT, g->vsync_bot);
	vwr(p, VOUT_FIELD_BOT, g->field_bot);
	vwr(p, VOUT_ACTIVE, g->active);
	vwr(p, VOUT_R44, g->r44);
	vwr(p, VOUT_R48, g->r48);
	vwr(p, VOUT_R88, g->r88);
	vrmw(p, VOUT_CLK_CTRL, 0x0f000000 | BIT(3) | BIT(4), g->clkctrl << 24);
}

static void gx_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct gx_drm *p = to_gx(crtc->dev);
	const struct drm_display_mode *m = &crtc->state->adjusted_mode;
	const struct gx_mode *g = gx_find_mode(m);

	if (g)
		gx_vout_set(p, g, m);
	p->out_ilace = g && g->interlaced;
	/* one tick per DVE frame start: per field on an interlaced output */
	p->frame_period = ns_to_ktime(div_u64((u64)m->crtc_htotal * m->crtc_vtotal *
					      1000000, (capture_27mhz ? GX_CAPTURE_CLOCK :
						       m->crtc_clock) * (p->out_ilace ? 2 : 1)));
	drm_crtc_vblank_on(crtc);
}

static void gx_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct gx_drm *p = to_gx(crtc->dev);

	/* the DVE keeps running (the HDMI TX side is powered down by dw-hdmi) */
	spin_lock_irq(&crtc->dev->event_lock);
	if (p->event) {
		drm_crtc_send_vblank_event(crtc, p->event);
		drm_crtc_vblank_put(crtc);
		p->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
	hrtimer_cancel(&p->retry_timer);
	drm_crtc_vblank_off(crtc);

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

/* page-flip / commit events: see gx_send_event() */
static void gx_crtc_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct gx_drm *p = to_gx(crtc->dev);
	struct drm_pending_vblank_event *ev = crtc->state->event;

	if (!ev)
		return;
	crtc->state->event = NULL;
	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->active && !p->event && drm_crtc_vblank_get(crtc) == 0) {
		p->event = ev;
		p->ev_left = p->ev_left_next;
	} else
		drm_crtc_send_vblank_event(crtc, ev);
	p->ev_left_next = 0;
	spin_unlock_irq(&crtc->dev->event_lock);
}

static const struct drm_crtc_helper_funcs gx_crtc_helper_funcs = {
	.mode_valid	= gx_crtc_mode_valid,
	.atomic_check	= gx_crtc_atomic_check,
	.atomic_enable	= gx_crtc_atomic_enable,
	.atomic_disable	= gx_crtc_atomic_disable,
	.atomic_flush	= gx_crtc_atomic_flush,
};

static const struct drm_crtc_funcs gx_crtc_funcs = {
	.reset			= drm_atomic_helper_crtc_reset,
	.destroy		= drm_crtc_cleanup,
	.set_config		= drm_atomic_helper_set_config,
	.page_flip		= drm_atomic_helper_page_flip,
	.atomic_duplicate_state	= drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_crtc_destroy_state,
	.enable_vblank		= gx_crtc_enable_vblank,
	.disable_vblank		= gx_crtc_disable_vblank,
};

/* -- OSD primary plane -- */

static const u32 gx_osd_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_RGB565,
};

static int gx_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs;
	struct drm_framebuffer *fb = ps->fb;
	unsigned int cpp;
	int ret;

	if (!ps->crtc)
		return 0;
	cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, false, true);
	if (ret || !ps->visible)
		return ret;

	cpp = fb->format->cpp[0];
	if (fb->pitches[0] % cpp || fb->pitches[0] / cpp > 4095)
		return -EINVAL;
	/* the OSD fetches in 8-byte units */
	if (((ps->src.x1 >> 16) * cpp + (ps->src.y1 >> 16) * fb->pitches[0] +
	     fb->offsets[0]) % 8)
		return -EINVAL;
	return 0;
}

static u32 hswap(u32 v)
{
	return (v << 16) | (v >> 16);
}

static void gx_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct gx_drm *p = to_gx(plane->dev);
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = ps->fb;
	unsigned int cpp = fb->format->cpp[0];
	unsigned int w = drm_rect_width(&ps->dst), h = drm_rect_height(&ps->dst);
	dma_addr_t addr = drm_fb_dma_get_gem_addr(fb, ps, 0);
	dma_addr_t head_dma;
	u32 hw[OSD_HEAD_WORDS], *head, sys, bs, req;
	int i;

	if (!ps->visible) {
		vrmw(p, VPU_OSD_CTRL, OSD_CTRL_EN, 0);
		return;
	}

	/* CTRL, CLUT, x range, y range, data, next (self), end + stride */
	if (cpp == 2) {
		hw[0] = (OSD_CM_RGB565 << 10) | (0x7f << 16) | BIT(23);
		bs = BYTESEQ_CDAB_GHEF;
	} else {
		hw[0] = (OSD_CM_TRUECOLOR << 10) | OSD_ARGB_CONVERT;
		if (!fb->format->has_alpha)
			hw[0] |= (0x7f << 16) | OSD_GLOBAL_ALPHA;	/* opaque */
		bs = BYTESEQ_ABCD_EFGH;
	}
	hw[1] = 0;
	hw[2] = (w - 1) << 16;
	hw[3] = (h - 1) << 16;
	hw[4] = addr;

	/* alternate between two heads so the VPU never reads a half-written one */
	p->head ^= 1;
	head = p->heads + p->head * 8;
	head_dma = p->heads_dma + p->head * 8 * sizeof(u32);
	hw[5] = head_dma;
	hw[6] = OSD_LIST_END | (fb->pitches[0] / cpp);
	if (fb->format->has_alpha)
		hw[6] |= OSD_ALPHA_RATIO_EN | (0xff << 16);
	/* the head is fetched with the same byte sequence as the pixels */
	for (i = 0; i < OSD_HEAD_WORDS; i++)
		WRITE_ONCE(head[i], cpp == 2 ? hswap(hw[i]) : hw[i]);
	wmb();

	sys = vrd(p, VPU_SYS_PARA);
	sys &= ~((0x3 << 20) | BIT(28) | (0x7 << 12));
	sys |= ((bs & 3) << 20) | ((bs >> 2) << 28) | ((bs & 7) << 12);
	vwr(p, VPU_SYS_PARA, sys);

	/* fetch request length: line bytes / 4, multiple of 128, 128..896 */
	req = clamp(w * cpp / 4 / 128 * 128, 128U, 896U);
	vrmw(p, VPU_BUFF_CTRL2, 0x7ff, req);

	vwr(p, VPU_OSD_POSITION, 0);
	vwr(p, VPU_OSD_VIEW_SIZE, (h << 16) | w);
	vwr(p, VPU_OSD_ZOOM, 0x10001000);	/* 1:1 */
	vwr(p, VPU_OSD_PHASE_0, 0x0000ff00);	/* no anti-flicker filter */
	vrmw(p, VPU_OSD_CTRL, OSD_CTRL_ANTI_FLICKER,
	     OSD_CTRL_ZOOM_MODE_EN_IPS | OSD_CTRL_ZOOM_MODE);
	vwr(p, VPU_OSD_FIRST_HEAD, head_dma);
	vrmw(p, VPU_OSD_CTRL, 0, OSD_CTRL_EN);
}

static void gx_plane_atomic_disable(struct drm_plane *plane, struct drm_atomic_state *state)
{
	vrmw(to_gx(plane->dev), VPU_OSD_CTRL, OSD_CTRL_EN, 0);
}

static const struct drm_plane_helper_funcs gx_plane_helper_funcs = {
	.atomic_check	= gx_plane_atomic_check,
	.atomic_update	= gx_plane_atomic_update,
	.atomic_disable	= gx_plane_atomic_disable,
};

static const struct drm_plane_funcs gx_plane_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.reset			= drm_atomic_helper_plane_reset,
	.atomic_duplicate_state	= drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_plane_destroy_state,
};

/* -- video (PP) overlay plane -- */

static const u32 gx_pp_formats[] = {
	DRM_FORMAT_NV12,
};

struct gx_pp_state {
	struct drm_plane_state base;
	unsigned int interlace;
};

static unsigned int gx_pp_interlace(const struct drm_plane_state *ps)
{
	return container_of(ps, struct gx_pp_state, base)->interlace;
}

static void gx_pp_reset(struct drm_plane *plane)
{
	struct gx_pp_state *s = kzalloc(sizeof(*s), GFP_KERNEL);

	if (plane->state) {
		__drm_atomic_helper_plane_destroy_state(plane->state);
		kfree(container_of(plane->state, struct gx_pp_state, base));
		plane->state = NULL;
	}
	if (s)
		__drm_atomic_helper_plane_reset(plane, &s->base);
}

static struct drm_plane_state *gx_pp_duplicate_state(struct drm_plane *plane)
{
	struct gx_pp_state *s;

	if (WARN_ON(!plane->state))
		return NULL;
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return NULL;
	__drm_atomic_helper_plane_duplicate_state(plane, &s->base);
	s->interlace = gx_pp_interlace(plane->state);
	return &s->base;
}

static void gx_pp_destroy_state(struct drm_plane *plane, struct drm_plane_state *ps)
{
	__drm_atomic_helper_plane_destroy_state(ps);
	kfree(container_of(ps, struct gx_pp_state, base));
}

static int gx_pp_set_property(struct drm_plane *plane, struct drm_plane_state *ps,
			      struct drm_property *prop, u64 val)
{
	if (prop != to_gx(plane->dev)->interlace_prop)
		return -EINVAL;
	container_of(ps, struct gx_pp_state, base)->interlace = val;
	return 0;
}

static int gx_pp_get_property(struct drm_plane *plane, const struct drm_plane_state *ps,
			      struct drm_property *prop, u64 *val)
{
	if (prop != to_gx(plane->dev)->interlace_prop)
		return -EINVAL;
	*val = gx_pp_interlace(ps);
	return 0;
}

static const struct drm_plane_funcs gx_pp_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.reset			= gx_pp_reset,
	.atomic_duplicate_state	= gx_pp_duplicate_state,
	.atomic_destroy_state	= gx_pp_destroy_state,
	.atomic_set_property	= gx_pp_set_property,
	.atomic_get_property	= gx_pp_get_property,
};

static const struct drm_prop_enum_list gx_interlace_names[] = {
	{ GX_PROGRESSIVE, "progressive" },
	{ GX_TOP_FIRST, "top-first" },
	{ GX_BOTTOM_FIRST, "bottom-first" },
};

/* the vendor's polyphase filter (sPhaseNomal), both directions */
static const u32 gx_pp_phase[64] = {
	0x10909010, 0x00ff0100, 0x01ff0200, 0x02ff0300, 0x03ff0400, 0x04ff0500,
	0x05fe0700, 0x06fe0800, 0x07fd0a00, 0x07fc0b00, 0x08fc0c00, 0x09fb0e00,
	0x09fa1001, 0x0af91201, 0x0bf81401, 0x0bf71501, 0x0cf61701, 0x0cf51801,
	0x0df41b02, 0x0df31c02, 0x0ef11f02, 0x0ef02002, 0x0fef2303, 0x0fed2503,
	0x10ec2703, 0x10ea2903, 0x10e92b04, 0x10e72d04, 0x11e53004, 0x11e33305,
	0x11e13505, 0x11df3705, 0x12de3a06, 0x12dc3c06, 0x12da3e06, 0x12d74106,
	0x12d54407, 0x12d34607, 0x12d14807, 0x12cf4b08, 0x12cd4d08, 0x12ca5008,
	0x12c85309, 0x12c65509, 0x12c35809, 0x12c15b0a, 0x12bf5d0a, 0x12bc600a,
	0x12ba630b, 0x12b7660b, 0x12b5680b, 0x12b26b0b, 0x12b06e0c, 0x12ad710c,
	0x12aa750d, 0x11a8760d, 0x11a5790d, 0x11a27d0e, 0x11a07f0e, 0x119d820e,
	0x109a840e, 0x1098870f, 0x10958a0f, 0x10928d0f,
};

struct gx_pp_geom {
	u32 sx, sy, sw, sh;	/* source window (sx multiple of 8, sy even) */
	u32 zoom_h, zoom_v;
	bool down_h, down_v;	/* 2:1 pre-downscale */
};

/* zoom = (src - 1) / (view - 1) in 4.12; > 4: halve the source first */
static int gx_pp_zoom(u32 src, u32 view, u32 *zoom, bool *down)
{
	*down = false;
	if (view < 2)
		return -EINVAL;
	*zoom = ((src - 1) << 12) / (view - 1);
	if (*zoom > PP_ZOOM_MAX) {
		*down = true;
		*zoom = (((src >> 1) - 1) << 12) / (view - 1);
		if (*zoom > PP_ZOOM_MAX)
			return -ERANGE;
	}
	return 0;
}

static int gx_pp_geometry(const struct drm_plane_state *ps, struct gx_pp_geom *g)
{
	u32 x2 = ps->src.x2 >> 16, y2 = ps->src.y2 >> 16;
	int ret;

	g->sx = (ps->src.x1 >> 16) & ~7;
	g->sy = (ps->src.y1 >> 16) & ~1;
	g->sw = x2 - g->sx;
	g->sh = y2 - g->sy;
	if (g->sw < 8 || g->sh < 2 || g->sw > 4095 || g->sh > 2047)
		return -EINVAL;
	ret = gx_pp_zoom(g->sw, drm_rect_width(&ps->dst), &g->zoom_h, &g->down_h);
	if (!ret)
		ret = gx_pp_zoom(g->sh, drm_rect_height(&ps->dst), &g->zoom_v, &g->down_v);
	return ret;
}

static int gx_pp_atomic_check(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = ps->fb;
	struct drm_crtc_state *cs;
	struct gx_pp_geom g;
	int ret;

	if (!ps->crtc)
		return 0;
	cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	/* 16x up .. 8x down */
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING / 16,
						  DRM_PLANE_NO_SCALING * 8, true, true);
	if (ret || !ps->visible)
		return ret;

	if (fb->pitches[0] != fb->pitches[1] || fb->pitches[0] % 8 ||
	    fb->pitches[0] > 0x3fff || fb->offsets[0] % 8 || fb->offsets[1] % 8)
		return -EINVAL;
	return gx_pp_geometry(ps, &g);
}

static void gx_pp_set_geometry(struct gx_drm *p, const struct drm_plane_state *ps,
			       const struct gx_pp_geom *g)
{
	u32 pitch = ps->fb->pitches[0];
	u32 sw = (g->down_h ? g->sw >> 1 : g->sw) & ~7;
	u32 sh = g->sh;
	u32 req = clamp(g->sw / 4 / 128 * 128, 128U, 896U);
	u32 ctrl, v_phase;
	int i;

	vwr(p, VPU_PP_FRAME_STRIDE, pitch);
	vrmw(p, VPU_BUFF_CTRL1, GENMASK(26, 16), req << 16);
	vwr(p, VPU_PP_POSITION, (ps->dst.y1 << 16) | ps->dst.x1);
	vwr(p, VPU_PP_VIEW_SIZE, (drm_rect_height(&ps->dst) << 16) | drm_rect_width(&ps->dst));
	vwr(p, VPU_PP_ZOOM, (g->zoom_v << 16) | g->zoom_h);
	vwr(p, VPU_PP_SOURCE_SIZE, (sh << 16) | sw);
	/*
	 * Progressive output: frames as they are, fields line-doubled and
	 * aligned (pp_vphase). Interlaced output (vendor gx3201vpp_view_port):
	 * a frame's bottom field starts one source line (vzoom) down; a field is
	 * shown as a field, offset only when scaled.
	 */
	if (!p->out_ilace)
		v_phase = gx_pp_interlace(ps) ? pp_vphase : 0;
	else if (!gx_pp_interlace(ps))
		v_phase = (g->zoom_v & 0x7fff) << 16;
	else if (g->zoom_v > PP_ZOOM_ONE)
		v_phase = (((g->zoom_v >> 1) - 2048) & 0x7fff) << 16;
	else
		v_phase = (2048 - (g->zoom_v >> 1)) & 0x7fff;
	vwr(p, VPU_PP_V_PHASE, v_phase);
	p->geom_ilace = p->out_ilace;
	vwr(p, VPU_PP_FILTER_SIGN, 0x99999);
	vwr(p, VPU_PP_PHASE_0_H, g->zoom_h == PP_ZOOM_ONE ? 0x00ff0000 : 0x00ff0100);
	vwr(p, VPU_PP_PHASE_0_V, g->zoom_v == PP_ZOOM_ONE ? 0x00ff0000 : 0x00ff0100);
	for (i = 0; i < 64; i++) {
		vwr(p, VPU_PP_PARA_H + 4 * i, gx_pp_phase[i]);
		vwr(p, VPU_PP_PARA_V + 4 * i, gx_pp_phase[i]);
	}
	ctrl = vrd(p, VPU_PP_CTRL) & ~(PP_CTRL_V_DOWNSCALE | PP_CTRL_H_DOWNSCALE |
				       PP_CTRL_MODE_UV);
	ctrl |= FIELD_PREP(PP_CTRL_MODE_UV, gx_pp_interlace(ps) ? 1 : 3);
	if (g->down_v)
		ctrl |= PP_CTRL_V_DOWNSCALE;
	if (g->down_h)
		ctrl |= PP_CTRL_H_DOWNSCALE;
	vwr(p, VPU_PP_CTRL, ctrl);
}

/* queue one display descriptor: both fields' line starts, frame or field */
static void gx_pp_queue(struct gx_drm *p, u32 y, u32 c, u32 pitch, u32 flags)
{
	u32 d = VPU_DISP_DESC(p->desc);

	p->desc = (p->desc + 1) % PP_NUM_DESC;
	p->last_y = y;
	p->last_c = c;
	p->last_pitch = pitch;
	p->last_flags = flags;
	vwr(p, d + DESC_Y_TOP, y);
	vwr(p, d + DESC_Y_BOTTOM, y + pitch);
	vwr(p, d + DESC_C_TOP, c);
	vwr(p, d + DESC_C_BOTTOM, c + pitch);
	vwr(p, d + DESC_FLAGS, flags);		/* queues it */
}

static void gx_pp_atomic_update(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct gx_drm *p = to_gx(plane->dev);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = ps->fb;
	u32 pitch, y, c;
	struct gx_pp_geom g;
	int i;

	if (!ps->visible) {
		vrmw(p, VPU_PP_CTRL, PP_CTRL_EN, 0);
		p->pp_on = false;
		return;
	}
	if (gx_pp_geometry(ps, &g))
		return;		/* checked already */
	pitch = fb->pitches[0];

	if (!p->pp_on) {
		/* empty the descriptor queue (outside the first lines, as the vendor) */
		gx_disp_ctrl(p, 0, DISP_QUEUE_RESET);
		for (i = 0; i < 2000 && (vrd(p, VPU_SCAN_LINE) & 0x7ff) < 50; i++)
			udelay(1);
		gx_disp_ctrl(p, DISP_QUEUE_RESET, 0);
		p->desc = 0;
		p->last_flags = DESC_FRAME;
	}
	if (!p->pp_on || !old->fb || old->fb->pitches[0] != pitch ||
	    gx_pp_interlace(old) != gx_pp_interlace(ps) || p->geom_ilace != p->out_ilace ||
	    !drm_rect_equals(&old->src, &ps->src) || !drm_rect_equals(&old->dst, &ps->dst))
		gx_pp_set_geometry(p, ps, &g);

	y = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr + fb->offsets[0] + g.sy * pitch + g.sx;
	c = drm_fb_dma_get_gem_obj(fb, 1)->dma_addr + fb->offsets[1] + g.sy / 2 * pitch + g.sx;
	/*
	 * Interlaced: the first field must land on the output parity that shows
	 * its field type (see pp_top_parity). The descriptor queued now is taken
	 * at the (queued + 1)th next frame start; the flag toggles at each.
	 */
	if (gx_pp_interlace(ps) && pp_top_parity >= 0 && p->pp_on &&
	    !(p->last_flags & DESC_FRAME)) {
		bool first_top = gx_pp_interlace(ps) == GX_TOP_FIRST;
		unsigned int f, q;

		do {
			f = !!(vrd(p, VPU_SCAN_LINE) & SCAN_FIELD);
			q = gx_pp_queued(p);
		} while (f != !!(vrd(p, VPU_SCAN_LINE) & SCAN_FIELD));
		bool hold = (f ^ ((q + 1) & 1)) != (first_top ? pp_top_parity : !pp_top_parity);

		if (pp_debug)
			dev_info(p->dev, "field commit: scan %08x f %u q %u%s\n",
				 vrd(p, VPU_SCAN_LINE), f, q, hold ? " HOLD" : "");
		if (hold)
			gx_pp_queue(p, p->last_y, p->last_c, p->last_pitch, p->last_flags);
	} else if (p->out_ilace && !gx_pp_interlace(ps) && pp_ilace_top >= 0 && p->pp_on) {
		/* woven frame, interlaced output: start on a top field (pp_ilace_top) */
		unsigned int f, q;

		do {
			f = !!(vrd(p, VPU_SCAN_LINE) & SCAN_FIELD);
			q = gx_pp_queued(p);
		} while (f != !!(vrd(p, VPU_SCAN_LINE) & SCAN_FIELD));
		bool hold = (f ^ ((q + 1) & 1)) != pp_ilace_top;

		if (pp_debug)
			dev_info(p->dev, "woven commit: scan %08x f %u q %u%s\n",
				 vrd(p, VPU_SCAN_LINE), f, q, hold ? " HOLD" : "");
		/* the previous frame one more field (the event waits for the new) */
		if (hold)
			gx_pp_queue(p, p->last_y, p->last_c, p->last_pitch, p->last_flags);
	}

	/* the frame shows once its first descriptor is taken (see ev_left) */
	spin_lock_irq(&p->drm.event_lock);
	p->ev_left_next = gx_pp_interlace(ps) ? 1 : 0;
	spin_unlock_irq(&p->drm.event_lock);

	/* a frame: one descriptor; an interlaced frame: its fields in order */
	switch (gx_pp_interlace(ps)) {
	case GX_TOP_FIRST:
		gx_pp_queue(p, y, c, pitch, DESC_TOP);
		gx_pp_queue(p, y, c, pitch, 0);
		break;
	case GX_BOTTOM_FIRST:
		gx_pp_queue(p, y, c, pitch, 0);
		gx_pp_queue(p, y, c, pitch, DESC_TOP);
		break;
	default:
		gx_pp_queue(p, y, c, pitch, DESC_FRAME);
		break;
	}

	if (!p->pp_on) {
		vrmw(p, VPU_PP_CTRL, 0, PP_CTRL_EN);
		p->pp_on = true;
	}
}

static void gx_pp_atomic_disable(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct gx_drm *p = to_gx(plane->dev);

	vrmw(p, VPU_PP_CTRL, PP_CTRL_EN, 0);
	p->pp_on = false;
}

static const struct drm_plane_helper_funcs gx_pp_helper_funcs = {
	.atomic_check	= gx_pp_atomic_check,
	.atomic_update	= gx_pp_atomic_update,
	.atomic_disable	= gx_pp_atomic_disable,
};

/* -- vpu-out bridge: YCbCr 4:4:4, active-low syncs, into dw-hdmi -- */

static int gx_bridge_attach(struct drm_bridge *bridge, enum drm_bridge_attach_flags flags)
{
	struct gx_drm *p = container_of(bridge, struct gx_drm, bridge);

	return drm_bridge_attach(bridge->encoder, p->hdmi_bridge, bridge, flags);
}

static u32 *gx_bridge_get_input_bus_fmts(struct drm_bridge *bridge,
					 struct drm_bridge_state *bs,
					 struct drm_crtc_state *cs,
					 struct drm_connector_state *conn,
					 u32 output_fmt, unsigned int *num)
{
	u32 *fmts;

	*num = 0;
	if (output_fmt != MEDIA_BUS_FMT_YUV8_1X24)
		return NULL;
	fmts = kmalloc(sizeof(*fmts), GFP_KERNEL);
	if (!fmts)
		return NULL;
	fmts[0] = MEDIA_BUS_FMT_YUV8_1X24;
	*num = 1;
	return fmts;
}

static const struct drm_bridge_funcs gx_bridge_funcs = {
	.attach				= gx_bridge_attach,
	.atomic_get_input_bus_fmts	= gx_bridge_get_input_bus_fmts,
	.atomic_duplicate_state		= drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state		= drm_atomic_helper_bridge_destroy_state,
	.atomic_reset			= drm_atomic_helper_bridge_reset,
};

/* -- DRM device -- */

static const struct drm_mode_config_funcs gx_mode_config_funcs = {
	.fb_create	= drm_gem_fb_create,
	.atomic_check	= drm_atomic_helper_check,
	.atomic_commit	= drm_atomic_helper_commit,
};

static const struct drm_mode_config_helper_funcs gx_mode_config_helpers = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

DEFINE_DRM_GEM_DMA_FOPS(gx_drm_fops);

static const struct drm_driver gx_drm_driver = {
	.driver_features	= DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops			= &gx_drm_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	.name			= "gx6605s",
	.desc			= "NationalChip GX6605S display",
	.date			= "20261218",
	.major			= 1,
	.minor			= 0,
};

/*
 * U-Boot's console framebuffer (a reserved, mapped region outside CMA) becomes
 * the DRM console's buffer: while fbdev sets up, the region is the device's
 * coherent pool, then the pool is detached again so that every later buffer
 * comes from CMA. That keeps 4 MB of CMA free for video. If fbdev did not
 * end up there (no fbdev, or a bigger one), the region goes back to the page
 * allocator instead - after the OSD stops reading U-Boot's picture.
 */
static struct reserved_mem *gx_boot_fb(struct gx_drm *p)
{
	struct device_node *np;
	struct reserved_mem *rmem;

	np = of_parse_phandle(p->dev->of_node, "nationalchip,boot-framebuffer", 0);
	if (!np)
		return NULL;
	rmem = of_reserved_mem_lookup(np);
	if (rmem && of_property_read_bool(np, "no-map"))
		rmem = NULL;
	of_node_put(np);
	return rmem;
}

static void gx_fbdev_setup(struct gx_drm *p)
{
	struct reserved_mem *rmem = gx_boot_fb(p);
	struct drm_fb_helper *fbh;
	bool used = false;
	u32 head;

	if (rmem && dma_declare_coherent_memory(p->dev, rmem->base, rmem->base, rmem->size))
		rmem = NULL;
	drm_fbdev_dma_setup(&p->drm, 16);
	if (!rmem)
		return;

	fbh = p->drm.fb_helper;
	if (fbh && fbh->buffer) {
		dma_addr_t a = to_drm_gem_dma_obj(fbh->buffer->gem)->dma_addr;

		used = a >= rmem->base && a < rmem->base + rmem->size;
	}
	if (used) {
		p->boot_fb_pool = p->dev->dma_mem;	/* keeps the console's buffer */
		p->dev->dma_mem = NULL;
		dev_info(p->dev, "console in the boot framebuffer at %pa\n", &rmem->base);
		return;
	}

	dma_release_coherent_memory(p->dev);
	head = vrd(p, VPU_OSD_FIRST_HEAD);
	if (head < p->heads_dma || head >= p->heads_dma + 2 * 8 * sizeof(u32))
		vrmw(p, VPU_OSD_CTRL, OSD_CTRL_EN, 0);	/* still U-Boot's picture */
	msleep(50);		/* a frame for the VPU to stop fetching from it */
	free_reserved_area(phys_to_virt(rmem->base),
			   phys_to_virt(rmem->base + rmem->size), -1,
			   "boot framebuffer");
}

static int gx_drm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *hdmi_np;
	struct platform_device *hdmi_pdev;
	struct resource *res;
	struct gx_drm *p;
	struct drm_device *drm;
	int ret, irq;

	hdmi_np = of_parse_phandle(dev->of_node, "nationalchip,hdmi", 0);
	if (!hdmi_np)
		return dev_err_probe(dev, -ENODEV, "no nationalchip,hdmi\n");
	hdmi_pdev = of_find_device_by_node(hdmi_np);
	of_node_put(hdmi_np);
	if (!hdmi_pdev)
		return -EPROBE_DEFER;

	p = devm_drm_dev_alloc(dev, &gx_drm_driver, struct gx_drm, drm);
	if (IS_ERR(p)) {
		put_device(&hdmi_pdev->dev);
		return PTR_ERR(p);
	}
	drm = &p->drm;
	p->dev = dev;
	p->hdmi = platform_get_drvdata(hdmi_pdev);
	put_device(&hdmi_pdev->dev);
	p->hdmi_bridge = of_drm_find_bridge(hdmi_pdev->dev.of_node);
	if (!p->hdmi || !p->hdmi_bridge)
		return -EPROBE_DEFER;

	p->vpu = devm_platform_ioremap_resource_byname(pdev, "vpu");
	if (IS_ERR(p->vpu))
		return PTR_ERR(p->vpu);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "cfg");
	if (!res)
		return -EINVAL;
	p->cfg = devm_ioremap(dev, res->start, resource_size(res));	/* shared */
	if (!p->cfg)
		return -ENOMEM;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	p->heads = dmam_alloc_coherent(dev, 2 * 8 * sizeof(u32), &p->heads_dma, GFP_KERNEL);
	if (!p->heads)
		return -ENOMEM;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	/* framebuffer limits (modes are checked separately): video plane fetch */
	drm->mode_config.min_width = 16;
	drm->mode_config.min_height = 16;
	drm->mode_config.max_width = 4095;
	drm->mode_config.max_height = 2047;
	drm->mode_config.preferred_depth = 16;
	drm->mode_config.funcs = &gx_mode_config_funcs;
	drm->mode_config.helper_private = &gx_mode_config_helpers;

	ret = drm_universal_plane_init(drm, &p->plane, 0, &gx_plane_funcs,
				       gx_osd_formats, ARRAY_SIZE(gx_osd_formats),
				       NULL, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&p->plane, &gx_plane_helper_funcs);
	drm_plane_create_zpos_immutable_property(&p->plane, 1);

	ret = drm_universal_plane_init(drm, &p->vplane, 0, &gx_pp_funcs,
				       gx_pp_formats, ARRAY_SIZE(gx_pp_formats),
				       NULL, DRM_PLANE_TYPE_OVERLAY, "video");
	if (ret)
		return ret;
	drm_plane_helper_add(&p->vplane, &gx_pp_helper_funcs);
	drm_plane_create_zpos_immutable_property(&p->vplane, 0);
	p->interlace_prop = drm_property_create_enum(drm, 0, "interlace", gx_interlace_names,
						     ARRAY_SIZE(gx_interlace_names));
	if (!p->interlace_prop)
		return -ENOMEM;
	drm_object_attach_property(&p->vplane.base, p->interlace_prop, GX_PROGRESSIVE);

	ret = drm_crtc_init_with_planes(drm, &p->crtc, &p->plane, NULL, &gx_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&p->crtc, &gx_crtc_helper_funcs);
	p->vplane.possible_crtcs = drm_crtc_mask(&p->crtc);

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	spin_lock_init(&p->disp_lock);
	hrtimer_init(&p->vbl_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL_HARD);
	p->vbl_timer.function = gx_vbl_timer;
	hrtimer_init(&p->retry_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL_HARD);
	p->retry_timer.function = gx_retry_timer;
	/* field-start interrupts off until DRM asks for vblank; video plane off */
	vwr(p, VPU_PP_DISP_CTRL, (vrd(p, VPU_PP_DISP_CTRL) & ~DISP_FIELD_INT_EN) |
				 DISP_FIELD_STATUS);
	vrmw(p, VPU_PP_CTRL, PP_CTRL_EN, 0);
	vwr(p, VPU_PP_BACK_COLOR, 0x108080);		/* black */
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, gx_vpu_irq, 0, dev_name(dev), p);
	if (ret)
		return ret;

	ret = drm_simple_encoder_init(drm, &p->encoder, DRM_MODE_ENCODER_TMDS);
	if (ret)
		return ret;
	p->encoder.possible_crtcs = drm_crtc_mask(&p->crtc);

	p->bridge.funcs = &gx_bridge_funcs;
	p->bridge.of_node = dev->of_node;
	ret = drm_bridge_attach(&p->encoder, &p->bridge, NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret, "bridge attach\n");

	/* the picture (boot logo) layer stays off */
	vrmw(p, VPU_PIC_CTRL, BIT(0), 0);

	drm_mode_config_reset(drm);
	drm_kms_helper_poll_init(drm);
	platform_set_drvdata(pdev, p);

	/* take over from the U-Boot console's simple-framebuffer */
	ret = drm_aperture_remove_framebuffers(&gx_drm_driver);
	if (ret)
		goto err_poll;

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_poll;
	gx_fbdev_setup(p);
	return 0;

err_poll:
	drm_kms_helper_poll_fini(drm);
	return ret;
}

static void gx_drm_remove(struct platform_device *pdev)
{
	struct gx_drm *p = platform_get_drvdata(pdev);

	if (p->boot_fb_pool)		/* the console's buffer is freed into it */
		p->dev->dma_mem = p->boot_fb_pool;
	drm_dev_unregister(&p->drm);
	drm_kms_helper_poll_fini(&p->drm);
	drm_atomic_helper_shutdown(&p->drm);
	hrtimer_cancel(&p->vbl_timer);
	hrtimer_cancel(&p->retry_timer);
}

static void gx_drm_shutdown(struct platform_device *pdev)
{
	struct gx_drm *p = platform_get_drvdata(pdev);

	if (p)
		drm_atomic_helper_shutdown(&p->drm);
}

static const struct of_device_id gx_drm_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-vpu" },
	{ }
};
MODULE_DEVICE_TABLE(of, gx_drm_of_match);

static struct platform_driver gx_drm_driver_pdev = {
	.probe		= gx_drm_probe,
	.remove_new	= gx_drm_remove,
	.shutdown	= gx_drm_shutdown,
	.driver		= {
		.name = "gx6605s-drm",
		.of_match_table = gx_drm_of_match,
	},
};

static struct platform_driver * const gx_drivers[] = {
	&gx_hdmi_driver,
	&gx_drm_driver_pdev,
};

static int __init gx_drm_init(void)
{
	return platform_register_drivers(gx_drivers, ARRAY_SIZE(gx_drivers));
}
module_init(gx_drm_init);

static void __exit gx_drm_exit(void)
{
	platform_unregister_drivers(gx_drivers, ARRAY_SIZE(gx_drivers));
}
module_exit(gx_drm_exit);

MODULE_DESCRIPTION("NationalChip GX6605S display (VPU + DesignWare HDMI)");
MODULE_LICENSE("GPL");
