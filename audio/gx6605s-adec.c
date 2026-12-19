// SPDX-License-Identifier: GPL-2.0
/*
 * NationalChip GX6605S audio decoder.
 *
 * The decoder is an OpenCores OR1200 MCU (237 MHz, 16 KiB I-cache, 4 KiB
 * D-cache, no MMU) at 0x04600000 that runs vendor codec firmware from SDRAM:
 * the MCU sees a 2 MiB window at "baseaddr" as its address 0 (reset vector
 * 0x100), reads compressed input from an ES ring and writes planar PCM
 * (big-endian 32-bit words, one plane per channel: s16 samples, or Q31 from
 * the Dolby firmware).
 * Host and MCU talk through the registers here (mailboxes, read/write
 * offsets, a task word with a "kick" bit) and one interrupt line.
 *
 * This driver runs the vendor's MPEG audio (MP1/MP2/MP3), AC-3, Dolby
 * (E-AC-3) or AAC firmware one frame per task and exposes it as
 * /dev/gxadec: write() the
 * elementary stream, read() interleaved s16 stereo (the firmwares downmix
 * multichannel streams themselves), see gx6605s-adec.h. Protocol notes (from the vendor
 * gx3201 HAL and the firmware) are kept outside this repository.
 *
 * Or, as an ALSA compress-offload device (card "GX6605S Offload"): write
 * the stream, the decoder's output is played by the I2S block in place
 * (gx6605s-offload.h), no PCM reaches user space; the timestamps report
 * samples decoded and played. Frames then never wrap in the PCM ring (the
 * I2S takes contiguous frames) and their room is reused once played.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <sound/compress_driver.h>
#include <sound/compress_params.h>
#include <sound/core.h>

#include "gx6605s-adec.h"
#include "gx6605s-offload.h"

#define R_EXPC		0x10c		/* ~ MCU program counter */
#define R_INTEN		0x114
#define R_INT		0x118		/* write 1 to clear */
#define R_BASEADDR	0x11c		/* [31:1] window base, bit 0 = run */
#define R_CTRL		0x120		/* task word */
#define R_ESA_START	0x140
#define R_ESA_SIZE	0x144
#define R_PCM_START	0x150
#define R_PCM_SIZE	0x154		/* one plane */
#define R_ESA_FRAME	0x158		/* where the next frame starts */
#define R_ESA_W		0x15c		/* last valid input byte (inclusive) */
#define R_PCM_W_START	0x168		/* where the next frame's PCM goes */
#define R_SDRAM1	0x188		/* params block */
#define R_FS		0x194		/* Hz */
#define R_BITRATE	0x198
#define R_ESA_R		0x19c		/* last consumed input byte */
#define R_PCM_W		0x1a4		/* last PCM byte written (per plane) */
#define R_DECODE_INFO	0x1a8		/* [30:16] error, [15:0] bytes needed */
#define R_ESA_SAVED_W	0x1b0		/* the R_ESA_W the firmware last saw */
#define R_CHANNELS	0x1b8		/* [7:0] channels, [31:16] frame length */
#define R_SDRAM2	0x1cc		/* params1 (sync info) block */

#define INT_DECODE_FINISH	BIT(0)
#define INT_NEED_DATA		BIT(1)
#define INT_EMPTY_FINISH	BIT(2)
#define INT_INIT_OK		BIT(4)
#define INT_RST_OK		BIT(5)
#define INT_USED		(INT_DECODE_FINISH | INT_NEED_DATA | INT_EMPTY_FINISH)

#define CTRL_TASK_DECODE	2
#define CTRL_RESTART		BIT(4)
#define CTRL_DATA_EMPTY		BIT(5)	/* end of input */
#define CTRL_FRAMES_1		(1 << 8)
#define CTRL_PARK		BIT(24)	/* ask the firmware to park (-> INT_RST_OK) */
#define CTRL_PLANAR		BIT(25)
#define CTRL_KICK		BIT(31)

#define OR_CLK		237000000
#define OR_VENDOR	0x200000	/* the vendor window: the firmware's stack at its top */
#define BLK_EXTRA	0x3000		/* + header, params, params1 */
#define ESA_SIZE	0x10000
#define ESA_SLACK	8		/* a full ring would look empty */
#define PLANE_SIZE	0x8000		/* 8192 samples per channel */
#define QLEN		64
#define BOUNCE_SAMPLES	1024
#define TASK_TIMEOUT_MS	1000	/* the Dolby firmware's first frame takes 240 ms */
#define SIL_BYTES	1024	/* offload: a zeroed tail in every plane, the I2S's silence */
#define PCM_EFF		(PLANE_SIZE - SIL_BYTES)

/*
 * The vendor (gx3201 SDK, 2013) firmwares. "win" = MCU window: what a
 * pattern-filled window showed the firmware touching (image, .bss, heap)
 * plus its stack, with margin. The firmwares write one PCM plane per output
 * channel; the downmix flags keep that at 2, "nplanes" is what the buffer
 * is sized for anyway (a missed downmix must not write past it).
 */
struct adec_codec {
	const char *name;
	const char *fw;
	u32 win;
	u32 p3;			/* params +0x0C ("adec_ctrl") */
	u32 nplanes;
	u32 frame_max;		/* bytes per plane of the largest frame */
	u8 rplane;		/* plane of the right channel (left: 0) */
	bool dolby;		/* Dolby header in the header block, Q31 samples */
};

#define FW_MPEG		"gx6605s/adec-mpeg12a.bin"
#define FW_AC3		"gx6605s/adec-ac3.bin"
#define FW_AAC		"gx6605s/adec-mpeg4-aac.bin"
#define FW_DOLBY	"gx6605s/adec-dolby51.bin"

static const struct adec_codec adec_codecs[] = {
	/* uses < 0x20000; always writes 2 planes (mono: two copies) */
	[GXADEC_CODEC_MPEG] = { "MPEG audio", FW_MPEG, SZ_256K, 0, 2, 1152 * 4, 1 },
	/* uses < 0x26000; ac3_mix_en = 1: Lo/Ro downmix (stereo unchanged) */
	[GXADEC_CODEC_AC3] = { "AC-3", FW_AC3, SZ_256K, 1, 8, 1536 * 4, 1 },
	/* uses < 0x5b000; mpeg4_format: bit 31 downmix, 1 = ADTS, 0 = LATM */
	[GXADEC_CODEC_AAC_ADTS] = { "AAC (ADTS)", FW_AAC, SZ_512K, BIT(31) | 1, 8, 2048 * 4, 1 },
	[GXADEC_CODEC_AAC_LATM] = { "AAC (LATM)", FW_AAC, SZ_512K, BIT(31) | 0, 8, 2048 * 4, 1 },
	/*
	 * "dolby51": the Dolby Digital Plus decoder (E-AC-3; it hangs on
	 * multichannel AC-3, which ac3.bin decodes). Uses < 0x90000 + 12 KiB
	 * of stack. Always writes the 6 planes of a 3/2+LFE layout, L C R Ls
	 * Rs LFE; with output mode 2/0 the Lo/Ro downmix is in L and R.
	 */
	[GXADEC_CODEC_EAC3] = { "E-AC-3", FW_DOLBY, SZ_512K + SZ_128K, 0, 8, 1536 * 4, 2, true },
};

/*
 * The Dolby firmware's options: 66 big-endian words in the header block,
 * params +0x0C = their window offset (vendor struct dolby_info_header, the
 * command line of Dolby's reference decoder: "-b", "-m" ... = flag word,
 * value word).
 */
#define DOLBY_B_EXIST		0	/* PCM word type given: */
#define DOLBY_PCMWORDTYPE	1	/* 0 (Q31) */
#define DOLBY_M_EXIST		15	/* output mode given: */
#define DOLBY_M			17	/* 2 = 2/0 */
#define DOLBY_FRAMEEND		29
#define DOLBY_S_EXIST		30	/* stereo downmix mode given: */
#define DOLBY_STEREOMODE	31	/* 1 Lt/Rt (the default), 2 Lo/Ro */
#define DOLBY_DDOUTBASE		63	/* DD (AC-3) re-encode output: DCV firmware only */
#define DOLBY_DDOUTLEN		64
#define DOLBY_DDOUTID		65

static bool vendor_window;
module_param(vendor_window, bool, 0444);
MODULE_PARM_DESC(vendor_window, "run the firmware in the vendor's 2 MiB window (no stack move)");

static unsigned int drop_frames;
module_param(drop_frames, uint, 0644);
MODULE_PARM_DESC(drop_frames, "frames to discard after (re)start or an error (vendor: 3)");

struct adec_frame {
	u64 pos;		/* input offset where its task started */
	u32 off;		/* start in each plane */
	u32 len;		/* bytes per plane = bytes of s16 stereo */
	u32 rate;
	u32 ch;
};

struct adec {
	struct device *dev;
	void __iomem *reg;
	int irq;
	struct miscdevice misc;
	struct mutex lock;	/* open/release/reset */
	struct mutex rlock, wlock;
	spinlock_t slock;	/* everything below, shared with the IRQ */
	wait_queue_head_t wq;
	struct timer_list wdt;
	bool opened;

	const struct adec_codec *codec;
	const struct firmware *fw;
	u32 win;		/* MCU window size */
	int stack_insn;		/* offset of crt0's stack setup to patch, or -1 */
	void *blk;
	dma_addr_t blk_p;
	u8 *esa;
	dma_addr_t esa_p;
	u8 *pcm;
	dma_addr_t pcm_p;
	s16 *bounce;

	enum gxadec_state state;
	u32 es_rd, es_wr;	/* the decoder's next input byte, ours */
	u32 pcm_wr;		/* the decoder's next PCM byte */
	struct adec_frame q[QLEN];
	unsigned int qh, qt;	/* oldest, next free */
	u32 q_off;		/* bytes of q[qh] already read */
	bool restart, eos;
	u8 head[8];		/* first bytes of the stream: a frame header for EOS */
	unsigned int head_len;
	unsigned int drop;
	u32 frames, errors, bitrate, rate, ch;
	u64 es_total, pcm_total;

	/* compress offload */
	bool offload;		/* this session plays through the I2S */
	struct snd_card *card;
	struct snd_compr compr;
	struct snd_compr_stream *cstream;
	unsigned int q_sub;	/* next frame to hand to the I2S */
	bool o_running, o_want_start, o_draining, o_drained;
	u32 o_rate;
	u64 o_decoded;		/* samples */
	u64 o_es_base;		/* stream bytes before the last decoder restart */
	struct work_struct o_work;
	struct mutex o_lock;	/* I2S start/stop (the work takes it, not a->lock) */
};

static u32 rd(struct adec *a, u32 o) { return readl(a->reg + o); }
static void wr(struct adec *a, u32 o, u32 v) { writel(v, a->reg + o); }

static void adec_dump(struct adec *a, const char *why)
{
	dev_err(a->dev, "%s: INT %08x INTEN %08x CTRL %08x BASE %08x PC %08x INFO %08x R %08x W %08x PCMW %08x\n",
		why, rd(a, R_INT), rd(a, R_INTEN), rd(a, R_CTRL), rd(a, R_BASEADDR),
		rd(a, R_EXPC), rd(a, R_DECODE_INFO), rd(a, R_ESA_R), rd(a, R_ESA_W),
		rd(a, R_PCM_W));
}

/* --- ring accounting (slock held) --- */

static u32 es_used(struct adec *a)
{
	return (a->es_wr - a->es_rd) & (ESA_SIZE - 1);
}

static u32 es_free(struct adec *a)
{
	u32 used = es_used(a);

	return used + ESA_SLACK >= ESA_SIZE ? 0 : ESA_SIZE - ESA_SLACK - used;
}

static unsigned int q_count(struct adec *a)
{
	return a->qt - a->qh;
}

static u32 pcm_rd(struct adec *a)
{
	return q_count(a) ? (a->q[a->qh % QLEN].off + a->q_off) & (PLANE_SIZE - 1) : a->pcm_wr;
}

static u32 pcm_free(struct adec *a)
{
	return PLANE_SIZE - ((a->pcm_wr - pcm_rd(a)) & (PLANE_SIZE - 1));
}

static u32 pcm_level(struct adec *a)
{
	unsigned int i;
	u32 n = 0;

	for (i = a->qh; i != a->qt; i++)
		n += a->q[i % QLEN].len;
	return n - a->q_off;
}

static bool adec_readable(struct adec *a)
{
	return q_count(a) || a->state == GXADEC_DONE || a->state == GXADEC_FAILED;
}

/* --- decoding (slock held) --- */

static void adec_kick(struct adec *a)
{
	u32 ctrl = rd(a, R_CTRL);

	if (ctrl & CTRL_KICK)
		dev_warn_ratelimited(a->dev, "kick while the previous task is pending\n");
	wr(a, R_ESA_FRAME, a->es_rd);
	wr(a, R_PCM_W_START, a->pcm_wr & ~3);
	wr(a, R_ESA_W, (a->es_wr - 1) & (ESA_SIZE - 1));
	ctrl = (ctrl & 0x7ffff0c0) | CTRL_PLANAR | CTRL_FRAMES_1 | CTRL_TASK_DECODE;
	if (a->restart)
		ctrl |= CTRL_RESTART;
	if (a->eos)
		ctrl |= CTRL_DATA_EMPTY;
	wr(a, R_CTRL, ctrl);
	wr(a, R_CTRL, ctrl | CTRL_KICK);
	a->state = GXADEC_DECODING;
	mod_timer(&a->wdt, jiffies + msecs_to_jiffies(TASK_TIMEOUT_MS));
}

/*
 * Offload: where the next frame can go - in one piece (no wrap: the I2S
 * plays contiguous frames) and over no frame that is still to be played.
 */
static bool adec_o_room(struct adec *a, u32 *at)
{
	u32 need = a->codec->frame_max, p = a->pcm_wr, tail;

	if (p + need > PCM_EFF)
		p = 0;
	*at = p;
	if (!q_count(a))
		return true;
	tail = a->q[a->qh % QLEN].off;
	if (tail < a->pcm_wr)		/* in use: [tail, pcm_wr) */
		return p == a->pcm_wr || p + need <= tail;
	if (tail > a->pcm_wr)		/* in use: [tail, end) + [0, pcm_wr) */
		return p == a->pcm_wr && p + need <= tail;
	return false;			/* frames queued, nothing between: full */
}

/* offload: decoded frames to the I2S queue, in order */
static void adec_o_submit(struct adec *a)
{
	while (a->o_running && a->q_sub != a->qt) {
		struct adec_frame *f = &a->q[a->q_sub % QLEN];

		if (gxi_offload_queue(f->off, f->len / 4))
			break;
		a->q_sub++;
	}
}

static void adec_try_kick(struct adec *a)
{
	u32 used;

	if (a->state != GXADEC_IDLE)
		return;
	used = es_used(a);
	if (!used) {
		if (a->eos) {
			a->state = GXADEC_DONE;
			wake_up_interruptible(&a->wq);
		}
		return;
	}
	if ((used < 4 && !a->eos) || q_count(a) >= QLEN)
		return;
	if (a->offload) {
		u32 at;

		if (!adec_o_room(a, &at))
			return;
		a->pcm_wr = at;
	} else if (pcm_free(a) < a->codec->frame_max + 4) {
		return;
	}
	adec_kick(a);
}

/* the firmware waits in NEED_DATA until R_ESA_W moves: tell it about new input */
static void adec_feed(struct adec *a)
{
	u32 saved, need, avail;

	wr(a, R_ESA_W, (a->es_wr - 1) & (ESA_SIZE - 1));
	saved = rd(a, R_ESA_SAVED_W);
	need = rd(a, R_DECODE_INFO) & 0xffff;
	avail = (a->es_wr - 1 - saved) & (ESA_SIZE - 1);
	if (avail >= need || (a->eos && avail)) {
		a->state = GXADEC_DECODING;
		mod_timer(&a->wdt, jiffies + msecs_to_jiffies(TASK_TIMEOUT_MS));
	}
}

static void adec_frame_done(struct adec *a)
{
	u32 err = (rd(a, R_DECODE_INFO) >> 16) & 0x7fff;
	u32 rd_new = (rd(a, R_ESA_R) + 1) & (ESA_SIZE - 1);
	u32 adv = (rd_new - a->es_rd) & (ESA_SIZE - 1);
	u64 pos = a->es_total;
	u32 e, len;

	if (adv > es_used(a)) {
		dev_warn_ratelimited(a->dev, "read pointer %#x beyond the input (%#x..%#x)\n",
				     rd_new, a->es_rd, a->es_wr);
		adv = es_used(a);
	}
	a->es_rd = (a->es_rd + adv) & (ESA_SIZE - 1);
	a->es_total += adv;
	a->frames++;
	if (err) {
		a->errors++;
		a->restart = true;
		a->drop = drop_frames;
		return;
	}
	a->restart = false;
	e = rd(a, R_PCM_W);
	len = (e + 1 - a->pcm_wr) & (PLANE_SIZE - 1);
	if (a->offload && (e + 1 <= a->pcm_wr || e + 1 > PCM_EFF)) {
		dev_warn_ratelimited(a->dev, "frame at %#x..%#x does not fit\n", a->pcm_wr, e);
		return;
	}
	a->bitrate = rd(a, R_BITRATE);
	if (a->drop) {
		a->drop--;		/* the next frame overwrites it */
		return;
	}
	if (!len)
		return;
	a->q[a->qt % QLEN] = (struct adec_frame){
		.pos = pos, .off = a->pcm_wr, .len = len, .rate = rd(a, R_FS),
		/* the Dolby firmware reports its output planes, always 6 */
		.ch = a->codec->dolby ? 2 : rd(a, R_CHANNELS) & 0xff,
	};
	if (a->q[a->qt % QLEN].ch > 2)
		dev_warn_ratelimited(a->dev, "%u channels, not downmixed: playing the first two\n",
				     a->q[a->qt % QLEN].ch);
	a->qt++;
	a->pcm_wr = (e + 1) & (PLANE_SIZE - 1);
	if (a->offload) {
		a->o_decoded += len / 4;
		if (!a->o_rate) {
			a->o_rate = rd(a, R_FS);
			if (a->o_want_start)
				schedule_work(&a->o_work);	/* the I2S needs the rate */
		} else if (rd(a, R_FS) != a->o_rate) {
			dev_warn_ratelimited(a->dev, "rate %u -> %u: played at %u\n", a->o_rate,
					     rd(a, R_FS), a->o_rate);
		}
		adec_o_submit(a);
	}
}

/* offload, slock held: drained = all input decoded and all of it played */
static bool adec_o_drained(struct adec *a)
{
	if (!a->o_draining || a->o_drained || a->state != GXADEC_DONE || q_count(a))
		return false;
	a->o_drained = true;
	return true;
}

static irqreturn_t adec_irq(int irq, void *data)
{
	struct adec *a = data;
	bool drained;
	u32 st;

	spin_lock(&a->slock);
	st = rd(a, R_INT) & rd(a, R_INTEN);
	if (!st) {
		spin_unlock(&a->slock);
		return IRQ_NONE;
	}
	wr(a, R_INT, st);
	if (st & INT_DECODE_FINISH) {
		adec_frame_done(a);
		a->state = GXADEC_IDLE;
	}
	if (st & INT_NEED_DATA) {
		a->state = GXADEC_NEED_DATA;
		timer_delete(&a->wdt);
		if (a->eos)
			wr(a, R_CTRL, (rd(a, R_CTRL) & ~CTRL_KICK) | CTRL_DATA_EMPTY);
		adec_feed(a);
	}
	if (st & INT_EMPTY_FINISH)
		a->state = GXADEC_DONE;
	if (a->state != GXADEC_DECODING)
		timer_delete(&a->wdt);
	adec_try_kick(a);
	drained = a->offload && adec_o_drained(a);
	spin_unlock(&a->slock);
	wake_up_interruptible(&a->wq);
	if (a->offload && a->cstream) {
		snd_compr_fragment_elapsed(a->cstream);	/* input room */
		if (drained)
			snd_compr_drain_notify(a->cstream);
	}
	return IRQ_HANDLED;
}

/* offload, I2S interrupt: the oldest frame handed over has been played */
static void adec_o_played(void *data)
{
	struct adec *a = data;
	unsigned long flags;
	bool drained;

	spin_lock_irqsave(&a->slock, flags);
	if (q_count(a) && a->qh != a->q_sub) {
		a->pcm_total += a->q[a->qh % QLEN].len;
		a->qh++;
	}
	adec_o_submit(a);
	adec_try_kick(a);		/* its room is free now */
	drained = adec_o_drained(a);
	spin_unlock_irqrestore(&a->slock, flags);
	if (drained && a->cstream)
		snd_compr_drain_notify(a->cstream);
}

static void adec_wdt(struct timer_list *t)
{
	struct adec *a = from_timer(a, t, wdt);
	unsigned long flags;

	spin_lock_irqsave(&a->slock, flags);
	if (a->state == GXADEC_DECODING) {
		adec_dump(a, "task timeout");
		a->state = GXADEC_FAILED;
	}
	spin_unlock_irqrestore(&a->slock, flags);
	wake_up_interruptible(&a->wq);
}

/* --- MCU start/stop (a->lock held, IRQ quiet) --- */

static void adec_hw_stop(struct adec *a)
{
	int i;

	timer_delete_sync(&a->wdt);
	wr(a, R_INTEN, 0);
	if (rd(a, R_BASEADDR) & 1) {
		/* let the firmware park in its I-cache before holding it in reset */
		wr(a, R_CTRL, (rd(a, R_CTRL) & ~CTRL_KICK) | CTRL_PARK);
		for (i = 0; i < 100 && !(rd(a, R_INT) & INT_RST_OK); i++)
			usleep_range(1000, 2000);
		if (!(rd(a, R_INT) & INT_RST_OK))
			adec_dump(a, "park timeout");
		wr(a, R_BASEADDR, rd(a, R_BASEADDR) & ~1);
	}
	wr(a, R_CTRL, 0);
	wr(a, R_INT, 0xffffffff);
}

static int adec_hw_start(struct adec *a)
{
	__be32 *params = a->blk + a->win + 0x1000;
	int i;

	adec_hw_stop(a);
	wr(a, R_BASEADDR, a->blk_p);
	memset(a->blk, 0, a->win + BLK_EXTRA);
	memcpy(a->blk, a->fw->data, a->fw->size);
	if (a->stack_insn >= 0)		/* l.movhi r1,hi(win - 4) */
		*(__be32 *)(a->blk + a->stack_insn) = cpu_to_be32(0x18200000 | ((a->win >> 16) - 1));
	params[0] = cpu_to_be32(OR_CLK);
	params[1] = cpu_to_be32(1000);	/* "dataless wait time" */
	params[3] = cpu_to_be32(a->codec->p3);
	if (a->codec->dolby) {
		__be32 *h = a->blk + a->win;

		h[DOLBY_B_EXIST] = cpu_to_be32(1);
		h[DOLBY_PCMWORDTYPE] = cpu_to_be32(0);
		h[DOLBY_M_EXIST] = cpu_to_be32(1);
		h[DOLBY_M] = cpu_to_be32(2);
		h[DOLBY_S_EXIST] = cpu_to_be32(1);
		h[DOLBY_STEREOMODE] = cpu_to_be32(2);
		h[DOLBY_FRAMEEND] = cpu_to_be32(0xffffffff);
		/* not written by this firmware; point it at the header block's tail */
		h[DOLBY_DDOUTBASE] = cpu_to_be32(a->win + 0x800);
		h[DOLBY_DDOUTLEN] = cpu_to_be32(0x800);
		h[DOLBY_DDOUTID] = cpu_to_be32(4);
		params[3] = cpu_to_be32(a->win);
	}
	wr(a, R_SDRAM1, a->blk_p + a->win + 0x1000);
	wr(a, R_SDRAM2, a->blk_p + a->win + 0x2000);
	wr(a, R_ESA_START, a->esa_p);
	wr(a, R_ESA_SIZE, ESA_SIZE);
	memset(a->pcm, 0, a->codec->nplanes * PLANE_SIZE);	/* offload: the silence tails */
	dma_sync_single_for_device(a->dev, a->pcm_p, a->codec->nplanes * PLANE_SIZE,
				   DMA_FROM_DEVICE);
	wr(a, R_PCM_START, a->pcm_p);
	wr(a, R_PCM_SIZE, PLANE_SIZE);
	wr(a, R_CTRL, CTRL_PLANAR);

	spin_lock_irq(&a->slock);
	a->state = GXADEC_IDLE;
	a->es_rd = a->es_wr = a->pcm_wr = 0;
	a->qh = a->qt = a->q_off = 0;
	a->restart = true;
	a->eos = false;
	a->head_len = 0;
	a->drop = drop_frames;
	a->frames = a->errors = a->bitrate = a->rate = a->ch = 0;
	a->es_total = a->pcm_total = 0;
	a->q_sub = 0;
	a->o_want_start = a->o_draining = a->o_drained = false;
	a->o_rate = 0;
	a->o_decoded = 0;
	spin_unlock_irq(&a->slock);

	wmb();
	wr(a, R_INT, 0xffffffff);
	wr(a, R_BASEADDR, a->blk_p | 1);
	for (i = 0; i < 250 && !(rd(a, R_INT) & INT_INIT_OK); i++)
		usleep_range(1000, 2000);
	if (!(rd(a, R_INT) & INT_INIT_OK)) {
		adec_dump(a, "firmware did not start");
		adec_hw_stop(a);
		return -ETIMEDOUT;
	}
	wr(a, R_INT, INT_INIT_OK);
	wr(a, R_INTEN, INT_USED);
	return 0;
}

/*
 * The vendor firmware runs in a 2 MiB window only because crt0 puts the
 * stack at its top (l.movhi r1,0x1f; l.ori r1,r1,0xfffc). The MPEG firmware
 * touches nothing but its image + .bss (< 0x20000) and < 4 KiB of stack
 * (pattern-fill test, all MPEG layers), so move the stack to the top of a
 * smaller window: 268 KiB of CMA instead of 2 MiB.
 */
static void adec_choose_window(struct adec *a)
{
	u32 want = a->codec->win, o;

	a->win = OR_VENDOR;
	a->stack_insn = -1;
	if (vendor_window || want < a->fw->size + SZ_64K)
		return;
	for (o = 0x100; o + 8 <= a->fw->size; o += 4) {
		if (be32_to_cpup((const __be32 *)(a->fw->data + o)) != 0x1820001f ||
		    be32_to_cpup((const __be32 *)(a->fw->data + o + 4)) != 0xa821fffc)
			continue;
		if (a->stack_insn >= 0) {	/* ambiguous: keep the vendor layout */
			a->stack_insn = -1;
			return;
		}
		a->stack_insn = o;
	}
	if (a->stack_insn >= 0) {
		a->win = want;
		dev_dbg(a->dev, "%s: %u KiB MCU window (stack moved, crt0 at %#x)\n",
			a->codec->name, want / 1024, a->stack_insn);
	} else
		dev_info(a->dev, "firmware stack setup not found, using the 2 MiB window\n");
}

/* --- file operations --- */

static void adec_free_bufs(struct adec *a)
{
	kfree(a->bounce);
	a->bounce = NULL;
	if (a->pcm)
		dma_free_noncoherent(a->dev, a->codec->nplanes * PLANE_SIZE, a->pcm, a->pcm_p,
				     DMA_FROM_DEVICE);
	if (a->esa)
		dma_free_noncoherent(a->dev, ESA_SIZE, a->esa, a->esa_p, DMA_TO_DEVICE);
	if (a->blk)
		dma_free_coherent(a->dev, a->win + BLK_EXTRA, a->blk, a->blk_p);
	a->pcm = a->esa = a->blk = NULL;
	release_firmware(a->fw);
	a->fw = NULL;
}

/* firmware + buffers for a->codec, then boot it (a->lock held) */
static int adec_setup(struct adec *a)
{
	int ret;

	ret = request_firmware(&a->fw, a->codec->fw, a->dev);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (a->fw->size < 0x200 || a->fw->size > OR_VENDOR / 2)
		goto err;
	adec_choose_window(a);
	ret = -ENOMEM;
	a->blk = dma_alloc_coherent(a->dev, a->win + BLK_EXTRA, &a->blk_p, GFP_KERNEL);
	/* input: cached too, written back after each write() */
	a->esa = dma_alloc_noncoherent(a->dev, ESA_SIZE, &a->esa_p, DMA_TO_DEVICE, GFP_KERNEL);
	/*
	 * PCM: cached, invalidated before each read (word by word from
	 * uncached memory, the conversion cost ~7% of the CPU at 48 kHz).
	 */
	a->pcm = dma_alloc_noncoherent(a->dev, a->codec->nplanes * PLANE_SIZE, &a->pcm_p,
				       DMA_FROM_DEVICE,
				    GFP_KERNEL);
	a->bounce = kmalloc_array(BOUNCE_SAMPLES, 2 * sizeof(s16), GFP_KERNEL);
	if (!a->blk || !a->esa || !a->pcm || !a->bounce)
		goto err;
	ret = adec_hw_start(a);
	if (ret)
		goto err;
	return 0;
err:
	adec_free_bufs(a);
	return ret;
}

static int adec_open(struct inode *inode, struct file *f)
{
	struct adec *a = container_of(f->private_data, struct adec, misc);
	int ret;

	mutex_lock(&a->lock);
	if (a->opened) {
		ret = -EBUSY;
		goto out;
	}
	a->codec = &adec_codecs[GXADEC_CODEC_MPEG];
	ret = adec_setup(a);
	if (ret)
		goto out;
	a->opened = true;
	f->private_data = a;
	nonseekable_open(inode, f);
out:
	mutex_unlock(&a->lock);
	return ret;
}

static int adec_release(struct inode *inode, struct file *f)
{
	struct adec *a = f->private_data;

	mutex_lock(&a->lock);
	adec_hw_stop(a);
	adec_free_bufs(a);
	a->opened = false;
	mutex_unlock(&a->lock);
	return 0;
}

/*
 * Big-endian PCM words to s16: the low half, or Q31 (Dolby): the top half
 * rounded on bit 15, saturated. Bytes, not be32_to_cpu() (a libgcc call
 * per word on this CPU), one loop per format.
 */
static void adec_convert(struct adec *a, u32 start, u32 n)
{
	const u8 *l = a->pcm, *r = a->pcm + a->codec->rplane * PLANE_SIZE;
	s16 *d = a->bounce;
	u32 i, o;

	if (!a->codec->dolby) {
		for (i = 0; i < n; i++) {
			o = (start + i * 4) & (PLANE_SIZE - 1);
			*d++ = (s16)(l[o + 2] << 8 | l[o + 3]);
			*d++ = (s16)(r[o + 2] << 8 | r[o + 3]);
		}
		return;
	}
	for (i = 0; i < n; i++) {
		const u8 *b;
		int c;

		o = (start + i * 4) & (PLANE_SIZE - 1);
		for (c = 0, b = l + o; c < 2; c++, b = r + o) {
			s32 v = (s16)(b[0] << 8 | b[1]);

			if ((b[2] & 0x80) && v != 0x7fff)
				v++;
			*d++ = v;
		}
	}
}

/* write len bytes of the input ring from o back to memory (the ring wraps) */
static void adec_esa_for_device(struct adec *a, u32 o, u32 len)
{
	u32 first = min(len, ESA_SIZE - o);

	dma_sync_single_range_for_device(a->dev, a->esa_p, o, first, DMA_TO_DEVICE);
	if (len > first)
		dma_sync_single_range_for_device(a->dev, a->esa_p, 0, len - first, DMA_TO_DEVICE);
}

/* drop stale cache lines over len bytes of a plane from o (the ring wraps) */
static void adec_pcm_for_cpu(struct adec *a, u32 plane, u32 o, u32 len)
{
	u32 first = min(len, PLANE_SIZE - o);

	dma_sync_single_range_for_cpu(a->dev, a->pcm_p, plane * PLANE_SIZE + o, first,
				      DMA_FROM_DEVICE);
	if (len > first)
		dma_sync_single_range_for_cpu(a->dev, a->pcm_p, plane * PLANE_SIZE, len - first,
					      DMA_FROM_DEVICE);
}

static ssize_t adec_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	struct adec *a = f->private_data;
	size_t done = 0;
	u32 rate = 0;
	int ret;

	count &= ~(size_t)3;
	if (!count)
		return 0;
	if (mutex_lock_interruptible(&a->rlock))
		return -ERESTARTSYS;
	if (!adec_readable(a)) {
		ret = -EAGAIN;
		if (f->f_flags & O_NONBLOCK)
			goto out;
		ret = wait_event_interruptible(a->wq, adec_readable(a));
		if (ret)
			goto out;
	}
	while (done < count) {
		struct adec_frame fr;
		u32 off, n;

		spin_lock_irq(&a->slock);
		if (!q_count(a)) {
			ret = a->state == GXADEC_FAILED && !done ? -EIO : 0;
			spin_unlock_irq(&a->slock);
			if (ret)
				goto out;
			break;
		}
		fr = a->q[a->qh % QLEN];
		off = a->q_off;
		spin_unlock_irq(&a->slock);
		if (rate && fr.rate != rate)
			break;		/* report the new rate first */
		rate = fr.rate;

		n = min3((fr.len - off) / 4, (u32)(count - done) / 4, (u32)BOUNCE_SAMPLES);
		rmb();
		adec_pcm_for_cpu(a, 0, (fr.off + off) & (PLANE_SIZE - 1), n * 4);
		adec_pcm_for_cpu(a, a->codec->rplane, (fr.off + off) & (PLANE_SIZE - 1), n * 4);
		adec_convert(a, (fr.off + off) & (PLANE_SIZE - 1), n);
		if (copy_to_user(buf + done, a->bounce, n * 4)) {
			ret = -EFAULT;
			goto out;
		}
		done += n * 4;

		spin_lock_irq(&a->slock);
		a->q_off += n * 4;
		if (a->q_off >= fr.len) {
			a->qh++;
			a->q_off = 0;
		}
		a->pcm_total += n * 4;
		adec_try_kick(a);
		spin_unlock_irq(&a->slock);
	}
	ret = done;
out:
	mutex_unlock(&a->rlock);
	return ret;
}

static bool adec_writable(struct adec *a)
{
	return es_free(a) || a->eos || a->state == GXADEC_FAILED;
}

static ssize_t adec_write(struct file *f, const char __user *buf, size_t count, loff_t *ppos)
{
	struct adec *a = f->private_data;
	size_t done = 0;
	int ret = 0;

	if (mutex_lock_interruptible(&a->wlock))
		return -ERESTARTSYS;
	while (done < count) {
		u32 wpos, n, n1;

		spin_lock_irq(&a->slock);
		if (a->eos || a->state == GXADEC_FAILED) {
			ret = a->eos ? -EPIPE : -EIO;
			spin_unlock_irq(&a->slock);
			break;
		}
		n = min_t(size_t, es_free(a), count - done);
		wpos = a->es_wr;
		spin_unlock_irq(&a->slock);
		if (!n) {
			if (done || (f->f_flags & O_NONBLOCK)) {
				ret = done ? 0 : -EAGAIN;
				break;
			}
			ret = wait_event_interruptible(a->wq, adec_writable(a));
			if (ret)
				break;
			continue;
		}
		n1 = min(n, ESA_SIZE - wpos);
		if (copy_from_user(a->esa + wpos, buf + done, n1) ||
		    copy_from_user(a->esa, buf + done + n1, n - n1)) {
			ret = -EFAULT;
			break;
		}
		adec_esa_for_device(a, wpos, n);
		for (n1 = 0; a->head_len < sizeof(a->head) && n1 < n; n1++)
			a->head[a->head_len++] = a->esa[(wpos + n1) & (ESA_SIZE - 1)];
		done += n;

		spin_lock_irq(&a->slock);
		a->es_wr = (a->es_wr + n) & (ESA_SIZE - 1);
		if (a->state == GXADEC_NEED_DATA)
			adec_feed(a);
		else
			adec_try_kick(a);
		spin_unlock_irq(&a->slock);
	}
	mutex_unlock(&a->wlock);
	return done ? done : ret;
}

static __poll_t adec_poll(struct file *f, poll_table *wait)
{
	struct adec *a = f->private_data;
	__poll_t mask = 0;

	poll_wait(f, &a->wq, wait);
	spin_lock_irq(&a->slock);
	if (adec_readable(a))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (es_free(a) && !a->eos)
		mask |= EPOLLOUT | EPOLLWRNORM;
	if (a->state == GXADEC_FAILED)
		mask |= EPOLLERR;
	spin_unlock_irq(&a->slock);
	return mask;
}

/*
 * End of input. The firmware only accepts a frame once it has seen the next
 * sync word, so append a copy of the stream's first frame header; it then
 * decodes the last frame and answers the next task with EMPTY_FINISH.
 */
static void adec_eos(struct adec *a)
{
	u32 i, n = sizeof(a->head);

	spin_lock_irq(&a->slock);
	if (a->eos || a->state == GXADEC_FAILED || a->state == GXADEC_DONE)
		goto out;
	if (es_used(a) && ESA_SIZE - 1 - es_used(a) >= n) {
		for (i = 0; i < n; i++)
			a->esa[(a->es_wr + i) & (ESA_SIZE - 1)] = i < a->head_len ? a->head[i] : 0;
		adec_esa_for_device(a, a->es_wr, n);
		a->es_wr = (a->es_wr + n) & (ESA_SIZE - 1);
	}
	a->eos = true;
	if (a->state == GXADEC_NEED_DATA) {
		wr(a, R_CTRL, (rd(a, R_CTRL) & ~CTRL_KICK) | CTRL_DATA_EMPTY);
		adec_feed(a);
	} else {
		adec_try_kick(a);
	}
out:
	spin_unlock_irq(&a->slock);
	wake_up_interruptible(&a->wq);
}

static long adec_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct adec *a = f->private_data;
	struct gxadec_info info = {};
	int ret;

	switch (cmd) {
	case GXADEC_GET_INFO:
		spin_lock_irq(&a->slock);
		if (q_count(a)) {
			const struct adec_frame *fr = &a->q[a->qh % QLEN];

			info.rate = fr->rate;
			info.channels = fr->ch;
			info.head_pos = fr->pos;
			info.head_len = fr->len;
			info.head_off = a->q_off;
		} else {
			info.head_pos = a->es_total;
		}
		if (!q_count(a) && a->qt) {
			info.rate = a->q[(a->qt - 1) % QLEN].rate;
			info.channels = a->q[(a->qt - 1) % QLEN].ch;
		}
		info.bitrate = a->bitrate;
		info.frames = a->frames;
		info.errors = a->errors;
		info.es_level = es_used(a);
		info.pcm_level = pcm_level(a);
		info.state = a->state;
		info.es_total = a->es_total;
		info.pcm_total = a->pcm_total;
		info.codec = a->codec - adec_codecs;
		spin_unlock_irq(&a->slock);
		return copy_to_user((void __user *)arg, &info, sizeof(info)) ? -EFAULT : 0;
	case GXADEC_EOS:
		/* the padding goes where write() copies to */
		if (mutex_lock_interruptible(&a->wlock))
			return -ERESTARTSYS;
		adec_eos(a);
		mutex_unlock(&a->wlock);
		return 0;
	case GXADEC_SET_CODEC:
		if (arg >= ARRAY_SIZE(adec_codecs))
			return -EINVAL;
		mutex_lock(&a->lock);
		mutex_lock(&a->rlock);
		mutex_lock(&a->wlock);
		adec_hw_stop(a);
		adec_free_bufs(a);
		a->codec = &adec_codecs[arg];
		ret = adec_setup(a);
		if (ret) {
			spin_lock_irq(&a->slock);
			a->state = GXADEC_FAILED;	/* no buffers: read/write fail */
			spin_unlock_irq(&a->slock);
		}
		mutex_unlock(&a->wlock);
		mutex_unlock(&a->rlock);
		mutex_unlock(&a->lock);
		wake_up_interruptible(&a->wq);
		return ret;
	case GXADEC_RESET:
		mutex_lock(&a->lock);
		mutex_lock(&a->rlock);
		mutex_lock(&a->wlock);
		ret = a->blk ? adec_hw_start(a) : -EIO;
		if (ret) {
			spin_lock_irq(&a->slock);
			a->state = GXADEC_FAILED;
			spin_unlock_irq(&a->slock);
		}
		mutex_unlock(&a->wlock);
		mutex_unlock(&a->rlock);
		mutex_unlock(&a->lock);
		wake_up_interruptible(&a->wq);
		return ret;
	}
	return -ENOTTY;
}

/* --- ALSA compress offload --- */

static int adec_o_start(struct adec *a)
{
	struct gxi_offload_cfg cfg = {
		.rate = a->o_rate,
		.ring = a->pcm_p,
		.stride = a->codec->rplane * PLANE_SIZE,
		.bits = a->codec->dolby ? 0x03 : 0x0c,
		.silence = PCM_EFF,
		.silence_words = SIL_BYTES / 4,
		.played = adec_o_played,
		.data = a,
	};
	int ret = 0;

	mutex_lock(&a->o_lock);
	if (a->o_running || !a->o_want_start)
		goto out;
	ret = gxi_offload_start(&cfg);
	if (ret) {
		dev_err(a->dev, "offload: I2S start at %u Hz: %d\n", a->o_rate, ret);
		goto out;
	}
	spin_lock_irq(&a->slock);
	a->o_running = true;
	adec_o_submit(a);
	spin_unlock_irq(&a->slock);
out:
	mutex_unlock(&a->o_lock);
	return ret;
}

static void adec_o_stop(struct adec *a)
{
	spin_lock_irq(&a->slock);
	a->o_want_start = false;	/* no new start from the work */
	spin_unlock_irq(&a->slock);
	cancel_work_sync(&a->o_work);
	mutex_lock(&a->o_lock);
	if (a->o_running) {
		spin_lock_irq(&a->slock);
		a->o_running = false;
		spin_unlock_irq(&a->slock);
		gxi_offload_stop();
	}
	mutex_unlock(&a->o_lock);
}

/*
 * The first frame told the rate after START: start the I2S now. No ioctl is
 * left to fail if it can't (a rate the HDMI link can't carry): stop the
 * stream with an error, which poll, write and drain then report.
 */
static void adec_o_work(struct work_struct *w)
{
	struct adec *a = container_of(w, struct adec, o_work);

	if (adec_o_start(a) && a->cstream)
		snd_compr_stop_error(a->cstream, SNDRV_PCM_STATE_XRUN);
}

static int adec_compr_open(struct snd_compr_stream *cs)
{
	struct adec *a = cs->private_data;
	int ret = 0;

	mutex_lock(&a->lock);
	if (a->opened)
		ret = -EBUSY;
	else
		a->opened = a->offload = true;
	a->cstream = ret ? a->cstream : cs;
	mutex_unlock(&a->lock);
	return ret;
}

static int adec_compr_free(struct snd_compr_stream *cs)
{
	struct adec *a = cs->private_data;

	mutex_lock(&a->lock);
	adec_o_stop(a);
	adec_hw_stop(a);
	if (a->codec)
		adec_free_bufs(a);
	a->codec = NULL;
	a->cstream = NULL;
	a->offload = a->opened = false;
	mutex_unlock(&a->lock);
	return 0;
}

static int adec_compr_set_params(struct snd_compr_stream *cs, struct snd_compr_params *p)
{
	struct adec *a = cs->private_data;
	struct snd_codec *c = &p->codec;
	int codec, ret;

	switch (c->id) {
	case SND_AUDIOCODEC_MP3:		/* any MPEG audio layer */
		codec = GXADEC_CODEC_MPEG;
		break;
	case SND_AUDIOCODEC_AAC:
		if (c->format == SND_AUDIOSTREAMFORMAT_MP4ADTS)
			codec = GXADEC_CODEC_AAC_ADTS;
		else if (c->format == SND_AUDIOSTREAMFORMAT_MP4LATM ||
			 c->format == SND_AUDIOSTREAMFORMAT_MP4LOAS)
			codec = GXADEC_CODEC_AAC_LATM;
		else
			return -EINVAL;
		break;
	case SND_AUDIOCODEC_BESPOKE:
		if (c->profile == GXADEC_BESPOKE_AC3)
			codec = GXADEC_CODEC_AC3;
		else if (c->profile == GXADEC_BESPOKE_EAC3)
			codec = GXADEC_CODEC_EAC3;
		else
			return -EINVAL;
		break;
	default:
		return -EINVAL;
	}
	/* the buffer is the input ring (room for the end-of-stream padding) */
	if ((u64)p->buffer.fragment_size * p->buffer.fragments > ESA_SIZE - 1024)
		return -EINVAL;

	mutex_lock(&a->lock);
	adec_o_stop(a);
	adec_hw_stop(a);
	if (a->codec)
		adec_free_bufs(a);
	a->codec = &adec_codecs[codec];
	ret = adec_setup(a);
	if (ret)
		a->codec = NULL;
	a->o_es_base = 0;
	mutex_unlock(&a->lock);
	return ret;
}

static int adec_compr_get_params(struct snd_compr_stream *cs, struct snd_codec *c)
{
	struct adec *a = cs->private_data;

	memset(c, 0, sizeof(*c));
	if (a->codec) {
		c->sample_rate = a->o_rate;
		c->ch_in = c->ch_out = 2;
	}
	return 0;
}

/* back to the start of a stream: decoder restarted, I2S stopped */
static int adec_o_reset(struct adec *a)
{
	int ret;

	adec_o_stop(a);
	ret = a->blk ? adec_hw_start(a) : -EIO;
	if (ret) {
		spin_lock_irq(&a->slock);
		a->state = GXADEC_FAILED;
		spin_unlock_irq(&a->slock);
	}
	return ret;
}

static int adec_compr_trigger(struct snd_compr_stream *cs, int cmd)
{
	struct adec *a = cs->private_data;
	bool drained;
	int ret = 0;

	mutex_lock(&a->lock);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		a->o_want_start = true;
		if (a->o_rate)			/* else once the first frame tells it */
			ret = adec_o_start(a);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
		ret = adec_o_reset(a);
		a->o_es_base = 0;		/* the core starts counting again too */
		break;
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		gxi_offload_pause(true);
		break;
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		gxi_offload_pause(false);
		break;
	case SND_COMPR_TRIGGER_DRAIN:
		spin_lock_irq(&a->slock);
		a->o_draining = true;
		spin_unlock_irq(&a->slock);
		adec_eos(a);
		spin_lock_irq(&a->slock);
		drained = adec_o_drained(a);
		spin_unlock_irq(&a->slock);
		if (drained)
			snd_compr_drain_notify(cs);
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&a->lock);
	return ret;
}

static int adec_compr_pointer(struct snd_compr_stream *cs, struct snd_compr_tstamp *t)
{
	struct adec *a = cs->private_data;
	u64 consumed;

	spin_lock_irq(&a->slock);
	consumed = min(a->o_es_base + a->es_total, cs->runtime->total_bytes_available);
	t->byte_offset = a->es_rd;
	t->copied_total = consumed;
	t->pcm_frames = a->o_decoded;
	t->sampling_rate = a->o_rate;
	spin_unlock_irq(&a->slock);
	t->pcm_io_frames = a->o_running ? gxi_offload_played() : 0;
	return 0;
}

/* stream bytes into the input ring (the core has checked there is room) */
static int adec_compr_copy(struct snd_compr_stream *cs, char __user *buf, size_t count)
{
	struct adec *a = cs->private_data;
	u32 wpos, n, n1;

	if (a->state == GXADEC_FAILED || !a->blk)
		return -EIO;
	if (a->eos) {				/* a new stream after a drain */
		mutex_lock(&a->lock);
		n = adec_o_reset(a);
		a->o_es_base = cs->runtime->total_bytes_available;
		mutex_unlock(&a->lock);
		if (n)
			return n;
	}
	spin_lock_irq(&a->slock);
	n = min_t(size_t, es_free(a), count);
	wpos = a->es_wr;
	spin_unlock_irq(&a->slock);
	n1 = min(n, ESA_SIZE - wpos);
	if (copy_from_user(a->esa + wpos, buf, n1) || copy_from_user(a->esa, buf + n1, n - n1))
		return -EFAULT;
	adec_esa_for_device(a, wpos, n);
	for (n1 = 0; a->head_len < sizeof(a->head) && n1 < n; n1++)
		a->head[a->head_len++] = a->esa[(wpos + n1) & (ESA_SIZE - 1)];

	spin_lock_irq(&a->slock);
	a->es_wr = (a->es_wr + n) & (ESA_SIZE - 1);
	if (a->state == GXADEC_NEED_DATA)
		adec_feed(a);
	else
		adec_try_kick(a);
	spin_unlock_irq(&a->slock);
	return n;
}

static const u32 adec_compr_codecs[] = {
	SND_AUDIOCODEC_MP3, SND_AUDIOCODEC_AAC, SND_AUDIOCODEC_BESPOKE,
};

static int adec_compr_get_caps(struct snd_compr_stream *cs, struct snd_compr_caps *caps)
{
	unsigned int i;

	memset(caps, 0, sizeof(*caps));
	caps->direction = SND_COMPRESS_PLAYBACK;
	caps->min_fragment_size = 256;
	caps->max_fragment_size = 16384;
	caps->min_fragments = 2;
	caps->max_fragments = 64;		/* buffer <= 63 KiB: the input ring */
	caps->num_codecs = ARRAY_SIZE(adec_compr_codecs);
	for (i = 0; i < ARRAY_SIZE(adec_compr_codecs); i++)
		caps->codecs[i] = adec_compr_codecs[i];
	return 0;
}

static int adec_compr_get_codec_caps(struct snd_compr_stream *cs,
				     struct snd_compr_codec_caps *cc)
{
	/* what the HDMI link carries: 32-48 kHz, 16-24 kHz through the I2S's 2x upsampler */
	static const u32 rates[] = { 16000, 22050, 24000, 32000, 44100, 48000 };
	struct snd_codec_desc *d = &cc->descriptor[0];
	unsigned int i;

	memset(&cc->descriptor, 0, sizeof(cc->descriptor));
	cc->num_descriptors = 1;
	for (i = 0; i < ARRAY_SIZE(rates); i++)
		d->sample_rates[i] = rates[i];
	d->num_sample_rates = ARRAY_SIZE(rates);
	d->max_ch = 2;
	switch (cc->codec) {
	case SND_AUDIOCODEC_MP3:
		d->modes = SND_AUDIOCHANMODE_MP3_MONO | SND_AUDIOCHANMODE_MP3_STEREO |
			   SND_AUDIOCHANMODE_MP3_JOINTSTEREO | SND_AUDIOCHANMODE_MP3_DUAL;
		break;
	case SND_AUDIOCODEC_AAC:
		d->max_ch = 6;			/* downmixed */
		d->profiles = SND_AUDIOPROFILE_AAC;
		d->formats = SND_AUDIOSTREAMFORMAT_MP4ADTS | SND_AUDIOSTREAMFORMAT_MP4LATM |
			     SND_AUDIOSTREAMFORMAT_MP4LOAS;
		break;
	case SND_AUDIOCODEC_BESPOKE:
		d->max_ch = 6;
		d->profiles = BIT(GXADEC_BESPOKE_AC3) | BIT(GXADEC_BESPOKE_EAC3);
		d->num_sample_rates = 3;		/* 32/44.1/48 kHz */
		memmove(d->sample_rates, d->sample_rates + 6, 3 * sizeof(u32));
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static struct snd_compr_ops adec_compr_ops = {
	.open = adec_compr_open,
	.free = adec_compr_free,
	.set_params = adec_compr_set_params,
	.get_params = adec_compr_get_params,
	.trigger = adec_compr_trigger,
	.pointer = adec_compr_pointer,
	.copy = adec_compr_copy,
	.get_caps = adec_compr_get_caps,
	.get_codec_caps = adec_compr_get_codec_caps,
};

static const struct file_operations adec_fops = {
	.owner = THIS_MODULE,
	.open = adec_open,
	.release = adec_release,
	.read = adec_read,
	.write = adec_write,
	.poll = adec_poll,
	.unlocked_ioctl = adec_ioctl,
};

static int adec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct adec *a;
	int ret;

	a = devm_kzalloc(dev, sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	a->dev = dev;
	a->reg = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(a->reg))
		return PTR_ERR(a->reg);
	a->irq = platform_get_irq(pdev, 0);
	if (a->irq < 0)
		return a->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	mutex_init(&a->lock);
	mutex_init(&a->rlock);
	mutex_init(&a->wlock);
	spin_lock_init(&a->slock);
	init_waitqueue_head(&a->wq);
	timer_setup(&a->wdt, adec_wdt, 0);

	/* the MCU comes out of reset held (baseaddr bit 0 = 0); keep it quiet */
	if (rd(a, R_BASEADDR) & 1)
		dev_warn(dev, "MCU running at probe (baseaddr %08x)\n", rd(a, R_BASEADDR));
	wr(a, R_INTEN, 0);
	wr(a, R_INT, 0xffffffff);
	ret = devm_request_irq(dev, a->irq, adec_irq, 0, dev_name(dev), a);
	if (ret)
		return ret;

	a->misc.minor = MISC_DYNAMIC_MINOR;
	a->misc.name = "gxadec";
	a->misc.fops = &adec_fops;
	a->misc.parent = dev;
	ret = misc_register(&a->misc);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, a);

	INIT_WORK(&a->o_work, adec_o_work);
	mutex_init(&a->o_lock);
	ret = snd_card_new(dev, -1, "GX6605SOffload", THIS_MODULE, 0, &a->card);
	if (ret)
		goto err_misc;
	strscpy(a->card->driver, "gx6605s-adec", sizeof(a->card->driver));
	strscpy(a->card->shortname, "GX6605S Offload", sizeof(a->card->shortname));
	strscpy(a->card->longname, "GX6605S audio decoder (compress offload to HDMI)",
		sizeof(a->card->longname));
	a->compr.ops = &adec_compr_ops;
	a->compr.private_data = a;
	ret = snd_compress_new(a->card, 0, SND_COMPRESS_PLAYBACK, "GX6605S Offload", &a->compr);
	if (!ret)
		ret = snd_card_register(a->card);
	if (ret) {
		snd_card_free(a->card);
		goto err_misc;
	}
	dev_info(dev, "OR1200 audio decoder, irq %d, /dev/%s, compress offload on card %d\n",
		 a->irq, a->misc.name, a->card->number);
	return 0;

err_misc:
	misc_deregister(&a->misc);
	return ret;
}

static void adec_remove(struct platform_device *pdev)
{
	struct adec *a = platform_get_drvdata(pdev);

	snd_card_free(a->card);
	misc_deregister(&a->misc);
	timer_shutdown_sync(&a->wdt);
}

static const struct of_device_id adec_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-adec" },
	{ }
};
MODULE_DEVICE_TABLE(of, adec_of_match);

static struct platform_driver adec_driver = {
	.probe = adec_probe,
	.remove = adec_remove,
	.driver = {
		.name = "gx6605s-adec",
		.of_match_table = adec_of_match,
	},
};
module_platform_driver(adec_driver);

MODULE_FIRMWARE(FW_MPEG);
MODULE_FIRMWARE(FW_AC3);
MODULE_FIRMWARE(FW_AAC);
MODULE_FIRMWARE(FW_DOLBY);
MODULE_DESCRIPTION("NationalChip GX6605S audio decoder (OR1200 MCU)");
MODULE_LICENSE("GPL");
