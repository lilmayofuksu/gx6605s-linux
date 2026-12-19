// SPDX-License-Identifier: GPL-2.0
/*
 * NationalChip GX6605S I2S playback: ASoC CPU DAI + PCM for the "play" block
 * (I2S serializer, feeds the HDMI transmitter's I2S input) and its audio SDC
 * DMA, plus the audio top block, which runs a second DMA over the same ring
 * for the S/PDIF side.
 *
 * The ALSA buffer is the SDC ring. Every period is posted as one "frame"
 * (start/end/length + a two-step commit); the block keeps one posted frame
 * queued and raises INT bit 1 each time it takes the queued one, i.e. when the
 * frame before it has finished. Register sequences from the box's own eCos
 * audio-out driver (6605 branches):
 *  - INDATA[12:8] = sample size in bits (16; 15 plays silence, which is how
 *    the vendor stops), bit 5 = little endian, bit 4 = 0 interleaved.
 *  - clocks: DTO1 (I2S) and DTO2 (S/PDIF side) at fs * 256 from 1188 MHz.
 *  - stopping by refusing read requests mid-frame wedges the SDC.
 *
 * Offload (gx6605s-offload.h): the same frame mechanism plays the audio
 * decoder's planar big-endian output in place (INDATA bit 4 planar, endian
 * 0, sample field 0x0c / 0x03 as the vendor's audio-out driver sets for its
 * decoders; the SDC ring = the decoder's PCM ring, its size = the channel
 * stride). The card's PCM substream is opened in the kernel meanwhile, as
 * the OSS emulation does, so its hw_params configure the clocks and HDMI.
 * Below 32 kHz (MPEG-2 LSF, HE-AAC core rates) the block's 2x upsampler
 * (OUTDATA bit 3, planar only) plays it with the clocks and HDMI at twice
 * the rate, as the vendor does.
 */
#include <linux/anon_inodes.h>
#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "gx6605s-offload.h"

/* play block */
#define PLAY_DACINFO		0x00
#define PLAY_INDATA		0x04
#define  INDATA_CHANNELS	GENMASK(3, 0)
#define  INDATA_PLANAR		BIT(4)
#define  INDATA_ENDIAN		GENMASK(6, 5)
#define  INDATA_BITS		GENMASK(12, 8)
#define PLAY_OUTDATA		0x08
#define  OUTDATA_SOURCE		GENMASK(7, 6)	/* 0 PCM, 1 VOLUME as constant */
#define  OUTDATA_UPSAMPLE	BIT(3)
#define PLAY_CHSEL		0x0c
#define PLAY_VOLUME		0x10
#define PLAY_FIFOCTRL		0x14
#define  FIFOCTRL_NOREAD	BIT(2)
#define PLAY_INTEN		0x1c
#define PLAY_INT		0x20
#define  INT_FRAME		BIT(1)		/* posted frame taken */
#define  INT_ALL		0xf
/* audio SDC */
#define SDC_BUF_START		0x00
#define SDC_BUF_SIZE		0x04
#define SDC_RD			0x08
#define SDC_NEW_START		0x0c
#define SDC_NEW_END		0x10
#define SDC_NEW_LEN		0x1c
#define SDC_COMMIT		0x30		/* bit 1 before, bit 2 after a frame */
/* audio top block */
#define ATOP_CTRL		0x00		/* [2:0] S/PDIF source, bit 7 HDMI source */
#define ATOP_CFG		0x04
#define  ATOP_CFG_BITS		GENMASK(12, 8)
#define  ATOP_CFG_COMMIT	BIT(30)
#define ATOP_C			0x0c
#define ATOP_FSTART		0x38
#define ATOP_FEND		0x3c
#define ATOP_BASE		0x40
#define ATOP_SIZE		0x44
#define ATOP_FLEN		0x6c
/* clock/config block */
#define CFG_GATE_CLR		0x20
#define CFG_DTO1		0x28
#define CFG_DTO2		0x2c
#define CFG_SRC_SEL		0x170
#define DTO_REF_HZ		1188000000ULL

struct gxi {
	struct device *dev;
	void __iomem *play, *sdc, *atop, *cfg;
	struct snd_pcm_substream *ss;
	spinlock_t lock;
	unsigned int period_bytes, periods;
	unsigned int cur, queued, next;		/* playing, posted last, to post */
	unsigned int rate;
	ktime_t t_cur;				/* when cur started (0: not yet) */
	snd_pcm_uframes_t post_ptr;		/* stream position of the period posted next */
	bool running, first;

	/* offload */
	struct snd_pcm *pcm;
	struct mutex olock;			/* start/stop */
	bool offload, o_paused;
	struct gxi_offload_cfg ocfg;
	struct file *ofile;
	struct snd_pcm_substream *oss;
	struct gxi_oframe { u32 off, words; bool real, valid; } o_play, o_next;
	struct { u32 off, words; } oq[16];	/* queued, not posted yet */
	unsigned int oq_h, oq_n;
	u64 o_done;				/* words of real frames played */
	ktime_t o_t;				/* when o_play started */
};

static struct gxi *gxi_inst;

static void setf(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | (val & mask), reg);
}

static void dto_set(struct gxi *g, unsigned int off, unsigned int fs)
{
	u32 v = div_u64((u64)fs * 256 << 30, DTO_REF_HZ) & 0x3fffffff;

	writel(0, g->cfg + off);
	writel(0x80000000 | v, g->cfg + off);
	writel(0xc0000000 | v, g->cfg + off);	/* load */
	writel(0x80000000 | v, g->cfg + off);
}

/* module init and I2S port setup: 256 fs MCLK, 64 fs BCLK, I2S */
static void gxi_hw_init(struct gxi *g)
{
	writel(0x76543210, g->play + PLAY_CHSEL);
	setf(g->atop + ATOP_CTRL, 0x707, 0);
	writel((readl(g->atop + ATOP_CFG) & 0xbff0ffff) | BIT(20), g->atop + ATOP_CFG);
	setf(g->play + PLAY_INDATA, INDATA_CHANNELS, 1);
	writel(0, g->play + PLAY_VOLUME);
	setf(g->play + PLAY_DACINFO, 0x7f, (0 << 4) | (2 << 2) | 0);
	setf(g->play + PLAY_OUTDATA, 0x7, (3 << 1) | 1);
	setf(g->play + PLAY_FIFOCTRL, FIFOCTRL_NOREAD, FIFOCTRL_NOREAD);
	setf(g->play + PLAY_INTEN, INT_FRAME, 0);
	writel(INT_ALL, g->play + PLAY_INT);
}

static void gxi_hw_run(struct gxi *g)
{
	setf(g->atop + ATOP_CTRL, 0x3f << 16, 0);
	setf(g->play + PLAY_INDATA, INDATA_PLANAR | INDATA_ENDIAN, FIELD_PREP(INDATA_ENDIAN, 1));
	setf(g->play + PLAY_OUTDATA, OUTDATA_SOURCE | OUTDATA_UPSAMPLE, 0);
	setf(g->play + PLAY_FIFOCTRL, (7 << 5) | BIT(4) | BIT(3), (1 << 5) | BIT(4) | BIT(3));
	writel(INT_ALL, g->play + PLAY_INT);
	setf(g->play + PLAY_INTEN, INT_FRAME, INT_FRAME);
	setf(g->play + PLAY_FIFOCTRL, FIFOCTRL_NOREAD, 0);
	setf(g->atop + ATOP_CTRL, BIT(31), 0);
	setf(g->atop + ATOP_CFG, BIT(4) | (3 << 5), BIT(4));
	writel(0x200, g->atop + ATOP_C);
	setf(g->atop + ATOP_CTRL, 0x7, 3);			/* S/PDIF: PCM, own DMA */
	setf(g->play + PLAY_INDATA, INDATA_CHANNELS, 1);	/* 2 channels */
}

/* the vendor's stop: silence (15-bit samples), no more frames, queue drains */
static void gxi_hw_stop(struct gxi *g)
{
	setf(g->play + PLAY_INTEN, INT_FRAME, 0);
	setf(g->play + PLAY_INDATA, INDATA_BITS, FIELD_PREP(INDATA_BITS, 15));
	setf(g->atop + ATOP_CFG, ATOP_CFG_BITS | ATOP_CFG_COMMIT, FIELD_PREP(ATOP_CFG_BITS, 15));
}

static void gxi_post(struct gxi *g, unsigned int idx)
{
	u32 start = idx * g->period_bytes, end = start + g->period_bytes - 1;
	u32 words = g->period_bytes / 4;

	setf(g->atop + ATOP_CFG, ATOP_CFG_BITS | ATOP_CFG_COMMIT, FIELD_PREP(ATOP_CFG_BITS, 16));
	writel(start, g->atop + ATOP_FSTART);
	writel(end, g->atop + ATOP_FEND);
	setf(g->atop + ATOP_FLEN, 0xffff, words);
	setf(g->atop + ATOP_CFG, ATOP_CFG_COMMIT, ATOP_CFG_COMMIT);

	setf(g->sdc + SDC_COMMIT, BIT(1), BIT(1));
	setf(g->play + PLAY_INDATA, INDATA_BITS, FIELD_PREP(INDATA_BITS, 16));
	writel(start, g->sdc + SDC_NEW_START);
	writel(end, g->sdc + SDC_NEW_END);
	setf(g->sdc + SDC_NEW_LEN, 0xffff, words);
	setf(g->play + PLAY_INTEN, INT_FRAME, INT_FRAME);
	setf(g->sdc + SDC_COMMIT, BIT(2), BIT(2));
}

/* offload: post a frame of words 32-bit samples at off in each channel */
static void gxi_opost(struct gxi *g, u32 off, u32 words)
{
	setf(g->sdc + SDC_COMMIT, BIT(1), BIT(1));
	setf(g->play + PLAY_INDATA, INDATA_BITS, FIELD_PREP(INDATA_BITS, g->ocfg.bits));
	writel(off, g->sdc + SDC_NEW_START);
	writel(off + words * 4 - 1, g->sdc + SDC_NEW_END);
	setf(g->sdc + SDC_NEW_LEN, 0xffff, words);
	setf(g->play + PLAY_INTEN, INT_FRAME, INT_FRAME);
	setf(g->sdc + SDC_COMMIT, BIT(2), BIT(2));
}

/* the next queued frame, or silence while there is none (or paused) */
static void gxi_opost_next(struct gxi *g)
{
	if (g->oq_n && !g->o_paused) {
		g->o_next = (struct gxi_oframe){ g->oq[g->oq_h].off, g->oq[g->oq_h].words, true, true };
		g->oq_h = (g->oq_h + 1) % ARRAY_SIZE(g->oq);
		g->oq_n--;
	} else {
		g->o_next = (struct gxi_oframe){ g->ocfg.silence, g->ocfg.silence_words, false, true };
	}
	gxi_opost(g, g->o_next.off, g->o_next.words);
}

/*
 * The period about to be posted holds stale audio wherever the application
 * has not written yet (the end of a drain, an underrun): zero that part, or
 * the block plays a burst of old samples before the stop (a click).
 */
static void gxi_fill_silence(struct gxi *g)
{
	struct snd_pcm_runtime *rt = g->ss->runtime;
	snd_pcm_uframes_t period = rt->period_size, written;
	u32 off = g->next * g->period_bytes;

	written = rt->control->appl_ptr - g->post_ptr;
	if ((snd_pcm_sframes_t)written < 0)
		written += rt->boundary;
	if (written > rt->buffer_size)		/* behind the posting: nothing new */
		written = 0;
	if (written < period) {
		u32 from = frames_to_bytes(rt, written);

		memset(rt->dma_area + off + from, 0, g->period_bytes - from);
		dma_sync_single_range_for_device(g->dev, rt->dma_addr, off + from,
						 g->period_bytes - from, DMA_TO_DEVICE);
	}
	g->post_ptr += period;
	if (g->post_ptr >= rt->boundary)
		g->post_ptr -= rt->boundary;
}

static irqreturn_t gxi_irq(int irq, void *data)
{
	struct gxi *g = data;
	bool elapsed = false;

	if (!(readl(g->play + PLAY_INT) & INT_FRAME))
		return IRQ_NONE;
	writel(INT_ALL, g->play + PLAY_INT);	/* any set bit holds the line */

	spin_lock(&g->lock);
	if (g->offload) {
		/* o_next was taken: o_play has finished, o_next plays */
		bool done = g->o_play.valid && g->o_play.real;

		if (done)
			g->o_done += g->o_play.words;
		g->o_play = g->o_next;
		g->o_t = ktime_get();
		gxi_opost_next(g);
		spin_unlock(&g->lock);
		if (done)
			g->ocfg.played(g->ocfg.data);
		return IRQ_HANDLED;
	}
	if (g->running) {
		g->cur = g->queued;
		g->t_cur = ktime_get();
		gxi_fill_silence(g);
		gxi_post(g, g->next);
		g->queued = g->next;
		g->next = (g->next + 1) % g->periods;
		elapsed = !g->first;
		g->first = false;
	}
	spin_unlock(&g->lock);
	if (elapsed)
		snd_pcm_period_elapsed(g->ss);
	return IRQ_HANDLED;
}

static const struct snd_pcm_hardware gxi_pcm_hw = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = 256 * 1024,
	.period_bytes_min = 1024,
	.period_bytes_max = 65536,		/* frame length is 16 bits of words */
	.periods_min = 2,
	.periods_max = 64,
};

static int gxi_open(struct snd_soc_component *c, struct snd_pcm_substream *ss)
{
	struct gxi *g = snd_soc_component_get_drvdata(c);
	int ret;

	snd_soc_set_runtime_hwparams(ss, &gxi_pcm_hw);
	ret = snd_pcm_hw_constraint_step(ss->runtime, 0, SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 64);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_integer(ss->runtime, SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;
	g->ss = ss;
	return 0;
}

static int gxi_close(struct snd_soc_component *c, struct snd_pcm_substream *ss)
{
	struct gxi *g = snd_soc_component_get_drvdata(c);

	g->ss = NULL;
	return 0;
}

static int gxi_prepare(struct snd_soc_component *c, struct snd_pcm_substream *ss)
{
	struct gxi *g = snd_soc_component_get_drvdata(c);
	struct snd_pcm_runtime *rt = ss->runtime;
	size_t bytes = snd_pcm_lib_buffer_bytes(ss);

	g->period_bytes = snd_pcm_lib_period_bytes(ss);
	g->periods = rt->periods;
	g->rate = rt->rate;
	writel(rt->dma_addr, g->sdc + SDC_BUF_START);
	writel(bytes, g->sdc + SDC_BUF_SIZE);
	writel(rt->dma_addr, g->atop + ATOP_BASE);
	writel(bytes, g->atop + ATOP_SIZE);
	return 0;
}

static int gxi_trigger(struct snd_soc_component *c, struct snd_pcm_substream *ss, int cmd)
{
	struct gxi *g = snd_soc_component_get_drvdata(c);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&g->lock, flags);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		gxi_hw_run(g);
		gxi_post(g, 0);
		g->cur = g->queued = 0;
		g->t_cur = 0;			/* the first interrupt starts period 0 */
		g->post_ptr = ss->runtime->status->hw_ptr + ss->runtime->period_size;
		g->next = 1 % g->periods;
		g->first = true;
		g->running = true;
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		g->running = false;
		gxi_hw_stop(g);
		break;
	default:
		ret = -EINVAL;
	}
	spin_unlock_irqrestore(&g->lock, flags);
	return ret;
}

/*
 * The frame interrupt comes up to a DMA burst (64 bytes) before the DMA
 * moves on to the new frame: a position counted from it runs that far ahead
 * of the DMA, and a writer filling up to the position overwrites samples not
 * read yet (measured up to 10 frames ahead, heard as constant crackling).
 */
#define GXI_DMA_LAG_NS		(1 * NSEC_PER_MSEC)

/* frames surely read since t at rate (held back by the lag), at most max */
static u32 gxi_since(ktime_t t, unsigned int rate, u32 max)
{
	s64 ns = ktime_to_ns(ktime_sub(ktime_get(), t)) - GXI_DMA_LAG_NS;

	if (ns <= 0)
		return 0;
	return min_t(u64, div_u64((u64)ns * rate, NSEC_PER_SEC), max);
}

/*
 * The SDC read pointer cannot be trusted: it sits at 0x40 for as long as
 * the frame at the start of the ring plays and shows the ring size for a
 * moment at the wrap - a stall ALSA takes for lost interrupts (it adds a
 * lap: playback runs ahead, or the writer starves). The interrupt marks
 * when each period starts, so: that period, plus the time since, capped at
 * its end. Monotonic by construction.
 */
static snd_pcm_uframes_t gxi_pointer(struct snd_soc_component *c, struct snd_pcm_substream *ss)
{
	struct gxi *g = snd_soc_component_get_drvdata(c);
	u32 period = bytes_to_frames(ss->runtime, g->period_bytes);
	snd_pcm_uframes_t pos;
	unsigned long flags;

	spin_lock_irqsave(&g->lock, flags);
	pos = g->cur * period;
	if (g->running && g->t_cur)
		pos += gxi_since(g->t_cur, g->rate, period - 1);
	spin_unlock_irqrestore(&g->lock, flags);
	return pos;
}

static int gxi_pcm_construct(struct snd_soc_component *c, struct snd_soc_pcm_runtime *rtd)
{
	struct gxi *g = snd_soc_component_get_drvdata(c);

	g->pcm = rtd->pcm;			/* offload opens it in the kernel */
	/*
	 * Cached: uncached writes from WRITEI cost ~1% of the CPU at 48 kHz;
	 * the core writes the cache back after each transfer (EXPLICIT_SYNC,
	 * which also turns off mmap of the status/control pages).
	 */
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_NONCOHERENT, c->dev,
				       64 * 1024, 256 * 1024);
	return 0;
}

static const struct snd_soc_component_driver gxi_component = {
	.name = "gx6605s-i2s",
	.open = gxi_open,
	.close = gxi_close,
	.prepare = gxi_prepare,
	.trigger = gxi_trigger,
	.pointer = gxi_pointer,
	.pcm_construct = gxi_pcm_construct,
	.legacy_dai_naming = 1,
};

/* ---- offload: the audio decoder's output played in place ---- */

static const struct file_operations gxi_ofops = {
	.owner = THIS_MODULE,
};

static void gxi_param_mask(struct snd_pcm_hw_params *p, int var, unsigned int val)
{
	struct snd_mask *m = hw_param_mask(p, var);

	snd_mask_none(m);
	snd_mask_set(m, val);
}

static void gxi_param_int(struct snd_pcm_hw_params *p, int var, unsigned int val)
{
	struct snd_interval *i = hw_param_interval(p, var);

	i->min = i->max = val;
	i->openmin = i->openmax = 0;
	i->integer = 1;
	i->empty = 0;
}

int gxi_offload_start(const struct gxi_offload_cfg *cfg)
{
	struct gxi *g = gxi_inst;
	struct snd_pcm_hw_params *hp;
	bool up = cfg->rate < 32000;		/* the link runs at 2 x rate */
	unsigned long flags;
	int ret;

	if (!g || !g->pcm)
		return -ENODEV;
	mutex_lock(&g->olock);
	if (g->oss) {
		ret = -EBUSY;
		goto out;
	}
	g->ofile = anon_inode_getfile("gx6605s-offload", &gxi_ofops, NULL, O_RDWR | O_NONBLOCK);
	if (IS_ERR(g->ofile)) {
		ret = PTR_ERR(g->ofile);
		g->ofile = NULL;
		goto out;
	}
	/* the PCM device: busy for others now; its setup configures the HDMI side */
	mutex_lock(&g->pcm->open_mutex);
	ret = snd_pcm_open_substream(g->pcm, SNDRV_PCM_STREAM_PLAYBACK, g->ofile, &g->oss);
	mutex_unlock(&g->pcm->open_mutex);
	if (ret) {
		g->oss = NULL;
		if (ret == -EAGAIN)
			ret = -EBUSY;
		goto out_file;
	}
	hp = kmalloc(sizeof(*hp), GFP_KERNEL);
	if (!hp) {
		ret = -ENOMEM;
		goto out_close;
	}
	_snd_pcm_hw_params_any(hp);
	gxi_param_mask(hp, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
	gxi_param_mask(hp, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S16_LE);
	gxi_param_mask(hp, SNDRV_PCM_HW_PARAM_SUBFORMAT, SNDRV_PCM_SUBFORMAT_STD);
	gxi_param_int(hp, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
	gxi_param_int(hp, SNDRV_PCM_HW_PARAM_RATE, up ? 2 * cfg->rate : cfg->rate);
	gxi_param_int(hp, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, 1024);
	gxi_param_int(hp, SNDRV_PCM_HW_PARAM_PERIODS, 4);
	ret = snd_pcm_kernel_ioctl(g->oss, SNDRV_PCM_IOCTL_HW_PARAMS, hp);
	kfree(hp);
	if (!ret)
		ret = snd_pcm_kernel_ioctl(g->oss, SNDRV_PCM_IOCTL_PREPARE, NULL);
	if (ret) {
		dev_err(g->dev, "offload: PCM setup at %u Hz: %d\n", up ? 2 * cfg->rate : cfg->rate,
			ret);
		goto out_close;
	}

	/* the PCM stays prepared, never started: the I2S plays the decoder's ring */
	spin_lock_irqsave(&g->lock, flags);
	g->ocfg = *cfg;
	g->oq_h = g->oq_n = 0;
	g->o_play.valid = false;
	g->o_done = 0;
	g->o_paused = false;
	writel(cfg->ring, g->sdc + SDC_BUF_START);
	writel(cfg->stride, g->sdc + SDC_BUF_SIZE);
	gxi_hw_run(g);
	setf(g->atop + ATOP_CTRL, 0x7, 0);			/* no S/PDIF DMA */
	setf(g->play + PLAY_INDATA, INDATA_PLANAR | INDATA_ENDIAN, INDATA_PLANAR);
	setf(g->play + PLAY_OUTDATA, OUTDATA_UPSAMPLE, up ? OUTDATA_UPSAMPLE : 0);
	g->offload = true;
	gxi_opost_next(g);
	spin_unlock_irqrestore(&g->lock, flags);
	mutex_unlock(&g->olock);
	return 0;

out_close:
	mutex_lock(&g->pcm->open_mutex);
	snd_pcm_release_substream(g->oss);
	mutex_unlock(&g->pcm->open_mutex);
	g->oss = NULL;
out_file:
	fput(g->ofile);
	g->ofile = NULL;
out:
	mutex_unlock(&g->olock);
	return ret;
}
EXPORT_SYMBOL_GPL(gxi_offload_start);

void gxi_offload_stop(void)
{
	struct gxi *g = gxi_inst;
	unsigned long flags;

	if (!g)
		return;
	mutex_lock(&g->olock);
	if (g->oss) {
		spin_lock_irqsave(&g->lock, flags);
		g->offload = false;
		gxi_hw_stop(g);
		spin_unlock_irqrestore(&g->lock, flags);
		mutex_lock(&g->pcm->open_mutex);
		snd_pcm_release_substream(g->oss);
		mutex_unlock(&g->pcm->open_mutex);
		g->oss = NULL;
		fput(g->ofile);
		g->ofile = NULL;
	}
	mutex_unlock(&g->olock);
}
EXPORT_SYMBOL_GPL(gxi_offload_stop);

int gxi_offload_queue(u32 off, u32 words)
{
	struct gxi *g = gxi_inst;
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&g->lock, flags);
	if (!g->offload) {
		ret = -EINVAL;
	} else if (g->oq_n == ARRAY_SIZE(g->oq)) {
		ret = -ENOSPC;
	} else {
		unsigned int t = (g->oq_h + g->oq_n) % ARRAY_SIZE(g->oq);

		g->oq[t].off = off;
		g->oq[t].words = words;
		g->oq_n++;
	}
	spin_unlock_irqrestore(&g->lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(gxi_offload_queue);

void gxi_offload_pause(bool pause)
{
	struct gxi *g = gxi_inst;
	unsigned long flags;

	spin_lock_irqsave(&g->lock, flags);
	g->o_paused = pause;		/* from the next frame on: silence */
	spin_unlock_irqrestore(&g->lock, flags);
}
EXPORT_SYMBOL_GPL(gxi_offload_pause);

u64 gxi_offload_played(void)
{
	struct gxi *g = gxi_inst;
	unsigned long flags;
	u64 n;

	spin_lock_irqsave(&g->lock, flags);
	n = g->o_done;
	/* into the playing frame: by time, as for PCM (the read pointer stalls) */
	if (g->offload && g->o_play.valid && g->o_play.real)
		n += gxi_since(g->o_t, g->ocfg.rate, g->o_play.words - 1);
	spin_unlock_irqrestore(&g->lock, flags);
	return n;
}
EXPORT_SYMBOL_GPL(gxi_offload_played);

/* clocks for the rate: DTO1 (I2S) and DTO2 (S/PDIF side), selects, gates */
static int gxi_dai_hw_params(struct snd_pcm_substream *ss, struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct gxi *g = snd_soc_dai_get_drvdata(dai);
	unsigned int fs = params_rate(params);

	dto_set(g, CFG_DTO1, fs);
	writel(readl(g->cfg + CFG_SRC_SEL) | 3, g->cfg + CFG_SRC_SEL);
	writel(1, g->cfg + CFG_GATE_CLR);
	dto_set(g, CFG_DTO2, fs);
	writel(readl(g->cfg + CFG_SRC_SEL) | 4, g->cfg + CFG_SRC_SEL);
	writel(2, g->cfg + CFG_GATE_CLR);
	return 0;
}

static int gxi_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	/* fixed: standard I2S, we provide BCLK and LRCLK (CPU's view: BP_FP) */
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S ||
	    (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_BP_FP)
		return -EINVAL;
	return 0;
}

static const struct snd_soc_dai_ops gxi_dai_ops = {
	.hw_params = gxi_dai_hw_params,
	.set_fmt = gxi_dai_set_fmt,
};

static struct snd_soc_dai_driver gxi_dai = {
	.name = "gx6605s-i2s",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &gxi_dai_ops,
};

static int gxi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *r;
	struct gxi *g;
	int irq, ret;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->dev = dev;
	spin_lock_init(&g->lock);
	mutex_init(&g->olock);
	platform_set_drvdata(pdev, g);

	g->play = devm_platform_ioremap_resource_byname(pdev, "play");
	if (IS_ERR(g->play))
		return PTR_ERR(g->play);
	g->sdc = devm_platform_ioremap_resource_byname(pdev, "sdc");
	if (IS_ERR(g->sdc))
		return PTR_ERR(g->sdc);
	g->atop = devm_platform_ioremap_resource_byname(pdev, "atop");
	if (IS_ERR(g->atop))
		return PTR_ERR(g->atop);
	/* the clock/config block is shared with other drivers: map, don't claim */
	r = platform_get_resource_byname(pdev, IORESOURCE_MEM, "cfg");
	if (!r)
		return -EINVAL;
	g->cfg = devm_ioremap(dev, r->start, resource_size(r));
	if (!g->cfg)
		return -ENOMEM;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	gxi_hw_init(g);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, gxi_irq, 0, dev_name(dev), g);
	if (ret)
		return ret;

	ret = devm_snd_soc_register_component(dev, &gxi_component, &gxi_dai, 1);
	if (!ret)
		gxi_inst = g;
	return ret;
}

static void gxi_remove(struct platform_device *pdev)
{
	struct gxi *g = platform_get_drvdata(pdev);

	gxi_offload_stop();
	gxi_inst = NULL;
	setf(g->play + PLAY_INTEN, INT_FRAME, 0);
	setf(g->play + PLAY_FIFOCTRL, FIFOCTRL_NOREAD, FIFOCTRL_NOREAD);
	setf(g->atop + ATOP_CTRL, 0x7, 0);
}

static const struct of_device_id gxi_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-i2s" },
	{ }
};
MODULE_DEVICE_TABLE(of, gxi_of_match);

static struct platform_driver gxi_driver = {
	.probe = gxi_probe,
	.remove = gxi_remove,
	.driver = {
		.name = "gx6605s-i2s",
		.of_match_table = gxi_of_match,
	},
};
module_platform_driver(gxi_driver);

MODULE_DESCRIPTION("NationalChip GX6605S I2S playback");
MODULE_LICENSE("GPL");
