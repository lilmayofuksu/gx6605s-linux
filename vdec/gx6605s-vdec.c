// SPDX-License-Identifier: GPL-2.0
/*
 * NationalChip GX6605S video decoder: V4L2 stateful (mem2mem) driver for the
 * Chips&Media BODA core ("BIT" processor) of the SoC.
 *
 * OUTPUT queue: MPEG-2 / H.264 elementary stream, one frame per buffer.
 * CAPTURE queue: NV12, the decoder's own frame buffers (for H.264 each
 * buffer also carries the frame's co-located motion vectors after the
 * picture, so the buffer count alone decides the memory a stream takes). The capture buffers
 * are registered with the firmware as its frame store (there is no working
 * copy-out path: the post-processor/rotator stalls on this chip, see the
 * bring-up notes in video/boda_dec.c); the per-frame display flags keep the
 * firmware away from buffers that are with user space.
 *
 * OUTPUT buffers (vmalloc: only the CPU reads them) are copied into a
 * bitstream ring buffer and returned at once - in pieces as the firmware
 * reads, if one is bigger than the free space; the firmware reads the ring. Commands complete by interrupt. A
 * buffer may hold a frame or a field (one PIC_RUN decodes a whole field
 * pair): a picture gets the timestamp of the buffer its data starts in
 * (the firmware reports where in the ring the decoded picture began; its
 * read pointer runs ahead, prefetching).
 *
 * The firmware is the box's own (Redline eCos): a 4 KB boot section loaded
 * through BIT_CODE_DOWN and one code chunk per codec in a fixed slot of the
 * code buffer, from /lib/firmware/gx6605s/. Several details are not in the
 * vendor SDK and come from the box's eCos (VPU_Init, VPU_DecOpen,
 * VPU_DecSetInitialOpt): the code-size register, the GDMA codec select,
 * the GDI bus reopen and the 0x3800 sequence options; the frame table in
 * the parameter buffer is 64-bit word swapped as in mainline coda.
 *
 * One decoding session at a time; the firmware is booted per session.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kfifo.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#define DRIVER_NAME		"gx6605s-vdec"

/* BIT processor registers */
#define BIT_CODE_RUN		0x000
#define BIT_CODE_DOWN		0x004
#define BIT_INT_CLEAR		0x00c
#define BIT_CODE_RESET		0x014
#define BIT_CUR_PC		0x018
#define BIT_CODE_SIZE		0x058	/* eCos only */
#define BIT_CODE_BUF_ADDR	0x100
#define BIT_WORK_BUF_ADDR	0x104
#define BIT_PARA_BUF_ADDR	0x108
#define BIT_STREAM_CTRL		0x10c
#define BIT_FRAME_MEM_CTRL	0x110
#define BIT_STREAM_PARAM	0x114
#define   STREAM_END		BIT(2)	/* instance 0 */
#define BIT_RD_PTR_0		0x120
#define BIT_WR_PTR_0		0x124
#define BIT_AXI_SRAM_USE	0x140
#define BIT_EXACT_RD_PTR	0x144	/* end of the last decoded picture's data */
#define BIT_EXACT_RD_PTR_PREV	0x148	/* ... and its start (vendor VPU_DecReadExactRdPrt) */
#define BIT_FRM_DIS_FLG_0	0x150
#define BIT_BUSY		0x160
#define BIT_RUN_COMMAND		0x164
#define BIT_RUN_INDEX		0x168
#define BIT_RUN_COD_STD		0x16c
#define BIT_INT_ENABLE		0x170
#define BIT_INT_REASON		0x174
#define BIT_RUN_AUX_STD		0x178
#define BIT_MSG_0		0x1f4
#define BIT_MSG_1		0x1f8
#define BIT_MSG_2		0x1fc

#define CMD_DEC_SEQ_BB_START	0x180
#define CMD_DEC_SEQ_BB_SIZE	0x184
#define CMD_DEC_SEQ_OPTION	0x188
#define CMD_DEC_SEQ_SRC_SIZE	0x18c
#define RET_DEC_SEQ_SUCCESS	0x1c0
#define RET_DEC_SEQ_SRC_SIZE	0x1c4
#define RET_DEC_SEQ_FRAME_NEED	0x1cc
#define RET_DEC_SEQ_FRAME_DELAY	0x1d0
#define RET_DEC_SEQ_CROP_LR	0x1d8
#define RET_DEC_SEQ_CROP_TB	0x1dc
#define RET_DEC_SEQ_HEADER	0x1e4
#define RET_DEC_SEQ_FRATE_NR	0x1ec
#define RET_DEC_SEQ_FRATE_DR	0x1f0

#define CMD_SET_FRAME_BUF_NUM	0x180
#define CMD_SET_FRAME_BUF_STRIDE 0x184

#define CMD_DEC_PIC_ROT_MODE	0x180
#define CMD_DEC_PIC_OPTION	0x194
#define CMD_DEC_PIC_SKIP_NUM	0x198
#define RET_DEC_PIC_SIZE	0x1bc
#define RET_DEC_PIC_FRAME_IDX	0x1c4	/* display index */
#define RET_DEC_PIC_ERR_MB	0x1c8
#define RET_DEC_PIC_TYPE	0x1cc
#define RET_DEC_PIC_SUCCESS	0x1d8
#define RET_DEC_PIC_CUR_IDX	0x1dc	/* decoded index */

#define GDMA_OFF		0x1000
#define GDMA_CODEC_SEL		(GDMA_OFF + 0x05c)	/* eCos only */
#define GDI_BUS_CTRL		(GDMA_OFF + 0x0f0)
#define GDI_BUS_STATUS		(GDMA_OFF + 0x0f4)

/* chip configuration block: module resets, write 1 to set / clear */
#define CFG_COLD_RESET_SET	0x004
#define CFG_COLD_RESET_CLR	0x008
#define   COLD_RESET_VDEC	BIT(1)

#define SEQ_INIT		1
#define SEQ_END			2
#define PIC_RUN			3
#define SET_FRAME_BUF		4
#define FIRMWARE_GET		0xf
#define INT_BUF_EMPTY		14

/* buffer layout of the box's eCos VPU_Init */
#define CODE_BUF_SIZE		0x1e000
#define WORK_BUF_SIZE		0x27000
#define PARA_BUF_SIZE		(12 * 1024)
#define CTRL_SIZE		(CODE_BUF_SIZE + WORK_BUF_SIZE + PARA_BUF_SIZE)
#define BOOT_WORDS		2048

#define BS_SIZE			SZ_1M		/* bitstream ring */
#define BS_GUARD		1024
#define BS_BLOCK		512		/* the firmware reads whole blocks */
#define MAX_FB			32
#define META_FIFO		256
#define CMD_TIMEOUT_MS		1500

static unsigned int debug;
module_param(debug, uint, 0644);
MODULE_PARM_DESC(debug, "bit 0 = log every picture, 1 = capture QBUFs, 2 = decode time summary");

/* RET_DEC_PIC_TYPE: [2:0] type (0 I, 1 P, 2 B), [5:3] first field's type, then: */
#define PIC_TYPE(t)		((t) & 7)
#define PIC_TYPE_FIRST(t)	(((t) >> 3) & 7)
#define PIC_TYPE_INTERLACED	BIT(18)
#define PIC_TYPE_TOP_FIRST	BIT(21)

struct vdec_codec {
	u32 pixfmt;
	int mode;		/* BIT_RUN_COD_STD */
	u32 slot;		/* code chunk offset in the code buffer */
	const char *fw;
};

static const struct vdec_codec vdec_codecs[] = {
	{ V4L2_PIX_FMT_MPEG2, 2, 0x0000, "gx6605s/boda-mpeg2.bin" },
	{ V4L2_PIX_FMT_H264, 0, 0x6000, "gx6605s/boda-h264.bin" },
};

#define NUM_CODECS ARRAY_SIZE(vdec_codecs)

struct vdec_buf {
	void *virt;
	dma_addr_t phys;
	size_t size;
};

enum vdec_state {
	ST_IDLE,	/* waiting for stream data to parse the header */
	ST_HEADER,	/* header parsed, waiting for capture buffers */
	ST_RUN,		/* decoding */
	ST_STOPPED,	/* drained */
	ST_ERROR,
};

struct vdec_meta {
	u32 end;	/* stream position after the buffer (wraps, compare signed) */
	u64 timestamp;
	u32 flags;
	struct v4l2_timecode timecode;
};

struct vdec_dev;

struct vdec_ctx {
	struct v4l2_fh fh;
	struct vdec_dev *vdev;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *min_cap;
	const struct vdec_codec *codec;
	struct v4l2_pix_format_mplane src_fmt, dst_fmt;
	struct v4l2_rect visible;

	enum vdec_state state;
	bool booted;		/* firmware booted and instance open */
	bool draining;		/* V4L2_DEC_CMD_STOP received */
	bool eos_set;		/* STREAM_END given to the firmware */
	bool waiting_data;	/* the command is stalled: less than a block in the ring */
	bool aborting;		/* job_abort was called, streamoff not done yet */
	int cmd;		/* outstanding command, 0 = none */

	struct mutex ring_lock;	/* ring write side */
	struct vdec_buf bs;
	u32 wr;			/* ring write offset */
	u32 wr_total;		/* bytes written since the session started */
	u32 src_off;		/* bytes of the first OUTPUT buffer already copied */
	DECLARE_KFIFO(meta, struct vdec_meta, META_FIFO);

	u32 width, height;	/* coded (16-aligned) size */
	u32 need;		/* firmware's minimum frame count */
	u32 stride, ysize;
	u32 mv_off;		/* H.264 motion vectors in the capture buffer, 0 = none */
	int nfb;
	/*
	 * Display flags (BIT_FRM_DIS_FLG): the firmware sets the bit of a
	 * frame it keeps for display (and of the one it displays); it must
	 * get its own bits back with every PIC_RUN, plus ours for buffers
	 * that are with user space. A bit is cleared when user space
	 * queues the buffer again.
	 */
	spinlock_t flg_lock;
	u32 hw_flg;		/* last value read back */
	u32 returned;		/* queued back while a PIC_RUN ran */
	bool starved;		/* last PIC_RUN found no free frame */
	u32 dbg_key[5], dbg_rep, dbg_n;	/* debug log folding */
	u32 user_owned;		/* buffers not queued by user space */
	struct vdec_meta fb_meta[MAX_FB];
	u32 fb_field[MAX_FB];	/* V4L2 field order of each decoded frame */
	u32 fb_flags[MAX_FB];	/* V4L2_BUF_FLAG_KEYFRAME / PFRAME / BFRAME */
	/*
	 * Until the first key frame is shown, frames are not handed out: when
	 * a stream starts mid-GOP (a channel switch, a cut recording), the
	 * B-frames shown before the first I-frame refer to pictures that were
	 * never received.
	 */
	bool key_seen;

	/* decode time statistics (debug bit 2) */
	ktime_t pic_start;
	u64 pic_ns_sum, pic_ns_max;
	u32 pic_n;
	u64 fill_ns_sum, fill_ns_max, fill_bytes;
};

struct vdec_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex lock;		/* ioctls and vb2 queues */
	void __iomem *regs;
	void __iomem *cfg;		/* chip configuration block, may be NULL */
	int irq;

	struct vdec_buf ctrl;		/* code + work + parameter buffers */
	const struct firmware *boot;
	const struct firmware *chunk[NUM_CODECS];

	struct vdec_ctx *active;	/* session holding the hardware */
	u32 irq_reason;
	struct delayed_work watchdog;
};

static inline u32 rd(struct vdec_dev *vd, u32 off)
{
	return readl(vd->regs + off);
}

static inline void wr(struct vdec_dev *vd, u32 off, u32 v)
{
	writel(v, vd->regs + off);
}

static struct vdec_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct vdec_ctx, fh);
}

static int vdec_alloc(struct vdec_dev *vd, struct vdec_buf *b, size_t size)
{
	b->size = size;
	b->virt = dma_alloc_coherent(vd->dev, size, &b->phys, GFP_KERNEL);
	return b->virt ? 0 : -ENOMEM;
}

static void vdec_free(struct vdec_dev *vd, struct vdec_buf *b)
{
	if (b->virt)
		dma_free_coherent(vd->dev, b->size, b->virt, b->phys);
	b->virt = NULL;
}

/* ---- hardware ---------------------------------------------------------- */

static int vdec_wait_idle(struct vdec_dev *vd, const char *what)
{
	int i;

	for (i = 0; i < 400; i++) {			/* 200 ms */
		if (!rd(vd, BIT_BUSY))
			return 0;
		usleep_range(400, 600);
	}
	dev_err(vd->dev, "%s: timeout, PC %#x MSG %08x %08x %08x\n", what,
		rd(vd, BIT_CUR_PC), rd(vd, BIT_MSG_0), rd(vd, BIT_MSG_1),
		rd(vd, BIT_MSG_2));
	return -ETIMEDOUT;
}

static void vdec_issue(struct vdec_dev *vd, int mode, int cmd)
{
	wr(vd, BIT_BUSY, 1);
	wr(vd, BIT_RUN_INDEX, 0);
	wr(vd, BIT_RUN_COD_STD, mode);
	wr(vd, BIT_RUN_COMMAND, cmd);
}

static void vdec_gdi_close(struct vdec_dev *vd)
{
	int i;

	wr(vd, GDI_BUS_CTRL, 0x11);
	for (i = 0; i < 1000 && rd(vd, GDI_BUS_STATUS) != 0x77; i++)
		udelay(10);
}

/*
 * Stop the core. In the middle of a command it keeps running its firmware
 * after CODE_RUN = 0; only a reset stops it. The code reset does that, but it
 * leaves the decoding hardware as it is: after an MPEG-2 picture that was
 * waiting for stream data, every later MPEG-2 SEQ_INIT hangs (PC 0x82b..0x82e)
 * until the module reset, which the box's own firmware also does on close.
 *
 * BUSY keeps its value in reset (the firmware clears it), and the bus stays
 * closed until the next boot: the caller may free the buffers now.
 */
static void vdec_halt(struct vdec_dev *vd)
{
	wr(vd, BIT_INT_ENABLE, 0);
	vdec_gdi_close(vd);
	wr(vd, BIT_CODE_RUN, 0);
	wr(vd, BIT_INT_REASON, 0);
	wr(vd, BIT_INT_CLEAR, 1);
	wr(vd, BIT_CODE_RESET, rd(vd, BIT_CODE_RESET) | 1);
	if (vd->cfg) {
		writel(COLD_RESET_VDEC, vd->cfg + CFG_COLD_RESET_SET);
		udelay(10);
		writel(COLD_RESET_VDEC, vd->cfg + CFG_COLD_RESET_CLR);
	}
	udelay(10);
	wr(vd, BIT_CODE_RESET, rd(vd, BIT_CODE_RESET) & ~1);
}

/* boot the firmware with the session's codec chunk and open instance 0 */
static int vdec_boot(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;
	int c = ctx->codec - vdec_codecs;
	const u16 *boot = (const u16 *)vd->boot->data;
	const struct firmware *fw = vd->chunk[c];
	u32 end = ctx->codec->slot + fw->size;
	u32 work = vd->ctrl.phys + end;
	unsigned int i;

	memcpy(vd->ctrl.virt + ctx->codec->slot, fw->data, fw->size);
	wmb();

	wr(vd, BIT_INT_ENABLE, 0);
	wr(vd, BIT_CODE_RUN, 0);
	wr(vd, GDI_BUS_CTRL, 0);	/* reopen: a close stays latched */
	for (i = 0; i < 64; i++)
		wr(vd, BIT_CODE_BUF_ADDR + i * 4, 0);
	wr(vd, BIT_WORK_BUF_ADDR, work);
	wr(vd, BIT_PARA_BUF_ADDR, work + WORK_BUF_SIZE);
	wr(vd, BIT_CODE_BUF_ADDR, vd->ctrl.phys);
	wr(vd, BIT_CODE_SIZE, end);
	wr(vd, BIT_STREAM_CTRL, 0);		/* 64-bit little endian */
	wr(vd, BIT_FRAME_MEM_CTRL, 1 << 2);	/* CbCr interleaved */
	for (i = 0; i < BOOT_WORDS; i++)
		wr(vd, BIT_CODE_DOWN, (i << 16) | boot[i]);
	wr(vd, BIT_CODE_RESET, rd(vd, BIT_CODE_RESET) | 1);
	udelay(10);
	wr(vd, BIT_CODE_RESET, rd(vd, BIT_CODE_RESET) & ~1);
	wr(vd, BIT_BUSY, 1);
	wr(vd, BIT_CODE_RUN, 1);
	if (vdec_wait_idle(vd, "boot"))
		goto err_halt;
	wr(vd, 0x1c0, 0);
	vdec_issue(vd, 0, FIRMWARE_GET);
	if (vdec_wait_idle(vd, "FIRMWARE_GET"))
		goto err_halt;
	dev_dbg(vd->dev, "firmware %#x, %s chunk %#x+%#zx\n", rd(vd, 0x1c0),
		ctx->codec->fw, ctx->codec->slot, fw->size);

	/* open instance 0 */
	wr(vd, BIT_RD_PTR_0, ctx->bs.phys);
	wr(vd, BIT_WR_PTR_0, ctx->bs.phys + ctx->wr);
	wr(vd, BIT_FRM_DIS_FLG_0, 0);
	wr(vd, BIT_STREAM_PARAM, 0);
	wr(vd, GDMA_CODEC_SEL, (ctx->codec->mode << 2) | 2);
	wr(vd, BIT_INT_ENABLE, BIT(SEQ_INIT) | BIT(PIC_RUN) | BIT(INT_BUF_EMPTY));
	ctx->booted = true;
	return 0;

err_halt:
	vdec_halt(vd);
	return -ETIMEDOUT;
}

static void vdec_close_instance(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;

	if (!ctx->booted)
		return;
	if (ctx->state == ST_RUN || ctx->state == ST_HEADER ||
	    ctx->state == ST_STOPPED) {
		wr(vd, BIT_INT_ENABLE, 0);
		wr(vd, BIT_RUN_AUX_STD, 0);
		vdec_issue(vd, ctx->codec->mode, SEQ_END);
		vdec_wait_idle(vd, "SEQ_END");
	}
	vdec_halt(vd);
	ctx->booted = false;
}

/* ---- bitstream ring ------------------------------------------------------ */

static u32 ring_used(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;
	u32 rdp = ctx->booted ? rd(vd, BIT_RD_PTR_0) - ctx->bs.phys : 0;

	if (rdp >= BS_SIZE)
		rdp = 0;
	return (ctx->wr - rdp + BS_SIZE) % BS_SIZE;
}

/*
 * Copy queued OUTPUT buffers into the ring and give them back; a buffer
 * bigger than the free space goes in pieces. Returns the number of bytes
 * copied. Caller holds ring_lock.
 */
static u32 ring_fill(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;
	struct vb2_v4l2_buffer *src;
	ktime_t t0 = ktime_get();
	u32 n = 0;

	while ((src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx))) {
		u32 len = vb2_get_plane_payload(&src->vb2_buf, 0);
		const u8 *data = vb2_plane_vaddr(&src->vb2_buf, 0);
		u32 used = ring_used(ctx), chunk, first;
		struct vdec_meta m;

		if (!ctx->src_off && kfifo_is_full(&ctx->meta))
			break;
		if (used + BS_GUARD >= BS_SIZE)
			break;		/* wait for the firmware to read */
		chunk = min(len - ctx->src_off, BS_SIZE - BS_GUARD - used);
		first = min(chunk, BS_SIZE - ctx->wr);
		memcpy(ctx->bs.virt + ctx->wr, data + ctx->src_off, first);
		if (chunk > first)
			memcpy(ctx->bs.virt, data + ctx->src_off + first, chunk - first);
		ctx->wr = (ctx->wr + chunk) % BS_SIZE;
		ctx->wr_total += chunk;
		ctx->src_off += chunk;
		n += chunk;
		if (ctx->src_off < len)
			break;		/* the rest once there is room */

		m.end = ctx->wr_total;
		m.timestamp = src->vb2_buf.timestamp;
		m.flags = src->flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK;
		m.timecode = src->timecode;
		kfifo_put(&ctx->meta, m);
		ctx->src_off = 0;

		v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
	}
	if (n) {
		u64 ns;

		wmb();
		if (ctx->booted)
			wr(vd, BIT_WR_PTR_0, ctx->bs.phys + ctx->wr);
		ns = ktime_to_ns(ktime_sub(ktime_get(), t0));
		ctx->fill_ns_sum += ns;
		ctx->fill_ns_max = max(ctx->fill_ns_max, ns);
		ctx->fill_bytes += n;
	}
	return n;
}

/* ---- commands ---------------------------------------------------------- */

static void vdec_start_cmd(struct vdec_ctx *ctx, int cmd)
{
	struct vdec_dev *vd = ctx->vdev;

	ctx->cmd = cmd;
	ctx->pic_start = ktime_get();
	vdec_issue(vd, ctx->codec->mode, cmd);
	schedule_delayed_work(&vd->watchdog, msecs_to_jiffies(CMD_TIMEOUT_MS));
}

static void vdec_seq_init(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;
	u32 i;

	for (i = CMD_DEC_SEQ_OPTION; i <= RET_DEC_SEQ_FRATE_DR; i += 4)
		wr(vd, i, 0);
	ctx->key_seen = false;
	wr(vd, CMD_DEC_SEQ_BB_START, ctx->bs.phys);
	wr(vd, CMD_DEC_SEQ_BB_SIZE, BS_SIZE / 1024);
	wr(vd, CMD_DEC_SEQ_OPTION, 0x3800 | (1 << 1));	/* + reorder */
	wr(vd, CMD_DEC_SEQ_SRC_SIZE, 0);
	wr(vd, BIT_RUN_AUX_STD, 0);
	vdec_start_cmd(ctx, SEQ_INIT);
}

static int vdec_register_fbs(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	u32 *para = vd->ctrl.virt + (rd(vd, BIT_PARA_BUF_ADDR) - vd->ctrl.phys);
	unsigned int i, n = vb2_get_num_buffers(q);
	int ret;

	if (n < ctx->need || n > MAX_FB)
		return -EINVAL;

	for (i = 0; i < PARA_BUF_SIZE / 4; i++)
		para[i] = 0;
	for (i = 0; i < n; i++) {
		struct vb2_buffer *vb = vb2_get_buffer(q, i);
		dma_addr_t y = vb2_dma_contig_plane_dma_addr(vb, 0);

		/* the firmware reads 64-bit words, halves swapped */
		para[(i * 3 + 0) ^ 1] = y;
		para[(i * 3 + 1) ^ 1] = y + ctx->ysize;
		para[(i * 3 + 2) ^ 1] = y + ctx->ysize;
		if (ctx->mv_off)
			para[(96 + i) ^ 1] = y + ctx->mv_off;
	}
	wmb();
	ctx->nfb = n;
	/* buffers user space has not queued yet are not for decoding */
	ctx->hw_flg = 0;
	ctx->returned = 0;
	ctx->starved = false;
	ctx->user_owned = GENMASK(n - 1, 0);
	for (i = 0; i < n; i++)
		if (vb2_get_buffer(q, i)->state == VB2_BUF_STATE_ACTIVE)
			ctx->user_owned &= ~BIT(i);

	wr(vd, CMD_SET_FRAME_BUF_NUM, n);
	wr(vd, CMD_SET_FRAME_BUF_STRIDE, ctx->stride);
	wr(vd, BIT_AXI_SRAM_USE, 0);
	wr(vd, BIT_RUN_AUX_STD, 0);
	wr(vd, BIT_INT_ENABLE, 0);
	vdec_issue(vd, ctx->codec->mode, SET_FRAME_BUF);
	ret = vdec_wait_idle(vd, "SET_FRAME_BUF");
	wr(vd, BIT_INT_ENABLE, BIT(SEQ_INIT) | BIT(PIC_RUN) | BIT(INT_BUF_EMPTY));
	if (debug & 1)
		dev_info(vd->dev, "registered %u frame buffers, stride %u, user %#x\n",
			 n, ctx->stride, ctx->user_owned);
	return ret;
}

static void vdec_pic_run(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;

	if (ctx->draining && !v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) &&
	    !ctx->eos_set) {
		wr(vd, BIT_STREAM_PARAM, rd(vd, BIT_STREAM_PARAM) | STREAM_END);
		ctx->eos_set = true;
	}
	spin_lock_irq(&ctx->flg_lock);
	wr(vd, BIT_FRM_DIS_FLG_0, ctx->hw_flg | ctx->user_owned);
	ctx->returned = 0;
	spin_unlock_irq(&ctx->flg_lock);
	wr(vd, CMD_DEC_PIC_ROT_MODE, 0);
	wr(vd, CMD_DEC_PIC_OPTION, 0);
	wr(vd, CMD_DEC_PIC_SKIP_NUM, 0);
	wr(vd, BIT_AXI_SRAM_USE, 0);
	wr(vd, BIT_RUN_AUX_STD, 0);
	vdec_start_cmd(ctx, PIC_RUN);
}

/* ---- completion ------------------------------------------------------- */

static void vdec_set_formats(struct vdec_ctx *ctx, u32 w, u32 h)
{
	struct v4l2_pix_format_mplane *f = &ctx->dst_fmt;

	ctx->width = ALIGN(w, 16);
	ctx->height = ALIGN(h, 16);
	ctx->stride = ctx->width;
	ctx->ysize = ctx->stride * ctx->height;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	f->width = ctx->width;
	f->height = ctx->height;
	f->field = V4L2_FIELD_NONE;
	f->num_planes = 1;
	f->plane_fmt[0].bytesperline = ctx->stride;
	f->plane_fmt[0].sizeimage = ctx->ysize * 3 / 2;
	ctx->mv_off = 0;
	if (ctx->codec->pixfmt == V4L2_PIX_FMT_H264) {
		ctx->mv_off = ALIGN(f->plane_fmt[0].sizeimage, SZ_4K);
		f->plane_fmt[0].sizeimage = ctx->mv_off + ctx->ysize / 4;
	}
	f->colorspace = ctx->src_fmt.colorspace;
	ctx->src_fmt.width = w;
	ctx->src_fmt.height = h;
}

static void vdec_seq_done(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	u32 size = rd(vd, RET_DEC_SEQ_SRC_SIZE), w = size >> 16, h = size & 0xffff;
	u32 lr = rd(vd, RET_DEC_SEQ_CROP_LR), tb = rd(vd, RET_DEC_SEQ_CROP_TB);

	if (!(rd(vd, RET_DEC_SEQ_SUCCESS) & 1) || !w || !h || w > 1920 ||
	    h > 1088) {
		dev_err(vd->dev, "header not found or unsupported (%ux%u)\n", w, h);
		ctx->state = ST_ERROR;
		return;
	}
	ctx->need = rd(vd, RET_DEC_SEQ_FRAME_NEED);
	vdec_set_formats(ctx, w, h);
	ctx->visible = (struct v4l2_rect){ 0, 0, w, h };
	/* H.264 frame cropping: left/top in [31:16], right/bottom in [15:0] */
	if (ctx->codec->pixfmt == V4L2_PIX_FMT_H264 && (lr || tb)) {
		ctx->visible.left = lr >> 16;
		ctx->visible.top = tb >> 16;
		ctx->visible.width = w - ctx->visible.left - (lr & 0xffff);
		ctx->visible.height = h - ctx->visible.top - (tb & 0xffff);
	}
	v4l2_ctrl_s_ctrl(ctx->min_cap, ctx->need + 2);
	dev_info(vd->dev, "%s %ux%u, %u frames needed, %u/%u fps\n",
		 ctx->codec->fw + 13, w, h, ctx->need,
		 rd(vd, RET_DEC_SEQ_FRATE_NR), rd(vd, RET_DEC_SEQ_FRATE_DR));
	ctx->state = ST_HEADER;
	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void vdec_signal_last(struct vdec_ctx *ctx)
{
	static const struct v4l2_event ev = { .type = V4L2_EVENT_EOS };
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (dst) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	}
	v4l2_event_queue_fh(&ctx->fh, &ev);
	ctx->state = ST_STOPPED;
}

/* stream position (wraps like wr_total) of a ring address the firmware reports */
static bool vdec_ring_pos(struct vdec_ctx *ctx, u32 addr, u32 *pos)
{
	u32 off = addr - ctx->bs.phys;

	if (off >= BS_SIZE)
		return false;
	*pos = ctx->wr_total - (ctx->wr - off + BS_SIZE) % BS_SIZE;
	return true;
}

/*
 * Drop the timestamps of buffers that end before pos. Pictures normally do
 * this (their start); as a safety net for data the firmware skips, also
 * buffers far behind its read pointer (which runs ahead of the pictures).
 */
static void vdec_meta_drop_before(struct vdec_ctx *ctx, u32 pos)
{
	struct vdec_meta m;

	while (kfifo_peek(&ctx->meta, &m) && (s32)(m.end - pos) <= 0)
		kfifo_skip(&ctx->meta);
}

static void vdec_meta_consumed(struct vdec_ctx *ctx)
{
	u32 rd_total;

	if (vdec_ring_pos(ctx, rd(ctx->vdev, BIT_RD_PTR_0), &rd_total))
		vdec_meta_drop_before(ctx, rd_total - SZ_256K);
}

static void vdec_pic_done(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;
	int disp = (int)rd(vd, RET_DEC_PIC_FRAME_IDX);
	int cur = (int)rd(vd, RET_DEC_PIC_CUR_IDX);
	u32 ok = rd(vd, RET_DEC_PIC_SUCCESS), err = rd(vd, RET_DEC_PIC_ERR_MB);
	struct vb2_v4l2_buffer *dst;
	struct vdec_meta m = {};

	spin_lock_irq(&ctx->flg_lock);
	/* the value read back predates buffers returned during the run */
	ctx->hw_flg = rd(vd, BIT_FRM_DIS_FLG_0) & GENMASK(ctx->nfb - 1, 0) &
		      ~ctx->returned;
	ctx->returned = 0;
	spin_unlock_irq(&ctx->flg_lock);

	if (debug & 1) {
		/* repeats are folded so that a whole run fits in the log */
		u32 key[5] = { ok, cur, disp, ctx->hw_flg, ctx->user_owned };

		if (!memcmp(key, ctx->dbg_key, sizeof(key))) {
			ctx->dbg_rep++;
		} else {
			if (ctx->dbg_rep)
				dev_info(vd->dev, "  (same x%u)\n", ctx->dbg_rep);
			ctx->dbg_rep = 0;
			memcpy(ctx->dbg_key, key, sizeof(key));
			dev_info(vd->dev, "PIC %u: ok %#x type %#x cur %d disp %d err %u flags hw %#x user %#x rd %#x exact %#x..%#x wr %#x\n",
				 ctx->dbg_n, ok, rd(vd, RET_DEC_PIC_TYPE), cur,
				 disp, err, ctx->hw_flg, ctx->user_owned,
				 rd(vd, BIT_RD_PTR_0) - ctx->bs.phys,
				 rd(vd, BIT_EXACT_RD_PTR_PREV) - ctx->bs.phys,
				 rd(vd, BIT_EXACT_RD_PTR) - ctx->bs.phys, ctx->wr);
		}
		ctx->dbg_n++;
	}

	/*
	 * No free frame (all held for reference or display): running again
	 * before user space returns a buffer would only spin.
	 */
	ctx->starved = cur == -1 && disp < 0;

	/*
	 * The picture's data started in the oldest buffer that does not end
	 * before the start the firmware reports (a field pair's second field
	 * and skipped data are dropped on the way).
	 */
	if (cur >= 0 && cur < ctx->nfb) {
		u32 type = rd(vd, RET_DEC_PIC_TYPE);
		u32 start;

		if (vdec_ring_pos(ctx, rd(vd, BIT_EXACT_RD_PTR_PREV), &start))
			vdec_meta_drop_before(ctx, start);
		if (!kfifo_peek(&ctx->meta, &m))
			memset(&m, 0, sizeof(m));
		ctx->fb_meta[cur] = m;
		ctx->fb_field[cur] = !(type & PIC_TYPE_INTERLACED) ? V4L2_FIELD_NONE :
				     (type & PIC_TYPE_TOP_FIRST) ? V4L2_FIELD_INTERLACED_TB :
								   V4L2_FIELD_INTERLACED_BT;
		/* a field pair counts as a key frame if either field is an I field */
		ctx->fb_flags[cur] = (PIC_TYPE(type) == 0 || PIC_TYPE_FIRST(type) == 0) ?
				     V4L2_BUF_FLAG_KEYFRAME :
				     (PIC_TYPE(type) == 2) ? V4L2_BUF_FLAG_BFRAME :
							     V4L2_BUF_FLAG_PFRAME;
	}
	vdec_meta_consumed(ctx);

	if (disp >= 0 && disp < ctx->nfb && !ctx->key_seen &&
	    !(ctx->fb_flags[disp] & V4L2_BUF_FLAG_KEYFRAME)) {
		/* shown before the first key frame: straight back to the decoder */
		spin_lock_irq(&ctx->flg_lock);
		ctx->hw_flg &= ~BIT(disp);
		spin_unlock_irq(&ctx->flg_lock);
		if (debug & 1)
			dev_info(vd->dev, "dropped frame %d before the first key frame\n", disp);
	} else if (disp >= 0 && disp < ctx->nfb) {
		ctx->key_seen = true;
		dst = v4l2_m2m_dst_buf_remove_by_idx(ctx->fh.m2m_ctx, disp);
		if (dst) {
			dst->vb2_buf.timestamp = ctx->fb_meta[disp].timestamp;
			dst->timecode = ctx->fb_meta[disp].timecode;
			dst->flags &= ~(V4L2_BUF_FLAG_TSTAMP_SRC_MASK | V4L2_BUF_FLAG_KEYFRAME |
					V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME);
			dst->flags |= ctx->fb_meta[disp].flags | ctx->fb_flags[disp];
			dst->field = ctx->fb_field[disp];
			/* the picture; H.264 motion vectors follow it unreported */
			vb2_set_plane_payload(&dst->vb2_buf, 0, ctx->ysize * 3 / 2);
			spin_lock_irq(&ctx->flg_lock);
			ctx->user_owned |= BIT(disp);
			spin_unlock_irq(&ctx->flg_lock);
			v4l2_m2m_buf_done(dst, err ? VB2_BUF_STATE_ERROR :
						     VB2_BUF_STATE_DONE);
		} else {
			dev_warn(vd->dev, "display buffer %d not queued\n", disp);
		}
	} else if (disp == -1 && ctx->eos_set) {
		vdec_signal_last(ctx);		/* drained */
	}
}

/* tell the firmware that nothing follows what is in the ring */
static void vdec_stream_end(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;

	wr(vd, BIT_STREAM_PARAM, rd(vd, BIT_STREAM_PARAM) | STREAM_END);
	ctx->eos_set = true;
}

static bool vdec_starved(struct vdec_ctx *ctx)
{
	return ctx->cmd && !ctx->eos_set && ring_used(ctx) < BS_BLOCK;
}

/*
 * The running command is short of stream data: give it what there is, mark
 * the end, or let it wait (without the watchdog) for the next OUTPUT buffer.
 * The firmware reports an empty ring once; after that, less than a block of
 * new data neither wakes it nor makes it report again. Returns false if no
 * data can come any more. Caller holds ring_lock.
 */
static bool vdec_feed(struct vdec_ctx *ctx)
{
	struct vdec_dev *vd = ctx->vdev;

	ctx->waiting_data = false;
	if (!ctx->aborting)
		ring_fill(ctx);
	if (vdec_starved(ctx)) {
		if (ctx->aborting)
			return false;
		if (!ctx->draining) {
			ctx->waiting_data = true;
			cancel_delayed_work(&vd->watchdog);
			return true;
		}
		vdec_stream_end(ctx);
	}
	mod_delayed_work(system_wq, &vd->watchdog, msecs_to_jiffies(CMD_TIMEOUT_MS));
	return true;
}

static void vdec_job_done(struct vdec_ctx *ctx)
{
	cancel_delayed_work(&ctx->vdev->watchdog);
	ctx->cmd = 0;
	ctx->waiting_data = false;
	v4l2_m2m_job_finish(ctx->vdev->m2m_dev, ctx->fh.m2m_ctx);
}

/* give up on a command that will not finish */
static void vdec_job_kill(struct vdec_ctx *ctx)
{
	vdec_halt(ctx->vdev);
	ctx->booted = false;
	ctx->state = ST_ERROR;
	vdec_job_done(ctx);
}

static irqreturn_t vdec_irq(int irq, void *data)
{
	struct vdec_dev *vd = data;
	u32 reason = rd(vd, BIT_INT_REASON);

	if (!reason)
		return IRQ_NONE;
	wr(vd, BIT_INT_REASON, 0);
	wr(vd, BIT_INT_CLEAR, 1);
	vd->irq_reason |= reason;
	return IRQ_WAKE_THREAD;
}

static irqreturn_t vdec_irq_thread(int irq, void *data)
{
	struct vdec_dev *vd = data;
	struct vdec_ctx *ctx = vd->active;
	u32 reason = xchg(&vd->irq_reason, 0);
	bool stalled = false;

	if (!ctx || !ctx->cmd)
		return IRQ_HANDLED;

	if (reason & BIT(INT_BUF_EMPTY)) {
		mutex_lock(&ctx->ring_lock);
		stalled = !vdec_feed(ctx);
		mutex_unlock(&ctx->ring_lock);
	}

	if (ctx->cmd == SEQ_INIT && (reason & BIT(SEQ_INIT))) {
		vdec_seq_done(ctx);
		vdec_job_done(ctx);
	} else if (ctx->cmd == PIC_RUN && (reason & BIT(PIC_RUN))) {
		u64 ns = ktime_to_ns(ktime_sub(ktime_get(), ctx->pic_start));

		ctx->pic_ns_sum += ns;
		ctx->pic_ns_max = max(ctx->pic_ns_max, ns);
		ctx->pic_n++;
		vdec_pic_done(ctx);
		vdec_job_done(ctx);
	} else if (stalled) {
		vdec_job_kill(ctx);
	}
	return IRQ_HANDLED;
}

static void vdec_watchdog(struct work_struct *work)
{
	struct vdec_dev *vd = container_of(to_delayed_work(work),
					   struct vdec_dev, watchdog);
	struct vdec_ctx *ctx = vd->active;
	bool ok;

	if (!ctx || !ctx->cmd)
		return;
	mutex_lock(&ctx->ring_lock);
	ok = ctx->waiting_data || (vdec_starved(ctx) && vdec_feed(ctx));
	mutex_unlock(&ctx->ring_lock);
	if (ok)
		return;
	dev_err(vd->dev, "command %d timed out: PC %#x busy %u reason %#x MSG %08x %08x %08x\n",
		ctx->cmd, rd(vd, BIT_CUR_PC), rd(vd, BIT_BUSY),
		rd(vd, BIT_INT_REASON), rd(vd, BIT_MSG_0), rd(vd, BIT_MSG_1),
		rd(vd, BIT_MSG_2));
	vdec_job_kill(ctx);
}

/* ---- mem2mem ----------------------------------------------------------- */

static int vdec_job_ready(void *priv)
{
	struct vdec_ctx *ctx = priv;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	unsigned int data = kfifo_len(&ctx->meta) + v4l2_m2m_num_src_bufs_ready(m2m);

	if (ctx->vdev->active && ctx->vdev->active != ctx)
		return 0;
	switch (ctx->state) {
	case ST_IDLE:
		/* header plus a frame or two: SEQ_INIT must not starve */
		return data >= 2 || (ctx->draining && data);
	case ST_HEADER:
		return m2m->cap_q_ctx.q.streaming;
	case ST_RUN:
		if (!v4l2_m2m_num_dst_bufs_ready(m2m) || ctx->starved)
			return 0;
		return data >= 2 || ctx->draining;
	default:
		return 0;
	}
}

static void vdec_device_run(void *priv)
{
	struct vdec_ctx *ctx = priv;
	struct vdec_dev *vd = ctx->vdev;
	int ret = 0;

	vd->active = ctx;
	mutex_lock(&ctx->ring_lock);
	ring_fill(ctx);
	mutex_unlock(&ctx->ring_lock);

	switch (ctx->state) {
	case ST_IDLE:
		if (!ctx->booted)
			ret = vdec_boot(ctx);
		if (!ret) {
			if (ctx->draining && !ctx->eos_set) {
				wr(vd, BIT_STREAM_PARAM, STREAM_END);
				ctx->eos_set = true;
			}
			vdec_seq_init(ctx);
			return;
		}
		break;
	case ST_HEADER:
		ret = vdec_register_fbs(ctx);
		if (ret)
			break;
		ctx->state = ST_RUN;
		fallthrough;
	case ST_RUN:
		vdec_pic_run(ctx);
		return;
	default:
		ret = -EINVAL;
		break;
	}
	if (ret)
		ctx->state = ST_ERROR;
	v4l2_m2m_job_finish(vd->m2m_dev, ctx->fh.m2m_ctx);
}

/*
 * A command stalled on an empty ring never completes by itself: end it. One
 * that still runs may stall later, after this was called; vdec_feed's caller
 * then ends it.
 */
static void vdec_job_abort(void *priv)
{
	struct vdec_ctx *ctx = priv;
	bool stalled;

	mutex_lock(&ctx->ring_lock);
	ctx->aborting = true;
	stalled = vdec_starved(ctx);
	ctx->waiting_data = false;
	mutex_unlock(&ctx->ring_lock);
	if (stalled)
		vdec_job_kill(ctx);
}

static const struct v4l2_m2m_ops vdec_m2m_ops = {
	.device_run = vdec_device_run,
	.job_ready = vdec_job_ready,
	.job_abort = vdec_job_abort,
};

/* ---- vb2 ---------------------------------------------------------------- */

static int vdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuf,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *f = V4L2_TYPE_IS_OUTPUT(vq->type) ?
					   &ctx->src_fmt : &ctx->dst_fmt;

	if (*nplanes)
		return sizes[0] < f->plane_fmt[0].sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = f->plane_fmt[0].sizeimage;
	if (!V4L2_TYPE_IS_OUTPUT(vq->type)) {
		*nbuf = clamp_t(unsigned int, *nbuf, ctx->need + 2, MAX_FB);
	}
	return 0;
}

static int vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *f = V4L2_TYPE_IS_OUTPUT(vb->type) ?
					   &ctx->src_fmt : &ctx->dst_fmt;

	if (vb2_plane_size(vb, 0) < f->plane_fmt[0].sizeimage)
		return -EINVAL;
	return 0;
}

static void vdec_buf_queue(struct vb2_buffer *vb)
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vdec_dev *vd = ctx->vdev;

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);

	if (!V4L2_TYPE_IS_OUTPUT(vb->type)) {
		/* back from user space: the firmware may decode into it */
		spin_lock_irq(&ctx->flg_lock);
		ctx->user_owned &= ~BIT(vb->index);
		ctx->hw_flg &= ~BIT(vb->index);
		ctx->returned |= BIT(vb->index);
		ctx->starved = false;
		spin_unlock_irq(&ctx->flg_lock);
		if (debug & 2)
			dev_info(vd->dev, "QBUF cap %u -> hw %#x user %#x\n",
				 vb->index, ctx->hw_flg, ctx->user_owned);
		return;
	}
	/* a stalled command waits for this */
	mutex_lock(&ctx->ring_lock);
	if (vdec_starved(ctx))
		vdec_feed(ctx);
	mutex_unlock(&ctx->ring_lock);
}

static void vdec_return_bufs(struct vdec_ctx *ctx, bool out,
			     enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *b;

	while ((b = out ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			  v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(b, state);
}

static int vdec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(q);
	struct vdec_dev *vd = ctx->vdev;

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		if (vd->active && vd->active != ctx) {
			vdec_return_bufs(ctx, true, VB2_BUF_STATE_QUEUED);
			return -EBUSY;
		}
		if (!vd->chunk[ctx->codec - vdec_codecs]) {
			vdec_return_bufs(ctx, true, VB2_BUF_STATE_QUEUED);
			return -ENOENT;
		}
		vd->active = ctx;
		ctx->state = ST_IDLE;
		ctx->wr = ctx->wr_total = ctx->src_off = 0;
		kfifo_reset(&ctx->meta);
		ctx->draining = ctx->eos_set = ctx->waiting_data = false;
		ctx->pic_n = 0;
		ctx->pic_ns_sum = ctx->pic_ns_max = 0;
		ctx->fill_ns_sum = ctx->fill_ns_max = ctx->fill_bytes = 0;
	} else if (ctx->state == ST_STOPPED) {
		/* capture restarted after a drain: nothing more to decode */
		ctx->state = ST_RUN;
	}
	return 0;
}

static void vdec_stop_streaming(struct vb2_queue *q)
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(q);
	struct vdec_dev *vd = ctx->vdev;

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->src_off = 0;
		if ((debug & 4) && ctx->pic_n)
			dev_info(vd->dev, "%u PIC_RUNs: %llu us average, %llu us max\n",
				 ctx->pic_n, div_u64(ctx->pic_ns_sum, ctx->pic_n * 1000ULL),
				 div_u64(ctx->pic_ns_max, 1000));
		if ((debug & 4) && ctx->fill_ns_sum)
			dev_info(vd->dev, "ring copies: %llu KB in %llu ms (%llu KB/s), %llu us max\n",
				 ctx->fill_bytes >> 10, div_u64(ctx->fill_ns_sum, 1000000),
				 div_u64((ctx->fill_bytes * 1000000000ULL) >> 10, ctx->fill_ns_sum),
				 div_u64(ctx->fill_ns_max, 1000));
		vdec_return_bufs(ctx, true, VB2_BUF_STATE_ERROR);
		cancel_delayed_work_sync(&vd->watchdog);
		vdec_close_instance(ctx);
		ctx->state = ST_IDLE;
		ctx->nfb = 0;
		if (vd->active == ctx)
			vd->active = NULL;
	} else {
		vdec_return_bufs(ctx, false, VB2_BUF_STATE_ERROR);
		if (ctx->state == ST_RUN) {
			/* frames go away: the stream has to start over */
			cancel_delayed_work_sync(&vd->watchdog);
			vdec_close_instance(ctx);
			ctx->state = ST_ERROR;
		}
		ctx->nfb = 0;
	}
}

static const struct vb2_ops vdec_vb2_ops = {
	.queue_setup = vdec_queue_setup,
	.buf_prepare = vdec_buf_prepare,
	.buf_queue = vdec_buf_queue,
	.start_streaming = vdec_start_streaming,
	.stop_streaming = vdec_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int vdec_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct vdec_ctx *ctx = priv;
	struct vdec_dev *vd = ctx->vdev;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	src->drv_priv = ctx;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->ops = &vdec_vb2_ops;
	src->mem_ops = &vb2_vmalloc_memops;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &vd->lock;
	src->dev = vd->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	/* capture buffers become the frame store: addresses needed up front */
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP;
	dst->drv_priv = ctx;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->ops = &vdec_vb2_ops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &vd->lock;
	dst->dev = vd->dev;
	return vb2_queue_init(dst);
}

/* ---- ioctls ------------------------------------------------------------ */

static int vdec_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, DRIVER_NAME, sizeof(cap->driver));
	strscpy(cap->card, "GX6605S video decoder", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" DRIVER_NAME, sizeof(cap->bus_info));
	return 0;
}

static int vdec_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct vdec_ctx *ctx = fh_to_ctx(fh);
	unsigned int i, n = 0;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		for (i = 0; i < NUM_CODECS; i++) {
			if (!ctx->vdev->chunk[i])
				continue;
			if (n++ == f->index) {
				f->pixelformat = vdec_codecs[i].pixfmt;
				f->flags = V4L2_FMT_FLAG_COMPRESSED;
				return 0;
			}
		}
		return -EINVAL;
	}
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static const struct vdec_codec *vdec_find_codec(struct vdec_dev *vd, u32 pixfmt)
{
	unsigned int i;

	for (i = 0; i < NUM_CODECS; i++)
		if (vdec_codecs[i].pixfmt == pixfmt && vd->chunk[i])
			return &vdec_codecs[i];
	return NULL;
}

static int vdec_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct vdec_ctx *ctx = fh_to_ctx(fh);

	f->fmt.pix_mp = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->src_fmt : ctx->dst_fmt;
	return 0;
}

static int vdec_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct vdec_ctx *ctx = fh_to_ctx(fh);
	struct v4l2_pix_format_mplane *p = &f->fmt.pix_mp;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		const struct vdec_codec *c = vdec_find_codec(ctx->vdev, p->pixelformat);

		if (!c)
			p->pixelformat = ctx->src_fmt.pixelformat;
		p->num_planes = 1;
		p->field = V4L2_FIELD_NONE;
		p->plane_fmt[0].bytesperline = 0;
		p->plane_fmt[0].sizeimage = clamp_t(u32, p->plane_fmt[0].sizeimage,
						    SZ_64K, SZ_2M);
		return 0;
	}
	/* the decoded size decides */
	*p = ctx->dst_fmt;
	return 0;
}

static int vdec_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct vdec_ctx *ctx = fh_to_ctx(fh);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	int ret;

	if (vb2_is_busy(vq))
		return -EBUSY;
	ret = vdec_try_fmt(file, fh, f);
	if (ret)
		return ret;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->src_fmt.pixelformat = f->fmt.pix_mp.pixelformat;
		ctx->src_fmt.plane_fmt[0].sizeimage = f->fmt.pix_mp.plane_fmt[0].sizeimage;
		ctx->src_fmt.colorspace = f->fmt.pix_mp.colorspace;
		ctx->codec = vdec_find_codec(ctx->vdev, ctx->src_fmt.pixelformat);
		if (f->fmt.pix_mp.width && f->fmt.pix_mp.height &&
		    ctx->state == ST_IDLE)
			vdec_set_formats(ctx, f->fmt.pix_mp.width,
					 f->fmt.pix_mp.height);
	}
	return 0;
}

static int vdec_g_selection(struct file *file, void *fh, struct v4l2_selection *s)
{
	struct vdec_ctx *ctx = fh_to_ctx(fh);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		s->r = ctx->visible;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r = (struct v4l2_rect){ 0, 0, ctx->width, ctx->height };
		return 0;
	}
	return -EINVAL;
}

static int vdec_decoder_cmd(struct file *file, void *fh, struct v4l2_decoder_cmd *dc)
{
	struct vdec_ctx *ctx = fh_to_ctx(fh);
	int ret = v4l2_m2m_ioctl_try_decoder_cmd(file, fh, dc);

	if (ret)
		return ret;
	if (dc->cmd == V4L2_DEC_CMD_STOP) {
		if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
		    ctx->state == ST_STOPPED)
			return 0;
		if (ctx->state != ST_RUN && ctx->state != ST_IDLE) {
			/* nothing decoded yet: just say so */
			vdec_signal_last(ctx);
			return 0;
		}
		mutex_lock(&ctx->ring_lock);
		ctx->draining = true;
		if (vdec_starved(ctx))
			vdec_feed(ctx);
		mutex_unlock(&ctx->ring_lock);
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	} else if (dc->cmd == V4L2_DEC_CMD_START) {
		if (ctx->state == ST_STOPPED) {
			/* a new stream: the firmware starts over */
			vdec_close_instance(ctx);
			ctx->state = ST_IDLE;
			ctx->wr = ctx->wr_total = ctx->src_off = 0;
			kfifo_reset(&ctx->meta);
			ctx->draining = ctx->eos_set = false;
		}
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	}
	return 0;
}

static int vdec_streamoff(struct file *file, void *fh, enum v4l2_buf_type type)
{
	int ret = v4l2_m2m_ioctl_streamoff(file, fh, type);

	fh_to_ctx(fh)->aborting = false;
	return ret;
}

static int vdec_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	}
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops vdec_ioctl_ops = {
	.vidioc_querycap = vdec_querycap,
	.vidioc_enum_fmt_vid_cap = vdec_enum_fmt,
	.vidioc_enum_fmt_vid_out = vdec_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vdec_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = vdec_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = vdec_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = vdec_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = vdec_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = vdec_s_fmt,
	.vidioc_g_selection = vdec_g_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = vdec_streamoff,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = vdec_decoder_cmd,
	.vidioc_subscribe_event = vdec_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- file operations --------------------------------------------------- */

static int vdec_open(struct file *file)
{
	struct vdec_dev *vd = video_drvdata(file);
	struct vdec_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->vdev = vd;
	mutex_init(&ctx->ring_lock);
	spin_lock_init(&ctx->flg_lock);
	INIT_KFIFO(ctx->meta);
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;

	ctx->codec = &vdec_codecs[0];
	ctx->src_fmt.pixelformat = ctx->codec->pixfmt;
	ctx->src_fmt.num_planes = 1;
	ctx->src_fmt.field = V4L2_FIELD_NONE;
	ctx->src_fmt.plane_fmt[0].sizeimage = SZ_512K;
	ctx->src_fmt.colorspace = V4L2_COLORSPACE_REC709;
	ctx->need = 4;
	vdec_set_formats(ctx, 720, 576);
	ctx->visible = (struct v4l2_rect){ 0, 0, 720, 576 };

	v4l2_ctrl_handler_init(&ctx->ctrls, 1);
	ctx->min_cap = v4l2_ctrl_new_std(&ctx->ctrls, NULL,
					 V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
					 1, MAX_FB, 1, ctx->need + 2);
	if (ctx->ctrls.error) {
		ret = ctx->ctrls.error;
		goto err;
	}
	ctx->fh.ctrl_handler = &ctx->ctrls;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vd->m2m_dev, ctx, vdec_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err;
	}
	/* the ring holds the stream, the firmware the frames */
	v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(ctx->fh.m2m_ctx, true);
	ctx->fh.m2m_ctx->ignore_cap_streaming = true;

	ret = vdec_alloc(vd, &ctx->bs, BS_SIZE);
	if (ret) {
		v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
		goto err;
	}
	v4l2_fh_add(&ctx->fh);
	return 0;
err:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int vdec_release(struct file *file)
{
	struct vdec_ctx *ctx = fh_to_ctx(file->private_data);
	struct vdec_dev *vd = ctx->vdev;

	mutex_lock(&vd->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&vd->lock);
	if (vd->active == ctx) {
		cancel_delayed_work_sync(&vd->watchdog);
		vdec_close_instance(ctx);
		vd->active = NULL;
	}
	vdec_free(vd, &ctx->bs);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_del(&ctx->fh);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

/*
 * Debug aid for display experiments: "index physical-address" of each
 * CAPTURE buffer of the active session (the frames are NV12, CbCr at
 * stride * aligned height).
 */
static ssize_t frame_phys_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct vdec_dev *vd = dev_get_drvdata(dev);
	struct vb2_queue *q;
	unsigned int i, n;
	int len = 0;

	mutex_lock(&vd->lock);
	if (vd->active) {
		q = v4l2_m2m_get_dst_vq(vd->active->fh.m2m_ctx);
		n = vb2_get_num_buffers(q);
		for (i = 0; i < n; i++)
			len += sysfs_emit_at(buf, len, "%u %pad\n", i,
				&(dma_addr_t){ vb2_dma_contig_plane_dma_addr(vb2_get_buffer(q, i), 0) });
	}
	mutex_unlock(&vd->lock);
	return len;
}
static DEVICE_ATTR_RO(frame_phys);

static const struct v4l2_file_operations vdec_fops = {
	.owner = THIS_MODULE,
	.open = vdec_open,
	.release = vdec_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* ---- probe -------------------------------------------------------------- */

static void vdec_release_fw(struct vdec_dev *vd)
{
	unsigned int i;

	release_firmware(vd->boot);
	for (i = 0; i < NUM_CODECS; i++)
		release_firmware(vd->chunk[i]);
}

static int vdec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vdec_dev *vd;
	struct resource *res;
	unsigned int i, n = 0;
	int ret;

	vd = devm_kzalloc(dev, sizeof(*vd), GFP_KERNEL);
	if (!vd)
		return -ENOMEM;
	vd->dev = dev;
	mutex_init(&vd->lock);
	INIT_DELAYED_WORK(&vd->watchdog, vdec_watchdog);

	vd->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vd->regs))
		return PTR_ERR(vd->regs);
	/* shared with other drivers: not claimed */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res)
		vd->cfg = devm_ioremap(dev, res->start, resource_size(res));
	if (!vd->cfg)
		dev_warn(dev, "no reset register in the device tree: a hang may last until a power cycle\n");
	vd->irq = platform_get_irq(pdev, 0);
	if (vd->irq < 0)
		return vd->irq;

	ret = of_reserved_mem_device_init(dev);
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "memory-region\n");
	dma_set_coherent_mask(dev, DMA_BIT_MASK(32));

	ret = request_firmware(&vd->boot, "gx6605s/boda-boot.bin", dev);
	if (ret)
		goto err_mem;
	if (vd->boot->size != BOOT_WORDS * 2) {
		ret = dev_err_probe(dev, -EINVAL, "boot section must be 4 KB\n");
		goto err_fw;
	}
	for (i = 0; i < NUM_CODECS; i++) {
		if (firmware_request_nowarn(&vd->chunk[i], vdec_codecs[i].fw, dev))
			continue;
		if (vdec_codecs[i].slot + vd->chunk[i]->size > CODE_BUF_SIZE) {
			release_firmware(vd->chunk[i]);
			vd->chunk[i] = NULL;
			continue;
		}
		n++;
	}
	if (!n) {
		ret = dev_err_probe(dev, -ENOENT, "no codec firmware\n");
		goto err_fw;
	}

	ret = vdec_alloc(vd, &vd->ctrl, CTRL_SIZE);
	if (ret)
		goto err_fw;

	vdec_halt(vd);		/* whatever ran before may have left it hung */
	ret = devm_request_threaded_irq(dev, vd->irq, vdec_irq, vdec_irq_thread,
					0, DRIVER_NAME, vd);
	if (ret)
		goto err_ctrl;

	ret = v4l2_device_register(dev, &vd->v4l2_dev);
	if (ret)
		goto err_ctrl;
	vd->m2m_dev = v4l2_m2m_init(&vdec_m2m_ops);
	if (IS_ERR(vd->m2m_dev)) {
		ret = PTR_ERR(vd->m2m_dev);
		goto err_v4l2;
	}

	strscpy(vd->vfd.name, DRIVER_NAME, sizeof(vd->vfd.name));
	vd->vfd.fops = &vdec_fops;
	vd->vfd.ioctl_ops = &vdec_ioctl_ops;
	vd->vfd.release = video_device_release_empty;
	vd->vfd.lock = &vd->lock;
	vd->vfd.v4l2_dev = &vd->v4l2_dev;
	vd->vfd.vfl_dir = VFL_DIR_M2M;
	vd->vfd.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&vd->vfd, vd);
	ret = video_register_device(&vd->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;
	platform_set_drvdata(pdev, vd);
	if (device_create_file(dev, &dev_attr_frame_phys))
		dev_warn(dev, "no frame_phys attribute\n");

	dev_info(dev, "%s, %u codec(s)%s%s\n", video_device_node_name(&vd->vfd), n,
		 vd->chunk[0] ? " mpeg2" : "", vd->chunk[1] ? " h264" : "");
	return 0;

err_m2m:
	v4l2_m2m_release(vd->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&vd->v4l2_dev);
err_ctrl:
	vdec_free(vd, &vd->ctrl);
err_fw:
	vdec_release_fw(vd);
err_mem:
	of_reserved_mem_device_release(dev);
	return ret;
}

static void vdec_remove(struct platform_device *pdev)
{
	struct vdec_dev *vd = platform_get_drvdata(pdev);

	device_remove_file(vd->dev, &dev_attr_frame_phys);
	video_unregister_device(&vd->vfd);
	v4l2_m2m_release(vd->m2m_dev);
	v4l2_device_unregister(&vd->v4l2_dev);
	cancel_delayed_work_sync(&vd->watchdog);
	vdec_halt(vd);
	vdec_free(vd, &vd->ctrl);
	vdec_release_fw(vd);
	of_reserved_mem_device_release(vd->dev);
}

static const struct of_device_id vdec_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-vdec" },
	{ }
};
MODULE_DEVICE_TABLE(of, vdec_of_match);

static struct platform_driver vdec_driver = {
	.probe = vdec_probe,
	.remove_new = vdec_remove,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = vdec_of_match,
	},
};
module_platform_driver(vdec_driver);

MODULE_DESCRIPTION("NationalChip GX6605S video decoder (Chips&Media BODA)");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("gx6605s/boda-boot.bin");
MODULE_FIRMWARE("gx6605s/boda-mpeg2.bin");
MODULE_FIRMWARE("gx6605s/boda-h264.bin");
