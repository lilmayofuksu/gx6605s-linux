// SPDX-License-Identifier: GPL-2.0
/*
 * boda_dec: decode a few frames of an elementary stream on the GX6605S
 * video decoder (Chips&Media BODA, BIT processor at 0x04200000) and write
 * one decoded frame to a file. Bring-up test, not a driver: it runs at load
 * time and then fails the load so it can be rerun.
 *
 * insmod boda_dec.ko in=/tmp/test.m2v codec=mpeg2|h264 out=/tmp/out.nv12 [frame=0]
 *
 * Verified 2026-12-18: MPEG-2 and H.264 (main) 720x576 decode match ffmpeg
 * (MPEG-2 75.6 dB PSNR, H.264 bit-exact).
 *
 * Sequence after the vendor VpuApi (gxavdev cm16) plus what the box's own
 * eCos does differently (ecos.elf VPU_Init 0x900e2968, VPU_DecOpen
 * 0x900dfce0, VPU_DecSetInitialOpt 0x900e02d4):
 *  - firmware = 4 KB boot section (BIT_CODE_DOWN) + a per-codec code chunk
 *    copied to its slot in the code buffer; BIT+0x58 = end of the chunk;
 *    work buffer right after the chunk, parameter buffer 0x27000 later
 *  - GDI_CLOSE must be 0 (a close from a previous session stays latched)
 *  - GDMA+0x5c = (codecMode << 2) | 2 at open
 *  - SEQ_OPTION 0x3800 | reorder << 1
 *  - parameter buffer words are 64-bit swapped (index ^ 1)
 * then SEQ_INIT, SET_FRAME_BUF, PIC_RUN per frame, SEQ_END, GDI close, halt.
 * The whole stream sits in the bitstream buffer with the end-of-stream flag
 * set. Frames are NV12 (CbCr interleaved), stride = width rounded to 16.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/kernel_read_file.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include "boda_fw2.h"	/* boot code + per-codec code chunks from the box */

#define BIT_PHYS		0x04200000
#define GDMA_OFF		0x1000

#define BIT_CODE_RUN		0x000
#define BIT_CODE_DOWN		0x004
#define BIT_CODE_RESET		0x014
#define BIT_CUR_PC		0x018
#define BIT_CODE_SIZE		0x058	/* not in the SDK, see boot() */
#define BIT_CODE_BUF_ADDR	0x100
#define BIT_WORK_BUF_ADDR	0x104
#define BIT_PARA_BUF_ADDR	0x108
#define BIT_STREAM_CTRL		0x10c
#define BIT_FRAME_MEM_CTRL	0x110
#define BIT_STREAM_PARAM	0x114
#define BIT_RD_PTR_0		0x120
#define BIT_WR_PTR_0		0x124
#define BIT_AXI_SRAM_USE	0x140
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
#define RET_DEC_SEQ_FRATE_DR	0x1f0
#define RET_DEC_SEQ_SUCCESS	0x1c0
#define RET_DEC_SEQ_SRC_SIZE	0x1c4
#define RET_DEC_SEQ_FRAME_NEED	0x1cc
#define RET_DEC_SEQ_FRAME_DELAY	0x1d0
#define RET_DEC_SEQ_HEADER_REPORT 0x1e4
#define RET_DEC_SEQ_FRATE_NR	0x1ec

#define CMD_SET_FRAME_BUF_NUM	0x180
#define CMD_SET_FRAME_BUF_STRIDE 0x184

#define CMD_DEC_PIC_ROT_MODE	0x180
#define CMD_DEC_PIC_ROT_INDEX	0x184
#define CMD_DEC_PIC_ROT_STRIDE	0x190
#define CMD_DEC_PIC_OPTION	0x194
#define CMD_DEC_PIC_SKIP_NUM	0x198
#define RET_DEC_PIC_SIZE	0x1bc
#define RET_DEC_PIC_FRAME_NUM	0x1c0
#define RET_DEC_PIC_FRAME_IDX	0x1c4
#define RET_DEC_PIC_ERR_MB	0x1c8
#define RET_DEC_PIC_TYPE	0x1cc
#define RET_DEC_PIC_SUCCESS	0x1d8
#define RET_DEC_PIC_CUR_IDX	0x1dc

#define GDI_CONTROL		(GDMA_OFF + 0x034)
#define GDMA_CODEC_SEL		(GDMA_OFF + 0x05c)
#define GDI_CLOSE		(GDMA_OFF + 0x0f0)
#define GDI_EMPTY		(GDMA_OFF + 0x0f4)

#define SEQ_INIT		1
#define SEQ_END			2
#define PIC_RUN			3
#define SET_FRAME_BUF		4
#define FIRMWARE_GET		0xf

#define AVC_DEC			0
#define MP2_DEC			2

/*
 * Buffer layout as the box's eCos VPU_Init: code buffer (0x1e000 max) with
 * the codec's code chunk at its slot, work buffer right after the chunk,
 * parameter buffer 0x27000 after that.
 */
#define CODE_BUF_SIZE		0x1e000
#define WORK_BUF_SIZE		0x27000
#define PARA_BUF_SIZE		(12 * 1024)
#define CTRL_SIZE		(CODE_BUF_SIZE + WORK_BUF_SIZE + PARA_BUF_SIZE)
#define BS_SIZE			(512 * 1024)
#define MAX_FRAMES		8

static char *in = "/tmp/test.m2v";
static char *out = "/tmp/out.nv12";
static char *codec = "mpeg2";
static int frame;		/* which displayed frame to write (0 = first) */
static int runs = 8;		/* max PIC_RUNs */
static int seqopt = 0x3802;
static int rot;			/* output through the rotator (post-processor) */
module_param(rot, int, 0444);
module_param(seqopt, int, 0444);
module_param(in, charp, 0444);
module_param(out, charp, 0444);
module_param(codec, charp, 0444);
module_param(frame, int, 0444);
module_param(runs, int, 0444);

struct dmabuf {
	void *virt;
	dma_addr_t phys;
	size_t size;
};

static struct device *dev;
static void __iomem *bit;

static int dalloc(struct dmabuf *b, size_t size)
{
	b->size = size;
	b->virt = dma_alloc_coherent(dev, size, &b->phys, GFP_KERNEL);
	if (!b->virt)
		return -ENOMEM;
	memset(b->virt, 0, size);
	return 0;
}

static void dfree(struct dmabuf *b)
{
	if (b->virt)
		dma_free_coherent(dev, b->size, b->virt, b->phys);
	b->virt = NULL;
}

static u32 rd(u32 off) { return readl(bit + off); }
static void wr(u32 off, u32 v) { writel(v, bit + off); }

static int wait_idle(const char *what, int ms)
{
	int i;

	for (i = 0; i < ms * 100; i++) {
		if (!rd(BIT_BUSY))
			return 0;
		udelay(10);
	}
	pr_err("boda: %s: timeout, PC %#x MSG %08x %08x %08x\n", what,
	       rd(BIT_CUR_PC), rd(BIT_MSG_0), rd(BIT_MSG_1), rd(BIT_MSG_2));
	return -ETIMEDOUT;
}

static int command(int mode, int cmd, const char *what, int ms)
{
	wr(BIT_BUSY, 1);
	wr(BIT_RUN_INDEX, 0);
	wr(BIT_RUN_COD_STD, mode);
	wr(BIT_RUN_COMMAND, cmd);
	return wait_idle(what, ms);
}

/*
 * The BIT firmware is in two parts (box eCos, sub_900FAA24/VPU_Init): a 4 KB
 * boot section downloaded through BIT_CODE_DOWN, and per-codec code chunks,
 * stored ready in code-buffer layout, each copied to a fixed slot in the
 * code buffer (slot = sum of the sizes of the table entries before it).
 * BIT+0x58 is the end of the chunk.
 */
static int boot(struct dmabuf *ctrl, const void *chunk, u32 len, u32 slot,
		u32 *codeend)
{
	const u16 *bootcode = (const u16 *)bootcode_bin;
	unsigned int i;
	u32 end = slot + len, work = ctrl->phys + end;

	memcpy(ctrl->virt + slot, chunk, len);
	wmb();
	wr(BIT_CODE_RUN, 0);
	/*
	 * Reopen the memory interface: a previous session's close (0x11,
	 * as VPU_DecClose does) stays latched, and every DRAM access of the
	 * BIT (code fetch, stream) then stalls.
	 */
	wr(GDI_CLOSE, 0);
	for (i = 0; i < 64; i++)
		wr(BIT_CODE_BUF_ADDR + i * 4, 0);
	wr(BIT_WORK_BUF_ADDR, work);
	wr(BIT_PARA_BUF_ADDR, work + WORK_BUF_SIZE);
	wr(BIT_CODE_BUF_ADDR, ctrl->phys);
	wr(BIT_CODE_SIZE, end);
	wr(BIT_STREAM_CTRL, 0);			/* 64-bit little endian */
	wr(BIT_FRAME_MEM_CTRL, 1 << 2);		/* CbCr interleaved, LE */
	wr(BIT_INT_ENABLE, 0);
	for (i = 0; i < 2048; i++)
		wr(BIT_CODE_DOWN, (i << 16) | bootcode[i]);
	/* the eCos boots once per power-on; we may find it running */
	wr(BIT_CODE_RESET, rd(BIT_CODE_RESET) | 1);
	udelay(10);
	wr(BIT_CODE_RESET, rd(BIT_CODE_RESET) & ~1);
	wr(BIT_BUSY, 1);
	wr(BIT_CODE_RUN, 1);
	if (wait_idle("boot", 200))
		return -ETIMEDOUT;
	wr(0x1c0, 0);
	command(0, FIRMWARE_GET, "FIRMWARE_GET", 200);
	pr_info("boda: booted, firmware %#x, chunk %#x+%#x\n", rd(0x1c0), slot, len);
	*codeend = end;
	return 0;
}

static int write_file(const char *path, const void *a, size_t alen,
		      const void *b, size_t blen)
{
	struct file *f = filp_open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	loff_t pos = 0;
	ssize_t r;

	if (IS_ERR(f))
		return PTR_ERR(f);
	r = kernel_write(f, a, alen, &pos);
	if (r == alen && b)
		r = kernel_write(f, b, blen, &pos);
	filp_close(f, NULL);
	return r < 0 ? r : 0;
}

static int __init boda_dec_init(void)
{
	struct dmabuf ctrl = {}, bs = {}, fb[MAX_FRAMES] = {}, mv[MAX_FRAMES] = {}, scratch = {}, rotb = {};
	struct platform_device *pdev;
	int mode = strcmp(codec, "h264") ? MP2_DEC : AVC_DEC;
	const void *chunk;
	u32 chunklen, slot, codeend = 0;
	unsigned int i;
	void *stream = NULL;
	size_t fsize = 0;
	ssize_t len;
	u32 *para, v, w, h, need, stride, ysize, csize, pc1, pc2;
	int ret, nfb, shown = 0, run;

	if (mode == AVC_DEC) {
		chunk = bitcode_res0d_codec0_bin;
		chunklen = bitcode_res0d_codec0_bin_len;
		slot = 0x6000;
	} else {
		chunk = bitcode_res10_codec2_bin;
		chunklen = bitcode_res10_codec2_bin_len;
		slot = 0;
	}

	len = kernel_read_file_from_path(in, 0, &stream, BS_SIZE - 1024, &fsize,
					 READING_UNKNOWN);
	if (len < 0) {
		pr_err("boda: read %s: %zd\n", in, len);
		return len;
	}
	pr_info("boda: %s: %zd bytes, codec %s (%d)\n", in, len, codec, mode);

	pdev = platform_device_register_simple("boda-dec", -1, NULL, 0);
	if (IS_ERR(pdev)) {
		vfree(stream);
		return PTR_ERR(pdev);
	}
	dev = &pdev->dev;
	dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
	bit = ioremap(BIT_PHYS, 0x2000);
	ret = -ENOMEM;
	if (!bit || dalloc(&ctrl, CTRL_SIZE) || dalloc(&bs, BS_SIZE) ||
	    dalloc(&scratch, 64 * 1024))
		goto out;
	ret = boot(&ctrl, chunk, chunklen, slot, &codeend);
	para = ctrl.virt + codeend + WORK_BUF_SIZE;
	if (ret)
		goto halt;

	/* open: the whole stream in the bitstream buffer, end of stream set */
	memcpy(bs.virt, stream, len);
	wmb();
	wr(BIT_RD_PTR_0, bs.phys);
	wr(BIT_WR_PTR_0, bs.phys + len);
	wr(BIT_FRM_DIS_FLG_0, 0);
	wr(BIT_STREAM_PARAM, 1 << 2);		/* end of stream, instance 0 */
	/*
	 * Codec select on the GDMA side: the box's eCos VPU_DecOpen writes
	 * (codecMode << 2) | 2 here; the old SDK has no such register.
	 */
	wr(GDMA_CODEC_SEL, (mode << 2) | 2);

	/* SEQ_INIT */
	for (i = CMD_DEC_SEQ_OPTION; i <= RET_DEC_SEQ_FRATE_DR; i += 4)
		wr(i, 0);
	wr(CMD_DEC_SEQ_BB_START, bs.phys);
	wr(CMD_DEC_SEQ_BB_SIZE, BS_SIZE / 1024);
	wr(CMD_DEC_SEQ_OPTION, seqopt);		/* eCos: 0x3800 | reorder << 1 | dbk */
	wr(CMD_DEC_SEQ_SRC_SIZE, 0);
	wr(BIT_RUN_AUX_STD, 0);
	ret = command(mode, SEQ_INIT, "SEQ_INIT", 500);
	v = rd(RET_DEC_SEQ_SRC_SIZE);
	w = v >> 16;
	h = v & 0xffff;
	need = rd(RET_DEC_SEQ_FRAME_NEED);
	pr_info("boda: after SEQ_INIT: MSG %08x %08x %08x, INT_REASON %#x, STREAM_PARAM %#x, rd %#x wr %#x, exact rd %#x/%#x\n",
		rd(BIT_MSG_0), rd(BIT_MSG_1), rd(BIT_MSG_2), rd(BIT_INT_REASON),
		rd(BIT_STREAM_PARAM), rd(BIT_RD_PTR_0), rd(BIT_WR_PTR_0),
		rd(0x144), rd(0x148));
	pr_info("boda: SEQ_INIT success %#x, %ux%u, frames needed %u, delay %u, header %#x, rate %u/%u, rd %#x\n",
		rd(RET_DEC_SEQ_SUCCESS), w, h, need, rd(RET_DEC_SEQ_FRAME_DELAY),
		rd(RET_DEC_SEQ_HEADER_REPORT), rd(RET_DEC_SEQ_FRATE_NR),
		rd(RET_DEC_SEQ_FRATE_DR), rd(BIT_RD_PTR_0));
	if (ret || !(rd(RET_DEC_SEQ_SUCCESS) & 1) || !w || !h || w > 1920 ||
	    h > 1088 || need > MAX_FRAMES - 1) {
		ret = ret ?: -EINVAL;
		goto end;
	}

	/* frame buffers: NV12, stride = width rounded to 16, height to 16 */
	stride = ALIGN(w, 16);
	ysize = stride * ALIGN(h, 16);
	csize = ysize / 2;
	nfb = need + 1;
	for (i = 0; i < nfb; i++) {
		if (dalloc(&fb[i], ysize + csize) ||
		    (mode == AVC_DEC && dalloc(&mv[i], ysize / 4))) {
			ret = -ENOMEM;
			goto end;
		}
	}
	if (rot && dalloc(&rotb, ysize + csize)) {
		ret = -ENOMEM;
		goto end;
	}
	/* every slot valid: unused ones point at the scratch buffer */
	for (i = 0; i < PARA_BUF_SIZE / 4; i++)
		para[i] = scratch.phys;
	/*
	 * The BIT reads the parameter buffer as 64-bit words with the two
	 * 32-bit halves swapped (as mainline coda's coda_parabuf_write does
	 * for CODA7: p[index ^ 1]); the vendor's non-EVB code got it wrong
	 * for this chip (Y and CbCr came out swapped).
	 */
	for (i = 0; i < nfb; i++) {
		para[(i * 3 + 0) ^ 1] = fb[i].phys;
		para[(i * 3 + 1) ^ 1] = fb[i].phys + ysize;
		para[(i * 3 + 2) ^ 1] = fb[i].phys + ysize;	/* unused: interleaved */
		if (mode == AVC_DEC)
			para[(96 + i) ^ 1] = mv[i].phys;
	}
	/*
	 * Rotator output (box eCos VPU_DecStartOneFrame: ROT_INDEX = an entry
	 * of this table past the decoder's own frames, GDI_CONTROL 1 -> 0).
	 */
	if (rot) {
		para[(nfb * 3 + 0) ^ 1] = rotb.phys;
		para[(nfb * 3 + 1) ^ 1] = rotb.phys + ysize;
		para[(nfb * 3 + 2) ^ 1] = rotb.phys + ysize;
	}
	wmb();
	wr(CMD_SET_FRAME_BUF_NUM, nfb);
	wr(CMD_SET_FRAME_BUF_STRIDE, stride);
	wr(BIT_AXI_SRAM_USE, 0);
	wr(BIT_RUN_AUX_STD, 0);
	ret = command(mode, SET_FRAME_BUF, "SET_FRAME_BUF", 200);
	pr_info("boda: SET_FRAME_BUF %d x %u bytes, stride %u: %d\n", nfb,
		ysize + csize, stride, ret);
	if (ret)
		goto end;

	for (run = 0; run < runs; run++) {
		int disp, cur;

		if (rot) {
			memset(rotb.virt, 0x55, ysize + csize);
			wmb();
			/*
			 * rot=1: box eCos form (ROT_INDEX into the frame table);
			 * rot=2: + cm15 ROT_STRIDE; rot=3: cm15 GDI info entry
			 * (5 words at GDMA+0x400 + index * 20) for the output.
			 */
			wr(GDI_CONTROL, 1);
			wr(CMD_DEC_PIC_ROT_MODE, 0x10);		/* rotator on, 0 deg */
			wr(CMD_DEC_PIC_ROT_INDEX, nfb);
			if (rot == 2)
				wr(CMD_DEC_PIC_ROT_STRIDE, stride);
			if (rot == 3) {
				u32 e = GDMA_OFF + 0x400 + nfb * 5 * 4;

				wr(e + 0x00, (1 << 16) | stride);	/* CbCr interleaved */
				wr(e + 0x04, (ALIGN(w, 16) << 16) | ALIGN(h, 16));
				wr(e + 0x08, rotb.phys);
				wr(e + 0x0c, rotb.phys + ysize);
				wr(e + 0x10, rotb.phys + ysize);
			}
			wr(GDI_CONTROL, 0);
		} else {
			wr(CMD_DEC_PIC_ROT_MODE, 0);
		}
		wr(CMD_DEC_PIC_OPTION, 0);
		wr(CMD_DEC_PIC_SKIP_NUM, 0);
		wr(BIT_AXI_SRAM_USE, 0);
		wr(BIT_RUN_AUX_STD, 0);
		ret = command(mode, PIC_RUN, "PIC_RUN", 500);
		disp = (int)rd(RET_DEC_PIC_FRAME_IDX);
		cur = (int)rd(RET_DEC_PIC_CUR_IDX);
		v = rd(RET_DEC_PIC_SIZE);
		pr_info("boda: PIC_RUN %d: success %#x type %#x num %u disp %d cur %d size %ux%u errmb %u rd %#x\n",
			run, rd(RET_DEC_PIC_SUCCESS), rd(RET_DEC_PIC_TYPE),
			rd(RET_DEC_PIC_FRAME_NUM), disp, cur, v >> 16, v & 0xffff,
			rd(RET_DEC_PIC_ERR_MB), rd(BIT_RD_PTR_0));
		if (ret)
			break;
		if (disp >= 0 && disp < nfb) {
			if (shown++ == frame) {
				ret = write_file(out, rot ? rotb.virt : fb[disp].virt,
						 ysize + csize, NULL, 0);
				pr_info("boda: frame %d (buffer %d%s) -> %s: %d, head %*ph\n",
					frame, disp, rot ? ", via rotator" : "", out,
					ret, 8, rot ? rotb.virt : fb[disp].virt);
				if (rot) {
					char *p2 = kasprintf(GFP_KERNEL, "%s.dec", out);

					if (p2) {
						write_file(p2, fb[disp].virt,
							   ysize + csize, NULL, 0);
						kfree(p2);
					}
				}
				break;
			}
			/* hand the buffer back to the decoder */
			wr(BIT_FRM_DIS_FLG_0, rd(BIT_FRM_DIS_FLG_0) & ~BIT(disp));
		} else if (disp == -1) {
			break;		/* end of stream */
		}
	}

end:
	wr(BIT_RUN_AUX_STD, 0);
	command(mode, SEQ_END, "SEQ_END", 200);
	wr(GDI_CLOSE, 0x11);
	for (i = 0; i < 1000 && rd(GDI_EMPTY) != 0x77; i++)
		udelay(10);
	if (rd(GDI_EMPTY) != 0x77)
		pr_warn("boda: GDI not empty: %#x\n", rd(GDI_EMPTY));
halt:
	wr(BIT_CODE_RUN, 0);
	pc1 = rd(BIT_CUR_PC);
	msleep(20);
	pc2 = rd(BIT_CUR_PC);
	if (pc1 != pc2) {
		pr_err("boda: PC still moving (%#x -> %#x): leaking buffers\n", pc1, pc2);
		goto leak;
	}
	for (i = 0; i < MAX_FRAMES; i++) {
		dfree(&fb[i]);
		dfree(&mv[i]);
	}
	dfree(&rotb);
	dfree(&scratch);
	dfree(&bs);
	dfree(&ctrl);
out:
	if (bit)
		iounmap(bit);
	platform_device_unregister(pdev);
leak:
	vfree(stream);
	return ret ? ret : -EAGAIN;
}
module_init(boda_dec_init);

MODULE_DESCRIPTION("GX6605S BODA single-frame decode test");
MODULE_LICENSE("GPL");
