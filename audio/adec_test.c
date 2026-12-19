// SPDX-License-Identifier: GPL-2.0
/*
 * adec_test: bring-up test for the GX6605S audio decoder, an OpenRISC
 * (OR1200) MCU at 0x04600000 running vendor codec firmware from SDRAM.
 * Decodes an MPEG audio elementary stream from a file to s16le stereo PCM,
 * following the vendor gx3201 HAL protocol (see
 * gx6605s-adec.c):
 *
 *   insmod adec_test.ko fw=/lib/firmware/gx6605s/adec-mpeg12a.bin \
 *          in=/root/adec/tvnet.mp2 out=/tmp/out.s16 [frames=N] [ctl=0x...] [irq=37]
 *
 * The frame loop polls INT; with irq >= 0 (a hardware IRQ number of the
 * intc) a handler also acks and counts the interrupts, to verify the line.
 *
 * Memory: one coherent block = 2 MiB MCU window (firmware at +0) | header |
 * params | params1 (4 KiB each), plus an ES ring holding the whole file and
 * a planar PCM ring (2 planes). Shared words are big-endian (OR1K).
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel_read_file.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#define ADEC_PHYS	0x04600000
#define R_EEAR		0x104
#define R_EPCR		0x108
#define R_EXPC		0x10c
#define R_INTEN		0x114
#define R_INT		0x118
#define R_BASEADDR	0x11c
#define R_CTRL		0x120
#define R_ESA_START	0x140
#define R_ESA_SIZE	0x144
#define R_PCM_START	0x150
#define R_PCM_SIZE	0x154
#define R_ESA_FRAME	0x158
#define R_ESA_W		0x15c
#define R_PCM_W_START	0x168
#define R_SDRAM1	0x188
#define R_STD		0x190
#define R_FS		0x194
#define R_BITRATE	0x198
#define R_ESA_R		0x19c
#define R_PCM_W		0x1a4
#define R_DECODE_INFO	0x1a8
#define R_CHANNELS	0x1b8
#define R_SDRAM2	0x1cc

#define INT_DECODE_FINISH	BIT(0)
#define INT_NEED_DATA		BIT(1)
#define INT_EMPTY_FINISH	BIT(2)
#define INT_INIT_OK		BIT(4)
#define INT_RST_OK		BIT(5)

#define CTRL_TASK_DECODE	2
#define CTRL_RESTART		BIT(4)
#define CTRL_DATA_EMPTY		BIT(5)
#define CTRL_FRAMES_1		(1 << 8)
#define CTRL_PARK		BIT(24)
#define CTRL_PLANAR		BIT(25)
#define CTRL_KICK		BIT(31)

#define OR_VENDOR	0x200000	/* the firmware's stack starts at its top */
#define OR_SIZE		(win_kb * 1024)
#define ADEC_BLOCK	(OR_SIZE + 0x3000)
#define PLANE_SIZE	0x10000		/* per channel */
#define ESA_SLACK	0x1000

static uint win_kb = 2048;	/* MCU window; < 2048 relocates the firmware stack */
module_param(win_kb, uint, 0444);
static char *fw = "/lib/firmware/gx6605s/adec-mpeg12a.bin";
static char *in = "/root/adec/tvnet.mp2";
static char *out = "/tmp/adec.s16";
static int frames = 100000;
static uint ctl;		/* extra decode_ctrl bits (e.g. eCos codec standard [23:20]) */
static uint orclk = 237000000;
static int irq = -1;		/* intc hardware IRQ to verify (vendor: 37) */
static uint p3;			/* params +0x0C (adec_ctrl union) */
static uint pad = 4;		/* zero bytes appended at EOS */
module_param(pad, uint, 0444);
static bool padsync;		/* pad = a copy of the first frame header */
module_param(padsync, bool, 0444);
static uint planes = 2;		/* PCM planes to allocate (vendor: 8) */
module_param(planes, uint, 0444);
static int fill = -1;		/* pattern byte for the window above the image, then map what changed */
module_param(fill, int, 0444);
/*
 * Dolby (dolby51.bin): params+0x0C = window offset of a 66-word BE header
 * (SDK struct dolby_info_header = the reference decoder's command line):
 * word 0 b_exist, 1 pcmwordtype, 13 l_exist, 14 outlfe, 15 m_exist,
 * 17 m (output mode), 18 n_exist, 19 outnchans, 29 frameend, 63-65 ddout.
 */
static bool dolby;
module_param(dolby, bool, 0444);
static int dmode = -1;		/* -m output mode */
module_param(dmode, int, 0444);
static int dlfe = -1;		/* -l output LFE */
module_param(dlfe, int, 0444);
static int dnch = -1;		/* -n output channels */
module_param(dnch, int, 0444);
static int dword;		/* -b pcm word type */
module_param(dword, int, 0444);
static bool raw;		/* write all planes as s32 (native order) */
module_param(raw, bool, 0444);
static int tmo = 200;		/* per-frame timeout, ms */
module_param(tmo, int, 0444);
static uint dh[16];		/* more header words: index,value,index,value... */
static int ndh;
module_param_array(dh, uint, &ndh, 0444);

/* print the 4 KiB pages of the MCU window (above the image) that are not the fill pattern */
static void map_usage(const u8 *win, size_t from)
{
	size_t pg, run_start = 0, first = 0, last = 0;
	bool in_run = false;
	u32 pat = (u8)fill * 0x01010101u;

	for (pg = from / 4096; pg <= OR_SIZE / 4096; pg++) {
		bool used = false;
		size_t o;

		if (pg < OR_SIZE / 4096)
			for (o = max(pg * 4096, from); o < (pg + 1) * 4096; o += 4) {
				if (*(const u32 *)(win + o) != pat) {
					used = true;
					if (!first)
						first = o;
					last = o;
				}
			}
		if (used && !in_run) {
			run_start = pg;
			in_run = true;
		} else if (!used && in_run) {
			pr_info("adec: window used: %#zx..%#zx\n", run_start * 4096, pg * 4096);
			in_run = false;
		}
	}
	pr_info("adec: window: first changed byte %#zx, last %#zx (image ends %#zx)\n",
		first, last + 3, from);
}
module_param(fw, charp, 0444);
module_param(in, charp, 0444);
module_param(out, charp, 0444);
module_param(frames, int, 0444);
module_param(ctl, uint, 0444);
module_param(orclk, uint, 0444);
module_param(irq, int, 0444);
module_param(p3, uint, 0444);

static void __iomem *reg;
static u32 pending, irq_seen, irq_bits;
static unsigned int irq_count;

static u32 rd(u32 o) { return readl(reg + o); }
static void wr(u32 o, u32 v) { writel(v, reg + o); }

static void dump(const char *why)
{
	pr_info("adec: %s: INT %08x INTEN %08x CTRL %08x BASE %08x EPCR %08x EEAR %08x EXPC %08x "
		"INFO %08x R %08x PCMW %08x FS %u CH %08x STD %08x\n", why,
		rd(R_INT), rd(R_INTEN), rd(R_CTRL), rd(R_BASEADDR), rd(R_EPCR), rd(R_EEAR),
		rd(R_EXPC), rd(R_DECODE_INFO), rd(R_ESA_R), rd(R_PCM_W), rd(R_FS),
		rd(R_CHANNELS), rd(R_STD));
}

static irqreturn_t adec_irq(int virq, void *data)
{
	u32 st = rd(R_INT) & rd(R_INTEN);

	if (!st)
		return IRQ_NONE;
	wr(R_INT, st);
	WRITE_ONCE(irq_seen, READ_ONCE(irq_seen) | st);
	irq_bits |= st;
	irq_count++;
	return IRQ_HANDLED;
}

static u32 poll_int(u32 mask, int ms)
{
	int i;

	for (i = 0; i < ms * 10; i++) {
		pending |= rd(R_INT) | xchg(&irq_seen, 0);
		if (pending & mask)
			return pending;
		udelay(100);
	}
	return 0;
}

static void ack(u32 bits)
{
	wr(R_INT, bits);
	pending &= ~bits;
}

static void park(void)
{
	if (!(rd(R_BASEADDR) & 1))
		return;
	wr(R_CTRL, (rd(R_CTRL) & ~CTRL_KICK) | CTRL_PARK);
	if (!poll_int(INT_RST_OK, 100))
		dump("park: no RST_OK");
	wr(R_CTRL, rd(R_CTRL) & ~(CTRL_KICK | 0xf));
	wr(R_BASEADDR, rd(R_BASEADDR) & ~1);
}

static int map_irq(int hwirq)
{
	struct of_phandle_args args = { .args_count = 1, .args = { hwirq } };
	int virq;

	args.np = of_find_compatible_node(NULL, NULL, "csky,gx6605s-intc");
	if (!args.np)
		return -ENODEV;
	virq = irq_create_of_mapping(&args);
	of_node_put(args.np);
	return virq ? virq : -EINVAL;
}

static int __init adec_test_init(void)
{
	struct platform_device *pdev;
	struct device *dev;
	void *fwdata = NULL, *es = NULL, *blk = NULL, *esa = NULL, *pcm = NULL;
	dma_addr_t blk_p, esa_p, pcm_p;
	size_t fwsize = 0, essize = 0, esa_size;
	ssize_t fwlen, eslen;
	s16 *outbuf = NULL;
	struct file *of = NULL;
	loff_t opos = 0;
	size_t outn = 0;
	u32 rd_off = 0, pcm_off = 0, restart = 1, fs = 0, nch = 0, nout, last_nout = 0;
	int ret, n, errs = 0, i, virq = -1, eos = 0;
	ktime_t t0;
	__be32 *params;

	fwlen = kernel_read_file_from_path(fw, 0, &fwdata, OR_SIZE, &fwsize, READING_FIRMWARE);
	if (fwlen < 0) {
		pr_err("adec: firmware %s: %zd\n", fw, fwlen);
		return fwlen;
	}
	eslen = kernel_read_file_from_path(in, 0, &es, 4 << 20, &essize, READING_UNKNOWN);
	if (eslen < 0) {
		pr_err("adec: input %s: %zd\n", in, eslen);
		vfree(fwdata);
		return eslen;
	}
	pr_info("adec: firmware %s %zd bytes, stream %s %zd bytes\n", fw, fwlen, in, eslen);

	pdev = platform_device_register_simple("adec-test", -1, NULL, 0);
	if (IS_ERR(pdev)) {
		ret = PTR_ERR(pdev);
		goto out_free;
	}
	dev = &pdev->dev;
	dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
	reg = ioremap(ADEC_PHYS, 0x200);
	esa_size = ALIGN(eslen + ESA_SLACK, PAGE_SIZE);
	blk = dma_alloc_coherent(dev, ADEC_BLOCK, &blk_p, GFP_KERNEL);
	esa = dma_alloc_coherent(dev, esa_size, &esa_p, GFP_KERNEL);
	planes = clamp(planes, 2u, 8u);
	pcm = dma_alloc_coherent(dev, planes * PLANE_SIZE, &pcm_p, GFP_KERNEL);
	outbuf = vmalloc(PLANE_SIZE * planes);	/* one plane's worth, interleaved s16 */
	ret = -ENOMEM;
	if (!reg || !blk || !esa || !pcm || !outbuf)
		goto out_dev;
	of = filp_open(out, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	if (IS_ERR(of)) {
		ret = PTR_ERR(of);
		of = NULL;
		pr_err("adec: open %s: %d\n", out, ret);
		goto out_dev;
	}
	pr_info("adec: block %pad, esa %pad (%zu), pcm %pad (2 x %u)\n", &blk_p, &esa_p,
		esa_size, &pcm_p, PLANE_SIZE);
	dump("before");

	/* hold the MCU, load the firmware and the parameter blocks */
	park();
	wr(R_INTEN, 0);
	wr(R_BASEADDR, blk_p);
	memset(blk, 0, ADEC_BLOCK);
	memcpy(blk, fwdata, fwlen);
	if (OR_SIZE != OR_VENDOR) {
		u32 o;

		/* crt0: l.movhi r1,0x1f; l.ori r1,r1,0xfffc (stack at 2 MiB) */
		for (o = 0x100; o + 8 <= fwlen; o += 4)
			if (be32_to_cpup(blk + o) == 0x1820001f &&
			    be32_to_cpup(blk + o + 4) == 0xa821fffc) {
				*(__be32 *)(blk + o) = cpu_to_be32(0x18200000 | ((OR_SIZE >> 16) - 1));
				pr_info("adec: stack moved to %#x (crt0 at %#x)\n", OR_SIZE - 4, o);
				break;
			}
	}
	if (fill >= 0)
		memset(blk + fwlen, fill, OR_SIZE - fwlen);
	params = blk + OR_SIZE + 0x1000;
	params[0] = cpu_to_be32(orclk);
	params[1] = cpu_to_be32(1000);
	params[3] = cpu_to_be32(p3);
	if (dolby) {
		__be32 *h = blk + OR_SIZE;

		h[0] = cpu_to_be32(1);			/* -b */
		h[1] = cpu_to_be32(dword);
		if (dlfe >= 0) {
			h[13] = cpu_to_be32(1);		/* -l */
			h[14] = cpu_to_be32(dlfe);
		}
		if (dmode >= 0) {
			h[15] = cpu_to_be32(1);		/* -m */
			h[17] = cpu_to_be32(dmode);
		}
		if (dnch >= 0) {
			h[18] = cpu_to_be32(1);		/* -n */
			h[19] = cpu_to_be32(dnch);
		}
		h[29] = cpu_to_be32(0xffffffff);	/* frameend */
		h[63] = cpu_to_be32(OR_SIZE + 0x800);	/* ddout (DCV only) */
		h[64] = cpu_to_be32(0x800);
		h[65] = cpu_to_be32(4);			/* ddoutid */
		for (i = 0; i + 1 < ndh; i += 2)
			if (dh[i] < 66)
				h[dh[i]] = cpu_to_be32(dh[i + 1]);
		if (!p3)
			params[3] = cpu_to_be32(OR_SIZE);
	}
	wr(R_SDRAM1, blk_p + OR_SIZE + 0x1000);
	wr(R_SDRAM2, blk_p + OR_SIZE + 0x2000);

	/* the whole stream in the ES ring; planar PCM ring */
	memcpy(esa, es, eslen);
	if (padsync && pad >= 4 && eslen >= 4)
		memcpy(esa + eslen, es, 4);	/* a sync word to end the last frame */
	wr(R_ESA_START, esa_p);
	wr(R_ESA_SIZE, esa_size);
	wr(R_PCM_START, pcm_p);
	wr(R_PCM_SIZE, PLANE_SIZE);
	wr(R_CTRL, CTRL_PLANAR | ctl);
	wmb();

	if (irq >= 0) {
		virq = map_irq(irq);
		if (virq > 0)
			ret = request_irq(virq, adec_irq, 0, "adec-test", NULL);
		if (virq <= 0 || ret) {
			pr_err("adec: irq %d: virq %d ret %d\n", irq, virq, ret);
			virq = -1;
		} else {
			pr_info("adec: hwirq %d = virq %d\n", irq, virq);
		}
	}

	/* boot */
	ack(0xffffffff);
	wr(R_BASEADDR, blk_p | 1);
	if (!poll_int(INT_INIT_OK, 500)) {
		dump("no INIT_OK");
		ret = -ETIMEDOUT;
		goto out_park;
	}
	ack(INT_INIT_OK);
	wr(R_INTEN, 0x0f);
	dump("booted");

	t0 = ktime_get();
	for (n = 0; n < frames; n++) {
		u32 st, r, e, err, cnt, bytes;

		if (rd_off >= eslen + (eos ? pad : 0))
			break;
		for (i = 0; i < 1000 && (rd(R_CTRL) & CTRL_KICK); i++)
			udelay(100);
		wr(R_ESA_FRAME, rd_off);
		wr(R_PCM_W_START, pcm_off & ~3);
		wr(R_ESA_W, eslen - 1 + (eos ? pad : 0));
		wr(R_CTRL, (rd(R_CTRL) & 0x7ffff0c0) | CTRL_PLANAR | ctl |
			   (eos ? CTRL_DATA_EMPTY : 0) |
			   (restart ? CTRL_RESTART : 0) | CTRL_FRAMES_1 | CTRL_TASK_DECODE);
		wr(R_INTEN, rd(R_INTEN) | INT_DECODE_FINISH | INT_NEED_DATA | INT_EMPTY_FINISH);
		wr(R_CTRL, rd(R_CTRL) | CTRL_KICK);

		st = poll_int(INT_DECODE_FINISH | INT_NEED_DATA | INT_EMPTY_FINISH, tmo);
		if (st & INT_NEED_DATA) {
			/* all of the file is in the ring: end of stream */
			ack(INT_NEED_DATA);
			pr_info("adec: frame %d: need data (%u bytes) at %u - EOS\n", n,
				rd(R_DECODE_INFO) & 0xffff, rd_off);
			eos = 1;
			wr(R_INTEN, rd(R_INTEN) | INT_EMPTY_FINISH | INT_DECODE_FINISH);
			wr(R_CTRL, (rd(R_CTRL) & ~CTRL_KICK) | CTRL_DATA_EMPTY);
			/*
			 * The firmware only re-checks once the write pointer
			 * moves (0x15C past its saved copy 0x1B0), even with
			 * DATA_EMPTY: append a few zero bytes (the ring slack).
			 */
			if (pad)
				wr(R_ESA_W, eslen - 1 + pad);
			st = poll_int(INT_DECODE_FINISH | INT_EMPTY_FINISH, tmo);
		}
		if (!st) {
			dump("frame timeout");
			break;
		}
		if (st & INT_EMPTY_FINISH) {
			ack(INT_EMPTY_FINISH);
			pr_info("adec: frame %d: EMPTY_FINISH (INT %08x, R %u)\n", n, st,
				rd(R_ESA_R));
			if (!(st & INT_DECODE_FINISH))
				break;
		}
		ack(INT_DECODE_FINISH);
		err = (rd(R_DECODE_INFO) >> 16) & 0x7fff;
		r = rd(R_ESA_R);
		rd_off = (r + 1) % esa_size;
		if (err) {
			if (errs++ < 10)
				pr_info("adec: frame %d: error %#x, next %u\n", n, err, rd_off);
			restart = 1;
			continue;
		}
		restart = 0;
		e = rd(R_PCM_W);
		bytes = (e - pcm_off + PLANE_SIZE + 1) % PLANE_SIZE;
		fs = rd(R_FS);
		nch = rd(R_CHANNELS) & 0xff;
		if (n < 3 || eos)
			pr_info("adec: frame %d (+%lld us): pcm %u, esa end %u, pcm %u bytes/plane, %u Hz, %u ch (%08x), %u bit/s\n",
				n, ktime_us_delta(ktime_get(), t0), pcm_off, r, bytes, fs, nch, rd(R_CHANNELS), rd(R_BITRATE));
		/* planar BE32 words, 16-bit range -> interleaved s16 stereo */
		nout = raw ? planes : clamp(nch, 1u, planes);
		if (nout != last_nout) {
			pr_info("adec: frame %d: %u channels out (fw says %u)\n", n, nout, nch);
			last_nout = nout;
		}
		rmb();
		for (cnt = 0; cnt < bytes / 4; cnt++) {
			u32 o = (pcm_off + cnt * 4) % PLANE_SIZE, c;

			for (c = 0; c < nout; c++) {
				u32 v = be32_to_cpu(*(__be32 *)(pcm + c * PLANE_SIZE + o));

				if (raw)
					((u32 *)outbuf)[nout * cnt + c] = v;
				else
					outbuf[nout * cnt + c] = (s16)v;
			}
		}
		kernel_write(of, outbuf, cnt * nout * (raw ? 4 : 2), &opos);
		outn += 2 * cnt;
		pcm_off = (e + 1) % PLANE_SIZE;
		if (eos && (st & INT_EMPTY_FINISH))
			break;
	}
	pr_info("adec: %d frame runs, %d errors, %zu samples/ch, %u Hz, %u ch, es %u/%zd, %lld us\n",
		n, errs, outn / 2, fs, nch, rd_off, eslen, ktime_us_delta(ktime_get(), t0));
	if (virq > 0)
		pr_info("adec: %u interrupts, bits seen %08x\n", irq_count, irq_bits);
	dump("end");
	ret = 0;

out_park:
	park();
	if (fill >= 0)
		map_usage(blk, fwlen);
	ack(0xffffffff);
	wr(R_INTEN, 0);
	wr(R_BASEADDR, 0);
	if (virq > 0)
		free_irq(virq, NULL);
out_dev:
	if (of)
		filp_close(of, NULL);
	vfree(outbuf);
	if (pcm)
		dma_free_coherent(dev, planes * PLANE_SIZE, pcm, pcm_p);
	if (esa)
		dma_free_coherent(dev, esa_size, esa, esa_p);
	if (blk)
		dma_free_coherent(dev, ADEC_BLOCK, blk, blk_p);
	if (reg)
		iounmap(reg);
	platform_device_unregister(pdev);
out_free:
	vfree(es);
	vfree(fwdata);
	/* a test: never stays loaded */
	return ret ? ret : -EAGAIN;
}
module_init(adec_test_init);

MODULE_DESCRIPTION("GX6605S audio decoder (OR1K MCU) bring-up test");
MODULE_LICENSE("GPL");
