// SPDX-License-Identifier: GPL-2.0-only
/*
 * NationalChip GX6605S M2M crypto engine ("MTC"): DES and Triple DES
 *
 * The MTC is a memory-to-memory DMA block cipher engine. The GX6605S is cut
 * from the GX3211 die, but only its DES/3DES unit works: the vendor driver
 * refuses AES for this chip, and the hardware never completes an AES job.
 * This driver offers ecb(des), cbc(des), ecb(des3_ede) and cbc(des3_ede).
 *
 * Programming model (reverse engineered from the vendor eCos drivers, checked
 * against the FIPS 46/81 and SP 800-67 example vectors):
 *  - CTRL (0x00): bit 0 triple DES, bit 1 encrypt, bit 2 key ready,
 *    bits 9:7 mode (0 ECB, 1 CBC), bits 19:17 key source (0 = registers)
 *  - key n (0..2): bytes 0-3 big endian at 0x08 + 8n, bytes 4-7 at 0x04 + 8n;
 *    IV: bytes 0-3 at 0x4c, bytes 4-7 at 0x50
 *  - DMA: 0x1c source, 0x20 destination (bus addresses), 0x24 length in bytes
 *    (a multiple of 8); source and destination may be the same buffer
 *  - START (0x28) bit 0 runs the DES unit; INT_STAT (0x164, write 1 to clear)
 *    bit 0 = DES done; INT_EN (0x160) routes the status to the interrupt
 *  - 0x60: per-unit soft reset, pulsed before every job (as the vendor does)
 * The engine does not write the IV back, so CBC chaining is done here.
 *
 * Data goes through two bounce buffers, chunk_kb at a time: while the engine
 * works on one chunk, the CPU copies the next one in and the previous one
 * out. The engine streams about 50 MB/s; a short job ends sooner than a
 * sleep/wake-up round trip, so the driver spins for jobs it expects to end
 * within a few hundred microseconds and sleeps on the interrupt otherwise.
 * crypto_engine serialises requests.
 */

#include <crypto/engine.h>
#include <crypto/internal/des.h>
#include <crypto/internal/skcipher.h>
#include <crypto/scatterwalk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#define MTC_CTRL		0x000
#define  CTRL_TDES		BIT(0)
#define  CTRL_ENCRYPT		BIT(1)
#define  CTRL_KEY_READY		BIT(2)
#define  CTRL_MODE(m)		((m) << 7)
#define MTC_KEY_HI(n)		(0x008 + 8 * (n))
#define MTC_KEY_LO(n)		(0x004 + 8 * (n))
#define MTC_SRC			0x01c
#define MTC_DST			0x020
#define MTC_LEN			0x024
#define MTC_START		0x028
#define  START_DES		BIT(0)
#define MTC_IV_HI		0x04c
#define MTC_IV_LO		0x050
#define MTC_RESET		0x060
#define MTC_INT_EN		0x160
#define MTC_INT_STAT		0x164
#define  STAT_DES_DONE		BIT(0)
#define  STAT_ERRORS		(BIT(4) | BIT(5) | BIT(7))

#define MODE_ECB		0
#define MODE_CBC		1

#define MTC_BUF_SIZE		SZ_32K	/* per buffer; the length field has 21 bits */
#define MTC_TIMEOUT_MS		1000
#define MTC_SPIN_NS_PER_BYTE	30	/* a little slower than the engine */
#define MTC_SPIN_MAX_NS		400000

static unsigned int chunk_kb = 16;	/* measured best: 8 and 32 are ~7% slower */
module_param(chunk_kb, uint, 0644);
MODULE_PARM_DESC(chunk_kb, "KiB per engine job (1-32); requests are pipelined through two buffers");

struct gx_mtc_buf {
	void			*va;
	dma_addr_t		dma;
	u8			last_in[DES_BLOCK_SIZE];	/* CBC decrypt: next IV */
};

struct gx_mtc {
	struct device		*dev;
	void __iomem		*base;
	struct crypto_engine	*engine;
	struct completion	done;
	u32			status;
	bool			use_irq;
	struct gx_mtc_buf	buf[2];
};

struct gx_mtc_ctx {
	u8			key[DES3_EDE_KEY_SIZE];
	unsigned int		nkeys;
	u32			ctrl;
};

struct gx_mtc_reqctx {
	u32			mode;
	bool			encrypt;
};

/* the SoC has one engine */
static struct gx_mtc *gx_mtc;

static irqreturn_t gx_mtc_irq(int irq, void *data)
{
	struct gx_mtc *mtc = data;
	u32 stat = readl(mtc->base + MTC_INT_STAT);

	if (!stat)
		return IRQ_NONE;
	writel(~0u, mtc->base + MTC_INT_STAT);
	mtc->status = stat;
	complete(&mtc->done);
	return IRQ_HANDLED;
}

static void gx_mtc_idle(struct gx_mtc *mtc)
{
	writel(0, mtc->base + MTC_START);
	writel(0, mtc->base + MTC_CTRL);
	writel(~0u, mtc->base + MTC_INT_STAT);
}

/* start one in-place job on a buffer that is already synced for the device */
static void gx_mtc_start(struct gx_mtc *mtc, const struct gx_mtc_ctx *ctx,
			 u32 ctrl, const u8 *iv, dma_addr_t dma, unsigned int len)
{
	void __iomem *base = mtc->base;
	unsigned int i;

	gx_mtc_idle(mtc);
	writel(mtc->use_irq ? 0xff : 0, base + MTC_INT_EN);
	writel(0xff, base + MTC_RESET);
	writel(0, base + MTC_RESET);

	writel(ctrl, base + MTC_CTRL);
	writel(dma, base + MTC_SRC);
	writel(dma, base + MTC_DST);
	writel(len, base + MTC_LEN);
	for (i = 0; i < ctx->nkeys; i++) {
		writel(get_unaligned_be32(ctx->key + 8 * i), base + MTC_KEY_HI(i));
		writel(get_unaligned_be32(ctx->key + 8 * i + 4), base + MTC_KEY_LO(i));
	}
	if (iv) {
		writel(get_unaligned_be32(iv), base + MTC_IV_HI);
		writel(get_unaligned_be32(iv + 4), base + MTC_IV_LO);
	}

	reinit_completion(&mtc->done);
	mtc->status = 0;
	writel(ctrl | CTRL_KEY_READY, base + MTC_CTRL);
	writel(START_DES, base + MTC_START);
}

/* wait for the running job of len bytes and leave the engine idle */
static int gx_mtc_finish(struct gx_mtc *mtc, unsigned int len)
{
	void __iomem *base = mtc->base;
	u32 stat;
	int err = -ETIMEDOUT;

	if (mtc->use_irq) {
		u64 end = ktime_get_ns() +
			  min_t(u64, (u64)len * MTC_SPIN_NS_PER_BYTE + 50000, MTC_SPIN_MAX_NS);

		/* the interrupt still runs; this only skips the sleep */
		while (!completion_done(&mtc->done) && ktime_get_ns() < end)
			cpu_relax();
		if (completion_done(&mtc->done) ||
		    wait_for_completion_timeout(&mtc->done, msecs_to_jiffies(MTC_TIMEOUT_MS))) {
			stat = mtc->status;
			err = 0;
		}
	}
	if (err) {
		err = readl_poll_timeout(base + MTC_INT_STAT, stat, stat, 10,
					 MTC_TIMEOUT_MS * USEC_PER_MSEC);
		if (!err && mtc->use_irq) {
			dev_warn(mtc->dev, "job done without an interrupt, polling from now on\n");
			mtc->use_irq = false;
		}
	}

	gx_mtc_idle(mtc);
	writel(0, base + MTC_INT_EN);

	if (err) {
		dev_err(mtc->dev, "job timed out\n");
		return err;
	}
	if (!(stat & STAT_DES_DONE) || (stat & STAT_ERRORS)) {
		dev_err(mtc->dev, "job failed, status %#x\n", stat);
		return -EIO;
	}
	return 0;
}

static void gx_mtc_wipe_keys(struct gx_mtc *mtc)
{
	unsigned int i;

	for (i = 0; i < 3; i++) {
		writel(0, mtc->base + MTC_KEY_HI(i));
		writel(0, mtc->base + MTC_KEY_LO(i));
	}
}

/* copy a chunk of the source into a buffer and hand the buffer to the device */
static void gx_mtc_load(struct gx_mtc *mtc, struct gx_mtc_buf *b,
			struct skcipher_request *req, unsigned int nsrc,
			unsigned int off, unsigned int len)
{
	sg_pcopy_to_buffer(req->src, nsrc, b->va, len, off);
	memcpy(b->last_in, b->va + len - DES_BLOCK_SIZE, DES_BLOCK_SIZE);
	dma_sync_single_for_device(mtc->dev, b->dma, len, DMA_BIDIRECTIONAL);
}

static int gx_mtc_do_one(struct crypto_engine *engine, void *areq)
{
	struct skcipher_request *req = container_of(areq, struct skcipher_request, base);
	struct gx_mtc_ctx *ctx = crypto_skcipher_ctx(crypto_skcipher_reqtfm(req));
	struct gx_mtc_reqctx *rctx = skcipher_request_ctx(req);
	struct gx_mtc *mtc = gx_mtc;
	bool cbc = rctx->mode == MODE_CBC;
	u32 ctrl = ctx->ctrl | CTRL_MODE(rctx->mode) |
		   (rctx->encrypt ? CTRL_ENCRYPT : 0);
	unsigned int chunk = clamp(READ_ONCE(chunk_kb), 1U, MTC_BUF_SIZE / SZ_1K) * SZ_1K;
	unsigned int nsrc = sg_nents(req->src), ndst = sg_nents(req->dst);
	unsigned int off, len, nlen, i;
	u8 iv[DES_BLOCK_SIZE];
	int err = 0;

	if (cbc)
		memcpy(iv, req->iv, DES_BLOCK_SIZE);

	len = min(req->cryptlen, chunk);
	gx_mtc_load(mtc, &mtc->buf[0], req, nsrc, 0, len);
	gx_mtc_start(mtc, ctx, ctrl, cbc ? iv : NULL, mtc->buf[0].dma, len);

	for (i = 0, off = 0; off < req->cryptlen; i++, off += len, len = nlen) {
		struct gx_mtc_buf *b = &mtc->buf[i & 1], *nb = &mtc->buf[(i + 1) & 1];

		/* while chunk i runs: bring chunk i + 1 in */
		nlen = min(req->cryptlen - off - len, chunk);
		if (nlen)
			gx_mtc_load(mtc, nb, req, nsrc, off + len, nlen);

		err = gx_mtc_finish(mtc, len);
		if (err)
			break;
		dma_sync_single_for_cpu(mtc->dev, b->dma, len, DMA_BIDIRECTIONAL);

		if (cbc)
			memcpy(iv, rctx->encrypt ? b->va + len - DES_BLOCK_SIZE : b->last_in,
			       DES_BLOCK_SIZE);
		if (nlen)
			gx_mtc_start(mtc, ctx, ctrl, cbc ? iv : NULL, nb->dma, nlen);

		/* while chunk i + 1 runs: take chunk i out */
		sg_pcopy_from_buffer(req->dst, ndst, b->va, len, off);
	}

	gx_mtc_wipe_keys(mtc);
	if (!err && cbc)
		memcpy(req->iv, iv, DES_BLOCK_SIZE);

	local_bh_disable();
	crypto_finalize_skcipher_request(engine, req, err);
	local_bh_enable();
	return 0;
}

static int gx_mtc_queue(struct skcipher_request *req, u32 mode, bool encrypt)
{
	struct gx_mtc_reqctx *rctx = skcipher_request_ctx(req);

	if (!IS_ALIGNED(req->cryptlen, DES_BLOCK_SIZE))
		return -EINVAL;
	if (!req->cryptlen)
		return 0;

	rctx->mode = mode;
	rctx->encrypt = encrypt;
	return crypto_transfer_skcipher_request_to_engine(gx_mtc->engine, req);
}

static int gx_mtc_ecb_encrypt(struct skcipher_request *req)
{
	return gx_mtc_queue(req, MODE_ECB, true);
}

static int gx_mtc_ecb_decrypt(struct skcipher_request *req)
{
	return gx_mtc_queue(req, MODE_ECB, false);
}

static int gx_mtc_cbc_encrypt(struct skcipher_request *req)
{
	return gx_mtc_queue(req, MODE_CBC, true);
}

static int gx_mtc_cbc_decrypt(struct skcipher_request *req)
{
	return gx_mtc_queue(req, MODE_CBC, false);
}

static int gx_mtc_des_setkey(struct crypto_skcipher *tfm, const u8 *key,
			     unsigned int keylen)
{
	struct gx_mtc_ctx *ctx = crypto_skcipher_ctx(tfm);
	int err;

	err = verify_skcipher_des_key(tfm, key);
	if (err)
		return err;

	memcpy(ctx->key, key, DES_KEY_SIZE);
	ctx->nkeys = 1;
	ctx->ctrl = 0;
	return 0;
}

static int gx_mtc_des3_setkey(struct crypto_skcipher *tfm, const u8 *key,
			      unsigned int keylen)
{
	struct gx_mtc_ctx *ctx = crypto_skcipher_ctx(tfm);
	int err;

	err = verify_skcipher_des3_key(tfm, key);
	if (err)
		return err;

	memcpy(ctx->key, key, DES3_EDE_KEY_SIZE);
	ctx->nkeys = 3;
	ctx->ctrl = CTRL_TDES;
	return 0;
}

static int gx_mtc_init_tfm(struct crypto_skcipher *tfm)
{
	crypto_skcipher_set_reqsize(tfm, sizeof(struct gx_mtc_reqctx));
	return 0;
}

static void gx_mtc_exit_tfm(struct crypto_skcipher *tfm)
{
	struct gx_mtc_ctx *ctx = crypto_skcipher_ctx(tfm);

	memzero_explicit(ctx, sizeof(*ctx));
}

#define GX_MTC_ALG(_name, _drv, _keysize, _setkey, _ivsize, _mode)	\
{									\
	.base = {							\
		.base = {						\
			.cra_name	 = _name,			\
			.cra_driver_name = _drv,			\
			.cra_priority	 = 300,				\
			.cra_flags	 = CRYPTO_ALG_ASYNC |		\
					   CRYPTO_ALG_KERN_DRIVER_ONLY,	\
			.cra_blocksize	 = DES_BLOCK_SIZE,		\
			.cra_ctxsize	 = sizeof(struct gx_mtc_ctx),	\
			.cra_module	 = THIS_MODULE,			\
		},							\
		.min_keysize	= _keysize,				\
		.max_keysize	= _keysize,				\
		.ivsize		= _ivsize,				\
		.setkey		= _setkey,				\
		.encrypt	= gx_mtc_##_mode##_encrypt,		\
		.decrypt	= gx_mtc_##_mode##_decrypt,		\
		.init		= gx_mtc_init_tfm,			\
		.exit		= gx_mtc_exit_tfm,			\
	},								\
	.op.do_one_request = gx_mtc_do_one,				\
}

static struct skcipher_engine_alg gx_mtc_algs[] = {
	GX_MTC_ALG("ecb(des)", "ecb-des-gx6605s", DES_KEY_SIZE,
		   gx_mtc_des_setkey, 0, ecb),
	GX_MTC_ALG("cbc(des)", "cbc-des-gx6605s", DES_KEY_SIZE,
		   gx_mtc_des_setkey, DES_BLOCK_SIZE, cbc),
	GX_MTC_ALG("ecb(des3_ede)", "ecb-des3-gx6605s", DES3_EDE_KEY_SIZE,
		   gx_mtc_des3_setkey, 0, ecb),
	GX_MTC_ALG("cbc(des3_ede)", "cbc-des3-gx6605s", DES3_EDE_KEY_SIZE,
		   gx_mtc_des3_setkey, DES_BLOCK_SIZE, cbc),
};

static void gx_mtc_free_bufs(struct gx_mtc *mtc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtc->buf); i++)
		if (mtc->buf[i].va)
			dma_free_noncoherent(mtc->dev, MTC_BUF_SIZE, mtc->buf[i].va,
					     mtc->buf[i].dma, DMA_BIDIRECTIONAL);
}

static int gx_mtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gx_mtc *mtc;
	unsigned int i;
	int irq, err;

	if (gx_mtc)
		return -EBUSY;

	mtc = devm_kzalloc(dev, sizeof(*mtc), GFP_KERNEL);
	if (!mtc)
		return -ENOMEM;
	mtc->dev = dev;
	init_completion(&mtc->done);

	mtc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mtc->base))
		return PTR_ERR(mtc->base);

	gx_mtc_idle(mtc);
	writel(0, mtc->base + MTC_INT_EN);

	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		err = devm_request_irq(dev, irq, gx_mtc_irq, 0, dev_name(dev), mtc);
		if (err)
			return dev_err_probe(dev, err, "cannot request irq %d\n", irq);
		mtc->use_irq = true;
	}

	for (i = 0; i < ARRAY_SIZE(mtc->buf); i++) {
		mtc->buf[i].va = dma_alloc_noncoherent(dev, MTC_BUF_SIZE, &mtc->buf[i].dma,
						       DMA_BIDIRECTIONAL, GFP_KERNEL);
		if (!mtc->buf[i].va) {
			err = -ENOMEM;
			goto free_bufs;
		}
	}

	mtc->engine = crypto_engine_alloc_init(dev, true);
	if (!mtc->engine) {
		err = -ENOMEM;
		goto free_bufs;
	}
	err = crypto_engine_start(mtc->engine);
	if (err)
		goto exit_engine;

	platform_set_drvdata(pdev, mtc);
	gx_mtc = mtc;
	err = crypto_engine_register_skciphers(gx_mtc_algs, ARRAY_SIZE(gx_mtc_algs));
	if (err) {
		gx_mtc = NULL;
		goto exit_engine;
	}

	dev_info(dev, "DES/3DES ECB/CBC engine (%s)\n",
		 mtc->use_irq ? "interrupt" : "polled");
	return 0;

exit_engine:
	crypto_engine_exit(mtc->engine);
free_bufs:
	gx_mtc_free_bufs(mtc);
	return err;
}

static void gx_mtc_remove(struct platform_device *pdev)
{
	struct gx_mtc *mtc = platform_get_drvdata(pdev);

	crypto_engine_unregister_skciphers(gx_mtc_algs, ARRAY_SIZE(gx_mtc_algs));
	crypto_engine_exit(mtc->engine);
	gx_mtc_idle(mtc);
	writel(0, mtc->base + MTC_INT_EN);
	gx_mtc_free_bufs(mtc);
	gx_mtc = NULL;
}

static const struct of_device_id gx_mtc_of_match[] = {
	{ .compatible = "nationalchip,gx6605s-mtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, gx_mtc_of_match);

static struct platform_driver gx_mtc_driver = {
	.probe	= gx_mtc_probe,
	.remove	= gx_mtc_remove,
	.driver	= {
		.name		= "gx6605s-mtc",
		.of_match_table	= gx_mtc_of_match,
	},
};
module_platform_driver(gx_mtc_driver);

MODULE_DESCRIPTION("NationalChip GX6605S DES/3DES engine");
MODULE_LICENSE("GPL");
