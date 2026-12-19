// SPDX-License-Identifier: GPL-2.0
/*
 * boda_probe: boot the GX6605S video decoder (Chips&Media BODA, BIT
 * processor at 0x04200000) with a firmware image and ask it for its
 * version/product code, then halt it again. Bring-up aid, not a driver.
 *
 * The boot sequence follows the vendor VPU_Init (gxavdev cm16/VpuApi.c):
 * the whole image goes into a DRAM code buffer as 64-bit words (per 4
 * halfwords: low word = w2:w3, high word = w0:w1), the first 2048
 * halfwords also through BIT_CODE_DOWN, then BIT_CODE_RUN.
 *
 * insmod boda_probe.ko [fw=redline|cm16]
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "boda_fw.h"	/* boda_redline_bin[], boda_cm16_bin[] (u16 LE) */

#define BIT_PHYS		0x04200000

#define BIT_CODE_RUN		0x000
#define BIT_CODE_DOWN		0x004
#define BIT_INT_CLEAR		0x00c
#define BIT_CODE_RESET		0x014
#define BIT_CUR_PC		0x018
#define BIT_CODE_BUF_ADDR	0x100
#define BIT_WORK_BUF_ADDR	0x104
#define BIT_PARA_BUF_ADDR	0x108
#define BIT_STREAM_CTRL		0x10c
#define BIT_FRAME_MEM_CTRL	0x110
#define BIT_BUSY		0x160
#define BIT_RUN_COMMAND		0x164
#define BIT_RUN_INDEX		0x168
#define BIT_RUN_COD_STD		0x16c
#define BIT_INT_ENABLE		0x170
#define BIT_INT_REASON		0x174
#define RET_VER_NUM		0x1c0
#define RET_CODE_REV		0x1c4

#define FIRMWARE_GET		0xf

#define CODE_BUF_SIZE		(152 * 1024)
#define WORK_BUF_SIZE		(512 * 1024)
#define PARA_BUF2_SIZE		(2 * 1024)
#define PARA_BUF_SIZE		(10 * 1024)
#define TOTAL_SIZE		(CODE_BUF_SIZE + WORK_BUF_SIZE + PARA_BUF2_SIZE + PARA_BUF_SIZE)

static char *fw = "redline";
module_param(fw, charp, 0444);

static struct platform_device *pdev;

static int wait_idle(void __iomem *bit, const char *what)
{
	int i;

	for (i = 0; i < 20000; i++) {		/* 200 ms */
		if (!readl(bit + BIT_BUSY))
			return 0;
		udelay(10);
	}
	pr_err("boda: %s: still busy, PC %#x\n", what, readl(bit + BIT_CUR_PC));
	return -ETIMEDOUT;
}

static int __init boda_probe_init(void)
{
	const u16 *code;
	unsigned int words, i;
	void __iomem *bit;
	dma_addr_t phys;
	u32 *buf, pc1, pc2, ver, rev;
	int ret;

	if (!strcmp(fw, "cm16")) {
		code = (const u16 *)boda_cm16_bin;
		words = boda_cm16_bin_len / 2;
	} else {
		code = (const u16 *)boda_redline_bin;
		words = boda_redline_bin_len / 2;
	}

	pdev = platform_device_register_simple("boda-probe", -1, NULL, 0);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);
	dma_coerce_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));

	bit = ioremap(BIT_PHYS, 0x200);
	if (!bit) {
		ret = -ENOMEM;
		goto out_dev;
	}
	buf = dma_alloc_coherent(&pdev->dev, TOTAL_SIZE, &phys, GFP_KERNEL);
	if (!buf) {
		ret = -ENOMEM;
		goto out_unmap;
	}
	memset(buf, 0, TOTAL_SIZE);
	pr_info("boda: fw %s (%u words), buffers at %pad, PC %#x\n",
		fw, words, &phys, readl(bit + BIT_CUR_PC));

	for (i = 0; i + 3 < words; i += 4) {
		buf[i / 2] = (code[i + 2] << 16) | code[i + 3];
		buf[i / 2 + 1] = (code[i + 0] << 16) | code[i + 1];
	}
	wmb();

	writel(0, bit + BIT_CODE_RUN);
	for (i = 0; i < 64; i++)		/* clear the parameter registers */
		writel(0, bit + BIT_CODE_BUF_ADDR + i * 4);
	writel(phys + CODE_BUF_SIZE, bit + BIT_WORK_BUF_ADDR);
	writel(phys + CODE_BUF_SIZE + WORK_BUF_SIZE + PARA_BUF2_SIZE,
	       bit + BIT_PARA_BUF_ADDR);
	writel(phys, bit + BIT_CODE_BUF_ADDR);
	writel(0, bit + BIT_STREAM_CTRL);
	writel(1 << 2, bit + BIT_FRAME_MEM_CTRL);	/* CbCr interleaved */
	writel(0, bit + BIT_INT_ENABLE);

	for (i = 0; i < 2048; i++)
		writel((i << 16) | code[i], bit + BIT_CODE_DOWN);
	/* reset the BIT processor (as mainline coda does), then run */
	writel(readl(bit + BIT_CODE_RESET) | 1, bit + BIT_CODE_RESET);
	udelay(10);
	writel(readl(bit + BIT_CODE_RESET) & ~1, bit + BIT_CODE_RESET);
	writel(1, bit + BIT_BUSY);
	writel(1, bit + BIT_CODE_RUN);
	ret = wait_idle(bit, "boot");
	pr_info("boda: after boot: PC %#x busy %u\n", readl(bit + BIT_CUR_PC),
		readl(bit + BIT_BUSY));
	if (ret)
		goto out_halt;

	writel(0, bit + RET_VER_NUM);
	writel(0, bit + RET_CODE_REV);
	writel(1, bit + BIT_BUSY);
	writel(0, bit + BIT_RUN_INDEX);
	writel(0, bit + BIT_RUN_COD_STD);
	writel(FIRMWARE_GET, bit + BIT_RUN_COMMAND);
	ret = wait_idle(bit, "FIRMWARE_GET");
	ver = readl(bit + RET_VER_NUM);
	rev = readl(bit + RET_CODE_REV);
	pr_info("boda: RET_VER_NUM %#010x -> product %#06x, version %u.%u.%u; code rev %#x (%u)\n",
		ver, ver >> 16, (ver >> 12) & 0xf, (ver >> 8) & 0xf, ver & 0xff,
		rev, rev);

out_halt:
	writel(0, bit + BIT_CODE_RUN);
	writel(0, bit + BIT_INT_ENABLE);
	pc1 = readl(bit + BIT_CUR_PC);
	msleep(20);
	pc2 = readl(bit + BIT_CUR_PC);
	if (pc1 == pc2) {
		dma_free_coherent(&pdev->dev, TOTAL_SIZE, buf, phys);
		pr_info("boda: halted (PC %#x), buffers freed\n", pc2);
	} else {
		pr_err("boda: PC still moving (%#x -> %#x): leaking the buffers\n",
		       pc1, pc2);
	}
out_unmap:
	iounmap(bit);
out_dev:
	platform_device_unregister(pdev);
	/* nothing to keep loaded: fail the load so it can simply be rerun */
	return ret ? ret : -EAGAIN;
}
module_init(boda_probe_init);

MODULE_DESCRIPTION("GX6605S BODA video decoder probe");
MODULE_LICENSE("GPL");
