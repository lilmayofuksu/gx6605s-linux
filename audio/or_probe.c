// SPDX-License-Identifier: GPL-2.0
/*
 * or_probe: run a hand-assembled OpenRISC program on the GX6605S audio MCU
 * (instead of codec firmware) that dumps the CPU's configuration SPRs and
 * measures its clock with the tick timer, to answer "what is this core /
 * could it run Linux" (it would need an MMU).
 *
 * The MCU sees the 2 MiB window at baseaddr as address 0 (reset vector 0x100);
 * the vendor firmware addresses host-written blocks as (phys - base) | 0x20000000
 * and the SoC registers at phys | 0x30000000 (decoder regs = 0x34600000).
 *
 * Like the firmware, the program runs its loop from the I-cache and parks on
 * request (decode_ctrl bit 24 -> INT bit 5, then l.j .): clearing baseaddr bit 0
 * while the core does uncached bus accesses wedges it until a power cycle.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define ADEC_PHYS	0x04600000
#define R_EXPC		0x10c
#define R_INT		0x118
#define R_BASEADDR	0x11c
#define R_CTRL		0x120
#define OR_SIZE		0x200000

/* OR1K encodings */
#define MFSPR(d, k)	(0xb4000000 | (d) << 21 | (k))
#define MTSPR(b, k)	(0xc0000000 | (((k) >> 11) & 0x1f) << 21 | (b) << 11 | ((k) & 0x7ff))
#define SW(off, a, b)	(0xd4000000 | (((off) >> 11) & 0x1f) << 21 | (a) << 16 | (b) << 11 | ((off) & 0x7ff))
#define LWZ(d, off, a)	(0x84000000 | (d) << 21 | (a) << 16 | ((off) & 0xffff))
#define MOVHI(d, k)	(0x18000000 | (d) << 21 | (k))
#define ORI(d, a, k)	(0xa8000000 | (d) << 21 | (a) << 16 | (k))
#define ANDI(d, a, k)	(0xa4000000 | (d) << 21 | (a) << 16 | (k))
#define ADDI(d, a, i)	(0x9c000000 | (d) << 21 | (a) << 16 | ((i) & 0xffff))
#define SRLI(d, a, l)	(0xb8000040 | (d) << 21 | (a) << 16 | (l))
#define SFEQI(a, i)	(0xbc000000 | (a) << 16 | ((i) & 0xffff))
#define SFNE(a, b)	(0xe4200000 | (a) << 16 | (b) << 11)
#define J(words)	(0x00000000 | ((words) & 0x3ffffff))
#define BF(words)	(0x10000000 | ((words) & 0x3ffffff))
#define NOP		0x15000000

#define SPR_SR		0x11
#define SPR_ICBIR	0x2002
#define SPR_TTMR	0x5000
#define SPR_TTCR	0x5001

static const struct { u16 spr; const char *name; } sprs[] = {
	{ 0, "VR" }, { 1, "UPR" }, { 2, "CPUCFGR" }, { 3, "DMMUCFGR" }, { 4, "IMMUCFGR" },
	{ 5, "DCCFGR" }, { 6, "ICCFGR" }, { 7, "DCFGR" }, { 8, "PCCFGR" }, { 9, "VR2" },
	{ 10, "AVR" }, { 11, "EVBAR" }, { 12, "AECR" }, { 13, "AESR" }, { 16, "NPC" },
	{ 17, "SR" }, { 18, "PPC" }, { 32, "EPCR0" }, { 48, "EEAR0" }, { 64, "ESR0" },
	{ 0x0800, "DMMUCR" }, { 0x1000, "IMMUCR" }, { 0x1800, "DCCR" }, { 0x2000, "ICCR" },
	{ 0x2801, "MACLO" }, { 0x2802, "MACHI" }, { 0x3010, "DMR1" }, { 0x3011, "DMR2" },
	{ 0x3014, "DSR" }, { 0x4000, "PMR" }, { 0x4800, "PICMR" }, { 0x4802, "PICSR" },
	{ 0x5000, "TTMR" }, { 0x5001, "TTCR" }, { 0x5800, "FPCSR" },
};

#define RES_OFF		0x3000		/* results (via the 0x20000000 view) */
/* words after the SPR dump, relative to RES_OFF */
#define W_TTMR		0x100		/* TTMR read back after writing it */
#define W_TT0		0x104		/* TTCR right after the write */
#define W_TT1		0x108		/* TTCR after the I-cache invalidate */
#define W_SR		0x10c		/* SR after enabling the I-cache */
#define W_LOOP_TT	0x110		/* loop: TTCR */
#define W_LOOP_N	0x114		/* loop: iteration count */

static u32 *code;
static int n;

static void emit(u32 v)
{
	code[n] = cpu_to_be32(v);
	n++;
}

static int __init or_probe_init(void)
{
	struct platform_device *pdev;
	struct device *dev;
	void __iomem *reg;
	dma_addr_t p;
	u32 *mem, *res;
	int i, l1, l2;
	ktime_t t0, t1;
	s64 us;
	u32 c0, c1, k0, k1, pc[8];

	pdev = platform_device_register_simple("or-probe", -1, NULL, 0);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);
	dev = &pdev->dev;
	dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
	reg = ioremap(ADEC_PHYS, 0x200);
	mem = dma_alloc_coherent(dev, OR_SIZE, &p, GFP_KERNEL);
	if (!reg || !mem)
		goto out;
	if (readl(reg + R_BASEADDR) & 1) {
		pr_err("orprobe: MCU is running (baseaddr %08x), not touching it\n",
		       readl(reg + R_BASEADDR));
		goto out;
	}
	writel(0, reg + R_CTRL);
	memset(mem, 0, OR_SIZE);
	res = mem + RES_OFF / 4;
	memset32(res, 0xdeadbeef, 0x100);

	code = mem + 0x100 / 4;
	n = 0;
	emit(MOVHI(0, 0));			/* r0 = 0 (not hardwired on OR1200) */
	emit(MOVHI(3, 0x2000));
	emit(ORI(3, 3, RES_OFF));		/* r3 = results */
	emit(MOVHI(7, 0x3460));			/* r7 = decoder registers */
	for (i = 0; i < ARRAY_SIZE(sprs); i++) {
		emit(MFSPR(4, sprs[i].spr));
		emit(SW(i * 4, 3, 4));
	}
	/* tick timer: continuous mode, no interrupt; read it back */
	emit(MOVHI(4, 0xc000));
	emit(MTSPR(4, SPR_TTMR));
	emit(MFSPR(4, SPR_TTMR));
	emit(SW(W_TTMR, 3, 4));
	emit(MFSPR(4, SPR_TTCR));
	emit(SW(W_TT0, 3, 4));
	/* invalidate the 16 KiB I-cache (as the firmware's crt0), enable it */
	emit(ADDI(10, 0, 0));
	emit(ADDI(11, 0, 0x4000));
	l1 = n;
	emit(MTSPR(10, SPR_ICBIR));
	emit(SFNE(10, 11));
	i = l1 - n;
	emit(BF(i));
	emit(ADDI(10, 10, 16));			/* delay slot */
	emit(MFSPR(4, SPR_TTCR));
	emit(SW(W_TT1, 3, 4));
	emit(MFSPR(4, SPR_SR));
	emit(ORI(4, 4, 0x10));			/* SR.ICE */
	emit(MTSPR(4, SPR_SR));
	for (i = 0; i < 5; i++)
		emit(NOP);
	emit(MFSPR(4, SPR_SR));
	emit(SW(W_SR, 3, 4));
	emit(MOVHI(5, 0));
	/* loop until the host asks us to park (decode_ctrl bit 24) */
	l2 = n;
	emit(MFSPR(4, SPR_TTCR));
	emit(SW(W_LOOP_TT, 3, 4));
	emit(ADDI(5, 5, 1));
	emit(SW(W_LOOP_N, 3, 5));
	emit(LWZ(8, 0x120, 7));
	emit(SRLI(8, 8, 24));
	emit(ANDI(8, 8, 1));
	emit(SFEQI(8, 0));
	i = l2 - n;
	emit(BF(i));
	emit(NOP);
	/* park: INT |= RST_OK, spin in the I-cache */
	emit(LWZ(8, 0x118, 7));
	emit(ORI(8, 8, 0x20));
	emit(SW(0x118, 7, 8));
	emit(J(0));
	emit(NOP);
	pr_info("orprobe: %d instructions at 0x100..%#x\n", n, 0x100 + n * 4);
	wmb();

	writel(0xffffffff, reg + R_INT);
	writel(p | 1, reg + R_BASEADDR);
	msleep(20);
	for (i = 0; i < 8; i++)
		pc[i] = readl(reg + R_EXPC);
	pr_info("orprobe: EXPC samples %x %x %x %x %x %x %x %x\n",
		pc[0], pc[1], pc[2], pc[3], pc[4], pc[5], pc[6], pc[7]);

	for (i = 0; i < ARRAY_SIZE(sprs); i++)
		pr_info("orprobe: spr %#06x %-8s = %08x\n", sprs[i].spr, sprs[i].name,
			be32_to_cpu(res[i]));
	pr_info("orprobe: TTMR readback %08x, TTCR after write %u, after IC invalidate %u, SR %08x\n",
		be32_to_cpu(res[W_TTMR / 4]), be32_to_cpu(res[W_TT0 / 4]),
		be32_to_cpu(res[W_TT1 / 4]), be32_to_cpu(res[W_SR / 4]));

	t0 = ktime_get();
	c0 = be32_to_cpu(READ_ONCE(res[W_LOOP_TT / 4]));
	k0 = be32_to_cpu(READ_ONCE(res[W_LOOP_N / 4]));
	msleep(200);
	c1 = be32_to_cpu(READ_ONCE(res[W_LOOP_TT / 4]));
	k1 = be32_to_cpu(READ_ONCE(res[W_LOOP_N / 4]));
	t1 = ktime_get();
	us = ktime_us_delta(t1, t0);
	pr_info("orprobe: TTCR %u -> %u, loops %u -> %u in %lld us => %llu ticks/s, %llu loops/s\n",
		c0, c1, k0, k1, us, div64_u64((u64)(c1 - c0) * 1000000, us),
		div64_u64((u64)(k1 - k0) * 1000000, us));

	/* park handshake, then hold in reset */
	writel(BIT(24), reg + R_CTRL);
	for (i = 0; i < 1000 && !(readl(reg + R_INT) & BIT(5)); i++)
		udelay(100);
	pr_info("orprobe: park %s (INT %08x, EXPC %x)\n", (readl(reg + R_INT) & BIT(5)) ?
		"ok" : "TIMEOUT - MCU may be wedged", readl(reg + R_INT), readl(reg + R_EXPC));
	writel(readl(reg + R_BASEADDR) & ~1, reg + R_BASEADDR);
	writel(0, reg + R_CTRL);
	writel(0xffffffff, reg + R_INT);
out:
	if (mem)
		dma_free_coherent(dev, OR_SIZE, mem, p);
	if (reg)
		iounmap(reg);
	platform_device_unregister(pdev);
	return -EAGAIN;
}
module_init(or_probe_init);

MODULE_DESCRIPTION("GX6605S audio MCU (OpenRISC) SPR probe");
MODULE_LICENSE("GPL");
