// SPDX-License-Identifier: GPL-2.0
/*
 * pcprof: a poor man's profiler for a kernel without perf (CK610 has no
 * PMU). An hrtimer samples the interrupted context at a fixed rate (PC,
 * task, user/kernel/softirq, how late the sample was = time with interrupts
 * off), and the hard handlers of the given IRQs are timed, since a timer
 * cannot sample inside them (no nested interrupts here). Results in
 * /proc/pcprof once the run is over; resolve PCs with /proc/kallsyms.
 *
 *   insmod pcprof.ko secs=20 hz=1000 irqs=37,38,46,54,59,61 \
 *          irq_to_desc_addr=0x$(grep ' irq_to_desc$' /proc/kallsyms | cut -d' ' -f1)
 *   sleep 21; cat /proc/pcprof > prof.txt; rmmod pcprof
 */
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/module.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/timekeeping.h>
#include <linux/vmalloc.h>
#include <asm/irq_regs.h>

static unsigned int hz = 1000, secs = 20;
static unsigned long irq_to_desc_addr;
static int irqs[16];
static int nirqs;
module_param(hz, uint, 0444);
module_param(secs, uint, 0444);
module_param(irq_to_desc_addr, ulong, 0444);
module_param_array(irqs, int, &nirqs, 0444);

#define M_USER		1
#define M_SOFTIRQ	2
#define M_NOREGS	4

struct sample {
	u32 pc;
	u32 pid;
	u16 lat_us;		/* sample taken this late (interrupts were off) */
	u8 mode;
	u8 pad;
};

static struct sample *buf;
static unsigned int n, max_n;
static bool done;
static struct hrtimer timer;
static ktime_t period;
static u64 t_start, t_end;

static struct irqaction *wact[16];
static irq_handler_t orig[16];
static u64 irq_ns[16];
static u32 irq_cnt[16];

static irqreturn_t wrap(int irq, void *dev)
{
	irqreturn_t r;
	u64 t0;
	int i;

	for (i = 0; i < nirqs && irqs[i] != irq; i++)
		;
	if (i == nirqs)
		return IRQ_NONE;	/* cannot happen */
	t0 = ktime_get_ns();
	r = orig[i](irq, dev);
	if (!READ_ONCE(done)) {
		irq_ns[i] += ktime_get_ns() - t0;
		irq_cnt[i]++;
	}
	return r;
}

static enum hrtimer_restart tick(struct hrtimer *h)
{
	struct pt_regs *regs = get_irq_regs();
	s64 late = ktime_to_us(ktime_sub(ktime_get(), hrtimer_get_expires(h)));
	struct sample *s;

	if (n >= max_n)
		return HRTIMER_NORESTART;
	s = &buf[n++];
	s->pid = current->pid;
	s->lat_us = clamp_t(s64, late, 0, 65535);
	s->mode = in_serving_softirq() ? M_SOFTIRQ : 0;
	if (regs) {
		s->pc = instruction_pointer(regs);
		if (user_mode(regs))
			s->mode |= M_USER;
	} else {
		s->pc = 0;
		s->mode |= M_NOREGS;
	}
	if (n >= max_n) {
		t_end = ktime_get_ns();
		WRITE_ONCE(done, true);
		return HRTIMER_NORESTART;
	}
	hrtimer_forward_now(h, period);
	return HRTIMER_RESTART;
}

static int show(struct seq_file *m, void *v)
{
	unsigned int i;

	if (!READ_ONCE(done)) {
		seq_printf(m, "running: %u/%u samples\n", n, max_n);
		return 0;
	}
	seq_printf(m, "hz %u samples %u window_ns %llu\n", hz, n, t_end - t_start);
	for (i = 0; i < nirqs; i++)
		if (wact[i])
			seq_printf(m, "irq %d %s count %u ns %llu\n", irqs[i], wact[i]->name,
				   irq_cnt[i], irq_ns[i]);
	for (i = 0; i < n; i++)
		seq_printf(m, "s %08x %u %u %u\n", buf[i].pc, buf[i].pid, buf[i].mode,
			   buf[i].lat_us);
	return 0;
}

static void unwrap(void)
{
	int i;

	for (i = 0; i < nirqs; i++) {
		if (!wact[i])
			continue;
		disable_irq(irqs[i]);
		wact[i]->handler = orig[i];
		enable_irq(irqs[i]);
		wact[i] = NULL;
	}
}

static int __init pcprof_init(void)
{
	struct irq_desc *(*to_desc)(unsigned int) = (void *)irq_to_desc_addr;
	int i;

	max_n = hz * secs;
	buf = vzalloc(array_size(max_n, sizeof(*buf)));
	if (!buf)
		return -ENOMEM;
	for (i = 0; i < nirqs && to_desc; i++) {
		struct irq_desc *desc = to_desc(irqs[i]);

		if (!desc || !desc->action || desc->action->next || !desc->action->handler) {
			pr_warn("pcprof: irq %d: not wrapped\n", irqs[i]);
			continue;
		}
		disable_irq(irqs[i]);
		wact[i] = desc->action;
		orig[i] = wact[i]->handler;
		wact[i]->handler = wrap;
		enable_irq(irqs[i]);
	}
	if (!proc_create_single("pcprof", 0444, NULL, show)) {
		unwrap();
		vfree(buf);
		return -ENOMEM;
	}
	period = ns_to_ktime(NSEC_PER_SEC / hz);
	hrtimer_init(&timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL_HARD);
	timer.function = tick;
	t_start = ktime_get_ns();
	hrtimer_start(&timer, period, HRTIMER_MODE_REL_HARD);
	return 0;
}

static void __exit pcprof_exit(void)
{
	hrtimer_cancel(&timer);
	WRITE_ONCE(done, true);
	unwrap();
	remove_proc_entry("pcprof", NULL);
	vfree(buf);
}

module_init(pcprof_init);
module_exit(pcprof_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("hrtimer PC sampler + IRQ handler timing");
