// SPDX-License-Identifier: GPL-2.0-only
#include <linux/init.h>
#include <linux/percpu.h>
#include <linux/printk.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/sysctl.h>
#include <trace/events/preemptirq.h>

#define IRQSOFF_SENTINEL 0x0fffDEAD

static unsigned int preemptoff_thresh = 1000000;
static unsigned int irqsoff_thresh = 5000000;
static unsigned int dmesg_enabled;
static unsigned int crash_sentinel;
static unsigned int crash_thresh = 10000000;
static unsigned int irqsoff_count, preemptoff_count;
static unsigned int irqsoff_max, preemptoff_max;

static unsigned int half_million = 500000;
static unsigned int one_million = 1000000;
static unsigned int one_hundred_million = 100000000;

struct preempt_store {
	u64 ts;
	int pid;
	unsigned long ncsw;
};
static DEFINE_PER_CPU(u64, irq_disabled_ts);
static DEFINE_PER_CPU(struct preempt_store, the_ps);

static notrace void note_irq_disable(void *u, unsigned long ip,
				     unsigned long parent_ip)
{
	if (!is_idle_task(current))
		__this_cpu_write(irq_disabled_ts, sched_clock());
}

static notrace void test_irq_disable(void *u, unsigned long ip,
				     unsigned long parent_ip)
{
	u64 ts = __this_cpu_read(irq_disabled_ts);

	if (!ts)
		return;

	__this_cpu_write(irq_disabled_ts, 0);
	ts = sched_clock() - ts;

	if (ts > irqsoff_thresh) {
		irqsoff_count++;
		irqsoff_max = max_t(u64, irqsoff_max, ts);
		if (dmesg_enabled == IRQSOFF_SENTINEL)
			printk_deferred("irqs off delta=%llu C:(%ps<-%ps)\n",
					ts, (void *)ip, (void *)parent_ip);
	}

	if (crash_sentinel == IRQSOFF_SENTINEL && ts > crash_thresh) {
		printk_deferred("delta=%llu(ns) > crash_threshold=%u(ns) Task=%s\n",
				ts, crash_thresh, current->comm);
		BUG_ON(1);
	}
}

static notrace void __maybe_unused note_preempt_disable(void *u, unsigned long ip,
					 unsigned long parent_ip)
{
	struct preempt_store *ps = raw_cpu_ptr(&the_ps);

	ps->ts = sched_clock();
	ps->pid = current->pid;
	ps->ncsw = current->nvcsw + current->nivcsw;
}

static notrace void __maybe_unused test_preempt_disable(void *u, unsigned long ip,
					 unsigned long parent_ip)
{
	struct preempt_store *ps = raw_cpu_ptr(&the_ps);
	u64 delta = 0;

	if (!ps->ts)
		return;

	if (ps->pid == current->pid &&
	    ps->ncsw == current->nvcsw + current->nivcsw)
		delta = sched_clock() - ps->ts;

	ps->ts = 0;
	if (delta > preemptoff_thresh) {
		preemptoff_count++;
		preemptoff_max = max_t(u64, preemptoff_max, delta);
		if (dmesg_enabled == IRQSOFF_SENTINEL)
			printk_deferred("preempt off delta=%llu C:(%ps<-%ps)\n",
					delta, (void *)ip, (void *)parent_ip);
	}
}

#define U_ENTRY(n, v) \
	{ .procname = n, .data = &v, .maxlen = sizeof(unsigned int), \
	  .mode = 0644, .proc_handler = proc_douintvec }
#define R_ENTRY(n, v, lo, hi) \
	{ .procname = n, .data = &v, .maxlen = sizeof(unsigned int), \
	  .mode = 0644, .proc_handler = proc_douintvec_minmax, \
	  .extra1 = &lo, .extra2 = &hi }

static struct ctl_table preemptirq_table[] = {
	U_ENTRY("preemptoff_tracing_threshold_ns", preemptoff_thresh),
	R_ENTRY("irqsoff_tracing_threshold_ns", irqsoff_thresh,
		half_million, one_hundred_million),
	U_ENTRY("irqsoff_dmesg_output_enabled", dmesg_enabled),
	U_ENTRY("irqsoff_crash_sentinel_value", crash_sentinel),
	R_ENTRY("irqsoff_crash_threshold_ns", crash_thresh,
		one_million, one_hundred_million),
	U_ENTRY("irqsoff_count", irqsoff_count),
	U_ENTRY("irqsoff_max_ns", irqsoff_max),
	U_ENTRY("preemptoff_count", preemptoff_count),
	U_ENTRY("preemptoff_max_ns", preemptoff_max),
	{ }
};

static struct ctl_table preemptirq_root[] = {
	{ .procname = "preemptirq", .mode = 0555, .child = preemptirq_table },
	{ }
};

static int __init preemptirq_long_init(void)
{
	if (!register_sysctl_table(preemptirq_root))
		return -ENOMEM;

	register_trace_irq_disable(note_irq_disable, NULL);
	register_trace_irq_enable(test_irq_disable, NULL);
#ifdef CONFIG_DEBUG_PREEMPT
	register_trace_preempt_disable(note_preempt_disable, NULL);
	register_trace_preempt_enable(test_preempt_disable, NULL);
#endif
	return 0;
}
late_initcall(preemptirq_long_init);
