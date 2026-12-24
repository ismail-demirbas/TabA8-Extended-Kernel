/*
 * Copyright (c) 2016, The Linux Foundation. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 *
 * Window Assisted Load Tracking (WALT) implementation credits:
 * Srivatsa Vaddagiri, Steve Muckle, Syed Rameez Mustafa, Joonwoo Park,
 * Pavan Kumar Kondeti, Olav Haugan
 *
 * 2016-03-06: Integration with EAS/refactoring by Vikram Mulukutla
 *             and Todd Kjos
 */

#include <linux/moduleparam.h>
#include <linux/cpufreq.h>
#include <linux/sched/core_ctl_notif.h>
#include "walt_stats.h"
#include <linux/acpi.h>
#include <linux/syscore_ops.h>
#include <trace/events/sched.h>
#include "../sched.h"
#include "walt.h"
#include "walt_smart.h"
#include "../tune.h"

#define WINDOW_STATS_RECENT		0
#define WINDOW_STATS_MAX		1
#define WINDOW_STATS_MAX_RECENT_AVG	2
#define WINDOW_STATS_AVG		3
#define WINDOW_STATS_INVALID_POLICY	4

#define EXITING_TASK_MARKER	0xdeaddead

static __read_mostly unsigned int walt_ravg_hist_size = 5;
__read_mostly unsigned int walt_window_stats_policy =
	WINDOW_STATS_MAX_RECENT_AVG;
unsigned int sysctl_sched_task_unfilter_ms = 100;
unsigned int sysctl_sched_min_task_util_for_colocation = 35;
static __read_mostly unsigned int walt_account_wait_time;
static __read_mostly unsigned int walt_freq_account_wait_time = 0;
__read_mostly unsigned int walt_io_is_busy = 1;

unsigned int sysctl_sched_walt_init_task_load_pct = 100;

/* true -> use PELT based load stats, false -> use window-based load stats */
bool __read_mostly walt_disabled = false;
unsigned int __read_mostly walt_quiet_state;

/*
 * Window size (in ns). Adjust for the tick size so that the window
 * rollover occurs just before the tick boundary.
 */
__read_mostly unsigned int walt_ravg_window =
					    (20000000 / TICK_NSEC) * TICK_NSEC;
#define MIN_SCHED_RAVG_WINDOW ((10000000 / TICK_NSEC) * TICK_NSEC)
#define MAX_SCHED_RAVG_WINDOW ((1000000000 / TICK_NSEC) * TICK_NSEC)

unsigned int walt_busy_threshold = 50;
unsigned int sysctl_sched_walt_cross_window_util = 0;

static unsigned int sync_cpu;
static ktime_t ktime_last;
static __read_mostly bool walt_ktime_suspended;

static unsigned int task_load(struct task_struct *p)
{
	return p->ravg.demand;
}

static inline void fixup_cum_window_demand(struct rq *rq, s64 delta)
{
	rq->cum_window_demand += delta;
	if (unlikely((s64)rq->cum_window_demand < 0))
		rq->cum_window_demand = 0;
}

#define WALT_GIANT_UTIL_PCT	700

static bool walt_is_giant(u32 demand)
{
	unsigned long cap = capacity_orig_of(cpumask_first(&min_cap_cpu_mask));

	return demand / (walt_ravg_window >> SCHED_CAPACITY_SHIFT) >
	       (WALT_GIANT_UTIL_PCT * cap) >> SCHED_CAPACITY_SHIFT;
}

void
walt_inc_cumulative_runnable_avg(struct rq *rq,
				 struct task_struct *p)
{
	rq->cumulative_runnable_avg += p->ravg.demand;
	rq->pred_runnable_sum += p->wpred.demand;
	p->wpred.grp_contrib = walt_task_in_grp(p) ? p->ravg.demand : 0;
	rq->grp_demand += p->wpred.grp_contrib;
	p->wpred.enq_ts = rq->clock;
	p->wpred.giant = walt_is_giant(p->ravg.demand);
	rq->nr_giant += p->wpred.giant;

	/*
	 * Add a task's contribution to the cumulative window demand when
	 *
	 * (1) task is enqueued with on_rq = 1 i.e migration,
	 *     prio/cgroup/class change.
	 * (2) task is waking for the first time in this window.
	 */
	if (p->on_rq || (p->last_sleep_ts < rq->window_start))
		fixup_cum_window_demand(rq, p->ravg.demand);
}

void
walt_dec_cumulative_runnable_avg(struct rq *rq,
				 struct task_struct *p)
{
	rq->cumulative_runnable_avg -= p->ravg.demand;
	rq->pred_runnable_sum -= min_t(u64, rq->pred_runnable_sum, p->wpred.demand);
	rq->grp_demand -= min_t(u64, rq->grp_demand, p->wpred.grp_contrib);
	p->wpred.grp_contrib = 0;
	if (p->wpred.giant && rq->nr_giant)
		rq->nr_giant--;
	p->wpred.giant = false;
	BUG_ON((s64)rq->cumulative_runnable_avg < 0);
	if (!rq->cumulative_runnable_avg)
		rq->pred_runnable_sum = 0;
	if (!rq->cumulative_runnable_avg)
		rq->grp_demand = 0;

	/*
	 * on_rq will be 1 for sleeping tasks. So check if the task
	 * is migrating or dequeuing in RUNNING state to change the
	 * prio/cgroup/class.
	 */
	if (task_on_rq_migrating(p) || p->state == TASK_RUNNING)
		fixup_cum_window_demand(rq, -(s64)p->ravg.demand);
}

void
walt_fixup_cumulative_runnable_avg(struct rq *rq,
				   struct task_struct *p, u64 new_task_load)
{
	s64 task_load_delta = (s64)new_task_load - task_load(p);

	rq->cumulative_runnable_avg += task_load_delta;
	if ((s64)rq->cumulative_runnable_avg < 0)
		panic("cra less than zero: tld: %lld, task_load(p) = %u\n",
			task_load_delta, task_load(p));

	fixup_cum_window_demand(rq, task_load_delta);
}

u64 walt_ktime_clock(void)
{
	if (unlikely(walt_ktime_suspended))
		return ktime_to_ns(ktime_last);
	return ktime_get_ns();
}

static void walt_resume(void)
{
	walt_ktime_suspended = false;
}

static int walt_suspend(void)
{
	ktime_last = ktime_get();
	walt_ktime_suspended = true;
	return 0;
}

static struct syscore_ops walt_syscore_ops = {
	.resume	= walt_resume,
	.suspend = walt_suspend
};

static int __init walt_init_ops(void)
{
	register_syscore_ops(&walt_syscore_ops);
	return 0;
}
late_initcall(walt_init_ops);

#ifdef CONFIG_CFS_BANDWIDTH
void walt_inc_cfs_cumulative_runnable_avg(struct cfs_rq *cfs_rq,
		struct task_struct *p)
{
	cfs_rq->cumulative_runnable_avg += p->ravg.demand;
}

void walt_dec_cfs_cumulative_runnable_avg(struct cfs_rq *cfs_rq,
		struct task_struct *p)
{
	cfs_rq->cumulative_runnable_avg -= p->ravg.demand;
}
#endif

static int exiting_task(struct task_struct *p)
{
	if (p->flags & PF_EXITING) {
		if (p->ravg.sum_history[0] != EXITING_TASK_MARKER) {
			p->ravg.sum_history[0] = EXITING_TASK_MARKER;
		}
		return 1;
	}
	return 0;
}

static int __init set_walt_ravg_window(char *str)
{
	unsigned int adj_window;
	bool no_walt = walt_disabled;

	get_option(&str, &walt_ravg_window);

	/* Adjust for CONFIG_HZ */
	adj_window = (walt_ravg_window / TICK_NSEC) * TICK_NSEC;

	/* Warn if we're a bit too far away from the expected window size */
	WARN(adj_window < walt_ravg_window - NSEC_PER_MSEC,
	     "tick-adjusted window size %u, original was %u\n", adj_window,
	     walt_ravg_window);

	walt_ravg_window = adj_window;

	walt_disabled = walt_disabled ||
			(walt_ravg_window < MIN_SCHED_RAVG_WINDOW ||
			 walt_ravg_window > MAX_SCHED_RAVG_WINDOW);

	WARN(!no_walt && walt_disabled,
	     "invalid window size, disabling WALT\n");

	return 0;
}

early_param("walt_ravg_window", set_walt_ravg_window);

#define WALT_LOAD_INDICES	1000

struct walt_top {
	u8 table[2][WALT_LOAD_INDICES];
	DECLARE_BITMAP(map[2], WALT_LOAD_INDICES);
	u8 curr;
};

static DEFINE_PER_CPU(struct walt_top, walt_top);

static u32 walt_load_granule(void)
{
	return max_t(u32, walt_ravg_window / WALT_LOAD_INDICES, 1);
}

static void walt_top_add(struct walt_top *t, int tbl, u32 load)
{
	u32 idx;

	if (!load)
		return;

	idx = min_t(u32, load / walt_load_granule(), WALT_LOAD_INDICES - 1);
	if (t->table[tbl][idx] < U8_MAX)
		t->table[tbl][idx]++;
	__set_bit(WALT_LOAD_INDICES - 1 - idx, t->map[tbl]);
}

static void walt_top_del(struct walt_top *t, int tbl, u32 load)
{
	u32 idx;

	if (!load)
		return;

	idx = min_t(u32, load / walt_load_granule(), WALT_LOAD_INDICES - 1);
	if (t->table[tbl][idx] && !--t->table[tbl][idx])
		__clear_bit(WALT_LOAD_INDICES - 1 - idx, t->map[tbl]);
}

static void walt_top_clear(struct walt_top *t, int tbl)
{
	memset(t->table[tbl], 0, sizeof(t->table[tbl]));
	bitmap_zero(t->map[tbl], WALT_LOAD_INDICES);
}

static void walt_top_rollover(int cpu, bool full_window)
{
	struct walt_top *t = &per_cpu(walt_top, cpu);
	int next = !t->curr;

	walt_top_clear(t, next);
	if (full_window)
		walt_top_clear(t, t->curr);
	t->curr = next;
}

static void walt_top_update(struct task_struct *p, struct rq *rq,
			    u32 old_window, u64 mark_start)
{
	struct walt_top *t = &per_cpu(walt_top, cpu_of(rq));
	int curr = t->curr;

	if (mark_start >= rq->window_start) {
		if (old_window != p->ravg.curr_window) {
			walt_top_del(t, curr, old_window);
			walt_top_add(t, curr, p->ravg.curr_window);
		}
		return;
	}

	if (rq->window_start - mark_start < walt_ravg_window)
		walt_top_del(t, !curr, old_window);
	walt_top_add(t, !curr, p->ravg.prev_window);
	walt_top_add(t, curr, p->ravg.curr_window);
}

unsigned long walt_top_task_util(int cpu)
{
	struct walt_top *t = &per_cpu(walt_top, cpu);
	u64 load;
	u32 bit;

	if (walt_disabled || walt_ktime_clock() -
	    READ_ONCE(cpu_rq(cpu)->window_start) >= 2ULL * walt_ravg_window)
		return 0;

	bit = find_first_bit(t->map[!READ_ONCE(t->curr)], WALT_LOAD_INDICES);
	if (bit >= WALT_LOAD_INDICES)
		return 0;

	load = (u64)(WALT_LOAD_INDICES - bit) * walt_load_granule();
	do_div(load, walt_ravg_window >> SCHED_CAPACITY_SHIFT);

	return min_t(u64, load, SCHED_CAPACITY_SCALE);
}

#define WALT_YIELD_CNT_MASK		0x7f
#define WALT_YIELD_INDUCED		0x80
#define WALT_YIELD_TASK_THR		25
#define WALT_YIELD_GLOBAL_THR		500
#define WALT_YIELD_SLEEP_THR		4
#define WALT_YIELD_MIN_WINDOWS		2
#define WALT_YIELD_WINDOW_NS		14000000ULL
#define WALT_YIELD_GRACE_NS		4000000ULL
#define WALT_YIELD_SLEEP_US		250
#define WALT_YIELD_INTERVAL_US		1000
#define WALT_YIELD_HEADROOM_US		300

unsigned int sysctl_sched_force_frequent_yielder;
unsigned int sysctl_sched_frame_rate;

static u8 walt_yield_windows;
static unsigned int walt_total_yield;
static unsigned int walt_total_sleep;

static bool walt_large_cpu_busy(unsigned long util)
{
	int cpu;

	for_each_online_cpu(cpu) {
		if (capacity_orig_of(cpu) == cpu_rq(cpu)->rd->max_cpu_capacity.val &&
		    div_u64(cpu_rq(cpu)->prev_runnable_sum,
			    walt_ravg_window >> SCHED_CAPACITY_SHIFT) > util)
			return true;
	}

	return false;
}

static void walt_account_yields(u64 wallclock)
{
	static u64 window_ts;
	u64 delta = wallclock - window_ts;
	u64 wake_thr = WALT_YIELD_GLOBAL_THR;
	u64 sleep_thr = WALT_YIELD_SLEEP_THR;
	bool busy = false;

	if (delta <= WALT_YIELD_WINDOW_NS)
		return;

	if (delta > WALT_YIELD_WINDOW_NS + WALT_YIELD_GRACE_NS) {
		wake_thr = div64_u64(delta * wake_thr, WALT_YIELD_WINDOW_NS);
		sleep_thr = div64_u64(delta * sleep_thr, WALT_YIELD_WINDOW_NS);
	}

	if (!sysctl_sched_force_frequent_yielder)
		busy = walt_large_cpu_busy(200);

	if (!busy && (walt_total_yield >= wake_thr ||
		      walt_total_sleep >= sleep_thr / 2)) {
		if (walt_yield_windows < WALT_YIELD_MIN_WINDOWS)
			walt_yield_windows++;
	} else {
		walt_yield_windows = 0;
	}

	window_ts = wallclock;
	walt_total_yield = 0;
	walt_total_sleep = 0;
}

static void walt_yield_sleep(struct walt_pred *w)
{
	ktime_t kt = ns_to_ktime(WALT_YIELD_SLEEP_US * NSEC_PER_USEC);

	w->yield_state |= WALT_YIELD_INDUCED;
	walt_total_sleep++;
	set_current_state(TASK_INTERRUPTIBLE);
	schedule_hrtimeout_range(&kt, 0, HRTIMER_MODE_REL);
}

static u32 walt_frame_us(void)
{
	if (sysctl_sched_frame_rate)
		return USEC_PER_SEC / sysctl_sched_frame_rate;
	if (walt_ravg_window <= 8 * NSEC_PER_MSEC)
		return 8333;
	if (walt_ravg_window <= 12 * NSEC_PER_MSEC)
		return 11111;

	return 16667;
}

static void walt_inject_sleep(struct walt_pred *w)
{
	u32 now, delta, frame;

	if (!sysctl_sched_force_frequent_yielder) {
		walt_yield_sleep(w);
		return;
	}

	now = div_u64(walt_ktime_clock(), NSEC_PER_USEC);
	delta = now - w->yield_ts;
	if (delta > WALT_YIELD_INTERVAL_US) {
		frame = walt_frame_us();
		w->yield_slices = 0;
		if (frame > (u64)delta + WALT_YIELD_HEADROOM_US)
			w->yield_slices = min_t(u32, U8_MAX,
				(frame - delta - WALT_YIELD_HEADROOM_US) /
				WALT_YIELD_SLEEP_US);
	}
	w->yield_ts = now;

	if (w->yield_slices) {
		w->yield_slices--;
		walt_yield_sleep(w);
	}
}

bool walt_try_yield(void)
{
	WALT_INSTR(try_yield);
	struct walt_pred *w = &current->wpred;

	if (walt_disabled || current->sched_class != &fair_sched_class)
		return false;

	if (sysctl_sched_force_frequent_yielder &&
	    walt_pipeline_cpu(current) >= 0) {
		walt_inject_sleep(w);
		return true;
	}

	if ((w->yield_state & WALT_YIELD_CNT_MASK) < WALT_YIELD_TASK_THR) {
		w->yield_state++;
		return false;
	}

	walt_total_yield++;
	if (READ_ONCE(walt_yield_windows) < WALT_YIELD_MIN_WINDOWS)
		return false;

	walt_inject_sleep(w);
	return true;
}

bool walt_yield_prev_cpu(struct task_struct *p, int prev_cpu)
{
	return (p->wpred.yield_state & WALT_YIELD_CNT_MASK) >= WALT_YIELD_TASK_THR &&
	       READ_ONCE(walt_yield_windows) >= WALT_YIELD_MIN_WINDOWS &&
	       cpumask_test_cpu(prev_cpu, &p->cpus_allowed) &&
	       cpu_active(prev_cpu) && !cpu_isolated(prev_cpu);
}

static u64
update_window_start(struct rq *rq, u64 wallclock)
{
	s64 delta;
	int nr_windows;
	u64 old_window_start = rq->window_start;

	delta = wallclock - rq->window_start;
	/* If the MPM global timer is cleared, set delta as 0 to avoid kernel BUG happening */
	if (delta < 0) {
		delta = 0;
		WARN_ONCE(1, "WALT wallclock appears to have gone backwards or reset\n");
	}

	if (delta < walt_ravg_window)
		return old_window_start;

	nr_windows = div64_u64(delta, walt_ravg_window);
	rq->window_start += (u64)nr_windows * (u64)walt_ravg_window;
	walt_top_rollover(cpu_of(rq), nr_windows > 1);
	if (!cpu_of(rq))
		walt_account_yields(wallclock);

	rq->cum_window_demand = rq->cumulative_runnable_avg;

	return old_window_start;
}

extern unsigned long capacity_curr_of(int cpu);
/*
 * Translate absolute delta time accounted on a CPU
 * to a scale where 1024 is the capacity of the most
 * capable CPU running at FMAX
 */
unsigned int walt_cc_scale(int cpu);

static u64 scale_exec_time(u64 delta, struct rq *rq)
{
	u64 capcurr = walt_cc_scale(cpu_of(rq));

	if (!capcurr)
		capcurr = capacity_curr_of(cpu_of(rq));

	return (delta * capcurr) >> SCHED_CAPACITY_SHIFT;
}

static int cpu_is_waiting_on_io(struct rq *rq)
{
	if (!walt_io_is_busy)
		return 0;

	return atomic_read(&rq->nr_iowait);
}

void walt_account_irqtime(int cpu, struct task_struct *curr,
				 u64 delta, u64 wallclock)
{
	struct rq *rq = cpu_rq(cpu);
	unsigned long flags;
	u64 cur_jiffies_ts, nr_windows;

	raw_spin_lock_irqsave(&rq->lock, flags);

	/*
	 * cputime (wallclock) uses sched_clock so use the same here for
	 * consistency.
	 */
	delta += sched_clock() - wallclock;
	cur_jiffies_ts = get_jiffies_64();

	if (is_idle_task(curr))
		walt_update_task_ravg(curr, rq, IRQ_UPDATE, walt_ktime_clock(),
				 delta);

	nr_windows = cur_jiffies_ts - rq->irqload_ts;

	if (nr_windows) {
		if (nr_windows < 10) {
			/* Decay CPU's irqload by 3/4 for each window. */
			rq->avg_irqload *= (3 * nr_windows);
			rq->avg_irqload = div64_u64(rq->avg_irqload,
						    4 * nr_windows);
		} else {
			rq->avg_irqload = 0;
		}
		rq->avg_irqload += rq->cur_irqload;
		rq->cur_irqload = 0;
	}

	rq->cur_irqload += delta;
	rq->irqload_ts = cur_jiffies_ts;
	raw_spin_unlock_irqrestore(&rq->lock, flags);
}


#define WALT_HIGH_IRQ_TIMEOUT 3

u64 walt_irqload(int cpu) {
	struct rq *rq = cpu_rq(cpu);
	s64 delta;
	delta = get_jiffies_64() - rq->irqload_ts;

        /*
	 * Current context can be preempted by irq and rq->irqload_ts can be
	 * updated by irq context so that delta can be negative.
	 * But this is okay and we can safely return as this means there
	 * was recent irq occurrence.
	 */

        if (delta < WALT_HIGH_IRQ_TIMEOUT)
		return rq->avg_irqload;
        else
		return 0;
}

int walt_cpu_high_irqload(int cpu) {
	if (READ_ONCE(sysctl_sched_enforce_high_irq_cpus) & BIT(cpu))
		return 1;

	return walt_irqload(cpu) >= sysctl_sched_walt_cpu_high_irqload;
}

static int account_busy_for_cpu_time(struct rq *rq, struct task_struct *p,
				     u64 irqtime, int event)
{
	if (is_idle_task(p)) {
		/* TASK_WAKE && TASK_MIGRATE is not possible on idle task! */
		if (event == PICK_NEXT_TASK)
			return 0;

		/* PUT_PREV_TASK, TASK_UPDATE && IRQ_UPDATE are left */
		return irqtime || cpu_is_waiting_on_io(rq);
	}

	if (event == TASK_WAKE)
		return 0;

	if (event == PUT_PREV_TASK || event == IRQ_UPDATE)
		return 1;

	if (event == TASK_UPDATE) {
		if (rq->curr == p)
			return 1;

		return task_on_rq_queued(p) ? walt_freq_account_wait_time : 0;
	}

	/* Only TASK_MIGRATE && PICK_NEXT_TASK left */
	return walt_freq_account_wait_time;
}

/*
 * Account cpu activity in its busy time counters (rq->curr/prev_runnable_sum)
 */
static inline bool walt_is_new_task(struct task_struct *p)
{
	return !is_idle_task(p) && !exiting_task(p) &&
	       p->ravg.active_windows < 5;
}

struct walt_subs {
	u64 ws;
	u64 subs;
	u64 nt_subs;
};

static DEFINE_PER_CPU(struct walt_subs [2], walt_load_subs);
static DEFINE_RAW_SPINLOCK(walt_subs_lock);

static inline void walt_sub_clamp(u64 *sum, u64 val)
{
	*sum -= min_t(u64, *sum, val);
}

static void walt_queue_sub(int cpu, u64 ws, u32 load, bool new_task)
{
	struct walt_subs *ls;
	unsigned long flags;
	int i;

	if (!load)
		return;

	raw_spin_lock_irqsave(&walt_subs_lock, flags);
	ls = per_cpu(walt_load_subs, cpu);
	if (ls[0].ws == ws)
		i = 0;
	else if (ls[1].ws == ws)
		i = 1;
	else {
		i = ls[0].ws < ls[1].ws ? 0 : 1;
		ls[i].ws = ws;
		ls[i].subs = 0;
		ls[i].nt_subs = 0;
	}
	ls[i].subs += load;
	if (new_task)
		ls[i].nt_subs += load;
	raw_spin_unlock_irqrestore(&walt_subs_lock, flags);
}

static void walt_account_subs(struct rq *rq)
{
	struct walt_subs *ls = per_cpu(walt_load_subs, cpu_of(rq));
	unsigned long flags;
	int i;

	if (!READ_ONCE(ls[0].subs) && !READ_ONCE(ls[1].subs))
		return;

	raw_spin_lock_irqsave(&walt_subs_lock, flags);
	for (i = 0; i < 2; i++) {
		if (ls[i].ws > rq->window_start)
			continue;
		if (ls[i].ws == rq->window_start) {
			walt_sub_clamp(&rq->curr_runnable_sum, ls[i].subs);
			walt_sub_clamp(&rq->nt_curr_runnable_sum, ls[i].nt_subs);
		} else if (ls[i].ws + walt_ravg_window == rq->window_start) {
			walt_sub_clamp(&rq->prev_runnable_sum, ls[i].subs);
			walt_sub_clamp(&rq->nt_prev_runnable_sum, ls[i].nt_subs);
		}
		ls[i].subs = 0;
		ls[i].nt_subs = 0;
	}
	raw_spin_unlock_irqrestore(&walt_subs_lock, flags);
}

static void update_cpu_busy_time(struct task_struct *p, struct rq *rq,
	     int event, u64 wallclock, u64 irqtime)
{
	int new_window, nr_full_windows = 0;
	int p_is_curr_task = (p == rq->curr);
	u64 mark_start = p->ravg.mark_start;
	u64 window_start = rq->window_start;
	u32 window_size = walt_ravg_window;
	u64 delta;

	new_window = mark_start < window_start;
	if (new_window) {
		nr_full_windows = div64_u64((window_start - mark_start),
						window_size);
		if (p->ravg.active_windows < USHRT_MAX)
			p->ravg.active_windows++;
		p->wpred.in_grp = !is_idle_task(p) && walt_task_in_grp(p);
	}

	/* Handle per-task window rollover. We don't care about the idle
	 * task or exiting tasks. */
	if (new_window && !is_idle_task(p) && !exiting_task(p)) {
		u32 curr_window = 0;

		if (!nr_full_windows)
			curr_window = p->ravg.curr_window;

		{
			int i;

			for (i = 0; i < 8; i++) {
				p->walt_prev_window_cpu[i] = nr_full_windows ?
						0 : p->walt_curr_window_cpu[i];
				p->walt_curr_window_cpu[i] = 0;
			}
		}
		p->ravg.prev_window = curr_window;
		p->ravg.curr_window = 0;
	}

	if (!account_busy_for_cpu_time(rq, p, irqtime, event)) {
		/* account_busy_for_cpu_time() = 0, so no update to the
		 * task's current window needs to be made. This could be
		 * for example
		 *
		 *   - a wakeup event on a task within the current
		 *     window (!new_window below, no action required),
		 *   - switching to a new task from idle (PICK_NEXT_TASK)
		 *     in a new window where irqtime is 0 and we aren't
		 *     waiting on IO */

		if (!new_window)
			return;

		/* A new window has started. The RQ demand must be rolled
		 * over if p is the current task. */
		if (p_is_curr_task) {
			u64 prev_sum = 0;

			/* p is either idle task or an exiting task */
			if (!nr_full_windows) {
				prev_sum = rq->curr_runnable_sum;
			}

			rq->prev_runnable_sum = prev_sum;
			rq->curr_runnable_sum = 0;
			rq->nt_prev_runnable_sum = nr_full_windows ? 0 :
						   rq->nt_curr_runnable_sum;
			rq->grp_prev_runnable_sum = nr_full_windows ? 0 :
						   rq->grp_curr_runnable_sum;
			rq->nt_curr_runnable_sum = 0;
			rq->grp_curr_runnable_sum = 0;
		}

		return;
	}

	if (!new_window) {
		/* account_busy_for_cpu_time() = 1 so busy time needs
		 * to be accounted to the current window. No rollover
		 * since we didn't start a new window. An example of this is
		 * when a task starts execution and then sleeps within the
		 * same window. */

		if (!irqtime || !is_idle_task(p) || cpu_is_waiting_on_io(rq))
			delta = wallclock - mark_start;
		else
			delta = irqtime;
		delta = scale_exec_time(delta, rq);
		rq->curr_runnable_sum += delta;
		if (walt_is_new_task(p))
			rq->nt_curr_runnable_sum += delta;
		if (p->wpred.in_grp)
			rq->grp_curr_runnable_sum += delta;
		if (!is_idle_task(p) && !exiting_task(p))
			{
				p->ravg.curr_window += delta;
				p->walt_curr_window_cpu[cpu_of(rq)] += delta;
			}

		return;
	}

	if (!p_is_curr_task) {
		/* account_busy_for_cpu_time() = 1 so busy time needs
		 * to be accounted to the current window. A new window
		 * has also started, but p is not the current task, so the
		 * window is not rolled over - just split up and account
		 * as necessary into curr and prev. The window is only
		 * rolled over when a new window is processed for the current
		 * task.
		 *
		 * Irqtime can't be accounted by a task that isn't the
		 * currently running task. */

		if (!nr_full_windows) {
			/* A full window hasn't elapsed, account partial
			 * contribution to previous completed window. */
			delta = scale_exec_time(window_start - mark_start, rq);
			if (!exiting_task(p))
				{
				p->ravg.prev_window += delta;
				p->walt_prev_window_cpu[cpu_of(rq)] += delta;
			}
		} else {
			/* Since at least one full window has elapsed,
			 * the contribution to the previous window is the
			 * full window (window_size). */
			delta = scale_exec_time(window_size, rq);
			if (!exiting_task(p))
				{
				p->ravg.prev_window = delta;
				p->walt_prev_window_cpu[cpu_of(rq)] = delta;
			}
		}
		rq->prev_runnable_sum += delta;
		if (walt_is_new_task(p))
			rq->nt_prev_runnable_sum += delta;
		if (p->wpred.in_grp)
			rq->grp_prev_runnable_sum += delta;

		/* Account piece of busy time in the current window. */
		delta = scale_exec_time(wallclock - window_start, rq);
		rq->curr_runnable_sum += delta;
		if (walt_is_new_task(p))
			rq->nt_curr_runnable_sum += delta;
		if (p->wpred.in_grp)
			rq->grp_curr_runnable_sum += delta;
		if (!exiting_task(p))
			{
				p->ravg.curr_window = delta;
				p->walt_curr_window_cpu[cpu_of(rq)] = delta;
			}

		return;
	}

	if (!irqtime || !is_idle_task(p) || cpu_is_waiting_on_io(rq)) {
		/* account_busy_for_cpu_time() = 1 so busy time needs
		 * to be accounted to the current window. A new window
		 * has started and p is the current task so rollover is
		 * needed. If any of these three above conditions are true
		 * then this busy time can't be accounted as irqtime.
		 *
		 * Busy time for the idle task or exiting tasks need not
		 * be accounted.
		 *
		 * An example of this would be a task that starts execution
		 * and then sleeps once a new window has begun. */

		if (!nr_full_windows) {
			/* A full window hasn't elapsed, account partial
			 * contribution to previous completed window. */
			delta = scale_exec_time(window_start - mark_start, rq);
			if (!is_idle_task(p) && !exiting_task(p))
				{
				p->ravg.prev_window += delta;
				p->walt_prev_window_cpu[cpu_of(rq)] += delta;
			}

			rq->nt_prev_runnable_sum = rq->nt_curr_runnable_sum +
				(walt_is_new_task(p) ? delta : 0);
			rq->grp_prev_runnable_sum = rq->grp_curr_runnable_sum +
				(p->wpred.in_grp ? delta : 0);
			delta += rq->curr_runnable_sum;
		} else {
			/* Since at least one full window has elapsed,
			 * the contribution to the previous window is the
			 * full window (window_size). */
			delta = scale_exec_time(window_size, rq);
			if (!is_idle_task(p) && !exiting_task(p))
				{
				p->ravg.prev_window = delta;
				p->walt_prev_window_cpu[cpu_of(rq)] = delta;
			}
			rq->nt_prev_runnable_sum =
				walt_is_new_task(p) ? delta : 0;
			rq->grp_prev_runnable_sum =
				p->wpred.in_grp ? delta : 0;

		}
		/*
		 * Rollover for normal runnable sum is done here by overwriting
		 * the values in prev_runnable_sum and curr_runnable_sum.
		 * Rollover for new task runnable sum has completed by previous
		 * if-else statement.
		 */
		rq->prev_runnable_sum = delta;

		/* Account piece of busy time in the current window. */
		delta = scale_exec_time(wallclock - window_start, rq);
		rq->curr_runnable_sum = delta;
		rq->nt_curr_runnable_sum = walt_is_new_task(p) ? delta : 0;
		rq->grp_curr_runnable_sum = p->wpred.in_grp ? delta : 0;
		if (!is_idle_task(p) && !exiting_task(p))
			{
				p->ravg.curr_window = delta;
				p->walt_curr_window_cpu[cpu_of(rq)] = delta;
			}

		return;
	}

	if (irqtime) {
		/* account_busy_for_cpu_time() = 1 so busy time needs
		 * to be accounted to the current window. A new window
		 * has started and p is the current task so rollover is
		 * needed. The current task must be the idle task because
		 * irqtime is not accounted for any other task.
		 *
		 * Irqtime will be accounted each time we process IRQ activity
		 * after a period of idleness, so we know the IRQ busy time
		 * started at wallclock - irqtime. */

		BUG_ON(!is_idle_task(p));
		mark_start = wallclock - irqtime;

		/* Roll window over. If IRQ busy time was just in the current
		 * window then that is all that need be accounted. */
		rq->prev_runnable_sum = rq->curr_runnable_sum;
		rq->nt_prev_runnable_sum = rq->nt_curr_runnable_sum;
		rq->grp_prev_runnable_sum = rq->grp_curr_runnable_sum;
		rq->nt_curr_runnable_sum = 0;
		rq->grp_curr_runnable_sum = 0;
		if (mark_start > window_start) {
			rq->curr_runnable_sum = scale_exec_time(irqtime, rq);
			return;
		}

		/* The IRQ busy time spanned multiple windows. Process the
		 * busy time preceding the current window start first. */
		delta = window_start - mark_start;
		if (delta > window_size)
			delta = window_size;
		delta = scale_exec_time(delta, rq);
		rq->prev_runnable_sum += delta;

		/* Process the remaining IRQ busy time in the current window. */
		delta = wallclock - window_start;
		rq->curr_runnable_sum = scale_exec_time(delta, rq);

		return;
	}

	BUG();
}

static int account_busy_for_task_demand(struct rq *rq,
					struct task_struct *p, int event)
{
	bool account_wait_time = walt_account_wait_time > 0;

	/* No need to bother updating task demand for exiting tasks
	 * or the idle task. */
	if (exiting_task(p) || is_idle_task(p))
		return 0;

	account_wait_time = schedtune_account_wait_time(p) > 0;

	/* When a task is waking up it is completing a segment of non-busy
	 * time. Likewise, if wait time is not treated as busy time, then
	 * when a task begins to run or is migrated, it is not running and
	 * is completing a segment of non-busy time. */
	if (event == TASK_WAKE || (!account_wait_time &&
			 (event == PICK_NEXT_TASK || event == TASK_MIGRATE)))
		return 0;

	if (event == PICK_NEXT_TASK && rq->curr == rq->idle)
		return 0;

	if (event == TASK_UPDATE && rq->curr != p)
		return task_on_rq_queued(p) && account_wait_time;

	return 1;
}

static u16 walt_scale_util(u32 runtime)
{
	u64 tmp = runtime;

	do_div(tmp, walt_ravg_window >> SCHED_CAPACITY_SHIFT);

	return min_t(u64, tmp, SCHED_CAPACITY_SCALE);
}

static unsigned int walt_hist_len(void)
{
	return min_t(unsigned int, walt_ravg_hist_size, RAVG_HIST_SIZE_MAX);
}

static u16 walt_predict(struct task_struct *p, u16 util)
{
	struct walt_pred *w = &p->wpred;
	int idx = clamp(util >> 6, 1, WALT_BUCKETS - 1);
	u16 next = w->mask >> idx;
	u16 dmin, dmax;
	int b, i;

	if (!next || p->ravg.active_windows < 5)
		return util;

	b = __ffs(next) + idx;
	dmin = b < 2 ? 0 : b << 6;
	dmax = (b + 1) << 6;

	for (i = 0; i < walt_hist_len(); i++) {
		if (w->hist[i] >= dmin && w->hist[i] < dmax)
			return max_t(u16, util, w->hist[i]);
	}

	return util < dmin ? (dmin + dmax) / 2 : util;
}

static void walt_set_pred(struct rq *rq, struct task_struct *p, u16 pred)
{
	if (task_on_rq_queued(p) &&
	    (!task_has_dl_policy(p) || !p->dl.dl_throttled)) {
		s64 sum = (s64)rq->pred_runnable_sum + pred - p->wpred.demand;

		rq->pred_runnable_sum = max_t(s64, sum, 0);
	}
	p->wpred.demand = pred;
}

static void walt_update_pred(struct rq *rq, struct task_struct *p, u32 runtime,
			     int samples)
{
	struct walt_pred *w = &p->wpred;
	u16 util = walt_scale_util(runtime);
	int idx = clamp(util >> 6, 1, WALT_BUCKETS - 1);
	int i, step, n;
	u16 pred;

	for (n = min_t(int, samples, walt_hist_len()); n > 0; n--) {
		for (i = walt_hist_len() - 1; i > 0; i--)
			w->hist[i] = w->hist[i - 1];
		w->hist[0] = util;
	}

	pred = walt_predict(p, util);

	for (i = 0; i < WALT_BUCKETS; i++) {
		if (i == idx) {
			step = w->bucket[i] >= 16 ? 16 : 8;
			w->bucket[i] = min_t(int, w->bucket[i] + step, U8_MAX);
			w->mask |= BIT(i);
		} else if (w->bucket[i] > 2) {
			w->bucket[i] -= 2;
		} else {
			w->bucket[i] = 0;
			w->mask &= ~BIT(i);
		}
	}

	walt_set_pred(rq, p, pred);
}

/*
 * Called when new window is starting for a task, to record cpu usage over
 * recently concluded window(s). Normally 'samples' should be 1. It can be > 1
 * when, say, a real-time task runs without preemption for several windows at a
 * stretch.
 */
bool walt_pipeline_active(void);
#define WTB_TRAILBLAZER_THRES (230)
#define WTB_TRAILBLAZER_BYPASS (243)
#define WTB_FINAL_BUCKET_STEP_UP (8)
#define WTB_FINAL_BUCKET_STEP_DOWN (1)
#define WTB_PIPELINE_IDLE_NS (3000000000)
static unsigned int trailblazer_demand_enable;
module_param(trailblazer_demand_enable, uint, 0644);

static u32 walt_tb_demand(struct task_struct *p, u32 runtime, u32 demand)
{
	unsigned long big = 0;
	int cpu;

	if (!trailblazer_demand_enable) {
		p->walt_tb_history = 0;
		return demand;
	}

	for_each_possible_cpu(cpu)
		big = max(big, capacity_orig_of(cpu));

	if (p->ravg.mark_start + WTB_PIPELINE_IDLE_NS < walt_ktime_clock())
		p->walt_tb_history = 0;

	if (!walt_pipeline_active() && walt_task_in_grp(p) &&
	    ((runtime >= demand && p->walt_tb_history >= WTB_TRAILBLAZER_THRES) ||
	     p->walt_tb_history >= WTB_TRAILBLAZER_BYPASS))
		demand = walt_ravg_window;

	if (walt_scale_util(runtime) >= big - (big >> 3))
		p->walt_tb_history = min(p->walt_tb_history + WTB_FINAL_BUCKET_STEP_UP, 255);
	else
		p->walt_tb_history = max((int)p->walt_tb_history - (int)WTB_FINAL_BUCKET_STEP_DOWN, 0);

	return demand;
}

static void update_history(struct rq *rq, struct task_struct *p,
			 u32 runtime, int samples, int event)
{
	u32 *hist = &p->ravg.sum_history[0];
	int ridx, widx;
	u32 max = 0, avg, demand;
	u64 sum = 0;

	/* Ignore windows where task had no activity */
	if (!runtime || is_idle_task(p) || exiting_task(p) || !samples)
			goto done;

	if ((p->wpred.yield_state & WALT_YIELD_CNT_MASK) < WALT_YIELD_TASK_THR)
		p->wpred.yield_state = 0;

	walt_update_pred(rq, p, runtime, samples);

	/* Push new 'runtime' value onto stack */
	widx = walt_ravg_hist_size - 1;
	ridx = widx - samples;
	for (; ridx >= 0; --widx, --ridx) {
		hist[widx] = hist[ridx];
		sum += hist[widx];
		if (hist[widx] > max)
			max = hist[widx];
	}

	for (widx = 0; widx < samples && widx < walt_ravg_hist_size; widx++) {
		hist[widx] = runtime;
		sum += hist[widx];
		if (hist[widx] > max)
			max = hist[widx];
	}

	if (!sysctl_sched_walt_cross_window_util)
		p->ravg.sum = 0;

	if (walt_window_stats_policy == WINDOW_STATS_RECENT) {
		demand = runtime;
	} else if (walt_window_stats_policy == WINDOW_STATS_MAX) {
		demand = max;
	} else {
		avg = div64_u64(sum, walt_ravg_hist_size);
		if (walt_window_stats_policy == WINDOW_STATS_AVG)
			demand = avg;
		else
			demand = max(avg, runtime);
	}

	if (p->sched_class == &fair_sched_class)
		demand = walt_tb_demand(p, runtime, demand);

	/*
	 * A throttled deadline sched class task gets dequeued without
	 * changing p->on_rq. Since the dequeue decrements hmp stats
	 * avoid decrementing it here again.
	 *
	 * When window is rolled over, the cumulative window demand
	 * is reset to the cumulative runnable average (contribution from
	 * the tasks on the runqueue). If the current task is dequeued
	 * already, it's demand is not included in the cumulative runnable
	 * average. So add the task demand separately to cumulative window
	 * demand.
	 */
	if (!task_has_dl_policy(p) || !p->dl.dl_throttled) {
		if (task_on_rq_queued(p))
			p->sched_class->fixup_cumulative_runnable_avg(rq, p,
								      demand);
		else if (rq->curr == p)
			fixup_cum_window_demand(rq, demand);
	}

	p->wpred.coloc_demand =
		walt_scale_util(div64_u64(sum, walt_ravg_hist_size));

	if (walt_scale_util(demand) > sysctl_sched_min_task_util_for_colocation)
		p->wpred.unfilter = min_t(u64, U8_MAX,
			DIV_ROUND_UP_ULL((u64)sysctl_sched_task_unfilter_ms *
					 NSEC_PER_MSEC, walt_ravg_window));
	else if (p->wpred.unfilter)
		p->wpred.unfilter--;

	if (p->wpred.grp_contrib) {
		s64 sum = (s64)rq->grp_demand + demand - p->wpred.grp_contrib;

		rq->grp_demand = max_t(s64, sum, 0);
		p->wpred.grp_contrib = demand;
	}

	if (task_on_rq_queued(p) && p->wpred.giant != walt_is_giant(demand)) {
		p->wpred.giant = !p->wpred.giant;
		if (p->wpred.giant)
			rq->nr_giant++;
		else if (rq->nr_giant)
			rq->nr_giant--;
	}

	p->ravg.demand = demand;

done:
	trace_walt_update_history(rq, p, runtime, samples, event);
	return;
}

static void add_to_task_demand(struct rq *rq, struct task_struct *p,
				u64 delta)
{
	delta = scale_exec_time(delta, rq);
	if (p->wpred.load_boost && walt_task_in_grp(p))
		delta = div_u64(delta * (u32)(100 + p->wpred.load_boost), 100);
	p->ravg.sum += delta;
	if (unlikely(p->ravg.sum > walt_ravg_window))
		p->ravg.sum = walt_ravg_window;

	if (sysctl_sched_walt_cross_window_util) {
		p->ravg.sum_latest += delta;
		if (unlikely(p->ravg.sum_latest > walt_ravg_window))
			p->ravg.sum_latest = walt_ravg_window;
	}
}

/*
 * Account cpu demand of task and/or update task's cpu demand history
 *
 * ms = p->ravg.mark_start;
 * wc = wallclock
 * ws = rq->window_start
 *
 * Three possibilities:
 *
 *	a) Task event is contained within one window.
 *		window_start < mark_start < wallclock
 *
 *		ws   ms  wc
 *		|    |   |
 *		V    V   V
 *		|---------------|
 *
 *	In this case, p->ravg.sum is updated *iff* event is appropriate
 *	(ex: event == PUT_PREV_TASK)
 *
 *	b) Task event spans two windows.
 *		mark_start < window_start < wallclock
 *
 *		ms   ws   wc
 *		|    |    |
 *		V    V    V
 *		-----|-------------------
 *
 *	In this case, p->ravg.sum is updated with (ws - ms) *iff* event
 *	is appropriate, then a new window sample is recorded followed
 *	by p->ravg.sum being set to (wc - ws) *iff* event is appropriate.
 *
 *	c) Task event spans more than two windows.
 *
 *		ms ws_tmp			   ws  wc
 *		|  |				   |   |
 *		V  V				   V   V
 *		---|-------|-------|-------|-------|------
 *		   |				   |
 *		   |<------ nr_full_windows ------>|
 *
 *	In this case, p->ravg.sum is updated with (ws_tmp - ms) first *iff*
 *	event is appropriate, window sample of p->ravg.sum is recorded,
 *	'nr_full_window' samples of window_size is also recorded *iff*
 *	event is appropriate and finally p->ravg.sum is set to (wc - ws)
 *	*iff* event is appropriate.
 *
 * IMPORTANT : Leave p->ravg.mark_start unchanged, as update_cpu_busy_time()
 * depends on it!
 */
static void update_task_demand(struct task_struct *p, struct rq *rq,
	     int event, u64 wallclock)
{
	u64 mark_start = p->ravg.mark_start;
	u64 delta, window_start = rq->window_start;
	int new_window, nr_full_windows;
	u32 window_size = walt_ravg_window;
	u32 window_scale = scale_exec_time(window_size, rq);

	new_window = mark_start < window_start;
	if (!account_busy_for_task_demand(rq, p, event)) {
		if (new_window) {
			/* If the time accounted isn't being accounted as
			 * busy time, and a new window started, only the
			 * previous window need be closed out with the
			 * pre-existing demand. Multiple windows may have
			 * elapsed, but since empty windows are dropped,
			 * it is not necessary to account those. */
			update_history(rq, p, p->ravg.sum, 1, event);
			if (sysctl_sched_walt_cross_window_util)
				p->ravg.sum = 0;
		}
		if (sysctl_sched_walt_cross_window_util)
			p->ravg.sum_latest = 0;
		return;
	}

	if (!new_window) {
		/* The simple case - busy time contained within the existing
		 * window. */
		add_to_task_demand(rq, p, wallclock - mark_start);

		goto done;
	}

	/* Busy time spans at least two windows. Temporarily rewind
	 * window_start to first window boundary after mark_start. */
	delta = window_start - mark_start;
	nr_full_windows = div64_u64(delta, window_size);
	window_start -= (u64)nr_full_windows * (u64)window_size;

	/* Process (window_start - mark_start) first */
	add_to_task_demand(rq, p, window_start - mark_start);

	/* Push new sample(s) into task's demand history */
	update_history(rq, p, p->ravg.sum, 1, event);
	if (sysctl_sched_walt_cross_window_util)
		p->ravg.sum = p->ravg.sum_latest;
	if (nr_full_windows) {
		update_history(rq, p, window_scale,
			       nr_full_windows, event);
		if (sysctl_sched_walt_cross_window_util) {
			p->ravg.sum = window_scale;
			p->ravg.sum_latest = window_scale;
		}
	}
	/* Roll window_start back to current to process any remainder
	 * in current window. */
	window_start += (u64)nr_full_windows * (u64)window_size;

	/* Process (wallclock - window_start) next */
	mark_start = window_start;
	add_to_task_demand(rq, p, wallclock - mark_start);

done:
	/* Update task demand in current window when policy is
	 * WINDOW_STATS_MAX. The purpose is to create opportunity
	 * for rising cpu freq when cr_avg is used for cpufreq
	 */
	if (p->ravg.sum > p->ravg.demand &&
		walt_window_stats_policy == WINDOW_STATS_MAX) {
			if (!task_has_dl_policy(p) || !p->dl.dl_throttled) {
				if (task_on_rq_queued(p))
					p->sched_class->fixup_cumulative_runnable_avg(
						rq, p, p->ravg.sum);
				else if (rq->curr == p)
					fixup_cum_window_demand(
						rq, p->ravg.sum);
			}
			p->ravg.demand = p->ravg.sum;
	}
}

/* Reflect task activity on its demand and cpu's busy time statistics */
unsigned int sysctl_sched_lrpb_active_ms[3] = { 7, 11, 15 };
unsigned int sysctl_pipeline_busy_boost_pct;

static void walt_set_busy_bits(struct task_struct *p, u64 nr, bool set)
{
	unsigned int bits = min_t(u64, nr, 16);
	u32 map = (u32)p->busy_bitmap << bits;

	if (set)
		map |= (1U << bits) - 1;
	p->busy_bitmap = map;
}

static void update_busy_bitmap(struct task_struct *p, struct rq *rq, int event,
			       u64 wallclock)
{
	u64 mark_start = p->ravg.mark_start;
	u64 old = rq->lrb_start;
	u64 next_ms, periods;
	unsigned int hist, need;
	bool running;

	if (wallclock > rq->lrb_start +
	    (walt_ravg_window <= 8 * NSEC_PER_MSEC ? 4 : 8) * NSEC_PER_MSEC)
		rq->lrb_start = 0;

	if (!walt_pipeline_active() || walt_pipeline_cpu(p) < 0 ||
	    wallclock < mark_start)
		goto out;

	running = account_busy_for_cpu_time(rq, p, 0, event);

	if (!p->on_rq)
		p->lrb_flag = 0;

	next_ms = div_u64(mark_start + NSEC_PER_MSEC - 1, NSEC_PER_MSEC) *
		  NSEC_PER_MSEC;
	if (wallclock < next_ms) {
		if (running)
			p->period_contrib_run += wallclock - mark_start;
		goto out;
	}

	if (running)
		p->period_contrib_run += next_ms - mark_start;
	walt_set_busy_bits(p, 1, p->period_contrib_run > 500000);
	p->period_contrib_run = 0;

	periods = div_u64(wallclock - next_ms, NSEC_PER_MSEC);
	if (periods)
		walt_set_busy_bits(p, periods, running);

	if (running)
		p->period_contrib_run = wallclock % NSEC_PER_MSEC;

	if (!p->on_rq)
		goto out;

	if (walt_ravg_window <= 8 * NSEC_PER_MSEC) {
		hist = hweight16(p->busy_bitmap & 0x00FF);
		need = sysctl_sched_lrpb_active_ms[0];
	} else if (walt_ravg_window == 12 * NSEC_PER_MSEC) {
		hist = hweight16(p->busy_bitmap & 0x0FFF);
		need = sysctl_sched_lrpb_active_ms[1];
	} else if (walt_ravg_window >= 16 * NSEC_PER_MSEC) {
		hist = hweight16(p->busy_bitmap);
		need = sysctl_sched_lrpb_active_ms[2];
	} else {
		hist = 16;
		need = 1;
	}

	if (!need || hist < need || rq->lrb_start)
		goto out;

	p->lrb_flag = 1;
	rq->lrb_start = wallclock;
out:
	if (!!old != !!rq->lrb_start)
		cpufreq_update_util(rq, 0);
}

void walt_update_task_ravg(struct task_struct *p, struct rq *rq,
	     int event, u64 wallclock, u64 irqtime)
{
	WALT_INSTR(update_task_ravg);
	u64 old_window_start;

	if (walt_disabled || !rq->window_start)
		return;

	lockdep_assert_held(&rq->lock);

	old_window_start = update_window_start(rq, wallclock);

	if (event == TASK_WAKE) {
		if (p->wpred.yield_state & WALT_YIELD_INDUCED)
			p->wpred.yield_state &= WALT_YIELD_CNT_MASK;
		else
			p->wpred.yield_state = 0;
		p->wpred.wake_ts = wallclock;
		this_cpu_inc(walt_wake_ctr);
	}

	if (!p->ravg.mark_start)
		goto done;

	update_task_demand(p, rq, event, wallclock);
	{
		u32 old_window = p->ravg.curr_window;
		u64 mark_start = p->ravg.mark_start;

		update_cpu_busy_time(p, rq, event, wallclock, irqtime);
		walt_account_subs(rq);
		if (!is_idle_task(p) && !exiting_task(p))
			walt_top_update(p, rq, old_window, mark_start);
	}

	update_busy_bitmap(p, rq, event, wallclock);

	if ((event == TASK_UPDATE || event == PUT_PREV_TASK) &&
	    !is_idle_task(p) && !exiting_task(p)) {
		u16 util = walt_scale_util(p->ravg.curr_window);

		if (util > p->wpred.demand)
			walt_set_pred(rq, p, walt_predict(p, util));
	}

done:
	if (rq->window_start > old_window_start) {
		unsigned long cap_orig = capacity_orig_of(cpu_of(rq));
		u64 busy_limit = (walt_ravg_window * walt_busy_threshold) / 100;

		busy_limit = (busy_limit * cap_orig) >> SCHED_CAPACITY_SHIFT;
		if (rq->prev_runnable_sum >= busy_limit) {
			if (rq->is_busy == CPU_BUSY_CLR)
				rq->is_busy = CPU_BUSY_PREPARE;
			else if (rq->is_busy == CPU_BUSY_PREPARE)
				rq->is_busy = CPU_BUSY_SET;
		} else if (rq->is_busy != CPU_BUSY_CLR) {
			rq->is_busy = CPU_BUSY_CLR;
		}
	}

	trace_walt_update_task_ravg(p, rq, event, wallclock, irqtime);

	p->ravg.mark_start = wallclock;
}

#define WALT_ED_NS	9500000ULL

void walt_early_detect(struct rq *rq)
{
	struct task_struct *p;
	u64 now;
	int left = 10;

	rq->ed_active = false;
	if (walt_disabled || !rq->window_start)
		return;

	now = walt_ktime_clock();
	list_for_each_entry(p, &rq->cfs_tasks, se.group_node) {
		if (p->wpred.wake_ts && now - p->wpred.wake_ts >= WALT_ED_NS) {
			rq->ed_active = true;
			return;
		}
		if (!--left)
			return;
	}
}

#define WALT_RTG_HOLD_NS	40000000ULL

unsigned int sysctl_sched_group_upmigrate = 100;
unsigned int sysctl_sched_group_downmigrate = 95;

#define WALT_NR_RTG		20
#define WALT_DEFAULT_RTG	1
#define WALT_RTG_MIN_COLOC_NS	(80ULL * NSEC_PER_MSEC)

struct walt_rtg {
	int id;
	struct list_head tasks;
	u64 last_update;
	u64 start_ts;
	u64 downmigrate_ts;
	bool skip_min;
};

static struct walt_rtg walt_rtgs[WALT_NR_RTG];
static DEFINE_RAW_SPINLOCK(walt_rtg_lock);

static int __init walt_rtg_init(void)
{
	int i;

	for (i = 0; i < WALT_NR_RTG; i++) {
		walt_rtgs[i].id = i;
		INIT_LIST_HEAD(&walt_rtgs[i].tasks);
	}

	return 0;
}
early_initcall(walt_rtg_init);

static void walt_rtg_set_preferred(struct walt_rtg *grp, u64 now)
{
	unsigned long cap = capacity_orig_of(0);
	struct task_struct *p;
	u64 sum = 0;

	if (now - grp->last_update < walt_ravg_window / 10)
		return;
	grp->last_update = now;

	list_for_each_entry(p, &grp->tasks, walt_grp_list) {
		if (p->ravg.mark_start + (u64)walt_ravg_window * RAVG_HIST_SIZE_MAX < now)
			continue;
		sum += p->wpred.coloc_demand;
	}

	if (!grp->skip_min) {
		if (sum * 100 >= (u64)cap * sysctl_sched_group_upmigrate) {
			grp->start_ts = now;
			grp->downmigrate_ts = 0;
			WRITE_ONCE(grp->skip_min, true);
		}
	} else if (sum * 100 < (u64)cap * sysctl_sched_group_downmigrate) {
		if (now - grp->start_ts < WALT_RTG_MIN_COLOC_NS)
			WRITE_ONCE(grp->skip_min, false);
		else if (!grp->downmigrate_ts)
			grp->downmigrate_ts = now;
		else if (now - grp->downmigrate_ts > WALT_RTG_HOLD_NS)
			WRITE_ONCE(grp->skip_min, false);
	} else {
		grp->downmigrate_ts = 0;
	}
}

static bool walt_rtg_skip_min(struct walt_rtg *grp)
{
	unsigned long flags;

	if (walt_disabled)
		return false;

	local_irq_save(flags);
	if (raw_spin_trylock(&walt_rtg_lock)) {
		walt_rtg_set_preferred(grp, walt_ktime_clock());
		raw_spin_unlock(&walt_rtg_lock);
	}
	local_irq_restore(flags);

	return READ_ONCE(grp->skip_min);
}

bool walt_task_skip_min(struct task_struct *p)
{
	struct walt_rtg *grp = READ_ONCE(p->walt_grp);

	return grp && walt_rtg_skip_min(grp);
}

bool walt_rtg_active(void)
{
	bool active = false;
	int i;

	for (i = WALT_DEFAULT_RTG; i < WALT_NR_RTG; i++) {
		if (!list_empty(&walt_rtgs[i].tasks))
			active |= walt_rtg_skip_min(&walt_rtgs[i]);
	}

	return active;
}

static void walt_rtg_transfer(struct task_struct *p, struct walt_rtg *grp)
{
	struct rq_flags rf;
	struct rq *rq;
	u64 now;

	rq = __task_rq_lock(p, &rf);
	now = walt_ktime_clock();
	walt_update_task_ravg(rq->curr, rq, TASK_UPDATE, now, 0);
	walt_update_task_ravg(p, rq, TASK_UPDATE, now, 0);

	if (grp && !p->wpred.in_grp) {
		bool new_task = walt_is_new_task(p);
		int i;

		for (i = 0; i < 8; i++) {
			u32 c = p->walt_curr_window_cpu[i];
			u32 v = p->walt_prev_window_cpu[i];

			if (i == cpu_of(rq) || (!c && !v))
				continue;
			walt_queue_sub(i, rq->window_start, c, new_task);
			walt_queue_sub(i, rq->window_start - walt_ravg_window, v, new_task);
			rq->curr_runnable_sum += c;
			rq->prev_runnable_sum += v;
			if (new_task) {
				rq->nt_curr_runnable_sum += c;
				rq->nt_prev_runnable_sum += v;
			}
			p->walt_curr_window_cpu[cpu_of(rq)] += c;
			p->walt_prev_window_cpu[cpu_of(rq)] += v;
			p->walt_curr_window_cpu[i] = 0;
			p->walt_prev_window_cpu[i] = 0;
		}
		rq->grp_curr_runnable_sum += p->ravg.curr_window;
		rq->grp_prev_runnable_sum += p->ravg.prev_window;
	} else if (!grp && p->wpred.in_grp) {
		rq->grp_curr_runnable_sum -= min_t(u64,
			rq->grp_curr_runnable_sum, p->ravg.curr_window);
		rq->grp_prev_runnable_sum -= min_t(u64,
			rq->grp_prev_runnable_sum, p->ravg.prev_window);
	}
	p->wpred.in_grp = grp != NULL;
	WRITE_ONCE(p->walt_grp, grp);
	__task_rq_unlock(rq, &rf);
}

int sched_set_group_id(struct task_struct *p, unsigned int id)
{
	struct walt_rtg *grp;
	unsigned long flags;
	int ret = 0;

	if (id >= WALT_NR_RTG)
		return -EINVAL;

	raw_spin_lock_irqsave(&p->pi_lock, flags);
	raw_spin_lock(&walt_rtg_lock);

	grp = p->walt_grp;
	if ((!grp && !id) || (grp && id)) {
		if (grp && grp->id != id)
			ret = -EBUSY;
		goto done;
	}

	if (id) {
		if (is_idle_task(p) || (p->flags & PF_EXITING))
			goto done;
		walt_rtg_transfer(p, &walt_rtgs[id]);
		list_add(&p->walt_grp_list, &walt_rtgs[id].tasks);
	} else {
		list_del_init(&p->walt_grp_list);
		walt_rtg_transfer(p, NULL);
	}

	grp = id ? &walt_rtgs[id] : grp;
	grp->last_update = 0;
	walt_rtg_set_preferred(grp, walt_ktime_clock());
done:
	raw_spin_unlock(&walt_rtg_lock);
	raw_spin_unlock_irqrestore(&p->pi_lock, flags);

	return ret;
}

unsigned int sched_get_group_id(struct task_struct *p)
{
	struct walt_rtg *grp = READ_ONCE(p->walt_grp);

	return grp ? grp->id : 0;
}

void walt_grp_sync(struct task_struct *p)
{
	unsigned int want = !!schedtune_colocate(p);
	unsigned int cur = sched_get_group_id(p);

	if (cur <= WALT_DEFAULT_RTG && cur != want)
		sched_set_group_id(p, want);
}

void walt_grp_task_dead(struct task_struct *p)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&walt_rtg_lock, flags);
	if (p->walt_grp) {
		list_del_init(&p->walt_grp_list);
		p->walt_grp = NULL;
	}
	raw_spin_unlock_irqrestore(&walt_rtg_lock, flags);
}

static void reset_task_stats(struct task_struct *p)
{
	u32 sum = 0;

	if (exiting_task(p))
		sum = EXITING_TASK_MARKER;

	memset(&p->ravg, 0, sizeof(struct ravg));
	memset(&p->wpred, 0, sizeof(struct walt_pred));
	/* Retain EXITING_TASK marker */
	p->ravg.sum_history[0] = sum;
}

void walt_mark_task_starting(struct task_struct *p)
{
	u64 wallclock;
	struct rq *rq = task_rq(p);

	if (!rq->window_start) {
		reset_task_stats(p);
		return;
	}

	wallclock = walt_ktime_clock();
	p->ravg.mark_start = wallclock;
}

void walt_set_window_start(struct rq *rq, struct rq_flags *rf)
{
	if (likely(rq->window_start))
		return;

	if (cpu_of(rq) == sync_cpu) {
		rq->window_start = 1;
	} else {
		struct rq *sync_rq = cpu_rq(sync_cpu);
		rq_unpin_lock(rq, rf);
		double_lock_balance(rq, sync_rq);
		rq->window_start = sync_rq->window_start;
		rq->curr_runnable_sum = rq->prev_runnable_sum = 0;
		rq->nt_curr_runnable_sum = rq->nt_prev_runnable_sum = 0;
		rq->grp_curr_runnable_sum = rq->grp_prev_runnable_sum = 0;
		raw_spin_unlock(&sync_rq->lock);
		rq_repin_lock(rq, rf);
	}

	rq->curr->ravg.mark_start = rq->window_start;
}

void walt_migrate_sync_cpu(int cpu)
{
	if (cpu == sync_cpu)
		sync_cpu = smp_processor_id();
}

void walt_fixup_busy_time(struct task_struct *p, int new_cpu)
{
	struct rq *src_rq = task_rq(p);
	struct rq *dest_rq = cpu_rq(new_cpu);
	u64 wallclock;

	if (!p->on_rq && p->state != TASK_WAKING)
		return;

	if (exiting_task(p)) {
		return;
	}

	if (p->state == TASK_WAKING)
		double_rq_lock(src_rq, dest_rq);

	wallclock = walt_ktime_clock();

	walt_update_task_ravg(task_rq(p)->curr, task_rq(p),
			TASK_UPDATE, wallclock, 0);
	walt_update_task_ravg(dest_rq->curr, dest_rq,
			TASK_UPDATE, wallclock, 0);

	walt_update_task_ravg(p, task_rq(p), TASK_MIGRATE, wallclock, 0);

	/*
	 * When a task is migrating during the wakeup, adjust
	 * the task's contribution towards cumulative window
	 * demand.
	 */
	if (p->state == TASK_WAKING &&
	    p->last_sleep_ts >= src_rq->window_start) {
		fixup_cum_window_demand(src_rq, -(s64)p->ravg.demand);
		fixup_cum_window_demand(dest_rq, p->ravg.demand);
	}

	if (p->wpred.in_grp ||
	    topology_physical_package_id(cpu_of(src_rq)) !=
	    topology_physical_package_id(new_cpu)) {
		bool new_task = walt_is_new_task(p);
		u32 curr = p->ravg.curr_window;
		u32 prev = p->ravg.prev_window;
		int cpu;

		if (p->wpred.in_grp) {
			walt_sub_clamp(&src_rq->curr_runnable_sum, curr);
			walt_sub_clamp(&src_rq->prev_runnable_sum, prev);
			walt_sub_clamp(&src_rq->grp_curr_runnable_sum, curr);
			walt_sub_clamp(&src_rq->grp_prev_runnable_sum, prev);
			if (new_task) {
				walt_sub_clamp(&src_rq->nt_curr_runnable_sum, curr);
				walt_sub_clamp(&src_rq->nt_prev_runnable_sum, prev);
			}
			dest_rq->grp_curr_runnable_sum += curr;
			dest_rq->grp_prev_runnable_sum += prev;
		} else {
			for (cpu = 0; cpu < 8; cpu++) {
				u32 c = p->walt_curr_window_cpu[cpu];
				u32 v = p->walt_prev_window_cpu[cpu];

				if (!c && !v)
					continue;
				if (cpu == cpu_of(src_rq)) {
					walt_sub_clamp(&src_rq->curr_runnable_sum, c);
					walt_sub_clamp(&src_rq->prev_runnable_sum, v);
					if (new_task) {
						walt_sub_clamp(&src_rq->nt_curr_runnable_sum, c);
						walt_sub_clamp(&src_rq->nt_prev_runnable_sum, v);
					}
				} else {
					walt_queue_sub(cpu, src_rq->window_start,
						       c, new_task);
					walt_queue_sub(cpu, src_rq->window_start -
						       walt_ravg_window, v, new_task);
				}
			}
		}

		dest_rq->curr_runnable_sum += curr;
		dest_rq->prev_runnable_sum += prev;
		if (new_task) {
			dest_rq->nt_curr_runnable_sum += curr;
			dest_rq->nt_prev_runnable_sum += prev;
		}
		memset(p->walt_curr_window_cpu, 0, sizeof(p->walt_curr_window_cpu));
		memset(p->walt_prev_window_cpu, 0, sizeof(p->walt_prev_window_cpu));
		p->walt_curr_window_cpu[new_cpu] = curr;
		p->walt_prev_window_cpu[new_cpu] = prev;
	}

	if ((s64)src_rq->prev_runnable_sum < 0) {
		src_rq->prev_runnable_sum = 0;
		WARN_ON(1);
	}
	if ((s64)src_rq->curr_runnable_sum < 0) {
		src_rq->curr_runnable_sum = 0;
		WARN_ON(1);
	}

	{
		struct walt_top *st = &per_cpu(walt_top, cpu_of(src_rq));
		struct walt_top *dt = &per_cpu(walt_top, new_cpu);

		walt_top_del(st, st->curr, p->ravg.curr_window);
		walt_top_add(dt, dt->curr, p->ravg.curr_window);
		walt_top_del(st, !st->curr, p->ravg.prev_window);
		walt_top_add(dt, !dt->curr, p->ravg.prev_window);
	}

	trace_walt_migration_update_sum(src_rq, p);
	trace_walt_migration_update_sum(dest_rq, p);

	if (p->state == TASK_WAKING)
		double_rq_unlock(src_rq, dest_rq);
}

int sysctl_sched_walt_window_ticks;
int sysctl_sched_task_load_boost[2];

static DEFINE_MUTEX(walt_window_mutex);

static void walt_change_window(u32 window)
{
	unsigned long flags;
	u64 now;
	int cpu;

	local_irq_save(flags);
	for_each_possible_cpu(cpu)
		raw_spin_lock_nested(&cpu_rq(cpu)->lock, cpu);

	now = walt_ktime_clock();
	for_each_possible_cpu(cpu)
		walt_update_task_ravg(cpu_rq(cpu)->curr, cpu_rq(cpu),
				      TASK_UPDATE, now, 0);

	walt_ravg_window = window;

	for_each_possible_cpu(cpu) {
		walt_top_clear(&per_cpu(walt_top, cpu), 0);
		walt_top_clear(&per_cpu(walt_top, cpu), 1);
	}

	for_each_possible_cpu(cpu)
		raw_spin_unlock(&cpu_rq(cpu)->lock);
	local_irq_restore(flags);
}

int walt_window_ticks_handler(struct ctl_table *table, int write,
			      void __user *buffer, size_t *lenp, loff_t *ppos)
{
	struct ctl_table tmp = *table;
	int ticks, ret;

	mutex_lock(&walt_window_mutex);
	ticks = walt_ravg_window / TICK_NSEC;
	tmp.data = &ticks;
	ret = proc_dointvec(&tmp, write, buffer, lenp, ppos);
	if (!ret && write) {
		u64 window = (u64)ticks * TICK_NSEC;

		if (ticks <= 0 || window < MIN_SCHED_RAVG_WINDOW ||
		    window > MAX_SCHED_RAVG_WINDOW)
			ret = -EINVAL;
		else
			walt_change_window(window);
	}
	mutex_unlock(&walt_window_mutex);

	return ret;
}

int walt_task_load_boost_handler(struct ctl_table *table, int write,
				 void __user *buffer, size_t *lenp, loff_t *ppos)
{
	struct ctl_table tmp = *table;
	struct task_struct *p;
	int val[2] = { 0, 0 };
	int ret;

	mutex_lock(&walt_window_mutex);
	if (!write) {
		ret = proc_dointvec(table, write, buffer, lenp, ppos);
		goto out;
	}

	tmp.data = val;
	ret = proc_dointvec(&tmp, write, buffer, lenp, ppos);
	if (ret)
		goto out;

	if (val[0] <= 0 || val[1] < -90 || val[1] > 90) {
		ret = -EINVAL;
		goto out;
	}

	rcu_read_lock();
	p = find_task_by_vpid(val[0]);
	if (p) {
		p->wpred.load_boost = val[1];
		sysctl_sched_task_load_boost[0] = val[0];
		sysctl_sched_task_load_boost[1] = val[1];
	} else {
		ret = -ESRCH;
	}
	rcu_read_unlock();
out:
	mutex_unlock(&walt_window_mutex);
	return ret;
}

void walt_init_new_task_load(struct task_struct *p)
{
	int i;
	u32 init_load_windows =
			div64_u64((u64)sysctl_sched_walt_init_task_load_pct *
                          (u64)walt_ravg_window, 100);
	u32 init_load_pct = current->init_load_pct;
	int stune_init_load_pct = schedtune_init_task_load_pct(p);

	if (stune_init_load_pct > 0)
		init_load_windows = div64_u64((u64)stune_init_load_pct *
					      (u64)walt_ravg_window, 100);

	p->init_load_pct = 0;
	memset(&p->ravg, 0, sizeof(struct ravg));
	memset(&p->wpred, 0, sizeof(struct walt_pred));

	if (init_load_pct) {
		init_load_windows = div64_u64((u64)init_load_pct *
			  (u64)walt_ravg_window, 100);
	}

	p->ravg.demand = init_load_windows;
	p->wpred.coloc_demand = walt_scale_util(init_load_windows);
	p->walt_tb_history = 0;
	memset(p->walt_curr_window_cpu, 0, sizeof(p->walt_curr_window_cpu));
	memset(p->walt_prev_window_cpu, 0, sizeof(p->walt_prev_window_cpu));
	p->wpred.unfilter = min_t(u64, U8_MAX,
		DIV_ROUND_UP_ULL((u64)sysctl_sched_task_unfilter_ms *
				 NSEC_PER_MSEC, walt_ravg_window));
	for (i = 0; i < RAVG_HIST_SIZE_MAX; ++i)
		p->ravg.sum_history[i] = init_load_windows;
}

bool walt_rtgb_active(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(walt_rtgs); i++)
		if (walt_rtg_skip_min(&walt_rtgs[i]))
			return true;
	return false;
}

static cpumask_t walt_cpus_taken_mask = { CPU_BITS_NONE };
static DEFINE_SPINLOCK(cpus_taken_lock);
static DEFINE_PER_CPU(int, cpus_taken_refcount);

int walt_set_cpus_taken(struct cpumask *set)
{
	unsigned long flags;
	int cpu;

	spin_lock_irqsave(&cpus_taken_lock, flags);
	for_each_cpu(cpu, set)
		per_cpu(cpus_taken_refcount, cpu)++;
	cpumask_or(&walt_cpus_taken_mask, &walt_cpus_taken_mask, set);
	spin_unlock_irqrestore(&cpus_taken_lock, flags);

	return 0;
}
EXPORT_SYMBOL_GPL(walt_set_cpus_taken);

int walt_unset_cpus_taken(struct cpumask *unset)
{
	unsigned long flags;
	int cpu;

	spin_lock_irqsave(&cpus_taken_lock, flags);
	for_each_cpu(cpu, unset) {
		if (per_cpu(cpus_taken_refcount, cpu) >= 1)
			per_cpu(cpus_taken_refcount, cpu)--;
		if (!per_cpu(cpus_taken_refcount, cpu))
			cpumask_clear_cpu(cpu, &walt_cpus_taken_mask);
	}
	spin_unlock_irqrestore(&cpus_taken_lock, flags);

	return 0;
}
EXPORT_SYMBOL_GPL(walt_unset_cpus_taken);

cpumask_t walt_get_cpus_taken(void)
{
	return walt_cpus_taken_mask;
}
EXPORT_SYMBOL_GPL(walt_get_cpus_taken);

void walt_fill_ta_data(struct core_ctl_notif_data *data)
{
	u64 load[CORE_CTL_NOTIF_CLUSTERS] = { 0 };
	int first[CORE_CTL_NOTIF_CLUSTERS] = { -1, -1, -1, -1 };
	u64 now = walt_ktime_clock(), demand = 0;
	struct task_struct *p;
	unsigned long flags;
	int cpu, i;

	raw_spin_lock_irqsave(&walt_rtg_lock, flags);
	list_for_each_entry(p, &walt_rtgs[1].tasks, walt_grp_list) {
		if (p->ravg.mark_start + (u64)walt_ravg_window * RAVG_HIST_SIZE_MAX < now)
			continue;
		demand += p->wpred.coloc_demand;
	}
	raw_spin_unlock_irqrestore(&walt_rtg_lock, flags);

	data->coloc_load_pct = div64_u64(demand * 100, capacity_orig_of(0));

	for_each_possible_cpu(cpu) {
		i = topology_physical_package_id(cpu);
		if (i < 0 || i >= CORE_CTL_NOTIF_CLUSTERS)
			continue;
		if (first[i] < 0)
			first[i] = cpu;
		load[i] += READ_ONCE(cpu_rq(cpu)->grp_prev_runnable_sum);
		data->nr_big += READ_ONCE(cpu_rq(cpu)->nr_giant);
	}

	for (i = 0; i < CORE_CTL_NOTIF_CLUSTERS; i++) {
		unsigned int max;

		if (first[i] < 0)
			continue;
		data->ta_util_pct[i] = div64_u64(load[i] * SCHED_CAPACITY_SCALE * 100,
				(u64)walt_ravg_window * capacity_orig_of(first[i]));
		max = cpufreq_quick_get_max(first[i]);
		if (max)
			data->cur_cap_pct[i] = cpufreq_quick_get(first[i]) * 100 / max;
	}
}
