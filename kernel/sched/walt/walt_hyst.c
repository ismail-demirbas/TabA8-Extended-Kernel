#include <linux/moduleparam.h>
#include <linux/sched/clock.h>
#include <linux/sched/sysctl.h>
#include "../sched.h"
#include "walt_lb.h"

#define BUSY_NR_RUN 3
#define BUSY_LOAD_FACTOR 10

static unsigned int busy_hyst_cpus;
static unsigned int busy_hyst_ns;
static unsigned int coloc_hyst_cpus = 192;
static unsigned int coloc_hyst_ns = 39000000;
static unsigned int coloc_busy_pct = 10;
static unsigned int coloc_max_ms = 5000;
static unsigned int util_hyst_cpus = 255;
static unsigned int util_hyst_ns = 5000000;
static unsigned int util_hyst_thres = 15;

module_param(busy_hyst_cpus, uint, 0644);
module_param(busy_hyst_ns, uint, 0644);
module_param(coloc_hyst_cpus, uint, 0644);
module_param(coloc_hyst_ns, uint, 0644);
module_param(coloc_busy_pct, uint, 0644);
module_param(coloc_max_ms, uint, 0644);
module_param(util_hyst_cpus, uint, 0644);
module_param(util_hyst_ns, uint, 0644);
module_param(util_hyst_thres, uint, 0644);

static DEFINE_PER_CPU(u64, hyst_end);

static unsigned long walt_hyst_util(int cpu)
{
	u64 util = div_u64(READ_ONCE(cpu_rq(cpu)->cumulative_runnable_avg),
			   walt_ravg_window >> SCHED_CAPACITY_SHIFT);

	return min_t(u64, util, capacity_orig_of(cpu));
}
static u64 rtgb_start;

static bool coloc_active(u64 now)
{
	u64 start = READ_ONCE(rtgb_start);

	if (!walt_rtgb_active()) {
		if (start)
			WRITE_ONCE(rtgb_start, 0);
		return false;
	}
	if (!start) {
		WRITE_ONCE(rtgb_start, now);
		return true;
	}
	return READ_ONCE(sysctl_sched_boost) != 2 &&
	       (s64)(now - start) < (s64)coloc_max_ms * NSEC_PER_MSEC;
}

struct walt_nr_stat {
	u64 marea;
	unsigned int misfit, misfit_avg;
	u64 area;
	u64 last;
	unsigned int nr;
	unsigned int max;
	unsigned int wakeups;
};
static DEFINE_PER_CPU(struct walt_nr_stat, walt_nr_stat);

static void walt_nr_account(int cpu, unsigned int prev, unsigned int nr)
{
	struct walt_nr_stat *s = &per_cpu(walt_nr_stat, cpu);
	u64 now = sched_clock();

	if (now > s->last) {
		s->area += (u64)prev * (now - s->last);
		s->marea += (u64)s->misfit * (now - s->last);
	}
	s->last = now;
	s->misfit = !!cpu_rq(cpu)->misfit_task_load;
	s->nr = nr;
	s->max = max(s->max, nr);
	if (nr > prev)
		s->wakeups++;
}

void walt_nr_sample(int cpu, u64 period_start, unsigned int *avg,
		    unsigned int *peak, unsigned int *wakeups)
{
	struct walt_nr_stat *s = &per_cpu(walt_nr_stat, cpu);
	struct rq *rq = cpu_rq(cpu);
	unsigned long flags;
	u64 now, period;

	raw_spin_lock_irqsave(&rq->lock, flags);
	now = sched_clock();
	if (now > s->last) {
		s->area += (u64)s->nr * (now - s->last);
		s->marea += (u64)s->misfit * (now - s->last);
	}
	period = now > period_start ? now - period_start : 1;
	*avg = div64_u64(s->area + period - 1, period);
	*peak = s->max;
	*wakeups = s->wakeups;
	s->misfit_avg = div_u64(div64_u64(s->marea * 100, period) + 40, 100);
	s->marea = 0;
	s->area = 0;
	s->last = now;
	s->misfit = !!cpu_rq(cpu)->misfit_task_load;
	s->max = s->nr;
	s->wakeups = 0;
	raw_spin_unlock_irqrestore(&rq->lock, flags);
}

void walt_hyst_nr_prod(int cpu, unsigned int prev, unsigned int nr)
{
	bool dequeue = nr < prev;
	bool nr_trig = prev >= BUSY_NR_RUN && nr < BUSY_NR_RUN;
	u64 now = sched_clock();
	unsigned long util;
	u64 agg = 0, total = 0;
	int i;

	walt_nr_account(cpu, prev, nr);
	util = dequeue ? min_t(u64, div_u64(READ_ONCE(cpu_rq(cpu)->cumulative_runnable_avg),
					     walt_ravg_window >> SCHED_CAPACITY_SHIFT),
			       capacity_orig_of(cpu)) : 0;

	if ((busy_hyst_cpus & BIT(cpu)) &&
	    (nr_trig || util * BUSY_LOAD_FACTOR > capacity_orig_of(cpu)))
		agg = busy_hyst_ns;

	if ((coloc_hyst_cpus & BIT(cpu)) && coloc_active(now) &&
	    (nr_trig || util > capacity_orig_of(cpu) * coloc_busy_pct / 100))
		agg = max_t(u64, agg, coloc_hyst_ns);

	if (dequeue && (util_hyst_cpus & BIT(cpu))) {
		for_each_possible_cpu(i)
			total += walt_hyst_util(i);
		if (total >= util_hyst_thres)
			agg = max_t(u64, agg, util_hyst_ns);
	}

	if (agg)
		WRITE_ONCE(per_cpu(hyst_end, cpu), now + agg);
}

bool walt_lpm_disallowed(int cpu)
{
	return cpumask_test_cpu(cpu, &walt_reserved_mask) ||
		sched_clock() < READ_ONCE(per_cpu(hyst_end, cpu));
}

unsigned int walt_misfit_avg(int cpu)
{
	return per_cpu(walt_nr_stat, cpu).misfit_avg;
}
