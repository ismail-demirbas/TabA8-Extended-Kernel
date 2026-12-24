#include "walt_stats.h"
#include <linux/hrtimer.h>
#include <linux/init.h>
#include <linux/stop_machine.h>

#include "../sched.h"
#include "walt.h"
#include "../tune.h"
#include "walt_lb.h"
#include "walt_smart.h"

#define SMALL_TASK		102
#define BIG_FIRST		6
#define OSC_PERIOD_NS		8000000
#define ENOUGH_IDLE_NS		500000

struct walt_push {
	struct cpu_stop_work work;
	struct task_struct *task;
	int dst;
	bool reserved;
};
static DEFINE_PER_CPU(struct walt_push, walt_push);

static struct hrtimer osc_timer;
static bool osc_on;

static bool is_little(int cpu)
{
	return cpumask_test_cpu(cpu, &min_cap_cpu_mask);
}

static bool higher_cap(int a, int b)
{
	return capacity_orig_of(a) > capacity_orig_of(b);
}

static bool overutilized(int cpu)
{
	return cpu_util_freq(cpu) * capacity_margin >
	       capacity_orig_of(cpu) * 1024;
}

static unsigned long task_demand_util(struct task_struct *p)
{
	return div_u64((u64)p->ravg.demand << SCHED_CAPACITY_SHIFT,
		       walt_ravg_window);
}

static void move_queued(struct rq *src, struct task_struct *p, int dst)
{
	p->on_rq = TASK_ON_RQ_MIGRATING;
	deactivate_task(src, p, DEQUEUE_NOCLOCK);
	set_task_cpu(p, dst);
}

static void attach_queued(int dst, struct task_struct *p)
{
	struct rq *rq = cpu_rq(dst);
	unsigned long flags;

	raw_spin_lock_irqsave(&rq->lock, flags);
	update_rq_clock(rq);
	activate_task(rq, p, ENQUEUE_NOCLOCK);
	p->on_rq = TASK_ON_RQ_QUEUED;
	check_preempt_curr(rq, p, 0);
	raw_spin_unlock_irqrestore(&rq->lock, flags);
}

static int walt_push_stop(void *data)
{
	struct rq *src = data;
	int cpu = cpu_of(src);
	struct walt_push *wp = &per_cpu(walt_push, cpu);
	struct task_struct *p;
	bool moved = false;
	int dst;

	raw_spin_lock_irq(&src->lock);
	p = wp->task;
	dst = wp->dst;
	if (p && cpu == raw_smp_processor_id() && cpu_active(cpu) &&
	    cpu_active(dst) && !cpu_isolated(dst) && task_on_rq_queued(p) &&
	    p->state == TASK_RUNNING && task_cpu(p) == cpu &&
	    p->sched_class == &fair_sched_class &&
	    cpumask_test_cpu(dst, &p->cpus_allowed)) {
		update_rq_clock(src);
		move_queued(src, p, dst);
		moved = true;
	}
	src->active_balance = 0;
	if (wp->reserved) {
		cpumask_clear_cpu(dst, &walt_reserved_mask);
		wp->reserved = false;
	}
	wp->task = NULL;
	raw_spin_unlock(&src->lock);

	if (moved) {
		attach_queued(dst, p);
		walt_stats_migration(dst, true);
	}
	if (p)
		put_task_struct(p);
	local_irq_enable();
	return 0;
}

static void push_running_resv(int src_cpu, int dst, bool reserve)
{
	struct rq *src = cpu_rq(src_cpu);
	struct walt_push *wp = &per_cpu(walt_push, src_cpu);
	struct task_struct *p;
	unsigned long flags;

	raw_spin_lock_irqsave(&src->lock, flags);
	p = src->curr;
	if (src->active_balance || p->sched_class != &fair_sched_class ||
	    !cpumask_test_cpu(dst, &p->cpus_allowed)) {
		raw_spin_unlock_irqrestore(&src->lock, flags);
		return;
	}
	src->active_balance = 1;
	get_task_struct(p);
	wp->task = p;
	wp->dst = dst;
	wp->reserved = reserve;
	if (reserve)
		cpumask_set_cpu(dst, &walt_reserved_mask);
	raw_spin_unlock_irqrestore(&src->lock, flags);

	stop_one_cpu_nowait(src_cpu, walt_push_stop, src, &wp->work);
}

static void push_running(int src_cpu, int dst)
{
	push_running_resv(src_cpu, dst, false);
}

bool walt_lb_can_migrate(struct task_struct *p, int dst_cpu)
{
	WALT_INSTR(lb_can_migrate);
	int src = task_cpu(p);

	if (walt_pipeline_cpu(p) >= 0 && walt_pipeline_cpu(p) != dst_cpu)
		return false;

	if (!higher_cap(src, dst_cpu) && !higher_cap(dst_cpu, src) &&
	    task_demand_util(p) * capacity_margin >
	    capacity_orig_of(dst_cpu) * 1024 &&
	    cpu_rq(src)->nr_giant < 2)
		return false;

	if (walt_pipeline_active() && (p->low_latency & WALT_LL_PIPELINE))
		return false;

	if (higher_cap(src, dst_cpu)) {
		if (p->in_iowait && task_demand_util(p) < SMALL_TASK)
			return false;
		if (walt_task_in_grp(p) &&
		    walt_per_task_boost(p) == TASK_BOOST_STRICT_MAX)
			return false;
	}

	if (higher_cap(src, dst_cpu) && walt_task_in_grp(p) &&
	    walt_skip_min_cpu(p, dst_cpu))
		return false;

	return !cpu_isolated(dst_cpu);
}

static int busiest_similar(const struct cpumask *src)
{
	unsigned long util, max_util = 0;
	int i, busiest = -1;

	for_each_cpu(i, src) {
		struct rq *rq = cpu_rq(i);

		if (!(cpu_isolated(i) && rq->cfs.h_nr_running) &&
		    (rq->nr_running < 2 || !rq->cfs.h_nr_running))
			continue;
		util = cpu_util_freq(i);
		if (util < max_util)
			continue;
		max_util = util;
		busiest = i;
	}
	return busiest;
}

static int busiest_other(int dst_cpu, const struct cpumask *src, bool from_lower,
			 bool newidle, bool *misfit)
{
	unsigned long util, max_util = 0, tot_util = 0, tot_cap = 0;
	unsigned int tot_nr = 0, cpus = 0, big = 0;
	bool idle_dst = newidle || idle_cpu(dst_cpu);
	int i, busiest = -1;

	for_each_cpu(i, src) {
		struct rq *rq = cpu_rq(i);

		if (!cpu_active(i))
			continue;
		util = cpu_util_freq(i);
		cpus++;
		tot_util += util;
		tot_cap += capacity_orig_of(i);
		tot_nr += rq->cfs.h_nr_running;

		if (from_lower) {
			if (rq->active_balance)
				continue;
			if (rq->cfs.h_nr_running < 2 &&
			    (!rq->nr_giant || !idle_dst))
				continue;
		} else {
			if (rq->cfs.h_nr_running < 2)
				continue;
			if (rq->cfs.h_nr_running == 2 &&
			    task_demand_util(READ_ONCE(rq->curr)) < SMALL_TASK)
				continue;
		}
		if (!walt_rotation_enabled() && !overutilized(i))
			continue;
		if (util < max_util)
			continue;
		max_util = util;
		busiest = i;
		big = rq->nr_giant;
	}

	if (!walt_rotation_enabled() && !(from_lower && big) &&
	    (tot_nr <= cpus || tot_util * 1280 < tot_cap * 1024))
		busiest = -1;
	if (from_lower && big && busiest >= 0 && misfit)
		*misfit = true;
	return busiest;
}

static int find_busiest(int dst_cpu, const struct cpumask *src, bool newidle,
			bool *misfit)
{
	int first = cpumask_first(src);

	if (first >= nr_cpu_ids)
		return -1;
	if (higher_cap(dst_cpu, first))
		return busiest_other(dst_cpu, src, true, newidle, misfit);
	if (higher_cap(first, dst_cpu))
		return busiest_other(dst_cpu, src, false, newidle, misfit);
	return busiest_similar(src);
}

int walt_lb_busiest(int dst_cpu, const struct cpumask *group,
		    const struct cpumask *allowed, bool newidle)
{
	WALT_INSTR(lb_busiest);
	cpumask_t src;
	int first = cpumask_first(group);

	if (walt_cpu_high_irqload(dst_cpu))
		return -1;

	cpumask_and(&src, group, allowed);
	if (cpumask_weight(group) == 1 && first < nr_cpu_ids &&
	    !higher_cap(dst_cpu, first) && !higher_cap(first, dst_cpu))
		return cpumask_first(&src) < nr_cpu_ids ? first : -1;

	return find_busiest(dst_cpu, &src, newidle, NULL);
}

static int pull_one(int dst_cpu, int src_cpu)
{
	struct rq *src = cpu_rq(src_cpu);
	struct task_struct *p, *best = NULL;
	bool to_lower = higher_cap(src_cpu, dst_cpu);
	unsigned long flags;
	int visited = 0, pass;

	raw_spin_lock_irqsave(&src->lock, flags);
	for (pass = 0; pass < 2 && !best; pass++) {
		visited = 0;
		list_for_each_entry_reverse(p, &src->cfs_tasks, se.group_node) {
			if (!cpumask_test_cpu(dst_cpu, &p->cpus_allowed) ||
			    task_running(src, p) ||
			    walt_lb_throttled(p, src_cpu, dst_cpu) ||
			    !walt_lb_can_migrate(p, dst_cpu))
				continue;
			if (!pass && to_lower &&
			    (walt_task_in_grp(p) || task_demand_util(p) *
			     capacity_margin > capacity_orig_of(dst_cpu) * 1024))
				continue;
			if (!best || (to_lower ?
			    p->ravg.demand < best->ravg.demand :
			    p->ravg.demand > best->ravg.demand))
				best = p;
			if (++visited > 5)
				break;
		}
	}
	if (best) {
		update_rq_clock(src);
		move_queued(src, best, dst_cpu);
	}
	raw_spin_unlock_irqrestore(&src->lock, flags);

	if (best) {
		attach_queued(dst_cpu, best);
		walt_stats_migration(dst_cpu, false);
		return 1;
	}

	if ((higher_cap(dst_cpu, src_cpu) && src->misfit_task_load) ||
	    (!higher_cap(dst_cpu, src_cpu) && !higher_cap(src_cpu, dst_cpu) &&
	     cpu_isolated(src_cpu)))
		push_running(src_cpu, dst_cpu);
	return 0;
}

int walt_lb_newidle(struct rq *this_rq)
{
	WALT_INSTR(lb_newidle);
	int cpu = cpu_of(this_rq), busy, i;
	bool enough = this_rq->avg_idle > ENOUGH_IDLE_NS;
	bool misfit = false;
	cpumask_t cluster[2];

	if (!cpu_active(cpu) || cpu_isolated(cpu) || walt_cpu_high_irqload(cpu) ||
	    cpumask_test_cpu(cpu, &walt_reserved_mask) ||
	    cpumask_test_cpu(cpu, &walt_partial_mask))
		return 0;

	if (!READ_ONCE(this_rq->rd->overload) ||
	    (atomic_read(&this_rq->nr_iowait) && !enough))
		return 0;

	cpumask_and(&cluster[0], cpu_online_mask, &min_cap_cpu_mask);
	cpumask_andnot(&cluster[1], cpu_online_mask, &min_cap_cpu_mask);
	if (!is_little(cpu))
		swap(cluster[0], cluster[1]);

	for (i = 0; i < 2; i++) {
		cpumask_clear_cpu(cpu, &cluster[i]);
		busy = find_busiest(cpu, &cluster[i], true, &misfit);
		if (busy < 0)
			continue;
		if (!enough && (higher_cap(busy, cpu) ||
				(higher_cap(cpu, busy) && !misfit)))
			continue;
		if (this_rq->nr_running)
			break;
		return pull_one(cpu, busy);
	}
	return 0;
}

bool walt_lb_need_kick(struct rq *rq)
{
	WALT_INSTR(lb_need_kick);
	return rq->nr_running >= 2 && overutilized(cpu_of(rq));
}

int walt_lb_find_ilb(const struct cpumask *idle)
{
	unsigned long util = 0, cap = 0;
	bool isolated = false;
	int cpu, self = smp_processor_id();

	for_each_cpu_and(cpu, idle, &min_cap_cpu_mask)
		if (cpu != self && !cpu_isolated(cpu) && idle_cpu(cpu))
			return cpu;

	for_each_cpu(cpu, &min_cap_cpu_mask) {
		isolated |= cpu_isolated(cpu);
		util += cpu_util_freq(cpu);
		cap += capacity_orig_of(cpu);
		if (cpu != self && !cpu_isolated(cpu) && cpu_online(cpu) &&
		    idle_cpu(cpu))
			return cpu;
	}

	if (!isolated && cap * 80 < util * 100)
		for_each_online_cpu(cpu)
			if (!is_little(cpu) && cpu != self &&
			    !cpu_isolated(cpu) && idle_cpu(cpu))
				return cpu;

	return nr_cpu_ids;
}

static void walt_lb_tick_misfit(struct rq *rq)
{
	struct task_struct *p = rq->curr;
	int cpu = cpu_of(rq), dst;

	if (walt_disabled || walt_quiet_state || !rq->misfit_task_load ||
	    walt_rotation_enabled() ||
	    p->sched_class != &fair_sched_class ||
	    p->state != TASK_RUNNING || p->nr_cpus_allowed == 1)
		return;

	rcu_read_lock();
	dst = walt_eas_cpu(p, cpu, cpu, 0);
	rcu_read_unlock();

	if (dst < 0 || !idle_cpu(dst) || !higher_cap(dst, cpu) ||
	    cpu_isolated(dst))
		return;

	push_running(cpu, dst);
}

#define STORAGE_BOOST_TYPE	4
#define STORAGE_BALANCE_NS	3000000ULL

unsigned int sysctl_sched_enforce_high_irq_cpus;

static bool storage_ignore_cpu(int cpu, struct cpumask *avoid)
{
	return !cpu_active(cpu) || cpu_isolated(cpu) ||
	       walt_cpu_high_irqload(cpu) ||
	       cpumask_test_cpu(cpu, &walt_reserved_mask) ||
	       cpu_rq(cpu)->active_balance || cpumask_test_cpu(cpu, avoid);
}

static int storage_find_dst(int src_cpu, struct cpumask *avoid)
{
	unsigned long util, min_util = ULONG_MAX;
	int cpu, best = -1;

	for_each_online_cpu(cpu) {
		if (cpu == src_cpu || storage_ignore_cpu(cpu, avoid))
			continue;

		util = cpu_util_freq(cpu);
		if (util < min_util) {
			min_util = util;
			best = cpu;
		}
	}

	return best;
}

static bool storage_move_task(int src_cpu, int dst_cpu, struct cpumask *avoid)
{
	struct rq *src = cpu_rq(src_cpu);
	struct task_struct *p, *target = NULL;
	unsigned long flags, util, max_util = 0;
	int visited = 0;

	raw_spin_lock_irqsave(&src->lock, flags);
	if (src->active_balance)
		goto unlock;

	list_for_each_entry_reverse(p, &src->cfs_tasks, se.group_node) {
		if (p->state != TASK_RUNNING ||
		    !cpumask_test_cpu(dst_cpu, &p->cpus_allowed))
			continue;

		util = task_demand_util(p);
		if (util > max_util) {
			max_util = util;
			target = p;
		}

		if (++visited > 10)
			break;
	}

	if (!target)
		goto unlock;

	cpumask_set_cpu(dst_cpu, avoid);

	if (task_running(src, target)) {
		raw_spin_unlock_irqrestore(&src->lock, flags);
		push_running_resv(src_cpu, dst_cpu, true);
		wake_up_if_idle(dst_cpu);
		return true;
	}

	update_rq_clock(src);
	move_queued(src, target, dst_cpu);
	raw_spin_unlock(&src->lock);
	attach_queued(dst_cpu, target);
	local_irq_restore(flags);
	return true;

unlock:
	raw_spin_unlock_irqrestore(&src->lock, flags);
	return false;
}

static bool move_storage_load(struct rq *rq)
{
	unsigned long mask = READ_ONCE(sysctl_sched_enforce_high_irq_cpus);
	static u64 next_balance;
	cpumask_t avoid = CPU_MASK_NONE;
	bool done = false;
	int cpu, dst;

	if (rq->clock < next_balance)
		return false;

	next_balance = rq->clock + STORAGE_BALANCE_NS;

	for_each_online_cpu(cpu) {
		if (!(mask & BIT(cpu)) ||
		    cpumask_test_cpu(cpu, &walt_reserved_mask) ||
		    cpu_rq(cpu)->active_balance)
			continue;

		dst = storage_find_dst(cpu, &avoid);
		if (dst >= 0)
			done |= storage_move_task(cpu, dst, &avoid);
	}

	return done;
}

void walt_lb_tick(struct rq *rq)
{
	WALT_INSTR(lb_tick);
	int cpu = cpu_of(rq), dst;
	bool storage_moved = false;

	if (!walt_quiet_state &&
	    READ_ONCE(sysctl_sched_boost) == STORAGE_BOOST_TYPE) {
		if (!cpu)
			storage_moved = move_storage_load(rq);
		else if (READ_ONCE(sysctl_sched_enforce_high_irq_cpus) & BIT(cpu))
			return;
	}

	dst = walt_pipeline_cpu(rq->curr);
	if (dst >= 0 && dst != cpu && cpu_online(dst) && !cpu_isolated(dst) &&
	    idle_cpu(dst)) {
		push_running(cpu, dst);
		return;
	}

	if (!storage_moved)
		walt_lb_tick_misfit(rq);
}

static enum hrtimer_restart osc_fire(struct hrtimer *t)
{
	int cpu, busy = -1, idle = -1, nr_busy = 0;

	if (!READ_ONCE(osc_on))
		return HRTIMER_NORESTART;

	for_each_online_cpu(cpu) {
		if (is_little(cpu) || cpu_isolated(cpu))
			continue;
		if (idle_cpu(cpu)) {
			idle = cpu;
		} else {
			busy = cpu;
			nr_busy++;
		}
	}
	if (nr_busy == 1 && idle >= 0)
		push_running(busy, idle);

	hrtimer_forward_now(t, ns_to_ktime(OSC_PERIOD_NS));
	return HRTIMER_RESTART;
}

void walt_lb_oscillate(bool on)
{
	if (on == READ_ONCE(osc_on))
		return;
	WRITE_ONCE(osc_on, on);
	if (on)
		hrtimer_start(&osc_timer, ns_to_ktime(OSC_PERIOD_NS),
			      HRTIMER_MODE_REL);
	else
		hrtimer_cancel(&osc_timer);
}

static int __init walt_lb_init(void)
{
	hrtimer_init(&osc_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	osc_timer.function = osc_fire;
	return 0;
}
early_initcall(walt_lb_init);
