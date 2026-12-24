#include "walt_stats.h"
#include <linux/sched/sysctl.h>
/*
 * CPUFreq governor based on scheduler-provided CPU utilization data.
 *
 * Copyright (C) 2016, Intel Corporation
 * Author: Rafael J. Wysocki <rafael.j.wysocki@intel.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/cpufreq.h>
#include <linux/kthread.h>
#include <uapi/linux/sched/types.h>
#include <linux/slab.h>
#include <trace/events/power.h>
#include <linux/interrupt.h>
#include <linux/moduleparam.h>

#include "../sched.h"
#include "walt.h"

extern struct cpumask walt_partial_mask;

#define MIN_CAP_CPUMASK_FREQ_MARGIN 50
#define OTHER_CPUMASK_FREQ_MARGIN 30

unsigned long cpu_util_freq(int cpu);
unsigned long boosted_cpu_util(int cpu, unsigned long other_util);
unsigned long capacity_curr_of(int cpu);

#define WALT_MAX_ZONES	16

struct waltgov_tunables {
	struct gov_attr_set attr_set;
	unsigned int cpu;
	unsigned int up_rate_limit_us;
	unsigned int down_rate_limit_us;
	unsigned int timer_slack_val_us;
	int freq_margin;
	unsigned int hispeed_load;
	unsigned int hispeed_freq;
	unsigned int adaptive_level_1;
	unsigned int adaptive_low_freq;
	unsigned int adaptive_high_freq;
	unsigned int adaptive_level_1_kernel;
	unsigned int adaptive_low_freq_kernel;
	unsigned int adaptive_high_freq_kernel;
	unsigned int pl;
	unsigned int ed_boost;
	unsigned int rtg_boost_freq;
	unsigned int boost;
	unsigned int hispeed_cond_freq;
	unsigned int nr_zones;
	unsigned int zone_freq[WALT_MAX_ZONES];
	unsigned int zone_pct[WALT_MAX_ZONES];
};

struct waltgov_policy {
	unsigned long reasons;
	struct cpufreq_policy *policy;

	struct waltgov_tunables *tunables;
	struct list_head tunables_hook;

	raw_spinlock_t update_lock;  /* For shared policies */
	u64 last_freq_update_time;
	u64 commit_time;
	s64 min_rate_limit_ns;
	s64 up_rate_delay_ns;
	s64 down_rate_delay_ns;
	unsigned int next_freq;
	unsigned int cached_raw_freq;
	struct timer_list freq_margin_timer;
	struct timer_list slack_timer;
	bool slack_timer_flag;
	struct hrtimer performance_htimer;
	/* The next fields are only needed if fast switch cannot be used. */
	struct irq_work irq_work;
	struct kthread_work work;
	struct mutex work_lock;
	struct kthread_worker worker;
	struct task_struct *thread;
	struct task_struct *performance_thread;
	bool work_in_progress;

	bool need_freq_update;
	spinlock_t commit_lock;
};

struct waltgov_cpu {
	struct update_util_data update_util;
	struct waltgov_policy *sg_policy;
	unsigned int cpu;

	bool iowait_boost_pending;
	unsigned int iowait_boost;
	unsigned int iowait_boost_max;
	u64 last_update;

	/* The fields below are only needed when sharing a policy. */
	unsigned long util;
	unsigned long max;
	unsigned int flags;

	/* The field below is for single-CPU policies only. */
#ifdef CONFIG_NO_HZ_COMMON
	unsigned long saved_idle_calls;
#endif
};

static DEFINE_PER_CPU(struct waltgov_cpu, waltgov_cpu);
static bool slack_timer_setup;

/************************ Governor internals ***********************/

static bool waltgov_should_update_freq(struct waltgov_policy *sg_policy, u64 time,
				     bool *time_limit)
{
	s64 delta_ns;

	if (unlikely(!sg_policy->min_rate_limit_ns && sg_policy->tunables)) {
		unsigned int cpu = sg_policy->policy->cpu;
		if (cpu >= 6) {
			sg_policy->up_rate_delay_ns = 100LL * NSEC_PER_USEC;
			sg_policy->down_rate_delay_ns = 1000LL * NSEC_PER_USEC;
			sg_policy->tunables->up_rate_limit_us = 100;
			sg_policy->tunables->down_rate_limit_us = 1000;
		} else if (cpu < 6) {
			sg_policy->up_rate_delay_ns = 100LL * NSEC_PER_USEC;
			sg_policy->down_rate_delay_ns = 2000LL * NSEC_PER_USEC;
			sg_policy->tunables->up_rate_limit_us = 100;
			sg_policy->tunables->down_rate_limit_us = 2000;
		}
		sg_policy->min_rate_limit_ns = min(sg_policy->up_rate_delay_ns,
						   sg_policy->down_rate_delay_ns);
	}
	/*
	 * Since cpufreq_update_util() is called with rq->lock held for
	 * the @target_cpu, our per-cpu data is fully serialized.
	 *
	 * However, drivers cannot in general deal with cross-cpu
	 * requests, so while get_next_freq() will work, our
	 * waltgov_update_commit() call may not for the fast switching platforms.
	 *
	 * Hence stop here for remote requests if they aren't supported
	 * by the hardware, as calculating the frequency is pointless if
	 * we cannot in fact act on it.
	 *
	 * For the slow switching platforms, the kthread is always scheduled on
	 * the right set of CPUs and any CPU can find the next frequency and
	 * schedule the kthread.
	 */
	if (sg_policy->policy->fast_switch_enabled &&
	    !cpufreq_can_do_remote_dvfs(sg_policy->policy))
		return false;

	if (sg_policy->work_in_progress)
		return false;

	if (unlikely(sg_policy->need_freq_update)) {
		sg_policy->need_freq_update = false;
		/*
		 * This happens when limits change, so forget the previous
		 * next_freq value and force an update.
		 */
		sg_policy->next_freq = UINT_MAX;
		return true;
	}

	/* No need to recalculate next freq for min_rate_limit_us
	 * at least. However we might still decide to further rate
	 * limit once frequency change direction is decided, according
	 * to the separate rate limits.
	 */

	delta_ns = time - sg_policy->last_freq_update_time;
	if (delta_ns >= sg_policy->min_rate_limit_ns)
		return true;
	else if (time_limit)
		*time_limit = true;

	return false;
}

static bool waltgov_up_down_rate_limit(struct waltgov_policy *sg_policy, u64 time,
				     unsigned int next_freq)
{
	s64 delta_ns;

	delta_ns = time - sg_policy->last_freq_update_time;

	if (next_freq > sg_policy->next_freq &&
	    delta_ns < sg_policy->up_rate_delay_ns)
			return true;

	if (next_freq < sg_policy->next_freq &&
	    delta_ns < sg_policy->down_rate_delay_ns)
			return true;

	return false;
}

static void waltgov_slack_timer_setup(struct waltgov_policy *sg_policy,
				    unsigned int next_freq)
{
	struct cpufreq_policy *policy = sg_policy->policy;

	if (!slack_timer_setup)
		return;

	if (next_freq > policy->min) {
		unsigned int slack_us;

		slack_us = sg_policy->tunables->timer_slack_val_us;
		mod_timer(&sg_policy->slack_timer,
				 jiffies + usecs_to_jiffies(slack_us));
	} else
		del_timer(&sg_policy->slack_timer);
}

static void waltgov_update_commit(struct waltgov_policy *sg_policy, u64 time,
				unsigned int next_freq)
{
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned long flags;
	struct update_util_data *data;

	if (waltgov_up_down_rate_limit(sg_policy, time, next_freq)) {
		/* Reset cached freq as next_freq isn't changed */
		sg_policy->cached_raw_freq = UINT_MAX;
		return;
	}

	waltgov_slack_timer_setup(sg_policy, next_freq);

	if (sg_policy->next_freq == next_freq)
		return;

	spin_lock_irqsave(&sg_policy->commit_lock, flags);
	data = rcu_dereference_sched(*per_cpu_ptr(&cpufreq_update_util_data, smp_processor_id()));
	if (!data)
		goto unlock;

	sg_policy->commit_time = time;
	walt_stats_reason(!cpumask_test_cpu(cpumask_first(policy->cpus),
					    &min_cap_cpu_mask), sg_policy->reasons);

	if (policy->fast_switch_enabled) {
		next_freq = cpufreq_driver_fast_switch(policy, next_freq);
		if (!next_freq)
			goto unlock;

		policy->cur = next_freq;
		walt_stats_freq(policy);
		trace_cpu_frequency(next_freq, smp_processor_id());
	} else {
		sg_policy->work_in_progress = true;
		irq_work_queue(&sg_policy->irq_work);
	}
unlock:
	spin_unlock_irqrestore(&sg_policy->commit_lock, flags);
}

/**
 * get_next_freq - Compute a new frequency for a given cpufreq policy.
 * @sg_policy: schedutil policy object to compute the new frequency for.
 * @util: Current CPU utilization.
 * @max: CPU capacity.
 *
 * If the utilization is frequency-invariant, choose the new frequency to be
 * proportional to it, that is
 *
 * next_freq = C * max_freq * util / max
 *
 * Otherwise, approximate the would-be frequency-invariant utilization by
 * util_raw * (curr_freq / max_freq) which leads to
 *
 * next_freq = C * curr_freq * util_raw / max
 *
 * Take C = 1.25 for the frequency tipping point at (util / max) = 0.8.
 *
 * The lowest driver-supported frequency which is equal or greater than the raw
 * next_freq (as calculated above) is returned, subject to policy min/max and
 * cpufreq driver limitations.
 */
static unsigned int sched_user_hint;
static unsigned long sched_user_hint_reset;
static unsigned int sched_conservative_pl;
static unsigned int sched_freq_aggr;
static unsigned int topapp_weight_pct = 100;

static int waltgov_user_hint_set(const char *val, const struct kernel_param *kp)
{
	unsigned int hint;
	int ret = kstrtouint(val, 0, &hint);

	if (ret)
		return ret;
	if (hint > 1000)
		return -EINVAL;

	WRITE_ONCE(sched_user_hint_reset, jiffies + HZ);
	WRITE_ONCE(sched_user_hint, hint);
	return 0;
}

static const struct kernel_param_ops waltgov_user_hint_ops = {
	.set = waltgov_user_hint_set,
	.get = param_get_uint,
};

module_param_cb(sched_user_hint, &waltgov_user_hint_ops, &sched_user_hint, 0644);
module_param(sched_conservative_pl, uint, 0644);
module_param(sched_freq_aggr, uint, 0644);
module_param(topapp_weight_pct, uint, 0644);

static unsigned int waltgov_map_freq(struct waltgov_policy *wg_policy,
				     unsigned int base, u64 util,
				     unsigned long cap)
{
	struct waltgov_tunables *tunables = wg_policy->tunables;
	unsigned int fmax = wg_policy->policy->cpuinfo.max_freq;
	int margin = READ_ONCE(tunables->freq_margin);
	unsigned int nr = min_t(unsigned int, READ_ONCE(tunables->nr_zones),
				WALT_MAX_ZONES);
	u64 factor;
	unsigned int i;

	if (margin > -100 && margin < 100)
		factor = (int)base + (int)base * margin / 100;
	else
		factor = base + (base >> 2);

	for (i = 0; i < nr; i++) {
		if (util <= div_u64((u64)tunables->zone_freq[i] * cap, fmax)) {
			factor = div_u64((u64)base * 100,
					 max(tunables->zone_pct[i], 1U));
			break;
		}
	}

	return div64_u64(factor * util, cap);
}

unsigned int sysctl_sched_asym_cap_sibling_mask;

static unsigned int load_sync_enable;
module_param(load_sync_enable, uint, 0644);
static unsigned int freq_cap_little = UINT_MAX;
module_param(freq_cap_little, uint, 0644);
static unsigned int freq_cap_big = UINT_MAX;
module_param(freq_cap_big, uint, 0644);
bool walt_pipeline_active(void);

static unsigned int walt_load_sync(struct waltgov_policy *wg_policy,
				   unsigned int freq)
{
	unsigned int first = cpumask_first(wg_policy->policy->cpus);
	unsigned int fmax = wg_policy->policy->cpuinfo.max_freq;
	unsigned long cap = arch_scale_cpu_capacity(NULL, first);
	bool little = cpumask_test_cpu(first, &min_cap_cpu_mask);
	bool slow = walt_ravg_window >= 16 * NSEC_PER_MSEC;
	u64 other = 0;
	unsigned int pct, cpu;

	if (!load_sync_enable || !walt_pipeline_active())
		return freq;

	for_each_online_cpu(cpu)
		if (cpumask_test_cpu(cpu, &min_cap_cpu_mask) != little)
			other = max_t(u64, other,
				      div_u64(READ_ONCE(cpu_rq(cpu)->prev_runnable_sum),
					      walt_ravg_window >> SCHED_CAPACITY_SHIFT));

	if (!little)
		pct = slow && other <= 400 ? 60 : 100;
	else
		pct = slow ? (other <= 500 ? 70 : 90) : 90;

	other = min_t(u64, div_u64(other * pct, 100), cap);
	return max_t(u64, freq, min_t(u64, waltgov_map_freq(wg_policy, fmax, other, cap), fmax));
}

static unsigned int waltgov_apply_floors(struct waltgov_policy *wg_policy,
					 unsigned int freq)
{
	struct waltgov_tunables *tunables = wg_policy->tunables;
	unsigned int fmax = wg_policy->policy->cpuinfo.max_freq;
	unsigned int boost = READ_ONCE(tunables->boost);
	unsigned int weight = READ_ONCE(topapp_weight_pct);
	unsigned int hint = READ_ONCE(sched_user_hint);
	u64 now = walt_ktime_clock();
	u64 cluster_grp = 0;
	bool ed = false;
	bool state1 = walt_is_state1();
	unsigned long why = 0;
	unsigned int cpu;

	if (hint && time_after(jiffies, READ_ONCE(sched_user_hint_reset))) {
		WRITE_ONCE(sched_user_hint, 0);
		hint = 0;
	}

	for_each_cpu(cpu, wg_policy->policy->cpus) {
		struct rq *rq = cpu_rq(cpu);

		if (now - READ_ONCE(rq->window_start) < 2ULL * walt_ravg_window)
			cluster_grp += READ_ONCE(rq->grp_prev_runnable_sum);
	}

	for_each_cpu(cpu, wg_policy->policy->cpus) {
		struct rq *rq = cpu_rq(cpu);
		struct task_struct *ksd = per_cpu(ksoftirqd, cpu);
		unsigned long cap = arch_scale_cpu_capacity(NULL, cpu);
		unsigned long cap_curr = capacity_curr_of(cpu);
		bool valid = now - READ_ONCE(rq->window_start) <
			     2ULL * walt_ravg_window;
		bool clamped = uclamp_rq_util(rq, SCHED_CAPACITY_SCALE) <
			       SCHED_CAPACITY_SCALE;
		bool halted = state1 && cpumask_test_cpu(cpu, &walt_partial_mask);
		u64 load = valid ? READ_ONCE(rq->prev_runnable_sum) : 0;
		u64 grp = valid ? READ_ONCE(rq->grp_prev_runnable_sum) : 0;
		u64 nl = valid ? READ_ONCE(rq->nt_prev_runnable_sum) : 0;
		u64 util, mapped;

		grp = min(grp, load);
		if (clamped)
			__set_bit(FR_UCLAMP, &why);
		if (halted)
			__set_bit(FR_PARTIAL, &why);
		if (READ_ONCE(sched_freq_aggr) ||
		    READ_ONCE(sysctl_sched_boost) == 1 ||
		    READ_ONCE(sysctl_sched_boost) == 3) {
			load = load - grp + cluster_grp;
			__set_bit(FR_AGR, &why);
		} else if (weight != 100)
			load = load - grp + div_u64(grp * weight, 100);

		if (ksd && ksd->state == TASK_RUNNING && ksd->ravg.demand > load) {
			load = ksd->ravg.demand;
			__set_bit(FR_KSOFTIRQD, &why);
		}

		load = div_u64(load * (100 + boost), 100);
		if (rq->lrb_start) {
			load = div_u64(load * (100 + sysctl_pipeline_busy_boost_pct), 100);
			__set_bit(FR_PIPE, &why);
		}
		nl = div_u64(nl * (100 + boost), 100);

		util = div_u64(load, walt_ravg_window >> SCHED_CAPACITY_SHIFT);
		if (walt_top_task_util(cpu) > util)
			__set_bit(FR_TT, &why);
		util = max_t(u64, util, walt_top_task_util(cpu));

		if (hint && cluster_grp) {
			util = div_u64(util * hint, 100);
			__set_bit(FR_SUH, &why);
			if (hint == 1000)
				freq = fmax;
		}

		if (!halted && !clamped && valid &&
		    util * 100 >= (u64)cap_curr * tunables->hispeed_load &&
		    (u64)cap_curr * fmax >=
		    (u64)tunables->hispeed_cond_freq * cap) {
			freq = max(freq, tunables->hispeed_freq);
			__set_bit(FR_HISPEED, &why);
			if (nl * 100 >= load * 75) {
				freq = fmax;
				__set_bit(FR_NWD, &why);
			}
		}

		util = min_t(u64, util, cap);
		util = uclamp_rq_util(rq, util);
		mapped = waltgov_map_freq(wg_policy, fmax, util, cap);
		freq = max_t(u64, freq, min_t(u64, mapped, fmax));

		if (!halted && !clamped && tunables->rtg_boost_freq > freq &&
		    rq->grp_demand && walt_rtg_active()) {
			freq = tunables->rtg_boost_freq;
			__set_bit(FR_RTG, &why);
		}

		if (!clamped && tunables->pl) {
			util = min_t(u64, rq->pred_runnable_sum, cap);
			util = uclamp_rq_util(rq, util);
			if (READ_ONCE(sched_conservative_pl))
				mapped = div64_u64((u64)fmax * util, cap);
			else
				mapped = waltgov_map_freq(wg_policy, fmax, util, cap);
			if (min_t(u64, mapped, fmax) > freq)
				__set_bit(FR_PL, &why);
			freq = max_t(u64, freq, min_t(u64, mapped, fmax));
		}

		if (rq->ed_active && rq->cfs.nr_running)
			ed = true;
	}

	{
		unsigned long sib = READ_ONCE(sysctl_sched_asym_cap_sibling_mask);
		unsigned int first = cpumask_first(wg_policy->policy->cpus);
		unsigned long cap = arch_scale_cpu_capacity(NULL, first);

		if (!state1 && (sib & BIT(first))) {
			for_each_online_cpu(cpu) {
				u64 other, mapped;

				if (!(sib & BIT(cpu)) ||
				    cpumask_test_cpu(cpu, wg_policy->policy->cpus))
					continue;

				other = cpu_util_freq(cpu);
				if (tunables->pl)
					other = max_t(u64, other, cpu_rq(cpu)->pred_runnable_sum);
				other = min_t(u64, other, cap);
				mapped = waltgov_map_freq(wg_policy, fmax, other, cap);
				freq = max_t(u64, freq, min_t(u64, mapped, fmax));
			}
		}
	}

	freq = walt_load_sync(wg_policy, freq);

	if (READ_ONCE(walt_trailblazer_state)) {
		int cl = !cpumask_test_cpu(cpumask_first(wg_policy->policy->cpus),
					   &min_cap_cpu_mask);

		__set_bit(FR_TB_STATE, &why);
		freq = max(freq, min(sysctl_sched_trailblazer_floor_freq[cl], fmax));
	}

	if (walt_rotation_enabled()) {
		freq = fmax;
		__set_bit(FR_BTR, &why);
	}

	if (ed && tunables->ed_boost) {
		freq += (u64)freq * tunables->ed_boost / 100;
		__set_bit(FR_ED, &why);
	}

	if (max(tunables->adaptive_high_freq, tunables->adaptive_high_freq_kernel) &&
	    !(state1 && cpumask_intersects(wg_policy->policy->cpus, &walt_partial_mask))) {
		if (freq < max(tunables->adaptive_level_1, tunables->adaptive_level_1_kernel)) {
			freq = max(tunables->adaptive_level_1, tunables->adaptive_level_1_kernel);
			__set_bit(FR_AD_LVL1, &why);
		} else if (freq < max(tunables->adaptive_low_freq, tunables->adaptive_low_freq_kernel)) {
			freq = max(tunables->adaptive_low_freq, tunables->adaptive_low_freq_kernel);
			__set_bit(FR_AD_LOW, &why);
		} else if (freq <= max(tunables->adaptive_high_freq, tunables->adaptive_high_freq_kernel)) {
			freq = max(tunables->adaptive_high_freq, tunables->adaptive_high_freq_kernel);
			__set_bit(FR_AD_HIGH, &why);
		}
	}

	freq = min(freq, cpumask_test_cpu(cpumask_first(wg_policy->policy->cpus),
					  &min_cap_cpu_mask) ?
		   READ_ONCE(freq_cap_little) : READ_ONCE(freq_cap_big));

	if (wg_policy->policy->max < fmax)
		__set_bit(FR_SMART, &why);
	wg_policy->reasons = why;

	return freq;
}

static unsigned int get_next_freq(struct waltgov_policy *sg_policy,
				  unsigned long util, unsigned long max, bool flag)
{
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned int freq = arch_scale_freq_invariant() ?
				policy->cpuinfo.max_freq : policy->cur;

	freq = waltgov_map_freq(sg_policy, freq, util, max);
	freq = waltgov_apply_floors(sg_policy, freq);

	if (freq == sg_policy->cached_raw_freq && sg_policy->next_freq != UINT_MAX)
		return sg_policy->next_freq;
	if (flag)
		sg_policy->cached_raw_freq = freq;
	return cpufreq_driver_resolve_freq(policy, freq);
}

static unsigned long waltgov_get_util(unsigned long *max, int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	unsigned long max_cap, irq, util;

	*max = max_cap = arch_scale_cpu_capacity(NULL, cpu);

#ifdef CONFIG_SCHED_WALT
	if (!walt_disabled && sysctl_sched_use_walt_cpu_util) {
		util = cpu_util_freq(cpu);
		util = boosted_cpu_util(cpu, util);
		util = uclamp_rq_util(rq, util);

		return min(util, max_cap);
	}
#endif
	/*
	 * Early check to see if IRQ/steal time saturates the CPU, can be
	 * because of inaccuracies in how we track these -- see
	 * update_irq_load_avg().
	 */
	irq = cpu_util_irq(rq);
	if (unlikely(irq >= max_cap))
		return max_cap;

	/*
	 * Because the time spend on RT/DL tasks is visible as 'lost' time to
	 * CFS tasks and we use the same metric to track the effective
	 * utilization (PELT windows are synchronized) we can directly add them
	 * to obtain the CPU's actual utilization.
	 *
	 * Check if the CFS+RT sum is saturated (ie. no idle time) such that
	 * we select f_max when there is no idle time.
	 */
	util = cpu_util_freq(cpu);
	util += sched_get_rt_rq_util(cpu);
	if (util >= max_cap)
		return max_cap;

	/*
	 * There is still idle time; further improve the number by using the
	 * irq metric. Because IRQ/steal time is hidden from the task clock we
	 * need to scale the task numbers:
	 *
	 *               1 - irq
	 *    U' = irq + ------- * U
	 *                 max
	 */
	util = scale_irq_capacity(util, irq, max_cap);
	util += irq;

	util = boosted_cpu_util(cpu, util);
	util = uclamp_rq_util(rq, util);

	return min(util, max_cap);
}

static void waltgov_set_iowait_boost(struct waltgov_cpu *sg_cpu, u64 time,
				   unsigned int flags)
{
	if (flags & SCHED_CPUFREQ_IOWAIT) {
		if (sg_cpu->iowait_boost_pending)
			return;

		sg_cpu->iowait_boost_pending = true;

		if (sg_cpu->iowait_boost) {
			sg_cpu->iowait_boost <<= 1;
			if (sg_cpu->iowait_boost > sg_cpu->iowait_boost_max)
				sg_cpu->iowait_boost = sg_cpu->iowait_boost_max;
		} else {
			sg_cpu->iowait_boost = sg_cpu->sg_policy->policy->min;
		}
	} else if (sg_cpu->iowait_boost) {
		s64 delta_ns = time - sg_cpu->last_update;

		/* Clear iowait_boost if the CPU apprears to have been idle. */
		if (delta_ns > TICK_NSEC) {
			sg_cpu->iowait_boost = 0;
			sg_cpu->iowait_boost_pending = false;
		}
	}
}

static void waltgov_iowait_boost(struct waltgov_cpu *sg_cpu, unsigned long *util,
			       unsigned long *max)
{
	unsigned int boost_util, boost_max;
	unsigned long boost;

	if (!sg_cpu->iowait_boost)
		return;

	if (sg_cpu->iowait_boost_pending) {
		sg_cpu->iowait_boost_pending = false;
	} else {
		sg_cpu->iowait_boost >>= 1;
		if (sg_cpu->iowait_boost < sg_cpu->sg_policy->policy->min) {
			sg_cpu->iowait_boost = 0;
			return;
		}
	}

	boost_util = sg_cpu->iowait_boost;
	boost_max = sg_cpu->iowait_boost_max;

	boost = div_u64((u64)boost_util * *max, boost_max);
	boost = uclamp_rq_util(cpu_rq(sg_cpu->cpu), boost);
	if (*util < boost)
		*util = boost;
}

#ifdef CONFIG_NO_HZ_COMMON
static bool waltgov_cpu_is_busy(struct waltgov_cpu *sg_cpu)
{
	unsigned long idle_calls = tick_nohz_get_idle_calls_cpu(sg_cpu->cpu);
	bool ret = idle_calls == sg_cpu->saved_idle_calls;
	ret = false;
	sg_cpu->saved_idle_calls = idle_calls;
	return ret;
}
#else
static inline bool waltgov_cpu_is_busy(struct waltgov_cpu *sg_cpu) { return false; }
#endif /* CONFIG_NO_HZ_COMMON */

static int waltgov_performance_htimer_cancel(struct waltgov_policy *sg_policy)
{
	return hrtimer_try_to_cancel(&sg_policy->performance_htimer);
}

static void waltgov_performance_htimer_start(struct waltgov_policy *sg_policy,
					   u64 time)
{
	s64 delta_ns = time - sg_policy->last_freq_update_time;
	s64 expires_ns = sg_policy->min_rate_limit_ns - delta_ns;

	if (expires_ns > 0 && !hrtimer_active(&sg_policy->performance_htimer)) {
		ktime_t expires_ktime = ns_to_ktime(expires_ns);

		hrtimer_start(&sg_policy->performance_htimer, expires_ktime,
			      HRTIMER_MODE_REL_PINNED);
	}
}

static void waltgov_update_single(struct update_util_data *hook, u64 time,
				unsigned int flags)
{
	WALT_INSTR(update_single);
	struct waltgov_cpu *sg_cpu = container_of(hook, struct waltgov_cpu, update_util);
	struct waltgov_policy *sg_policy = sg_cpu->sg_policy;
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned long util, max;
	unsigned int next_f;
	bool busy;

	util = waltgov_get_util(&max, sg_cpu->cpu);

	raw_spin_lock(&sg_policy->update_lock);

	sg_cpu->util = util;
	sg_cpu->max = max;
	sg_cpu->flags = flags;

	waltgov_set_iowait_boost(sg_cpu, time, flags);
	sg_cpu->last_update = time;

	if (!waltgov_should_update_freq(sg_policy, time, NULL)) {
		waltgov_performance_htimer_start(sg_policy, time);
		goto unlock;
	}

	waltgov_performance_htimer_cancel(sg_policy);

	busy = waltgov_cpu_is_busy(sg_cpu);

	if (flags & SCHED_CPUFREQ_DL) {
		next_f = policy->cpuinfo.max_freq;
	} else {
		waltgov_iowait_boost(sg_cpu, &util, &max);
		next_f = get_next_freq(sg_policy, util, max, false);
		/*
		 * Do not reduce the frequency if the CPU has not been idle
		 * recently, as the reduction is likely to be premature then.
		 */
		if (busy && next_f < sg_policy->next_freq &&
		    sg_policy->next_freq != UINT_MAX) {
			next_f = sg_policy->next_freq;

			/* Reset cached freq as next_freq has changed */
			sg_policy->cached_raw_freq = UINT_MAX;
		}
	}

	waltgov_update_commit(sg_policy, time, next_f);

unlock:
	raw_spin_unlock(&sg_policy->update_lock);
}

static unsigned int waltgov_next_freq_policy(struct waltgov_policy *sg_policy)
{
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned long util = 0, max = 1;
	unsigned int j;

	for_each_cpu(j, policy->cpus) {
		struct waltgov_cpu *j_sg_cpu = &per_cpu(waltgov_cpu, j);
		unsigned long j_util, j_max;

		if (j_sg_cpu->flags & SCHED_CPUFREQ_DL)
			return policy->cpuinfo.max_freq;

		j_util = j_sg_cpu->util;
		j_max = j_sg_cpu->max;
		if (j_util * max > j_max * util) {
			util = j_util;
			max = j_max;
		}

		waltgov_iowait_boost(j_sg_cpu, &util, &max);
	}

	return get_next_freq(sg_policy, util, max, true);
}
static unsigned int waltgov_next_freq_shared(struct waltgov_cpu *sg_cpu, u64 time)
{
	struct waltgov_policy *sg_policy = sg_cpu->sg_policy;
	struct cpufreq_policy *policy = sg_policy->policy;
	unsigned long util = 0, max = 1;
	unsigned int j;

	for_each_cpu(j, policy->cpus) {
		struct waltgov_cpu *j_sg_cpu = &per_cpu(waltgov_cpu, j);
		unsigned long j_util, j_max;
		s64 delta_ns;

		/*
		 * If the CPU utilization was last updated before the previous
		 * frequency update and the time elapsed between the last update
		 * of the CPU utilization and the last frequency update is long
		 * enough, don't take the CPU into account as it probably is
		 * idle now (and clear iowait_boost for it).
		 */
		delta_ns = time - j_sg_cpu->last_update;
		if (delta_ns > TICK_NSEC) {
			j_sg_cpu->iowait_boost = 0;
			j_sg_cpu->iowait_boost_pending = false;
		}
		if (j_sg_cpu->flags & SCHED_CPUFREQ_DL)
			return policy->cpuinfo.max_freq;

		j_util = j_sg_cpu->util;
		j_max = j_sg_cpu->max;
		if (j_util * max > j_max * util) {
			util = j_util;
			max = j_max;
		}

		waltgov_iowait_boost(j_sg_cpu, &util, &max);
	}

	return get_next_freq(sg_policy, util, max, false);
}

static void waltgov_update_shared(struct update_util_data *hook, u64 time,
				unsigned int flags)
{
	WALT_INSTR(update_shared);
	struct waltgov_cpu *sg_cpu = container_of(hook, struct waltgov_cpu, update_util);
	struct waltgov_policy *sg_policy = sg_cpu->sg_policy;
	unsigned long util, max;
	unsigned int next_f;
	bool within_limit = false;

	util = waltgov_get_util(&max, sg_cpu->cpu);

	raw_spin_lock(&sg_policy->update_lock);

	sg_cpu->util = util;
	sg_cpu->max = max;
	sg_cpu->flags = flags;

	waltgov_set_iowait_boost(sg_cpu, time, flags);
	sg_cpu->last_update = time;

	if (waltgov_should_update_freq(sg_policy, time, &within_limit)) {
		if (flags & SCHED_CPUFREQ_DL)
			next_f = sg_policy->policy->cpuinfo.max_freq;
		else
			next_f = waltgov_next_freq_shared(sg_cpu, time);

		waltgov_performance_htimer_cancel(sg_policy);

		waltgov_update_commit(sg_policy, time, next_f);
	} else if (within_limit) {
		waltgov_performance_htimer_start(sg_policy, time);
	}

	raw_spin_unlock(&sg_policy->update_lock);
}

static void waltgov_work(struct kthread_work *work)
{
	struct waltgov_policy *sg_policy = container_of(work, struct waltgov_policy, work);
	unsigned int next_freq;

	mutex_lock(&sg_policy->work_lock);

	next_freq = waltgov_next_freq_policy(sg_policy);
	if (sg_policy->next_freq != next_freq || sg_policy->slack_timer_flag) {
		if (!sg_policy->slack_timer_flag)
			sg_policy->next_freq = next_freq;
		else
			sg_policy->slack_timer_flag = false;
		sg_policy->last_freq_update_time = sg_policy->commit_time;
		__cpufreq_driver_target(sg_policy->policy, sg_policy->next_freq,
					CPUFREQ_RELATION_L);
	}

	mutex_unlock(&sg_policy->work_lock);

	sg_policy->work_in_progress = false;
}

static void waltgov_irq_work(struct irq_work *irq_work)
{
	struct waltgov_policy *sg_policy;

	sg_policy = container_of(irq_work, struct waltgov_policy, irq_work);

	/*
	 * For RT and deadline tasks, the schedutil governor shoots the
	 * frequency to maximum. Special care must be taken to ensure that this
	 * kthread doesn't result in the same behavior.
	 *
	 * This is (mostly) guaranteed by the work_in_progress flag. The flag is
	 * updated only at the end of the waltgov_work() function and before that
	 * the schedutil governor rejects all other frequency scaling requests.
	 *
	 * There is a very rare case though, where the RT thread yields right
	 * after the work_in_progress flag is cleared. The effects of that are
	 * neglected for now.
	 */
	kthread_queue_work(&sg_policy->worker, &sg_policy->work);
}

/************************** sysfs interface ************************/

static struct waltgov_tunables *global_tunables;
static DEFINE_MUTEX(global_tunables_lock);

static inline struct waltgov_tunables *to_waltgov_tunables(struct gov_attr_set *attr_set)
{
	return container_of(attr_set, struct waltgov_tunables, attr_set);
}

static DEFINE_MUTEX(min_rate_lock);

static void update_min_rate_limit_ns(struct waltgov_policy *sg_policy)
{
	mutex_lock(&min_rate_lock);
	sg_policy->min_rate_limit_ns = min(sg_policy->up_rate_delay_ns,
					   sg_policy->down_rate_delay_ns);
	mutex_unlock(&min_rate_lock);
}

static ssize_t up_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);

	return sprintf(buf, "%u\n", tunables->up_rate_limit_us);
}

static ssize_t down_rate_limit_us_show(struct gov_attr_set *attr_set, char *buf)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);

	return sprintf(buf, "%u\n", tunables->down_rate_limit_us);
}

static ssize_t timer_slack_val_us_show(struct gov_attr_set *attr_set, char *buf)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);

	return sprintf(buf, "%u\n", tunables->timer_slack_val_us);
}

static ssize_t freq_margin_show(struct gov_attr_set *attr_set, char *buf)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);

	return sprintf(buf, "%d\n", tunables->freq_margin);
}

static ssize_t up_rate_limit_us_store(struct gov_attr_set *attr_set,
				      const char *buf, size_t count)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);
	struct waltgov_policy *sg_policy;
	unsigned int rate_limit_us;

	if (kstrtouint(buf, 10, &rate_limit_us))
		return -EINVAL;

	tunables->up_rate_limit_us = rate_limit_us;

	list_for_each_entry(sg_policy, &attr_set->policy_list, tunables_hook) {
		sg_policy->up_rate_delay_ns = rate_limit_us * NSEC_PER_USEC;
		update_min_rate_limit_ns(sg_policy);
	}

	return count;
}

static ssize_t down_rate_limit_us_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);
	struct waltgov_policy *sg_policy;
	unsigned int rate_limit_us;

	if (kstrtouint(buf, 10, &rate_limit_us))
		return -EINVAL;

	tunables->down_rate_limit_us = rate_limit_us;
	if (slack_timer_setup)
		tunables->timer_slack_val_us = TICK_NSEC / NSEC_PER_USEC +
			tunables->down_rate_limit_us;

	list_for_each_entry(sg_policy, &attr_set->policy_list, tunables_hook) {
		sg_policy->down_rate_delay_ns = rate_limit_us * NSEC_PER_USEC;
		update_min_rate_limit_ns(sg_policy);
	}

	return count;
}

static ssize_t timer_slack_val_us_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);
	unsigned int timer_slack_val_us;

	if (!slack_timer_setup)
		return -EINVAL;

	if (kstrtouint(buf, 10, &timer_slack_val_us))
		return -EINVAL;

	if (timer_slack_val_us <
	    (TICK_NSEC / NSEC_PER_USEC + tunables->down_rate_limit_us))
		timer_slack_val_us = TICK_NSEC / NSEC_PER_USEC +
			tunables->down_rate_limit_us;

	tunables->timer_slack_val_us = timer_slack_val_us;

	return count;
}

static ssize_t freq_margin_store(struct gov_attr_set *attr_set,
					const char *buf, size_t count)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);
	int freq_margin;

	if (kstrtoint(buf, 10, &freq_margin))
		return -EINVAL;

	if (freq_margin <= -100 || freq_margin >= 100)
		return -EINVAL;

	tunables->freq_margin = freq_margin;

	return count;
}

static struct governor_attr up_rate_limit_us = __ATTR_RW(up_rate_limit_us);
static struct governor_attr down_rate_limit_us = __ATTR_RW(down_rate_limit_us);
static struct governor_attr timer_slack_val_us = __ATTR_RW(timer_slack_val_us);
static struct governor_attr freq_margin = __ATTR_RW(freq_margin);

static ssize_t hispeed_load_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_waltgov_tunables(attr_set)->hispeed_load);
}

static ssize_t hispeed_load_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > 100)
		return -EINVAL;

	to_waltgov_tunables(attr_set)->hispeed_load = val;

	return count;
}

static struct governor_attr hispeed_load = __ATTR_RW(hispeed_load);

static ssize_t hispeed_freq_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_waltgov_tunables(attr_set)->hispeed_freq);
}

static ssize_t hispeed_freq_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_waltgov_tunables(attr_set)->hispeed_freq = val;

	return count;
}

static struct governor_attr hispeed_freq = __ATTR_RW(hispeed_freq);

int cpufreq_walt_set_adaptive_freq(unsigned int cpu,
				   unsigned int level_1,
				   unsigned int low,
				   unsigned int high)
{
	struct waltgov_policy *wg_policy;

	if (!cpu_possible(cpu))
		return -EFAULT;

	wg_policy = per_cpu(waltgov_cpu, cpu).sg_policy;
	if (!wg_policy)
		return -EAGAIN;

	if (low && !level_1)
		level_1 = low;

	if (wg_policy->policy->min > level_1 || wg_policy->policy->max < high ||
	    low < level_1 || low > high)
		return -EINVAL;

	wg_policy->tunables->adaptive_level_1_kernel = level_1;
	wg_policy->tunables->adaptive_low_freq_kernel = low;
	wg_policy->tunables->adaptive_high_freq_kernel = high;
	return 0;
}
EXPORT_SYMBOL_GPL(cpufreq_walt_set_adaptive_freq);

int cpufreq_walt_get_adaptive_freq(unsigned int cpu,
				   unsigned int *level_1,
				   unsigned int *low,
				   unsigned int *high)
{
	struct waltgov_policy *wg_policy;

	if (!cpu_possible(cpu))
		return -EFAULT;

	wg_policy = per_cpu(waltgov_cpu, cpu).sg_policy;
	if (!wg_policy)
		return -EAGAIN;

	if (!level_1 || !low || !high)
		return -EINVAL;

	*level_1 = max(wg_policy->tunables->adaptive_level_1,
		       wg_policy->tunables->adaptive_level_1_kernel);
	*low = max(wg_policy->tunables->adaptive_low_freq,
		   wg_policy->tunables->adaptive_low_freq_kernel);
	*high = max(wg_policy->tunables->adaptive_high_freq,
		    wg_policy->tunables->adaptive_high_freq_kernel);
	return 0;
}
EXPORT_SYMBOL_GPL(cpufreq_walt_get_adaptive_freq);

int cpufreq_walt_reset_adaptive_freq(unsigned int cpu)
{
	struct waltgov_policy *wg_policy;

	if (!cpu_possible(cpu))
		return -EFAULT;

	wg_policy = per_cpu(waltgov_cpu, cpu).sg_policy;
	if (!wg_policy)
		return -EAGAIN;

	wg_policy->tunables->adaptive_level_1_kernel = 0;
	wg_policy->tunables->adaptive_low_freq_kernel = 0;
	wg_policy->tunables->adaptive_high_freq_kernel = 0;
	return 0;
}
EXPORT_SYMBOL_GPL(cpufreq_walt_reset_adaptive_freq);

static ssize_t adaptive_level_1_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_waltgov_tunables(attr_set)->adaptive_level_1);
}

static ssize_t adaptive_level_1_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_waltgov_tunables(attr_set)->adaptive_level_1 = val;

	return count;
}

static struct governor_attr adaptive_level_1 = __ATTR_RW(adaptive_level_1);

static ssize_t adaptive_low_freq_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_waltgov_tunables(attr_set)->adaptive_low_freq);
}

static ssize_t adaptive_low_freq_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_waltgov_tunables(attr_set)->adaptive_low_freq = val;

	return count;
}

static struct governor_attr adaptive_low_freq = __ATTR_RW(adaptive_low_freq);

static ssize_t adaptive_high_freq_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_waltgov_tunables(attr_set)->adaptive_high_freq);
}

static ssize_t adaptive_high_freq_store(struct gov_attr_set *attr_set,
				  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_waltgov_tunables(attr_set)->adaptive_high_freq = val;

	return count;
}

static struct governor_attr adaptive_high_freq = __ATTR_RW(adaptive_high_freq);

static ssize_t pl_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_waltgov_tunables(attr_set)->pl);
}

static ssize_t pl_store(struct gov_attr_set *attr_set, const char *buf,
			size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > 1)
		return -EINVAL;

	to_waltgov_tunables(attr_set)->pl = val;

	return count;
}

static struct governor_attr pl = __ATTR_RW(pl);

static ssize_t boost_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_waltgov_tunables(attr_set)->boost);
}

static ssize_t boost_store(struct gov_attr_set *attr_set, const char *buf,
			   size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val) || val > 1000)
		return -EINVAL;

	to_waltgov_tunables(attr_set)->boost = val;
	return count;
}

static ssize_t hispeed_cond_freq_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n",
		       to_waltgov_tunables(attr_set)->hispeed_cond_freq);
}

static ssize_t hispeed_cond_freq_store(struct gov_attr_set *attr_set,
				       const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;

	to_waltgov_tunables(attr_set)->hispeed_cond_freq = val;
	return count;
}

static ssize_t zone_max_util_pct_show(struct gov_attr_set *attr_set, char *buf)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);
	ssize_t len = 0;
	unsigned int i;

	for (i = 0; i < tunables->nr_zones; i++)
		len += scnprintf(buf + len, PAGE_SIZE - len, "%u %u ",
				 tunables->zone_freq[i], tunables->zone_pct[i]);
	len += scnprintf(buf + len, PAGE_SIZE - len, "\n");

	return len;
}

static ssize_t zone_max_util_pct_store(struct gov_attr_set *attr_set,
				       const char *buf, size_t count)
{
	struct waltgov_tunables *tunables = to_waltgov_tunables(attr_set);
	unsigned int freq[WALT_MAX_ZONES], pct[WALT_MAX_ZONES];
	unsigned int nr = 0;
	int used;

	while (nr < WALT_MAX_ZONES &&
	       sscanf(buf, "%u %u%n", &freq[nr], &pct[nr], &used) == 2) {
		if (!pct[nr] || pct[nr] > 1000)
			return -EINVAL;
		buf += used;
		nr++;
	}

	if (*skip_spaces(buf))
		return -EINVAL;

	WRITE_ONCE(tunables->nr_zones, 0);
	memcpy(tunables->zone_freq, freq, nr * sizeof(*freq));
	memcpy(tunables->zone_pct, pct, nr * sizeof(*pct));
	WRITE_ONCE(tunables->nr_zones, nr);

	return count;
}

static struct governor_attr boost = __ATTR_RW(boost);
static struct governor_attr hispeed_cond_freq = __ATTR_RW(hispeed_cond_freq);
static struct governor_attr zone_max_util_pct = __ATTR_RW(zone_max_util_pct);

static ssize_t ed_boost_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n", to_waltgov_tunables(attr_set)->ed_boost);
}

static ssize_t ed_boost_store(struct gov_attr_set *attr_set, const char *buf,
			      size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > 100)
		return -EINVAL;

	to_waltgov_tunables(attr_set)->ed_boost = val;

	return count;
}

static struct governor_attr ed_boost = __ATTR_RW(ed_boost);

static ssize_t rtg_boost_freq_show(struct gov_attr_set *attr_set, char *buf)
{
	return sprintf(buf, "%u\n",
		       to_waltgov_tunables(attr_set)->rtg_boost_freq);
}

static ssize_t rtg_boost_freq_store(struct gov_attr_set *attr_set,
				    const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	to_waltgov_tunables(attr_set)->rtg_boost_freq = val;

	return count;
}

static struct governor_attr rtg_boost_freq = __ATTR_RW(rtg_boost_freq);

static struct attribute *waltgov_attributes[] = {
	&up_rate_limit_us.attr,
	&down_rate_limit_us.attr,
	&timer_slack_val_us.attr,
	&freq_margin.attr,
	&hispeed_load.attr,
	&hispeed_freq.attr,
	&adaptive_level_1.attr,
	&adaptive_low_freq.attr,
	&adaptive_high_freq.attr,
	&pl.attr,
	&ed_boost.attr,
	&rtg_boost_freq.attr,
	&boost.attr,
	&hispeed_cond_freq.attr,
	&zone_max_util_pct.attr,
	NULL
};

static struct kobj_type waltgov_tunables_ktype = {
	.default_attrs = waltgov_attributes,
	.sysfs_ops = &governor_sysfs_ops,
};

/********************** cpufreq governor interface *********************/

static struct cpufreq_governor walt_gov;

static struct waltgov_policy *waltgov_policy_alloc(struct cpufreq_policy *policy)
{
	struct waltgov_policy *sg_policy;

	sg_policy = kzalloc(sizeof(*sg_policy), GFP_KERNEL);
	if (!sg_policy)
		return NULL;

	sg_policy->policy = policy;
	raw_spin_lock_init(&sg_policy->update_lock);
	spin_lock_init(&sg_policy->commit_lock);
	return sg_policy;
}

static void waltgov_policy_free(struct waltgov_policy *sg_policy)
{
	kfree(sg_policy);
}

static int waltgov_performance_fn(void *data)
{
	while (!kthread_should_stop()) {
		set_current_state(TASK_INTERRUPTIBLE);
		schedule();
		set_current_state(TASK_RUNNING);
	}
	return 0;
}

static enum hrtimer_restart waltgov_performance_htimer_fn(struct hrtimer *h)
{
	struct waltgov_policy *sg_policy =
		container_of(h, struct waltgov_policy, performance_htimer);
	wake_up_process(sg_policy->performance_thread);

	return HRTIMER_NORESTART;
}

static int waltgov_kthread_create(struct waltgov_policy *sg_policy)
{
	struct task_struct *thread, *performance_thread;
	struct sched_param param = { .sched_priority = MAX_USER_RT_PRIO / 2 };
	struct cpufreq_policy *policy = sg_policy->policy;
	int ret;

	/* kthread only required for slow path */
	if (policy->fast_switch_enabled)
		return 0;

	kthread_init_work(&sg_policy->work, waltgov_work);
	kthread_init_worker(&sg_policy->worker);
	thread = kthread_create(kthread_worker_fn, &sg_policy->worker,
				"waltgov:%d",
				cpumask_first(policy->related_cpus));
	if (IS_ERR(thread)) {
		pr_err("failed to create waltgov thread: %ld\n", PTR_ERR(thread));
		return PTR_ERR(thread);
	}

	ret = sched_setscheduler_nocheck(thread, SCHED_FIFO, &param);
	if (ret) {
		kthread_stop(thread);
		pr_warn("%s: failed to set SCHED_FIFO\n", __func__);
		return ret;
	}

	sg_policy->thread = thread;

	/* Kthread is bound to all CPUs by default */
	if (!policy->dvfs_possible_from_any_cpu)
		kthread_bind_mask(thread, policy->related_cpus);

	init_irq_work(&sg_policy->irq_work, waltgov_irq_work);
	mutex_init(&sg_policy->work_lock);

	wake_up_process(thread);

	hrtimer_init(&sg_policy->performance_htimer, CLOCK_MONOTONIC,
		     HRTIMER_MODE_REL);
	sg_policy->performance_htimer.function = waltgov_performance_htimer_fn;
	performance_thread = kthread_create(waltgov_performance_fn, NULL,
				"waltgov_perf:%d",
				cpumask_first(policy->related_cpus));
	if (IS_ERR(performance_thread)) {
		pr_err("failed to create waltgov performance_thread: %ld\n",
		       PTR_ERR(performance_thread));
		return PTR_ERR(performance_thread);
	}
	sg_policy->performance_thread = performance_thread;
	kthread_bind_mask(performance_thread, policy->related_cpus);
	wake_up_process(performance_thread);

	return 0;
}

static void waltgov_kthread_stop(struct waltgov_policy *sg_policy)
{
	/* kthread only required for slow path */
	if (sg_policy->policy->fast_switch_enabled)
		return;

	kthread_flush_worker(&sg_policy->worker);
	kthread_stop(sg_policy->thread);
	mutex_destroy(&sg_policy->work_lock);

	waltgov_performance_htimer_cancel(sg_policy);
	kthread_stop(sg_policy->performance_thread);
}

static struct waltgov_tunables *waltgov_tunables_alloc(struct waltgov_policy *sg_policy)
{
	struct waltgov_tunables *tunables;

	tunables = kzalloc(sizeof(*tunables), GFP_KERNEL);
	if (tunables) {
		gov_attr_set_init(&tunables->attr_set, &sg_policy->tunables_hook);
		tunables->cpu = sg_policy->policy->cpu;
		tunables->hispeed_load = 90;
		tunables->pl = 1;
		tunables->ed_boost = 10;
		if (sg_policy->policy->cpu >= 6) {
			tunables->hispeed_freq = 1536000;
			tunables->rtg_boost_freq = 1536000;
		} else {
			tunables->hispeed_freq = 1228800;
			tunables->rtg_boost_freq = 1228800;
		}
		if (!have_governor_per_policy())
			global_tunables = tunables;
	}
	return tunables;
}

#define WALT_SAVE_FROM	offsetof(struct waltgov_tunables, up_rate_limit_us)
#define WALT_SAVE_LEN	(sizeof(struct waltgov_tunables) - WALT_SAVE_FROM)

static struct waltgov_tunables waltgov_saved[NR_CPUS];
static bool waltgov_saved_valid[NR_CPUS];

static void waltgov_tunables_restore(struct waltgov_tunables *tunables)
{
	if (waltgov_saved_valid[tunables->cpu])
		memcpy((char *)tunables + WALT_SAVE_FROM,
		       (char *)&waltgov_saved[tunables->cpu] + WALT_SAVE_FROM,
		       WALT_SAVE_LEN);
}

static void waltgov_tunables_free(struct waltgov_tunables *tunables)
{
	memcpy((char *)&waltgov_saved[tunables->cpu] + WALT_SAVE_FROM,
	       (char *)tunables + WALT_SAVE_FROM, WALT_SAVE_LEN);
	waltgov_saved_valid[tunables->cpu] = true;

	if (!have_governor_per_policy())
		global_tunables = NULL;

	kfree(tunables);
}

static void waltgov_slack_timer(unsigned long data)
{
	struct waltgov_cpu *sg_cpu = &per_cpu(waltgov_cpu, data);
	struct waltgov_policy *sg_policy = sg_cpu->sg_policy;
	struct cpufreq_policy *policy = sg_policy->policy;
	int cpu;

	for_each_cpu(cpu, policy->cpus) {
		if (!idle_cpu(cpu))
			return;
	}

	sg_policy->cached_raw_freq = UINT_MAX;
	sg_policy->next_freq = policy->min;
	sg_policy->slack_timer_flag = true;
	if (policy->fast_switch_enabled) {
		if (!cpufreq_driver_fast_switch(policy, sg_policy->next_freq))
			return;

		policy->cur = sg_policy->next_freq;
		trace_cpu_frequency(sg_policy->next_freq, smp_processor_id());
	} else {
		/*
		 * don't update sg_policy->sg_policy->last_freq_update_time
		 * here, so that the next freq from scheduler can be set
		 * immediately.
		 */
		sg_policy->work_in_progress = true;
		kthread_queue_work(&sg_policy->worker, &sg_policy->work);
	}
}

static void waltgov_set_freq_margin(unsigned long data)
{
	struct waltgov_policy *sg_policy = (struct waltgov_policy *)data;

	if (cpumask_test_cpu(sg_policy->policy->cpu, &min_cap_cpu_mask))
		sg_policy->tunables->freq_margin = MIN_CAP_CPUMASK_FREQ_MARGIN;
	else
		sg_policy->tunables->freq_margin = OTHER_CPUMASK_FREQ_MARGIN;
}

static int waltgov_init(struct cpufreq_policy *policy)
{
	struct waltgov_policy *sg_policy;
	struct waltgov_tunables *tunables;
	struct device_node *cn;
	int ret = 0;

	/* State should be equivalent to EXIT */
	if (policy->governor_data)
		return -EBUSY;

	cpufreq_enable_fast_switch(policy);

	sg_policy = waltgov_policy_alloc(policy);
	if (!sg_policy) {
		ret = -ENOMEM;
		goto disable_fast_switch;
	}

	if (!slack_timer_setup) {
		int cpu;

		for_each_possible_cpu(cpu) {
			cn = of_get_cpu_node(cpu, NULL);
			if (cn && of_find_property(cn, "sugov_slack_timer",
						   NULL)) {
				slack_timer_setup = true;
				break;
			}
		}
	}

	if (slack_timer_setup) {
		init_timer_pinned(&sg_policy->slack_timer);
		sg_policy->slack_timer.function = waltgov_slack_timer;
		sg_policy->slack_timer.data = policy->cpu;
	}

	ret = waltgov_kthread_create(sg_policy);
	if (ret)
		goto free_sg_policy;

	mutex_lock(&global_tunables_lock);

	if (global_tunables) {
		if (WARN_ON(have_governor_per_policy())) {
			ret = -EINVAL;
			goto stop_kthread;
		}
		policy->governor_data = sg_policy;
		sg_policy->tunables = global_tunables;

		gov_attr_set_get(&global_tunables->attr_set, &sg_policy->tunables_hook);
		goto out;
	}

	tunables = waltgov_tunables_alloc(sg_policy);
	if (!tunables) {
		ret = -ENOMEM;
		goto stop_kthread;
	}
	if (policy->cpu >= 6) {
		tunables->up_rate_limit_us = 100;
		tunables->down_rate_limit_us = 1000;
		} else if (policy->cpu < 6) {
		tunables->up_rate_limit_us = 100;
		tunables->down_rate_limit_us = 2000;
	}

	init_timer(&sg_policy->freq_margin_timer);
	setup_timer(&sg_policy->freq_margin_timer, waltgov_set_freq_margin,
		   (unsigned long)sg_policy);
	sg_policy->freq_margin_timer.expires  = jiffies + HZ / 2;
	add_timer(&sg_policy->freq_margin_timer);

	tunables->timer_slack_val_us =
		TICK_NSEC / NSEC_PER_USEC + tunables->down_rate_limit_us;
	waltgov_tunables_restore(tunables);

	policy->governor_data = sg_policy;
	sg_policy->tunables = tunables;

	ret = kobject_init_and_add(&tunables->attr_set.kobj, &waltgov_tunables_ktype,
				   get_governor_parent_kobj(policy), "%s",
				   walt_gov.name);
	if (ret)
		goto fail;

out:
	mutex_unlock(&global_tunables_lock);
	return 0;

fail:
	kobject_put(&tunables->attr_set.kobj);
	policy->governor_data = NULL;
	waltgov_tunables_free(tunables);

stop_kthread:
	waltgov_kthread_stop(sg_policy);
	mutex_unlock(&global_tunables_lock);

free_sg_policy:
	waltgov_policy_free(sg_policy);

disable_fast_switch:
	cpufreq_disable_fast_switch(policy);

	pr_err("initialization failed (error %d)\n", ret);
	return ret;
}

static void waltgov_exit(struct cpufreq_policy *policy)
{
	struct waltgov_policy *sg_policy = policy->governor_data;
	struct waltgov_tunables *tunables = sg_policy->tunables;
	unsigned int count;

	mutex_lock(&global_tunables_lock);

	count = gov_attr_set_put(&tunables->attr_set, &sg_policy->tunables_hook);
	policy->governor_data = NULL;
	if (!count)
		waltgov_tunables_free(tunables);

	mutex_unlock(&global_tunables_lock);

	waltgov_kthread_stop(sg_policy);
	waltgov_policy_free(sg_policy);
	cpufreq_disable_fast_switch(policy);
}

static int waltgov_start(struct cpufreq_policy *policy)
{
	struct waltgov_policy *sg_policy = policy->governor_data;
	unsigned int cpu;

	sg_policy->up_rate_delay_ns =
		sg_policy->tunables->up_rate_limit_us * NSEC_PER_USEC;
	sg_policy->down_rate_delay_ns =
		sg_policy->tunables->down_rate_limit_us * NSEC_PER_USEC;
	update_min_rate_limit_ns(sg_policy);
	sg_policy->last_freq_update_time = 0;
	sg_policy->next_freq = UINT_MAX;
	sg_policy->work_in_progress = false;
	sg_policy->need_freq_update = false;
	sg_policy->cached_raw_freq = UINT_MAX;
	sg_policy->slack_timer_flag = false;
	for_each_cpu(cpu, policy->cpus) {
		struct waltgov_cpu *sg_cpu = &per_cpu(waltgov_cpu, cpu);

		memset(sg_cpu, 0, sizeof(*sg_cpu));
		sg_cpu->cpu = cpu;
		sg_cpu->sg_policy = sg_policy;
		sg_cpu->flags = SCHED_CPUFREQ_DL;
		sg_cpu->iowait_boost_max = policy->cpuinfo.max_freq;
	}

	for_each_cpu(cpu, policy->cpus) {
		struct waltgov_cpu *sg_cpu = &per_cpu(waltgov_cpu, cpu);

		cpufreq_add_update_util_hook(cpu, &sg_cpu->update_util,
					     policy_is_shared(policy) ?
							waltgov_update_shared :
							waltgov_update_single);
	}
	return 0;
}

static void waltgov_stop(struct cpufreq_policy *policy)
{
	struct waltgov_policy *sg_policy = policy->governor_data;
	unsigned int cpu;
	unsigned long flags;

	if (unlikely(!sg_policy))
		return;

	del_timer_sync(&sg_policy->freq_margin_timer);

	spin_lock_irqsave(&sg_policy->commit_lock, flags);
	for_each_cpu(cpu, policy->cpus)
		cpufreq_remove_update_util_hook(cpu);
	spin_unlock_irqrestore(&sg_policy->commit_lock, flags);
	synchronize_sched();

	if (slack_timer_setup)
		del_timer_sync(&sg_policy->slack_timer);

	if (!policy->fast_switch_enabled) {
		irq_work_sync(&sg_policy->irq_work);
		kthread_cancel_work_sync(&sg_policy->work);
	}
}

static void waltgov_limits(struct cpufreq_policy *policy)
{
	struct waltgov_policy *sg_policy = policy->governor_data;

	if (!policy->fast_switch_enabled) {
		mutex_lock(&sg_policy->work_lock);
		cpufreq_policy_apply_limits(policy);
		mutex_unlock(&sg_policy->work_lock);
	}

	sg_policy->need_freq_update = true;
}

static struct cpufreq_governor walt_gov = {
	.name = "walt",
	.owner = THIS_MODULE,
	.dynamic_switching = true,
	.init = waltgov_init,
	.exit = waltgov_exit,
	.start = waltgov_start,
	.stop = waltgov_stop,
	.limits = waltgov_limits,
};


#ifdef CONFIG_CPU_FREQ_DEFAULT_GOV_WALT
struct cpufreq_governor *cpufreq_default_governor(void)
{
	return &walt_gov;
}
#endif

static int __init waltgov_register(void)
{
	return cpufreq_register_governor(&walt_gov);
}
fs_initcall(waltgov_register);
