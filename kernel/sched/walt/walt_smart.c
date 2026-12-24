#include <linux/tick.h>
#include <linux/cpufreq.h>
#include "walt_stats.h"
#include <linux/percpu.h>
unsigned int walt_sched_yield_counter;
DEFINE_PER_CPU(unsigned int, walt_yield_to_sleep);
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/perf_event.h>
#include <linux/sched/signal.h>
#include <linux/sched/sysctl.h>
#include <linux/workqueue.h>

#include "../sched.h"
#include "walt.h"
#include "../tune.h"
#include "walt_smart.h"
#include "walt_lb.h"

#define BIG_FIRST_CPU	6
#define NR_CL		2
#define NR_PIPE		3
#define NR_CAND		8
#define NR_IPC		5
#define EVAL_MS		16
#define PIPE_MS		100
#define CL(cpu)		((cpu) >= BIG_FIRST_CPU)

enum {
	R_NONE, R_BOOST, R_SUSTAINED, R_BIG_TASKCNT, R_TRAILBLAZER, R_SBT,
	R_PIPE_60, R_PIPE_90, R_PIPE_120, R_LRPB, R_THERMAL, NR_REASON
};

static unsigned int smart_enable = 1;
static unsigned int pipeline_enable = 1;
static unsigned int big_task_cnt = 6;
static unsigned int pipeline_util_thres = 400;
static unsigned int pipeline_swap_util = 50;
static unsigned int single_thread_pipeline;
static unsigned int pipeline_special_pid;
static unsigned int pipeline_special_util_thres = 0;
module_param(single_thread_pipeline, uint, 0644);
module_param(pipeline_special_pid, uint, 0644);
module_param(pipeline_special_util_thres, uint, 0644);
static unsigned int trailblazer_ipc = 300;
static unsigned int lrpb_active_ms;
static unsigned int oscillate_enable = 1;
static unsigned int cap_pct_little[NR_REASON] = {
	90, 100, 100, 100, 100, 100, 95, 100, 100, 100, 100 };
static unsigned int cap_pct_big[NR_REASON] = {
	85, 100, 100, 100, 100, 100, 95, 100, 100, 100, 100 };
static unsigned int ipc_little[NR_IPC] = { 0, 90, 120, 150, 180 };
static unsigned int ipc_big[NR_IPC] = { 0, 130, 170, 210, 250 };
static unsigned int ipc_pct_little[NR_IPC] = { 90, 92, 95, 98, 100 };
static unsigned int ipc_pct_big[NR_IPC] = { 85, 89, 93, 97, 100 };

module_param(smart_enable, uint, 0644);
module_param(pipeline_enable, uint, 0644);
module_param(big_task_cnt, uint, 0644);
module_param(pipeline_util_thres, uint, 0644);
module_param(pipeline_swap_util, uint, 0644);
module_param(trailblazer_ipc, uint, 0644);
module_param(lrpb_active_ms, uint, 0644);
module_param(oscillate_enable, uint, 0644);
module_param_array(cap_pct_little, uint, NULL, 0644);
module_param_array(cap_pct_big, uint, NULL, 0644);
module_param_array(ipc_little, uint, NULL, 0644);
module_param_array(ipc_big, uint, NULL, 0644);
module_param_array(ipc_pct_little, uint, NULL, 0644);
module_param_array(ipc_pct_big, uint, NULL, 0644);

static const unsigned int hyst_ms[NR_REASON] = {
	0, 0, 1000, 1000, 300, 0, 0, 0, 0, 0, 0 };

DEFINE_PER_CPU(unsigned int, walt_wake_ctr);

struct ipc_ctr {
	struct perf_event *cyc, *ins;
	u64 last_cyc, last_ins;
	unsigned int ipc;
};
static DEFINE_PER_CPU(struct ipc_ctr, ipc_ctr);

static unsigned long reason_until[NR_CL][NR_REASON];
static unsigned long reason_mask[NR_CL];
static unsigned int cur_pct[NR_CL] = { 100, 100 };
static unsigned long high_since[NR_CL];

struct cand {
	pid_t pid;
	unsigned int util;
	unsigned int cnt;
	bool seen;
	bool lst;
	int act;
	unsigned int lst_cnt;
	unsigned int events;
	u64 lst_until;
	u64 mark;
};
static struct cand cand[NR_CAND];
static pid_t pipe_pid[NR_PIPE];
static int pipe_cpu[NR_PIPE] = { 7, 6, 5 };
static unsigned int nr_pipe;

static void smart_eval(struct work_struct *work);
static void pipe_eval(struct work_struct *work);
static DECLARE_DEFERRABLE_WORK(smart_work, smart_eval);
static DECLARE_DEFERRABLE_WORK(pipe_work, pipe_eval);

static pid_t man_pid[NR_PIPE];
static unsigned int nr_man;
static DEFINE_SPINLOCK(man_lock);
static int man_cpu[NR_PIPE] = { -1, -1, -1 };

static bool man_alive(pid_t pid)
{
	struct task_struct *p;
	bool ret;

	rcu_read_lock();
	p = find_task_by_pid_ns(pid, &init_pid_ns);
	ret = p && (p->low_latency & WALT_LL_PIPELINE) &&
	      !(p->flags & PF_EXITING);
	rcu_read_unlock();
	return ret;
}

static void man_prune(void)
{
	int i;

	spin_lock(&man_lock);
	for (i = 0; i < NR_PIPE; i++) {
		if (man_pid[i] && !man_alive(man_pid[i])) {
			WRITE_ONCE(man_pid[i], 0);
			WRITE_ONCE(nr_man, nr_man - 1);
		}
	}
	spin_unlock(&man_lock);
}

int walt_pipeline_set(struct task_struct *p, bool on)
{
	int i, pos = -1, ret = 0;

	man_prune();
	spin_lock(&man_lock);
	for (i = 0; i < NR_PIPE; i++) {
		if (man_pid[i] == p->pid)
			break;
		if (!man_pid[i] && pos < 0)
			pos = i;
	}

	if (!on) {
		p->low_latency &= ~WALT_LL_PIPELINE;
		if (i < NR_PIPE) {
			WRITE_ONCE(man_pid[i], 0);
			WRITE_ONCE(nr_man, nr_man - 1);
		}
	} else if (i == NR_PIPE && pos < 0) {
		ret = -ENOSPC;
	} else {
		p->low_latency |= WALT_LL_PIPELINE;
		if (i == NR_PIPE) {
			WRITE_ONCE(man_cpu[pos], -1);
			WRITE_ONCE(man_pid[pos], p->pid);
			WRITE_ONCE(nr_man, nr_man + 1);
		}
	}
	spin_unlock(&man_lock);
	return ret;
}

int walt_pipeline_cpu(struct task_struct *p)
{
	pid_t *pids = pipeline_enable ? pipe_pid : man_pid;
	int i;

	if (!walt_pipeline_active() || READ_ONCE(sysctl_sched_boost) == 1)
		return -1;

	if (!pipeline_enable && !(p->low_latency & WALT_LL_PIPELINE))
		return -1;

	for (i = 0; i < NR_PIPE; i++)
		if (READ_ONCE(pids[i]) == p->pid)
			return pipeline_enable ? pipe_cpu[i] : READ_ONCE(man_cpu[i]);
	return -1;
}

bool walt_pipeline_active(void)
{
	return pipeline_enable ? READ_ONCE(nr_pipe) != 0 : READ_ONCE(nr_man) != 0;
}

#define PL_PENALTY	10
#define PL_BONUS	5
#define PL_LOW_PENALTY	5
#define PL_ACT_MAX	250
#define PL_LST_SKIP	25
#define PL_BIAS_WIN	5
#define PL_MIN_DEMAND	50
#define PL_LST_WINDOWS	3

static void track_task(pid_t pid, unsigned int util, u64 mark, u64 ws)
{
	u64 now = ktime_get_ns();
	int i, low = -1;
	struct cand *c;

	for (i = 0; i < NR_CAND; i++) {
		if (cand[i].pid == pid)
			break;
		if (low < 0 || cand[i].util < cand[low].util)
			low = i;
	}

	if (i == NR_CAND) {
		if (util <= cand[low].util)
			return;
		i = low;
		memset(&cand[i], 0, sizeof(cand[i]));
		cand[i].pid = pid;
	}

	c = &cand[i];
	c->util = util;
	c->seen = true;
	c->cnt = min(c->cnt + 1, 250U);
	c->events = 0;
	if (mark > c->mark && c->mark)
		c->events = div_u64(mark - c->mark, walt_ravg_window) + 1;
	c->mark = mark;

	if (mark && mark + (u64)PL_LST_WINDOWS * walt_ravg_window < ws) {
		c->lst = true;
		c->lst_cnt++;
		c->lst_until = now + 250ULL * NSEC_PER_MSEC *
			       min((c->lst_cnt + 5) / 5, 10U);
	} else if (c->lst_until && c->lst_until < now) {
		c->lst = false;
		c->lst_until = 0;
		c->lst_cnt = 0;
	}
}

static pid_t special_task_pick(void)
{
	pid_t pid = READ_ONCE(pipeline_special_pid);
	struct task_struct *p;
	bool valid = false;

	if (!pid)
		return 0;

	rcu_read_lock();
	p = find_task_by_pid_ns(pid, &init_pid_ns);
	if (p)
		valid = div_u64((u64)p->ravg.demand << SCHED_CAPACITY_SHIFT,
				walt_ravg_window) < pipeline_special_util_thres;
	else
		WRITE_ONCE(pipeline_special_pid, 0);
	rcu_read_unlock();

	return valid ? pid : 0;
}

static bool pipe_was_picked(pid_t pid)
{
	int i;

	for (i = 0; i < NR_PIPE; i++)
		if (pipe_pid[i] == pid)
			return true;
	return false;
}

static void pipe_eval(struct work_struct *work)
{
	static unsigned int least_demand, top_count;
	static pid_t top_pid;
	static bool top_bias;
	struct task_struct *g, *p;
	int heavy[NR_PIPE], start = 0, n = 0, i, j, sort_start;
	unsigned int total = 0;
	bool top_miss = false;
	pid_t special;

	for (i = 0; i < NR_PIPE; i++)
		heavy[i] = -1;
	for (i = 0; i < NR_CAND; i++)
		cand[i].seen = false;

	man_prune();
	special = pipeline_enable ? special_task_pick() : 0;

	if (pipeline_enable) {
		rcu_read_lock();
		for_each_process_thread(g, p) {
			u64 mark, ws;
			unsigned int util;

			if (!walt_task_in_grp(p) ||
			    p->nr_cpus_allowed < num_possible_cpus() ||
			    ktime_get_boot_ns() < p->real_start_time +
						  200ULL * NSEC_PER_MSEC)
				continue;
			mark = p->ravg.mark_start;
			ws = READ_ONCE(cpu_rq(task_cpu(p))->window_start);
			if (mark + 2ULL * walt_ravg_window < ws &&
			    !pipe_was_picked(p->pid))
				continue;
			util = div_u64((u64)p->ravg.demand << SCHED_CAPACITY_SHIFT,
				       walt_ravg_window);
			if (util >= PL_MIN_DEMAND || p->pid == special ||
			    pipe_was_picked(p->pid))
				track_task(p->pid, util, mark, ws);
		}
		rcu_read_unlock();
	}

	if (special) {
		for (i = 0; i < NR_CAND; i++)
			if (cand[i].seen && cand[i].pid == special) {
				heavy[0] = i;
				start = 1;
			}
	}

	for (i = 0; i < NR_CAND; i++) {
		struct cand *c = &cand[i];
		bool picked = c->pid && pipe_was_picked(c->pid);
		int penalty = 0, cur = i;

		if (!c->seen) {
			c->act = max(c->act - PL_PENALTY, 0);
			if (!c->act || !pipeline_enable)
				memset(c, 0, sizeof(*c));
			continue;
		}
		if (!picked)
			c->act = max(c->act - PL_PENALTY, 0);
		if (c->util < PL_MIN_DEMAND && c->events < 4) {
			c->act = max(c->act - PL_PENALTY, 0);
			if (!picked)
				continue;
		}
		if (c->util >= least_demand) {
			if (c->util >= PL_MIN_DEMAND)
				c->act += c->events;
		} else {
			penalty += PL_LOW_PENALTY;
		}
		if (c->lst)
			penalty += PL_LOW_PENALTY;
		c->act = min(max(c->act - penalty, 0), PL_ACT_MAX);
		if (c->lst && (c->act < PL_LST_SKIP || !picked))
			continue;
		if (start && i == heavy[0])
			continue;

		for (j = start; j < NR_PIPE; j++) {
			struct cand *h, *n_c = &cand[cur];
			unsigned int hu, nu;
			int tmp;

			if (heavy[j] < 0) {
				heavy[j] = cur;
				break;
			}
			h = &cand[heavy[j]];
			if (n_c->act < h->act)
				continue;
			if (n_c->act == h->act) {
				hu = h->util;
				nu = n_c->util;
				if (!j && top_bias) {
					if (n_c->pid == top_pid) {
						if (hu > nu + pipeline_swap_util)
							top_miss = true;
						hu = 0;
					} else if (h->pid == top_pid) {
						if (nu > hu)
							top_miss = true;
						continue;
					}
				}
				if (nu <= hu)
					continue;
			}
			tmp = heavy[j];
			heavy[j] = cur;
			cur = tmp;
		}
	}

	if (heavy[0] >= 0) {
		if (cand[heavy[0]].pid != top_pid) {
			top_pid = cand[heavy[0]].pid;
			top_count = 1;
			top_bias = false;
		} else if (top_miss) {
			if (top_count && !--top_count)
				top_bias = false;
		} else if (++top_count >= PL_BIAS_WIN) {
			top_count = PL_BIAS_WIN;
			top_bias = true;
		}
	}

	for (j = 0; j < NR_PIPE; j++)
		if (heavy[j] >= 0)
			total += cand[heavy[j]].util;
	if (total < pipeline_util_thres && !(start && j == 0))
		heavy[NR_PIPE - 1] = -1;

	least_demand = UINT_MAX;
	for (j = 0; j < NR_PIPE; j++) {
		struct cand *c;

		if (heavy[j] < 0)
			continue;
		c = &cand[heavy[j]];
		heavy[n++] = heavy[j];
		if (c->util > PL_MIN_DEMAND)
			c->act += PL_BONUS;
		least_demand = min(least_demand, c->util);
	}
	if (!n)
		least_demand = 0;

	sort_start = start ? start : top_bias ? 1 : 0;
	for (i = sort_start + 1; i < n; i++) {
		int cur = heavy[i];

		for (j = i; j > sort_start &&
		     cand[heavy[j - 1]].util < cand[cur].util; j--)
			heavy[j] = heavy[j - 1];
		heavy[j] = cur;
	}

	if (single_thread_pipeline)
		n = min(n, 1);
	for (j = 0; j < NR_PIPE; j++)
		WRITE_ONCE(pipe_pid[j], j < n ? cand[heavy[j]].pid : 0);
	WRITE_ONCE(nr_pipe, n);

	queue_delayed_work(system_freezable_wq, &pipe_work,
			   msecs_to_jiffies(PIPE_MS));
}

struct perf_event *walt_ins_event(int cpu)
{
	return per_cpu(ipc_ctr, cpu).ins;
}

static void walt_cc_maxfreq(int cpu);

static void read_ipc(void)
{
	int cpu;

	for_each_online_cpu(cpu) {
		struct ipc_ctr *c = &per_cpu(ipc_ctr, cpu);
		u64 cyc, ins, en, run, dc, di;

		c->ipc = 0;
		walt_cc_maxfreq(cpu);
		if (!c->cyc || !c->ins || idle_cpu(cpu))
			continue;
		cyc = perf_event_read_value(c->cyc, &en, &run);
		ins = perf_event_read_value(c->ins, &en, &run);
		dc = cyc - c->last_cyc;
		di = ins - c->last_ins;
		c->last_cyc = cyc;
		c->last_ins = ins;
		if (dc >= 1000000)
			c->ipc = div64_u64(di * 100, dc);
	}
}

struct walt_cc {
	u64 cyc, ns, idle_us, stamp;
	unsigned int scale, max_khz;
};
static DEFINE_PER_CPU(struct walt_cc, walt_cc);
static unsigned int use_cycle_counter = 1;
module_param(use_cycle_counter, uint, 0644);

static void walt_cc_maxfreq(int cpu)
{
	struct cpufreq_policy *pol;

	if (per_cpu(walt_cc, cpu).max_khz)
		return;
	pol = cpufreq_cpu_get(cpu);
	if (!pol)
		return;
	WRITE_ONCE(per_cpu(walt_cc, cpu).max_khz, pol->cpuinfo.max_freq);
	cpufreq_cpu_put(pol);
}

void walt_cc_tick(int cpu)
{
	struct walt_cc *cc = &per_cpu(walt_cc, cpu);
	struct perf_event *e = per_cpu(ipc_ctr, cpu).cyc;
	u64 cyc, en, run, now, idle, iowait, dns, didle, busy, khz;

	if (!use_cycle_counter || !e || cpu != smp_processor_id() ||
	    !READ_ONCE(cc->max_khz))
		return;
	if (perf_event_read_local(e, &cyc, &en, &run))
		return;
	idle = get_cpu_idle_time_us(cpu, NULL);
	iowait = get_cpu_iowait_time_us(cpu, NULL);
	if (idle == -1ULL || iowait == -1ULL)
		return;
	idle += iowait;
	now = ktime_get_ns();

	dns = now - cc->ns;
	didle = idle > cc->idle_us ? (idle - cc->idle_us) * NSEC_PER_USEC : 0;
	busy = dns > didle ? dns - didle : 0;

	if (cc->ns && busy >= NSEC_PER_MSEC && cyc > cc->cyc) {
		khz = div64_u64((cyc - cc->cyc) * 1000000ULL, busy);
		khz = min_t(u64, khz, cc->max_khz);
		WRITE_ONCE(cc->scale, max_t(u64, 1,
			   div_u64(khz * capacity_orig_of(cpu), cc->max_khz)));
		WRITE_ONCE(cc->stamp, now);
	}
	cc->cyc = cyc;
	cc->ns = now;
	cc->idle_us = idle;
}

unsigned int walt_cc_scale(int cpu)
{
	struct walt_cc *cc = &per_cpu(walt_cc, cpu);

	if (!use_cycle_counter ||
	    ktime_get_ns() - READ_ONCE(cc->stamp) > 2ULL * walt_ravg_window)
		return 0;
	return READ_ONCE(cc->scale);
}

static void set_reason(int cl, int r, bool on)
{
	if (on) {
		__set_bit(r, &reason_mask[cl]);
		reason_until[cl][r] = jiffies + msecs_to_jiffies(hyst_ms[r]);
	} else if (time_after_eq(jiffies, reason_until[cl][r])) {
		__clear_bit(r, &reason_mask[cl]);
	}
}

static bool pipe_running_long(int cl)
{
	int cpu;

	for_each_online_cpu(cpu)
		if (CL(cpu) == cl && READ_ONCE(cpu_rq(cpu)->lrb_start))
			return true;

	return false;
}

static bool big_thermal_capped(void)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get(BIG_FIRST_CPU);
	bool ret;

	if (!policy)
		return false;
	ret = policy->max < policy->cpuinfo.max_freq / 100 * cur_pct[1];
	cpufreq_cpu_put(policy);
	return ret;
}

static int man_next_cpu(void)
{
	static int last = -1;
	int i, cpu;

	for (i = 1; i <= nr_cpu_ids; i++) {
		cpu = (last + i) % nr_cpu_ids;
		if (cpu >= pipe_cpu[NR_PIPE - 1] && cpu <= pipe_cpu[0] &&
		    cpu_online(cpu)) {
			last = cpu;
			return cpu;
		}
	}
	return -1;
}

static void man_rearrange(void)
{
	struct task_struct *p;
	unsigned int demand, max_demand = 0, prime_demand = 0;
	int i, prime = -1, other = -1;
	bool other_worthy = false, prime_worthy = false;
	static u64 last_ns;
	u64 now = ktime_get_ns();

	if (pipeline_enable || single_thread_pipeline || !READ_ONCE(nr_man) || sysctl_sched_boost ||
	    (last_ns && now < last_ns + 4ULL * walt_ravg_window))
		return;
	last_ns = now;

	spin_lock(&man_lock);
	rcu_read_lock();
	for (i = 0; i < NR_PIPE; i++) {
		bool worthy;

		if (!man_pid[i])
			continue;
		p = find_task_by_pid_ns(man_pid[i], &init_pid_ns);
		if (!p || !(p->low_latency & WALT_LL_PIPELINE))
			continue;

		if (!walt_task_in_grp(p) || man_cpu[i] < 0)
			WRITE_ONCE(man_cpu[i], man_next_cpu());
		if (man_cpu[i] < 0)
			continue;

		demand = p->wpred.coloc_demand;
		worthy = (u64)div_u64((u64)p->ravg.demand << SCHED_CAPACITY_SHIFT,
				      walt_ravg_window) * capacity_margin >
			 (u64)capacity_orig_of(BIG_FIRST_CPU - 1) * 1024;

		if (CL(man_cpu[i])) {
			prime = i;
			prime_demand = demand;
			prime_worthy = worthy;
		} else if (demand > max_demand) {
			max_demand = demand;
			other = i;
			other_worthy = worthy;
		}
	}
	rcu_read_unlock();

	if (nr_man <= 2) {
		if (prime >= 0 && !prime_worthy) {
			WRITE_ONCE(man_cpu[prime], man_next_cpu());
			prime = -1;
		}
		if (prime < 0 && other >= 0 && other_worthy)
			WRITE_ONCE(man_cpu[other], pipe_cpu[0]);
	} else if (other >= 0) {
		if (prime < 0) {
			WRITE_ONCE(man_cpu[other], pipe_cpu[0]);
		} else if (prime_demand < max_demand) {
			int cpu = man_cpu[other];

			WRITE_ONCE(man_cpu[other], man_cpu[prime]);
			WRITE_ONCE(man_cpu[prime], cpu);
		}
	}
	spin_unlock(&man_lock);
}

unsigned int sysctl_sched_max_freq_partial_halt = UINT_MAX;
static bool last_partial[NR_CL];
static unsigned int cur_ipc_pct[NR_CL];

static bool partial_capped(int cl)
{
	bool part = false;
	int cpu;

	if (READ_ONCE(sysctl_sched_max_freq_partial_halt) == UINT_MAX)
		return false;

	for_each_online_cpu(cpu) {
		if (CL(cpu) != cl)
			continue;
		if (cpu_isolated(cpu))
			return false;
		if (cpumask_test_cpu(cpu, &walt_partial_mask))
			part = true;
	}

	return part && walt_is_state1();
}

#if IS_BUILTIN(CONFIG_DEVFREQ_SPRD_AUTO_DFS)
extern int scene_dfs_request(char *scenario);
extern int scene_exit(char *scenario);

static DEFINE_MUTEX(bus_lock);
static bool bus_on;

static void bus_release(struct work_struct *work)
{
	mutex_lock(&bus_lock);
	if (bus_on) {
		scene_exit("boost");
		bus_on = false;
	}
	mutex_unlock(&bus_lock);
}
static DECLARE_DELAYED_WORK(bus_release_work, bus_release);

static void walt_bus_boost(unsigned int hold_ms)
{
	int err;

	if (!hold_ms)
		return;

	mutex_lock(&bus_lock);
	if (!bus_on) {
		err = scene_dfs_request("boost");
		bus_on = err != -ENOENT && err != -EINVAL;
	}
	if (bus_on)
		mod_delayed_work(system_wq, &bus_release_work,
				 msecs_to_jiffies(hold_ms));
	mutex_unlock(&bus_lock);
}
#else
static inline void walt_bus_boost(unsigned int hold_ms) { }
#endif

bool walt_trailblazer_state;
unsigned int sysctl_sched_trailblazer_floor_freq[NR_CL];

bool walt_obet_state;

static void check_obet(void)
{
	pid_t only = 0;
	bool multi = false;
	int cpu;

	for_each_online_cpu(cpu) {
		struct rq *rq = cpu_rq(cpu);
		struct task_struct *p;
		unsigned long flags;
		int tasks = 0, big = 0;

		if (!CL(cpu))
			continue;

		raw_spin_lock_irqsave(&rq->lock, flags);
		list_for_each_entry(p, &rq->cfs_tasks, se.group_node) {
			if (div_u64((u64)p->ravg.demand << SCHED_CAPACITY_SHIFT,
				    walt_ravg_window) * capacity_margin >
			    (u64)capacity_orig_of(BIG_FIRST_CPU - 1) * 1024) {
				big++;
				if (only && only != p->pid)
					multi = true;
				only = p->pid;
			}
			if (++tasks == 10 || big == 2)
				break;
		}
		raw_spin_unlock_irqrestore(&rq->lock, flags);

		if (tasks == 10 || big == 2)
			multi = true;
	}

	WRITE_ONCE(walt_obet_state, only && !multi);
}

static unsigned int core_util[8];
module_param_array(core_util, uint, NULL, 0444);

static void smart_eval(struct work_struct *work)
{
	bool sustained = false;
	unsigned int nr_big = 0, wakeups = 0, little_max = 0, big_max = 0;
	unsigned int win_ms = walt_ravg_window / NSEC_PER_MSEC;
	unsigned int big_busy = 0;
	bool trailblazer = false, capped, osc;
	int cpu, cl, i;

	get_online_cpus();
	read_ipc();
	man_rearrange();

	for_each_online_cpu(cpu) {
		unsigned int pct = 0;

		wakeups += xchg(&per_cpu(walt_wake_ctr, cpu), 0);
		nr_big += READ_ONCE(cpu_rq(cpu)->nr_giant);
		if (!idle_cpu(cpu))
			pct = cpu_util_freq(cpu) * 100 /
			      max(capacity_orig_of(cpu), 1UL);
		if (CL(cpu))
			big_max = max(big_max, pct);
		else
			little_max = max(little_max, pct);
	}

	for_each_online_cpu(cpu) {
		struct task_struct *p;

		if (!CL(cpu) || idle_cpu(cpu))
			continue;
		big_busy++;
		rcu_read_lock();
		p = READ_ONCE(cpu_rq(cpu)->curr);
		if (((u64)p->ravg.demand << SCHED_CAPACITY_SHIFT) >=
		    (u64)walt_ravg_window * 896 &&
		    per_cpu(ipc_ctr, cpu).ipc >= trailblazer_ipc)
			trailblazer = true;
		rcu_read_unlock();
	}
	WRITE_ONCE(walt_trailblazer_state, trailblazer);
	check_obet();
	for_each_possible_cpu(cpu)
		if (cpu < 8)
			core_util[cpu] = (core_util[cpu] * 7 +
				div_u64(READ_ONCE(cpu_rq(cpu)->prev_runnable_sum),
					walt_ravg_window >> SCHED_CAPACITY_SHIFT)) / 8;
	capped = big_thermal_capped();
	osc = oscillate_enable && capped && big_busy == 1;
	walt_lb_oscillate(oscillate_enable && capped && big_busy <= 1 && big_busy);
	walt_bus_boost(trailblazer || READ_ONCE(sysctl_sched_boost) == 4 ? 100 :
		       walt_sbt_on() ? 40 :
		       oscillate_enable && capped && big_busy == 1 ? 16 : 0);

	for (cl = 0; cl < NR_CL; cl++) {
		unsigned int thr = (cl ? cap_pct_big : cap_pct_little)[R_NONE] * 90 / 100;

		if ((cl ? big_max : little_max) < thr) {
			high_since[cl] = 0;
			continue;
		}
		if (!high_since[cl])
			high_since[cl] = jiffies | 1;
		if (time_after_eq(jiffies, high_since[cl] + msecs_to_jiffies(300)))
			sustained = true;
	}

	for (cl = 0; cl < NR_CL; cl++) {
		unsigned int *cap = cl ? cap_pct_big : cap_pct_little;
		unsigned int *lvl = cl ? ipc_big : ipc_little;
		unsigned int *lvl_pct = cl ? ipc_pct_big : ipc_pct_little;
		unsigned int pct = cap[R_NONE], ipc = 0, ipc_floor = 0;
		bool pipe = walt_pipeline_active();

		for_each_online_cpu(cpu)
			if (CL(cpu) == cl)
				ipc = max(ipc, per_cpu(ipc_ctr, cpu).ipc);


		set_reason(cl, R_BOOST, READ_ONCE(sysctl_sched_boost) == 1 ||
			   READ_ONCE(sysctl_sched_boost) == 4);
		set_reason(cl, R_SUSTAINED, sustained);
		set_reason(cl, R_BIG_TASKCNT,
			   nr_big >= big_task_cnt && wakeups < 100);
		set_reason(cl, R_TRAILBLAZER, trailblazer && !capped);
		set_reason(cl, R_SBT, walt_sbt_on());
		set_reason(cl, R_THERMAL, osc);
		set_reason(cl, R_PIPE_60, pipe && win_ms >= 16);
		set_reason(cl, R_PIPE_90, pipe && win_ms > 8 && win_ms < 16);
		set_reason(cl, R_PIPE_120, pipe && win_ms <= 8);
		set_reason(cl, R_LRPB, pipe_running_long(cl));

		for (i = 1; i < NR_REASON; i++)
			if (test_bit(i, &reason_mask[cl]))
				pct = max(pct, cap[i]);
		for (i = NR_IPC - 1; i > 0; i--) {
			if (ipc >= lvl[i]) {
				ipc_floor = lvl_pct[i];
				pct = max(pct, lvl_pct[i]);
				break;
			}
		}

		pct = smart_enable ? clamp(pct, 30U, 100U) : 100;
		if (!smart_enable)
			ipc_floor = 0;

		if (cl && smart_enable) {
			struct cpufreq_policy *lp = cpufreq_cpu_get(0);
			struct cpufreq_policy *bp = cpufreq_cpu_get(BIG_FIRST_CPU);

			if (lp && bp) {
				unsigned int khz = lp->cpuinfo.max_freq / 100 * cur_pct[0];
				unsigned int need = DIV_ROUND_UP(khz, bp->cpuinfo.max_freq / 100);

				pct = max(pct, min(need, 100U));
			}
			if (lp)
				cpufreq_cpu_put(lp);
			if (bp)
				cpufreq_cpu_put(bp);
		}
		if (pct != cur_pct[cl] || partial_capped(cl) != last_partial[cl] ||
		    ipc_floor != cur_ipc_pct[cl]) {
			WRITE_ONCE(cur_pct[cl], pct);
			WRITE_ONCE(cur_ipc_pct[cl], ipc_floor);
			last_partial[cl] = partial_capped(cl);
			cpu = cl ? BIG_FIRST_CPU : 0;
			if (cpu_online(cpu))
				cpufreq_update_policy(cpu);
		}
	}
	put_online_cpus();

	queue_delayed_work(system_freezable_wq, &smart_work,
			   msecs_to_jiffies(EVAL_MS));
}

static unsigned int walt_snap_freq(struct cpufreq_policy *policy,
				   unsigned int khz)
{
	struct cpufreq_frequency_table *pos;
	unsigned int best = policy->cpuinfo.max_freq;

	if (!policy->freq_table)
		return khz;

	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		if (pos->frequency >= khz && pos->frequency < best)
			best = pos->frequency;

	return best;
}

static int smart_adjust(struct notifier_block *nb, unsigned long event,
			void *data)
{
	struct cpufreq_policy *policy = data;
	unsigned int pct;

	if (event != CPUFREQ_ADJUST)
		return NOTIFY_OK;

	pct = READ_ONCE(cur_pct[CL(policy->cpu)]);
	if (pct < 100)
		cpufreq_verify_within_limits(policy, 0,
			walt_snap_freq(policy,
				policy->cpuinfo.max_freq / 100 * pct));
	if (partial_capped(CL(policy->cpu)))
		cpufreq_verify_within_limits(policy, 0,
			max_t(unsigned int,
				READ_ONCE(sysctl_sched_max_freq_partial_halt),
				policy->cpuinfo.max_freq / 100 *
				READ_ONCE(cur_ipc_pct[CL(policy->cpu)])));
	return NOTIFY_OK;
}

static struct notifier_block smart_nb = {
	.notifier_call = smart_adjust,
};

static struct perf_event *make_counter(int cpu, u64 config)
{
	struct perf_event_attr attr = {
		.type = PERF_TYPE_HARDWARE,
		.size = sizeof(attr),
		.config = config,
		.pinned = 1,
	};
	struct perf_event *e;

	e = perf_event_create_kernel_counter(&attr, cpu, NULL, NULL, NULL);
	if (IS_ERR(e)) {
		pr_warn("walt_smart: cpu%d pmu %llu: %ld\n",
			cpu, config, PTR_ERR(e));
		return NULL;
	}
	return e;
}

static int __init walt_smart_init(void)
{
	int cpu;

	for_each_online_cpu(cpu) {
		struct ipc_ctr *c = &per_cpu(ipc_ctr, cpu);

		c->cyc = make_counter(cpu, PERF_COUNT_HW_CPU_CYCLES);
		c->ins = make_counter(cpu, PERF_COUNT_HW_INSTRUCTIONS);
	}

	cpufreq_register_notifier(&smart_nb, CPUFREQ_POLICY_NOTIFIER);
	queue_delayed_work(system_freezable_wq, &smart_work, HZ);
	queue_delayed_work(system_freezable_wq, &pipe_work, HZ);
	return 0;
}
late_initcall_sync(walt_smart_init);

#ifdef CONFIG_DEBUG_FS
#include <linux/debugfs.h>

unsigned int debugfs_walt_features;

static ssize_t counter_read(struct file *file, char __user *buf, size_t count,
			    loff_t *ppos)
{
	char b[256];
	int len, cpu;

	len = scnprintf(b, sizeof(b),
			"walt_sched_yield_counter %u\nwalt_yield_to_sleep_counter ",
			walt_sched_yield_counter);
	for_each_possible_cpu(cpu)
		len += scnprintf(b + len, sizeof(b) - len, "%u ",
				 per_cpu(walt_yield_to_sleep, cpu));
	len += scnprintf(b + len, sizeof(b) - len, "\n");
	return simple_read_from_buffer(buf, count, ppos, b, len);
}

static const struct file_operations counter_fops = {
	.read = counter_read,
	.open = simple_open,
};

static ssize_t smart_status_read(struct file *file, char __user *buf,
				 size_t count, loff_t *ppos)
{
	char b[128];
	int len = 0, cl;

	for (cl = 0; cl < NR_CL; cl++)
		len += scnprintf(b + len, sizeof(b) - len,
				 "%d: cluster_active_reason 0x%lx\n",
				 cl, reason_mask[cl]);
	return simple_read_from_buffer(buf, count, ppos, b, len);
}

static const struct file_operations smart_status_fops = {
	.read = smart_status_read,
	.open = simple_open,
};

static int __init walt_debugfs_init(void)
{
	struct dentry *d = debugfs_create_dir("walt", NULL);

	debugfs_create_u32("walt_features", 0644, d, &debugfs_walt_features);
	debugfs_create_file("debug_counters", 0444, d, NULL, &counter_fops);
	debugfs_create_file("smart_freq_status", 0444, d, NULL, &smart_status_fops);
	return 0;
}
late_initcall(walt_debugfs_init);
#endif
