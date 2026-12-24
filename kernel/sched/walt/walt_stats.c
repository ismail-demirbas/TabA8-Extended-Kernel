// SPDX-License-Identifier: GPL-2.0-only
#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/mutex.h>
#include <linux/percpu.h>
#include <linux/perf_event.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/sysctl.h>
#include <trace/events/power.h>

#include "walt_stats.h"

#define NR_SLOTS 32

static const char * const instr_names[WI_NR] = {
	"try_yield", "update_task_ravg", "lb_can_migrate", "lb_need_kick",
	"lb_tick", "update_single", "update_shared", "eas_cpu",
	"lb_newidle", "lb_busiest", "select_task_rq_rt",
};
static u32 instr_enabled;
static DEFINE_PER_CPU(u64 [WI_NR], instr_total);
static DEFINE_PER_CPU(u64 [WI_NR], instr_calls);

static bool read_ins(int cpu, u64 *val)
{
	struct perf_event *e = walt_ins_event(cpu);
	u64 en, run;

	return e && !perf_event_read_local(e, val, &en, &run);
}

struct walt_instr_scope walt_instr_begin(int id)
{
	struct walt_instr_scope s = { .cpu = -1, .id = id };
	int cpu;

	if (likely(!READ_ONCE(instr_enabled)))
		return s;

	cpu = get_cpu();
	if (read_ins(cpu, &s.start))
		s.cpu = cpu;
	put_cpu();
	return s;
}

void walt_instr_end(struct walt_instr_scope *s)
{
	u64 now;

	if (likely(s->cpu < 0))
		return;

	if (get_cpu() == s->cpu && read_ins(s->cpu, &now)) {
		this_cpu_add(instr_total[s->id], now - s->start);
		this_cpu_inc(instr_calls[s->id]);
	}
	put_cpu();
}

static int instr_show(struct seq_file *m, void *v)
{
	int id, cpu;

	for (id = 0; id < WI_NR; id++) {
		u64 total = 0, calls = 0;

		for_each_possible_cpu(cpu) {
			total += per_cpu(instr_total, cpu)[id];
			calls += per_cpu(instr_calls, cpu)[id];
		}
		seq_printf(m, "%-20s calls=%llu instr=%llu per_call=%llu\n",
			   instr_names[id], calls, total,
			   calls ? div64_u64(total, calls) : 0);
	}
	return 0;
}

static int instr_open(struct inode *inode, struct file *file)
{
	return single_open(file, instr_show, NULL);
}

static ssize_t instr_write(struct file *file, const char __user *buf,
			   size_t count, loff_t *ppos)
{
	u32 val;
	int cpu, ret = kstrtou32_from_user(buf, count, 0, &val);

	if (ret)
		return ret;

	for_each_possible_cpu(cpu) {
		memset(per_cpu(instr_total, cpu), 0, sizeof(u64) * WI_NR);
		memset(per_cpu(instr_calls, cpu), 0, sizeof(u64) * WI_NR);
	}
	WRITE_ONCE(instr_enabled, !!val);
	return count;
}

static const struct file_operations instr_fops = {
	.open = instr_open,
	.read = seq_read,
	.write = instr_write,
	.llseek = seq_lseek,
	.release = single_release,
};

struct freq_stat {
	raw_spinlock_t lock;
	u64 last;
	unsigned int freq;
	bool idle;
	unsigned int slot_freq[NR_SLOTS];
	u64 slot_ns[NR_SLOTS];
	u64 min_ns, max_ns;
};
static DEFINE_PER_CPU(struct freq_stat, freq_stat);
static int freq_time_on, cal_on, lb_on, idle_probe_on;
static atomic64_t active_mig[NR_CPUS], idle_mig[NR_CPUS];
static DEFINE_MUTEX(stats_lock);
static char dump[PAGE_SIZE * 2];

static void account(int cpu, int idle)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get_raw(cpu);
	struct freq_stat *st = &per_cpu(freq_stat, cpu);
	unsigned long flags;
	u64 now, delta;
	int i;

	if (!policy)
		return;

	raw_spin_lock_irqsave(&st->lock, flags);
	now = sched_clock();
	delta = st->last ? now - st->last : 0;

	for (i = 0; !st->idle && st->freq && i < NR_SLOTS; i++) {
		if (!st->slot_freq[i])
			st->slot_freq[i] = st->freq;
		if (st->slot_freq[i] == st->freq) {
			st->slot_ns[i] += delta;
			break;
		}
	}
	if (st->freq && st->freq == policy->min)
		st->min_ns += delta;
	if (st->freq && st->freq == policy->max)
		st->max_ns += delta;

	st->last = now;
	st->freq = policy->cur;
	if (idle >= 0)
		st->idle = idle;
	raw_spin_unlock_irqrestore(&st->lock, flags);
}

void walt_stats_freq(struct cpufreq_policy *policy)
{
	int cpu;

	if (!READ_ONCE(idle_probe_on))
		return;

	for_each_cpu(cpu, policy->cpus)
		account(cpu, -1);
}

static void idle_probe(void *unused, unsigned int state, unsigned int cpu)
{
	account(cpu, state != PWR_EVENT_EXIT);
}

static void update_idle_probe(void)
{
	bool want = freq_time_on || cal_on;
	int cpu;

	if (want == idle_probe_on)
		return;

	if (want) {
		for_each_possible_cpu(cpu) {
			struct freq_stat *st = &per_cpu(freq_stat, cpu);

			st->last = 0;
			st->freq = 0;
			st->idle = false;
			memset(st->slot_freq, 0, sizeof(st->slot_freq));
			memset(st->slot_ns, 0, sizeof(st->slot_ns));
			st->min_ns = 0;
			st->max_ns = 0;
		}
		if (register_trace_cpu_idle(idle_probe, NULL))
			return;
		WRITE_ONCE(idle_probe_on, 1);
		for_each_online_cpu(cpu)
			account(cpu, -1);
	} else {
		WRITE_ONCE(idle_probe_on, 0);
		unregister_trace_cpu_idle(idle_probe, NULL);
	}
}

void walt_stats_migration(int cpu, bool active)
{
	if (READ_ONCE(lb_on))
		atomic64_inc(active ? &active_mig[cpu] : &idle_mig[cpu]);
}

static int reason_on;
static unsigned int reason_cnt[FR_NR][2];
static const char * const reason_names[FR_NR] = {
	"LOAD", "BTR", "PL", "EARLY_DET", "RTG_BOOST", "HISPEED", "NWD",
	"FREQ_AGR", "KSOFTIRQD", "TT_LOAD", "SUH", "ADAPTIVE_LOW",
	"ADAPTIVE_HIGH", "SMART_FREQ", "HIGH_PERF_CAP", "PARTIAL_HALT_CAP",
	"TRAILBLAZER_STATE", "TRAILBLAZER_CPU", "ADAPTIVE_LVL_1",
	"IPC_SMART_FREQ", "UCLAMP", "PIPELINE_BUSY",
};

void walt_stats_reason(int cl, unsigned long why)
{
	int i;

	if (!READ_ONCE(reason_on))
		return;

	if (!why) {
		reason_cnt[FR_LOAD][cl]++;
		return;
	}
	for_each_set_bit(i, &why, FR_NR)
		reason_cnt[i][cl]++;
}

static int transition_cb(struct notifier_block *nb, unsigned long event,
			 void *data)
{
	struct cpufreq_freqs *freqs = data;
	struct cpufreq_policy *policy;

	if (event != CPUFREQ_POSTCHANGE)
		return NOTIFY_OK;

	policy = cpufreq_cpu_get_raw(freqs->cpu);
	if (policy && READ_ONCE(idle_probe_on))
		account(freqs->cpu, -1);
	return NOTIFY_OK;
}

static struct notifier_block transition_nb = {
	.notifier_call = transition_cb,
};

static void build_dump(int *flag)
{
	int len = 0, cpu, i;

	if (flag == &reason_on) {
		for (i = 0; i < FR_NR; i++)
			len += scnprintf(dump + len, sizeof(dump) - len,
					 "%s %u %u\n", reason_names[i],
					 reason_cnt[i][0], reason_cnt[i][1]);
		return;
	}

	if (flag == &lb_on) {
		len += scnprintf(dump + len, sizeof(dump) - len, "active ");
		for_each_possible_cpu(cpu)
			len += scnprintf(dump + len, sizeof(dump) - len, "%lld ",
					 (long long)atomic64_read(&active_mig[cpu]));
		len += scnprintf(dump + len, sizeof(dump) - len, "\nidle ");
		for_each_possible_cpu(cpu)
			len += scnprintf(dump + len, sizeof(dump) - len, "%lld ",
					 (long long)atomic64_read(&idle_mig[cpu]));
		return;
	}

	for_each_online_cpu(cpu) {
		struct freq_stat *st = &per_cpu(freq_stat, cpu);

		account(cpu, -1);
		if (flag == &cal_on) {
			len += scnprintf(dump + len, sizeof(dump) - len,
					 "cpu%d min_freq_ns: %llu max_freq_ns: %llu\n",
					 cpu, st->min_ns, st->max_ns);
			continue;
		}
		len += scnprintf(dump + len, sizeof(dump) - len, "cpu%d\n", cpu);
		for (i = 0; i < NR_SLOTS && st->slot_freq[i]; i++)
			len += scnprintf(dump + len, sizeof(dump) - len,
					 "%uKHz %llu\n", st->slot_freq[i],
					 st->slot_ns[i]);
	}
}

static int stats_handler(struct ctl_table *table, int write,
			 void __user *buffer, size_t *lenp, loff_t *ppos)
{
	int *flag = table->data;
	struct ctl_table tmp = *table;
	int ret;

	mutex_lock(&stats_lock);
	if (write || !*flag) {
		ret = proc_dointvec(&tmp, write, buffer, lenp, ppos);
		if (write && !ret)
			update_idle_probe();
	} else {
		build_dump(flag);
		tmp.data = dump;
		tmp.maxlen = sizeof(dump);
		ret = proc_dostring(&tmp, write, buffer, lenp, ppos);
	}
	mutex_unlock(&stats_lock);
	return ret;
}

#define STAT_ENTRY(n, v) \
	{ .procname = n, .data = &v, .maxlen = sizeof(int), .mode = 0644, \
	  .proc_handler = stats_handler }

static struct ctl_table stats_table[] = {
	STAT_ENTRY("freq_time", freq_time_on),
	STAT_ENTRY("freq_reason", reason_on),
	STAT_ENTRY("lb_debug_counters", lb_on),
	STAT_ENTRY("cal_min_max_freq", cal_on),
	{ }
};

static struct ctl_table stats_root[] = {
	{ .procname = "walt_stats", .mode = 0555, .child = stats_table },
	{ }
};

static int __init walt_stats_init(void)
{
	int cpu;

	for_each_possible_cpu(cpu)
		raw_spin_lock_init(&per_cpu(freq_stat, cpu).lock);

	cpufreq_register_notifier(&transition_nb, CPUFREQ_TRANSITION_NOTIFIER);
	register_sysctl_table(stats_root);
	debugfs_create_file("walt_instr_cnt", 0644, NULL, NULL, &instr_fops);
	return 0;
}
late_initcall(walt_stats_init);
