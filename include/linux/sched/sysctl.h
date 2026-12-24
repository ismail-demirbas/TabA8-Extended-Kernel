/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_SCHED_SYSCTL_H
#define _LINUX_SCHED_SYSCTL_H

#include <linux/cache.h>
#include <linux/types.h>

struct ctl_table;

#ifdef CONFIG_DETECT_HUNG_TASK
extern int	     sysctl_hung_task_check_count;
extern unsigned int  sysctl_hung_task_panic;
extern unsigned long sysctl_hung_task_timeout_secs;
extern int sysctl_hung_task_warnings;
extern int proc_dohung_task_timeout_secs(struct ctl_table *table, int write,
					 void __user *buffer,
					 size_t *lenp, loff_t *ppos);
#else
/* Avoid need for ifdefs elsewhere in the code */
enum { sysctl_hung_task_timeout_secs = 0 };
#endif

extern unsigned int sysctl_sched_latency;
extern unsigned int sysctl_sched_min_granularity;
extern unsigned int sysctl_sched_sync_hint_enable;
extern unsigned int sysctl_sched_cstate_aware;
extern unsigned int sysctl_sched_wakeup_granularity;
extern unsigned int sysctl_sched_child_runs_first;
#ifdef CONFIG_SCHED_WALT
extern unsigned int sysctl_sched_use_walt_cpu_util;
extern unsigned int sysctl_sched_use_walt_task_util;
extern unsigned int sysctl_sched_walt_init_task_load_pct;
extern unsigned int sysctl_sched_group_upmigrate;
extern unsigned int sysctl_sched_group_downmigrate;
extern unsigned int sysctl_sched_capacity_margin_down;
extern unsigned int sysctl_sched_mvp_prio;
extern unsigned int sysctl_sched_low_latency_task_threshold;
struct ctl_table;
int sched_task_param_handler(struct ctl_table *table, int write,
			     void __user *buffer, size_t *lenp, loff_t *ppos);
extern unsigned int sysctl_sched_boost;
extern unsigned int sysctl_sched_walt_rotate_big_tasks;
extern unsigned int sysctl_sched_walt_cpu_high_irqload;
extern unsigned int walt_busy_threshold;
extern unsigned int sysctl_sched_walt_cross_window_util;
extern unsigned int walt_io_is_busy;
#endif
#ifdef CONFIG_SCHED_TUNE
extern unsigned int spc_threshold;
#endif

enum sched_tunable_scaling {
	SCHED_TUNABLESCALING_NONE,
	SCHED_TUNABLESCALING_LOG,
	SCHED_TUNABLESCALING_LINEAR,
	SCHED_TUNABLESCALING_END,
};
extern enum sched_tunable_scaling sysctl_sched_tunable_scaling;

extern unsigned int sysctl_numa_balancing_scan_delay;
extern unsigned int sysctl_numa_balancing_scan_period_min;
extern unsigned int sysctl_numa_balancing_scan_period_max;
extern unsigned int sysctl_numa_balancing_scan_size;

#ifdef CONFIG_SCHED_DEBUG
extern __read_mostly unsigned int sysctl_sched_migration_cost;
extern __read_mostly unsigned int sysctl_sched_nr_migrate;
extern __read_mostly unsigned int sysctl_sched_time_avg;

int sched_proc_update_handler(struct ctl_table *table, int write,
		void __user *buffer, size_t *length,
		loff_t *ppos);
#endif

/*
 *  control realtime throttling:
 *
 *  /proc/sys/kernel/sched_rt_period_us
 *  /proc/sys/kernel/sched_rt_runtime_us
 */
extern unsigned int sysctl_sched_rt_period;
extern int sysctl_sched_rt_runtime;

#ifdef CONFIG_CFS_BANDWIDTH
extern unsigned int sysctl_sched_cfs_bandwidth_slice;
#endif

#ifdef CONFIG_SCHED_AUTOGROUP
extern unsigned int sysctl_sched_autogroup_enabled;
#endif

extern int sysctl_sched_rr_timeslice;
extern int sched_rr_timeslice;

extern int sched_rr_handler(struct ctl_table *table, int write,
		void __user *buffer, size_t *lenp,
		loff_t *ppos);

extern int sched_rt_handler(struct ctl_table *table, int write,
		void __user *buffer, size_t *lenp,
		loff_t *ppos);

extern int sysctl_numa_balancing(struct ctl_table *table, int write,
				 void __user *buffer, size_t *lenp,
				 loff_t *ppos);

extern int sysctl_schedstats(struct ctl_table *table, int write,
				 void __user *buffer, size_t *lenp,
				 loff_t *ppos);

extern unsigned int sysctl_sched_many_wakeup_threshold;

extern unsigned int sysctl_sched_boost;
struct ctl_table;
int walt_set_boost(int type);
int walt_sched_boost_handler(struct ctl_table *table, int write,
			     void __user *buffer, size_t *lenp, loff_t *ppos);

extern unsigned int sysctl_sched_idle_enough;
extern unsigned int sysctl_sched_cluster_util_thres_pct;
extern unsigned int sysctl_sched_silver_rt_spread;
extern unsigned int sysctl_sched_long_running_rt_task_ms;
int sched_long_running_rt_task_ms_handler(struct ctl_table *table, int write,
		void __user *buffer, size_t *lenp, loff_t *ppos);

extern unsigned int sysctl_sched_max_freq_partial_halt;
extern unsigned int sysctl_sched_asym_cap_sibling_mask;
extern int sysctl_sched_reduce_affinity[2];
int sched_reduce_affinity_handler(struct ctl_table *table, int write,
		void __user *buffer, size_t *lenp, loff_t *ppos);

extern unsigned int walt_quiet_state;
extern unsigned int sysctl_sched_lrpb_active_ms[3];
extern unsigned int sysctl_pipeline_busy_boost_pct;
extern bool walt_trailblazer_state;
extern unsigned int sysctl_sched_trailblazer_floor_freq[2];
extern unsigned int sysctl_sched_enforce_high_irq_cpus;

#endif /* _LINUX_SCHED_SYSCTL_H */
