#ifndef _WALT_STATS_H
#define _WALT_STATS_H

#include <linux/types.h>

struct cpufreq_policy;
struct perf_event;

enum walt_instr_id {
	WI_try_yield, WI_update_task_ravg, WI_lb_can_migrate, WI_lb_need_kick,
	WI_lb_tick, WI_update_single, WI_update_shared, WI_eas_cpu,
	WI_lb_newidle, WI_lb_busiest, WI_select_task_rq_rt, WI_NR
};

struct walt_instr_scope {
	u64 start;
	int cpu;
	int id;
};

struct walt_instr_scope walt_instr_begin(int id);
void walt_instr_end(struct walt_instr_scope *s);
struct perf_event *walt_ins_event(int cpu);
void walt_stats_freq(struct cpufreq_policy *policy);
void walt_stats_migration(int cpu, bool active);
void walt_stats_reason(int cl, unsigned long why);

enum walt_freq_reason {
	FR_LOAD, FR_BTR, FR_PL, FR_ED, FR_RTG, FR_HISPEED, FR_NWD, FR_AGR,
	FR_KSOFTIRQD, FR_TT, FR_SUH, FR_AD_LOW, FR_AD_HIGH, FR_SMART,
	FR_HIGH_PERF, FR_PARTIAL, FR_TB_STATE, FR_TB_CPU, FR_AD_LVL1,
	FR_IPC, FR_UCLAMP, FR_PIPE, FR_NR
};

#define WALT_INSTR(name) \
	struct walt_instr_scope __wi __attribute__((cleanup(walt_instr_end))) = \
		walt_instr_begin(WI_##name)

#endif
