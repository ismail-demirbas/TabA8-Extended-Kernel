#ifndef __WALT_LB_H
#define __WALT_LB_H

#include <linux/cpumask.h>
#include <linux/sched.h>

struct rq;

int walt_lb_newidle(struct rq *this_rq);
int walt_lb_busiest(int dst_cpu, const struct cpumask *group,
		    const struct cpumask *allowed, bool newidle);
bool walt_lb_can_migrate(struct task_struct *p, int dst_cpu);
bool walt_lb_need_kick(struct rq *rq);
int walt_lb_find_ilb(const struct cpumask *idle);
void walt_lb_tick(struct rq *rq);
void walt_lb_oscillate(bool on);
bool walt_lb_throttled(struct task_struct *p, int src_cpu, int dst_cpu);

int walt_per_task_boost(struct task_struct *p);
int walt_eas_cpu(struct task_struct *p, int cpu, int prev_cpu, int sync);

extern cpumask_t walt_reserved_mask;

extern cpumask_t walt_partial_mask;
void walt_nr_sample(int cpu, u64 period_start, unsigned int *avg,
		    unsigned int *peak, unsigned int *wakeups);

#endif
