#ifndef __WALT_SMART_H
#define __WALT_SMART_H

#include <linux/percpu.h>
#include <linux/sched.h>

DECLARE_PER_CPU(unsigned int, walt_wake_ctr);
int walt_pipeline_cpu(struct task_struct *p);
bool walt_pipeline_active(void);
int walt_pipeline_set(struct task_struct *p, bool on);

#endif
