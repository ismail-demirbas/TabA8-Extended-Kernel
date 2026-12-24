/*
 * SPDX-License-Identifier: GPL-2.0
 */

#define pr_fmt(fmt)	"sprd-core-ctl: " fmt

#include <linux/moduleparam.h>
#include <linux/sched/core_ctl_notif.h>
#include <linux/init.h>
#include <linux/notifier.h>
#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/topology.h>
#include <linux/cpufreq.h>
#include <linux/kthread.h>
#include <linux/percpu.h>
#include <linux/version.h>
#include <linux/sched.h>
#include <linux/suspend.h>
#include <uapi/linux/sched/types.h>
#include "sched.h"
#include "walt/walt.h"
#include "walt/walt_smart.h"
#include <linux/sched/rt.h>
#include <linux/capability.h>
#include <linux/pm_qos.h>
#include "walt/walt_lb.h"

/* ========================= define data struct =========================== */
enum plug_type {
	PLUGOUT,
	PLUGIN,
};

enum set_type {
	SETMAX,
	SETMIN,
};

struct cluster_data {
	bool inited;
	bool pending;
	bool enable;
	unsigned int min_cpus;
	unsigned int max_cpus;
	unsigned int active_cpus;
	unsigned int num_cpus;
	unsigned int nr_isolated_cpus;
	unsigned int need_cpus;
	unsigned int first_cpu;
	cpumask_t latest_cpumask;
	unsigned int capacity;
	unsigned int isolate_cpu_id;
	unsigned int unisolate_cpu_id;
	cpumask_t cpu_mask;
	unsigned int id;
	enum set_type settype;
	unsigned int auto_ctl;
	unsigned int busy_up_thres;
	unsigned int busy_down_thres;
	unsigned int offline_delay_ms;
	unsigned int auto_min_cpus;
	unsigned int task_thres;
	unsigned int min_partial_cpus;
	unsigned int not_preferred;
	unsigned int nrrun_cpu_mask;
	unsigned int nrrun_cpu_misfit_mask;
	unsigned int nrrun_cpu_min_misfit;
	unsigned int assist_cpu_mask;
	unsigned int assist_cpu_misfit_mask;
	unsigned int assist_cpu_min_misfit;
	unsigned long giant_ts;
	bool auto_owned;
	unsigned long need_ts;
	cpumask_t busy_mask;
	spinlock_t pending_lock;
	struct task_struct *core_ctl_thread;
	struct list_head lru;
	struct list_head cluster_node;
	struct kobject kobj;
#ifndef CONFIG_SPRD_CPU_HOTPLUG_GOV
	struct pm_qos_request pqr_min_cpus;
	struct pm_qos_request pqr_max_cpus;
	unsigned int class_id_of_pqr_min_cpus;
	unsigned int class_id_of_pqr_max_cpus;
	struct notifier_block pq_min_cpus_nb;
	struct notifier_block pq_max_cpus_nb;
#endif
};

struct cpu_data {
	bool isolated_by_us;
	int cpu;
	u64 isolate_cnt;
	struct cluster_data *cluster;
	struct list_head sib;
};

struct kobject *isolation_global_kobject;
static DEFINE_PER_CPU(struct cpu_data, cpu_state);
static DEFINE_SPINLOCK(state_lock);
#define AUTO_EVAL_MS 20
static void auto_eval(struct work_struct *work);
static DECLARE_DEFERRABLE_WORK(auto_work, auto_eval);
static LIST_HEAD(cluster_list);

static void wake_up_core_ctl_thread(struct cluster_data *state);
static unsigned int get_active_cpu_count(const struct cluster_data *cluster);

/* ========================= external call API =========================== */
/**
 * target: will be plugin or plugout target cpumask
 * maybe is one cpu, maybe >= 2cpus
 * plug_type: cpu will be plugin or plugout
 * return 0 is success,or fail.
 */
int ctrl_core_api(struct cpumask *target, int type)
{
	struct cluster_data *temp;
	unsigned int target_num = cpumask_weight(target);
	unsigned long flags;

	pr_debug("START %s, cpu_id=%u, cpu_num=%u\n",
		      type == 0 ? "isolate" : "unisolate",
		      cpumask_first(target), target_num);

	spin_lock_irqsave(&state_lock, flags);
	list_for_each_entry(temp, &cluster_list, cluster_node) {
		unsigned int cpuweight = temp->num_cpus;

		if (cpumask_intersects(target, &temp->cpu_mask) &&
		    temp->active_cpus == temp->need_cpus) {
			cpumask_and(&temp->latest_cpumask, target,
				    &temp->cpu_mask);
			target_num = cpumask_weight(&temp->latest_cpumask);

			if (type == PLUGIN) {
				temp->need_cpus += target_num;
				if (temp->need_cpus > temp->max_cpus) {
					temp->need_cpus -= target_num;
					goto err;
				}
			} else if (type == PLUGOUT) {
				temp->need_cpus -= target_num;
				if (temp->need_cpus < temp->min_cpus) {
					temp->need_cpus += target_num;
					goto err;
				}
			}

			if (unlikely(temp->active_cpus > cpuweight) ||
					temp->need_cpus == temp->active_cpus) {
				goto err;
			}

			spin_unlock_irqrestore(&state_lock, flags);
			pr_debug("start avtive_cpus=%u, need_cpus=%u\n",
					temp->active_cpus, temp->need_cpus);
			wake_up_core_ctl_thread(temp);
			return 0;
		}
	}

err:
	spin_unlock_irqrestore(&state_lock, flags);
	pr_err("START %s fail\n", type == 0 ? "isolate" : "unisolate");
	return -1;
}
EXPORT_SYMBOL_GPL(ctrl_core_api);

/**
 * cpu_num: is a cpu set,all cpu will be plugin or plugout in the cpumask
 * type: set MAX or MIN cpu num in cluster_id
 * return 0 is success,or fail.
 */
int ctrl_max_min_core_api(unsigned int cpu_num, int type,
			  unsigned int cluster_id)
{
	struct cluster_data *temp;
	unsigned long flags;

	spin_lock_irqsave(&state_lock, flags);
	list_for_each_entry(temp, &cluster_list, cluster_node) {
		pr_debug("%s:id=%u, type=%d,cpu_num=%u\n",
			      __func__, temp->id, type, cpu_num);
		if (temp->active_cpus != temp->need_cpus ||
		    temp->id != cluster_id)
			continue;

		temp->settype = type;

		if (type == SETMIN) {
			if (temp->active_cpus < cpu_num) {
				temp->need_cpus +=
					(cpu_num - temp->active_cpus);
				spin_unlock_irqrestore(&state_lock, flags);
				wake_up_core_ctl_thread(temp);
				return 0;
			}
		} else if (type == SETMAX) {
			temp->need_cpus = cpu_num;
			spin_unlock_irqrestore(&state_lock, flags);
			wake_up_core_ctl_thread(temp);
			return 0;
		}
		/*if have error, reset it.*/
		temp->settype = -1;
	}

	spin_unlock_irqrestore(&state_lock, flags);
	pr_err("%s, set fail\n", __func__);

	return 0;
}
EXPORT_SYMBOL_GPL(ctrl_max_min_core_api);

/* ========================= sysfs interface =========================== */
static ssize_t store_min_cpus(struct cluster_data *state,
			      const char *buf, size_t count)
{
	unsigned int val;
#ifdef CONFIG_SPRD_CPU_HOTPLUG_GOV
	unsigned long flags;
#endif

	if (sscanf(buf, "%u\n", &val) != 1)
		return -EINVAL;

	if (state->id == 0 && val == 0)
		return -EINVAL;
#ifndef CONFIG_SPRD_CPU_HOTPLUG_GOV
	pm_qos_update_request(&state->pqr_min_cpus, val);
#else
	spin_lock_irqsave(&state_lock, flags);
	state->min_cpus = min(val, state->max_cpus);
	spin_unlock_irqrestore(&state_lock, flags);

	ctrl_max_min_core_api(state->min_cpus, SETMIN, state->id);
#endif
	return count;
}

static ssize_t show_min_cpus(const struct cluster_data *state, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", state->min_cpus);
}

static ssize_t store_max_cpus(struct cluster_data *state,
			      const char *buf, size_t count)
{
	unsigned int val;
#ifdef CONFIG_SPRD_CPU_HOTPLUG_GOV
	unsigned long flags;
#endif

	if (sscanf(buf, "%u\n", &val) != 1)
		return -EINVAL;

	if (val == 0 && state->id == 0)
		return -EINVAL;
#ifndef CONFIG_SPRD_CPU_HOTPLUG_GOV
	pm_qos_update_request(&state->pqr_max_cpus, val);
#else
	spin_lock_irqsave(&state_lock, flags);
	val = min(val, state->num_cpus);
	state->max_cpus = val;
	state->min_cpus = min(state->min_cpus, state->max_cpus);
	spin_unlock_irqrestore(&state_lock, flags);

	ctrl_max_min_core_api(state->max_cpus, SETMAX, state->id);
#endif
	return count;
}

static ssize_t show_max_cpus(const struct cluster_data *state, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", state->max_cpus);
}

static ssize_t show_global_state(const struct cluster_data *state, char *buf)
{
	struct cpu_data *c;
	struct cluster_data *cluster;
	ssize_t count = 0;
	int cpu;
	unsigned long flags;

	spin_lock_irqsave(&state_lock, flags);
	for_each_possible_cpu(cpu) {
		c = &per_cpu(cpu_state, cpu);
		cluster = c->cluster;
		if (!cluster || !cluster->inited)
			continue;

		count += scnprintf(buf + count, PAGE_SIZE - count,
				  "CPU%u\n", cpu);
		count += scnprintf(buf + count, PAGE_SIZE - count,
				  "\tOnline: %u\n",
				  cpu_online(cpu));
		count += scnprintf(buf + count, PAGE_SIZE - count,
				  "\tIsolated: %u\n",
				  cpu_isolated(cpu));
		count += scnprintf(buf + count, PAGE_SIZE - count,
				  "\tIsolate cnt: %llu\n",
				  c->isolate_cnt);
		count += scnprintf(buf + count, PAGE_SIZE - count,
				  "\tFirst CPU: %u\n",
				  cluster->first_cpu);
		count += scnprintf(buf + count, PAGE_SIZE - count,
				  "\tCLUSTER ID: %u\n",
				  cluster->id);

		if (cpu != cluster->first_cpu)
			continue;

		count += scnprintf(buf + count, PAGE_SIZE - count,
				  "\tActive CPUs: %u\n",
				  get_active_cpu_count(cluster));
		count += scnprintf(buf + count, PAGE_SIZE - count,
				  "\tNeed CPUs: %u\n",
				  cluster->need_cpus);
		count += scnprintf(buf + count, PAGE_SIZE - count,
				  "\tNr isolated CPUs: %u\n",
				  cluster->nr_isolated_cpus);
	}
	spin_unlock_irqrestore(&state_lock, flags);

	return count;
}

static ssize_t show_need_cpus(const struct cluster_data *state, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", state->need_cpus);
}

static ssize_t show_active_cpus(const struct cluster_data *state, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", state->active_cpus);
}

static ssize_t store_enable(struct cluster_data *state,
			    const char *buf, size_t count)
{
	unsigned int val;
	bool enable;

	if (sscanf(buf, "%u\n", &val) != 1)
		return -EINVAL;

	enable = !!val;
	if (enable != state->enable)
		state->enable = enable;

	return count;
}

static ssize_t show_enable(const struct cluster_data *state, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", state->enable);
}

static ssize_t store_isolate_cpu_id(struct cluster_data *state,
			     const char *buf, size_t count)
{
	unsigned int val;
	unsigned int first_cpu = cpumask_first(&state->cpu_mask);
	unsigned int cpu_weight = cpumask_weight(&state->cpu_mask);
	cpumask_var_t target_cpumask;

	if (sscanf(buf, "%u\n", &val) != 1 ||
	   (val < first_cpu || val >= first_cpu + cpu_weight))
		return -EINVAL;

	if ((val == 0 && state->id == 0) || cpu_isolated(val))
		return -EINVAL;

	if (!zalloc_cpumask_var(&target_cpumask, GFP_KERNEL))
		return -ENOMEM;

	state->isolate_cpu_id = val;
	cpumask_set_cpu(val, target_cpumask);
	pr_debug("isolate weight=%d\n", cpumask_weight(target_cpumask));
	ctrl_core_api(target_cpumask, PLUGOUT);
	free_cpumask_var(target_cpumask);
	return count;
}

static ssize_t show_isolate_cpu_id(const struct cluster_data *state, char *buf)
{
	int j;
	ssize_t count = 0;
	cpumask_t isolate_mask;

	cpumask_and(&isolate_mask, &state->cpu_mask, cpu_isolated_mask);

	for_each_cpu(j, &isolate_mask) {
		count += scnprintf(buf + count, PAGE_SIZE - count,
				   "isolate cpu:%d\n", j);
	}

	return count;
}

static ssize_t store_unisolate_cpu_id(struct cluster_data *state,
			       const char *buf, size_t count)
{
	unsigned int val;
	cpumask_var_t target_cpumask;

	if (sscanf(buf, "%u\n", &val) != 1)
		return -EINVAL;

	if (!cpu_isolated(val))
		return -EINVAL;

	if (!zalloc_cpumask_var(&target_cpumask, GFP_KERNEL))
		return -ENOMEM;

	state->unisolate_cpu_id = val;
	cpumask_set_cpu(val, target_cpumask);
	pr_debug("unisolate weight=%d\n", cpumask_weight(target_cpumask));
	ctrl_core_api(target_cpumask, PLUGIN);
	free_cpumask_var(target_cpumask);

	return count;
}

static ssize_t show_unisolate_cpu_id(const struct cluster_data *state,
				     char *buf)
{
	int j;
	ssize_t count = 0;
	cpumask_t unisolate_mask;

	cpumask_andnot(&unisolate_mask, &state->cpu_mask, cpu_isolated_mask);

	for_each_cpu(j, &unisolate_mask) {
		count += scnprintf(buf + count, PAGE_SIZE - count,
				   "unisolate cpu:%d\n", j);
	}

	return count;
}

#define core_ctl_tunable(_name, _lo, _hi)				\
static ssize_t store_##_name(struct cluster_data *state,		\
			     const char *buf, size_t count)		\
{									\
	unsigned int val;						\
									\
	if (kstrtouint(buf, 0, &val) || val < (_lo) || val > (_hi))	\
		return -EINVAL;						\
	WRITE_ONCE(state->_name, val);					\
	return count;							\
}									\
static ssize_t show_##_name(const struct cluster_data *state, char *buf)\
{									\
	return scnprintf(buf, PAGE_SIZE, "%u\n", state->_name);		\
}

core_ctl_tunable(auto_ctl, 0, 1)
core_ctl_tunable(busy_up_thres, 0, 100)
core_ctl_tunable(busy_down_thres, 0, 100)
core_ctl_tunable(offline_delay_ms, 0, 10000)
core_ctl_tunable(auto_min_cpus, 0, state->num_cpus)
core_ctl_tunable(task_thres, 0, 64)
core_ctl_tunable(min_partial_cpus, 0, state->num_cpus)
core_ctl_tunable(not_preferred, 0, 255)
core_ctl_tunable(nrrun_cpu_mask, 0, 255)
core_ctl_tunable(nrrun_cpu_misfit_mask, 0, 255)
core_ctl_tunable(nrrun_cpu_min_misfit, 0, 64)
core_ctl_tunable(assist_cpu_mask, 0, 255)
core_ctl_tunable(assist_cpu_misfit_mask, 0, 255)
core_ctl_tunable(assist_cpu_min_misfit, 0, 64)

struct core_ctl_attr {
	struct attribute attr;
	ssize_t (*show)(const struct cluster_data *, char *);
	ssize_t (*store)(struct cluster_data *, const char *, size_t count);
};

#define core_ctl_attr_ro(_name)		\
static struct core_ctl_attr _name =	\
__ATTR(_name, 0440, show_##_name, NULL)

#define core_ctl_attr_rw(_name)			\
static struct core_ctl_attr _name =		\
__ATTR(_name, 0640, show_##_name, store_##_name)

core_ctl_attr_rw(min_cpus);
core_ctl_attr_rw(max_cpus);
core_ctl_attr_ro(need_cpus);
core_ctl_attr_ro(active_cpus);
core_ctl_attr_ro(global_state);
core_ctl_attr_rw(enable);
core_ctl_attr_rw(isolate_cpu_id);
core_ctl_attr_rw(unisolate_cpu_id);
core_ctl_attr_rw(auto_ctl);
core_ctl_attr_rw(busy_up_thres);
core_ctl_attr_rw(busy_down_thres);
core_ctl_attr_rw(offline_delay_ms);
core_ctl_attr_rw(auto_min_cpus);
core_ctl_attr_rw(task_thres);
core_ctl_attr_rw(min_partial_cpus);
core_ctl_attr_rw(not_preferred);
core_ctl_attr_rw(nrrun_cpu_mask);
core_ctl_attr_rw(nrrun_cpu_misfit_mask);
core_ctl_attr_rw(nrrun_cpu_min_misfit);
core_ctl_attr_rw(assist_cpu_mask);
core_ctl_attr_rw(assist_cpu_misfit_mask);
core_ctl_attr_rw(assist_cpu_min_misfit);

static struct attribute *default_attrs[] = {
	&min_cpus.attr,
	&max_cpus.attr,
	&need_cpus.attr,
	&active_cpus.attr,
	&global_state.attr,
	&enable.attr,
	&isolate_cpu_id.attr,
	&unisolate_cpu_id.attr,
	&auto_ctl.attr,
	&busy_up_thres.attr,
	&busy_down_thres.attr,
	&offline_delay_ms.attr,
	&auto_min_cpus.attr,
	&task_thres.attr,
	&min_partial_cpus.attr,
	&not_preferred.attr,
	&nrrun_cpu_mask.attr,
	&nrrun_cpu_misfit_mask.attr,
	&nrrun_cpu_min_misfit.attr,
	&assist_cpu_mask.attr,
	&assist_cpu_misfit_mask.attr,
	&assist_cpu_min_misfit.attr,
	NULL
};

#define to_cluster_data(k) container_of(k, struct cluster_data, kobj)
#define to_attr(a) container_of(a, struct core_ctl_attr, attr)
static ssize_t show(struct kobject *kobj, struct attribute *attr, char *buf)
{
	struct cluster_data *data = to_cluster_data(kobj);
	struct core_ctl_attr *cattr = to_attr(attr);
	ssize_t ret = -EIO;

	if (cattr->show)
		ret = cattr->show(data, buf);

	return ret;
}

static ssize_t store(struct kobject *kobj, struct attribute *attr,
		     const char *buf, size_t count)
{
	struct cluster_data *data = to_cluster_data(kobj);
	struct core_ctl_attr *cattr = to_attr(attr);
	ssize_t ret = -EIO;

	if (cattr->store)
		ret = cattr->store(data, buf, count);

	return ret;
}

static const struct sysfs_ops sysfs_ops = {
	.show	= show,
	.store	= store,
};

static struct kobj_type ktype_core_ctl = {
	.sysfs_ops	= &sysfs_ops,
	.default_attrs	= default_attrs,
};

#define define_isolation_ro(_name)		\
static struct kobj_attribute _name =		\
__ATTR(_name, 0444, show_##_name, NULL)

static ssize_t show_isolation_status(struct kobject *kobj,
			struct kobj_attribute *attr, char *buf)
{
	return sprintf(buf, "%*pbl\n", cpumask_pr_args(cpu_isolated_mask));
}
define_isolation_ro(isolation_status);

/* can add more than info. */
static const struct attribute *isolation_info[] = {
	&isolation_status.attr,
	NULL,
};

static bool is_active(const struct cpu_data *state)
{
	return cpu_online(state->cpu) && !cpu_isolated(state->cpu);
}

static unsigned int get_active_cpu_count(const struct cluster_data *cluster)
{
	return cluster->num_cpus -
				sched_isolate_count(&cluster->cpu_mask, true);
}

/* ======================= enforcement core control ====================== */
static void wake_up_core_ctl_thread(struct cluster_data *cluster)
{
	unsigned long flags;

	spin_lock_irqsave(&cluster->pending_lock, flags);
	cluster->pending = true;
	spin_unlock_irqrestore(&cluster->pending_lock, flags);

	wake_up_process(cluster->core_ctl_thread);
}

static void move_cpu_lru(struct cpu_data *state, bool forward)
{
	list_del(&state->sib);
	if (forward)
		list_add_tail(&state->sib, &state->cluster->lru);
	else
		list_add(&state->sib, &state->cluster->lru);
}

static void try_to_isolate(struct cluster_data *cluster, unsigned int need)
{
	struct cpu_data *c, *tmp;
	unsigned long flags;
	unsigned int nr_isolated = 0;
	/*
	 * Protect against entry being removed (and added at tail) by other
	 * thread (hotplug).
	 */
	spin_lock_irqsave(&state_lock, flags);
	if (cluster->not_preferred) {
		int cpu;

		for_each_cpu(cpu, &cluster->cpu_mask) {
			if (cluster->not_preferred & BIT(cpu))
				list_move(&per_cpu(cpu_state, cpu).sib,
					  &cluster->lru);
		}
	}

	list_for_each_entry_safe(c, tmp, &cluster->lru, sib) {
		if (!cluster->max_cpus && cluster->id == 0)
			break;

		if (cluster->active_cpus == need)
			break;

		if (!is_active(c))
			continue;
		/**
		 * Use the CPU mask to indicate the cpu sets that
		 * need to be isolated, because it is possible to
		 * isolate multiple cpus within a cluster at one time.
		 * lastest_cpumask is newest isolate cpu request.
		 */
		if (cluster->settype == -1) {
			const struct cpumask *ready_isolate_cpumask =
						get_cpu_mask(c->cpu);

			if (!cpumask_subset(ready_isolate_cpumask,
			    &cluster->latest_cpumask))
				continue;
		}
		spin_unlock_irqrestore(&state_lock, flags);

		pr_debug("Trying to isolate CPU%u\n", c->cpu);
		if (!sched_isolate_cpu(c->cpu)) {
			c->isolated_by_us = true;
			c->isolate_cnt++;
			move_cpu_lru(c, true);
			nr_isolated++;
			pr_debug("isolate_success: CPU%u\n", c->cpu);
		} else {
			pr_err("isolate_fail: CPU%u\n", c->cpu);
		}

		spin_lock_irqsave(&state_lock, flags);

		cluster->active_cpus = get_active_cpu_count(cluster);
	}

	cluster->nr_isolated_cpus += nr_isolated;
	cluster->settype = -1;

	/*reset core ctrl conditon if active_cpus!=need_cpus*/
	if (unlikely(cluster->need_cpus != cluster->active_cpus))
		cluster->need_cpus = cluster->active_cpus;

	spin_unlock_irqrestore(&state_lock, flags);

	pr_debug("END %s:active_cpus=%u,need_cpus=%u\n",
		      __func__, cluster->active_cpus, cluster->need_cpus);
}

static void try_to_unisolate(struct cluster_data *cluster, unsigned int need)
{
	struct cpu_data *c, *tmp;
	unsigned long flags;
	unsigned int nr_unisolated = 0;

	/*
	 * Protect against entry being removed (and added at tail) by other
	 * thread (hotplug).
	 */
	spin_lock_irqsave(&state_lock, flags);
	list_for_each_entry_safe(c, tmp, &cluster->lru, sib) {
		if (!cluster->max_cpus)
			break;

		if (!c->isolated_by_us)
			continue;

		if (cluster->settype == -1) {
			const struct cpumask *ready_unisolate_cpumask =
							get_cpu_mask(c->cpu);

			if (!cpumask_subset(ready_unisolate_cpumask,
			    &cluster->latest_cpumask))
				continue;
		}

		if (cluster->active_cpus == need)
			break;

		spin_unlock_irqrestore(&state_lock, flags);

		pr_debug("Trying to unisolate CPU%u\n", c->cpu);
		if (!sched_unisolate_cpu(c->cpu)) {
			c->isolated_by_us = false;
			c->isolate_cnt--;
			move_cpu_lru(c, false);
			nr_unisolated++;
			pr_debug("Unisolate CPU%u success\n", c->cpu);
		} else {
			pr_err("Unable to unisolate CPU%u\n", c->cpu);
		}

		spin_lock_irqsave(&state_lock, flags);

		cluster->active_cpus = get_active_cpu_count(cluster);
	}

	cluster->nr_isolated_cpus -= nr_unisolated;
	cluster->settype = -1;

	/*reset core ctrl conditon if active_cpus!=need_cpus*/
	if (unlikely(cluster->need_cpus != cluster->active_cpus))
		cluster->need_cpus = cluster->active_cpus;

	spin_unlock_irqrestore(&state_lock, flags);

	pr_debug("END %s:active_cpus=%u,need_cpus=%u\n",
		      __func__, cluster->active_cpus, cluster->need_cpus);
}

static void __ref do_core_ctl(struct cluster_data *cluster)
{
	unsigned int need = cluster->need_cpus;

	if (cluster->active_cpus > need) {
		pr_debug("start exec try_to_isolate func\n");
		try_to_isolate(cluster, need);
	} else if (cluster->active_cpus < need) {
		pr_debug("start exec try_to_unisolate func\n");
		try_to_unisolate(cluster, need);
	}
}

static int __ref try_core_ctl(void *data)
{
	struct cluster_data *cluster = data;
	unsigned long flags;

	while (1) {
		set_current_state(TASK_INTERRUPTIBLE);
		spin_lock_irqsave(&cluster->pending_lock, flags);
		if (!cluster->pending) {
			spin_unlock_irqrestore(&cluster->pending_lock, flags);
			schedule();
			if (kthread_should_stop())
				break;
			spin_lock_irqsave(&cluster->pending_lock, flags);
		}
		set_current_state(TASK_RUNNING);
		cluster->pending = false;
		spin_unlock_irqrestore(&cluster->pending_lock, flags);
		do_core_ctl(cluster);
	}

	return 0;
}

/*
 * save isolated cpumask before suspend, when system
 * will resume, should restore isolated cpumask status.
 */
static cpumask_t resume_mask;

static void keep_isolated_status(int cpu)
{
	struct cpu_data *state = &per_cpu(cpu_state, cpu);
	struct cluster_data *cluster = state->cluster;
	unsigned long flags;

	if (!sched_isolate_cpu(cpu)) {
		spin_lock_irqsave(&state_lock, flags);
		/* update cluster and cpu status info. */
		state->isolated_by_us = true;
		cluster->nr_isolated_cpus++;
		move_cpu_lru(state, false);
		cluster->active_cpus = get_active_cpu_count(cluster);
		cluster->need_cpus = cluster->active_cpus;

		spin_unlock_irqrestore(&state_lock, flags);
	}
}

static int __ref cpuhp_core_ctl_offline(unsigned int cpu);
static int isolate_pm_notifier_block(struct notifier_block *nb,
			unsigned long pm_event, void *unused)
{
	int cpu;

	switch (pm_event) {
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
	case PM_SUSPEND_PREPARE:
		cancel_delayed_work_sync(&auto_work);
		/*save isolated status before suspend*/
		cpumask_copy(&resume_mask, cpu_isolated_mask);

		for_each_isolated_cpu(cpu)
			cpuhp_core_ctl_offline(cpu);
		break;
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
	case PM_POST_SUSPEND:
		for_each_cpu(cpu, &resume_mask)
			keep_isolated_status(cpu);
		queue_delayed_work(system_freezable_wq, &auto_work,
				   msecs_to_jiffies(AUTO_EVAL_MS));
		break;
	default:
		pr_err("%s: Unknown PM request type!\n", __func__);
		break;
	}

	return 0;
}

static struct notifier_block isolate_pm_notifer = {
	.notifier_call = isolate_pm_notifier_block,
};

static int __ref cpuhp_core_ctl_online(unsigned int cpu)
{
	struct cpu_data *state = &per_cpu(cpu_state, cpu);
	struct cluster_data *cluster = state->cluster;
	unsigned long flags;

	if (unlikely(!cluster))
		return -ENODEV;

	if (unlikely(!cluster->inited))
		return 0;

	/*
	 * Moving to the end of the list should only happen in
	 * CPU_ONLINE and not on CPU_UP_PREPARE to prevent an
	 * infinite list traversal when thermal (or other entities)
	 * reject trying to online CPUs.
	 */
	spin_lock_irqsave(&state_lock, flags);
	move_cpu_lru(state, false);
	cluster->active_cpus = get_active_cpu_count(cluster);
	cluster->need_cpus = cluster->active_cpus;
	spin_unlock_irqrestore(&state_lock, flags);

	return 0;
}

static int __ref cpuhp_core_ctl_offline(unsigned int cpu)
{
	struct cpu_data *state = &per_cpu(cpu_state, cpu);
	struct cluster_data *cluster = state->cluster;
	unsigned long flags;

	if (unlikely(!cluster))
		return -ENODEV;

	if (unlikely(!cluster->inited))
		return 0;

	/*
	 * We don't want to have a CPU both offline and isolated.
	 * So unisolate a CPU that went down if it was isolated by us.
	 */
	if (state->isolated_by_us) {
		sched_unisolate_cpu_unlocked(cpu);
		state->isolated_by_us = false;
		cluster->nr_isolated_cpus--;
	} else {
		/* Move a CPU to the end of the LRU when it goes offline. */
		move_cpu_lru(state, true);
	}

	spin_lock_irqsave(&state_lock, flags);
	cluster->active_cpus = get_active_cpu_count(cluster);
	cluster->need_cpus = cluster->active_cpus;
	spin_unlock_irqrestore(&state_lock, flags);

	return 0;
}


static unsigned int cpu_busy_pct(int cpu)
{
	if (idle_cpu(cpu))
		return 0;

	return cpu_util_freq(cpu) * 100 / max(capacity_orig_of(cpu), 1UL);
}

static unsigned int nr_avg[NR_CPUS];
static unsigned int nr_peak[NR_CPUS];
static unsigned int nr_wakeups;

static void sample_nr(void)
{
	static u64 start;
	u64 now = sched_clock();
	unsigned int wakeups;
	int cpu;

	nr_wakeups = 0;
	for_each_possible_cpu(cpu) {
		walt_nr_sample(cpu, start, &nr_avg[cpu], &nr_peak[cpu], &wakeups);
		nr_wakeups += wakeups;
	}
	start = now;
}

#define MAX_NR_THRESHOLD	4
#define GIANT_OFFLINE_DELAY_MS	300

static unsigned int remote_need(struct cluster_data *c, unsigned int nr_mask,
				unsigned int misfit_mask,
				unsigned int min_misfit)
{
	unsigned int nr = 0, misfit = 0, running;
	int cpu;

	for_each_online_cpu(cpu) {
		if (cpumask_test_cpu(cpu, &c->cpu_mask))
			continue;
		running = nr_avg[cpu];
		if ((nr_mask & BIT(cpu)) && running > 1)
			nr += running - 1;
		if ((misfit_mask & BIT(cpu)) && cpu_rq(cpu)->misfit_task_load)
			misfit++;
	}

	return nr + (misfit > min_misfit ? misfit : 0);
}

static unsigned int apply_task_need(struct cluster_data *c, unsigned int busy,
				    unsigned int nr, unsigned int max_nr)
{
	unsigned int nrrun, need;

	nrrun = nr + remote_need(c, c->nrrun_cpu_mask, c->nrrun_cpu_misfit_mask,
				 c->nrrun_cpu_min_misfit);
	if (c->task_thres && nrrun >= c->task_thres)
		return c->num_cpus;

	need = busy + remote_need(c, c->assist_cpu_mask,
				  c->assist_cpu_misfit_mask,
				  c->assist_cpu_min_misfit);
	if (nrrun > need)
		need++;
	if (max_nr > MAX_NR_THRESHOLD)
		need++;
	if (!c->id) {
		unsigned int big_nr = 0, big_active = 0;
		int cpu;

		for_each_online_cpu(cpu) {
			if (cpumask_test_cpu(cpu, &c->cpu_mask) || cpu_isolated(cpu))
				continue;
			big_nr += nr_avg[cpu];
			big_active++;
		}
		if (big_nr > big_active)
			nr += big_nr - big_active;
		need = max(need, min(nr, c->num_cpus));
	}

	return need;
}

extern bool walt_obet_state;

static unsigned int eval_need(struct cluster_data *c, bool overflow)
{
	unsigned int busy = 0, nr = 0, max_nr = 0, need, floor, pct;
	unsigned int keep, idx = 0;
	int cpu;

	for_each_cpu(cpu, &c->cpu_mask) {
		if (!cpu_online(cpu) || cpu_isolated(cpu)) {
			cpumask_clear_cpu(cpu, &c->busy_mask);
			continue;
		}

		pct = cpu_busy_pct(cpu);
		if (pct >= c->busy_up_thres)
			cpumask_set_cpu(cpu, &c->busy_mask);
		else if (pct < c->busy_down_thres)
			cpumask_clear_cpu(cpu, &c->busy_mask);

		busy += cpumask_test_cpu(cpu, &c->busy_mask);
		nr += nr_avg[cpu];
		max_nr = max(max_nr, nr_peak[cpu]);
	}

	need = apply_task_need(c, busy, nr, max_nr);
	if (c->id != 0 && overflow)
		need = max(need, min(c->active_cpus + 1, c->num_cpus));

	if (walt_rotation_enabled())
		c->giant_ts = jiffies | 1;
	if (c->giant_ts &&
	    time_before(jiffies, c->giant_ts +
			msecs_to_jiffies(GIANT_OFFLINE_DELAY_MS)))
		need = c->num_cpus;

	if ((READ_ONCE(sysctl_sched_boost) &&
	     READ_ONCE(sysctl_sched_boost) != 2 &&
	     READ_ONCE(sysctl_sched_boost) != 3) ||
	    (c->id != 0 && (walt_pipeline_active() ||
			    READ_ONCE(walt_obet_state))) ||
	    walt_quiet_state)
		need = c->num_cpus;

	floor = max(c->min_cpus, c->auto_min_cpus);
	need = min(max(need, floor), c->max_cpus);
	keep = min(need + c->min_partial_cpus, c->max_cpus);

	for_each_cpu(cpu, &c->cpu_mask) {
		if (idx >= need && idx < keep && cpu_online(cpu) &&
		    !cpu_isolated(cpu))
			cpumask_set_cpu(cpu, &walt_partial_mask);
		else
			cpumask_clear_cpu(cpu, &walt_partial_mask);
		if (cpu_online(cpu) && !cpu_isolated(cpu))
			idx++;
	}

	return keep;
}

static unsigned int sbt_enable = 1;
static unsigned int sbt_pause_cpus;
static unsigned int sbt_delay_windows;
module_param(sbt_enable, uint, 0644);
module_param(sbt_pause_cpus, uint, 0644);
module_param(sbt_delay_windows, uint, 0644);

#define SBT_BUSY_PCT	20
#define SBT_UTIL	200
#define SBT_WAKEUP_LIMIT	45

static bool sbt_active;

bool walt_sbt_on(void)
{
	return READ_ONCE(sbt_active);
}

static void sbt_check(void)
{
	static unsigned int paused, windows;
	unsigned int big_nr = 0, misfit = 0, mask = READ_ONCE(sbt_pause_cpus);
	unsigned long big_cap = 0;
	bool sbt = READ_ONCE(sbt_enable);
	bool big_busy = false;
	int cpu;

	for_each_online_cpu(cpu) {
		if (!topology_physical_package_id(cpu)) {
			if (cpu_busy_pct(cpu) > SBT_BUSY_PCT)
				sbt = false;
			misfit += walt_misfit_avg(cpu);
		} else {
			big_nr += nr_avg[cpu];
			big_cap = max(big_cap, capacity_orig_of(cpu));
			if (cpu_util_freq(cpu) > SBT_UTIL)
				big_busy = true;
		}
	}
	sbt = sbt && big_nr == 1 && big_nr + misfit == 1 && big_busy &&
	      big_cap >= 700 && nr_wakeups <= SBT_WAKEUP_LIMIT;

	if (!sbt) {
		windows = 0;
		for_each_possible_cpu(cpu)
			if (paused & BIT(cpu))
				sched_unisolate_cpu(cpu);
		paused = 0;
		WRITE_ONCE(sbt_active, false);
		return;
	}

	if (!mask) {
		WRITE_ONCE(sbt_active, true);
		return;
	}

	if (paused || windows++ < READ_ONCE(sbt_delay_windows))
		return;

	for_each_online_cpu(cpu)
		if ((mask & BIT(cpu)) && !topology_physical_package_id(cpu) &&
		    cpu && !sched_isolate_cpu(cpu))
			paused |= BIT(cpu);
	WRITE_ONCE(sbt_active, true);
}

static ATOMIC_NOTIFIER_HEAD(core_ctl_notifier);

void core_ctl_notifier_register(struct notifier_block *n)
{
	atomic_notifier_chain_register(&core_ctl_notifier, n);
}
EXPORT_SYMBOL_GPL(core_ctl_notifier_register);

void core_ctl_notifier_unregister(struct notifier_block *n)
{
	atomic_notifier_chain_unregister(&core_ctl_notifier, n);
}
EXPORT_SYMBOL_GPL(core_ctl_notifier_unregister);

static void core_ctl_call_notifier(void)
{
	struct core_ctl_notif_data ndata = { 0 };

	if (!rcu_access_pointer(core_ctl_notifier.head))
		return;

	walt_fill_ta_data(&ndata);
	atomic_notifier_call_chain(&core_ctl_notifier, 0, &ndata);
}

static void auto_eval(struct work_struct *work)
{
	struct cluster_data *c, *wake[NR_CPUS];
	unsigned long flags;
	unsigned int need, nr_wake = 0, i;
	bool overflow = false;
	int cpu;

	get_online_cpus();
	sample_nr();
	spin_lock_irqsave(&state_lock, flags);

	for_each_online_cpu(cpu) {
		if (topology_physical_package_id(cpu) == 0 &&
		    cpu_busy_pct(cpu) >= 80)
			overflow = true;
	}

	list_for_each_entry(c, &cluster_list, cluster_node) {
		if (c->active_cpus != c->need_cpus)
			continue;

		if (c->auto_ctl && c->enable) {
			need = eval_need(c, overflow);
			c->auto_owned = true;
		} else if (c->auto_owned) {
			need = c->max_cpus;
			c->auto_owned = false;
			cpumask_andnot(&walt_partial_mask, &walt_partial_mask,
				       &c->cpu_mask);
		} else {
			continue;
		}

		if (need >= c->active_cpus)
			c->need_ts = jiffies;
		if (need == c->active_cpus)
			continue;
		if (need < c->active_cpus && c->auto_owned &&
		    time_before(jiffies, c->need_ts +
				msecs_to_jiffies(c->offline_delay_ms)))
			continue;

		c->need_cpus = need;
		c->settype = SETMAX;
		wake[nr_wake++] = c;
	}

	spin_unlock_irqrestore(&state_lock, flags);
	put_online_cpus();

	for (i = 0; i < nr_wake; i++)
		wake_up_core_ctl_thread(wake[i]);

	core_ctl_call_notifier();
	sbt_check();

	queue_delayed_work(system_freezable_wq, &auto_work,
			   msecs_to_jiffies(AUTO_EVAL_MS));
}

/* ============================ init code ============================== */
static void insert_cluster_by_cap(struct cluster_data *cluster)
{
	struct cluster_data *temp;

	/* bigger capacity first */
	list_for_each_entry(temp, &cluster_list, cluster_node) {
		if (temp->capacity < cluster->capacity) {
			list_add_tail(&cluster->cluster_node,
				      &temp->cluster_node);
			return;
		}
	}

	list_add_tail(&cluster->cluster_node, &cluster_list);
}

static struct cluster_data *find_cluster_by_first_cpu(unsigned int first_cpu)
{
	struct cluster_data *temp;

	list_for_each_entry(temp, &cluster_list, cluster_node) {
		if (temp->first_cpu == first_cpu)
			return temp;
	}

	return NULL;
}

#ifndef CONFIG_SPRD_CPU_HOTPLUG_GOV
static int pq_clusterx_min_cpus_handler(struct notifier_block *nb,
				unsigned long val, void *v)
{
	struct cluster_data *state = container_of(nb, struct cluster_data, pq_min_cpus_nb);
	unsigned int req = pm_qos_request(state->class_id_of_pqr_min_cpus);
	unsigned long flags;

	spin_lock_irqsave(&state_lock, flags);
	state->min_cpus = min(req, state->max_cpus);
	spin_unlock_irqrestore(&state_lock, flags);
	ctrl_max_min_core_api(state->min_cpus, SETMIN, state->id);

	return 0;
}

static int pq_clusterx_max_cpus_handler(struct notifier_block *nb,
				unsigned long val, void *v)
{
	struct cluster_data *state = container_of(nb, struct cluster_data, pq_max_cpus_nb);
	unsigned int req = pm_qos_request(state->class_id_of_pqr_max_cpus);
	unsigned long flags;

	spin_lock_irqsave(&state_lock, flags);
	state->max_cpus = min(req, state->num_cpus);
	state->min_cpus = min(state->min_cpus, state->max_cpus);
	spin_unlock_irqrestore(&state_lock, flags);
	ctrl_max_min_core_api(state->max_cpus, SETMAX, state->id);

	return 0;
}
#endif

static int cluster_init(const struct cpumask *mask)
{
	struct device *dev;
	struct task_struct *thread;
	unsigned int first_cpu = cpumask_first(mask);
	struct cluster_data *cluster;
	struct cpu_data *state;
	int cpu;
	struct sched_param param = { .sched_priority = MAX_RT_PRIO - 1 };
	int ret;

	/* cluster data has been inited */
	if (find_cluster_by_first_cpu(first_cpu))
		return 0;

	dev = get_cpu_device(first_cpu);
	if (!dev) {
		pr_err("fail to get cpu device\n");
		return -ENODEV;
	}

	pr_debug("Creating CPU group %d\n", first_cpu);

	cluster = devm_kzalloc(dev, sizeof(*cluster), GFP_KERNEL);
	if (!cluster)
		return -ENOMEM;

	cpumask_copy(&cluster->cpu_mask, mask);
	cluster->num_cpus = cpumask_weight(mask);
	cluster->first_cpu = first_cpu;
	cluster->max_cpus = cluster->num_cpus;
	cluster->need_cpus = cluster->num_cpus;
	cluster->nr_isolated_cpus = 0;
	cluster->enable = true;
	cluster->id = topology_physical_package_id(first_cpu);
	cluster->min_cpus = (cluster->id == 0) ? 1 : 0;
	cluster->settype = -1;
	cluster->isolate_cpu_id = -1;
	cluster->unisolate_cpu_id = -1;
	cluster->auto_ctl = 1;
	cluster->busy_up_thres = 60;
	cluster->busy_down_thres = 30;
	cluster->offline_delay_ms = 100;
	cluster->auto_min_cpus = (cluster->id == 0) ? cluster->num_cpus : 0;
	cluster->need_ts = jiffies;
	cluster->capacity = capacity_orig_of(first_cpu);
	INIT_LIST_HEAD(&cluster->lru);
	spin_lock_init(&cluster->pending_lock);

#ifndef CONFIG_SPRD_CPU_HOTPLUG_GOV
	cluster->class_id_of_pqr_max_cpus = 0;
	cluster->class_id_of_pqr_min_cpus = 0;
	if (cluster->id == CPU_CLUSTER0) {
		cluster->class_id_of_pqr_max_cpus = PM_QOS_CLUSTER0_CORE_MAX;
		cluster->class_id_of_pqr_min_cpus = PM_QOS_CLUSTER0_CORE_MIN;
	} else if (cluster->id == CPU_CLUSTER1) {
		cluster->class_id_of_pqr_max_cpus = PM_QOS_CLUSTER1_CORE_MAX;
		cluster->class_id_of_pqr_min_cpus = PM_QOS_CLUSTER1_CORE_MIN;
	} else if (cluster->id == CPU_CLUSTER2) {
		cluster->class_id_of_pqr_max_cpus = PM_QOS_CLUSTER2_CORE_MAX;
		cluster->class_id_of_pqr_min_cpus = PM_QOS_CLUSTER2_CORE_MIN;
	} else
		pr_warn("more cluster id is not support yet!\n");
	if (cluster->class_id_of_pqr_max_cpus != 0) {
		cluster->pq_max_cpus_nb = (struct notifier_block) {
			.notifier_call = pq_clusterx_max_cpus_handler,
		};
		pm_qos_add_notifier(cluster->class_id_of_pqr_max_cpus, &cluster->pq_max_cpus_nb);
		pm_qos_add_request(&cluster->pqr_max_cpus, cluster->class_id_of_pqr_max_cpus,
				PM_QOS_CPU_CORE_MAX_DEFAULT_VALUE);
	}
	if (cluster->class_id_of_pqr_min_cpus != 0) {
		cluster->pq_min_cpus_nb = (struct notifier_block) {
			.notifier_call = pq_clusterx_min_cpus_handler,
		};
		pm_qos_add_notifier(cluster->class_id_of_pqr_min_cpus, &cluster->pq_min_cpus_nb);
		pm_qos_add_request(&cluster->pqr_min_cpus, cluster->class_id_of_pqr_min_cpus,
				PM_QOS_CPU_CORE_MIN_DEFAULT_VALUE);
	}
#endif

	for_each_cpu(cpu, mask) {
		state = &per_cpu(cpu_state, cpu);
		state->cluster = cluster;
		state->cpu = cpu;
		list_add(&state->sib, &cluster->lru);
	}
	cluster->active_cpus = get_active_cpu_count(cluster);

	thread = kthread_run(try_core_ctl, (void *) cluster,
			     "core_ctl/%d", first_cpu);
	if (IS_ERR(thread)) {
		pr_err("thread create err\n");
		return PTR_ERR(thread);
	}

	ret = sched_setscheduler_nocheck(thread, SCHED_FIFO, &param);
	if (ret) {
		kthread_stop(thread);
		pr_err("failed set SCHED_FIFO in cluster%u\n",
			     cluster->id);
		return ret;
	}

	cluster->core_ctl_thread = thread;

	wake_up_process(thread);

	cluster->inited = true;

	insert_cluster_by_cap(cluster);

	ret = kobject_init_and_add(&cluster->kobj, &ktype_core_ctl,
			isolation_global_kobject, "core_crl_cluster%d", cluster->id);
	if (ret)
		kobject_put(&cluster->kobj);

	return ret;
}

static int __init core_ctl_init(void)
{
	int cpu;
	int ret = 0;

	cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN, "core_ctl:online",
				  cpuhp_core_ctl_online, NULL);

	cpuhp_setup_state_nocalls(CPUHP_CORE_CTL_ISOLATION_DEAD,
				  "core_ctl:dead", NULL,
				  cpuhp_core_ctl_offline);
	pr_debug("sprd_core_ctl feature start init\n");

	isolation_global_kobject = kobject_create_and_add("sprd_isolation",
						&cpu_subsys.dev_root->kobj);
	if (!isolation_global_kobject) {
		pr_err("create isolation_global_kobject fail\n");
		ret = -ENOMEM;
		goto out;
	}

	ret = sysfs_create_files(isolation_global_kobject, isolation_info);
	if (ret) {
		pr_err("create isolation status info fail\n");
		ret = -ENOMEM;
		goto sysfs_error;
	}

	cpu_maps_update_begin();
	for_each_online_cpu(cpu) {
		ret = cluster_init(topology_core_cpumask(cpu));
		if (ret) {
			pr_err("create core ctl group%d failed: %d\n",
			       cpu, ret);
			goto cluster_init_error;
		}
	}
	cpu_maps_update_done();

	/*
	 * when system will enter suspend mode,
	 * all isolation cpu should be unisolated.
	 */
	ret = register_pm_notifier(&isolate_pm_notifer);
	if (ret)
		pr_err("register pm notifier failed %d\n", ret);

	queue_delayed_work(system_freezable_wq, &auto_work,
			   msecs_to_jiffies(AUTO_EVAL_MS));

	return ret;

cluster_init_error:
	sysfs_remove_file(isolation_global_kobject, isolation_info[0]);
	cpu_maps_update_done();
sysfs_error:
	kobject_put(isolation_global_kobject);
out:
	return ret;
}

late_initcall(core_ctl_init);

bool walt_is_state1(void)
{
	struct cluster_data *c;
	bool any = false;
	int cpu;

	list_for_each_entry(c, &cluster_list, cluster_node) {
		if (!c->min_partial_cpus)
			continue;

		for_each_cpu(cpu, &c->cpu_mask) {
			any = true;
			if (!cpu_isolated(cpu) &&
			    !cpumask_test_cpu(cpu, &walt_partial_mask))
				return false;
		}
	}

	return any;
}
