#ifndef _LINUX_SCHED_CORE_CTL_NOTIF_H
#define _LINUX_SCHED_CORE_CTL_NOTIF_H

#include <linux/notifier.h>

#define CORE_CTL_NOTIF_CLUSTERS 4

struct core_ctl_notif_data {
	unsigned int nr_big;
	unsigned int coloc_load_pct;
	unsigned int ta_util_pct[CORE_CTL_NOTIF_CLUSTERS];
	unsigned int cur_cap_pct[CORE_CTL_NOTIF_CLUSTERS];
};

void walt_fill_ta_data(struct core_ctl_notif_data *data);
void core_ctl_notifier_register(struct notifier_block *n);
void core_ctl_notifier_unregister(struct notifier_block *n);

#endif
