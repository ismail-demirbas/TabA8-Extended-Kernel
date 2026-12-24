#include <linux/spinlock.h>
#include <linux/sysctl.h>
#include <linux/sched/sysctl.h>

#include "../sched.h"

#define WALT_BOOST_MAX 5

static DEFINE_SPINLOCK(boost_lock);
static int boost_ref[WALT_BOOST_MAX + 1];

static void walt_boost_update(void)
{
	int i, eff = 0;

	for (i = 1; i <= WALT_BOOST_MAX; i++) {
		if (boost_ref[i]) {
			eff = i;
			break;
		}
	}
	WRITE_ONCE(sysctl_sched_boost, eff);
}

int walt_set_boost(int type)
{
	unsigned long flags;
	int i;

	if (type < -WALT_BOOST_MAX || type > WALT_BOOST_MAX)
		return -EINVAL;

	spin_lock_irqsave(&boost_lock, flags);
	if (!type) {
		for (i = 1; i <= WALT_BOOST_MAX; i++)
			boost_ref[i] = 0;
	} else if (type > 0) {
		boost_ref[type]++;
	} else if (boost_ref[-type] > 0) {
		boost_ref[-type]--;
	}
	walt_boost_update();
	spin_unlock_irqrestore(&boost_lock, flags);
	return 0;
}

int walt_sched_boost_handler(struct ctl_table *table, int write,
			     void __user *buffer, size_t *lenp, loff_t *ppos)
{
	int val = READ_ONCE(sysctl_sched_boost);
	struct ctl_table tmp = *table;
	int ret;

	tmp.data = &val;
	ret = proc_dointvec(&tmp, write, buffer, lenp, ppos);
	if (ret || !write)
		return ret;

	return walt_set_boost(val);
}
