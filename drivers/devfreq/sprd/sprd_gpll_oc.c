#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/clk.h>
#include <linux/devfreq.h>

#define GPLL_MIN_HZ	850000000UL
#define GPLL_MAX_HZ	1000000000UL

struct gpll_oc {
	struct clk *gpll;
	struct devfreq *devfreq;
	struct notifier_block nb;
};

static unsigned int native_cnt;
static unsigned int fixed_cnt;
module_param(native_cnt, uint, 0444);
module_param(fixed_cnt, uint, 0444);

static int gpll_oc_notify(struct notifier_block *nb, unsigned long event,
			  void *data)
{
	struct gpll_oc *o = container_of(nb, struct gpll_oc, nb);
	struct devfreq_freqs *f = data;
	unsigned long hz, cur;
	int ret;

	if (event != DEVFREQ_POSTCHANGE)
		return NOTIFY_DONE;
	if (f->new < GPLL_MIN_HZ)
		return NOTIFY_DONE;

	hz = min_t(unsigned long, f->new, GPLL_MAX_HZ);

	cur = clk_get_rate(o->gpll);
	if (abs((long)(cur - hz)) < 1000000L) {
		native_cnt++;
		return NOTIFY_DONE;
	}

	ret = clk_set_rate(o->gpll, hz);
	if (ret)
		pr_warn("sprd_gpll_oc: gpll %lu Hz failed %d\n", hz, ret);
	else
		fixed_cnt++;
	return NOTIFY_OK;
}

static int gpll_oc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpll_oc *o;

	o = devm_kzalloc(dev, sizeof(*o), GFP_KERNEL);
	if (!o)
		return -ENOMEM;

	o->gpll = devm_clk_get(dev, NULL);
	if (IS_ERR(o->gpll))
		return PTR_ERR(o->gpll);

	o->devfreq = devfreq_get_devfreq_by_phandle(dev, 0);
	if (IS_ERR(o->devfreq))
		return PTR_ERR(o->devfreq);

	o->nb.notifier_call = gpll_oc_notify;
	return devm_devfreq_register_notifier(dev, o->devfreq, &o->nb,
					      DEVFREQ_TRANSITION_NOTIFIER);
}

static const struct of_device_id gpll_oc_ids[] = {
	{ .compatible = "sprd,gpll-oc" },
	{ }
};

static struct platform_driver gpll_oc_driver = {
	.probe = gpll_oc_probe,
	.driver = {
		.name = "sprd_gpll_oc",
		.of_match_table = gpll_oc_ids,
	},
};
builtin_platform_driver(gpll_oc_driver);
