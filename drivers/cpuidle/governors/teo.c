// SPDX-License-Identifier: GPL-2.0
#include <linux/cpu.h>
#include <linux/cpuidle.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/pm_qos.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/tick.h>

#define PULSE		1024
#define DECAY_SHIFT	3
#define NR_RECENT	9
#define TEO_TICK_US	((unsigned int)(TICK_NSEC / NSEC_PER_USEC))

struct teo_bin {
	unsigned int intercepts;
	unsigned int hits;
	unsigned int recent;
};

struct teo_cpu {
	u64 start_ns;
	s64 time_span_us;
	s64 sleep_length_us;
	struct teo_bin state_bins[CPUIDLE_STATE_MAX];
	unsigned int total;
	int last_state_idx;
	int next_recent_idx;
	int recent_idx[NR_RECENT];
};

static DEFINE_PER_CPU(struct teo_cpu, teo_cpus);

static bool teo_disabled(struct cpuidle_driver *drv,
			 struct cpuidle_device *dev, int i)
{
	return drv->states[i].disabled || dev->states_usage[i].disable;
}

static void teo_update(struct cpuidle_driver *drv, struct cpuidle_device *dev)
{
	struct teo_cpu *cpu_data = per_cpu_ptr(&teo_cpus, dev->cpu);
	int i, idx_timer = 0, idx_duration = 0;
	s64 measured_us;

	if (cpu_data->time_span_us >= cpu_data->sleep_length_us) {
		measured_us = S64_MAX;
	} else {
		unsigned int lat_us = drv->states[cpu_data->last_state_idx].exit_latency;

		measured_us = dev->last_residency;
		if (measured_us >= lat_us)
			measured_us -= lat_us / 2;
		else
			measured_us /= 2;
	}

	cpu_data->total = 0;

	for (i = 0; i < drv->state_count; i++) {
		s64 target_us = drv->states[i].target_residency;
		struct teo_bin *bin = &cpu_data->state_bins[i];

		bin->hits -= bin->hits >> DECAY_SHIFT;
		bin->intercepts -= bin->intercepts >> DECAY_SHIFT;

		cpu_data->total += bin->hits + bin->intercepts;

		if (target_us <= cpu_data->sleep_length_us) {
			idx_timer = i;
			if (target_us <= measured_us)
				idx_duration = i;
		}
	}

	i = cpu_data->next_recent_idx++;
	if (cpu_data->next_recent_idx >= NR_RECENT)
		cpu_data->next_recent_idx = 0;

	if (cpu_data->recent_idx[i] >= 0)
		cpu_data->state_bins[cpu_data->recent_idx[i]].recent--;

	if (idx_timer == idx_duration) {
		cpu_data->state_bins[idx_timer].hits += PULSE;
		cpu_data->recent_idx[i] = -1;
	} else {
		cpu_data->state_bins[idx_duration].intercepts += PULSE;
		cpu_data->state_bins[idx_duration].recent++;
		cpu_data->recent_idx[i] = idx_duration;
	}

	cpu_data->total += PULSE;
}

static bool teo_time_ok(u64 interval_us)
{
	return !tick_nohz_tick_stopped() || interval_us >= TEO_TICK_US;
}

static s64 teo_middle_of_bin(int idx, struct cpuidle_driver *drv)
{
	return (drv->states[idx].target_residency +
		drv->states[idx + 1].target_residency) / 2;
}

static int teo_find_shallower_state(struct cpuidle_driver *drv,
				    struct cpuidle_device *dev, int state_idx,
				    s64 duration_us)
{
	int i;

	for (i = state_idx - 1; i >= 0; i--) {
		if (teo_disabled(drv, dev, i))
			continue;

		state_idx = i;
		if (drv->states[i].target_residency <= duration_us)
			break;
	}
	return state_idx;
}

static int teo_latency_req(unsigned int cpu)
{
	int req = pm_qos_request(PM_QOS_CPU_DMA_LATENCY);
	int resume = dev_pm_qos_raw_read_value(get_cpu_device(cpu));

	if (resume && resume < req)
		req = resume;

	return req;
}

static int teo_select(struct cpuidle_driver *drv, struct cpuidle_device *dev,
		      bool *stop_tick)
{
	struct teo_cpu *cpu_data = per_cpu_ptr(&teo_cpus, dev->cpu);
	int latency_req = teo_latency_req(dev->cpu);
	unsigned int idx_intercept_sum = 0;
	unsigned int intercept_sum = 0;
	unsigned int idx_recent_sum = 0;
	unsigned int recent_sum = 0;
	unsigned int idx_hit_sum = 0;
	unsigned int hit_sum = 0;
	int constraint_idx = 0;
	int idx0 = 0, idx = -1;
	bool alt_intercepts, alt_recent;
	ktime_t delta_tick;
	s64 duration_us, delta_tick_us;
	int i;

	if (cpu_data->last_state_idx >= 0) {
		teo_update(drv, dev);
		cpu_data->last_state_idx = -1;
	}

	cpu_data->start_ns = local_clock();

	duration_us = ktime_to_us(tick_nohz_get_sleep_length(&delta_tick));
	delta_tick_us = ktime_to_us(delta_tick);
	cpu_data->sleep_length_us = duration_us;

	if (drv->state_count < 2) {
		idx = 0;
		goto end;
	}
	if (!teo_disabled(drv, dev, 0)) {
		idx = 0;
		if (drv->states[1].target_residency > duration_us)
			goto end;
	}

	for (i = 1; i < drv->state_count; i++) {
		struct teo_bin *prev_bin = &cpu_data->state_bins[i - 1];
		struct cpuidle_state *s = &drv->states[i];

		intercept_sum += prev_bin->intercepts;
		hit_sum += prev_bin->hits;
		recent_sum += prev_bin->recent;

		if (teo_disabled(drv, dev, i))
			continue;

		if (idx < 0) {
			idx = i;
			idx0 = i;
		}

		if (s->target_residency > duration_us)
			break;

		idx = i;

		if (s->exit_latency <= latency_req)
			constraint_idx = i;

		idx_intercept_sum = intercept_sum;
		idx_hit_sum = hit_sum;
		idx_recent_sum = recent_sum;
	}

	if (idx < 0) {
		idx = 0;
		goto end;
	} else if (idx == idx0) {
		goto end;
	}

	alt_intercepts = 2 * idx_intercept_sum > cpu_data->total - idx_hit_sum;
	alt_recent = idx_recent_sum > NR_RECENT / 2;
	if (alt_recent || alt_intercepts) {
		s64 first_suitable_span_us = duration_us;
		int first_suitable_idx = idx;

		intercept_sum = 0;
		recent_sum = 0;

		for (i = idx - 1; i >= 0; i--) {
			struct teo_bin *bin = &cpu_data->state_bins[i];
			s64 span_us;

			intercept_sum += bin->intercepts;
			recent_sum += bin->recent;

			span_us = teo_middle_of_bin(i, drv);

			if ((!alt_recent || 2 * recent_sum > idx_recent_sum) &&
			    (!alt_intercepts ||
			     2 * intercept_sum > idx_intercept_sum)) {
				if (teo_time_ok(span_us) &&
				    !teo_disabled(drv, dev, i)) {
					idx = i;
					duration_us = span_us;
				} else {
					idx = first_suitable_idx;
					duration_us = first_suitable_span_us;
				}
				break;
			}

			if (teo_disabled(drv, dev, i))
				continue;

			if (!teo_time_ok(span_us)) {
				if (first_suitable_idx != idx)
					continue;

				break;
			}

			first_suitable_span_us = span_us;
			first_suitable_idx = i;
		}
	}

	if (idx > constraint_idx)
		idx = constraint_idx;

end:
	if (((drv->states[idx].flags & CPUIDLE_FLAG_POLLING) ||
	    duration_us < TEO_TICK_US) && !tick_nohz_tick_stopped()) {
		*stop_tick = false;

		if (idx > idx0 &&
		    drv->states[idx].target_residency > delta_tick_us)
			idx = teo_find_shallower_state(drv, dev, idx, delta_tick_us);
	}

	return idx;
}

static void teo_reflect(struct cpuidle_device *dev, int state)
{
	struct teo_cpu *cpu_data = per_cpu_ptr(&teo_cpus, dev->cpu);

	cpu_data->last_state_idx = state;

	if (tick_nohz_idle_got_tick() &&
	    cpu_data->sleep_length_us > TEO_TICK_US)
		cpu_data->time_span_us = cpu_data->sleep_length_us;
	else
		cpu_data->time_span_us = div_u64(local_clock() - cpu_data->start_ns,
						 NSEC_PER_USEC);
}

static int teo_enable_device(struct cpuidle_driver *drv,
			     struct cpuidle_device *dev)
{
	struct teo_cpu *cpu_data = per_cpu_ptr(&teo_cpus, dev->cpu);
	int i;

	memset(cpu_data, 0, sizeof(*cpu_data));
	cpu_data->last_state_idx = -1;

	for (i = 0; i < NR_RECENT; i++)
		cpu_data->recent_idx[i] = -1;

	return 0;
}

static struct cpuidle_governor teo_governor = {
	.name =		"teo",
	.rating =	22,
	.enable =	teo_enable_device,
	.select =	teo_select,
	.reflect =	teo_reflect,
};

static int __init teo_governor_init(void)
{
	return cpuidle_register_governor(&teo_governor);
}

postcore_initcall(teo_governor_init);
