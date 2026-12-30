// SPDX-License-Identifier: GPL-2.0-only
/*
 * Proportional UI boost bridge for SM8250 / ColorOS vendor HALs.
 *
 * Exposes the exact interfaces that vendor.oplus.hardware.urcc-service and
 * QTI perf@2.2 request, wired directly to Linux 6.18 freq_qos constraints:
 *   - /sys/module/msm_performance/parameters/cpu_min_freq  ("cpu:khz ...")
 *   - /sys/module/msm_performance/parameters/cpu_max_freq  ("cpu:khz ...")
 *   - /sys/devices/system/cpu/cpu_boost/input_boost_freq   ("cpu:khz ...")
 *   - /sys/devices/system/cpu/cpu_boost/input_boost_ms     (default 60 ms)
 *   - /proc/sys/kernel/slide_boost_enabled                 (0/1, 1.5s auto-off)
 *
 * Policy: keep prime core (cpu7) unboosted by default on taps/scrolls so it
 * ramps only on real demand via schedutil + BORE, avoiding needless heat.
 */

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysctl.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#define MAX_CLUSTERS		3
#define DEFAULT_INPUT_BOOST_MS	60U
#define MAX_INPUT_BOOST_MS	500U
#define INPUT_REARM_MS		40U
#define SLIDE_TIMEOUT_MS	1500U
#define PERF_MIN_TIMEOUT_MS	1500U

struct cluster_boost {
	int leader_cpu;
	bool qos_ready;
	struct freq_qos_request min_req;
	struct freq_qos_request max_req;
	unsigned int perf_min;
	unsigned int perf_min_cap;
	unsigned int perf_max;
	unsigned int input_freq;
	unsigned int slide_freq;
};

static struct cluster_boost clusters[MAX_CLUSTERS] = {
	{ .leader_cpu = 0, .perf_min_cap = 1344000, .input_freq = 1171200, .slide_freq = 1248000 },
	{ .leader_cpu = 4, .perf_min_cap = 1766400, .input_freq = 1286400, .slide_freq = 1478400 },
	{ .leader_cpu = 7, .perf_min_cap = 1632000, .input_freq = 0,       .slide_freq = 0       },
};

static DEFINE_MUTEX(boost_lock);
static bool input_boost_active;
static int slide_boost_enabled;
static unsigned int input_boost_ms = DEFAULT_INPUT_BOOST_MS;
static unsigned long last_input_jiffies;

static struct work_struct input_start_work;
static struct delayed_work input_stop_work;
static struct delayed_work slide_stop_work;
static struct delayed_work perf_min_stop_work;
static struct kobject *cpu_boost_kobj;
static struct device *cpu_dev_root;
static struct ctl_table_header *sysctl_hdr;

static int cpu_to_cluster(int cpu)
{
	int i;

	if (cpu < 0 || cpu >= nr_cpu_ids)
		return -EINVAL;

	for (i = MAX_CLUSTERS - 1; i >= 0; i--) {
		if (cpu >= clusters[i].leader_cpu)
			return i;
	}
	return -EINVAL;
}

static void apply_cluster_locked(struct cluster_boost *c)
{
	unsigned int want_min = c->perf_min;
	s32 qos_min, qos_max;

	if (!c->qos_ready)
		return;

	if (input_boost_active && c->input_freq > want_min)
		want_min = c->input_freq;
	if (slide_boost_enabled && c->slide_freq > want_min)
		want_min = c->slide_freq;

	qos_min = want_min ? (s32)want_min : FREQ_QOS_MIN_DEFAULT_VALUE;
	qos_max = c->perf_max ? (s32)c->perf_max : FREQ_QOS_MAX_DEFAULT_VALUE;

	freq_qos_update_request(&c->min_req, qos_min);
	freq_qos_update_request(&c->max_req, qos_max);
}

static void apply_all_locked(void)
{
	int i;

	for (i = 0; i < MAX_CLUSTERS; i++)
		apply_cluster_locked(&clusters[i]);
}

static int parse_cpu_freq_pairs(const char *buf, unsigned int out[MAX_CLUSTERS],
				bool seen[MAX_CLUSTERS])
{
	char *copy, *cur, *tok;
	int parsed = 0;

	memset(seen, 0, sizeof(bool) * MAX_CLUSTERS);
	copy = kstrndup(buf, 256, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	cur = strim(copy);
	while ((tok = strsep(&cur, " \t\n,")) != NULL) {
		unsigned int cpu, freq;
		int idx;

		if (!*tok)
			continue;
		if (sscanf(tok, "%u:%u", &cpu, &freq) != 2) {
			kfree(copy);
			return -EINVAL;
		}
		idx = cpu_to_cluster((int)cpu);
		if (idx < 0)
			continue;
		out[idx] = freq;
		seen[idx] = true;
		parsed++;
	}

	kfree(copy);
	return parsed ? 0 : -EINVAL;
}

static int format_cpu_freq_pairs(char *buf, size_t size, int kind)
{
	int i, len = 0;

	mutex_lock(&boost_lock);
	for (i = 0; i < MAX_CLUSTERS; i++) {
		unsigned int val = 0;

		if (kind == 0)
			val = clusters[i].perf_min;
		else if (kind == 1)
			val = clusters[i].perf_max;
		else
			val = clusters[i].input_freq;

		len += scnprintf(buf + len, size - len, "%s%d:%u",
				 i ? " " : "", clusters[i].leader_cpu, val);
	}
	mutex_unlock(&boost_lock);
	len += scnprintf(buf + len, size - len, "\n");
	return len;
}

static void perf_min_stop_fn(struct work_struct *work)
{
	int i;

	mutex_lock(&boost_lock);
	for (i = 0; i < MAX_CLUSTERS; i++)
		clusters[i].perf_min = 0;
	apply_all_locked();
	mutex_unlock(&boost_lock);
}

static int perf_min_set(const char *val, const struct kernel_param *kp)
{
	unsigned int vals[MAX_CLUSTERS] = { 0 };
	bool seen[MAX_CLUSTERS];
	bool any_nonzero = false;
	int i, ret;

	ret = parse_cpu_freq_pairs(val, vals, seen);
	if (ret)
		return ret;

	mutex_lock(&boost_lock);
	for (i = 0; i < MAX_CLUSTERS; i++) {
		if (seen[i]) {
			unsigned int capped = vals[i];

			if (clusters[i].perf_min_cap && capped > clusters[i].perf_min_cap)
				capped = clusters[i].perf_min_cap;
			clusters[i].perf_min = capped;
		}
		if (clusters[i].perf_min)
			any_nonzero = true;
	}
	apply_all_locked();
	mutex_unlock(&boost_lock);

	if (any_nonzero)
		mod_delayed_work(system_unbound_wq, &perf_min_stop_work,
				 msecs_to_jiffies(PERF_MIN_TIMEOUT_MS));
	else
		cancel_delayed_work(&perf_min_stop_work);
	return 0;
}

static int perf_min_get(char *buf, const struct kernel_param *kp)
{
	return format_cpu_freq_pairs(buf, PAGE_SIZE, 0);
}

static const struct kernel_param_ops perf_min_ops = {
	.set = perf_min_set,
	.get = perf_min_get,
};
module_param_cb(cpu_min_freq, &perf_min_ops, NULL, 0664);

static int perf_max_set(const char *val, const struct kernel_param *kp)
{
	unsigned int vals[MAX_CLUSTERS] = { 0 };
	bool seen[MAX_CLUSTERS];
	int i, ret;

	ret = parse_cpu_freq_pairs(val, vals, seen);
	if (ret)
		return ret;

	mutex_lock(&boost_lock);
	for (i = 0; i < MAX_CLUSTERS; i++) {
		if (seen[i])
			clusters[i].perf_max = vals[i];
	}
	apply_all_locked();
	mutex_unlock(&boost_lock);
	return 0;
}

static int perf_max_get(char *buf, const struct kernel_param *kp)
{
	return format_cpu_freq_pairs(buf, PAGE_SIZE, 1);
}

static const struct kernel_param_ops perf_max_ops = {
	.set = perf_max_set,
	.get = perf_max_get,
};
module_param_cb(cpu_max_freq, &perf_max_ops, NULL, 0664);

static ssize_t input_boost_freq_show(struct kobject *kobj,
				     struct kobj_attribute *attr, char *buf)
{
	return format_cpu_freq_pairs(buf, PAGE_SIZE, 2);
}

static ssize_t input_boost_freq_store(struct kobject *kobj,
				      struct kobj_attribute *attr,
				      const char *buf, size_t count)
{
	unsigned int vals[MAX_CLUSTERS] = { 0 };
	bool seen[MAX_CLUSTERS];
	int i, ret;

	ret = parse_cpu_freq_pairs(buf, vals, seen);
	if (ret)
		return ret;

	mutex_lock(&boost_lock);
	for (i = 0; i < MAX_CLUSTERS; i++) {
		if (seen[i])
			clusters[i].input_freq = vals[i];
	}
	if (input_boost_active)
		apply_all_locked();
	mutex_unlock(&boost_lock);
	return count;
}

static ssize_t input_boost_ms_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(input_boost_ms));
}

static ssize_t input_boost_ms_store(struct kobject *kobj,
				    struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val) || val > MAX_INPUT_BOOST_MS)
		return -EINVAL;

	WRITE_ONCE(input_boost_ms, val);
	return count;
}

static struct kobj_attribute input_boost_freq_attr =
	__ATTR(input_boost_freq, 0664, input_boost_freq_show, input_boost_freq_store);
static struct kobj_attribute input_boost_ms_attr =
	__ATTR(input_boost_ms, 0664, input_boost_ms_show, input_boost_ms_store);

static struct attribute *cpu_boost_attrs[] = {
	&input_boost_freq_attr.attr,
	&input_boost_ms_attr.attr,
	NULL,
};
ATTRIBUTE_GROUPS(cpu_boost);

static void input_boost_start_fn(struct work_struct *work)
{
	unsigned int ms = READ_ONCE(input_boost_ms);

	if (!ms)
		return;

	mutex_lock(&boost_lock);
	input_boost_active = true;
	apply_all_locked();
	mutex_unlock(&boost_lock);

	mod_delayed_work(system_power_efficient_wq, &input_stop_work,
			 msecs_to_jiffies(ms));
}

static void input_boost_stop_fn(struct work_struct *work)
{
	mutex_lock(&boost_lock);
	input_boost_active = false;
	apply_all_locked();
	mutex_unlock(&boost_lock);
}

static void slide_boost_stop_fn(struct work_struct *work)
{
	mutex_lock(&boost_lock);
	slide_boost_enabled = 0;
	apply_all_locked();
	mutex_unlock(&boost_lock);
}

static int slide_boost_sysctl(const struct ctl_table *table, int write,
			      void *buffer, size_t *lenp, loff_t *ppos)
{
	int ret;

	ret = proc_dointvec_minmax(table, write, buffer, lenp, ppos);
	if (ret || !write)
		return ret;

	mutex_lock(&boost_lock);
	apply_all_locked();
	if (slide_boost_enabled)
		mod_delayed_work(system_power_efficient_wq, &slide_stop_work,
				 msecs_to_jiffies(SLIDE_TIMEOUT_MS));
	else
		cancel_delayed_work(&slide_stop_work);
	mutex_unlock(&boost_lock);
	return 0;
}

static const struct ctl_table slide_boost_table[] = {
	{
		.procname	= "slide_boost_enabled",
		.data		= &slide_boost_enabled,
		.maxlen		= sizeof(int),
		.mode		= 0644,
		.proc_handler	= slide_boost_sysctl,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
};

static void ui_input_event(struct input_handle *handle, unsigned int type,
			   unsigned int code, int value)
{
	unsigned long now = jiffies;
	unsigned long prev;

	if (!READ_ONCE(input_boost_ms))
		return;

	if (!((type == EV_KEY && code == BTN_TOUCH && value == 1) ||
	      (type == EV_ABS && (code == ABS_MT_POSITION_X ||
				  code == ABS_MT_POSITION_Y))))
		return;

	prev = READ_ONCE(last_input_jiffies);
	if (time_before(now, prev + msecs_to_jiffies(INPUT_REARM_MS)))
		return;

	WRITE_ONCE(last_input_jiffies, now);
	queue_work(system_power_efficient_wq, &input_start_work);
}

static int ui_input_connect(struct input_handler *handler,
			    struct input_dev *dev,
			    const struct input_device_id *id)
{
	struct input_handle *handle;
	int err;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "rmx_ui_boost";

	err = input_register_handle(handle);
	if (err)
		goto err_free;

	err = input_open_device(handle);
	if (err)
		goto err_unreg;

	return 0;

err_unreg:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return err;
}

static void ui_input_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id ui_input_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] = BIT_MASK(ABS_MT_POSITION_X) },
	},
	{ },
};

static struct input_handler ui_input_handler = {
	.event		= ui_input_event,
	.connect	= ui_input_connect,
	.disconnect	= ui_input_disconnect,
	.name		= "rmx_ui_boost",
	.id_table	= ui_input_ids,
};

static int __init msm_performance_init(void)
{
	int i, ret, ready = 0;

	INIT_WORK(&input_start_work, input_boost_start_fn);
	INIT_DELAYED_WORK(&input_stop_work, input_boost_stop_fn);
	INIT_DELAYED_WORK(&slide_stop_work, slide_boost_stop_fn);
	INIT_DELAYED_WORK(&perf_min_stop_work, perf_min_stop_fn);

	for (i = 0; i < MAX_CLUSTERS; i++) {
		struct cpufreq_policy *policy;

		policy = cpufreq_cpu_get(clusters[i].leader_cpu);
		if (!policy)
			continue;

		ret = freq_qos_add_request(&policy->constraints,
					   &clusters[i].min_req,
					   FREQ_QOS_MIN,
					   FREQ_QOS_MIN_DEFAULT_VALUE);
		if (!ret) {
			ret = freq_qos_add_request(&policy->constraints,
						   &clusters[i].max_req,
						   FREQ_QOS_MAX,
						   FREQ_QOS_MAX_DEFAULT_VALUE);
			if (!ret) {
				clusters[i].qos_ready = true;
				ready++;
			} else {
				freq_qos_remove_request(&clusters[i].min_req);
			}
		}
		cpufreq_cpu_put(policy);
	}

	if (!ready) {
		pr_warn("msm_performance: no cpufreq policies ready\n");
		return -ENODEV;
	}

	cpu_dev_root = bus_get_dev_root(&cpu_subsys);
	if (cpu_dev_root) {
		cpu_boost_kobj = kobject_create_and_add("cpu_boost",
							&cpu_dev_root->kobj);
		if (cpu_boost_kobj &&
		    sysfs_create_groups(cpu_boost_kobj, cpu_boost_groups))
			pr_warn("msm_performance: cpu_boost sysfs create failed\n");
	}

	sysctl_hdr = register_sysctl("kernel", slide_boost_table);
	if (!sysctl_hdr)
		pr_warn("msm_performance: slide_boost_enabled sysctl failed\n");

	ret = input_register_handler(&ui_input_handler);
	if (ret)
		pr_warn("msm_performance: input handler register failed (%d)\n", ret);

	pr_info("msm_performance: proportional UI boost ready (%d/%d clusters, input=%ums)\n",
		ready, MAX_CLUSTERS, input_boost_ms);
	return 0;
}
late_initcall(msm_performance_init);
