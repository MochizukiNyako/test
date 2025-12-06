/*
 * power_control_core.c
 * Safe core for QCOM 4.14
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/string.h>
#include <linux/cpufreq.h>
#include <linux/workqueue.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/jiffies.h>
#include <linux/timer.h>

#define PC_BOOST_LIST_MAX 4096

int pc_perf_mode = 1;
unsigned int pc_cpu_limit_khz = 0;
unsigned int pc_big_task_thresh = 60;

EXPORT_SYMBOL_GPL(pc_perf_mode);
EXPORT_SYMBOL_GPL(pc_cpu_limit_khz);
EXPORT_SYMBOL_GPL(pc_big_task_thresh);

static char pc_boost_list[PC_BOOST_LIST_MAX];
static struct kobject *pc_kobj;
static struct workqueue_struct *pc_wq;
static DEFINE_MUTEX(pc_lock);

/* ================= Request structure ================= */

struct pc_freq_request {
    struct work_struct work;
    struct timer_list timer;
    unsigned int khz;
    bool is_restore;
};

/* ================= Work handlers ================= */

static void pc_apply_work(struct work_struct *work)
{
    struct pc_freq_request *req;
    int cpu;
    struct cpufreq_policy *policy;

    req = container_of(work, struct pc_freq_request, work);

    for_each_online_cpu(cpu) {

        policy = cpufreq_cpu_get(cpu);
        if (!policy)
            continue;

        if (req->khz == 0)
            cpufreq_driver_target(policy, policy->cpuinfo.max_freq, CPUFREQ_RELATION_H);
        else
            cpufreq_driver_target(policy, req->khz, CPUFREQ_RELATION_H);

        cpufreq_cpu_put(policy);
    }

    if (req->is_restore) {
        kfree(req);
    }
}

/* ================= Timer handlers ================= */

static void pc_restore_timer_cb(struct timer_list *t)
{
    struct pc_freq_request *req;
    req = from_timer(req, t, timer);
    queue_work(pc_wq, &req->work);
}

/* ================= Public APIs ================= */

int pc_request_temp_boost(unsigned int khz, unsigned int ms)
{
    struct pc_freq_request *boost;
    struct pc_freq_request *restore;

    if (!pc_wq || !ms)
        return -EINVAL;

    boost = kzalloc(sizeof(*boost), GFP_KERNEL);
    restore = kzalloc(sizeof(*restore), GFP_KERNEL);
    if (!boost || !restore) {
        kfree(boost);
        kfree(restore);
        return -ENOMEM;
    }

    INIT_WORK(&boost->work, pc_apply_work);
    boost->khz = khz;
    boost->is_restore = false;

    INIT_WORK(&restore->work, pc_apply_work);
    restore->khz = (!pc_perf_mode && pc_cpu_limit_khz) ? pc_cpu_limit_khz : 0;
    restore->is_restore = true;
    timer_setup(&restore->timer, pc_restore_timer_cb, 0);

    queue_work(pc_wq, &boost->work);

    mod_timer(&restore->timer, jiffies + msecs_to_jiffies(ms));

    return 0;
}
EXPORT_SYMBOL_GPL(pc_request_temp_boost);

int pc_set_persistent_limit(unsigned int khz)
{
    struct pc_freq_request *req;

    if (!pc_wq)
        return -ENODEV;

    mutex_lock(&pc_lock);
    pc_cpu_limit_khz = khz;
    mutex_unlock(&pc_lock);

    req = kzalloc(sizeof(*req), GFP_KERNEL);
    if (!req)
        return -ENOMEM;

    INIT_WORK(&req->work, pc_apply_work);
    req->khz = (!pc_perf_mode && khz) ? khz : 0;
    req->is_restore = true;

    queue_work(pc_wq, &req->work);
    return 0;
}
EXPORT_SYMBOL_GPL(pc_set_persistent_limit);

/* ================= Sysfs ================= */

static ssize_t show_perf_mode(struct kobject *k, struct kobj_attribute *a, char *buf)
{
    return sprintf(buf, "%d\n", pc_perf_mode);
}

static ssize_t store_perf_mode(struct kobject *k, struct kobj_attribute *a,
                               const char *buf, size_t len)
{
    int v;
    if (kstrtoint(buf, 10, &v))
        return -EINVAL;

    pc_perf_mode = !!v;
    pc_set_persistent_limit(pc_cpu_limit_khz);
    return len;
}

static struct kobj_attribute perf_mode_attr =
    __ATTR(perf_mode, 0644, show_perf_mode, store_perf_mode);

static ssize_t show_cpu_limit(struct kobject *k, struct kobj_attribute *a, char *buf)
{
    return sprintf(buf, "%u\n", pc_cpu_limit_khz);
}

static ssize_t store_cpu_limit(struct kobject *k, struct kobj_attribute *a,
                               const char *buf, size_t len)
{
    unsigned int v;
    if (kstrtouint(buf, 10, &v))
        return -EINVAL;
    pc_set_persistent_limit(v);
    return len;
}

static struct kobj_attribute cpu_limit_attr =
    __ATTR(cpu_max_freq_khz, 0644, show_cpu_limit, store_cpu_limit);

static ssize_t show_boost_list(struct kobject *k, struct kobj_attribute *a, char *buf)
{
    return scnprintf(buf, PC_BOOST_LIST_MAX, "%s\n", pc_boost_list);
}

static ssize_t store_boost_list(struct kobject *k, struct kobj_attribute *a,
                                const char *buf, size_t len)
{
    mutex_lock(&pc_lock);
    strlcpy(pc_boost_list, buf, sizeof(pc_boost_list));
    mutex_unlock(&pc_lock);
    return len;
}

static struct kobj_attribute boost_list_attr =
    __ATTR(boost_list, 0644, show_boost_list, store_boost_list);

/* ================= Init ================= */

static int __init pc_init(void)
{
    int rc;

    pc_wq = create_singlethread_workqueue("pc_wq");
    if (!pc_wq)
        return -ENOMEM;

    pc_kobj = kobject_create_and_add("power_control", kernel_kobj);
    if (!pc_kobj) {
        destroy_workqueue(pc_wq);
        return -ENOMEM;
    }

    rc = sysfs_create_file(pc_kobj, &perf_mode_attr.attr);
    if (rc) goto fail;
    rc = sysfs_create_file(pc_kobj, &cpu_limit_attr.attr);
    if (rc) goto fail;
    rc = sysfs_create_file(pc_kobj, &boost_list_attr.attr);
    if (rc) goto fail;

    pr_info("power_control: core online\n");
    return 0;

fail:
    kobject_put(pc_kobj);
    destroy_workqueue(pc_wq);
    return rc;
}

late_initcall(pc_init);

static void __exit pc_exit(void)
{
    if (pc_kobj) {
        sysfs_remove_file(pc_kobj, &perf_mode_attr.attr);
        sysfs_remove_file(pc_kobj, &cpu_limit_attr.attr);
        sysfs_remove_file(pc_kobj, &boost_list_attr.attr);
        kobject_put(pc_kobj);
    }

    if (pc_wq)
        destroy_workqueue(pc_wq);
}

module_exit(pc_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("PowerControl");
MODULE_DESCRIPTION("Safe Power Control Core QCOM 4.14");
