/*
 * load_manager.c
 * Periodic sampler to detect heavy/starting tasks and apply boosts/limits.
 * Safe for Linux 4.14 QCOM.
 */

#include <linux/module.h>
#include <linux/kthread.h>
#include <linux/delay.h>
#include <linux/sched/signal.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/rcupdate.h>

#define LM_SAMPLE_MS               200
#define LM_CPU_PCT_START_THRESHOLD 30
#define LM_CPU_PCT_SUSTAIN_THRESHOLD 20

extern bool boost_list_contains(const char *name);
extern int pc_request_temp_boost(unsigned int khz, unsigned int ms);
extern int pc_set_persistent_limit(unsigned int khz);

static struct task_struct *lm_thread;
static int lm_run = 1;

static unsigned long long get_task_runtime(struct task_struct *p)
{
    unsigned long long v;
    v = 0;
    task_lock(p);
    v = p->se.sum_exec_runtime;
    task_unlock(p);
    return v;
}

static int lm_thread_fn(void *data)
{
    struct task_struct *p;
    unsigned long long *last_runtime;
    int alloc_count;
    int idx;
    pid_t tid;
    unsigned long long cur;
    unsigned long long prev;
    unsigned long long delta;
    unsigned long cpu_ms;
    unsigned int pct;
    char comm[TASK_COMM_LEN];

    alloc_count = 1024;
    last_runtime = kzalloc(sizeof(unsigned long long) * alloc_count, GFP_KERNEL);
    if (!last_runtime)
        alloc_count = 0;

    while (!kthread_should_stop() && lm_run) {

        rcu_read_lock();
        for_each_process(p) {

            if (p->mm == NULL)
                continue;

            tid = p->pid;
            cur = get_task_runtime(p);
            prev = 0;

            if (alloc_count) {
                idx = tid % alloc_count;
                prev = last_runtime[idx];
                last_runtime[idx] = cur;
            }

            if (cur <= prev)
                continue;

            delta = cur - prev;
            cpu_ms = (unsigned long)(delta / 1000000ULL);
            pct = (cpu_ms * 100) / LM_SAMPLE_MS;

            if (pct >= LM_CPU_PCT_START_THRESHOLD) {

                get_task_comm(comm, p);
                pr_info("load_manager: heavy %s pid=%d pct=%u\n",
                        comm, p->pid, pct);

                pc_set_persistent_limit(1200000);
                pc_request_temp_boost(0, 500);

            } else if (pct >= LM_CPU_PCT_SUSTAIN_THRESHOLD) {

                pc_set_persistent_limit(900000);

            } else {

                pc_set_persistent_limit(0);

            }

            if (kthread_should_stop())
                break;
        }
        rcu_read_unlock();

        msleep(LM_SAMPLE_MS);
    }

    kfree(last_runtime);
    return 0;
}

static int __init lm_init(void)
{
    lm_thread = kthread_run(lm_thread_fn, NULL, "pc_load_mngr");
    if (IS_ERR(lm_thread)) {
        pr_err("load_manager: failed\n");
        return PTR_ERR(lm_thread);
    }

    pr_info("load_manager: started\n");
    return 0;
}

static void __exit lm_exit(void)
{
    if (lm_thread)
        kthread_stop(lm_thread);
    pr_info("load_manager: stopped\n");
}

late_initcall(lm_init);
module_exit(lm_exit);

MODULE_LICENSE("GPL");
