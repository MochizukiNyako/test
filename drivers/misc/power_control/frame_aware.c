/* drivers/misc/power_control/frame_aware.c
 *
 * Frame-Aware Scheduling (safe polling) for QCOM 4.14
 *
 * Uses periodic sampling (no tracepoint hooks) to detect likely render
 * threads and apply a short nice + mid-frequency boost.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/jiffies.h>
#include <linux/timer.h>
#include <linux/sched/signal.h> /* for_each_process, task_struct */
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/list.h>
#include <linux/rcupdate.h>

#define FAS_INTERVAL_MS      50
#define FAS_SCORE_THRESHOLD  3
#define FAS_BOOST_MS         60
#define FAS_MID_KHZ          800000
#define FAS_STALE_MS         500

extern int pc_request_temp_boost(unsigned int khz, unsigned int ms);

/* candidate entry */
struct fas_entry {
    pid_t pid;
    char comm[TASK_COMM_LEN];
    int score;
    unsigned long last_jiffies;
    struct list_head list;
};

static LIST_HEAD(fas_list);
static DEFINE_MUTEX(fas_lock);
static struct timer_list fas_timer;

/* timer handler: sample runnable tasks, update scores, evaluate */
static void fas_timer_fn(struct timer_list *t)
{
    struct task_struct *p;
    unsigned long now = jiffies;

    /* sample runnable tasks: simple heuristic - iterate processes and check runnable/on_cpu */
    rcu_read_lock();
    for_each_process(p) {
        /* skip kernel threads */
        if (!p->mm)
            continue;

        if (p->state == TASK_RUNNING || p->on_cpu) {
            struct fas_entry *e;
            bool found = false;
            pid_t pid = p->pid;
            char comm[TASK_COMM_LEN];

            /* copy comm under rcu (safe use of get_task_comm) */
            get_task_comm(comm, p);

            mutex_lock(&fas_lock);
            list_for_each_entry(e, &fas_list, list) {
                if (e->pid == pid) {
                    e->score++;
                    e->last_jiffies = now;
                    found = true;
                    break;
                }
            }
            if (!found) {
                e = kzalloc(sizeof(*e), GFP_ATOMIC);
                if (e) {
                    e->pid = pid;
                    strlcpy(e->comm, comm, TASK_COMM_LEN);
                    e->score = 1;
                    e->last_jiffies = now;
                    list_add_tail(&e->list, &fas_list);
                }
            }
            mutex_unlock(&fas_lock);
        }
    }
    rcu_read_unlock();

    /* evaluate scores and boost if needed */
    mutex_lock(&fas_lock);
    {
        struct fas_entry *e, *tmp;
        list_for_each_entry_safe(e, tmp, &fas_list, list) {
            if (time_after(now, e->last_jiffies + msecs_to_jiffies(FAS_STALE_MS))) {
                /* stale, decay */
                e->score = max(0, e->score - 1);
                if (e->score == 0) {
                    list_del(&e->list);
                    kfree(e);
                    continue;
                }
            }

            if (e->score >= FAS_SCORE_THRESHOLD) {
                struct task_struct *t;
                t = find_task_by_vpid(e->pid);
                if (t && pid_alive(t)) {
                    int oldnice = task_nice(t);
                    int newnice = oldnice - 3;
                    if (newnice < -8)
                        newnice = -8;
                    set_user_nice(t, newnice);

                    /* request a mid-frequency temporary boost */
                    pc_request_temp_boost(FAS_MID_KHZ, FAS_BOOST_MS);

                    pr_info("fas: boosted pid=%d (%s) score=%d\n",
                            e->pid, e->comm, e->score);

                    /* decay score to avoid continuous boosting */
                    e->score = e->score / 2;
                } else {
                    /* task gone, remove entry */
                    list_del(&e->list);
                    kfree(e);
                }
            }
        }
    }
    mutex_unlock(&fas_lock);

    /* reschedule */
    mod_timer(&fas_timer, jiffies + msecs_to_jiffies(FAS_INTERVAL_MS));
}

static int __init fas_init(void)
{
    /* initialize timer and start a bit after boot */
    timer_setup(&fas_timer, fas_timer_fn, 0);
    mod_timer(&fas_timer, jiffies + msecs_to_jiffies(2000));
    pr_info("frame_aware: initialized (safe poll)\n");
    return 0;
}

static void __exit fas_exit(void)
{
    struct fas_entry *e;

    del_timer_sync(&fas_timer);

    mutex_lock(&fas_lock);
    while (!list_empty(&fas_list)) {
        e = list_first_entry(&fas_list, struct fas_entry, list);
        list_del(&e->list);
        kfree(e);
    }
    mutex_unlock(&fas_lock);

    pr_info("frame_aware: exit\n");
}

late_initcall(fas_init);
module_exit(fas_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("FrameAware Safe");
