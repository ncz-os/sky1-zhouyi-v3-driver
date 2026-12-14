// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#include <linux/module.h>
#include <linux/version.h>
#include <linux/string.h>
#include <linux/time.h>
#include <linux/ktime.h>
#include <linux/hrtimer.h>
#include <linux/overflow.h>
#include <linux/rcupdate.h>
#include <linux/uaccess.h>
#include <linux/poll.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/processor.h>
#include <linux/sched/signal.h>
#include <linux/dma-fence.h>
#ifdef CONFIG_COMPAT
#include <linux/compat.h>
#endif
#ifdef CONFIG_SYNC_FILE
#include <linux/sync_file.h>
#endif
#include "aipu_job_manager.h"
#include "aipu_dma_buf.h"
#include "aipu_priv.h"
#include "aipu_common.h"
#include "aipu_partition.h"
#include "zhouyi.h"
#include "v3.h"

#define AIPU_INLINE_STATUS_COUNT      4
#define AIPU_MAX_STATUS_BATCH         256U
#define AIPU_MAX_JOBS_PER_FD          1024U
#define AIPU_MAX_GLOBAL_JOBS          1024U
#define AIPU_BUSY_POLL_NS             8000ULL
#define AIPU_WAKE_BATCH_MAX           8
#define AIPU_DEFAULT_FENCE_DEADLINE_S 30U
#define AIPU_RECOVERY_SWEEP_MS        200U
#define AIPU_COREDUMP_RECOVERY_MS     5000U
#define AIPU_RECOVERY_RESET_RETRIES   5U

/*
 * Idle V3 command-pool retention (opt-in experimental tuning knob):
 * - Default 0 (disabled): idle pools are strictly destroyed and recreated via
 *   stock CREATE lifecycle; RETAIN_DISPATCH is never used.
 * - Nonzero > 0: retains an idle normal pool for pool_retain_us microseconds
 *   and reuses it via RETAIN_DISPATCH (requires hardware validation).
 */
static uint pool_retain_us;
module_param(pool_retain_us, uint, 0644);
MODULE_PARM_DESC(pool_retain_us,
		 "opt-in experimental microseconds to retain an idle V3 command pool via hrtimer (default 0 disabled: strict destroy/create)");

static const char *aipu_dma_fence_get_driver_name(struct dma_fence *fence)
{
	return "armchina-aipu";
}

static const char *aipu_dma_fence_get_timeline_name(struct dma_fence *fence)
{
	return "aipu-v3";
}

static void aipu_dma_fence_release(struct dma_fence *fence)
{
	struct aipu_dma_fence *af = container_of(fence, struct aipu_dma_fence, base);
	bool pinned = af->module_pinned;

	dma_fence_free(fence);
	if (pinned)
		module_put(THIS_MODULE);
}

static const struct dma_fence_ops aipu_dma_fence_ops = {
	.get_driver_name = aipu_dma_fence_get_driver_name,
	.get_timeline_name = aipu_dma_fence_get_timeline_name,
	.release = aipu_dma_fence_release,
};

static void aipu_flush_fence_list(struct list_head *fence_list)
{
	struct aipu_dma_fence *af, *tmp;

	list_for_each_entry_safe(af, tmp, fence_list, signal_node) {
		list_del_init(&af->signal_node);
		if (af->signal_err)
			dma_fence_set_error(&af->base, af->signal_err);
		dma_fence_signal(&af->base);
		dma_fence_put(&af->base);
	}
}

static void aipu_file_ctx_release(struct kref *kref)
{
	struct aipu_file_ctx *fctx = container_of(kref, struct aipu_file_ctx, refcount);

	kfree(fctx);
}

struct aipu_file_ctx *aipu_file_ctx_alloc(struct aipu_priv *aipu, struct file *filp)
{
	struct aipu_file_ctx *fctx = kzalloc(sizeof(*fctx), GFP_KERNEL);

	if (!fctx)
		return NULL;
	fctx->aipu = aipu;
	fctx->filp = filp;
	kref_init(&fctx->refcount);
	init_waitqueue_head(&fctx->wait_queue);
	spin_lock_init(&fctx->tcb_lock);
	INIT_LIST_HEAD(&fctx->active_tcb_ranges);
	INIT_LIST_HEAD(&fctx->ready_list);
	INIT_LIST_HEAD(&fctx->deferred_node);
	atomic_set(&fctx->active_jobs, 0);
	atomic_set(&fctx->ready_jobs, 0);
	atomic_set(&fctx->total_jobs, 0);
	atomic_set(&fctx->ioctl_waiters, 0);
	atomic_set(&fctx->orphan_jobs, 0);
	atomic64_set(&fctx->comp_seq, 0);
	atomic64_set(&fctx->dma_gen, 0);
	fctx->orphan_module_pinned = false;
	fctx->orphan_dev_pinned = false;
	return fctx;
}

void aipu_file_ctx_put(struct aipu_file_ctx *fctx)
{
	if (fctx)
		kref_put(&fctx->refcount, aipu_file_ctx_release);
}

static void aipu_twq_release(struct kref *kref)
{
	struct aipu_thread_wait_queue *twq =
		container_of(kref, struct aipu_thread_wait_queue, kref);

	kfree(twq);
}

static inline void aipu_twq_get(struct aipu_thread_wait_queue *twq)
{
	if (twq)
		kref_get(&twq->kref);
}

static inline void aipu_twq_put(struct aipu_thread_wait_queue *twq)
{
	if (twq)
		kref_put(&twq->kref, aipu_twq_release);
}

struct aipu_wake_target {
	wait_queue_head_t *wq;
	struct aipu_file_ctx *fctx;
	struct aipu_thread_wait_queue *twq;
};

struct aipu_wake_batch {
	struct aipu_wake_target targets[AIPU_WAKE_BATCH_MAX];
	unsigned int count;
};

static inline void aipu_wake_batch_init(struct aipu_wake_batch *batch)
{
	batch->count = 0;
}

/*
 * Add a wait target to the outside-lock wake batch. Returns false when the batch
 * is full so the caller drops manager->lock, flushes the batch, and continues
 * (wake_up_interruptible is never called while holding manager->lock).
 */
static bool aipu_wake_batch_add(struct aipu_wake_batch *batch,
				wait_queue_head_t *wq,
				struct aipu_file_ctx *fctx,
				struct aipu_thread_wait_queue *twq)
{
	unsigned int i;

	if (!wq)
		return true;

	for (i = 0; i < batch->count; i++) {
		if (batch->targets[i].wq == wq)
			return true;
	}

	if (batch->count >= AIPU_WAKE_BATCH_MAX)
		return false;

	aipu_file_ctx_get(fctx);
	aipu_twq_get(twq);
	batch->targets[batch->count].wq = wq;
	batch->targets[batch->count].fctx = fctx;
	batch->targets[batch->count].twq = twq;
	batch->count++;
	return true;
}

static void aipu_flush_wake_batch(struct aipu_wake_batch *batch)
{
	unsigned int i;

	for (i = 0; i < batch->count; i++) {
		wake_up_interruptible(batch->targets[i].wq);
		if (batch->targets[i].fctx)
			aipu_file_ctx_put(batch->targets[i].fctx);
		if (batch->targets[i].twq)
			aipu_twq_put(batch->targets[i].twq);
	}
	batch->count = 0;
}

static inline u32 job_part_id(struct aipu_job_manager *manager, struct aipu_job *job)
{
	if (job->desc.aipu_version >= AIPU_ISA_VERSION_ZHOUYI_V3) {
		if (job->desc.partition_id < (u32)manager->partition_cnt)
			return job->desc.partition_id;
		return 0;
	}
	if (job->core_id >= 0 && job->core_id < manager->partition_cnt)
		return (u32)job->core_id;
	return 0;
}

static inline bool job_state_is_hw_active(int state)
{
	return state == AIPU_JOB_STATE_RUNNING ||
	       state == AIPU_JOB_STATE_COREDUMPING ||
	       state == AIPU_JOB_STATE_RECOVERING;
}

static inline bool job_state_is_terminal(int state)
{
	return state >= AIPU_JOB_STATE_EXCEP;
}

static void aipu_maybe_schedule_deferred_reclaim(struct aipu_job_manager *manager)
{
	struct aipu_priv *aipu;

	if (!manager || !manager->priv || !manager->mm)
		return;
	aipu = (struct aipu_priv *)manager->priv;
	smp_mb();
	if (!atomic_read_acquire(&manager->global_active_jobs) &&
	    atomic_read(&manager->mm->deferred_reclaim_pending) > 0)
		armchina_aipu_schedule_deferred_reclaim(aipu);
}

static void job_account_locked(struct aipu_job_manager *manager, struct aipu_job *job, int delta)
{
	u32 pid = job_part_id(manager, job);
	struct aipu_partition_counts *ps =
		(manager->part_counts && pid < (u32)manager->partition_cnt) ?
		&manager->part_counts[pid] : NULL;

	if (job_state_is_hw_active(job->state)) {
		manager->hw_active_jobs += delta;
		if (ps)
			ps->running += delta;
	}
	if (job->state == AIPU_JOB_STATE_COREDUMPING) {
		manager->coredump_active_jobs += delta;
		if (ps)
			ps->coredump_active += delta;
	}
	if (job->state == AIPU_JOB_STATE_RECOVERING)
		manager->recovering_jobs += delta;
	if (job->state == AIPU_JOB_STATE_PENDING)
		manager->pending_cnt += delta;
	if (!job_state_is_terminal(job->state)) {
		manager->active_jobs += delta;
		atomic_add(delta, &manager->global_active_jobs);
		if (ps)
			ps->active += delta;
		if (job->fctx)
			atomic_add(delta, &job->fctx->active_jobs);
		if (job->orphaned)
			manager->orphan_active_jobs += delta;
	}
	if (job_state_is_terminal(job->state) && !job->wake_up) {
		if (ps)
			ps->unretired_done += delta;
		manager->total_unretired_done += delta;
	}
}

static void job_track_add_locked(struct aipu_job_manager *manager, struct aipu_job *job)
{
	WARN_ON_ONCE(job->tracked);
	list_add_tail(&job->node, &manager->scheduled_head->node);
	job->tracked = true;
	job_account_locked(manager, job, 1);
}

static void job_track_del_locked(struct aipu_job_manager *manager, struct aipu_job *job)
{
	list_del_init(&job->node);
	if (job->tracked) {
		job_account_locked(manager, job, -1);
		job->tracked = false;
	}
}

/*
 * Update state accounting strictly on category boundary crossings:
 * active_jobs / global_active_jobs / fctx->active_jobs are NEVER decremented
 * during nonterminal -> nonterminal transitions (no transient false-zero window).
 */
static void job_track_state_locked(struct aipu_job_manager *manager, struct aipu_job *job,
				   int new_state)
{
	int old_state = job->state;
	u32 pid;
	struct aipu_partition_counts *ps;
	bool was_hw, now_hw, was_active, now_active, was_unret, now_unret;

	if (old_state == new_state)
		return;

	job->state = new_state;
	if (new_state == AIPU_JOB_STATE_COREDUMPING)
		job->coredump_time = ktime_get();

	if (!job->tracked)
		return;

	pid = job_part_id(manager, job);
	ps = (manager->part_counts && pid < (u32)manager->partition_cnt) ?
		&manager->part_counts[pid] : NULL;

	was_hw = job_state_is_hw_active(old_state);
	now_hw = job_state_is_hw_active(new_state);
	if (was_hw != now_hw) {
		int d = now_hw ? 1 : -1;

		manager->hw_active_jobs += d;
		if (ps)
			ps->running += d;
	}

	if ((old_state == AIPU_JOB_STATE_COREDUMPING) !=
	    (new_state == AIPU_JOB_STATE_COREDUMPING)) {
		int d = (new_state == AIPU_JOB_STATE_COREDUMPING) ? 1 : -1;

		manager->coredump_active_jobs += d;
		if (ps)
			ps->coredump_active += d;
	}

	if ((old_state == AIPU_JOB_STATE_RECOVERING) !=
	    (new_state == AIPU_JOB_STATE_RECOVERING))
		manager->recovering_jobs += (new_state == AIPU_JOB_STATE_RECOVERING) ? 1 : -1;

	if ((old_state == AIPU_JOB_STATE_PENDING) != (new_state == AIPU_JOB_STATE_PENDING))
		manager->pending_cnt += (new_state == AIPU_JOB_STATE_PENDING) ? 1 : -1;

	was_active = !job_state_is_terminal(old_state);
	now_active = !job_state_is_terminal(new_state);
	if (was_active != now_active) {
		int d = now_active ? 1 : -1;

		manager->active_jobs += d;
		atomic_add(d, &manager->global_active_jobs);
		if (ps)
			ps->active += d;
		if (job->fctx)
			atomic_add(d, &job->fctx->active_jobs);
		if (job->orphaned)
			manager->orphan_active_jobs += d;
	}

	was_unret = job_state_is_terminal(old_state) && !job->wake_up;
	now_unret = job_state_is_terminal(new_state) && !job->wake_up;
	if (was_unret != now_unret) {
		int d = now_unret ? 1 : -1;

		if (ps)
			ps->unretired_done += d;
		manager->total_unretired_done += d;
	}
}

static void job_track_mark_orphaned_locked(struct aipu_job_manager *manager, struct aipu_job *job)
{
	if (job->orphaned)
		return;
	job->orphaned = true;
	if (job->tracked && !job_state_is_terminal(job->state))
		manager->orphan_active_jobs++;
}

static void job_track_mark_woken_locked(struct aipu_job_manager *manager, struct aipu_job *job)
{
	u32 pid;
	struct aipu_partition_counts *ps;

	if (job->wake_up)
		return;
	job->wake_up = 1;
	if (job->tracked && job_state_is_terminal(job->state)) {
		pid = job_part_id(manager, job);
		ps = (manager->part_counts && pid < (u32)manager->partition_cnt) ?
			&manager->part_counts[pid] : NULL;
		if (ps && ps->unretired_done)
			ps->unretired_done--;
		if (manager->total_unretired_done)
			manager->total_unretired_done--;
	}
}

/*
 * Insert a retired job into fctx->ready_list in ascending comp_order.
 * Normal monotonic completions hit the O(1) tail-append fast path; only
 * copy_to_user rollbacks scan backward from tail to restore exact order.
 */
static void job_ready_insert_sorted_locked(struct aipu_file_ctx *fctx, struct aipu_job *job)
{
	struct aipu_job *pos;

	WARN_ON_ONCE(job->in_ready_list);
	if (list_empty(&fctx->ready_list) ||
	    list_last_entry(&fctx->ready_list, struct aipu_job, node)->comp_order <=
	    job->comp_order) {
		list_add_tail(&job->node, &fctx->ready_list);
		goto inserted;
	}
	list_for_each_entry_reverse(pos, &fctx->ready_list, node) {
		if (pos->comp_order <= job->comp_order) {
			list_add(&job->node, &pos->node);
			goto inserted;
		}
	}
	list_add(&job->node, &fctx->ready_list);

inserted:
	job->in_ready_list = true;
	if (!job->private_wait)
		atomic_inc(&fctx->ready_jobs);
}

static void job_ready_del_locked(struct aipu_job *job)
{
	if (!job->in_ready_list)
		return;
	list_del_init(&job->node);
	job->in_ready_list = false;
	if (job->fctx && !job->private_wait)
		atomic_dec(&job->fctx->ready_jobs);
}

static void job_track_set_private_wait_locked(struct aipu_job_manager *manager,
					      struct aipu_job *job, bool new_priv)
{
	if (job->private_wait == new_priv)
		return;
	if (job->in_ready_list && job->fctx) {
		if (new_priv)
			atomic_dec(&job->fctx->ready_jobs);
		else
			atomic_inc(&job->fctx->ready_jobs);
	}
	job->private_wait = new_priv;
}

static struct aipu_thread_wait_queue *do_create_thread_wait_queue(int uthread_id, struct file *filp)
{
	struct aipu_thread_wait_queue *new_wait_queue =
		kzalloc(sizeof(*new_wait_queue), GFP_KERNEL);

	if (unlikely(!new_wait_queue))
		return ERR_PTR(-ENOMEM);
	new_wait_queue->ref_cnt = 0;
	kref_init(&new_wait_queue->kref);
	new_wait_queue->uthread_id = uthread_id;
	new_wait_queue->filp = filp;
	init_waitqueue_head(&new_wait_queue->p_wait);
	INIT_LIST_HEAD(&new_wait_queue->node);
	return new_wait_queue;
}

static struct aipu_thread_wait_queue *get_thread_wait_queue(struct aipu_thread_wait_queue *head,
							    int uthread_id, struct file *filp)
{
	struct aipu_thread_wait_queue *curr = NULL;

	if (unlikely(!head))
		return ERR_PTR(-EINVAL);

	list_for_each_entry(curr, &head->node, node) {
		if ((curr->uthread_id == uthread_id && uthread_id) ||
		    (curr->filp == filp && filp))
			return curr;
	}
	return ERR_PTR(-EINVAL);
}

static bool wait_queue_in_use(struct aipu_thread_wait_queue *queue)
{
	unsigned long flags;
	bool in_use = false;

	spin_lock_irqsave(&queue->p_wait.lock, flags);
	in_use = !list_empty(&queue->p_wait.head);
	spin_unlock_irqrestore(&queue->p_wait.lock, flags);

	return in_use;
}

/* Reclaim dormant zero-ref legacy queues once no poll table references them. Caller holds wq_lock. */
static void reclaim_dormant_wait_queues_locked(struct aipu_job_manager *manager)
{
	struct aipu_thread_wait_queue *curr = NULL;
	struct aipu_thread_wait_queue *next = NULL;

	if (!manager || !manager->wait_queue_head || !manager->dormant_wq_cnt)
		return;

	list_for_each_entry_safe(curr, next, &manager->wait_queue_head->node, node) {
		if (!curr->ref_cnt && !wait_queue_in_use(curr)) {
			list_del_init(&curr->node);
			atomic_dec(&manager->legacy_wq_cnt);
			if (curr->dormant) {
				curr->dormant = false;
				if (manager->dormant_wq_cnt)
					manager->dormant_wq_cnt--;
			}
			aipu_twq_put(curr);
		}
	}
}

static struct aipu_thread_wait_queue *create_thread_wait_queue(struct aipu_job_manager *manager,
							       struct aipu_thread_wait_queue *head,
							       int uthread_id, struct file *filp,
							       bool *created_out)
{
	struct aipu_thread_wait_queue *queue;

	if (created_out)
		*created_out = false;

	if (manager)
		reclaim_dormant_wait_queues_locked(manager);

	queue = get_thread_wait_queue(head, uthread_id, filp);
	if (IS_ERR(queue)) {
		queue = do_create_thread_wait_queue(uthread_id, filp);
		if (!IS_ERR(queue) && head) {
			list_add_tail(&queue->node, &head->node);
			if (manager)
				atomic_inc(&manager->legacy_wq_cnt);
			if (created_out)
				*created_out = true;
		} else {
			return queue;
		}
	}
	return queue;
}

static void delete_wait_queue(struct aipu_job_manager *manager,
			      struct aipu_thread_wait_queue **wait_queue_head)
{
	struct aipu_thread_wait_queue *curr = NULL;
	struct aipu_thread_wait_queue *next = NULL;

	if (wait_queue_head && *wait_queue_head) {
		list_for_each_entry_safe(curr, next, &(*wait_queue_head)->node, node) {
			list_del_init(&curr->node);
			aipu_twq_put(curr);
		}
		if (manager) {
			atomic_set(&manager->legacy_wq_cnt, 0);
			manager->dormant_wq_cnt = 0;
		}
		aipu_twq_put(*wait_queue_head);
		*wait_queue_head = NULL;
	}
}

static void delete_thread_wait_queue(struct aipu_job_manager *manager,
				     struct aipu_thread_wait_queue *head,
				     int uthread_id, struct file *filp)
{
	struct aipu_thread_wait_queue *curr = NULL;
	struct aipu_thread_wait_queue *next = NULL;

	if (unlikely(!head))
		return;

	reclaim_dormant_wait_queues_locked(manager);

	list_for_each_entry_safe(curr, next, &head->node, node) {
		if (!curr->ref_cnt && !wait_queue_in_use(curr)) {
			list_del_init(&curr->node);
			if (manager) {
				atomic_dec(&manager->legacy_wq_cnt);
				if (curr->dormant) {
					curr->dormant = false;
					if (manager->dormant_wq_cnt)
						manager->dormant_wq_cnt--;
				}
			}
			aipu_twq_put(curr);
		}
	}
}

static void release_job_wait_node_locked(struct aipu_job_manager *manager, struct aipu_job *job)
{
	struct aipu_thread_wait_queue *twq = job->twq;

	if (!twq)
		return;

	job->twq = NULL;
	twq->ref_cnt--;
	if (!twq->ref_cnt) {
		if (!wait_queue_in_use(twq)) {
			list_del_init(&twq->node);
			atomic_dec(&manager->legacy_wq_cnt);
			if (twq->dormant) {
				twq->dormant = false;
				if (manager->dormant_wq_cnt)
					manager->dormant_wq_cnt--;
			}
			aipu_twq_put(twq);
		} else if (!twq->dormant) {
			twq->dormant = true;
			manager->dormant_wq_cnt++;
		}
	}
	aipu_twq_put(twq);
}

static int init_aipu_job(struct aipu_job_manager *manager, struct aipu_job *job,
			 struct aipu_job_desc *desc, struct aipu_thread_wait_queue *queue,
			 struct file *filp)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);

	if (unlikely(!job))
		return -EINVAL;

	/* Atomic global and per-fd job admission bounds (hard IRQ-disabled walk cap). */
	kref_init(&job->kref);
	job->manager = manager;
	INIT_LIST_HEAD(&job->node);
	INIT_LIST_HEAD(&job->tcb_claim_node);
	INIT_LIST_HEAD(&job->cancel_node);
	job->admitted = false;
	job->global_admitted = false;

	if (desc) {
		if (atomic_inc_return(&manager->global_total_jobs) > AIPU_MAX_GLOBAL_JOBS) {
			atomic_dec(&manager->global_total_jobs);
			return -ENOSPC;
		}
		job->global_admitted = true;
	}

	if (fctx && desc) {
		if (atomic_inc_return(&fctx->total_jobs) > AIPU_MAX_JOBS_PER_FD) {
			atomic_dec(&fctx->total_jobs);
			if (job->global_admitted) {
				atomic_dec(&manager->global_total_jobs);
				job->global_admitted = false;
			}
			return -ENOSPC;
		}
		job->admitted = true;
	}

	if (likely(desc))
		job->desc = *desc;
	else
		memset(&job->desc, 0, sizeof(job->desc));

	job->fctx = fctx;
	aipu_file_ctx_get(fctx);

	if (queue) {
		if (queue->dormant) {
			queue->dormant = false;
			if (manager->dormant_wq_cnt)
				manager->dormant_wq_cnt--;
		}
		queue->ref_cnt++;
		aipu_twq_get(queue);
		job->twq = queue;
		job->thread_queue = &queue->p_wait;
	} else {
		job->twq = NULL;
		job->thread_queue = fctx ? &fctx->wait_queue : NULL;
	}

	job->filp = filp;
	job->uthread_id = task_pid_nr(current);
	job->core_id = -1;
	job->state = AIPU_JOB_STATE_IDLE;
	job->sched_time = ns_to_ktime(0);
	job->coredump_time = ns_to_ktime(0);
	job->done_time = ns_to_ktime(0);
	job->wake_up = 0;
	job->curr_hold_tcb = 0;
	job->hold_htbuf = NULL;
	memset(job->tcb_bufs, 0, sizeof(job->tcb_bufs));
	job->tcb_buf_cnt = 0;
	memset(job->tcb_regs, 0, sizeof(job->tcb_regs));
	job->tcb_reg_cnt = 0;
	job->tcb_head_pa = 0;
	job->tcb_span_lo = 0;
	job->tcb_span_hi = 0;
	job->tcb_claimed = false;
	job->prof_filp = NULL;
	job->prof_head = NULL;
	job->kseq = atomic64_inc_return(&manager->next_kseq);
	job->comp_order = 0;
	job->tracked = false;
	job->in_ready_list = false;
	job->private_wait = false;
	job->orphaned = false;
	job->coredump_signaled = false;
	job->in_fence_fired = false;
	job->out_fence = NULL;
	job->fence_err = 0;
	job->in_fence = NULL;
	job->manager = manager;
	atomic_set(&job->fence_cb_armed, 0);

	return 0;
}

static inline bool aipu_range_overlaps(u64 a_lo, u64 a_hi, u64 b_lo, u64 b_hi)
{
	return a_lo < b_hi && b_lo < a_hi;
}

/*
 * Atomically claim exclusive ownership of a V3 job's writable task-TCB range
 * BEFORE aipu_mm_hold_tcb_buf_alloc() mutates prev->next, preventing concurrent
 * submissions from overwriting an in-flight job's TCB chain.
 */
static int aipu_job_claim_tcb_range(struct aipu_job *job, struct aipu_file_ctx *fctx)
{
	u64 head_lo, head_hi, task_lo, task_hi;
	struct aipu_job *other;
	unsigned long flags;

	if (!job || !fctx || job->desc.aipu_version != AIPU_ISA_VERSION_ZHOUYI_V3)
		return 0;

	head_lo = job->desc.head_tcb_pa;
	task_lo = job->desc.first_task_tcb_pa ?
		  job->desc.first_task_tcb_pa : job->desc.last_task_tcb_pa;
	if (!head_lo || !job->desc.last_task_tcb_pa || task_lo > job->desc.last_task_tcb_pa)
		return -EINVAL;
	if (check_add_overflow(head_lo, (u64)sizeof(struct aipu_tcb), &head_hi) ||
	    check_add_overflow(job->desc.last_task_tcb_pa, (u64)sizeof(struct aipu_tcb), &task_hi))
		return -EINVAL;

	spin_lock_irqsave(&fctx->tcb_lock, flags);
	list_for_each_entry(other, &fctx->active_tcb_ranges, tcb_claim_node) {
		u64 o_head_lo = other->tcb_head_pa;
		u64 o_head_hi = o_head_lo + sizeof(struct aipu_tcb);

		if (aipu_range_overlaps(head_lo, head_hi, o_head_lo, o_head_hi) ||
		    aipu_range_overlaps(head_lo, head_hi, other->tcb_span_lo, other->tcb_span_hi) ||
		    aipu_range_overlaps(task_lo, task_hi, o_head_lo, o_head_hi) ||
		    aipu_range_overlaps(task_lo, task_hi, other->tcb_span_lo, other->tcb_span_hi)) {
			spin_unlock_irqrestore(&fctx->tcb_lock, flags);
			return -EBUSY;
		}
	}
	job->tcb_head_pa = head_lo;
	job->tcb_span_lo = task_lo;
	job->tcb_span_hi = task_hi;
	job->tcb_claimed = true;
	list_add_tail(&job->tcb_claim_node, &fctx->active_tcb_ranges);
	spin_unlock_irqrestore(&fctx->tcb_lock, flags);
	return 0;
}

static void aipu_job_unclaim_tcb_range(struct aipu_job *job)
{
	struct aipu_file_ctx *fctx;
	unsigned long flags;

	if (!job || !job->fctx)
		return;

	fctx = job->fctx;
	spin_lock_irqsave(&fctx->tcb_lock, flags);
	if (job->tcb_claimed) {
		list_del_init(&job->tcb_claim_node);
		job->tcb_claimed = false;
	}
	spin_unlock_irqrestore(&fctx->tcb_lock, flags);
}

static void aipu_job_unpin_tcbs(struct aipu_job *job)
{
	u32 i;

	for (i = 0; i < job->tcb_buf_cnt; i++) {
		if (job->tcb_bufs[i]) {
			aipu_mm_v3_buffer_put(job->tcb_bufs[i]);
			job->tcb_bufs[i] = NULL;
		}
	}
	job->tcb_buf_cnt = 0;

	for (i = 0; i < job->tcb_reg_cnt; i++) {
		if (job->tcb_regs[i]) {
			aipu_mm_region_put(job->tcb_regs[i]);
			job->tcb_regs[i] = NULL;
		}
	}
	job->tcb_reg_cnt = 0;
}

static void aipu_job_kref_release(struct kref *kref)
{
	struct aipu_job *job = container_of(kref, struct aipu_job, kref);
	struct aipu_job_manager *manager = job->manager;

	aipu_job_unclaim_tcb_range(job);
	if (job->out_fence) {
		dma_fence_set_error(&job->out_fence->base,
				    job->fence_err ? job->fence_err : -ECANCELED);
		dma_fence_signal(&job->out_fence->base);
		dma_fence_put(&job->out_fence->base);
		job->out_fence = NULL;
	}
	if (job->in_fence) {
		dma_fence_put(job->in_fence);
		job->in_fence = NULL;
	}
	job->hold_htbuf = NULL;
	aipu_job_unpin_tcbs(job);
	if (job->twq && manager) {
		mutex_lock(&manager->wq_lock);
		release_job_wait_node_locked(manager, job);
		mutex_unlock(&manager->wq_lock);
	}
	if (job->fctx) {
		if (job->admitted) {
			atomic_dec(&job->fctx->total_jobs);
			job->admitted = false;
		}
		aipu_file_ctx_put(job->fctx);
		job->fctx = NULL;
	}
	if (job->global_admitted && manager) {
		atomic_dec(&manager->global_total_jobs);
		job->global_admitted = false;
	}

	kmem_cache_free(manager->job_cache, job);
}

static inline void aipu_job_get(struct aipu_job *job)
{
	if (job)
		kref_get(&job->kref);
}

static inline void aipu_job_put(struct aipu_job *job)
{
	if (job)
		kref_put(&job->kref, aipu_job_kref_release);
}

/*
 * Centralized input-fence callback & dispatch-work teardown (sleepable context).
 * Safe to call from any retirement, cancellation, timeout, or teardown path.
 */
static void aipu_job_cancel_in_fence(struct aipu_job *job)
{
	if (!job || !atomic_xchg(&job->fence_cb_armed, 0))
		return;

	if (job->in_fence &&
	    dma_fence_remove_callback(job->in_fence, &job->in_fence_cb)) {
		/* Callback never fired; release the kref owned by callback/work. */
		aipu_job_put(job);
		return;
	}

	/*
	 * Callback already fired and queued fence_work. If we cancel it before
	 * it runs, drop its kref here; otherwise wait for it to finish and drop
	 * its own kref.
	 */
	if (cancel_work_sync(&job->fence_work))
		aipu_job_put(job);
}

static void release_aipu_job(struct aipu_job_manager *manager, struct aipu_job *job)
{
	if (!job)
		return;
	aipu_job_cancel_in_fence(job);
	aipu_job_put(job);
}

static struct aipu_job *create_aipu_job(struct aipu_job_manager *manager,
					struct aipu_job_desc *desc,
					struct aipu_thread_wait_queue *queue, struct file *filp)
{
	int ret = 0;
	struct aipu_job *new_aipu_job = NULL;

	new_aipu_job = kmem_cache_zalloc(manager->job_cache, GFP_KERNEL);
	if (unlikely(!new_aipu_job))
		return ERR_PTR(-ENOMEM);

	ret = init_aipu_job(manager, new_aipu_job, desc, queue, filp);
	if (unlikely(ret)) {
		aipu_job_put(new_aipu_job);
		return ERR_PTR(ret);
	}

	return new_aipu_job;
}

static void remove_aipu_job(struct aipu_job_manager *manager, struct aipu_job *job)
{
	WARN_ON(!job);
	list_del_init(&job->node);
	if (job->tracked)
		job->tracked = false;
	release_aipu_job(manager, job);
}

static void delete_job_queue(struct aipu_job_manager *manager, struct aipu_job **head)
{
	struct aipu_job *curr = NULL;
	struct aipu_job *next = NULL;

	if (head && *head) {
		list_for_each_entry_safe(curr, next, &(*head)->node, node)
			remove_aipu_job(manager, curr);
		aipu_job_put(*head);
		*head = NULL;
	}
}

inline bool is_job_version_match(struct aipu_partition *core, struct aipu_job_desc *user_job)
{
	if (core->arch == user_job->aipu_arch && user_job->version_compatible)
		return true;

	return (core->arch == user_job->aipu_arch) &&
		(core->version == user_job->aipu_version) &&
		(core->config == user_job->aipu_config);
}

inline bool is_job_ok_for_core(struct aipu_partition *core, struct aipu_job_desc *user_job)
{
	if (!is_job_version_match(core, user_job)) {
		dev_err(core->dev, "invalid specified arch %d or version %d or configuration %d\n",
			core->arch, core->version, core->config);
		return false;
	}

	if (user_job->dtcm_size_kb > (core->dtcm_size >> 10)) {
		dev_err(core->dev, "the requested dtcm size (%dKB) > total dtcm size (%dKB)\n",
			user_job->dtcm_size_kb, core->dtcm_size >> 10);
		return false;
	}

	return true;
}

static bool is_user_job_valid(struct aipu_job_manager *manager, struct aipu_job_desc *user_job)
{
	u32 partition_id = user_job->partition_id;
	u32 core_id = user_job->core_id;
	u32 part_cnt;
	struct aipu_partition *partition = NULL;
	struct aipu_partition *core = NULL;

	if (!manager || !manager->partitions || manager->partition_cnt <= 0)
		return false;

	part_cnt = (u32)manager->partition_cnt;

	/* Enforce hardware ISA version compatibility at common submission entry. */
	if (manager->version >= AIPU_ISA_VERSION_ZHOUYI_V3) {
		if (user_job->aipu_version != (u32)manager->version) {
			dev_err(manager->dev, "invalid version number (%u, expected %d)",
				user_job->aipu_version, manager->version);
			return false;
		}
		if (partition_id >= part_cnt) {
			dev_err(manager->dev, "invalid partition ID (%u >= %u)",
				partition_id, part_cnt);
			return false;
		}
	} else if (user_job->aipu_version >= AIPU_ISA_VERSION_ZHOUYI_V3) {
		dev_err(manager->dev, "invalid version number (%u, hw is %d)",
			user_job->aipu_version, manager->version);
		return false;
	}

	if (user_job->aipu_version >= AIPU_ISA_VERSION_ZHOUYI_V3_2) {
		if (partition_id > 1) {
			dev_err(manager->dev, "invalid partition ID (%u)", partition_id);
			return false;
		}
		return true;
	}

	/* for v3: partition->clusters->cores arch */
	if (user_job->aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3) {
		/*
		 * enable_prof is documented v1/v2-only, and the
		 * V3 completion path would call sky1's all-NULL soc_ops
		 * vtable through it, in hard-IRQ context. Refuse the
		 * input the hardware cannot service.
		 */
		if (user_job->enable_prof) {
			dev_err(manager->dev,
				"invalid job: enable_prof is not supported on v3");
			return false;
		}

		/* Reject ambiguous dual-QoS flags so software and hardware QoS never disagree. */
		if ((user_job->exec_flag & AIPU_JOB_EXEC_FLAG_QOS_SLOW) &&
		    (user_job->exec_flag & AIPU_JOB_EXEC_FLAG_QOS_FAST)) {
			dev_err(manager->dev,
				"invalid job: both QOS_SLOW and QOS_FAST set");
			return false;
		}

		if (user_job->exec_flag & AIPU_JOB_EXEC_FLAG_DBG_DISPATCH) {
			int en_cnt;

			partition = &manager->partitions[partition_id];
			en_cnt = atomic_read(&partition->clusters[0].en_core_cnt);
			if (en_cnt <= 0 || core_id >= (u32)en_cnt) {
				dev_err(partition->dev,
					"invalid core ID (%u) >= enabled core count (%d)",
					core_id, en_cnt);
				return false;
			}
		}

		return true;
	}

	/* for non-v3 archs, a partition just means an AIPU core */
	if (user_job->is_defer_run) {
		if (core_id >= part_cnt) {
			dev_err(manager->dev, "invalid core ID (%u) >= core count (%u)",
				core_id, part_cnt);
			return false;
		}

		core = &manager->partitions[core_id];
		return is_job_ok_for_core(core, user_job);
	}

	/* for non-v3 normal execution: find an available core ID */
	for (core_id = 0; core_id < part_cnt; core_id++) {
		core = &manager->partitions[core_id];
		if (is_job_ok_for_core(core, user_job))
			return true;
	}

	return false;
}

static int get_available_core_no_lock(struct aipu_job_manager *manager, struct aipu_job *job)
{
	int id = 0;
	struct aipu_partition *core = NULL;

	if (unlikely(!manager))
		return -1;

	for (id = 0; id < manager->partition_cnt; id++) {
		core = &manager->partitions[id];
		if (!atomic_read(&core->disable) && manager->idle_bmap[id] &&
		    is_job_ok_for_core(core, &job->desc))
			return id;
	}

	return -1;
}

static void reserve_core_for_job_no_lock(struct aipu_job_manager *manager, struct aipu_job *job,
					 int do_trigger)
{
	struct aipu_partition *sched_core = NULL;
	int ret = 0;

	WARN_ON(job->core_id < 0);
	WARN_ON(job->core_id >= manager->partition_cnt);

	sched_core = &manager->partitions[job->core_id];
	manager->idle_bmap[job->core_id] = 0;
	/*
	 * stamped unconditionally: the Job Deadline needs a
	 * dispatch time on every job, not only profiled ones.
	 */
	job->sched_time = ktime_get();

	ret = sched_core->ops->reserve(sched_core, &job->desc, do_trigger, 0);
	if (do_trigger && !ret)
		job_track_state_locked(manager, job, AIPU_JOB_STATE_RUNNING);

	if (do_trigger)
		dev_dbg(sched_core->dev, "[Job %lld of Thread %d] trigger job running done\n",
			job->desc.job_id, job->uthread_id);
	else
		dev_dbg(sched_core->dev, "[Job %lld of Thread %d] reserve for deferred job done\n",
			job->desc.job_id, job->uthread_id);
}

static int aipu_job_manager_destroy_command_pool_no_lock(struct aipu_job_manager *manager,
							 struct aipu_partition *partition);

static void aipu_pool_clear_qlists_no_lock(struct aipu_job_manager *manager,
					   struct command_pool *pool)
{
	int q;

	for (q = 0; q < AIPU_JOB_QOS_MAX; q++) {
		if (pool->qlist[q].tail_htbuf) {
			aipu_mm_hold_tcb_unpin_tail(manager->mm, pool->qlist[q].tail_htbuf);
			pool->qlist[q].tail_htbuf = NULL;
		}
	}
	memset(pool->qlist, 0, sizeof(pool->qlist));
}

static void check_enable_tec_interrupts(struct aipu_job_manager *manager,
					struct aipu_partition *partition,
					struct aipu_job *job)
{
	struct aipu_hold_tcb_buf *htbuf = NULL;
	struct command_pool *pool;

	if (!manager || !partition || !job || !manager->pools ||
	    partition->id >= (u32)manager->partition_cnt)
		return;

	pool = &manager->pools[partition->id];
	if (pool->tec_intr_en)
		return;

	htbuf = job->hold_htbuf ? job->hold_htbuf :
		aipu_mm_get_hold_htbuf(manager->mm, job->curr_hold_tcb);
	if (!htbuf) {
		dev_err(partition->dev, "get hold tbuf failed: 0x%llx\n", job->curr_hold_tcb);
		return;
	}

	if (!aipu_mm_htbuf_has_pprint(manager->mm, htbuf))
		return;

	partition->ops->enable_interrupt(partition, true);
	pool->tec_intr_en = true;
}

/*
 * Restore cleanup responsibility for a created idle command pool when a
 * dispatch attempt fails after canceling retention or when immediate
 * destruction fails. Caller holds manager->lock.
 */
/*
 * Restore cleanup ownership for an idle created command pool whenever a
 * dispatch, cluster config, suspend, or immediate destruction fails.
 * If @try_immediate is true and pool_retain_us==0, attempts immediate destroy
 * first; on failure (or when !try_immediate), arms pool_retain_timer so
 * pool_retain_work explicitly owns retrying destruction. Caller holds manager->lock.
 */
static void aipu_restore_pool_cleanup_no_lock(struct aipu_job_manager *manager,
					      struct aipu_partition *partition,
					      bool try_immediate)
{
	struct aipu_priv *aipu = (struct aipu_priv *)manager->priv;
	struct command_pool *pool;
	u32 retain_us;

	if (!manager || !partition || !manager->pools ||
	    partition->id >= (u32)manager->partition_cnt)
		return;

	pool = &manager->pools[partition->id];
	if (!pool->created || manager->retain_stopped || atomic_read(&manager->is_suspend))
		return;

	retain_us = READ_ONCE(pool_retain_us);
	if (!retain_us) {
		if (try_immediate &&
		    !aipu_job_manager_destroy_command_pool_no_lock(manager, partition))
			return;
		retain_us = 200U;
	}

	pool->retained = true;
	pool->retain_gen++;
	pool->retain_expire_at = ktime_add_us(ktime_get(), retain_us);
	if (aipu)
		hrtimer_start(&aipu->pool_retain_timer,
			      ns_to_ktime((u64)retain_us * NSEC_PER_USEC),
			      HRTIMER_MODE_REL);
}

static int schedule_v3_job_no_lock(struct aipu_job_manager *manager, struct aipu_job *job)
{
	int ret = 0;
	int trigger_type = 0;
	u32 partition_id = job->desc.partition_id;
	u32 retain_us = READ_ONCE(pool_retain_us);
	struct aipu_partition *partition;
	struct command_pool *pool;
	struct qos *qlist = NULL;
	struct qos saved_qlists[AIPU_JOB_QOS_MAX];
	struct aipu_hold_tcb_link_snap link_snap;
	struct aipu_hold_tcb_buf *old_tail_htbuf = NULL;
	u32 saved_last_exec_flag;
	bool was_retained = false;
	bool hw_idle_reset = false;
	bool part_running;
	struct aipu_hold_tcb_buf *htbuf = NULL;
	int q;

	if (!manager->pools || !manager->partitions ||
	    partition_id >= (u32)manager->partition_cnt)
		return -EINVAL;

	partition = &manager->partitions[partition_id];
	pool = &manager->pools[partition_id];
	part_running = (manager->part_counts &&
			partition_id < (u32)manager->partition_cnt &&
			manager->part_counts[partition_id].running > 0);

	htbuf = job->hold_htbuf ? job->hold_htbuf :
		aipu_mm_get_hold_htbuf(manager->mm, job->curr_hold_tcb);
	if (!htbuf) {
		dev_err(partition->dev, "get hold tcb buffer failed.");
		return -EINVAL;
	}

	memset(&link_snap, 0, sizeof(link_snap));

	/* Cancel any pending idle retention epoch before evaluating pool state. */
	if (pool->retained) {
		was_retained = true;
		pool->retained = false;
		pool->retain_expire_at = ns_to_ktime(0);
		pool->retain_gen++;
	}

	/*
	 * Debug-dispatch tasks cannot inherit an existing normal pool, and must
	 * NEVER silently destroy a live normal pool with hardware-active jobs.
	 */
	if (pool->created && !pool->debug &&
	    (job->desc.exec_flag & AIPU_JOB_EXEC_FLAG_DBG_DISPATCH)) {
		if (part_running) {
			dev_err(partition->dev,
				"debug dispatch rejected: normal command pool has active jobs\n");
			return -EBUSY;
		}
		ret = aipu_job_manager_destroy_command_pool_no_lock(manager, partition);
		if (ret || pool->created) {
			dev_err(partition->dev,
				"failed to destroy normal command pool before debug dispatch (%d)\n",
				ret);
			aipu_restore_pool_cleanup_no_lock(manager, partition, false);
			return ret ? ret : -EFAULT;
		}
	}

	/* Match hardware get_qos() normalization identically (0 and QOS_SLOW -> SLOW; QOS_FAST -> FAST). */
	if (get_qos(job->desc.exec_flag) == TSM_QOS_FAST)
		qlist = &pool->qlist[AIPU_JOB_QOS_FAST];
	else
		qlist = &pool->qlist[AIPU_JOB_QOS_SLOW];

	/**
	 * 1. debug-dispatch tasks cannot be linked to any existing command pool.
	 * 2. command pool containing debug-dispatch tasks cannot be linked by any task TCB;
	 * 3. we must create a new command pool to enable debug-dispatch.
	 */
	if (pool->debug) {
		dev_err(partition->dev, "debug-dispatch command pool cannot be linked");
		if (!part_running)
			aipu_restore_pool_cleanup_no_lock(manager, partition, true);
		return -EINVAL;
	}

	/*
	 * Strict default lifecycle (pool_retain_us == 0): never reuse an idle
	 * created pool via RETAIN_DISPATCH; destroy it first and proceed via
	 * stock CREATE. Only allow RETAIN_DISPATCH when explicitly opted in
	 * via pool_retain_us > 0.
	 */
	if (!retain_us && pool->created && !pool->debug && !part_running) {
		ret = aipu_job_manager_destroy_command_pool_no_lock(manager, partition);
		if (ret || pool->created) {
			dev_err(partition->dev,
				"failed to destroy idle command pool before CREATE (%d)\n",
				ret);
			aipu_restore_pool_cleanup_no_lock(manager, partition, false);
			return ret ? ret : -EFAULT;
		}
	}

	memcpy(saved_qlists, pool->qlist, sizeof(saved_qlists));
	saved_last_exec_flag = pool->last_exec_flag;

	/*
	 * Opt-in retention path (pool_retain_us > 0 only): if a created normal
	 * pool was retained or drained to hardware IDLE, start a fresh TCB head
	 * via RETAIN_DISPATCH (deferred unpin of saved tails until commit).
	 */
	if (retain_us && pool->created && !pool->debug &&
	    (was_retained ||
	     (!part_running && partition->ops->is_pool_idle &&
	      partition->ops->is_pool_idle(partition)))) {
		memset(pool->qlist, 0, sizeof(pool->qlist));
		hw_idle_reset = true;
	}

	if (!pool->created)
		trigger_type = ZHOUYI_TRIGGER_TYPE_CREATE;
	else if (retain_us && (was_retained || hw_idle_reset))
		trigger_type = ZHOUYI_TRIGGER_TYPE_RETAIN_DISPATCH;
	else if (pool->aborted || !qlist->pool_head)
		trigger_type = ZHOUYI_TRIGGER_TYPE_UPDATE_DISPATCH;
	else
		trigger_type = ZHOUYI_TRIGGER_TYPE_DISPATCH;

	check_enable_tec_interrupts(manager, partition, job);

	if (job->desc.exec_flag & AIPU_JOB_EXEC_FLAG_DBG_DISPATCH)
		trigger_type = ZHOUYI_TRIGGER_TYPE_DEBUG_DISPATCH;

	/* remove init tcb of single group jobs to make them run in parallel on multi-core */
	if (atomic_read(&partition->clusters[0].en_core_cnt) != 1 &&
	    job->desc.first_task_tcb_pa &&
	    pool->last_exec_flag & AIPU_JOB_EXEC_FLAG_SINGLE_GROUP &&
	    job->desc.exec_flag & AIPU_JOB_EXEC_FLAG_SINGLE_GROUP  &&
	    !(pool->last_exec_flag & AIPU_JOB_EXEC_FLAG_SEG_MMU)   &&
	    !(job->desc.exec_flag & AIPU_JOB_EXEC_FLAG_SEG_MMU))
		job->desc.head_tcb_pa = job->desc.first_task_tcb_pa;

	old_tail_htbuf = qlist->tail_htbuf;

	if (!qlist->pool_head) {
		qlist->pool_head = job->desc.head_tcb_pa;
		htbuf->prev_hold_tcb = 0;
		htbuf->prev_htbuf = NULL;
	} else {
		struct aipu_hold_tcb_buf *prev_htbuf =
			(qlist->tail_htbuf && qlist->tail_htbuf->head == qlist->curr_tail) ?
			qlist->tail_htbuf :
			aipu_mm_get_hold_htbuf(manager->mm, qlist->curr_tail);

		ret = aipu_mm_link_tcb_htbuf_snap(manager->mm, prev_htbuf, htbuf,
						  lower_32_bits(job->desc.head_tcb_pa -
								manager->asid0_base),
						  job->desc.job_id, &link_snap);
		if (ret) {
			dev_err(partition->dev, "link TCB 0x%llx to 0x%llx failed (step 2)",
				job->desc.head_tcb_pa, qlist->curr_tail);
			memcpy(pool->qlist, saved_qlists, sizeof(saved_qlists));
			if (pool->created && !part_running)
				aipu_restore_pool_cleanup_no_lock(manager, partition, true);
			return ret;
		}
	}

	/* Verify stale latched hardware IRQ bits are cleared before idle dispatch. */
	if (!part_running && partition->ops->clear_stale_irq) {
		ret = partition->ops->clear_stale_irq(partition);
		if (ret) {
			dev_err(partition->dev,
				"refusing dispatch on partition #%u: stale IRQ clear failed (%d)\n",
				partition->id, ret);
			if (link_snap.linked)
				aipu_mm_rollback_link_htbuf_snap(manager->mm, htbuf, &link_snap);
			memcpy(pool->qlist, saved_qlists, sizeof(saved_qlists));
			pool->last_exec_flag = saved_last_exec_flag;
			if (pool->created && !part_running)
				aipu_restore_pool_cleanup_no_lock(manager, partition, true);
			return ret;
		}
	}

	/* Pin the new chain tail BEFORE publishing so it cannot be reused while live. */
	aipu_mm_hold_tcb_pin_tail(manager->mm, htbuf);
	qlist->curr_head = job->desc.head_tcb_pa;
	qlist->curr_tail = htbuf->head;
	qlist->tail_tcb  = htbuf->hold_tcb;
	qlist->tail_htbuf = htbuf;
	pool->last_exec_flag = job->desc.exec_flag;
	dev_dbg(partition->dev, "tail htcb index %llu status %d.\n", htbuf->index, htbuf->status);

	ret = partition->ops->reserve(partition, &job->desc, trigger_type, 0);
	if (!ret) {
		if (hw_idle_reset) {
			for (q = 0; q < AIPU_JOB_QOS_MAX; q++) {
				if (saved_qlists[q].tail_htbuf)
					aipu_mm_hold_tcb_unpin_tail(manager->mm,
								    saved_qlists[q].tail_htbuf);
			}
		} else if (old_tail_htbuf) {
			aipu_mm_hold_tcb_unpin_tail(manager->mm, old_tail_htbuf);
		}

		if (partition->ops->is_pool_idle && partition->ops->is_pool_idle(partition))
			dev_warn_ratelimited(partition->dev,
				"job 0x%llx: command pool reads IDLE right after its dispatch\n",
				job->desc.job_id);

		if (trigger_type == ZHOUYI_TRIGGER_TYPE_CREATE ||
		    trigger_type == ZHOUYI_TRIGGER_TYPE_DEBUG_DISPATCH)
			pool->created = true;

		if (trigger_type == ZHOUYI_TRIGGER_TYPE_DEBUG_DISPATCH)
			pool->debug = true;

		if (pool->aborted)
			pool->aborted = false;
	} else {
		/* Unpin the failed new tail and restore exact pre-dispatch chains. */
		aipu_mm_hold_tcb_unpin_tail(manager->mm, htbuf);
		if (link_snap.linked)
			aipu_mm_rollback_link_htbuf_snap(manager->mm, htbuf, &link_snap);
		memcpy(pool->qlist, saved_qlists, sizeof(saved_qlists));
		pool->last_exec_flag = saved_last_exec_flag;
		if (pool->created && !part_running)
			aipu_restore_pool_cleanup_no_lock(manager, partition, true);
	}

	return ret;
}

/*
 * Job Deadline (submission timeout):
 * - When job_deadline_s > 0, that value applies to RUNNING, COREDUMPING,
 *   DEFERRED, and FENCE_WAIT jobs. A RUNNING or COREDUMPING job exceeding
 *   the deadline enters AIPU_JOB_STATE_RECOVERING for hardware quiescence
 *   (abort, pool destroy, idle confirmation, and soft-reset escalation).
 * - When job_deadline_s == 0, optional submission deadlines for RUNNING and
 *   DEFERRED jobs are disabled, while mandatory recovery (recovery_work,
 *   including bounded 5 s coredump escalation and orphan quiescence) and the
 *   default 30 s FENCE_WAIT dependency timeout remain unconditionally active.
 */
static uint job_deadline_s = 30;
module_param(job_deadline_s, uint, 0644);
MODULE_PARM_DESC(job_deadline_s,
		 "seconds a running/deferred job may wait before recovery is triggered (default 30, 0 disables running/deferred deadlines)");

#define AIPU_JOB_DEADLINE_SWEEP_MS 5000

static bool retire_drained_pool_no_lock(struct aipu_job_manager *manager,
					struct aipu_partition *partition);
static bool retire_done_jobs_no_lock(struct aipu_job_manager *manager,
				     struct aipu_partition *partition,
				     struct aipu_wake_batch *wake_batch,
				     struct list_head *fence_list,
				     bool *need_orphan_reap);
static void unlink_job_hold_tcb_no_lock(struct aipu_job_manager *manager,
					struct aipu_job *job, struct device *dev);
static void aipu_job_manager_arm_recovery(struct aipu_job_manager *manager);

/* Attempt to abort and destroy a V3 command pool and confirm hardware is idle. */
static bool aipu_job_manager_quiesce_partition_no_lock(struct aipu_job_manager *manager,
						       struct aipu_partition *partition)
{
	struct command_pool *pool;
	int ret;

	if (!manager || !partition || !manager->pools ||
	    partition->id >= (u32)manager->partition_cnt)
		return false;

	pool = &manager->pools[partition->id];
	pool->retained = false;
	pool->retain_expire_at = ns_to_ktime(0);
	pool->retain_gen++;

	if (partition->ops->is_pool_idle && partition->ops->is_pool_idle(partition)) {
		if (pool->created) {
			aipu_job_manager_destroy_command_pool_no_lock(manager, partition);
			if (pool->created) {
				/* Preserve cleanup ownership and require escalation on destroy failure. */
				aipu_restore_pool_cleanup_no_lock(manager, partition, false);
				return false;
			}
		}
		if (!partition->ops->is_pool_idle(partition))
			return false;
		if (partition->ops->clear_stale_irq &&
		    partition->ops->clear_stale_irq(partition))
			return false;
		return true;
	}

	if (!pool->created) {
		if (!partition->ops->is_pool_idle || partition->ops->is_pool_idle(partition)) {
			if (partition->ops->clear_stale_irq &&
			    partition->ops->clear_stale_irq(partition))
				return false;
			return true;
		}
		return false;
	}

	ret = partition->ops->abort_command_pool(partition, 0);
	if (ret) {
		aipu_restore_pool_cleanup_no_lock(manager, partition, false);
		return false;
	}

	pool->aborted = true;
	aipu_job_manager_destroy_command_pool_no_lock(manager, partition);
	if (pool->created) {
		aipu_restore_pool_cleanup_no_lock(manager, partition, false);
		return false;
	}
	if (partition->ops->is_pool_idle && !partition->ops->is_pool_idle(partition))
		return false;
	if (partition->ops->clear_stale_irq &&
	    partition->ops->clear_stale_irq(partition))
		return false;
	return true;
}

static enum hrtimer_restart aipu_pool_retain_timer_fn(struct hrtimer *timer)
{
	struct aipu_priv *aipu = container_of(timer, struct aipu_priv, pool_retain_timer);

	if (!atomic_read(&aipu->job_manager.is_suspend))
		schedule_work(&aipu->pool_retain_work);
	return HRTIMER_NORESTART;
}

static void aipu_job_manager_pool_retain_work(struct work_struct *work)
{
	struct aipu_priv *aipu = container_of(work, struct aipu_priv, pool_retain_work);
	struct aipu_job_manager *manager = &aipu->job_manager;
	unsigned long flags;
	ktime_t now, next_expire = ns_to_ktime(0);
	bool rearm = false;
	int id;

	spin_lock_irqsave(&manager->lock, flags);
	if (manager->retain_stopped || atomic_read(&manager->is_suspend) ||
	    !atomic_read(&aipu->hw_powered) || !manager->pools || !manager->partitions)
		goto unlock;

	now = ktime_get();
	for (id = 0; id < manager->partition_cnt; id++) {
		struct aipu_partition *partition = &manager->partitions[id];
		struct command_pool *pool = &manager->pools[id];
		u32 part_running = (manager->part_counts && id < manager->partition_cnt) ?
				   manager->part_counts[id].running : manager->hw_active_jobs;

		if (!pool->created || !pool->retained)
			continue;

		/*
		 * Transfer cleanup ONLY when hardware-active jobs are running on
		 * this partition (guaranteed to fire completion BH); software-only
		 * DEFERRED/FENCE_WAIT jobs must never cancel idle pool cleanup.
		 */
		if (part_running) {
			pool->retained = false;
			pool->retain_expire_at = ns_to_ktime(0);
			pool->retain_gen++;
			continue;
		}

		/* Verify absolute monotonic expiry so an older wakeup cannot cut a newer epoch short. */
		if (ktime_compare(now, pool->retain_expire_at) < 0) {
			if (!rearm || ktime_compare(pool->retain_expire_at, next_expire) < 0) {
				next_expire = pool->retain_expire_at;
				rearm = true;
			}
			continue;
		}

		/*
		 * For a healthy non-aborted pool whose tail is not yet grid-end
		 * or hardware still reads busy, rearm retry so cleanup ownership
		 * is never lost. Aborted/debug pools proceed straight to destroy.
		 */
		if ((!pool->aborted && !pool->debug &&
		     (!is_grid_end(pool->qlist[AIPU_JOB_QOS_SLOW].tail_tcb) ||
		      !is_grid_end(pool->qlist[AIPU_JOB_QOS_FAST].tail_tcb))) ||
		    (partition->ops->is_pool_idle && !partition->ops->is_pool_idle(partition))) {
			u32 retry_us = max_t(u32, READ_ONCE(pool_retain_us), 200U);

			pool->retain_expire_at = ktime_add_us(now, retry_us);
			if (!rearm || ktime_compare(pool->retain_expire_at, next_expire) < 0) {
				next_expire = pool->retain_expire_at;
				rearm = true;
			}
			continue;
		}

		if (aipu_job_manager_destroy_command_pool_no_lock(manager, partition)) {
			u32 retry_us = max_t(u32, READ_ONCE(pool_retain_us), 200U);

			pool->recovery_retries++;
			if (pool->recovery_retries >= AIPU_RECOVERY_RESET_RETRIES &&
			    !manager->hw_active_jobs && aipu->ops &&
			    aipu->ops->global_soft_reset) {
				dev_err_ratelimited(partition->dev,
					"idle pool #%d failed destroy %u times; issuing global soft reset\n",
					id, pool->recovery_retries);
				if (!aipu->ops->global_soft_reset(aipu)) {
					int p;

					for (p = 0; p < manager->partition_cnt; p++) {
						struct aipu_partition *rp = &manager->partitions[p];

						if (rp->ops && rp->ops->initialize)
							rp->ops->initialize(rp);
						if (rp->ops && rp->ops->clear_stale_irq)
							(void)rp->ops->clear_stale_irq(rp);
						aipu_pool_clear_qlists_no_lock(manager,
									       &manager->pools[p]);
						manager->pools[p].created = false;
						manager->pools[p].debug = false;
						manager->pools[p].aborted = false;
						manager->pools[p].dbg_do_destroy = false;
						manager->pools[p].tec_intr_en = false;
						manager->pools[p].retained = false;
						manager->pools[p].recovery_retries = 0;
						manager->pools[p].retain_expire_at = ns_to_ktime(0);
						manager->pools[p].retain_gen++;
					}
					break;
				}
				retry_us = AIPU_RECOVERY_SWEEP_MS * USEC_PER_MSEC;
			}

			pool->retain_expire_at = ktime_add_us(now, retry_us);
			if (!rearm || ktime_compare(pool->retain_expire_at, next_expire) < 0) {
				next_expire = pool->retain_expire_at;
				rearm = true;
			}
		}
	}

	/* Arm timer INSIDE manager->lock while retain_stopped is guaranteed false. */
	if (rearm && !manager->retain_stopped && !atomic_read(&manager->is_suspend)) {
		ktime_t rem = ktime_sub(next_expire, ktime_get());

		if (ktime_to_ns(rem) <= 0)
			rem = ns_to_ktime(1000);
		hrtimer_start(&aipu->pool_retain_timer, rem, HRTIMER_MODE_REL);
	}

unlock:
	spin_unlock_irqrestore(&manager->lock, flags);
}

static void aipu_job_manager_orphan_reap_work(struct work_struct *work)
{
	struct aipu_priv *aipu = container_of(work, struct aipu_priv, orphan_reap_work);
	struct aipu_job_manager *manager = &aipu->job_manager;
	struct aipu_job *job, *next;
	LIST_HEAD(reap_list);
	unsigned long flags;

	spin_lock_irqsave(&manager->lock, flags);
	list_splice_init(&manager->orphan_done_list, &reap_list);
	spin_unlock_irqrestore(&manager->lock, flags);

	list_for_each_entry_safe(job, next, &reap_list, node) {
		struct aipu_file_ctx *fctx = job->fctx;

		list_del_init(&job->node);
		aipu_file_ctx_get(fctx);
		release_aipu_job(manager, job);

		if (fctx && atomic_dec_and_test(&fctx->orphan_jobs)) {
			aipu_file_ctx_put(fctx);
			armchina_aipu_orphan_fctx_release(aipu, fctx);
		} else {
			aipu_file_ctx_put(fctx);
		}
	}
}

/*
 * Mandatory hardware-recovery worker, independent of job_deadline_s:
 * - Drives failed-abort retries, orphaned active job quiescence, bounded
 *   coredump escalation (AIPU_COREDUMP_RECOVERY_MS), and global soft-reset
 *   escalation when a wedged partition refuses pool abort.
 * - Uses single-pass classification over scheduled_head under manager->lock.
 */
static void aipu_job_manager_recovery_work(struct work_struct *work)
{
	struct aipu_priv *aipu = container_of(work, struct aipu_priv, recovery_work.work);
	struct aipu_job_manager *manager = &aipu->job_manager;
	struct aipu_job *curr;
	struct aipu_wake_batch wake_batch;
	LIST_HEAD(fence_list);
	unsigned long flags;
	unsigned long part_recovering = 0;
	unsigned long part_orphan_only = 0;
	unsigned long part_non_orphan_running = 0;
	unsigned long part_quiesced = 0;
	ktime_t now = ktime_get();
	bool need_rearm = false;
	bool any_retired = false;
	bool need_orphan_reap = false;
	int id;

	aipu_wake_batch_init(&wake_batch);

	spin_lock_irqsave(&manager->lock, flags);
	if (manager->irq_disabled || atomic_read(&manager->is_suspend) ||
	    !atomic_read(&aipu->hw_powered) || !manager->partitions) {
		spin_unlock_irqrestore(&manager->lock, flags);
		return;
	}

	if (!manager->recovering_jobs && !manager->coredump_active_jobs &&
	    !manager->orphan_active_jobs) {
		spin_unlock_irqrestore(&manager->lock, flags);
		return;
	}

	if (manager->version == AIPU_ISA_VERSION_ZHOUYI_V3) {
		for (id = 0; id < manager->partition_cnt; id++)
			any_retired |= retire_drained_pool_no_lock(manager, &manager->partitions[id]);
	}

	/* Single pass: escalate overdue COREDUMPING jobs and classify per-partition recovery state. */
	list_for_each_entry(curr, &manager->scheduled_head->node, node) {
		u32 pid = job_part_id(manager, curr);

		if (pid >= BITS_PER_LONG)
			continue;

		if (curr->state == AIPU_JOB_STATE_COREDUMPING &&
		    ktime_to_ns(curr->coredump_time) &&
		    ktime_ms_delta(now, curr->coredump_time) >= AIPU_COREDUMP_RECOVERY_MS) {
			dev_warn_ratelimited(manager->dev,
				"job 0x%llx coredump exceeded %u ms grace window; escalating to recovery\n",
				curr->desc.job_id, AIPU_COREDUMP_RECOVERY_MS);
			if (!curr->fence_err)
				curr->fence_err = -EIO;
			job_track_state_locked(manager, curr, AIPU_JOB_STATE_RECOVERING);
		}

		if (curr->state == AIPU_JOB_STATE_RECOVERING) {
			part_recovering |= BIT(pid);
		} else if (curr->state == AIPU_JOB_STATE_RUNNING ||
			   curr->state == AIPU_JOB_STATE_COREDUMPING) {
			if (curr->orphaned)
				part_orphan_only |= BIT(pid);
			else
				part_non_orphan_running |= BIT(pid);
		}
	}

	/* Escalate orphaned jobs on partitions where no healthy peer jobs remain. */
	if (part_orphan_only & ~part_non_orphan_running) {
		unsigned long esc_mask = part_orphan_only & ~part_non_orphan_running;

		list_for_each_entry(curr, &manager->scheduled_head->node, node) {
			u32 pid = job_part_id(manager, curr);

			if (pid < BITS_PER_LONG && (esc_mask & BIT(pid)) &&
			    curr->orphaned && job_state_is_hw_active(curr->state)) {
				if (!curr->fence_err)
					curr->fence_err = -ECANCELED;
				job_track_state_locked(manager, curr, AIPU_JOB_STATE_RECOVERING);
				part_recovering |= BIT(pid);
			}
		}
	}
	if (part_orphan_only & part_non_orphan_running)
		need_rearm = true;

	for (id = 0; id < manager->partition_cnt && id < BITS_PER_LONG; id++) {
		struct aipu_partition *par = &manager->partitions[id];
		bool quiesced = false;

		if (!(part_recovering & BIT(id)))
			continue;

		if (manager->version == AIPU_ISA_VERSION_ZHOUYI_V3)
			quiesced = aipu_job_manager_quiesce_partition_no_lock(manager, par);
		else
			quiesced = par->ops && par->ops->is_idle && par->ops->is_idle(par);

		/*
		 * Escalate to global soft reset after repeated abort failures
		 * once EVERY hardware-active job across all partitions is in
		 * RECOVERING (software-only DEFERRED/FENCE_WAIT jobs do not
		 * block global hardware reset).
		 */
		if (!quiesced && manager->version == AIPU_ISA_VERSION_ZHOUYI_V3 &&
		    manager->pools && aipu->ops && aipu->ops->global_soft_reset) {
			struct command_pool *pool = &manager->pools[id];

			pool->recovery_retries++;
			if (pool->recovery_retries >= AIPU_RECOVERY_RESET_RETRIES &&
			    manager->hw_active_jobs == manager->recovering_jobs) {
				dev_err(par->dev,
					"partition #%d failed abort %u times; issuing global soft reset\n",
					id, pool->recovery_retries);
				if (!aipu->ops->global_soft_reset(aipu)) {
					int p;

					for (p = 0; p < manager->partition_cnt; p++) {
						struct aipu_partition *rp = &manager->partitions[p];
						int clr_ret = 0;

						/*
						 * initialize() restores Sky1 core-count caps and
						 * active tick-counter users.
						 */
						if (rp->ops && rp->ops->initialize)
							rp->ops->initialize(rp);
						if (rp->ops && rp->ops->clear_stale_irq)
							clr_ret = rp->ops->clear_stale_irq(rp);
						aipu_pool_clear_qlists_no_lock(manager, &manager->pools[p]);
						manager->pools[p].created = false;
						manager->pools[p].debug = false;
						manager->pools[p].aborted = false;
						manager->pools[p].dbg_do_destroy = false;
						manager->pools[p].tec_intr_en = false;
						manager->pools[p].retained = false;
						manager->pools[p].recovery_retries = 0;
						if (!clr_ret && p < BITS_PER_LONG)
							part_quiesced |= BIT(p);
						else if (clr_ret)
							need_rearm = true;
					}
					quiesced = (id < BITS_PER_LONG) &&
						   !!(part_quiesced & BIT(id));
				}
			}
		}

		if (quiesced) {
			if (manager->pools)
				manager->pools[id].recovery_retries = 0;
			part_quiesced |= BIT(id);
		} else {
			need_rearm = true;
		}
	}

	if (part_quiesced) {
		list_for_each_entry(curr, &manager->scheduled_head->node, node) {
			u32 pid = job_part_id(manager, curr);

			if (pid < BITS_PER_LONG && (part_quiesced & BIT(pid)) &&
			    job_state_is_hw_active(curr->state)) {
				if (!curr->fence_err)
					curr->fence_err = -ETIMEDOUT;
				job_track_state_locked(
					manager, curr,
					curr->coredump_signaled ?
					AIPU_JOB_STATE_CORED : AIPU_JOB_STATE_EXCEP);
				any_retired = true;
			}
		}
	}

	if (any_retired) {
		for (id = 0; id < manager->partition_cnt; id++) {
			while (retire_done_jobs_no_lock(manager, &manager->partitions[id],
							&wake_batch, &fence_list,
							&need_orphan_reap)) {
				spin_unlock_irqrestore(&manager->lock, flags);
				aipu_flush_wake_batch(&wake_batch);
				aipu_flush_fence_list(&fence_list);
				spin_lock_irqsave(&manager->lock, flags);
			}
		}
	}

	if (manager->recovering_jobs || manager->coredump_active_jobs ||
	    manager->orphan_active_jobs)
		need_rearm = true;

	spin_unlock_irqrestore(&manager->lock, flags);

	aipu_flush_wake_batch(&wake_batch);
	aipu_flush_fence_list(&fence_list);
	aipu_maybe_schedule_deferred_reclaim(manager);

	if (need_orphan_reap)
		schedule_work(&aipu->orphan_reap_work);

	if (any_retired && manager->partitions) {
		for (id = 0; id < manager->partition_cnt; id++)
			aipu_job_manager_irq_bottom_half(&manager->partitions[id]);
	}

	if (need_rearm && !atomic_read(&manager->is_suspend))
		schedule_delayed_work(&aipu->recovery_work,
				      msecs_to_jiffies(AIPU_RECOVERY_SWEEP_MS));
}

static void aipu_job_manager_arm_recovery(struct aipu_job_manager *manager)
{
	struct aipu_priv *aipu = (struct aipu_priv *)manager->priv;

	if (aipu && !atomic_read(&manager->is_suspend))
		schedule_delayed_work(&aipu->recovery_work,
				      msecs_to_jiffies(AIPU_RECOVERY_SWEEP_MS));
}

/*
 * Periodic submission-deadline sweep.
 * - Optional for RUNNING/COREDUMPING/DEFERRED jobs (controlled by job_deadline_s).
 * - Unconditionally enforces a bounded deadline on FENCE_WAIT jobs so an
 *   unsignaled external dependency can never hold NPU resources indefinitely.
 * - Never frees memory or signals fences for hardware-active jobs before
 *   hardware quiescence is confirmed (handing persistent failures to
 *   mandatory recovery_work).
 */
static void aipu_job_manager_deadline_sweep(struct work_struct *work)
{
	struct aipu_priv *aipu = container_of(work, struct aipu_priv, job_deadline_work.work);
	struct aipu_job_manager *manager = &aipu->job_manager;
	struct aipu_job *curr = NULL;
	struct aipu_job *tmp = NULL;
	struct aipu_wake_batch wake_batch;
	LIST_HEAD(fence_list);
	LIST_HEAD(cancel_in_list);
	u32 deadline_s = READ_ONCE(job_deadline_s);
	u32 fence_deadline_s = deadline_s ? deadline_s : AIPU_DEFAULT_FENCE_DEADLINE_S;
	ktime_t now = ktime_get();
	bool outstanding = false;
	bool expired = false;
	bool retired = false;
	bool need_recovery = false;
	bool need_orphan_reap = false;
	unsigned long part_recovering = 0;
	unsigned long part_quiesced = 0;
	unsigned long flags;
	int id = 0;

	aipu_wake_batch_init(&wake_batch);

	spin_lock_irqsave(&manager->lock, flags);
	if (manager->irq_disabled || atomic_read(&manager->is_suspend) ||
	    !atomic_read(&aipu->hw_powered)) {
		spin_unlock_irqrestore(&manager->lock, flags);
		return;
	}

	if (manager->version == AIPU_ISA_VERSION_ZHOUYI_V3 && manager->partitions) {
		for (id = 0; id < manager->partition_cnt; id++)
			retired |= retire_drained_pool_no_lock(manager, &manager->partitions[id]);
	}

	/* Single pass: classify overdue jobs and collect recovering partition bitmap. */
	list_for_each_entry(curr, &manager->scheduled_head->node, node) {
		u32 eff_deadline_s;
		bool is_overdue;

		if (curr->state == AIPU_JOB_STATE_RECOVERING) {
			u32 pid = job_part_id(manager, curr);

			if (pid < BITS_PER_LONG)
				part_recovering |= BIT(pid);
			continue;
		}

		if (!job_state_is_hw_active(curr->state) &&
		    curr->state != AIPU_JOB_STATE_DEFERRED &&
		    curr->state != AIPU_JOB_STATE_FENCE_WAIT)
			continue;

		eff_deadline_s = (curr->state == AIPU_JOB_STATE_FENCE_WAIT) ?
				 fence_deadline_s : deadline_s;
		if (!eff_deadline_s)
			continue;

		is_overdue = ktime_to_ns(curr->sched_time) &&
			     ktime_ms_delta(now, curr->sched_time) >=
			     (s64)eff_deadline_s * MSEC_PER_SEC;
		if (!is_overdue) {
			outstanding = true;
			continue;
		}

		if (curr->state == AIPU_JOB_STATE_FENCE_WAIT) {
			dev_warn(manager->dev,
				 "job 0x%llx (thread %d, fence_wait) exceeded %u s deadline; expiring unsignaled dependency\n",
				 curr->desc.job_id, curr->uthread_id, eff_deadline_s);
			curr->fence_err = -ETIMEDOUT;
			job_track_state_locked(manager, curr, AIPU_JOB_STATE_EXCEP);
			if (list_empty(&curr->cancel_node)) {
				aipu_job_get(curr);
				list_add_tail(&curr->cancel_node, &cancel_in_list);
			}
			expired = true;
			continue;
		}

		if (curr->state == AIPU_JOB_STATE_DEFERRED) {
			dev_warn(manager->dev,
				 "job 0x%llx (thread %d, deferred) exceeded %u s job deadline; expiring\n",
				 curr->desc.job_id, curr->uthread_id, eff_deadline_s);
			curr->fence_err = -ETIMEDOUT;
			job_track_state_locked(manager, curr, AIPU_JOB_STATE_EXCEP);
			expired = true;
			continue;
		}

		/* RUNNING / COREDUMPING: enter RECOVERING until hardware quiescence is confirmed. */
		if (curr->state == AIPU_JOB_STATE_RUNNING ||
		    curr->state == AIPU_JOB_STATE_COREDUMPING) {
			u32 pid = job_part_id(manager, curr);

			dev_warn(manager->dev,
				 "job 0x%llx (thread %d, state %d) exceeded %u s deadline; attempting hardware quiescence\n",
				 curr->desc.job_id, curr->uthread_id, curr->state, eff_deadline_s);
			if (!curr->fence_err)
				curr->fence_err = -ETIMEDOUT;
			job_track_state_locked(manager, curr, AIPU_JOB_STATE_RECOVERING);
			if (pid < BITS_PER_LONG)
				part_recovering |= BIT(pid);
		}
	}

	/* Quiesce only partitions marked in part_recovering (single bitmap pass). */
	if (part_recovering && manager->partitions) {
		for (id = 0; id < manager->partition_cnt && id < BITS_PER_LONG; id++) {
			struct aipu_partition *par = &manager->partitions[id];
			bool quiesced;

			if (!(part_recovering & BIT(id)))
				continue;

			if (manager->version == AIPU_ISA_VERSION_ZHOUYI_V3)
				quiesced = aipu_job_manager_quiesce_partition_no_lock(manager, par);
			else
				quiesced = par->ops && par->ops->is_idle && par->ops->is_idle(par);

			if (quiesced) {
				part_quiesced |= BIT(id);
			} else {
				dev_err_ratelimited(par->dev,
						    "partition #%d failed to quiesce timed-out job(s); handing to mandatory recovery\n",
						    id);
				need_recovery = true;
			}
		}
	}

	if (part_quiesced) {
		list_for_each_entry(curr, &manager->scheduled_head->node, node) {
			u32 pid = job_part_id(manager, curr);

			if (pid < BITS_PER_LONG && (part_quiesced & BIT(pid)) &&
			    job_state_is_hw_active(curr->state)) {
				if (!curr->fence_err)
					curr->fence_err = -ETIMEDOUT;
				job_track_state_locked(
					manager, curr,
					curr->coredump_signaled ?
					AIPU_JOB_STATE_CORED :
					AIPU_JOB_STATE_EXCEP);
				expired = true;
			}
		}
	}

	if ((expired || retired) && manager->partitions) {
		for (id = 0; id < manager->partition_cnt; id++) {
			while (retire_done_jobs_no_lock(manager, &manager->partitions[id],
							&wake_batch, &fence_list,
							&need_orphan_reap)) {
				spin_unlock_irqrestore(&manager->lock, flags);
				aipu_flush_wake_batch(&wake_batch);
				aipu_flush_fence_list(&fence_list);
				spin_lock_irqsave(&manager->lock, flags);
			}
		}
	}
	spin_unlock_irqrestore(&manager->lock, flags);

	aipu_flush_wake_batch(&wake_batch);
	aipu_flush_fence_list(&fence_list);
	aipu_maybe_schedule_deferred_reclaim(manager);

	/* Process every expired input-fence callback via the detached list (no arbitrary cap). */
	list_for_each_entry_safe(curr, tmp, &cancel_in_list, cancel_node) {
		list_del_init(&curr->cancel_node);
		aipu_job_cancel_in_fence(curr);
		aipu_job_put(curr);
	}

	if (need_orphan_reap)
		schedule_work(&aipu->orphan_reap_work);

	if ((expired || retired) && manager->partitions) {
		for (id = 0; id < manager->partition_cnt; id++)
			aipu_job_manager_irq_bottom_half(&manager->partitions[id]);
	}

	if (need_recovery)
		aipu_job_manager_arm_recovery(manager);

	if (outstanding && !atomic_read(&manager->is_suspend))
		schedule_delayed_work(&aipu->job_deadline_work,
				      msecs_to_jiffies(AIPU_JOB_DEADLINE_SWEEP_MS));
}

/* Arm periodic deadline sweep (always armed for FENCE_WAIT even if job_deadline_s==0). */
static void aipu_job_manager_arm_deadline(struct aipu_job_manager *manager, bool is_fence_wait)
{
	struct aipu_priv *aipu = (struct aipu_priv *)manager->priv;

	if ((is_fence_wait || READ_ONCE(job_deadline_s)) &&
	    !atomic_read(&manager->is_suspend))
		schedule_delayed_work(&aipu->job_deadline_work,
				      msecs_to_jiffies(AIPU_JOB_DEADLINE_SWEEP_MS));
}

static struct aipu_job *aipu_alloc_job_for_filp(struct aipu_job_manager *manager,
						struct aipu_job_desc *user_job,
						struct file *filp, bool force_file_wq)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);
	struct aipu_thread_wait_queue *queue = NULL;
	struct aipu_job *kern_job = NULL;
	bool created_new = false;

	if ((force_file_wq || user_job->enable_poll_opt) && fctx) {
		kern_job = create_aipu_job(manager, user_job, NULL, filp);
		return kern_job;
	}

	mutex_lock(&manager->wq_lock);
	if (user_job->enable_poll_opt)
		queue = create_thread_wait_queue(manager, manager->wait_queue_head, 0, filp,
						 &created_new);
	else
		queue = create_thread_wait_queue(manager, manager->wait_queue_head,
						 task_pid_nr(current), NULL, &created_new);
	if (IS_ERR(queue)) {
		mutex_unlock(&manager->wq_lock);
		return ERR_CAST(queue);
	}

	kern_job = create_aipu_job(manager, user_job, queue, filp);
	if (IS_ERR(kern_job) && created_new && !queue->ref_cnt) {
		/* Roll back unused newly created legacy queue on job allocation failure. */
		if (!wait_queue_in_use(queue)) {
			list_del_init(&queue->node);
			atomic_dec(&manager->legacy_wq_cnt);
			aipu_twq_put(queue);
		} else if (!queue->dormant) {
			queue->dormant = true;
			manager->dormant_wq_cnt++;
		}
	}
	mutex_unlock(&manager->wq_lock);
	return kern_job;
}

static int aipu_pin_job_tcbs(struct aipu_job_manager *manager, struct aipu_job *job,
			     struct file *filp)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);
	u64 tcb_pa[3];
	int i, ret;

	if (job->desc.aipu_version != AIPU_ISA_VERSION_ZHOUYI_V3)
		return 0;

	if (!job->desc.head_tcb_pa || !job->desc.last_task_tcb_pa)
		return -EINVAL;
	if (job->desc.first_task_tcb_pa &&
	    job->desc.first_task_tcb_pa > job->desc.last_task_tcb_pa)
		return -EINVAL;

	tcb_pa[0] = job->desc.head_tcb_pa;
	tcb_pa[1] = job->desc.first_task_tcb_pa;
	tcb_pa[2] = job->desc.last_task_tcb_pa;

	for (i = 0; i < ARRAY_SIZE(tcb_pa); i++) {
		struct aipu_iova_buffer *buf = NULL;
		struct aipu_mem_region *reg = NULL;
		bool dup = false;
		u32 j;

		if (!tcb_pa[i])
			continue;

		ret = aipu_mm_v3_validate_and_pin_range(manager->mm, tcb_pa[i],
							sizeof(struct aipu_tcb), 16,
							filp, true, false,
							&buf, &reg, NULL, NULL);
		if (ret) {
			dev_err(manager->dev,
				"[scheduler] job 0x%llx TCB address 0x%llx invalid or not owned (%d)",
				job->desc.job_id, tcb_pa[i], ret);
			aipu_job_unpin_tcbs(job);
			return ret;
		}
		if (buf) {
			for (j = 0; j < job->tcb_buf_cnt; j++) {
				if (job->tcb_bufs[j] == buf) {
					dup = true;
					break;
				}
			}
			if (dup)
				aipu_mm_v3_buffer_put(buf);
			else
				job->tcb_bufs[job->tcb_buf_cnt++] = buf;
		}
		if (reg) {
			dup = false;
			for (j = 0; j < job->tcb_reg_cnt; j++) {
				if (job->tcb_regs[j] == reg) {
					dup = true;
					break;
				}
			}
			if (dup)
				aipu_mm_region_put(reg);
			else
				job->tcb_regs[job->tcb_reg_cnt++] = reg;
		}
	}

	ret = aipu_job_claim_tcb_range(job, fctx);
	if (ret) {
		aipu_job_unpin_tcbs(job);
		return ret;
	}
	return 0;
}

static int schedule_new_job(struct aipu_job_manager *manager, struct aipu_job_desc *user_job,
			    struct file *filp, int do_trigger)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);
	int ret = 0;
	struct aipu_job *kern_job = NULL;
	unsigned long flags;

	if (!fctx)
		return -EINVAL;

	kern_job = aipu_alloc_job_for_filp(manager, user_job, filp, false);
	if (IS_ERR(kern_job))
		return PTR_ERR(kern_job);

	/*
	 * Hold domain-wide mm->dma_res_sem (read) until this job is tracked on
	 * scheduled_head (incrementing global_active_jobs and fctx->active_jobs),
	 * excluding concurrent destructive mapping mutations across the shared
	 * translation domain.
	 */
	down_read(&manager->mm->dma_res_sem);

	if (user_job->aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3) {
		ret = aipu_pin_job_tcbs(manager, kern_job, filp);
		if (ret) {
			up_read(&manager->mm->dma_res_sem);
			release_aipu_job(manager, kern_job);
			return ret;
		}
		ret = aipu_mm_hold_tcb_buf_alloc(manager->mm, kern_job);
		if (ret != 0) {
			dev_err(manager->dev, "malloc placeholder tcb failed (%d).\n", ret);
			up_read(&manager->mm->dma_res_sem);
			release_aipu_job(manager, kern_job);
			return (ret == -EINVAL || ret == -EBUSY) ? ret : -ENOMEM;
		}
	}

	spin_lock_irqsave(&manager->lock, flags);
	if (unlikely(manager->irq_disabled || atomic_read(&manager->is_suspend))) {
		unlink_job_hold_tcb_no_lock(manager, kern_job, manager->dev);
		spin_unlock_irqrestore(&manager->lock, flags);
		up_read(&manager->mm->dma_res_sem);
		release_aipu_job(manager, kern_job);
		return -ENODEV;
	}
	kern_job->sched_time = ktime_get();
	if (do_trigger) {
		kern_job->state = AIPU_JOB_STATE_PENDING;

		if (user_job->aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3) {
			job_track_add_locked(manager, kern_job);
			ret = schedule_v3_job_no_lock(manager, kern_job);
			if (!ret) {
				job_track_state_locked(manager, kern_job, AIPU_JOB_STATE_RUNNING);
			} else {
				/* Roll back failed V3 dispatch cleanly instead of leaving DEFERRED. */
				job_track_del_locked(manager, kern_job);
				unlink_job_hold_tcb_no_lock(manager, kern_job, manager->dev);
				spin_unlock_irqrestore(&manager->lock, flags);
				up_read(&manager->mm->dma_res_sem);
				aipu_maybe_schedule_deferred_reclaim(manager);
				release_aipu_job(manager, kern_job);
				return ret;
			}
		} else {
			job_track_add_locked(manager, kern_job);
			if (kern_job->desc.exec_flag & AIPU_JOB_EXEC_FLAG_SRAM_MUTEX) {
				if (manager->exec_flag & AIPU_JOB_EXEC_FLAG_SRAM_MUTEX)
					goto unlock;
				else
					manager->exec_flag |= AIPU_JOB_EXEC_FLAG_SRAM_MUTEX;
			}
			kern_job->core_id = get_available_core_no_lock(manager, kern_job);
			if (kern_job->core_id >= 0)
				reserve_core_for_job_no_lock(manager, kern_job, do_trigger);
		}
	} else {
		if (user_job->aipu_version < AIPU_ISA_VERSION_ZHOUYI_V3 &&
		    (user_job->core_id >= (u32)manager->partition_cnt ||
		     !manager->idle_bmap[user_job->core_id])) {
			dev_err(manager->dev, "schedule new job (0x%llx) failed: invalid core ID %u",
				kern_job->desc.job_id, user_job->core_id);
			spin_unlock_irqrestore(&manager->lock, flags);
			up_read(&manager->mm->dma_res_sem);
			release_aipu_job(manager, kern_job);
			return -EINVAL;
		}

		kern_job->state = AIPU_JOB_STATE_DEFERRED;
		kern_job->core_id = (int)user_job->core_id;
		job_track_add_locked(manager, kern_job);

		if (user_job->aipu_version < AIPU_ISA_VERSION_ZHOUYI_V3)
			reserve_core_for_job_no_lock(manager, kern_job, do_trigger);
	}
unlock:
	spin_unlock_irqrestore(&manager->lock, flags);
	up_read(&manager->mm->dma_res_sem);

	aipu_job_manager_arm_deadline(manager, false);

	return ret;
}

static int trigger_deferred_job_run(struct aipu_job_manager *manager,
				    struct aipu_job_desc *user_job,
				    struct file *filp)
{
	unsigned long flags;
	struct aipu_job *curr = NULL;
	struct aipu_partition *sched_core = NULL;
	int ret = -EINVAL;

	spin_lock_irqsave(&manager->lock, flags);
	if (unlikely(manager->irq_disabled || atomic_read(&manager->is_suspend))) {
		spin_unlock_irqrestore(&manager->lock, flags);
		return -ENODEV;
	}
	list_for_each_entry(curr, &manager->scheduled_head->node, node) {
		if (curr->filp == filp &&
		    curr->uthread_id == task_pid_nr(current) &&
		    curr->desc.job_id == user_job->job_id &&
		    curr->state == AIPU_JOB_STATE_DEFERRED) {
			/* Use the original validated job configuration, not untrusted re-supplied fields. */
			if (curr->desc.aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3) {
				ret = schedule_v3_job_no_lock(manager, curr);
				if (!ret) {
					curr->sched_time = ktime_get();
					job_track_state_locked(manager, curr,
							       AIPU_JOB_STATE_RUNNING);
				}
			} else if (curr->core_id >= 0 && curr->core_id < manager->partition_cnt) {
				curr->sched_time = ktime_get();
				job_track_state_locked(manager, curr, AIPU_JOB_STATE_RUNNING);
				sched_core = &manager->partitions[curr->core_id];
				sched_core->ops->trigger(sched_core);
				ret = 0;
			}
			break;
		}
	}
	spin_unlock_irqrestore(&manager->lock, flags);

	if (ret) {
		dev_err(manager->dev, "trigger deferred job (0x%llx) failed (%d)",
			user_job->job_id, ret);
		return ret;
	}

	aipu_job_manager_arm_deadline(manager, false);
	return 0;
}

/**
 * @init_aipu_job_manager() - initialize an existing job manager struct during driver probe phase
 * @manager: pointer to the struct job_manager struct to be initialized
 * @mm: pointer to the struct aipu_memory_manager
 * @priv: pointer to the struct aipu_priv
 *
 * Return: 0 on success and error code otherwise.
 */
int init_aipu_job_manager(struct aipu_job_manager *manager, struct aipu_memory_manager *mm,
			  void *priv)
{
	int ret = 0;
	struct aipu_cap cap;
	struct aipu_priv *aipu = (struct aipu_priv *)priv;

	if (!manager || !mm || !priv)
		return -EINVAL;

	manager->is_init = 0;
	manager->version = aipu->version;
	manager->dev = aipu->dev;
	manager->partition_cnt = 0;
	manager->partitions = NULL;
	manager->pools = NULL;
	manager->idle_bmap = NULL;
	manager->part_counts = NULL;
	manager->pending_cnt = 0;
	manager->active_jobs = 0;
	atomic_set(&manager->global_active_jobs, 0);
	atomic_set(&manager->global_total_jobs, 0);
	manager->hw_active_jobs = 0;
	manager->coredump_active_jobs = 0;
	manager->recovering_jobs = 0;
	manager->orphan_active_jobs = 0;
	manager->total_unretired_done = 0;
	manager->irq_disabled = false;
	manager->retain_stopped = false;
	atomic_set(&manager->legacy_wq_cnt, 0);
	manager->dormant_wq_cnt = 0;
	INIT_LIST_HEAD(&manager->orphan_done_list);
	atomic64_set(&manager->next_kseq, 0);
	manager->next_comp_order = 0;
	manager->job_cache =
		kmem_cache_create("aipu_job_cache", sizeof(struct aipu_job), 0, 0, NULL);
	if (!manager->job_cache)
		return -ENOMEM;
	manager->prof_cache = NULL;
	mutex_init(&manager->wq_lock);
	mutex_init(&manager->id_lock);
	mutex_init(&manager->tick_lock);
	manager->scheduled_head = create_aipu_job(manager, NULL, NULL, NULL);
	if (IS_ERR(manager->scheduled_head)) {
		ret = PTR_ERR(manager->scheduled_head);
		manager->scheduled_head = NULL;
		goto err_destroy_cache;
	}
	INIT_LIST_HEAD(&manager->scheduled_head->node);
	spin_lock_init(&manager->lock);
	manager->wait_queue_head = create_thread_wait_queue(NULL, NULL, 0, NULL, NULL);
	if (IS_ERR(manager->wait_queue_head)) {
		ret = PTR_ERR(manager->wait_queue_head);
		manager->wait_queue_head = NULL;
		goto err_destroy_scheduled_head;
	}
	aipu->fence_wq = alloc_workqueue("aipu_fence_wq", WQ_HIGHPRI | WQ_UNBOUND, 0);
	if (!aipu->fence_wq) {
		ret = -ENOMEM;
		goto err_destroy_wq;
	}
	manager->exec_flag = 0;
	manager->mm = mm;
	manager->priv = priv;
	/* the deferred printf ring lives in aipu_priv */
	spin_lock_init(&aipu->printf_lock);
	aipu->printf_head = 0;
	aipu->printf_cnt = 0;
	aipu->printf_dropped = 0;
	/* Job deadline sweep, mandatory recovery, hrtimer-backed pool retention, and orphan reaper */
	INIT_DELAYED_WORK(&aipu->job_deadline_work, aipu_job_manager_deadline_sweep);
	INIT_DELAYED_WORK(&aipu->recovery_work, aipu_job_manager_recovery_work);
#if KERNEL_VERSION(6, 15, 0) <= LINUX_VERSION_CODE
	hrtimer_setup(&aipu->pool_retain_timer, aipu_pool_retain_timer_fn,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
#else
	hrtimer_init(&aipu->pool_retain_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	aipu->pool_retain_timer.function = aipu_pool_retain_timer_fn;
#endif
	INIT_WORK(&aipu->pool_retain_work, aipu_job_manager_pool_retain_work);
	INIT_WORK(&aipu->orphan_reap_work, aipu_job_manager_orphan_reap_work);
	aipu_mm_get_asid(mm, &cap);
	manager->asid0_base = aipu_mm_get_asid_base(mm, AIPU_BUF_ASID_0);
	atomic_set(&manager->tick_counter, 0);
	atomic_set(&manager->is_suspend, 0);

	memset(&manager->exit_tcb_desc, 0, sizeof(manager->exit_tcb_desc));

	manager->exec_id = AIPU_EXEC_ID;

	manager->is_init = 1;
	return ret;

err_destroy_wq:
	delete_wait_queue(manager, &manager->wait_queue_head);
err_destroy_scheduled_head:
	aipu_job_put(manager->scheduled_head);
	manager->scheduled_head = NULL;
err_destroy_cache:
	kmem_cache_destroy(manager->job_cache);
	manager->job_cache = NULL;
	mutex_destroy(&manager->tick_lock);
	mutex_destroy(&manager->id_lock);
	mutex_destroy(&manager->wq_lock);
	return ret;
}

/*
 * Drain and drop all queued deferred printf signal job references on teardown.
 */
static void aipu_job_manager_drain_printf_sigs(struct aipu_job_manager *manager)
{
	struct aipu_priv *aipu;
	struct aipu_printf_sig sig;
	unsigned long flags;

	if (!manager || !manager->priv)
		return;

	aipu = (struct aipu_priv *)manager->priv;
	while (true) {
		spin_lock_irqsave(&aipu->printf_lock, flags);
		if (!aipu->printf_cnt) {
			aipu->printf_dropped = 0;
			spin_unlock_irqrestore(&aipu->printf_lock, flags);
			break;
		}
		sig = aipu->printf_sigs[aipu->printf_head];
		aipu->printf_sigs[aipu->printf_head].job = NULL;
		aipu->printf_head = (aipu->printf_head + 1) % AIPU_PRINTF_SIG_MAX;
		aipu->printf_cnt--;
		spin_unlock_irqrestore(&aipu->printf_lock, flags);

		if (sig.job)
			aipu_job_put(sig.job);
	}
}

/*
 * Prepare for driver removal while respecting runtime-PM power state:
 * - If the device is already runtime-suspended (!hw_powered), skip ALL MMIO
 *   accesses cleanly to avoid ARM64 external aborts on powered-off registers.
 * - If powered, quiesce all partitions (issuing mandatory global soft-reset if
 *   any hardware-active or orphaned work refuses pool abort), mask all HW IRQs
 *   with readback, and clear hw_powered.
 * Return: true iff hardware is confirmed quiescent; false if mandatory reset
 *         failed (caller must enforce DMA isolation before freeing memory).
 */
bool aipu_job_manager_prepare_remove(struct aipu_job_manager *manager, bool allow_mmio,
				     bool *hw_was_powered)
{
	struct aipu_priv *aipu;
	unsigned long flags;
	bool powered = false;
	bool need_reset = false;
	bool hw_quiesced = true;
	int p;

	if (hw_was_powered)
		*hw_was_powered = false;

	if (!manager || !manager->is_init)
		return true;

	aipu = (struct aipu_priv *)manager->priv;
	if (!aipu)
		return true;

	spin_lock_irqsave(&manager->lock, flags);
	powered = allow_mmio && (atomic_read(&aipu->hw_powered) != 0);
	if (hw_was_powered)
		*hw_was_powered = powered;

	atomic_set(&manager->is_suspend, 1);
	manager->irq_disabled = true;
	manager->retain_stopped = true;

	if (!powered) {
		hw_quiesced = !(manager->hw_active_jobs || manager->orphan_active_jobs);
		spin_unlock_irqrestore(&manager->lock, flags);
		return hw_quiesced;
	}

	if (manager->partitions) {
		if (manager->version == AIPU_ISA_VERSION_ZHOUYI_V3 && manager->pools) {
			for (p = 0; p < manager->partition_cnt; p++) {
				if (!aipu_job_manager_quiesce_partition_no_lock(
					    manager, &manager->partitions[p]))
					need_reset = true;
			}
		}
		if (manager->hw_active_jobs || manager->recovering_jobs ||
		    manager->coredump_active_jobs || manager->orphan_active_jobs)
			need_reset = true;

		if (need_reset) {
			if (aipu->ops && aipu->ops->global_soft_reset) {
				dev_warn(manager->dev,
					 "remove: issuing mandatory global soft-reset to guarantee hardware quiescence\n");
				if (aipu->ops->global_soft_reset(aipu)) {
					dev_err(manager->dev, "remove: global soft-reset failed\n");
					hw_quiesced = false;
				} else if (manager->pools) {
					for (p = 0; p < manager->partition_cnt; p++) {
						aipu_pool_clear_qlists_no_lock(manager, &manager->pools[p]);
						manager->pools[p].created = false;
						manager->pools[p].debug = false;
						manager->pools[p].aborted = false;
						manager->pools[p].retained = false;
					}
				}
			} else {
				hw_quiesced = false;
			}
		}

		for (p = 0; p < manager->partition_cnt; p++) {
			struct aipu_partition *par = &manager->partitions[p];

			if (par->ops && par->ops->disable_interrupt)
				par->ops->disable_interrupt(par);
		}
	}
	atomic_set_release(&aipu->hw_powered, 0);
	spin_unlock_irqrestore(&manager->lock, flags);
	return hw_quiesced;
}

/*
 * Quiesce all manager workers in strict producer -> consumer order BEFORE
 * registers are unmapped during driver removal.
 */
void aipu_job_manager_quiesce_work(struct aipu_job_manager *manager)
{
	struct aipu_priv *aipu;
	unsigned long flags;

	if (!manager || !manager->is_init)
		return;

	aipu = (struct aipu_priv *)manager->priv;
	if (!aipu)
		return;

	spin_lock_irqsave(&manager->lock, flags);
	atomic_set(&manager->is_suspend, 1);
	manager->irq_disabled = true;
	manager->retain_stopped = true;
	spin_unlock_irqrestore(&manager->lock, flags);

	if (aipu->fence_wq)
		flush_workqueue(aipu->fence_wq);
	cancel_delayed_work_sync(&aipu->recovery_work);
	cancel_delayed_work_sync(&aipu->job_deadline_work);
	hrtimer_cancel(&aipu->pool_retain_timer);
	cancel_work_sync(&aipu->pool_retain_work);
	/* Final timer cancel after all potential producers have stopped. */
	hrtimer_cancel(&aipu->pool_retain_timer);
	flush_work(&aipu->orphan_reap_work);
	flush_work(&aipu->deferred_reclaim_work);
	aipu_job_manager_drain_printf_sigs(manager);
}

/**
 * @deinit_aipu_job_manager() - de-init the job manager
 * @manager: pointer to the struct job_manager initialized in init_aipu_job_manager()
 */
void deinit_aipu_job_manager(struct aipu_job_manager *manager)
{
	struct aipu_priv *aipu;
	int p;

	if (!manager || !manager->is_init)
		return;

	aipu = (struct aipu_priv *)manager->priv;

	aipu_job_manager_quiesce_work(manager);
	if (manager->pools) {
		for (p = 0; p < manager->partition_cnt; p++)
			aipu_pool_clear_qlists_no_lock(manager, &manager->pools[p]);
	}
	delete_job_queue(manager, &manager->scheduled_head);
	if (aipu->fence_wq) {
		flush_workqueue(aipu->fence_wq);
		destroy_workqueue(aipu->fence_wq);
		aipu->fence_wq = NULL;
	}
	flush_work(&aipu->orphan_reap_work);
	kfree(manager->part_counts);
	manager->part_counts = NULL;
	kfree(manager->idle_bmap);
	manager->idle_bmap = NULL;
	delete_wait_queue(manager, &manager->wait_queue_head);
	mutex_destroy(&manager->tick_lock);
	mutex_destroy(&manager->id_lock);
	mutex_destroy(&manager->wq_lock);
	kmem_cache_destroy(manager->job_cache);
	manager->job_cache = NULL;
	manager->partitions = NULL;
	manager->pools = NULL;
	manager->is_init = 0;

	/* Wait for any in-flight RCU fence readers before module text can be unloaded. */
	synchronize_rcu();
}

/**
 * @aipu_job_manager_set_partitions_info() - set multicore info. while probing
 * @manager:  pointer to the struct job_manager initialized in init_aipu_job_manager()
 * @partition_cnt: AIPU core count
 * @partitions:    pointer to AIPU core struct array
 *
 * Return: 0 on success and error code otherwise.
 */
int aipu_job_manager_set_partitions_info(struct aipu_job_manager *manager, int partition_cnt,
					 struct aipu_partition *partitions)
{
	if (!manager || !partition_cnt || !partitions)
		return -EINVAL;

	manager->partition_cnt = partition_cnt;
	manager->partitions = partitions;
	if (manager->version >= AIPU_ISA_VERSION_ZHOUYI_V3) {
		manager->pools = devm_kzalloc(partitions[0].dev,
					      partition_cnt * sizeof(*manager->pools),
					      GFP_KERNEL);
		if (!manager->pools)
			goto err;
	}
	manager->idle_bmap = kmalloc_array(partition_cnt, sizeof(bool), GFP_KERNEL);
	if (!manager->idle_bmap)
		goto err;
	memset(manager->idle_bmap, 1, partition_cnt);
	manager->part_counts = kcalloc(partition_cnt, sizeof(*manager->part_counts), GFP_KERNEL);
	if (!manager->part_counts) {
		kfree(manager->idle_bmap);
		manager->idle_bmap = NULL;
		goto err;
	}
	return 0;

err:
	manager->partition_cnt = 0;
	manager->partitions = NULL;
	manager->pools = NULL;
	return -ENOMEM;
}

static int aipu_validate_and_prep_user_job(struct aipu_job_manager *manager,
					   struct aipu_job_desc *user_job,
					   struct file *filp)
{
	if (unlikely(!manager || !user_job || !filp))
		return -EINVAL;

	if (unlikely(!is_user_job_valid(manager, user_job))) {
		dev_err(manager->dev, "[scheduler] invalid user job (0x%llx)", user_job->job_id);
		return -EINVAL;
	}

	if (atomic_read(&manager->is_suspend)) {
		dev_err(manager->dev, "[scheduler] the NPU hw is not available now");
		return -ENODEV;
	}

	user_job->asid0_base = manager->asid0_base;

	if (user_job->aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3) {
		u64 tcb_pa[3] = {
			user_job->head_tcb_pa,
			user_job->first_task_tcb_pa,
			user_job->last_task_tcb_pa,
		};
		int i;

		if (!user_job->head_tcb_pa || !user_job->last_task_tcb_pa ||
		    (user_job->first_task_tcb_pa &&
		     user_job->first_task_tcb_pa > user_job->last_task_tcb_pa)) {
			dev_err(manager->dev,
				"[scheduler] job 0x%llx invalid head/first/last task TCB addresses",
				user_job->job_id);
			return -EINVAL;
		}

		for (i = 0; i < ARRAY_SIZE(tcb_pa); i++) {
			if (tcb_pa[i] &&
			    aipu_mm_v3_validate_and_pin_range(manager->mm, tcb_pa[i],
							      sizeof(struct aipu_tcb), 16,
							      filp, true, false,
							      NULL, NULL, NULL, NULL)) {
				dev_err(manager->dev,
					"[scheduler] job 0x%llx TCB address 0x%llx invalid or not owned by caller",
					user_job->job_id, tcb_pa[i]);
				return -EINVAL;
			}
		}
	}

	return 0;
}

/**
 * @aipu_job_manager_scheduler() - schedule a job flushed from userland
 * @manager:  pointer to the struct job_manager initialized in init_aipu_job_manager()
 * @user_job: pointer to the userspace job descriptor
 * @filp:     pointer to the device char file
 *
 * Return: 0 on success and error code otherwise.
 */
int aipu_job_manager_scheduler(struct aipu_job_manager *manager, struct aipu_job_desc *user_job,
			       struct file *filp)
{
	int ret = 0;

	if (unlikely(!manager || !user_job || !filp))
		return -EINVAL;

	if (user_job->is_defer_run && user_job->do_trigger) {
		if (atomic_read(&manager->is_suspend))
			return -ENODEV;
		ret = trigger_deferred_job_run(manager, user_job, filp);
	} else {
		ret = aipu_validate_and_prep_user_job(manager, user_job, filp);
		if (ret)
			return ret;

		if (!user_job->is_defer_run)
			ret = schedule_new_job(manager, user_job, filp, 1);
		else
			ret = schedule_new_job(manager, user_job, filp, 0);
	}

	if (ret)
		dev_err(manager->dev,
			"[scheduler] schedule job (0x%llx) failed: is_defer_run %d, do_trigger %d",
			user_job->job_id, user_job->is_defer_run, user_job->do_trigger);
	return ret;
}

/*
 * Runs in bottom-half process context only:
 * - Verifies job ownership and per-file DMA generation under mm->dma_res_sem.
 * - Rejects stale records and never performs unrestricted cross-owner lookups.
 * - Copies bounded diagnostic bytes from WC/DMA memory into normal kernel stack
 *   memory before applying strnlen() and logging.
 */
static void aipu_job_manager_real_time_printk(struct aipu_job_manager *manager,
					      struct aipu_partition *fallback_part,
					      struct aipu_printf_sig *sig)
{
	struct aipu_job *job = sig->job;
	struct aipu_file_ctx *fctx = job ? job->fctx : NULL;
	struct aipu_partition *partition = fallback_part;
	struct aipu_iova_buffer *tcb_buf = NULL;
	struct aipu_mem_region *tcb_reg = NULL;
	struct aipu_iova_buffer *pbuf = NULL;
	struct aipu_mem_region *pbuf_reg = NULL;
	void *tcb_kva = NULL;
	void *pbuf_kva = NULL;
	struct file *owner_filp = NULL;
	bool orphaned = true;
	unsigned long flags;
	u64 pbuf_avail = 0;
	u32 sig_len = GET_PRINF_SIZE(sig->sig_flag);
	u32 pprint_off = 0;
	u64 tcb_pa, pbuf_pa, task_lo;
	size_t total, off;
	char kbuf[257];

	if (!job || !fctx || !sig_len)
		goto out_put_job;

	if (manager->partitions && sig->partition_id < (u32)manager->partition_cnt)
		partition = &manager->partitions[sig->partition_id];
	if (!partition)
		goto out_put_job;

	if (check_add_overflow(manager->asid0_base, (u64)sig->tail_tcbp, &tcb_pa))
		goto out_put_job;

	task_lo = job->desc.first_task_tcb_pa ?
		  job->desc.first_task_tcb_pa : job->desc.last_task_tcb_pa;
	if (tcb_pa != job->desc.head_tcb_pa &&
	    (tcb_pa < task_lo || tcb_pa > job->desc.last_task_tcb_pa))
		goto out_put_job;

	down_read(&manager->mm->dma_res_sem);

	spin_lock_irqsave(&manager->lock, flags);
	orphaned = job->orphaned;
	owner_filp = job->filp;
	spin_unlock_irqrestore(&manager->lock, flags);

	if (orphaned || !owner_filp ||
	    atomic64_read(&fctx->dma_gen) != (s64)sig->dma_gen)
		goto out_up;

	if (aipu_mm_v3_validate_and_pin_range(manager->mm, tcb_pa, sizeof(struct aipu_tcb),
					      16, owner_filp, true, true,
					      &tcb_buf, &tcb_reg, &tcb_kva, NULL) ||
	    !tcb_kva) {
		if (tcb_buf)
			aipu_mm_v3_buffer_put(tcb_buf);
		if (tcb_reg)
			aipu_mm_region_put(tcb_reg);
		dev_err_ratelimited(partition->dev,
				    "real time printk: no valid owned TCB found (0x%x)\n",
				    sig->tail_tcbp);
		goto out_up;
	}

	memcpy(&pprint_off, &((const struct aipu_tcb *)tcb_kva)->task.pprint,
	       sizeof(pprint_off));
	if (tcb_buf)
		aipu_mm_v3_buffer_put(tcb_buf);
	if (tcb_reg)
		aipu_mm_region_put(tcb_reg);

	if (!pprint_off || check_add_overflow(manager->asid0_base, (u64)pprint_off, &pbuf_pa))
		goto out_up;

	/*
	 * Print buffers are ordinary user allocations (require_tcb_type=false)
	 * and MUST be kernel-mapped (map_kva=true) while pinned through memcpy.
	 */
	if (aipu_mm_v3_validate_and_pin_range(manager->mm, pbuf_pa, 1, 0,
					      owner_filp, false, true,
					      &pbuf, &pbuf_reg, &pbuf_kva, &pbuf_avail) ||
	    !pbuf_kva) {
		if (pbuf)
			aipu_mm_v3_buffer_put(pbuf);
		if (pbuf_reg)
			aipu_mm_region_put(pbuf_reg);
		dev_err_ratelimited(partition->dev,
				    "real time printk: no valid owned pbuf found (0x%x)\n",
				    pprint_off);
		goto out_up;
	}

	total = min_t(size_t, min_t(u64, (u64)sig_len, pbuf_avail), 1024U);
	off = 0;
	while (off < total) {
		size_t chunk = min_t(size_t, total - off, sizeof(kbuf) - 1);
		size_t actual;

		memcpy(kbuf, (const u8 *)pbuf_kva + off, chunk);
		kbuf[chunk] = '\0';
		actual = strnlen(kbuf, chunk);
		if (actual)
			dev_info(partition->dev, "[real-time printk 0x%x] %.*s",
				 pprint_off, (int)actual, kbuf);
		if (actual < chunk)
			break;
		off += chunk;
	}

	if (pbuf)
		aipu_mm_v3_buffer_put(pbuf);
	if (pbuf_reg)
		aipu_mm_region_put(pbuf_reg);

out_up:
	up_read(&manager->mm->dma_res_sem);
out_put_job:
	if (job)
		aipu_job_put(job);
}

/*
 * Hard-IRQ side (called under manager->lock): capture a referenced job, its
 * file DMA generation, partition ID, and signal registers without sleeping or
 * touching MM locks.
 */
static void aipu_job_manager_defer_real_time_printk(struct aipu_job_manager *manager,
						    u32 part_id, struct aipu_job *job,
						    struct job_irq_info *info)
{
	struct aipu_priv *aipu = (struct aipu_priv *)manager->priv;
	u32 tail = 0;

	spin_lock(&aipu->printf_lock);
	if (job && job->fctx && aipu->printf_cnt < AIPU_PRINTF_SIG_MAX) {
		tail = (aipu->printf_head + aipu->printf_cnt) % AIPU_PRINTF_SIG_MAX;
		aipu_job_get(job);
		aipu->printf_sigs[tail].job = job;
		aipu->printf_sigs[tail].dma_gen = (u64)atomic64_read(&job->fctx->dma_gen);
		aipu->printf_sigs[tail].partition_id = part_id;
		aipu->printf_sigs[tail].tail_tcbp = info->tail_tcbp;
		aipu->printf_sigs[tail].sig_flag = info->sig_flag;
		aipu->printf_cnt++;
	} else {
		aipu->printf_dropped++;
	}
	spin_unlock(&aipu->printf_lock);
}

static void aipu_job_manager_flush_printf_sigs(struct aipu_job_manager *manager,
					       struct aipu_partition *partition)
{
	struct aipu_priv *aipu = (struct aipu_priv *)manager->priv;
	struct aipu_printf_sig sig;
	unsigned long flags;
	u32 dropped = 0;

	while (true) {
		spin_lock_irqsave(&aipu->printf_lock, flags);
		if (!aipu->printf_cnt) {
			dropped = aipu->printf_dropped;
			aipu->printf_dropped = 0;
			spin_unlock_irqrestore(&aipu->printf_lock, flags);
			break;
		}
		sig = aipu->printf_sigs[aipu->printf_head];
		aipu->printf_sigs[aipu->printf_head].job = NULL;
		aipu->printf_head = (aipu->printf_head + 1) % AIPU_PRINTF_SIG_MAX;
		aipu->printf_cnt--;
		spin_unlock_irqrestore(&aipu->printf_lock, flags);

		/* outside the ring lock: this path takes dma_res_sem and mm's mutexes */
		aipu_job_manager_real_time_printk(manager, partition, &sig);
	}

	if (dropped)
		dev_warn(partition->dev, "real time printk: %u signal(s) dropped\n", dropped);
}

static bool is_curr_irq_job(struct aipu_job *job, struct job_irq_info *info, u64 asid_base)
{
	u64 lo = job->desc.first_task_tcb_pa ?
		 job->desc.first_task_tcb_pa : job->desc.head_tcb_pa;
	u64 hi = job->desc.last_task_tcb_pa;
	u64 tcb_pa;

	if (!info || !hi || lo > hi)
		return false;
	if (check_add_overflow(asid_base, (u64)info->tail_tcbp, &tcb_pa))
		return false;
	return tcb_pa >= lo && tcb_pa <= hi;
}

static bool is_v3x_job_done_or_excep(struct aipu_job *job, struct job_irq_info *info,
				     int flag)
{
	u64 tcb_pa;

	if (!info || check_add_overflow(job->desc.asid0_base, (u64)info->tail_tcbp, &tcb_pa))
		return false;
	return tcb_pa == job->desc.last_task_tcb_pa &&
	       (IS_DONE_IRQ(flag) || IS_EXCEPTION_IRQ(flag));
}

static bool do_abortion(int flag, struct job_irq_info *info)
{
	if (!info)
		return false;

	return IS_SERIOUS_ERR(flag) || IS_EXCEPTION_SIGNAL(info->sig_flag);
}

static bool is_job_end(struct aipu_job *job, struct aipu_partition *partition,
		       struct job_irq_info *info, int flag)
{
	if (!job_state_is_hw_active(job->state))
		return false;

	if (job->desc.aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3) {
		if (job->desc.partition_id != partition->id)
			return false;
		return is_v3x_job_done_or_excep(job, info, flag) ||
			do_abortion(flag, info);
	}

	return job->core_id == partition->id;
}

static bool is_job_abnormal(struct aipu_job *job, int flag,
			    struct job_irq_info *info)
{
	if (job->desc.aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3)
		return IS_ABNORMAL(flag) || IS_EXCEPTION_SIGNAL(info->sig_flag);

	return flag != 0;
}

static void unlink_job_hold_tcb_no_lock(struct aipu_job_manager *manager,
					struct aipu_job *job, struct device *dev)
{
	int ret = 0;

	if (!manager || !job)
		return;
	if (job->desc.aipu_version != AIPU_ISA_VERSION_ZHOUYI_V3)
		return;

	/*
	 * Complete all hold-TCB unlink mutations FIRST while this job still
	 * retains its exclusive task-TCB range claim, so a subsequent
	 * submission reusing the same task TCB cannot race prev_tail_tcb->next.
	 */
	if (manager->mm && (job->hold_htbuf || job->curr_hold_tcb)) {
		if (job->hold_htbuf)
			ret = aipu_mm_unlink_tcb_htbuf(manager->mm, job->hold_htbuf);
		else
			ret = aipu_mm_unlink_tcb(manager->mm, job->curr_hold_tcb);

		if (ret)
			dev_warn_ratelimited(dev ? dev : manager->dev,
					     "unlink_tcb failed (hold 0x%llx); MM may be torn down mid-job\n",
					     job->curr_hold_tcb);

		job->hold_htbuf = NULL;
		job->curr_hold_tcb = 0;
	}

	/* Release exclusive task-TCB range claim strictly AFTER unlink completes. */
	aipu_job_unclaim_tcb_range(job);
}

/*
 * Retire hardware-active jobs on a partition whose command pool has drained to
 * IDLE without an individual completion interrupt. Because hardware did not
 * deliver a per-job completion status for unmatched RUNNING jobs, report them
 * as exception (-EIO) rather than fabricating success.
 */
static bool retire_drained_pool_no_lock(struct aipu_job_manager *manager,
					struct aipu_partition *partition)
{
	struct aipu_job *curr = NULL;
	bool retired = false;
	int idle = -1;	/* not read yet */

	if (!partition->ops->is_pool_idle)
		return false;

	if (manager->part_counts && partition->id < (u32)manager->partition_cnt &&
	    !manager->part_counts[partition->id].running)
		return false;

	list_for_each_entry(curr, &manager->scheduled_head->node, node) {
		if (!job_state_is_hw_active(curr->state) ||
		    curr->desc.partition_id != partition->id ||
		    (curr->desc.aipu_version != AIPU_ISA_VERSION_ZHOUYI_V3 &&
		     curr->desc.aipu_version < AIPU_ISA_VERSION_ZHOUYI_V3_2))
			continue;

		if (idle < 0) {
			idle = partition->ops->is_pool_idle(partition);
			/*
			 * Verify stale latched IRQ bits are cleared BEFORE retiring
			 * jobs and releasing TCB claims; if clearing fails, keep
			 * jobs active so mandatory recovery escalates to reset.
			 */
			if (idle && partition->ops->clear_stale_irq &&
			    partition->ops->clear_stale_irq(partition)) {
				dev_err_ratelimited(partition->dev,
						    "partition #%u: stale IRQ clear failed on drained pool; deferring retirement\n",
						    partition->id);
				return false;
			}
		}
		if (!idle)
			return false;

		if (curr->state == AIPU_JOB_STATE_COREDUMPING) {
			curr->fence_err = -EIO;
			job_track_state_locked(manager, curr, AIPU_JOB_STATE_CORED);
		} else if (curr->state == AIPU_JOB_STATE_RECOVERING) {
			if (!curr->fence_err)
				curr->fence_err = -ETIMEDOUT;
			job_track_state_locked(manager, curr,
					       curr->coredump_signaled ?
					       AIPU_JOB_STATE_CORED :
					       AIPU_JOB_STATE_EXCEP);
		} else {
			/* Unmatched RUNNING job on drained pool: never assume success. */
			curr->fence_err = -EIO;
			job_track_state_locked(manager, curr, AIPU_JOB_STATE_EXCEP);
			dev_warn_ratelimited(partition->dev,
				"job 0x%llx retired on pool drain without completion IRQ; reporting exception\n",
				curr->desc.job_id);
		}
		if (curr->desc.exec_flag & AIPU_JOB_EXEC_FLAG_SRAM_MUTEX)
			manager->exec_flag &= ~AIPU_JOB_EXEC_FLAG_SRAM_MUTEX;
		retired = true;
	}

	return retired;
}

/*
 * Mandatory retirement before any job becomes harvestable:
 * unlinks hold-TCB and releases TCB range claim, captures and queues the
 * output fence result, assigns a monotonic completion order, removes the job
 * from scheduled_head, and publishes it onto fctx->ready_list (or orphan_done_list).
 */
static bool retire_done_jobs_no_lock(struct aipu_job_manager *manager,
				     struct aipu_partition *partition,
				     struct aipu_wake_batch *wake_batch,
				     struct list_head *fence_list,
				     bool *need_orphan_reap)
{
	struct aipu_job *curr = NULL;
	struct aipu_job *next = NULL;

	if (!manager->total_unretired_done)
		return false;

	list_for_each_entry_safe(curr, next, &manager->scheduled_head->node, node) {
		if (job_state_is_terminal(curr->state) && !curr->wake_up &&
		    job_part_id(manager, curr) == partition->id) {
			/* Ensure room for up to 2 wait queues before mutating this job. */
			if (!curr->orphaned && wake_batch->count + 2 > AIPU_WAKE_BATCH_MAX)
				return true;

			if (curr->desc.enable_prof)
				curr->pdata.execution_time_ns =
					(long)ktime_to_ns(ktime_sub(curr->done_time,
								    curr->sched_time));

			unlink_job_hold_tcb_no_lock(manager, curr, partition->dev);
			job_track_mark_woken_locked(manager, curr);

			if (curr->out_fence) {
				struct aipu_dma_fence *af = curr->out_fence;

				curr->out_fence = NULL;
				af->signal_err = (curr->state == AIPU_JOB_STATE_SUCCESS) ? 0 :
						 (curr->fence_err ? curr->fence_err : -EIO);
				list_add_tail(&af->signal_node, fence_list);
			}

			curr->comp_order = ++manager->next_comp_order;
			job_track_del_locked(manager, curr);

			if (curr->orphaned) {
				list_add_tail(&curr->node, &manager->orphan_done_list);
				if (need_orphan_reap)
					*need_orphan_reap = true;
				continue;
			}

			if (curr->fctx) {
				job_ready_insert_sorted_locked(curr->fctx, curr);
				atomic64_inc(&curr->fctx->comp_seq);
			} else {
				list_add_tail(&curr->node, &manager->orphan_done_list);
				if (need_orphan_reap)
					*need_orphan_reap = true;
				continue;
			}

			/*
			 * Always notify the file-level poll queue (even for legacy
			 * PID-queued jobs) so poll() callers registered before the
			 * PID queue existed are never missed.
			 */
			if (curr->twq) {
				aipu_wake_batch_add(wake_batch, &curr->twq->p_wait,
						    NULL, curr->twq);
				aipu_wake_batch_add(wake_batch, &curr->fctx->wait_queue,
						    curr->fctx, NULL);
			} else {
				aipu_wake_batch_add(wake_batch, &curr->fctx->wait_queue,
						    curr->fctx, NULL);
			}
		}
	}

	return false;
}

/**
 * @aipu_job_manager_irq_upper_half_locked() - upper-half handler with manager->lock held
 * @partition:        pointer to the aipu partition struct
 * @flag:             interrupt flag
 * @info:             pointer to struct job interrupt info (for v3 only)
 * @clear_signal_ack: if true, ACK CLEAR_CMD_POOL_SIGNAL under manager->lock
 *
 * Caller MUST hold manager->lock; this function releases manager->lock before
 * returning so callers serialize HW status capture/ACK with job retirement.
 */
void aipu_job_manager_irq_upper_half_locked(struct aipu_partition *partition, int flag,
					    struct job_irq_info *info,
					    bool clear_signal_ack)
{
	struct aipu_job *curr = NULL;
	struct aipu_job_manager *manager = NULL;
	struct aipu_priv *aipu = NULL;
	struct aipu_wake_batch wake_batch;
	LIST_HEAD(fence_list);
	int triggered = 0;
	bool abort_cmdpool = false;
	bool arm_recovery = false;
	bool need_orphan_reap = false;

	if (unlikely(!partition))
		return;

	manager = get_job_manager(partition);
	aipu = (struct aipu_priv *)manager->priv;
	aipu_wake_batch_init(&wake_batch);

	if (unlikely(manager->irq_disabled || atomic_read(&manager->is_suspend))) {
		spin_unlock(&manager->lock);
		return;
	}

	if (manager->version == AIPU_ISA_VERSION_ZHOUYI_V3) {
		bool signal_only = false;

		if (IS_SIGNAL_IRQ(flag) && !IS_EXCEPTION_SIGNAL(info->sig_flag)) {
			if (IS_PRINTF_SIGNAL(info->sig_flag)) {
				struct aipu_job *pjob = NULL;

				list_for_each_entry(curr, &manager->scheduled_head->node, node) {
					if ((curr->state == AIPU_JOB_STATE_RUNNING ||
					     curr->state == AIPU_JOB_STATE_COREDUMPING) &&
					    curr->desc.aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3 &&
					    curr->desc.partition_id == partition->id &&
					    is_curr_irq_job(curr, info, manager->asid0_base)) {
						pjob = curr;
						break;
					}
				}
				aipu_job_manager_defer_real_time_printk(manager, partition->id,
									pjob, info);
			}
			if (IS_COREDUMP_SIGNAL(info->sig_flag)) {
				list_for_each_entry(curr, &manager->scheduled_head->node, node) {
					if (curr->state == AIPU_JOB_STATE_RUNNING &&
					    curr->desc.aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3 &&
					    curr->desc.partition_id == partition->id &&
					    curr->desc.is_coredump_en &&
					    is_curr_irq_job(curr, info, manager->asid0_base)) {
						/*
						 * Nonterminal state: keep hardware-active ownership
						 * intact until completion or confirmed recovery.
						 */
						curr->coredump_signaled = true;
						curr->fence_err = -EIO;
						job_track_state_locked(manager, curr,
								       AIPU_JOB_STATE_COREDUMPING);
						arm_recovery = true;
						break;
					}
				}
			}
			/* Process any simultaneous DONE/FAULT/ERROR/EXCEPTION causes independently. */
			if (!(flag & ~CLEAR_CMD_POOL_SIGNAL))
				signal_only = true;
		}

		if (clear_signal_ack)
			aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
				     CLEAR_CMD_POOL_SIGNAL);

		if (signal_only) {
			spin_unlock(&manager->lock);
			if (arm_recovery)
				aipu_job_manager_arm_recovery(manager);
			return;
		}

		if (do_abortion(flag, info))
			abort_cmdpool = true;
	}

	if (abort_cmdpool) {
		/*
		 * Suppress immediate command-pool abort ONLY when this specific
		 * fault's TCB matches an active coredump-enabled job on this
		 * partition (never suppress unrelated serious faults just
		 * because another job on the partition is coredumping).
		 */
		bool fault_matches_coredump = false;

		if (info) {
			list_for_each_entry(curr, &manager->scheduled_head->node, node) {
				if (curr->desc.aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3 &&
				    curr->desc.partition_id == partition->id &&
				    curr->desc.is_coredump_en &&
				    (curr->state == AIPU_JOB_STATE_COREDUMPING ||
				     curr->state == AIPU_JOB_STATE_RUNNING) &&
				    is_curr_irq_job(curr, info, manager->asid0_base)) {
					curr->coredump_signaled = true;
					curr->fence_err = -EIO;
					if (curr->state == AIPU_JOB_STATE_RUNNING)
						job_track_state_locked(
							manager, curr,
							AIPU_JOB_STATE_COREDUMPING);
					fault_matches_coredump = true;
					arm_recovery = true;
					break;
				}
			}
		}

		if (fault_matches_coredump) {
			spin_unlock(&manager->lock);
			if (arm_recovery)
				aipu_job_manager_arm_recovery(manager);
			return;
		}

		if (manager->version == AIPU_ISA_VERSION_ZHOUYI_V3 && manager->pools) {
			bool quiesced = aipu_job_manager_quiesce_partition_no_lock(manager,
										   partition);

			list_for_each_entry(curr, &manager->scheduled_head->node, node) {
				if (!job_state_is_hw_active(curr->state) ||
				    curr->desc.aipu_version < AIPU_ISA_VERSION_ZHOUYI_V3 ||
				    curr->desc.partition_id != partition->id)
					continue;
				if (!curr->fence_err)
					curr->fence_err = -EIO;
				job_track_state_locked(
					manager, curr,
					quiesced ? (curr->coredump_signaled ?
						    AIPU_JOB_STATE_CORED :
						    AIPU_JOB_STATE_EXCEP) :
						   AIPU_JOB_STATE_RECOVERING);
			}
			while (retire_done_jobs_no_lock(manager, partition, &wake_batch,
							&fence_list, &need_orphan_reap)) {
				spin_unlock(&manager->lock);
				aipu_flush_wake_batch(&wake_batch);
				aipu_flush_fence_list(&fence_list);
				spin_lock(&manager->lock);
			}
			spin_unlock(&manager->lock);
			aipu_flush_wake_batch(&wake_batch);
			aipu_flush_fence_list(&fence_list);
			aipu_maybe_schedule_deferred_reclaim(manager);
			if (need_orphan_reap && aipu)
				schedule_work(&aipu->orphan_reap_work);
			if (!quiesced)
				aipu_job_manager_arm_recovery(manager);
			return;
		}
	}

	if (!manager->part_counts || partition->id >= (u32)manager->partition_cnt ||
	    manager->part_counts[partition->id].running) {
		list_for_each_entry(curr, &manager->scheduled_head->node, node) {
			if (is_job_end(curr, partition, info, flag)) {
				if (curr->state == AIPU_JOB_STATE_COREDUMPING ||
				    curr->coredump_signaled) {
					curr->fence_err = -EIO;
					job_track_state_locked(manager, curr,
							       AIPU_JOB_STATE_CORED);
				} else if (curr->state == AIPU_JOB_STATE_RECOVERING) {
					if (!curr->fence_err)
						curr->fence_err = -EIO;
					job_track_state_locked(manager, curr,
							       AIPU_JOB_STATE_EXCEP);
				} else if (unlikely(is_job_abnormal(curr, flag, info))) {
					curr->fence_err = -EIO;
					job_track_state_locked(manager, curr,
							       AIPU_JOB_STATE_EXCEP);
				} else {
					job_track_state_locked(manager, curr,
							       AIPU_JOB_STATE_SUCCESS);
				}

				if (curr->desc.enable_prof)
					curr->done_time = ktime_get();

				if (atomic_read(&manager->tick_counter) && info)
					curr->pdata.tick_counter = info->tick_counter;
				else
					curr->pdata.tick_counter = 0;

				if (curr->desc.exec_flag & AIPU_JOB_EXEC_FLAG_SRAM_MUTEX)
					manager->exec_flag &= ~AIPU_JOB_EXEC_FLAG_SRAM_MUTEX;

				if (manager->pools &&
				    partition->id < (u32)manager->partition_cnt &&
				    manager->pools[partition->id].debug)
					manager->pools[partition->id].dbg_do_destroy = true;

				break;
			}
		}
	}

	if (manager->version == AIPU_ISA_VERSION_ZHOUYI_V3)
		retire_drained_pool_no_lock(manager, partition);

	if (manager->pending_cnt && !atomic_read(&partition->disable)) {
		list_for_each_entry(curr, &manager->scheduled_head->node, node) {
			if (curr->state == AIPU_JOB_STATE_PENDING &&
			    is_job_ok_for_core(partition, &curr->desc)) {
				if (curr->desc.exec_flag & AIPU_JOB_EXEC_FLAG_SRAM_MUTEX) {
					if (manager->exec_flag & AIPU_JOB_EXEC_FLAG_SRAM_MUTEX)
						continue;
					else
						manager->exec_flag |= AIPU_JOB_EXEC_FLAG_SRAM_MUTEX;
				}
				curr->core_id = partition->id;
				reserve_core_for_job_no_lock(manager, curr, 1);
				triggered = 1;
				break;
			}
		}
	}

	if (!triggered)
		manager->idle_bmap[partition->id] = 1;

	while (retire_done_jobs_no_lock(manager, partition, &wake_batch,
					&fence_list, &need_orphan_reap)) {
		spin_unlock(&manager->lock);
		aipu_flush_wake_batch(&wake_batch);
		aipu_flush_fence_list(&fence_list);
		spin_lock(&manager->lock);
	}

	spin_unlock(&manager->lock);

	aipu_flush_wake_batch(&wake_batch);
	aipu_flush_fence_list(&fence_list);
	aipu_maybe_schedule_deferred_reclaim(manager);
	if (need_orphan_reap && aipu)
		schedule_work(&aipu->orphan_reap_work);
	if (arm_recovery)
		aipu_job_manager_arm_recovery(manager);
}

/**
 * @aipu_job_manager_irq_upper_half() - aipu interrupt upper half handler
 * @partition: pointer to the aipu partition struct
 * @flag:      interrupt flag
 * @info:      pointer to struct job interrupt info. (for v3 only)
 */
void aipu_job_manager_irq_upper_half(struct aipu_partition *partition, int flag,
				     struct job_irq_info *info)
{
	struct aipu_job_manager *manager;

	if (unlikely(!partition))
		return;

	manager = get_job_manager(partition);
	spin_lock(&manager->lock);
	aipu_job_manager_irq_upper_half_locked(partition, flag, info, false);
}

static int aipu_job_manager_destroy_command_pool_no_lock(struct aipu_job_manager *manager,
							 struct aipu_partition *partition)
{
	struct command_pool *pool;
	int ret = 0;

	if (!manager || !partition || !manager->pools ||
	    partition->id >= (u32)manager->partition_cnt)
		return -EINVAL;

	pool = &manager->pools[partition->id];
	if (pool->created) {
		if (manager->version == AIPU_ISA_VERSION_ZHOUYI_V3) {
			ret = partition->ops->destroy_command_pool(partition, 0);
			if (ret == 0) {
				aipu_pool_clear_qlists_no_lock(manager, pool);
				pool->created = false;
				pool->debug = false;
				pool->aborted = false;
				pool->dbg_do_destroy = false;
				pool->tec_intr_en = false;
				pool->retained = false;
				pool->recovery_retries = 0;
				pool->retain_expire_at = ns_to_ktime(0);
				pool->retain_gen++;
			}
		}
	}
	return ret;
}

/**
 * @aipu_job_manager_irq_bottom_half() - aipu interrupt bottom half handler
 * @core: pointer to the aipu core struct
 */
void aipu_job_manager_irq_bottom_half(struct aipu_partition *core)
{
	struct aipu_job_manager *manager = NULL;
	struct aipu_priv *aipu = NULL;
	struct aipu_wake_batch wake_batch;
	LIST_HEAD(fence_list);
	unsigned long flags;
	bool do_destroy;
	bool need_orphan_reap = false;

	if (unlikely(!core))
		return;

	manager = get_job_manager(core);
	aipu = (struct aipu_priv *)manager->priv;
	do_destroy = core->version >= AIPU_ISA_VERSION_ZHOUYI_V3;
	aipu_wake_batch_init(&wake_batch);

	/* process context now: resolve and print the deferred printf signals */
	aipu_job_manager_flush_printf_sigs(manager, core);

	spin_lock_irqsave(&manager->lock, flags);

	while (retire_done_jobs_no_lock(manager, core, &wake_batch,
					&fence_list, &need_orphan_reap)) {
		spin_unlock_irqrestore(&manager->lock, flags);
		aipu_flush_wake_batch(&wake_batch);
		aipu_flush_fence_list(&fence_list);
		spin_lock_irqsave(&manager->lock, flags);
	}

	/* Check hardware-active jobs (not software DEFERRED/FENCE_WAIT) for pool idle cleanup. */
	{
		bool part_running;

		if (manager->part_counts && core->id < (u32)manager->partition_cnt)
			part_running = manager->part_counts[core->id].running > 0;
		else
			part_running = manager->hw_active_jobs > 0;

		if (part_running)
			do_destroy = false;

		if (manager->pools && core->id < (u32)manager->partition_cnt) {
			struct command_pool *pool = &manager->pools[core->id];

			if (!is_grid_end(pool->qlist[AIPU_JOB_QOS_SLOW].tail_tcb) ||
			    !is_grid_end(pool->qlist[AIPU_JOB_QOS_FAST].tail_tcb))
				do_destroy = false;

			if (pool->dbg_do_destroy || pool->aborted) {
				if (!part_running)
					do_destroy = true;
				pool->dbg_do_destroy = false;
			}

			if (!manager->irq_disabled && atomic_read(&aipu->hw_powered) &&
			    pool->created && !part_running) {
				if (do_destroy) {
					u32 retain_us = READ_ONCE(pool_retain_us);

					if (!retain_us || pool->debug || pool->aborted ||
					    manager->retain_stopped ||
					    atomic_read(&manager->is_suspend) ||
					    manager->version != AIPU_ISA_VERSION_ZHOUYI_V3) {
						pool->retained = false;
						pool->retain_expire_at = ns_to_ktime(0);
						pool->retain_gen++;
						if (aipu_job_manager_destroy_command_pool_no_lock(
							    manager, core) &&
						    pool->created && !manager->retain_stopped &&
						    !atomic_read(&manager->is_suspend))
							aipu_restore_pool_cleanup_no_lock(
								manager, core, false);
					} else {
						pool->retained = true;
						pool->retain_gen++;
						pool->retain_expire_at =
							ktime_add_us(ktime_get(), retain_us);
						/* Start timer under manager->lock so suspend/remove cancel cannot race. */
						hrtimer_start(&aipu->pool_retain_timer,
							      ns_to_ktime((u64)retain_us * NSEC_PER_USEC),
							      HRTIMER_MODE_REL);
					}
				} else if (!manager->retain_stopped &&
					   !atomic_read(&manager->is_suspend)) {
					/*
					 * Pool is created with zero hardware-active jobs
					 * but tail is not yet grid-end: arm retry cleanup
					 * so the pool never loses its cleanup owner.
					 */
					aipu_restore_pool_cleanup_no_lock(manager, core, false);
				}
			}
		}
	}

	spin_unlock_irqrestore(&manager->lock, flags);

	aipu_flush_wake_batch(&wake_batch);
	aipu_flush_fence_list(&fence_list);
	aipu_maybe_schedule_deferred_reclaim(manager);

	if (need_orphan_reap && aipu)
		schedule_work(&aipu->orphan_reap_work);
}

int aipu_job_manager_abort_cmd_pool(struct aipu_job_manager *manager)
{
	int ret = 0;
	unsigned long flags;
	struct aipu_priv *aipu;
	struct aipu_job *curr = NULL;
	struct aipu_wake_batch wake_batch;
	LIST_HEAD(fence_list);
	bool found_created = false;
	bool any_unquiesced = false;
	bool need_orphan_reap = false;
	unsigned long affected_bmap = 0;
	int p;

	if (!manager)
		return -EINVAL;

	aipu = (struct aipu_priv *)manager->priv;
	aipu_wake_batch_init(&wake_batch);

	spin_lock_irqsave(&manager->lock, flags);
	if (!manager->pools || !manager->partitions || manager->partition_cnt <= 0) {
		spin_unlock_irqrestore(&manager->lock, flags);
		return -ENODEV;
	}

	for (p = 0; p < manager->partition_cnt; p++) {
		struct aipu_partition *partition = &manager->partitions[p];
		bool quiesced;

		if (!manager->pools[p].created)
			continue;

		found_created = true;
		if (p < BITS_PER_LONG)
			affected_bmap |= BIT(p);

		quiesced = aipu_job_manager_quiesce_partition_no_lock(manager, partition);
		if (!quiesced) {
			any_unquiesced = true;
			ret = -EFAULT;
		}

		list_for_each_entry(curr, &manager->scheduled_head->node, node) {
			if (!job_state_is_hw_active(curr->state) ||
			    curr->desc.aipu_version < AIPU_ISA_VERSION_ZHOUYI_V3 ||
			    curr->desc.partition_id != partition->id)
				continue;
			curr->fence_err = -ECANCELED;
			job_track_state_locked(
				manager, curr,
				quiesced ? (curr->coredump_signaled ?
					    AIPU_JOB_STATE_CORED :
					    AIPU_JOB_STATE_EXCEP) :
					   AIPU_JOB_STATE_RECOVERING);
		}
		while (retire_done_jobs_no_lock(manager, partition, &wake_batch,
						&fence_list, &need_orphan_reap)) {
			spin_unlock_irqrestore(&manager->lock, flags);
			aipu_flush_wake_batch(&wake_batch);
			aipu_flush_fence_list(&fence_list);
			spin_lock_irqsave(&manager->lock, flags);
		}
	}
	spin_unlock_irqrestore(&manager->lock, flags);

	if (!found_created)
		return -ENODEV;

	aipu_flush_wake_batch(&wake_batch);
	aipu_flush_fence_list(&fence_list);
	aipu_maybe_schedule_deferred_reclaim(manager);

	if (need_orphan_reap && aipu)
		schedule_work(&aipu->orphan_reap_work);

	for (p = 0; p < manager->partition_cnt; p++) {
		if (p >= BITS_PER_LONG || (affected_bmap & BIT(p)))
			aipu_job_manager_irq_bottom_half(&manager->partitions[p]);
	}
	if (any_unquiesced)
		aipu_job_manager_arm_recovery(manager);

	return ret;
}

/**
 * @aipu_job_manager_cancel_jobs() - cancel or safely orphan all jobs of a closing fd
 * @manager: pointer to the struct job_manager initialized in init_aipu_job_manager()
 * @filp:    file struct pointer
 *
 * Return:
 *   0: all jobs for @filp were quiesced and cancelled; caller may immediately
 *      reclaim @filp's buffers, DMA-BUF imports, weight slots, PM ref, and fctx.
 *   1: one or more running hardware jobs could not be safely quiesced and have
 *      been orphaned; resources were retagged to @fctx and orphan cleanup owns
 *      releasing them once hardware completes/resets those jobs.
 *  <0: error code.
 */
int aipu_job_manager_cancel_jobs(struct aipu_job_manager *manager, struct file *filp)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);
	struct aipu_priv *aipu;
	unsigned long flags;
	struct aipu_job *curr = NULL;
	struct aipu_job *next = NULL;
	struct aipu_partition *par = NULL;
	bool other_active_part[16] = { false };
	bool my_hw_active_part[16] = { false };
	bool orphan_part[16] = { false };
	bool any_other_active = false;
	u32 orphaned_cnt = 0;
	int p;
	LIST_HEAD(cancelled_list);
	LIST_HEAD(fence_list);

	if (!manager || !filp)
		return -EINVAL;

	aipu = (struct aipu_priv *)manager->priv;

	spin_lock_irqsave(&manager->lock, flags);

	/* Pass 1: classify per-partition hardware activity across this fd and peers. */
	list_for_each_entry(curr, &manager->scheduled_head->node, node) {
		u32 pid = job_part_id(manager, curr);

		if (curr->filp != filp) {
			if (!job_state_is_terminal(curr->state)) {
				any_other_active = true;
				if (pid < ARRAY_SIZE(other_active_part))
					other_active_part[pid] = true;
			}
		} else if (job_state_is_hw_active(curr->state)) {
			if (pid < ARRAY_SIZE(my_hw_active_part))
				my_hw_active_part[pid] = true;
		}
	}

	/*
	 * Pass 2: for partitions where this fd has hardware-active jobs, attempt
	 * hardware quiescence ONLY when no other process has active jobs on that
	 * partition (abort FIRST, then destroy, then confirm idle). If peers are
	 * active or hardware refuses to quiesce, orphan those jobs so their
	 * buffers and fences stay intact until hardware actually completes.
	 */
	for (p = 0; p < manager->partition_cnt && p < (int)ARRAY_SIZE(my_hw_active_part); p++) {
		if (!my_hw_active_part[p])
			continue;

		par = &manager->partitions[p];
		if (other_active_part[p]) {
			orphan_part[p] = true;
			continue;
		}

		if (manager->version >= AIPU_ISA_VERSION_ZHOUYI_V3) {
			if (!aipu_job_manager_quiesce_partition_no_lock(manager, par))
				orphan_part[p] = true;
		} else {
			if (par->ops && par->ops->is_idle && par->ops->is_idle(par))
				manager->idle_bmap[p] = 1;
			else
				orphan_part[p] = true;
		}
	}

	/* Drain any already-retired unharvested jobs on this file's ready list. */
	if (fctx) {
		list_for_each_entry_safe(curr, next, &fctx->ready_list, node) {
			job_ready_del_locked(curr);
			list_add_tail(&curr->node, &cancelled_list);
		}
	}

	/* Pass 3: cancel all quiescent/non-running jobs; orphan active unquiesced jobs. */
	list_for_each_entry_safe(curr, next, &manager->scheduled_head->node, node) {
		u32 pid;
		bool hw_active;

		if (curr->filp != filp)
			continue;

		pid = job_part_id(manager, curr);
		hw_active = job_state_is_hw_active(curr->state);

		if (hw_active && fctx &&
		    (pid >= ARRAY_SIZE(orphan_part) || orphan_part[pid])) {
			/*
			 * Orphan this job: keep it tracked on scheduled_head with
			 * its hold TCB, pinned TCB buffers, and unsignaled out_fence
			 * until hardware completes or resets it. Update orphaned flag
			 * without momentarily dropping active_jobs.
			 */
			job_track_mark_orphaned_locked(manager, curr);
			curr->filp = (struct file *)fctx;
			if (!curr->fence_err)
				curr->fence_err = -ECANCELED;
			if ((pid >= ARRAY_SIZE(other_active_part) || !other_active_part[pid]) &&
			    (curr->state == AIPU_JOB_STATE_RUNNING ||
			     curr->state == AIPU_JOB_STATE_COREDUMPING))
				job_track_state_locked(manager, curr, AIPU_JOB_STATE_RECOVERING);
			atomic_inc(&fctx->orphan_jobs);
			orphaned_cnt++;
			continue;
		}

		if (curr->desc.aipu_version < AIPU_ISA_VERSION_ZHOUYI_V3 &&
		    curr->core_id >= 0 && curr->core_id < manager->partition_cnt &&
		    curr->state == AIPU_JOB_STATE_DEFERRED)
			manager->idle_bmap[curr->core_id] = 1;

		if (curr->out_fence) {
			struct aipu_dma_fence *af = curr->out_fence;

			curr->out_fence = NULL;
			af->signal_err = (curr->state == AIPU_JOB_STATE_SUCCESS) ? 0 :
					 (curr->fence_err ? curr->fence_err : -ECANCELED);
			list_add_tail(&af->signal_node, &fence_list);
		}

		unlink_job_hold_tcb_no_lock(manager, curr, manager->dev);
		job_track_del_locked(manager, curr);
		list_add_tail(&curr->node, &cancelled_list);
	}

	/* Hold a +1 sentinel across pin/retag below so orphan_reap cannot race teardown. */
	if (orphaned_cnt && fctx)
		atomic_inc(&fctx->orphan_jobs);

	/* Destroy any idle retained pools when no active jobs remain anywhere. */
	if (!any_other_active && !orphaned_cnt &&
	    manager->version >= AIPU_ISA_VERSION_ZHOUYI_V3 && manager->pools &&
	    !manager->irq_disabled && aipu && atomic_read(&aipu->hw_powered)) {
		for (p = 0; p < manager->partition_cnt; p++) {
			manager->pools[p].retained = false;
			manager->pools[p].retain_expire_at = ns_to_ktime(0);
			manager->pools[p].retain_gen++;
			if (aipu_job_manager_destroy_command_pool_no_lock(manager,
									  &manager->partitions[p]) &&
			    manager->pools[p].created && !manager->retain_stopped &&
			    !atomic_read(&manager->is_suspend))
				aipu_restore_pool_cleanup_no_lock(manager, &manager->partitions[p],
								  false);
		}
	}
	spin_unlock_irqrestore(&manager->lock, flags);

	/* Signal fences for quiescent cancelled jobs outside manager->lock. */
	aipu_flush_fence_list(&fence_list);
	aipu_maybe_schedule_deferred_reclaim(manager);

	/* Destroy quiescent cancelled jobs (centralized callback/work/tcb/twq teardown). */
	list_for_each_entry_safe(curr, next, &cancelled_list, node) {
		list_del_init(&curr->node);
		release_aipu_job(manager, curr);
	}

	mutex_lock(&manager->wq_lock);
	delete_thread_wait_queue(manager, manager->wait_queue_head, task_pid_nr(current), filp);
	mutex_unlock(&manager->wq_lock);

	if (orphaned_cnt && fctx) {
		dev_warn(manager->dev,
			 "fd closed with %u active hardware job(s); deferring resource teardown until hardware quiescence\n",
			 orphaned_cnt);
		/*
		 * Pin module and device lifetime independently of closing filp and
		 * any output fence so driver removal cannot tear down live DMA.
		 */
		if (try_module_get(THIS_MODULE))
			fctx->orphan_module_pinned = true;
		if (aipu && aipu->dev) {
			get_device(aipu->dev);
			fctx->orphan_dev_pinned = true;
		}
		aipu_mm_retag_filp(manager->mm, filp, (struct file *)fctx);
		aipu_dma_buf_retag_filp(manager->mm, filp, (struct file *)fctx);
		aipu_job_manager_arm_recovery(manager);
		aipu_job_manager_arm_deadline(manager, false);

		/* Drop the +1 retag sentinel; if all orphans finished during retag, clean up now. */
		aipu_file_ctx_get(fctx);
		if (atomic_dec_and_test(&fctx->orphan_jobs)) {
			aipu_file_ctx_put(fctx);
			armchina_aipu_orphan_fctx_release(aipu, fctx);
		} else {
			aipu_file_ctx_put(fctx);
		}
		return 1;
	}

	return 0;
}

static void fill_job_status_desc(struct aipu_job_status_desc *dst, struct aipu_job *curr)
{
	memset(dst, 0, sizeof(*dst));
	dst->job_id = curr->desc.job_id;
	dst->thread_id = curr->uthread_id;
	if (curr->state == AIPU_JOB_STATE_SUCCESS)
		dst->state = AIPU_JOB_STATE_DONE;
	else if (curr->state == AIPU_JOB_STATE_CORED)
		dst->state = AIPU_JOB_STATE_COREDUMP;
	else
		dst->state = AIPU_JOB_STATE_EXCEPTION;

	if (curr->desc.enable_prof || curr->pdata.tick_counter)
		dst->pdata = curr->pdata;
}

static u32 aipu_harvest_jobs_locked(struct aipu_job_manager *manager,
				    struct file *filp, struct aipu_file_ctx *fctx,
				    u64 job_id, u64 target_kseq, bool of_this_thread,
				    u32 max_cnt, struct aipu_job_status_desc *status,
				    struct aipu_job **done_jobs, u64 *seq_out)
{
	struct aipu_job *curr = NULL;
	struct aipu_job *next = NULL;
	int cur_pid = task_pid_nr(current);
	u32 cnt = 0;

	if (!fctx)
		return 0;

	/*
	 * Scan ONLY this file's per-fd ready_list: every entry has already
	 * passed mandatory retirement (hold-TCB unlinked, TCB range unclaimed,
	 * and out_fence result captured), keeping IRQ-off harvest O(ready_fd).
	 */
	list_for_each_entry_safe(curr, next, &fctx->ready_list, node) {
		if (cnt == max_cnt)
			break;

		if (curr->filp != filp)
			continue;

		if (target_kseq) {
			if (curr->kseq != target_kseq)
				continue;
		} else {
			if (curr->private_wait)
				continue;
			if (job_id && curr->desc.job_id != job_id)
				continue;
			if (of_this_thread && curr->uthread_id != cur_pid)
				continue;
		}

		fill_job_status_desc(&status[cnt], curr);
		done_jobs[cnt] = curr;
		job_ready_del_locked(curr);
		cnt++;
	}

	if (!cnt && seq_out)
		*seq_out = atomic64_read(&fctx->comp_seq);

	return cnt;
}

static void aipu_rollback_harvested_jobs(struct aipu_job_manager *manager,
					 struct aipu_job **done_jobs, u32 cnt,
					 bool clear_private_wait)
{
	unsigned long flags;
	struct aipu_wake_batch wake_batch;
	u32 i;

	aipu_wake_batch_init(&wake_batch);

	/*
	 * Re-insert each rolled-back job into fctx->ready_list ordered by its
	 * stable monotonic comp_order so filtered harvests never reorder global
	 * completion sequence, and ALWAYS advance comp_seq + wake waiters
	 * outside manager->lock so a concurrent waiter cannot miss results.
	 */
	spin_lock_irqsave(&manager->lock, flags);
	for (i = 0; i < cnt; i++) {
		struct aipu_job *job = done_jobs[i];

		if (wake_batch.count + 2 > AIPU_WAKE_BATCH_MAX) {
			spin_unlock_irqrestore(&manager->lock, flags);
			aipu_flush_wake_batch(&wake_batch);
			spin_lock_irqsave(&manager->lock, flags);
		}
		if (clear_private_wait)
			job->private_wait = false;
		if (job->fctx) {
			job_ready_insert_sorted_locked(job->fctx, job);
			atomic64_inc(&job->fctx->comp_seq);
			aipu_wake_batch_add(&wake_batch, &job->fctx->wait_queue,
					    job->fctx, NULL);
		}
		if (job->twq)
			aipu_wake_batch_add(&wake_batch, &job->twq->p_wait,
					    NULL, job->twq);
	}
	spin_unlock_irqrestore(&manager->lock, flags);

	aipu_flush_wake_batch(&wake_batch);
}

static void aipu_release_harvested_jobs(struct aipu_job_manager *manager,
					struct aipu_job **done_jobs, u32 cnt)
{
	u32 i;

	for (i = 0; i < cnt; i++)
		release_aipu_job(manager, done_jobs[i]);
}

#ifdef CONFIG_COMPAT
struct aipu_job_status_query32 {
	__u32 max_cnt;
	__u32 of_this_thread;
	compat_uptr_t status;
	__u32 poll_cnt;
};
#endif

static int aipu_copy_status_query_to_user(void __user *uquery, bool is_compat,
					  const struct aipu_job_status_query *job_status)
{
	if (!uquery)
		return 0;

#ifdef CONFIG_COMPAT
	if (is_compat) {
		struct aipu_job_status_query32 q32;

		memset(&q32, 0, sizeof(q32));
		q32.max_cnt = job_status->max_cnt;
		q32.of_this_thread = job_status->of_this_thread;
		q32.status = ptr_to_compat(job_status->status);
		q32.poll_cnt = job_status->poll_cnt;
		return copy_to_user(uquery, &q32, sizeof(q32)) ? -EFAULT : 0;
	}
#endif
	return copy_to_user(uquery, job_status, sizeof(*job_status)) ? -EFAULT : 0;
}

static int aipu_job_manager_get_job_status_common(struct aipu_job_manager *manager,
						  struct aipu_job_status_query *job_status,
						  void __user *uquery, bool is_compat,
						  struct file *filp)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);
	struct aipu_job_status_desc local_status[AIPU_INLINE_STATUS_COUNT];
	struct aipu_job *local_jobs[AIPU_INLINE_STATUS_COUNT];
	struct aipu_job_status_desc *status = local_status;
	struct aipu_job **done_jobs = local_jobs;
	u32 alloc_cnt;
	int ready;
	unsigned long flags;
	int ret = 0;

	if (unlikely(!manager || !job_status || job_status->max_cnt < 1))
		return -EINVAL;

	/* Fast lock-free, allocation-free exit when no completed jobs exist on this fd. */
	if (fctx) {
		ready = atomic_read_acquire(&fctx->ready_jobs);
		if (ready <= 0) {
			job_status->poll_cnt = 0;
			return aipu_copy_status_query_to_user(uquery, is_compat, job_status);
		}
		alloc_cnt = min_t(u32, job_status->max_cnt,
				  max_t(u32, (u32)ready, AIPU_INLINE_STATUS_COUNT));
	} else {
		alloc_cnt = job_status->max_cnt;
	}
	alloc_cnt = min_t(u32, alloc_cnt, AIPU_MAX_STATUS_BATCH);

	if (alloc_cnt > AIPU_INLINE_STATUS_COUNT) {
		status = kcalloc(alloc_cnt, sizeof(*status), GFP_KERNEL);
		if (!status)
			return -ENOMEM;

		done_jobs = kcalloc(alloc_cnt, sizeof(*done_jobs), GFP_KERNEL);
		if (!done_jobs) {
			kfree(status);
			return -ENOMEM;
		}
	}

	spin_lock_irqsave(&manager->lock, flags);
	job_status->poll_cnt = aipu_harvest_jobs_locked(manager, filp, fctx, 0, 0,
							job_status->of_this_thread != 0,
							alloc_cnt, status, done_jobs, NULL);
	spin_unlock_irqrestore(&manager->lock, flags);

	/*
	 * Deliver both the status array and the outer query descriptor before
	 * destroying the harvested jobs; roll back if either copy fails.
	 */
	if (job_status->poll_cnt &&
	    copy_to_user((struct aipu_job_status_desc __user *)job_status->status, status,
			 job_status->poll_cnt * sizeof(*status))) {
		aipu_rollback_harvested_jobs(manager, done_jobs, job_status->poll_cnt, false);
		ret = -EFAULT;
		goto out;
	}

	if (aipu_copy_status_query_to_user(uquery, is_compat, job_status)) {
		if (job_status->poll_cnt)
			aipu_rollback_harvested_jobs(manager, done_jobs,
						     job_status->poll_cnt, false);
		ret = -EFAULT;
		goto out;
	}

	if (job_status->poll_cnt)
		aipu_release_harvested_jobs(manager, done_jobs, job_status->poll_cnt);

out:
	if (status != local_status)
		kfree(status);
	if (done_jobs != local_jobs)
		kfree(done_jobs);
	return ret;
}

/**
 * @aipu_job_manager_get_job_status_user() - get AIPU jobs' statuses transactionally
 * @manager:    pointer to the struct job_manager initialized in init_aipu_job_manager()
 * @job_status: job status query descriptor
 * @uquery:     optional userspace pointer to outer query descriptor for atomic delivery
 * @filp:       file struct pointer
 *
 * Uses a lock-free empty check and inline stack buffers for small batches up to
 * AIPU_INLINE_STATUS_COUNT (4) records; larger ready batches allocate temporary
 * buffers capped at AIPU_MAX_STATUS_BATCH (256). On copy_to_user failure,
 * harvested jobs are rolled back so delivery is retryable.
 *
 * Return: 0 on success and error code otherwise.
 */
int aipu_job_manager_get_job_status_user(struct aipu_job_manager *manager,
					 struct aipu_job_status_query *job_status,
					 struct aipu_job_status_query __user *uquery,
					 struct file *filp)
{
	return aipu_job_manager_get_job_status_common(manager, job_status, uquery, false, filp);
}

#ifdef CONFIG_COMPAT
int aipu_job_manager_get_job_status_compat(struct aipu_job_manager *manager,
					   struct aipu_job_status_query *job_status,
					   void __user *uquery32,
					   struct file *filp)
{
	return aipu_job_manager_get_job_status_common(manager, job_status, uquery32, true, filp);
}
#endif

/**
 * @aipu_job_manager_get_job_status() - get AIPU jobs' statuses after a polling event returns
 * @manager:    pointer to the struct job_manager initialized in init_aipu_job_manager()
 * @job_status: job status array stores status info filled by this API
 * @filp:       file struct pointer
 *
 * Return: 0 on success and error code otherwise.
 */
int aipu_job_manager_get_job_status(struct aipu_job_manager *manager,
				    struct aipu_job_status_query *job_status, struct file *filp)
{
	return aipu_job_manager_get_job_status_common(manager, job_status, NULL, false, filp);
}

static int aipu_wait_and_harvest(struct aipu_job_manager *manager,
				 struct file *filp, struct aipu_file_ctx *fctx,
				 u64 job_id, u64 target_kseq, bool of_this_thread,
				 u64 timeout_ns, u32 flags, u32 max_cnt,
				 struct aipu_job_status_desc *status,
				 struct aipu_job **done_jobs, u32 *out_cnt)
{
	/* Only the explicit UAPI sentinel AIPU_WAIT_TIMEOUT_INFINITE (~0ULL) is infinite. */
	bool infinite = (timeout_ns == AIPU_WAIT_TIMEOUT_INFINITE);
	ktime_t deadline = ns_to_ktime(0);
	u64 last_seq = 0;
	unsigned long lock_flags;
	u32 cnt = 0;
	long wret;

	*out_cnt = 0;

	/* Fast initial harvest check without sleeping. */
	spin_lock_irqsave(&manager->lock, lock_flags);
	cnt = aipu_harvest_jobs_locked(manager, filp, fctx, job_id, target_kseq,
				       of_this_thread, max_cnt, status, done_jobs, &last_seq);
	spin_unlock_irqrestore(&manager->lock, lock_flags);
	if (cnt) {
		*out_cnt = cnt;
		return 0;
	}

	if (!timeout_ns)
		return -ETIMEDOUT;

	if (!infinite) {
		ktime_t now = ktime_get();
		s64 now_ns = ktime_to_ns(now);
		u64 max_rel = (now_ns >= 0) ? ((u64)KTIME_MAX - (u64)now_ns) : (u64)KTIME_MAX;
		u64 clamped = min_t(u64, timeout_ns, max_rel);

		deadline = ktime_add_ns(now, (s64)clamped);
	}

	/*
	 * Optional bounded busy-poll: checks per-file atomic comp_seq without
	 * touching MMIO, holding spinlocks, or disabling interrupts.
	 */
	if (flags & AIPU_WAIT_FLAG_BUSY_POLL) {
		u64 spin_ns = infinite ? AIPU_BUSY_POLL_NS :
					 min_t(u64, timeout_ns, AIPU_BUSY_POLL_NS);
		u64 spin_start = ktime_get_ns();

		while ((ktime_get_ns() - spin_start) < spin_ns) {
			u64 cur_seq;

			if (signal_pending(current))
				return -ERESTARTSYS;

			cur_seq = atomic64_read(&fctx->comp_seq);
			if (cur_seq != last_seq) {
				spin_lock_irqsave(&manager->lock, lock_flags);
				cnt = aipu_harvest_jobs_locked(manager, filp, fctx, job_id,
							       target_kseq, of_this_thread,
							       max_cnt, status, done_jobs,
							       &last_seq);
				spin_unlock_irqrestore(&manager->lock, lock_flags);
				if (cnt) {
					*out_cnt = cnt;
					return 0;
				}
			}
			cpu_relax();
		}
	}

	atomic_inc(&fctx->ioctl_waiters);
	smp_mb__after_atomic();

	for (;;) {
		spin_lock_irqsave(&manager->lock, lock_flags);
		cnt = aipu_harvest_jobs_locked(manager, filp, fctx, job_id, target_kseq,
					       of_this_thread, max_cnt, status, done_jobs,
					       &last_seq);
		spin_unlock_irqrestore(&manager->lock, lock_flags);
		if (cnt) {
			atomic_dec(&fctx->ioctl_waiters);
			*out_cnt = cnt;
			return 0;
		}

		if (infinite) {
			wret = wait_event_interruptible(fctx->wait_queue,
							atomic64_read(&fctx->comp_seq) != last_seq);
			if (wret == -ERESTARTSYS) {
				atomic_dec(&fctx->ioctl_waiters);
				return -ERESTARTSYS;
			}
		} else {
			ktime_t rem = ktime_sub(deadline, ktime_get());

			if (ktime_to_ns(rem) <= 0) {
				atomic_dec(&fctx->ioctl_waiters);
				return -ETIMEDOUT;
			}
			wret = wait_event_interruptible_hrtimeout(
				fctx->wait_queue,
				atomic64_read(&fctx->comp_seq) != last_seq,
				rem);
			if (wret == -ERESTARTSYS) {
				atomic_dec(&fctx->ioctl_waiters);
				return -ERESTARTSYS;
			}
			if (wret == -ETIME) {
				/* One final check in case completion raced timer expiry. */
				spin_lock_irqsave(&manager->lock, lock_flags);
				cnt = aipu_harvest_jobs_locked(manager, filp, fctx, job_id,
							       target_kseq, of_this_thread,
							       max_cnt, status, done_jobs, NULL);
				spin_unlock_irqrestore(&manager->lock, lock_flags);
				atomic_dec(&fctx->ioctl_waiters);
				if (cnt) {
					*out_cnt = cnt;
					return 0;
				}
				return -ETIMEDOUT;
			}
		}
	}
}

int aipu_job_manager_wait_status(struct aipu_job_manager *manager,
				 struct aipu_wait_status *req,
				 struct aipu_wait_status __user *ureq,
				 struct file *filp)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);
	struct aipu_job_status_desc local_status[AIPU_INLINE_STATUS_COUNT];
	struct aipu_job *local_jobs[AIPU_INLINE_STATUS_COUNT];
	struct aipu_job_status_desc *status = local_status;
	struct aipu_job **done_jobs = local_jobs;
	u32 alloc_cnt, completed = 0;
	int ret;

	if (unlikely(!manager || !req || !ureq || !fctx))
		return -EINVAL;
	if (req->reserved || (req->flags & ~AIPU_WAIT_FLAG_VALID_MASK))
		return -EINVAL;
	if (!req->max_count || !req->statuses)
		return -EINVAL;

	if (req->job_id) {
		alloc_cnt = 1;
	} else {
		int ready = atomic_read_acquire(&fctx->ready_jobs);

		alloc_cnt = min_t(u32, req->max_count,
				  max_t(u32, ready > 0 ? (u32)ready : 0U,
					AIPU_INLINE_STATUS_COUNT));
		alloc_cnt = min_t(u32, alloc_cnt, AIPU_MAX_STATUS_BATCH);
	}

	if (alloc_cnt > AIPU_INLINE_STATUS_COUNT) {
		status = kcalloc(alloc_cnt, sizeof(*status), GFP_KERNEL);
		if (!status)
			return -ENOMEM;
		done_jobs = kcalloc(alloc_cnt, sizeof(*done_jobs), GFP_KERNEL);
		if (!done_jobs) {
			kfree(status);
			return -ENOMEM;
		}
	}

	ret = aipu_wait_and_harvest(manager, filp, fctx, req->job_id, 0,
				    (req->flags & AIPU_WAIT_FLAG_OF_THIS_THREAD) != 0,
				    req->timeout_ns, req->flags, alloc_cnt,
				    status, done_jobs, &completed);
	if (ret)
		goto out;

	req->completed_count = completed;

	if (copy_to_user((struct aipu_job_status_desc __user *)(uintptr_t)req->statuses,
			 status, completed * sizeof(*status))) {
		aipu_rollback_harvested_jobs(manager, done_jobs, completed, false);
		ret = -EFAULT;
		goto out;
	}

	if (copy_to_user(ureq, req, sizeof(*req))) {
		aipu_rollback_harvested_jobs(manager, done_jobs, completed, false);
		ret = -EFAULT;
		goto out;
	}

	aipu_release_harvested_jobs(manager, done_jobs, completed);

out:
	if (status != local_status)
		kfree(status);
	if (done_jobs != local_jobs)
		kfree(done_jobs);
	return ret;
}

static int dispatch_job_now_locked(struct aipu_job_manager *manager, struct aipu_job *kern_job)
{
	int ret = 0;

	if (unlikely(manager->irq_disabled || atomic_read(&manager->is_suspend)))
		return -ENODEV;

	kern_job->sched_time = ktime_get();
	if (!kern_job->tracked) {
		kern_job->state = AIPU_JOB_STATE_PENDING;
		job_track_add_locked(manager, kern_job);
	} else {
		job_track_state_locked(manager, kern_job, AIPU_JOB_STATE_PENDING);
	}

	if (kern_job->desc.aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3) {
		ret = schedule_v3_job_no_lock(manager, kern_job);
		if (!ret)
			job_track_state_locked(manager, kern_job, AIPU_JOB_STATE_RUNNING);
	} else {
		if (kern_job->desc.exec_flag & AIPU_JOB_EXEC_FLAG_SRAM_MUTEX) {
			if (manager->exec_flag & AIPU_JOB_EXEC_FLAG_SRAM_MUTEX)
				return 0;
			manager->exec_flag |= AIPU_JOB_EXEC_FLAG_SRAM_MUTEX;
		}
		kern_job->core_id = get_available_core_no_lock(manager, kern_job);
		if (kern_job->core_id >= 0)
			reserve_core_for_job_no_lock(manager, kern_job, 1);
	}

	return ret;
}

int aipu_job_manager_submit_wait(struct aipu_job_manager *manager,
				 struct aipu_submit_wait *req,
				 struct aipu_submit_wait __user *ureq,
				 struct file *filp)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);
	struct aipu_job *kern_job = NULL;
	struct aipu_job *done_job = NULL;
	struct aipu_job_status_desc st;
	unsigned long flags;
	u64 target_kseq;
	u32 completed = 0;
	int ret;

	if (unlikely(!manager || !req || !ureq || !fctx))
		return -EINVAL;
	if (req->reserved || (req->flags & ~AIPU_WAIT_FLAG_BUSY_POLL))
		return -EINVAL;
	if (req->job.is_defer_run)
		return -EINVAL;

	ret = aipu_validate_and_prep_user_job(manager, &req->job, filp);
	if (ret)
		return ret;

	kern_job = aipu_alloc_job_for_filp(manager, &req->job, filp, true);
	if (IS_ERR(kern_job))
		return PTR_ERR(kern_job);

	kern_job->private_wait = true;
	target_kseq = kern_job->kseq;

	down_read(&manager->mm->dma_res_sem);

	if (req->job.aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3) {
		ret = aipu_pin_job_tcbs(manager, kern_job, filp);
		if (ret) {
			up_read(&manager->mm->dma_res_sem);
			release_aipu_job(manager, kern_job);
			return ret;
		}
		ret = aipu_mm_hold_tcb_buf_alloc(manager->mm, kern_job);
		if (ret) {
			dev_err(manager->dev, "malloc placeholder tcb failed (%d).\n", ret);
			up_read(&manager->mm->dma_res_sem);
			release_aipu_job(manager, kern_job);
			return (ret == -EINVAL || ret == -EBUSY) ? ret : -ENOMEM;
		}
	}

	spin_lock_irqsave(&manager->lock, flags);
	ret = dispatch_job_now_locked(manager, kern_job);
	if (ret) {
		job_track_del_locked(manager, kern_job);
		unlink_job_hold_tcb_no_lock(manager, kern_job, manager->dev);
		spin_unlock_irqrestore(&manager->lock, flags);
		up_read(&manager->mm->dma_res_sem);
		aipu_maybe_schedule_deferred_reclaim(manager);
		release_aipu_job(manager, kern_job);
		return ret;
	}
	/* Retain a caller ref across wait so timeout/interrupt clears private_wait in O(1). */
	aipu_job_get(kern_job);
	spin_unlock_irqrestore(&manager->lock, flags);
	up_read(&manager->mm->dma_res_sem);

	aipu_job_manager_arm_deadline(manager, false);

	ret = aipu_wait_and_harvest(manager, filp, fctx, 0, target_kseq, false,
				    req->timeout_ns, req->flags, 1,
				    &st, &done_job, &completed);
	if (ret) {
		/* Preserve the job so callers can harvest it via QUERY_STATUS or WAIT_STATUS. */
		bool wake_needed = false;

		spin_lock_irqsave(&manager->lock, flags);
		if (kern_job->tracked || kern_job->in_ready_list) {
			job_track_set_private_wait_locked(manager, kern_job, false);
			if (kern_job->in_ready_list) {
				atomic64_inc(&fctx->comp_seq);
				wake_needed = true;
			}
		}
		spin_unlock_irqrestore(&manager->lock, flags);
		if (wake_needed)
			wake_up_interruptible(&fctx->wait_queue);
		aipu_job_put(kern_job);
		/*
		 * Never return -ERESTARTSYS after submission has committed:
		 * SA_RESTART would re-invoke SUBMIT_WAIT and double-submit.
		 */
		if (ret == -ERESTARTSYS)
			ret = -EINTR;
		return ret;
	}

	aipu_job_put(kern_job);
	req->status = st;
	if (copy_to_user(ureq, req, sizeof(*req))) {
		aipu_rollback_harvested_jobs(manager, &done_job, 1, true);
		return -EFAULT;
	}

	aipu_release_harvested_jobs(manager, &done_job, 1);
	return 0;
}

#ifdef CONFIG_SYNC_FILE
static void aipu_fence_dispatch_work(struct work_struct *work)
{
	struct aipu_job *job = container_of(work, struct aipu_job, fence_work);
	struct aipu_job_manager *manager = job->manager;
	struct aipu_priv *aipu = (struct aipu_priv *)manager->priv;
	struct aipu_wake_batch wake_batch;
	LIST_HEAD(fence_list);
	unsigned long flags;
	bool arm_deadline = false;
	bool need_orphan_reap = false;
	int in_status = 1;
	int ret = 0;

	aipu_wake_batch_init(&wake_batch);

	spin_lock_irqsave(&manager->lock, flags);
	if (!job->tracked) {
		/*
		 * Input fence fired before submit_fence published this job onto
		 * scheduled_head: signal handoff to submit_fence.
		 */
		if (job->state == AIPU_JOB_STATE_FENCE_WAIT)
			job->in_fence_fired = true;
		spin_unlock_irqrestore(&manager->lock, flags);
		aipu_job_put(job);
		return;
	}
	if (job->state != AIPU_JOB_STATE_FENCE_WAIT) {
		spin_unlock_irqrestore(&manager->lock, flags);
		aipu_job_put(job);
		return;
	}

	in_status = job->in_fence ? dma_fence_get_status(job->in_fence) : 1;
	if (in_status < 0 || manager->irq_disabled || atomic_read(&manager->is_suspend)) {
		u32 pid = job_part_id(manager, job);

		job->fence_err = in_status < 0 ? in_status : -ENODEV;
		job_track_state_locked(manager, job, AIPU_JOB_STATE_EXCEP);
		while (retire_done_jobs_no_lock(manager, &manager->partitions[pid],
						&wake_batch, &fence_list,
						&need_orphan_reap)) {
			spin_unlock_irqrestore(&manager->lock, flags);
			aipu_flush_wake_batch(&wake_batch);
			aipu_flush_fence_list(&fence_list);
			spin_lock_irqsave(&manager->lock, flags);
		}
		spin_unlock_irqrestore(&manager->lock, flags);
		aipu_flush_wake_batch(&wake_batch);
		aipu_flush_fence_list(&fence_list);
		aipu_maybe_schedule_deferred_reclaim(manager);
		if (need_orphan_reap && aipu)
			schedule_work(&aipu->orphan_reap_work);
		aipu_job_put(job);
		return;
	}

	ret = dispatch_job_now_locked(manager, job);
	if (ret) {
		u32 pid = job_part_id(manager, job);

		job->fence_err = ret;
		job_track_state_locked(manager, job, AIPU_JOB_STATE_EXCEP);
		while (retire_done_jobs_no_lock(manager, &manager->partitions[pid],
						&wake_batch, &fence_list,
						&need_orphan_reap)) {
			spin_unlock_irqrestore(&manager->lock, flags);
			aipu_flush_wake_batch(&wake_batch);
			aipu_flush_fence_list(&fence_list);
			spin_lock_irqsave(&manager->lock, flags);
		}
	} else {
		arm_deadline = true;
	}
	spin_unlock_irqrestore(&manager->lock, flags);

	aipu_flush_wake_batch(&wake_batch);
	aipu_flush_fence_list(&fence_list);
	aipu_maybe_schedule_deferred_reclaim(manager);
	if (need_orphan_reap && aipu)
		schedule_work(&aipu->orphan_reap_work);
	if (arm_deadline)
		aipu_job_manager_arm_deadline(manager, false);

	/* Drop the kref owned by in_fence_cb / fence_work. */
	aipu_job_put(job);
}

static void aipu_in_fence_cb(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct aipu_job *job = container_of(cb, struct aipu_job, in_fence_cb);
	struct aipu_priv *aipu = (struct aipu_priv *)job->manager->priv;

	queue_work(aipu->fence_wq, &job->fence_work);
}

int aipu_job_manager_submit_fence(struct aipu_job_manager *manager,
				  struct aipu_submit_fence *req,
				  struct aipu_submit_fence __user *ureq,
				  struct file *filp)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);
	struct aipu_priv *aipu;
	struct dma_fence *in_fence = NULL;
	struct aipu_dma_fence *out_fence = NULL;
	struct sync_file *sync_file = NULL;
	struct aipu_job *kern_job = NULL;
	struct aipu_wake_batch wake_batch;
	LIST_HEAD(fence_list);
	unsigned long flags;
	bool want_out_fence;
	bool dma_sem_held = false;
	bool wrote_out_fd = false;
	bool arm_deadline = false;
	bool need_orphan_reap = false;
	int out_fd = -1;
	int ret;

	BUILD_BUG_ON(offsetof(struct aipu_dma_fence, base) != 0);

	if (unlikely(!manager || !req || !ureq || !fctx))
		return -EINVAL;
	if (req->reserved || (req->flags & ~AIPU_SUBMIT_FENCE_FLAG_VALID_MASK))
		return -EINVAL;
	if (req->job.is_defer_run)
		return -EINVAL;

	aipu = (struct aipu_priv *)manager->priv;

	ret = aipu_validate_and_prep_user_job(manager, &req->job, filp);
	if (ret)
		return ret;

	if (req->in_fence_fd >= 0) {
		int in_status;

		in_fence = sync_file_get_fence(req->in_fence_fd);
		if (!in_fence)
			return -EINVAL;
		in_status = dma_fence_get_status(in_fence);
		if (in_status != 0) {
			dma_fence_put(in_fence);
			in_fence = NULL;
			if (in_status < 0)
				return in_status;
		}
	}

	kern_job = aipu_alloc_job_for_filp(manager, &req->job, filp, false);
	if (IS_ERR(kern_job)) {
		ret = PTR_ERR(kern_job);
		kern_job = NULL;
		goto err_put_in_fence;
	}

	want_out_fence = !(req->flags & AIPU_SUBMIT_FENCE_FLAG_NO_OUT_FENCE);
	if (want_out_fence) {
		out_fd = get_unused_fd_flags(O_CLOEXEC);
		if (out_fd < 0) {
			ret = out_fd;
			goto err_release_job;
		}

		if (!try_module_get(THIS_MODULE)) {
			ret = -ENODEV;
			goto err_put_fd;
		}

		out_fence = kzalloc(sizeof(*out_fence), GFP_KERNEL);
		if (!out_fence) {
			module_put(THIS_MODULE);
			ret = -ENOMEM;
			goto err_put_fd;
		}

		/*
		 * Embed a per-fence spinlock and allocate an independent fence
		 * context per job so out-of-order completions never violate the
		 * per-context ordering contract, and pin THIS_MODULE until
		 * aipu_dma_fence_release() completes.
		 */
		spin_lock_init(&out_fence->lock);
		out_fence->module_pinned = true;
		dma_fence_init(&out_fence->base, &aipu_dma_fence_ops,
			       &out_fence->lock, dma_fence_context_alloc(1), 1);
		INIT_LIST_HEAD(&out_fence->signal_node);

		sync_file = sync_file_create(&out_fence->base);
		if (!sync_file) {
			ret = -ENOMEM;
			goto err_put_out_fence;
		}
	}

	/*
	 * Copy out_fence_fd to userspace before acquiring dma_res_sem and
	 * committing submission. Callers must treat out_fence_fd as valid ONLY
	 * on return 0; on post-copy failure we also best-effort reset it to -1.
	 */
	if (put_user(out_fd, &ureq->out_fence_fd)) {
		ret = -EFAULT;
		goto err_put_sync_file;
	}
	wrote_out_fd = true;

	INIT_WORK(&kern_job->fence_work, aipu_fence_dispatch_work);
	kern_job->out_fence = out_fence;
	out_fence = NULL; /* ownership of initial ref transferred to kern_job */
	kern_job->in_fence = in_fence;
	in_fence = NULL;  /* ownership transferred to kern_job */

	down_read(&manager->mm->dma_res_sem);
	dma_sem_held = true;

	if (req->job.aipu_version == AIPU_ISA_VERSION_ZHOUYI_V3) {
		ret = aipu_pin_job_tcbs(manager, kern_job, filp);
		if (ret)
			goto err_put_sync_file_and_job;
		ret = aipu_mm_hold_tcb_buf_alloc(manager->mm, kern_job);
		if (ret) {
			dev_err(manager->dev, "malloc placeholder tcb failed (%d).\n", ret);
			ret = (ret == -EINVAL || ret == -EBUSY) ? ret : -ENOMEM;
			goto err_put_sync_file_and_job;
		}
	}

	if (kern_job->in_fence) {
		struct dma_fence *wait_fence = kern_job->in_fence;
		bool immediate_dispatch = false;
		int cb_ret;

		/*
		 * Register the input-fence callback with its own kref BEFORE
		 * publishing kern_job onto scheduled_head so no concurrent
		 * teardown or IRQ path can ever observe an unarmed FENCE_WAIT job.
		 */
		kern_job->state = AIPU_JOB_STATE_FENCE_WAIT;
		kern_job->sched_time = ktime_get();
		aipu_job_get(kern_job);
		atomic_set(&kern_job->fence_cb_armed, 1);

		cb_ret = dma_fence_add_callback(wait_fence, &kern_job->in_fence_cb,
						aipu_in_fence_cb);
		if (cb_ret == 0) {
			spin_lock_irqsave(&manager->lock, flags);
			if (unlikely(manager->irq_disabled || atomic_read(&manager->is_suspend))) {
				unlink_job_hold_tcb_no_lock(manager, kern_job, manager->dev);
				spin_unlock_irqrestore(&manager->lock, flags);
				ret = -ENODEV;
				goto err_put_sync_file_and_job;
			}
			if (!kern_job->in_fence_fired) {
				job_track_add_locked(manager, kern_job);
				spin_unlock_irqrestore(&manager->lock, flags);
				up_read(&manager->mm->dma_res_sem);
				dma_sem_held = false;
				aipu_job_manager_arm_deadline(manager, true);
				if (sync_file)
					fd_install(out_fd, sync_file->file);
				return 0;
			}
			/* Callback & fence_work already ran before publish; dispatch now. */
			atomic_set(&kern_job->fence_cb_armed, 0);
			immediate_dispatch = true;
			spin_unlock_irqrestore(&manager->lock, flags);
		} else {
			/* Callback was never registered; drop the unused callback kref. */
			atomic_set(&kern_job->fence_cb_armed, 0);
			aipu_job_put(kern_job);
			if (cb_ret != -ENOENT) {
				ret = cb_ret;
				goto err_unlink_hold_and_sync;
			}
			immediate_dispatch = true;
		}

		if (immediate_dispatch) {
			int in_status = dma_fence_get_status(wait_fence);

			aipu_wake_batch_init(&wake_batch);
			spin_lock_irqsave(&manager->lock, flags);
			if (unlikely(manager->irq_disabled || atomic_read(&manager->is_suspend))) {
				unlink_job_hold_tcb_no_lock(manager, kern_job, manager->dev);
				spin_unlock_irqrestore(&manager->lock, flags);
				ret = -ENODEV;
				goto err_put_sync_file_and_job;
			}
			if (in_status < 0) {
				u32 pid = job_part_id(manager, kern_job);

				kern_job->fence_err = in_status;
				kern_job->state = AIPU_JOB_STATE_EXCEP;
				job_track_add_locked(manager, kern_job);
				while (retire_done_jobs_no_lock(manager, &manager->partitions[pid],
								&wake_batch, &fence_list,
								&need_orphan_reap)) {
					spin_unlock_irqrestore(&manager->lock, flags);
					aipu_flush_wake_batch(&wake_batch);
					aipu_flush_fence_list(&fence_list);
					spin_lock_irqsave(&manager->lock, flags);
				}
				spin_unlock_irqrestore(&manager->lock, flags);
				up_read(&manager->mm->dma_res_sem);
				dma_sem_held = false;
				aipu_flush_wake_batch(&wake_batch);
				aipu_flush_fence_list(&fence_list);
				aipu_maybe_schedule_deferred_reclaim(manager);
				if (need_orphan_reap && aipu)
					schedule_work(&aipu->orphan_reap_work);
				if (sync_file)
					fd_install(out_fd, sync_file->file);
				return 0;
			}
			ret = dispatch_job_now_locked(manager, kern_job);
			if (ret) {
				job_track_del_locked(manager, kern_job);
				unlink_job_hold_tcb_no_lock(manager, kern_job, manager->dev);
				spin_unlock_irqrestore(&manager->lock, flags);
				goto err_put_sync_file_and_job;
			}
			arm_deadline = true;
			spin_unlock_irqrestore(&manager->lock, flags);
		}
	} else {
		spin_lock_irqsave(&manager->lock, flags);
		ret = dispatch_job_now_locked(manager, kern_job);
		if (ret) {
			job_track_del_locked(manager, kern_job);
			unlink_job_hold_tcb_no_lock(manager, kern_job, manager->dev);
			spin_unlock_irqrestore(&manager->lock, flags);
			goto err_put_sync_file_and_job;
		}
		arm_deadline = true;
		spin_unlock_irqrestore(&manager->lock, flags);
	}

	up_read(&manager->mm->dma_res_sem);
	dma_sem_held = false;

	if (arm_deadline)
		aipu_job_manager_arm_deadline(manager, false);

	if (sync_file)
		fd_install(out_fd, sync_file->file);

	return 0;

err_unlink_hold_and_sync:
	spin_lock_irqsave(&manager->lock, flags);
	unlink_job_hold_tcb_no_lock(manager, kern_job, manager->dev);
	spin_unlock_irqrestore(&manager->lock, flags);
err_put_sync_file_and_job:
	if (dma_sem_held) {
		up_read(&manager->mm->dma_res_sem);
		dma_sem_held = false;
	}
	aipu_maybe_schedule_deferred_reclaim(manager);
	if (kern_job) {
		release_aipu_job(manager, kern_job);
		kern_job = NULL;
	}
err_put_sync_file:
	if (sync_file)
		fput(sync_file->file);
err_put_out_fence:
	if (out_fence)
		dma_fence_put(&out_fence->base);
err_put_fd:
	if (out_fd >= 0)
		put_unused_fd(out_fd);
err_release_job:
	if (kern_job)
		release_aipu_job(manager, kern_job);
err_put_in_fence:
	if (in_fence)
		dma_fence_put(in_fence);
	if (wrote_out_fd)
		(void)put_user(-1, &ureq->out_fence_fd);
	return ret;
}
#else
int aipu_job_manager_submit_fence(struct aipu_job_manager *manager,
				  struct aipu_submit_fence *req,
				  struct aipu_submit_fence __user *ureq,
				  struct file *filp)
{
	return -EOPNOTSUPP;
}
#endif

/**
 * @aipu_job_manager_has_end_job() - check if a user thread has end job(s) to query
 * @manager:    pointer to the struct job_manager initialized in init_aipu_job_manager()
 * @filp:       file struct pointer
 * @wait:       wait table struct from kernel
 * @uthread_id: thread ID
 *
 * Return: true if there is/are AIPU job(s) done and false otherwise.
 */
bool aipu_job_manager_has_end_job(struct aipu_job_manager *manager, struct file *filp,
				  struct poll_table_struct *wait, int uthread_id)
{
	struct aipu_file_ctx *fctx = aipu_file_ctx_from_filp(filp);
	bool ret = false;
	struct aipu_job *curr = NULL;
	struct aipu_thread_wait_queue *wq = NULL;
	unsigned long flags;

	if (unlikely(!manager || !filp))
		return false;

	/* O(1) lock-free file-scoped wait queue registration. */
	if (fctx)
		poll_wait(filp, &fctx->wait_queue, wait);

	/* Legacy PID-scoped queues: only inspect global list when legacy queues exist. */
	if (atomic_read(&manager->legacy_wq_cnt) > 0) {
		mutex_lock(&manager->wq_lock);
		list_for_each_entry(wq, &manager->wait_queue_head->node, node) {
			if (wq->ref_cnt &&
			    (wq->uthread_id == uthread_id || wq->filp == filp)) {
				poll_wait(filp, &wq->p_wait, wait);
				break;
			}
		}
		mutex_unlock(&manager->wq_lock);
	}

	if (fctx && !atomic_read_acquire(&fctx->ready_jobs))
		return false;

	if (!fctx)
		return false;

	spin_lock_irqsave(&manager->lock, flags);
	list_for_each_entry(curr, &fctx->ready_list, node) {
		if (curr->filp == filp &&
		    !curr->private_wait &&
		    (curr->desc.enable_poll_opt || curr->uthread_id == uthread_id)) {
			ret = true;
			break;
		}
	}
	spin_unlock_irqrestore(&manager->lock, flags);

	return ret;
}

int aipu_job_manager_get_hw_status(struct aipu_job_manager *manager, struct aipu_hw_status *hw)
{
	unsigned long flags;

	if (!manager || !hw)
		return -EINVAL;

	memset(hw, 0, sizeof(*hw));
	spin_lock_irqsave(&manager->lock, flags);
	hw->status = manager->active_jobs ? AIPU_STATUS_BUSY : AIPU_STATUS_IDLE;
	spin_unlock_irqrestore(&manager->lock, flags);

	return 0;
}
int aipu_job_manager_get_running_job_thread(struct aipu_job_manager *manager,
						struct aipu_running_job_query *query)
{
	unsigned long flags;
	struct aipu_job *curr = NULL;
	unsigned int core_i = 0;
	unsigned int max_cnt = 0;

	if (!manager || !query)
		return -EINVAL;

	memset(query->thread_id, 0, sizeof(query->thread_id));
	if (manager->version < AIPU_ISA_VERSION_ZHOUYI_V3)
		return 0;

	/*
	 * this read replaces an unsynchronised ~600-byte struct
	 * copy (two mutexes included, owner/waiter state and all); the loop
	 * bound is capped by the UAPI array so a core-count bump can never
	 * write past the caller's thread_id[] (the old bound also wrote
	 * core_cnt + 1 entries).
	 */
	max_cnt = min_t(unsigned int, manager->partitions[0].clusters[0].core_cnt,
			ARRAY_SIZE(query->thread_id));
	spin_lock_irqsave(&manager->lock, flags);
	list_for_each_entry(curr, &manager->scheduled_head->node, node) {
		if (curr->state == AIPU_JOB_STATE_RUNNING) {
			if (core_i == max_cnt)
				break;
			query->thread_id[core_i] = curr->uthread_id;
			core_i++;
		}
	}
	spin_unlock_irqrestore(&manager->lock, flags);
	return 0;
}

int aipu_job_manager_disable_tick_counter(struct aipu_job_manager *manager)
{
	struct aipu_priv *aipu;
	unsigned long flags;

	if (!manager)
		return -EINVAL;

	if (manager->version < AIPU_ISA_VERSION_ZHOUYI_V3)
		return 0;

	aipu = (struct aipu_priv *)manager->priv;

	mutex_lock(&manager->tick_lock);
	spin_lock_irqsave(&manager->lock, flags);
	if (atomic_read(&manager->tick_counter) > 0 &&
	    atomic_dec_and_test(&manager->tick_counter)) {
		if (!atomic_read(&manager->is_suspend) &&
		    aipu && atomic_read(&aipu->hw_powered) &&
		    manager->partitions && manager->partitions[0].ops &&
		    manager->partitions[0].ops->disable_tick_counter)
			manager->partitions[0].ops->disable_tick_counter(&manager->partitions[0]);
	}
	spin_unlock_irqrestore(&manager->lock, flags);
	mutex_unlock(&manager->tick_lock);

	return 0;
}

int aipu_job_manager_enable_tick_counter(struct aipu_job_manager *manager)
{
	struct aipu_priv *aipu;
	unsigned long flags;

	if (!manager)
		return -EINVAL;

	if (manager->version < AIPU_ISA_VERSION_ZHOUYI_V3)
		return 0;

	aipu = (struct aipu_priv *)manager->priv;

	mutex_lock(&manager->tick_lock);
	spin_lock_irqsave(&manager->lock, flags);
	if (atomic_inc_return(&manager->tick_counter) == 1) {
		if (!atomic_read(&manager->is_suspend) &&
		    aipu && atomic_read(&aipu->hw_powered) &&
		    manager->partitions && manager->partitions[0].ops &&
		    manager->partitions[0].ops->enable_tick_counter)
			manager->partitions[0].ops->enable_tick_counter(&manager->partitions[0]);
	}
	spin_unlock_irqrestore(&manager->lock, flags);
	mutex_unlock(&manager->tick_lock);

	return 0;
}

static int config_partition_clusters_no_lock(struct aipu_job_manager *manager,
					     struct aipu_partition *partition,
					     const struct aipu_config_clusters *cfg,
					     u32 *total_en_out)
{
	u32 cluster_cnt = min_t(u32, partition->cluster_cnt, ARRAY_SIZE(cfg->clusters));
	u32 total_en = 0;
	u32 idx;
	int ret;

	for (idx = 0; idx < cluster_cnt; idx++) {
		u32 en_count = cfg->clusters[idx].en_core_cnt;
		u32 max_en = partition->clusters[idx].max_en_core_cnt ?
			     partition->clusters[idx].max_en_core_cnt :
			     partition->clusters[idx].core_cnt;

		if (en_count > max_en) {
			dev_err(manager->dev, "invalid enable core count: %u (> max count %u)",
				en_count, max_en);
			return -EINVAL;
		}
	}

	/*
	 * Destroy the partition's command pool FIRST and propagate any failure
	 * before altering cluster enable counts.
	 */
	if (manager->pools && partition->id < (u32)manager->partition_cnt) {
		manager->pools[partition->id].retained = false;
		manager->pools[partition->id].retain_expire_at = ns_to_ktime(0);
		manager->pools[partition->id].retain_gen++;
	}
	ret = aipu_job_manager_destroy_command_pool_no_lock(manager, partition);
	if (ret) {
		dev_err(manager->dev,
			"partition #%u: command pool destroy failed (%d) during cluster config\n",
			partition->id, ret);
		aipu_restore_pool_cleanup_no_lock(manager, partition, false);
		return ret;
	}

	for (idx = 0; idx < cluster_cnt; idx++) {
		u32 en_count = cfg->clusters[idx].en_core_cnt;

		partition->ops->enable_core_cnt(partition, idx, en_count);
		total_en += en_count;
	}

	if (total_en_out)
		*total_en_out = total_en;
	return 0;
}

int aipu_job_manager_config_clusters(struct aipu_job_manager *manager,
				     struct aipu_config_clusters *cfg)
{
	int ret = 0;
	unsigned long flags;
	struct aipu_partition *partition = NULL;
	u32 total_en = 0;

	if (!manager || !cfg)
		return -EINVAL;

	if (manager->version < AIPU_ISA_VERSION_ZHOUYI_V3)
		return 0;

	if (!manager->partitions)
		return -ENODEV;

	partition = &manager->partitions[0];

	spin_lock_irqsave(&manager->lock, flags);
	if (manager->active_jobs) {
		ret = -EBUSY;
		dev_err(manager->dev, "config clusters failed: aipu is busy now");
		goto unlock;
	}

	ret = config_partition_clusters_no_lock(manager, partition, cfg, &total_en);
	if (!ret)
		atomic_set(&manager->is_suspend, total_en == 0);

unlock:
	spin_unlock_irqrestore(&manager->lock, flags);
	return ret;
}

int aipu_job_manager_suspend(struct aipu_job_manager *manager)
{
	struct aipu_priv *aipu;
	struct aipu_config_clusters cfg;
	unsigned long flags;
	int p, ret = 0;

	if (!manager)
		return -EINVAL;

	aipu = (struct aipu_priv *)manager->priv;

	/*
	 * 1. Under manager->lock while MMIO is still powered: verify idle,
	 *    block new submissions and every IRQ/retention re-enable path,
	 *    destroy command pools FIRST (propagating any failure and restoring
	 *    coherent powered state), disable clusters, mask hardware IRQs with
	 *    readback, then close the hw_powered gate.
	 */
	spin_lock_irqsave(&manager->lock, flags);
	if (manager->active_jobs || !list_empty(&manager->orphan_done_list)) {
		spin_unlock_irqrestore(&manager->lock, flags);
		return -EBUSY;
	}
	atomic_set(&manager->is_suspend, 1);
	manager->irq_disabled = true;
	manager->retain_stopped = true;

	if (manager->version >= AIPU_ISA_VERSION_ZHOUYI_V3 && manager->partitions) {
		for (p = 0; p < manager->partition_cnt; p++) {
			struct aipu_partition *partition = &manager->partitions[p];

			if (manager->pools) {
				manager->pools[p].retained = false;
				manager->pools[p].retain_expire_at = ns_to_ktime(0);
				manager->pools[p].retain_gen++;
			}
			ret = aipu_job_manager_destroy_command_pool_no_lock(manager, partition);
			if (ret) {
				dev_err(manager->dev,
					"suspend: partition #%d pool destroy failed (%d)\n",
					p, ret);
				break;
			}
		}

		if (ret) {
			/* Restore coherent powered, interrupt-enabled, and pool-cleanup state on failure. */
			manager->irq_disabled = false;
			manager->retain_stopped = false;
			atomic_set(&manager->is_suspend, 0);
			for (p = 0; p < manager->partition_cnt; p++) {
				struct aipu_partition *partition = &manager->partitions[p];
				bool tec = manager->pools ? manager->pools[p].tec_intr_en : false;

				if (partition->ops && partition->ops->enable_interrupt)
					partition->ops->enable_interrupt(partition, tec);
				if (manager->pools && manager->pools[p].created &&
				    (!manager->part_counts || !manager->part_counts[p].running))
					aipu_restore_pool_cleanup_no_lock(manager, partition, false);
			}
			spin_unlock_irqrestore(&manager->lock, flags);
			return ret;
		}

		memset(&cfg, 0, sizeof(cfg));
		for (p = 0; p < manager->partition_cnt; p++) {
			struct aipu_partition *partition = &manager->partitions[p];
			u32 cluster_cnt = min_t(u32, partition->cluster_cnt,
						ARRAY_SIZE(cfg.clusters));
			u32 idx;

			for (idx = 0; idx < cluster_cnt; idx++)
				partition->ops->enable_core_cnt(partition, idx, 0);
		}

		for (p = 0; p < manager->partition_cnt; p++) {
			struct aipu_partition *partition = &manager->partitions[p];

			if (partition->ops && partition->ops->disable_interrupt) {
				ret = partition->ops->disable_interrupt(partition);
				if (ret) {
					dev_err(manager->dev,
						"suspend: partition #%d IRQ disable verification failed (%d)\n",
						p, ret);
					break;
				}
			}
		}

		if (ret) {
			/* Reopen software gates BEFORE re-enabling hardware interrupts. */
			manager->irq_disabled = false;
			manager->retain_stopped = false;
			atomic_set(&manager->is_suspend, 0);
			/* Restore cluster core counts and interrupt enable state coherently. */
			for (p = 0; p < manager->partition_cnt; p++) {
				struct aipu_partition *partition = &manager->partitions[p];
				u32 cluster_cnt = min_t(u32, partition->cluster_cnt,
							ARRAY_SIZE(cfg.clusters));
				u32 idx;
				bool tec = manager->pools ? manager->pools[p].tec_intr_en : false;

				for (idx = 0; idx < cluster_cnt; idx++) {
					u32 max_en = partition->clusters[idx].max_en_core_cnt ?
						     partition->clusters[idx].max_en_core_cnt :
						     partition->clusters[idx].core_cnt;

					partition->ops->enable_core_cnt(partition, idx, max_en);
				}
				if (partition->ops && partition->ops->enable_interrupt)
					partition->ops->enable_interrupt(partition, tec);
			}
			spin_unlock_irqrestore(&manager->lock, flags);
			return ret;
		}
	}

	if (aipu)
		atomic_set_release(&aipu->hw_powered, 0);
	spin_unlock_irqrestore(&manager->lock, flags);

	/*
	 * 2. Outside manager->lock: synchronize any in-flight hard IRQ, then
	 *    drain every worker in strict producer -> consumer order and issue
	 *    a final retention-timer cancellation after all producers stop.
	 */
	if (aipu) {
		aipu_irq_synchronize(aipu->irq_obj);
		if (aipu->fence_wq)
			flush_workqueue(aipu->fence_wq);
		cancel_delayed_work_sync(&aipu->recovery_work);
		cancel_delayed_work_sync(&aipu->job_deadline_work);
		aipu_irq_flush_workqueue(aipu->irq_obj);
		hrtimer_cancel(&aipu->pool_retain_timer);
		cancel_work_sync(&aipu->pool_retain_work);
		hrtimer_cancel(&aipu->pool_retain_timer);
		flush_work(&aipu->orphan_reap_work);
	}

	/*
	 * 3. Re-verify final hardware interrupt masks after all handlers/workers
	 *    have drained, right before the SoC layer removes power domains.
	 */
	if (manager->version >= AIPU_ISA_VERSION_ZHOUYI_V3 && manager->partitions) {
		spin_lock_irqsave(&manager->lock, flags);
		for (p = 0; p < manager->partition_cnt; p++) {
			struct aipu_partition *partition = &manager->partitions[p];

			if (partition->ops && partition->ops->disable_interrupt) {
				ret = partition->ops->disable_interrupt(partition);
				if (ret) {
					dev_err(manager->dev,
						"suspend: partition #%d final IRQ mask verification failed (%d)\n",
						p, ret);
					break;
				}
			}
		}
		spin_unlock_irqrestore(&manager->lock, flags);
		if (ret) {
			aipu_job_manager_resume(manager);
			return ret;
		}
	}

	return 0;
}

int aipu_job_manager_resume(struct aipu_job_manager *manager)
{
	struct aipu_priv *aipu;
	struct aipu_config_clusters cfg;
	unsigned long flags;
	u32 total_en = 0;
	int p, ret = 0;

	if (!manager)
		return -EINVAL;

	aipu = (struct aipu_priv *)manager->priv;

	if (manager->version >= AIPU_ISA_VERSION_ZHOUYI_V3 && manager->partitions) {
		spin_lock_irqsave(&manager->lock, flags);
		for (p = 0; p < manager->partition_cnt; p++) {
			struct aipu_partition *partition = &manager->partitions[p];
			u32 cluster_cnt = min_t(u32, partition->cluster_cnt,
						ARRAY_SIZE(cfg.clusters));
			u32 idx, part_en = 0;

			memset(&cfg, 0, sizeof(cfg));
			for (idx = 0; idx < cluster_cnt; idx++)
				cfg.clusters[idx].en_core_cnt =
					partition->clusters[idx].max_en_core_cnt ?
					partition->clusters[idx].max_en_core_cnt :
					partition->clusters[idx].core_cnt;

			ret = config_partition_clusters_no_lock(manager, partition, &cfg, &part_en);
			if (ret) {
				spin_unlock_irqrestore(&manager->lock, flags);
				return ret;
			}
			total_en += part_en;
		}

		if (total_en > 0) {
			manager->irq_disabled = false;
			manager->retain_stopped = false;
			for (p = 0; p < manager->partition_cnt; p++) {
				struct aipu_partition *partition = &manager->partitions[p];
				bool tec = manager->pools ? manager->pools[p].tec_intr_en : false;

				if (partition->ops && partition->ops->enable_interrupt)
					partition->ops->enable_interrupt(partition, tec);
			}
			if (atomic_read(&manager->tick_counter) > 0 &&
			    manager->partitions[0].ops &&
			    manager->partitions[0].ops->enable_tick_counter)
				manager->partitions[0].ops->enable_tick_counter(
					&manager->partitions[0]);
		}

		/* Re-open the IRQ MMIO gate only after hardware registers are restored. */
		if (aipu)
			atomic_set_release(&aipu->hw_powered, total_en > 0 ? 1 : 0);
		atomic_set(&manager->is_suspend, total_en == 0);
		spin_unlock_irqrestore(&manager->lock, flags);
		return 0;
	}

	spin_lock_irqsave(&manager->lock, flags);
	manager->irq_disabled = false;
	manager->retain_stopped = false;
	if (aipu)
		atomic_set_release(&aipu->hw_powered, 1);
	atomic_set(&manager->is_suspend, 0);
	spin_unlock_irqrestore(&manager->lock, flags);
	return 0;
}

int aipu_job_manager_alloc_grid_id(struct aipu_job_manager *manager)
{
	u16 id = 0;

	if (!manager)
		return -EINVAL;

	/*
	 * grid IDs have no free path by design (UAPI: "do not
	 * need to free"), so the u16 counter must saturate, not wrap into
	 * IDs that may still be live -- an unprivileged tight loop reaches
	 * the wrap in under a second. Widening the ID is UAPI-frozen.
	 */
	mutex_lock(&manager->id_lock);
	if (manager->grid_id == U16_MAX) {
		mutex_unlock(&manager->id_lock);
		dev_warn_once(manager->dev, "grid IDs exhausted (u16, no free path)\n");
		return -ENOSPC;
	}
	id = manager->grid_id++;
	mutex_unlock(&manager->id_lock);

	return id;
}

int aipu_job_manager_alloc_exec_id(struct aipu_job_manager *manager, u64 *exec_id)
{
	if (!manager || !exec_id)
		return -EINVAL;

	mutex_lock(&manager->id_lock);
	*exec_id = manager->exec_id++;
	mutex_unlock(&manager->id_lock);

	return 0;
}

int aipu_job_manager_alloc_group_id(struct aipu_job_manager *manager,
				    struct aipu_id_desc *desc)
{
	int ret = 0;
	unsigned long id = 0;

	if (!manager || !desc || !manager->group_id_bmap)
		return -EINVAL;

	if (!desc->size || desc->size >= manager->group_id_num)
		return -EINVAL;

	mutex_lock(&manager->id_lock);
	id = bitmap_find_next_zero_area(manager->group_id_bmap, manager->group_id_num,
					0, desc->size, 0);
	if ((id + desc->size) < manager->group_id_num) {
		bitmap_set(manager->group_id_bmap, id, desc->size);
		desc->first_id = id;
	} else {
		desc->first_id = 0;
		ret = -EINVAL;
	}
	mutex_unlock(&manager->id_lock);

	return ret;
}

int aipu_job_manager_free_group_id(struct aipu_job_manager *manager,
				   struct aipu_id_desc *desc)
{
	if (!manager || !desc || !manager->group_id_bmap)
		return -EINVAL;

	if (desc->first_id >= manager->group_id_num ||
	    (desc->first_id + desc->size) >= manager->group_id_num)
		return -EINVAL;

	mutex_lock(&manager->id_lock);
	bitmap_clear(manager->group_id_bmap, desc->first_id, desc->size);
	mutex_unlock(&manager->id_lock);

	return 0;
}

int aipu_job_manager_alloc_sflag_id(struct aipu_job_manager *manager,
				    struct aipu_id_desc *desc)
{
	int ret = 0;
	unsigned long id = 0;

	if (!manager || !desc || !manager->sflag_id_bmap)
		return -EINVAL;

	if (!desc->size || desc->size >= manager->sflag_id_num)
		return -EINVAL;

	mutex_lock(&manager->id_lock);
	id = bitmap_find_next_zero_area(manager->sflag_id_bmap, manager->sflag_id_num,
					0, desc->size, 0);

	if ((id + desc->size) < manager->sflag_id_num) {
		bitmap_set(manager->sflag_id_bmap, id, desc->size);
		desc->first_id = id;
	} else {
		desc->first_id = 0;
		ret = -EINVAL;
	}
	mutex_unlock(&manager->id_lock);

	return ret;
}

int aipu_job_manager_free_sflag_id(struct aipu_job_manager *manager,
				   struct aipu_id_desc *desc)
{
	if (!manager || !desc || !manager->sflag_id_bmap)
		return -EINVAL;

	if (desc->first_id >= manager->sflag_id_num ||
	    (desc->first_id + desc->size) >= manager->sflag_id_num)
		return -EINVAL;

	mutex_lock(&manager->id_lock);
	bitmap_clear(manager->sflag_id_bmap, desc->first_id, desc->size);
	mutex_unlock(&manager->id_lock);

	return 0;
}
