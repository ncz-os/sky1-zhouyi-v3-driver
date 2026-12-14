/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#ifndef __AIPU_JOB_MANAGER_H__
#define __AIPU_JOB_MANAGER_H__

#include <linux/slab.h>
#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/rwsem.h>
#include <linux/wait.h>
#include <linux/poll.h>
#include <linux/kref.h>
#include <linux/dma-fence.h>
#include <linux/workqueue.h>
#include <armchina_aipu.h>
#include "aipu_partition.h"
#include "aipu_mm.h"

struct aipu_priv;
struct aipu_job_manager;
struct aipu_hold_tcb_buf;

#define AIPU_EXEC_ID (0x208ULL)
enum aipu_state_kern {
	AIPU_JOB_STATE_IDLE,
	AIPU_JOB_STATE_FENCE_WAIT,
	AIPU_JOB_STATE_PENDING,
	AIPU_JOB_STATE_DEFERRED,
	AIPU_JOB_STATE_RUNNING,
	AIPU_JOB_STATE_COREDUMPING, /* coredump signal received; hardware still active */
	AIPU_JOB_STATE_RECOVERING,  /* abort/reset pending; hardware quiescence not yet confirmed */
	AIPU_JOB_STATE_EXCEP,       /* exception (first terminal state) */
	AIPU_JOB_STATE_CORED,       /* coredump completed after confirmed quiescence */
	AIPU_JOB_STATE_SUCCESS
};

struct aipu_file_ctx {
	struct aipu_priv *aipu;
	struct file *filp;
	struct kref refcount;
	wait_queue_head_t wait_queue;
	spinlock_t tcb_lock;
	struct list_head active_tcb_ranges;
	struct list_head ready_list;
	struct list_head deferred_node;
	atomic_t active_jobs;
	atomic_t ready_jobs;
	atomic_t total_jobs;
	atomic_t ioctl_waiters;
	atomic_t orphan_jobs;
	atomic64_t comp_seq;
	atomic64_t dma_gen;
	bool orphan_module_pinned;
	bool orphan_dev_pinned;
};

static inline struct aipu_file_ctx *aipu_file_ctx_from_filp(struct file *filp)
{
	return filp ? (struct aipu_file_ctx *)filp->private_data : NULL;
}

static inline void aipu_file_ctx_get(struct aipu_file_ctx *fctx)
{
	if (fctx)
		kref_get(&fctx->refcount);
}

struct aipu_file_ctx *aipu_file_ctx_alloc(struct aipu_priv *aipu, struct file *filp);
void aipu_file_ctx_put(struct aipu_file_ctx *fctx);

/**
 * struct aipu_dma_fence - completion fence for SUBMIT_FENCE jobs
 * @base:          underlying dma_fence (must remain first for dma_fence_free())
 * @lock:          per-fence spinlock embedded in the fence object
 * @signal_node:   scratch list node used to signal outside manager->lock
 * @signal_err:    error code to record before signaling (0 for success)
 * @module_pinned: true while holding a THIS_MODULE reference until release
 */
struct aipu_dma_fence {
	struct dma_fence base;
	spinlock_t lock;
	struct list_head signal_node;
	int signal_err;
	bool module_pinned;
};

/**
 * struct aipu_thread_wait_queue - legacy PID-scoped waitqueue for a user thread
 * @uthread_id: user thread owns this waitqueue
 * @filp:       file struct pointer (NULL for PID-scoped queues)
 * @ref_cnt:    live job count referencing this queue (under wq_lock)
 * @kref:       lifetime reference count (list, live jobs, in-flight wakeups)
 * @p_wait:     wait queue head for polling
 * @node:       list head struct
 */
struct aipu_thread_wait_queue {
	int uthread_id;
	struct file *filp;
	int ref_cnt;
	bool dormant;
	struct kref kref;
	wait_queue_head_t p_wait;
	struct list_head node;
};

/**
 * struct job_irq_info - maintain data from the interrupt handler (v3)
 * @cluster_id: ID of the cluster trigger interrupts
 * @core_id:    ID of the core trigger interrupts
 * @tec_id:     ID of the TEC trigger interrupts
 * @tag_id:     tag ID of the job trigger interrupts
 * @tail_tcbp:  TCBP of the job trigger interrupts
 * @sig_flag:   signal flag (if any)
 * @tick_counter: count in tick counter (if any)
 */
struct job_irq_info {
	u32 cluster_id;
	u32 core_id;
	u32 tec_id;
	u32 tag_id;
	u32 tail_tcbp;
	u32 sig_flag;
	u64 tick_counter;
};

/**
 * struct aipu_printf_sig - a printf signal captured in the IRQ upper half (v3)
 * @tail_tcbp: TCBP of the TCB that raised the printf signal
 * @sig_flag:  signal flag it was raised with
 *
 * resolving the printf buffer (IOVA -> VA) takes mm's mutexes,
 * so it cannot run in hard-IRQ context; the upper half captures the
 * two registers the resolution needs and the bottom half does the walk and
 * the printing.
 */
struct aipu_printf_sig {
	struct aipu_job *job;
	u64 dma_gen;
	u32 partition_id;
	u32 tail_tcbp;
	u32 sig_flag;
};

#define AIPU_PRINTF_SIG_MAX 16

/**
 * struct profiler - maintain profiling data information (v3)
 * @data: pointer to the profiling data
 * @size: size of the data
 * @node: list node
 */
struct profiler {
	void *data;
	u32 size;
	struct list_head node;
};

/**
 * struct aipu_job - job struct describing a job under scheduling in job manager
 *        Job status will be tracked as soon as interrupt or user evenets come in.
 * @uthread_id: ID of user thread scheduled this job
 * @filp: file struct pointer used when scheduling this job
 * @desc: job descriptor from userland
 * @core_id: ID of an aipu core this job scheduled on
 * @thread_queue: wait queue of this job to be waken up
 * @state: job state
 * @node: list node
 * @sched_time: job scheduled time (enabled by profiling flag in desc)
 * @done_time: job termination time (enabled by profiling flag in desc)
 * @pdata: profiling data (enabled by profiling flag in desc)
 * @wake_up: wake up flag
 * @prev_tail_tcb: address of the tail TCB of the previous job linking this job (v3 only)
 * @prof_filp: pointer to a struct file (the profiler data dump file created in user mode)
 * @prof_head: head of the profiler data list
 */
struct aipu_job {
	struct kref kref;
	int uthread_id;
	struct file *filp;
	struct aipu_file_ctx *fctx;
	struct aipu_thread_wait_queue *twq;
	struct aipu_job_desc desc;
	int core_id;
	wait_queue_head_t *thread_queue;
	int state;
	struct list_head node;
	ktime_t sched_time;
	ktime_t coredump_time;
	ktime_t done_time;
	struct aipu_ext_profiling_data pdata;
	int wake_up;
	u64 curr_hold_tcb;
	struct aipu_hold_tcb_buf *hold_htbuf;
	struct aipu_iova_buffer *tcb_bufs[3];
	u32 tcb_buf_cnt;
	struct aipu_mem_region *tcb_regs[3];
	u32 tcb_reg_cnt;
	struct list_head tcb_claim_node;
	u64 tcb_head_pa;
	u64 tcb_span_lo;
	u64 tcb_span_hi;
	bool tcb_claimed;
	struct file *prof_filp;
	struct profiler *prof_head;
	u64 kseq;
	u64 comp_order;
	bool tracked;
	bool in_ready_list;
	bool admitted;
	bool global_admitted;
	bool private_wait;
	bool orphaned;
	bool coredump_signaled;
	bool in_fence_fired;
	struct aipu_dma_fence *out_fence;
	int fence_err;
	struct dma_fence *in_fence;
	struct dma_fence_cb in_fence_cb;
	struct list_head cancel_node;
	struct work_struct fence_work;
	struct aipu_job_manager *manager;
	atomic_t fence_cb_armed;
};

enum aipu_job_qos {
	AIPU_JOB_QOS_SLOW = 0,
	AIPU_JOB_QOS_FAST = 1,
	AIPU_JOB_QOS_MAX  = 2,
};

/**
 * struct qos - maintain data in a QoS queue (v3)
 * @pool_head: address of the head of this queue
 * @curr_head: address of the head of the last enqueued TCB lists
 * @curr_tail: address of the tail of the last enqueued TCB lists (i.e. tail of the queue)
 * @tail_tcb:  kernel virtual address of the tail TCB buffer
 */
struct qos {
	u64 pool_head;
	u64 curr_head;
	u64 curr_tail;
	struct aipu_tcb *tail_tcb;
	struct aipu_hold_tcb_buf *tail_htbuf;
};

/**
 * struct command_pool - maintain data in a command pool (v3)
 * @id: command pool ID
 * @qlist: TCB queue in different QoS lists
 * @created: is this command pool created
 * @aborted: is this command pool aborted
 * @debug:   is this command pool for debug dispatch
 * @retained: is this idle command pool temporarily retained
 * @retain_gen: generation counter incremented on every dispatch/destroy/retain
 * @scheduled_retain_gen: generation captured when arming pool_retain_work
 * @last_exec_flag: execution flag of the last job in this command pool
 */
struct command_pool {
	u32 id;
	struct qos qlist[AIPU_JOB_QOS_MAX];
	bool created;
	bool aborted;
	bool debug;
	bool dbg_do_destroy;
	bool tec_intr_en;
	bool retained;
	u32  recovery_retries;
	u64  retain_gen;
	ktime_t retain_expire_at;
	u32  last_exec_flag;
};

struct aipu_partition_counts {
	u32 running;
	u32 active;
	u32 unretired_done;
	u32 coredump_active;
};

/**
 * struct aipu_job_manager - job manager
 *        Maintain all jobs and update their statuses
 * @version:         NPU version number
 * @partition_cnt:   aipu partition/core count
 * @dev:             pointer to struct device
 * @partitions:      aipu partition/core struct pointer array
 * @pools:           v3 command pools
 * @idle_bmap:       idle flag bitmap for every partition/core
 * @scheduled_head:  scheduled job list head
 * @lock:            spinlock
 * @wait_queue_head: wait queue list head
 * @wq_lock:         waitqueue lock
 * @job_cache:       slab cache of aipu_job
 * @prof_cache:      slab cache of struct profiler
 * @is_init:         init flag
 * @exec_flag:       execution flags propagated to all jobs
 * @mm:              reference to memory manager
 * @priv:            pointer to aipu_priv struct
 * @asid0_base:      base address of ASID 0
 * @exit_tcb_desc:   buffer descriptor of the exit_TCB
 * @exit_tcb:        buffer of the exit_TCB
 * @tick_counter:    atomic lock for tick counter
 * @is_suspend:      is suspended or not
 * @dbg_do_destroy:  do destroy flag (enabled after a debug-dispatch job ends)
 * @tec_intr_en:     is TEC interrupts enabled or not
 * @grid_id:         the latest grid ID allocated for userspace
 * @group_id_bmap:   gruop ID bitmap
 * @group_id_num:    number of group IDs available
 * @id_lock:         lock to protect the grid Id & group IDs
 */
struct aipu_job_manager {
	int version;
	int partition_cnt;
	struct device *dev;
	struct aipu_partition *partitions;
	struct command_pool *pools;
	bool *idle_bmap;
	struct aipu_job *scheduled_head;
	spinlock_t lock; /* Protect cores and jobs status */
	struct aipu_thread_wait_queue *wait_queue_head;
	struct mutex wq_lock; /* Protect thread wait queue */
	struct kmem_cache *job_cache;
	struct kmem_cache *prof_cache;
	int is_init;
	int exec_flag;
	struct aipu_memory_manager *mm;
	void *priv;
	u64 asid0_base;
	struct aipu_buf_desc exit_tcb_desc;
	struct aipu_tcb *exit_tcb;
	atomic_t tick_counter;
	atomic_t is_suspend;
	bool irq_disabled;
	bool retain_stopped;
	u16  grid_id;
	unsigned long *group_id_bmap;
	u16  group_id_num;
	unsigned long *sflag_id_bmap;
	u16  sflag_id_num;
	u64 exec_id;
	struct mutex id_lock; /* Protect grid & group IDs */
	struct mutex tick_lock; /* Serialize tick counter enable/disable */
	struct aipu_partition_counts *part_counts;
	u32 pending_cnt;
	u32 active_jobs;
	atomic_t global_active_jobs;
	atomic_t global_total_jobs;
	u32 hw_active_jobs;
	u32 coredump_active_jobs;
	u32 recovering_jobs;
	u32 orphan_active_jobs;
	u32 total_unretired_done;
	atomic_t legacy_wq_cnt;
	u32 dormant_wq_cnt;
	struct list_head orphan_done_list;
	atomic64_t next_kseq;
	u64 next_comp_order;
};

int init_aipu_job_manager(struct aipu_job_manager *manager, struct aipu_memory_manager *mm,
			  void *priv);
bool aipu_job_manager_prepare_remove(struct aipu_job_manager *manager, bool allow_mmio,
				     bool *hw_was_powered);
void aipu_job_manager_quiesce_work(struct aipu_job_manager *manager);
void deinit_aipu_job_manager(struct aipu_job_manager *manager);
int aipu_job_manager_set_partitions_info(struct aipu_job_manager *manager, int partition_cnt,
					 struct aipu_partition *partitions);
int aipu_job_manager_scheduler(struct aipu_job_manager *manager, struct aipu_job_desc *user_job,
			       struct file *filp);
void aipu_job_manager_irq_upper_half(struct aipu_partition *core, int exception_flag,
				     struct job_irq_info *info);
void aipu_job_manager_irq_upper_half_locked(struct aipu_partition *core, int exception_flag,
					    struct job_irq_info *info, bool clear_signal_ack);
void aipu_job_manager_irq_bottom_half(struct aipu_partition *core);
int aipu_job_manager_cancel_jobs(struct aipu_job_manager *manager, struct file *filp);
int aipu_job_manager_get_job_status(struct aipu_job_manager *manager,
				    struct aipu_job_status_query *job_status, struct file *filp);
int aipu_job_manager_get_job_status_user(struct aipu_job_manager *manager,
					 struct aipu_job_status_query *job_status,
					 struct aipu_job_status_query __user *uquery,
					 struct file *filp);
#ifdef CONFIG_COMPAT
int aipu_job_manager_get_job_status_compat(struct aipu_job_manager *manager,
					   struct aipu_job_status_query *job_status,
					   void __user *uquery32,
					   struct file *filp);
#endif
int aipu_job_manager_wait_status(struct aipu_job_manager *manager,
				 struct aipu_wait_status *req,
				 struct aipu_wait_status __user *ureq,
				 struct file *filp);
int aipu_job_manager_submit_wait(struct aipu_job_manager *manager,
				 struct aipu_submit_wait *req,
				 struct aipu_submit_wait __user *ureq,
				 struct file *filp);
int aipu_job_manager_submit_fence(struct aipu_job_manager *manager,
				  struct aipu_submit_fence *req,
				  struct aipu_submit_fence __user *ureq,
				  struct file *filp);
bool aipu_job_manager_has_end_job(struct aipu_job_manager *manager, struct file *filp,
				  struct poll_table_struct *wait, int uthread_id);
int aipu_job_manager_get_hw_status(struct aipu_job_manager *manager, struct aipu_hw_status *hw);
int aipu_job_manager_get_running_job_thread(struct aipu_job_manager *manager, struct aipu_running_job_query *query);
int aipu_job_manager_abort_cmd_pool(struct aipu_job_manager *manager);
int aipu_job_manager_disable_tick_counter(struct aipu_job_manager *manager);
int aipu_job_manager_enable_tick_counter(struct aipu_job_manager *manager);
int aipu_job_manager_config_clusters(struct aipu_job_manager *manager,
				     struct aipu_config_clusters *cfg);
int aipu_job_manager_suspend(struct aipu_job_manager *manager);
int aipu_job_manager_resume(struct aipu_job_manager *manager);
int aipu_job_manager_alloc_grid_id(struct aipu_job_manager *manager);
int aipu_job_manager_alloc_group_id(struct aipu_job_manager *manager,
				    struct aipu_id_desc *desc);
int aipu_job_manager_free_group_id(struct aipu_job_manager *manager,
				   struct aipu_id_desc *desc);
int aipu_job_manager_alloc_sflag_id(struct aipu_job_manager *manager,
				    struct aipu_id_desc *desc);
int aipu_job_manager_free_sflag_id(struct aipu_job_manager *manager,
				   struct aipu_id_desc *desc);

int aipu_job_manager_alloc_exec_id(struct aipu_job_manager *manager,
				  u64 *job_id);
#endif /* __AIPU_JOB_MANAGER_H__ */
