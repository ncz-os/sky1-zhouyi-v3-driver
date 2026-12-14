/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#ifndef __AIPU_PRIV_H__
#define __AIPU_PRIV_H__

#include <linux/device.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/hrtimer.h>
#include "armchina_aipu_soc.h"
#include "aipu_irq.h"
#include "aipu_io.h"
#include "aipu_partition.h"
#include "aipu_job_manager.h"
#include "aipu_mm.h"

/**
 * struct aipu_priv_operations - AIPU partitions operation
 * @create_partitions:  create resources related to this partition
 * @destroy_partitions: destroy the resources related to this partition
 * @global_soft_reset:  soft reset to the whole partition
 */
struct aipu_priv_operations {
	struct aipu_partition *(*create_partitions)(struct aipu_priv *aipu, int id,
						    struct platform_device *p_dev);
	void (*destroy_partitions)(struct aipu_priv *aipu);
	int (*global_soft_reset)(struct aipu_priv *aipu);
	int (*get_partition_status)(struct aipu_priv *aipu, struct aipu_cluster_status *status);
};

/**
 * struct aipu_priv - AIPU private struct contains all AIPU info and shared resources
 * @version:       AIPU hardware version
 * @revision:      AIPU hardware revision number
 * @partition_cnt: AIPU partition/core count in system
 * @cluster_cnt:   total cluster count (v3 only)
 * @max_partition_cnt: maximun partition count of this arch (v3 only)
 * @max_cmd_pool_cnt: maximun command pool count of this arch (v3 only)
 * @partitions:    partition/core array
 * @reg:           AIPU register base (v3 only)
 * @irq_obj:       interrupt object (v3 only)
 * @dev:           device struct pointer (of core 0 for v1/v2)
 * @aipu_fops:     file operation struct
 * @misc:          misc driver struct
 * @job_manager:   job manager struct
 * @mm:            memory manager
 * @ops:           aipu_priv version specific operations
 * @reset_delay_us: global soft-reset delay time
 * @is_init:       init flag
 */
struct aipu_priv {
	int version;
	int revision;
	u32 partition_cnt;
	u32 cluster_cnt;
	u32 max_partition_cnt;
	u32 max_cmd_pool_cnt;
	struct aipu_partition *partitions;
	struct io_region reg;
	struct aipu_irq_object *irq_obj;
	struct device *dev;
	const struct file_operations *aipu_fops;
	struct miscdevice            misc;
	struct aipu_job_manager      job_manager;
	struct aipu_memory_manager   mm;
	struct aipu_priv_operations  *ops;
	int reset_delay_us;
	int core_reset_delay_us;
	bool is_init;
	/*
	 * printf signals deferred from the IRQ upper half to the
	 * bottom half; owned by the job manager, kept here (appended
	 * at the tail) because aipu_job_manager is embedded above and growing
	 * it would shift every member after it.
	 */
	spinlock_t printf_lock; /* Protect the deferred printf signal ring */
	struct aipu_printf_sig printf_sigs[AIPU_PRINTF_SIG_MAX];
	u32 printf_head;
	u32 printf_cnt;
	u32 printf_dropped;
	/*
	 * the Job Deadline sweep; owned by the job
	 * manager, kept at the tail for the same reason as the printf ring
	 * above.
	 */
	struct delayed_work job_deadline_work;
	struct delayed_work recovery_work;
	struct hrtimer pool_retain_timer;
	struct work_struct pool_retain_work;
	struct work_struct orphan_reap_work;
	struct work_struct deferred_reclaim_work;
	struct workqueue_struct *fence_wq;
	atomic_t hw_powered;
};

int init_aipu_priv(struct aipu_priv *aipu, struct platform_device *p_dev,
		   const struct file_operations *fops);
int deinit_aipu_priv(struct aipu_priv *aipu);
int aipu_priv_get_version(struct aipu_priv *aipu);
int aipu_priv_get_partition_cnt(struct aipu_priv *aipu);
int aipu_priv_query_partition_capability(struct aipu_priv *aipu, struct aipu_partition_cap *cap);
int aipu_priv_query_capability(struct aipu_priv *aipu, struct aipu_cap *cap);
int aipu_priv_io_rw(struct aipu_priv *aipu, struct aipu_io_req *io_req);
int aipu_priv_check_status(struct aipu_priv *aipu);
struct aipu_job_manager *get_job_manager(struct aipu_partition *partition);
void armchina_aipu_orphan_fctx_release(struct aipu_priv *aipu, struct aipu_file_ctx *fctx);
void armchina_aipu_deferred_reclaim_work(struct work_struct *work);
void armchina_aipu_drain_deferred_reclaim(struct aipu_priv *aipu, bool force);
void armchina_aipu_schedule_deferred_reclaim(struct aipu_priv *aipu);
bool armchina_aipu_has_active_jobs(struct aipu_priv *aipu);
#endif /* __AIPU_PRIV_H__ */
