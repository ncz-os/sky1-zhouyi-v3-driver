// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/mm_types.h>
#include <linux/sched.h>
#include <linux/fs.h>
#include <linux/capability.h>
#include <linux/uaccess.h>
#include <linux/poll.h>
#ifdef CONFIG_COMPAT
#include <linux/compat.h>
#endif
#include <armchina_aipu.h>
#include "armchina_aipu_soc.h"
#include "aipu_mm.h"
#include "aipu_dma_buf.h"
#include "aipu_job_manager.h"
#include "aipu_priv.h"
#include "zhouyi.h"
#include "config.h"
#include <linux/pm_runtime.h>
#include <linux/pm_domain.h>

#ifdef CONFIG_SKY1
#include "cix_sky1_soc.h"
#endif

static struct aipu_priv *aipu;

/*
 * The driver's users: every open file (a mapping keeps its file open until
 * munmap) and every exported dma-buf, each of which reaches aipu_priv until
 * it is released. rmmod cannot unbind under them -- each pins the module
 * (aipu_fops.owner, the export's owner) -- but a sysfs unbind used to: the
 * priv is devm memory, freed at unbind, and the next close dereferenced it
 * (a NULL dereference in aipu_job_manager_cancel_jobs, from aipu_release, at
 * 0xb8). The SoC layer's unbind attribute (sky1.c) therefore unbinds only
 * when there are no users, and new opens are refused while it does.
 */
static DEFINE_MUTEX(aipu_users_lock);
static unsigned int aipu_users;
static bool aipu_unbinding;

void armchina_aipu_users_get(void)
{
	mutex_lock(&aipu_users_lock);
	aipu_users++;
	mutex_unlock(&aipu_users_lock);
}

void armchina_aipu_users_put(void)
{
	mutex_lock(&aipu_users_lock);
	if (!WARN_ON(!aipu_users))
		aipu_users--;
	mutex_unlock(&aipu_users_lock);
}

/**
 * armchina_aipu_unbind_begin() - claim the device for an unbind
 * @users: set to the number of users when there are any
 *
 * Return: 0, with new opens refused until armchina_aipu_unbind_end(); or
 * -EBUSY while anything can still reach the driver's state.
 */
int armchina_aipu_unbind_begin(unsigned int *users)
{
	int ret = 0;

	mutex_lock(&aipu_users_lock);
	*users = aipu_users;
	if (aipu_users)
		ret = -EBUSY;
	else
		aipu_unbinding = true;
	mutex_unlock(&aipu_users_lock);

	return ret;
}

void armchina_aipu_unbind_end(void)
{
	mutex_lock(&aipu_users_lock);
	aipu_unbinding = false;
	mutex_unlock(&aipu_users_lock);
}

/*
 * Acquire a live driver-user reference under aipu_users_lock for kernel-API
 * callers (e.g., exported DMA-BUF alloc/free) so unbind cannot race them.
 */
static struct aipu_priv *armchina_aipu_try_get_live(void)
{
	struct aipu_priv *priv = NULL;

	mutex_lock(&aipu_users_lock);
	if (!aipu_unbinding && aipu && !aipu_priv_check_status(aipu)) {
		aipu_users++;
		priv = aipu;
	}
	mutex_unlock(&aipu_users_lock);

	return priv;
}

static int aipu_open(struct inode *inode, struct file *filp)
{
	struct aipu_file_ctx *fctx;
	int ret;

	/*
	 * Counted before anything touches aipu, under the lock unbind_begin
	 * takes, so an open either sees the driver whole or fails here. After
	 * an unbind there is no /dev/aipu to open, but an open already inside
	 * misc_open() could still arrive: aipu is NULL by then.
	 */
	mutex_lock(&aipu_users_lock);
	if (aipu_unbinding || !aipu) {
		mutex_unlock(&aipu_users_lock);
		return -ENODEV;
	}
	aipu_users++;
	mutex_unlock(&aipu_users_lock);

	fctx = aipu_file_ctx_alloc(aipu, filp);
	if (!fctx) {
		armchina_aipu_users_put();
		return -ENOMEM;
	}
	filp->private_data = fctx;

#ifdef CONFIG_SKY1
	/*
	 * the fd holds the NPU's only runtime-PM reference, so a
	 * failed resume must fail open() -- otherwise the next REQ_IO or job
	 * dispatch reads MMIO on power domains that never came up. get_sync
	 * increments even on error, so drop that
	 * reference before failing.
	 */
	ret = sky1_npu_pm_runtime_get_sync(aipu->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(aipu->dev);
		filp->private_data = NULL;
		aipu_file_ctx_put(fctx);
		armchina_aipu_users_put();
		return ret;
	}
#endif

	/* a failed open gets no release(): undo its reference and its count here */
	ret = aipu_priv_check_status(aipu);
	if (ret) {
#ifdef CONFIG_SKY1
		sky1_npu_pm_runtime_put(aipu->dev);
#endif
		filp->private_data = NULL;
		aipu_file_ctx_put(fctx);
		armchina_aipu_users_put();
	}
	return ret;
}

bool armchina_aipu_has_active_jobs(struct aipu_priv *priv)
{
	return priv && atomic_read_acquire(&priv->job_manager.global_active_jobs) > 0;
}

void armchina_aipu_schedule_deferred_reclaim(struct aipu_priv *priv)
{
	if (priv)
		schedule_work(&priv->deferred_reclaim_work);
}

static void aipu_reclaim_fctx_dma_locked(struct aipu_priv *priv,
					 struct aipu_file_ctx *fctx,
					 struct file *tag)
{
	atomic64_inc(&fctx->dma_gen);
	aipu_mm_free_buffers(&priv->mm, tag);
	aipu_detach_dma_buf_by_filp(&priv->mm, tag);
	aipu_wslot_release(&priv->mm, tag);
}

static void aipu_finish_fctx_pins(struct aipu_priv *priv, struct aipu_file_ctx *fctx)
{
	struct device *dev = priv->dev;
	bool mod_pin = fctx->orphan_module_pinned;
	bool dev_pin = fctx->orphan_dev_pinned;

	fctx->orphan_module_pinned = false;
	fctx->orphan_dev_pinned = false;

#ifdef CONFIG_SKY1
	sky1_npu_pm_runtime_put(dev);
#endif

	aipu_file_ctx_put(fctx);
	armchina_aipu_users_put();

	if (dev_pin && dev)
		put_device(dev);
	if (mod_pin)
		module_put(THIS_MODULE);
}

void armchina_aipu_drain_deferred_reclaim(struct aipu_priv *priv, bool force)
{
	struct aipu_memory_manager *mm;
	struct aipu_file_ctx *fctx, *ftmp;
	struct aipu_dma_buf_priv *dpriv, *dtmp;
	LIST_HEAD(done_fctxs);
	int total_user_puts = 0;
	int total_mod_puts = 0;
	unsigned long flags;

	if (!priv)
		return;

	mm = &priv->mm;

	for (;;) {
		LIST_HEAD(local_fctxs);
		LIST_HEAD(local_dmabufs);
		int drained_fctx = 0;
		int drained_dbuf = 0;
		bool have_bufs;

		aipu_dma_res_write_lock(mm);
		if (!force && armchina_aipu_has_active_jobs(priv) &&
		    !READ_ONCE(mm->hw_quiesced_for_teardown) &&
		    !READ_ONCE(mm->hw_dma_unquiesced)) {
			aipu_dma_res_write_unlock(mm);
			break;
		}

		spin_lock_irqsave(&mm->deferred_reclaim_lock, flags);
		list_splice_init(&mm->deferred_fctxs, &local_fctxs);
		list_splice_init(&mm->deferred_dmabufs, &local_dmabufs);
		have_bufs = !list_empty(&mm->deferred_buffers) ||
			    !list_empty(&mm->deferred_regions);
		spin_unlock_irqrestore(&mm->deferred_reclaim_lock, flags);

		if (!have_bufs && list_empty(&local_fctxs) && list_empty(&local_dmabufs)) {
			aipu_dma_res_write_unlock(mm);
			break;
		}

		if (have_bufs)
			aipu_mm_drain_deferred_buffers(mm, force);

		list_for_each_entry_safe(fctx, ftmp, &local_fctxs, deferred_node) {
			list_del_init(&fctx->deferred_node);
			aipu_reclaim_fctx_dma_locked(priv, fctx, (struct file *)fctx);
			list_add_tail(&fctx->deferred_node, &done_fctxs);
			drained_fctx++;
		}
		if (drained_fctx)
			atomic_sub(drained_fctx, &mm->deferred_reclaim_pending);

		list_for_each_entry_safe(dpriv, dtmp, &local_dmabufs, deferred_node) {
			bool mod_pin = dpriv->deferred_mod_pinned;

			list_del_init(&dpriv->deferred_node);
			dpriv->deferred_mod_pinned = false;
			aipu_dma_buf_finish_deferred_release(dpriv);
			drained_dbuf++;
			total_user_puts++;
			if (mod_pin)
				total_mod_puts++;
		}
		if (drained_dbuf)
			atomic_sub(drained_dbuf, &mm->deferred_reclaim_pending);

		aipu_dma_res_write_unlock(mm);
	}

	/* Drop PM/user/device/module pins strictly outside dma_res_sem after loop completes. */
	list_for_each_entry_safe(fctx, ftmp, &done_fctxs, deferred_node) {
		list_del_init(&fctx->deferred_node);
		aipu_finish_fctx_pins(priv, fctx);
	}
	while (total_user_puts-- > 0)
		armchina_aipu_users_put();
	while (total_mod_puts-- > 0)
		module_put(THIS_MODULE);
}

void armchina_aipu_deferred_reclaim_work(struct work_struct *work)
{
	struct aipu_priv *priv = container_of(work, struct aipu_priv, deferred_reclaim_work);

	armchina_aipu_drain_deferred_reclaim(priv, false);
}

void armchina_aipu_orphan_fctx_release(struct aipu_priv *priv, struct aipu_file_ctx *fctx)
{
	struct aipu_memory_manager *mm;
	unsigned long flags;

	if (!priv || !fctx)
		return;

	mm = &priv->mm;
	aipu_dma_res_write_lock(mm);
	if (armchina_aipu_has_active_jobs(priv) &&
	    !READ_ONCE(mm->hw_quiesced_for_teardown) &&
	    !READ_ONCE(mm->hw_dma_unquiesced)) {
		/*
		 * Another fd still has active jobs on the shared domain: keep
		 * fctx's orphan pins alive and defer unmap until domain idle.
		 */
		spin_lock_irqsave(&mm->deferred_reclaim_lock, flags);
		list_add_tail(&fctx->deferred_node, &mm->deferred_fctxs);
		atomic_inc(&mm->deferred_reclaim_pending);
		spin_unlock_irqrestore(&mm->deferred_reclaim_lock, flags);
		aipu_dma_res_write_unlock(mm);

		smp_mb();
		if (!armchina_aipu_has_active_jobs(priv))
			armchina_aipu_schedule_deferred_reclaim(priv);
		return;
	}

	aipu_reclaim_fctx_dma_locked(priv, fctx, (struct file *)fctx);
	aipu_dma_res_write_unlock(mm);

	aipu_finish_fctx_pins(priv, fctx);
}

static int aipu_release(struct inode *inode, struct file *filp)
{
	struct aipu_file_ctx *fctx = filp->private_data;
	struct aipu_priv *aipu = fctx ? fctx->aipu : NULL;
	int ret;

	/* defensive guard from upstream 4.3.0 (2868d53) */
	if (!aipu) {
		if (fctx) {
			filp->private_data = NULL;
			aipu_file_ctx_put(fctx);
		}
		return -EINVAL;
	}

	ret = aipu_job_manager_cancel_jobs(&aipu->job_manager, filp);
	if (ret > 0) {
		/*
		 * Running hardware jobs could not be safely quiesced and have
		 * been orphaned: buffers, DMA-BUF imports, weight slots, PM
		 * reference, fctx reference, module/device pins, and driver
		 * user count are now owned by orphan cleanup until hardware
		 * completes those jobs.
		 */
		filp->private_data = NULL;
		return 0;
	}
	if (ret < 0)
		dev_warn(aipu->dev,
			 "release: cancel_jobs failed (%d); proceeding with cleanup anyway\n",
			 ret);

	aipu_dma_res_write_lock(&aipu->mm);
	if (armchina_aipu_has_active_jobs(aipu) &&
	    !READ_ONCE(aipu->mm.hw_quiesced_for_teardown) &&
	    !READ_ONCE(aipu->mm.hw_dma_unquiesced)) {
		unsigned long flags;

		/*
		 * A peer fd still has active NPU jobs on the shared translation
		 * domain: retag allocations to fctx and defer DMA unmapping
		 * until global_active_jobs reaches zero.
		 */
		if (try_module_get(THIS_MODULE))
			fctx->orphan_module_pinned = true;
		if (aipu->dev) {
			get_device(aipu->dev);
			fctx->orphan_dev_pinned = true;
		}
		atomic64_inc(&fctx->dma_gen);
		aipu_mm_retag_filp(&aipu->mm, filp, (struct file *)fctx);
		aipu_dma_buf_retag_filp(&aipu->mm, filp, (struct file *)fctx);
		spin_lock_irqsave(&aipu->mm.deferred_reclaim_lock, flags);
		list_add_tail(&fctx->deferred_node, &aipu->mm.deferred_fctxs);
		atomic_inc(&aipu->mm.deferred_reclaim_pending);
		spin_unlock_irqrestore(&aipu->mm.deferred_reclaim_lock, flags);
		aipu_dma_res_write_unlock(&aipu->mm);

		smp_mb();
		if (!armchina_aipu_has_active_jobs(aipu))
			armchina_aipu_schedule_deferred_reclaim(aipu);

		filp->private_data = NULL;
		return 0;
	}

	aipu_reclaim_fctx_dma_locked(aipu, fctx, filp);
	aipu_dma_res_write_unlock(&aipu->mm);

#ifdef CONFIG_SKY1
	sky1_npu_pm_runtime_put(aipu->dev);
#endif

	filp->private_data = NULL;
	aipu_file_ctx_put(fctx);

	/* last: until here this file still uses aipu (see armchina_aipu_users_get()) */
	armchina_aipu_users_put();

	return 0;
}

static noinline int aipu_ioctl_wait_status(struct aipu_job_manager *manager,
					   struct file *filp, unsigned long arg)
{
	struct aipu_wait_status req;
	struct aipu_wait_status __user *ureq = (struct aipu_wait_status __user *)arg;

	if (copy_from_user(&req, ureq, sizeof(req)))
		return -EFAULT;

	return aipu_job_manager_wait_status(manager, &req, ureq, filp);
}

static noinline int aipu_ioctl_submit_wait(struct aipu_job_manager *manager,
					   struct file *filp, unsigned long arg)
{
	struct aipu_submit_wait req;
	struct aipu_submit_wait __user *ureq = (struct aipu_submit_wait __user *)arg;

	if (copy_from_user(&req, ureq, sizeof(req)))
		return -EFAULT;

	return aipu_job_manager_submit_wait(manager, &req, ureq, filp);
}

static noinline int aipu_ioctl_submit_fence(struct aipu_job_manager *manager,
					    struct file *filp, unsigned long arg)
{
	struct aipu_submit_fence req;
	struct aipu_submit_fence __user *ureq = (struct aipu_submit_fence __user *)arg;

	if (copy_from_user(&req, ureq, sizeof(req)))
		return -EFAULT;

	return aipu_job_manager_submit_fence(manager, &req, ureq, filp);
}

static long aipu_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	int ret = 0;
	struct aipu_file_ctx *fctx = filp->private_data;
	struct aipu_priv *aipu = fctx ? fctx->aipu : NULL;
	struct aipu_job_manager *manager = aipu ? &aipu->job_manager : NULL;

	u32 partition_cnt = 0;
	struct aipu_partition_cap *partition_cap = NULL;
	struct aipu_cap cap;
	struct aipu_buf_request buf_req;
	struct aipu_job_desc user_job;
	struct aipu_buf_desc desc;
	struct aipu_io_req io_req;
	struct aipu_job_status_query status;
	struct aipu_hw_status hw;
	struct aipu_config_clusters config_clusters;
	struct aipu_dma_buf_request dmabuf_req;
	struct aipu_dma_buf dmabuf_info;
	struct aipu_id_desc id_desc;
	struct aipu_cluster_status cluster_status;
	struct aipu_running_job_query running_job_query;
	int fd = 0;

	struct aipu_rebind_buf_desc rebind_buf;
	struct aipu_wbuf_req wbuf_req;
	struct aipu_slot_req slot_req;
	struct aipu_slot_map slot_map;
	__u64 wslot_id;

	/*
	 * misc_deregister() does not revoke fds that are already
	 * open, and unbind (unlike rmmod) is not blocked by fops .owner --
	 * without this gate such an fd could ioctl into a torn-down driver.
	 * is_init clears before any teardown starts (deinit_aipu_priv).
	 */
	if (aipu_priv_check_status(aipu))
		return -ENODEV;

	switch (cmd) {
	case AIPU_IOCTL_QUERY_CAP:
		memset(&cap, 0, sizeof(cap));
		ret = aipu_priv_query_capability(aipu, &cap);
		if (!ret && copy_to_user((struct aipu_cap __user *)arg, &cap, sizeof(cap)))
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_QUERY_PARTITION_CAP:
		partition_cnt = aipu_priv_get_partition_cnt(aipu);
		partition_cap = kcalloc(partition_cnt, sizeof(*partition_cap), GFP_KERNEL);
		if (partition_cap) {
			ret = aipu_priv_query_partition_capability(aipu, partition_cap);
			if (!ret &&
			    copy_to_user((struct aipu_partition_cap __user *)arg, partition_cap,
					 partition_cnt * sizeof(*partition_cap)))
				ret = -EINVAL;
			kfree(partition_cap);
			partition_cap = NULL;
		} else {
			ret = -ENOMEM;
		}
		break;
	case AIPU_IOCTL_REQ_BUF:
		if (!copy_from_user(&buf_req, (struct aipu_buf_request __user *)arg,
				    sizeof(buf_req))) {
			if (!aipu->mm.has_iommu)
				buf_req.alloc_mode = AIPU_DMA_BUF_MALLOC_DEFAULT;

			if (buf_req.alloc_mode == AIPU_DMA_BUF_MALLOC_IOVA ||
			    buf_req.alloc_mode == AIPU_DMA_BUF_MALLOC_IOVA_PHY) {
				ret = aipu_job_manager_alloc_exec_id(manager, &buf_req.exec_id);
				if (ret)
					return ret;
			} else if (buf_req.alloc_mode != AIPU_DMA_BUF_MALLOC_PHY) {
				buf_req.exec_id = 0;
			}
			ret = aipu_alloc_dma_iova_phy_user(
				&aipu->mm, &buf_req,
				(struct aipu_buf_request __user *)arg, filp);
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_FREE_BUF:
		if (!copy_from_user(&desc, (struct aipu_buf_desc __user *)arg, sizeof(desc))) {
			aipu_dma_res_write_lock(&aipu->mm);
			if (armchina_aipu_has_active_jobs(aipu)) {
				ret = -EBUSY;
			} else {
				ret = aipu_free_dma_iova_phy(&aipu->mm, &desc, filp);
				if (!ret)
					atomic64_inc(&fctx->dma_gen);
			}
			aipu_dma_res_write_unlock(&aipu->mm);
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_DISABLE_SRAM:
	case AIPU_IOCTL_ENABLE_SRAM:
		/*
		 * the SRAM allocator these toggled was deleted as
		 * dead weight; they have refused with -EINVAL on this hardware
		 * since the reserved-region count was always 0.
		 */
		ret = -EINVAL;
		break;
	case AIPU_IOCTL_SCHEDULE_JOB:
		if (!copy_from_user(&user_job, (struct user_job_desc __user *)arg,
				    sizeof(user_job)))
			ret = aipu_job_manager_scheduler(manager, &user_job, filp);
		else
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_QUERY_STATUS:
		if (!copy_from_user(&status, (struct aipu_job_status_query __user *)arg,
				    sizeof(status))) {
			ret = aipu_job_manager_get_job_status_user(
				manager, &status,
				(struct aipu_job_status_query __user *)arg, filp);
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_KILL_TIMEOUT_JOB:
		ret = -EINVAL;
		break;
	case AIPU_IOCTL_REQ_IO:
		if (!copy_from_user(&io_req, (struct aipu_io_req __user *)arg, sizeof(io_req))) {
			ret = aipu_priv_io_rw(aipu, &io_req);
			if (!ret &&
			    copy_to_user((struct aipu_io_req __user *)arg, &io_req,
					 sizeof(io_req)))
				ret = -EINVAL;
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_GET_HW_STATUS:
		memset(&hw, 0, sizeof(hw));
		ret = aipu_job_manager_get_hw_status(manager, &hw);
		if (!ret && copy_to_user((struct aipu_hw_status __user *)arg, &hw, sizeof(hw)))
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_ABORT_CMD_POOL:
		if (!capable(CAP_SYS_ADMIN)) {
			ret = -EPERM;
			break;
		}
		ret = aipu_job_manager_abort_cmd_pool(manager);
		break;
	case AIPU_IOCTL_DISABLE_TICK_COUNTER:
		ret = aipu_job_manager_disable_tick_counter(manager);
		break;
	case AIPU_IOCTL_ENABLE_TICK_COUNTER:
		ret = aipu_job_manager_enable_tick_counter(manager);
		break;
	case AIPU_IOCTL_CONFIG_CLUSTERS:
		if (!capable(CAP_SYS_ADMIN)) {
			ret = -EPERM;
			break;
		}
		if (!copy_from_user(&config_clusters, (struct aipu_config_clusters __user *)arg,
				    sizeof(config_clusters)))
			ret = aipu_job_manager_config_clusters(manager, &config_clusters);
		else
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_ALLOC_DMA_BUF:
		if (!copy_from_user(&dmabuf_req, (struct aipu_dma_buf_request __user *)arg,
				    sizeof(dmabuf_req))) {
			ret = aipu_alloc_dma_buf_user(&aipu->mm, &dmabuf_req,
						      (struct aipu_dma_buf_request __user *)arg);
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_FREE_DMA_BUF:
		if (!copy_from_user(&fd, (int __user *)arg, sizeof(fd)))
			ret = aipu_free_dma_buf(&aipu->mm, fd);
		else
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_GET_DMA_BUF_INFO:
		if (!copy_from_user(&dmabuf_info, (struct aipu_dma_buf __user *)arg,
				    sizeof(dmabuf_info))) {
			ret = aipu_get_dma_buf_info(&dmabuf_info);
			if (!ret && copy_to_user((struct aipu_dma_buf __user *)arg,
						 &dmabuf_info, sizeof(dmabuf_info)))
				ret = -EINVAL;
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_ATTACH_DMA_BUF:
		if (!copy_from_user(&dmabuf_info, (struct aipu_dma_buf __user *)arg,
				    sizeof(dmabuf_info))) {
			ret = aipu_attach_dma_buf_user(&aipu->mm, &dmabuf_info,
						       (struct aipu_dma_buf __user *)arg, filp);
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_DETACH_DMA_BUF:
		if (!copy_from_user(&fd, (int __user *)arg, sizeof(fd))) {
			aipu_dma_res_write_lock(&aipu->mm);
			if (armchina_aipu_has_active_jobs(aipu)) {
				ret = -EBUSY;
			} else {
				ret = aipu_detach_dma_buf(&aipu->mm, fd, filp);
				if (!ret)
					atomic64_inc(&fctx->dma_gen);
			}
			aipu_dma_res_write_unlock(&aipu->mm);
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_GET_DRIVER_VERSION:
		/*
		 * copy_to_user returns the uncopied byte count, a
		 * positive "success" through glibc's ioctl -- map it to an
		 * errno here and below.
		 */
		if (copy_to_user((char __user *)arg, KMD_VERSION, sizeof(KMD_VERSION)))
			ret = -EFAULT;
		break;
	case AIPU_IOCTL_ALLOC_GRID_ID:
		ret = aipu_job_manager_alloc_grid_id(manager);
		if (ret >= 0) {
			if (copy_to_user((char __user *)arg, &ret, sizeof(ret)))
				ret = -EFAULT;
			else
				ret = 0;
		}
		break;
	case AIPU_IOCTL_ALLOC_GROUP_ID:
		if (!copy_from_user(&id_desc, (struct aipu_id_desc __user *)arg,
				    sizeof(id_desc))) {
			ret = aipu_job_manager_alloc_group_id(manager, &id_desc);
			if (!ret && copy_to_user((char __user *)arg, &id_desc,
						 sizeof(id_desc)))
				ret = -EINVAL;
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_FREE_GROUP_ID:
		if (!copy_from_user(&id_desc, (struct aipu_id_desc __user *)arg,
				    sizeof(id_desc)))
			ret = aipu_job_manager_free_group_id(manager, &id_desc);
		else
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_GET_CLUSTER_STATUS:
		if (!copy_from_user(&cluster_status, (struct aipu_cluster_status __user *)arg,
				    sizeof(cluster_status))) {
			if (aipu && aipu->ops && aipu->ops->get_partition_status) {
				ret = aipu->ops->get_partition_status(aipu, &cluster_status);
				if (!ret && copy_to_user((char __user *)arg, &cluster_status,
							 sizeof(cluster_status)))
					ret = -EINVAL;
			} else {
				ret = -EINVAL;
			}
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_GET_RUNNING_JOB_THREAD_ID:
		if (!copy_from_user(&running_job_query, (struct aipu_running_job_query __user *)arg,
				    sizeof(running_job_query))) {
			ret = aipu_job_manager_get_running_job_thread(manager, &running_job_query);
			if (!ret && copy_to_user((char __user *)arg, &running_job_query,
						 sizeof(running_job_query)))
				ret = -EINVAL;
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_ALLOC_SFLAG_ID:
		if (!copy_from_user(&id_desc, (struct aipu_id_desc __user *)arg,
				    sizeof(id_desc))) {
			ret = aipu_job_manager_alloc_sflag_id(manager, &id_desc);
			if (!ret && copy_to_user((char __user *)arg, &id_desc,
						 sizeof(id_desc)))
				ret = -EINVAL;
		} else {
			ret = -EINVAL;
		}
		break;
	case AIPU_IOCTL_FREE_SFLAG_ID:
		if (!copy_from_user(&id_desc, (struct aipu_id_desc __user *)arg,
				    sizeof(id_desc)))
			ret = aipu_job_manager_free_sflag_id(manager, &id_desc);
		else
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_REBIND_DMA_BUF:
		if (!copy_from_user(&rebind_buf, (struct aipu_rebind_buf_desc __user *)arg,
				    sizeof(rebind_buf))) {
			aipu_dma_res_write_lock(&aipu->mm);
			if (armchina_aipu_has_active_jobs(aipu)) {
				ret = -EBUSY;
			} else {
				ret = aipu_rebind_dma_iova_phy(&aipu->mm, &rebind_buf, filp);
				if (!ret)
					atomic64_inc(&fctx->dma_gen);
			}
			aipu_dma_res_write_unlock(&aipu->mm);
			if (!ret &&
			    copy_to_user((struct aipu_rebind_buf_desc __user *)arg, &rebind_buf,
					 sizeof(rebind_buf)))
				ret = -EINVAL;
		} else
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_WBUF_ALLOC:
		if (copy_from_user(&wbuf_req, (void __user *)arg, sizeof(wbuf_req)))
			return -EFAULT;
		ret = aipu_wbuf_alloc_user(&aipu->mm, &wbuf_req,
					   (struct aipu_wbuf_req __user *)arg, filp);
		break;
	case AIPU_IOCTL_WBUF_FREE:
		if (copy_from_user(&wslot_id, (void __user *)arg, sizeof(wslot_id)))
			return -EFAULT;
		aipu_dma_res_write_lock(&aipu->mm);
		if (armchina_aipu_has_active_jobs(aipu)) {
			ret = -EBUSY;
		} else {
			ret = aipu_wbuf_free(&aipu->mm, wslot_id, filp);
			if (!ret)
				atomic64_inc(&fctx->dma_gen);
		}
		aipu_dma_res_write_unlock(&aipu->mm);
		break;
	case AIPU_IOCTL_SLOT_ALLOC:
		if (copy_from_user(&slot_req, (void __user *)arg, sizeof(slot_req)))
			return -EFAULT;
		ret = aipu_slot_alloc_user(&aipu->mm, &slot_req,
					   (struct aipu_slot_req __user *)arg, filp);
		break;
	case AIPU_IOCTL_SLOT_FREE:
		if (copy_from_user(&wslot_id, (void __user *)arg, sizeof(wslot_id)))
			return -EFAULT;
		aipu_dma_res_write_lock(&aipu->mm);
		if (armchina_aipu_has_active_jobs(aipu)) {
			ret = -EBUSY;
		} else {
			ret = aipu_slot_free(&aipu->mm, wslot_id, filp);
			if (!ret)
				atomic64_inc(&fctx->dma_gen);
		}
		aipu_dma_res_write_unlock(&aipu->mm);
		break;
	case AIPU_IOCTL_SLOT_MAP: {
		bool active_jobs;

		if (copy_from_user(&slot_map, (void __user *)arg, sizeof(slot_map)))
			return -EFAULT;
		aipu_dma_res_write_lock(&aipu->mm);
		active_jobs = armchina_aipu_has_active_jobs(aipu);
		ret = aipu_slot_map(&aipu->mm, &slot_map, filp, active_jobs);
		if (!ret && !active_jobs)
			atomic64_inc(&fctx->dma_gen);
		aipu_dma_res_write_unlock(&aipu->mm);
		break;
	}
	case AIPU_IOCTL_BIND_DMA_BUF:
		ret = -EINVAL;
		break;
	case AIPU_IOCTL_BUF_CACHE_INVALID:
		if (!copy_from_user(&desc, (struct buf_desc __user *)arg, sizeof(desc)))
			ret = aipu_mm_cache_invalid(&aipu->mm, &desc, filp);
		else
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_BUF_CACHE_FLUSH:
		if (!copy_from_user(&desc, (struct buf_desc __user *)arg, sizeof(desc)))
			ret = aipu_mm_cache_flush(&aipu->mm, &desc, filp);
		else
			ret = -EINVAL;
		break;
	case AIPU_IOCTL_WAIT_STATUS:
		ret = aipu_ioctl_wait_status(manager, filp, arg);
		break;
	case AIPU_IOCTL_SUBMIT_WAIT:
		ret = aipu_ioctl_submit_wait(manager, filp, arg);
		break;
	case AIPU_IOCTL_SUBMIT_FENCE:
		ret = aipu_ioctl_submit_fence(manager, filp, arg);
		break;
	default:
		ret = -ENOTTY;
		break;
	}

	return ret;
}

static int aipu_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct aipu_file_ctx *fctx = filp->private_data;
	struct aipu_priv *aipu = fctx ? fctx->aipu : NULL;

	if (!aipu)
		return -ENODEV;

	return aipu_mm_mmap_buf(&aipu->mm, vma, filp);
}

static unsigned int aipu_poll(struct file *filp, struct poll_table_struct *wait)
{
	unsigned int mask = 0;
	struct aipu_file_ctx *fctx = filp->private_data;
	struct aipu_priv *aipu = fctx ? fctx->aipu : NULL;

	if (!aipu)
		return 0;

	if (aipu_job_manager_has_end_job(&aipu->job_manager, filp, wait, task_pid_nr(current)))
		mask |= POLLIN | POLLRDNORM;

	return mask;
}

#ifdef CONFIG_COMPAT
struct aipu_job_status_query32 {
	__u32 max_cnt;
	__u32 of_this_thread;
	compat_uptr_t status;
	__u32 poll_cnt;
};

#define AIPU_IOCTL_QUERY_STATUS32 \
	_IOWR(AIPU_IOCTL_MAGIC, 7, struct aipu_job_status_query32)
#define AIPU_IOCTL_GET_DRIVER_VERSION32 \
	_IOR(AIPU_IOCTL_MAGIC, 18, compat_uptr_t)

static long aipu_compat_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct aipu_file_ctx *fctx = filp->private_data;
	struct aipu_priv *aipu = fctx ? fctx->aipu : NULL;
	struct aipu_job_manager *manager = aipu ? &aipu->job_manager : NULL;
	void __user *uarg = compat_ptr(arg);

	if (aipu_priv_check_status(aipu))
		return -ENODEV;

	switch (cmd) {
	case AIPU_IOCTL_QUERY_STATUS32: {
		struct aipu_job_status_query32 q32;
		struct aipu_job_status_query status;

		if (copy_from_user(&q32, uarg, sizeof(q32)))
			return -EINVAL;
		memset(&status, 0, sizeof(status));
		status.max_cnt = q32.max_cnt;
		status.of_this_thread = q32.of_this_thread;
		status.status = compat_ptr(q32.status);
		status.poll_cnt = q32.poll_cnt;
		return aipu_job_manager_get_job_status_compat(manager, &status, uarg, filp);
	}
	case AIPU_IOCTL_GET_DRIVER_VERSION32:
		return aipu_ioctl(filp, AIPU_IOCTL_GET_DRIVER_VERSION, (unsigned long)uarg);
	case AIPU_IOCTL_QUERY_STATUS:
	case AIPU_IOCTL_GET_DRIVER_VERSION:
		return -ENOTTY;
	/* Commands with no user pointer argument */
	case AIPU_IOCTL_DISABLE_SRAM:
	case AIPU_IOCTL_ENABLE_SRAM:
	case AIPU_IOCTL_ABORT_CMD_POOL:
	case AIPU_IOCTL_DISABLE_TICK_COUNTER:
	case AIPU_IOCTL_ENABLE_TICK_COUNTER:
		return aipu_ioctl(filp, cmd, 0);
	/* Fixed-layout ABI commands (identical layout on AArch64 and ARM32 EABI) */
	case AIPU_IOCTL_QUERY_CAP:
	case AIPU_IOCTL_QUERY_PARTITION_CAP:
	case AIPU_IOCTL_REQ_BUF:
	case AIPU_IOCTL_FREE_BUF:
	case AIPU_IOCTL_SCHEDULE_JOB:
	case AIPU_IOCTL_KILL_TIMEOUT_JOB:
	case AIPU_IOCTL_REQ_IO:
	case AIPU_IOCTL_GET_HW_STATUS:
	case AIPU_IOCTL_CONFIG_CLUSTERS:
	case AIPU_IOCTL_ALLOC_DMA_BUF:
	case AIPU_IOCTL_FREE_DMA_BUF:
	case AIPU_IOCTL_GET_DMA_BUF_INFO:
	case AIPU_IOCTL_ATTACH_DMA_BUF:
	case AIPU_IOCTL_DETACH_DMA_BUF:
	case AIPU_IOCTL_ALLOC_GRID_ID:
	case AIPU_IOCTL_ALLOC_GROUP_ID:
	case AIPU_IOCTL_FREE_GROUP_ID:
	case AIPU_IOCTL_GET_CLUSTER_STATUS:
	case AIPU_IOCTL_GET_RUNNING_JOB_THREAD_ID:
	case AIPU_IOCTL_ALLOC_SFLAG_ID:
	case AIPU_IOCTL_FREE_SFLAG_ID:
	case AIPU_IOCTL_REBIND_DMA_BUF:
	case AIPU_IOCTL_BIND_DMA_BUF:
	case AIPU_IOCTL_WBUF_ALLOC:
	case AIPU_IOCTL_WBUF_FREE:
	case AIPU_IOCTL_SLOT_ALLOC:
	case AIPU_IOCTL_SLOT_FREE:
	case AIPU_IOCTL_SLOT_MAP:
	case AIPU_IOCTL_BUF_CACHE_INVALID:
	case AIPU_IOCTL_BUF_CACHE_FLUSH:
	case AIPU_IOCTL_WAIT_STATUS:
	case AIPU_IOCTL_SUBMIT_WAIT:
	case AIPU_IOCTL_SUBMIT_FENCE:
		return aipu_ioctl(filp, cmd, (unsigned long)uarg);
	default:
		return -ENOTTY;
	}
}
#endif

static void aipu_abi_build_checks(void)
{
	BUILD_BUG_ON(sizeof(struct aipu_job_desc) != 144);
	BUILD_BUG_ON(sizeof(struct aipu_job_status_desc) != 56);
	BUILD_BUG_ON(sizeof(struct aipu_wait_status) != 40);
	BUILD_BUG_ON(offsetof(struct aipu_wait_status, timeout_ns) != 8);
	BUILD_BUG_ON(offsetof(struct aipu_wait_status, statuses) != 16);
	BUILD_BUG_ON(offsetof(struct aipu_wait_status, max_count) != 24);
	BUILD_BUG_ON(offsetof(struct aipu_wait_status, completed_count) != 28);
	BUILD_BUG_ON(offsetof(struct aipu_wait_status, flags) != 32);
	BUILD_BUG_ON(offsetof(struct aipu_wait_status, reserved) != 36);
	BUILD_BUG_ON(sizeof(struct aipu_submit_wait) != 216);
	BUILD_BUG_ON(offsetof(struct aipu_submit_wait, status) != 144);
	BUILD_BUG_ON(offsetof(struct aipu_submit_wait, timeout_ns) != 200);
	BUILD_BUG_ON(offsetof(struct aipu_submit_wait, flags) != 208);
	BUILD_BUG_ON(offsetof(struct aipu_submit_wait, reserved) != 212);
	BUILD_BUG_ON(sizeof(struct aipu_submit_fence) != 160);
	BUILD_BUG_ON(offsetof(struct aipu_submit_fence, in_fence_fd) != 144);
	BUILD_BUG_ON(offsetof(struct aipu_submit_fence, out_fence_fd) != 148);
	BUILD_BUG_ON(offsetof(struct aipu_submit_fence, flags) != 152);
	BUILD_BUG_ON(offsetof(struct aipu_submit_fence, reserved) != 156);
#ifdef CONFIG_COMPAT
	BUILD_BUG_ON(sizeof(struct aipu_job_status_query32) != 16);
#endif
}

static const struct file_operations aipu_fops = {
	.owner = THIS_MODULE,
	.open = aipu_open,
	.poll = aipu_poll,
	.unlocked_ioctl = aipu_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = aipu_compat_ioctl,
#endif
	.mmap = aipu_mmap,
	.release = aipu_release,
};

/**
 * @armchina_aipu_probe() - probe operation for platfom driver provided by ArmChina
 * @p_dev: pointer to the AIPU platform device struct.
 *
 * This function should be called in a SoC vendor provided xx_aipu_probe() function,
 * which is registered to the platfom_driver struct; if no such xx_aipu_probe() is provided,
 * SoC vendor should directly register this function to the platfom_driver struct.
 *
 * Return: 0 on success and error code otherwise.
 */
int armchina_aipu_probe(struct platform_device *p_dev)
{
	int ret = 0;
	struct device *dev = &p_dev->dev;
	struct aipu_partition *partition = NULL;
	u32 id = 0;

	aipu_abi_build_checks();

	/* create & init aipu priv struct shared by all clusters/cores */
	if (!aipu) {
		aipu = devm_kzalloc(dev, sizeof(*aipu), GFP_KERNEL);
		if (!aipu)
			return -ENOMEM;

		dev_info(dev, "AIPU KMD (v%s) probe start...\n", KMD_VERSION);

		ret = init_aipu_priv(aipu, p_dev, &aipu_fops);
		if (ret) {
			/*
			 * the devm allocation dies with this
			 * failed probe; keeping the global would hand the
			 * next bind freed memory.
			 */
			aipu = NULL;
			return ret;
		}
	}

	/*
	 * outside the !aipu block: sky1_npu_probe() stores its own
	 * struct in drvdata before calling here, and every consumer
	 * (sysfs handlers, core-count update) reads the slot as aipu_priv.
	 */
	platform_set_drvdata(p_dev, aipu);

	device_property_read_u32(dev, "core-id", &id);

	/*
	 * a guard instead of the WARN_ON, per upstream 4.3.0 --
	 * but failing where upstream silently skips creation and returns
	 * success with no /dev/aipu behind it.
	 */
	if (!aipu->ops) {
		ret = -EINVAL;
		goto out_clean;
	}
	partition = aipu->ops->create_partitions(aipu, id, p_dev);
	if (IS_ERR(partition)) {
		ret = PTR_ERR(partition);
		goto out_clean;
	}

	goto finish;

out_clean:
	armchina_aipu_remove(p_dev);

finish:
	return ret;
}
EXPORT_SYMBOL(armchina_aipu_probe);

/**
 * @armchina_aipu_remove() - remove operation for platfom driver provided by ArmChina
 * @p_dev: pointer to the AIPU platform device struct
 *
 * This function should be called in a SoC vendor provided xx_aipu_remove() function,
 * which is registered to the platfom_driver struct; if no such xx_aipu_remove() is provided,
 * this function should be directly registered to the platfom_driver struct.
 *
 * Return: 0 on success and error code otherwise.
 */
int armchina_aipu_remove(struct platform_device *p_dev)
{
	struct aipu_priv *priv = aipu;

	/*
	 * the aipu_priv is devm memory: it is freed when this
	 * unbind completes. A stale global made a re-bind skip the !aipu
	 * branch in probe entirely -- no init_aipu_priv(), no
	 * platform_set_drvdata() -- so the job manager dereferenced its
	 * freed partitions (the config_clusters+0x94 kdump) and every
	 * drvdata consumer type-confused sky1's private struct.
	 */
	aipu = NULL;

	if (!priv || !priv->is_init)
		return 0;
	return deinit_aipu_priv(priv);
}
EXPORT_SYMBOL(armchina_aipu_remove);

/**
 * @armchina_aipu_suspend() - suspend operation for platfom driver provided by ArmChina
 * @p_dev: pointer to the AIPU platform device struct.
 * @state: power state device is entering.
 *
 * This function disables the AIPU clock from SoC level with the disable_clk method
 * registered in SoC probing. SoC vendor can directly register this function to the
 * platfom_driver struct or implements its private xx_aipu_suspend() as a replacement.
 */
int armchina_aipu_suspend(struct platform_device *p_dev, pm_message_t state)
{
	/* aipu was dereferenced before the test below */
	struct aipu_job_manager *manager =
		(aipu && aipu->partitions) ? get_job_manager(aipu->partitions) : NULL;

	if (!manager) {
		pr_err("suspend: npu driver is not ready.\n");
		return 0;
	}

	return aipu_job_manager_suspend(manager);
}
EXPORT_SYMBOL(armchina_aipu_suspend);

/**
 * @armchina_aipu_resume() - resume operation for platfom driver provided by ArmChina
 * @p_dev: pointer to the AIPU platform device struct.
 *
 * This function enables the AIPU clock from SoC level with the enable_clk method
 * registered in SoC probing, and enable AIPU interrupts. SoC vendor should directly
 * register this function to the platfom_driver struct, or implements its private
 * xx_aipu_resume() calls this function.
 */
int armchina_aipu_resume(struct platform_device *p_dev)
{
	/* aipu was dereferenced before the test below */
	struct aipu_job_manager *manager =
		(aipu && aipu->partitions) ? get_job_manager(aipu->partitions) : NULL;

	if (!manager) {
		pr_err("resume: npu driver is not ready.\n");
		return 0;
	}

	return aipu_job_manager_resume(manager);
}
EXPORT_SYMBOL(armchina_aipu_resume);

/**
 * @armchina_aipu_alloc_dma_buf() - allocate a dma-buf buffer for other importers
 * @request: buffer allocation request struct.
 *
 */
int armchina_aipu_alloc_dma_buf(struct aipu_dma_buf_request *request)
{
	struct aipu_priv *priv = armchina_aipu_try_get_live();
	int ret;

	if (!priv)
		return -ENODEV;

	ret = aipu_alloc_dma_buf(&priv->mm, request);
	armchina_aipu_users_put();
	return ret;
}
EXPORT_SYMBOL(armchina_aipu_alloc_dma_buf);

/**
 * @armchina_aipu_free_dma_buf() - free a dma-buf buffer
 * @fd: file descriptor related to a buffer allocated by armchina_aipu_alloc_dma_buf.
 *
 */
int armchina_aipu_free_dma_buf(int fd)
{
	struct aipu_priv *priv = armchina_aipu_try_get_live();
	int ret;

	if (!priv)
		return -ENODEV;

	ret = aipu_free_dma_buf(&priv->mm, fd);
	armchina_aipu_users_put();
	return ret;
}
EXPORT_SYMBOL(armchina_aipu_free_dma_buf);
