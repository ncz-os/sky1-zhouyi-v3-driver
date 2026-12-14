// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#include <linux/slab.h>
#include <linux/of_address.h>
#include <linux/pm_runtime.h>
#include <linux/version.h>
#include "aipu_priv.h"
#include "aipu_common.h"
#include "config.h"
#include "v3.h"

static int init_misc_dev(struct aipu_priv *aipu)
{
	aipu->misc.minor = MISC_DYNAMIC_MINOR;
	aipu->misc.name = "aipu";
	aipu->misc.fops = aipu->aipu_fops;
	aipu->misc.mode = 0660;
	return misc_register(&aipu->misc);
}

static void deinit_misc_dev(struct aipu_priv *aipu)
{
	if (aipu && aipu->misc.fops) {
		misc_deregister(&aipu->misc);
		memset(&aipu->misc, 0, sizeof(aipu->misc));
	}
}

/**
 * @init_aipu_priv() - initialize an input AIPU private data struct
 * @aipu:  pointer to the aipu private struct to be initialized
 * @p_dev: pointer to the platform device struct
 * @fops:  pointer to the file_operations struct
 *
 * This function should be called while driver probing. It should be called
 * only one time.
 *
 * Return: 0 on success and error code otherwise.
 */
int init_aipu_priv(struct aipu_priv *aipu, struct platform_device *p_dev,
		   const struct file_operations *fops)
{
	int ret = 0;
	int version = 0;
	int config = 0;
	int revision = 0;

	if (!aipu || !p_dev || !fops)
		return -EINVAL;

	if (aipu->is_init)
		return 0;

	aipu->dev = &p_dev->dev;
	aipu->aipu_fops = fops;
	aipu->reset_delay_us = AIPU_CONFIG_DEFAULT_RESET_DELAY_US;

	/* init during partitions creation */
	aipu->partition_cnt = 0;
	aipu->cluster_cnt = 0;
	aipu->max_partition_cnt = 0;
	aipu->max_cmd_pool_cnt = 0;
	aipu->partitions = NULL;
	aipu->irq_obj = NULL;
	aipu->reg.kern = NULL;
	aipu->reg.phys = 0;
	aipu->reg.size = 0;
	aipu->ops = NULL;
	atomic_set(&aipu->hw_powered, 0);
	INIT_WORK(&aipu->deferred_reclaim_work, armchina_aipu_deferred_reclaim_work);

	/*
	 * a failed detect used to fall through and be reported as
	 * "unidentified hardware version number: 0" -- the wrong diagnosis for
	 * a mapping failure. Detect logs its own cause; stop here.
	 */
	ret = zhouyi_detect_aipu_version(p_dev, &version, &config, &revision);
	if (ret)
		goto finish;
	dev_dbg(aipu->dev, "AIPU core0 ISA version %d, configuration %d\n", version, config);
	aipu->version = version;
	aipu->revision = revision;

#ifdef CONFIG_ARMCHINA_NPU_ARCH_V3
	if (version == AIPU_ISA_VERSION_ZHOUYI_V3)
		aipu->ops = get_v3_priv_ops();
#endif

	if (!aipu->ops) {
		ret = -EINVAL;
		dev_err(aipu->dev, "unidentified hardware version number: %d\n", version);
		goto finish;
	}

	ret = init_misc_dev(aipu);
	if (ret)
		goto finish;

	ret = aipu_init_mm(&aipu->mm, p_dev, version);
	if (ret)
		goto err_deinit_misc;

	ret = init_aipu_job_manager(&aipu->job_manager, &aipu->mm, aipu);
	if (ret)
		goto err_deinit_mm;

	aipu->is_init = true;
	goto finish;

	/*
	 * staged: the full deinit_aipu_priv() tears down
	 * subsystems this function never built, which is safe only while
	 * every sub-struct happens to survive teardown from all-zeroes.
	 */
err_deinit_mm:
	aipu_deinit_mm(&aipu->mm);
err_deinit_misc:
	deinit_misc_dev(aipu);

finish:
	return ret;
}

/**
 * @brief deinit an AIPU private data struct
 * @aipu: pointer to the aipu private struct initialized in init_aipu_priv()
 *
 * Return: 0 on success and error code otherwise.
 */
int deinit_aipu_priv(struct aipu_priv *aipu)
{
	bool hw_was_powered = false;
	bool hw_quiesced = true;
	bool allow_mmio = false;
	int rpm_ret = 0;
	u32 p;

	if (!aipu)
		return 0;

	/*
	 * Explicit powered-aware shutdown ordering:
	 * 1. Block new opens/ioctls/submissions and remove device node.
	 * 2. Remove and synchronize sysfs attributes BEFORE masking IRQs or
	 *    unmapping MMIO so no sysfs handler can race teardown.
	 * 3. Pin runtime-PM active state ONLY if already active (never waking
	 *    an already-suspended device; waiting via pm_runtime_barrier() if a
	 *    suspend is in flight) so workers flushed in step 5 cannot drop the
	 *    last PM ref and power off registers before step 6 finishes.
	 * 4. Prepare removal: only touch hardware MMIO if powered (skip MMIO
	 *    completely when already runtime-suspended), quiesce or
	 *    global-soft-reset active hardware, lock irq_disabled/retain_stopped,
	 *    mask IRQs with readback, and clear hw_powered.
	 * 5. Free the IRQ (synchronizing hard IRQs) and flush/destroy its BH WQ,
	 *    then drain fence, mandatory recovery, deadline, retention (with
	 *    final timer cancel), orphan, and deferred-reclaim workers.
	 * 6. Re-verify final hardware IRQ mask ONLY while still pinned powered,
	 *    then release the temporary runtime-PM active pin without idling.
	 * 7. If mandatory soft-reset failed to quiesce hardware, isolate DMA
	 *    FIRST (detach/destroy exclusive IOMMU domain so SMMU aborts any
	 *    residual DMA; on non-IOMMU fallback mark hw_dma_unquiesced so
	 *    live DMA buffers are never returned to the allocator) before
	 *    tearing down partitions, job manager, and MM.
	 */
	aipu->is_init = 0;
	deinit_misc_dev(aipu);

	aipu_mm_destroy_sysfs_attrs(&aipu->mm);
	if (aipu->partitions) {
		for (p = 0; p < aipu->partition_cnt; p++)
			aipu_common_destroy_attr(aipu->partitions[p].dev,
						 &aipu->partitions[p].reg_attr);
	}

	if (aipu->dev) {
#if KERNEL_VERSION(6, 9, 0) <= LINUX_VERSION_CODE
		rpm_ret = pm_runtime_get_if_active(aipu->dev);
#else
		rpm_ret = pm_runtime_get_if_active(aipu->dev, true);
#endif
		if (rpm_ret == 0)
			pm_runtime_barrier(aipu->dev);
		allow_mmio = (rpm_ret > 0) || (rpm_ret == -EINVAL);
	}

	hw_quiesced = aipu_job_manager_prepare_remove(&aipu->job_manager, allow_mmio,
						      &hw_was_powered);

	if (aipu->irq_obj) {
		aipu_destroy_irq_object(aipu->irq_obj);
		aipu->irq_obj = NULL;
	}

	aipu_job_manager_quiesce_work(&aipu->job_manager);

	if (hw_was_powered && aipu->partitions && aipu->reg.kern) {
		for (p = 0; p < aipu->partition_cnt; p++) {
			if (aipu->partitions[p].ops &&
			    aipu->partitions[p].ops->disable_interrupt)
				aipu->partitions[p].ops->disable_interrupt(&aipu->partitions[p]);
		}
	}

	if (rpm_ret > 0 && aipu->dev)
		pm_runtime_put_noidle(aipu->dev);

	if (hw_quiesced) {
		/*
		 * Hardware is confirmed quiescent and all IRQs/workers have
		 * stopped: teardown may now release DMA mappings and pages.
		 */
		WRITE_ONCE(aipu->mm.hw_quiesced_for_teardown, true);
	} else {
		/*
		 * Mandatory soft-reset failed to confirm hardware quiescence.
		 * Unconditionally mark hw_dma_unquiesced on BOTH IOMMU and
		 * non-IOMMU paths so NO backing pages (native buffers, coherent
		 * regions, weight buffers, DMA-BUF exports, or deferred/quarantined
		 * blocks) are ever returned to the kernel allocator, regardless
		 * of host SMMU default-domain policy after detachment.
		 */
		WRITE_ONCE(aipu->mm.hw_dma_unquiesced, true);
		if (aipu->mm.owns_iommu_domain) {
			dev_err(aipu->dev,
				"remove: hardware unquiesced after failed soft-reset; unmapping active IOVAs, detaching exclusive IOMMU domain, and retaining all live DMA backing pages\n");
			aipu_mm_isolate_dma(&aipu->mm);
		} else {
			dev_err(aipu->dev,
				"remove: hardware unquiesced without exclusive IOMMU; retaining all live DMA backing pages\n");
		}
	}

	if (aipu->ops && aipu->ops->destroy_partitions)
		aipu->ops->destroy_partitions(aipu);
	deinit_aipu_job_manager(&aipu->job_manager);
	armchina_aipu_drain_deferred_reclaim(aipu, true);
	aipu_deinit_mm(&aipu->mm);

	return 0;
}

/**
 * @aipu_priv_get_version() - get AIPU hardware version number wrapper
 * @aipu: pointer to the aipu private struct initialized in init_aipu_priv()
 *
 * Return: AIPU ISA version
 */
int aipu_priv_get_version(struct aipu_priv *aipu)
{
	if (likely(aipu))
		return aipu->version;
	return 0;
}

/**
 * @aipu_priv_get_partition_cnt() - get AIPU partition count
 *        For V1/V2, a *partition* represents an AIPU core
 *        For V3, a *partition* represents a group of AIPU clusters in the same power domain
 * @aipu: pointer to the aipu private struct initialized in init_aipu_priv()
 *
 * Return AIPU partition count
 */
int aipu_priv_get_partition_cnt(struct aipu_priv *aipu)
{
	if (likely(aipu))
		return aipu->partition_cnt;
	return 0;
}

/**
 * @aipu_priv_query_partition_capability() - query AIPU capability wrapper (per partition)
 * @aipu: pointer to the aipu private struct initialized in init_aipu_priv()
 * @cap:  pointer to the capability struct
 *
 * Return: 0 on success and error code otherwise.
 */
int aipu_priv_query_partition_capability(struct aipu_priv *aipu, struct aipu_partition_cap *cap)
{
	int id = 0;
	struct aipu_partition *partition = NULL;
	int iter = 0;
	u32 core_cnt = 0;
	u32 en_core_cnt = 0;

	if (unlikely(!aipu || !cap))
		return -EINVAL;

	for (id = 0; id < aipu->partition_cnt; id++) {
		partition = &aipu->partitions[id];
		cap[id].id = id;
		cap[id].arch = partition->arch;
		cap[id].version = partition->version;
		cap[id].config = partition->config;
		cap[id].info.reg_base = partition->reg->phys;
		cap[id].cluster_cnt = min_t(u32, partition->cluster_cnt,
					    ARRAY_SIZE(cap[id].clusters));
		for (iter = 0; iter < cap[id].cluster_cnt; iter++) {
			core_cnt = partition->clusters[iter].core_cnt;
			en_core_cnt = atomic_read(&partition->clusters[iter].en_core_cnt);

			cap[id].clusters[iter].core_cnt = core_cnt;
			cap[id].clusters[iter].en_core_cnt = en_core_cnt;
			cap[id].clusters[iter].tec_cnt = partition->clusters[iter].tec_cnt;
		}
	}

	return 0;
}

/**
 * @aipu_priv_query_capability() - query AIPU capability wrapper (multi-partition common capability)
 * @aipu: pointer to the aipu private struct initialized in init_aipu_priv()
 * @cap:  pointer to the capability struct
 *
 * Return: 0 on success and error code otherwise.
 */
int aipu_priv_query_capability(struct aipu_priv *aipu, struct aipu_cap *cap)
{
	int id = 0;
	struct aipu_partition_cap *ins_cap = NULL;

	if (unlikely(!aipu || !cap))
		return -EINVAL;

	memset(cap, 0, sizeof(*cap));
	cap->partition_cnt = aipu_priv_get_partition_cnt(aipu);
	if (!cap->partition_cnt || !aipu->partitions)
		return -ENODEV;
	cap->is_homogeneous = 1;
	cap->asid_cnt = aipu_mm_get_asid_cnt(&aipu->mm);

	ins_cap = kcalloc(cap->partition_cnt, sizeof(*ins_cap), GFP_KERNEL);
	if (!ins_cap)
		return -ENOMEM;

	aipu_priv_query_partition_capability(aipu, ins_cap);
	for (id = 1; id < cap->partition_cnt; id++) {
		if (ins_cap[id].arch != ins_cap[id - 1].arch ||
		    ins_cap[id].version != ins_cap[id - 1].version ||
		    ins_cap[id].config != ins_cap[id - 1].config) {
			cap->is_homogeneous = 0;
			break;
		}
	}

	if (cap->is_homogeneous)
		cap->partition_cap = ins_cap[0];

	aipu_mm_get_asid(&aipu->mm, cap);
	aipu_mm_get_gm(&aipu->mm, cap);
	cap->dtcm_base = aipu->partitions[0].dtcm_base;
	cap->dtcm_size = aipu->partitions[0].dtcm_size;

	kfree(ins_cap);
	return 0;
}

/**
 * @aipu_priv_io_rw() - AIPU external register read/write wrapper
 * @aipu:   pointer to the aipu private struct initialized in init_aipu_priv()
 * @io_req: pointer to the io_req struct
 *
 * Return: 0 on success and error code otherwise.
 */
int aipu_priv_io_rw(struct aipu_priv *aipu, struct aipu_io_req *io_req)
{
	int ret = -EINVAL;
	int id = 0;

	if (!aipu || !io_req || io_req->partition_id >= aipu->partition_cnt)
		return ret;

	id = io_req->partition_id;
	return aipu->partitions[id].ops->io_rw(&aipu->partitions[id], io_req);
}

/**
 * @aipu_priv_check_status() - check if aipu status is ready for usage
 * @aipu: pointer to the aipu private struct initialized in init_aipu_priv()
 *
 * Return: 0 on success and error code otherwise.
 */
int aipu_priv_check_status(struct aipu_priv *aipu)
{
	/*
	 * is_init alone is not "ready": it goes true at the end
	 * of init_aipu_priv(), but the partitions are published only when
	 * create_partitions() completes -- and the misc device is registered
	 * (0660) in between, so an ioctl in that window used to reach
	 * partitions[0] == NULL. partitions is the last field the
	 * probe path publishes; requiring it closes the window at the one
	 * predicate every entry point already routes through.
	 */
	if (aipu && aipu->is_init && aipu->partitions)
		return 0;
	return -EINVAL;
}

inline struct aipu_job_manager *get_job_manager(struct aipu_partition *partition)
{
	if (partition && partition->priv)
		return &partition->priv->job_manager;
	return NULL;
}
