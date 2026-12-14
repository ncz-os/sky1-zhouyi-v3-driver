// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#include <linux/platform_device.h>
#include <linux/of.h>
#include "aipu_priv.h"
#include "aipu_partition.h"
#include "aipu_common.h"
#include "zhouyi.h"
#include "v3.h"

static int init_aipu_partition(struct aipu_partition *partition, u32 *clusters, int tot_cluster,
			       struct platform_device *p_dev)
{
	int ret = 0;
	u32 cluster_cnt = 0;
	u32 iter = 0;
	u32 val = 0;
	u32 gm_ctrl = 0;

	if (!partition || !clusters || !p_dev || !tot_cluster)
		return -EINVAL;

	if (WARN_ON(!partition->priv))
		return -EINVAL;

	partition->arch = AIPU_ARCH_ZHOUYI;
	partition->dev = &p_dev->dev;
	partition->reg = &partition->priv->reg;
	partition->irq_obj = partition->priv->irq_obj;
	mutex_init(&partition->reset_lock);
	mutex_init(&partition->page_lock);
	partition->ops = get_zhouyi_v3_ops();

	/* unused fields */
	partition->reg_attr = NULL;
	partition->config = 0;
	partition->max_sched_num = 0;
	partition->dtcm_base = 0;
	partition->dtcm_size = 0;
	atomic_set(&partition->disable, 0);

	/* get clusters of this partition */
	for (iter = 0; iter < tot_cluster; iter++) {
		if (partition->id == clusters[2 * iter + 1]) {
			cluster_cnt++;
			partition->clusters[cluster_cnt - 1].id = clusters[2 * iter];
			aipu_read32(partition->reg, CLUSTER_CONFIG_REG(clusters[2 * iter]), &val);
			partition->clusters[cluster_cnt - 1].core_cnt = GET_AIPU_CORE_NUM(val);
			partition->clusters[cluster_cnt - 1].max_en_core_cnt = GET_AIPU_CORE_NUM(val);
			atomic_set(&partition->clusters[cluster_cnt - 1].en_core_cnt,
				   GET_AIPU_CORE_NUM(val));
			partition->clusters[cluster_cnt - 1].tec_cnt = GET_TEC_NUM(val);

			/*
			 * the misc device is already public while
			 * this runs, and zhouyi_v3_read_cluster_status() holds
			 * page_lock for the identical select/read/disable
			 * window -- this probe-time instance must too.
			 */
			mutex_lock(&partition->page_lock);
			aipu_write32(partition->reg, DEBUG_PAGE_SELECTION_REG,
				     SELECT_DEBUG_CORE(0, 0));
			aipu_read32(partition->reg, DEBUG_CLUSTER_GM_CONTROL, &gm_ctrl);
			aipu_write32(partition->reg, DEBUG_PAGE_SELECTION_REG, DISABLE_DEBUG);
			mutex_unlock(&partition->page_lock);
			partition->clusters[cluster_cnt - 1].gm_bytes = get_gm_size(gm_ctrl);
			ret = aipu_mm_init_gm(&partition->priv->mm,
					      partition->clusters[cluster_cnt - 1].gm_bytes);
		}
	}

	partition->cluster_cnt = cluster_cnt;
	partition->ops->initialize(partition);

	partition->is_init = true;
	return ret;
}

static struct aipu_partition *v3_create_partitions(struct aipu_priv *aipu,
						   int id, struct platform_device *p_dev)
{
	int ret = 0;
	int version = 0;
	struct aipu_partition *partitions = NULL;
	u32 *cluster_arr = NULL;
	u32 cluster_cnt = 0;
	u32 partition_cnt = 1;
	u32 iter = 0;
	u32 build_info = 0;

	if (!aipu || !p_dev)
		return ERR_PTR(-EINVAL);

	/*
	 * init_aipu_priv() already detected the version through a
	 * full map/read/unmap of this same register window; reuse its result
	 * instead of mapping the window a second time.
	 */
	version = aipu->version;
	dev_info(&p_dev->dev, "AIPU detected: zhouyi-v3\n");

	WARN_ON(!aipu->is_init);

	/*
	 * Cluster-partition attribute should be in the following format:
	 *	cluster-partition = <cluster_id0 partition_idx>, <cluster_id1 partition_idy>,
	 *			    <cluster_id2 partition_idz>, ...;
	 * Both ids of clusters and partitions should be u32 numbered as 0, 1, 2, 3, ...
	 * One cluster should only be within one partition.
	 */
	ret = device_property_count_u32(&p_dev->dev, "cluster-partition");
	if (ret <= 0) {
		/*
		 * the old "use the default config (1 cluster)"
		 * fallback could never work: it re-read the same absent
		 * property four lines down and failed anyway. Fail
		 * with the honest cause instead.
		 */
		dev_err(&p_dev->dev,
			"check your dts or acpi table: no cluster-partition property");
		return ERR_PTR(-EINVAL);
	}

	cluster_cnt = ret >> 1;
	WARN_ON(!cluster_cnt);

	cluster_arr = devm_kzalloc(&p_dev->dev, cluster_cnt * 2 * sizeof(u32), GFP_KERNEL);
	if (!cluster_arr)
		return ERR_PTR(-ENOMEM);

	if (device_property_read_u32_array(&p_dev->dev, "cluster-partition", cluster_arr,
			cluster_cnt * 2)) {
		dev_err(&p_dev->dev, "check your dts or acpi table: read cluster-partition failed");
		partitions = ERR_PTR(-EINVAL);
		goto finish;
	}

	for (iter = 0; iter < cluster_cnt; iter++) {
		if (cluster_arr[2 * iter + 1] > (partition_cnt - 1))
			partition_cnt = cluster_arr[2 * iter + 1] + 1;
	}

	partitions = devm_kzalloc(&p_dev->dev, sizeof(*partitions) * partition_cnt, GFP_KERNEL);
	if (!partitions) {
		partitions = ERR_PTR(-ENOMEM);
		goto finish;
	}

	/* register base and interrupt are shared among all partitions */
	/* do this before calling init_aipu_partition() */
	ret = aipu_common_init_reg_irq(p_dev, &partitions[0], &aipu->reg, &aipu->irq_obj);
	if (ret) {
		partitions = ERR_PTR(ret);
		goto finish;
	}

	/* global soft-reset before per partition config */
	ret = aipu->ops->global_soft_reset(aipu);
	if (ret) {
		dev_err(&p_dev->dev, "[init partition] global soft reset failed");
		goto err_unwind_reg_irq;
	}

	aipu_read32(&aipu->reg, TSM_BUILD_INFO_REG, &build_info);
	aipu->max_partition_cnt = GET_MAX_PARTITION_NUM(build_info);
	aipu->max_cmd_pool_cnt = GET_MAX_CMD_POOL_NUM(build_info);

	/*
	 * these bounds were WARN_ON'ed and then used: a
	 * cluster-partition table past the hardware's limits overflowed
	 * partition->clusters[8] and misconfigured the TSM regardless.
	 */
	if (partition_cnt > aipu->max_partition_cnt ||
	    partition_cnt > aipu->max_cmd_pool_cnt ||
	    cluster_cnt > MAX_CLUSTER_NUM) {
		dev_err(&p_dev->dev,
			"invalid cluster-partition: %u partitions (hw max %u, cmd pools %u), %u clusters (max %u)",
			partition_cnt, aipu->max_partition_cnt,
			aipu->max_cmd_pool_cnt, cluster_cnt, MAX_CLUSTER_NUM);
		ret = -EINVAL;
		goto err_unwind_reg_irq;
	}

	/* check if clusters are all present after reg init */
	for (iter = 0; iter < cluster_cnt; iter++) {
		u32 hw_id = cluster_arr[2 * iter];
		u32 cluster_cfg = 0;

		if (hw_id >= MAX_CLUSTER_NUM) {
			dev_err(&p_dev->dev,
				"invalid AIPU cluster ID #%u (max %u)\n",
				hw_id, MAX_CLUSTER_NUM - 1);
			ret = -EINVAL;
			goto err_unwind_reg_irq;
		}
		aipu_read32(&aipu->reg, CLUSTER_CONFIG_REG(hw_id), &cluster_cfg);
		if (!IS_CLUSTER_PRESENT(cluster_cfg)) {
			dev_err(&p_dev->dev,
				"AIPU cluster #%u was not found but registered in dts\n", hw_id);
			ret = -EINVAL;
			goto err_unwind_reg_irq;
		}
	}

	for (iter = 0; iter < partition_cnt; iter++) {
		partitions[iter].id = iter;
		partitions[iter].priv = aipu;
		partitions[iter].version = version;
		ret = init_aipu_partition(&partitions[iter], cluster_arr, cluster_cnt, p_dev);
		if (ret)
			goto init_partition_fail;
	}

	/*
	 * this call can now fail (its two allocations used to go
	 * unchecked into a probe-time NULL deref); order it before the aipu
	 * fields are set so the failure unwind below leaves no stale state.
	 */
	ret = aipu_job_manager_set_partitions_info(&aipu->job_manager, partition_cnt,
						   partitions);
	if (ret)
		goto init_partition_fail;

	aipu->partitions = partitions;
	aipu->partition_cnt = partition_cnt;
	aipu->cluster_cnt = cluster_cnt;
	atomic_set_release(&aipu->hw_powered, 1);

	/*
	 * Publish sysfs attributes ONLY after drvdata, partitions, and MMIO are
	 * fully initialized so concurrent sysfs readers can never observe
	 * partial driver state. Expose ext_registers read-only (0400, no store).
	 */
	aipu_mm_create_sysfs_attrs(&aipu->mm);
	if (IS_ERR(aipu_common_create_attr(partitions[0].dev, &partitions[0].reg_attr,
					   "ext_registers", 0400,
					   aipu_common_ext_register_sysfs_show, NULL))) {
		partitions[0].reg_attr = NULL;
		dev_err(partitions[0].dev, "[init_partition] init sysfs <ext_registers> failed");
	}

	partitions[0].ops->print_hw_id_info(&partitions[0]);
	goto finish;

init_partition_fail:
	aipu_mm_destroy_sysfs_attrs(&aipu->mm);
	for (iter = 0; iter < partition_cnt; iter++)
		aipu_common_destroy_attr(partitions[iter].dev, &partitions[iter].reg_attr);
err_unwind_reg_irq:
	aipu_destroy_irq_object(aipu->irq_obj);
	aipu->irq_obj = NULL;
	deinit_aipu_ioregion(&aipu->reg);
	aipu->reg.phys = 0;
	aipu->reg.kern = NULL;
	aipu->reg.size = 0;
	devm_kfree(&p_dev->dev, partitions);
	partitions = ERR_PTR(ret);

finish:
	devm_kfree(&p_dev->dev, cluster_arr);
	return partitions;
}

static void v3_destroy_partitions(struct aipu_priv *aipu)
{
	int i = 0;

	if (aipu) {
		/* Remove sysfs attributes before unmapping MMIO. */
		aipu_mm_destroy_sysfs_attrs(&aipu->mm);
		if (aipu->partitions) {
			for (i = 0; i < aipu->partition_cnt; i++)
				aipu_common_destroy_attr(aipu->partitions[i].dev,
							 &aipu->partitions[i].reg_attr);
		}
		if (aipu->irq_obj)
			aipu_destroy_irq_object(aipu->irq_obj);
		aipu->irq_obj = NULL;
		if (aipu->reg.kern)
			deinit_aipu_ioregion(&aipu->reg);
		aipu->reg.kern = NULL;
		aipu->reg.phys = 0;
		aipu->reg.size = 0;
	}
}

static int v3_global_soft_reset(struct aipu_priv *aipu)
{
	return zhouyi_soft_reset(&aipu->reg, TSM_SOFT_RESET_REG, aipu->reset_delay_us);
}

static int zhouyi_v3_read_cluster_status(struct aipu_priv *aipu, struct aipu_cluster_status *status)
{
	int i = 1;
	u32 val = 0;

	if (unlikely(!status))
		return -EINVAL;

	if (unlikely(!aipu || !aipu->partitions || !aipu->reg.kern))
		return -ENODEV;

	memset(status, 0, sizeof(*status));

	mutex_lock(&aipu->partitions[0].page_lock);
	aipu_write32(&aipu->reg, DEBUG_PAGE_SELECTION_REG, SELECT_DEBUG_CORE(0, 0));
	aipu_read32(&aipu->reg, DEBUG_CLUSTER_STATUS, &val);
	status->cluster_status = val;
	aipu_read32(&aipu->reg, DEBUG_CORE_STATUS, &val);
	status->core_status = (val >> 4) & 0b1;
	for (; i < atomic_read(&aipu->partitions[0].clusters[0].en_core_cnt); ++i) {
		aipu_write32(&aipu->reg, DEBUG_PAGE_SELECTION_REG, SELECT_DEBUG_CORE(0, i));
		aipu_read32(&aipu->reg, DEBUG_CORE_STATUS, &val);
		status->core_status |= (((val >> 4) & 0b1) << i);
	}
	aipu_write32(&aipu->reg, DEBUG_PAGE_SELECTION_REG, DISABLE_DEBUG);
	mutex_unlock(&aipu->partitions[0].page_lock);
	return 0;
}

static struct aipu_priv_operations v3_priv_ops = {
	.create_partitions = v3_create_partitions,
	.destroy_partitions = v3_destroy_partitions,
	.global_soft_reset = v3_global_soft_reset,
	.get_partition_status = zhouyi_v3_read_cluster_status,
};

struct aipu_priv_operations *get_v3_priv_ops(void)
{
	return &v3_priv_ops;
}
