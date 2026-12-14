// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#include <linux/irqreturn.h>
#include <linux/bitops.h>
#include <linux/capability.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include "aipu_priv.h"
#include "zhouyi.h"
#include "v3.h"
#include "aipu_io.h"
#include "config.h"

static void zhouyi_v3_set_partition(struct aipu_partition *partition, u32 cluster_id)
{
	u32 val = 0;

	aipu_read32(partition->reg, CLUSTER_CONFIG_REG(cluster_id), &val);
	aipu_write32(partition->reg, CLUSTER_CONTROL_REG(cluster_id),
		     ENABLE_CLUSTER(partition->id, GET_NUMS(val)));
}

static void zhouyi_v3_enable_core_cnt(struct aipu_partition *partition, u32 cluster_idx,
				      u32 en_core_cnt)
{
	u32 hw_id = 0;
	u32 val = 0;
	u32 nums = 0;
	u32 config = 0;
	u32 status = 0;

	if (!partition || cluster_idx >= partition->cluster_cnt ||
	    cluster_idx >= ARRAY_SIZE(partition->clusters))
		return;

	hw_id = partition->clusters[cluster_idx].id;
	aipu_read32(partition->reg, CLUSTER_CONFIG_REG(hw_id), &val);
	nums = GET_NUMS(val);
	config = CONFIG_CLUSTER(partition->id, en_core_cnt, GET_AIFF_NUM(nums),
				GET_TEC_NUM(nums));

	aipu_write32(partition->reg, CLUSTER_CONTROL_REG(hw_id), config);

	aipu_read32(partition->reg, TSM_STATUS_REG, &status);
	if (!en_core_cnt && IS_CMD_FAIL(status))
		aipu_write32(partition->reg, TSM_STATUS_REG, CLEAR_CMD_FAIL(status));

	atomic_set(&partition->clusters[cluster_idx].en_core_cnt, en_core_cnt);
	dev_info(partition->dev, "configure cluster #%u (hw #%u) done: en_core_cnt %u (0x%x)\n",
		 cluster_idx, hw_id, en_core_cnt, config);
}

static void zhouyi_v3_enable_interrupt(struct aipu_partition *partition, bool en_tec_intr)
{
	u32 cmd_pool_id = partition->id;
	u32 flag = EN_CORE_INTR | EN_CLUSTER_INTR | EN_ALL_TYPE_INTRS_V3;

	if (unlikely(!partition || !partition->priv ||
		     partition->priv->job_manager.irq_disabled))
		return;

	if (en_tec_intr)
		flag |= EN_TEC_INTR;

	dev_dbg(partition->dev, "configure interrupt flag 0x%x\n", flag);
	aipu_write32(partition->reg, CMD_POOL_INTR_CTRL_REG(cmd_pool_id), flag);
}

static void zhouyi_v3_config_partition_cmd_pool(struct aipu_partition *partition)
{
	u32 cmd_pool_id = partition->id;

	aipu_write32(partition->reg, CMD_POOL_CONFIG_REG(cmd_pool_id),
		     CONFIG_COMMAND_POOL(partition->id));
	aipu_write32(partition->reg, CMD_POOL_SECURE_REG_REG(cmd_pool_id), SET_NONSECURE_MODE);
}

static int zhouyi_v3_disable_interrupt(struct aipu_partition *partition)
{
	u32 cmd_pool_id = partition->id;
	u32 readback = ~0U;
	int ret;

	ret = aipu_write32(partition->reg, CMD_POOL_INTR_CTRL_REG(cmd_pool_id),
			   DISABLE_ALL_INTRS);
	if (ret)
		return ret;

	/* Posted-write readback verifies hardware latched the disabled mask. */
	ret = aipu_read32(partition->reg, CMD_POOL_INTR_CTRL_REG(cmd_pool_id), &readback);
	if (ret)
		return ret;
	if (readback != DISABLE_ALL_INTRS) {
		dev_err(partition->dev,
			"cmd pool #%u interrupt mask readback mismatch (0x%x != 0x%x)\n",
			cmd_pool_id, readback, DISABLE_ALL_INTRS);
		return -EIO;
	}
	return 0;
}

#define V3_STALE_IRQ_MASK \
	(CLEAR_CMD_POOL_DONE | CLEAR_CMD_POOL_EXCEPTION | \
	 CLEAR_CMD_POOL_FAULT | CLEAR_CMD_POOL_ERROR | CLEAR_CMD_POOL_SIGNAL)

static int zhouyi_v3_clear_stale_irq(struct aipu_partition *partition)
{
	u32 status = 0;
	int ret;

	if (!partition || !partition->reg || !partition->reg->kern)
		return -EINVAL;

	ret = aipu_read32(partition->reg, CMD_POOL_INTR_STATUS_REG(partition->id), &status);
	if (ret)
		return ret;
	if (!(status & V3_STALE_IRQ_MASK) && !IS_IRQ_TO_HANDLE(status))
		return 0;

	if (IS_FAULT_IRQ(status)) {
		ret = aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
				   CLEAR_CMD_POOL_FAULT);
		if (ret)
			return ret;
		ret = aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
				   CLEAR_CMD_POOL_DONE);
		if (ret)
			return ret;
	} else if (IS_DONE_IRQ(status)) {
		ret = aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
				   CLEAR_CMD_POOL_DONE);
		if (ret)
			return ret;
	}
	if (IS_ERROR_IRQ(status)) {
		ret = aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
				   CLEAR_CMD_POOL_ERROR);
		if (ret)
			return ret;
	}
	if (IS_EXCEPTION_IRQ(status)) {
		ret = aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
				   CLEAR_CMD_POOL_EXCEPTION);
		if (ret)
			return ret;
	}
	if (IS_SIGNAL_IRQ(status)) {
		ret = aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
				   CLEAR_CMD_POOL_SIGNAL);
		if (ret)
			return ret;
	}

	/* Readback MUST verify targeted stale completion/fault/signal bits cleared. */
	ret = aipu_read32(partition->reg, CMD_POOL_INTR_STATUS_REG(partition->id), &status);
	if (ret)
		return ret;
	if (status & V3_STALE_IRQ_MASK) {
		dev_err_ratelimited(partition->dev,
				    "cmd pool #%u stale IRQ status failed to clear (0x%x)\n",
				    partition->id, status);
		return -EIO;
	}
	return 0;
}

static void zhouyi_v3_trigger(struct aipu_partition *partition)
{
	/* no operation here */
}

static void zhouyi_v3_destroy_command_pool_internal(struct aipu_partition *partition)
{
	aipu_write32(partition->reg, TSM_CMD_SCHD_ADDR_HIGH_REG, 0);
	aipu_write32(partition->reg, TSM_CMD_SCHD_ADDR_LOW_REG, 0);
	aipu_write32(partition->reg, TSM_CMD_SCHD_CTRL_INFO_REG, 0);
	aipu_write32(partition->reg, TSM_CMD_SCHD_CTRL_HANDLE_REG,
		     TSM_DESTROY_CMD_POOL(partition->id));
}

static int zhouyi_v3_destroy_create_command_pool(struct aipu_partition *partition)
{
	u32 status = 0;

	zhouyi_v3_destroy_command_pool_internal(partition);

	aipu_read32(partition->reg, TSM_STATUS_REG, &status);
	if (IS_CMD_FAIL(status)) {
		aipu_write32(partition->reg, TSM_STATUS_REG, CLEAR_CMD_FAIL(status));
		dev_err(partition->dev, "destroy-create command pool #%d failed: destroy\n",
			partition->id);
		return -EFAULT;
	}

	aipu_write32(partition->reg, TSM_CMD_SCHD_CTRL_HANDLE_REG,
		     TSM_CREATE_CMD_POOL(partition->id, TSM_MAP_ALL));

	aipu_read32(partition->reg, TSM_STATUS_REG, &status);
	if (IS_CMD_FAIL(status)) {
		dev_err(partition->dev, "destroy-create command pool #%d failed: create\n",
			partition->id);
		aipu_write32(partition->reg, TSM_STATUS_REG, CLEAR_CMD_FAIL(status));
		return -EFAULT;
	}

	dev_dbg(partition->dev, "destroy-create command pool #%d successfully\n", partition->id);
	return 0;
}

static int zhouyi_v3_create_command_pool(struct aipu_partition *partition)
{
	u32 status = 0;
	u32 pool_status = 0;
	int ret = 0;

	aipu_read32(partition->reg, CMD_POOL_STATUS_REG(partition->id), &pool_status);
	if (IS_CMD_POOL_BUSY(pool_status))
		return ret;

	aipu_write32(partition->reg, TSM_CMD_SCHD_CTRL_HANDLE_REG,
		     TSM_CREATE_CMD_POOL(partition->id, TSM_MAP_ALL));

	aipu_read32(partition->reg, TSM_STATUS_REG, &status);
	if (IS_CMD_FAIL(status)) {
		dev_dbg(partition->dev, "create command pool #%d failed, try to destroy-create\n",
			partition->id);
		aipu_write32(partition->reg, TSM_STATUS_REG, CLEAR_CMD_FAIL(status));
		ret = zhouyi_v3_destroy_create_command_pool(partition);
		if (ret)
			return ret;
	}

	dev_dbg(partition->dev, "command pool #%d was created\n", partition->id);
	return ret;
}

static int zhouyi_v3_abort_command_pool(struct aipu_partition *partition, int pool)
{
	u32 status = 0;

	aipu_write32(partition->reg, TSM_CMD_SCHD_CTRL_HANDLE_REG,
		     TSM_ABORT_CMD_POOL(partition->id));

	aipu_read32(partition->reg, TSM_STATUS_REG, &status);
	if (IS_CMD_FAIL(status)) {
		dev_err(partition->dev, "abort command pool #%d failed (cmd 0x%x)\n",
			partition->id, TSM_ABORT_CMD_POOL(partition->id));
		aipu_write32(partition->reg, TSM_STATUS_REG, CLEAR_CMD_FAIL(status));
		return -EFAULT;
	}

	udelay(partition->priv->reset_delay_us);
	dev_dbg(partition->dev, "command pool #%d was aborted\n", partition->id);
	return 0;
}

static int zhouyi_v3_destroy_command_pool(struct aipu_partition *partition, int pool)
{
	u32 status = 0;

	zhouyi_v3_destroy_command_pool_internal(partition);
	aipu_read32(partition->reg, TSM_STATUS_REG, &status);
	if (IS_CMD_FAIL(status)) {
		aipu_write32(partition->reg, TSM_STATUS_REG, CLEAR_CMD_FAIL(status));
		zhouyi_v3_abort_command_pool(partition, ZHOUYI_COMMAND_POOL_DEFAULT);
		zhouyi_v3_destroy_command_pool_internal(partition);
		aipu_read32(partition->reg, TSM_STATUS_REG, &status);
		if (IS_CMD_FAIL(status)) {
			aipu_write32(partition->reg, TSM_STATUS_REG, CLEAR_CMD_FAIL(status));
			return -EFAULT;
		}
	}

	/* disable tec interrupts by default unless interrupts are locked masked for suspend/remove */
	if (partition->priv && !partition->priv->job_manager.irq_disabled)
		zhouyi_v3_enable_interrupt(partition, false);
	dev_dbg(partition->dev, "command pool #%d was destroyed\n", partition->id);
	return 0;
}

static int zhouyi_v3_reserve(struct aipu_partition *partition, struct aipu_job_desc *udesc,
			     int trigger_type, int pool)
{
	int ret = 0;
	u32 status = 0;
	u32 intr_ctrl = 0;
	bool need_head_addr = false;
	struct aipu_job_manager *manager;

	if (unlikely(!partition || !partition->priv || !udesc))
		return -EINVAL;

	manager = &partition->priv->job_manager;
	if (unlikely(manager->irq_disabled))
		return -ENODEV;

	/*
	 * Tripwire: runtime resume restores this mask, so zero here during
	 * active dispatch means something cleared it; repair loudly while
	 * preserving this partition's intended TEC interrupt state.
	 */
	aipu_read32(partition->reg, CMD_POOL_INTR_CTRL_REG(partition->id), &intr_ctrl);
	if (unlikely(!intr_ctrl)) {
		bool tec_en = (manager->pools && partition->id < (u32)manager->partition_cnt) ?
			      manager->pools[partition->id].tec_intr_en : false;

		dev_err(partition->dev,
			"cmd pool #%d intr mask found cleared at dispatch: re-arming\n",
			partition->id);
		zhouyi_v3_enable_interrupt(partition, tec_en);
	}

	/*
	 * Separate hardware paths for new vs already-created/retained pools:
	 * - CREATE / DEBUG_DISPATCH create a fresh command pool and verify
	 *   hardware transitioned out of IDLE.
	 * - RETAIN_DISPATCH / UPDATE_DISPATCH reuse an existing created pool
	 *   directly with a fresh head TCB address (never invoking CREATE or
	 *   destroy-create on a live/retained pool).
	 * - DISPATCH chains onto an active pool via prev->next, reloading head
	 *   only if hardware already drained to IDLE.
	 */
	if (trigger_type == ZHOUYI_TRIGGER_TYPE_CREATE ||
	    trigger_type == ZHOUYI_TRIGGER_TYPE_DEBUG_DISPATCH) {
		ret = zhouyi_v3_create_command_pool(partition);
		if (ret)
			return ret;

		aipu_read32(partition->reg, CMD_POOL_STATUS_REG(partition->id), &status);
		if (IS_CMD_POOL_IDLE(status)) {
			dev_err(partition->dev, "create command pool #%d failed (pool idle)\n",
				partition->id);
			return -EFAULT;
		}
		need_head_addr = true;
	} else if (trigger_type == ZHOUYI_TRIGGER_TYPE_RETAIN_DISPATCH ||
		   trigger_type == ZHOUYI_TRIGGER_TYPE_UPDATE_DISPATCH) {
		need_head_addr = true;
	} else {
		aipu_read32(partition->reg, CMD_POOL_STATUS_REG(partition->id), &status);
		if (IS_CMD_POOL_IDLE(status))
			need_head_addr = true;
	}

	if (need_head_addr) {
		aipu_write32(partition->reg, TSM_CMD_SCHD_ADDR_HIGH_REG, udesc->head_tcb_pa >> 32);
		aipu_write32(partition->reg, TSM_CMD_SCHD_ADDR_LOW_REG, (u32)udesc->head_tcb_pa);
	}

	dev_dbg(partition->dev, "[Job 0x%llx] scheduler: TCB head 0x%llx\n",
		udesc->job_id, udesc->head_tcb_pa);

	aipu_write32(partition->reg, TSM_CMD_SCHD_CTRL_INFO_REG, (u16)udesc->job_id);

	if (trigger_type == ZHOUYI_TRIGGER_TYPE_DEBUG_DISPATCH) {
		aipu_write32(partition->reg, TSM_CMD_SCHD_CTRL_HANDLE_REG,
			     TSM_DBG_DISPATCH_CMD_POOL(partition->id, get_qos(udesc->exec_flag),
						       udesc->core_id));
		dev_dbg(partition->dev, "debug-dispatch user job 0x%llx", udesc->job_id);
	} else {
		aipu_write32(partition->reg, TSM_CMD_SCHD_CTRL_HANDLE_REG,
			     TSM_DISPATCH_CMD_POOL(partition->id, get_qos(udesc->exec_flag)));
		dev_dbg(partition->dev, "dispatch user job 0x%llx (0x%llx - 0x%llx, tcbp 0x%llx)",
			udesc->job_id, udesc->head_tcb_pa, udesc->tail_tcb_pa,
			udesc->last_task_tcb_pa);
	}

	aipu_read32(partition->reg, TSM_STATUS_REG, &status);
	if (IS_CMD_FAIL(status)) {
		aipu_write32(partition->reg, TSM_STATUS_REG, CLEAR_CMD_FAIL(status));
		dev_err(partition->dev, "dispatch command failed: job tail 0x%llx\n",
			udesc->tail_tcb_pa);
		return -EFAULT;
	}

	return ret;
}

static int zhouyi_v3_exit_dispatch(struct aipu_partition *partition, u32 job_flag, u64 tcb_pa)
{
	u32 status = 0;

	aipu_write32(partition->reg, TSM_CMD_SCHD_CTRL_HANDLE_REG,
		     TSM_DISPATCH_CMD_POOL(partition->id, get_qos(job_flag)));

	aipu_read32(partition->reg, TSM_STATUS_REG, &status);
	if (IS_CMD_FAIL(status)) {
		dev_err(partition->dev, "dispatch init TCB failed: job tail 0x%llx\n",
			tcb_pa);
		return -EFAULT;
	}

	dev_dbg(partition->dev, "dispatch init TCB head 0x%llx\n", tcb_pa);
	return 0;
}

static bool zhouyi_v3_is_idle(struct aipu_partition *partition)
{
	u32 status = 0;

	aipu_read32(partition->reg, TSM_STATUS_REG, &status);
	return !IS_CMD_POOL_FULL(status);
}

/*
 * the command pool's own idle bit (A1.1.12 [6]): set
 * when nothing is queued or executing in the pool, on either QoS chain.
 * Distinct from is_idle above, which asks the TSM whether the pool can take
 * another command. This is the evidence the job manager's completion path
 * retires an unmatched RUNNING job on; one read, only when such a job exists.
 */
static bool zhouyi_v3_is_pool_idle(struct aipu_partition *partition)
{
	u32 status = 0;

	aipu_read32(partition->reg, CMD_POOL_STATUS_REG(partition->id), &status);
	return IS_CMD_POOL_IDLE(status);
}

static void zhouyi_v3_print_hw_id_info(struct aipu_partition *partition)
{
	struct aipu_priv *aipu = partition->priv;
	u32 iter = 0;

	dev_info(aipu->dev, "############# ZHOUYI V3 AIPU #############");
	dev_info(aipu->dev, "# Maximum Partition Count: %d", aipu->max_partition_cnt);
	dev_info(aipu->dev, "# Maximum Command Pool Count: %d", aipu->max_cmd_pool_cnt);
	dev_info(aipu->dev, "# Enabled Partition Count: %d", aipu->partition_cnt);
	dev_info(aipu->dev, "# Enabled Cluster Count: %d", aipu->cluster_cnt);

	for (iter = 0; iter < aipu->partition_cnt; iter++) {
		partition = &aipu->partitions[iter];
		dev_info(aipu->dev, "#\n");
		dev_info(aipu->dev, "# -- Partition #%u", partition->id);
		dev_info(aipu->dev, "# Cluster Count: %d", partition->cluster_cnt);
		dev_info(aipu->dev, "# Core Count per Cluster: %d",
			 partition->clusters[0].core_cnt);
		dev_info(aipu->dev, "# TEC Count per Core: %d",
			 partition->clusters[0].tec_cnt);
	}
	dev_info(aipu->dev, "##########################################");
}

static bool zhouyi_v3_is_safe_ro_reg(u32 offset)
{
	u32 i;

	switch (offset) {
	case TSM_BUILD_INFO_REG:
	case TSM_STATUS_REG:
	case TSM_REVISION_REG:
	case TICK_COUNTER_LOW_REG:
	case TICK_COUNTER_HIGH_REG:
		return true;
	default:
		break;
	}

	for (i = 0; i < MAX_CLUSTER_NUM; i++) {
		if (offset == CLUSTER_CONFIG_REG(i))
			return true;
	}
	for (i = 0; i < 8; i++) {
		if (offset == CMD_POOL_STATUS_REG(i))
			return true;
	}
	return false;
}

static int zhouyi_v3_io_rw(struct aipu_partition *partition, struct aipu_io_req *io_req)
{
	if (unlikely(!io_req))
		return -EINVAL;

	if (!partition || io_req->offset > ZHOUYI_V3_MAX_REG_OFFSET)
		return -EINVAL;

	/*
	 * the registers are word-sized: an odd offset reaches
	 * readl/writel on a Device-nGnRE mapping as an unaligned access --
	 * a synchronous external abort on arm64.
	 */
	if (io_req->offset & 0x3)
		return -EINVAL;

	if (io_req->reg_type != AIPU_HOST_REG)
		return -EINVAL;

	/*
	 * Direct host-register writes bypass command-pool, interrupt, reset,
	 * and hardware-state invariants and are forbidden through REQ_IO.
	 */
	if (io_req->rw == AIPU_IO_WRITE)
		return -EPERM;

	if (io_req->rw != AIPU_IO_READ)
		return -EINVAL;

	/*
	 * Unprivileged callers may read only the narrow allowlist of
	 * side-effect-free identification/status registers. Additional host
	 * register reads (below the page-selected debug window) require
	 * CAP_SYS_ADMIN.
	 */
	if (!zhouyi_v3_is_safe_ro_reg(io_req->offset)) {
		if (!capable(CAP_SYS_ADMIN))
			return -EPERM;
		if (io_req->offset >= DEBUG_PAGE_SELECTION_REG)
			return -EINVAL;
	}

	return zhouyi_io_rw(partition->reg, io_req);
}

static void zhouyi_v3_disable_tick_counter(struct aipu_partition *partition)
{
	aipu_write32(partition->reg, TICK_COUNTER_CONTROL_STATUS_REG, DISABLE_COUNTER);
}

static void zhouyi_v3_enable_tick_counter(struct aipu_partition *partition)
{
	aipu_write32(partition->reg, TICK_COUNTER_CONTROL_STATUS_REG, ENABLE_COUNTER);
}

static void zhouyi_v3_initialize(struct aipu_partition *partition)
{
	int iter = 0;

	for (iter = 0; iter < partition->cluster_cnt; iter++) {
		u32 en = (u32)atomic_read(&partition->clusters[iter].en_core_cnt);
		u32 cap = partition->clusters[iter].max_en_core_cnt ?
			  partition->clusters[iter].max_en_core_cnt :
			  partition->clusters[iter].core_cnt;

		if (en && en <= cap)
			zhouyi_v3_enable_core_cnt(partition, iter, en);
		else if (cap && cap < partition->clusters[iter].core_cnt)
			zhouyi_v3_enable_core_cnt(partition, iter, cap);
		else
			zhouyi_v3_set_partition(partition, partition->clusters[iter].id);
	}

	zhouyi_v3_config_partition_cmd_pool(partition);
	zhouyi_v3_enable_interrupt(partition, false);
	if (partition->priv && atomic_read(&partition->priv->job_manager.tick_counter) > 0)
		zhouyi_v3_enable_tick_counter(partition);
	else
		zhouyi_v3_disable_tick_counter(partition);
}

static irqreturn_t partition_upper_half(struct aipu_partition *partition)
{
	struct aipu_priv *aipu = partition->priv;
	struct aipu_job_manager *manager = &aipu->job_manager;
	struct job_irq_info info;
	u32 status = 0;
	u32 intr_type = 0;
	u32 tag_id = 0;
	u32 val = 0;
	u32 tick_hi = 0;
	u32 tick_hi2 = 0;
	u32 tick_lo = 0;
	u16 sig_num = 0;
	bool is_signal = false;

	/*
	 * Serialize hardware IRQ status capture, hardware ACK, and manager job
	 * matching under manager->lock so deadline/recovery drain or a newly
	 * submitted job reusing the same TCB address can never interleave with
	 * an already-sampled completion interrupt.
	 */
	spin_lock(&manager->lock);
	if (unlikely(manager->irq_disabled || atomic_read(&manager->is_suspend) ||
		     !atomic_read(&aipu->hw_powered))) {
		spin_unlock(&manager->lock);
		return IRQ_NONE;
	}

	aipu_read32(&aipu->reg, CMD_POOL_INTR_STATUS_REG(partition->id), &status);
	if (!IS_IRQ_TO_HANDLE(status)) {
		spin_unlock(&manager->lock);
		return IRQ_NONE;
	}

	/* Preserve full decoded interrupt causes independently of hardware ACK writes. */
	intr_type = GET_INTR_TYPE(status);
	is_signal = IS_SIGNAL_IRQ(status);

	memset(&info, 0, sizeof(info));
	if (unlikely(is_signal)) {
		aipu_read32(&aipu->reg, CMD_POOL_IRQ_SIG_REG(partition->id), &val);
		sig_num = GET_IRQ_SIGNAL_NUM(val);
	}
	aipu_read32(&aipu->reg, CMD_POOL_INTR_TCB_PTR_REG(partition->id), &val);
	info.tail_tcbp = val;
	aipu_read32(&aipu->reg, CMD_POOL_IRQ_SIGNAL_FLAG_REG(partition->id), &val);
	info.sig_flag = val;
	if (unlikely(atomic_read(&manager->tick_counter) > 0)) {
		int tries = 0;

		do {
			aipu_read32(&aipu->reg, TICK_COUNTER_HIGH_REG, &tick_hi);
			aipu_read32(&aipu->reg, TICK_COUNTER_LOW_REG, &tick_lo);
			aipu_read32(&aipu->reg, TICK_COUNTER_HIGH_REG, &tick_hi2);
		} while (tick_hi != tick_hi2 && ++tries < 4);
		if (likely(tick_hi == tick_hi2))
			info.tick_counter = ((u64)tick_hi << 32) | tick_lo;
		else
			info.tick_counter = 0;
	}
	info.cluster_id = GET_INTR_CLUSTER_ID(status);
	info.core_id = GET_INTR_CORE_ID(status);
	info.tec_id = GET_INTR_TEC_ID(status);

	if (IS_ABNORMAL(status)) {
		aipu_read32(partition->reg, CMD_POOL_FIRST_BAD_CMD_REG(partition->id), &tag_id);
		info.tag_id = IS_BAD_TAG_ID_VALID(tag_id) ? GET_FIRST_BAD_TAG_ID(tag_id) : 0;
		aipu_write32(partition->reg, CMD_POOL_FIRST_BAD_CMD_REG(partition->id), 0);
	} else {
		info.tag_id = 0;
	}

	if (IS_FAULT_IRQ(status)) {
		/* fault & done come in together */
		aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
			     CLEAR_CMD_POOL_FAULT);
		aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
			     CLEAR_CMD_POOL_DONE);
	} else if (IS_DONE_IRQ(status)) {
		aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
			     CLEAR_CMD_POOL_DONE);
	}
	if (IS_ERROR_IRQ(status))
		aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
			     CLEAR_CMD_POOL_ERROR);
	if (IS_EXCEPTION_IRQ(status))
		aipu_write32(partition->reg, CMD_POOL_STATUS_REG(partition->id),
			     CLEAR_CMD_POOL_EXCEPTION);

	if (!IS_TEC_IRQ(status) || is_signal || IS_ABNORMAL(status)) {
		/* Releases manager->lock internally after atomic state/signal updates. */
		aipu_job_manager_irq_upper_half_locked(partition, intr_type, &info, is_signal);
		if (unlikely(is_signal && sig_num != 1))
			dev_warn_ratelimited(partition->dev,
					     "cmd pool #%u unexpected IRQ signal count %u\n",
					     partition->id, sig_num);
		aipu_irq_schedulework_part(partition->irq_obj, partition->id);
	} else {
		spin_unlock(&manager->lock);
	}

	return IRQ_HANDLED;
}

static irqreturn_t zhouyi_v3_upper_half(void *data)
{
	struct aipu_partition *partition = (struct aipu_partition *)data;
	struct aipu_priv *aipu = partition->priv;
	irqreturn_t ret = IRQ_NONE;
	int iter = 0;

	for (iter = 0; iter < aipu->partition_cnt; iter++) {
		if (partition_upper_half(&aipu->partitions[iter]) == IRQ_HANDLED)
			ret = IRQ_HANDLED;
	}

	return ret;
}

static void zhouyi_v3_bottom_half(void *data)
{
	aipu_job_manager_irq_bottom_half(data);
}

static int zhouyi_v3_sysfs_show(struct aipu_partition *partition, char *buf, int len)
{
	int ret = 0;

	if (unlikely(!partition || !buf))
		return 0;

	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "Cluster config",
				     CLUSTER_CONFIG_REG(0));
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "Cluster control",
				     CLUSTER_CONTROL_REG(0));
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "TSM schedule ctrl handle",
				     TSM_CMD_SCHD_CTRL_HANDLE_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "TSM schedule ctrl info",
				     TSM_CMD_SCHD_CTRL_INFO_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "TSM schedule addr high",
				     TSM_CMD_SCHD_ADDR_HIGH_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "TSM schedule addr low",
				     TSM_CMD_SCHD_ADDR_LOW_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "TSM config",
				     TSM_CONFIG_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "TSM build info",
				     TSM_BUILD_INFO_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "TSM status",
				     TSM_STATUS_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "TSM soft reset",
				     TSM_SOFT_RESET_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "TSM revision",
				     TSM_REVISION_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "Tick counter high",
				     TICK_COUNTER_HIGH_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "Tick counter low",
				     TICK_COUNTER_LOW_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "Tick counter control",
				     TICK_COUNTER_CONTROL_STATUS_REG);
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "CMD pool config",
				     CMD_POOL_CONFIG_REG(0));
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "CMD pool status",
				     CMD_POOL_STATUS_REG(0));
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "CMD pool intr control",
				     CMD_POOL_INTR_CTRL_REG(0));
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "CMD pool intr status",
				     CMD_POOL_INTR_STATUS_REG(0));
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "CMD pool signal",
				     CMD_POOL_IRQ_SIG_REG(0));
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "CMD pool signal flag",
				     CMD_POOL_IRQ_SIGNAL_FLAG_REG(0));
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "CMD pool TCBP",
				     CMD_POOL_INTR_TCB_PTR_REG(0));
	ret += zhouyi_print_reg_info(partition->reg, buf, len + ret, "Debug page selection",
				     DEBUG_PAGE_SELECTION_REG);

	return ret;
}

static int zhouyi_v3_soft_reset(struct aipu_partition *partition, bool init_regs)
{
	int ret = 0;
	struct aipu_priv *aipu = partition->priv;

	/* NOTE: this is a global soft-reset, not per-partition! */
	ret = aipu->ops->global_soft_reset(aipu);
	if (ret)
		return ret;

	partition->ops->initialize(partition);
	return 0;
}

u64 get_gm_size(u32 val)
{
	u8 _val = _GET_GM_SIZE(val);

	return _val ? (SZ_1M << (_val - 1)) : 512 * SZ_1K;
}

static struct aipu_operations zhouyi_v3_ops = {
	.get_config = NULL,
	.enable_interrupt = zhouyi_v3_enable_interrupt,
	.disable_interrupt = zhouyi_v3_disable_interrupt,
	.clear_stale_irq = zhouyi_v3_clear_stale_irq,
	.trigger = zhouyi_v3_trigger,
	.reserve = zhouyi_v3_reserve,
	.is_idle = zhouyi_v3_is_idle,
	.print_hw_id_info = zhouyi_v3_print_hw_id_info,
	.io_rw = zhouyi_v3_io_rw,
	.upper_half = zhouyi_v3_upper_half,
	.bottom_half = zhouyi_v3_bottom_half,
	.sysfs_show = zhouyi_v3_sysfs_show,
	.soft_reset = zhouyi_v3_soft_reset,
	.initialize = zhouyi_v3_initialize,
	.destroy_command_pool = zhouyi_v3_destroy_command_pool,
	.abort_command_pool = zhouyi_v3_abort_command_pool,
	.exit_dispatch = zhouyi_v3_exit_dispatch,
	.disable_tick_counter = zhouyi_v3_disable_tick_counter,
	.enable_tick_counter = zhouyi_v3_enable_tick_counter,
	.enable_core_cnt = zhouyi_v3_enable_core_cnt,
	.is_pool_idle = zhouyi_v3_is_pool_idle,
};

struct aipu_operations *get_zhouyi_v3_ops(void)
{
	return &zhouyi_v3_ops;
}
