// SPDX-License-Identifier: GPL-2.0
/* Copyright 2024 Cix Technology Group Co., Ltd. All Rights Reserved.*/
/**
 * SoC: CIX SKY1 platform
 */

#include <linux/module.h>
#include <linux/version.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/pm_runtime.h>
#include <linux/pm_domain.h>
#include <linux/debugfs.h>
#include <linux/acpi.h>
#include "armchina_aipu_soc.h"
#include "cix_sky1_soc.h"

#define NPU_CORE_ACPI_NAME_PREFIX       "CRE"

static int CIX_NPU_PD_NUM = CIX_NPU_PD_MAX_NUM;

static const char *cix_npu_pd_names[CIX_NPU_PD_MAX_NUM] = {
	"pd_core0", "pd_core1", "pd_core2",
};

static struct cix_aipu_priv *cix_aipu_priv;

static void sky1_core_cnt_update(struct platform_device *p_dev)
{
	struct aipu_priv *aipu = dev_get_drvdata(&p_dev->dev);
	struct aipu_partition *partition;
	int idx;

	if (!aipu || aipu->version != AIPU_ISA_VERSION_ZHOUYI_V3)
		return;

	for (idx = 0; idx < aipu->partition_cnt; idx++) {
		partition = &aipu->partitions[idx];
		if (CIX_NPU_PD_NUM < partition->clusters[0].core_cnt) {
			partition->clusters[0].max_en_core_cnt = CIX_NPU_PD_NUM;
			dev_dbg(&p_dev->dev,
				 "update partition #%d en_core_cnt: %u -> %d\n",
				 idx,
				 atomic_read(&partition->clusters[0].en_core_cnt),
				 CIX_NPU_PD_NUM);
			partition->ops->enable_core_cnt(partition, 0, CIX_NPU_PD_NUM);
		}
	}
}

static struct cix_aipu_priv* sky1_priv_init(struct device *dev)
{
	cix_aipu_priv = devm_kzalloc(dev, sizeof(*cix_aipu_priv), GFP_KERNEL);
	if (!cix_aipu_priv)
		return ERR_PTR(-ENOMEM);
	return cix_aipu_priv;
}

/*
 * SCMI NPU devfreq is unconditionally disabled on this driver: firmware boots
 * the NPU at its configured operating clocks (1.2 GHz core, 750 MHz mem on
 * Sky1) and attaching or writing to the SCMI perf domain can fault firmware.
 */

int sky1_npu_pm_runtime_get_sync(struct device *dev)
{
#ifdef CONFIG_PM
	int ret = 0;

	ret = pm_runtime_get_sync(dev);
	if (ret < 0) {
		dev_info(dev, "PM runtime get sync failed! ret = %d", ret);
		return ret;
	}

	return ret;
#else /* !CONFIG_PM  */
	return 0;
#endif /* CONFIG_PM */
}

int sky1_npu_pm_runtime_put(struct device *dev)
{
#ifdef CONFIG_PM
	int ret = 0;

#if KERNEL_VERSION(7, 0, 0) > LINUX_VERSION_CODE
	ret = pm_runtime_put(dev);
	if (ret < 0)
		dev_err(dev, "PM runtime put failed! ret=%d", ret);
#else
	pm_runtime_put(dev);
#endif

	return ret;
#else /* !CONFIG_PM  */
	return 0;
#endif /* CONFIG_PM */
}

/*
 * Reverse the per-core attach performed by sky1_npu_probe(). Safe to call
 * after a partial attach: cores left as NULL are skipped. Per-core runtime
 * PM references taken via pm_runtime_resume_and_get() are NOT dropped here
 * -- on the normal removal path runtime_suspend has already balanced them,
 * and on the probe error path the caller drops them before calling here.
 */
static int sky1_npu_attach_pd(struct device *dev)
{
	int i;

	for (i = 0; i < CIX_NPU_PD_NUM; i++) {
		dev_dbg(dev, "%s\n", cix_npu_pd_names[i]);

		cix_aipu_priv->pd_core[i] = dev_pm_domain_attach_by_name(dev, cix_npu_pd_names[i]);
		if (IS_ERR_OR_NULL(cix_aipu_priv->pd_core[i])) {
			int ret = cix_aipu_priv->pd_core[i] ? PTR_ERR(cix_aipu_priv->pd_core[i]) : -ENODEV;
			cix_aipu_priv->pd_core[i] = NULL;
			dev_err(dev, "failed to get pd %s (%d)\n", cix_npu_pd_names[i], ret);
			return ret;
		}

		cix_aipu_priv->pd_link[i] = device_link_add(dev, cix_aipu_priv->pd_core[i],
				DL_FLAG_STATELESS |
				DL_FLAG_PM_RUNTIME |
				DL_FLAG_RPM_ACTIVE);
		if (!cix_aipu_priv->pd_link[i]) {
			dev_err(dev, "Failed to add device_link to npu pd %s\n", cix_npu_pd_names[i]);
			return -EINVAL;
		}
	}

	return 0;
}

static void sky1_npu_teardown_cores(struct device *dev)
{
	int i;

	for (i = 0; i < CIX_NPU_PD_NUM; i++) {
		if (cix_aipu_priv->pd_link[i]) {
			device_link_del(cix_aipu_priv->pd_link[i]);
			cix_aipu_priv->pd_link[i] = NULL;
		}
		if (!cix_aipu_priv->pd_core[i])
			continue;

		dev_pm_domain_detach(cix_aipu_priv->pd_core[i], true);
		if (has_acpi_companion(dev)) {
			pm_runtime_disable(cix_aipu_priv->pd_core[i]);
			put_device(cix_aipu_priv->pd_core[i]);
		}
		cix_aipu_priv->pd_core[i] = NULL;
	}
}

static int sky1_npu_detach_pd(struct device *dev)
{
	dev_dbg(dev, "%s\n", __func__);

	/*
	 * On the normal removal path the PM core resumes the NPU device before
	 * unbinding and our runtime_suspend callback (sky1_npu_runtime_suspend)
	 * then balances every per-core pm_runtime_get_sync() with a matching
	 * pm_runtime_put(), so each core's usage_count is already 0 here.
	 * sky1_npu_teardown_cores() handles the remaining bookkeeping
	 * (pm_runtime_disable on ACPI, domain detach, device ref).
	 */
	sky1_npu_teardown_cores(dev);

	return 0;
}

static int sky1_npu_probe(struct platform_device *p_dev)
{
	int ret;
	int i = 0;
	u32 mask = 3;
	struct fwnode_handle *child;

	ret = device_property_read_u32(&p_dev->dev, "core_mask", &mask);
	/* un-latch: a previous probe may have left this at 1 */
	CIX_NPU_PD_NUM = CIX_NPU_PD_MAX_NUM;
	if (mask == 0x1)
	{
		CIX_NPU_PD_NUM = 1;
	} else if ((mask == 0x0) || (mask == 0x2)) {
		return 0;
	}

	dev_info(&p_dev->dev, "%s: NPU core num is %d\n", __func__, CIX_NPU_PD_NUM);

	if (IS_ERR(sky1_priv_init(&p_dev->dev)))
		return -ENOMEM;

	if (has_acpi_companion(&p_dev->dev)) {
#ifdef	CONFIG_ACPI
		p_dev->dev.power.ignore_children = true;
        fwnode_for_each_child_node(p_dev->dev.fwnode, child) {
            if (is_acpi_data_node(child)) {
                continue;
            }
            if (!strncmp(acpi_device_bid(to_acpi_device_node(child)),
                            NPU_CORE_ACPI_NAME_PREFIX, ACPI_NAMESEG_SIZE - 1)) {

				if (i == CIX_NPU_PD_NUM)
					break;

				cix_aipu_priv->pd_core[i] = bus_find_device_by_fwnode(&platform_bus_type, child);
				if (!cix_aipu_priv->pd_core[i]) {
					dev_err(&p_dev->dev, "no platform device for NPU core %s\n",
						acpi_device_bid(to_acpi_device_node(child)));
					fwnode_handle_put(child);
					ret = -ENODEV;
					goto err_teardown_cores;
				}
				if (!has_acpi_companion(cix_aipu_priv->pd_core[i])) {
					dev_err(&p_dev->dev, "no ACPI companion for NPU core %s\n",
						acpi_device_bid(to_acpi_device_node(child)));
					put_device(cix_aipu_priv->pd_core[i]);
					cix_aipu_priv->pd_core[i] = NULL;
					fwnode_handle_put(child);
					ret = -ENODEV;
					goto err_teardown_cores;
				}
				pm_runtime_enable(cix_aipu_priv->pd_core[i]);
				ret = dev_pm_domain_attach(cix_aipu_priv->pd_core[i], true);
				if (ret < 0) {
					dev_err(&p_dev->dev,
						"failed to attach PM domain for NPU core %d (%d)\n",
						i, ret);
					pm_runtime_disable(cix_aipu_priv->pd_core[i]);
					put_device(cix_aipu_priv->pd_core[i]);
					cix_aipu_priv->pd_core[i] = NULL;
					fwnode_handle_put(child);
					goto err_teardown_cores;
				}
				dev_pm_set_driver_flags(cix_aipu_priv->pd_core[i], DPM_FLAG_NO_DIRECT_COMPLETE);
				ACPI_COMPANION(cix_aipu_priv->pd_core[i])->power.flags.ignore_parent = true;

                i++;
            }
        }

		/*
		 * the walk can simply run out of CRE* children;
		 * unfilled NULL slots would otherwise reach every runtime-PM
		 * loop. Firmware-conditional, so checked, not trusted.
		 */
		if (i < CIX_NPU_PD_NUM) {
			dev_err(&p_dev->dev, "found %d of %d NPU core devices\n",
				i, CIX_NPU_PD_NUM);
			ret = -ENODEV;
			goto err_teardown_cores;
		}
#else
		ret = -ENODEV;
		goto err_teardown_cores;
#endif
	} else {
		ret = sky1_npu_attach_pd(&p_dev->dev);
		if (ret)
			goto err_teardown_cores;
	}

	/*
	 * Unconditional firmware-clock policy: never attach the SCMI perf
	 * domain or register devfreq on either DT or ACPI.
	 */
	dev_info_once(&p_dev->dev,
		      "using firmware-managed NPU clocks (SCMI devfreq disabled)\n");

#ifdef CONFIG_PM
	pm_runtime_get_noresume(&p_dev->dev);
	pm_runtime_set_active(&p_dev->dev);
    pm_runtime_enable(&p_dev->dev);
#endif /* CONFIG_PM */

	if (has_acpi_companion(&p_dev->dev)) {
		for (i = 0; i < CIX_NPU_PD_NUM; i++) {
			ret = pm_runtime_resume_and_get(cix_aipu_priv->pd_core[i]);
			if (ret < 0)
				goto err_core_get;
		}
	}

    ret = armchina_aipu_probe(p_dev);
    if (ret) {
		dev_err(&p_dev->dev, "aipu real probe failed, ret: %d\n", ret);
		i = CIX_NPU_PD_NUM;
		goto err_core_get;
	}

	sky1_core_cnt_update(p_dev);

#ifdef CONFIG_PM
    sky1_npu_pm_runtime_put(&p_dev->dev);
#endif /* CONFIG_PM */

    return 0;

err_core_get:
	/*
	 * Drop the per-core runtime PM references taken above. On the
	 * pm_runtime_resume_and_get() failure path 'i' is the number of cores
	 * that succeeded (the failing call already dropped its own ref); on
	 * the armchina_aipu_probe() failure path all cores succeeded.
	 */
	if (has_acpi_companion(&p_dev->dev)) {
		while (i-- > 0)
			pm_runtime_put_sync(cix_aipu_priv->pd_core[i]);
	}

#ifdef CONFIG_PM
	/* Undo the NPU device runtime PM setup done just above. */
	pm_runtime_disable(&p_dev->dev);
	pm_runtime_put_noidle(&p_dev->dev);
#endif /* CONFIG_PM */

err_teardown_cores:
	sky1_npu_teardown_cores(&p_dev->dev);

	/*
	 * the devm allocation dies with this failed probe; a
	 * stale global would make a later early-return probe's remove
	 * dereference freed memory.
	 */
	cix_aipu_priv = NULL;

	return ret;
}

static void sky1_npu_remove(struct platform_device *p_dev)
{
	dev_dbg(&p_dev->dev, "%s \n", __func__);

	/*
	 * a core_mask of 0x0/0x2 makes probe return 0 having
	 * initialized nothing, so remove can run with no priv to tear down.
	 */
	if (!cix_aipu_priv)
		return;

	armchina_aipu_remove(p_dev);

	sky1_npu_detach_pd(&p_dev->dev);

#ifdef CONFIG_PM
	pm_runtime_disable(&p_dev->dev);
#endif /* CONFIG_PM */

	/* devm memory: it dies with this unbind */
	cix_aipu_priv = NULL;
}

#ifdef CONFIG_PM
static int sky1_npu_runtime_suspend(struct device *dev)
{
	int ret = 0;
	struct platform_device *p_dev = to_platform_device(dev);
	pm_message_t state;
	state.event = 0;

	ret = armchina_aipu_suspend(p_dev, state);
	if (ret) {
		dev_err(dev, "aipu is busy, %s return %d\n", __func__, ret);
		return ret;
	}

	if (has_acpi_companion(dev)) {
		for (int i = 0; i < CIX_NPU_PD_NUM; i++) {
#if KERNEL_VERSION(7, 0, 0) > LINUX_VERSION_CODE
			ret = pm_runtime_put(cix_aipu_priv->pd_core[i]);
			if (ret < 0) {
				int j;
				bool all_restored = true;

				dev_err(cix_aipu_priv->pd_core[i],
					"NPU core PM runtime put failed! ret=%d\n", ret);
				/*
				 * pm_runtime_put() decremented usage_count on
				 * pd_core[0..i] before returning error; restore
				 * ALL of those core references before resuming
				 * MMIO. If any core fails to power back up,
				 * keep the NPU software state suspended so no
				 * MMIO touches partially powered hardware.
				 */
				for (j = i; j >= 0; j--) {
					int gret = pm_runtime_resume_and_get(cix_aipu_priv->pd_core[j]);

					if (gret < 0) {
						dev_err(cix_aipu_priv->pd_core[j],
							"NPU core PM rollback resume failed! ret=%d\n",
							gret);
						all_restored = false;
					}
				}
				if (all_restored) {
					if (!armchina_aipu_resume(p_dev))
						sky1_core_cnt_update(p_dev);
				} else {
					dev_err(dev,
						"ACPI suspend rollback incomplete; leaving NPU suspended to avoid partial-power MMIO\n");
				}
				return ret;
			}
#else
			pm_runtime_put(cix_aipu_priv->pd_core[i]);
#endif
		}
	}

	return ret;
}

static int sky1_npu_runtime_resume(struct device *dev)
{
	int ret;
	int i;
	struct platform_device *p_dev = to_platform_device(dev);

	if (has_acpi_companion(dev)) {
		for (i = 0; i < CIX_NPU_PD_NUM; i++) {
			ret = pm_runtime_get_sync(cix_aipu_priv->pd_core[i]);
			if (ret < 0) {
				dev_err(cix_aipu_priv->pd_core[i], "NPU core PM runtime get sync failed! ret=%d", ret);
				pm_runtime_put_noidle(cix_aipu_priv->pd_core[i]);
				while (i-- > 0)
					pm_runtime_put(cix_aipu_priv->pd_core[i]);
				return ret;
			}
		}
	}

	ret = armchina_aipu_resume(p_dev);
	if (ret) {
		if (has_acpi_companion(dev)) {
			for (i = 0; i < CIX_NPU_PD_NUM; i++)
				pm_runtime_put(cix_aipu_priv->pd_core[i]);
		}
		return ret;
	}

	sky1_core_cnt_update(p_dev);

	return 0;
}

static void npu_complete(struct device *dev) {
	pm_request_resume(dev);
}

static const struct dev_pm_ops cix_sky1_npu_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(sky1_npu_runtime_suspend, sky1_npu_runtime_resume, NULL)
	.complete = npu_complete,
};
#endif /* CONFIG_PM */

#ifdef CONFIG_OF
static const struct of_device_id aipu_of_match[] = {
	{ .compatible = "armchina,zhouyi-v3" },
	{ .compatible = "armchina,zhouyi" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, aipu_of_match);
#endif

static const struct acpi_device_id aipu_acpi_match[] = {
							{ .id = "CIXH4000", .driver_data = 0 },
							{ /* sentinel */ } };

MODULE_DEVICE_TABLE(acpi, aipu_acpi_match);

/*
 * sysfs bind / unbind. The driver core's own files unbind under open files
 * and exported dma-bufs, whose release then dereferenced the freed driver
 * state: a kernel crash (a NULL dereference in aipu_release ->
 * aipu_job_manager_cancel_jobs). So the core's files are suppressed and
 * these take their names, keeping what scripts and people type working:
 * unbind proceeds as before when nothing uses the NPU and otherwise refuses
 * with -EBUSY and says why in the kernel log; bind is the core's bind.
 * rmmod is unaffected -- an open file or an exported dma-buf pins the module.
 */
static ssize_t unbind_store(struct device_driver *drv, const char *buf, size_t count)
{
	struct device *dev;
	unsigned int users;
	int ret;

	dev = bus_find_device_by_name(&platform_bus_type, NULL, buf);
	if (!dev)
		return -ENODEV;
	if (dev->driver != drv) {
		put_device(dev);
		return -ENODEV;
	}

	ret = armchina_aipu_unbind_begin(&users);
	if (ret) {
		dev_warn(dev,
			 "unbind refused: the NPU has %u user%s (open /dev/aipu files, their mappings, exported dma-bufs); unbind when they are gone\n",
			 users, users == 1 ? "" : "s");
		put_device(dev);
		return ret;
	}
	device_release_driver(dev);
	armchina_aipu_unbind_end();
	put_device(dev);

	return count;
}
static DRIVER_ATTR_WO(unbind);

static ssize_t bind_store(struct device_driver *drv, const char *buf, size_t count)
{
	struct device *dev;
	int ret = -ENODEV;

	dev = bus_find_device_by_name(&platform_bus_type, NULL, buf);
	if (dev && ((drv->of_match_table && of_match_device(drv->of_match_table, dev)) ||
		    (drv->acpi_match_table && acpi_match_device(drv->acpi_match_table, dev))))
		ret = device_driver_attach(drv, dev);	/* -EAGAIN for a deferral */
	put_device(dev);

	return ret ? ret : count;
}
static DRIVER_ATTR_WO(bind);

static struct attribute *aipu_driver_attrs[] = {
	&driver_attr_bind.attr,
	&driver_attr_unbind.attr,
	NULL,
};
ATTRIBUTE_GROUPS(aipu_driver);

static struct platform_driver aipu_platform_driver = {
	.probe = sky1_npu_probe,
#if KERNEL_VERSION(6, 11, 0) <= LINUX_VERSION_CODE
	.remove = sky1_npu_remove,
#else
	.remove_new = sky1_npu_remove,
#endif
	.driver = {
		.name = "armchina",
		.owner = THIS_MODULE,
#ifdef CONFIG_PM
		.pm = &cix_sky1_npu_pm_ops,
#endif /* CONFIG_PM */
		.of_match_table = of_match_ptr(aipu_of_match),
		.acpi_match_table = ACPI_PTR(aipu_acpi_match),
		.suppress_bind_attrs = true,	/* replaced by aipu_driver_groups */
		.groups = aipu_driver_groups,
	},
};

module_platform_driver(aipu_platform_driver);
MODULE_DESCRIPTION("ArmChina Zhouyi V3 NPU accelerator driver for CIX Sky1");
MODULE_LICENSE("GPL v2");
