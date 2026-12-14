// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#include <linux/slab.h>
#include <linux/string.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include "aipu_common.h"
#include "aipu_partition.h"
#ifdef CONFIG_SKY1
#include "cix_sky1_soc.h"
#endif

#define MAX_CHAR_SYSFS 4096
#define KBUF_MAX_SIZE 1024
#define ADDR_VALUE 2
#define ADDR_ONLY  1

ssize_t aipu_common_ext_register_sysfs_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	int len = 0;
	struct platform_device *p_dev = container_of(dev, struct platform_device, dev);
	struct aipu_priv *aipu = platform_get_drvdata(p_dev);
	struct aipu_partition *partition;
#ifdef CONFIG_SKY1
	int pm_ret;
#endif

	if (unlikely(!aipu || !aipu->is_init || !aipu->partitions || !aipu->reg.kern))
		return -ENODEV;

	partition = aipu->partitions;

#ifdef CONFIG_SKY1
	pm_ret = pm_runtime_resume_and_get(aipu->dev);
	if (pm_ret < 0)
		return pm_ret;
#endif

	if (unlikely(!atomic_read_acquire(&aipu->hw_powered) || !aipu->reg.kern)) {
		len = -ENODEV;
		goto out_put;
	}

	/*
	 * this chain used to snprintf into a 512-byte stack
	 * buffer and strcat onto the page with no PAGE_SIZE accounting;
	 * sysfs_emit_at owns the bound now.
	 */
	len += sysfs_emit_at(buf, len, "----------------------------------------------\n");
	len += sysfs_emit_at(buf, len, "   AIPU External Register Values\n");
	len += sysfs_emit_at(buf, len, "----------------------------------------------\n");
	len += sysfs_emit_at(buf, len, "%-*s%-*s%-*s\n", 8, "Offset", 28, "Name", 10, "Value");
	len += sysfs_emit_at(buf, len, "----------------------------------------------\n");
	len += partition->ops->sysfs_show(partition, buf, len);
	len += sysfs_emit_at(buf, len, "----------------------------------------------\n");

out_put:
#ifdef CONFIG_SKY1
	sky1_npu_pm_runtime_put(aipu->dev);
#endif
	return len;
}

ssize_t aipu_common_ext_register_sysfs_store(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t count)
{
	/*
	 * Direct host-register writes bypass command-pool, interrupt, and
	 * hardware-state invariants and are disabled in production builds.
	 */
	return -EPERM;
}

struct device_attribute *aipu_common_create_attr(struct device *dev,
						 struct device_attribute **attr,
						 const char *name, int mode,
						 sysfs_show_t show, sysfs_store_t store)
{
	int ret;

	if (!dev || !attr || !name)
		return ERR_PTR(-EINVAL);

	*attr = kzalloc(sizeof(**attr), GFP_KERNEL);
	if (!*attr)
		return ERR_PTR(-ENOMEM);

	/* dynamically allocated: lockdep needs the init */
	sysfs_attr_init(&(*attr)->attr);
	(*attr)->attr.name = name;
	(*attr)->attr.mode = mode;
	(*attr)->show = show;
	(*attr)->store = store;

	/*
	 * unchecked, a failed registration left *attr pointing
	 * at an attribute that is not in sysfs, which destroy would then
	 * device_remove_file().
	 */
	ret = device_create_file(dev, *attr);
	if (ret) {
		kfree(*attr);
		*attr = NULL;
		return ERR_PTR(ret);
	}

	return *attr;
}

void aipu_common_destroy_attr(struct device *dev, struct device_attribute **attr)
{
	if (!dev || !attr || !*attr)
		return;

	device_remove_file(dev, *attr);
	kfree(*attr);
	*attr = NULL;
}

int aipu_common_init_reg_irq(struct platform_device *p_dev, struct aipu_partition *partition,
			     struct io_region *reg, struct aipu_irq_object **irq_obj)
{
	int ret = 0;
	struct resource *res = NULL;
	u64 base = 0;
	u64 size = 0;
	int irqnum = 0;

	if (!p_dev || !reg || !irq_obj)
		return -EINVAL;

	res = platform_get_resource(p_dev, IORESOURCE_MEM, 0);
	if (!res) {
		dev_err(&p_dev->dev, "get aipu IO region failed\n");
		return -EINVAL;
	}
	base = res->start;
	size = res->end - res->start + 1;
	dev_dbg(&p_dev->dev, "get aipu IO region: [0x%llx, 0x%llx]\n", base, res->end);

	ret = init_aipu_ioregion(reg, base, size);
	if (ret) {
		dev_err(&p_dev->dev,
			"create aipu IO region failed: base 0x%llx, size 0x%llx\n", base, size);
		return ret;
	}
	dev_dbg(&p_dev->dev, "init aipu IO region done: [0x%llx, 0x%llx]\n", base, res->end);

	irqnum = platform_get_irq(p_dev, 0);
	if (irqnum < 0) {
		dev_err(&p_dev->dev, "get aipu IRQ number failed\n");
		ret = irqnum;
		goto init_irq_fail;
	}
	dev_dbg(&p_dev->dev, "get aipu IRQ number: 0x%x\n", irqnum);

	*irq_obj = aipu_create_irq_object(&p_dev->dev, irqnum, partition, "aipu");
	if (!*irq_obj) {
		dev_err(&p_dev->dev, "create IRQ object failed: IRQ 0x%x\n", (int)res->start);
		ret = -EFAULT;
		goto init_irq_fail;
	}
	dev_dbg(&p_dev->dev, "init aipu IRQ done\n");

	/* success */
	goto finish;

init_irq_fail:
	deinit_aipu_ioregion(reg);
	reg->kern = NULL;
	reg->phys = 0;
	reg->size = 0;

finish:
	return ret;
}
