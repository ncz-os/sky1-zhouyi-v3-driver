// SPDX-License-Identifier: GPL-2.0
// Copyright 2024 Cix Technology Group Co., Ltd. All Rights Reserved.
#ifndef __CIX_SKY1_SOC_H__
#define __CIX_SKY1_SOC_H__

#include <linux/reset.h>
#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq-event.h>
#include "aipu_priv.h"

#define CIX_NPU_PD_MAX_NUM				(3)
struct cix_aipu_priv {
	struct device *pd_core[CIX_NPU_PD_MAX_NUM];
	struct device_link *pd_link[CIX_NPU_PD_MAX_NUM];
	struct device *opp_pmdomain;
	unsigned long cur_freq;
	struct device_link *opp_dl;
	bool opp_added;	/* the perf domain's OPPs were added by us, not by its genpd */
	struct devfreq_dev_profile devfreq_profile;
	struct devfreq *devfreq;
};

int sky1_npu_pm_runtime_get_sync(struct device *dev);
int sky1_npu_pm_runtime_put(struct device *dev);

#endif /* __CIX_SKY1_SOC_H__ */
