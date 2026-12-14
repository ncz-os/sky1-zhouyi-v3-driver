// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#include "aipu_tcb.h"
#include "aipu_mm.h"

bool is_grid_end(struct aipu_tcb *tcb)
{
	if (!tcb)
		return true;
	return IS_GRID_END(tcb->flag);
}
