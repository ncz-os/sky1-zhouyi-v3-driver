/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#ifndef __AIPU_DMA_BUF_H__
#define __AIPU_DMA_BUF_H__

#include <linux/dma-buf.h>
#include <linux/list.h>
#include "armchina_aipu.h"
#include "aipu_mm.h"

struct aipu_dma_buf_priv {
	struct aipu_memory_manager *mm;
	struct aipu_iova_buffer *backing_buf;
	struct list_head deferred_node;
	u64 dev_pa;   /* the addr configured into NPU */
	u64 dma_pa;   /* the original addr from dma subsystem */
	u64 bytes;
	void *va;
	struct page **pages;  /* source pages from aipu_phy_block (scattered) */
	u32 page_count;       /* number of pages */
	/*
	 * Final dma_buf release (aipu_dma_release) is the authoritative point
	 * where backing memory is destroyed (or deferred until active NPU jobs
	 * drain). FREE_DMA_BUF only marks @freed once no attachments, DMA
	 * mappings, or kernel vmaps remain.
	 */
	struct mutex lock;
	u32 attach_cnt;
	u32 map_cnt;
	u32 vmap_cnt;
	bool freed;
	bool deferred_mod_pinned;
};

struct aipu_dma_buf_importer {
	int fd;
	struct dma_buf_attachment *attach;
	struct sg_table *table;
	struct list_head node;
	/*
	 * dma_buf reference held for the whole lifetime of this attachment, and
	 * the file that created it. filp lets aipu_release() reclaim imports the
	 * owner never detached (e.g. on crash); holding our own dmabuf ref makes
	 * that teardown safe regardless of userspace fd close order.
	 */
	struct dma_buf *dmabuf;
	struct file *filp;
	/*
	 * Self-export (exporter-coordinated) imports reuse the backing V3 IOVA
	 * directly without calling dma_buf_map_attachment() or iommu_map_sg().
	 * Standard DMA-API imports store the attachment's DMA span in @dev_pa
	 * with @table non-NULL and @self_export == false.
	 */
	u64 dev_pa;
	u64 map_size;
	bool self_export;
};

int aipu_alloc_dma_buf(struct aipu_memory_manager *mm, struct aipu_dma_buf_request *request);
int aipu_alloc_dma_buf_user(struct aipu_memory_manager *mm, struct aipu_dma_buf_request *request,
			    struct aipu_dma_buf_request __user *ureq);
int aipu_free_dma_buf(struct aipu_memory_manager *mm, int fd);
int aipu_get_dma_buf_info(struct aipu_dma_buf *dmabuf_info);
int aipu_attach_dma_buf(struct aipu_memory_manager *mm, struct aipu_dma_buf *dmabuf_info,
			struct file *filp);
int aipu_attach_dma_buf_user(struct aipu_memory_manager *mm, struct aipu_dma_buf *dmabuf_info,
			     struct aipu_dma_buf __user *uinfo, struct file *filp);
int aipu_detach_dma_buf(struct aipu_memory_manager *mm, int fd, struct file *filp);
void aipu_detach_dma_buf_by_filp(struct aipu_memory_manager *mm, struct file *filp);
void aipu_dma_buf_retag_filp(struct aipu_memory_manager *mm, struct file *old_filp,
			     struct file *new_tag);
void aipu_dma_buf_finish_deferred_release(struct aipu_dma_buf_priv *priv);

#endif /* __AIPU_DMA_BUF_H__ */
