// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2023-2025 Arm Technology (China) Co. Ltd. */

#include <linux/module.h>
#include <linux/version.h>
#include <linux/file.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include "aipu_dma_buf.h"
#include "aipu_priv.h"
#include "armchina_aipu_soc.h"

static inline struct sg_table *
aipu_dma_buf_map_attachment(struct dma_buf_attachment *attach,
			    enum dma_data_direction dir)
{
#if KERNEL_VERSION(6, 2, 0) <= LINUX_VERSION_CODE
	return dma_buf_map_attachment_unlocked(attach, dir);
#else
	return dma_buf_map_attachment(attach, dir);
#endif
}

static inline void
aipu_dma_buf_unmap_attachment(struct dma_buf_attachment *attach,
			      struct sg_table *table,
			      enum dma_data_direction dir)
{
#if KERNEL_VERSION(6, 2, 0) <= LINUX_VERSION_CODE
	dma_buf_unmap_attachment_unlocked(attach, table, dir);
#else
	dma_buf_unmap_attachment(attach, table, dir);
#endif
}

static int aipu_dma_buf_attach(struct dma_buf *dmabuf, struct dma_buf_attachment *attach)
{
	struct aipu_dma_buf_priv *priv = dmabuf->priv;
	int ret = 0;

	if (!priv)
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (priv->freed)
		ret = -EINVAL;
	else
		priv->attach_cnt++;
	mutex_unlock(&priv->lock);
	return ret;
}

static void aipu_dma_buf_detach(struct dma_buf *dmabuf, struct dma_buf_attachment *attach)
{
	struct aipu_dma_buf_priv *priv = dmabuf->priv;

	if (!priv)
		return;

	mutex_lock(&priv->lock);
	if (priv->attach_cnt)
		priv->attach_cnt--;
	mutex_unlock(&priv->lock);
}

static struct sg_table *aipu_map_dma_buf(struct dma_buf_attachment *attach,
					 enum dma_data_direction dir)
{
	struct sg_table *sgt;
	struct aipu_dma_buf_priv *priv = attach->dmabuf->priv;
	int ret;

	if (!priv)
		return ERR_PTR(-EINVAL);

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	mutex_lock(&priv->lock);
	if (priv->freed || !priv->pages || !priv->page_count) {
		dev_err(priv->mm->dev, "map of a dma-buf whose memory is unavailable\n");
		ret = -EINVAL;
		goto err_unlock;
	}

	ret = sg_alloc_table_from_pages(sgt, priv->pages, priv->page_count,
					0, (u64)priv->page_count << PAGE_SHIFT,
					GFP_KERNEL);
	if (ret < 0) {
		dev_err(priv->mm->dev, "failed to build sgtable from pages (%d)\n", ret);
		goto err_unlock;
	}

	ret = dma_map_sgtable(attach->dev, sgt, dir, 0);
	if (ret) {
		dev_err(priv->mm->dev, "failed to map sgtable for attached dev (%d)\n", ret);
		sg_free_table(sgt);
		goto err_unlock;
	}
	priv->map_cnt++;
	mutex_unlock(&priv->lock);

	return sgt;

err_unlock:
	mutex_unlock(&priv->lock);
	kfree(sgt);
	return ERR_PTR(ret);
}

static void aipu_unmap_dma_buf(struct dma_buf_attachment *attach, struct sg_table *sgt,
			       enum dma_data_direction dir)
{
	struct aipu_dma_buf_priv *priv = attach->dmabuf->priv;

	dma_unmap_sgtable(attach->dev, sgt, dir, 0);
	sg_free_table(sgt);
	kfree(sgt);

	if (priv) {
		mutex_lock(&priv->lock);
		if (priv->map_cnt)
			priv->map_cnt--;
		mutex_unlock(&priv->lock);
	}
}

static int aipu_dma_buf_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	int ret = 0;
	unsigned long saved_pgoff, base_pgoff, target_pgoff, req_pages;
	u64 total_pages;
	struct aipu_dma_buf_priv *priv = (struct aipu_dma_buf_priv *)dmabuf->priv;

	if (!priv)
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (priv->freed) {
		mutex_unlock(&priv->lock);
		return -EINVAL;
	}

	saved_pgoff = vma->vm_pgoff;
	req_pages = vma_pages(vma);
	total_pages = priv->bytes >> PAGE_SHIFT;
	base_pgoff = priv->dev_pa >> PAGE_SHIFT;

	if (!req_pages || saved_pgoff >= total_pages ||
	    req_pages > total_pages - saved_pgoff ||
	    check_add_overflow(base_pgoff, saved_pgoff, &target_pgoff) ||
	    (u64)target_pgoff >= (AIPU_WBUF_MMAP_BASE >> PAGE_SHIFT)) {
		mutex_unlock(&priv->lock);
		return -EINVAL;
	}

	vma->vm_pgoff = target_pgoff;
	/*
	 * NULL filp: the backing buffer is owned by this export, not by any fd.
	 */
	ret = aipu_mm_mmap_buf(priv->mm, vma, NULL);
	vma->vm_pgoff = saved_pgoff;
	mutex_unlock(&priv->lock);
	return ret;
}

static int aipu_dma_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct aipu_dma_buf_priv *priv = (struct aipu_dma_buf_priv *)dmabuf->priv;

	if (!priv)
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (priv->freed || !priv->va) {
		mutex_unlock(&priv->lock);
		return -EINVAL;
	}
	map->is_iomem = false;
	map->vaddr = priv->va;
	priv->vmap_cnt++;
	mutex_unlock(&priv->lock);
	return 0;
}

static void aipu_dma_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct aipu_dma_buf_priv *priv = (struct aipu_dma_buf_priv *)dmabuf->priv;

	if (!priv)
		return;

	mutex_lock(&priv->lock);
	if (priv->vmap_cnt)
		priv->vmap_cnt--;
	mutex_unlock(&priv->lock);
}

/* Reclaim the backing allocation on final dma_buf release (refcount == 0). */
static int aipu_dma_buf_free_backing(struct aipu_dma_buf_priv *priv)
{
	struct aipu_buf_desc buf;

	memset(&buf, 0, sizeof(buf));
	buf.pa = priv->dev_pa;
	buf.dev_offset = priv->dev_pa;
	buf.bytes = priv->bytes;
	buf.region = AIPU_BUF_REGION_DEFAULT;
	buf.asid = AIPU_BUF_ASID_0;
	buf.exec_id = 0;

	return aipu_free_dma_iova_phy(priv->mm, &buf, NULL);
}

void aipu_dma_buf_finish_deferred_release(struct aipu_dma_buf_priv *priv)
{
	if (!priv)
		return;

	aipu_dma_buf_free_backing(priv);
	if (priv->backing_buf) {
		aipu_mm_v3_buffer_put(priv->backing_buf);
		priv->backing_buf = NULL;
	}

	mutex_destroy(&priv->lock);
	kfree(priv);
}

static void aipu_dma_release(struct dma_buf *dmabuf)
{
	struct aipu_dma_buf_priv *priv = (struct aipu_dma_buf_priv *)dmabuf->priv;
	struct aipu_memory_manager *mm;
	struct aipu_priv *aipu;
	unsigned long flags;

	if (!priv)
		return;

	mm = priv->mm;
	aipu = mm ? container_of(mm, struct aipu_priv, mm) : NULL;

	/*
	 * Final dma_buf release is the sole authoritative backing-memory
	 * destruction point. Acquire mm->dma_res_sem via trylock so release
	 * triggered inside a detach path never self-deadlocks; if any NPU job
	 * is active on the shared domain (including callers using
	 * GET_DMA_BUF_INFO without an attachment) or dma_res_sem is contended,
	 * defer unmap/page-free until global_active_jobs reaches zero.
	 */
	if (mm && aipu && READ_ONCE(mm->dma_res_writer) == current &&
	    !armchina_aipu_has_active_jobs(aipu)) {
		aipu_dma_buf_finish_deferred_release(priv);
		armchina_aipu_users_put();
		return;
	}

	if (mm && aipu && aipu_dma_res_write_trylock(mm)) {
		if (!armchina_aipu_has_active_jobs(aipu)) {
			aipu_dma_buf_finish_deferred_release(priv);
			aipu_dma_res_write_unlock(mm);
			/* the export's use of the driver ends here */
			armchina_aipu_users_put();
			return;
		}
		priv->deferred_mod_pinned = try_module_get(THIS_MODULE);
		spin_lock_irqsave(&mm->deferred_reclaim_lock, flags);
		list_add_tail(&priv->deferred_node, &mm->deferred_dmabufs);
		atomic_inc(&mm->deferred_reclaim_pending);
		spin_unlock_irqrestore(&mm->deferred_reclaim_lock, flags);
		aipu_dma_res_write_unlock(mm);

		/* Dekker check in case the last active job retired concurrently. */
		smp_mb();
		if (!armchina_aipu_has_active_jobs(aipu))
			armchina_aipu_schedule_deferred_reclaim(aipu);
		return;
	}

	if (mm && aipu) {
		priv->deferred_mod_pinned = try_module_get(THIS_MODULE);
		spin_lock_irqsave(&mm->deferred_reclaim_lock, flags);
		list_add_tail(&priv->deferred_node, &mm->deferred_dmabufs);
		atomic_inc(&mm->deferred_reclaim_pending);
		spin_unlock_irqrestore(&mm->deferred_reclaim_lock, flags);
		smp_mb();
		armchina_aipu_schedule_deferred_reclaim(aipu);
		return;
	}

	aipu_dma_buf_finish_deferred_release(priv);
	armchina_aipu_users_put();
}

static int aipu_dma_buf_begin_cpu_access(struct dma_buf *dmabuf,
					 enum dma_data_direction dir)
{
	struct aipu_dma_buf_priv *priv = (struct aipu_dma_buf_priv *)dmabuf->priv;
	int ret = 0;

	if (!priv)
		return -EINVAL;

	/*
	 * Preserve CPU cache synchronization for existing fd/VMA holders even
	 * after logical FREE_DMA_BUF: backing pages remain pinned until final
	 * aipu_dma_release().
	 */
	mutex_lock(&priv->lock);
	if (priv->pages && priv->page_count)
		ret = aipu_mm_sync_pages(priv->mm, priv->pages, priv->page_count, dir, true);
	else
		ret = -EOPNOTSUPP;
	mutex_unlock(&priv->lock);
	return ret;
}

static int aipu_dma_buf_end_cpu_access(struct dma_buf *dmabuf,
				       enum dma_data_direction dir)
{
	struct aipu_dma_buf_priv *priv = (struct aipu_dma_buf_priv *)dmabuf->priv;
	int ret = 0;

	if (!priv)
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (priv->pages && priv->page_count)
		ret = aipu_mm_sync_pages(priv->mm, priv->pages, priv->page_count, dir, false);
	else
		ret = -EOPNOTSUPP;
	mutex_unlock(&priv->lock);
	return ret;
}

static struct dma_buf_ops aipu_dma_buf_ops = {
	.attach = aipu_dma_buf_attach,
	.detach = aipu_dma_buf_detach,
	.map_dma_buf = aipu_map_dma_buf,
	.unmap_dma_buf = aipu_unmap_dma_buf,
	.begin_cpu_access = aipu_dma_buf_begin_cpu_access,
	.end_cpu_access = aipu_dma_buf_end_cpu_access,
	.mmap   = aipu_dma_buf_mmap,
	.vmap   = aipu_dma_vmap,
	.vunmap = aipu_dma_vunmap,
	.release = aipu_dma_release,
};

int aipu_alloc_dma_buf_user(struct aipu_memory_manager *mm, struct aipu_dma_buf_request *request,
			    struct aipu_dma_buf_request __user *ureq)
{
	int ret = 0;
	int fd = -1;
	struct aipu_buf_request inter_req;
	struct aipu_dma_buf_priv *priv = NULL;
	struct aipu_iova_buffer *backing_buf = NULL;
	void *va = NULL;
	struct page **pages = NULL;
	u32 page_count = 0;
	struct dma_buf *dmabuf = NULL;

	DEFINE_DMA_BUF_EXPORT_INFO(exp);

	if (!mm || !request || !request->bytes)
		return -EINVAL;

	/*
	 * DMA-BUF export requires page-backed V3 custom-IOVA allocations so
	 * map_dma_buf() and begin/end_cpu_access() are fully functional.
	 * Reject unsupported non-IOMMU fallback exports upfront rather than
	 * exposing non-functional exporter ops.
	 */
	if (mm->version != AIPU_ISA_VERSION_ZHOUYI_V3 ||
	    !mm->has_iommu || !mm->use_v3_custom_iova)
		return -EOPNOTSUPP;

	memset(&inter_req, 0, sizeof(struct aipu_buf_request));
	inter_req.bytes = request->bytes;
	inter_req.align_in_page = 1;
	inter_req.region = AIPU_BUF_REGION_DEFAULT;
	inter_req.asid = AIPU_BUF_ASID_0;
	inter_req.exec_id = 0;
	inter_req.alloc_mode = AIPU_DMA_BUF_MALLOC_DEFAULT;
	inter_req.data_type = AIPU_MM_DATA_TYPE_KMD_DMA_BUF;

	ret = aipu_alloc_dma_iova_phy(mm, &inter_req, NULL);
	if (ret) {
		dev_err(mm->dev, "alloc phy memory fail (%d).\n", ret);
		return ret;
	}

	ret = aipu_mm_v3_pin_dma_buf_backing(mm, inter_req.desc.pa, inter_req.asid,
					     &backing_buf, &va, &pages, &page_count);
	if (ret) {
		dev_err(mm->dev, "failed to pin backing block for dma-buf export (%d)\n", ret);
		goto fail;
	}

	priv = kzalloc(sizeof(*priv), GFP_KERNEL);
	if (!priv) {
		ret = -ENOMEM;
		goto fail;
	}
	mutex_init(&priv->lock);
	INIT_LIST_HEAD(&priv->deferred_node);

	priv->mm = mm;
	priv->backing_buf = backing_buf;
	priv->dev_pa = inter_req.desc.pa;
	priv->dma_pa = inter_req.desc.pa;
	priv->bytes = inter_req.desc.bytes;
	priv->va = va;
	priv->pages = pages;
	priv->page_count = page_count;
	priv->deferred_mod_pinned = false;

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		ret = fd;
		goto fail;
	}

	exp.ops = &aipu_dma_buf_ops;
	exp.size = inter_req.desc.bytes;
	exp.flags = O_RDWR | O_CLOEXEC;
	exp.priv = priv;

	dmabuf = dma_buf_export(&exp);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		put_unused_fd(fd);
		goto fail;
	}
	/*
	 * From here on, dma_buf owns priv and backing_buf; dropping the last
	 * ref runs aipu_dma_release() which releases backing memory, priv, and
	 * the driver user count.
	 */
	armchina_aipu_users_get();

	request->fd = fd;
	if (ureq && copy_to_user(ureq, request, sizeof(*request))) {
		put_unused_fd(fd);
		dma_buf_put(dmabuf);
		return -EFAULT;
	}

	fd_install(fd, dmabuf->file);
	return 0;

fail:
	if (priv) {
		mutex_destroy(&priv->lock);
		kfree(priv);
	}
	aipu_mm_free(mm, &inter_req.desc, NULL, true);
	if (backing_buf)
		aipu_mm_v3_buffer_put(backing_buf);
	return ret;
}

int aipu_alloc_dma_buf(struct aipu_memory_manager *mm, struct aipu_dma_buf_request *request)
{
	return aipu_alloc_dma_buf_user(mm, request, NULL);
}

/*
 * aipu_dma_buf_get_own - resolve an fd to a dma-buf THIS driver exported
 *
 * dma_buf_get() returns an ERR_PTR -- ERR_PTR(-EBADF) for a non-existent fd,
 * ERR_PTR(-EINVAL) for an fd that is not a dma-buf -- which every caller here
 * used to test for NULL and then dereference. Worse, a successful get was
 * enough: dmabuf->priv was cast to ours with no check of who exported it, so
 * a dma-buf fd from any other exporter on the system (DRM, v4l2, udmabuf)
 * arrived here and had that exporter's private struct reinterpreted as this
 * driver's -- read for a "pa" and "bytes" to free, and finally passed to
 * devm_kfree() against a device it was never allocated on. Both halves are
 * reachable by an unprivileged caller with any junk fd.
 *
 * Return: a referenced dma_buf exported by this driver, or an ERR_PTR.
 */
static struct dma_buf *aipu_dma_buf_get_own(int fd)
{
	struct dma_buf *dmabuf;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return dmabuf;

	if (dmabuf->ops != &aipu_dma_buf_ops) {
		dma_buf_put(dmabuf);
		return ERR_PTR(-EINVAL);
	}

	return dmabuf;
}

int aipu_free_dma_buf(struct aipu_memory_manager *mm, int fd)
{
	int ret = 0;
	struct dma_buf *dmabuf = NULL;
	struct aipu_dma_buf_priv *priv = NULL;

	if (!mm || fd < 0)
		return -EINVAL;

	dmabuf = aipu_dma_buf_get_own(fd);
	if (IS_ERR(dmabuf)) {
		dev_err(mm->dev, "can't get an aipu dmabuf by fd %d (%ld).\n",
			fd, PTR_ERR(dmabuf));
		return PTR_ERR(dmabuf);
	}

	priv = (struct aipu_dma_buf_priv *)dmabuf->priv;

	/*
	 * Refuse while external attachments, DMA mappings, or kernel vmaps
	 * remain active. Backing pages and IOVA are never destroyed here; final
	 * dma_buf release (aipu_dma_release) is the authoritative destruction
	 * point once every fd, VMA, and importer reference has dropped.
	 */
	mutex_lock(&priv->lock);
	if (priv->attach_cnt || priv->map_cnt || priv->vmap_cnt)
		ret = -EBUSY;
	else if (priv->freed)
		ret = -EINVAL;
	else
		priv->freed = true;
	mutex_unlock(&priv->lock);

	dma_buf_put(dmabuf);
	return ret;
}

int aipu_get_dma_buf_info(struct aipu_dma_buf *dmabuf_info)
{
	struct dma_buf *dmabuf = NULL;
	struct aipu_dma_buf_priv *priv = NULL;

	if (!dmabuf_info || dmabuf_info->fd < 0)
		return -EINVAL;

	dmabuf = aipu_dma_buf_get_own(dmabuf_info->fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	priv = (struct aipu_dma_buf_priv *)dmabuf->priv;
	mutex_lock(&priv->lock);
	if (priv->freed) {
		mutex_unlock(&priv->lock);
		dma_buf_put(dmabuf);
		return -EINVAL;
	}
	dmabuf_info->pa = priv->dev_pa;
	dmabuf_info->bytes = priv->bytes;
	mutex_unlock(&priv->lock);

	dma_buf_put(dmabuf);
	return 0;
}

/* Detach and free one importer entry outside mm->lock (never nest dma_resv_lock inside mm->lock). */
static void aipu_importer_teardown(struct aipu_memory_manager *mm,
				   struct aipu_dma_buf_importer *im_buf)
{
	if (!im_buf)
		return;

	if (!im_buf->self_export && im_buf->table)
		aipu_dma_buf_unmap_attachment(im_buf->attach, im_buf->table, DMA_BIDIRECTIONAL);
	if (im_buf->attach)
		dma_buf_detach(im_buf->dmabuf, im_buf->attach);
	if (im_buf->dmabuf)
		dma_buf_put(im_buf->dmabuf);
	kfree(im_buf);
}

static int aipu_validate_dma_sgt_contiguous(struct aipu_memory_manager *mm,
					    struct sg_table *table,
					    u64 *out_addr, u64 *out_len)
{
	struct scatterlist *sg;
	u64 first_addr = 0, total_len = 0, expected_next = 0, end_addr;
	unsigned int i;

	if (!table || !table->sgl || !table->nents)
		return -EINVAL;

	for_each_sgtable_dma_sg(table, sg, i) {
		u64 addr = (u64)sg_dma_address(sg);
		u64 len = (u64)sg_dma_len(sg);

		if (!len)
			return -EINVAL;
		if (i == 0) {
			if (!addr)
				return -EINVAL;
			first_addr = addr;
			total_len = len;
			if (check_add_overflow(addr, len, &expected_next))
				return -EINVAL;
		} else {
			if (addr != expected_next)
				return -EOPNOTSUPP;
			if (check_add_overflow(total_len, len, &total_len) ||
			    check_add_overflow(addr, len, &expected_next))
				return -EINVAL;
		}
	}

	if (!total_len || check_add_overflow(first_addr, total_len - 1, &end_addr))
		return -EINVAL;
	if (mm->dma_mask && mm->dma_mask < 64 && end_addr > DMA_BIT_MASK(mm->dma_mask))
		return -EINVAL;

	*out_addr = first_addr;
	*out_len = total_len;
	return 0;
}

int aipu_attach_dma_buf_user(struct aipu_memory_manager *mm, struct aipu_dma_buf *dmabuf_info,
			     struct aipu_dma_buf __user *uinfo, struct file *filp)
{
	struct dma_buf *dmabuf = NULL;
	struct dma_buf_attachment *attach = NULL;
	struct sg_table *table = NULL;
	struct aipu_dma_buf_importer *im_buf = NULL;
	int ret = -EINVAL;

	if (!mm || !dmabuf_info || dmabuf_info->fd < 0)
		return -EINVAL;

	dmabuf = dma_buf_get(dmabuf_info->fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	im_buf = kzalloc(sizeof(*im_buf), GFP_KERNEL);
	if (!im_buf) {
		ret = -ENOMEM;
		goto err_put;
	}
	INIT_LIST_HEAD(&im_buf->node);

	if (mm->use_v3_custom_iova) {
		struct aipu_dma_buf_priv *priv;
		u64 pa = 0, bytes = 0;

		/*
		 * With the V3 exclusive unmanaged IOMMU domain attached, we
		 * NEVER read sg_phys() or call iommu_map_sg() on an imported
		 * DMA-BUF scatterlist (incompatible with CONFIG_DMABUF_DEBUG),
		 * and standard dma-iommu DMA addresses target the unattached
		 * default domain. Only exporter-coordinated AIPU DMA-BUFs
		 * (already mapped in mm->iommu_domain with explicit backing
		 * ownership) are supported here; foreign imports are rejected.
		 */
		if (dmabuf->ops != &aipu_dma_buf_ops) {
			dev_err_ratelimited(mm->dev,
					    "ATTACH_DMA_BUF: foreign dma-buf import unsupported on V3 unmanaged IOMMU domain\n");
			ret = -EOPNOTSUPP;
			goto err_free;
		}

		priv = dmabuf->priv;
		if (!priv || priv->mm != mm) {
			ret = -EOPNOTSUPP;
			goto err_free;
		}

		attach = dma_buf_attach(dmabuf, mm->dev);
		if (IS_ERR(attach)) {
			ret = PTR_ERR(attach);
			attach = NULL;
			goto err_free;
		}

		mutex_lock(&priv->lock);
		if (priv->freed) {
			mutex_unlock(&priv->lock);
			ret = -EINVAL;
			goto err_detach;
		}
		pa = priv->dev_pa;
		bytes = priv->bytes;
		mutex_unlock(&priv->lock);

		dmabuf_info->pa = pa;
		dmabuf_info->bytes = bytes;
		im_buf->dev_pa = pa;
		im_buf->map_size = bytes;
		im_buf->self_export = true;
	} else {
		u64 dma_addr = 0, dma_len = 0;

		attach = dma_buf_attach(dmabuf, mm->dev);
		if (IS_ERR(attach)) {
			ret = PTR_ERR(attach);
			attach = NULL;
			goto err_free;
		}

		table = aipu_dma_buf_map_attachment(attach, DMA_BIDIRECTIONAL);
		if (IS_ERR(table)) {
			ret = PTR_ERR(table);
			table = NULL;
			goto err_detach;
		}

		/*
		 * Consume attachment DMA addresses directly (sg_dma_address /
		 * sg_dma_len only; never touch sg_page/sg_phys) and reject
		 * non-contiguous or out-of-range imports.
		 */
		ret = aipu_validate_dma_sgt_contiguous(mm, table, &dma_addr, &dma_len);
		if (ret)
			goto err_unmap;

		dmabuf_info->pa = dma_addr;
		dmabuf_info->bytes = dma_len;
		im_buf->dev_pa = dma_addr;
		im_buf->map_size = 0;
		im_buf->self_export = false;
	}

	im_buf->fd = dmabuf_info->fd;
	im_buf->attach = attach;
	im_buf->table = table;
	/* Keep our own dmabuf ref for the attachment's lifetime. */
	im_buf->dmabuf = dmabuf;
	im_buf->filp = filp;

	/*
	 * Copy result to userspace BEFORE publishing im_buf onto mm->importer_bufs
	 * so copy failure rolls back this exact importer object without any
	 * fd-lookup ambiguity.
	 */
	if (uinfo && copy_to_user(uinfo, dmabuf_info, sizeof(*dmabuf_info))) {
		aipu_importer_teardown(mm, im_buf);
		return -EFAULT;
	}

	mutex_lock(&mm->lock);
	list_add(&im_buf->node, &mm->importer_bufs->node);
	mutex_unlock(&mm->lock);

	return 0;

err_unmap:
	aipu_dma_buf_unmap_attachment(attach, table, DMA_BIDIRECTIONAL);
err_detach:
	dma_buf_detach(dmabuf, attach);
err_free:
	kfree(im_buf);
err_put:
	dma_buf_put(dmabuf);
	return ret;
}

int aipu_attach_dma_buf(struct aipu_memory_manager *mm, struct aipu_dma_buf *dmabuf_info,
			struct file *filp)
{
	return aipu_attach_dma_buf_user(mm, dmabuf_info, NULL, filp);
}

int aipu_detach_dma_buf(struct aipu_memory_manager *mm, int fd, struct file *filp)
{
	struct dma_buf *dmabuf;
	struct aipu_dma_buf_importer *im_buf = NULL;
	struct aipu_dma_buf_importer *next = NULL;
	struct aipu_dma_buf_importer *victim = NULL;

	if (!mm || !filp || fd < 0)
		return -EINVAL;

	/*
	 * Require a live dma_buf identity match owned by this file (never fall
	 * back to bare numeric fd matching, which can detach an unrelated
	 * import after fd reuse). Imports whose dma-buf fd was closed without
	 * detaching are reclaimed when this AIPU file closes.
	 */
	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	mutex_lock(&mm->lock);
	list_for_each_entry_safe(im_buf, next, &mm->importer_bufs->node, node) {
		if (im_buf->filp == filp && im_buf->dmabuf == dmabuf) {
			victim = im_buf;
			if (im_buf->fd == fd)
				break;
		}
	}
	if (victim)
		list_del_init(&victim->node);
	mutex_unlock(&mm->lock);

	dma_buf_put(dmabuf);

	if (!victim)
		return -EINVAL;

	aipu_importer_teardown(mm, victim);
	return 0;
}

/*
 * aipu_detach_dma_buf_by_filp - reclaim imports an owner never detached
 *
 * Called from aipu_release() (the fd-close path, which always runs on process
 * exit) or from orphan cleanup once orphaned hardware jobs finish.
 */
void aipu_detach_dma_buf_by_filp(struct aipu_memory_manager *mm, struct file *filp)
{
	struct aipu_dma_buf_importer *im_buf = NULL;
	struct aipu_dma_buf_importer *next = NULL;
	LIST_HEAD(to_free);

	if (!mm || !mm->importer_bufs)
		return;

	mutex_lock(&mm->lock);
	list_for_each_entry_safe(im_buf, next, &mm->importer_bufs->node, node) {
		if (im_buf->filp == filp)
			list_move_tail(&im_buf->node, &to_free);
	}
	mutex_unlock(&mm->lock);

	list_for_each_entry_safe(im_buf, next, &to_free, node) {
		list_del_init(&im_buf->node);
		aipu_importer_teardown(mm, im_buf);
	}
}

void aipu_dma_buf_retag_filp(struct aipu_memory_manager *mm, struct file *old_filp,
			     struct file *new_tag)
{
	struct aipu_dma_buf_importer *im_buf = NULL;

	if (!mm || !mm->importer_bufs || !old_filp || !new_tag)
		return;

	mutex_lock(&mm->lock);
	list_for_each_entry(im_buf, &mm->importer_bufs->node, node) {
		if (im_buf->filp == old_filp)
			im_buf->filp = new_tag;
	}
	mutex_unlock(&mm->lock);
}

#if KERNEL_VERSION(6, 13, 0) <= LINUX_VERSION_CODE
MODULE_IMPORT_NS("DMA_BUF");
#else
MODULE_IMPORT_NS(DMA_BUF);
#endif
