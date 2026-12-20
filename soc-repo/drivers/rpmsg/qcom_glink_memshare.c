// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/list.h>
#include <linux/rpmsg/qcom_glink.h>
#include <linux/slab.h>
#include <linux/types.h>

struct qcom_glink_mem_entry {
	struct device *dev;
	void *va;
	dma_addr_t dma;
	dma_addr_t da;
	size_t len;
	struct list_head node;
	atomic_t refcount;
	struct completion drained;
};

static DEFINE_SPINLOCK(qcom_glink_mem_entry_lock);
static LIST_HEAD(qcom_glink_mem_entries);

static bool qcom_glink_mem_entry_overlap(dma_addr_t da1, size_t len1,
					 dma_addr_t da2, size_t len2)
{
	if (da1 <= da2)
		return (u64)(da2 - da1) < (u64)len1;

	return (u64)(da1 - da2) < (u64)len2;
}

struct qcom_glink_mem_entry *
qcom_glink_mem_entry_init(struct device *dev, void *va, dma_addr_t dma,
			  size_t len, dma_addr_t da)
{
	struct qcom_glink_mem_entry *mem;
	struct qcom_glink_mem_entry *entry;
	unsigned long flags;

	if (!dev || !va || !len)
		return NULL;

	if (len - 1 > (size_t)(~(dma_addr_t)0 - da))
		return NULL;

	mem = kzalloc(sizeof(*mem), GFP_KERNEL);
	if (!mem)
		return NULL;

	mem->dev = dev;
	mem->va = va;
	mem->dma = dma;
	mem->da = da;
	mem->len = len;
	atomic_set(&mem->refcount, 1);
	init_completion(&mem->drained);
	INIT_LIST_HEAD(&mem->node);

	spin_lock_irqsave(&qcom_glink_mem_entry_lock, flags);
	list_for_each_entry(entry, &qcom_glink_mem_entries, node) {
		if (qcom_glink_mem_entry_overlap(entry->da, entry->len,
						 da, len)) {
			spin_unlock_irqrestore(&qcom_glink_mem_entry_lock, flags);
			kfree(mem);
			return NULL;
		}
	}
	list_add_tail(&mem->node, &qcom_glink_mem_entries);
	spin_unlock_irqrestore(&qcom_glink_mem_entry_lock, flags);

	return mem;
}
EXPORT_SYMBOL_GPL(qcom_glink_mem_entry_init);

void qcom_glink_mem_entry_put(struct qcom_glink_mem_entry *mem)
{
	int refs;

	if (!mem)
		return;

	refs = atomic_dec_return(&mem->refcount);
	if (WARN_ON_ONCE(refs < 0))
		return;
	if (!refs)
		complete(&mem->drained);
}
EXPORT_SYMBOL_GPL(qcom_glink_mem_entry_put);

void qcom_glink_mem_entry_free(struct qcom_glink_mem_entry *mem)
{
	struct qcom_glink_mem_entry *entry, *tmp;
	unsigned long flags;
	bool found = false;
	int refs;

	if (!mem)
		return;

	spin_lock_irqsave(&qcom_glink_mem_entry_lock, flags);
	list_for_each_entry_safe(entry, tmp, &qcom_glink_mem_entries, node) {
		if (entry == mem) {
			list_del(&mem->node);
			found = true;
			break;
		}
	}
	spin_unlock_irqrestore(&qcom_glink_mem_entry_lock, flags);

	if (!found)
		return;

	refs = atomic_dec_return(&mem->refcount);
	if (WARN_ON_ONCE(refs < 0))
		return;
	if (!refs)
		complete(&mem->drained);

	wait_for_completion(&mem->drained);
	kfree(mem);
}
EXPORT_SYMBOL_GPL(qcom_glink_mem_entry_free);

void *qcom_glink_prepare_da_for_cpu(u64 da, size_t len,
				    struct qcom_glink_mem_entry **entry)
{
	struct qcom_glink_mem_entry *mem;
	struct qcom_glink_mem_entry *found = NULL;
	unsigned long flags;
	u64 offset = 0;
	void *ptr = NULL;

	if (!entry)
		return NULL;

	*entry = NULL;
	if (!len)
		return NULL;

	spin_lock_irqsave(&qcom_glink_mem_entry_lock, flags);
	list_for_each_entry(mem, &qcom_glink_mem_entries, node) {
		if (!mem->va || !mem->len || da < (u64)mem->da)
			continue;

		offset = da - (u64)mem->da;
		if (offset >= (u64)mem->len)
			continue;

		if ((u64)len > (u64)mem->len - offset)
			continue;

		ptr = mem->va + offset;
		atomic_inc(&mem->refcount);
		found = mem;
		break;
	}
	spin_unlock_irqrestore(&qcom_glink_mem_entry_lock, flags);

	if (!found)
		return NULL;

	dma_sync_single_for_cpu(found->dev,
				found->dma + (dma_addr_t)offset, len,
				DMA_FROM_DEVICE);
	*entry = found;

	return ptr;
}
EXPORT_SYMBOL_GPL(qcom_glink_prepare_da_for_cpu);
