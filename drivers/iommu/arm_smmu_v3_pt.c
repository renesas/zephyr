/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "arm_smmu_v3_priv.h"

bool smmu_range_valid(const struct smmu_range *r)
{
	return r->size != 0U && ((r->base | r->size) & (SMMU_PAGE_SIZE - 1U)) == 0U &&
	       r->base < SMMU_ADDR_LIMIT && r->size <= SMMU_ADDR_LIMIT - r->base;
}

uint64_t smmu_arena_pa(const struct device *dev, const void *ptr)
{
	const struct smmu_config *cfg = dev->config;
	const struct smmu_data *data = dev->data;

	/* Internal only: all callers pass subobjects of the verified arena. */
	return data->arena_pa + ((uintptr_t)ptr - (uintptr_t)cfg->arena);
}

union smmu_page *smmu_alloc_page(const struct device *dev, enum smmu_page_kind kind)
{
	const struct smmu_config *cfg = dev->config;
	struct smmu_data *data = dev->data;

	if (kind != SMMU_PAGE_PT && kind != SMMU_PAGE_STREAM) {
		return NULL;
	}
	for (size_t i = 0; i < SMMU_POOL_PAGES; ++i) {
		if (data->page_kind[i] == SMMU_PAGE_FREE) {
			data->page_kind[i] = (uint8_t)kind;
			memset(&cfg->arena->pool[i], 0, SMMU_PAGE_SIZE);
			return &cfg->arena->pool[i];
		}
	}
	return NULL;
}

union smmu_page *smmu_page_at_pa(const struct device *dev, uint64_t pa,
			       enum smmu_page_kind kind)
{
	const struct smmu_config *cfg = dev->config;
	const struct smmu_data *data = dev->data;
	uint64_t base = smmu_arena_pa(dev, &cfg->arena->pool[0]);
	uint64_t offset;

	if (pa < base) {
		return NULL;
	}
	offset = pa - base;
	if (offset % SMMU_PAGE_SIZE != 0U || offset / SMMU_PAGE_SIZE >= SMMU_POOL_PAGES) {
		return NULL;
	}
	if (data->page_kind[offset / SMMU_PAGE_SIZE] != kind) {
		return NULL;
	}
	return &cfg->arena->pool[offset / SMMU_PAGE_SIZE];
}

static int smmu_pt_child(const struct device *dev, uint64_t *pte, union smmu_page **child)
{
	uint64_t val = sys_le64_to_cpu(*pte);

	if (val == 0U) {
		*child = smmu_alloc_page(dev, SMMU_PAGE_PT);
		if (*child == NULL) {
			return -ENOSPC;
		}
		*pte = sys_cpu_to_le64(smmu_arena_pa(dev, *child) | SMMU_PT_VALID);
		return 0;
	}
	if ((val & SMMU_PT_VALID) != SMMU_PT_VALID) {
		return -EIO;
	}
	*child = smmu_page_at_pa(dev, val & SMMU_PT_ADDR_MASK, SMMU_PAGE_PT);
	return *child != NULL ? 0 : -EIO;
}

static int smmu_map_identity(const struct device *dev, union smmu_page *root,
			     const struct smmu_mapping *map)
{
	/* AttrIndx=0 (Normal NC), no executable mappings, AF set in software. */
	uint64_t attrs = SMMU_PT_VALID | SMMU_PT_AP_EL0 | SMMU_PT_OSH | SMMU_PT_AF |
			 SMMU_PT_NG | SMMU_PT_PXN | SMMU_PT_UXN;
	uint64_t end;

	if (!smmu_range_valid(&map->range) ||
	    (map->access != IOMMU_MAP_READ &&
	     map->access != (IOMMU_MAP_READ | IOMMU_MAP_WRITE))) {
		return -EINVAL;
	}
	end = map->range.base + map->range.size;

	if (map->access == IOMMU_MAP_READ) {
		attrs |= SMMU_PT_AP_RO;
	}
	/* 32-bit VA, 4 KiB granule, TTBR0 only: L1[31:30], L2[29:21], L3[20:12]. */
	for (uint64_t addr = map->range.base; addr < end; addr += SMMU_PAGE_SIZE) {
		union smmu_page *l2;
		union smmu_page *l3;
		uint64_t *leaf;
		int ret;

		ret = smmu_pt_child(dev, &root->pte[addr >> 30], &l2);
		if (ret != 0) {
			return ret;
		}
		ret = smmu_pt_child(dev, &l2->pte[(addr >> 21) & (SMMU_PT_ENTRIES - 1U)], &l3);
		if (ret != 0) {
			return ret;
		}
		leaf = &l3->pte[(addr >> SMMU_PAGE_SHIFT) & (SMMU_PT_ENTRIES - 1U)];
		if (*leaf != 0U) {
			return -EEXIST;
		}
		*leaf = sys_cpu_to_le64(addr | attrs); /* IOVA and output PA are addr. */
	}
	return 0;
}

/* Only trusted trees produced here are freed; never use a hardware PA as a
 * CPU pointer. The caller must first make the root unreachable and synchronize.
 */
static void smmu_pt_release_level(const struct device *dev, union smmu_page *page,
				  unsigned int level)
{
	const struct smmu_config *cfg = dev->config;
	struct smmu_data *data = dev->data;

	if (level < 3U) {
		size_t entries = level == 1U ? 4U : SMMU_PT_ENTRIES;

		for (size_t i = 0; i < entries; ++i) {
			uint64_t pte = sys_le64_to_cpu(page->pte[i]);

			if ((pte & SMMU_PT_VALID) == SMMU_PT_VALID) {
				union smmu_page *child = smmu_page_at_pa(dev,
									pte & SMMU_PT_ADDR_MASK,
									SMMU_PAGE_PT);

				if (child != NULL) {
					smmu_pt_release_level(dev, child, level + 1U);
				}
			}
		}
	}
	data->page_kind[page - cfg->arena->pool] = SMMU_PAGE_FREE;
}

void smmu_pt_release(const struct device *dev, union smmu_page *root)
{
	smmu_pt_release_level(dev, root, 1U);
}

int smmu_pt_build(const struct device *dev, const struct smmu_mapping *maps, size_t count,
		  union smmu_page **out)
{
	union smmu_page *root = smmu_alloc_page(dev, SMMU_PAGE_PT);

	if (root == NULL) {
		return -ENOSPC;
	}
	for (size_t i = 0; i < count; ++i) {
		int ret = smmu_map_identity(dev, root, &maps[i]);

		if (ret != 0) {
			smmu_pt_release(dev, root);
			return ret;
		}
	}
	*out = root;
	return 0;
}

static union smmu_page *smmu_pt_lookup_l3(const struct device *dev, union smmu_page *root,
					 uint64_t addr)
{
	uint64_t desc = sys_le64_to_cpu(root->pte[addr >> 30]);
	union smmu_page *l2;

	if ((desc & SMMU_PT_VALID) != SMMU_PT_VALID) {
		return NULL;
	}
	l2 = smmu_page_at_pa(dev, desc & SMMU_PT_ADDR_MASK, SMMU_PAGE_PT);
	if (l2 == NULL) {
		return NULL;
	}
	desc = sys_le64_to_cpu(l2->pte[(addr >> 21) & (SMMU_PT_ENTRIES - 1U)]);
	if ((desc & SMMU_PT_VALID) != SMMU_PT_VALID) {
		return NULL;
	}
	return smmu_page_at_pa(dev, desc & SMMU_PT_ADDR_MASK, SMMU_PAGE_PT);
}

static bool smmu_pt_revoke_empty(const struct device *dev, union smmu_page *page,
				 unsigned int level)
{
	size_t entries = level == 1U ? 4U : SMMU_PT_ENTRIES;
	bool empty = true;

	for (size_t i = 0; i < entries; ++i) {
		uint64_t desc = sys_le64_to_cpu(page->pte[i]);
		union smmu_page *child;

		if ((desc & SMMU_PT_VALID) != SMMU_PT_VALID) {
			continue;
		}
		if (level == 3U) {
			return false;
		}
		child = smmu_page_at_pa(dev, desc & SMMU_PT_ADDR_MASK, SMMU_PAGE_PT);
		if (child != NULL && smmu_pt_revoke_empty(dev, child, level + 1U)) {
			volatile uint32_t *low = &page->pte_word[i * 2U];

			/* Preserve the child address until invalidation has completed. */
			*low = sys_cpu_to_le32((uint32_t)(desc & ~SMMU_PT_VALID));
		} else {
			empty = false;
		}
	}
	return empty;
}

int smmu_pt_unmap(const struct device *dev, union smmu_page *root,
		  const struct smmu_range *range)
{
	uint64_t end = range->base + range->size;

	/* Validate every leaf before changing the tree. The provider holds the gates. */
	for (uint64_t addr = range->base; addr < end; addr += SMMU_PAGE_SIZE) {
		union smmu_page *page = smmu_pt_lookup_l3(dev, root, addr);
		size_t index = (addr >> SMMU_PAGE_SHIFT) & (SMMU_PT_ENTRIES - 1U);

		if (page == NULL ||
		    (sys_le64_to_cpu(page->pte[index]) & SMMU_PT_VALID) != SMMU_PT_VALID) {
			return -EIO;
		}
	}

	for (uint64_t addr = range->base; addr < end; addr += SMMU_PAGE_SIZE) {
		union smmu_page *page = smmu_pt_lookup_l3(dev, root, addr);
		size_t index = (addr >> SMMU_PAGE_SHIFT) & (SMMU_PT_ENTRIES - 1U);
		volatile uint32_t *low = &page->pte_word[index * 2U];

		/* The low word contains the valid bit. */
		*low = 0U;
	}
	smmu_pt_revoke_empty(dev, root, 1U);
	barrier_dsync_fence_full();
	return 0;
}

static void smmu_pt_reclaim_level(const struct device *dev, union smmu_page *page,
				  unsigned int level)
{
	const struct smmu_config *cfg = dev->config;
	struct smmu_data *data = dev->data;
	size_t entries = level == 1U ? 4U : SMMU_PT_ENTRIES;

	for (size_t i = 0; i < entries; ++i) {
		uint64_t desc = sys_le64_to_cpu(page->pte[i]);
		union smmu_page *child;

		if (desc == 0U) {
			continue;
		}
		child = smmu_page_at_pa(dev, desc & SMMU_PT_ADDR_MASK, SMMU_PAGE_PT);
		if (child == NULL) {
			continue;
		}
		if (level == 1U) {
			smmu_pt_reclaim_level(dev, child, 2U);
		}
		if ((desc & SMMU_PT_VALID) != SMMU_PT_VALID) {
			page->pte[i] = 0U;
			data->page_kind[child - cfg->arena->pool] = SMMU_PAGE_FREE;
		}
	}
}

void smmu_pt_reclaim(const struct device *dev, union smmu_page *root)
{
	smmu_pt_reclaim_level(dev, root, 1U);
}
