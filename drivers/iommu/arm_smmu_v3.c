/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Non-secure stage-1 identity mappings of Normal Non-cacheable RAM.
 * Mapping and stream changes require quiescent DMA.
 */
#define DT_DRV_COMPAT arm_smmu_v3

#include "arm_smmu_v3_priv.h"
#include <zephyr/dt-bindings/memory-attr/memory-attr-arm.h>
#include <inttypes.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(arm_smmu_v3, CONFIG_IOMMU_LOG_LEVEL);

__weak const struct arm_smmu_v3_platform_ops *arm_smmu_v3_platform_profile(const struct device *dev)
{
	ARG_UNUSED(dev);
	return NULL;
}

static bool smmu_ranges_overlap(const struct smmu_range *a, const struct smmu_range *b)
{
	return a->base < b->base + b->size && b->base < a->base + a->size;
}

static int smmu_validate_layout(const struct device *dev)
{
	const struct smmu_config *cfg = dev->config;
	struct smmu_data *data = dev->data;
	const struct smmu_range *arena = &cfg->arena_region;
	uint32_t max_sid = 0U;

	if (cfg->arena == NULL || cfg->pool_count == 0U) {
		return -ENOTSUP;
	}
	if (cfg->pool_count > SMMU_MAX_RAM_POOLS || cfg->stream_count == 0U ||
	    cfg->stream_count > ARRAY_SIZE(data->streams)) {
		return -EINVAL;
	}
	if (!smmu_range_valid(arena) || arena->size < sizeof(*cfg->arena) ||
	    (arena->base % SMMU_ST_L1_ALIGN) != 0U) {
		return -ERANGE;
	}
	for (size_t i = 0; i < cfg->pool_count; ++i) {
		if (!smmu_range_valid(&cfg->dma_pools[i])) {
			return -EINVAL;
		}
		if (smmu_ranges_overlap(arena, &cfg->dma_pools[i])) {
			return -EACCES;
		}
		for (size_t j = 0; j < i; ++j) {
			if (smmu_ranges_overlap(&cfg->dma_pools[i], &cfg->dma_pools[j])) {
				return -EEXIST;
			}
		}
	}
	for (size_t i = 0; i < cfg->stream_count; ++i) {
		uint32_t sid = cfg->stream_ids[i];

		for (size_t j = 0; j < i; ++j) {
			if (sid == cfg->stream_ids[j]) {
				return -EEXIST;
			}
		}
		max_sid = MAX(max_sid, sid);
		data->streams[i].sid = sid;
		data->streams[i].domain = SMMU_NO_DOMAIN;
	}
	data->table_sid_bits = 0U;
	for (; max_sid != 0U; max_sid >>= 1) {
		++data->table_sid_bits;
	}
	if (data->table_sid_bits > SMMU_ST_MAX_BITS) {
		return -ENOTSUP;
	}
	data->arena_pa = arena->base;
	data->use_two_level = data->table_sid_bits > SMMU_ST_SPLIT;
	data->stream_count = cfg->stream_count;
	return 0;
}

static int smmu_build_empty_stream_table(const struct device *dev)
{
	const struct smmu_config *cfg = dev->config;
	struct smmu_data *data = dev->data;
	struct smmu_arena *arena = cfg->arena;
	size_t stream_pages = 0U;

	memset(arena, 0, sizeof(*arena));
	barrier_dsync_fence_full();
	for (size_t i = 0; i < data->stream_count; ++i) {
		struct smmu_stream_state *stream = &data->streams[i];
		uint32_t sid = stream->sid;

		if (data->use_two_level) {
			uint64_t *l1 = &arena->st_l1[sid >> SMMU_ST_SPLIT];
			uint64_t entry = sys_le64_to_cpu(sys_read64((uintptr_t)l1));
			union smmu_page *l2;

			if (entry == 0U) {
				uint64_t expected;

				/* Leave the empty root and three levels for the first mapping. */
				if (SMMU_POOL_PAGES - stream_pages <= 4U) {
					return -ENOSPC;
				}
				l2 = smmu_alloc_page(dev, SMMU_PAGE_STREAM);
				if (l2 == NULL) {
					return -ENOSPC;
				}
				++stream_pages;
				expected = smmu_arena_pa(dev, l2) | (SMMU_ST_SPLIT + 1U);
				*l1 = sys_cpu_to_le64(expected);
				barrier_dsync_fence_full();
				entry = sys_le64_to_cpu(sys_read64((uintptr_t)l1));
				if (entry != expected) {
					LOG_ERR("%s L1 write mismatch for SID 0x%" PRIx32
						" at PA 0x%" PRIx64 " (expected 0x%" PRIx64
						", read 0x%" PRIx64 ")", dev->name, sid,
						smmu_arena_pa(dev, l1), expected, entry);
					return -EIO;
				}
			} else {
				l2 = smmu_page_at_pa(dev, entry & SMMU_DESC_ADDR_MASK,
						     SMMU_PAGE_STREAM);
				if (l2 == NULL) {
					LOG_ERR("%s invalid L1 entry 0x%" PRIx64
						" for SID 0x%" PRIx32 " at PA 0x%" PRIx64
						" (stream %zu/%zu)",
						dev->name, entry, sid, smmu_arena_pa(dev, l1),
						i + 1U, data->stream_count);
					return -EIO;
				}
			}
			stream->ste = &l2->ste[sid & (SMMU_ST_LEAF_ENTRIES - 1U)];
		} else {
			stream->ste = &arena->st_linear[sid];
		}
	}
	/* All STEs, including approved SIDs, remain invalid until attach. */
	return 0;
}

static uint32_t smmu_read32(const struct device *dev, uint32_t offset)
{
	return sys_le32_to_cpu(sys_read32(DEVICE_MMIO_GET(dev) + offset));
}

static void smmu_write32(const struct device *dev, uint32_t offset, uint32_t value)
{
	sys_write32(sys_cpu_to_le32(value), DEVICE_MMIO_GET(dev) + offset);
}

static void smmu_write_base(const struct device *dev, uint32_t low_offset, uint64_t value)
{
	/* Called only for the three approved base registers while disabled. */
	smmu_write32(dev, low_offset, (uint32_t)value);
	smmu_write32(dev, low_offset + sizeof(uint32_t), (uint32_t)(value >> 32));
}

static uint32_t smmu_global_errors(const struct device *dev)
{
	uint32_t errors = smmu_read32(dev, SMMU_GERROR);

	/* Error bits are active if the notification/acknowledge values differ. */
	return (errors ^ smmu_read32(dev, SMMU_GERRORN)) & SMMU_GERROR_MASK;
}

static int smmu_probe_caps(const struct device *dev)
{
	struct smmu_data *data = dev->data;
	uint32_t idr0 = smmu_read32(dev, SMMU_IDR0);
	uint32_t idr1 = smmu_read32(dev, SMMU_IDR1);
	uint32_t idr5 = smmu_read32(dev, SMMU_IDR5);
	uint32_t endian = SMMU_IDR0_TTENDIAN(idr0);
	uint32_t stall = SMMU_IDR0_STALL(idr0);

	LOG_INF("%s: IDR0=0x%08" PRIx32 " IDR1=0x%08" PRIx32 " IDR5=0x%08" PRIx32,
		dev->name, idr0, idr1, idr5);

	if ((idr0 & SMMU_IDR0_S1P) == 0U || SMMU_IDR0_TTF(idr0) < SMMU_IDR0_TTF_AA64 ||
	    (endian != 0U && endian != 2U) || (idr5 & SMMU_IDR5_GRAN4K) == 0U ||
	    SMMU_IDR5_OAS(idr5) > 6U || (idr1 & (SMMU_IDR1_REL | SMMU_IDR1_PRESET)) != 0U ||
	    SMMU_IDR1_CMDQS(idr1) < SMMU_CMDQ_LOG2 || SMMU_IDR1_EVTQS(idr1) < SMMU_EVTQ_LOG2 ||
	    SMMU_IDR1_SIDSIZE(idr1) > 32U || SMMU_IDR0_STRLEVEL(idr0) > 1U ||
	    (stall != SMMU_STALL_BOTH && stall != SMMU_STALL_TERMINATE)) {
		return -ENOTSUP;
	}
	data->hw_sid_bits = (uint8_t)SMMU_IDR1_SIDSIZE(idr1);
	data->hw_two_level = SMMU_IDR0_STRLEVEL(idr0) == 1U;
	data->hw_can_stall = stall == SMMU_STALL_BOTH;
	data->hw_hyp = (idr0 & SMMU_IDR0_HYP) != 0U;
	data->hw_btm = (idr0 & SMMU_IDR0_BTM) != 0U;
	return 0;
}

static int smmu_wait32(const struct device *dev, uint32_t off, uint32_t mask, uint32_t expected)
{
	for (uint32_t i = 0; i < CONFIG_ARM_SMMU_V3_POLL_ATTEMPTS; ++i) {
		if ((smmu_read32(dev, off) & mask) == expected) {
			return 0;
		}
		k_busy_wait(1U);
	}
	return -ETIMEDOUT;
}

static int smmu_latch_abort(const struct device *dev)
{
	uint32_t gbpa;
	int ret;

	/* SMMUEN=0 alone does not mean "deny". Block the global bypass path. */
	ret = smmu_wait32(dev, SMMU_GBPA, SMMU_GBPA_UPDATE, 0U);
	if (ret != 0) {
		return ret;
	}
	gbpa = smmu_read32(dev, SMMU_GBPA);
	if ((gbpa & SMMU_GBPA_ABORT) == 0U) {
		smmu_write32(dev, SMMU_GBPA, gbpa | SMMU_GBPA_ABORT | SMMU_GBPA_UPDATE);
	}
	return smmu_wait32(dev, SMMU_GBPA, SMMU_GBPA_UPDATE | SMMU_GBPA_ABORT, SMMU_GBPA_ABORT);
}

static int smmu_set_cr0(const struct device *dev, uint32_t value)
{
	barrier_dsync_fence_full();
	smmu_write32(dev, SMMU_CR0, value);
	return smmu_wait32(dev, SMMU_CR0ACK, SMMU_CR0_MASK, value);
}

/* Called under the provider lock, or by the sole owner during init. Publish
 * complete entries before PROD. The wrap bit is part of the target pointer.
 */
static int smmu_cmd_sync(const struct device *dev, const struct smmu_cmd *commands, size_t n)
{
	const struct smmu_config *cfg = dev->config;
	struct smmu_data *data = dev->data;
	uint32_t target = data->cmdq_prod;
	size_t count = n + 1U;
	bool room = false;

	for (uint32_t i = 0U; i < CONFIG_ARM_SMMU_V3_POLL_ATTEMPTS; ++i) {
		uint32_t cons = smmu_read32(dev, SMMU_CMDQ_CONS);
		uint32_t used = (target - cons) & SMMU_CMDQ_PTR_MASK;

		if ((cons & SMMU_CMDQ_CONS_ERR) != 0U || smmu_global_errors(dev) != 0U ||
		    used > SMMU_CMDQ_ENTRIES) {
			return -EIO;
		}
		if (count <= SMMU_CMDQ_ENTRIES - used) {
			room = true;
			break;
		}
		k_busy_wait(1U);
	}
	if (!room) {
		return -ETIMEDOUT;
	}
	for (size_t i = 0U; i < count; ++i) {
		struct smmu_cmd *entry = &cfg->arena->cmdq[target & SMMU_CMDQ_INDEX_MASK];

		entry->w[0] = sys_cpu_to_le64(i == n ? SMMU_CMD_SYNC : commands[i].w[0]);
		entry->w[1] = sys_cpu_to_le64(i == n ? 0U : commands[i].w[1]);
		target = (target + 1U) & SMMU_CMDQ_PTR_MASK;
	}
	barrier_dsync_fence_full();
	data->cmdq_prod = target;
	smmu_write32(dev, SMMU_CMDQ_PROD, target);
	for (uint32_t i = 0U; i < CONFIG_ARM_SMMU_V3_POLL_ATTEMPTS; ++i) {
		uint32_t cons = smmu_read32(dev, SMMU_CMDQ_CONS);

		if ((cons & SMMU_CMDQ_CONS_ERR) != 0U || smmu_global_errors(dev) != 0U) {
			return -EIO;
		}
		if ((cons & SMMU_CMDQ_PTR_MASK) == target) {
			return 0;
		}
		k_busy_wait(1U);
	}
	return -ETIMEDOUT;
}

static int smmu_command(const struct device *dev, uint64_t w0)
{
	const struct smmu_cmd cmd = {{w0, 0U}};

	return smmu_cmd_sync(dev, &cmd, 1U);
}

static int smmu_startup_sync(const struct device *dev)
{
	const struct smmu_data *data = dev->data;
	struct smmu_cmd cmds[] = {
		{{SMMU_CMD_CFGI_ALL, SMMU_CMD_CFGI_ALL_RANGE}},
		{{SMMU_CMD_TLBI_NSNH_ALL, 0U}},
		{{SMMU_CMD_TLBI_EL2_ALL, 0U}},
	};

	/* CR2.E2H is zero; platform certifies a clean handover of other regimes. */
	return smmu_cmd_sync(dev, cmds, data->hw_hyp ? ARRAY_SIZE(cmds) : 2U);
}

static int smmu_activate(const struct device *dev)
{
	const struct smmu_config *cfg = dev->config;
	const struct smmu_data *data = dev->data;
	const struct smmu_arena *arena = cfg->arena;
	uint32_t st_cfg = data->table_sid_bits;
	uint32_t cr2 = SMMU_CR2_RECINVSID;
	uint64_t st_pa;
	int ret;

	if (data->use_two_level) {
		st_pa = smmu_arena_pa(dev, arena->st_l1);
		st_cfg |= SMMU_ST_CFG_2LEVEL | (SMMU_ST_SPLIT << 6);
	} else {
		st_pa = smmu_arena_pa(dev, arena->st_linear);
	}

	/* Normal Non-cacheable tables/queues; E2H=0 and invalid-SID reporting. */
	smmu_write32(dev, SMMU_CR1, SMMU_CR1_OSH_NC);
	/* PTM is RES0 when broadcast TLB maintenance is not implemented. */
	if (data->hw_btm) {
		cr2 |= SMMU_CR2_PTM;
	}
	smmu_write32(dev, SMMU_CR2, cr2);
	smmu_write_base(dev, SMMU_STRTAB_BASE_LO, st_pa);
	smmu_write32(dev, SMMU_STRTAB_BASE_CFG, st_cfg);
	smmu_write_base(dev, SMMU_CMDQ_BASE_LO, smmu_arena_pa(dev, arena->cmdq) | SMMU_CMDQ_LOG2);
	smmu_write_base(dev, SMMU_EVTQ_BASE_LO, smmu_arena_pa(dev, arena->evtq) | SMMU_EVTQ_LOG2);
	smmu_write32(dev, SMMU_CMDQ_PROD, 0U);
	smmu_write32(dev, SMMU_CMDQ_CONS, 0U);
	smmu_write32(dev, SMMU_EVTQ_PROD, 0U);
	smmu_write32(dev, SMMU_EVTQ_CONS, 0U);

	ret = smmu_set_cr0(dev, SMMU_CR0_QUEUES);
	if (ret != 0) {
		return ret;
	}
	ret = smmu_startup_sync(dev);
	if (ret != 0) {
		return ret;
	}
	ret = smmu_set_cr0(dev, SMMU_CR0_QUEUES | SMMU_CR0_SMMUEN);
	if (ret != 0) {
		return ret;
	}
	return smmu_global_errors(dev) == 0U ? 0 : -EIO;
}

static int smmu_drain_events_locked(const struct device *dev, bool retained);

static void smmu_fail_locked(const struct device *dev, int error)
{
	struct smmu_data *data = dev->data;
	bool was_online;
	int ret;

	if (data->status.error != 0) {
		return;
	}
	was_online = atomic_clear(&data->online) != 0;
	data->status.online = false;
	data->status.error = error;
	LOG_ERR("%s: SMMU failure %d (GERROR=0x%" PRIx32 ", CONS=0x%" PRIx32
		"); no resource reuse", dev->name, error, smmu_global_errors(dev),
		smmu_read32(dev, SMMU_CMDQ_CONS));
	for (size_t i = 0; i < data->stream_count; ++i) {
		const struct iommu_consumer *consumer = &data->streams[i].consumer;

		if (consumer->ops != NULL) {
			consumer->ops->block(consumer->context);
		}
	}

	/* The platform has handed over this bank. Reject new transactions even
	 * if it cannot establish that outstanding DMA has drained.
	 */
	ret = smmu_latch_abort(dev);
	if (ret == 0) {
		ret = smmu_set_cr0(dev, 0U);
	}
	data->status.hardware_blocked = ret == 0;
	if (ret != 0) {
		LOG_ERR("%s: hardware block not confirmed (%d)", dev->name, ret);
	}
	ret = data->profile->hold_masters(dev);
	data->status.masters_drained = ret == 0;
	if (ret != 0) {
		LOG_ERR("%s: DMA drain not confirmed (%d)", dev->name, ret);
	}
	if (was_online && smmu_drain_events_locked(dev, true) != 0) {
		LOG_ERR("%s: could not read all retained EVTQ records", dev->name);
	}
	data->status_pending = data->status_callback != NULL;
	/* Retain both published and candidate trees on uncertain HW outcomes. */
}

static int smmu_prepare(const struct device *dev, const struct arm_smmu_v3_platform_ops *profile)
{
	const struct smmu_config *cfg = dev->config;
	struct smmu_data *data = dev->data;
	uintptr_t base;
	int ret;

	if (profile == NULL || profile->claim_and_hold == NULL || profile->release_claim == NULL ||
	    profile->hold_masters == NULL) {
		return -ENOTSUP;
	}
	if (cfg->aperture < SMMU_EVTQ_CONS + sizeof(uint32_t)) {
		return -ERANGE;
	}
	ret = smmu_validate_layout(dev);
	if (ret != 0) {
		return ret;
	}
	ret = profile->claim_and_hold(dev);
	if (ret != 0) {
		return ret;
	}
	data->profile = profile;

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);
	base = DEVICE_MMIO_GET(dev);
	if (base == 0U || (base % 4U) != 0U || cfg->aperture - 1U > UINTPTR_MAX - base) {
		return -ERANGE;
	}
	if (((smmu_read32(dev, SMMU_CR0) | smmu_read32(dev, SMMU_CR0ACK)) & SMMU_CR0_MASK) != 0U ||
	    ((smmu_read32(dev, SMMU_IRQ_CTRL) | smmu_read32(dev, SMMU_IRQ_CTRLACK)) &
	     SMMU_IRQ_MASK) != 0U || smmu_global_errors(dev) != 0U) {
		return -EBUSY;
	}
	ret = smmu_probe_caps(dev);
	if (ret != 0) {
		return ret;
	}
	if (data->table_sid_bits > data->hw_sid_bits) {
		return -ERANGE;
	}
	if (data->use_two_level && !data->hw_two_level) {
		return -ENOTSUP;
	}
	return smmu_build_empty_stream_table(dev);
}

static int smmu_lock(const struct device *dev)
{
	struct smmu_data *data = dev->data;

	return k_is_in_isr() ? -EWOULDBLOCK : k_mutex_lock(&data->control_lock, K_FOREVER);
}

static int smmu_health_locked(const struct device *dev)
{
	struct smmu_data *data = dev->data;

	if (atomic_get(&data->online) == 0) {
		return -EIO;
	}
	if (smmu_global_errors(dev) != 0U) {
		smmu_fail_locked(dev, -EIO);
		return -EIO;
	}
	return 0;
}

static struct smmu_domain_slot *smmu_domain_lookup(struct smmu_data *data,
						  const struct iommu_domain *handle)
{
	struct smmu_domain_slot *slot;

	if (handle->slot >= ARRAY_SIZE(data->domains) || handle->generation == 0U) {
		return NULL;
	}
	slot = &data->domains[handle->slot];
	return slot->root != NULL && slot->generation == handle->generation ? slot : NULL;
}

/* Success leaves control_lock held. */
static int smmu_lock_domain(const struct iommu_domain *handle, struct smmu_domain_slot **slot)
{
	const struct device *dev = handle->provider;
	struct smmu_data *data = dev->data;
	int ret = smmu_lock(dev);

	if (ret != 0) {
		return ret;
	}
	ret = smmu_health_locked(dev);
	if (ret == 0) {
		*slot = smmu_domain_lookup(data, handle);
		ret = *slot != NULL ? 0 : -ENOENT;
	}
	if (ret != 0) {
		k_mutex_unlock(&data->control_lock);
	}
	return ret;
}

static struct smmu_stream_state *smmu_find_stream(struct smmu_data *data, uint32_t sid)
{
	for (size_t i = 0; i < data->stream_count; ++i) {
		if (data->streams[i].sid == sid) {
			return &data->streams[i];
		}
	}
	return NULL;
}

static void smmu_desc_set(struct smmu_desc *desc, size_t index, uint64_t value)
{
	desc->le[2U * index] = sys_cpu_to_le32((uint32_t)value);
	desc->le[2U * index + 1U] = sys_cpu_to_le32((uint32_t)(value >> 32));
}

static void smmu_set_cd(const struct device *dev, uint16_t id, const union smmu_page *root)
{
	const struct smmu_config *cfg = dev->config;
	struct smmu_desc *cd = &cfg->arena->cds[id];
	uint64_t asid = (uint64_t)id + 1U;

	/* Only reached with all references revoked and synchronized, or before
	 * the first attach. No CPU 64-bit single-copy store is assumed.
	 */
	memset(cd, 0, sizeof(*cd));
	smmu_desc_set(cd, 1U, smmu_arena_pa(dev, root));
	smmu_desc_set(cd, 3U, SMMU_MAIR_ATTR0_NC);
	smmu_desc_set(cd, 0U, SMMU_CD_T0SZ_32 | SMMU_CD_SH0_OSH | SMMU_CD_EPD1 |
		     SMMU_CD_VALID | SMMU_CD_AA64 | SMMU_CD_REPORT | SMMU_CD_ABORT |
		     SMMU_CD_PRIVATE_ASID | (asid << 48));
	barrier_dsync_fence_full();
}

static int smmu_cfgi_ste(const struct device *dev, uint32_t sid)
{
	return smmu_command(dev, SMMU_CMD_CFGI_STE | ((uint64_t)sid << 32));
}

static int smmu_invalidate_domain(const struct device *dev, uint16_t id)
{
	/* All mappings have nG=1, NS-EL1, stage 2 disabled (VMID=0). */
	return smmu_command(dev, SMMU_CMD_TLBI_NH_ASID | (((uint64_t)id + 1U) << 48));
}

static void smmu_ste_set_valid(struct smmu_desc *ste, bool valid)
{
	volatile uint32_t *low = &ste->le[0];
	uint32_t word = sys_le32_to_cpu(*low);

	/* Only V changes in a reachable STE. The profile certifies this store. */
	word = valid ? (word | (uint32_t)SMMU_STE_VALID) : (word & ~(uint32_t)SMMU_STE_VALID);
	*low = sys_cpu_to_le32(word);
	barrier_dsync_fence_full();
}

static int smmu_ste_revoke(const struct device *dev, struct smmu_stream_state *stream)
{
	smmu_ste_set_valid(stream->ste, false);
	return smmu_cfgi_ste(dev, stream->sid);
}

static int smmu_ste_publish(const struct device *dev, struct smmu_stream_state *stream,
			    uint16_t id)
{
	const struct smmu_config *cfg = dev->config;
	const struct smmu_data *data = dev->data;
	struct smmu_desc *ste = stream->ste;
	int ret;

	/* IHI0070 3.21.3.1: fill invalid, CFGI+SYNC, V=1, CFGI+SYNC.
	 * The affected master stays held across both invalidations.
	 */
	memset(ste, 0, sizeof(*ste));
	smmu_desc_set(ste, 1U, SMMU_STE_CD_OSH |
		     (data->hw_can_stall ? SMMU_STE_NO_STALL : 0U));
	smmu_desc_set(ste, 0U, smmu_arena_pa(dev, &cfg->arena->cds[id]) | SMMU_STE_STAGE1);
	barrier_dsync_fence_full();
	ret = smmu_cfgi_ste(dev, stream->sid);
	if (ret != 0) {
		return ret;
	}
	smmu_ste_set_valid(ste, true);
	return smmu_cfgi_ste(dev, stream->sid);
}

static int smmu_event_boundary(const struct device *dev);

static int smmu_domain_create(const struct device *dev, const struct iommu_domain_config *config,
			      struct iommu_domain *handle)
{
	struct smmu_data *data = dev->data;
	int ret;

	if (config->type != IOMMU_DOMAIN_PROTECTED) {
		return -ENOTSUP;
	}
	ret = smmu_lock(dev);
	if (ret != 0) {
		return ret;
	}
	ret = smmu_health_locked(dev);
	if (ret != 0) {
		goto out;
	}
	ret = -ENOSPC;
	for (uint16_t i = 0; i < ARRAY_SIZE(data->domains); ++i) {
		struct smmu_domain_slot *slot = &data->domains[i];
		union smmu_page *root;

		if (slot->root != NULL || slot->generation == UINT32_MAX) {
			continue;
		}
		ret = smmu_pt_build(dev, NULL, 0U, &root);
		if (ret != 0) {
			break;
		}
		uint32_t generation = slot->generation + 1U;

		memset(slot, 0, sizeof(*slot));
		slot->root = root;
		slot->generation = generation;
		smmu_set_cd(dev, i, root);
		*handle = (struct iommu_domain){
			.provider = dev,
			.generation = generation,
			.slot = i,
		};
		ret = 0;
		break;
	}
out:
	k_mutex_unlock(&data->control_lock);
	return ret;
}

static int smmu_domain_destroy(const struct iommu_domain *handle)
{
	const struct device *dev = handle->provider;
	struct smmu_data *data = dev->data;
	struct smmu_domain_slot *slot;
	int ret = smmu_lock_domain(handle, &slot);

	if (ret != 0) {
		return ret;
	}
	if (slot->stream_count != 0U || slot->callbacks_pending != 0U) {
		ret = -EBUSY;
	} else {
		ret = smmu_invalidate_domain(dev, handle->slot);
		if (ret == 0) {
			const struct smmu_config *cfg = dev->config;
			uint32_t generation = slot->generation;

			memset(&cfg->arena->cds[handle->slot], 0, sizeof(struct smmu_desc));
			smmu_pt_release(dev, slot->root);
			memset(slot, 0, sizeof(*slot));
			slot->generation = generation;
		} else {
			smmu_fail_locked(dev, ret);
		}
	}
	k_mutex_unlock(&data->control_lock);
	return ret;
}

static int smmu_quiesce_stream(const struct device *dev, const struct smmu_stream_state *stream)
{
	const struct smmu_data *data = dev->data;
	const struct iommu_consumer *consumer = &stream->consumer;

	if (consumer->ops != NULL) {
		return consumer->ops->quiesce(consumer->context);
	}
	return data->profile->stream_quiesce(dev, stream->sid);
}

static void smmu_release_stream(const struct device *dev, const struct smmu_stream_state *stream,
				bool permit)
{
	const struct smmu_data *data = dev->data;
	const struct iommu_consumer *consumer = &stream->consumer;

	if (consumer->ops != NULL) {
		consumer->ops->release(consumer->context, permit);
	} else {
		data->profile->stream_release(dev, stream->sid, permit);
	}
}

static int smmu_change_stream(const struct iommu_domain *handle,
			      const struct iommu_stream_spec *spec, bool attach,
			      const struct iommu_consumer *consumer)
{
	const struct device *dev = handle->provider;
	struct smmu_data *data = dev->data;
	struct smmu_domain_slot *slot;
	struct smmu_stream_state *stream;
	int ret = smmu_lock_domain(handle, &slot);

	if (ret != 0) {
		return ret;
	}
	stream = smmu_find_stream(data, spec->sid);
	if (stream == NULL) {
		ret = -EACCES;
		goto out;
	}
	if (attach ? stream->domain != SMMU_NO_DOMAIN : stream->domain != handle->slot) {
		ret = attach ? -EBUSY : -ENOENT;
		goto out;
	}
	if (!attach && stream->callbacks_pending != 0U) {
		ret = -EBUSY;
		goto out;
	}
	if (attach) {
		if (consumer != NULL) {
			stream->consumer = *consumer;
		} else if (data->profile->stream_quiesce == NULL ||
			   data->profile->stream_release == NULL) {
			ret = -ENOTSUP;
			goto out;
		}
	}
	ret = smmu_quiesce_stream(dev, stream);
	if (ret != 0) {
		goto forget_attach;
	}
	ret = smmu_event_boundary(dev);
	if (ret == 0 && !attach && stream->callbacks_pending != 0U) {
		ret = -EAGAIN;
	}
	if (ret == -EAGAIN) {
		smmu_release_stream(dev, stream, !attach);
		goto forget_attach;
	}
	if (ret == 0) {
		if (attach) {
			ret = smmu_ste_publish(dev, stream, handle->slot);
		} else {
			ret = smmu_ste_revoke(dev, stream);
			if (ret == 0) {
				ret = smmu_invalidate_domain(dev, handle->slot);
			}
		}
	}
	if (ret != 0) {
		smmu_release_stream(dev, stream, false);
		smmu_fail_locked(dev, ret);
		goto out;
	}
	if (attach) {
		stream->domain = handle->slot;
		++slot->stream_count;
		data->stream_was_attached = true;
	} else {
		stream->domain = SMMU_NO_DOMAIN;
		--slot->stream_count;
	}
	smmu_release_stream(dev, stream, attach);
	if (!attach) {
		stream->consumer = (struct iommu_consumer){0};
	}
	goto out;

forget_attach:
	if (attach) {
		stream->consumer = (struct iommu_consumer){0};
	}
out:
	k_mutex_unlock(&data->control_lock);
	return ret;
}

static int smmu_attach(const struct iommu_domain *handle, const struct iommu_stream_spec *spec,
		       const struct iommu_consumer *consumer)
{
	return smmu_change_stream(handle, spec, true, consumer);
}

static int smmu_detach(const struct iommu_domain *handle, const struct iommu_stream_spec *spec)
{
	return smmu_change_stream(handle, spec, false, NULL);
}

static void smmu_release_gates(const struct device *dev, uint16_t id, size_t end, bool permit)
{
	const struct smmu_data *data = dev->data;

	for (size_t i = end; i > 0U; --i) {
		const struct smmu_stream_state *s = &data->streams[i - 1U];

		if (s->domain == id) {
			smmu_release_stream(dev, s, permit);
		}
	}
}

static int smmu_hold_gates(const struct device *dev, uint16_t id)
{
	const struct smmu_data *data = dev->data;

	for (size_t i = 0; i < data->stream_count; ++i) {
		const struct smmu_stream_state *stream = &data->streams[i];

		if (stream->domain == id) {
			int ret = smmu_quiesce_stream(dev, stream);

			if (ret != 0) {
				smmu_release_gates(dev, id, i, true);
				return ret;
			}
		}
	}
	return 0;
}

static int smmu_replace_tree(const struct device *dev, uint16_t id, struct smmu_domain_slot *slot,
			     size_t count)
{
	struct smmu_data *data = dev->data;
	union smmu_page *candidate;
	union smmu_page *old_root = slot->root;
	int ret = smmu_pt_build(dev, data->staged, count, &candidate);

	if (ret != 0) {
		return ret;
	}
	/* All consumers of a shared address space must be held. No hardware
	 * change on preflight/pool/gate acquisition failure.
	 */
	ret = smmu_hold_gates(dev, id);
	if (ret != 0) {
		smmu_pt_release(dev, candidate);
		return ret;
	}
	for (size_t i = 0; i < data->stream_count; ++i) {
		struct smmu_stream_state *s = &data->streams[i];

		if (s->domain == id) {
			ret = smmu_ste_revoke(dev, s);
			if (ret != 0) {
				goto fault;
			}
		}
	}
	if (slot->stream_count != 0U) {
		ret = smmu_invalidate_domain(dev, id);
		if (ret != 0) {
			goto fault;
		}
	}
	/* Old STE/CD references and old non-global TLB entries are gone. */
	smmu_set_cd(dev, id, candidate);
	for (size_t i = 0; i < data->stream_count; ++i) {
		struct smmu_stream_state *s = &data->streams[i];

		if (s->domain == id) {
			ret = smmu_ste_publish(dev, s, id);
			if (ret != 0) {
				goto fault;
			}
		}
	}
	slot->root = candidate;
	slot->map_count = count;
	memcpy(slot->maps, data->staged, count * sizeof(slot->maps[0]));
	smmu_pt_release(dev, old_root);
	smmu_release_gates(dev, id, data->stream_count, true);
	return 0;

fault:
	/* Both trees stay allocated. It is unknown what the device observed. */
	smmu_release_gates(dev, id, data->stream_count, false);
	smmu_fail_locked(dev, ret);
	return ret;
}

static int smmu_stage_add(struct smmu_data *data, const struct smmu_mapping *map, size_t *count)
{
	if (*count == ARRAY_SIZE(data->staged)) {
		return -ENOSPC;
	}
	data->staged[*count] = *map;
	++*count;
	return 0;
}

static int smmu_stage_remove(struct smmu_data *data, const struct smmu_domain_slot *slot,
			     const struct smmu_range *range, size_t *count)
{
	uint64_t end = range->base + range->size;
	uint64_t covered = 0U;

	for (size_t i = 0; i < slot->map_count; ++i) {
		const struct smmu_mapping *m = &slot->maps[i];
		uint64_t old_end = m->range.base + m->range.size;
		int ret;

		if (!smmu_ranges_overlap(range, &m->range)) {
			ret = smmu_stage_add(data, m, count);
			if (ret != 0) {
				return ret;
			}
			continue;
		}
		uint64_t start = MAX(range->base, m->range.base);
		uint64_t stop = end < old_end ? end : old_end;

		covered += stop - start;
		if (m->range.base < start) {
			struct smmu_mapping left = {
				.range = {
					.base = m->range.base,
					.size = start - m->range.base,
				},
				.access = m->access,
			};

			ret = smmu_stage_add(data, &left, count);
			if (ret != 0) {
				return ret;
			}
		}
		if (stop < old_end) {
			struct smmu_mapping right = {
				.range = {stop, old_end - stop},
				.access = m->access,
			};

			ret = smmu_stage_add(data, &right, count);
			if (ret != 0) {
				return ret;
			}
		}
	}
	return covered == range->size ? 0 : -ENOENT;
}

static int smmu_map(const struct iommu_domain *handle, uint64_t iova, uint64_t pa,
		     uint64_t size, const struct iommu_map_attrs *attrs)
{
	const struct device *dev = handle->provider;
	const struct smmu_config *cfg = dev->config;
	struct smmu_data *data = dev->data;
	const struct smmu_mapping map = {
		.range = {pa, size},
		.access = attrs->access,
	};
	struct smmu_domain_slot *slot;
	size_t count;
	bool in_pool = false;
	int ret;

	if (!smmu_range_valid(&map.range) || attrs->access == 0U ||
	    (attrs->access & ~(IOMMU_MAP_READ | IOMMU_MAP_WRITE)) != 0U) {
		return -EINVAL;
	}
	if (iova != pa || attrs->memory_type != IOMMU_MEMORY_NORMAL_NC ||
	    (attrs->access & IOMMU_MAP_READ) == 0U) {
		return -ENOTSUP;
	}
	ret = smmu_lock_domain(handle, &slot);
	if (ret != 0) {
		return ret;
	}
	for (size_t i = 0; i < cfg->pool_count; ++i) {
		const struct smmu_range *p = &cfg->dma_pools[i];

		if (pa >= p->base && pa + size <= p->base + p->size) {
			in_pool = true;
			break;
		}
	}
	if (!in_pool) {
		ret = -EACCES;
		goto out;
	}
	for (size_t i = 0; i < ARRAY_SIZE(data->domains); ++i) {
		const struct smmu_domain_slot *other = &data->domains[i];

		for (size_t j = 0; j < other->map_count; ++j) {
			if (smmu_ranges_overlap(&other->maps[j].range, &map.range)) {
				ret = -EEXIST;
				goto out;
			}
		}
	}
	count = slot->map_count;
	memcpy(data->staged, slot->maps, count * sizeof(data->staged[0]));
	ret = smmu_stage_add(data, &map, &count);
	if (ret == 0) {
		ret = smmu_replace_tree(dev, handle->slot, slot, count);
	}
out:
	k_mutex_unlock(&data->control_lock);
	return ret;
}

static int smmu_unmap(const struct iommu_domain *handle, uint64_t iova, uint64_t size)
{
	const struct device *dev = handle->provider;
	struct smmu_data *data = dev->data;
	const struct smmu_range range = {iova, size};
	struct smmu_domain_slot *slot;
	uint16_t id = handle->slot;
	size_t count = 0U;
	int ret;

	if (!smmu_range_valid(&range)) {
		return -EINVAL;
	}
	ret = smmu_lock_domain(handle, &slot);
	if (ret != 0) {
		return ret;
	}
	ret = smmu_stage_remove(data, slot, &range, &count);
	if (ret != 0) {
		goto out;
	}
	ret = smmu_hold_gates(dev, id);
	if (ret != 0) {
		goto out;
	}
	ret = smmu_pt_unmap(dev, slot->root, &range);
	if (ret == 0 && slot->stream_count != 0U) {
		ret = smmu_invalidate_domain(dev, id);
	}
	if (ret != 0) {
		smmu_release_gates(dev, id, data->stream_count, false);
		smmu_fail_locked(dev, ret);
		goto out;
	}
	/* The ASID invalidation also covers intermediate walk entries. */
	smmu_pt_reclaim(dev, slot->root);
	slot->map_count = count;
	memcpy(slot->maps, data->staged, count * sizeof(slot->maps[0]));
	smmu_release_gates(dev, id, data->stream_count, true);
out:
	k_mutex_unlock(&data->control_lock);
	return ret;
}

static void smmu_decode_event(const struct device *dev, const volatile struct smmu_event *event,
			       struct smmu_delivery *delivery)
{
	struct smmu_data *data = dev->data;
	uint64_t w0 = sys_le64_to_cpu(event->w[0]);
	uint8_t id = (uint8_t)w0;
	uint32_t sid = (uint32_t)(w0 >> 32);
	struct smmu_stream_state *stream = smmu_find_stream(data, sid);
	struct iommu_fault *fault = &delivery->fault;
	bool owned = stream != NULL && stream->domain != SMMU_NO_DOMAIN;

	*fault = (struct iommu_fault){
		.sequence = data->event_count == UINT64_MAX ? UINT64_MAX : data->event_count + 1U,
		.stream_id = sid, .event_id = id,
		.reason = IOMMU_FAULT_OTHER, .access = IOMMU_ACCESS_UNKNOWN,
	};
	switch (id) {
	case SMMU_EVT_TRANSLATION:
	case SMMU_EVT_ADDR_SIZE:
	case SMMU_EVT_ACCESS:
	case SMMU_EVT_PERMISSION: {
		uint64_t w1 = sys_le64_to_cpu(event->w[1]);

		fault->iova = sys_le64_to_cpu(event->w[2]);
		fault->address_valid = true;
		fault->access = (w1 & SMMU_EVT_WORD1_READ) != 0U ?
			IOMMU_ACCESS_READ : IOMMU_ACCESS_WRITE;
		fault->stalled = (w1 & SMMU_EVT_WORD1_STALL) != 0U;
		if (id == SMMU_EVT_TRANSLATION) {
			fault->reason = IOMMU_FAULT_TRANSLATION;
		} else if (id == SMMU_EVT_ADDR_SIZE) {
			fault->reason = IOMMU_FAULT_ADDRESS_SIZE;
		} else if (id == SMMU_EVT_ACCESS) {
			fault->reason = IOMMU_FAULT_ACCESS_FLAG;
		} else {
			fault->reason = IOMMU_FAULT_PERMISSION;
		}
		fault->fatal = fault->stalled || id == SMMU_EVT_ACCESS;
		break;
	}
	case SMMU_EVT_BAD_SID:
		fault->reason = IOMMU_FAULT_STREAM;
		fault->fatal = owned;
		break;
	case SMMU_EVT_BAD_STE:
		fault->reason = IOMMU_FAULT_CONFIG;
		fault->fatal = owned;
		break;
	case SMMU_EVT_STE_FETCH:
	case SMMU_EVT_CD_FETCH:
	case SMMU_EVT_BAD_CD:
	case SMMU_EVT_WALK_EABT:
	case SMMU_EVT_TLB_CONFLICT:
	case SMMU_EVT_CFG_CONFLICT:
		fault->reason = IOMMU_FAULT_INFRASTRUCTURE;
		fault->fatal = true;
		break;
	default:
		fault->fatal = owned;
		break;
	}
	if (owned) {
		uint16_t index = stream->domain;
		const struct smmu_domain_slot *slot = &data->domains[index];

		if (slot->callback != NULL) {
			delivery->handle = (struct iommu_domain){
				.provider = dev, .generation = slot->generation, .slot = index,
			};
			delivery->stream = stream;
			delivery->callback = slot->callback;
			delivery->user = slot->callback_user;
		}
	}
}

static int smmu_event_pending(const struct device *dev, uint32_t *cons, bool retained)
{
	const struct smmu_data *data = dev->data;
	uint32_t prod = smmu_read32(dev, SMMU_EVTQ_PROD);
	uint32_t pending;

	*cons = smmu_read32(dev, SMMU_EVTQ_CONS);
	pending = (prod - *cons) & SMMU_EVTQ_PTR_MASK;
	if (pending > SMMU_EVTQ_ENTRIES) {
		return -EIO;
	}
	if (!retained && ((prod ^ *cons) & SMMU_EVTQ_OVERFLOW) != 0U) {
		if (data->stream_was_attached) {
			return -EOVERFLOW;
		}

		/* No stream has been admitted yet. Acknowledge the loss and keep
		 * the read index so the normal drain processes the retained records.
		 */
		*cons = (*cons & SMMU_EVTQ_PTR_MASK) | (prod & SMMU_EVTQ_OVERFLOW);
		smmu_write32(dev, SMMU_EVTQ_CONS, *cons);
		LOG_WRN("%s: EVTQ overflow before first stream attach", dev->name);
	}
	return (int)pending;
}

static int smmu_drain_events_locked(const struct device *dev, bool retained)
{
	struct smmu_data *data = dev->data;
	const struct smmu_config *cfg = dev->config;
	uint32_t cons;
	int pending = smmu_event_pending(dev, &cons, retained);
	int ret;

	if (pending <= 0) {
		return pending;
	}

	/* Process only the records visible at the initial producer snapshot. */
	for (int i = 0; i < pending; ++i) {
		struct smmu_delivery delivery = {0};

		barrier_dsync_fence_full();
		smmu_decode_event(dev, &cfg->arena->evtq[cons & SMMU_EVTQ_INDEX_MASK], &delivery);
		if (delivery.callback != NULL) {
			/* Save the old owner before advancing the hardware consumer. */
			if (!retained &&
			    k_msgq_num_used_get(&data->deliveries) >= SMMU_EVTQ_ENTRIES) {
				/* Leave the record for the worker or the failure drain. */
				ret = smmu_event_pending(dev, &cons, false);
				if (ret < 0) {
					return ret;
				}
				return delivery.fault.fatal ? -EIO : -EAGAIN;
			}
			if (k_msgq_put(&data->deliveries, &delivery, K_NO_WAIT) != 0) {
				return -EIO;
			}
			++delivery.stream->callbacks_pending;
			++data->domains[delivery.handle.slot].callbacks_pending;
		}
		data->event_count = delivery.fault.sequence;
		barrier_dsync_fence_full();
		cons = (cons & SMMU_EVTQ_OVERFLOW) | ((cons + 1U) & SMMU_EVTQ_PTR_MASK);
		smmu_write32(dev, SMMU_EVTQ_CONS, cons);

		LOG_WRN("%s: event 0x%02x SID=0x%" PRIx32 " fatal=%u", dev->name,
			(unsigned int)delivery.fault.event_id, delivery.fault.stream_id,
			(unsigned int)delivery.fault.fatal);
		if (!retained && delivery.fault.fatal) {
			ret = smmu_event_pending(dev, &cons, false);
			return ret < 0 ? ret : -EIO;
		}
	}

	if (retained) {
		return 0;
	}
	/* Detect event loss during the drain without following later arrivals. */
	ret = smmu_event_pending(dev, &cons, false);

	return MIN(ret, 0);
}

static int smmu_event_boundary(const struct device *dev)
{
	/* The caller has held and drained the stream. Synchronize terminated events. */
	int ret = smmu_cmd_sync(dev, NULL, 0U);

	if (ret != 0) {
		return ret;
	}
	return smmu_drain_events_locked(dev, false);
}

static bool smmu_deliver_next_locked(struct smmu_data *data)
{
	struct smmu_delivery delivery;

	if (k_msgq_get(&data->deliveries, &delivery, K_NO_WAIT) == 0) {
		k_mutex_unlock(&data->control_lock);
		delivery.callback(&delivery.handle, &delivery.fault, delivery.user);
		k_mutex_lock(&data->control_lock, K_FOREVER);
		--delivery.stream->callbacks_pending;
		--data->domains[delivery.handle.slot].callbacks_pending;
		return true;
	}
	if (data->status_pending) {
		struct iommu_status status = data->status;
		iommu_status_cb_t callback = data->status_callback;
		void *user = data->status_user;

		data->status_pending = false;
		data->status_delivering = true;
		k_mutex_unlock(&data->control_lock);
		callback(data->dev, &status, user);
		k_mutex_lock(&data->control_lock, K_FOREVER);
		data->status_delivering = false;
		return true;
	}
	return false;
}

static void smmu_event_work(struct k_work *work)
{
	struct smmu_data *data =
		CONTAINER_OF(k_work_delayable_from_work(work), struct smmu_data, event_work);
	const struct device *dev = data->dev;
	bool reschedule = true;

	for (size_t i = 0; i < ARRAY_SIZE(data->delivery_buffer) + 1U; ++i) {
		if (k_mutex_lock(&data->control_lock, K_NO_WAIT) != 0) {
			break;
		}
		if (smmu_health_locked(dev) == 0) {
			uint32_t cons;
			int ret;

			if (k_msgq_num_used_get(&data->deliveries) == 0U) {
				ret = smmu_drain_events_locked(dev, false);
			} else {
				ret = smmu_event_pending(dev, &cons, false);
			}

			if (ret < 0 && ret != -EAGAIN) {
				smmu_fail_locked(dev, ret);
			}
		}
		if (!smmu_deliver_next_locked(data)) {
			reschedule = atomic_get(&data->online) != 0;
			k_mutex_unlock(&data->control_lock);
			break;
		}
		k_mutex_unlock(&data->control_lock);
	}

	if (reschedule) {
		int ret = k_work_reschedule(&data->event_work,
					    K_MSEC(CONFIG_ARM_SMMU_V3_EVTQ_POLL_MS));

		if (ret < 0) {
			LOG_ERR("%s: EVTQ worker reschedule failed (%d)", dev->name, ret);
			k_mutex_lock(&data->control_lock, K_FOREVER);
			if (atomic_get(&data->online) != 0) {
				smmu_fail_locked(dev, ret);
			}
			while (smmu_deliver_next_locked(data)) {
				/* Deliver the finite backlog after the provider has stopped. */
			}
			k_mutex_unlock(&data->control_lock);
		}
	}
}

static int smmu_get_status(const struct device *dev, struct iommu_status *status)
{
	struct smmu_data *data = dev->data;
	int ret = smmu_lock(dev);

	if (ret == 0) {
		*status = data->status;
		k_mutex_unlock(&data->control_lock);
	}
	return ret;
}

static int smmu_status_callback_set(const struct device *dev, iommu_status_cb_t cb, void *user)
{
	struct smmu_data *data = dev->data;
	int ret = smmu_lock(dev);

	if (ret != 0) {
		return ret;
	}
	if (data->status_pending || data->status_delivering) {
		ret = -EBUSY;
	} else if (cb != NULL && !data->status.online) {
		ret = -EIO;
	} else {
		data->status_callback = cb;
		data->status_user = cb != NULL ? user : NULL;
	}
	k_mutex_unlock(&data->control_lock);
	return ret;
}

static int smmu_fault_callback_set(const struct iommu_domain *handle, iommu_fault_cb_t cb,
				    void *user)
{
	const struct device *dev = handle->provider;
	struct smmu_data *data = dev->data;
	struct smmu_domain_slot *slot;
	int ret = smmu_lock(dev);

	if (ret != 0) {
		return ret;
	}
	slot = smmu_domain_lookup(data, handle);
	if (slot == NULL) {
		ret = -ENOENT;
	} else if (slot->callbacks_pending != 0U) {
		ret = -EBUSY;
	} else if (cb != NULL && atomic_get(&data->online) == 0) {
		ret = -EIO;
	} else {
		/* Unregister still works offline so caller can retire callback data. */
		slot->callback = cb;
		slot->callback_user = cb != NULL ? user : NULL;
	}
	k_mutex_unlock(&data->control_lock);
	return ret;
}

static int smmu_get_capabilities(const struct device *dev, struct iommu_capabilities *caps)
{
	const struct smmu_data *data = dev->data;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	*caps = (struct iommu_capabilities){
		.page_size = SMMU_PAGE_SIZE,
		.max_domains = CONFIG_ARM_SMMU_V3_MAX_DOMAINS,
		.max_streams = (uint16_t)data->stream_count,
		.max_mappings_per_domain = CONFIG_ARM_SMMU_V3_MAX_MAPPINGS,
		.table_pool_pages = SMMU_POOL_PAGES,
		.iova_bits = 32U, .pa_bits = 32U, .sid_bits = data->table_sid_bits,
		.stage1 = true, .identity_only = true, .fault_callback = true,
	};
	return 0;
}

static int smmu_init_failed(const struct device *dev, int error, bool hardware_changed)
{
	struct smmu_data *data = dev->data;
	int ret;

	if (data->profile == NULL) {
		return error;
	}
	if (hardware_changed) {
		smmu_fail_locked(dev, error);
		if (!data->status.hardware_blocked || !data->status.masters_drained) {
			data->init_retry_blocked = true;
			return error;
		}
	}
	ret = data->profile->release_claim(dev);
	if (ret != 0) {
		data->init_retry_blocked = true;
		LOG_ERR("%s: initialization claim not returned (%d)", dev->name, ret);
	} else {
		data->profile = NULL;
	}
	return error;
}

static int smmu_init(const struct device *dev)
{
	struct smmu_data *data = dev->data;
	int ret;

	if (data->init_retry_blocked) {
		return -EIO;
	}

	/* A previous attempt can only reach here after returning its claim. */
	data->status = (struct iommu_status){0};
	data->status_callback = NULL;
	data->status_user = NULL;
	data->status_pending = false;
	data->status_delivering = false;
	data->event_count = 0U;
	data->cmdq_prod = 0U;
	data->stream_count = 0U;
	data->stream_was_attached = false;
	memset(data->page_kind, 0, sizeof(data->page_kind));
	memset(data->domains, 0, sizeof(data->domains));
	memset(data->streams, 0, sizeof(data->streams));
	data->dev = dev;
	k_mutex_init(&data->control_lock);
	k_work_init_delayable(&data->event_work, smmu_event_work);
	k_msgq_init(&data->deliveries, (char *)data->delivery_buffer,
		    sizeof(data->delivery_buffer[0]), ARRAY_SIZE(data->delivery_buffer));
	atomic_clear(&data->online);
	ret = smmu_prepare(dev, arm_smmu_v3_platform_profile(dev));
	if (ret != 0) {
		LOG_ERR("%s: not initialized (%d)", dev->name, ret);
		return smmu_init_failed(dev, ret, false);
	}
	ret = smmu_latch_abort(dev);
	if (ret != 0) {
		LOG_ERR("%s: global abort not confirmed (%d)", dev->name, ret);
		return smmu_init_failed(dev, ret, true);
	}
	ret = smmu_activate(dev);
	if (ret != 0) {
		return smmu_init_failed(dev, ret, true);
	}
	atomic_set(&data->online, 1);
	data->status.online = true;
	ret = k_work_schedule(&data->event_work, K_NO_WAIT);
	if (ret < 0) {
		return smmu_init_failed(dev, ret, true);
	}
	LOG_INF("%s: online with all STEs denied; %u approved streams", dev->name,
		(unsigned int)data->stream_count);
	return 0;
}

static DEVICE_API(iommu, smmu_driver_api) = {
	.domain_create = smmu_domain_create,
	.domain_destroy = smmu_domain_destroy,
	.attach = smmu_attach,
	.detach = smmu_detach,
	.map = smmu_map,
	.unmap = smmu_unmap,
	.fault_callback_set = smmu_fault_callback_set,
	.get_capabilities = smmu_get_capabilities,
	.get_status = smmu_get_status,
	.status_callback_set = smmu_status_callback_set,
};

#define SMMU_DT_RANGE(node_id) {DT_REG_ADDR(node_id), DT_REG_SIZE(node_id)}

#define SMMU_DT_POOL(node_id, prop, idx) SMMU_DT_RANGE(DT_PHANDLE_BY_IDX(node_id, prop, idx)),

#define SMMU_DT_MEMORY_ATTR(node_id) DT_PROP_OR(node_id, zephyr_memory_attr, 0U)

#define SMMU_DT_CHECK_NOCACHE(node_id)                                                            \
	BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(node_id), "SMMU memory region must be enabled");     \
	BUILD_ASSERT((SMMU_DT_MEMORY_ATTR(node_id) & DT_MEM_CACHEABLE) == 0U &&                   \
		     DT_MEM_ARM_GET(SMMU_DT_MEMORY_ATTR(node_id)) == DT_MEM_ARM_MPU_RAM_NOCACHE,  \
		     "SMMU memory region must be non-cacheable")

#define SMMU_DT_CHECK_POOL(node_id, prop, idx)                                                    \
	SMMU_DT_CHECK_NOCACHE(DT_PHANDLE_BY_IDX(node_id, prop, idx));                             \
	BUILD_ASSERT((SMMU_DT_MEMORY_ATTR(DT_PHANDLE_BY_IDX(node_id, prop, idx)) &                \
		      DT_MEM_DMA) != 0U,                                                          \
		     "SMMU DMA pool must be marked DMA-accessible");

#define SMMU_DT_SID(node_id, prop, idx, provider)                                                 \
	COND_CODE_1(DT_SAME_NODE(DT_PHANDLE_BY_IDX(node_id, prop, idx), provider),                \
		    (DT_PHA_BY_IDX(node_id, prop, idx, stream_id),), ())

#define SMMU_DT_CONSUMER_SIDS(node_id, provider)                                                  \
	COND_CODE_1(DT_NODE_HAS_PROP(node_id, iommus),                                            \
		    (DT_FOREACH_PROP_ELEM_VARGS(node_id, iommus, SMMU_DT_SID, provider)), ())

#define SMMU_DT_ARENA_NODE(n) DT_INST_PHANDLE(n, memory_region)

#define SMMU_INIT_INSTANCE(n)                                                                     \
	SMMU_DT_CHECK_NOCACHE(SMMU_DT_ARENA_NODE(n));                                              \
	BUILD_ASSERT(DT_REG_SIZE(SMMU_DT_ARENA_NODE(n)) >= sizeof(struct smmu_arena),              \
		     "SMMU arena is too small for the configured tables and queues");              \
	BUILD_ASSERT(DT_REG_ADDR(SMMU_DT_ARENA_NODE(n)) % SMMU_ST_L1_ALIGN == 0U,                 \
		     "SMMU arena must be aligned to the stream table size");                      \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, zephyr_dma_pools) > 0U, "SMMU requires a DMA pool");    \
	DT_INST_FOREACH_PROP_ELEM(n, zephyr_dma_pools, SMMU_DT_CHECK_POOL)                         \
	static const struct smmu_range smmu_dma_pools_##n[] = {                                   \
		DT_INST_FOREACH_PROP_ELEM(n, zephyr_dma_pools, SMMU_DT_POOL)                    \
	};                                                                                        \
	/* Keep a leading entry so a provider with no consumers has a valid C array. */          \
	static const uint32_t smmu_stream_ids_##n[] = {                                           \
		0U,                                                                               \
		DT_FOREACH_STATUS_OKAY_NODE_VARGS(SMMU_DT_CONSUMER_SIDS, DT_DRV_INST(n))          \
	};                                                                                        \
	static struct smmu_data smmu_data_##n;                                                    \
	static const struct smmu_config smmu_config_##n = {                                       \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                             \
		.aperture = DT_INST_REG_SIZE(n),                                                  \
		.arena = (void *)(uintptr_t)DT_REG_ADDR(SMMU_DT_ARENA_NODE(n)),                    \
		.arena_region = SMMU_DT_RANGE(SMMU_DT_ARENA_NODE(n)),                             \
		.dma_pools = smmu_dma_pools_##n,                                                 \
		.pool_count = ARRAY_SIZE(smmu_dma_pools_##n),                                     \
		.stream_ids = &smmu_stream_ids_##n[1],                                            \
		.stream_count = ARRAY_SIZE(smmu_stream_ids_##n) - 1U,                             \
	};                                                                                        \
	DEVICE_DT_INST_DEFINE(n, smmu_init, NULL, &smmu_data_##n, &smmu_config_##n,               \
			      POST_KERNEL, CONFIG_IOMMU_INIT_PRIORITY, &smmu_driver_api);

DT_INST_FOREACH_STATUS_OKAY(SMMU_INIT_INSTANCE)
