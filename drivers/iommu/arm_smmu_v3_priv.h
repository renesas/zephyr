/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_IOMMU_ARM_SMMU_V3_PRIV_H_
#define ZEPHYR_DRIVERS_IOMMU_ARM_SMMU_V3_PRIV_H_

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/iommu.h>
#include <zephyr/drivers/iommu/arm_smmu_v3_platform.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

/* Architectural Non-secure register word offsets; not an X5H allowlist. */
#define SMMU_IDR0                0x00000U
#define SMMU_IDR1                0x00004U
#define SMMU_IDR5                0x00014U
#define SMMU_CR0                 0x00020U
#define SMMU_CR0ACK              0x00024U
#define SMMU_CR1                 0x00028U
#define SMMU_CR2                 0x0002cU
#define SMMU_GBPA                0x00044U
#define SMMU_IRQ_CTRL            0x00050U
#define SMMU_IRQ_CTRLACK         0x00054U
#define SMMU_GERROR              0x00060U
#define SMMU_GERRORN             0x00064U
#define SMMU_STRTAB_BASE_LO      0x00080U
#define SMMU_STRTAB_BASE_CFG     0x00088U
#define SMMU_CMDQ_BASE_LO        0x00090U
#define SMMU_CMDQ_PROD           0x00098U
#define SMMU_CMDQ_CONS           0x0009cU
#define SMMU_EVTQ_BASE_LO        0x000a0U
#define SMMU_EVTQ_PROD           0x100a8U
#define SMMU_EVTQ_CONS           0x100acU

#define SMMU_IDR0_HYP            BIT(9)
#define SMMU_IDR0_BTM            BIT(5)
#define SMMU_IDR0_S1P            BIT(1)
#define SMMU_IDR0_TTF(v)         (((v) >> 2) & 0x3U)
#define SMMU_IDR0_TTF_AA64       2U /* Also supported when TTF is 3. */
#define SMMU_IDR0_TTENDIAN(v)    (((v) >> 21) & 0x3U)
#define SMMU_IDR0_STALL(v)       (((v) >> 24) & 0x3U)
#define SMMU_STALL_BOTH          0U
#define SMMU_STALL_TERMINATE     1U
#define SMMU_IDR0_STRLEVEL(v)    (((v) >> 27) & 0x3U)
#define SMMU_IDR1_SIDSIZE(v)     ((v) & 0x3fU)
#define SMMU_IDR1_EVTQS(v)       (((v) >> 16) & 0x1fU)
#define SMMU_IDR1_CMDQS(v)       (((v) >> 21) & 0x1fU)
#define SMMU_IDR1_REL            BIT(28)
#define SMMU_IDR1_PRESET         (BIT(29) | BIT(30))
#define SMMU_IDR5_GRAN4K         BIT(4)
#define SMMU_IDR5_OAS(v)         ((v) & 0x7U)

#define SMMU_CR0_SMMUEN          BIT(0)
#define SMMU_CR0_EVTQEN          BIT(2)
#define SMMU_CR0_CMDQEN          BIT(3)
#define SMMU_CR0_QUEUES          (SMMU_CR0_CMDQEN | SMMU_CR0_EVTQEN)
#define SMMU_CR0_MASK            0x1fU /* Includes optional PRIQEN and ATSCHK. */
#define SMMU_CR1_OSH_NC          ((2U << 10) | (2U << 4))
#define SMMU_CR2_PTM             BIT(2)
#define SMMU_CR2_RECINVSID       BIT(1)
#define SMMU_GBPA_UPDATE         BIT(31)
#define SMMU_GBPA_ABORT          BIT(20)
#define SMMU_IRQ_MASK            0x7U
#define SMMU_GERROR_MASK         0x1fdU

#define SMMU_PAGE_SHIFT          12U
#define SMMU_PAGE_SIZE           BIT(SMMU_PAGE_SHIFT)
#define SMMU_PT_ENTRIES          512U
#define SMMU_POOL_PAGES          CONFIG_ARM_SMMU_V3_POOL_PAGES
#define SMMU_ADDR_LIMIT          (UINT64_C(1) << 32)
#define SMMU_PT_ADDR_MASK        UINT64_C(0x0000fffffffff000)
#define SMMU_DESC_ADDR_MASK      UINT64_C(0x000fffffffffffc0)
#define SMMU_PT_VALID            UINT64_C(3) /* Table at L1/L2; page at L3. */
#define SMMU_PT_AP_EL0           BIT64(6) /* Allow data access from either privilege. */
#define SMMU_PT_AP_RO            BIT64(7)
#define SMMU_PT_OSH              (UINT64_C(2) << 8)
#define SMMU_PT_AF               BIT64(10)
#define SMMU_PT_NG               BIT64(11)
#define SMMU_PT_PXN              BIT64(53)
#define SMMU_PT_UXN              BIT64(54)

#define SMMU_CD_T0SZ_32          UINT64_C(32)
#define SMMU_CD_SH0_OSH          (UINT64_C(2) << 12)
#define SMMU_CD_EPD1             BIT64(30)
#define SMMU_CD_VALID            BIT64(31)
#define SMMU_CD_AA64             BIT64(41)
#define SMMU_CD_REPORT           BIT64(45)
#define SMMU_CD_ABORT            BIT64(46)
#define SMMU_CD_PRIVATE_ASID     BIT64(47)
#define SMMU_MAIR_ATTR0_NC       UINT64_C(0x44)

#define SMMU_STE_VALID           BIT64(0)
#define SMMU_STE_STAGE1          (UINT64_C(5) << 1)
#define SMMU_STE_CD_OSH          (UINT64_C(2) << 6)
#define SMMU_STE_NO_STALL        BIT64(27)
/* Maximum SID width covered by the fixed stream table layout. */
#define SMMU_ST_MAX_BITS         20U
#define SMMU_ST_SPLIT            6U
#define SMMU_ST_LEAF_ENTRIES     BIT(SMMU_ST_SPLIT)
#define SMMU_ST_L1_ENTRIES       BIT(SMMU_ST_MAX_BITS - SMMU_ST_SPLIT)
#define SMMU_ST_L1_ALIGN         (SMMU_ST_L1_ENTRIES * 8U)
#define SMMU_ST_CFG_2LEVEL       BIT(16)

#define SMMU_CMDQ_LOG2           4U
#define SMMU_CMDQ_ENTRIES        BIT(SMMU_CMDQ_LOG2)
#define SMMU_CMDQ_INDEX_MASK     (SMMU_CMDQ_ENTRIES - 1U)
#define SMMU_CMDQ_PTR_MASK       ((SMMU_CMDQ_ENTRIES * 2U) - 1U)
#define SMMU_EVTQ_LOG2           CONFIG_ARM_SMMU_V3_EVTQ_LOG2
#define SMMU_EVTQ_ENTRIES        BIT(SMMU_EVTQ_LOG2)
#define SMMU_EVTQ_INDEX_MASK     (SMMU_EVTQ_ENTRIES - 1U)
#define SMMU_EVTQ_PTR_MASK       ((SMMU_EVTQ_ENTRIES * 2U) - 1U)
#define SMMU_EVTQ_OVERFLOW       BIT(31)
#define SMMU_CMDQ_CONS_ERR       (0x7fU << 24)
#define SMMU_CMD_CFGI_STE        UINT64_C(0x03)
#define SMMU_CMD_CFGI_ALL        UINT64_C(0x04)
#define SMMU_CMD_CFGI_ALL_RANGE  UINT64_C(31)
#define SMMU_CMD_TLBI_NH_ASID    UINT64_C(0x11)
#define SMMU_CMD_TLBI_EL2_ALL    UINT64_C(0x20)
#define SMMU_CMD_TLBI_NSNH_ALL   UINT64_C(0x30)
#define SMMU_CMD_SYNC            UINT64_C(0x46) /* CS = SIG_NONE; poll CONS. */

#define SMMU_EVT_BAD_SID         0x02U
#define SMMU_EVT_STE_FETCH       0x03U
#define SMMU_EVT_BAD_STE         0x04U
#define SMMU_EVT_CD_FETCH        0x09U
#define SMMU_EVT_BAD_CD          0x0aU
#define SMMU_EVT_WALK_EABT       0x0bU
#define SMMU_EVT_TRANSLATION     0x10U
#define SMMU_EVT_ADDR_SIZE       0x11U
#define SMMU_EVT_ACCESS          0x12U
#define SMMU_EVT_PERMISSION      0x13U
#define SMMU_EVT_WORD1_STALL     BIT64(31)
#define SMMU_EVT_WORD1_READ      BIT64(35)
#define SMMU_EVT_TLB_CONFLICT    0x20U
#define SMMU_EVT_CFG_CONFLICT    0x21U
#define SMMU_NO_DOMAIN           UINT16_MAX
#define SMMU_MAX_RAM_POOLS       8U

struct smmu_desc {
	uint32_t le[16]; /* Eight little-endian doublewords. V lives in le[0]. */
};

struct smmu_cmd {
	uint64_t w[2];
};

struct smmu_event {
	uint64_t w[4];
};

enum smmu_page_kind {
	SMMU_PAGE_FREE,
	SMMU_PAGE_PT,
	SMMU_PAGE_STREAM,
};

union smmu_page {
	uint64_t pte[SMMU_PT_ENTRIES];
	uint32_t pte_word[SMMU_PT_ENTRIES * 2U];
	struct smmu_desc ste[SMMU_ST_LEAF_ENTRIES];
};

struct smmu_arena {
	/* The DT region base provides the full L1 alignment. */
	uint64_t st_l1[SMMU_ST_L1_ENTRIES] __aligned(64);
	struct smmu_desc st_linear[SMMU_ST_LEAF_ENTRIES] __aligned(SMMU_PAGE_SIZE);
	union smmu_page pool[SMMU_POOL_PAGES] __aligned(SMMU_PAGE_SIZE);
	struct smmu_desc cds[CONFIG_ARM_SMMU_V3_MAX_DOMAINS] __aligned(64);
	struct smmu_cmd cmdq[SMMU_CMDQ_ENTRIES] __aligned(SMMU_CMDQ_ENTRIES * 16U);
	struct smmu_event evtq[SMMU_EVTQ_ENTRIES] __aligned(SMMU_EVTQ_ENTRIES * 32U);
};

BUILD_ASSERT(sizeof(struct smmu_desc) == 64U);
BUILD_ASSERT(sizeof(struct smmu_cmd) == 16U);
BUILD_ASSERT(sizeof(struct smmu_event) == 32U);
BUILD_ASSERT(sizeof(union smmu_page) == SMMU_PAGE_SIZE);
BUILD_ASSERT(SMMU_ST_L1_ALIGN % __alignof__(struct smmu_arena) == 0U);
BUILD_ASSERT(CONFIG_ARM_SMMU_V3_MAX_DOMAINS > 0 &&
	     CONFIG_ARM_SMMU_V3_MAX_DOMAINS <= SMMU_POOL_PAGES);
BUILD_ASSERT(CONFIG_ARM_SMMU_V3_MAX_STREAMS > 0);

struct smmu_range {
	uint64_t base;
	uint64_t size;
};

struct smmu_config {
	DEVICE_MMIO_ROM;
	size_t aperture;
	struct smmu_arena *arena;
	struct smmu_range arena_region;
	const struct smmu_range *dma_pools;
	size_t pool_count;
	const uint32_t *stream_ids;
	size_t stream_count;
};

struct smmu_mapping {
	struct smmu_range range; /* Identity-mapped IOVA and physical range. */
	uint32_t access;
};

struct smmu_domain_slot {
	union smmu_page *root;
	uint32_t generation;
	uint16_t stream_count;
	uint16_t callbacks_pending;
	iommu_fault_cb_t callback;
	void *callback_user;
	struct smmu_mapping maps[CONFIG_ARM_SMMU_V3_MAX_MAPPINGS];
	size_t map_count;
};

struct smmu_stream_state {
	uint32_t sid;
	uint16_t domain; /* SMMU_NO_DOMAIN when no owner. */
	uint16_t callbacks_pending;
	struct iommu_consumer consumer;
	struct smmu_desc *ste; /* L2 allocation is fixed before enabling SMMU. */
};

struct smmu_delivery {
	struct iommu_domain handle;
	struct iommu_fault fault;
	struct smmu_stream_state *stream;
	iommu_fault_cb_t callback;
	void *user;
};

struct smmu_data {
	DEVICE_MMIO_RAM;
	struct k_mutex control_lock;
	struct k_work_delayable event_work;
	struct k_msgq deliveries;
	/* Keep room for a full hardware snapshot on overflow. */
	struct smmu_delivery delivery_buffer[2U * SMMU_EVTQ_ENTRIES];
	const struct device *dev;
	const struct arm_smmu_v3_platform_ops *profile;
	uint64_t arena_pa;
	uint8_t page_kind[SMMU_POOL_PAGES];
	struct smmu_domain_slot domains[CONFIG_ARM_SMMU_V3_MAX_DOMAINS];
	struct smmu_stream_state streams[CONFIG_ARM_SMMU_V3_MAX_STREAMS];
	struct smmu_mapping staged[CONFIG_ARM_SMMU_V3_MAX_MAPPINGS];
	size_t stream_count;
	uint32_t cmdq_prod;
	uint8_t hw_sid_bits;
	uint8_t table_sid_bits;
	bool hw_two_level;
	bool hw_can_stall;
	bool hw_hyp;
	bool hw_btm;
	bool use_two_level;
	bool stream_was_attached;
	bool init_retry_blocked;
	atomic_t online;
	struct iommu_status status;
	iommu_status_cb_t status_callback;
	void *status_user;
	bool status_pending;
	bool status_delivering;
	uint64_t event_count;
};

bool smmu_range_valid(const struct smmu_range *range);
uint64_t smmu_arena_pa(const struct device *dev, const void *ptr);
union smmu_page *smmu_alloc_page(const struct device *dev, enum smmu_page_kind kind);
union smmu_page *smmu_page_at_pa(const struct device *dev, uint64_t pa,
			       enum smmu_page_kind kind);
int smmu_pt_build(const struct device *dev, const struct smmu_mapping *maps, size_t count,
		  union smmu_page **out);
void smmu_pt_release(const struct device *dev, union smmu_page *root);
int smmu_pt_unmap(const struct device *dev, union smmu_page *root,
		  const struct smmu_range *range);
void smmu_pt_reclaim(const struct device *dev, union smmu_page *root);

#endif /* ZEPHYR_DRIVERS_IOMMU_ARM_SMMU_V3_PRIV_H_ */
