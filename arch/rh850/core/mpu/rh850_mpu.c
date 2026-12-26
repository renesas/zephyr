/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief RH850 MPU driver (boot-time configuration) on top of the Renesas FSP HAL
 *
 * Every boot-time MPU region is programmed once, before the kernel
 * starts, by a single R_BSP_MPUEnable() call:
 *
 *   slot 0 .. N-1   fixed SoC regions   (rh850_mpu_soc_config: flash, RAM, IO)
 *   slot N .. K-1   memory-attr regions (CONFIG_MEM_ATTR, zephyr,memory-attr
 *                                        DT nodes carrying RH850 bits)
 *
 * R_BSP_MPUEnable() disables the MPU, clears every hardware slot, writes
 * each table entry to its no_of_region slot and enables the MPU with
 * BSP_MPU_SV_MODE_RESTRICT_ACCESS (MPM.SVP = 1). Every boot-time region
 * must therefore be inside the table passed to that call.
 *
 * Responsibilities of this driver (not provided by the FSP, whose
 * FSP_ASSERT is a no-op on Zephyr):
 *   - input validation (size, alignment, address-space overflow),
 *   - conversion of the half-open range [base, base + size) into the FSP
 *     start/size encoding (MPUA = base + size - 4),
 *   - SVLOCK.SVL check, hardware slot count check and slot allocation,
 *   - SPID checks and MPID programming (CONFIG_RH850_MPU_SPID_ACCESS_CONTROL),
 *   - synchronization after the MPU update.
 *
 * This is the only file of the RH850 arch that includes FSP headers.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/kernel_structs.h>
#include <zephyr/sys/util.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>

#include "bsp_mpu.h"
#include <mpu/rh850_mpu.h>

#if defined(CONFIG_MEM_ATTR)
#include <zephyr/mem_mgmt/mem_attr.h>
#include <zephyr/dt-bindings/memory-attr/memory-attr-rh850.h>
#endif

LOG_MODULE_REGISTER(rh850_mpu, CONFIG_MPU_LOG_LEVEL);

/* ------------------------------------------------------------------ */
/* Build-time checks                                                   */
/* ------------------------------------------------------------------ */

/** Hardware granularity of MPLA/MPUA (the two LSBs are fixed). */
#define RH850_MPU_GRANULE 4U

#define MPU_NUM_REGIONS CONFIG_RH850_MPU_NUM_REGIONS
#define MPU_MIN_ALIGN   CONFIG_RH850_MPU_REGION_MIN_ALIGN_AND_SIZE

BUILD_ASSERT(MPU_NUM_REGIONS > 0 && MPU_NUM_REGIONS <= UINT8_MAX,
	     "CONFIG_RH850_MPU_NUM_REGIONS out of range");
BUILD_ASSERT((MPU_MIN_ALIGN % RH850_MPU_GRANULE) == 0,
	     "MPU region alignment must be a multiple of 4 bytes");

/* The arch attribute macros are raw MPAT bits; they must match the FSP. */
BUILD_ASSERT(RH850_MPU_ATTR_UR == BSP_MPU_UR_EN, "UR mismatch with FSP");
BUILD_ASSERT(RH850_MPU_ATTR_UW == BSP_MPU_UW_EN, "UW mismatch with FSP");
BUILD_ASSERT(RH850_MPU_ATTR_UX == BSP_MPU_UX_EN, "UX mismatch with FSP");
BUILD_ASSERT(RH850_MPU_ATTR_SR == BSP_MPU_SR_EN, "SR mismatch with FSP");
BUILD_ASSERT(RH850_MPU_ATTR_SW == BSP_MPU_SW_EN, "SW mismatch with FSP");
BUILD_ASSERT(RH850_MPU_ATTR_SX == BSP_MPU_SX_EN, "SX mismatch with FSP");
BUILD_ASSERT(RH850_MPU_ATTR_E == BSP_MPU_REGION_ENABLE, "E mismatch with FSP");
BUILD_ASSERT(RH850_MPU_ATTR_RG == BSP_MPU_RG_EN, "RG mismatch with FSP");
BUILD_ASSERT(RH850_MPU_ATTR_WG == BSP_MPU_WG_EN, "WG mismatch with FSP");

#if defined(CONFIG_MEM_ATTR)
/* The DT binding uses the raw MPAT bit positions (memory-attr-rh850.h). */
BUILD_ASSERT(ATTR_MPU_UR == RH850_MPU_ATTR_UR, "DT ATTR_MPU_UR mismatch");
BUILD_ASSERT(ATTR_MPU_UW == RH850_MPU_ATTR_UW, "DT ATTR_MPU_UW mismatch");
BUILD_ASSERT(ATTR_MPU_UX == RH850_MPU_ATTR_UX, "DT ATTR_MPU_UX mismatch");
BUILD_ASSERT(ATTR_MPU_SR == RH850_MPU_ATTR_SR, "DT ATTR_MPU_SR mismatch");
BUILD_ASSERT(ATTR_MPU_SW == RH850_MPU_ATTR_SW, "DT ATTR_MPU_SW mismatch");
BUILD_ASSERT(ATTR_MPU_SX == RH850_MPU_ATTR_SX, "DT ATTR_MPU_SX mismatch");

/* Permission bits a zephyr,memory-attr node may carry. */
#define MPU_MEM_ATTR_PERM_MASK                                                 \
	(RH850_MPU_ATTR_UR | RH850_MPU_ATTR_UW | RH850_MPU_ATTR_UX |           \
	 RH850_MPU_ATTR_SR | RH850_MPU_ATTR_SW | RH850_MPU_ATTR_SX)
/*
 * Code flash bank bounds, half-open, 64-bit to avoid wrap: one entry per
 * renesas,rh850-code-flash node with status okay (zephyr,flash is one of
 * them, checked here, so the table is never empty).
 */
#if !DT_NODE_HAS_COMPAT_STATUS(DT_CHOSEN(zephyr_flash), renesas_rh850_code_flash, okay)
#error "RH850 MPU: zephyr,flash must be a renesas,rh850-code-flash node with status okay"
#endif
struct mpu_flash_bank {
	uint64_t lo;
	uint64_t hi;
};

#define MPU_FLASH_BANK(node_id)                                                \
	{ .lo = (uint64_t)DT_REG_ADDR(node_id),                                \
	  .hi = (uint64_t)DT_REG_ADDR(node_id) + (uint64_t)DT_REG_SIZE(node_id) },

static const struct mpu_flash_bank mpu_flash_banks[] = {
	DT_FOREACH_STATUS_OKAY(renesas_rh850_code_flash, MPU_FLASH_BANK)
};

/* System RAM bounds, half-open, 64-bit to avoid wrap. */
#define MPU_SRAM_LO  ((uint64_t)DT_REG_ADDR(DT_CHOSEN(zephyr_sram)))
#define MPU_SRAM_HI  (MPU_SRAM_LO + (uint64_t)DT_REG_SIZE(DT_CHOSEN(zephyr_sram)))

static bool range_overlaps(uint64_t lo, uint64_t hi, uint64_t rlo, uint64_t rhi)
{
	return (lo < rhi) && (rlo < hi);
}

/*
 * Rules for a zephyr,memory-attr region, checked after region_is_valid().
 * Under the OR policy a region can only add access to what it overlaps.
 */
static bool mem_attr_is_allowed(const char *name, uint32_t base, uint32_t size, uint32_t bits)
{
	uint64_t lo = base;
	uint64_t hi = lo + size;

	/* Write over any code flash bank (program text, read-only data). */
	if ((bits & (RH850_MPU_ATTR_SW | RH850_MPU_ATTR_UW)) != 0U) {
		for (size_t i = 0U; i < ARRAY_SIZE(mpu_flash_banks); i++) {
			if (range_overlaps(lo, hi, mpu_flash_banks[i].lo,
					   mpu_flash_banks[i].hi)) {
				LOG_ERR("MPU region '%s': write access over code flash",
					name);
				return false;
			}
		}
	}

	/* Execute over system RAM. */
	if ((bits & (RH850_MPU_ATTR_SX | RH850_MPU_ATTR_UX)) != 0U) {
		if (range_overlaps(lo, hi, MPU_SRAM_LO, MPU_SRAM_HI)) {
			LOG_ERR("MPU region '%s': execute access over system RAM", name);
			return false;
		}
	}

#if defined(CONFIG_MPU_STACK_GUARD)
	/* Any access over system RAM: thread guards are placed anywhere in it. */
	if (range_overlaps(lo, hi, MPU_SRAM_LO, MPU_SRAM_HI)) {
		LOG_ERR("MPU region '%s': overlaps system RAM, which holds the stack guards",
			name);
		return false;
	}
#endif /* CONFIG_MPU_STACK_GUARD */

	return true;
}
#endif /* CONFIG_MEM_ATTR */

/*
 * R_BSP_MPUEnable() enables the MPU with BSP_MPU_SV_MODE_RESTRICT_ACCESS
 * from the FSP configuration (overridable, #ifndef). The kernel relies on
 * MPM.SVP = 1: supervisor accesses must be checked against the regions.
 */
#if !defined(BSP_MPU_SV_MODE_RESTRICT_ACCESS)
#error "RH850 MPU: FSP configuration does not define BSP_MPU_SV_MODE_RESTRICT_ACCESS"
#endif
BUILD_ASSERT(BSP_MPU_SV_MODE_RESTRICT_ACCESS == RH850_MPU_SV_MODE_ACCESS_RESTRICT,
	     "FSP must enable the MPU with MPM.SVP = 1");

BUILD_ASSERT(IS_ENABLED(CONFIG_XIP),
	     "RH850 MPU fixed table assumes XIP: code must be in flash");

#if defined(CONFIG_CODE_DATA_RELOCATION)
#error "RH850 MPU: CODE_DATA_RELOCATION is not supported by the RH850 IAR linker generator"
#endif

/*
 * FSP size encoding: the FSP programs MPUA = start + size, and MPUA is an
 * inclusive upper bound with 4-byte granularity. To
 * protect exactly [base, base + size), the FSP is given size - 4. This also
 * avoids the 32-bit overflow of base + size for regions ending at
 * 0xFFFFFFFF. A region read back with R_BSP_MPURegionGet() reports this
 * encoded size.
 */
#define RH850_MPU_FSP_SIZE(size) ((uint32_t)(size) - RH850_MPU_GRANULE)

/* ------------------------------------------------------------------ */
/* Driver state                                                        */
/* ------------------------------------------------------------------ */

/*
 * Region table handed to R_BSP_MPUEnable(). Static on purpose: the init
 * path runs on the small initialization stack. Built once by PE0 and not
 * modified afterwards; secondary PEs load the same table.
 */
static bsp_mpu_region_t fsp_regions[MPU_NUM_REGIONS];
/* Number of valid entries of fsp_regions, 0 until PE0 has built the table. */
static uint8_t mpu_boot_num;

#if defined(CONFIG_RH850_MPU_SPID_ACCESS_CONTROL)
/* Configured SPIDs; mpu_spid_values[n] is written to MPIDn. */
static const uint8_t mpu_spid_values[] = {
	CONFIG_RH850_MPU_SPID0,
#if CONFIG_RH850_MPU_SPID_NUM > 1
	CONFIG_RH850_MPU_SPID1,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 2
	CONFIG_RH850_MPU_SPID2,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 3
	CONFIG_RH850_MPU_SPID3,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 4
	CONFIG_RH850_MPU_SPID4,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 5
	CONFIG_RH850_MPU_SPID5,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 6
	CONFIG_RH850_MPU_SPID6,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 7
	CONFIG_RH850_MPU_SPID7,
#endif
};

BUILD_ASSERT(ARRAY_SIZE(mpu_spid_values) == CONFIG_RH850_MPU_SPID_NUM,
	     "SPID table does not match CONFIG_RH850_MPU_SPID_NUM");

/* Every region grants the SPIDs of MPID0 .. MPID<n-1> (MPID index mask). */
#define MPU_MPID_MASK ((uint32_t)BIT(CONFIG_RH850_MPU_SPID_NUM) - 1U)
#define MPU_SPID_ATTR (BSP_MPU_RMPID_VALUE(MPU_MPID_MASK) | BSP_MPU_WMPID_VALUE(MPU_MPID_MASK))
#else
/* Every region grants any SPID; the MPID registers are not used. */
#define MPU_SPID_ATTR RH850_MPU_ATTR_ANY_SPID
#endif /* CONFIG_RH850_MPU_SPID_ACCESS_CONTROL */

BUILD_ASSERT(BSP_MPU_MAX_MPID_NUMBER == 8U,
	     "Unexpected number of MPIDn registers");

/* ------------------------------------------------------------------ */
/* Helpers                                                             */
/* ------------------------------------------------------------------ */

/** Make MPU updates visible to subsequent loads/stores and fetches. */
static ALWAYS_INLINE void mpu_sync(void)
{
	/* FSP core layer intrinsics (rh850_compiler.h). */
	__SYNCP();
	__SYNCI();
}

#if defined(CONFIG_RH850_MPU_SPID_ACCESS_CONTROL)
/*
 * Check the configured SPIDs, then write MPID0 .. MPID<n-1>. Runs before the
 * MPU is enabled; R_BSP_MPUEnable() does not touch the MPID registers.
 */
static int mpu_spid_setup(void)
{
	uint32_t spidlist = __get_SPIDLIST();
	uint32_t spid = __get_SPID() & R_SYS_SPID_SPID_Msk;
	bool running_configured = false;

	for (uint8_t i = 0U; i < ARRAY_SIZE(mpu_spid_values); i++) {
		if ((spidlist & BIT(mpu_spid_values[i])) == 0U) {
			LOG_ERR("MPU: SPID %u not set in SPIDLIST 0x%08x",
				(unsigned int)mpu_spid_values[i], (unsigned int)spidlist);
			return -EINVAL;
		}

		if (mpu_spid_values[i] == spid) {
			running_configured = true;
		}
	}

	if (!running_configured) {
		LOG_ERR("MPU: running SPID %u is not configured", (unsigned int)spid);
		return -EINVAL;
	}

	for (uint8_t i = 0U; i < ARRAY_SIZE(mpu_spid_values); i++) {
		R_BSP_MPUSetMPIDx(i, mpu_spid_values[i]);
	}

	return 0;
}
#endif /* CONFIG_RH850_MPU_SPID_ACCESS_CONTROL */

/* Full MPAT value: permissions, the SPID attribute of every region, and E. */
static ALWAYS_INLINE uint32_t mpu_attr(uint32_t attr)
{
	return (attr & ~RH850_MPU_ATTR_ANY_SPID) | MPU_SPID_ATTR | RH850_MPU_ATTR_E;
}

static bool region_is_valid(const char *name, uint32_t base, uint32_t size)
{
	if (size == 0U) {
		LOG_ERR("MPU region '%s': size is zero", name);
		return false;
	}

	if (((base % MPU_MIN_ALIGN) != 0U) || ((size % MPU_MIN_ALIGN) != 0U)) {
		LOG_ERR("MPU region '%s': base 0x%08x / size 0x%08x not %u-byte aligned",
			name, (unsigned int)base, (unsigned int)size,
			(unsigned int)MPU_MIN_ALIGN);
		return false;
	}

	/* The last byte must not wrap past the top of the address space. */
	if ((size - 1U) > (UINT32_MAX - base)) {
		LOG_ERR("MPU region '%s': base 0x%08x + size 0x%08x overflows",
			name, (unsigned int)base, (unsigned int)size);
		return false;
	}

	return true;
}

/* Encode one region; the full MPAT (incl. E and the SPID fields) is always written. */
static void region_to_fsp(bsp_mpu_region_t *dst, const char *name,
			  uint32_t base, uint32_t size, uint32_t attr,
			  uint8_t slot)
{
	dst->name = name;
	dst->start_address = base;
	dst->size = RH850_MPU_FSP_SIZE(size);
	dst->region_attr.attribute = mpu_attr(attr);
	dst->no_of_region = slot;
}

#if defined(CONFIG_MPU_STACK_GUARD)
/* ------------------------------------------------------------------ */
/* Dynamic RAM regions (CONFIG_MPU_STACK_GUARD)                                        */
/* ------------------------------------------------------------------ */

/*
 * Dynamic area: every slot above the static ones. After the first rewrite
 * d0 = mpu_dyn_base holds the RAM piece starting at sram_start; at boot it
 * holds the first non-empty boot piece (step 1 of the rewrite rewrites d0).
 */
static uint8_t mpu_dyn_base;
static uint8_t mpu_dyn_num;

/* Silent range check: the switch path must not log. */
static ALWAYS_INLINE bool range_ok(uint32_t base, uint32_t size)
{
	return (size != 0U) && ((base % MPU_MIN_ALIGN) == 0U) &&
	       ((size % MPU_MIN_ALIGN) == 0U) && ((size - 1U) <= (UINT32_MAX - base));
}

/* Rewrite one slot: clear E first, then the bounds, then the full MPAT. */
static ALWAYS_INLINE void mpu_slot_write(uint8_t slot, uint32_t base, uint32_t size,
					 uint32_t attr)
{
	__RH850_MPU_MpuIdSet(slot);
	__set_MPAT(0U);
	__set_MPLA(base);
	__set_MPUA(base + RH850_MPU_FSP_SIZE(size));
	__set_MPAT(mpu_attr(attr));
}

int rh850_core_mpu_configure_dynamic_regions(const struct rh850_mpu_region *r, uint8_t n)
{
	uint32_t sram_start = z_rh850_mpu_sram_start;
	uint32_t sram_size = z_rh850_mpu_sram_size;
	struct _cpu_arch *cpu;
	unsigned int key;
	uint8_t used = 1U;

	if ((r == NULL) || (n == 0U) || (r[0].base != sram_start)) {
		return -EINVAL;
	}

	if (n > mpu_dyn_num) {
		return -ENOSPC;
	}

	for (uint8_t i = 0U; i < n; i++) {
		if ((r[i].size != 0U) && !range_ok(r[i].base, r[i].size)) {
			return -EINVAL;
		}
	}

	/* irq_lock masks EI only; the flag marks the rewrite for the MIP/MDP handler. */
	key = arch_irq_lock();
	cpu = &arch_curr_cpu()->arch;
	cpu->mpu_apply_busy = 1U;

	/* 1. d0 = full RAM: RAM stays reachable during the whole rewrite. */
	__RH850_MPU_MpuIdSet(mpu_dyn_base);
	__set_MPLA(sram_start);
	__set_MPUA(sram_start + RH850_MPU_FSP_SIZE(sram_size));
	__set_MPAT(mpu_attr(RH850_MPU_REGION_RAM_ATTR));
	mpu_sync();

	/* 2. Remaining pieces in d1.., then disable the slots no longer used. */
	for (uint8_t i = 1U; i < n; i++) {
		if (r[i].size == 0U) {
			continue;
		}

		mpu_slot_write((uint8_t)(mpu_dyn_base + used), r[i].base, r[i].size, r[i].attr);
		used++;
	}

	for (uint8_t s = used; s < cpu->mpu_dyn_used; s++) {
		__RH850_MPU_MpuIdSet((uint8_t)(mpu_dyn_base + s));
		__set_MPAT(0U);
	}

	/* 3. Shrink d0 last: this closes the lowest guard. */
	__RH850_MPU_MpuIdSet(mpu_dyn_base);
	if (r[0].size == 0U) {
		__set_MPAT(0U);
	} else {
		__set_MPUA(r[0].base + RH850_MPU_FSP_SIZE(r[0].size));
	}

	/* 4. Synchronize, then leave the critical section. */
	mpu_sync();
	cpu->mpu_dyn_used = used;
	cpu->mpu_apply_busy = 0U;
	arch_irq_unlock(key);

	return 0;
}
#endif /* CONFIG_MPU_STACK_GUARD */

/* ------------------------------------------------------------------ */
/* Entry point                                                         */
/* ------------------------------------------------------------------ */

/* Per-PE checks and MPID setup, done on every PE before its MPU is enabled. */
static int mpu_pe_setup(void)
{
	uint32_t hw_regions;

	/* With SVLOCK.SVL set the MPU and MPID registers cannot be programmed. */
	if ((__get_SVLOCK() & R_SYS_SVLOCK_SVL_Msk) != 0U) {
		LOG_ERR("MPU: SVLOCK.SVL is set, MPU cannot be programmed");
		return -EINVAL;
	}

	/*
	 * Hardware slot count is MPCFG.NMPUE + 1. R_BSP_MPURegionCountGet()
	 * must not be used: it counts enabled slots (0 after reset).
	 */
	hw_regions = (uint32_t)RH850_MPU_NumberofRegionsGet();
	if (hw_regions < MPU_NUM_REGIONS) {
		LOG_ERR("MPU: %u hardware regions, CONFIG_RH850_MPU_NUM_REGIONS=%u",
			(unsigned int)hw_regions, (unsigned int)MPU_NUM_REGIONS);
		return -EINVAL;
	}

#if defined(CONFIG_RH850_MPU_SPID_ACCESS_CONTROL)
	if (mpu_spid_setup() != 0) {
		return -EINVAL;
	}
#endif /* CONFIG_RH850_MPU_SPID_ACCESS_CONTROL */

	return 0;
}

/* Program the boot table into the MPU of the running PE and enable it. */
static int mpu_boot_table_load(uint8_t n)
{
	bsp_mpu_config_t fsp_cfg;

	fsp_cfg.mpu_region = fsp_regions;
	fsp_cfg.num_of_regions = n;

	/* Disable, clear every slot, program the table, enable with SVP = 1. */
	if (R_BSP_MPUEnable(&fsp_cfg) != FSP_SUCCESS) {
		LOG_ERR("MPU: R_BSP_MPUEnable() failed (%u regions)", (unsigned int)n);
		return -EINVAL;
	}

	mpu_sync();

	return 0;
}

int z_rh850_mpu_init(void)
{
	const struct rh850_mpu_config *cfg = &rh850_mpu_soc_config;
	uint8_t n;

	if (mpu_pe_setup() != 0) {
		return -EINVAL;
	}

	if ((cfg->num_regions == 0U) || (cfg->num_regions > MPU_NUM_REGIONS)) {
		LOG_ERR("MPU: invalid fixed region count %u (max %u)",
			(unsigned int)cfg->num_regions, (unsigned int)MPU_NUM_REGIONS);
		return -EINVAL;
	}

	/* Fixed SoC regions: slots 0 .. N-1, in table order. */
	for (n = 0U; n < cfg->num_regions; n++) {
		const struct rh850_mpu_region *r = &cfg->mpu_regions[n];

		if (!region_is_valid(r->name, r->base, r->size)) {
			return -EINVAL;
		}

		region_to_fsp(&fsp_regions[n], r->name, r->base, r->size,
			      r->attr, n);
	}

#if defined(CONFIG_MEM_ATTR)
	/*
	 * zephyr,memory-attr DT regions, also inside the single
	 * R_BSP_MPUEnable() table. The table from mem_attr_get_regions() is
	 * const build-time data, so it is usable before z_cstart().
	 * Each region is checked by mem_attr_is_allowed(): no write over code
	 * flash, no execute over system RAM, and with the stack
	 * guard no access over system RAM. A node that fails a check is skipped
	 * and uses no slot (FR-1.4); the dynamic-slot minimum below is
	 * applied after them.
	 */
	{
		const struct mem_attr_region_t *ma;
		size_t ma_num = mem_attr_get_regions(&ma);

		for (size_t i = 0U; i < ma_num; i++) {
			uint32_t base = (uint32_t)ma[i].dt_addr;
			uint32_t size = (uint32_t)ma[i].dt_size;
			uint32_t arch = DT_MEM_RH850_GET(ma[i].dt_attr) >> DT_MEM_ARCH_ATTR_SHIFT;
			uint32_t bits = arch & MPU_MEM_ATTR_PERM_MASK;

			/*
			 * Node for another mem_attr user (e.g. a heap), or an arch
			 * value that is not an RH850 permission set: no slot.
			 */
			if ((bits == 0U) || (arch != bits)) {
				continue;
			}

			/* Invalid bounds: configuration error, the boot stops. */
			if (!region_is_valid(ma[i].dt_name, base, size)) {
				return -EINVAL;
			}

			/* Would weaken FR-1.2 / FR-3.3: skipped, the boot continues. */
			if (!mem_attr_is_allowed(ma[i].dt_name, base, size, bits)) {
				continue;
			}

			if (n >= MPU_NUM_REGIONS) {
				LOG_ERR("MPU region '%s': no free slot (max %u)",
					ma[i].dt_name, (unsigned int)MPU_NUM_REGIONS);
				return -EINVAL;
			}



			region_to_fsp(&fsp_regions[n], ma[i].dt_name, base, size,
				      bits, n);
			n++;
		}
	}
#endif /* CONFIG_MEM_ATTR */

#if defined(CONFIG_MPU_STACK_GUARD)
	/*
	 * OR policy: a static region granting SW on system RAM would open every
	 * guard. This covers the SoC table and the zephyr,memory-attr regions.
	 */
	for (uint8_t i = 0U; i < n; i++) {
		uint64_t lo = fsp_regions[i].start_address;
		uint64_t hi = lo + (uint64_t)fsp_regions[i].size + RH850_MPU_GRANULE;
		uint64_t ram_lo = z_rh850_mpu_sram_start;
		uint64_t ram_hi = ram_lo + z_rh850_mpu_sram_size;

		if (((fsp_regions[i].region_attr.attribute & RH850_MPU_ATTR_SW) != 0U) &&
		    (lo < ram_hi) && (ram_lo < hi)) {
			LOG_ERR("MPU region '%s': SW on system RAM breaks the stack guard",
				fsp_regions[i].name);
			return -EINVAL;
		}
	}

	if (!region_is_valid("sram", z_rh850_mpu_sram_start, z_rh850_mpu_sram_size)) {
		return -EINVAL;
	}

	/* Dynamic area = every slot above the static ones; 3 RAM pieces. */
	if ((MPU_NUM_REGIONS - n) < RH850_MPU_RAM_PIECES) {
		LOG_ERR("MPU: %u dynamic slots left, %u needed",
			(unsigned int)(MPU_NUM_REGIONS - n), (unsigned int)RH850_MPU_RAM_PIECES);
		return -EINVAL;
	}

	mpu_dyn_base = n;
	mpu_dyn_num = (uint8_t)(MPU_NUM_REGIONS - n);
	/*
	 * Boot image: RAM split around the interrupt-stack guard, in the dynamic
	 * slots of the single R_BSP_MPUEnable() table, so RAM is reachable and the
	 * interrupt-stack guard is closed as soon as SVP = 1: the boot code and the
	 * EARLY / PRE_KERNEL init run on the interrupt stack. No thread runs yet
	 * (NULL: no thread guard). At most 2 pieces; 3 dynamic slots are checked
	 * above. The first context switch rewrites every dynamic slot and adds
	 * the guard of the incoming thread.
	 */
	{
		struct rh850_mpu_region pieces[RH850_MPU_RAM_PIECES];
		uint8_t np = z_rh850_mpu_ram_pieces(NULL, pieces);

		for (uint8_t i = 0U; i < np; i++) {
			if (pieces[i].size == 0U) {
				continue;
			}

			if (!region_is_valid(pieces[i].name, pieces[i].base, pieces[i].size)) {
				return -EINVAL;
			}

			region_to_fsp(&fsp_regions[n], pieces[i].name, pieces[i].base,
				      pieces[i].size, pieces[i].attr, n);
			n++;
		}
	}

	/* Dynamic slots enabled at boot: the first rewrite clears those it does not use. */
	/* This init runs on PE0, which is logical CPU 0. */
	_kernel.cpus[0].arch.mpu_dyn_used = (uint8_t)(n - mpu_dyn_base);
#endif /* CONFIG_MPU_STACK_GUARD */

	mpu_boot_num = n;

#if defined(CONFIG_SMP) && defined(CONFIG_MPU_STACK_GUARD)
	z_rh850_mpu_irq_stack_set(0U);
#endif

	return mpu_boot_table_load(n);
}

#if defined(CONFIG_SMP)
int z_rh850_mpu_init_secondary(unsigned int cpu_num)
{
	if ((mpu_boot_num == 0U) || (mpu_pe_setup() != 0) ||
	    (mpu_boot_table_load(mpu_boot_num) != 0)) {
		return -EINVAL;
	}

#if defined(CONFIG_MPU_STACK_GUARD)
	_kernel.cpus[cpu_num].arch.mpu_dyn_used = (uint8_t)(mpu_boot_num - mpu_dyn_base);
	z_rh850_mpu_irq_stack_set(cpu_num);

	/* The boot table guards the ISR stack of CPU0: reopen it, guard our own. */
	{
		struct rh850_mpu_region pieces[RH850_MPU_RAM_PIECES];
		uint8_t np = z_rh850_mpu_ram_pieces(NULL, pieces);

		if (rh850_core_mpu_configure_dynamic_regions(pieces, np) != 0) {
			return -EINVAL;
		}
	}
#else
	ARG_UNUSED(cpu_num);
#endif /* CONFIG_MPU_STACK_GUARD */

	return 0;
}
#endif /* CONFIG_SMP */
