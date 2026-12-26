/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief RH850 MPU: access attributes, fixed SoC region table, arch entry point
 *
 * Arch-internal header shared by the RH850 arch (prep_c.c), the MPU driver
 * (rh850_mpu.c) and the fixed SoC region table (mpu_regions.c).
 *
 * This header does not depend on the Renesas FSP. The attribute macros
 * are raw MPAT bit values; rh850_mpu.c verifies at
 * build time that they match the FSP BSP_MPU_* definitions.
 */

#ifndef ZEPHYR_ARCH_RH850_INCLUDE_MPU_RH850_MPU_H_
#define ZEPHYR_ARCH_RH850_INCLUDE_MPU_RH850_MPU_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/sys/util_macro.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @name MPAT access permission bits (G4MH/G4KH MPU)
 * @{
 */
/** User mode read */
#define RH850_MPU_ATTR_UR BIT(0)
/** User mode write */
#define RH850_MPU_ATTR_UW BIT(1)
/** User mode execute */
#define RH850_MPU_ATTR_UX BIT(2)
/** Supervisor mode read */
#define RH850_MPU_ATTR_SR BIT(3)
/** Supervisor mode write */
#define RH850_MPU_ATTR_SW BIT(4)
/** Supervisor mode execute */
#define RH850_MPU_ATTR_SX BIT(5)
/** Region enable bit (added by the driver, never set in tables) */
#define RH850_MPU_ATTR_E  BIT(7)
/** Read/execute allowed for any SPID, regardless of MPID0..7 */
#define RH850_MPU_ATTR_RG BIT(14)
/** Write allowed for any SPID, regardless of MPID0..7 */
#define RH850_MPU_ATTR_WG BIT(15)
/** @} */

/**
 * Every access must pass both the mode permission check and the SPID
 * check. Without RH850_MPU_SPID_ACCESS_CONTROL every region grants
 * access to any SPID (RG and WG set). With it, regions grant only the
 * configured SPIDs via MPID mask.
 */
#define RH850_MPU_ATTR_ANY_SPID (RH850_MPU_ATTR_RG | RH850_MPU_ATTR_WG)

/**
 * @name Common region attributes
 *
 * Supervisor-only permissions: no region grants user access.
 * @{
 */
/** Code flash: read + execute, no write */
#define RH850_MPU_REGION_FLASH_ATTR \
	(RH850_MPU_ATTR_SR | RH850_MPU_ATTR_SX | RH850_MPU_ATTR_ANY_SPID)
/** Data: read + write, no execute */
#define RH850_MPU_REGION_RAM_ATTR \
	(RH850_MPU_ATTR_SR | RH850_MPU_ATTR_SW | RH850_MPU_ATTR_ANY_SPID)
/** Peripheral registers: read + write, never execute */
#define RH850_MPU_REGION_IO_ATTR \
	(RH850_MPU_ATTR_SR | RH850_MPU_ATTR_SW | RH850_MPU_ATTR_ANY_SPID)
/** @} */

/**
 * @brief One fixed SoC MPU region.
 *
 * Address model: half-open range [base, base + size).
 * - @p base and @p size must be multiples of
 *   CONFIG_RH850_MPU_REGION_MIN_ALIGN_AND_SIZE (4 bytes).
 * - @p size must not be zero.
 * - A region may end at the top of the address space (e.g. base
 *   0xFF000000, size 0x01000000).
 *
 * The hardware slot is assigned by the driver, in table order. The region
 * enable bit is added by the driver.
 */
struct rh850_mpu_region {
	/** Region name (log only) */
	const char *name;
	/** Region start address */
	uint32_t base;
	/** Region size in bytes */
	uint32_t size;
	/** Access attributes, OR of RH850_MPU_ATTR_* */
	uint32_t attr;
};

/** Helper to define one entry of the fixed SoC region table. */
#define RH850_MPU_REGION_ENTRY(_name, _base, _size, _attr) \
	{ .name = (_name), .base = (_base), .size = (_size), .attr = (_attr) }

/** @brief Fixed SoC MPU configuration. */
struct rh850_mpu_config {
	/** Number of entries in @p mpu_regions */
	uint32_t num_regions;
	/** Fixed region table */
	const struct rh850_mpu_region *mpu_regions;
};

/**
 * @brief Fixed SoC MPU configuration, programmed by z_rh850_mpu_init().
 *
 * Provided by arch/rh850/core/mpu/mpu_regions.c, common to every U2x.
 *
 * There is no background region: every address range accessed by the
 * kernel (code, data, stacks, peripherals) must be covered by this table.
 */
extern const struct rh850_mpu_config rh850_mpu_soc_config;

/**
 * @brief Program every boot-time region and enable the MPU (MPM.SVP = 1).
 *
 * Programs the fixed SoC regions and, with
 * CONFIG_MEM_ATTR, the zephyr,memory-attr DT regions carrying RH850 bits in
 * a single R_BSP_MPUEnable() call, so that every region exists the instant
 * supervisor access restriction is turned on.
 *
 * Call once on PE0, interrupts disabled, after .bss/.data initialization
 * and before z_cstart().
 *
 * @retval 0       Success, MPU enabled.
 * @retval -EINVAL Invalid configuration, MPU left disabled.
 */
int z_rh850_mpu_init(void);

#if defined(CONFIG_SMP)
/**
 * @brief Load the boot table built by z_rh850_mpu_init() into a secondary PE.
 *
 * Call on the secondary PE itself, before it is marked online.
 *
 * @param cpu_num Logical CPU number of the running PE.
 *
 * @retval 0       Success, MPU enabled.
 * @retval -EINVAL Failure, the PE must not run threads.
 */
int z_rh850_mpu_init_secondary(unsigned int cpu_num);
#endif /* CONFIG_SMP */

#if defined(CONFIG_MPU_STACK_GUARD)
struct k_thread;

/** System RAM bounds (devicetree chosen zephyr,sram). */
extern const uint32_t z_rh850_mpu_sram_start;
extern const uint32_t z_rh850_mpu_sram_size;

/** RAM pieces granted around the thread guard and the ISR guard. */
#define RH850_MPU_RAM_PIECES 3

/** Thread guard start, 0 if the guard is not inside zephyr,sram. */
uint32_t z_rh850_mpu_guard_start(const struct k_thread *thread);

/** ISR stack guard start, 0 if not inside zephyr,sram. */
uint32_t z_rh850_mpu_isr_guard_start(void);

/** True if @p addr is in the guard of @p thread or of the ISR stack. */
bool z_rh850_mpu_stack_guard_hit(const struct k_thread *thread, uint32_t addr);

/**
 * Split system RAM around the two guards. out[0] always starts at
 * sram_start (dynamic slot d0). A piece may have size 0.
 *
 * @return Number of pieces written (1..RH850_MPU_RAM_PIECES).
 */
uint8_t z_rh850_mpu_ram_pieces(const struct k_thread *thread,
			       struct rh850_mpu_region out[RH850_MPU_RAM_PIECES]);

/**
 * Load @p n RAM pieces into the dynamic slots, MPU kept enabled.
 * r[0] must start at sram_start (dynamic slot d0).
 *
 * @retval 0       Success.
 * @retval -EINVAL Invalid list.
 * @retval -ENOSPC @p n exceeds the dynamic area.
 */
int rh850_core_mpu_configure_dynamic_regions(const struct rh850_mpu_region *r, uint8_t n);

/** Compute and load the RAM pieces of @p thread (context-switch hook). */
void z_rh850_mpu_thread_switch(struct k_thread *thread);

/** Same for the current thread; called from switch.S on the interrupt stack. */
void z_rh850_mpu_switch_current(void);

#if defined(CONFIG_SMP)
/** Record the interrupt stack of logical CPU @p cpu_num for the running PE. */
void z_rh850_mpu_irq_stack_set(unsigned int cpu_num);
#endif /* CONFIG_SMP */
#endif /* CONFIG_MPU_STACK_GUARD */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_ARCH_RH850_INCLUDE_MPU_RH850_MPU_H_ */
