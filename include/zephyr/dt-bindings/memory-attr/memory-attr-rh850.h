/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief RH850 memory attribute DT binding definitions.
 * @ingroup dt_binding_mem_attr_rh850
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_MEMORY_ATTR_MEMORY_ATTR_RH850_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_MEMORY_ATTR_MEMORY_ATTR_RH850_H_

#include <zephyr/sys/util_macro.h>
#include <zephyr/dt-bindings/memory-attr/memory-attr.h>

/**
 * @defgroup dt_binding_mem_attr_rh850 RH850 memory attributes
 * @ingroup dt_memory_attr_architecture
 *
 * With @c CONFIG_RH850_MPU and @c CONFIG_MEM_ATTR, every status @c okay node
 * whose @c zephyr,memory-attr value carries RH850 bits becomes one static
 * MPU region, programmed at boot by z_rh850_mpu_init(). Nodes without RH850
 * bits (e.g. generic attributes only), or with arch bits other than the
 * ATTR_MPU_* permission bits, are ignored and use no MPU slot.
 *
 * The ATTR_MPU_* values are the MPAT permission bit positions 0-5
 * (UR, UW, UX, SR, SW, SX), placed in the architecture-specific field by
 * DT_MEM_RH850().
 *
 * The RH850 MPU is OR-based: a region can only add permissions to the
 * regions it overlaps, never remove them. The MPU driver skips, with an error
 * log and no MPU slot, a region that:
 * - grants write (SW, UW) over @c zephyr,flash;
 * - grants execute (SX, UX) over @c zephyr,sram;
 * - with @c CONFIG_MPU_STACK_GUARD, grants any access over @c zephyr,sram,
 *   because the stack guards are areas that no region grants.
 *
 * The MPU driver stops the boot, before the MPU is enabled, for a region that
 * has a base or size that is not a multiple of 4 bytes, a size of 0 or a last
 * byte past 0xFFFFFFFF, or that finds no free MPU slot.
 *
 * Not checked by the driver: a region must not be adjacent to another region
 * of the same memory, because a double-word access spanning the boundary of
 * two regions raises MDP.
 *
 * The names follow the ARM binding (memory-attr-arm.h); a devicetree
 * includes the binding of one architecture only.
 * @{
 */

/** @cond INTERNAL_HIDDEN */
/*
 * Same value as DT_MEM_ARCH_ATTR_MASK (0xFFF00000), written without
 * GENMASK(31, 20): its (1UL << 31) << 1U overflows 32 bits and IAR reports
 * Pe061, an error under warnings as errors.
 */
#define DT_MEM_RH850_MASK	(0xFFFU << DT_MEM_ARCH_ATTR_SHIFT)
/** @endcond */

/**
 * @brief Place RH850 MPU permission bits in a <tt>zephyr,memory-attr</tt> value.
 *
 * @param x OR of ATTR_MPU_* values.
 */
#define DT_MEM_RH850(x)		((x) << DT_MEM_ARCH_ATTR_SHIFT)

/**
 * @brief Extract RH850-specific bits from a full <tt>zephyr,memory-attr</tt> value.
 *
 * The result is still shifted by DT_MEM_ARCH_ATTR_SHIFT.
 *
 * @param x Value to extract RH850-specific memory attribute bits from.
 *
 * @return RH850-specific memory attribute bits.
 */
#define DT_MEM_RH850_GET(x)	((x) & DT_MEM_RH850_MASK)

/** User mode read. */
#define ATTR_MPU_UR		BIT(0)
/** User mode write. */
#define ATTR_MPU_UW		BIT(1)
/** User mode execute. */
#define ATTR_MPU_UX		BIT(2)
/** Supervisor mode read. */
#define ATTR_MPU_SR		BIT(3)
/** Supervisor mode write. */
#define ATTR_MPU_SW		BIT(4)
/** Supervisor mode execute. */
#define ATTR_MPU_SX		BIT(5)

/** Code: supervisor read + execute. */
#define ATTR_MPU_FLASH		(ATTR_MPU_SR | ATTR_MPU_SX)
/** Data: supervisor read + write, no execute. */
#define ATTR_MPU_RAM		(ATTR_MPU_SR | ATTR_MPU_SW)
/** Peripheral registers: supervisor read + write, no execute. */
#define ATTR_MPU_IO		(ATTR_MPU_SR | ATTR_MPU_SW)

/** Unknown or unsupported RH850 memory attributes. */
#define DT_MEM_RH850_UNKNOWN	DT_MEM_ARCH_ATTR_UNKNOWN

/** @} */

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_MEMORY_ATTR_MEMORY_ATTR_RH850_H_ */
