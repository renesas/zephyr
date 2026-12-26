/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Fixed SoC MPU region table for RH850, common to every U2x
 *
 * RH850 counterpart of arch/arm/core/mpu/arm_mpu_regions.c.
 *
 * Addresses of code flash and RAM come from the devicetree chosen nodes,
 * so the table follows the selected device and board without edits.
 *
 * Only the zephyr,flash bank is mapped. Another code flash bank (flash1 of
 * the r7f702302 devices) is granted by a zephyr,memory-attr node: its
 * address depends on the mapping mode selected by OPBT12.MAPMODE (Single
 * Map 0x00400000, Double Map invalid area 0x02000000).
 *
 * The MPU is enabled with supervisor access restriction (MPM.SVP = 1) and
 * there is no background region: every range used by the kernel must be
 * listed here, including peripheral registers.
 */

#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>

#include <mpu/rh850_mpu.h>

#if !DT_HAS_CHOSEN(zephyr_flash)
#error "RH850 MPU: devicetree chosen node 'zephyr,flash' is required"
#endif

#if !DT_HAS_CHOSEN(zephyr_sram)
#error "RH850 MPU: devicetree chosen node 'zephyr,sram' is required"
#endif

/*
 * Peripheral register area, from the "peripherals" node of the part-number
 * dtsi. Its end is SoC specific: the reserved area above the last peripheral
 * is not mapped. RAM and this window do not touch, so no LD.DW/ST.DW can
 * span two regions.
 */
#if !DT_NODE_EXISTS(DT_NODELABEL(peripherals))
#error "RH850 MPU: devicetree node label 'peripherals' is required"
#endif

#define RH850_MPU_IO_NODE DT_NODELABEL(peripherals)

static const struct rh850_mpu_region mpu_regions[] = {
	/* Region 0: code flash, read + execute */
	RH850_MPU_REGION_ENTRY("flash",
			       DT_REG_ADDR(DT_CHOSEN(zephyr_flash)),
			       DT_REG_SIZE(DT_CHOSEN(zephyr_flash)),
			       RH850_MPU_REGION_FLASH_ATTR),

#if !defined(CONFIG_MPU_STACK_GUARD)
	/*
	 * Region 1: system RAM (data, bss, stacks, heap), read + write.
	 * With CONFIG_MPU_STACK_GUARD, RAM is granted by dynamic regions split
	 * around the stack guards instead (OR policy, rh850_core_mpu.c).
	 */
	RH850_MPU_REGION_ENTRY("sram",
			       DT_REG_ADDR(DT_CHOSEN(zephyr_sram)),
			       DT_REG_SIZE(DT_CHOSEN(zephyr_sram)),
			       RH850_MPU_REGION_RAM_ATTR),
#endif /* !CONFIG_MPU_STACK_GUARD */

	/* Region 2: peripheral registers, read + write, never execute */
	RH850_MPU_REGION_ENTRY("peripherals",
			       DT_REG_ADDR(RH850_MPU_IO_NODE),
			       DT_REG_SIZE(RH850_MPU_IO_NODE),
			       RH850_MPU_REGION_IO_ATTR),
};

const struct rh850_mpu_config rh850_mpu_soc_config = {
	.num_regions = ARRAY_SIZE(mpu_regions),
	.mpu_regions = mpu_regions,
};
