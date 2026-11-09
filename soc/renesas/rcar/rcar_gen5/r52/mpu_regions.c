/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/devicetree.h>
#include <zephyr/arch/arm/mpu/arm_mpu.h>
#include <zephyr/linker/linker-defs.h>

#define DEVICE_0_REGION_START 0x18800000U
#define DEVICE_0_REGION_END   0x38000000U
#define DEVICE_1_REGION_START 0xC0000000U
#define DEVICE_1_REGION_END   0xFFFFFFC0U

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(ethuram))
#define ETHURAM_NODE DT_NODELABEL(ethuram)

BUILD_ASSERT(!DT_SAME_NODE(ETHURAM_NODE, DT_CHOSEN(zephyr_sram)),
	     "Ethernet URAM cannot be located in Zephyr system RAM.");
BUILD_ASSERT((DT_REG_ADDR(ETHURAM_NODE) % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) == 0 &&
		     (DT_REG_SIZE(ETHURAM_NODE) % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) == 0,
	     "ETHURAM base and size must be MPU-region aligned");
#endif /* ethuram enabled */

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(osal_mmngr_00))
#define OSAL_MMNGR_00_NODE DT_NODELABEL(osal_mmngr_00)

BUILD_ASSERT(!DT_SAME_NODE(OSAL_MMNGR_00_NODE, DT_CHOSEN(zephyr_sram)),
	     "OSAL_MMNGR_00 cannot be located in Zephyr system RAM.");
BUILD_ASSERT((DT_REG_ADDR(OSAL_MMNGR_00_NODE) % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) == 0 &&
		     (DT_REG_SIZE(OSAL_MMNGR_00_NODE) % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) ==
			     0,
	     "OSAL_MMNGR_00 base and size must be MPU-region aligned");
#endif /* osal_mmngr_00 enabled */

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(osal_mmngr_01))
#define OSAL_MMNGR_01_NODE DT_NODELABEL(osal_mmngr_01)

BUILD_ASSERT(!DT_SAME_NODE(OSAL_MMNGR_01_NODE, DT_CHOSEN(zephyr_sram)),
	     "OSAL_MMNGR_01 cannot be located in Zephyr system RAM.");
BUILD_ASSERT((DT_REG_ADDR(OSAL_MMNGR_01_NODE) % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) == 0 &&
		     (DT_REG_SIZE(OSAL_MMNGR_01_NODE) % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) ==
			     0,
	     "OSAL_MMNGR_01 base and size must be MPU-region aligned");
#endif /* osal_mmngr_01 enabled */

BUILD_ASSERT(!DT_HAS_CHOSEN(zephyr_ipc_rsc_table) || DT_HAS_CHOSEN(zephyr_ipc_shm),
	     "zephyr,ipc_rsc_table requires zephyr,ipc_shm");

#if DT_HAS_CHOSEN(zephyr_ipc_shm)

#define IPC_SHM_NODE DT_CHOSEN(zephyr_ipc_shm)

#define IPC_SHM_REGION_START DT_REG_ADDR(IPC_SHM_NODE)
#define IPC_SHM_REGION_END   (DT_REG_ADDR(IPC_SHM_NODE) + DT_REG_SIZE(IPC_SHM_NODE))

BUILD_ASSERT((IPC_SHM_REGION_START % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) == 0 &&
		     (IPC_SHM_REGION_END % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) == 0,
	     "OpenAMP shared memory must be MPU-region aligned");

#if DT_HAS_CHOSEN(zephyr_ipc_rsc_table)
#define IPC_RSC_NODE DT_CHOSEN(zephyr_ipc_rsc_table)

#define IPC_RSC_REGION_START DT_REG_ADDR(IPC_RSC_NODE)
#define IPC_RSC_REGION_END   (DT_REG_ADDR(IPC_RSC_NODE) + DT_REG_SIZE(IPC_RSC_NODE))

BUILD_ASSERT((IPC_RSC_REGION_START % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) == 0 &&
		     (IPC_RSC_REGION_END % CONFIG_ARM_MPU_REGION_MIN_ALIGN_AND_SIZE) == 0,
	     "OpenAMP resource table must be MPU-region aligned");

#endif /* DT_HAS_CHOSEN(zephyr_ipc_rsc_table) */
#endif /* IPC share memory enabled */

static const struct arm_mpu_region mpu_regions[] = {
#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_itcm))
	/* Loaded by soc_reset_hook() before the MPU is enabled: read-only */
	MPU_REGION_ENTRY("ITCM", DT_REG_ADDR(DT_CHOSEN(zephyr_itcm)),
			 REGION_RAM_TEXT_ATTR(DT_REG_ADDR(DT_CHOSEN(zephyr_itcm)) +
					      DT_REG_SIZE(DT_CHOSEN(zephyr_itcm)))),
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_dtcm))
	MPU_REGION_ENTRY("DTCM", DT_REG_ADDR(DT_CHOSEN(zephyr_dtcm)),
			 REGION_RAM_ATTR(DT_REG_ADDR(DT_CHOSEN(zephyr_dtcm)) +
					 DT_REG_SIZE(DT_CHOSEN(zephyr_dtcm)))),
#endif

	MPU_REGION_ENTRY("SRAM_TEXT", (uintptr_t)__rom_region_start,
			 REGION_RAM_TEXT_ATTR((uintptr_t)__rodata_region_start)),

	MPU_REGION_ENTRY("SRAM_RODATA", (uintptr_t)__rodata_region_start,
			 REGION_RAM_RO_ATTR((uintptr_t)__rodata_region_end)),

	MPU_REGION_ENTRY("SRAM_DATA", (uintptr_t)__rom_region_end,
			 REGION_RAM_ATTR((uintptr_t)__kernel_ram_end)),

	MPU_REGION_ENTRY("DEVICE_0", DEVICE_0_REGION_START,
			 REGION_DEVICE_ATTR(DEVICE_0_REGION_END)),

	MPU_REGION_ENTRY("DEVICE_1", DEVICE_1_REGION_START,
			 REGION_DEVICE_ATTR(DEVICE_1_REGION_END)),

#if defined(ETHURAM_NODE)
	MPU_REGION_ENTRY("ETHURAM", DT_REG_ADDR(ETHURAM_NODE),
			 REGION_RAM_ATTR(DT_REG_ADDR(ETHURAM_NODE) + DT_REG_SIZE(ETHURAM_NODE))),
#endif

#if defined(OSAL_MMNGR_00_NODE)
	MPU_REGION_ENTRY("OSAL_MMNGR_00", DT_REG_ADDR(OSAL_MMNGR_00_NODE),
			 REGION_RAM_NOCACHE_ATTR(DT_REG_ADDR(OSAL_MMNGR_00_NODE) +
						 DT_REG_SIZE(OSAL_MMNGR_00_NODE))),
#endif

#if defined(OSAL_MMNGR_01_NODE)
	MPU_REGION_ENTRY("OSAL_MMNGR_01", DT_REG_ADDR(OSAL_MMNGR_01_NODE),
			 REGION_RAM_NOCACHE_ATTR(DT_REG_ADDR(OSAL_MMNGR_01_NODE) +
						 DT_REG_SIZE(OSAL_MMNGR_01_NODE))),
#endif

#if defined(IPC_RSC_NODE)
	MPU_REGION_ENTRY("OPENAMP_RSC_TABLE", IPC_RSC_REGION_START,
			 REGION_RAM_NOCACHE_ATTR(IPC_RSC_REGION_END)),
#endif

#if defined(IPC_SHM_NODE)
	MPU_REGION_ENTRY("OPENAMP_SHM", IPC_SHM_REGION_START,
			 REGION_RAM_NOCACHE_ATTR(IPC_SHM_REGION_END)),
#endif
};

const struct arm_mpu_config mpu_config = {
	.num_regions = ARRAY_SIZE(mpu_regions),
	.mpu_regions = mpu_regions,
};
