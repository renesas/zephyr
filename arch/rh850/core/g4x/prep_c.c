/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Full C support initialization
 *
 *
 * Initialization of full C support: zero the .bss and call z_cstart().
 *
 * Stack is available in this module, but not the global data/bss until their
 * initialization is performed.
 */

#include <zephyr/kernel.h>

#ifdef CONFIG_RH850_MPU
#include <mpu/rh850_mpu.h>
#endif

/**
 * @brief Prepare to and run C code
 *
 * This routine prepares for the execution of and runs C code.
 *
 * @return N/A
 */
FUNC_NORETURN void z_prep_c(void)
{
	arch_bss_zero();
	arch_data_copy();

#ifdef CONFIG_RH850_MPU
	/* Program the boot regions and enable the MPU before the kernel starts. */
	if (z_rh850_mpu_init() != 0) {
		/* MPU is mandatory once selected: never start unprotected. */
		for (;;) {
		}
	}
#endif /* CONFIG_RH850_MPU */

	z_cstart();

	CODE_UNREACHABLE;
}
