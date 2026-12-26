/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_RH850_STRUCTS_H_
#define ZEPHYR_INCLUDE_RH850_STRUCTS_H_

#include <zephyr/types.h>

#if defined(CONFIG_CPU_G4MH) || defined(CONFIG_CPU_G4KH)
/* Per CPU architecture specifics */
struct _cpu_arch {
	int8_t exc_depth;
#if defined(CONFIG_SMP)
	uint32_t peid;
	bool online;
#endif
#if defined(CONFIG_MPU_STACK_GUARD)
	/* Dynamic MPU slots enabled by the previous apply on this CPU, d0 included. */
	uint8_t mpu_dyn_used;
	/* Set while this CPU rewrites its dynamic MPU slots. */
	volatile uint32_t mpu_apply_busy;
#endif
};

#else

/* Default definitions when no architecture specific definitions exist. */

/* Per CPU architecture specifics (empty) */
struct _cpu_arch {
#ifdef __cplusplus
	/* This struct will have a size 0 in C which is not allowed in C++ (it'll have a size 1). To
	 * prevent this, we add a 1 byte dummy variable.
	 */
	uint8_t dummy;
#endif
};

#endif

#endif /* ZEPHYR_INCLUDE_RH850_STRUCTS_H_ */
