/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_MODULES_LVGL_DAVE2D_RZA2M_H_
#define ZEPHYR_MODULES_LVGL_DAVE2D_RZA2M_H_

/* Preserve Zephyr's BIT definition across the vendor SDK header. */
#pragma push_macro("BIT")
#undef BIT
#include <dave_driver.h>
#pragma pop_macro("BIT")

#define LV_DAVE2D_D1_NEON_FILL_MAX_PIXELS       65536U
#define LV_DAVE2D_D1_NEON_ALPHA_FILL_MAX_PIXELS 32768U

#endif /* ZEPHYR_MODULES_LVGL_DAVE2D_RZA2M_H_ */
