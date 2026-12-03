/*
 * Copyright (c) 2018-2020 Jan Van Winkel <jan.van_winkel@dxplore.eu>
 * Copyright (c) 2020 Teslabs Engineering S.L.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_MODULES_LVGL_LV_CONF_H_
#define ZEPHYR_MODULES_LVGL_LV_CONF_H_

#include <zephyr/sys/__assert.h>
#include <zephyr/toolchain.h>
#include <string.h>
#include <stdint.h>

#ifdef CONFIG_LV_Z_RZA2M_DRAW_DAVE2D
#define LV_DAVE2D_PLATFORM_INCLUDE "lvgl_dave2d_rza2m.h"
#define LV_DAVE2D_USE_D1_ALLOC     1
#define LV_DAVE2D_USE_D1_SYNC      1
#define LV_DAVE2D_D1_BATCH_TASKS   CONFIG_LV_Z_RZA2M_DAVE2D_BATCH_TASKS
#define LV_DAVE2D_D1_LABEL         IS_ENABLED(CONFIG_LV_Z_RZA2M_DAVE2D_LABEL)
#endif

#if defined(CONFIG_LV_Z_LABEL_LINE_CACHE)
#define LV_DRAW_LABEL_LINE_CACHE_SIZE 4
#endif

/* Memory manager settings */

#define LV_USE_STDLIB_MALLOC  LV_STDLIB_CUSTOM
#define LV_USE_STDLIB_STRING  LV_STDLIB_CLIB
#define LV_USE_STDLIB_SPRINTF LV_STDLIB_CLIB

#if defined(CONFIG_LV_Z_MEM_POOL_HEAP_LIB_C)
#define LV_STDLIB_INCLUDE "stdlib.h"
#define lv_malloc_core    malloc
#define lv_realloc_core   realloc
#define lv_free_core      free
#else
#define LV_STDLIB_INCLUDE "lvgl_mem.h"
#define lv_malloc_core    lvgl_malloc
#define lv_realloc_core   lvgl_realloc
#define lv_free_core      lvgl_free
#endif

#define LV_ASSERT_HANDLER __ASSERT_NO_MSG(false);

/* Kconfig based settings */
#include "lvgl_zephyr_kconfig.h"

/*
 * Needed because of a workaround for a GCC bug,
 * see https://github.com/lvgl/lvgl/issues/3078
 */
#define LV_CONF_SUPPRESS_DEFINE_CHECK 1

#endif /* ZEPHYR_MODULES_LVGL_LV_CONF_H_ */
