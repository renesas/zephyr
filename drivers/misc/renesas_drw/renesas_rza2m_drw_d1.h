/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_MISC_RENESAS_RZA2M_DRW_D1_H_
#define ZEPHYR_DRIVERS_MISC_RENESAS_RZA2M_DRW_D1_H_

#include <zephyr/device.h>

int rza2m_drw_d1_init(const struct device *dev, uintptr_t base, void (*irq_control)(bool enable));
void rza2m_drw_d1_isr(const void *arg);

#endif
