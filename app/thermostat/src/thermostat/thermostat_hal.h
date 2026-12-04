/*
 * SPDX-License-Identifier: MIT
 */
#ifndef THERMOSTAT_HAL_H
#define THERMOSTAT_HAL_H

#include <stdbool.h>
#include <stdint.h>

#include "thermostat_model.h"

#ifdef __cplusplus
extern "C" {
#endif

void thermostat_hal_init(void);
bool thermostat_hal_read_sensor(tdeci_t *temperature, uint8_t *humidity);
void thermostat_hal_write_outputs(bool heat, bool cool, bool fan);
void thermostat_hal_set_backlight(bool enabled);
/* Display scanout: true = dual frame buffer (Vsync flip), false = single.
 * set returns 0, or a negative errno if the mode is not available. */
int thermostat_hal_set_dual_buffer(bool dual);
bool thermostat_hal_get_dual_buffer(void);

#ifdef __cplusplus
}
#endif

#endif
