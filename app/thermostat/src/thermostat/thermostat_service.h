/*
 * SPDX-License-Identifier: MIT
 */
#ifndef THERMOSTAT_SERVICE_H
#define THERMOSTAT_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#include "thermostat_model.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef THERMOSTAT_CTRL_STACK_SIZE
#define THERMOSTAT_CTRL_STACK_SIZE 4096
#endif

#ifndef THERMOSTAT_CTRL_PERIOD_MS
#define THERMOSTAT_CTRL_PERIOD_MS 1000
#endif

#ifndef THERMOSTAT_CMD_QUEUE_LEN
#define THERMOSTAT_CMD_QUEUE_LEN 16
#endif

#ifndef THERMOSTAT_DEFAULT_SIM_SPEED
#define THERMOSTAT_DEFAULT_SIM_SPEED 10
#endif

typedef enum {
	TSTAT_CMD_SET_MODE = 0,
	TSTAT_CMD_SET_FAN,
	TSTAT_CMD_SET_SETPOINT,
	TSTAT_CMD_SHIFT_SETPOINTS,
	TSTAT_CMD_RESUME_SCHEDULE,
	TSTAT_CMD_SET_COMFORT,
	TSTAT_CMD_SET_SENSOR_PART,
	TSTAT_CMD_SET_SIM_SPEED,
} tstat_cmd_id_t;

typedef struct {
	tstat_cmd_id_t id;
	uint8_t a;
	int16_t v1;
	int16_t v2;
} tstat_cmd_t;

typedef struct {
	tstat_model_t model;
	uint16_t sim_speed;
	uint32_t seq;
} tstat_snapshot_t;

bool thermostat_service_start(void);
bool thermostat_service_send(const tstat_cmd_t *cmd);
bool thermostat_service_get_snapshot(tstat_snapshot_t *out, uint32_t *last_seq);
const char *thermostat_service_rtos_version(void);

#ifdef __cplusplus
}
#endif

#endif
