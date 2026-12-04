/*
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/version.h>

#include "thermostat_hal.h"
#include "thermostat_service.h"

LOG_MODULE_REGISTER(thermostat_service, LOG_LEVEL_DBG);

K_MSGQ_DEFINE(s_cmd_queue, sizeof(tstat_cmd_t), THERMOSTAT_CMD_QUEUE_LEN, 4);
K_MUTEX_DEFINE(s_snapshot_mutex);
K_MUTEX_DEFINE(s_start_mutex);
K_THREAD_STACK_DEFINE(s_ctrl_stack, THERMOSTAT_CTRL_STACK_SIZE);

static struct k_thread s_ctrl_thread;
static tstat_model_t s_model;
static tstat_snapshot_t s_snapshot;
static uint16_t s_sim_speed = THERMOSTAT_DEFAULT_SIM_SPEED;
static uint32_t s_seq;
static atomic_t s_started;

static void publish_snapshot(void)
{
	int ret = k_mutex_lock(&s_snapshot_mutex, K_FOREVER);

	if (ret != 0) {
		LOG_ERR("snapshot lock failed (%d)", ret);
		return;
	}

	s_snapshot.model = s_model;
	s_snapshot.sim_speed = s_sim_speed;
	s_snapshot.seq = ++s_seq;
	ret = k_mutex_unlock(&s_snapshot_mutex);
	if (ret != 0) {
		LOG_ERR("snapshot unlock failed (%d)", ret);
	}
}

static void apply_command(const tstat_cmd_t *cmd)
{
	switch (cmd->id) {
	case TSTAT_CMD_SET_MODE:
		tstat_model_set_mode(&s_model, (tstat_mode_t)cmd->a);
		break;
	case TSTAT_CMD_SET_FAN:
		tstat_model_set_fan(&s_model, (tstat_fan_t)cmd->a);
		break;
	case TSTAT_CMD_SET_SETPOINT:
		tstat_model_set_hold_setpoint(&s_model, cmd->a, (tdeci_t)cmd->v1);
		break;
	case TSTAT_CMD_SHIFT_SETPOINTS:
		tstat_model_shift_hold(&s_model, (tdeci_t)cmd->v1);
		break;
	case TSTAT_CMD_RESUME_SCHEDULE:
		tstat_model_resume_schedule(&s_model);
		break;
	case TSTAT_CMD_SET_COMFORT:
		tstat_model_set_comfort(&s_model, (tstat_comfort_t)cmd->a,
					(tdeci_t)cmd->v1, (tdeci_t)cmd->v2);
		break;
	case TSTAT_CMD_SET_SENSOR_PART:
		tstat_model_set_sensor_participation(&s_model, cmd->a, cmd->v1 != 0);
		break;
	case TSTAT_CMD_SET_SIM_SPEED:
		if (cmd->v1 >= 1 && cmd->v1 <= 600) {
			s_sim_speed = (uint16_t)cmd->v1;
		}
		break;
	default:
		LOG_WRN("ignoring unknown thermostat command %d", cmd->id);
		break;
	}
}

static void control_tick(void)
{
	tdeci_t temperature;
	uint8_t humidity;

	if (thermostat_hal_read_sensor(&temperature, &humidity)) {
		tstat_model_inject_measurement(&s_model, temperature, humidity);
	}

	tstat_model_step(&s_model, s_sim_speed);
	thermostat_hal_write_outputs(s_model.out_w1, s_model.out_y1, s_model.out_g);
}

static void thermostat_ctrl_thread(void *arg1, void *arg2, void *arg3)
{
	int64_t next_tick = k_uptime_get() + THERMOSTAT_CTRL_PERIOD_MS;

	ARG_UNUSED(arg1);
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	thermostat_hal_init();

	while (true) {
		int64_t remaining = next_tick - k_uptime_get();
		k_timeout_t timeout = K_MSEC(remaining > 0 ? remaining : 0);
		tstat_cmd_t cmd;
		int ret = k_msgq_get(&s_cmd_queue, &cmd, timeout);

		if (ret == 0) {
			apply_command(&cmd);
			while (k_msgq_get(&s_cmd_queue, &cmd, K_NO_WAIT) == 0) {
				apply_command(&cmd);
			}
			publish_snapshot();
			continue;
		}
		if (ret != -EAGAIN && ret != -ENOMSG) {
			LOG_ERR("command queue read failed (%d)", ret);
			k_sleep(K_MSEC(THERMOSTAT_CTRL_PERIOD_MS));
			continue;
		}

		if (k_uptime_get() >= next_tick) {
			control_tick();
			publish_snapshot();
			next_tick += THERMOSTAT_CTRL_PERIOD_MS;
			if (k_uptime_get() >= next_tick + THERMOSTAT_CTRL_PERIOD_MS) {
				next_tick = k_uptime_get() + THERMOSTAT_CTRL_PERIOD_MS;
			}
		}
	}
}

bool thermostat_service_start(void)
{
	int ret = k_mutex_lock(&s_start_mutex, K_FOREVER);

	if (ret != 0) {
		LOG_ERR("service startup lock failed (%d)", ret);
		return false;
	}
	if (atomic_get(&s_started) != 0) {
		ret = k_mutex_unlock(&s_start_mutex);
		if (ret != 0) {
			LOG_ERR("service startup unlock failed (%d)", ret);
			return false;
		}
		return true;
	}

	tstat_model_init(&s_model);
	s_sim_speed = THERMOSTAT_DEFAULT_SIM_SPEED;
	s_seq = 0;
	memset(&s_snapshot, 0, sizeof(s_snapshot));
	publish_snapshot();
	k_thread_create(&s_ctrl_thread, s_ctrl_stack, K_THREAD_STACK_SIZEOF(s_ctrl_stack),
			thermostat_ctrl_thread, NULL, NULL, NULL,
			K_PRIO_PREEMPT(7), 0, K_NO_WAIT);
	atomic_set(&s_started, 1);
	ret = k_mutex_unlock(&s_start_mutex);
	if (ret != 0) {
		LOG_ERR("service startup unlock failed (%d)", ret);
		return false;
	}

	LOG_INF("thermostat model and Zephyr control thread started");
	return true;
}

bool thermostat_service_send(const tstat_cmd_t *cmd)
{
	int ret;

	if (cmd == NULL || atomic_get(&s_started) == 0) {
		LOG_ERR("thermostat command rejected: service is not ready");
		return false;
	}

	ret = k_msgq_put(&s_cmd_queue, cmd, K_NO_WAIT);
	if (ret != 0) {
		LOG_WRN("thermostat command queue full (%d)", ret);
		return false;
	}
	return true;
}

bool thermostat_service_get_snapshot(tstat_snapshot_t *out, uint32_t *last_seq)
{
	bool updated;
	int ret;

	if (out == NULL || last_seq == NULL || atomic_get(&s_started) == 0) {
		LOG_ERR("thermostat snapshot requested before service startup");
		return false;
	}

	ret = k_mutex_lock(&s_snapshot_mutex, K_FOREVER);
	if (ret != 0) {
		LOG_ERR("thermostat snapshot lock failed (%d)", ret);
		return false;
	}

	updated = s_snapshot.seq != *last_seq;
	if (updated) {
		*out = s_snapshot;
		*last_seq = s_snapshot.seq;
	}

	ret = k_mutex_unlock(&s_snapshot_mutex);
	if (ret != 0) {
		LOG_ERR("thermostat snapshot unlock failed (%d)", ret);
		return false;
	}
	return updated;
}

const char *thermostat_service_rtos_version(void)
{
	return KERNEL_VERSION_STRING;
}
