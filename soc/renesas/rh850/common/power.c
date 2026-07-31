/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/pm/pm.h>
#include <zephyr/pm/state.h>
#include <zephyr/sys/util.h>

#include "bsp_api.h"
#include "bsp_module_standby.h"

static void rh850_pm_enter_halt(void)
{
	R_BSP_McuStandbyModeSet(BSP_MCU_STANDBY_MODE_HALT);
}

void pm_state_set(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(substate_id);

	switch (state) {
	case PM_STATE_RUNTIME_IDLE:
	case PM_STATE_SUSPEND_TO_IDLE:
		rh850_pm_enter_halt();
		break;

	default:
		break;
	}
}

void pm_state_exit_post_ops(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(state);
	ARG_UNUSED(substate_id);
}
