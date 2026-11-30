/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @ingroup error_controller_interface
 * @brief Error reactions for the devicetree errctls property.
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_ERROR_CONTROLLER_ERROR_CONTROLLER_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_ERROR_CONTROLLER_ERROR_CONTROLLER_H_

/**
 * @addtogroup error_controller_interface
 * @{
 */

/**
 * @name Error reactions
 *
 * Supported actions and combinations are device-specific.
 * @{
 */

/** No reaction. */
#define ERROR_CONTROLLER_ACTION_NONE            0U
/** Raise an interrupt. */
#define ERROR_CONTROLLER_ACTION_INTERRUPT       (1U << 0)
/** Trigger a reset. */
#define ERROR_CONTROLLER_ACTION_RESET           (1U << 1)
/** Assert an external error signal. */
#define ERROR_CONTROLLER_ACTION_EXTERNAL_SIGNAL (1U << 2)

/** @} */

/** @} */

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_ERROR_CONTROLLER_ERROR_CONTROLLER_H_ */
