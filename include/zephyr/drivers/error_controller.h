/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Public API for error controller drivers.
 * @ingroup error_controller_interface
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_ERROR_CONTROLLER_H_
#define ZEPHYR_INCLUDE_DRIVERS_ERROR_CONTROLLER_H_

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/dt-bindings/error_controller/error_controller.h>
#include <zephyr/sys/slist.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup error_controller_interface Error Controller
 * @ingroup io_interfaces
 * @since 4.5
 * @version 0.1.0
 * @{
 */

/** Controller-specific error source identifier. */
typedef uint32_t error_controller_source_t;

/** Bitmask of error reactions (ERROR_CONTROLLER_ACTION_*). */
typedef uint32_t error_controller_action_t;

/**
 * @brief Error source information specified in devicetree.
 *
 * @see ERROR_CONTROLLER_DT_SPEC_GET_BY_IDX
 * @see ERROR_CONTROLLER_DT_SPEC_GET
 */
struct error_controller_dt_spec {
	/** Error controller device. */
	const struct device *dev;
	/** Controller-specific error source. */
	error_controller_source_t source;
	/** Reactions of the source (ERROR_CONTROLLER_ACTION_*). */
	error_controller_action_t actions;
};

/**
 * @brief Static initializer for a struct error_controller_dt_spec.
 *
 * The specifier must have an @c id cell. Without an @c action cell, the
 * actions are ERROR_CONTROLLER_ACTION_NONE.
 *
 * Example devicetree fragment:
 *
 * @code{.dts}
 *     n: node {
 *             errctls = <&errctl0 10 ERROR_CONTROLLER_ACTION_INTERRUPT>,
 *                       <&errctl1 20 ERROR_CONTROLLER_ACTION_RESET>;
 *     };
 * @endcode
 *
 * Example usage:
 *
 * @code{.c}
 *     const struct error_controller_dt_spec spec =
 *             ERROR_CONTROLLER_DT_SPEC_GET_BY_IDX(DT_NODELABEL(n), errctls, 1);
 *
 *     // Initializes 'spec' to:
 *     // {
 *     //         .dev = DEVICE_DT_GET(DT_NODELABEL(errctl1)),
 *     //         .source = 20,
 *     //         .actions = ERROR_CONTROLLER_ACTION_RESET,
 *     // }
 * @endcode
 *
 * The device must still be checked for readiness, for example with
 * device_is_ready().
 *
 * @param node_id Devicetree node identifier.
 * @param prop Lowercase-and-underscores property name.
 * @param idx Logical index into @p prop.
 *
 * @return Static initializer for a struct error_controller_dt_spec.
 */
#define ERROR_CONTROLLER_DT_SPEC_GET_BY_IDX(node_id, prop, idx)                                    \
	{                                                                                          \
		.dev = DEVICE_DT_GET(DT_PHANDLE_BY_IDX(node_id, prop, idx)),                       \
		.source = DT_PHA_BY_IDX(node_id, prop, idx, id),                                   \
		.actions = DT_PHA_BY_IDX_OR(node_id, prop, idx, action,                            \
					    ERROR_CONTROLLER_ACTION_NONE),                         \
	}

/**
 * @brief Equivalent to ERROR_CONTROLLER_DT_SPEC_GET_BY_IDX(node_id, prop, 0).
 *
 * @param node_id Devicetree node identifier.
 * @param prop Lowercase-and-underscores property name.
 *
 * @return Static initializer for a struct error_controller_dt_spec.
 *
 * @see ERROR_CONTROLLER_DT_SPEC_GET_BY_IDX
 */
#define ERROR_CONTROLLER_DT_SPEC_GET(node_id, prop)                                                \
	ERROR_CONTROLLER_DT_SPEC_GET_BY_IDX(node_id, prop, 0)

/**
 * @brief Reaction configuration for one error source.
 *
 * @note The action mask does not control source detection. In particular,
 *       ERROR_CONTROLLER_ACTION_NONE does not disable detection.
 */
struct error_controller_source_cfg {
	/** Bitwise OR of ERROR_CONTROLLER_ACTION_* values. */
	error_controller_action_t actions;
};

struct error_controller_callback;

/**
 * @brief Error notification callback.
 *
 * May be called in interrupt context, so it must not block.
 *
 * The driver clears the error status after the handler returns; the handler
 * must not clear it. Errors of the same source that occur before the clear are
 * not reported separately.
 *
 * If the error persists, the handler may be called again immediately. To avoid
 * an interrupt storm, remove the cause of the error or disable the interrupt
 * reaction with error_controller_configure().
 *
 * @param dev Error controller device.
 * @param callback Registered callback for the reported source.
 */
typedef void (*error_controller_callback_handler_t)(
	const struct device *dev,
	struct error_controller_callback *callback);

/**
 * @brief Callback registration for one error source.
 *
 * The callback object must remain valid while registered. See
 * error_controller_manage_callback() for when it may be unregistered.
 */
struct error_controller_callback {
	/** List node reserved for the driver, must not be modified by the user. */
	sys_snode_t node;
	/** Function called when the source reports an error, must not be NULL. */
	error_controller_callback_handler_t handler;
	/** Controller-specific error source that triggers the handler. */
	error_controller_source_t source;
};

/**
 * @brief Initialize a callback prior to registration.
 *
 * @param[out] callback Callback to initialize.
 * @param handler Function to call when the source reports an error, must not be NULL.
 * @param source Controller-specific error source that triggers the handler.
 */
static inline void error_controller_init_callback(
	struct error_controller_callback *callback,
	error_controller_callback_handler_t handler,
	error_controller_source_t source)
{
	callback->handler = handler;
	callback->source = source;
}

/**
 * @def_driverbackendgroup{Error Controller,error_controller_interface}
 * @{
 */

/**
 * @brief Configure reactions for one source.
 * See error_controller_configure() for argument description.
 */
typedef int (*error_controller_api_configure_t)(const struct device *dev,
						error_controller_source_t source,
						const struct error_controller_source_cfg *cfg);

/**
 * @brief Read the error status of one source.
 * See error_controller_status_get() for argument description.
 */
typedef int (*error_controller_api_status_get_t)(const struct device *dev,
						 error_controller_source_t source, bool *active);

/**
 * @brief Clear the error status of one source.
 * See error_controller_status_clear() for argument description.
 */
typedef int (*error_controller_api_status_clear_t)(const struct device *dev,
						   error_controller_source_t source);

/**
 * @brief Register or unregister a callback.
 * See error_controller_manage_callback() for argument description.
 */
typedef int (*error_controller_api_manage_callback_t)(const struct device *dev,
						      struct error_controller_callback *callback,
						      bool set);

/**
 * @brief Enable or disable detection of one source.
 * See error_controller_source_enable() for argument description.
 */
typedef int (*error_controller_api_source_enable_t)(const struct device *dev,
						    error_controller_source_t source, bool enable);

/**
 * @brief Inject a software-generated error.
 * See error_controller_trigger_software_error() for argument description.
 */
typedef int (*error_controller_api_trigger_software_error_t)(const struct device *dev,
							     error_controller_source_t source);

/**
 * @driver_ops{Error Controller}
 */
__subsystem struct error_controller_driver_api {
	/**
	 * @driver_ops_mandatory @copybrief error_controller_configure
	 */
	error_controller_api_configure_t configure;
	/**
	 * @driver_ops_mandatory @copybrief error_controller_status_get
	 */
	error_controller_api_status_get_t status_get;
	/**
	 * @driver_ops_mandatory @copybrief error_controller_status_clear
	 */
	error_controller_api_status_clear_t status_clear;
	/**
	 * @driver_ops_optional @copybrief error_controller_manage_callback
	 */
	error_controller_api_manage_callback_t manage_callback;
	/**
	 * @driver_ops_optional @copybrief error_controller_source_enable
	 */
	error_controller_api_source_enable_t source_enable;
	/**
	 * @driver_ops_optional @copybrief error_controller_trigger_software_error
	 */
	error_controller_api_trigger_software_error_t trigger_software_error;
};

/**
 * @}
 */

/**
 * @brief Configure reactions for one source without changing detection.
 *
 * The actions in @p cfg replace all reactions configured before. Actions can
 * be combined, but the supported actions and combinations are
 * controller-specific. ERROR_CONTROLLER_ACTION_NONE removes all reactions.
 *
 * Before enabling ERROR_CONTROLLER_ACTION_INTERRUPT, register a callback with
 * error_controller_manage_callback(). If the error status is already set, the
 * interrupt is raised as soon as this reaction is enabled.
 *
 * @param dev Error controller device.
 * @param source Controller-specific error source.
 * @param cfg Reaction configuration.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid source, NULL @p cfg or unknown action bits.
 * @retval -ENOTSUP Requested reaction or combination is unsupported.
 * @retval -EIO Controller access failed.
 */
__syscall int error_controller_configure(const struct device *dev,
					 error_controller_source_t source,
					 const struct error_controller_source_cfg *cfg);

static inline int z_impl_error_controller_configure(
	const struct device *dev,
	error_controller_source_t source,
	const struct error_controller_source_cfg *cfg)
{
	const struct error_controller_driver_api *api =
		DEVICE_API_GET(error_controller, dev);

	return api->configure(dev, source, cfg);
}

/**
 * @brief Read the pending/latched error status of a source.
 *
 * @param dev Error controller device.
 * @param source Controller-specific error source.
 * @param[out] active Set to true if the controller reports an error for @p source.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid source or NULL @p active.
 * @retval -EIO Controller access failed.
 */
__syscall int error_controller_status_get(const struct device *dev,
					  error_controller_source_t source, bool *active);

static inline int z_impl_error_controller_status_get(
	const struct device *dev,
	error_controller_source_t source,
	bool *active)
{
	const struct error_controller_driver_api *api =
		DEVICE_API_GET(error_controller, dev);

	return api->status_get(dev, source, active);
}

/**
 * @brief Clear the recorded error status of one source.
 *
 * Clearing status does not necessarily remove the underlying fault.
 *
 * @param dev Error controller device.
 * @param source Controller-specific error source.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid source.
 * @retval -EIO Controller access failed.
 */
__syscall int error_controller_status_clear(const struct device *dev,
					    error_controller_source_t source);

static inline int z_impl_error_controller_status_clear(
	const struct device *dev,
	error_controller_source_t source)
{
	const struct error_controller_driver_api *api =
		DEVICE_API_GET(error_controller, dev);

	return api->status_clear(dev, source);
}

/**
 * @brief Enable or disable detection of one source.
 *
 * While detection is disabled, errors of the source are not latched and cause
 * no reaction. The configured reactions are kept. The initial detection state
 * is controller-specific.
 *
 * @param dev Error controller device.
 * @param source Controller-specific error source.
 * @param enable True to enable detection, false to disable it.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid source.
 * @retval -EIO Controller access failed.
 * @retval -ENOSYS Operation not implemented by the driver.
 */
__syscall int error_controller_source_enable(const struct device *dev,
					     error_controller_source_t source, bool enable);

static inline int z_impl_error_controller_source_enable(
	const struct device *dev,
	error_controller_source_t source,
	bool enable)
{
	const struct error_controller_driver_api *api =
		DEVICE_API_GET(error_controller, dev);

	if (api->source_enable == NULL) {
		return -ENOSYS;
	}

	return api->source_enable(dev, source, enable);
}

/**
 * @brief Register or unregister a callback for its configured source.
 *
 * Each source accepts a single callback. This does not change the source
 * detection or interrupt reaction.
 *
 * If a source raises an interrupt while it has no callback, the driver disables
 * its interrupt reaction and leaves its error status set. To enable the
 * reaction again, register a callback and call error_controller_configure().
 *
 * A handler may unregister its own callback. When unregistering from another
 * CPU or a higher priority interrupt, the handler may still run after this
 * function returns, so @p callback must remain valid until it has finished.
 *
 * @param dev Error controller device.
 * @param callback Callback initialized with error_controller_init_callback().
 * @param set True to register, false to unregister.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid source, NULL @p callback or handler, or @p callback
 *                 not registered when @p set is false.
 * @retval -EBUSY Another callback is already registered for the source.
 * @retval -ENOSYS Operation not implemented by the driver.
 */
static inline int error_controller_manage_callback(
	const struct device *dev,
	struct error_controller_callback *callback,
	bool set)
{
	const struct error_controller_driver_api *api =
		DEVICE_API_GET(error_controller, dev);

	if (api->manage_callback == NULL) {
		return -ENOSYS;
	}

	return api->manage_callback(dev, callback, set);
}

/**
 * @brief Inject a software-generated error for testing.
 *
 * @param dev Error controller device.
 * @param source Controller-specific error source.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid source.
 * @retval -EBUSY Another active software error prevents the injection.
 * @retval -EIO Controller access failed.
 * @retval -ENOSYS Operation not implemented by the driver.
 */
__syscall int error_controller_trigger_software_error(const struct device *dev,
						      error_controller_source_t source);

static inline int z_impl_error_controller_trigger_software_error(
	const struct device *dev,
	error_controller_source_t source)
{
	const struct error_controller_driver_api *api =
		DEVICE_API_GET(error_controller, dev);

	if (api->trigger_software_error == NULL) {
		return -ENOSYS;
	}

	return api->trigger_software_error(dev, source);
}

/** @} */

#ifdef __cplusplus
}
#endif

#include <zephyr/syscalls/error_controller.h>

#endif /* ZEPHYR_INCLUDE_DRIVERS_ERROR_CONTROLLER_H_ */
