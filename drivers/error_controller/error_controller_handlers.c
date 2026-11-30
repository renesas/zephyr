/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/error_controller.h>
#include <zephyr/internal/syscall_handler.h>

static inline int z_vrfy_error_controller_configure(const struct device *dev,
						    error_controller_source_t source,
						    const struct error_controller_source_cfg *cfg)
{
	struct error_controller_source_cfg cfg_copy;

	K_OOPS(K_SYSCALL_DRIVER_ERROR_CONTROLLER(dev, configure));
	K_OOPS(k_usermode_from_copy(&cfg_copy, cfg, sizeof(cfg_copy)));

	return z_impl_error_controller_configure(dev, source, &cfg_copy);
}
#include <zephyr/syscalls/error_controller_configure_mrsh.c>

static inline int z_vrfy_error_controller_status_get(const struct device *dev,
						     error_controller_source_t source,
						     bool *active)
{
	K_OOPS(K_SYSCALL_DRIVER_ERROR_CONTROLLER(dev, status_get));
	K_OOPS(K_SYSCALL_MEMORY_WRITE(active, sizeof(*active)));

	return z_impl_error_controller_status_get(dev, source, active);
}
#include <zephyr/syscalls/error_controller_status_get_mrsh.c>

static inline int z_vrfy_error_controller_status_clear(const struct device *dev,
						       error_controller_source_t source)
{
	K_OOPS(K_SYSCALL_DRIVER_ERROR_CONTROLLER(dev, status_clear));

	return z_impl_error_controller_status_clear(dev, source);
}
#include <zephyr/syscalls/error_controller_status_clear_mrsh.c>

/* Optional operation: an unimplemented one returns -ENOSYS instead of faulting */
static inline int z_vrfy_error_controller_source_enable(const struct device *dev,
							error_controller_source_t source,
							bool enable)
{
	K_OOPS(K_SYSCALL_OBJ(dev, K_OBJ_DRIVER_ERROR_CONTROLLER));

	return z_impl_error_controller_source_enable(dev, source, enable);
}
#include <zephyr/syscalls/error_controller_source_enable_mrsh.c>

/* Optional operation: an unimplemented one returns -ENOSYS instead of faulting */
static inline int z_vrfy_error_controller_trigger_software_error(const struct device *dev,
								 error_controller_source_t source)
{
	K_OOPS(K_SYSCALL_OBJ(dev, K_OBJ_DRIVER_ERROR_CONTROLLER));

	return z_impl_error_controller_trigger_software_error(dev, source);
}
#include <zephyr/syscalls/error_controller_trigger_software_error_mrsh.c>
