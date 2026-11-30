/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/error_controller.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

#if !DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, errctls)
#error "No suitable devicetree overlay specified"
#endif

#define ERROR_TIMEOUT K_MSEC(100)

static const struct error_controller_dt_spec errctl =
	ERROR_CONTROLLER_DT_SPEC_GET(ZEPHYR_USER_NODE, errctls);

static struct error_controller_callback errctl_cb;
static K_SEM_DEFINE(error_sem, 0, 1);

/* Written by the handler before it gives error_sem */
static bool error_active;
static int status_get_ret;

static void error_handler(const struct device *dev, struct error_controller_callback *cb)
{
	/* May run in interrupt context. The driver clears the status after this returns. */
	status_get_ret = error_controller_status_get(dev, cb->source, &error_active);
	k_sem_give(&error_sem);
}

static int inject_error(void)
{
	struct error_controller_source_cfg cfg = {
		.actions = errctl.actions,
	};
	int ret;

	ret = error_controller_configure(errctl.dev, errctl.source, &cfg);
	if (ret != 0) {
		printk("Failed to configure source %u: %d\n", errctl.source, ret);
		return ret;
	}

	ret = error_controller_source_enable(errctl.dev, errctl.source, true);
	if ((ret != 0) && (ret != -ENOSYS)) {
		printk("Failed to enable source %u: %d\n", errctl.source, ret);
		return ret;
	}

	printk("Injecting software error on source %u\n", errctl.source);

	ret = error_controller_trigger_software_error(errctl.dev, errctl.source);
	if (ret != 0) {
		printk("Failed to inject software error: %d\n", ret);
		return ret;
	}

	ret = k_sem_take(&error_sem, ERROR_TIMEOUT);
	if (ret != 0) {
		printk("No error reported on source %u\n", errctl.source);
		return ret;
	}

	if (status_get_ret != 0) {
		printk("Failed to read source status: %d\n", status_get_ret);
		return status_get_ret;
	}

	printk("Error reported on source %u (status %s)\n", errctl.source,
	       error_active ? "active" : "inactive");

	return 0;
}

static void restore_source(void)
{
	struct error_controller_source_cfg cfg = {
		.actions = ERROR_CONTROLLER_ACTION_NONE,
	};

	(void)error_controller_source_enable(errctl.dev, errctl.source, false);
	(void)error_controller_configure(errctl.dev, errctl.source, &cfg);
	(void)error_controller_manage_callback(errctl.dev, &errctl_cb, false);
}

int main(void)
{
	int ret;

	printk("Error controller sample\n");

	if (!device_is_ready(errctl.dev)) {
		printk("Error controller %s is not ready\n", errctl.dev->name);
		return 0;
	}

	error_controller_init_callback(&errctl_cb, error_handler, errctl.source);

	ret = error_controller_manage_callback(errctl.dev, &errctl_cb, true);
	if (ret != 0) {
		printk("Failed to register callback: %d\n", ret);
		return 0;
	}

	ret = inject_error();
	restore_source();

	if (ret == 0) {
		printk("Error controller sample done\n");
	}

	return 0;
}
