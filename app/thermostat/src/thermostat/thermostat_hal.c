/*
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/display.h>
#include <zephyr/logging/log.h>
#include <zephyr/toolchain.h>

#include "thermostat_hal.h"

/*
 * The scanout mode is fixed at build time:
 * - CONFIG_RENESAS_RZA2M_VDC6_FB_DOUBLE: the VDC6 flips between its two
 *   framebuffers at Vsync (prj.conf, RGB565).
 * - CONFIG_RENESAS_RZA2M_VDC6_FB_ZERO_COPY: the VDC6 scans LVGL's buffer out
 *   directly. Dual only if LVGL has two full-screen buffers
 *   (CONFIG_LV_Z_DOUBLE_VDB); xrgb8888.conf uses one, so it is single.
 */
#define TSTAT_DUAL_BUFFER \
	(IS_ENABLED(CONFIG_RENESAS_RZA2M_VDC6_FB_DOUBLE) || \
	 (IS_ENABLED(CONFIG_RENESAS_RZA2M_VDC6_FB_ZERO_COPY) && IS_ENABLED(CONFIG_LV_Z_DOUBLE_VDB)))

LOG_MODULE_REGISTER(thermostat_hal, LOG_LEVEL_INF);

__weak void thermostat_hal_init(void)
{
	LOG_INF("using simulated sensors and virtual HVAC outputs");
}

__weak bool thermostat_hal_read_sensor(tdeci_t *temperature, uint8_t *humidity)
{
	ARG_UNUSED(temperature);
	ARG_UNUSED(humidity);
	return false;
}

__weak void thermostat_hal_write_outputs(bool heat, bool cool, bool fan)
{
	ARG_UNUSED(heat);
	ARG_UNUSED(cool);
	ARG_UNUSED(fan);
}

__weak int thermostat_hal_set_dual_buffer(bool dual)
{
	/* The mode cannot change at run time; only the built-in one is accepted. */
	if (dual != TSTAT_DUAL_BUFFER) {
		LOG_WRN("%s buffer scanout not available in this build", dual ? "dual" : "single");
		return -ENOTSUP;
	}
	return 0;
}

__weak bool thermostat_hal_get_dual_buffer(void)
{
	return TSTAT_DUAL_BUFFER;
}

__weak void thermostat_hal_set_backlight(bool enabled)
{
	const struct device *display = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));
	int ret;

	if (!device_is_ready(display)) {
		LOG_ERR("cannot set backlight: display is not ready");
		return;
	}

	ret = enabled ? display_blanking_off(display) : display_blanking_on(display);
	if (ret < 0 && ret != -ENOSYS) {
		LOG_ERR("backlight control failed (%d)", ret);
	}
}
