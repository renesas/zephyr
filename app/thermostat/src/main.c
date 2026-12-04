/*
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/display.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <lvgl.h>

#include "thermostat_service.h"
#include "thermostat_ui_elite.h"

LOG_MODULE_REGISTER(thermostat_app, LOG_LEVEL_INF);

#if defined(CONFIG_LV_COLOR_DEPTH_32)
#define EXPECTED_PIXEL_FORMAT      PIXEL_FORMAT_XRGB_8888
#define EXPECTED_PIXEL_FORMAT_NAME "XRGB8888"
#else
#define EXPECTED_PIXEL_FORMAT      PIXEL_FORMAT_RGB_565
#define EXPECTED_PIXEL_FORMAT_NAME "RGB565"
#endif

static int32_t touch_x;
static int32_t touch_y;
static bool touch_pressed;

static void show_boot_splash(void)
{
	lv_obj_t *screen = lv_screen_active();
	lv_obj_t *label;

	lv_obj_clean(screen);
	lv_obj_set_style_bg_color(screen, lv_color_hex(0x101A2B), LV_PART_MAIN);
	label = lv_label_create(screen);
	lv_label_set_text(label, "RENESAS THERMOSTAT\nStarting...");
	lv_obj_set_style_text_color(label, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
	lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
	lv_obj_align(label, LV_ALIGN_CENTER, 0, 0);
	lv_timer_handler();
}

static void touch_event_cb(struct input_event *event, void *user_data)
{
	ARG_UNUSED(user_data);

	if (event->type == INPUT_EV_ABS) {
		if (event->code == INPUT_ABS_X) {
			touch_x = event->value;
		} else if (event->code == INPUT_ABS_Y) {
			touch_y = event->value;
		}
	}

	if (event->type == INPUT_EV_KEY && event->code == INPUT_BTN_TOUCH) {
		if (event->value != 0 && !touch_pressed) {
			LOG_DBG("touch press at x=%d y=%d", touch_x, touch_y);
		}
		touch_pressed = event->value != 0;
	}
}

INPUT_CALLBACK_DEFINE(NULL, touch_event_cb, NULL);

int main(void)
{
	const struct device *display = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));
	const struct device *touch = DEVICE_DT_GET(DT_CHOSEN(zephyr_touch));
	struct display_capabilities caps;
	bool first_timer_call = true;
	int ret;

	if (!device_is_ready(display)) {
		LOG_ERR("VDC6 display is not ready");
		return -ENODEV;
	}

	display_get_capabilities(display, &caps);
	LOG_DBG("display capabilities: %ux%u format 0x%x",
		caps.x_resolution, caps.y_resolution, caps.current_pixel_format);
	/* RGB565 by default, XRGB8888 with xrgb8888.overlay. LVGL renders in its
	 * configured color depth, so the panel format has to match it.
	 */
	if (caps.x_resolution != 800U || caps.y_resolution != 480U ||
	    caps.current_pixel_format != EXPECTED_PIXEL_FORMAT) {
		LOG_ERR("expected 800x480 %s display, got %ux%u format 0x%x",
			EXPECTED_PIXEL_FORMAT_NAME, caps.x_resolution, caps.y_resolution, caps.current_pixel_format);
		return -ENOTSUP;
	}

	ret = display_blanking_off(display);
	if (ret < 0 && ret != -ENOSYS) {
		LOG_ERR("could not enable the display backlight (%d)", ret);
		return ret;
	}

	show_boot_splash();
	LOG_DBG("startup splash rendered");

	if (device_is_ready(touch)) {
		LOG_INF("touchscreen input device ready: %s", touch->name);
	} else {
		LOG_ERR("chosen touchscreen is not ready; continuing without touch input");
	}

	if (!thermostat_service_start()) {
		LOG_ERR("thermostat control service failed to start");
		return -EIO;
	}

	thermostat_ui_elite_create();

	LOG_INF("RZ/A2M Zephyr thermostat HMI ready: 800x480 %s", EXPECTED_PIXEL_FORMAT_NAME);

	while (true) {
		if (first_timer_call) {
			LOG_DBG("entering initial LVGL timer handler");
		}
		uint32_t next_ms = lv_timer_handler();

		if (first_timer_call) {
			LOG_DBG("initial LVGL timer handler returned");
			first_timer_call = false;
		}
		/* Sleep only until LVGL's next timer is due (bounded so touch input
		 * and animations stay responsive).
		 */
		k_msleep(CLAMP(next_ms, 1U, 10U));
	}

	return 0;
}
