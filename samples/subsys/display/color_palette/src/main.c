/*
 * Copyright (c) 2026 Fabian Blatz <fabianblatz@gmail.com>
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/dt-bindings/display/panel.h>

#include <zephyr/sys/util.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(app);

static const struct device *display = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));

#define DISPLAY_WIDTH  DT_PROP(DT_CHOSEN(zephyr_display), width)
#define DISPLAY_HEIGHT DT_PROP(DT_CHOSEN(zephyr_display), height)

#define DISPLAY_PIXEL_FORMAT                                                                       \
	(DT_PROP_OR(DT_CHOSEN(zephyr_display), input_pixel_format,                                 \
		    DT_PROP_OR(DT_CHOSEN(zephyr_display), pixel_format, PIXEL_FORMAT_I_4)) ==      \
			 PIXEL_FORMAT_I_8                                                          \
		 ? PIXEL_FORMAT_I_8                                                                \
		 : PIXEL_FORMAT_I_4)
#define DISPLAY_BUFFER_SIZE                                                                        \
	(DISPLAY_HEIGHT *                                                                          \
	 DIV_ROUND_UP(DISPLAY_WIDTH * DISPLAY_BITS_PER_PIXEL(DISPLAY_PIXEL_FORMAT), 8U))

static uint8_t display_buffer[DISPLAY_BUFFER_SIZE];

static void fill_band_i4(uint8_t *buf, uint16_t x_start, uint16_t band_width, uint16_t height,
			 uint16_t pitch, uint8_t color_idx)
{
	uint16_t x_end = x_start + band_width;

	for (uint16_t y = 0U; y < height; y++) {
		for (uint16_t x = x_start; x < x_end; x++) {
			size_t byte_idx = (size_t)y * DIV_ROUND_UP(pitch, 2U) + x / 2U;
			bool is_high_nibble = ((x % 2U) == 0U);

			if (is_high_nibble) {
				buf[byte_idx] = (buf[byte_idx] & 0x0fU) | (color_idx << 4U);
			} else {
				buf[byte_idx] = (buf[byte_idx] & 0xf0U) | (color_idx & 0x0fU);
			}
		}
	}
}

static void fill_band_i8(uint8_t *buf, uint16_t x_start, uint16_t band_width, uint16_t height,
			 uint16_t pitch, uint8_t color_idx)
{
	for (uint16_t y = 0U; y < height; y++) {
		memset(buf + (size_t)y * pitch + x_start, color_idx, band_width);
	}
}

static int draw_color_bands(const struct display_capabilities *caps, uint8_t *buf, size_t buf_size,
			    uint16_t num_colors)
{
	struct display_buffer_descriptor desc;
	uint16_t band_width;
	uint16_t color_pos = 0U;

	if (caps->current_pixel_format != PIXEL_FORMAT_I_4 &&
	    caps->current_pixel_format != PIXEL_FORMAT_I_8) {
		return -ENOTSUP;
	}
	uint16_t palette_size = caps->current_pixel_format == PIXEL_FORMAT_I_8 ? 256U : 16U;
	size_t row_size = DIV_ROUND_UP((size_t)caps->x_resolution *
					       DISPLAY_BITS_PER_PIXEL(caps->current_pixel_format),
				       8U);

	if (num_colors == 0U || num_colors > caps->x_resolution || num_colors > palette_size ||
	    row_size * caps->y_resolution > buf_size) {
		return -EINVAL;
	}
	band_width = caps->x_resolution / num_colors;
	memset(buf, 0, buf_size);

	for (uint16_t palette_idx = 0U;
	     palette_idx < MIN(palette_size, CONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE) &&
	     color_pos < num_colors;
	     palette_idx++) {
		uint32_t palette_entry;

		memcpy(&palette_entry, &caps->color_palette[palette_idx], sizeof(palette_entry));
		if (palette_entry == PANEL_COLOR_PALETTE_NULL) {
			continue;
		}
		uint16_t x_start = color_pos * band_width;
		uint16_t actual_width = band_width;

		if (color_pos == num_colors - 1U) {
			actual_width = caps->x_resolution - x_start;
		}
		if (caps->current_pixel_format == PIXEL_FORMAT_I_8) {
			fill_band_i8(buf, x_start, actual_width, caps->y_resolution,
				     caps->x_resolution, palette_idx);
		} else {
			fill_band_i4(buf, x_start, actual_width, caps->y_resolution,
				     caps->x_resolution, palette_idx);
		}
		color_pos++;
	}

	desc.buf_size = buf_size;
	desc.width = caps->x_resolution;
	desc.height = caps->y_resolution;
	desc.pitch = caps->x_resolution;
	desc.frame_incomplete = false;

	return display_write(display, 0U, 0U, &desc, buf);
}

int main(void)
{
	static struct display_capabilities caps;
	int ret;

	if (!device_is_ready(display)) {
		LOG_ERR("Display device not ready");
		return 0;
	}

	/* Dithering drivers may default to RGB input; request the native indexed format. */
	ret = display_set_pixel_format(display, DISPLAY_PIXEL_FORMAT);
	if (ret < 0) {
		LOG_ERR("Failed to select indexed pixel format: %d", ret);
		return 0;
	}

	display_get_capabilities(display, &caps);

	LOG_INF("Display: %ux%u, pixel format: %u", caps.x_resolution, caps.y_resolution,
		caps.current_pixel_format);

	uint16_t num_colors = 0;

	uint16_t palette_size = DISPLAY_PIXEL_FORMAT == PIXEL_FORMAT_I_8 ? 256U : 16U;

	for (uint16_t i = 0U; i < MIN(palette_size, CONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE); i++) {

		uint32_t palette_entry;

		memcpy(&palette_entry, &caps.color_palette[i], sizeof(palette_entry));

		if (palette_entry != PANEL_COLOR_PALETTE_NULL) {
			num_colors++;
		}
	}

	LOG_INF("Color palette has %u active entries", num_colors);

	if (num_colors > 0) {

		ret = display_blanking_off(display);
		if (ret < 0) {
			LOG_ERR("Failed to disable blanking: %d", ret);
		}

		ret = draw_color_bands(&caps, display_buffer, sizeof(display_buffer), num_colors);

		if (ret < 0) {
			LOG_ERR("Failed to draw color bands: %d", ret);
		}

	} else {
		LOG_WRN("No colors defined in palette");
	}

	return 0;
}
