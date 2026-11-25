/*
 * Copyright 2024 (c) TOKITA Hiroshi
 * Copyright 2026 NXP
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/display.h>
#include <zephyr/ztest.h>
#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_DECLARE(display_api, CONFIG_DISPLAY_LOG_LEVEL);

static const struct device *dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));
static const uint32_t display_width = DT_PROP(DT_CHOSEN(zephyr_display), width);
static const uint32_t display_height = DT_PROP(DT_CHOSEN(zephyr_display), height);
/* Eight rows cover a vertical monochrome tile without a full-frame scratch buffer. */
#define BUFFER_ROWS 8U
#ifdef CONFIG_DISPLAY_BUFFER_USE_GENERIC_SECTION
Z_GENERIC_SECTION(CONFIG_DISPLAY_BUFFER_SECTION)
#endif
static uint8_t disp_buffer[DT_PROP(DT_CHOSEN(zephyr_display), width) *
			   MIN(DT_PROP(DT_CHOSEN(zephyr_display), height), BUFFER_ROWS) * 4]
	__aligned(CONFIG_DISPLAY_BUFFER_ALIGNMENT);
static struct display_capabilities cfg;
static uint8_t bpp;
static bool is_vtiled;
static bool is_htiled;
static bool is_i4;

static inline size_t buffer_size(size_t width, size_t height)
{
	if (is_i4) {
		return DIV_ROUND_UP(width, 2U) * height;
	}
	if (is_vtiled || is_htiled) {
		return DIV_ROUND_UP(width * height, 8U);
	}

	return width * height * bpp;
}

static inline uint8_t bytes_per_pixel(pixel_format_t pixel_format)
{
	switch (pixel_format) {
	case PIXEL_FORMAT_ARGB_8888:
	case PIXEL_FORMAT_XRGB_8888:
	case PIXEL_FORMAT_ABGR_8888:
	case PIXEL_FORMAT_RGBA_8888:
	case PIXEL_FORMAT_BGRA_8888:
		return 4;
	case PIXEL_FORMAT_RGB_888:
	case PIXEL_FORMAT_BGR_888:
		return 3;
	case PIXEL_FORMAT_RGB_565:
	case PIXEL_FORMAT_RGB_565X:
	case PIXEL_FORMAT_AL_88:
	case PIXEL_FORMAT_YUYV:
		return 2;
	case PIXEL_FORMAT_L_8:
	case PIXEL_FORMAT_MONO01:
	case PIXEL_FORMAT_MONO10:
	default:
		return 1;
	}

	return 0;
}

static void verify_bytes_of_area(const uint8_t *data, int cmp_x, int cmp_y, size_t width,
				 size_t height)
{
	struct display_buffer_descriptor desc = {
		.height = height,
		.pitch = width,
		.width = width,
		.buf_size = buffer_size(width, height),
	};

	zassert_true(desc.buf_size <= sizeof(disp_buffer), "Read area exceeds scratch buffer");
	int err = display_read(dev, cmp_x, cmp_y, &desc, disp_buffer);

	zassert_ok(err, "display_read failed");

	if (cfg.current_pixel_format == PIXEL_FORMAT_XRGB_8888) {
		for (size_t i = 0U; i < desc.buf_size; i++) {
			if (i % 4U != 3U) {
				zassert_equal(data[i], disp_buffer[i], "byte %zu", i);
			}
		}
	} else {
		zassert_mem_equal(data, disp_buffer, desc.buf_size);
	}
}

static void verify_background_rows(int x, int y, size_t width, size_t height, uint32_t color)
{
	size_t buf_size = buffer_size(width, height);
	struct display_buffer_descriptor desc = {
		.height = height,
		.pitch = width,
		.width = width,
		.buf_size = buf_size,
	};
	uint32_t *buf32 = (void *)disp_buffer;
	uint16_t *buf16 = (void *)disp_buffer;
	uint8_t *buf8 = disp_buffer;
	uint32_t color_mask =
		cfg.current_pixel_format == PIXEL_FORMAT_XRGB_8888 ? GENMASK(23, 0) : UINT32_MAX;
	int err;

	err = display_read(dev, x, y, &desc, disp_buffer);
	zassert_ok(err, "display_read failed");

	for (size_t i = 0; i < width * height; i++) {
		switch (bpp) {
		case 4:
			zassert_equal(buf32[i] & color_mask, color & color_mask, "@%zu", i);
			break;
		case 2:
			zassert_equal(buf16[i], (uint16_t)color, "@%zu", i);
			break;
		case 1:
			if (is_vtiled) {
				uint16_t x = i % (width);
				uint16_t line = (i - x) / width;
				uint16_t tile = line / 8;
				uint16_t y = line % 8;

				uint8_t *tptr = disp_buffer + (tile * width + x);

				zassert_equal(!!(*tptr & BIT(y)), !!(color), "@%zu", i);
			} else if (is_htiled) {
				uint8_t *tptr = disp_buffer + i / 8;

				zassert_equal(!!(*tptr & BIT(i % 8)), !!(color), "@%zu", i);
			} else if (is_i4) {
				size_t offset =
					(i / width) * DIV_ROUND_UP(width, 2U) + (i % width) / 2U;
				uint8_t shift = ((i % width) % 2U) == 0U ? 4U : 0U;

				zassert_equal((buf8[offset] >> shift) & 0x0fU, color & 0x0fU,
					      "@%zu", i);
			} else {
				zassert_equal(buf8[i], (uint8_t)color, "@%zu", i);
			}
			break;
		}
	}
}

static void verify_background_color(int x, int y, size_t width, size_t height, uint32_t color)
{
	for (size_t row = 0U; row < height; row += BUFFER_ROWS) {
		size_t rows = MIN(height - row, BUFFER_ROWS);

		verify_background_rows(x, y + row, width, rows, color);
	}
}

/**
 * Fill the buffer with 0 before running tests.
 */
static void display_before(void *text_fixture)
{
	zassert_true(device_is_ready(dev), "Display device is not ready");
	display_get_capabilities(dev, &cfg);
	bpp = bytes_per_pixel(cfg.current_pixel_format);
	is_i4 = cfg.current_pixel_format == PIXEL_FORMAT_I_4;
	bool is_mono = cfg.current_pixel_format == PIXEL_FORMAT_MONO01 ||
		       cfg.current_pixel_format == PIXEL_FORMAT_MONO10;

	is_vtiled = is_mono && (cfg.screen_info & SCREEN_INFO_MONO_VTILED) != 0U;
	is_htiled = is_mono && !is_vtiled;

	struct display_buffer_descriptor desc = {
		.pitch = display_width,
		.width = display_width,
	};

	memset(disp_buffer, 0, sizeof(disp_buffer));
	for (uint32_t y = 0U; y < display_height; y += BUFFER_ROWS) {
		desc.height = MIN(display_height - y, BUFFER_ROWS);
		desc.buf_size = buffer_size(display_width, desc.height);
		desc.frame_incomplete = y + desc.height < display_height;
		zassert_ok(display_write(dev, 0U, y, &desc, disp_buffer));
	}
}

/*
 * Verify that we can get a color of '0' from all pixels
 * when after zeroing the buffer.
 */
ZTEST(display_read_write, test_clear)
{
	verify_background_color(0, 0, display_width, display_height, 0);
}

/*
 * Write to the head of the buffer and check that
 * the same value can be read.
 */
ZTEST(display_read_write, test_write_to_buffer_head)
{
	uint8_t data[4] = {0xFA, 0xAF, 0x9F, 0xFA};
	uint8_t height = (is_vtiled ? 8 : 1);
	uint16_t width = sizeof(data) / bpp * (is_i4 ? 2 : (is_htiled ? 8 : 1));
	uint16_t buf_size = buffer_size(width, height);
	struct display_buffer_descriptor desc = {
		.height = height,
		.pitch = width,
		.width = width,
		.buf_size = buf_size,
	};

	/* write data to head of buffer */
	display_write(dev, 0, 0, &desc, data);

	/* check write data and read data are same */
	verify_bytes_of_area(data, 0, 0, width, height);

	/* check remaining region still black */
	verify_background_color(0, height, display_width, display_height - height, 0);
	verify_background_color(width, 0, display_width - width, display_height, 0);
}

/*
 * Write to the tail of the buffer and check that
 * the same value can be read.
 */
ZTEST(display_read_write, test_write_to_buffer_tail)
{
	uint8_t data[4] = {0xFA, 0xAF, 0x9F, 0xFA};
	uint16_t height = (is_vtiled ? 8 : 1);
	uint16_t width = sizeof(data) / bpp * (is_i4 ? 2 : (is_htiled ? 8 : 1));
	uint16_t buf_size = buffer_size(width, height);
	struct display_buffer_descriptor desc = {
		.height = height,
		.pitch = width,
		.width = width,
		.buf_size = buf_size,
	};
	/* write data to tail of buffer */
	display_write(dev, display_width - width, display_height - height, &desc, data);

	/* check write data and read data are same */
	verify_bytes_of_area(data, display_width - width, display_height - height, width, height);

	/* check remaining region still black */
	verify_background_color(0, 0, display_width, display_height - height, 0);
	verify_background_color(0, display_height - height, display_width - width, height, 0);
}

/*
 * Verify that it will keep the drawn content even if display_read is executed
 */
ZTEST(display_read_write, test_read_does_not_clear_existing_buffer)
{
	uint8_t data[4] = {0xFA, 0xAF, 0x9F, 0xFA};
	uint8_t height = (is_vtiled ? 8 : 1);
	uint16_t width = sizeof(data) / bpp * (is_i4 ? 2 : (is_htiled ? 8 : 1));
	uint16_t buf_size = buffer_size(width, height);
	struct display_buffer_descriptor desc = {
		.height = height,
		.pitch = width,
		.width = width,
		.buf_size = buf_size,
	};
	/* write data to head of buffer */
	display_write(dev, 0, 0, &desc, data);

	/* check write data and read data are same */
	verify_bytes_of_area(data, 0, 0, width, height);

	/* check remaining region still black */
	verify_background_color(0, height, display_width, display_height - height, 0);
	verify_background_color(width, 0, display_width - width, display_height, 0);

	/* write data to tail of buffer */
	display_write(dev, display_width - width, display_height - height, &desc, data);

	/* checking correctly write to the tail of buffer */
	verify_bytes_of_area(data, display_width - width, display_height - height, width, height);

	/* checking if the content written before reading is kept */
	verify_bytes_of_area(data, 0, 0, width, height);

	/* checking remaining region is still black */
	verify_background_color(width, 0, display_width - width, display_height - height, 0);
	verify_background_color(0, height, display_width - width, display_height - height, 0);
}

ZTEST(display_read_write, test_horizontal_mono_unaligned_rows)
{
	if ((cfg.current_pixel_format != PIXEL_FORMAT_MONO01 &&
	     cfg.current_pixel_format != PIXEL_FORMAT_MONO10) ||
	    is_vtiled || (cfg.screen_info & SCREEN_INFO_X_ALIGNMENT_WIDTH) != 0U ||
	    display_width < 24U || display_height < 4U) {
		ztest_test_skip();
		return;
	}
	const uint8_t input[6] = {0xa5U, 0xf8U, 0x5aU, 0x10U, 0xc3U, 0x88U};
	uint8_t output[6];
	uint8_t neighbors[9];
	const struct display_buffer_descriptor desc = {
		.width = 13U,
		.height = 3U,
		.pitch = 13U,
		.buf_size = sizeof(input),
	};
	const struct display_buffer_descriptor surrounding = {
		.width = 24U,
		.height = 3U,
		.pitch = 24U,
		.buf_size = sizeof(neighbors),
	};
	bool msb_first = (cfg.screen_info & SCREEN_INFO_MONO_MSB_FIRST) != 0U;

	memset(output, 0x6dU, sizeof(output));
	zassert_ok(display_write(dev, 3U, 1U, &desc, input));
	zassert_ok(display_read(dev, 3U, 1U, &desc, output));
	zassert_ok(display_read(dev, 0U, 1U, &surrounding, neighbors));
	for (uint32_t row = 0U; row < 3U; row++) {
		for (uint32_t bit = 0U; bit < 24U; bit++) {
			uint8_t mask = BIT(msb_first ? 7U - bit % 8U : bit % 8U);
			bool actual = (neighbors[row * 3U + bit / 8U] & mask) != 0U;
			bool expected = false;

			if (bit >= 3U && bit < 16U) {
				uint32_t source_bit = bit - 3U;
				uint8_t source_mask =
					BIT(msb_first ? 7U - source_bit % 8U : source_bit % 8U);

				expected = (input[row * 2U + source_bit / 8U] & source_mask) != 0U;
			}
			zassert_equal(actual, expected, "row %u bit %u", row, bit);
			if (bit < 13U) {
				zassert_equal(output[row * 2U + bit / 8U] & mask,
					      input[row * 2U + bit / 8U] & mask);
			}
		}
	}
}

ZTEST(display_read_write, test_indexed_unaligned_nibbles)
{
	if (!is_i4 || (cfg.screen_info & SCREEN_INFO_X_ALIGNMENT_WIDTH) != 0U ||
	    display_width < 16U || display_height < 2U) {
		ztest_test_skip();
		return;
	}
	const uint8_t input[4] = {0x12U, 0x34U, 0x50U, 0U};
	uint8_t output[4] = {0};
	uint8_t neighbors[8] = {0};
	const struct display_buffer_descriptor desc = {
		.width = 5U,
		.height = 1U,
		.pitch = 8U,
		.buf_size = sizeof(input),
	};
	const struct display_buffer_descriptor surrounding = {
		.width = 16U,
		.height = 1U,
		.pitch = 16U,
		.buf_size = sizeof(neighbors),
	};

	zassert_ok(display_write(dev, 3U, 1U, &desc, input));
	zassert_ok(display_read(dev, 3U, 1U, &desc, output));
	zassert_ok(display_read(dev, 0U, 1U, &surrounding, neighbors));
	for (uint32_t x = 0U; x < 16U; x++) {
		uint8_t actual = (neighbors[x / 2U] >> ((x % 2U) == 0U ? 4U : 0U)) & 0x0fU;
		uint8_t expected = 0U;

		if (x >= 3U && x < 8U) {
			uint32_t source = x - 3U;
			uint8_t shift = (source % 2U) == 0U ? 4U : 0U;

			expected = (input[source / 2U] >> shift) & 0x0fU;
			zassert_equal((output[source / 2U] >> shift) & 0x0fU, expected);
		}
		zassert_equal(actual, expected, "pixel %u", x);
	}
}

ZTEST(display_read_write, test_indexed_byte_rows)
{
	if (cfg.current_pixel_format != PIXEL_FORMAT_I_8 ||
	    (cfg.screen_info & SCREEN_INFO_X_ALIGNMENT_WIDTH) != 0U || display_width < 24U ||
	    display_height < 4U) {
		ztest_test_skip();
		return;
	}
	const uint8_t input[22] = {0U, 15U, 16U,  127U, 128U, 254U, 255U, 42U, 99U, 0U,  0U,
				   0U, 0U,  255U, 254U, 128U, 127U, 16U,  15U, 0U,  99U, 42U};
	uint8_t output[26];
	uint8_t neighbors[48];
	const struct display_buffer_descriptor desc = {
		.width = 9U,
		.height = 2U,
		.pitch = 13U,
		.buf_size = sizeof(input),
	};
	const struct display_buffer_descriptor surrounding = {
		.width = 24U,
		.height = 2U,
		.pitch = 24U,
		.buf_size = sizeof(neighbors),
	};

	memset(output, 0x6dU, sizeof(output));
	zassert_ok(display_write(dev, 5U, 1U, &desc, input));
	zassert_ok(display_read(dev, 5U, 1U, &desc, output));
	zassert_ok(display_read(dev, 0U, 1U, &surrounding, neighbors));
	for (size_t row = 0U; row < 2U; row++) {
		zassert_mem_equal(output + row * 13U, input + row * 13U, 9U);
		for (size_t x = 9U; x < 13U; x++) {
			zassert_equal(output[row * 13U + x], 0x6dU);
		}
		for (size_t x = 0U; x < 24U; x++) {
			uint8_t expected = x >= 5U && x < 14U ? input[row * 13U + x - 5U] : 0U;

			zassert_equal(neighbors[row * 24U + x], expected);
		}
	}
}

ZTEST(display_read_write, test_yuyv_padded_rows)
{
	if (cfg.current_pixel_format != PIXEL_FORMAT_YUYV ||
	    (cfg.screen_info & SCREEN_INFO_X_ALIGNMENT_WIDTH) != 0U || display_width < 8U ||
	    display_height < 3U) {
		ztest_test_skip();
		return;
	}
	const uint8_t input[12] = {76U,   85U,   76U, 255U, 0xeeU, 0xeeU,
				   0xeeU, 0xeeU, 29U, 255U, 29U,   107U};
	uint8_t output[16];
	uint8_t neighbors[32];
	struct display_buffer_descriptor desc = {
		.width = 2U,
		.height = 2U,
		.pitch = 4U,
		.buf_size = sizeof(input),
	};
	const struct display_buffer_descriptor surrounding = {
		.width = 8U,
		.height = 2U,
		.pitch = 8U,
		.buf_size = sizeof(neighbors),
	};

	memset(output, 0x6dU, sizeof(output));
	zassert_ok(display_write(dev, 2U, 1U, &desc, input));
	desc.buf_size = sizeof(output);
	zassert_ok(display_read(dev, 2U, 1U, &desc, output));
	zassert_ok(display_read(dev, 0U, 1U, &surrounding, neighbors));
	for (size_t row = 0U; row < 2U; row++) {
		zassert_mem_equal(output + row * 8U, input + row * 8U, 4U);
		for (size_t x = 4U; x < 8U; x++) {
			zassert_equal(output[row * 8U + x], 0x6dU);
		}
		for (size_t x = 0U; x < 16U; x++) {
			uint8_t expected = x >= 4U && x < 8U ? input[row * 8U + x - 4U] : 0U;

			zassert_equal(neighbors[row * 16U + x], expected);
		}
	}
}

ZTEST(display_read_write, test_xrgb8888_colors)
{
	if (cfg.current_pixel_format != PIXEL_FORMAT_XRGB_8888 ||
	    (cfg.screen_info & SCREEN_INFO_X_ALIGNMENT_WIDTH) != 0U || display_width < 5U ||
	    display_height < 3U) {
		ztest_test_skip();
		return;
	}
	/* B G R X: red, green, blue, white, black and an asymmetric color. */
	const uint8_t input[] = {
		0U,   0U,   255U, 0U,   0U, 255U, 0U, 85U, 255U, 0U,  0U,  170U,
		255U, 255U, 255U, 255U, 0U, 0U,   0U, 0U,  51U,  34U, 17U, 0U,
	};
	const struct display_buffer_descriptor desc = {
		.width = 3U,
		.height = 2U,
		.pitch = 3U,
		.buf_size = sizeof(input),
	};

	zassert_ok(display_write(dev, 1U, 1U, &desc, input));
	verify_bytes_of_area(input, 1, 1, 3U, 2U);
	verify_background_color(0, 1, 1U, 2U, 0U);
	verify_background_color(4, 1, display_width - 4U, 2U, 0U);
}

ZTEST_SUITE(display_read_write, NULL, NULL, display_before, NULL, NULL);
