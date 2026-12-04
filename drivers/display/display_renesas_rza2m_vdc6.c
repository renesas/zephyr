/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT renesas_rza2m_vdc6
#define DEV_CFG(dev)  ((const struct vdc6_config *)(dev)->config)
#define DEV_DATA(dev) ((struct vdc6_data *)(dev)->data)

#include <errno.h>
#include <string.h>
#include <zephyr/cache.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/display.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(display_renesas_rza2m_vdc6, CONFIG_DISPLAY_LOG_LEVEL);

/* RZ/A2M Hardware Manual, chapters 36 to 40; offsets from 0xfcff7400. */
#define INP_SEL_CNT   0x004U
#define SC_UPDATE     0x100U
#define SC_FRC1       0x104U
#define SC_FRC2       0x108U
#define SC_FRC3       0x10cU
#define SC_FRC4       0x110U
#define SC_FRC5       0x114U
#define SC_FRC6       0x118U
#define SC_FRC7       0x11cU
#define SC_US8        0x164U
#define GR_UPDATE     0x200U
#define GR_FLM_RD     0x204U
#define GR_FLM1       0x208U
#define GR_FLM2       0x20cU
#define GR_FLM3       0x210U
#define GR_FLM4       0x214U
#define GR_FLM5       0x218U
#define GR_FLM6       0x21cU
#define GR_AB1        0x220U
#define GR_AB2        0x224U
#define GR_AB3        0x228U
#define GR_AB7        0x238U
#define GR_AB10       0x244U
#define GR_AB11       0x248U
#define GR_BASE       0x24cU
#define GR_CLUT       0x250U
#define ADJ0_UPDATE   0x280U
#define ADJ0_MTX_MODE 0x2b4U
#define ADJ0_MTX_YG0  0x2b8U
#define ADJ0_MTX_YG1  0x2bcU
#define ADJ0_MTX_CBB0 0x2c0U
#define ADJ0_MTX_CBB1 0x2c4U
#define ADJ0_MTX_CRR0 0x2c8U
#define ADJ0_MTX_CRR1 0x2ccU
#define GR2_UPDATE    0x300U
#define GR2_AB1       0x320U
#define GR3_UPDATE    0x380U
#define GR3_AB1       0x3a0U
#define TCON_UPDATE   0x580U
#define TCON_TIM      0x584U
#define TCON_STVA1    0x588U
#define TCON_STVA2    0x58cU
#define TCON_STVB1    0x590U
#define TCON_STVB2    0x594U
#define TCON_STH1     0x598U
#define TCON_STH2     0x59cU
#define TCON_STB1     0x5a0U
#define TCON_STB2     0x5a4U
#define TCON_CPV2     0x5acU
#define TCON_DE       0x5c0U
#define OUT_UPDATE    0x600U
#define OUT_SET       0x604U
#define OUT_BRIGHT1   0x608U
#define OUT_BRIGHT2   0x60cU
#define OUT_CONTRAST  0x610U
#define OUT_PDTHA     0x614U
#define OUT_CLK_PHASE 0x624U
#define PANEL_CLK     0x698U
#define SYSCNT_CLUT   0x69aU
#define VIN_UPDATE    0xa00U
#define VIN_AB1       0xa20U

/* Scaler fields: UM 36.2.1 to 36.2.8 and 36.2.26. */
#define SC_SCL0_VEN_D             BIT(13)
#define SC_SCL0_UPDATE_NOW        BIT(8)
#define SC_SCL0_VEN_B             BIT(4)
#define SC_RES_VMASK_MASK         GENMASK(31, 16)
#define SC_RES_VMASK_RESET        2800U
#define SC_RES_VLACK_MASK         GENMASK(31, 16)
#define SC_RES_VS_INTERNAL        BIT(0)
#define SC_RES_FV_MASK            GENMASK(26, 16)
#define SC_RES_FH_MASK            GENMASK(10, 0)
#define SC_RES_FLD_DLY_ONE_FRAME  BIT(8)
#define SC_RES_F_VS_MASK          GENMASK(26, 16)
#define SC_RES_F_VW_MASK          GENMASK(10, 0)
#define SC_RES_F_HS_MASK          GENMASK(26, 16)
#define SC_RES_F_HW_MASK          GENMASK(10, 0)
#define SC_RES_IBUS_SYNC_GRAPHICS BIT(4)

/* Graphics fields: UM 36.2.47 to 36.2.63 and 38.2. */
#define GR_UPDATE_NOW        BIT(8)
#define GR_P_VEN             BIT(4)
#define GR_IBUS_VEN          BIT(0)
#define GR_LATCH             (GR_P_VEN | GR_IBUS_VEN)
#define GR_R_ENB             BIT(0)
#define GR_FLM_SEL_MASK      GENMASK(9, 8)
#define GR_FLM_SEL_FLM_NUM   1U
#define GR_LN_OFF_MASK       GENMASK(30, 16)
#define GR_FLM_LNUM_MASK     GENMASK(26, 16)
#define GR_FLM_LOOP_MASK     GENMASK(10, 0)
#define GR_HW_MASK           GENMASK(26, 16)
#define GR_RDSWA_MASK        GENMASK(12, 10)
#define GR_RDSWA_SWAP_32     4U
#define GR_RDSWA_SWAP_32_16  6U
#define GR_RDSWA_SWAP_ALL    7U
#define GR_YCC_SWAP_MASK     GENMASK(15, 13)
#define GR_YCC_SWAP_YUYV     1U
#define GR_FORMAT_MASK       GENMASK(31, 28)
#define GR_FORMAT_RGB888     1U
#define GR_FORMAT_CLUT8      5U
#define GR_FORMAT_CLUT4      6U
#define GR_FORMAT_CLUT1      7U
#define GR_FORMAT_YCBCR422   8U
#define GR_BASE_YCBCR_BLACK  0x00008080U
#define GR_CLT_SEL           BIT(16)
#define GR_CLT_SEL_ST        BIT(0)
#define VDC6_CLUT4_ENTRIES   16U
#define VDC6_CLUT8_ENTRIES   256U
#define VDC6_PALETTE_ALPHA   GENMASK(31, 24)
#define GR_CLUT1_BLACK       0xff000000U
#define GR_CLUT1_WHITE       UINT32_MAX
#define GR_DISP_SEL_MASK     GENMASK(1, 0)
#define GR_DISP_BACKGROUND   0U
#define GR_DISP_LOWER_LAYER  1U
#define GR_DISP_CURRENT      2U
#define GR_GRC_VS_MASK       GENMASK(26, 16)
#define GR_GRC_VW_MASK       GENMASK(10, 0)
#define GR_GRC_HS_MASK       GENMASK(26, 16)
#define GR_GRC_HW_MASK       GENMASK(10, 0)
#define GR_AB7_RESERVED_ONES GENMASK(23, 16)
#define VIN_UPDATE_NOW       BIT(8)

/* Matrix offsets are 128-biased; a gain of 256 represents unity (UM 37.2.15 to 37.2.20). */
#define ADJ0_VEN               BIT(0)
#define ADJ_MTX_MODE_RGB       0U
#define ADJ_MTX_MODE_YCBCR     2U
#define ADJ_MTX_OFFSET_MASK    GENMASK(23, 16)
#define ADJ_MTX_OFFSET_ZERO    128U
#define ADJ_MTX_GAIN_LOW_MASK  GENMASK(10, 0)
#define ADJ_MTX_GAIN_HIGH_MASK GENMASK(26, 16)
#define ADJ_MTX_GAIN_UNITY     256U
/* Full-range BT.709 conversion in signed 11-bit, 1/256 units (UM 37.1.5). */
#define ADJ_MTX_GAIN_G_CB      2000U
#define ADJ_MTX_GAIN_G_CR      1928U
#define ADJ_MTX_GAIN_B_CB      475U
#define ADJ_MTX_GAIN_R_CR      403U

/* TCON pulse start/width registers share an 11-bit field layout (UM 39.2.33 to 39.2.48). */
#define TCON_VEN              BIT(0)
#define TCON_HALF_MASK        GENMASK(26, 16)
#define TCON_PULSE_START_MASK GENMASK(26, 16)
#define TCON_PULSE_WIDTH_MASK GENMASK(10, 0)
#define TCON_INVERT           BIT(4)
#define TCON_SEL_MASK         GENMASK(2, 0)
#define TCON_SEL_VS           0U
#define TCON_SEL_VE           1U
#define TCON_SEL_HS           2U
#define TCON_SEL_DE           7U
#define TCON_DE_INVERT        BIT(0)

/* Output correction and panel-clock fields (UM 39.2.49 to 39.2.55 and 40.2.5). */
#define OUTCNT_VEN            BIT(0)
#define OUT_SET_RESERVED_ONES GENMASK(20, 16)
#define OUT_FORMAT_MASK       GENMASK(13, 12)
#define OUT_FORMAT_RGB888     0U
#define OUT_PBRT_G_MASK       GENMASK(9, 0)
#define OUT_PBRT_B_MASK       GENMASK(25, 16)
#define OUT_PBRT_R_MASK       GENMASK(9, 0)
#define OUT_PBRT_ZERO         512U
#define OUT_CONT_G_MASK       GENMASK(23, 16)
#define OUT_CONT_B_MASK       GENMASK(15, 8)
#define OUT_CONT_R_MASK       GENMASK(7, 0)
#define OUT_CONT_UNITY        128U
#define OUT_PDTH_SEL_MASK     GENMASK(21, 20)
#define OUT_PDTH_TRUNCATE     0U
#define OUT_PDTH_FORMAT_MASK  GENMASK(17, 16)
#define OUT_PDTH_PA_MASK      GENMASK(13, 12)
#define OUT_PDTH_PB_MASK      GENMASK(9, 8)
#define OUT_PDTH_PC_MASK      GENMASK(5, 4)
#define OUT_PDTH_PD_MASK      GENMASK(1, 0)
#define OUT_LCD_FALLING       BIT(8)
#define OUT_TCON_FALLING_MASK GENMASK(6, 0)
#define PANEL_ICKSEL_MASK     GENMASK(13, 12)
#define PANEL_ICKSEL_P1       3U
#define PANEL_ICKEN           BIT(8)
#define PANEL_DCDR_MASK       GENMASK(5, 0)

/* Active-window constraints: UM 36.2.7/8, 36.2.51 and 36.2.54 to 36.2.57. */
#define VDC6_WIDTH_MIN          3U
#define VDC6_HSTART_MIN         16U
#define VDC6_VSTART_MIN         4U
#define VDC6_HEND_MAX           2015U
#define VDC6_VEND_MAX           2039U
#define VDC6_HTOTAL_MAX         2048U
#define VDC6_VTOTAL_MAX         1024U
#define VDC6_STRIDE_MAX         32767U
#define VDC6_FB_ALIGNMENT       32U
#define VDC6_ROW_WORDS          DIV_ROUND_UP(VDC6_VTOTAL_MAX, 32U)
#define UPDATE_TIMEOUT_MS       100U
#define UPDATE_POLL_INTERVAL_US 100U

/*
 * Framebuffers are cacheable. Their alignment and line-multiple stride keep
 * every cache line exclusive to a framebuffer, so cleaning a range never
 * writes back unrelated data. VDC6 only reads them; no invalidation is needed.
 */
#if defined(CONFIG_DCACHE)
BUILD_ASSERT(VDC6_FB_ALIGNMENT % CONFIG_DCACHE_LINE_SIZE == 0U);
#endif

struct vdc6_config {
	DEVICE_MMIO_ROM;
	DEVICE_MMIO_NAMED_ROM(clut);
	const uint32_t *palette;
	size_t palette_size;
	const struct device *clock;
	uint32_t clock_id;
	const struct pinctrl_dev_config *pinctrl;
	struct gpio_dt_spec backlight;
	uint8_t *buffers[2];
	uint32_t width;
	uint32_t height;
	uint32_t stride;
	pixel_format_t input_pixel_format;
	pixel_format_t pixel_format;
	pixel_format_t supported_formats[2];
	uint32_t hsync;
	uint32_t hback;
	uint32_t hfront;
	uint32_t vsync;
	uint32_t vback;
	uint32_t vfront;
	uint32_t pixel_clock;
	bool hsync_high;
	bool vsync_high;
	bool de_high;
	bool data_rising;
	bool sync_rising;
};

/*
 * Maximum number of rectangles written into the back buffer while a frame is built. After the
 * flip only these are copied to the new back buffer instead of the whole framebuffer.
 */
#define VDC6_DIRTY_RECTS 16U

struct vdc6_rect {
	uint16_t x;
	uint16_t y;
	uint16_t width;
	uint16_t height;
};

struct vdc6_data {
	DEVICE_MMIO_RAM;
	DEVICE_MMIO_NAMED_RAM(clut);
	struct k_mutex lock;
	/* Index of the framebuffer last confirmed for scanout (0 or 1). */
	uint8_t front;
	/* Rows changed in the pending frame, and rows stale in the retired buffer. */
	uint32_t changed_rows[VDC6_ROW_WORDS];
	uint32_t stale_rows[VDC6_ROW_WORDS];
	/* Set when a register update or CLUT bank switch times out. */
	bool fault;
	/* Rectangles written into the back buffer since the last flip. */
	struct vdc6_rect dirty[VDC6_DIRTY_RECTS];
	uint8_t dirty_count;
	/* Set when the list overflowed: dirty[0] then holds the bounding box of all writes. */
	bool dirty_overflow;
	/* FB_NUM 0: caller buffer being scanned out, NULL until the first frame. */
	const uint8_t *scanout;
	/* FB_NUM 0: blanking was turned off before the first frame was written. */
	bool show_pending;
};

BUILD_ASSERT(CONFIG_RENESAS_RZA2M_VDC6_FB_NUM == 0 || CONFIG_RENESAS_RZA2M_VDC6_FB_NUM == 2,
	     "VDC6 supports zero or two driver framebuffers");

static int vdc6_clock_divider(uint32_t source, uint32_t pixel)
{
	if (pixel == 0U || source == 0U || source % pixel != 0U) {
		return -EINVAL;
	}
	uint32_t divider = source / pixel;

	/* PANEL_DCDR encodes these supported integer divisors directly (UM Table 40.5). */
	if ((divider >= 1U && divider <= 9U) || divider == 12U || divider == 16U ||
	    divider == 24U || divider == 32U) {
		return (int)divider;
	}
	return -EINVAL;
}

static bool vdc6_is_mono(pixel_format_t format)
{
	return format == PIXEL_FORMAT_MONO01 || format == PIXEL_FORMAT_MONO10;
}

static bool vdc6_is_indexed(pixel_format_t format)
{
	return format == PIXEL_FORMAT_I_4 || format == PIXEL_FORMAT_I_8;
}

static size_t vdc6_row_bytes(uint32_t pixels, pixel_format_t format)
{
	return DIV_ROUND_UP((size_t)pixels * DISPLAY_BITS_PER_PIXEL(format), 8U);
}

static void vdc6_copy_buffer(uint8_t *dst, const uint8_t *src, size_t size)
{
	/* Keep libc copies aligned and handle their tails in byte accesses. */
	if (IS_ALIGNED((uintptr_t)dst, sizeof(uint32_t)) &&
	    IS_ALIGNED((uintptr_t)src, sizeof(uint32_t))) {
		size_t aligned_size = ROUND_DOWN(size, sizeof(uint32_t));

		memcpy(dst, src, aligned_size);
		dst += aligned_size;
		src += aligned_size;
		size -= aligned_size;
	}
	bytecpy(dst, src, size);
}

/*
 * Copy between the two framebuffers at the same offset. Source and destination then share their
 * alignment, so after a short byte head both are four-byte aligned for vdc6_copy_buffer().
 */
static void vdc6_copy_same_offset(uint8_t *dst, const uint8_t *src, size_t size)
{
	size_t head = MIN(size, ROUND_UP((uintptr_t)dst, sizeof(uint32_t)) - (uintptr_t)dst);

	bytecpy(dst, src, head);
	vdc6_copy_buffer(dst + head, src + head, size - head);
}

static void vdc6_rect_merge(struct vdc6_rect *box, const struct vdc6_rect *rect)
{
	uint32_t x1 = MIN(box->x, rect->x);
	uint32_t y1 = MIN(box->y, rect->y);
	uint32_t x2 = MAX((uint32_t)box->x + box->width, (uint32_t)rect->x + rect->width);
	uint32_t y2 = MAX((uint32_t)box->y + box->height, (uint32_t)rect->y + rect->height);

	box->x = (uint16_t)x1;
	box->y = (uint16_t)y1;
	box->width = (uint16_t)(x2 - x1);
	box->height = (uint16_t)(y2 - y1);
}

static void vdc6_dirty_add(struct vdc6_data *data, uint16_t x, uint16_t y, uint16_t width,
			   uint16_t height)
{
	const struct vdc6_rect rect = {.x = x, .y = y, .width = width, .height = height};

	if (!data->dirty_overflow && data->dirty_count < VDC6_DIRTY_RECTS) {
		data->dirty[data->dirty_count++] = rect;
		return;
	}
	if (!data->dirty_overflow) {
		/* Too many rectangles: keep their bounding box, a superset that is safe to copy. */
		for (uint8_t i = 1U; i < data->dirty_count; i++) {
			vdc6_rect_merge(&data->dirty[0], &data->dirty[i]);
		}
		data->dirty_count = 1U;
		data->dirty_overflow = true;
	}
	vdc6_rect_merge(&data->dirty[0], &rect);
}

/*
 * After a flip the new back buffer lacks only the rectangles written in the frame just shown.
 * Copy them from the front buffer and clean the copied rows, so both buffers are equal again
 * before the next frame is written.
 */
static void vdc6_dirty_sync(const struct vdc6_config *cfg, struct vdc6_data *data)
{
	const uint8_t *front = cfg->buffers[data->front];
	uint8_t *back = cfg->buffers[data->front ^ 1U];
	uint32_t bpp = DISPLAY_BITS_PER_PIXEL(cfg->input_pixel_format);

	for (uint8_t i = 0U; i < data->dirty_count; i++) {
		const struct vdc6_rect *rect = &data->dirty[i];
		size_t start = ((size_t)rect->x * bpp) / 8U;
		size_t len = DIV_ROUND_UP(((size_t)rect->x + rect->width) * bpp, 8U) - start;

		/*
		 * A rectangle covering the whole stride is contiguous in memory: copy and clean
		 * it in one go instead of once per row.
		 */
		if (start == 0U && len == cfg->stride) {
			size_t offset = (size_t)rect->y * cfg->stride;
			size_t total = (size_t)rect->height * cfg->stride;

			vdc6_copy_same_offset(back + offset, front + offset, total);
			sys_cache_data_flush_range(back + offset, total);
			continue;
		}
		for (uint16_t row = 0U; row < rect->height; row++) {
			size_t offset = ((size_t)rect->y + row) * cfg->stride + start;

			vdc6_copy_same_offset(back + offset, front + offset, len);
			sys_cache_data_flush_range(back + offset, len);
		}
	}
	data->dirty_count = 0U;
	data->dirty_overflow = false;
}

/*
 * Copy one span of 4-bit indexed pixels.
 * Each byte stores the left pixel's palette index in the high nibble.
 */
static void vdc6_copy_nibbles(uint8_t *dst, uint16_t dst_x, const uint8_t *src, uint16_t src_x,
			      uint16_t width)
{
	/* Even pixel offsets start on byte boundaries, so copy complete pairs directly. */
	if (IS_ALIGNED(dst_x, 2U) && IS_ALIGNED(src_x, 2U)) {
		size_t bytes = width / 2U;

		vdc6_copy_buffer(dst + dst_x / 2U, src + src_x / 2U, bytes);
		dst_x += bytes * 2U;
		src_x += bytes * 2U;
		width %= 2U;
	}
	/* Copy one nibble at a time for odd offsets or a trailing pixel. */
	for (uint16_t i = 0U; i < width; i++) {
		uint8_t shift = ((dst_x + i) % 2U) == 0U ? 4U : 0U;
		uint8_t source_shift = ((src_x + i) % 2U) == 0U ? 4U : 0U;
		uint8_t pixel = (src[(src_x + i) / 2U] >> source_shift) & 0x0fU;
		uint8_t *byte = &dst[(dst_x + i) / 2U];

		/* Preserve the other pixel in the destination byte. */
		*byte = (*byte & (uint8_t)~(0x0fU << shift)) | (pixel << shift);
	}
}

/*
 * Copy one span of monochrome pixels.
 * Each byte stores its leftmost pixel in bit 7.
 */
static void vdc6_copy_bits(uint8_t *dst, uint16_t dst_x, const uint8_t *src, uint16_t src_x,
			   uint16_t width)
{
	/* Byte-aligned pixel offsets let us copy all complete bytes directly. */
	if (IS_ALIGNED(dst_x, 8U) && IS_ALIGNED(src_x, 8U)) {
		size_t bytes = width / 8U;

		vdc6_copy_buffer(dst + dst_x / 8U, src + src_x / 8U, bytes);
		dst_x += bytes * 8U;
		src_x += bytes * 8U;
		width %= 8U;
	}
	/* Copy unaligned pixels or a partial final byte while preserving neighboring bits. */
	for (uint16_t i = 0U; i < width; i++) {
		uint8_t mask = BIT(7U - (dst_x + i) % 8U);
		uint8_t *byte = &dst[(dst_x + i) / 8U];

		if ((src[(src_x + i) / 8U] & BIT(7U - (src_x + i) % 8U)) != 0U) {
			*byte |= mask;
		} else {
			*byte &= (uint8_t)~mask;
		}
	}
}

/*
 * Validate the caller's buffer for a rectangle at (x, y) within the display.
 * The pixel format determines how pixels are packed.
 * The distance between row starts is desc->pitch pixels.
 */
static int vdc6_validate_buffer(uint16_t width, uint16_t height, uint16_t x, uint16_t y,
				pixel_format_t format, const struct display_buffer_descriptor *desc,
				const void *buf)
{
	if (desc == NULL || buf == NULL) {
		LOG_ERR("Null buffer or descriptor");
		return -EINVAL;
	}
	if (desc->width == 0U || desc->height == 0U || desc->pitch < desc->width) {
		LOG_ERR("Invalid buffer dimensions: width=%u height=%u pitch=%u", desc->width,
			desc->height, desc->pitch);
		return -EINVAL;
	}
	if ((uint32_t)x + desc->width > width || (uint32_t)y + desc->height > height) {
		LOG_ERR("Buffer rectangle outside display: x=%u y=%u width=%u height=%u", x, y,
			desc->width, desc->height);
		return -EINVAL;
	}
	/* YUYV shares chroma in pixel pairs, requiring even x, width and pitch. */
	if (format == PIXEL_FORMAT_YUYV && ((x | desc->width | desc->pitch) & 1U) != 0U) {
		LOG_ERR("YUYV requires even x, width and pitch");
		return -EINVAL;
	}
	/*
	 * The byte pitch locates the start of the final row, including padding in earlier rows.
	 * Add the byte width of the final row's pixels to get the minimum buffer size.
	 */
	uint64_t bytes = (uint64_t)(desc->height - 1U) * vdc6_row_bytes(desc->pitch, format) +
			 vdc6_row_bytes(desc->width, format);

	return bytes <= desc->buf_size ? 0 : -EINVAL;
}

static void vdc6_reg_write(const struct device *dev, uint32_t offset, uint32_t value)
{
	sys_write32(value, DEVICE_MMIO_GET(dev) + offset);
}

static int vdc6_reg_wait_clear(const struct device *dev, uint32_t offset, uint32_t mask)
{
	if (!WAIT_FOR((sys_read32(DEVICE_MMIO_GET(dev) + offset) & mask) == 0U,
		      UPDATE_TIMEOUT_MS * USEC_PER_MSEC, k_usleep(UPDATE_POLL_INTERVAL_US))) {
		struct vdc6_data *data = dev->data;

		/* Both buffers remain pinned when scanout retirement is uncertain. */
		data->fault = true;
		LOG_ERR("Register update timed out: offset=0x%x mask=0x%x", offset, mask);
		return -ETIMEDOUT;
	}
	barrier_dmem_fence_full();
	return 0;
}

/*
 * FB_NUM 0 (zero copy): scan the caller's complete frame out directly. The caller must not
 * change this buffer until a later write has replaced it.
 */
static int vdc6_write_external(const struct device *dev, const uint16_t x, const uint16_t y,
			       const struct display_buffer_descriptor *desc, const void *buf)
{
	const struct vdc6_config *cfg = dev->config;
	struct vdc6_data *data = dev->data;
	uint32_t update = GR_LATCH;
	int ret;

	if (x != 0U || y != 0U || desc->width != cfg->width || desc->height != cfg->height ||
	    desc->frame_incomplete ||
	    vdc6_row_bytes(desc->pitch, cfg->input_pixel_format) != cfg->stride ||
	    !IS_ALIGNED((uintptr_t)buf, VDC6_FB_ALIGNMENT)) {
		LOG_ERR("Without driver framebuffers only complete aligned frames are supported");
		return -ENOTSUP;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->fault) {
		ret = -EIO;
		goto out;
	}
	/* VDC6 reads the frame from RAM, so the CPU-written lines must be cleaned first. */
	sys_cache_data_flush_range((void *)buf, (size_t)cfg->stride * cfg->height);
	vdc6_reg_write(dev, GR_FLM2, (uint32_t)(uintptr_t)buf);
	if (data->show_pending) {
		vdc6_reg_write(dev, GR_AB1, FIELD_PREP(GR_DISP_SEL_MASK, GR_DISP_CURRENT));
		update |= GR_P_VEN;
	}
	vdc6_reg_write(dev, GR_UPDATE, update);
	ret = vdc6_reg_wait_clear(dev, GR_UPDATE, update);
	if (ret != 0) {
		goto out;
	}
	data->scanout = buf;
	if (data->show_pending) {
		data->show_pending = false;
		if (cfg->backlight.port != NULL) {
			ret = gpio_pin_set_dt(&cfg->backlight, 1);
			if (ret != 0) {
				LOG_ERR("Failed to enable backlight: %d", ret);
			}
		}
	}
out:
	k_mutex_unlock(&data->lock);
	return ret;
}

/* Repair only retired rows that the next frame did not overwrite. */
static void vdc6_repair_rows(const struct vdc6_config *cfg, struct vdc6_data *data, uint8_t back)
{
	uint32_t row = 0U;

	while (row < cfg->height) {
		if ((data->stale_rows[row / 32U] & BIT(row % 32U)) == 0U) {
			row++;
			continue;
		}
		uint32_t first = row;

		do {
			row++;
		} while (row < cfg->height && (data->stale_rows[row / 32U] & BIT(row % 32U)) != 0U);
		size_t offset = (size_t)first * cfg->stride;
		size_t size = (size_t)(row - first) * cfg->stride;

		memcpy(cfg->buffers[back] + offset, cfg->buffers[data->front] + offset, size);
		sys_cache_data_flush_range(cfg->buffers[back] + offset, size);
	}
}

static int vdc6_write(const struct device *dev, const uint16_t x, const uint16_t y,
		      const struct display_buffer_descriptor *desc, const void *buf)
{
	const struct vdc6_config *cfg = dev->config;
	struct vdc6_data *data = dev->data;
	int ret = vdc6_validate_buffer(cfg->width, cfg->height, x, y, cfg->input_pixel_format, desc,
				       buf);

	if (ret != 0) {
		return ret;
	}
	if (CONFIG_RENESAS_RZA2M_VDC6_FB_NUM == 0) {
		return vdc6_write_external(dev, x, y, desc, buf);
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->fault) {
		ret = -EIO;
		goto out;
	}
	uint8_t back = data->front ^ 1U;
	bool full_clean = x == 0U && desc->width == cfg->width;
	size_t pitch = vdc6_row_bytes(desc->pitch, cfg->input_pixel_format);
	uint32_t bits = DISPLAY_BITS_PER_PIXEL(cfg->input_pixel_format);
	bool contiguous = full_clean && desc->pitch == desc->width && pitch == cfg->stride &&
			  ((size_t)desc->width * bits) % 8U == 0U;

	for (uint16_t row = 0U; row < desc->height; row++) {
		uint8_t *dst = cfg->buffers[back] + ((size_t)y + row) * cfg->stride;
		const uint8_t *src = (const uint8_t *)buf + row * pitch;
		uint32_t line = (uint32_t)y + row;
		uint32_t mask = BIT(line % 32U);

		if ((data->stale_rows[line / 32U] & mask) != 0U) {
			/* A partial row needs its untouched pixels from the current front. */
			if (x != 0U || desc->width != cfg->width) {
				memcpy(dst, cfg->buffers[data->front] + (size_t)line * cfg->stride,
				       cfg->stride);
				full_clean = true;
			}
			data->stale_rows[line / 32U] &= ~mask;
		}
		data->changed_rows[line / 32U] |= mask;

		if (contiguous) {
			continue;
		}
		if (vdc6_is_mono(cfg->input_pixel_format)) {
			vdc6_copy_bits(dst, x, src, 0U, desc->width);
		} else if (cfg->input_pixel_format == PIXEL_FORMAT_I_4) {
			vdc6_copy_nibbles(dst, x, src, 0U, desc->width);
		} else {
			size_t pixel_size = DISPLAY_BITS_PER_PIXEL(cfg->input_pixel_format) / 8U;

			vdc6_copy_buffer(dst + x * pixel_size, src, desc->width * pixel_size);
		}
	}
	if (contiguous) {
		vdc6_copy_buffer(cfg->buffers[back] + (size_t)y * cfg->stride, buf,
				 (size_t)desc->height * cfg->stride);
	}
	if (full_clean) {
		/* Copied front rows include pixels outside the current rectangle. */
		ret = sys_cache_data_flush_range(cfg->buffers[back] + (size_t)y * cfg->stride,
						 (size_t)desc->height * cfg->stride);
	} else {
		size_t first = (size_t)x * bits / 8U;
		size_t end = DIV_ROUND_UP(((size_t)x + desc->width) * bits, 8U);

		for (uint16_t row = 0U; row < desc->height; row++) {
			ret = sys_cache_data_flush_range(
				cfg->buffers[back] + ((size_t)y + row) * cfg->stride + first,
				end - first);
			if (ret != 0) {
				break;
			}
		}
	}
	if (ret != 0 && (ret != -ENOTSUP || IS_ENABLED(CONFIG_DCACHE))) {
		data->fault = true;
		LOG_ERR("Framebuffer cache clean failed: %d", ret);
		ret = -EIO;
		goto out;
	}
	ret = 0;
	vdc6_dirty_add(data, x, y, desc->width, desc->height);
	if (!desc->frame_incomplete) {
		vdc6_repair_rows(cfg, data, back);
		barrier_dmem_fence_full();
		vdc6_reg_write(dev, GR_FLM2, (uint32_t)(uintptr_t)cfg->buffers[back]);
		vdc6_reg_write(dev, GR_UPDATE, GR_LATCH);
		ret = vdc6_reg_wait_clear(dev, GR_UPDATE, GR_LATCH);
		if (ret == 0) {
			data->front = back;
			vdc6_dirty_sync(cfg, data);
			memcpy(data->stale_rows, data->changed_rows, sizeof(data->stale_rows));
			memset(data->changed_rows, 0, sizeof(data->changed_rows));
		}
	}
out:
	k_mutex_unlock(&data->lock);
	return ret;
}

static int vdc6_read(const struct device *dev, const uint16_t x, const uint16_t y,
		     const struct display_buffer_descriptor *desc, void *buf)
{
	const struct vdc6_config *cfg = dev->config;
	struct vdc6_data *data = dev->data;
	int ret = vdc6_validate_buffer(cfg->width, cfg->height, x, y, cfg->input_pixel_format, desc,
				       buf);

	if (ret != 0) {
		return ret;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->fault) {
		k_mutex_unlock(&data->lock);
		return -EIO;
	}

	const uint8_t *front =
		(CONFIG_RENESAS_RZA2M_VDC6_FB_NUM == 0) ? data->scanout : cfg->buffers[data->front];

	if (front == NULL) {
		/* FB_NUM 0 before the first frame: there is nothing to read back yet. */
		k_mutex_unlock(&data->lock);
		return -ENODATA;
	}

	size_t pitch = vdc6_row_bytes(desc->pitch, cfg->input_pixel_format);

	for (uint16_t row = 0U; row < desc->height; row++) {
		uint8_t *dst = (uint8_t *)buf + row * pitch;
		const uint8_t *src = front + ((size_t)y + row) * cfg->stride;

		if (vdc6_is_mono(cfg->input_pixel_format)) {
			vdc6_copy_bits(dst, 0U, src, x, desc->width);
		} else if (cfg->input_pixel_format == PIXEL_FORMAT_I_4) {
			vdc6_copy_nibbles(dst, 0U, src, x, desc->width);
		} else {
			size_t pixel_size = DISPLAY_BITS_PER_PIXEL(cfg->input_pixel_format) / 8U;

			vdc6_copy_buffer(dst, src + x * pixel_size, desc->width * pixel_size);
		}
	}
	k_mutex_unlock(&data->lock);
	return 0;
}

static void vdc6_get_capabilities(const struct device *dev, struct display_capabilities *caps)
{
	const struct vdc6_config *cfg = dev->config;

	memset(caps, 0, sizeof(*caps));
	caps->x_resolution = cfg->width;
	caps->y_resolution = cfg->height;
	caps->supported_pixel_formats = cfg->supported_formats;
	caps->current_pixel_format = cfg->input_pixel_format;
	if (vdc6_is_mono(cfg->input_pixel_format)) {
		caps->screen_info = SCREEN_INFO_MONO_MSB_FIRST;
	}
	caps->current_orientation = DISPLAY_ORIENTATION_NORMAL;
#if defined(CONFIG_DISPLAY_COLOR_PALETTE)
	if (vdc6_is_indexed(cfg->input_pixel_format)) {
		memcpy(caps->color_palette, cfg->palette,
		       cfg->palette_size * sizeof(cfg->palette[0]));
	}
#endif
}

static int vdc6_wait_clut_bank(const struct device *dev, uint16_t bank)
{
	if (!WAIT_FOR((sys_read16(DEVICE_MMIO_GET(dev) + SYSCNT_CLUT) & GR_CLT_SEL_ST) == bank,
		      UPDATE_TIMEOUT_MS * USEC_PER_MSEC, k_usleep(UPDATE_POLL_INTERVAL_US))) {
		struct vdc6_data *data = dev->data;

		data->fault = true;
		LOG_ERR("CLUT bank switch timed out: expected=%u", bank);
		return -ETIMEDOUT;
	}
	return 0;
}

static int vdc6_init_palette(const struct device *dev)
{
	const struct vdc6_config *cfg = dev->config;
	int ret = vdc6_wait_clut_bank(dev, 0U);

	if (ret != 0) {
		return ret;
	}
	/* GR0 reads bank 0; the CPU window accesses bank 1 (UM 38.1.15). */
	DEVICE_MMIO_NAMED_MAP(dev, clut, K_MEM_CACHE_NONE);
	mm_reg_t palette = DEVICE_MMIO_NAMED_GET(dev, clut);

	for (size_t i = 0U; i < cfg->palette_size; i++) {
		sys_write32(cfg->palette[i], palette + i * sizeof(uint32_t));
	}
	/* The CLUT RAM dummy read is required before switching banks. */
	(void)sys_read32(palette);
	barrier_dmem_fence_full();
	vdc6_reg_write(dev, GR_CLUT, GR_CLT_SEL);
	vdc6_reg_write(dev, GR_UPDATE, GR_P_VEN);
	ret = vdc6_reg_wait_clear(dev, GR_UPDATE, GR_P_VEN);
	return ret == 0 ? vdc6_wait_clut_bank(dev, 1U) : ret;
}

static int vdc6_set_pixel_format(const struct device *dev, const pixel_format_t format)
{
	const struct vdc6_config *cfg = dev->config;

	return format == cfg->input_pixel_format ? 0 : -ENOTSUP;
}

static int vdc6_set_blanking(const struct device *dev, bool blank)
{
	const struct vdc6_config *cfg = dev->config;
	struct vdc6_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->fault) {
		ret = -EIO;
		goto out;
	}
	if (CONFIG_RENESAS_RZA2M_VDC6_FB_NUM == 0 && data->scanout == NULL) {
		/* No frame to scan out yet: keep the background until the first write. */
		data->show_pending = !blank;
		ret = 0;
		goto out;
	}
	if (blank && cfg->backlight.port != NULL) {
		ret = gpio_pin_set_dt(&cfg->backlight, 0);
		if (ret != 0) {
			LOG_ERR("Failed to disable backlight: %d", ret);
			goto out;
		}
	}
	vdc6_reg_write(dev, GR_AB1,
		       FIELD_PREP(GR_DISP_SEL_MASK, blank ? GR_DISP_BACKGROUND : GR_DISP_CURRENT));
	vdc6_reg_write(dev, GR_UPDATE, GR_P_VEN);
	ret = vdc6_reg_wait_clear(dev, GR_UPDATE, GR_P_VEN);
	if (ret == 0 && !blank && cfg->backlight.port != NULL) {
		ret = gpio_pin_set_dt(&cfg->backlight, 1);
		if (ret != 0) {
			LOG_ERR("Failed to enable backlight: %d", ret);
		}
	}
out:
	k_mutex_unlock(&data->lock);
	return ret;
}

static int vdc6_blanking_on(const struct device *dev)
{
	return vdc6_set_blanking(dev, true);
}

static int vdc6_blanking_off(const struct device *dev)
{
	return vdc6_set_blanking(dev, false);
}

static int vdc6_init(const struct device *dev)
{
	const struct vdc6_config *cfg = dev->config;
	struct vdc6_data *data = dev->data;
	uint32_t rate;
	uint64_t hs = (uint64_t)cfg->hsync + cfg->hback;
	uint64_t vs = (uint64_t)cfg->vsync + cfg->vback;
	uint64_t ht = hs + cfg->width + cfg->hfront;
	uint64_t vt = vs + cfg->height + cfg->vfront;
	int ret;
	bool is_yuyv = cfg->input_pixel_format == PIXEL_FORMAT_YUYV;

	if (cfg->pixel_format != PIXEL_FORMAT_RGB_888) {
		LOG_ERR("Unsupported output pixel format: %u (only RGB888 is supported)",
			cfg->pixel_format);
		return -ENOTSUP;
	}
	if (cfg->input_pixel_format != PIXEL_FORMAT_RGB_565 &&
	    cfg->input_pixel_format != PIXEL_FORMAT_XRGB_8888 && !is_yuyv &&
	    !vdc6_is_indexed(cfg->input_pixel_format) && !vdc6_is_mono(cfg->input_pixel_format)) {
		LOG_ERR("Unsupported input pixel format: %u", cfg->input_pixel_format);
		return -EINVAL;
	}
	if (is_yuyv && (cfg->width & 1U) != 0U) {
		LOG_ERR("YUYV requires an even display width");
		return -EINVAL;
	}
	if (cfg->width < VDC6_WIDTH_MIN || cfg->height == 0U || cfg->hsync == 0U ||
	    cfg->vsync == 0U) {
		LOG_ERR("Invalid dimensions or sync: width=%u height=%u hsync=%u vsync=%u",
			cfg->width, cfg->height, cfg->hsync, cfg->vsync);
		return -EINVAL;
	}
	if (hs < VDC6_HSTART_MIN || vs < VDC6_VSTART_MIN || hs + cfg->width > VDC6_HEND_MAX ||
	    vs + cfg->height > VDC6_VEND_MAX) {
		LOG_ERR("Active display window outside hardware limits");
		return -EINVAL;
	}
	if (ht > VDC6_HTOTAL_MAX || (ht & 1U) != 0U || vt > VDC6_VTOTAL_MAX) {
		LOG_ERR("Invalid display timing totals");
		return -EINVAL;
	}
	if (cfg->stride > VDC6_STRIDE_MAX ||
	    cfg->stride < vdc6_row_bytes(cfg->width, cfg->input_pixel_format) ||
	    !IS_ALIGNED(cfg->stride, VDC6_FB_ALIGNMENT)) {
		LOG_ERR("Invalid framebuffer stride: %u", cfg->stride);
		return -EINVAL;
	}
	if (ht * vt * 1000U > (uint64_t)cfg->pixel_clock * (UPDATE_TIMEOUT_MS / 2U)) {
		LOG_ERR("Frame period exceeds update timeout budget: pclk=%u", cfg->pixel_clock);
		return -EINVAL;
	}
	if (vdc6_is_indexed(cfg->input_pixel_format)) {
		size_t entries = cfg->input_pixel_format == PIXEL_FORMAT_I_8 ? VDC6_CLUT8_ENTRIES
									     : VDC6_CLUT4_ENTRIES;

		if (!IS_ENABLED(CONFIG_DISPLAY_COLOR_PALETTE) || cfg->palette == NULL ||
		    cfg->palette_size != entries) {
			LOG_ERR("Invalid palette: support required, entries=%zu expected=%zu",
				cfg->palette_size, entries);
			return -EINVAL;
		}
#if defined(CONFIG_DISPLAY_COLOR_PALETTE)
		if (entries > CONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE) {
			LOG_ERR("Palette capacity too small: %d < %zu",
				CONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE, entries);
			return -EINVAL;
		}
#endif
		for (size_t i = 0U; i < cfg->palette_size; i++) {
			if ((cfg->palette[i] & VDC6_PALETTE_ALPHA) != VDC6_PALETTE_ALPHA) {
				LOG_ERR("Non-opaque palette entry: index=%zu value=0x%08x", i,
					cfg->palette[i]);
				return -EINVAL;
			}
		}
	}
	if (!device_is_ready(cfg->clock)) {
		LOG_ERR("Clock device is not ready");
		return -ENODEV;
	}
	ret = clock_control_get_rate(cfg->clock, (clock_control_subsys_t)&cfg->clock_id, &rate);
	if (ret != 0) {
		LOG_ERR("Failed to get clock rate: %d", ret);
		return ret;
	}
	int divider = vdc6_clock_divider(rate, cfg->pixel_clock);

	if (divider < 0) {
		LOG_ERR("Unsupported pixel clock: source=%u requested=%u", rate, cfg->pixel_clock);
		return divider;
	}
	if (cfg->backlight.port != NULL) {
		if (!gpio_is_ready_dt(&cfg->backlight)) {
			LOG_ERR("Backlight GPIO device is not ready");
			return -ENODEV;
		}
		ret = gpio_pin_configure_dt(&cfg->backlight, GPIO_OUTPUT_INACTIVE);
		if (ret != 0) {
			LOG_ERR("Failed to configure backlight GPIO: %d", ret);
			return ret;
		}
	}
	ret = clock_control_on(cfg->clock, (clock_control_subsys_t)&cfg->clock_id);
	if (ret != 0) {
		LOG_ERR("Failed to enable clock: %d", ret);
		return ret;
	}
	ret = pinctrl_apply_state(cfg->pinctrl, PINCTRL_STATE_DEFAULT);
	if (ret != 0) {
		LOG_ERR("Failed to apply pinctrl state: %d", ret);
		return ret;
	}
	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);
	k_mutex_init(&data->lock);
	if (CONFIG_RENESAS_RZA2M_VDC6_FB_NUM == 2) {
		memset(cfg->buffers[0], 0, (size_t)cfg->stride * cfg->height);
		memset(cfg->buffers[1], 0, (size_t)cfg->stride * cfg->height);
		if (is_yuyv) {
			/* Neutral chroma makes the initial YUYV framebuffer black. */
			for (size_t i = 1U; i < (size_t)cfg->stride * cfg->height; i += 2U) {
				cfg->buffers[0][i] = 128U;
				cfg->buffers[1][i] = 128U;
			}
		}
		sys_cache_data_flush_range(cfg->buffers[0], (size_t)cfg->stride * cfg->height);
		sys_cache_data_flush_range(cfg->buffers[1], (size_t)cfg->stride * cfg->height);
	}

	mm_reg_t base = DEVICE_MMIO_GET(dev);

	sys_write16(0U, base + PANEL_CLK);
	vdc6_reg_write(dev, INP_SEL_CNT, 0U);
	uint16_t panel_clock = FIELD_PREP(PANEL_ICKSEL_MASK, PANEL_ICKSEL_P1) |
			       FIELD_PREP(PANEL_DCDR_MASK, divider);

	sys_write16(panel_clock, base + PANEL_CLK);
	sys_write16(panel_clock | PANEL_ICKEN, base + PANEL_CLK);
	vdc6_reg_write(dev, SC_FRC1, FIELD_PREP(SC_RES_VMASK_MASK, SC_RES_VMASK_RESET));
	vdc6_reg_write(dev, SC_FRC2, FIELD_PREP(SC_RES_VLACK_MASK, UINT16_MAX));
	vdc6_reg_write(dev, SC_FRC3, SC_RES_VS_INTERNAL);
	vdc6_reg_write(dev, SC_FRC4,
		       FIELD_PREP(SC_RES_FV_MASK, vt - 1U) | FIELD_PREP(SC_RES_FH_MASK, ht - 1U));
	vdc6_reg_write(dev, SC_FRC5, SC_RES_FLD_DLY_ONE_FRAME);
	vdc6_reg_write(dev, SC_FRC6,
		       FIELD_PREP(SC_RES_F_VS_MASK, vs) |
			       FIELD_PREP(SC_RES_F_VW_MASK, cfg->height));
	vdc6_reg_write(dev, SC_FRC7,
		       FIELD_PREP(SC_RES_F_HS_MASK, hs) | FIELD_PREP(SC_RES_F_HW_MASK, cfg->width));
	vdc6_reg_write(dev, SC_US8, SC_RES_IBUS_SYNC_GRAPHICS);
	vdc6_reg_write(dev, VIN_AB1, FIELD_PREP(GR_DISP_SEL_MASK, GR_DISP_LOWER_LAYER));
	vdc6_reg_write(dev, VIN_UPDATE, VIN_UPDATE_NOW | GR_P_VEN);
	vdc6_reg_write(dev, GR_FLM_RD, GR_R_ENB);
	vdc6_reg_write(dev, GR_FLM1, FIELD_PREP(GR_FLM_SEL_MASK, GR_FLM_SEL_FLM_NUM));
	/* FB_NUM 0: GR_FLM2 is set by the first write; the background is shown until then. */
	vdc6_reg_write(dev, GR_FLM2, (uint32_t)(uintptr_t)cfg->buffers[0]);
	vdc6_reg_write(dev, GR_FLM3, FIELD_PREP(GR_LN_OFF_MASK, cfg->stride));
	vdc6_reg_write(dev, GR_FLM4, 0U);
	vdc6_reg_write(dev, GR_FLM5,
		       FIELD_PREP(GR_FLM_LNUM_MASK, cfg->height - 1U) | GR_FLM_LOOP_MASK);
	uint32_t format = 0U;
	uint32_t swap = GR_RDSWA_SWAP_ALL;

	if (cfg->input_pixel_format == PIXEL_FORMAT_XRGB_8888) {
		format = GR_FORMAT_RGB888;
		swap = GR_RDSWA_SWAP_32;
	} else if (cfg->input_pixel_format == PIXEL_FORMAT_RGB_565) {
		swap = GR_RDSWA_SWAP_32_16;
	}
	if (is_yuyv) {
		format = GR_FORMAT_YCBCR422;
	}
	if (vdc6_is_indexed(cfg->input_pixel_format)) {
		format = cfg->input_pixel_format == PIXEL_FORMAT_I_8 ? GR_FORMAT_CLUT8
								     : GR_FORMAT_CLUT4;
	}

	/* UM Figures 38.4/38.5: reverse byte order for packed indexed scanout. */
	if (vdc6_is_mono(cfg->input_pixel_format)) {
		bool one_is_white = cfg->input_pixel_format == PIXEL_FORMAT_MONO01;

		format = GR_FORMAT_CLUT1;

		vdc6_reg_write(dev, GR_AB10, one_is_white ? GR_CLUT1_BLACK : GR_CLUT1_WHITE);
		vdc6_reg_write(dev, GR_AB11, one_is_white ? GR_CLUT1_WHITE : GR_CLUT1_BLACK);
	}
	if (vdc6_is_indexed(cfg->input_pixel_format)) {
		vdc6_reg_write(dev, GR_CLUT, 0U);
	}
	vdc6_reg_write(dev, GR_FLM6,
		       FIELD_PREP(GR_HW_MASK, cfg->width - 1U) |
			       FIELD_PREP(GR_FORMAT_MASK, format) |
			       FIELD_PREP(GR_YCC_SWAP_MASK, is_yuyv ? GR_YCC_SWAP_YUYV : 0U) |
			       FIELD_PREP(GR_RDSWA_MASK, swap));
	/* YUYV uses hold interpolation and full-range BT.709 color conversion. */
	vdc6_reg_write(dev, ADJ0_MTX_MODE, is_yuyv ? ADJ_MTX_MODE_YCBCR : ADJ_MTX_MODE_RGB);
	vdc6_reg_write(dev, ADJ0_MTX_YG0,
		       FIELD_PREP(ADJ_MTX_OFFSET_MASK, ADJ_MTX_OFFSET_ZERO) |
			       FIELD_PREP(ADJ_MTX_GAIN_LOW_MASK, ADJ_MTX_GAIN_UNITY));
	vdc6_reg_write(dev, ADJ0_MTX_YG1,
		       is_yuyv ? FIELD_PREP(ADJ_MTX_GAIN_HIGH_MASK, ADJ_MTX_GAIN_G_CB) |
					 FIELD_PREP(ADJ_MTX_GAIN_LOW_MASK, ADJ_MTX_GAIN_G_CR)
			       : 0U);
	vdc6_reg_write(
		dev, ADJ0_MTX_CBB0,
		FIELD_PREP(ADJ_MTX_OFFSET_MASK, ADJ_MTX_OFFSET_ZERO) |
			FIELD_PREP(ADJ_MTX_GAIN_LOW_MASK, is_yuyv ? ADJ_MTX_GAIN_UNITY : 0U));
	vdc6_reg_write(dev, ADJ0_MTX_CBB1,
		       FIELD_PREP(ADJ_MTX_GAIN_HIGH_MASK,
				  is_yuyv ? ADJ_MTX_GAIN_B_CB : ADJ_MTX_GAIN_UNITY));
	vdc6_reg_write(
		dev, ADJ0_MTX_CRR0,
		FIELD_PREP(ADJ_MTX_OFFSET_MASK, ADJ_MTX_OFFSET_ZERO) |
			FIELD_PREP(ADJ_MTX_GAIN_LOW_MASK, is_yuyv ? ADJ_MTX_GAIN_UNITY : 0U));
	vdc6_reg_write(dev, ADJ0_MTX_CRR1,
		       FIELD_PREP(ADJ_MTX_GAIN_LOW_MASK,
				  is_yuyv ? ADJ_MTX_GAIN_R_CR : ADJ_MTX_GAIN_UNITY));
	/* The background passes through ADJ0 along with the framebuffer pixels. */
	vdc6_reg_write(dev, GR_BASE, is_yuyv ? GR_BASE_YCBCR_BLACK : 0U);
	vdc6_reg_write(dev, GR_AB1, FIELD_PREP(GR_DISP_SEL_MASK, GR_DISP_BACKGROUND));
	vdc6_reg_write(dev, GR_AB2,
		       FIELD_PREP(GR_GRC_VS_MASK, vs) | FIELD_PREP(GR_GRC_VW_MASK, cfg->height));
	vdc6_reg_write(dev, GR_AB3,
		       FIELD_PREP(GR_GRC_HS_MASK, hs) | FIELD_PREP(GR_GRC_HW_MASK, cfg->width));
	vdc6_reg_write(dev, GR_AB7, GR_AB7_RESERVED_ONES);
	vdc6_reg_write(dev, GR2_AB1, FIELD_PREP(GR_DISP_SEL_MASK, GR_DISP_LOWER_LAYER));
	vdc6_reg_write(dev, GR3_AB1, FIELD_PREP(GR_DISP_SEL_MASK, GR_DISP_LOWER_LAYER));
	vdc6_reg_write(dev, GR2_UPDATE, GR_P_VEN);
	vdc6_reg_write(dev, GR3_UPDATE, GR_P_VEN);
	vdc6_reg_write(dev, TCON_TIM, FIELD_PREP(TCON_HALF_MASK, ht / 2U));
	/* Vertical TCON pulses use half-line units. */
	vdc6_reg_write(dev, TCON_STVA1, FIELD_PREP(TCON_PULSE_WIDTH_MASK, cfg->vsync * 2U));
	vdc6_reg_write(dev, TCON_STVA2,
		       FIELD_PREP(TCON_SEL_MASK, TCON_SEL_VS) |
			       (cfg->vsync_high ? 0U : TCON_INVERT));
	vdc6_reg_write(dev, TCON_STVB1,
		       FIELD_PREP(TCON_PULSE_START_MASK, vs * 2U) |
			       FIELD_PREP(TCON_PULSE_WIDTH_MASK, cfg->height * 2U));
	vdc6_reg_write(dev, TCON_STVB2, FIELD_PREP(TCON_SEL_MASK, TCON_SEL_VE));
	vdc6_reg_write(dev, TCON_STH1, FIELD_PREP(TCON_PULSE_WIDTH_MASK, cfg->hsync));
	vdc6_reg_write(dev, TCON_STH2,
		       FIELD_PREP(TCON_SEL_MASK, TCON_SEL_HS) |
			       (cfg->hsync_high ? 0U : TCON_INVERT));
	vdc6_reg_write(dev, TCON_STB1,
		       FIELD_PREP(TCON_PULSE_START_MASK, hs) |
			       FIELD_PREP(TCON_PULSE_WIDTH_MASK, cfg->width));
	vdc6_reg_write(dev, TCON_STB2, FIELD_PREP(TCON_SEL_MASK, TCON_SEL_HS));
	/* TCON4 outputs DE; TCON3 outputs HS if selected by the board pinctrl. */
	vdc6_reg_write(dev, TCON_CPV2, FIELD_PREP(TCON_SEL_MASK, TCON_SEL_DE));
	vdc6_reg_write(dev, TCON_DE, cfg->de_high ? 0U : TCON_DE_INVERT);
	vdc6_reg_write(dev, OUT_SET,
		       OUT_SET_RESERVED_ONES | FIELD_PREP(OUT_FORMAT_MASK, OUT_FORMAT_RGB888));
	vdc6_reg_write(dev, OUT_BRIGHT1, FIELD_PREP(OUT_PBRT_G_MASK, OUT_PBRT_ZERO));
	vdc6_reg_write(dev, OUT_BRIGHT2,
		       FIELD_PREP(OUT_PBRT_B_MASK, OUT_PBRT_ZERO) |
			       FIELD_PREP(OUT_PBRT_R_MASK, OUT_PBRT_ZERO));
	vdc6_reg_write(dev, OUT_CONTRAST,
		       FIELD_PREP(OUT_CONT_G_MASK, OUT_CONT_UNITY) |
			       FIELD_PREP(OUT_CONT_B_MASK, OUT_CONT_UNITY) |
			       FIELD_PREP(OUT_CONT_R_MASK, OUT_CONT_UNITY));
	/* Preserve the documented 2x2 dither pattern while selecting RGB888 truncation. */
	vdc6_reg_write(dev, OUT_PDTHA,
		       FIELD_PREP(OUT_PDTH_SEL_MASK, OUT_PDTH_TRUNCATE) |
			       FIELD_PREP(OUT_PDTH_FORMAT_MASK, OUT_FORMAT_RGB888) |
			       FIELD_PREP(OUT_PDTH_PA_MASK, 3U) | FIELD_PREP(OUT_PDTH_PB_MASK, 0U) |
			       FIELD_PREP(OUT_PDTH_PC_MASK, 2U) | FIELD_PREP(OUT_PDTH_PD_MASK, 1U));
	vdc6_reg_write(dev, OUT_CLK_PHASE,
		       (cfg->data_rising ? 0U : OUT_LCD_FALLING) |
			       (cfg->sync_rising ? 0U : OUT_TCON_FALLING_MASK));
	vdc6_reg_write(dev, SC_UPDATE, SC_SCL0_VEN_D | SC_SCL0_UPDATE_NOW | SC_SCL0_VEN_B);
	vdc6_reg_write(dev, ADJ0_UPDATE, ADJ0_VEN);
	vdc6_reg_write(dev, GR_UPDATE, GR_UPDATE_NOW | GR_LATCH);
	vdc6_reg_write(dev, TCON_UPDATE, TCON_VEN);
	vdc6_reg_write(dev, OUT_UPDATE, OUTCNT_VEN);
	ret = vdc6_reg_wait_clear(dev, GR_UPDATE, GR_UPDATE_NOW | GR_LATCH);
	if (ret == 0 && vdc6_is_indexed(cfg->input_pixel_format)) {
		ret = vdc6_init_palette(dev);
	}
	return ret;
}

static DEVICE_API(display, vdc6_api) = {
	.write = vdc6_write,
	.read = vdc6_read,
	.get_capabilities = vdc6_get_capabilities,
	.set_pixel_format = vdc6_set_pixel_format,
	.blanking_on = vdc6_blanking_on,
	.blanking_off = vdc6_blanking_off,
};

#define TIMING(n, prop) DT_PROP(DT_INST_CHILD(n, display_timings), prop)
#define STRIDE(n)                                                                                  \
	ROUND_UP(DIV_ROUND_UP(DT_INST_PROP(n, width) *                                             \
				      DISPLAY_BITS_PER_PIXEL(DT_INST_PROP(n, input_pixel_format)), \
			      8U),                                                                 \
		 VDC6_FB_ALIGNMENT)
#if CONFIG_RENESAS_RZA2M_VDC6_FB_NUM == 2
#define VDC6_FB_DEFINE(n)                                                                          \
	static uint8_t fb##n[2][STRIDE(n) * DT_INST_PROP(n, height)] __aligned(VDC6_FB_ALIGNMENT);
#define VDC6_FB_INIT(n) {fb##n[0], fb##n[1]}
#else
#define VDC6_FB_DEFINE(n)
#define VDC6_FB_INIT(n) {NULL, NULL}
#endif
#define VDC6_DEFINE(n)                                                                             \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static const uint32_t palette##n[] =                                                       \
		DT_PROP_OR(DT_INST_CHILD(n, color_palette), colors, {0});                          \
	VDC6_FB_DEFINE(n)                                                                          \
	static struct vdc6_data data##n;                                                           \
	static const struct vdc6_config config##n = {                                              \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		DEVICE_MMIO_NAMED_ROM_INIT_BY_NAME(clut, DT_DRV_INST(n)),                          \
		.palette = palette##n,                                                             \
		.palette_size = DT_PROP_LEN_OR(DT_INST_CHILD(n, color_palette), colors, 0),        \
		.clock = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                    \
		.clock_id = DT_INST_CLOCKS_CELL(n, clk_id),                                        \
		.pinctrl = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                      \
		.backlight = GPIO_DT_SPEC_INST_GET_OR(n, backlight_gpios, {0}),                    \
		.buffers = VDC6_FB_INIT(n),                                                        \
		.width = DT_INST_PROP(n, width),                                                   \
		.height = DT_INST_PROP(n, height),                                                 \
		.stride = STRIDE(n),                                                               \
		.input_pixel_format = DT_INST_PROP(n, input_pixel_format),                         \
		.pixel_format = DT_INST_PROP(n, pixel_format),                                     \
		.supported_formats = {DT_INST_PROP(n, input_pixel_format), 0U},                    \
		.pixel_clock = TIMING(n, clock_frequency),                                         \
		.hsync = TIMING(n, hsync_len),                                                     \
		.hback = TIMING(n, hback_porch),                                                   \
		.hfront = TIMING(n, hfront_porch),                                                 \
		.vsync = TIMING(n, vsync_len),                                                     \
		.vback = TIMING(n, vback_porch),                                                   \
		.vfront = TIMING(n, vfront_porch),                                                 \
		.hsync_high = TIMING(n, hsync_active),                                             \
		.vsync_high = TIMING(n, vsync_active),                                             \
		.de_high = TIMING(n, de_active),                                                   \
		.data_rising = TIMING(n, pixelclk_active),                                         \
		.sync_rising = DT_PROP_OR(DT_INST_CHILD(n, display_timings), syncclk_active,       \
					  TIMING(n, pixelclk_active)),                             \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, vdc6_init, NULL, &data##n, &config##n, POST_KERNEL,               \
			      CONFIG_DISPLAY_INIT_PRIORITY, &vdc6_api);

DT_INST_FOREACH_STATUS_OKAY(VDC6_DEFINE)
