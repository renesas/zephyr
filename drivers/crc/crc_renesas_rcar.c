/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(renesas_rcar_crc, CONFIG_CRC_LOG_LEVEL);

#include <errno.h>
#include <zephyr/drivers/crc.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/renesas_rcar_generic.h>
#include <zephyr/sys/bit_rev.h>

#include "r_crc.h"

#define DT_DRV_COMPAT renesas_rcar_kcrc

#ifdef CRC8_SAE_J1850_POLY
#undef CRC8_SAE_J1850_POLY
#endif

#ifdef CRC8_2F_POLY
#undef CRC8_2F_POLY
#endif

#define CRC8_SAE_J1850_POLY 0x1D
#define CRC8_2F_POLY        0x2F

struct crc_renesas_rcar_cfg {
	const struct device *clock_dev;
	rcar_generic_clk_t mod_clk;
};

struct crc_renesas_rcar_data {
	crc_instance_ctrl_t ctrl;
	crc_input_t input_data;
	crc_cfg_t crc_config;
	crc_ctl_reg_t crc_format_config;
	crc_extended_cfg_t crc_ext_config;
	uint32_t valid_bit_mask;
	struct k_sem sem;
};

static void crc_lock(const struct device *dev)
{
	struct crc_renesas_rcar_data *data = dev->data;

	k_sem_take(&data->sem, K_FOREVER);
}

static void crc_unlock(const struct device *dev)
{
	struct crc_renesas_rcar_data *data = dev->data;

	k_sem_give(&data->sem);
}

static int crc_set_config(const struct device *dev, struct crc_ctx *ctx)
{
	fsp_err_t err;
	struct crc_renesas_rcar_data *data = dev->data;
	crc_cfg_t *crc_cfg = &data->crc_config;
	crc_extended_cfg_t *p_extend = &data->crc_ext_config;
	crc_ctl_reg_t *p_ctl = &data->crc_format_config;

	switch (ctx->type) {
	case CRC8:
	case CRC8_CCITT:
	case CRC8_ROHC: {
		if ((ctx->polynomial != CRC8_POLY) && ((ctx->polynomial != CRC8_SAE_J1850_POLY) &&
						       (ctx->polynomial != CRC8_2F_POLY))) {
			LOG_ERR("poly 0x%x is not supported in 8-bit type", ctx->polynomial);
			return -EINVAL;
		}
		p_extend->xor_mask = 0x0U;
		p_ctl->poly_size = CRC_POLYNOMIAL_SIZE_8_BITS;
		data->valid_bit_mask = 0xFFU;
		p_extend->dout =
			((ctx->reversed & CRC_FLAG_REVERSE_OUTPUT) ? sys_bit_rev8(ctx->seed)
								   : ctx->seed) &
			data->valid_bit_mask;
		break;
	}
	case CRC16:
	case CRC16_ANSI:
	case CRC16_CCITT:
	case CRC16_ITU_T: {
		if ((ctx->polynomial != CRC16_POLY) && (ctx->polynomial != CRC16_CCITT_POLY)) {
			LOG_ERR("poly 0x%x is invalid in CRC16 types", ctx->polynomial);
			return -EINVAL;
		}
		p_extend->xor_mask = 0x0U;
		p_ctl->poly_size = CRC_POLYNOMIAL_SIZE_16_BITS;
		data->valid_bit_mask = 0xFFFFU;
		p_extend->dout =
			((ctx->reversed & CRC_FLAG_REVERSE_OUTPUT) ? sys_bit_rev16(ctx->seed)
								   : ctx->seed) &
			data->valid_bit_mask;
		break;
	}
	case CRC32_C: {
		if (ctx->polynomial != CRC32C_POLY) {
			LOG_ERR("poly 0x%x is invalid in CRC32-C", ctx->polynomial);
			return -EINVAL;
		}
		p_extend->xor_mask = 0x0U;
		p_ctl->poly_size = CRC_POLYNOMIAL_SIZE_32_BITS;
		data->valid_bit_mask = 0xFFFFFFFFU;
		p_extend->dout =
			((ctx->reversed & CRC_FLAG_REVERSE_OUTPUT) ? sys_bit_rev32(ctx->seed)
								   : ctx->seed) &
			data->valid_bit_mask;
		break;
	}
	case CRC32_IEEE: {
		if (ctx->polynomial != CRC32_IEEE_POLY) {
			LOG_ERR("poly 0x%x is invalid in CRC32-IEEE", ctx->polynomial);
			return -EINVAL;
		}
		p_extend->xor_mask = 0xFFFFFFFFU;
		p_ctl->poly_size = CRC_POLYNOMIAL_SIZE_32_BITS;
		data->valid_bit_mask = 0xFFFFFFFFU;
		p_extend->dout =
			((ctx->reversed & CRC_FLAG_REVERSE_OUTPUT) ? sys_bit_rev32(ctx->seed)
								   : ctx->seed) &
			data->valid_bit_mask;
		break;
	}
	default:
		LOG_ERR("crc type %d is not supported", ctx->type);
		return -ENOTSUP;
	}

	p_extend->poly = ctx->polynomial;
	crc_cfg->bit_order = CRC_BIT_ORDER_LMS_MSB;
	p_ctl->output_mode = (crc_output_mode_t)(((ctx->reversed & CRC_FLAG_REVERSE_OUTPUT) != 0)
							 ? CRC_OUTPUT_MODE_REFLECT
							 : CRC_OUTPUT_MODE_NORMAL);
	p_ctl->input_mode = (crc_input_mode_t)(((ctx->reversed & CRC_FLAG_REVERSE_INPUT) != 0)
						       ? CRC_INPUT_MODE_REFLECT
						       : CRC_INPUT_MODE_NORMAL);

	err = R_CRC_Open(&data->ctrl, crc_cfg);
	if (err != FSP_SUCCESS) {
		LOG_ERR("Failed to Open CRC");
		ctx->state = CRC_STATE_IDLE;
		return -EINVAL;
	}

	return 0;
}

static int crc_renesas_rcar_begin(const struct device *dev, struct crc_ctx *ctx)
{
	int ret;

	if ((ctx == NULL) || (ctx->state != CRC_STATE_IDLE)) {
		LOG_ERR("ctx not valid");
		return -EINVAL;
	}

	crc_lock(dev);

	ret = crc_set_config(dev, ctx);
	if (ret != 0) {
		crc_unlock(dev);
		return ret;
	}

	ctx->state = CRC_STATE_IN_PROGRESS;

	return 0;
}

static int crc_renesas_rcar_update(const struct device *dev, struct crc_ctx *ctx,
				   const void *buffer, size_t bufsize)
{
	struct crc_renesas_rcar_data *data = dev->data;
	uint32_t result;
	fsp_err_t err;

	/* Ensure CRC calculation has been initialized by crc_begin() */
	if (ctx->state == CRC_STATE_IDLE) {
		LOG_ERR("CRC is not started");
		return -EINVAL;
	}

	if (bufsize == 0) {
		return 0;
	}

	data->input_data.num_bytes = bufsize;
	data->input_data.p_input_buffer = (const uint8_t *)buffer;

	err = R_CRC_Calculate(&data->ctrl, &data->input_data, &result);
	if (err != FSP_SUCCESS) {
		LOG_ERR("Failed to set data to calculate CRC");
		ctx->state = CRC_STATE_IDLE;
		/* Best-effort cleanup; preserve the original calculation error. */
		(void)R_CRC_Close(&data->ctrl);
		crc_unlock(dev);
		return -EINVAL;
	}

	ctx->result = (crc_result_t)(result & data->valid_bit_mask);

	return 0;
}

static int crc_renesas_rcar_finish(const struct device *dev, struct crc_ctx *ctx)
{
	struct crc_renesas_rcar_data *data = dev->data;
	uint32_t result;
	fsp_err_t err;
	int ret = 0;

	if (ctx->state == CRC_STATE_IDLE) {
		LOG_ERR("CRC not working, nothing to finish");
		return -EINVAL;
	}

	err = R_CRC_CalculatedValueGet(&data->ctrl, &result);
	if (err != FSP_SUCCESS) {
		LOG_ERR("Failed to get the calculated CRC value");
		ret = -EINVAL;
	}

	if (err == FSP_SUCCESS) {
		ctx->result = (crc_result_t)(result & data->valid_bit_mask);
	}

	err = R_CRC_Close(&data->ctrl);
	if (err != FSP_SUCCESS) {
		LOG_ERR("Failed to Close CRC");
		ret = -EINVAL;
	}

	ctx->state = CRC_STATE_IDLE;
	crc_unlock(dev);

	return ret;
}

static int crc_rcar_init(const struct device *dev)
{
	const struct crc_renesas_rcar_cfg *config = dev->config;
	struct crc_renesas_rcar_data *data = dev->data;
	int ret;

	if (!device_is_ready(config->clock_dev)) {
		LOG_ERR("Clock device for CRC is not ready");
		return -ENODEV;
	}

	ret = clock_control_on(config->clock_dev, RCAR_CLOCK_SUBSYS(config->mod_clk));
	if (ret < 0) {
		LOG_ERR("Failed to turn on clock for CRC");
		return ret;
	}

	k_sem_init(&data->sem, 1, 1);

	return 0;
}

static DEVICE_API(crc, crc_renesas_rcar_driver_api) = {
	.begin = crc_renesas_rcar_begin,
	.update = crc_renesas_rcar_update,
	.finish = crc_renesas_rcar_finish,
};

#define CRC_RCAR_INIT_CFG(idx)                                                                     \
	static const struct crc_renesas_rcar_cfg crc_renesas_rcar_cfg_##idx = {                    \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(idx)),                              \
		.mod_clk = RCAR_DT_INST_CLOCKS_CELL_BY_IDX(idx, 0),                                \
	};

#define CRC_RCAR_INIT(idx)                                                                         \
	CRC_RCAR_INIT_CFG(idx)                                                                     \
	static struct crc_renesas_rcar_data crc_renesas_rcar_data_##idx = {                        \
		.input_data =                                                                      \
			{                                                                          \
				.num_bytes = 4U,                                                   \
				.p_input_buffer = NULL,                                            \
			},                                                                         \
		.crc_format_config =                                                               \
			{                                                                          \
				.input_data_size = CRC_INPUT_DATA_SIZE_8_BITS,                     \
				.input_mode = CRC_INPUT_MODE_NORMAL,                               \
				.output_mode = CRC_OUTPUT_MODE_NORMAL,                             \
				.poly_size = CRC_POLYNOMIAL_SIZE_32_BITS,                          \
			},                                                                         \
		.crc_ext_config =                                                                  \
			{                                                                          \
				.control_reg = &crc_renesas_rcar_data_##idx.crc_format_config,     \
				.poly = CRC32_IEEE_POLY,                                           \
				.dout = 0U,                                                        \
				.xor_mask = 0xFFFFFFFFU,                                           \
				.calculation_mode = CRC_CALCULATION_MODE_CONTINUOUS,               \
			},                                                                         \
		.crc_config =                                                                      \
			{                                                                          \
				.channel = DT_INST_PROP(idx, channel),                             \
				.bit_order = CRC_BIT_ORDER_LMS_MSB,                                \
				.p_extend = &crc_renesas_rcar_data_##idx.crc_ext_config,           \
			},                                                                         \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(idx, &crc_rcar_init, NULL, &crc_renesas_rcar_data_##idx,             \
			      &crc_renesas_rcar_cfg_##idx, POST_KERNEL,                            \
			      CONFIG_CRC_DRIVER_INIT_PRIORITY, &crc_renesas_rcar_driver_api);

DT_INST_FOREACH_STATUS_OKAY(CRC_RCAR_INIT)
