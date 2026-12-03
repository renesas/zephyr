/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT renesas_rcar_scu

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "renesas_rcar_scu.h"
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/renesas_rcar_generic.h>

#include <r_scu.h>

LOG_MODULE_REGISTER(renesas_rcar_scu, CONFIG_AUDIO_SCU_RENESAS_RCAR_LOG_LEVEL);

/*
 * The public header defines its own types and constants. The driver passes them to the HAL
 * without translation tables, so their values must be the same as the values of the HAL.
 */
#define RCAR_SCU_SAME(a, b) BUILD_ASSERT((int64_t)(a) == (int64_t)(b), #a " differs from " #b)

RCAR_SCU_SAME(RCAR_SCU_SRC_COUNT, SCU_SRC_CHANNEL_COUNT);
RCAR_SCU_SAME(RCAR_SCU_CMD_COUNT, SCU_CMD_CHANNEL_COUNT);
RCAR_SCU_SAME(RCAR_SCU_MAX_CHANNELS, SCU_AUDIO_CHANNEL_MAX);
RCAR_SCU_SAME(RCAR_SCU_MAX_MIX_INPUTS, SCU_MIX_INPUT_COUNT);
RCAR_SCU_SAME(RCAR_SCU_CTU_INPUT_COUNT, SCU_CTU_INPUT_COUNT);
RCAR_SCU_SAME(RCAR_SCU_DMACPP_CHANNEL_COUNT, SCU_DMACPP_LINK_COUNT);
RCAR_SCU_SAME(RCAR_SCU_SRC_MASK_ALL, SCU_SRC_MASK_ALL);
RCAR_SCU_SAME(RCAR_SCU_CMD_MASK_ALL, SCU_CMD_MASK_ALL);

RCAR_SCU_SAME(RCAR_SCU_EVENT_NONE, SCU_EVENT_NONE);
RCAR_SCU_SAME(RCAR_SCU_EVENT_SRC_OUT_OVERFLOW, SCU_EVENT_SRC_OUT_OVERFLOW);
RCAR_SCU_SAME(RCAR_SCU_EVENT_SRC_IN_UNDERFLOW, SCU_EVENT_SRC_IN_UNDERFLOW);
RCAR_SCU_SAME(RCAR_SCU_EVENT_SRC_IN_OVERFLOW, SCU_EVENT_SRC_IN_OVERFLOW);
RCAR_SCU_SAME(RCAR_SCU_EVENT_SRC_OUT_UNDERFLOW, SCU_EVENT_SRC_OUT_UNDERFLOW);
RCAR_SCU_SAME(RCAR_SCU_EVENT_CMD_OUT_OVERFLOW, SCU_EVENT_CMD_OUT_OVERFLOW);
RCAR_SCU_SAME(RCAR_SCU_EVENT_DVC_ZERO_CROSS, SCU_EVENT_DVC_ZERO_CROSS);
RCAR_SCU_SAME(RCAR_SCU_EVENT_DVC_RAMP_LEVEL, SCU_EVENT_DVC_RAMP_LEVEL);
RCAR_SCU_SAME(RCAR_SCU_EVENT_DVC_RAMP_MUTE, SCU_EVENT_DVC_RAMP_MUTE);
RCAR_SCU_SAME(RCAR_SCU_EVENT_ALL_MASK, SCU_EVENT_ALL_MASK);

RCAR_SCU_SAME(RCAR_SCU_TIMING_AUDIO_CLKA, SCU_TIMING_AUDIO_CLKA);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AUDIO_CLKB, SCU_TIMING_AUDIO_CLKB);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AUDIO_CLKC, SCU_TIMING_AUDIO_CLKC);
RCAR_SCU_SAME(RCAR_SCU_TIMING_BRGA, SCU_TIMING_BRGA);
RCAR_SCU_SAME(RCAR_SCU_TIMING_BRGB, SCU_TIMING_BRGB);
RCAR_SCU_SAME(RCAR_SCU_TIMING_SSI_WS0, SCU_TIMING_SSI_WS0);
RCAR_SCU_SAME(RCAR_SCU_TIMING_SSI_WS1, SCU_TIMING_SSI_WS1);
RCAR_SCU_SAME(RCAR_SCU_TIMING_SSI_WS2, SCU_TIMING_SSI_WS2);
RCAR_SCU_SAME(RCAR_SCU_TIMING_SSI_WS3, SCU_TIMING_SSI_WS3);
RCAR_SCU_SAME(RCAR_SCU_TIMING_SSI_WS4, SCU_TIMING_SSI_WS4);
RCAR_SCU_SAME(RCAR_SCU_TIMING_SSI_WS5, SCU_TIMING_SSI_WS5);
RCAR_SCU_SAME(RCAR_SCU_TIMING_SSI_WS6, SCU_TIMING_SSI_WS6);
RCAR_SCU_SAME(RCAR_SCU_TIMING_SSI_WS7, SCU_TIMING_SSI_WS7);
RCAR_SCU_SAME(RCAR_SCU_TIMING_SSI_WS9, SCU_TIMING_SSI_WS9);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AVB0, SCU_TIMING_AVB0);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AVB1, SCU_TIMING_AVB1);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AVB2, SCU_TIMING_AVB2);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AVB3, SCU_TIMING_AVB3);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AVB4, SCU_TIMING_AVB4);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AVB5, SCU_TIMING_AVB5);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AVB6, SCU_TIMING_AVB6);
RCAR_SCU_SAME(RCAR_SCU_TIMING_AVB7, SCU_TIMING_AVB7);

RCAR_SCU_SAME(RCAR_SCU_BIT_WIDTH_8, SCU_AUDIO_BIT_WIDTH_8);
RCAR_SCU_SAME(RCAR_SCU_BIT_WIDTH_16, SCU_AUDIO_BIT_WIDTH_16);
RCAR_SCU_SAME(RCAR_SCU_BIT_WIDTH_18, SCU_AUDIO_BIT_WIDTH_18);
RCAR_SCU_SAME(RCAR_SCU_BIT_WIDTH_20, SCU_AUDIO_BIT_WIDTH_20);
RCAR_SCU_SAME(RCAR_SCU_BIT_WIDTH_22, SCU_AUDIO_BIT_WIDTH_22);
RCAR_SCU_SAME(RCAR_SCU_BIT_WIDTH_24, SCU_AUDIO_BIT_WIDTH_24);

RCAR_SCU_SAME(RCAR_SCU_CMD_CASE_CTU_MIX_DVC, SCU_CMD_CASE_CTU_MIX_DVC);
RCAR_SCU_SAME(RCAR_SCU_CMD_CASE_INPUT0_DVC, SCU_CMD_CASE_INPUT0_DVC);
RCAR_SCU_SAME(RCAR_SCU_CMD_CASE_INPUT1_DVC, SCU_CMD_CASE_INPUT1_DVC);
RCAR_SCU_SAME(RCAR_SCU_CMD_CASE_INPUT2_DVC, SCU_CMD_CASE_INPUT2_DVC);
RCAR_SCU_SAME(RCAR_SCU_CMD_CASE_INPUT3_DVC, SCU_CMD_CASE_INPUT3_DVC);

RCAR_SCU_SAME(RCAR_SCU_MIX_MODE_STEP, SCU_MIX_MODE_STEP);
RCAR_SCU_SAME(RCAR_SCU_MIX_MODE_RAMP, SCU_MIX_MODE_RAMP);

/* One SCU input clock. Same layout as the clocks of the SSI and ADG drivers. */
struct rcar_scu_clock {
	const struct device *dev; /* clock controller */
	rcar_generic_clk_t cpg;           /* clock identifier from the clocks property */
};

/*
 * Maximum number of clocks supported by this initialization path.
 * The supplied SCU0 and SCU1 nodes each declare 15 clocks.
 */
#define RCAR_SCU_MAX_CLOCKS 15U

struct rcar_scu_named_clock {
	struct rcar_scu_clock clk;
	const char *name;
};

/*
 * Clocks are enabled in devicetree order.
 * The HAL derives register pointers from the SCU unit number.
 */
struct rcar_scu_config_data {
	const struct rcar_scu_named_clock *clocks;
	size_t clock_count;
	uintptr_t dmacpp_base[RCAR_SCU_DMACPP_INSTANCE_COUNT];
#ifdef CONFIG_AUDIO_SCU_RENESAS_RCAR_INTERRUPT
	void (*irq_configure)(const struct device *dev);
#endif
	uint8_t unit;
};

struct rcar_scu_data {
	/*
	 * Serialize thread-context HAL operations.
	 * ISR must not take this mutex.
	 */
	struct k_mutex lock;

	/*
	 * Protect callback and callback_user_data because they are accessed
	 * from both thread and interrupt contexts.
	 */
	struct k_spinlock callback_lock;

	/*
	 * Make the update of the error interrupt enable registers and of the masked bits one
	 * step against the error interrupt, which masks a module and sets its bit.
	 */
	struct k_spinlock error_lock;

	scu_instance_ctrl_t fsp_ctrl;
	scu_cfg_t fsp_cfg;

	/* Audio-DMACpp slots that are enabled at init (bit = slot) */
	uint8_t dmacpp_ready_mask;

	/*
	 * SRC (bit n is SRC n) and CMD (bit n is CMD n) whose error interrupts were masked after
	 * an error was reported. Written by the ISR and by threads.
	 */
	atomic_t src_error_masked;
	atomic_t cmd_error_masked;

	rcar_scu_callback_t callback;
	void *callback_user_data;

	const struct device *dev;
};

static int rcar_scu_fsp_error(fsp_err_t err)
{
	switch (err) {
	case FSP_SUCCESS:
		return 0;

	case FSP_ERR_INVALID_ARGUMENT:
	case FSP_ERR_ASSERTION:
		return -EINVAL;

	case FSP_ERR_UNSUPPORTED:
		return -ENOTSUP;

	case FSP_ERR_IN_USE:
	case FSP_ERR_ALREADY_OPEN:
		return -EBUSY;

	case FSP_ERR_NOT_OPEN:
		return -EACCES;

	case FSP_ERR_TIMEOUT:
		return -ETIMEDOUT;

	case FSP_ERR_IP_CHANNEL_NOT_PRESENT:
		return -ENODEV;

	default:
		return -EIO;
	}
}

/*
 * HAL callback adapter.
 *
 * This may be called in interrupt context; therefore it must not take
 * data->lock.
 */
static void rcar_scu_hal_callback(scu_callback_args_t *args)
{
	struct rcar_scu_data *data;
	rcar_scu_callback_t callback;
	void *user_data;
	k_spinlock_key_t key;
	k_spinlock_key_t error_key;

	if ((args == NULL) || (args->p_context == NULL)) {
		return;
	}

	data = (struct rcar_scu_data *)args->p_context;

	/*
	 * A lasting underflow or overflow raises the interrupt again as soon as its status is
	 * cleared. Mask the error interrupts of the module that raised it, so that the error is
	 * reported once, and remember the module. rcar_scu_start() of that module and
	 * rcar_scu_set_event_mask() enable them again.
	 */
	if ((args->event & RCAR_SCU_EVENT_W1C_MASK) != 0U) {
		error_key = k_spin_lock(&data->error_lock);

		if ((args->interrupt_type == SCU_INTERRUPT_TYPE_SRC) &&
		    (args->local_id < RCAR_SCU_SRC_COUNT)) {
			data->fsp_ctrl.p_reg->SRC[args->local_id].INT_ENABLE0.WORD = 0U;
			data->fsp_ctrl.p_reg->SRC[args->local_id].INT_ENABLE1.WORD = 0U;
			atomic_or(&data->src_error_masked, BIT(args->local_id));
		} else if ((args->interrupt_type == SCU_INTERRUPT_TYPE_CMD) &&
			   (args->local_id < RCAR_SCU_CMD_COUNT)) {
			data->fsp_ctrl.p_reg->CMD[args->local_id].SYSTEM_INT_ENABLE.WORD = 0U;
			atomic_or(&data->cmd_error_masked, BIT(args->local_id));
		} else {
			/* No module to mask */
		}

		k_spin_unlock(&data->error_lock, error_key);
	}

	key = k_spin_lock(&data->callback_lock);

	callback = data->callback;
	user_data = data->callback_user_data;

	k_spin_unlock(&data->callback_lock, key);

	if (callback != NULL) {
		callback(data->dev, args->event, args->local_id, user_data);
	}
}

static scu_timing_cfg_t rcar_scu_timing_convert(const struct rcar_scu_timing_cfg *timing)
{
	return (scu_timing_cfg_t){
		.source = (scu_timing_source_t)timing->source,
		.divider = timing->divider,
		.use_other_ssiu = timing->use_other_ssiu,
	};
}

static void rcar_scu_cmd_convert(const struct rcar_scu_cmd_config *config, scu_cmd_cfg_t *hal)
{
	const struct rcar_scu_dvc_config *dvc = &config->dvc;
	const struct rcar_scu_mix_config *mix = &config->mix;

	memset(hal, 0, sizeof(*hal));

	hal->cmd_case = (scu_cmd_case_t)config->cmd_case;
	memcpy(hal->input_select, config->input_select, sizeof(hal->input_select));
	hal->synchronous_timing_from_src = config->synchronous_timing_from_src;
	hal->synchronous_src_id = config->synchronous_src_id;
	hal->output_shift = config->output_shift;
	hal->output_shift_right = config->output_shift_right;
	hal->channel_map_enable = config->channel_map_enable;
	memcpy(hal->channel_map, config->channel_map, sizeof(hal->channel_map));
	hal->output_timing = rcar_scu_timing_convert(&config->output_timing);

	for (size_t i = 0U; i < RCAR_SCU_CTU_INPUT_COUNT; i++) {
		hal->ctu[i].channels = config->ctu[i].channels;
		hal->ctu[i].matrix_row_count = config->ctu[i].matrix_row_count;
		memcpy(hal->ctu[i].scale, config->ctu[i].scale, sizeof(hal->ctu[i].scale));
		memcpy(hal->ctu[i].output_select, config->ctu[i].output_select,
		       sizeof(hal->ctu[i].output_select));
	}

	hal->mix.channels = mix->channels;
	hal->mix.mode = (scu_mix_mode_t)mix->mode;
	hal->mix.ramp_up = mix->ramp_up;
	hal->mix.ramp_down = mix->ramp_down;
	memcpy(hal->mix.gain, mix->gain, sizeof(hal->mix.gain));

	hal->dvc.channels = dvc->channels;
	hal->dvc.bit_width = (scu_audio_bit_width_t)dvc->bit_width;
	hal->dvc.digital_volume_enable = dvc->digital_volume_enable;
	hal->dvc.volume_ramp_enable = dvc->volume_ramp_enable;
	hal->dvc.zero_cross_enable = dvc->zero_cross_enable;
	hal->dvc.zero_cross_channel_mask = dvc->zero_cross_channel_mask;
	hal->dvc.ramp_channel_mask = dvc->ramp_channel_mask;
	hal->dvc.ramp_up = dvc->ramp_up;
	hal->dvc.ramp_down = dvc->ramp_down;
	hal->dvc.ramp_target = dvc->ramp_target;
	hal->dvc.ramp_wait = dvc->ramp_wait;
	memcpy(hal->dvc.volume_mdB, dvc->volume_mdB, sizeof(hal->dvc.volume_mdB));
}

static void rcar_scu_status_convert(const scu_status_t *hal, struct rcar_scu_status *status)
{
	memset(status, 0, sizeof(*status));

	memcpy(status->src_status0, hal->src_status0, sizeof(status->src_status0));
	memcpy(status->src_status1, hal->src_status1, sizeof(status->src_status1));
	status->src_out_overflow_mask = hal->src_out_overflow_mask;
	status->src_in_underflow_mask = hal->src_in_underflow_mask;
	status->src_in_overflow_mask = hal->src_in_overflow_mask;
	status->src_out_underflow_mask = hal->src_out_underflow_mask;
	memcpy(status->src_dvc_status, hal->src_dvc_status, sizeof(status->src_dvc_status));
	status->src_start_in_mask = hal->src_start_in_mask;
	status->src_start_out_mask = hal->src_start_out_mask;
	memcpy(status->cmd_system_status, hal->cmd_system_status,
	       sizeof(status->cmd_system_status));
	status->cmd_out_overflow_mask = hal->cmd_out_overflow_mask;
	status->cmd_start_out_mask = hal->cmd_start_out_mask;
	memcpy(status->cmd_dvc_status, hal->cmd_dvc_status, sizeof(status->cmd_dvc_status));
	memcpy(status->mix_status, hal->mix_status, sizeof(status->mix_status));
	memcpy(status->mix_ramp_status, hal->mix_ramp_status, sizeof(status->mix_ramp_status));

	for (size_t i = 0U; i < RCAR_SCU_DMACPP_INSTANCE_COUNT; i++) {
		status->dmacpp_enable_mask[i] = hal->dmacpp_enable_mask[i];
	}
}

int rcar_scu_src_configure(const struct device *dev, uint8_t src_id,
			   const struct rcar_scu_src_config *config)
{
	struct rcar_scu_data *data;
	scu_src_cfg_t hal_cfg = {0};
	fsp_err_t err;

	if ((dev == NULL) || (config == NULL)) {
		return -EINVAL;
	}

	if (src_id >= RCAR_SCU_SRC_COUNT) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	hal_cfg.input_rate_hz = config->input_rate_hz;
	hal_cfg.output_rate_hz = config->output_rate_hz;
	hal_cfg.channels = config->channels;
	hal_cfg.bit_width = (scu_audio_bit_width_t)config->bit_width;

	hal_cfg.mode = config->synchronous ? SCU_SRC_MODE_SYNCHRONOUS : SCU_SRC_MODE_ASYNCHRONOUS;

	hal_cfg.sync_input = config->sync_input;
	hal_cfg.sync_output = config->sync_output;
	hal_cfg.zero_on_underflow = config->zero_on_underflow;
	hal_cfg.fast_ijc_enable = config->fast_ijc_enable;
	hal_cfg.dvc_bypass = config->dvc_bypass;

	hal_cfg.input_shift = config->input_shift;
	hal_cfg.output_shift = config->output_shift;
	hal_cfg.input_shift_right = config->input_shift_right;
	hal_cfg.output_shift_right = config->output_shift_right;

	hal_cfg.channel_map_enable = config->channel_map_enable;

	memcpy(hal_cfg.channel_map, config->channel_map, sizeof(hal_cfg.channel_map));

	hal_cfg.input_timing = rcar_scu_timing_convert(&config->input_timing);
	hal_cfg.output_timing = rcar_scu_timing_convert(&config->output_timing);

	k_mutex_lock(&data->lock, K_FOREVER);

	err = R_SCU_SrcConfigure((scu_ctrl_t *)&data->fsp_ctrl, src_id, &hal_cfg);

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
}

int rcar_scu_cmd_configure(const struct device *dev, uint8_t cmd_id,
			   const struct rcar_scu_cmd_config *config)
{
	struct rcar_scu_data *data;
	scu_cmd_cfg_t hal_cfg;
	fsp_err_t err;

	if ((dev == NULL) || (config == NULL)) {
		return -EINVAL;
	}

	if (cmd_id >= RCAR_SCU_CMD_COUNT) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	rcar_scu_cmd_convert(config, &hal_cfg);

	k_mutex_lock(&data->lock, K_FOREVER);

	err = R_SCU_CmdConfigure((scu_ctrl_t *)&data->fsp_ctrl, cmd_id, &hal_cfg);

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
}

int rcar_scu_dmacpp_configure(const struct device *dev,
			      const struct rcar_scu_dmacpp_link_config *config)
{
	struct rcar_scu_data *data;
	scu_dmacpp_link_cfg_t hal_cfg;
	fsp_err_t err;

	if ((dev == NULL) || (config == NULL)) {
		return -EINVAL;
	}

	if ((config->instance >= RCAR_SCU_DMACPP_INSTANCE_COUNT) ||
	    (config->channel >= RCAR_SCU_DMACPP_CHANNEL_COUNT)) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	if ((data->dmacpp_ready_mask & BIT(config->instance)) == 0U) {
		return -ENODEV;
	}

	hal_cfg = (scu_dmacpp_link_cfg_t){
		.instance = config->instance,
		.channel = config->channel,
		.source_address = config->source_address,
		.destination_address = config->destination_address,
		.source_request = config->source_request,
		.destination_request = config->destination_request,
	};

	k_mutex_lock(&data->lock, K_FOREVER);

	err = R_SCU_DmacppConfigure((scu_ctrl_t *)&data->fsp_ctrl, &hal_cfg);

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
}

static void rcar_scu_resources_convert(const struct rcar_scu_resource_set *input,
				       scu_resource_set_t *output)
{
	output->src_mask = input->src_mask;
	output->cmd_mask = input->cmd_mask;

	/* The HAL array has room for SCU_DMACPP_INSTANCE_COUNT entries, unused ones stay zero */
	for (uint8_t instance = 0U; instance < SCU_DMACPP_INSTANCE_COUNT; instance++) {
		output->dmacpp_mask[instance] = (instance < RCAR_SCU_DMACPP_INSTANCE_COUNT)
							? input->dmacpp_mask[instance]
							: 0U;
	}
}

static int rcar_scu_resources_validate(const struct rcar_scu_resource_set *resources)
{
	if (resources == NULL) {
		return -EINVAL;
	}

	if (0U != (resources->src_mask & (uint16_t)~SCU_SRC_MASK_ALL)) {
		return -EINVAL;
	}

	if (0U != (resources->cmd_mask & (uint8_t)~SCU_CMD_MASK_ALL)) {
		return -EINVAL;
	}

	for (uint8_t instance = 0U; instance < RCAR_SCU_DMACPP_INSTANCE_COUNT; instance++) {
		if (0U != (resources->dmacpp_mask[instance] & ~SCU_DMACPP_MASK_ALL)) {
			return -EINVAL;
		}
	}

	return 0;
}

/* A resource set may only use Audio-DMACpp slots that are available (see
 * rcar_scu_init())
 */
static int rcar_scu_resources_available(const struct device *dev,
					const struct rcar_scu_resource_set *resources)
{
	const struct rcar_scu_data *data = (const struct rcar_scu_data *)dev->data;

	for (uint8_t instance = 0U; instance < RCAR_SCU_DMACPP_INSTANCE_COUNT; instance++) {
		if ((resources->dmacpp_mask[instance] != 0U) &&
		    ((data->dmacpp_ready_mask & BIT(instance)) == 0U)) {
			return -ENODEV;
		}
	}

	return 0;
}

int rcar_scu_prepare(const struct device *dev,
		     const struct rcar_scu_resource_set *resources)
{
	struct rcar_scu_data *data;
	scu_resource_set_t hal_resources;
	fsp_err_t err;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	ret = rcar_scu_resources_validate(resources);

	if (ret < 0) {
		return ret;
	}

	ret = rcar_scu_resources_available(dev, resources);

	if (ret < 0) {
		return ret;
	}

	data = (struct rcar_scu_data *)dev->data;

	rcar_scu_resources_convert(resources, &hal_resources);

	k_mutex_lock(&data->lock, K_FOREVER);

	err = R_SCU_Prepare((scu_ctrl_t *)&data->fsp_ctrl, &hal_resources);

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
}

static int rcar_scu_resource_operation(const struct device *dev,
				       const struct rcar_scu_resource_set *resources, bool reset)
{
	struct rcar_scu_data *data;
	scu_resource_set_t hal_resources;
	fsp_err_t err;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	ret = rcar_scu_resources_validate(resources);
	if (ret < 0) {
		return ret;
	}

	ret = rcar_scu_resources_available(dev, resources);
	if (ret < 0) {
		return ret;
	}

	data = (struct rcar_scu_data *)dev->data;

	rcar_scu_resources_convert(resources, &hal_resources);

	k_mutex_lock(&data->lock, K_FOREVER);

	if (reset) {
		err = R_SCU_Reset((scu_ctrl_t *)&data->fsp_ctrl, &hal_resources);
	} else {
		err = R_SCU_Stop((scu_ctrl_t *)&data->fsp_ctrl, &hal_resources);
	}

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
}

int rcar_scu_stop(const struct device *dev,
		  const struct rcar_scu_resource_set *resources)
{
	return rcar_scu_resource_operation(dev, resources, false);
}

int rcar_scu_reset(const struct device *dev,
		   const struct rcar_scu_resource_set *resources)
{
	return rcar_scu_resource_operation(dev, resources, true);
}

#ifdef CONFIG_AUDIO_SCU_RENESAS_RCAR_INTERRUPT
/*
 * Prepare the error interrupts of the SRC and CMD of a start request: clear their error flags and
 * enable the error interrupts that the event mask selects. Only the modules of the request are
 * touched, so the error flags and interrupts of the modules that other users run stay as they are.
 */
static void rcar_scu_errors_arm(struct rcar_scu_data *data,
				const struct rcar_scu_resource_set *resources)
{
	R_SCU_Type *regs = data->fsp_ctrl.p_reg;
	uint32_t events = data->fsp_ctrl.event_mask;
	uint32_t enable0 = 0U;
	uint32_t enable1 = 0U;
	uint32_t cmd_enable = 0U;
	k_spinlock_key_t key;

	if ((events & RCAR_SCU_EVENT_SRC_OUT_OVERFLOW) != 0U) {
		enable0 |= R_SCU_SRC_STATUS0_OUTPUT_OF_Msk;
	}

	if ((events & RCAR_SCU_EVENT_SRC_IN_UNDERFLOW) != 0U) {
		enable0 |= R_SCU_SRC_STATUS0_INPUT_UF_Msk;
	}

	if ((events & RCAR_SCU_EVENT_SRC_IN_OVERFLOW) != 0U) {
		enable1 |= R_SCU_SRC_STATUS1_INPUT_OF_Msk;
	}

	if ((events & RCAR_SCU_EVENT_SRC_OUT_UNDERFLOW) != 0U) {
		enable1 |= R_SCU_SRC_STATUS1_OUTPUT_UF_Msk;
	}

	if ((events & RCAR_SCU_EVENT_CMD_OUT_OVERFLOW) != 0U) {
		cmd_enable = R_SCU_CMD_STATUS_OUTPUT_OF_Msk;
	}

	for (uint8_t id = 0U; id < RCAR_SCU_SRC_COUNT; id++) {
		if ((resources->src_mask & BIT(id)) == 0U) {
			continue;
		}

		key = k_spin_lock(&data->error_lock);

		/* The status flags are cleared by writing 1 */
		regs->SRC[id].STATUS0.WORD =
			R_SCU_SRC_STATUS0_OUTPUT_OF_Msk | R_SCU_SRC_STATUS0_INPUT_UF_Msk;
		regs->SRC[id].STATUS1.WORD =
			R_SCU_SRC_STATUS1_INPUT_OF_Msk | R_SCU_SRC_STATUS1_OUTPUT_UF_Msk;
		regs->SRC[id].INT_ENABLE0.WORD = enable0;
		regs->SRC[id].INT_ENABLE1.WORD = enable1;
		atomic_and(&data->src_error_masked, ~BIT(id));

		k_spin_unlock(&data->error_lock, key);
	}

	for (uint8_t id = 0U; id < RCAR_SCU_CMD_COUNT; id++) {
		if ((resources->cmd_mask & BIT(id)) == 0U) {
			continue;
		}

		key = k_spin_lock(&data->error_lock);

		regs->CMD[id].SYSTEM_STATUS.WORD = R_SCU_CMD_STATUS_OUTPUT_OF_Msk;
		regs->CMD[id].SYSTEM_INT_ENABLE.WORD = cmd_enable;
		atomic_and(&data->cmd_error_masked, ~BIT(id));

		k_spin_unlock(&data->error_lock, key);
	}
}

/*
 * Undo rcar_scu_errors_arm() for the modules of a start request that failed: they do not run,
 * so no error interrupt of them is wanted.
 */
static void rcar_scu_errors_disarm(struct rcar_scu_data *data,
				   const struct rcar_scu_resource_set *resources)
{
	R_SCU_Type *regs = data->fsp_ctrl.p_reg;
	k_spinlock_key_t key;

	for (uint8_t id = 0U; id < RCAR_SCU_SRC_COUNT; id++) {
		if ((resources->src_mask & BIT(id)) != 0U) {
			key = k_spin_lock(&data->error_lock);
			regs->SRC[id].INT_ENABLE0.WORD = 0U;
			regs->SRC[id].INT_ENABLE1.WORD = 0U;
			k_spin_unlock(&data->error_lock, key);
		}
	}

	for (uint8_t id = 0U; id < RCAR_SCU_CMD_COUNT; id++) {
		if ((resources->cmd_mask & BIT(id)) != 0U) {
			key = k_spin_lock(&data->error_lock);
			regs->CMD[id].SYSTEM_INT_ENABLE.WORD = 0U;
			k_spin_unlock(&data->error_lock, key);
		}
	}
}
#endif

int rcar_scu_start(const struct device *dev,
		   const struct rcar_scu_resource_set *resources)
{
	struct rcar_scu_data *data;
	scu_resource_set_t hal_resources;
	fsp_err_t err;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	ret = rcar_scu_resources_validate(resources);
	if (ret < 0) {
		return ret;
	}

	ret = rcar_scu_resources_available(dev, resources);
	if (ret < 0) {
		return ret;
	}

	data = dev->data;
	rcar_scu_resources_convert(resources, &hal_resources);

	k_mutex_lock(&data->lock, K_FOREVER);

#ifdef CONFIG_AUDIO_SCU_RENESAS_RCAR_INTERRUPT
	/*
	 * R_SCU_Start() refuses a request that uses a running SRC or CMD. Check that before the
	 * error state of the modules is touched, or the user of the running module loses it.
	 */
	if (((data->fsp_ctrl.running_src_mask & hal_resources.src_mask) != 0U) ||
	    ((data->fsp_ctrl.running_cmd_mask & hal_resources.cmd_mask) != 0U)) {
		k_mutex_unlock(&data->lock);
		return -EBUSY;
	}

	rcar_scu_errors_arm(data, resources);
#endif

	err = R_SCU_Start((scu_ctrl_t *)&data->fsp_ctrl, &hal_resources);

#ifdef CONFIG_AUDIO_SCU_RENESAS_RCAR_INTERRUPT
	if (err != FSP_SUCCESS) {
		/* The modules of the request do not run, so none of them may raise errors */
		rcar_scu_errors_disarm(data, resources);
	}
#endif

	k_mutex_unlock(&data->lock);
	return rcar_scu_fsp_error(err);
}

int rcar_scu_set_volume(const struct device *dev, uint8_t dvc_id, int32_t left_mdB,
			int32_t right_mdB)
{
	struct rcar_scu_data *data;
	fsp_err_t err;

	if (dev == NULL) {
		return -EINVAL;
	}

	if (dvc_id >= RCAR_SCU_CMD_COUNT) {
		return -EINVAL;
	}

	if ((left_mdB < RCAR_SCU_DVC_MIN_VOLUME_MDB) || (left_mdB > RCAR_SCU_DVC_MAX_VOLUME_MDB) ||
	    (right_mdB < RCAR_SCU_DVC_MIN_VOLUME_MDB) ||
	    (right_mdB > RCAR_SCU_DVC_MAX_VOLUME_MDB)) {
		return -ERANGE;
	}

	if (((left_mdB % RCAR_SCU_DVC_VOLUME_STEP_MDB) != 0) ||
	    ((right_mdB % RCAR_SCU_DVC_VOLUME_STEP_MDB) != 0)) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);

	err = R_SCU_VolumeSet((scu_ctrl_t *)&data->fsp_ctrl, dvc_id, left_mdB, right_mdB);

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
}

int rcar_scu_set_mute(const struct device *dev, uint8_t dvc_id, bool mute)
{
	struct rcar_scu_data *data;
	fsp_err_t err;

	if (dev == NULL) {
		return -EINVAL;
	}

	if (dvc_id >= RCAR_SCU_CMD_COUNT) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);

	err = R_SCU_MuteSet((scu_ctrl_t *)&data->fsp_ctrl, dvc_id, mute);

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
}

int rcar_scu_set_mixer_gain(const struct device *dev, uint8_t cmd_id, uint8_t input_id,
			    int32_t gain_mdB)
{
	struct rcar_scu_data *data;
	fsp_err_t err;

	if (dev == NULL) {
		return -EINVAL;
	}

	if ((cmd_id >= RCAR_SCU_CMD_COUNT) || (input_id >= RCAR_SCU_MAX_MIX_INPUTS)) {
		return -EINVAL;
	}

	if ((gain_mdB != RCAR_SCU_MIX_GAIN_NEG_INF_MDB) &&
	((gain_mdB < RCAR_SCU_MIX_MIN_GAIN_MDB) ||
	(gain_mdB > RCAR_SCU_MIX_MAX_GAIN_MDB))) {
		return -ERANGE;
	}

	if ((gain_mdB % RCAR_SCU_MIX_GAIN_STEP_MDB) != 0) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);

	err = R_SCU_MixerGainSet((scu_ctrl_t *)&data->fsp_ctrl, cmd_id, input_id, gain_mdB);

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
}

int rcar_scu_get_status(const struct device *dev, struct rcar_scu_status *status)
{
	struct rcar_scu_data *data;
	scu_status_t hal_status;
	fsp_err_t err;

	if ((dev == NULL) || (status == NULL)) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	/*
	 * R_SCU_StatusGet() creates a hardware-derived snapshot. It does not return the HAL
	 * software bookkeeping structure.
	 */
	k_mutex_lock(&data->lock, K_FOREVER);

	err = R_SCU_StatusGet((scu_ctrl_t *)&data->fsp_ctrl, &hal_status);

	k_mutex_unlock(&data->lock);

	if (err == FSP_SUCCESS) {
		rcar_scu_status_convert(&hal_status, status);
		status->src_error_masked_mask = (uint16_t)atomic_get(&data->src_error_masked);
		status->cmd_error_masked_mask = (uint8_t)atomic_get(&data->cmd_error_masked);
	}

	return rcar_scu_fsp_error(err);
}

int rcar_scu_clear_errors(const struct device *dev, uint32_t error_mask)
{
	struct rcar_scu_data *data;
	fsp_err_t err;

	if (dev == NULL) {
		return -EINVAL;
	}

	if (0U != (error_mask & ~SCU_EVENT_W1C_MASK)) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);

	err = R_SCU_ErrorsClear((scu_ctrl_t *)&data->fsp_ctrl, error_mask);

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
}

int rcar_scu_set_event_mask(const struct device *dev, uint32_t event_mask)
{
#ifndef CONFIG_AUDIO_SCU_RENESAS_RCAR_INTERRUPT
	ARG_UNUSED(dev);
	ARG_UNUSED(event_mask);

	return -ENOTSUP;
#else
	struct rcar_scu_data *data;
	fsp_err_t err;
	k_spinlock_key_t key;

	if (dev == NULL) {
		return -EINVAL;
	}

	if (0U != (event_mask & ~SCU_EVENT_ALL_MASK)) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);

	/* The HAL enables the selected events in all SRC and CMD, so no module stays masked */
	key = k_spin_lock(&data->error_lock);

	err = R_SCU_EventMaskSet((scu_ctrl_t *)&data->fsp_ctrl, event_mask);

	if (err == FSP_SUCCESS) {
		atomic_clear(&data->src_error_masked);
		atomic_clear(&data->cmd_error_masked);
	}

	k_spin_unlock(&data->error_lock, key);

	k_mutex_unlock(&data->lock);

	return rcar_scu_fsp_error(err);
#endif
}

int rcar_scu_set_callback(const struct device *dev, rcar_scu_callback_t callback,
			  void *user_data)
{
#ifndef CONFIG_AUDIO_SCU_RENESAS_RCAR_INTERRUPT
	ARG_UNUSED(dev);
	ARG_UNUSED(callback);
	ARG_UNUSED(user_data);

	return -ENOTSUP;
#else
	struct rcar_scu_data *data;
	k_spinlock_key_t key;
	int ret = 0;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = (struct rcar_scu_data *)dev->data;

	/*
	 * The HAL callback remains rcar_scu_hal_callback. Only the
	 * application callback behind that adapter is changed.
	 */
	key = k_spin_lock(&data->callback_lock);

	if ((callback != NULL) && (data->callback != NULL) &&
	    ((data->callback != callback) || (data->callback_user_data != user_data))) {
		/* An SCU has one callback: another user owns it */
		ret = -EBUSY;
	} else {
		data->callback = callback;
		data->callback_user_data = (callback != NULL) ? user_data : NULL;
	}

	k_spin_unlock(&data->callback_lock, key);

	return ret;
#endif
}

/* Audio-DMACpp request sources of the BUSIF 0 port of SSI0 to SSI9 */
static const uint8_t rcar_scu_ssi_dmacpp_request[RCAR_SCU_SSI_COUNT] = {
	0x00U, 0x04U, 0x08U, 0x0CU, 0x0DU, 0x0EU, 0x0FU, 0x10U, 0x11U, 0x12U,
};

/* Audio-DMACpp request sources of SRC0 in/out and CMD0 out */
#define RCAR_SCU_SRC_DMACPP_REQUEST_BASE 0x2DU
#define RCAR_SCU_CMD_DMACPP_REQUEST_BASE 0x37U

int rcar_scu_get_port(const struct device *dev, enum rcar_scu_port port, uint8_t id,
		      struct rcar_scu_port_info *info)
{
	const struct rcar_scu_config_data *config;
	uint8_t unit;

	if ((dev == NULL) || (info == NULL)) {
		return -EINVAL;
	}

	config = dev->config;
	unit = config->unit;

	switch (port) {
	case RCAR_SCU_PORT_SRC_IN:
		if (id >= RCAR_SCU_SRC_COUNT) {
			return -EINVAL;
		}

		info->admac_address = (uint32_t)R_SCU_ADMA_SRC_IN_ADDR(unit, id);
		info->dmacpp_address = (uint32_t)R_SCU_PDMA_SRC_IN_ADDR(unit, id);
		info->dmacpp_request = RCAR_SCU_SRC_DMACPP_REQUEST_BASE + id;
		break;
	case RCAR_SCU_PORT_SRC_OUT:
		if (id >= RCAR_SCU_SRC_COUNT) {
			return -EINVAL;
		}

		info->admac_address = (uint32_t)R_SCU_ADMA_SRC_OUT_ADDR(unit, id);
		info->dmacpp_address = (uint32_t)R_SCU_PDMA_SRC_OUT_ADDR(unit, id);
		info->dmacpp_request = RCAR_SCU_SRC_DMACPP_REQUEST_BASE + id;
		break;
	case RCAR_SCU_PORT_CMD_OUT:
		if (id >= RCAR_SCU_CMD_COUNT) {
			return -EINVAL;
		}

		info->admac_address = (uint32_t)R_SCU_ADMA_CMD_OUT_ADDR(unit, id);
		info->dmacpp_address = (uint32_t)R_SCU_PDMA_CMD_OUT_ADDR(unit, id);
		info->dmacpp_request = RCAR_SCU_CMD_DMACPP_REQUEST_BASE + id;
		break;
	case RCAR_SCU_PORT_SSI:
		if (id >= RCAR_SCU_SSI_COUNT) {
			return -EINVAL;
		}

		/* The SSIU linked to the SCU through RCAR_SCU_DMACPP_LOCAL_INSTANCE */
		info->admac_address = 0U;
		info->dmacpp_address = (uint32_t)R_SSIU_PDMA_SSI_SINGLE_ADDR(unit, id);
		info->dmacpp_request = rcar_scu_ssi_dmacpp_request[id];
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

/* True for the error codes a clock controller uses for "this clock cannot be
 * controlled"
 */
static bool rcar_scu_clock_unsupported(int ret)
{
	return (ret == -ENOTSUP) || (ret == -EOPNOTSUPP);
}

/*
 * Enable one SCU clock. The SSI driver treats its shared domain clock the same
 * way: a clock that is already running is not requested again, because the SCP
 * can refuse a request for a bus clock that it keeps on. *started tells whether
 * this call switched the clock on, so that a failure later in init() undoes
 * only what was started here.
 */
static int rcar_scu_clock_on(const struct rcar_scu_clock *clk, const char *name, bool *started)
{
	enum clock_control_status status;
	int ret;

	*started = false;

	if (!device_is_ready(clk->dev)) {
		LOG_ERR("The clock controller of the %s clock is not ready", name);

		return -ENODEV;
	}

	status = clock_control_get_status(clk->dev, RCAR_CLOCK_SUBSYS(clk->cpg));

	if (status == CLOCK_CONTROL_STATUS_ON) {
		LOG_DBG("The %s clock is already ON", name);

		return 0;
	}

	ret = clock_control_on(clk->dev, RCAR_CLOCK_SUBSYS(clk->cpg));

	LOG_DBG("The %s clock: status before %d, on() returned %d", name, (int)status, ret);

	if (ret == 0) {
		*started = true;

		return 0;
	}

	if (ret == -EALREADY) {
		return 0;
	}

	if (rcar_scu_clock_unsupported(ret)) {
		/* The controller cannot switch this clock: acceptable if it is known to run
		 */
		status = clock_control_get_status(clk->dev, RCAR_CLOCK_SUBSYS(clk->cpg));

		if (status == CLOCK_CONTROL_STATUS_ON) {
			return 0;
		}

		if (status == CLOCK_CONTROL_STATUS_UNKNOWN) {
			LOG_WRN("%s clock: control unsupported, state unknown; continuing", name);
			return 0;
		}
	}

	LOG_ERR("Failed to enable the %s clock (status %d): %d", name, (int)status, ret);

	return ret;
}

static void rcar_scu_clock_off(const struct rcar_scu_clock *clk, bool started)
{
	if (started) {
		(void)clock_control_off(clk->dev, RCAR_CLOCK_SUBSYS(clk->cpg));
	}
}

/*
 * Undo only successful enable requests made by this initialization.
 * Keep clocks that were already ON untouched.
 */
static void rcar_scu_declared_clocks_off(const struct rcar_scu_config_data *config,
					 const bool *started)
{
	for (size_t i = config->clock_count; i > 0U; i--) {
		size_t index = i - 1U;
		const struct rcar_scu_named_clock *entry = &config->clocks[index];

		if (started[index]) {
			int ret = clock_control_off(entry->clk.dev,
						    RCAR_CLOCK_SUBSYS(entry->clk.cpg));

			if (ret < 0) {
				LOG_WRN("SCU%u clock[%u] %s: rollback failed: %d", config->unit,
					(unsigned int)index, entry->name, ret);
			}
		}
	}
}

/*
 * Clocks of the Audio-DMACpp nodes that are enabled in the devicetree. These
 * nodes have no driver of their own: the SCU driver owns them
 * (renesas,audio-dmacpps) and switches their clocks on. The table is keyed by
 * the register base address, which identifies an SCU slot. A node that is
 * disabled in the devicetree has no entry, so its slot is not available.
 */
struct rcar_scu_dmacpp_clock {
	uintptr_t base;
	struct rcar_scu_clock clk;
};

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT renesas_rcar_audio_dmacpp

#define RCAR_SCU_DMACPP_CLOCK_ENTRY(n)                                                             \
	{                                                                                          \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.clk.dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(n, bus)),                     \
		.clk.cpg = RCAR_DT_INST_CLOCKS_CELL_BY_NAME(n, bus),                               \
	},

static const struct rcar_scu_dmacpp_clock rcar_scu_dmacpp_clocks[] = {
	COND_CODE_1(DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT),
	(DT_INST_FOREACH_STATUS_OKAY(RCAR_SCU_DMACPP_CLOCK_ENTRY)),
	())};

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT renesas_rcar_scu

static const struct rcar_scu_dmacpp_clock *rcar_scu_dmacpp_clock_find(uintptr_t base)
{
	/* "!=": the table is empty when no Audio-DMACpp node is enabled */
	for (size_t i = 0U; i != ARRAY_SIZE(rcar_scu_dmacpp_clocks); i++) {
		if (rcar_scu_dmacpp_clocks[i].base == base) {
			return &rcar_scu_dmacpp_clocks[i];
		}
	}

	return NULL;
}

/* Switch on the clock of the Audio-DMACpp of a slot */
static int rcar_scu_dmacpp_clock_start(const struct rcar_scu_dmacpp_clock *entry, uint8_t slot,
				       bool *started)
{
	int ret = rcar_scu_clock_on(&entry->clk, "Audio-DMACpp", started);

	if (ret < 0) {
		LOG_ERR("Audio-DMACpp slot %u (0x%08x) is not available: %d", slot,
			(unsigned int)entry->base, ret);
	}

	return ret;
}

static void rcar_scu_dmacpp_clocks_off(const struct rcar_scu_config_data *config,
				       const bool *started)
{
	for (uint8_t slot = 0U; slot < RCAR_SCU_DMACPP_INSTANCE_COUNT; slot++) {
		const struct rcar_scu_dmacpp_clock *entry =
			rcar_scu_dmacpp_clock_find(config->dmacpp_base[slot]);

		if (entry != NULL) {
			rcar_scu_clock_off(&entry->clk, started[slot]);
		}
	}
}

static int rcar_scu_init(const struct device *dev)
{
	const struct rcar_scu_config_data *config;
	struct rcar_scu_data *data;
	bool clocks_started[RCAR_SCU_MAX_CLOCKS] = {false};
	bool dmacpp_started[RCAR_SCU_DMACPP_INSTANCE_COUNT] = {false};
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	config = dev->config;
	data = dev->data;

	if ((config->clock_count == 0U) || (config->clock_count > ARRAY_SIZE(clocks_started))) {
		return -EINVAL;
	}

	k_mutex_init(&data->lock);
	data->dev = dev;
	data->callback = NULL;
	data->callback_user_data = NULL;
	data->dmacpp_ready_mask = 0U;
	atomic_clear(&data->src_error_masked);
	atomic_clear(&data->cmd_error_masked);

	for (size_t i = 0U; i < config->clock_count; i++) {
		ret = rcar_scu_clock_on(&config->clocks[i].clk, config->clocks[i].name,
					&clocks_started[i]);
		if (ret < 0) {
			goto fail_clocks;
		}
	}

	/*
	 * Preserve the existing Audio-DMACpp availability policy.
	 * A failed slot is not exposed to the SCU API.
	 */
	for (uint8_t slot = 0U; slot < RCAR_SCU_DMACPP_INSTANCE_COUNT; slot++) {
		const struct rcar_scu_dmacpp_clock *entry =
			rcar_scu_dmacpp_clock_find(config->dmacpp_base[slot]);

		if (entry == NULL) {
			continue;
		}

		ret = rcar_scu_dmacpp_clock_start(entry, slot, &dmacpp_started[slot]);
		if (ret == 0) {
			data->dmacpp_ready_mask |= (uint8_t)BIT(slot);
		}
	}

	LOG_DBG("SCU%u: Audio-DMACpp slots available: 0x%x", config->unit, data->dmacpp_ready_mask);

	data->fsp_cfg = (scu_cfg_t){
		.unit = config->unit,
		.dmacpp_stop_timeout = CONFIG_AUDIO_SCU_RENESAS_RCAR_DMACPP_STOP_TIMEOUT_US,
		.p_callback = rcar_scu_hal_callback,
		.p_context = data,
	};

	ret = rcar_scu_fsp_error(R_SCU_Open((scu_ctrl_t *)&data->fsp_ctrl, &data->fsp_cfg));
	if (ret < 0) {
		goto fail_dmacpp;
	}

#ifdef CONFIG_AUDIO_SCU_RENESAS_RCAR_INTERRUPT
	if (config->irq_configure != NULL) {
		config->irq_configure(dev);
	}
#endif

	LOG_DBG("SCU%u: initialized with %u declared clocks", config->unit,
		(unsigned int)config->clock_count);

	return 0;

fail_dmacpp:
	rcar_scu_dmacpp_clocks_off(config, dmacpp_started);
	data->dmacpp_ready_mask = 0U;

fail_clocks:
	rcar_scu_declared_clocks_off(config, clocks_started);
	return ret;
}

#ifdef CONFIG_AUDIO_SCU_RENESAS_RCAR_INTERRUPT

static void rcar_scu_src_irq(const struct device *dev, uint8_t id)
{
	struct rcar_scu_data *data;

	if (dev == NULL) {
		return;
	}

	data = (struct rcar_scu_data *)dev->data;

	r_scu_src_irq_process(&data->fsp_ctrl, id);
}

static void rcar_scu_cmd_irq(const struct device *dev, uint8_t id)
{
	struct rcar_scu_data *data;

	if (dev == NULL) {
		return;
	}

	data = (struct rcar_scu_data *)dev->data;

	r_scu_cmd_irq_process(&data->fsp_ctrl, id);
}

#define RCAR_SCU_DEFINE_SRC_ISR(inst, id)                                                          \
	static void rcar_scu_src_irq_##inst##_##id(const void *arg)                                \
	{                                                                                          \
		rcar_scu_src_irq((const struct device *)arg, (uint8_t)(id));                       \
	}

#define RCAR_SCU_DEFINE_CMD_ISR(inst, id)                                                          \
	static void rcar_scu_cmd_irq_##inst##_##id(const void *arg)                                \
	{                                                                                          \
		rcar_scu_cmd_irq((const struct device *)arg, (uint8_t)(id));                       \
	}

#define RCAR_SCU_DECLARE_ISRS(inst)                                                                \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 0)                                                           \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 1)                                                           \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 2)                                                           \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 3)                                                           \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 4)                                                           \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 5)                                                           \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 6)                                                           \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 7)                                                           \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 8)                                                           \
	RCAR_SCU_DEFINE_SRC_ISR(inst, 9)                                                           \
	RCAR_SCU_DEFINE_CMD_ISR(inst, 0)                                                           \
	RCAR_SCU_DEFINE_CMD_ISR(inst, 1)

/*
 * SCU interrupts are referenced by index. The devicetree interrupts
 * property lists SRC local instances 0..9 at indexes 0..9, followed by
 * CMD local instances 0..1 at indexes 10..11. The index must be an
 * integer literal because DT_INST_IRQ_BY_IDX() uses token pasting.
 */
#define RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, idx, handler)                                        \
	do {                                                                                       \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(inst, idx, irq),                                    \
			    DT_INST_IRQ_BY_IDX(inst, idx, priority), handler,                      \
			    DEVICE_DT_INST_GET(inst), DT_INST_IRQ_BY_IDX(inst, idx, flags));       \
                                                                                                   \
		irq_enable(DT_INST_IRQ_BY_IDX(inst, idx, irq));                                    \
	} while (false)

#define RCAR_SCU_IRQ_CONFIG_DEFINE(inst)                                                           \
	RCAR_SCU_DECLARE_ISRS(inst)                                                                \
                                                                                                   \
	static void rcar_scu_irq_configure_##inst(const struct device *dev)                        \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
                                                                                                   \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 0, rcar_scu_src_irq_##inst##_0);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 1, rcar_scu_src_irq_##inst##_1);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 2, rcar_scu_src_irq_##inst##_2);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 3, rcar_scu_src_irq_##inst##_3);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 4, rcar_scu_src_irq_##inst##_4);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 5, rcar_scu_src_irq_##inst##_5);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 6, rcar_scu_src_irq_##inst##_6);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 7, rcar_scu_src_irq_##inst##_7);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 8, rcar_scu_src_irq_##inst##_8);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 9, rcar_scu_src_irq_##inst##_9);             \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 10, rcar_scu_cmd_irq_##inst##_0);            \
		RCAR_SCU_CONNECT_AND_ENABLE_IRQ(inst, 11, rcar_scu_cmd_irq_##inst##_1);            \
	}

#define RCAR_SCU_IRQ_CONFIG_MEMBER(inst) .irq_configure = rcar_scu_irq_configure_##inst,

#else

#define RCAR_SCU_IRQ_CONFIG_DEFINE(inst)
#define RCAR_SCU_IRQ_CONFIG_MEMBER(inst)

#endif

/* LISTIFY() passes the index first */
#define RCAR_SCU_DMACPP_BASE_AT(slot, inst)                                                        \
	DT_REG_ADDR(DT_INST_PHANDLE_BY_IDX(inst, renesas_audio_dmacpps, slot))

/*
 * Expand the clock name token before passing it to the R-Car
 * clock initializer macros.
 */
#define RCAR_SCU_NAMED_CLOCK_ENTRY(inst, idx, clock_name)                                          \
	{                                                                                          \
		.clk =                                                                             \
			{                                                                          \
				.dev = DEVICE_DT_GET(                                              \
					DT_INST_CLOCKS_CTLR_BY_NAME(inst, clock_name)),            \
				.cpg = RCAR_DT_INST_CLOCKS_CELL_BY_NAME(inst, clock_name),         \
			},                                                                         \
		.name = DT_PROP_BY_IDX(DT_DRV_INST(inst), clock_names, idx),                       \
	},

#define RCAR_SCU_CLOCK_ENTRY(idx, inst)                                                            \
	RCAR_SCU_NAMED_CLOCK_ENTRY(inst, idx,                                                      \
				   DT_STRING_TOKEN_BY_IDX(DT_DRV_INST(inst), clock_names, idx))

#define RCAR_SCU_INIT(inst)                                                                        \
	BUILD_ASSERT(DT_INST_PROP(inst, channel) < 2, "SCU channel must be 0 or 1");               \
	BUILD_ASSERT(DT_INST_PROP_LEN(inst, clocks) == DT_INST_PROP_LEN(inst, clock_names),        \
		     "SCU clocks and clock-names must have equal length");                         \
	BUILD_ASSERT(DT_INST_PROP_LEN(inst, clocks) <= RCAR_SCU_MAX_CLOCKS,                        \
		     "SCU clock count exceeds RCAR_SCU_MAX_CLOCKS");                               \
	BUILD_ASSERT(DT_INST_PROP_LEN(inst, renesas_audio_dmacpps) ==                              \
			     RCAR_SCU_DMACPP_INSTANCE_COUNT,                                       \
		     "all SCUs must list the same number of renesas,audio-dmacpps nodes");         \
	BUILD_ASSERT(RCAR_SCU_DMACPP_INSTANCE_COUNT <= SCU_DMACPP_INSTANCE_COUNT,                  \
		     "renesas,audio-dmacpps has more nodes than the HAL supports");                \
                                                                                                   \
	RCAR_SCU_IRQ_CONFIG_DEFINE(inst)                                                           \
                                                                                                   \
	static const struct rcar_scu_named_clock rcar_scu_clocks_##inst[] = {                      \
		LISTIFY(DT_INST_PROP_LEN(inst, clock_names), RCAR_SCU_CLOCK_ENTRY, (),   \
		inst)};         \
                                                                                                   \
	static const struct rcar_scu_config_data rcar_scu_config_##inst = {                        \
		.clocks = rcar_scu_clocks_##inst,                                                  \
		.clock_count = ARRAY_SIZE(rcar_scu_clocks_##inst),                                 \
		.dmacpp_base = {LISTIFY(RCAR_SCU_DMACPP_INSTANCE_COUNT, RCAR_SCU_DMACPP_BASE_AT,   \
					(,), inst)},                                               \
		RCAR_SCU_IRQ_CONFIG_MEMBER(inst).unit = DT_INST_PROP(inst, channel),        \
	};                                                                                         \
                                                                                                   \
	static struct rcar_scu_data rcar_scu_data_##inst;                                          \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, rcar_scu_init, NULL, &rcar_scu_data_##inst,                    \
			      &rcar_scu_config_##inst, POST_KERNEL,                                \
			      CONFIG_AUDIO_SCU_RENESAS_RCAR_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(RCAR_SCU_INIT)
