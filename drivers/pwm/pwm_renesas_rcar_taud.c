/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT renesas_rcar_taud_pwm

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/renesas_rcar_generic.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/util.h>

#include "r_taud.h"
#include "r_taud_cfg.h"

#ifdef CONFIG_PWM_EVENT
#include <zephyr/drivers/interrupt_controller/gic.h>
#include <zephyr/drivers/pwm/pwm_utils.h>
#include <zephyr/irq.h>
#include <zephyr/sys/barrier.h>

void taud_int_isr(taud_instance_ctrl_t *p_instance_ctrl);
#endif

LOG_MODULE_REGISTER(pwm_renesas_rcar_taud, CONFIG_PWM_LOG_LEVEL);

#define TAUD_MAX_NUM_CHANNELS 16

struct pwm_rcar_taud_data {
	timer_cfg_t *fsp_cfg;
	taud_instance_ctrl_t *fsp_ctrl;
	struct k_spinlock lock;
	uint32_t clock_frequency;
	/* Channels reserving the shared period, including inverted zero-duty outputs. */
	uint16_t period_reserved_channels;
	bool primary_running;
#ifdef CONFIG_PWM_EVENT
	sys_slist_t event_callbacks;
	bool skip_startup_irq;
#endif /* CONFIG_PWM_EVENT */
};

struct pwm_rcar_taud_config {
	const struct pinctrl_dev_config *const *pincfgs;
	size_t num_pincfgs;
	const timer_api_t *fsp_api;
	const struct device *clock_dev;
	rcar_generic_clk_t mod_clk;
	rcar_generic_clk_t bus_clk;
#ifdef CONFIG_PWM_EVENT
	uint32_t irq;
	void (*irq_config)(void);
#endif
};

/**
 * @brief Set the period and pulse width for a single PWM output.
 */
static int pwm_rcar_taud_set_cycles(const struct device *dev, uint32_t channel,
				    uint32_t period_cycles, uint32_t pulse_cycles,
				    pwm_flags_t flags)
{
	const struct pwm_rcar_taud_config *cfg = dev->config;
	struct pwm_rcar_taud_data *data = dev->data;
	const taud_extended_cfg_t *primary_ext = data->fsp_cfg->p_extend;
	const timer_instance_t *sync_channel = NULL;
	const char *operation;
	k_spinlock_key_t key;
	fsp_err_t err;
	uint32_t hw_pulse = pulse_cycles;

	if (channel >= TAUD_MAX_NUM_CHANNELS) {
		LOG_ERR("Invalid channel number: %u", channel);
		return -EINVAL;
	}

	if ((flags & ~PWM_POLARITY_MASK) != 0U) {
		return -ENOTSUP;
	}

	/* A 100% pulse must also fit in the slave's 16-bit CDR. */
	if ((period_cycles == 0U) || (period_cycles > UINT16_MAX) ||
	    (pulse_cycles > period_cycles)) {
		LOG_ERR("Invalid period/pulse cycles: %u/%u", period_cycles, pulse_cycles);
		return -EINVAL;
	}

	/*
	 * With period_cycles = 1 (CDR = 0) and count clock = PCLK, the primary interrupt remains
	 * asserted after startup, so recurring period events are unavailable.
	 */
	if (IS_ENABLED(CONFIG_PWM_EVENT) && (period_cycles == 1U) && (primary_ext->clk_div == 0U) &&
	    ((primary_ext->operation_clk != TAUD_CLOCK_CK3) || (primary_ext->baudrate == 1U))) {
		LOG_ERR("Period events require more than one count at count clock = PCLK");
		return -ENOTSUP;
	}

	/* Check if the synchronized channel exists within the device instance */
	for (uint8_t i = 0; i < TAUD_MAX_NUM_SLAVE_CHANNELS; i++) {
		const timer_instance_t *instance = primary_ext->p_slave_channel_instances[i];

		if ((instance != NULL) && (instance->p_cfg->channel == channel)) {
			sync_channel = instance;
			break;
		}
	}

	if (sync_channel == NULL) {
		LOG_ERR("Channel %u is not an enabled PWM output", channel);
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);

	/* All synchronized outputs share the primary channel's period. */
	if (period_cycles != data->fsp_cfg->period_counts) {
		/* Other outputs may depend on this period, even at inverted 0% duty. */
		if ((data->period_reserved_channels & (uint16_t)~BIT(channel)) != 0U) {
			k_spin_unlock(&data->lock, key);
			LOG_ERR("The shared period cannot be changed while other channels are in "
				"use");
			return -EBUSY;
		}

		operation = "periodSet";
		err = cfg->fsp_api->periodSet(data->fsp_ctrl, period_cycles);
		if (err != FSP_SUCCESS) {
			goto out;
		}
		data->fsp_cfg->period_counts = period_cycles;
	}

	operation = "dutyCycleSet";
	if ((flags & PWM_POLARITY_INVERTED) != 0U) {
		hw_pulse = period_cycles - pulse_cycles;
	}

	err = cfg->fsp_api->dutyCycleSet(sync_channel->p_ctrl, hw_pulse, channel);
	if (err != FSP_SUCCESS) {
		goto out;
	}

	/* Start the primary channel once, which will start all synchronized channels */
	if (!data->primary_running) {
		operation = "start";
#ifdef CONFIG_PWM_EVENT
		/* Pending interrupts must belong to this start, not an earlier operation. */
		arm_gic_irq_clear_pending(cfg->irq);
		barrier_dsync_fence_full();
		data->skip_startup_irq = true;
#endif
		err = cfg->fsp_api->start(data->fsp_ctrl);
		if (err != FSP_SUCCESS) {
#ifdef CONFIG_PWM_EVENT
			data->skip_startup_irq = false;
#endif
			goto out;
		}
		data->primary_running = true;
	}

	/*
	 * Reserve the period for active outputs and nonzero hardware pulse counts.
	 * Inverted 0% duty uses hw_pulse = period_cycles to hold the output high.
	 */
	if ((pulse_cycles != 0U) || (hw_pulse != 0U)) {
		data->period_reserved_channels |= (uint16_t)BIT(channel);
	} else {
		data->period_reserved_channels &= (uint16_t)~BIT(channel);
	}

	k_spin_unlock(&data->lock, key);

	return 0;

out:
	k_spin_unlock(&data->lock, key);
	LOG_ERR("FSP %s failed for channel %u: %u", operation, channel, err);
	return (err == FSP_ERR_INVALID_HW_CONDITION) ? -EBUSY : -EIO;
}

/**
 * @brief Get the clock rate (cycles per second) for a single PWM output.
 */
static int pwm_rcar_taud_get_cycles_per_sec(const struct device *dev, uint32_t channel,
					    uint64_t *cycles)
{
	const struct pwm_rcar_taud_data *data = dev->data;

	ARG_UNUSED(channel);

	*cycles = data->clock_frequency;

	return 0;
}

#ifdef CONFIG_PWM_EVENT
static void pwm_rcar_taud_period_callback(timer_callback_args_t *args)
{
	const struct device *dev = args->p_context;
	struct pwm_rcar_taud_data *data = dev->data;
	const taud_extended_cfg_t *primary_ext = data->fsp_cfg->p_extend;
	k_spinlock_key_t key;

	if (args->event != TIMER_EVENT_CYCLE_END) {
		return;
	}

	key = k_spin_lock(&data->lock);
	/* Skips processing if primary channel is not started */
	if (!data->primary_running) {
		k_spin_unlock(&data->lock, key);
		return;
	}

	/* MD0 generates an interrupt at start, before one full period has elapsed so skip this
	 * processing
	 */
	if (data->skip_startup_irq) {
		data->skip_startup_irq = false;
		k_spin_unlock(&data->lock, key);
		return;
	}

	/*
	 * Release the lock before invoking handlers, which may re-enter PWM APIs.
	 * The shared PWM helper supports self-removal only; handlers must not
	 * remove other callbacks during dispatch.
	 */
	k_spin_unlock(&data->lock, key);

	/* All synchronized outputs share the primary channel's period. */
	for (uint8_t i = 0U; i < TAUD_MAX_NUM_SLAVE_CHANNELS; i++) {
		const timer_instance_t *instance = primary_ext->p_slave_channel_instances[i];

		if (instance != NULL) {
			pwm_fire_event_callbacks(&data->event_callbacks, dev,
						 instance->p_cfg->channel, PWM_EVENT_TYPE_PERIOD);
		}
	}
}

static void pwm_rcar_taud_isr(const struct device *dev)
{
	struct pwm_rcar_taud_data *data = dev->data;

	taud_int_isr(data->fsp_ctrl);
}

static int pwm_rcar_taud_manage_event_callback(const struct device *dev,
					       struct pwm_event_callback *callback, bool set)
{
	const struct pwm_rcar_taud_config *cfg = dev->config;
	struct pwm_rcar_taud_data *data = dev->data;
	k_spinlock_key_t key;
	bool was_empty;
	int ret;

	if ((callback == NULL) || (callback->handler == NULL)) {
		LOG_ERR("PWM event callback must not be NULL");
		return -EINVAL;
	}

	if (set) {
		if ((callback->channel >= TAUD_MAX_NUM_CHANNELS) ||
		    ((data->fsp_ctrl->slave_channels_mask & BIT(callback->channel)) == 0U) ||
		    (callback->event_mask == 0U)) {
			LOG_ERR("Invalid PWM event callback arguments");
			return -EINVAL;
		}
		if (callback->event_mask != PWM_EVENT_TYPE_PERIOD) {
			LOG_ERR("Only PWM_EVENT_TYPE_PERIOD is supported");
			return -ENOTSUP;
		}
	}

	key = k_spin_lock(&data->lock);
	/* Remember the old list state to detect the first callback being added. */
	was_empty = sys_slist_is_empty(&data->event_callbacks);
	ret = pwm_manage_event_callback(&data->event_callbacks, callback, set);
	if (ret == 0) {
		if (sys_slist_is_empty(&data->event_callbacks)) {
			/*
			 * Last callback removed: mask CPU delivery while PWM keeps running.
			 * Keep pending state; it may record startup while the IRQ is masked.
			 */
			irq_disable(cfg->irq);
		} else if (was_empty) {
			/*
			 * First callback added: before Start(), discard stale pending state.
			 * Start() will set skip_startup_irq to filter the startup interrupt.
			 *
			 * Once running, a pending IRQ proves startup occurred. Discard
			 * queued events and report the next period IRQ to the callback.
			 * If none is pending, leave skip_startup_irq unchanged: startup may
			 * still be delayed, or an earlier ISR may already have handled it.
			 */
			if (!data->primary_running || arm_gic_irq_is_pending(cfg->irq)) {
				arm_gic_irq_clear_pending(cfg->irq);
				barrier_dsync_fence_full();
				data->skip_startup_irq = false;
			}
			irq_enable(cfg->irq);
		}
	}
	k_spin_unlock(&data->lock, key);

	return ret;
}
#endif

static int pwm_rcar_taud_init(const struct device *dev)
{
	const struct pwm_rcar_taud_config *cfg = dev->config;
	struct pwm_rcar_taud_data *data = dev->data;
	const taud_extended_cfg_t *primary_ext = data->fsp_cfg->p_extend;
	uint32_t rate;
	fsp_err_t err;
	int ret;

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}

	ret = clock_control_on(cfg->clock_dev, RCAR_CLOCK_SUBSYS(cfg->mod_clk));
	if (ret < 0) {
		return ret;
	}

	ret = clock_control_get_rate(cfg->clock_dev, RCAR_CLOCK_SUBSYS(cfg->bus_clk), &rate);
	if (ret < 0) {
		LOG_ERR("Unable to get clock rate for PWM(TAUD): %d", ret);
		return ret;
	}

	/* Calculate and cache the fixed counter clock */
	data->clock_frequency = rate >> primary_ext->clk_div;
	if (primary_ext->operation_clk == TAUD_CLOCK_CK3) {
		data->clock_frequency /= primary_ext->baudrate;
	}

	for (size_t i = 0; i < cfg->num_pincfgs; i++) {
		ret = pinctrl_apply_state(cfg->pincfgs[i], PINCTRL_STATE_DEFAULT);
		if (ret < 0) {
			return ret;
		}
	}

	err = cfg->fsp_api->open(data->fsp_ctrl, data->fsp_cfg);
	if (err != FSP_SUCCESS) {
		return -EIO;
	}

#ifdef CONFIG_PWM_EVENT
	sys_slist_init(&data->event_callbacks);
	cfg->irq_config();
#endif

	return 0;
}

static DEVICE_API(pwm, pwm_rcar_taud_driver_api) = {
	.set_cycles = pwm_rcar_taud_set_cycles,
	.get_cycles_per_sec = pwm_rcar_taud_get_cycles_per_sec,
#ifdef CONFIG_PWM_EVENT
	.manage_event_callback = pwm_rcar_taud_manage_event_callback,
#endif
};

/**
 * ************************* DRIVER REGISTER SECTION ***************************
 */

/* clang-format off */
#ifdef CONFIG_PWM_EVENT
#define PWM_RCAR_TAUD_IRQ_DEFINE(inst)                                                             \
	BUILD_ASSERT(DT_INST_NUM_IRQS(inst) == 1,                                                  \
		     "TAUD period events require one primary-channel interrupt");                  \
	static void pwm_rcar_taud_irq_config_##inst(void)                                          \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(inst), DT_INST_IRQ(inst, priority), pwm_rcar_taud_isr,    \
			    DEVICE_DT_INST_GET(inst), DT_INST_IRQ(inst, flags));                   \
		irq_disable(DT_INST_IRQN(inst));                                                   \
	}

#define PWM_RCAR_TAUD_EVENT_CONFIG(inst)                                                           \
	.irq = DT_INST_IRQN(inst),                                                                 \
	.irq_config = pwm_rcar_taud_irq_config_##inst,

#define PWM_RCAR_TAUD_PRIMARY_EVENT_CONFIG(inst)                                                   \
	.cycle_end_irq = DT_INST_IRQN(inst),                                                       \
	.cycle_end_ipl = DT_INST_IRQ(inst, priority),                                              \
	.p_callback = pwm_rcar_taud_period_callback,                                               \
	.p_context = DEVICE_DT_INST_GET(inst),
#else
#define PWM_RCAR_TAUD_IRQ_DEFINE(inst)
#define PWM_RCAR_TAUD_EVENT_CONFIG(inst)
#define PWM_RCAR_TAUD_PRIMARY_EVENT_CONFIG(inst)                                                   \
	.cycle_end_irq = FSP_INVALID_VECTOR,                                                       \
	.cycle_end_ipl = BSP_IRQ_DISABLED,                                                         \
	.p_callback = NULL,                                                                        \
	.p_context = NULL,
#endif

#define PWM_RCAR_TAUD_CHILD_SYM(prefix, child) UTIL_CAT(prefix, child)

/* Define one PWM output channel, inheriting the TAUD unit and clock from its parent. */
#define PWM_RCAR_TAUD_SYNCHRONIZED_DEFINE(child)                                                   \
	PINCTRL_DT_DEFINE(child);                                                                  \
	BUILD_ASSERT(DT_NUM_REGS(child) == 1, "TAUD child must specify exactly one channel");      \
	BUILD_ASSERT(DT_REG_ADDR(child) > DT_PROP(DT_PARENT(child), channel),                      \
		     "TAUD child channel must be above its primary channel");                      \
	static taud_instance_ctrl_t PWM_RCAR_TAUD_CHILD_SYM(pwm_rcar_taud_sync_ctrl_, child);      \
	static taud_extended_cfg_t PWM_RCAR_TAUD_CHILD_SYM(pwm_rcar_taud_sync_ext_cfg_, child) = { \
		.taud_function = TAUD_FUNCTION_PWM_OUTPUT,                                         \
		.count_clk = TAUD_COUNT_CLOCK_OPERATION_CLOCK,                                     \
		.trigger_type = TAUD_TRIGGER_MASTER_INT,                                           \
		.operating_mode = TAUD_MODE_ONE_COUNT_MODE,                                        \
		.output_enable = TAUD_OUTPUT_ENABLE,                                               \
		.output_mode = TAUD_OUTPUT_MODE_SYNCHRONOUS,                                       \
		.output_operating = TAUD_OUTPUT_OPERATING_MODE_1,                                  \
		.deadtime_operation = TAUD_DEADTIME_OPERATION_DISABLED,                            \
		.real_time_output = TAUD_REAL_TIME_OUTPUT_DISABLE,                                 \
		.overflow_timing = TAUD_OVERFLOW_UNUSED,                                           \
		.operation_clk = (taud_clock_t)DT_PROP(DT_PARENT(child), clock_source),            \
		.clk_div = (taud_div_t)DT_PROP(DT_PARENT(child), clock_divider),                   \
		.baudrate = DT_PROP(DT_PARENT(child), brg_divider),                                \
		.taud_unit = (taud_unit_source_t)DT_PROP(DT_PARENT(child), unit),                  \
		.channel_type = TAUD_CHANNEL_TYPE_SLAVE,                                           \
		.mode_config = TAUD_MODE_SPECIFIC_START_INT_GENERATED,                             \
		.output_logic = TAUD_OUTPUT_LOGIC_POSITIVE,                                        \
		.simultaneous_rewrite = TAUD_SIMULTANEOUS_REWRITE_ENABLE,                          \
		.simultaneous_rewrite_channel = TAUD_SIMULTANEOUS_REWRITE_CHANNEL_MASTER,          \
		.simultaneous_rewrite_trigger = TAUD_SIMULTANEOUS_REWRITE_TRIGGER_MASTER_START,    \
	};                                                                                         \
	static timer_cfg_t PWM_RCAR_TAUD_CHILD_SYM(pwm_rcar_taud_sync_cfg_, child) = {             \
		.channel = DT_REG_ADDR(child),                                                     \
		.cycle_end_irq = FSP_INVALID_VECTOR,                                               \
		.cycle_end_ipl = BSP_IRQ_DISABLED,                                                 \
		.p_callback = NULL,                                                                \
		.p_context = NULL,                                                                 \
		.p_extend = &PWM_RCAR_TAUD_CHILD_SYM(pwm_rcar_taud_sync_ext_cfg_, child),          \
	};                                                                                         \
	static const timer_instance_t PWM_RCAR_TAUD_CHILD_SYM(pwm_rcar_taud_sync_inst_, child) = { \
		.p_ctrl = &PWM_RCAR_TAUD_CHILD_SYM(pwm_rcar_taud_sync_ctrl_, child),               \
		.p_cfg = &PWM_RCAR_TAUD_CHILD_SYM(pwm_rcar_taud_sync_cfg_, child),                 \
		.p_api = &g_timer_on_taud,                                                         \
	};

/* Append a child instance to the master's p_slave_channel_instances initializer. */
#define PWM_RCAR_TAUD_SYNCHRONIZED_ENTRY(child)                                                    \
	&PWM_RCAR_TAUD_CHILD_SYM(pwm_rcar_taud_sync_inst_, child),

#define PWM_RCAR_TAUD_PINCTRL_ENTRY(child) PINCTRL_DT_DEV_CONFIG_GET(child),

/* Define the PWM primary channel (period) and attach its synchronized output channels. */
#define PWM_RCAR_TAUD_PRIMARY_DEFINE(inst)                                                         \
	static taud_instance_ctrl_t pwm_rcar_taud_primary_ctrl_##inst;                             \
	static taud_extended_cfg_t pwm_rcar_taud_primary_ext_cfg_##inst = {                        \
		.taud_function = TAUD_FUNCTION_PWM_OUTPUT,                                         \
		.count_clk = TAUD_COUNT_CLOCK_OPERATION_CLOCK,                                     \
		.trigger_type = TAUD_TRIGGER_SOFTWARE,                                             \
		.operating_mode = TAUD_MODE_INTERVAL_TIMER_MODE,                                   \
		.output_enable = TAUD_OUTPUT_DISABLE,                                              \
		.real_time_output = TAUD_REAL_TIME_OUTPUT_DISABLE,                                 \
		.overflow_timing = TAUD_OVERFLOW_UNUSED,                                           \
		.operation_clk = (taud_clock_t)DT_INST_PROP(inst, clock_source),                   \
		.clk_div = (taud_div_t)DT_INST_PROP(inst, clock_divider),                          \
		.baudrate = DT_INST_PROP(inst, brg_divider),                                       \
		.taud_unit = (taud_unit_source_t)DT_INST_PROP(inst, unit),                         \
		.channel_type = TAUD_CHANNEL_TYPE_MASTER,                                          \
		.mode_config = TAUD_MODE_SPECIFIC_START_INT_GENERATED,                             \
		.output_logic = TAUD_OUTPUT_LOGIC_DISABLED,                                        \
		.simultaneous_rewrite = TAUD_SIMULTANEOUS_REWRITE_ENABLE,                          \
		.simultaneous_rewrite_channel = TAUD_SIMULTANEOUS_REWRITE_CHANNEL_MASTER,          \
		.simultaneous_rewrite_trigger = TAUD_SIMULTANEOUS_REWRITE_TRIGGER_MASTER_START,    \
		.p_slave_channel_instances = {                                                     \
			DT_INST_FOREACH_CHILD_STATUS_OKAY(inst, PWM_RCAR_TAUD_SYNCHRONIZED_ENTRY)  \
		},                                                                                 \
	};                                                                                         \
	static timer_cfg_t pwm_rcar_taud_primary_cfg_##inst = {                                    \
		.period_counts = 0x1000U,                                                          \
		.channel = DT_INST_PROP(inst, channel),                                            \
		PWM_RCAR_TAUD_PRIMARY_EVENT_CONFIG(inst)                                           \
		.p_extend = &pwm_rcar_taud_primary_ext_cfg_##inst,                                 \
	};

#define PWM_RCAR_TAUD_INIT(inst)                                                                   \
	PWM_RCAR_TAUD_IRQ_DEFINE(inst)                                                             \
	BUILD_ASSERT(DT_INST_PROP(inst, channel) == 0,                                            \
		     "Only TAUD primary channel 0 is currently supported");                        \
	BUILD_ASSERT(DT_INST_CHILD_NUM_STATUS_OKAY(inst) > 0,                                      \
		     "TAUD PWM requires at least one enabled child channel");                      \
	BUILD_ASSERT(DT_INST_CHILD_NUM_STATUS_OKAY(inst) <= TAUD_MAX_NUM_SLAVE_CHANNELS,           \
		     "Too many TAUD PWM child channels");                                          \
	BUILD_ASSERT(IN_RANGE(DT_INST_PROP(inst, brg_divider), 1, 256),                            \
		     "brg-divider must be in range 1 to 256");                                     \
	BUILD_ASSERT(DT_INST_PROP(inst, clock_source) == TAUD_CLOCK_CK3 ||                         \
			     DT_INST_PROP(inst, brg_divider) == 1,                                 \
		     "brg-divider must be 1 unless clock-source is CK3");                          \
	DT_INST_FOREACH_CHILD_STATUS_OKAY(inst, PWM_RCAR_TAUD_SYNCHRONIZED_DEFINE)                 \
	PWM_RCAR_TAUD_PRIMARY_DEFINE(inst)                                                         \
	static const struct pinctrl_dev_config *const pwm_rcar_taud_pincfgs_##inst[] = {           \
		DT_INST_FOREACH_CHILD_STATUS_OKAY(inst, PWM_RCAR_TAUD_PINCTRL_ENTRY)               \
	};                                                                                         \
	static struct pwm_rcar_taud_data pwm_rcar_taud_data_##inst = {                             \
		.fsp_cfg = &pwm_rcar_taud_primary_cfg_##inst,                                      \
		.fsp_ctrl = &pwm_rcar_taud_primary_ctrl_##inst,                                    \
	};                                                                                         \
	static const struct pwm_rcar_taud_config pwm_rcar_taud_config_##inst = {                   \
		.pincfgs = pwm_rcar_taud_pincfgs_##inst,                                           \
		.num_pincfgs = ARRAY_SIZE(pwm_rcar_taud_pincfgs_##inst),                           \
		.fsp_api = &g_timer_on_taud,                                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(inst)),                             \
		.mod_clk = RCAR_DT_INST_CLOCKS_CELL_BY_IDX(inst, 0),                               \
		.bus_clk = RCAR_DT_INST_CLOCKS_CELL_BY_IDX(inst, 1),                               \
		PWM_RCAR_TAUD_EVENT_CONFIG(inst)                                                   \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, pwm_rcar_taud_init, NULL, &pwm_rcar_taud_data_##inst,          \
			      &pwm_rcar_taud_config_##inst, POST_KERNEL, CONFIG_PWM_INIT_PRIORITY, \
			      &pwm_rcar_taud_driver_api);

DT_INST_FOREACH_STATUS_OKAY(PWM_RCAR_TAUD_INIT)

/* clang-format on */
