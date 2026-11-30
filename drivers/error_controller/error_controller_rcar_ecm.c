/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT renesas_rcar_ecm

#include <zephyr/device.h>
#include <zephyr/drivers/error_controller.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/slist.h>
#include <rp_ecm.h>

LOG_MODULE_REGISTER(error_controller_rcar_ecm, CONFIG_ERROR_CONTROLLER_LOG_LEVEL);

struct error_controller_rcar_config {
	void (*irq_config_func)(const struct device *dev);
};

struct error_controller_rcar_data {
	ecm_instance_ctrl_t fsp_ctrl;
	ecm_cfg_t fsp_cfg;
	sys_slist_t callbacks;
	struct k_spinlock lock;
};

static inline int rcar_ecm_check_source(error_controller_source_t source)
{
	if (source >= ECM_ERROR_SOURCE_MAX) {
		return -EINVAL;
	}

	return 0;
}

static int error_controller_rcar_status_get(const struct device *dev,
					    error_controller_source_t source, bool *active)
{
	struct error_controller_rcar_data *data = dev->data;
	ecm_error_state_t state;
	fsp_err_t err;
	int ret = rcar_ecm_check_source(source);

	if (ret < 0) {
		return ret;
	}

	if (active == NULL) {
		return -EINVAL;
	}

	err = R_ECM_ErrorStatusRead(&data->fsp_ctrl, source, &state);
	if (err != FSP_SUCCESS) {
		return -EIO;
	}

	*active = (state == ECM_ERROR_STATE_OCCURRED);

	return 0;
}

static int error_controller_rcar_status_clear(const struct device *dev,
					      error_controller_source_t source)
{
	struct error_controller_rcar_data *data = dev->data;
	k_spinlock_key_t key;
	fsp_err_t err;
	int ret = rcar_ecm_check_source(source);

	if (ret < 0) {
		return ret;
	}

	key = k_spin_lock(&data->lock);
	err = R_ECM_ErrorOutClear(&data->fsp_ctrl, source);
	k_spin_unlock(&data->lock, key);

	if (err != FSP_SUCCESS) {
		return -EIO;
	}

	return 0;
}

static int error_controller_rcar_source_enable(const struct device *dev,
					       error_controller_source_t source, bool enable)
{
	struct error_controller_rcar_data *data = dev->data;
	k_spinlock_key_t key;
	fsp_err_t err;
	int ret = rcar_ecm_check_source(source);

	if (ret < 0) {
		return ret;
	}

	/* The ECMWPCNTR unprotect window is shared with the other register writes */
	key = k_spin_lock(&data->lock);
	err = RP_ECM_ErrorDetectionConfigure(&data->fsp_ctrl, source, enable ? 1U : 0U);
	k_spin_unlock(&data->lock, key);

	if (err != FSP_SUCCESS) {
		return -EIO;
	}

	return 0;
}

static int error_controller_rcar_configure(const struct device *dev,
					   error_controller_source_t source,
					   const struct error_controller_source_cfg *cfg)
{
	struct error_controller_rcar_data *data = dev->data;
	error_controller_action_t action;
	ecm_err_action_t ecm_action = ECM_ERR_ACTION_NONE;
	k_spinlock_key_t key;
	fsp_err_t err;
	int ret = rcar_ecm_check_source(source);

	if (ret < 0) {
		return ret;
	}

	if (cfg == NULL) {
		return -EINVAL;
	}

	action = cfg->actions;

	if ((action & ~(ERROR_CONTROLLER_ACTION_INTERRUPT | ERROR_CONTROLLER_ACTION_RESET |
			ERROR_CONTROLLER_ACTION_EXTERNAL_SIGNAL)) != 0U) {
		return -EINVAL;
	}

	if ((action & ERROR_CONTROLLER_ACTION_EXTERNAL_SIGNAL) != 0U) {
		return -ENOTSUP;
	}

	if ((action & ERROR_CONTROLLER_ACTION_INTERRUPT) != 0U) {
		ecm_action |= ECM_ERR_ACTION_INTERRUPT;
	}

	if ((action & ERROR_CONTROLLER_ACTION_RESET) != 0U) {
		ecm_action |= ECM_ERR_ACTION_RESET;
	}

	key = k_spin_lock(&data->lock);
	err = RP_ECM_ErrorReactionConfigure(&data->fsp_ctrl, source, ecm_action);
	k_spin_unlock(&data->lock, key);

	if (err != FSP_SUCCESS) {
		return -EIO;
	}

	return 0;
}

static struct error_controller_callback *
rcar_ecm_find_callback(struct error_controller_rcar_data *data, error_controller_source_t source)
{
	struct error_controller_callback *cb;

	SYS_SLIST_FOR_EACH_CONTAINER(&data->callbacks, cb, node) {
		if (cb->source == source) {
			return cb;
		}
	}

	return NULL;
}

static int error_controller_rcar_manage_callback(const struct device *dev,
						 struct error_controller_callback *callback,
						 bool set)
{
	struct error_controller_rcar_data *data = dev->data;
	k_spinlock_key_t key;
	bool found;
	int ret;

	if ((callback == NULL) || (callback->handler == NULL)) {
		return -EINVAL;
	}

	ret = rcar_ecm_check_source(callback->source);
	if (ret < 0) {
		return ret;
	}

	key = k_spin_lock(&data->lock);

	found = sys_slist_find_and_remove(&data->callbacks, &callback->node);

	if (!set) {
		ret = (found == true) ? 0 : -EINVAL;
	} else if (rcar_ecm_find_callback(data, callback->source) != NULL) {
		ret = -EBUSY;
	} else {
		sys_slist_append(&data->callbacks, &callback->node);
	}

	k_spin_unlock(&data->lock, key);

	return ret;
}

static int error_controller_rcar_trigger_software_error(const struct device *dev,
							error_controller_source_t source)
{
	struct error_controller_rcar_data *data = dev->data;
	k_spinlock_key_t key;
	fsp_err_t err;
	int ret = rcar_ecm_check_source(source);

	if (ret < 0) {
		return ret;
	}

	key = k_spin_lock(&data->lock);
	err = R_ECM_PseudoErrorGenerate(&data->fsp_ctrl, source);
	k_spin_unlock(&data->lock, key);

	/* Active software errors of another bank must be cleared first */
	if (err == FSP_ERR_IN_USE) {
		return -EBUSY;
	}

	if (err != FSP_SUCCESS) {
		return -EIO;
	}

	return 0;
}

/* Disable the interrupt reaction of a source, keep its reset reaction. The caller holds the lock */
static fsp_err_t rcar_ecm_interrupt_disable(struct error_controller_rcar_data *data,
					    error_controller_source_t source)
{
	ecm_err_action_t reset_action = ECM_ERR_ACTION_NONE;

	if ((R_ECM0->ECMERRRSTR[source / 32U] & BIT(source % 32U)) != 0U) {
		reset_action = ECM_ERR_ACTION_RESET;
	}

	return RP_ECM_ErrorReactionConfigure(&data->fsp_ctrl, source, reset_action);
}

/* Run the callback of each pending source and clear its status, or disable its interrupt */
static void error_controller_rcar_isr(const struct device *dev)
{
	struct error_controller_rcar_data *data = dev->data;
	error_controller_source_t source;
	struct error_controller_callback *cb;
	k_spinlock_key_t key;
	fsp_err_t err;

	while (RP_ECM_PendingSourceGet(&data->fsp_ctrl, &source) == FSP_SUCCESS) {
		key = k_spin_lock(&data->lock);
		cb = rcar_ecm_find_callback(data, source);
		k_spin_unlock(&data->lock, key);

		if (cb != NULL) {
			cb->handler(dev, cb);

			key = k_spin_lock(&data->lock);
			err = R_ECM_ErrorOutClear(&data->fsp_ctrl, source);
			k_spin_unlock(&data->lock, key);
		} else {
			LOG_WRN("No callback for source %u, interrupt disabled", source);

			/* Keep the status for error_controller_status_get() */
			key = k_spin_lock(&data->lock);
			err = rcar_ecm_interrupt_disable(data, source);
			k_spin_unlock(&data->lock, key);
		}

		if (err != FSP_SUCCESS) {
			LOG_ERR("Failed to handle source %u: %d", source, err);
			break;
		}
	}
}

static int error_controller_rcar_init(const struct device *dev)
{
	const struct error_controller_rcar_config *cfg = dev->config;
	struct error_controller_rcar_data *data = dev->data;
	fsp_err_t err;

	/* The ECM clock is always on and cannot be gated, so it is not managed here */

	sys_slist_init(&data->callbacks);

	err = R_ECM_Open(&data->fsp_ctrl, &data->fsp_cfg);
	if (err != FSP_SUCCESS) {
		LOG_ERR("R_ECM_Open failed: %d", err);
		return -EIO;
	}

	cfg->irq_config_func(dev);

	return 0;
}

static DEVICE_API(error_controller, error_controller_rcar_api) = {
	.configure = error_controller_rcar_configure,
	.status_get = error_controller_rcar_status_get,
	.status_clear = error_controller_rcar_status_clear,
	.manage_callback = error_controller_rcar_manage_callback,
	.source_enable = error_controller_rcar_source_enable,
	.trigger_software_error = error_controller_rcar_trigger_software_error,
};

#define ERROR_CONTROLLER_RCAR_INIT(inst)                                                           \
	static void error_controller_rcar_irq_config_##inst(const struct device *dev)              \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		IRQ_CONNECT(DT_INST_IRQN(inst), DT_INST_IRQ(inst, priority),                       \
			    error_controller_rcar_isr, DEVICE_DT_INST_GET(inst),                   \
			    DT_INST_IRQ(inst, flags));                                             \
		irq_enable(DT_INST_IRQN(inst));                                                    \
	}                                                                                          \
                                                                                                   \
	static const struct error_controller_rcar_config error_controller_rcar_config_##inst = {   \
		.irq_config_func = error_controller_rcar_irq_config_##inst,                        \
	};                                                                                         \
                                                                                                   \
	static struct error_controller_rcar_data error_controller_rcar_data_##inst;                \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, error_controller_rcar_init, NULL,                              \
			      &error_controller_rcar_data_##inst,                                  \
			      &error_controller_rcar_config_##inst, PRE_KERNEL_1,                  \
			      CONFIG_ERROR_CONTROLLER_INIT_PRIORITY, &error_controller_rcar_api);

DT_INST_FOREACH_STATUS_OKAY(ERROR_CONTROLLER_RCAR_INIT)
