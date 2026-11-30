/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#define DT_DRV_COMPAT renesas_rcar_wwdt

#include <soc.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/watchdog.h>

#include <zephyr/drivers/reset.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <r_wwdt_api.h>
#include <r_wwdt_reg.h>
#include <zephyr/drivers/error_controller.h>

#define WDTA0WS_MASK                3
#define RCAR_WWDT_RT_CHANNEL_COUNT  20
#define R_WWDT_CHANNEL_ADDR_STRIDE  0x00010000UL
#define WWDT_TIMEOUT_MIN_CYCLES     BIT(9)  /* 512 */
#define WWDT_TIMEOUT_MAX_CYCLES     BIT(16) /* 65536 */

/* WDTA0MD takes its reset value 3 BUSCLK cycles after reset release; 1 us covers BUSCLK >= 3 MHz */
#define WWDT_RESET_RELEASE_DELAY_US 1U

#define WDT_RENESAS_RCAR_SUPPORTED_FLAGS (WDT_FLAG_RESET_NONE | WDT_FLAG_RESET_SOC)

/* WDT time-out periods. */
enum e_wwdt_timeout {
	WWDT_TIMEOUT_512 = 0, /* 2^9 clock cycles */
	WWDT_TIMEOUT_1024,    /* 2^10 clock cycles */
	WWDT_TIMEOUT_2048,    /* 2^11 clock cycles */
	WWDT_TIMEOUT_4096,    /* 2^12 clock cycles */
	WWDT_TIMEOUT_8192,    /* 2^13 clock cycles */
	WWDT_TIMEOUT_16384,   /* 2^14 clock cycles */
	WWDT_TIMEOUT_32768,   /* 2^15 clock cycles */
	WWDT_TIMEOUT_65536,   /* 2^16 clock cycles */
};

LOG_MODULE_REGISTER(wdt_renesas_rcar, CONFIG_WDT_LOG_LEVEL);

struct wwdt_rcar_config {
	DEVICE_MMIO_ROM; /* Must be first */
	struct reset_dt_spec ms_reset_id0;
	struct reset_dt_spec ms_reset_id1;
	uint32_t rclk_freq_hz;
	uint8_t channel_id;
	wwdt_erm_t error_mode;
	void (*irq_config_func)(const struct device *dev);
	/* ECM source of the WWDT error output selected by error-mode */
	struct error_controller_dt_spec ecm;
};

struct wwdt_rcar_data {
	DEVICE_MMIO_RAM; /* Must be first */
	const struct device *dev;
	/* Runs on the 75% warning interrupt */
	wdt_callback_t warning_cb;
	/* Runs on the ECM interrupt for a WWDT error */
	wdt_callback_t timeout_cb;
	/* Reset flags of the last timeout stage */
	uint8_t reset_flags;
	uint8_t overflow_code;
	uint8_t window_code;
	bool timeout_installed;
	/* WDTA0MD is write-once until the next module reset */
	bool mode_written;
	bool started;
	/* The ECM reported a WWDT error: the counter is stopped until a reset */
	bool expired;
	struct error_controller_callback ecm_cb;
};

/*
 * ================================================================
 * Hardware-specific helpers
 * ================================================================
 */

static uint8_t rcar_wwdt_read8(const struct device *dev, uint32_t offset)
{
	return sys_read8(DEVICE_MMIO_GET(dev) + offset);
}

static void rcar_wwdt_write8(const struct device *dev, uint32_t offset, uint8_t value)
{
	sys_write8(value, DEVICE_MMIO_GET(dev) + offset);
}

/*
 * WWDT error reported by the ECM. The counter is stopped and can only be
 * restarted by a reset.
 */
static void wwdt_rcar_ecm_handler(const struct device *ecm_dev,
				  struct error_controller_callback *cb)
{
	struct wwdt_rcar_data *data = CONTAINER_OF(cb, struct wwdt_rcar_data, ecm_cb);

	ARG_UNUSED(ecm_dev);

	data->expired = true;

	if (data->timeout_cb != NULL) {
		data->timeout_cb(data->dev, 0U);
	}
}

/*
 * Configure the ECM reaction to a WWDT error.
 *
 * The reaction follows the last timeout stage:
 * - WDT_FLAG_RESET_SOC: the ECM requests a SoC reset.
 * - WDT_FLAG_RESET_NONE with a callback: the ECM interrupt runs the callback.
 * - WDT_FLAG_RESET_NONE without a callback: the error is not reported.
 */
static int rcar_wwdt_error_detection_config(const struct device *dev)
{
	const struct wwdt_rcar_config *config = dev->config;
	struct wwdt_rcar_data *data = dev->data;
	const struct error_controller_dt_spec *ecm = &config->ecm;
	struct error_controller_source_cfg ecm_cfg = {
		.actions = ERROR_CONTROLLER_ACTION_NONE,
	};
	int ret;

	if (config->channel_id >= RCAR_WWDT_RT_CHANNEL_COUNT) {
		LOG_ERR("WWDT channel id %u is out of range", config->channel_id);
		return -EINVAL;
	}

	if (data->reset_flags == WDT_FLAG_RESET_SOC) {
		ecm_cfg.actions = ERROR_CONTROLLER_ACTION_RESET;
	} else if (data->timeout_cb != NULL) {
		ecm_cfg.actions = ERROR_CONTROLLER_ACTION_INTERRUPT;

		/* The callback must be registered before the interrupt reaction is enabled */
		error_controller_init_callback(&data->ecm_cb, wwdt_rcar_ecm_handler,
					       ecm->source);

		ret = error_controller_manage_callback(ecm->dev, &data->ecm_cb, true);
		if (ret != 0) {
			return ret;
		}
	} else {
		/* No reaction: detection is disabled below */
	}

	/* The ECM error status survives a reset other than power-on: drop a stale error */
	ret = error_controller_status_clear(ecm->dev, ecm->source);
	if (ret != 0) {
		return ret;
	}

	ret = error_controller_configure(ecm->dev, ecm->source, &ecm_cfg);
	if (ret != 0) {
		return ret;
	}

	return error_controller_source_enable(ecm->dev, ecm->source,
					      ecm_cfg.actions != ERROR_CONTROLLER_ACTION_NONE);
}

/* Raised at 75% of the overflow period, while the counter can still be refreshed */
static void wwdt_rcar_75percent_isr(const void *arg)
{
	const struct device *dev = arg;
	const struct wwdt_rcar_config *config = dev->config;
	struct wwdt_rcar_data *data = dev->data;

	/* The interrupt signal stays asserted for one RCLK cycle: avoid re-entering the ISR */
	k_busy_wait(DIV_ROUND_UP(USEC_PER_SEC, config->rclk_freq_hz));

	if (data->warning_cb != NULL) {
		data->warning_cb(dev, 0U);
	}
}

/* Check the WWDT error stage: the only stage, or the second one of a multistage timeout */
static int wwdt_rcar_check_error_stage(const struct wwdt_rcar_config *config,
				       const struct wdt_timeout_cfg *error)
{
	bool reset_soc = (error->flags & WDT_FLAG_RESET_MASK) == WDT_FLAG_RESET_SOC;

	if ((error->flags & ~WDT_RENESAS_RCAR_SUPPORTED_FLAGS) != 0) {
		return -ENOTSUP;
	}

	if (error->window.max == 0U || error->window.min > error->window.max) {
		return -EINVAL;
	}

	/* The ECM resets the SoC as it raises its interrupt: a timeout callback would not run */
	if (reset_soc && error->callback != NULL) {
		LOG_ERR("Timeout callback is not supported with SoC reset");
		return -ENOTSUP;
	}

	/* The errctls action cell lists the allowed ECM reactions */
	if (reset_soc && (config->ecm.actions & ERROR_CONTROLLER_ACTION_RESET) == 0U) {
		LOG_ERR("SoC reset requires ERROR_CONTROLLER_ACTION_RESET in errctls");
		return -ENOTSUP;
	}

	if (error->callback != NULL &&
	    (config->ecm.actions & ERROR_CONTROLLER_ACTION_INTERRUPT) == 0U) {
		LOG_ERR("Timeout callback requires ERROR_CONTROLLER_ACTION_INTERRUPT in errctls");
		return -ENOTSUP;
	}

	if (!reset_soc && error->callback == NULL) {
		LOG_WRN("No callback or SoC reset; a WWDT error will not be reported");
	}

	return 0;
}

/* Check the 75% warning stage: the first stage of a multistage timeout */
static int wwdt_rcar_check_warning_stage(const struct wwdt_rcar_config *config,
					 const struct wdt_timeout_cfg *warning,
					 const struct wdt_timeout_cfg *error)
{
	if (warning->flags != WDT_FLAG_RESET_NONE) {
		LOG_ERR("The warning stage takes WDT_FLAG_RESET_NONE");
		return -ENOTSUP;
	}

	if (warning->callback == NULL) {
		LOG_ERR("The warning stage takes a callback");
		return -EINVAL;
	}

	if (config->irq_config_func == NULL) {
		LOG_ERR("The warning stage requires the 75 percent warning interrupt "
			"in the 'interrupts' of this WWDT node");
		return -ENOTSUP;
	}

	/* The refresh window comes from the second stage and must open before the warning */
	if (warning->window.min != 0U || warning->window.max <= error->window.min ||
	    warning->window.max >= error->window.max) {
		LOG_ERR("The warning stage takes window.min 0 and a window.max within the "
			"second stage window");
		return -EINVAL;
	}

	return 0;
}

/*
 * Install one WWDT timeout configuration.
 *
 * window.max of the last stage is rounded up to a supported overflow period.
 * The window size (25%, 50%, 75% or 100%) applies to that period, so window.min
 * is rounded up as well.
 *
 * With CONFIG_WDT_MULTISTAGE, the first stage is the warning interrupt at 75% of
 * the overflow period and the second stage is the WWDT error. Only the second
 * stage window restricts the refresh.
 */
static int wdt_renesas_rcar_install_timeout(const struct device *dev,
					    const struct wdt_timeout_cfg *cfg)
{
	struct wwdt_rcar_data *data = dev->data;
	const struct wwdt_rcar_config *config = dev->config;
	const struct wdt_timeout_cfg *warning = NULL;
	const struct wdt_timeout_cfg *timeout = cfg;
	wdt_callback_t warning_cb = NULL;
	wdt_callback_t timeout_cb;
	uint64_t requested_cycles;
	uint32_t supported_cycles;
	uint8_t percentage;
	int ret;

	if (data->started) {
		LOG_ERR("Cannot change timeout settings after wdt setup");
		return -EBUSY;
	}

	/* Only one timeout is supported */
	if (data->timeout_installed) {
		return -ENOMEM;
	}

#ifdef CONFIG_WDT_MULTISTAGE
	if (cfg->next != NULL) {
		warning = cfg;
		timeout = cfg->next;

		if (timeout->next != NULL) {
			LOG_ERR("Only two timeout stages are supported");
			return -ENOTSUP;
		}
	}
#endif

	ret = wwdt_rcar_check_error_stage(config, timeout);
	if (ret != 0) {
		return ret;
	}

	timeout_cb = timeout->callback;

	if (warning != NULL) {
		ret = wwdt_rcar_check_warning_stage(config, warning, timeout);
		if (ret != 0) {
			return ret;
		}

		warning_cb = warning->callback;
	}

	/* Round up so that the overflow period is not shorter than requested */
	requested_cycles =
		DIV_ROUND_UP((uint64_t)timeout->window.max * config->rclk_freq_hz, 1000U);

	if (requested_cycles > WWDT_TIMEOUT_MAX_CYCLES) {
		LOG_ERR("Settings window.max exceeds maximum allowed value");
		return -EINVAL;
	}

	/* Overflow periods are powers of two from 2^9 to 2^16 CNTCLK cycles */
	supported_cycles = WWDT_TIMEOUT_MIN_CYCLES;
	data->overflow_code = WWDT_TIMEOUT_512;

	while (requested_cycles > supported_cycles) {
		supported_cycles <<= 1;
		data->overflow_code++;
	}

#ifdef CONFIG_WDT_MULTISTAGE
	/* The warning interrupt must not be raised before the first stage window.max */
	if (timeout != cfg &&
	    DIV_ROUND_UP((uint64_t)cfg->window.max * config->rclk_freq_hz, 1000U) >
		    (supported_cycles / 4U) * 3U) {
		LOG_ERR("The warning stage window.max exceeds 75%% of the overflow period");
		return -EINVAL;
	}
#endif

	percentage = ((uint64_t)(timeout->window.max - timeout->window.min) * 100U) /
		     timeout->window.max;

	switch (percentage) {
	case 25:
		data->window_code = WINDOW_25P;
		break;

	case 50:
		data->window_code = WINDOW_50P;
		break;

	case 75:
		data->window_code = WINDOW_75P;
		break;

	case 100:
		data->window_code = WINDOW_100P;
		break;

	default:
		LOG_ERR("The window size value provided for configuration is not supported.");
		return -ENOTSUP;
	}

	data->warning_cb = warning_cb;
	data->timeout_cb = timeout_cb;
	data->reset_flags = timeout->flags & WDT_FLAG_RESET_MASK;
	data->timeout_installed = true;

	return 0;
}

/* Configure and start the WWDT. The configuration cannot be changed afterwards. */
static int wdt_renesas_rcar_setup(const struct device *dev, uint8_t options)
{
	const struct wwdt_rcar_config *config = dev->config;
	struct wwdt_rcar_data *data = dev->data;
	uint8_t mode;
	int ret;

	if (!data->timeout_installed) {
		LOG_ERR("Wdt timeout should be installed before");
		return -EFAULT;
	}

	if (data->started || data->mode_written) {
		return -EBUSY;
	}

	/* Pausing the watchdog timer when the CPU is halted
	 * by the debugger is supported by default.
	 */
	if ((options & (WDT_OPT_PAUSE_IN_SLEEP)) != 0U) {
		LOG_ERR("Wdt pause in sleep mode not supported");
		return -ENOTSUP;
	}

	/* Start from the WDTA0MD reset value: reset mode, 75% interrupt disabled */
	mode = WDTA0ERM;

	mode |= WSIZE(data->window_code & WDTA0WS_MASK);

	mode |= WDTA0OVF(data->overflow_code);

	ret = rcar_wwdt_error_detection_config(dev);
	if (ret != 0) {
		LOG_ERR("Failed to configure WWDT error detection: %d", ret);
		return ret;
	}

	if (config->error_mode == ERM_NMI_MODE) {
		mode &= ~WDTA0ERM;
	}

	if (data->warning_cb != NULL) {
		mode |= WDTA0WIE;
	}

	data->mode_written = true;
	rcar_wwdt_write8(dev, WDTA0MD, mode);

	/* Keep the first trigger at least 3 CNTCLK cycles after the WDTA0MD update */
	k_busy_wait(DIV_ROUND_UP(3U * USEC_PER_SEC, config->rclk_freq_hz));

	if (rcar_wwdt_read8(dev, WDTA0MD) != mode) {
		LOG_ERR("WDTA0MD readback failed; a WWDT module reset is required");
		return -EIO;
	}

	/*
	 * H'AC starts the asynchronous WWDT counter.
	 * According to the HWUM, the counter may take up to 3 CNTCLK
	 * cycles to start after the write completes.
	 */
	rcar_wwdt_write8(dev, WDTA0WDTE, WDTA0RUN);

	data->started = true;

	return 0;
}

/*
 * Refresh the WWDT counter.
 *
 * R-Car WWDT supports only one timeout configuration for each instance WWDT.
 * Writing the run trigger value restarts the counter,
 * provided that the watchdog is running and the refresh occurs
 * within the configured WWDT window.
 * A feed fails with -EIO once the ECM has reported a WWDT error.
 */
static int wdt_renesas_rcar_feed(const struct device *dev, int channel_id)
{
	struct wwdt_rcar_data *data = dev->data;

	if (!data->started || channel_id != 0) {
		return -EINVAL;
	}

	if (data->expired) {
		return -EIO;
	}

	rcar_wwdt_write8(dev, WDTA0WDTE, WDTA0RUN);

	return 0;
}

/*
 * Disable the WWDT.
 *
 * On R-Car WWDT cannot be stopped by software after it has been started.
 * It returns to the stopped reset state only after a reset of the WWDT
 * reset domain.
 */
static int wdt_renesas_rcar_disable(const struct device *dev)
{
	struct wwdt_rcar_data *data = dev->data;

	/* WWDT is stopped with reset conditions after reset release. */
	if (!data->started) {
		LOG_ERR("wdt has not been enabled yet");
		return -EFAULT;
	}

	LOG_ERR("wdt can not be stopped once it has started");
	return -EPERM;
}

/*****************************************************************************
 * Device initialization
 ****************************************************************************/
static int wwdt_rcar_init(const struct device *dev)
{
	const struct wwdt_rcar_config *config = dev->config;
	struct wwdt_rcar_data *data = dev->data;
	int ret;

	if (!device_is_ready(config->ecm.dev)) {
		LOG_ERR("ECM device %s is not ready", config->ecm.dev->name);
		return -ENODEV;
	}

	data->dev = dev;

	ret = reset_line_assert_dt(&config->ms_reset_id0);
	if (ret < 0) {
		return ret;
	}

	ret = reset_line_assert_dt(&config->ms_reset_id1);
	if (ret < 0) {
		return ret;
	}

	ret = reset_line_deassert_dt(&config->ms_reset_id0);
	if (ret < 0) {
		return ret;
	}

	ret = reset_line_deassert_dt(&config->ms_reset_id1);
	if (ret < 0) {
		return ret;
	}

	k_busy_wait(WWDT_RESET_RELEASE_DELAY_US);

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);

	if (config->irq_config_func != NULL) {
		config->irq_config_func(dev);
	}

	return 0;
}

static DEVICE_API(wdt, wdt_renesas_rcar_api) = {
	.setup = wdt_renesas_rcar_setup,
	.disable = wdt_renesas_rcar_disable,
	.install_timeout = wdt_renesas_rcar_install_timeout,
	.feed = wdt_renesas_rcar_feed,
};

/*
 * Convert the string property into an enum at build time.
 */
#define RCAR_WWDT_CHANNEL_FROM_BASE(base)                                                          \
	((uint8_t)(((uintptr_t)(base) - (uintptr_t)R_WWDT0_BASE) /                                 \
		   (uintptr_t)R_WWDT_CHANNEL_ADDR_STRIDE))

#define WWDT_RCAR_ERROR_MODE(n)                                                                    \
	COND_CODE_1(							\
		DT_INST_ENUM_HAS_VALUE(n, error_mode, nmi),	\
		(ERM_NMI_MODE),				\
		(ERM_RESET_MODE))

/* errctls holds the ECM source of the reset mode output, then of the NMI mode output */
#define WWDT_RCAR_ECM_IDX(n) COND_CODE_1(DT_INST_ENUM_HAS_VALUE(n, error_mode, nmi), (1), (0))

#define WWDT_RCAR_CONFIG_FUNC(n, compat)                                                           \
	static void irq_config_func_##compat##n(const struct device *dev)                          \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), wwdt_rcar_75percent_isr,    \
			    DEVICE_DT_INST_GET(n), 0);                                             \
                                                                                                   \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}

#define WWDT_RCAR_IRQ_CONFIG_DEFINE(n, compat)                                                     \
	IF_ENABLED(DT_INST_IRQ_HAS_IDX(n, 0), (WWDT_RCAR_CONFIG_FUNC(n, compat)))

#define WWDT_RCAR_IRQ_CONFIG_GET(n, compat)                                                        \
	COND_CODE_1(DT_INST_IRQ_HAS_IDX(n, 0), (irq_config_func_##compat##n), (NULL))

#define WWDT_RCAR_INIT(n, compat)                                                                  \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, resets) == 2, "WWDT requires exactly two reset domains"); \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, errctls) == 2,                                            \
		     "WWDT requires the ECM sources of its reset and NMI outputs");                \
	BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(                                                      \
			     DT_INST_PHANDLE_BY_IDX(n, errctls, WWDT_RCAR_ECM_IDX(n))),            \
		     "WWDT requires an enabled ECM");                                              \
                                                                                                   \
	WWDT_RCAR_IRQ_CONFIG_DEFINE(n, compat)                                                     \
                                                                                                   \
	static struct wwdt_rcar_data wwdt_rcar_data_##compat##n;                                   \
                                                                                                   \
	static const struct wwdt_rcar_config wwdt_rcar_config_##compat##n = {                      \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.ms_reset_id0 = RESET_DT_SPEC_INST_GET_BY_IDX(n, 0),                               \
		.ms_reset_id1 = RESET_DT_SPEC_INST_GET_BY_IDX(n, 1),                               \
		.rclk_freq_hz = DT_INST_PROP_BY_PHANDLE(n, clocks, clock_frequency),               \
		.channel_id = RCAR_WWDT_CHANNEL_FROM_BASE(DT_INST_REG_ADDR(n)),                    \
		.error_mode = WWDT_RCAR_ERROR_MODE(n),                                             \
		.irq_config_func = WWDT_RCAR_IRQ_CONFIG_GET(n, compat),                            \
		.ecm = ERROR_CONTROLLER_DT_SPEC_GET_BY_IDX(DT_DRV_INST(n), errctls,                \
							   WWDT_RCAR_ECM_IDX(n)),                  \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, wwdt_rcar_init, NULL, &wwdt_rcar_data_##compat##n,                \
			      &wwdt_rcar_config_##compat##n, POST_KERNEL,                          \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &wdt_renesas_rcar_api);

DT_INST_FOREACH_STATUS_OKAY_VARGS(WWDT_RCAR_INIT, DT_DRV_COMPAT)
