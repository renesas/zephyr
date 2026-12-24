/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT renesas_rcar_swdt

#include <zephyr/device.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/drivers/syscon.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <r_swdt_reg.h>

LOG_MODULE_REGISTER(wdt_renesas_rcar_swdt, CONFIG_WDT_LOG_LEVEL);

#define SWDT_COUNTER_RANGE         65536U
#define SWDT_CKS1_DIV_4096         0U
/* TME, CKS0, CKS1 and SWTCNT are reflected after 2 counter clock cycles; wait 3 */
#define SWDT_SETTLE_US(_hz)        DIV_ROUND_UP(3U * USEC_PER_SEC, (_hz))
#define SWDT_WRFLG_TIMEOUT_US(_hz) (4U * SWDT_SETTLE_US(_hz))

/* Clock dividers indexed by SWTCSRA.CKS0; index 7 is the expanded mode with SWTCSRB.CKS1 = 0 */
static const uint16_t swdt_rcar_dividers[] = {1U, 4U, 16U, 32U, 64U, 128U, 1024U, 4096U};

struct swdt_rcar_config {
	DEVICE_MMIO_ROM; /* Must be first */
	const struct device *rst;
	struct reset_dt_spec reset0;
	struct reset_dt_spec reset1;
	uint32_t counter_freq_hz;
	uint32_t init_delay_ms;
	void (*irq_config)(void);
};

struct swdt_rcar_data {
	DEVICE_MMIO_RAM; /* Must be first */
	struct k_spinlock lock;
	struct k_work_delayable init_work;
	const struct device *dev;
	struct wdt_timeout_cfg timeout_cfg;
	/* -EAGAIN until the SWDT module is reset, then 0, or -EIO on failure */
	int hw_init_res;
	uint16_t reload;
	uint8_t divider;
	bool timeout_installed;
	bool started;
};

static bool swdt_rcar_counter_busy(const struct device *dev)
{
	return (sys_read8(DEVICE_MMIO_GET(dev) + SWTCSRA) & SWTCSRA_WRFLG) != 0U;
}

/* SWTCNT must not be written while WRFLG is 1 */
static bool swdt_rcar_load_counter(const struct device *dev)
{
	const struct swdt_rcar_config *config = dev->config;
	const struct swdt_rcar_data *data = dev->data;

	if (!WAIT_FOR(!swdt_rcar_counter_busy(dev), SWDT_WRFLG_TIMEOUT_US(config->counter_freq_hz),
		      k_busy_wait(1U))) {
		return false;
	}

	sys_write32(SWTCNT_KEY | data->reload, DEVICE_MMIO_GET(dev) + SWTCNT);

	return true;
}

/* Every write of this value clears WOVF, which is cleared by writing 0 */
static uint32_t swdt_rcar_csra_value(const struct swdt_rcar_data *data, bool run)
{
	uint32_t value = SWTCSRA_KEY | data->divider;

	if ((data->timeout_cfg.flags & WDT_FLAG_RESET_MASK) == WDT_FLAG_RESET_NONE) {
		value |= SWTCSRA_WOVFE;
	}

	if (run) {
		value |= SWTCSRA_TME;
	}

	return value;
}

/* Stop counting and disable the overflow interrupt; CKS0 is left unchanged */
static void swdt_rcar_stop(const struct device *dev)
{
	const struct swdt_rcar_config *config = dev->config;
	mem_addr_t base = DEVICE_MMIO_GET(dev);
	uint32_t cks0 = sys_read8(base + SWTCSRA) & SWTCSRA_CKS0_MASK;

	sys_write32(SWTCSRA_KEY | cks0, base + SWTCSRA);
	k_busy_wait(SWDT_SETTLE_US(config->counter_freq_hz));
}

static int swdt_rcar_set_reset_mask(const struct device *dev, bool masked)
{
	const struct swdt_rcar_config *config = dev->config;
	uint32_t value;
	uint32_t read_back = 0U;
	int lock_ret;
	int ret;

	/* RST_KCPROT_DIS disables the write protection of the Reset Controller registers */
	ret = syscon_write_reg(config->rst, RST_RESKCPROT0, RST_KCPROT_DIS);
	if (ret < 0) {
		return ret;
	}

	ret = syscon_read_reg(config->rst, RST_WDTRSTCR, &value);
	if (ret == 0) {
		if (masked) {
			value |= SWDT_RSTMSK;
		} else {
			/* Step 4 of the setting flow: writing 1 to SRES1FC5 clears RESF.SRES1F5 */
			ret = syscon_write_reg(config->rst, RST_RESFC, RST_SRES1FC5);
			value &= ~SWDT_RSTMSK;
		}
	}

	if (ret == 0) {
		ret = syscon_write_reg(config->rst, RST_WDTRSTCR, value);
	}

	if (ret == 0) {
		/* A dropped write is not reported, so read the mask back */
		ret = syscon_read_reg(config->rst, RST_WDTRSTCR, &read_back);
	}

	lock_ret = syscon_write_reg(config->rst, RST_RESKCPROT0, RST_KCPROT_EN);
	if (ret == 0) {
		ret = lock_ret;
	}

	if ((ret == 0) && (((read_back & SWDT_RSTMSK) != 0U) != masked)) {
		ret = -EIO;
	}

	return ret;
}

/* Raised only with WDT_FLAG_RESET_NONE; SWTCNT keeps counting from 0 after the overflow */
static void swdt_rcar_isr(const struct device *dev)
{
	const struct swdt_rcar_config *config = dev->config;
	struct swdt_rcar_data *data = dev->data;
	wdt_callback_t callback = NULL;
	k_spinlock_key_t key;

	key = k_spin_lock(&data->lock);

	if (data->started) {
		sys_write32(swdt_rcar_csra_value(data, true), DEVICE_MMIO_GET(dev) + SWTCSRA);
		callback = data->timeout_cfg.callback;
	}

	k_spin_unlock(&data->lock, key);

	/* Let the level interrupt deassert before the handler returns */
	k_busy_wait(SWDT_SETTLE_US(config->counter_freq_hz));

	if (callback != NULL) {
		callback(dev, 0);
	}
}

static int swdt_rcar_install_timeout(const struct device *dev, const struct wdt_timeout_cfg *cfg)
{
	const struct swdt_rcar_config *config = dev->config;
	struct swdt_rcar_data *data = dev->data;
	uint8_t reset_flag = cfg->flags & WDT_FLAG_RESET_MASK;
	k_spinlock_key_t key;
	uint64_t ticks;
	int ret = -EINVAL;

	if ((cfg->window.min != 0U) || (cfg->window.max == 0U)) {
		return -EINVAL;
	}

	if ((reset_flag != WDT_FLAG_RESET_NONE) && (reset_flag != WDT_FLAG_RESET_SOC)) {
		return -ENOTSUP;
	}

	/* The interrupt and the reset are raised by the same overflow */
	if ((reset_flag == WDT_FLAG_RESET_SOC) && (cfg->callback != NULL)) {
		return -ENOTSUP;
	}

	key = k_spin_lock(&data->lock);

	if (data->hw_init_res != 0) {
		ret = data->hw_init_res;
		goto unlock;
	}

	if (data->started) {
		ret = -EBUSY;
		goto unlock;
	}

	if (data->timeout_installed) {
		ret = -ENOMEM;
		goto unlock;
	}

	/* Use the smallest divider that covers the timeout and round the count up */
	for (uint8_t i = 0U; i < ARRAY_SIZE(swdt_rcar_dividers); i++) {
		ticks = DIV_ROUND_UP((uint64_t)cfg->window.max * config->counter_freq_hz,
				     (uint64_t)MSEC_PER_SEC * swdt_rcar_dividers[i]);

		if (ticks <= SWDT_COUNTER_RANGE) {
			data->divider = i;
			data->reload = (uint16_t)(SWDT_COUNTER_RANGE - ticks);
			data->timeout_cfg = *cfg;
			data->timeout_installed = true;
			ret = 0;
			break;
		}
	}

unlock:
	k_spin_unlock(&data->lock, key);

	if (ret == -EINVAL) {
		LOG_ERR("window.max of %u ms exceeds the counter range", cfg->window.max);
	}

	return ret;
}

static int swdt_rcar_setup(const struct device *dev, uint8_t options)
{
	const struct swdt_rcar_config *config = dev->config;
	struct swdt_rcar_data *data = dev->data;
	mem_addr_t base = DEVICE_MMIO_GET(dev);
	k_spinlock_key_t key;
	bool write_timeout = false;
	bool reset_soc;
	int ret = 0;

	/* The hardware always stops the counter in debug state, so that option needs no setting */
	if ((options & WDT_OPT_PAUSE_IN_SLEEP) != 0U) {
		return -ENOTSUP;
	}

	key = k_spin_lock(&data->lock);

	if (data->hw_init_res != 0) {
		ret = data->hw_init_res;
		goto unlock;
	}

	if (!data->timeout_installed) {
		ret = -EFAULT;
		goto unlock;
	}

	if (data->started) {
		ret = -EBUSY;
		goto unlock;
	}

	swdt_rcar_stop(dev);

	if (!swdt_rcar_load_counter(dev)) {
		write_timeout = true;
		ret = -EIO;
		goto unlock;
	}

	sys_write32(swdt_rcar_csra_value(data, false), base + SWTCSRA);
	sys_write32(SWTCSRB_KEY | SWDT_CKS1_DIV_4096, base + SWTCSRB);

	if (!WAIT_FOR(!swdt_rcar_counter_busy(dev), SWDT_WRFLG_TIMEOUT_US(config->counter_freq_hz),
		      k_busy_wait(1U))) {
		write_timeout = true;
		ret = -EIO;
		goto unlock;
	}

	reset_soc = (data->timeout_cfg.flags & WDT_FLAG_RESET_MASK) == WDT_FLAG_RESET_SOC;
	ret = swdt_rcar_set_reset_mask(dev, !reset_soc);
	if (ret < 0) {
		goto unlock;
	}

	/* TME must not be set in the same write as CKS0 */
	k_busy_wait(SWDT_SETTLE_US(config->counter_freq_hz));
	sys_write32(swdt_rcar_csra_value(data, true), base + SWTCSRA);
	data->started = true;

unlock:
	k_spin_unlock(&data->lock, key);

	if (write_timeout) {
		LOG_ERR("SWTCNT write is not completed");
	}

	return ret;
}

static int swdt_rcar_disable(const struct device *dev)
{
	struct swdt_rcar_data *data = dev->data;
	k_spinlock_key_t key;
	int ret = 0;

	key = k_spin_lock(&data->lock);

	if (data->hw_init_res != 0) {
		ret = data->hw_init_res;
		goto unlock;
	}

	/* Installed timeouts are dropped even when the watchdog is not running */
	data->timeout_installed = false;

	if (!data->started) {
		ret = -EFAULT;
		goto unlock;
	}

	swdt_rcar_stop(dev);
	ret = swdt_rcar_set_reset_mask(dev, true);

	data->started = false;

unlock:
	k_spin_unlock(&data->lock, key);

	return ret;
}

static int swdt_rcar_feed(const struct device *dev, int channel_id)
{
	struct swdt_rcar_data *data = dev->data;
	k_spinlock_key_t key;
	int ret = 0;

	key = k_spin_lock(&data->lock);

	if (data->hw_init_res != 0) {
		ret = data->hw_init_res;
	} else if (!data->started || (channel_id != 0)) {
		ret = -EINVAL;
	} else if (!swdt_rcar_load_counter(dev)) {
		ret = -EAGAIN;
	} else {
		/* Counter reloaded */
	}

	k_spin_unlock(&data->lock, key);

	return ret;
}

static void swdt_rcar_set_hw_init_res(struct swdt_rcar_data *data, int res)
{
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->hw_init_res = res;
	k_spin_unlock(&data->lock, key);
}

static int swdt_rcar_hw_init(const struct device *dev)
{
	const struct swdt_rcar_config *config = dev->config;
	int ret;

	if ((sys_read8(DEVICE_MMIO_GET(dev) + SWTCSRA) & SWTCSRA_TME) != 0U) {
		/* The SWDT is in use; a module reset would stop it */
		LOG_ERR("SWDT still in use");
		return -EIO;
	}

	/* Return the registers to their reset values, with the counter stopped */
	ret = reset_line_assert_dt(&config->reset0);
	if (ret == 0) {
		ret = reset_line_assert_dt(&config->reset1);
	}

	if (ret == 0) {
		ret = reset_line_deassert_dt(&config->reset0);
	}

	if (ret == 0) {
		ret = reset_line_deassert_dt(&config->reset1);
	}

	if (ret < 0) {
		LOG_ERR("SWDT module reset failed (%d)", ret);
		return ret;
	}

	config->irq_config();

	swdt_rcar_set_hw_init_res(dev->data, 0);

	return 0;
}

static void swdt_rcar_init_work(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct swdt_rcar_data *data = CONTAINER_OF(dwork, struct swdt_rcar_data, init_work);
	int ret;

	ret = swdt_rcar_hw_init(data->dev);
	if (ret < 0) {
		swdt_rcar_set_hw_init_res(data, -EIO);
	}
}

static int swdt_rcar_init(const struct device *dev)
{
	const struct swdt_rcar_config *config = dev->config;
	struct swdt_rcar_data *data = dev->data;
	int ret = 0;

	if (!device_is_ready(config->rst)) {
		return -ENODEV;
	}

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);

	if (config->init_delay_ms == 0U) {
		ret = swdt_rcar_hw_init(dev);
		if (ret < 0) {
			swdt_rcar_set_hw_init_res(data, -EIO);
		}
	} else {
		data->dev = dev;
		k_work_init_delayable(&data->init_work, swdt_rcar_init_work);
		(void)k_work_schedule(&data->init_work, K_MSEC(config->init_delay_ms));
	}

	return ret;
}

static DEVICE_API(wdt, swdt_rcar_api) = {
	.setup = swdt_rcar_setup,
	.disable = swdt_rcar_disable,
	.install_timeout = swdt_rcar_install_timeout,
	.feed = swdt_rcar_feed,
};

#define SWDT_RCAR_INIT(n)                                                                          \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, resets) == 2, "SWDT requires exactly two reset domains"); \
	BUILD_ASSERT(DT_INST_PROP_BY_PHANDLE(n, clocks, clock_frequency) > 0,                      \
		     "The counter clock frequency must be set");                                   \
                                                                                                   \
	static void swdt_rcar_irq_config_##n(void)                                                 \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), swdt_rcar_isr,              \
			    DEVICE_DT_INST_GET(n), DT_INST_IRQ(n, flags));                         \
                                                                                                   \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
                                                                                                   \
	static struct swdt_rcar_data swdt_rcar_data_##n = {                                        \
		.hw_init_res = -EAGAIN,                                                            \
	};                                                                                         \
                                                                                                   \
	static const struct swdt_rcar_config swdt_rcar_config_##n = {                              \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.rst = DEVICE_DT_GET(DT_INST_PHANDLE(n, renesas_rst)),                             \
		.reset0 = RESET_DT_SPEC_INST_GET_BY_IDX(n, 0),                                     \
		.reset1 = RESET_DT_SPEC_INST_GET_BY_IDX(n, 1),                                     \
		.counter_freq_hz = DT_INST_PROP_BY_PHANDLE(n, clocks, clock_frequency),            \
		.init_delay_ms = COND_CODE_1(DT_INST_PROP(n, zephyr_deferred_init), (0U),          \
					     (CONFIG_WDT_RENESAS_RCAR_SWDT_INIT_DELAY_MS)),        \
		.irq_config = swdt_rcar_irq_config_##n,                                            \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, swdt_rcar_init, NULL, &swdt_rcar_data_##n, &swdt_rcar_config_##n, \
			      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &swdt_rcar_api);

DT_INST_FOREACH_STATUS_OKAY(SWDT_RCAR_INIT)
