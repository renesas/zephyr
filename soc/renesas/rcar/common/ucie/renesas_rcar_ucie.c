/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT renesas_rcar_ucie

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "renesas_rcar_ucie.h"

#include <ucie_apb_register.h>
#include <ucie_common.h>

LOG_MODULE_REGISTER(renesas_rcar_ucie, CONFIG_RENESAS_RCAR_UCIE_LOG_LEVEL);

/* Required by DEVICE_MMIO_NAMED_* macros */
#define DEV_CFG(_dev)  ((const struct ucie_rcar_config *)(_dev)->config)
#define DEV_DATA(_dev) ((struct ucie_rcar_data *)(_dev)->data)

/* UCIEPWRMNGCTRL bits */
#define UCIEPWRMNGCTRL_SYS_AUX_PWR_DET    BIT(4)
#define UCIEPWRMNGCTRL_APP_READY_ENTR_L23 BIT(6)

/* UCIEICR13 bit of the frequency change handshake */
#define UCIEICR13_FREQ_CHANGE_REQ BIT(1)

/*
 * UCICORED1CK frequency in the Module Standby, PLL ON state. UCICORED2CK is
 * half of it (250 MHz), from the same divider.
 */
#define UCICORED1CK_STANDBY_HZ MHZ(500)

#define LINK_POLL_MS 1
#define HDMA_POLL_MS 1

/* R_UCIE_HDMA_CheckStop() results */
#define HDMA_CHECK_STOPPED 0U
#define HDMA_CHECK_ABORTED 2U
#define HDMA_CHECK_RUNNING 3U

/* Interrupt status from R_UCIE_HDMA_CheckStop(): cause of an aborted transfer */
#define HDMA_INT_STATUS_ERROR GENMASK(6, 3)

/* Register setting step that returns 0 when the expected state is reached */
typedef uint32_t (*ucie_rcar_check_fn)(e_ucie_ch_t ch);

struct ucie_rcar_config {
	DEVICE_MMIO_NAMED_ROM(apb);
	const struct device *clk_dev;
	clock_control_subsys_t clk_core;
	clock_control_subsys_t clk_peri;
	clock_control_subsys_t clk_cored1ck;
	struct reset_dt_spec rst_core;
	struct reset_dt_spec rst_peri;
	const struct device *power_domain;
	e_ucie_ch_t channel;
	e_ucie_mode_t mode;
	e_ucie_linkspeed_t speed;
	/* PCIe address map of the Root Complex: BAR0, BAR1 and the bridge windows */
	st_ucie_pcie_addr_cfg_t pcie_addr;
};

struct ucie_rcar_data {
	DEVICE_MMIO_NAMED_RAM(apb);
	struct k_mutex lock;
	/*
	 * True from the LTSM Reset state on: the module clocks are on and the
	 * resets are released, so the UCIe registers can be accessed. False in
	 * Module Standby, where the registers must not be accessed. It can be
	 * true while the link is down, for example after a link-up timeout.
	 */
	bool running;
	/* Link usable (see ucie_rcar_link_ready()), as last checked */
	bool link_up;
	/*
	 * PCI setting-3 done since the module start. After a link-up timeout
	 * the PCIe link can come up without it.
	 */
	bool pcie_ready;
	/*
	 * HDMA channels stopped by ucie_rcar_hdma_stop() or by a module stop, one
	 * bit per channel: [0] write channels, [1] read channels.
	 * ucie_rcar_hdma_start() clears the bit of its channel.
	 */
	uint32_t hdma_cancel[2];
};

/*
 * Module Standby, PLL OFF -> Module Standby, PLL ON. The SCP firmware wakes up
 * PLL9_n at boot. The UCIe core clock divider (UCIxCORECKCR) is set through
 * SCMI: UCICORED1CK at 500 MHz, UCICORED2CK at 250 MHz. UCICORED2CK uses the
 * same divider and stop bit, so only UCICORED1CK is set and turned on. Also
 * used after a module stop, where the same frequencies are required.
 */
static int ucie_rcar_clock_setup(const struct device *dev)
{
	const struct ucie_rcar_config *cfg = dev->config;
	int ret;

	ret = clock_control_set_rate(cfg->clk_dev, cfg->clk_cored1ck,
				     UINT_TO_POINTER(UCICORED1CK_STANDBY_HZ));
	if (ret < 0) {
		return ret;
	}

	return clock_control_on(cfg->clk_dev, cfg->clk_cored1ck);
}

static int ucie_rcar_reset_release(const struct reset_dt_spec *rst)
{
	int ret;

	ret = reset_line_assert_dt(rst);
	if (ret < 0) {
		return ret;
	}

	return reset_line_deassert_dt(rst);
}

/* Any state -> Module Standby, PLL ON: module reset and module stop */
static void ucie_rcar_module_stop(const struct device *dev)
{
	const struct ucie_rcar_config *cfg = dev->config;
	struct ucie_rcar_data *data = dev->data;
	int ret;

	/* UCIe IP core first, then the peripheral logic */
	ret = reset_line_assert_dt(&cfg->rst_core);
	if (ret < 0) {
		LOG_WRN("ch%u: core reset assert failed (%d)", (uint32_t)cfg->channel, ret);
	}

	ret = clock_control_off(cfg->clk_dev, cfg->clk_core);
	if (ret < 0) {
		LOG_WRN("ch%u: core clock off failed (%d)", (uint32_t)cfg->channel, ret);
	}

	ret = reset_line_assert_dt(&cfg->rst_peri);
	if (ret < 0) {
		LOG_WRN("ch%u: peri reset assert failed (%d)", (uint32_t)cfg->channel, ret);
	}

	ret = clock_control_off(cfg->clk_dev, cfg->clk_peri);
	if (ret < 0) {
		LOG_WRN("ch%u: peri clock off failed (%d)", (uint32_t)cfg->channel, ret);
	}

	data->running = false;
	data->link_up = false;
	data->pcie_ready = false;
	/* The module reset stops the transfers of all HDMA channels */
	data->hdma_cancel[0] = UINT32_MAX;
	data->hdma_cancel[1] = UINT32_MAX;
}

/* Module Standby, PLL ON -> LTSM Reset */
static int ucie_rcar_module_start(const struct device *dev)
{
	const struct ucie_rcar_config *cfg = dev->config;
	mm_reg_t pwrmngctrl = DEVICE_MMIO_NAMED_GET(dev, apb) + UCIE_APB_UCIEPWRMNGCTRL_OFFSET;
	uint32_t val;
	int ret;

	/* Peripheral logic: release Module STOP and reset first */
	ret = clock_control_on(cfg->clk_dev, cfg->clk_peri);
	if (ret < 0) {
		return ret;
	}

	ret = ucie_rcar_reset_release(&cfg->rst_peri);
	if (ret < 0) {
		return ret;
	}

	val = sys_read32(pwrmngctrl);
	val &= ~UCIEPWRMNGCTRL_SYS_AUX_PWR_DET;
	val |= UCIEPWRMNGCTRL_APP_READY_ENTR_L23;
	sys_write32(val, pwrmngctrl);

	/* UCIe IP core: release Module STOP and reset last */
	ret = clock_control_on(cfg->clk_dev, cfg->clk_core);
	if (ret < 0) {
		return ret;
	}

	return ucie_rcar_reset_release(&cfg->rst_core);
}

static int ucie_rcar_wait_step(ucie_rcar_check_fn check, e_ucie_ch_t ch)
{
	int64_t end = k_uptime_get() + CONFIG_RENESAS_RCAR_UCIE_LINKUP_TIMEOUT_MS;

	while (check(ch) != 0U) {
		if (k_uptime_get() >= end) {
			return -ETIMEDOUT;
		}

		k_msleep(LINK_POLL_MS);
	}

	return 0;
}

static int ucie_rcar_apb_wait(const struct device *dev, uint32_t offset, uint32_t mask,
			      uint32_t expect)
{
	mm_reg_t reg = DEVICE_MMIO_NAMED_GET(dev, apb) + offset;
	int64_t end = k_uptime_get() + CONFIG_RENESAS_RCAR_UCIE_LINKUP_TIMEOUT_MS;

	while ((sys_read32(reg) & mask) != expect) {
		if (k_uptime_get() >= end) {
			return -ETIMEDOUT;
		}

		k_msleep(LINK_POLL_MS);
	}

	return 0;
}

/* PCI setting-3: PCIe configuration space setting after the PCIe link-up */
static void ucie_rcar_pcie_post(const struct device *dev)
{
	const struct ucie_rcar_config *cfg = dev->config;
	struct ucie_rcar_data *data = dev->data;

	Ucie_Setup_PCIE_Post(cfg->channel, cfg->mode, &cfg->pcie_addr);
	data->pcie_ready = true;
}

/* LTSM Reset -> Link Training -> Active */
static int ucie_rcar_link_train(const struct device *dev)
{
	const struct ucie_rcar_config *cfg = dev->config;
	e_ucie_ch_t ch = cfg->channel;
	int ret;

	/* PHY setting-1 to -3: PHY, controller and mode registers */
	Ucie_Setup_Pre(ch, cfg->mode);

	/* PHY training-1: set the target link speed and start link training */
	Ucie_Start_Linkup(ch, cfg->mode, cfg->speed);

	/* PHY training-2: wait for the frequency change request of the PHY */
	ret = ucie_rcar_wait_step(Ucie_Wait_FreqChange_Req, ch);
	if (ret < 0) {
		LOG_WRN("ch%u: no frequency change request", (uint32_t)ch);
		return ret;
	}

	/* Frequency dependent PHY settings and acknowledge, always returns 0 */
	(void)Ucie_Ack_FreqChange(ch, cfg->speed);

	/* The PHY negates the request once it has seen the acknowledge */
	ret = ucie_rcar_apb_wait(dev, UCIE_APB_UCIEICR13_OFFSET, UCIEICR13_FREQ_CHANGE_REQ, 0U);
	if (ret < 0) {
		LOG_WRN("ch%u: frequency change request not negated", (uint32_t)ch);
		return ret;
	}

	/* Negate the acknowledge to end the handshake, ready for the next request */
	sys_write32(0U, DEVICE_MMIO_NAMED_GET(dev, apb) + UCIE_APB_UCIEPTR00_OFFSET);

	/* PHY training-3: wait for the LTSM to reach the Active state */
	ret = ucie_rcar_wait_step(Ucie_Wait_Linkup, ch);
	if (ret < 0) {
		LOG_WRN("ch%u: UCIe link training not completed", (uint32_t)ch);
		return ret;
	}

	/* PCI setting-1: PCIe controller setting before the PCIe link-up */
	Ucie_Setup_PCIE_Pre(ch, cfg->mode);

	/* PCI setting-2: enable the LTSSM, then wait for the data link layer up */
	Ucie_Setup_PCIE_Start_LinkUp(ch, cfg->mode);

	ret = ucie_rcar_wait_step(Ucie_Setup_PCIE_Wait_LinkUp, ch);
	if (ret < 0) {
		/*
		 * The LTSSM stays enabled, so the PCIe link can still come up.
		 * ucie_rcar_link_retry() then does PCI setting-3.
		 */
		LOG_WRN("ch%u: PCIe link-up not completed", (uint32_t)ch);
		return ret;
	}

	/* PCI setting-3 */
	ucie_rcar_pcie_post(dev);

	return 0;
}

/*
 * Bring the channel from Module Standby to the link Active state.
 * Returns -ETIMEDOUT only for a link-up step timeout. In that case the module
 * keeps running, so the registers stay accessible.
 */
static int ucie_rcar_bring_up(const struct device *dev)
{
	const struct ucie_rcar_config *cfg = dev->config;
	struct ucie_rcar_data *data = dev->data;
	int ret;

	ret = ucie_rcar_clock_setup(dev);
	if (ret < 0) {
		LOG_ERR("ch%u: core clock setting failed (%d)", (uint32_t)cfg->channel, ret);
		return -EIO;
	}

	ret = ucie_rcar_module_start(dev);
	if (ret < 0) {
		LOG_ERR("ch%u: module start failed (%d)", (uint32_t)cfg->channel, ret);
		ucie_rcar_module_stop(dev);
		return -EIO;
	}

	data->running = true;

	ret = ucie_rcar_link_train(dev);
	data->link_up = (ret == 0);

	return ret;
}

/*
 * Point the AXI register window at the PCIe controller registers (iATU, HDMA).
 * A link-up step that stops early can leave the window on the PHY registers.
 */
static void ucie_rcar_select_ctrl_regs(const struct device *dev)
{
	sys_write32(0U, DEVICE_MMIO_NAMED_GET(dev, apb) + UCIE_APB_UCIEDBIADR_OFFSET);
}

static bool ucie_rcar_hw_link_up(const struct device *dev)
{
	const struct ucie_rcar_config *cfg = dev->config;
	struct ucie_rcar_data *data = dev->data;

	if (!data->running) {
		return false;
	}

	return Ucie_Setup_PCIE_Wait_LinkUp(cfg->channel) == 0U;
}

/* The link can be used: PCIe data link layer up and PCI setting-3 done */
static bool ucie_rcar_link_ready(const struct device *dev)
{
	struct ucie_rcar_data *data = dev->data;

	return data->pcie_ready && ucie_rcar_hw_link_up(dev);
}

int ucie_rcar_link_status_get(const struct device *dev, bool *link_up)
{
	struct ucie_rcar_data *data = dev->data;

	if (link_up == NULL) {
		return -EINVAL;
	}

	(void)k_mutex_lock(&data->lock, K_FOREVER);
	data->link_up = ucie_rcar_link_ready(dev);
	*link_up = data->link_up;
	(void)k_mutex_unlock(&data->lock);

	return 0;
}

int ucie_rcar_link_retry(const struct device *dev)
{
	const struct ucie_rcar_config *cfg = dev->config;
	struct ucie_rcar_data *data = dev->data;
	int ret = 0;

	(void)k_mutex_lock(&data->lock, K_FOREVER);

	if (ucie_rcar_hw_link_up(dev)) {
		if (!data->pcie_ready) {
			/*
			 * The PCIe link came up after a link-up timeout. Complete
			 * the initialization flow; a module reset would take the
			 * link down.
			 */
			ucie_rcar_pcie_post(dev);
			LOG_INF("ch%u: link up", (uint32_t)cfg->channel);
		}

		data->link_up = true;
	} else {
		if (data->running) {
			ucie_rcar_module_stop(dev);
		}

		ret = ucie_rcar_bring_up(dev);
		if (ret == 0) {
			LOG_INF("ch%u: link up", (uint32_t)cfg->channel);
		}
	}

	(void)k_mutex_unlock(&data->lock);

	return ret;
}

/* The iATU region end address shares the upper 32 bits with the base address */
static bool ucie_rcar_iatu_in_4g(uint64_t addr, uint32_t size)
{
	return (addr >> 32) == ((addr + size - 1U) >> 32);
}

static bool ucie_rcar_iatu_region_valid(const struct device *dev, const st_ucie_iatu_cfg_t *cfg)
{
	const struct ucie_rcar_config *config = dev->config;

	return (cfg != NULL) && (cfg->ucie_ch == config->channel) &&
	       ((uint32_t)cfg->rgn <= (uint32_t)IATU_RGN31) &&
	       ((cfg->type == IATU_OUTBOUND) || (cfg->type == IATU_INBOUND));
}

int ucie_rcar_iatu_set(const struct device *dev, const st_ucie_iatu_cfg_t *cfg)
{
	struct ucie_rcar_data *data = dev->data;
	st_ucie_iatu_cfg_t hal_cfg;
	int ret = 0;

	if (!ucie_rcar_iatu_region_valid(dev, cfg) || (cfg->size == 0U) ||
	    ((cfg->size % UCIE_RCAR_IATU_ALIGN) != 0U) ||
	    ((cfg->mSrcAddr % UCIE_RCAR_IATU_ALIGN) != 0U) ||
	    ((cfg->mDestAddr % UCIE_RCAR_IATU_ALIGN) != 0U) ||
	    !ucie_rcar_iatu_in_4g(cfg->mSrcAddr, cfg->size) ||
	    !ucie_rcar_iatu_in_4g(cfg->mDestAddr, cfg->size)) {
		return -EINVAL;
	}

	/* The HAL functions take a non-const configuration */
	hal_cfg = *cfg;

	(void)k_mutex_lock(&data->lock, K_FOREVER);

	if (!data->running) {
		ret = -EIO;
	} else {
		ucie_rcar_select_ctrl_regs(dev);

		if (R_UCIE_IATU_SetRegion(&hal_cfg) != 0U) {
			ret = -EINVAL;
		}
	}

	(void)k_mutex_unlock(&data->lock);

	return ret;
}

int ucie_rcar_iatu_unset(const struct device *dev, const st_ucie_iatu_cfg_t *cfg)
{
	struct ucie_rcar_data *data = dev->data;
	st_ucie_iatu_cfg_t hal_cfg;
	int ret = 0;

	if (!ucie_rcar_iatu_region_valid(dev, cfg)) {
		return -EINVAL;
	}

	hal_cfg = *cfg;

	(void)k_mutex_lock(&data->lock, K_FOREVER);

	if (!data->running) {
		ret = -EIO;
	} else {
		ucie_rcar_select_ctrl_regs(dev);

		/*
		 * The HAL function only fails for an invalid channel, region or
		 * type, which are checked above.
		 */
		(void)R_UCIE_IATU_UnsetRegion(&hal_cfg);
	}

	(void)k_mutex_unlock(&data->lock);

	return ret;
}

/*
 * The HAL HDMA functions return the same error for an invalid channel or
 * direction and for a running channel, so the channel and direction are
 * checked here.
 */
static bool ucie_rcar_hdma_cfg_valid(const struct device *dev, const st_ucie_hdma_cfg_t *cfg)
{
	const struct ucie_rcar_config *config = dev->config;

	return (cfg != NULL) && (cfg->ucie_ch == config->channel) &&
	       ((uint32_t)cfg->hdma_ch <= (uint32_t)HDMA_CH31) &&
	       ((cfg->rw == HDMA_WRITE) || (cfg->rw == HDMA_READ));
}

/* Cancel bits of the direction of cfg, see ucie_rcar_data.hdma_cancel */
static uint32_t *ucie_rcar_hdma_cancel(const struct device *dev, const st_ucie_hdma_cfg_t *cfg)
{
	struct ucie_rcar_data *data = dev->data;

	return &data->hdma_cancel[(cfg->rw == HDMA_READ) ? 1 : 0];
}

int ucie_rcar_hdma_start(const struct device *dev, const st_ucie_hdma_cfg_t *cfg)
{
	struct ucie_rcar_data *data = dev->data;
	st_ucie_hdma_cfg_t hal_cfg;
	int ret = 0;

	if (!ucie_rcar_hdma_cfg_valid(dev, cfg) || (cfg->size == 0U)) {
		return -EINVAL;
	}

	hal_cfg = *cfg;

	(void)k_mutex_lock(&data->lock, K_FOREVER);

	if (!ucie_rcar_link_ready(dev)) {
		data->link_up = false;
		ret = -ENETDOWN;
	} else {
		ucie_rcar_select_ctrl_regs(dev);

		if (R_UCIE_HDMA_SetConfig(&hal_cfg) != 0U) {
			ret = -EBUSY;
		} else if (R_UCIE_HDMA_Start(&hal_cfg) != 0U) {
			ret = -EBUSY;
		} else {
			/* Transfer started */
			*ucie_rcar_hdma_cancel(dev, cfg) &= ~BIT((uint32_t)cfg->hdma_ch);
		}
	}

	(void)k_mutex_unlock(&data->lock);

	return ret;
}

/*
 * Calls R_UCIE_HDMA_CheckStop() every HDMA_POLL_MS until the channel is stopped
 * or aborted, with the lock held for one call only. The HAL then gives the
 * channel interrupt status in int_status and clears it. Returns -ECANCELED when
 * the channel is stopped and the transfer was stopped by ucie_rcar_hdma_stop()
 * or by a module stop, which can happen while the lock is released, and
 * -ECONNABORTED when the HDMA aborted the transfer with an error, also when a
 * stop was requested after that. The caller checks the channel and direction.
 */
static int ucie_rcar_hdma_poll(const struct device *dev, st_ucie_hdma_cfg_t *hal_cfg,
			       uint32_t *int_status)
{
	struct ucie_rcar_data *data = dev->data;
	const uint32_t *cancel = ucie_rcar_hdma_cancel(dev, hal_cfg);
	uint32_t bit = BIT((uint32_t)hal_cfg->hdma_ch);
	int64_t end = k_uptime_get() + CONFIG_RENESAS_RCAR_UCIE_HDMA_TIMEOUT_MS;
	int ret = -EAGAIN;
	bool last;

	while (ret == -EAGAIN) {
		last = (k_uptime_get() >= end);

		(void)k_mutex_lock(&data->lock, K_FOREVER);

		if (!data->running) {
			ret = -EIO;
		} else {
			ucie_rcar_select_ctrl_regs(dev);

			switch (R_UCIE_HDMA_CheckStop(hal_cfg, int_status)) {
			case HDMA_CHECK_STOPPED:
				/* The module reset also leaves the channel stopped */
				ret = ((*cancel & bit) != 0U) ? -ECANCELED : 0;
				break;
			case HDMA_CHECK_ABORTED:
				/* A stop request and the module reset leave the channel stopped */
				ret = -ECONNABORTED;
				break;
			case HDMA_CHECK_RUNNING:
				if (last) {
					ret = -ETIMEDOUT;
				}
				break;
			default:
				ret = -EINVAL;
				break;
			}
		}

		(void)k_mutex_unlock(&data->lock);

		if (ret == -EAGAIN) {
			k_msleep(HDMA_POLL_MS);
		}
	}

	return ret;
}

/*
 * The poll that sees the abort first gets the error in int_status, then the HAL
 * clears the ABORT and ERROR fields. A later poll reads the error as 0.
 */
static void ucie_rcar_hdma_log_abort(const struct device *dev, const st_ucie_hdma_cfg_t *cfg,
				     uint32_t int_status)
{
	const struct ucie_rcar_config *config = dev->config;

	LOG_ERR("ch%u: HDMA channel %u transfer aborted, error 0x%x", (uint32_t)config->channel,
		(uint32_t)cfg->hdma_ch, (uint32_t)FIELD_GET(HDMA_INT_STATUS_ERROR, int_status));
}

int ucie_rcar_hdma_wait(const struct device *dev, const st_ucie_hdma_cfg_t *cfg)
{
	st_ucie_hdma_cfg_t hal_cfg;
	uint32_t int_status = 0U;
	int ret;

	if (!ucie_rcar_hdma_cfg_valid(dev, cfg)) {
		return -EINVAL;
	}

	hal_cfg = *cfg;

	ret = ucie_rcar_hdma_poll(dev, &hal_cfg, &int_status);
	if (ret == -ECONNABORTED) {
		ucie_rcar_hdma_log_abort(dev, cfg, int_status);
		ret = -EIO;
	}

	return ret;
}

int ucie_rcar_hdma_stop(const struct device *dev, const st_ucie_hdma_cfg_t *cfg)
{
	struct ucie_rcar_data *data = dev->data;
	st_ucie_hdma_cfg_t hal_cfg;
	uint32_t int_status = 0U;
	int ret = 0;

	if (!ucie_rcar_hdma_cfg_valid(dev, cfg)) {
		return -EINVAL;
	}

	hal_cfg = *cfg;

	(void)k_mutex_lock(&data->lock, K_FOREVER);

	if (!data->running) {
		ret = -EIO;
	} else {
		ucie_rcar_select_ctrl_regs(dev);
		(void)R_UCIE_HDMA_Stop(&hal_cfg);
		*ucie_rcar_hdma_cancel(dev, cfg) |= BIT((uint32_t)cfg->hdma_ch);
	}

	(void)k_mutex_unlock(&data->lock);

	if (ret == 0) {
		/* The channel is stopped, also when it is aborted */
		ret = ucie_rcar_hdma_poll(dev, &hal_cfg, &int_status);
		/*
		 * An error aborted the transfer. The error is 0 when
		 * ucie_rcar_hdma_wait() saw the abort first and logged it.
		 */
		if ((ret == -ECONNABORTED) &&
		    (FIELD_GET(HDMA_INT_STATUS_ERROR, int_status) != 0U)) {
			ucie_rcar_hdma_log_abort(dev, cfg, int_status);
		}
		if ((ret == -ECANCELED) || (ret == -ECONNABORTED)) {
			ret = 0;
		}
	}

	if (ret == 0) {
		(void)k_mutex_lock(&data->lock, K_FOREVER);

		if (!data->running) {
			ret = -EIO;
		} else {
			ucie_rcar_select_ctrl_regs(dev);

			/* The HAL does not disable a channel that is running */
			if (R_UCIE_HDMA_Disable(&hal_cfg) != 0U) {
				ret = -EBUSY;
			}
		}

		(void)k_mutex_unlock(&data->lock);
	}

	return ret;
}

static int ucie_rcar_init(const struct device *dev)
{
	const struct ucie_rcar_config *cfg = dev->config;
	struct ucie_rcar_data *data = dev->data;
	int ret;

	(void)k_mutex_init(&data->lock);

	if (!device_is_ready(cfg->clk_dev) || !device_is_ready(cfg->rst_core.dev) ||
	    !device_is_ready(cfg->rst_peri.dev) || !device_is_ready(cfg->power_domain)) {
		LOG_ERR("ch%u: dependency not ready", (uint32_t)cfg->channel);
		return -ENODEV;
	}

	DEVICE_MMIO_NAMED_MAP(dev, apb, K_MEM_CACHE_NONE);

	/* Power ON -> Module Standby, PLL OFF */
	ret = pm_device_runtime_get(cfg->power_domain);
	if (ret < 0) {
		LOG_ERR("ch%u: power domain on failed (%d)", (uint32_t)cfg->channel, ret);
		return ret;
	}

	ret = ucie_rcar_bring_up(dev);
	if (ret == -ETIMEDOUT) {
		LOG_WRN("ch%u: link down", (uint32_t)cfg->channel);
		return 0;
	}

	if (ret < 0) {
		(void)pm_device_runtime_put(cfg->power_domain);
		return ret;
	}

	LOG_INF("ch%u: link up", (uint32_t)cfg->channel);

	return 0;
}

#define UCIE_RCAR_RESET_SPEC(n, name)                                                              \
	{                                                                                          \
		.dev = DEVICE_DT_GET(DT_INST_RESET_CTLR_BY_NAME(n, name)),                         \
		.id = DT_INST_RESET_CELL_BY_NAME(n, name, id),                                     \
	}

#define UCIE_RCAR_CLK_ID(n, clk) ((clock_control_subsys_t)DT_INST_CLOCKS_CELL_BY_NAME(n, clk, name))

#define UCIE_RCAR_SPEED(n) ((e_ucie_linkspeed_t)((DT_INST_PROP(n, data_rate_gbps) / 4) - 1))

/*
 * mode string to HAL mode. Only Root Complex mode is supported:
 * Endpoint mode also needs the Endpoint BAR setting, which is not implemented.
 */
#define UCIE_RCAR_MODE_rc UCIE_MODE_RC
#define UCIE_RCAR_MODE_ep UCIE_MODE_EP
#define UCIE_RCAR_MODE(n) UTIL_CAT(UCIE_RCAR_MODE_, DT_INST_STRING_TOKEN(n, mode))

/*
 * PCIe address map of the Root Complex: BAR0, BAR1 and the bridge windows. The
 * values are the ones of the initial sequence of the hardware manual. For the
 * other channel, the initial sequence changes only the register addresses.
 */
#define UCIE_RCAR_PCIE_ADDR                                                                        \
	{                                                                                          \
		.bar0 = 0x09100004U,                                                               \
		.bar1 = 0x00000000U,                                                               \
		.io_base_limit = 0x00004F40U,                                                      \
		.io_upper = 0x00000000U,                                                           \
		.mem_base_limit = 0x08FF08C0U,                                                     \
		.pref_base_limit = 0xB00FB000U,                                                    \
		.pref_base_upper = 0x00000000U,                                                    \
		.pref_limit_upper = 0x00000000U,                                                   \
	}

/*
 * Only 4 Gbps per pin is supported. 8 and 16 Gbps need a UCIe core clock change
 * between the frequency dependent PHY settings and the frequency change
 * acknowledge, which are both done in Ucie_Ack_FreqChange(). 12 Gbps needs a
 * 1500 MHz core clock, which UCIxCORECKCR cannot give from the fixed PLL9_n
 * frequency.
 */
#define UCIE_RCAR_INIT(n)                                                                          \
	BUILD_ASSERT(DT_INST_PROP(n, channel) < UCIE_CH_MAX, "channel: not supported by the HAL"); \
	BUILD_ASSERT(DT_INST_REG_ADDR_BY_NAME(n, axi) == UCIE_AXI_BASE(DT_INST_PROP(n, channel)),  \
		     "axi region must match the HAL base address of the channel");                 \
	BUILD_ASSERT(DT_INST_REG_ADDR_BY_NAME(n, apb) == UCIE_APB_BASE(DT_INST_PROP(n, channel)),  \
		     "apb region must match the HAL base address of the channel");                 \
	BUILD_ASSERT(DT_SAME_NODE(DT_INST_CLOCKS_CTLR_BY_NAME(n, core),                            \
				  DT_INST_CLOCKS_CTLR_BY_NAME(n, peri)),                           \
		     "core and peri clocks must use the same clock controller");                   \
	BUILD_ASSERT(DT_SAME_NODE(DT_INST_CLOCKS_CTLR_BY_NAME(n, core),                            \
				  DT_INST_CLOCKS_CTLR_BY_NAME(n, cored1ck)),                       \
		     "core and cored1ck clocks must use the same clock controller");               \
	BUILD_ASSERT(DT_INST_PROP(n, data_rate_gbps) == 4, "data-rate-gbps: only 4 is supported"); \
	BUILD_ASSERT(UCIE_RCAR_MODE(n) == UCIE_MODE_RC, "mode: only \"rc\" is supported");         \
                                                                                                   \
	static const struct ucie_rcar_config ucie_rcar_config_##n = {                              \
		DEVICE_MMIO_NAMED_ROM_INIT_BY_NAME(apb, DT_DRV_INST(n)),                           \
		.clk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(n, core)),                    \
		.clk_core = UCIE_RCAR_CLK_ID(n, core),                                             \
		.clk_peri = UCIE_RCAR_CLK_ID(n, peri),                                             \
		.clk_cored1ck = UCIE_RCAR_CLK_ID(n, cored1ck),                                     \
		.rst_core = UCIE_RCAR_RESET_SPEC(n, core),                                         \
		.rst_peri = UCIE_RCAR_RESET_SPEC(n, peri),                                         \
		.power_domain = DEVICE_DT_GET(DT_INST_PHANDLE(n, power_domains)),                  \
		.channel = (e_ucie_ch_t)DT_INST_PROP(n, channel),                                  \
		.mode = UCIE_RCAR_MODE(n),                                                         \
		.speed = UCIE_RCAR_SPEED(n),                                                       \
		.pcie_addr = UCIE_RCAR_PCIE_ADDR,                                                  \
	};                                                                                         \
                                                                                                   \
	static struct ucie_rcar_data ucie_rcar_data_##n;                                           \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, ucie_rcar_init, NULL, &ucie_rcar_data_##n, &ucie_rcar_config_##n, \
			      POST_KERNEL, CONFIG_RENESAS_RCAR_UCIE_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(UCIE_RCAR_INIT)
