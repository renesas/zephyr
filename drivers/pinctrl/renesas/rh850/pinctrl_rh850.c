/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/pinctrl.h>
#include <soc.h>

#ifdef CONFIG_PINCTRL_RENESAS_RH850_DNF
#include <errno.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/util.h>
#include "r_ioport.h"

LOG_MODULE_REGISTER(pinctrl_rh850, CONFIG_PINCTRL_LOG_LEVEL);

/*
 * Build-time check that the devicetree signal identifiers still match the
 * FSP ioport_filter_signal_t: number of signals, first and last signal.
 */
#if defined(CONFIG_SOC_SERIES_RH850U2A)
#include <zephyr/dt-bindings/pinctrl/renesas/pinctrl-rh850u2a.h>
#define RH850_DNF_SIGNAL_NUM  156
#define RH850_DNF_SIGNAL_LAST TAUJ3I3
#elif defined(CONFIG_SOC_SERIES_RH850U2B)
#include <zephyr/dt-bindings/pinctrl/renesas/pinctrl-rh850u2b.h>
#define RH850_DNF_SIGNAL_NUM  219
#define RH850_DNF_SIGNAL_LAST EM10_IN_Z
#elif defined(CONFIG_SOC_SERIES_RH850U2C)
#include <zephyr/dt-bindings/pinctrl/renesas/pinctrl-rh850u2c.h>
#define RH850_DNF_SIGNAL_NUM  164
#define RH850_DNF_SIGNAL_LAST SSIF1RXD
#else
#error "No RH850 DNF signal header for this SoC series"
#endif

#define RH850_DNF_ASSERT_SIGNAL_(name)                                                             \
	BUILD_ASSERT(RH850_DNF_IDX(RH850_DNF_##name) == IOPORT_FILTER_SIGNAL_##name,               \
		     "RH850_DNF_" #name " does not match ioport_filter_signal_t")
#define RH850_DNF_ASSERT_SIGNAL(name) RH850_DNF_ASSERT_SIGNAL_(name)

BUILD_ASSERT(IOPORT_FILTER_SIGNAL_MAX == RH850_DNF_SIGNAL_NUM,
	     "ioport_filter_signal_t changed, update the RH850 DNF signal identifiers");
RH850_DNF_ASSERT_SIGNAL(RLIN30RX);
RH850_DNF_ASSERT_SIGNAL(RH850_DNF_SIGNAL_LAST);

/*
 * Control block of the FSP IOPORT module used for the noise filter API only.
 * It is marked open without calling R_IOPORT_Open(), which would rewrite every
 * noise filter register from a static configuration.
 */
static ioport_instance_ctrl_t rh850_dnf_ioport_ctrl = {
	.open = IOPORT_OPEN,
};

/*
 * Configure the noise filter of every pin that lists a DNF signal. The FSP
 * writes DNFACTL, which is shared by a signal group, on every call: the last
 * configured signal of a group sets the sampling configuration of the group.
 */
static int rh850_dnf_apply(const pinctrl_soc_pin_t *pins, uint8_t pin_cnt)
{
	/* Serializes the read-modify-write of the shared DNFAEN registers */
	static struct k_spinlock lock;
	ioport_ctrl_t *const ctrl = &rh850_dnf_ioport_ctrl;

	for (uint8_t i = 0U; i < pin_cnt; i++) {
		const pinctrl_soc_pin_t *pin = &pins[i];
		ioport_filter_signal_t sig_id;
		ioport_filter_cfg_t cfg;
		k_spinlock_key_t key;
		fsp_err_t err;

		if ((pin->dnf_sig & RH850_DNF_VALID) == 0U) {
			continue;
		}

		sig_id = (ioport_filter_signal_t)RH850_DNF_IDX(pin->dnf_sig);
		if ((uint32_t)sig_id >= (uint32_t)IOPORT_FILTER_SIGNAL_MAX) {
			LOG_ERR("Invalid DNF signal %u", (unsigned int)sig_id);
			return -EINVAL;
		}

		cfg.number_sample = (ioport_filter_sample_t)FIELD_GET(RH850_DNF_CFG_SAMPLES_MSK,
								       pin->dnf_cfg);
		cfg.sampling_clock = (ioport_filter_clock_div_t)FIELD_GET(RH850_DNF_CFG_DIV_MSK,
									  pin->dnf_cfg);
		cfg.detection_mode = (ioport_filter_detection_t)FIELD_GET(RH850_DNF_CFG_EDGE_MSK,
									  pin->dnf_cfg);
		cfg.bypass_mode = (ioport_filter_select_t)FIELD_GET(RH850_DNF_CFG_BYPASS_MSK,
								    pin->dnf_cfg);

		key = k_spin_lock(&lock);

		/* Disable the filter while its sampling and edge settings change */
		err = R_IOPORT_NoiseFilterDisable(ctrl, sig_id);
		if (err == FSP_SUCCESS) {
			err = R_IOPORT_NoiseFilterCfg(ctrl, sig_id, &cfg);
		}
		if (err == FSP_SUCCESS) {
			err = R_IOPORT_NoiseFilterEnable(ctrl, sig_id);
		}

		k_spin_unlock(&lock, key);

		if (err != FSP_SUCCESS) {
			LOG_ERR("DNF signal %u configuration failed: %d", (unsigned int)sig_id,
				(int)err);
			return -EIO;
		}
	}

	return 0;
}
#endif /* CONFIG_PINCTRL_RENESAS_RH850_DNF */

static void rh850_pinctrl_configure_pcr(const pinctrl_soc_pin_t *pins, uint8_t pin_cnt)
{
	bsp_io_port_pin_t port_pin;

	R_BSP_PinAccessEnable();

	for (uint8_t i = 0U; i < pin_cnt; i++) {
		const pinctrl_soc_pin_t *pin = &pins[i];

		port_pin = pin->port_id | pin->pin_num;
		R_BSP_PortWriteEnable(port_pin);
		R_BSP_PinCfg(port_pin, pin->cfg);
		R_BSP_PortWriteDisable(port_pin);
	}

	R_BSP_PinAccessDisable();
}

int pinctrl_configure_pins(const pinctrl_soc_pin_t *pins, uint8_t pin_cnt, uintptr_t reg)
{
	ARG_UNUSED(reg);

#ifdef CONFIG_PINCTRL_RENESAS_RH850_DNF
	/* Configure the noise filters first, then the pins (same order as R_IOPORT_Open) */
	int ret = rh850_dnf_apply(pins, pin_cnt);

	if (ret < 0) {
		return ret;
	}
#endif

	rh850_pinctrl_configure_pcr(pins, pin_cnt);

	return 0;
}
