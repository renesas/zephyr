/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/clock.h>
#include <zephyr/timing/timing.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/renesas_rcar_generic.h>
#include <soc.h>

LOG_MODULE_REGISTER(soc_timing, CONFIG_SOC_LOG_LEVEL);

#define TIMING_TIMER DT_ALIAS(timing_timer)
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(TIMING_TIMER), "No timing timer specified in DT");

#define TMU_BASE    DT_REG_ADDR(DT_PARENT(TIMING_TIMER))
#define TMU_CHANNEL DT_REG_ADDR(TIMING_TIMER)

/* Register offset */
#define TMU_TSTR_OFFSET          (0x04)                  /* Timer start register */
#define TMU_TCOR_OFFSET(channel) (0x08 + 0x0C * channel) /* Timer constant register */
#define TMU_TCNT_OFFSET(channel) (0x0C + 0x0C * channel) /* Timer counter */
#define TMU_TCR_OFFSET(channel)  (0x10 + 0x0C * channel) /* Timer control register */
#define TMU_TCPR_OFFSET          (0x2C)                  /* Input capture register */

#define TMU_PERIOD_MAX      (0xFFFFFFFFU) /* Maximum period (32bit) */
#define TMU_TCR_DEFAULT_MSK (0x0U)        /* Default timer configuration mask */
#define TMU_TCR_TPSC_MSK    (0x7U)        /* TCR Timer Pre-scaler mask */

/* TMU clock configuration structs */
struct tmu_clock_config {
	const struct device *dev; /* clock controller */
	rcar_generic_clk_t cpg;   /* clock identifiers */
};

#if DT_CLOCKS_HAS_NAME(TIMING_TIMER, mod_clk)
static const struct tmu_clock_config mod_clk = {
	.dev = DEVICE_DT_GET(DT_CLOCKS_CTLR_BY_NAME(TIMING_TIMER, mod_clk)),
	.cpg = RCAR_DT_CLOCKS_CELL_BY_NAME(TIMING_TIMER, mod_clk)}; /* TMU module clock */
#endif

static const struct tmu_clock_config bus_clk = {
	.dev = DEVICE_DT_GET(DT_CLOCKS_CTLR_BY_NAME(TIMING_TIMER, bus_clk)),
	.cpg = RCAR_DT_CLOCKS_CELL_BY_NAME(TIMING_TIMER, bus_clk)}; /* TMU bus clock */

static uint32_t tmu_counter_clock_rate_hz;
static bool tmu_ready;

void soc_timing_init(void)
{
	uint32_t rate = 0U;
	int ret;

#if DT_CLOCKS_HAS_NAME(TIMING_TIMER, mod_clk)
	/* Module clock must be on before any TMU register access */
	if (clock_control_get_status(mod_clk.dev, RCAR_CLOCK_SUBSYS(mod_clk.cpg)) !=
	    CLOCK_CONTROL_STATUS_ON) {
		ret = clock_control_on(mod_clk.dev, RCAR_CLOCK_SUBSYS(mod_clk.cpg));
		if (ret < 0) {
			LOG_ERR("Failed to enable module clock (%d)", ret);
			goto fail;
		}
	}
#endif

	ret = clock_control_get_rate(bus_clk.dev, RCAR_CLOCK_SUBSYS(bus_clk.cpg), &rate);
	if (ret < 0) {
		LOG_ERR("Failed to get rate of bus clock (%d)", ret);
		goto fail;
	}

	/* Keep the configuration of a channel that is already running */
	if ((sys_read8(TMU_BASE + TMU_TSTR_OFFSET) & BIT(TMU_CHANNEL)) == 0U) {
		sys_write32(TMU_PERIOD_MAX, TMU_BASE + TMU_TCOR_OFFSET(TMU_CHANNEL));
		sys_write32(0U, TMU_BASE + TMU_TCNT_OFFSET(TMU_CHANNEL));
		sys_write16(TMU_TCR_DEFAULT_MSK, TMU_BASE + TMU_TCR_OFFSET(TMU_CHANNEL));
	} else {
		uint32_t tcor_reg = sys_read32(TMU_BASE + TMU_TCOR_OFFSET(TMU_CHANNEL));

		if (tcor_reg != TMU_PERIOD_MAX) {
			LOG_ERR("Counter should run on full range");
			goto fail;
		}
	}

	uint16_t tpsc = sys_read16(TMU_BASE + TMU_TCR_OFFSET(TMU_CHANNEL)) & TMU_TCR_TPSC_MSK;

	if (tpsc >= 5U) {
		LOG_ERR("Invalid TCR_TPSC value %u", tpsc);
		goto fail;
	}

	tmu_counter_clock_rate_hz = rate >> (2U * tpsc + 2U);
	tmu_ready = true;
	return;

fail:
	tmu_counter_clock_rate_hz = 0U;
	tmu_ready = false;
}

void soc_timing_start(void)
{
	if (!tmu_ready) {
		LOG_ERR("SoC Timing was not initialized");
		return;
	}

	/* Start the counter */
	uint8_t tstr_reg = sys_read8(TMU_BASE + TMU_TSTR_OFFSET);

	tstr_reg |= BIT(TMU_CHANNEL);
	sys_write8(tstr_reg, TMU_BASE + TMU_TSTR_OFFSET);
}

void soc_timing_stop(void)
{
	if (!tmu_ready) {
		LOG_ERR("SoC Timing was not initialized");
		return;
	}

	/* Stop the counter */
	uint8_t tstr_reg = sys_read8(TMU_BASE + TMU_TSTR_OFFSET);

	tstr_reg &= ~BIT(TMU_CHANNEL);
	sys_write8(tstr_reg, TMU_BASE + TMU_TSTR_OFFSET);
}

timing_t soc_timing_counter_get(void)
{
	if (!tmu_ready) {
		return 0U;
	}

	return (timing_t)~sys_read32(TMU_BASE + TMU_TCNT_OFFSET(TMU_CHANNEL));
}

uint64_t soc_timing_cycles_get(volatile timing_t *const start, volatile timing_t *const end)
{
	return ((uint32_t)*end - (uint32_t)*start);
}

uint64_t soc_timing_freq_get(void)
{
	return tmu_counter_clock_rate_hz;
}

uint64_t soc_timing_cycles_to_ns(uint64_t cycles)
{
	if (tmu_counter_clock_rate_hz == 0U) {
		LOG_ERR("SoC Timing was not initialized");
		return 0;
	}

	return (cycles / tmu_counter_clock_rate_hz * NSEC_PER_SEC +
		(cycles % tmu_counter_clock_rate_hz) * NSEC_PER_SEC / tmu_counter_clock_rate_hz);
}

uint64_t soc_timing_cycles_to_ns_avg(uint64_t cycles, uint32_t count)
{
	return soc_timing_cycles_to_ns(cycles) / count;
}

uint32_t soc_timing_freq_get_mhz(void)
{
	return (uint32_t)(soc_timing_freq_get() / 1000000);
}
