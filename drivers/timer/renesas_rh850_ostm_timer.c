/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/timer/system_timer.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <r_ostm.h>

LOG_MODULE_REGISTER(renesas_rh850_ostm_timer);

#define DT_DRV_COMPAT renesas_rh850_ostm_timer
#define TIMER_NODE    DT_INST_PARENT(0)
#define TIMER_REG     ((R_OSTMn_Type *)DT_REG_ADDR(TIMER_NODE))

#if defined(CONFIG_TEST)
const int32_t z_sys_timer_irq_for_test = DT_IRQN(TIMER_NODE);
#endif

#ifdef CONFIG_SMP
void smp_timer_init(void)
{
	/* Nothing to do: OSTM is a single system-wide timer with no per-CPU state.
	 *  Its interrupt (INTC2) is bound to the PE that last called irq_enable().
	 */
}
#endif

/*
 * OSTM in free-run mode: a 32-bit up-counter (CNT) with an absolute compare
 * register (CMP) that raises the interrupt only when CNT equals CMP, so a
 * target written after CNT has passed it is missed for a whole counter period.
 * CMP must lead CNT by more than one count for the match to be caught.
 */
#define TIMER_CORE_BACKEND_COMPARE_EXACT
#define TIMER_CORE_COUNTER_WIDTH     32
#define TIMER_CORE_ALARM_LEAD_CYCLES 2

static inline uint32_t timer_driver_cycle_get(void)
{
	return TIMER_REG->OSTMnCNT;
}

static inline void timer_driver_set_compare(uint32_t cycles)
{
	TIMER_REG->OSTMnCMP = cycles;
}

#include "system_timer_generic.h"

BUILD_ASSERT(CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC % CONFIG_SYS_CLOCK_TICKS_PER_SEC == 0,
	     "OSTM clock must be an integer multiple of the tick rate");

void ostm_int_isr(void);

static const struct device *g_os_timer_dev = DEVICE_DT_INST_GET(0);

struct rh850_os_timer_config {
	const timer_api_t *fsp_api;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
};

struct rh850_os_timer_data {
	timer_cfg_t *fsp_cfg;
	timer_ctrl_t *fsp_ctrl;
};

void rh850_os_timer_ostm_isr(const struct device *arg)
{
	ARG_UNUSED(arg);
	ostm_int_isr();
}

static void ostm_irq_handler(timer_callback_args_t *arg)
{
	ARG_UNUSED(arg);

	/* ostm_int_isr() has already cleared the interrupt status. */
	timer_core_announce();
}

void sys_clock_disable(void)
{
	const struct rh850_os_timer_config *config = g_os_timer_dev->config;
	struct rh850_os_timer_data *data = g_os_timer_dev->data;

	config->fsp_api->close(data->fsp_ctrl);
}

static int sys_clock_driver_init(void)
{
	fsp_err_t ret;
	int err;
	const struct rh850_os_timer_config *config = g_os_timer_dev->config;
	struct rh850_os_timer_data *data = g_os_timer_dev->data;

	if (!device_is_ready(config->clock_dev)) {
		LOG_ERR("OSTM clock device is not ready");
		return -ENODEV;
	}

	err = clock_control_on(config->clock_dev, config->clock_subsys);
	if (err < 0) {
		LOG_ERR("OSTM module clock enable failed (err %d)", err);
		return err;
	}

	IRQ_CONNECT(DT_IRQN(TIMER_NODE), DT_IRQ(TIMER_NODE, priority), rh850_os_timer_ostm_isr,
		    DEVICE_DT_INST_GET(0), 0);

	data->fsp_cfg->period_counts = TIMER_CORE_CYC_PER_TICK;
	ret = config->fsp_api->open(data->fsp_ctrl, data->fsp_cfg);
	if (ret != FSP_SUCCESS) {
		LOG_ERR("timer initialize failed");
		return -EIO;
	}

	/* R_OSTM_Open() also enables the IRQ; keep it masked until
	 * timer_core_init() has seeded the announce baseline.
	 */
	irq_disable(DT_IRQN(TIMER_NODE));

	ret = config->fsp_api->start(data->fsp_ctrl);
	if (ret != FSP_SUCCESS) {
		LOG_ERR("timer start failed");
		return -EIO;
	}

	timer_core_init();

	/* Enable OSTM interrupts after initializing the timer core. */
	irq_enable(DT_IRQN(TIMER_NODE));

	return 0;
}

#define OS_TIMER_RH850_OSTM_INIT()                                                                 \
	const ostm_extended_cfg_t g_timer0_extend = {                                              \
		.generate_interrupt_when_starts = OSTM_GIWS_TYPE_DISABLED,                         \
		.ostm_mode = OSTM_TIMER_MODE_FREERUN,                                              \
		.counter_load_at_start = OSTM_COUNTER_START_RELOAD_ENABLE,                         \
		.output_setting = OSTM_OUTPUT_SOFTWARE_CONTROL_MODE,                               \
	};                                                                                         \
                                                                                                   \
	static timer_cfg_t g_timer0_cfg = {                                                        \
		.mode = TIMER_MODE_PERIODIC,                                                       \
		.period_counts = 0,                                                                \
		.channel = DT_PROP(TIMER_NODE, channel),                                           \
		.p_callback = ostm_irq_handler,                                                    \
		.p_context = (void *)DEVICE_DT_INST_GET(0),                                        \
		.p_extend = &g_timer0_extend,                                                      \
		.cycle_end_ipl = DT_IRQ(TIMER_NODE, priority),                                     \
		.cycle_end_irq = DT_IRQN(TIMER_NODE),                                              \
	};                                                                                         \
                                                                                                   \
	static ostm_instance_ctrl_t g_timer0_ctrl;                                                 \
                                                                                                   \
	static struct rh850_os_timer_data g_rh850_os_timer_data = {                                \
		.fsp_cfg = &g_timer0_cfg,                                                          \
		.fsp_ctrl = (timer_ctrl_t *)&g_timer0_ctrl,                                        \
	};                                                                                         \
                                                                                                   \
	struct rh850_os_timer_config g_rh850_os_timer_config = {                                   \
		.fsp_api = &g_timer_on_ostm,                                                       \
		.clock_dev = DEVICE_DT_GET(DT_CLOCKS_CTLR(TIMER_NODE)),                            \
		.clock_subsys = (clock_control_subsys_t)(uintptr_t)                                \
					DT_CLOCKS_CELL(TIMER_NODE, clk_id),                        \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(0, NULL, NULL, &g_rh850_os_timer_data, &g_rh850_os_timer_config,     \
			      PRE_KERNEL_2, CONFIG_SYSTEM_CLOCK_INIT_PRIORITY, NULL);              \
                                                                                                   \
	SYS_INIT(sys_clock_driver_init, PRE_KERNEL_2, CONFIG_SYSTEM_CLOCK_INIT_PRIORITY);

OS_TIMER_RH850_OSTM_INIT();
