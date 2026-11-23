/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "zephyr/devicetree.h"
#define DT_DRV_COMPAT renesas_rx_spi_sci_b

#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/clock_control/renesas_rx_cgc.h>
#include <zephyr/irq.h>
#include <soc.h>
#include <instances/r_sci_b_spi.h>

#ifndef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
#include "rp_sci_b_spi.h"
#else /* CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */
#include <zephyr/drivers/interrupt_controller/intc_renesas_rx_grp_int_fsp.h>
#endif /* CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(renesas_rx_spi_sci_b, CONFIG_SPI_LOG_LEVEL);

#include "spi_context.h"

struct spi_renesas_rx_sci_b_config {
	const struct pinctrl_dev_config *pcfg;
	const struct device *clock_dev;
	const struct clock_control_rx_subsys_cfg clock_subsys;
	R_SCI_B0_Type *const regs;
#ifdef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
	uint8_t rxi_irq;
	uint8_t txi_irq;
	/*  Group interrupt controller for the transmit end interrupt (TEI) */
	const struct device *tei_ctrl;
	/*  Group interrupt number for the transmit end interrupt (TEI) */
	uint8_t tei_num;
	/*  Group interrupt controller for the error interrupt (ERI) */
	const struct device *eri_ctrl;
	/*  Group interrupt number for the error interrupt (ERI) */
	uint8_t eri_num;
#endif /* CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */
};

struct spi_renesas_rx_sci_b_data {
	struct spi_context ctx;
	struct spi_config config;
#ifdef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
	uint32_t data_len;
#endif
	sci_b_spi_instance_ctrl_t fsp_ctrl;
	spi_cfg_t fsp_cfg;
	sci_b_spi_extended_cfg_t fsp_ext_cfg;
	bool is_cs_active_state_same;
};

#ifdef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
extern void sci_b_spi_txi_isr(void);
extern void sci_b_spi_rxi_isr(void);
extern void sci_b_spi_tei_isr(void);
extern void sci_b_spi_eri_isr(void);
#endif

#define CS_GPIO_LOW_WHEN_ACTIVE  true
#define CS_GPIO_HIGH_WHEN_ACTIVE false

#define SPI_RENESAS_RX_SCI_B_IRQ_GET(id, name, cell)                                               \
	COND_CODE_1(DT_IRQ_HAS_NAME(id, name), (DT_IRQ_BY_NAME(id, name, cell)),                   \
		    ((IRQn_Type) FSP_INVALID_VECTOR))

#define SCI_B_GROUP_IRQ(id, name) DT_IRQ(DT_IRQ_INTC_BY_NAME(id, name), irq)

/*
 * This function help to control the cs gpio when changing the CS GPIO active state in
 * runtime.
 */
static inline void _renesas_rx_spi_context_cs_control(const struct device *dev, bool on,
						      bool force_off)
{
	struct spi_renesas_rx_sci_b_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;

	if ((ctx->config) && spi_cs_is_gpio(ctx->config)) {
		if (on) {
			gpio_pin_set_dt(&ctx->config->cs.gpio,
					(data->is_cs_active_state_same) ? 1 : 0);
			k_busy_wait(ctx->config->cs.delay);
		} else {
			if ((!force_off) && (ctx->config->operation & SPI_HOLD_ON_CS)) {
				return;
			}
			k_busy_wait(ctx->config->cs.delay);
			gpio_pin_set_dt(&ctx->config->cs.gpio,
					(data->is_cs_active_state_same) ? 0 : 1);
		}
	}
}

/*
 * This function should be called by drivers to control the chip select line in master mode
 * in the case of the CS being a GPIO, help to control the cs gpio when changing the CS GPIO
 * active state in runtime.
 */
static inline void renesas_rx_spi_context_cs_control(const struct device *dev, bool on)
{
	_renesas_rx_spi_context_cs_control(dev, on, false);
}

/*
 * Forcefully releases the spi context and removes the owner, allowing taking the lock
 * with spi_context_lock without the previous owner releasing the lock.
 * This function help to control the cs gpio when changing the CS GPIO active state in
 * runtime.
 */
static inline void renesas_rx_spi_context_unlock_unconditionally(const struct device *dev)
{
	struct spi_renesas_rx_sci_b_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;

	/* Forcing CS to go to inactive status */
	_renesas_rx_spi_context_cs_control(dev, false, true);

#ifdef CONFIG_MULTITHREADING
	if (!k_sem_count_get(&ctx->lock)) {
		ctx->owner = NULL;
		k_sem_give(&ctx->lock);
	}
#endif /* CONFIG_MULTITHREADING */
}

/* Check whether the configuration is similar */
static inline bool renesas_rx_sci_b_context_configured(const struct device *dev,
						       const struct spi_config *config)
{
	struct spi_renesas_rx_sci_b_data *data = dev->data;

	if ((data->config.frequency == config->frequency) &&
	    (data->config.operation == config->operation) &&
	    (data->config.peripheral == config->peripheral)) {
		return true;
	}

	return false;
}

static bool spi_renesas_rx_sci_b_transfer_ongoing(struct spi_renesas_rx_sci_b_data *data)
{
	return (spi_context_tx_on(&data->ctx) || spi_context_rx_on(&data->ctx));
}

#ifdef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
static void spi_renesas_rx_sci_b_retransmit(struct spi_renesas_rx_sci_b_data *data)
{
	fsp_err_t fsp_err;

	data->data_len = spi_context_max_continuous_chunk(&data->ctx);

	if (data->ctx.rx_buf == NULL) {
		fsp_err = R_SCI_B_SPI_Write(&data->fsp_ctrl, data->ctx.tx_buf, data->data_len,
					    SPI_BIT_WIDTH_8_BITS);
	} else if (data->ctx.tx_buf == NULL) {
		fsp_err = R_SCI_B_SPI_Read(&data->fsp_ctrl, data->ctx.rx_buf, data->data_len,
					   SPI_BIT_WIDTH_8_BITS);
	} else {
		fsp_err = R_SCI_B_SPI_WriteRead(&data->fsp_ctrl, data->ctx.tx_buf, data->ctx.rx_buf,
						data->data_len, SPI_BIT_WIDTH_8_BITS);
	}

	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("Continue transmission error!");
	}
}

static void spi_renesas_rx_sci_b_callback(spi_callback_args_t *p_args)
{
	struct device *dev = (struct device *)p_args->p_context;
	struct spi_renesas_rx_sci_b_data *data = dev->data;
	uint32_t data_receive_len;

	switch (p_args->event) {
	case SPI_EVENT_TRANSFER_COMPLETE:
		if (!spi_context_is_peripheral(&data->ctx)) {
			if (data->fsp_ctrl.rx_count == data->fsp_ctrl.count ||
			    data->fsp_ctrl.tx_count == data->fsp_ctrl.count) {

				data_receive_len = (!!(data->fsp_ctrl.rx_count))
							   ? (data->fsp_ctrl.rx_count)
							   : data->ctx.rx_len;

				spi_context_update_rx(&data->ctx, 1, data_receive_len);
			}

			if (data->fsp_ctrl.tx_count == data->fsp_ctrl.count) {
				spi_context_update_tx(&data->ctx, 1, data->data_len);
			}

			if (spi_renesas_rx_sci_b_transfer_ongoing(data)) {
				spi_renesas_rx_sci_b_retransmit(data);
				return;
			}
		}
#ifdef CONFIG_SPI_PERIPHERAL
		else {
			if (data->fsp_ctrl.rx_count == data->fsp_ctrl.count) {
				if (data->ctx.rx_buf != NULL && data->ctx.tx_buf != NULL) {
					data->ctx.recv_frames =
						MIN(spi_context_total_tx_len(&data->ctx),
						    spi_context_total_rx_len(&data->ctx));
				} else {
					if (data->ctx.tx_buf == NULL) {
						data->ctx.recv_frames = data->data_len;
					}
				}
			}
		}
#endif /* CONFIG_SPI_PERIPHERAL */
		renesas_rx_spi_context_cs_control(dev, false);
		spi_context_complete(&data->ctx, dev, 0);
		break;
	case SPI_EVENT_ERR_READ_OVERFLOW:
		renesas_rx_spi_context_cs_control(dev, false);
		spi_context_complete(&data->ctx, dev, -EIO);
		break;
	default:
		break;
	}
}
#else /* !CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */
static void renesas_rx_sci_b_transceive_data_polling(struct spi_renesas_rx_sci_b_data *data)
{
	uint8_t tx_byte;
	uint8_t rx_byte;
	fsp_err_t fsp_err;

	/* Start the polling transfer*/
	fsp_err = RP_SCI_B_SPI_StartTransferPolling(&data->fsp_ctrl);
	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("Start polling transfer error!");
	}

	do {
		/* Update tx data from tx_buf */
		if (spi_context_tx_buf_on(&data->ctx)) {
			tx_byte = *(uint8_t *)(data->ctx.tx_buf);
		} else {
			/* Do a dummy write if there is no tx buffer. */
			tx_byte = 0U;
		}

		fsp_err = RP_SCI_B_SPI_WriteOneBytePolling(&data->fsp_ctrl, tx_byte);
		if (fsp_err != FSP_SUCCESS) {
			LOG_ERR("Transmit data error!");
		}

		fsp_err = RP_SCI_B_SPI_ReadOneBytePolling(&data->fsp_ctrl, &rx_byte);
		if (fsp_err != FSP_SUCCESS) {
			LOG_ERR("Receive data error!");
		}

		/* Put received data to buffer if rx_buf not null and update rx context */
		if (data->ctx.rx_buf) {
			UNALIGNED_PUT(rx_byte, (uint8_t *)data->ctx.rx_buf);
		}

		if (spi_context_tx_on(&data->ctx)) {
			spi_context_update_tx(&data->ctx, 1, 1);
		}

		if (spi_context_rx_on(&data->ctx)) {
			spi_context_update_rx(&data->ctx, 1, 1);
		}

	} while (spi_renesas_rx_sci_b_transfer_ongoing(data));

	fsp_err = RP_SCI_B_SPI_EndTransferPolling(&data->fsp_ctrl);
	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("Stop polling transfer error!");
	}
}
#endif

static int spi_renesas_rx_sci_b_configure(const struct device *dev, const struct spi_config *config)
{
	struct spi_renesas_rx_sci_b_data *data = dev->data;
	fsp_err_t fsp_err;

	/* Check whether the configuration is changed */
	if (renesas_rx_sci_b_context_configured(dev, config)) {
		return 0;
	}

	if (config->operation & SPI_HALF_DUPLEX) {
		LOG_ERR("Half-duplex not supported");
		return -ENOTSUP;
	}

	if ((config->operation & SPI_FRAME_FORMAT_TI) == SPI_FRAME_FORMAT_TI) {
		LOG_ERR("TI frame format is not supported");
		return -ENOTSUP;
	}

	if (SPI_MODE_GET(config->operation) & SPI_MODE_LOOP) {
		LOG_ERR("Internal hardware loopback is not supported");
		return -ENOTSUP;
	}

	if (SPI_WORD_SIZE_GET(config->operation) != 8) {
		LOG_ERR("Word sizes other than 8 bits are not supported");
		return -ENOTSUP;
	}

	if ((config->operation & SPI_OP_MODE_PERIPHERAL) && !IS_ENABLED(CONFIG_SPI_PERIPHERAL)) {
		LOG_ERR("Kconfig for enable SPI in peripheral mode is not enabled");
		return -ENOTSUP;
	}

	if ((SPI_OP_MODE_GET(config->operation) == SPI_OP_MODE_CONTROLLER) &&
	    (config->frequency == 0)) {
		LOG_ERR("Invalid frequency value");
		return -EINVAL;
	}

	if (config->frequency > 2500000) {
		LOG_ERR("Frequencies more than 2,5 MHz are not supported");
		return -ENOTSUP;
	}

	if (SPI_OP_MODE_GET(config->operation) == SPI_OP_MODE_PERIPHERAL) {
		data->fsp_cfg.operating_mode = SPI_MODE_SLAVE;
	} else {
		data->fsp_cfg.operating_mode = SPI_MODE_MASTER;
	}

	if (SPI_MODE_GET(config->operation) & SPI_MODE_CPOL) {
		data->fsp_cfg.clk_polarity = SPI_CLK_POLARITY_HIGH;
	} else {
		data->fsp_cfg.clk_polarity = SPI_CLK_POLARITY_LOW;
	}

	if (SPI_MODE_GET(config->operation) & SPI_MODE_CPHA) {
		data->fsp_cfg.clk_phase = SPI_CLK_PHASE_EDGE_EVEN;
	} else {
		data->fsp_cfg.clk_phase = SPI_CLK_PHASE_EDGE_ODD;
	}

	if (config->operation & SPI_TRANSFER_LSB) {
		data->fsp_cfg.bit_order = SPI_BIT_ORDER_LSB_FIRST;
	} else {
		data->fsp_cfg.bit_order = SPI_BIT_ORDER_MSB_FIRST;
	}

	if (!(config->operation & SPI_OP_MODE_PERIPHERAL)) {
		fsp_err = R_SCI_B_SPI_CalculateBitrate(config->frequency,
						       data->fsp_ext_cfg.clock_source,
						       &data->fsp_ext_cfg.clk_div);
		if (fsp_err != FSP_SUCCESS) {
			return -EINVAL;
		}
	}

	data->fsp_cfg.p_extend = &data->fsp_ext_cfg;
#ifdef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
	data->fsp_cfg.p_callback = spi_renesas_rx_sci_b_callback;
#else
	data->fsp_cfg.p_callback = NULL;
#endif /* CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */

	if (data->fsp_ctrl.open != 0) {
		fsp_err = R_SCI_B_SPI_Close(&data->fsp_ctrl);
		if (fsp_err != FSP_SUCCESS) {
			return -EIO;
		}
		memset(&data->config, 0, sizeof(struct spi_config));
	}

	fsp_err = R_SCI_B_SPI_Open(&data->fsp_ctrl, &data->fsp_cfg);
	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("Failed to apply spi configuration");
		return -EINVAL;
	}
	memcpy(&data->config, config, sizeof(struct spi_config));
	data->ctx.config = &data->config;

	return 0;
}

static int transceive(const struct device *dev, const struct spi_config *config,
		      const struct spi_buf_set *tx_bufs, const struct spi_buf_set *rx_bufs,
		      bool asynchronous, spi_callback_t cb, void *userdata)
{
	struct spi_renesas_rx_sci_b_data *data = dev->data;
	bool cs_gpio_logic_when_active;
	bool cs_active_logic_config;
	int ret;
#ifdef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
	fsp_err_t fsp_err;
#endif /* CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */

	if (!tx_bufs && !rx_bufs) {
		return 0;
	}

#ifndef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
	if (asynchronous) {
		return -ENOTSUP;
	}
#endif /* CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */

	spi_context_lock(&data->ctx, asynchronous, cb, userdata, config);
	ret = spi_renesas_rx_sci_b_configure(dev, config);
	if (ret) {
		goto end;
	}
	/*
	 * For SCI B SPI, the hardware only supports 8-bit frames,
	 * so the data frame size must be 1 byte
	 */
	spi_context_buffers_setup(&data->ctx, tx_bufs, rx_bufs, 1);
	/* If current buffer has no data, do nothing */
	if ((!spi_context_tx_buf_on(&data->ctx)) && (!spi_context_rx_buf_on(&data->ctx))) {
		goto end;
	}

	/*
	 * The GPIO flags GPIO_ACTIVE_LOW/GPIO_ACTIVE_HIGH should be equivalent
	 * to SPI_CS_ACTIVE_HIGH/SPI_CS_ACTIVE_LOW options in struct spi_config.
	 * In runtime, there are some peripherals that need the CS level contrast
	 * to the CS defined in the device tree to make some actions sush as
	 * initialization. Ex: PMOD SD_CARD
	 */
	cs_gpio_logic_when_active = (!!(data->ctx.config->cs.gpio.dt_flags & GPIO_ACTIVE_LOW))
					    ? CS_GPIO_LOW_WHEN_ACTIVE
					    : CS_GPIO_HIGH_WHEN_ACTIVE;

	cs_active_logic_config = (!!(data->ctx.config->operation & SPI_CS_ACTIVE_HIGH))
					 ? CS_GPIO_HIGH_WHEN_ACTIVE
					 : CS_GPIO_LOW_WHEN_ACTIVE;

	if (cs_gpio_logic_when_active == cs_active_logic_config) {
		data->is_cs_active_state_same = true;
	} else {
		data->is_cs_active_state_same = false;
	}

	renesas_rx_spi_context_cs_control(dev, true);

#ifdef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
	if (data->ctx.rx_len == 0) {
		data->data_len = spi_context_is_peripheral(&data->ctx)
					 ? spi_context_total_tx_len(&data->ctx)
					 : data->ctx.tx_len;
	} else if (data->ctx.tx_len == 0) {
		data->data_len = spi_context_is_peripheral(&data->ctx)
					 ? spi_context_total_rx_len(&data->ctx)
					 : data->ctx.rx_len;
	} else {
		data->data_len = spi_context_is_peripheral(&data->ctx)
					 ? MAX(spi_context_total_tx_len(&data->ctx),
					       spi_context_total_rx_len(&data->ctx))
					 : MIN(data->ctx.tx_len, data->ctx.rx_len);
	}

	if (data->ctx.rx_buf == NULL) {
		fsp_err = R_SCI_B_SPI_Write(&data->fsp_ctrl, data->ctx.tx_buf, data->data_len,
					    SPI_BIT_WIDTH_8_BITS);
	} else if (data->ctx.tx_buf == NULL) {
		fsp_err = R_SCI_B_SPI_Read(&data->fsp_ctrl, data->ctx.rx_buf, data->data_len,
					   SPI_BIT_WIDTH_8_BITS);
	} else {
		fsp_err = R_SCI_B_SPI_WriteRead(&data->fsp_ctrl, data->ctx.tx_buf, data->ctx.rx_buf,
						data->data_len, SPI_BIT_WIDTH_8_BITS);
	}

	if (fsp_err != FSP_SUCCESS) {
		return -EIO;
	}
	ret = spi_context_wait_for_completion(&data->ctx);
#else
	renesas_rx_sci_b_transceive_data_polling(data);
	renesas_rx_spi_context_cs_control(dev, false);
	spi_context_complete(&data->ctx, dev, 0);
#endif /* CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */

#ifdef CONFIG_SPI_PERIPHERAL
	if (spi_context_is_peripheral(&data->ctx) && !ret) {
		ret = data->ctx.recv_frames;
	}
#endif /* CONFIG_SPI_PERIPHERAL */

end:
	spi_context_release(&data->ctx, ret);
	return ret;
}

static int spi_renesas_rx_sci_b_transceive(const struct device *dev,
					   const struct spi_config *config,
					   const struct spi_buf_set *tx_bufs,
					   const struct spi_buf_set *rx_bufs)
{
	return transceive(dev, config, tx_bufs, rx_bufs, false, NULL, NULL);
}

#ifdef CONFIG_SPI_ASYNC
static int spi_renesas_rx_sci_b_transceive_async(const struct device *dev,
						 const struct spi_config *config,
						 const struct spi_buf_set *tx_bufs,
						 const struct spi_buf_set *rx_bufs,
						 spi_callback_t cb, void *userdata)
{
	return transceive(dev, config, tx_bufs, rx_bufs, true, cb, userdata);
}
#endif /* CONFIG_SPI_ASYNC */

static int spi_renesas_rx_sci_b_release(const struct device *dev, const struct spi_config *config)
{
	renesas_rx_spi_context_unlock_unconditionally(dev);

	return 0;
}

static int spi_renesas_rx_sci_b_init(const struct device *dev)
{
	const struct spi_renesas_rx_sci_b_config *config = dev->config;
	struct spi_renesas_rx_sci_b_data *data = dev->data;
	const struct device *clock_dev = config->clock_dev;
	int ret;

	if (!device_is_ready(clock_dev)) {
		return -ENODEV;
	}

	ret = clock_control_on(config->clock_dev, (clock_control_subsys_t)&config->clock_subsys);
	if (ret < 0) {
		return ret;
	}

	if (strcmp(clock_dev->name, "sciclk") == 0) {
		data->fsp_ext_cfg.clock_source = SCI_B_SPI_SOURCE_CLOCK_SCISPICLK;
	} else {
		data->fsp_ext_cfg.clock_source = SCI_B_SPI_SOURCE_CLOCK_PCLK;
	}

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	ret = spi_context_cs_configure_all(&data->ctx);
	if (ret < 0) {
		return ret;
	}

	renesas_rx_spi_context_unlock_unconditionally(dev);

	return 0;
}

static DEVICE_API(spi, spi_renesas_rx_sci_b_driver_api) = {
	.transceive = spi_renesas_rx_sci_b_transceive,
#ifdef CONFIG_SPI_ASYNC
	.transceive_async = spi_renesas_rx_sci_b_transceive_async,
#endif /* CONFIG_SPI_ASYNC */
	.release = spi_renesas_rx_sci_b_release,
};

#ifdef CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT
static void sci_b_spi_txi_handler(const struct device *dev)
{
	struct spi_renesas_rx_sci_b_data *data = dev->data;
	uint32_t irq = data->fsp_cfg.txi_irq;
	BSP_ICU_IRQ_HANDLER(irq, sci_b_spi_txi_isr);
}

static void sci_b_spi_rxi_handler(const struct device *dev)
{
	struct spi_renesas_rx_sci_b_data *data = dev->data;
	uint32_t irq = data->fsp_cfg.rxi_irq;
	BSP_ICU_IRQ_HANDLER(irq, sci_b_spi_rxi_isr);
}

#define ICU_EVENT_SCI_RXI(channel) CONCAT(ICU_EVENT_RSCI, channel, _RXI)
#define ICU_EVENT_SCI_TXI(channel) CONCAT(ICU_EVENT_RSCI, channel, _TXI)

#define SPI_RX_SCI_TXI_RXI_INIT(index)                                                             \
	do {                                                                                       \
		int rxi_irq = DT_IRQ_BY_NAME(DT_INST_PARENT(index), rxi, irq);                     \
		int txi_irq = DT_IRQ_BY_NAME(DT_INST_PARENT(index), txi, irq);                     \
                                                                                                   \
		if (128 <= rxi_irq && rxi_irq < 144) {                                             \
			R_ICU->SLIXR[rxi_irq - 128].SLIXR =                                        \
				ICU_EVENT_SCI_RXI(DT_PROP(DT_INST_PARENT(index), channel));        \
		} else if (144 <= rxi_irq) {                                                       \
			R_ICU->SLIR[rxi_irq - 144].SLIR =                                          \
				ICU_EVENT_SCI_RXI(DT_PROP(DT_INST_PARENT(index), channel));        \
		}                                                                                  \
                                                                                                   \
		if (128 <= txi_irq && txi_irq < 144) {                                             \
			R_ICU->SLIXR[txi_irq - 128].SLIXR =                                        \
				ICU_EVENT_SCI_TXI(DT_PROP(DT_INST_PARENT(index), channel));        \
		} else if (144 <= txi_irq) {                                                       \
			R_ICU->SLIR[txi_irq - 144].SLIR =                                          \
				ICU_EVENT_SCI_TXI(DT_PROP(DT_INST_PARENT(index), channel));        \
		}                                                                                  \
                                                                                                   \
		IRQ_CONNECT(DT_IRQ_BY_NAME(DT_INST_PARENT(index), rxi, irq),                       \
			    DT_IRQ_BY_NAME(DT_INST_PARENT(index), rxi, priority),                  \
			    sci_b_spi_rxi_handler, DEVICE_DT_INST_GET(index), 0);                  \
		IRQ_CONNECT(DT_IRQ_BY_NAME(DT_INST_PARENT(index), txi, irq),                       \
			    DT_IRQ_BY_NAME(DT_INST_PARENT(index), txi, priority),                  \
			    sci_b_spi_txi_handler, DEVICE_DT_INST_GET(index), 0);                  \
		irq_enable(rxi_irq);                                                               \
		irq_enable(txi_irq);                                                               \
	} while (0);

#define SPI_RX_SCI_TEI_ERI_INIT(index)                                                             \
	do {                                                                                       \
		const struct spi_renesas_rx_sci_b_config *cfg = dev->config;                       \
		struct spi_renesas_rx_sci_b_data *data = dev->data;                                \
		err = 0;                                                                           \
		err = rx_grp_intc_callback_set(cfg->eri_ctrl, cfg->eri_num, sci_b_spi_eri_isr,     \
					       (void *)&data->fsp_ctrl);                           \
		if (err != 0) {                                                                    \
			LOG_ERR("Failed to set callback for group interrupt ERI: %d", err);        \
			return err;                                                                \
		}                                                                                  \
		err = rx_grp_intc_callback_set(cfg->tei_ctrl, cfg->tei_num, sci_b_spi_tei_isr,     \
					       (void *)&data->fsp_ctrl);                           \
		if (err != 0) {                                                                    \
			LOG_ERR("Failed to set callback for group interrupt TEI: %d", err);        \
			return err;                                                                \
		}                                                                                  \
                                                                                                   \
		err = rx_grp_intc_enable(cfg->tei_ctrl, cfg->tei_num);                             \
		if (err != 0) {                                                                    \
			LOG_ERR("Failed to allow interrupt request for TEI: %d", err);             \
			return err;                                                                \
		}                                                                                  \
	} while (0)

#define SPI_RX_SCI_IRQ_CONFIG_INIT(index)                                                          \
	.rxi_irq = DT_IRQ_BY_NAME(DT_INST_PARENT(index), rxi, irq),                                \
	.txi_irq = DT_IRQ_BY_NAME(DT_INST_PARENT(index), txi, irq),                                \
	.tei_ctrl = DEVICE_DT_GET(DT_IRQ_INTC_BY_NAME(DT_INST_PARENT(index), tei)),                \
	.tei_num = DT_IRQ_BY_NAME(DT_INST_PARENT(index), tei, irq),                                \
	.eri_ctrl = DEVICE_DT_GET(DT_IRQ_INTC_BY_NAME(DT_INST_PARENT(index), eri)),                \
	.eri_num = DT_IRQ_BY_NAME(DT_INST_PARENT(index), eri, irq)
#else /* CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */
#define SPI_RX_SCI_IRQ_CONFIG_INIT(index)
#define SPI_RX_SCI_TXI_RXI_INIT(index)
#define SPI_RX_SCI_TEI_ERI_INIT(index)
#endif /* CONFIG_SPI_RENESAS_RX_SCI_B_INTERRUPT */

#define RENESAS_RX_SPI_SCI_B_INIT(index)                                                           \
                                                                                                   \
	PINCTRL_DT_DEFINE(DT_INST_PARENT(index));                                                  \
                                                                                                   \
	static const struct spi_renesas_rx_sci_b_config spi_renesas_rx_sci_b_config_##index = {    \
		.pcfg = PINCTRL_DT_DEV_CONFIG_GET(DT_INST_PARENT(index)),                          \
		.clock_dev = DEVICE_DT_GET(DT_CLOCKS_CTLR(DT_INST_PARENT(index))),                 \
		.clock_subsys =                                                                    \
			{                                                                          \
				.mstp = (uint32_t)DT_CLOCKS_CELL_BY_IDX(DT_INST_PARENT(index), 0,  \
									mstp),                     \
				.stop_bit =                                                        \
					DT_CLOCKS_CELL_BY_IDX(DT_INST_PARENT(index), 0, stop_bit), \
			},                                                                         \
		.regs = (R_SCI_B0_Type *)DT_REG_ADDR(DT_INST_PARENT(index)),                       \
		SPI_RX_SCI_IRQ_CONFIG_INIT(index)};                                                \
                                                                                                   \
	static struct spi_renesas_rx_sci_b_data spi_renesas_rx_sci_b_data_##index = {              \
		SPI_CONTEXT_CS_GPIOS_INITIALIZE(DT_DRV_INST(index), ctx)                           \
			SPI_CONTEXT_INIT_LOCK(spi_renesas_rx_sci_b_data_##index, ctx),             \
		SPI_CONTEXT_INIT_SYNC(spi_renesas_rx_sci_b_data_##index, ctx),                     \
		.is_cs_active_state_same = true,                                                   \
		.fsp_cfg =                                                                         \
			{                                                                          \
				.channel = DT_PROP(DT_INST_PARENT(index), channel),                \
				.rxi_ipl = SPI_RENESAS_RX_SCI_B_IRQ_GET(DT_INST_PARENT(index),     \
									rxi, priority),            \
				.rxi_irq = SPI_RENESAS_RX_SCI_B_IRQ_GET(DT_INST_PARENT(index),     \
									rxi, irq),                 \
				.txi_ipl = SPI_RENESAS_RX_SCI_B_IRQ_GET(DT_INST_PARENT(index),     \
									txi, priority),            \
				.txi_irq = SPI_RENESAS_RX_SCI_B_IRQ_GET(DT_INST_PARENT(index),     \
									txi, irq),                 \
				.tei_ipl = (uint8_t)(SPI_RENESAS_RX_SCI_B_IRQ_GET(                 \
							     DT_INST_PARENT(index), tei, priority) \
							     << 8 |                                \
						     SCI_B_GROUP_IRQ(DT_INST_PARENT(index), tei)), \
				.tei_irq = SPI_RENESAS_RX_SCI_B_IRQ_GET(DT_INST_PARENT(index),     \
									tei, irq)                  \
						   << 8 |                                          \
					   SCI_B_GROUP_IRQ(DT_INST_PARENT(index), tei),            \
				.eri_ipl = (uint8_t)(SPI_RENESAS_RX_SCI_B_IRQ_GET(                 \
							     DT_INST_PARENT(index), eri, priority) \
							     << 8 |                                \
						     SCI_B_GROUP_IRQ(DT_INST_PARENT(index), eri)), \
				.eri_irq = SPI_RENESAS_RX_SCI_B_IRQ_GET(DT_INST_PARENT(index),     \
									eri, irq)                  \
						   << 8 |                                          \
					   SCI_B_GROUP_IRQ(DT_INST_PARENT(index), eri),            \
				.p_context = (void *)DEVICE_DT_GET(DT_DRV_INST(index)),            \
			},                                                                         \
	};                                                                                         \
                                                                                                   \
	static int spi_renesas_rx_sci_b_init##index(const struct device *dev)                      \
	{                                                                                          \
		int err = spi_renesas_rx_sci_b_init(dev);                                          \
		if (err != 0) {                                                                    \
			return err;                                                                \
		}                                                                                  \
		SPI_RX_SCI_TXI_RXI_INIT(index);                                                    \
		SPI_RX_SCI_TEI_ERI_INIT(index);                                                    \
		return 0;                                                                          \
	}                                                                                          \
                                                                                                   \
	SPI_DEVICE_DT_INST_DEFINE(index, spi_renesas_rx_sci_b_init##index, NULL,                   \
				  &spi_renesas_rx_sci_b_data_##index,                              \
				  &spi_renesas_rx_sci_b_config_##index, POST_KERNEL,               \
				  CONFIG_SPI_INIT_PRIORITY, &spi_renesas_rx_sci_b_driver_api);

DT_INST_FOREACH_STATUS_OKAY(RENESAS_RX_SPI_SCI_B_INIT)
