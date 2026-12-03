/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Public API for the Renesas R-Car Sampling Rate Converter Unit (SCU) driver.
 */

#ifndef ZEPHYR_SOC_RENESAS_RCAR_COMMON_SCU_H_
#define ZEPHYR_SOC_RENESAS_RCAR_COMMON_SCU_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Renesas R-Car SCU driver interface
 * @defgroup rcar_scu_interface Renesas R-Car SCU
 * @ingroup io_interfaces
 *
 * This is a vendor-specific driver interface. It is not an implementation of a
 * generic Zephyr API such as I2S, DMA or audio codec: the SCU is an in-line audio
 * processing block (SRC, CTU, MIX, DVC) placed between the audio DMA and the SSIU,
 * and no generic Zephyr API class covers it.
 *
 * The functions are implemented by the @c renesas,rcar-scu driver
 * (soc/renesas/rcar/common/scu/renesas_rcar_scu.c), which forwards each call to the Renesas
 * FSP SCU HAL.
 *
 * Unless stated otherwise, the functions return:
 * - 0 on success,
 * - -EINVAL if an argument is invalid,
 * - -ERANGE if a volume or gain value is out of range,
 * - -EACCES if a resource is used before it is configured,
 * - -EBUSY if a resource is already running or in use,
 * - -ETIMEDOUT if the hardware does not stop in time,
 * - -ENOTSUP if the operation is not supported,
 * - -EIO on any other HAL error.
 *
 * @{
 */

#define RCAR_SCU_SRC_COUNT       10U
#define RCAR_SCU_CMD_COUNT       2U
#define RCAR_SCU_MAX_CHANNELS    8U
#define RCAR_SCU_MAX_MIX_INPUTS  4U
#define RCAR_SCU_CTU_INPUT_COUNT 4U

/* Bit masks that select all SRC, respectively all CMD, of an SCU in a resource set */
#define RCAR_SCU_SRC_MASK_ALL 0x03FFU
#define RCAR_SCU_CMD_MASK_ALL 0x03U

/*
 * Number of Audio-DMACpp instances of an SCU: the length of the renesas,audio-dmacpps property.
 * Every SCU of the SoC lists the same number of instances. The driver checks at build time that
 * it does not exceed the capacity of the HAL.
 */
#define RCAR_SCU_DMACPP_INSTANCE_COUNT \
	DT_PROP_LEN(DT_COMPAT_GET_ANY_STATUS_OKAY(renesas_rcar_scu), renesas_audio_dmacpps)
#define RCAR_SCU_DMACPP_CHANNEL_COUNT  29U

/*
 * Audio-DMACpp instance (index in renesas,audio-dmacpps) that links the SCU with the SSIU of the
 * same unit.
 */
#define RCAR_SCU_DMACPP_LOCAL_INSTANCE 0U

/* Number of SSI of the SSIU linked to an SCU */
#define RCAR_SCU_SSI_COUNT 10U

/** @name SCU events, as reported to the callback and selected with rcar_scu_set_event_mask() */
/** @{ */
#define RCAR_SCU_EVENT_NONE              0UL
#define RCAR_SCU_EVENT_SRC_OUT_OVERFLOW  (1UL << 0)
#define RCAR_SCU_EVENT_SRC_IN_UNDERFLOW  (1UL << 1)
#define RCAR_SCU_EVENT_SRC_IN_OVERFLOW   (1UL << 2)
#define RCAR_SCU_EVENT_SRC_OUT_UNDERFLOW (1UL << 3)
#define RCAR_SCU_EVENT_CMD_OUT_OVERFLOW  (1UL << 4)
/*
 * DVC events. They report a state of the DVC that cannot be cleared by software: the event is
 * reported once and its interrupt is then disabled. Select the event again with
 * rcar_scu_set_event_mask() to receive it again.
 */
#define RCAR_SCU_EVENT_DVC_ZERO_CROSS    (1UL << 5)
#define RCAR_SCU_EVENT_DVC_RAMP_LEVEL    (1UL << 6)
#define RCAR_SCU_EVENT_DVC_RAMP_MUTE     (1UL << 7)

/* Error events: the status flag is cleared by writing 1 */
#define RCAR_SCU_EVENT_W1C_MASK                                                                    \
	(RCAR_SCU_EVENT_SRC_OUT_OVERFLOW | RCAR_SCU_EVENT_SRC_IN_UNDERFLOW |                      \
	 RCAR_SCU_EVENT_SRC_IN_OVERFLOW | RCAR_SCU_EVENT_SRC_OUT_UNDERFLOW |                      \
	 RCAR_SCU_EVENT_CMD_OUT_OVERFLOW)

#define RCAR_SCU_EVENT_DVC_MASK                                                                    \
	(RCAR_SCU_EVENT_DVC_ZERO_CROSS | RCAR_SCU_EVENT_DVC_RAMP_LEVEL |                          \
	 RCAR_SCU_EVENT_DVC_RAMP_MUTE)

#define RCAR_SCU_EVENT_ALL_MASK (RCAR_SCU_EVENT_W1C_MASK | RCAR_SCU_EVENT_DVC_MASK)
/** @} */

/** @brief Source of a timing signal (SRC and CMD IN_TIMSEL/OUT_TIMSEL). */
enum rcar_scu_timing_source {
	RCAR_SCU_TIMING_AUDIO_CLKA = 0x00,
	RCAR_SCU_TIMING_AUDIO_CLKB = 0x01,
	RCAR_SCU_TIMING_AUDIO_CLKC = 0x02,
	RCAR_SCU_TIMING_BRGA = 0x03,
	RCAR_SCU_TIMING_BRGB = 0x04,

	RCAR_SCU_TIMING_SSI_WS0 = 0x06,
	RCAR_SCU_TIMING_SSI_WS1 = 0x07,
	RCAR_SCU_TIMING_SSI_WS2 = 0x08,
	RCAR_SCU_TIMING_SSI_WS3 = 0x09,
	RCAR_SCU_TIMING_SSI_WS4 = 0x0A,
	RCAR_SCU_TIMING_SSI_WS5 = 0x0B,
	RCAR_SCU_TIMING_SSI_WS6 = 0x0C,
	RCAR_SCU_TIMING_SSI_WS7 = 0x0D,
	RCAR_SCU_TIMING_SSI_WS9 = 0x0E,

	RCAR_SCU_TIMING_AVB0 = 0x10,
	RCAR_SCU_TIMING_AVB1 = 0x11,
	RCAR_SCU_TIMING_AVB2 = 0x12,
	RCAR_SCU_TIMING_AVB3 = 0x13,
	RCAR_SCU_TIMING_AVB4 = 0x14,
	RCAR_SCU_TIMING_AVB5 = 0x15,
	RCAR_SCU_TIMING_AVB6 = 0x16,
	RCAR_SCU_TIMING_AVB7 = 0x17,
};

/** @brief Number of valid bits of a sample. */
enum rcar_scu_bit_width {
	RCAR_SCU_BIT_WIDTH_8 = 8,
	RCAR_SCU_BIT_WIDTH_16 = 16,
	RCAR_SCU_BIT_WIDTH_18 = 18,
	RCAR_SCU_BIT_WIDTH_20 = 20,
	RCAR_SCU_BIT_WIDTH_22 = 22,
	RCAR_SCU_BIT_WIDTH_24 = 24,
};

/** @brief Data path of a CMD. */
enum rcar_scu_cmd_case {
	RCAR_SCU_CMD_CASE_CTU_MIX_DVC = 0, /**< CTU, MIX and DVC */
	RCAR_SCU_CMD_CASE_INPUT0_DVC = 1,  /**< input 0 to DVC */
	RCAR_SCU_CMD_CASE_INPUT1_DVC = 2,  /**< input 1 to DVC */
	RCAR_SCU_CMD_CASE_INPUT2_DVC = 3,  /**< input 2 to DVC */
	RCAR_SCU_CMD_CASE_INPUT3_DVC = 4,  /**< input 3 to DVC */
};

/** @brief MIX gain change mode. */
enum rcar_scu_mix_mode {
	RCAR_SCU_MIX_MODE_STEP = 0,
	RCAR_SCU_MIX_MODE_RAMP = 1,
};

/** @brief Timing signal of an SRC input or output, or of a CMD output. */
struct rcar_scu_timing_cfg {
	enum rcar_scu_timing_source source;

	/** Encoding of DIVRATIO_SEL: 0 is /2, 1 is /4, ..., 29 is /98304 */
	uint8_t divider;

	bool use_other_ssiu;
};

#define RCAR_SCU_DVC_MIN_VOLUME_MDB  (-120000)
#define RCAR_SCU_DVC_MAX_VOLUME_MDB  (18000)
#define RCAR_SCU_DVC_VOLUME_STEP_MDB (125)

#define RCAR_SCU_MIX_MIN_GAIN_MDB  (-127750)
#define RCAR_SCU_MIX_MAX_GAIN_MDB  (0)
#define RCAR_SCU_MIX_GAIN_STEP_MDB (125)

#define RCAR_SCU_MIX_GAIN_NEG_INF_MDB (-127875)

/** @brief SRC (sampling rate converter) configuration. */
struct rcar_scu_src_config {
	uint32_t input_rate_hz;
	uint32_t output_rate_hz;

	uint8_t channels;
	uint8_t bit_width;

	bool synchronous;
	bool sync_input;
	bool sync_output;
	bool zero_on_underflow;
	bool fast_ijc_enable;
	bool dvc_bypass;

	uint8_t input_shift;
	uint8_t output_shift;
	bool input_shift_right;
	bool output_shift_right;

	bool channel_map_enable;
	uint8_t channel_map[RCAR_SCU_MAX_CHANNELS];

	struct rcar_scu_timing_cfg input_timing;
	struct rcar_scu_timing_cfg output_timing;
};


/** @brief CTU (channel conversion) configuration of one CMD input. */
struct rcar_scu_ctu_config {
	uint8_t channels;

	/** 0 is no matrix, 1 is row 0, ..., 4 is row 0 to row 3 */
	uint8_t matrix_row_count;

	/** 24-bit signed fixed point: bit 23 sign, bit 22 integer, bits 21:0 fraction */
	uint32_t scale[4][RCAR_SCU_MAX_CHANNELS];

	/** CPMDR SELOTx encoding */
	uint8_t output_select[RCAR_SCU_MAX_CHANNELS];
};

/** @brief MIX configuration. */
struct rcar_scu_mix_config {
	uint8_t channels;
	enum rcar_scu_mix_mode mode;
	uint8_t ramp_up;
	uint8_t ramp_down;

	/** 0 to 1023, each step is -0.125 dB, 1023 is minus infinity */
	uint16_t gain[RCAR_SCU_MAX_MIX_INPUTS];
};

/** @brief DVC (digital volume control) configuration. */
struct rcar_scu_dvc_config {
	uint8_t channels;
	enum rcar_scu_bit_width bit_width;

	bool digital_volume_enable;
	bool volume_ramp_enable;
	bool zero_cross_enable;

	uint8_t zero_cross_channel_mask;
	uint8_t ramp_channel_mask;
	uint8_t ramp_up;
	uint8_t ramp_down;
	uint16_t ramp_target;
	uint32_t ramp_wait;

	/** Volume of each channel in milli-decibels */
	int32_t volume_mdB[RCAR_SCU_MAX_CHANNELS];
};

/** @brief CMD (CTU, MIX and DVC) configuration. */
struct rcar_scu_cmd_config {
	enum rcar_scu_cmd_case cmd_case;

	/** 0 to 9: SRC of the SCU, 10 to 11: the other SCU's CMDs */
	uint8_t input_select[RCAR_SCU_CTU_INPUT_COUNT];

	bool synchronous_timing_from_src;
	uint8_t synchronous_src_id;

	uint8_t output_shift;
	bool output_shift_right;

	bool channel_map_enable;
	uint8_t channel_map[RCAR_SCU_MAX_CHANNELS];

	struct rcar_scu_timing_cfg output_timing;

	struct rcar_scu_ctu_config ctu[RCAR_SCU_CTU_INPUT_COUNT];
	struct rcar_scu_mix_config mix;
	struct rcar_scu_dvc_config dvc;
};

/** @brief Audio-DMACpp channel configuration linking the SCU and the SSIU. */
struct rcar_scu_dmacpp_link_config {
	uint8_t instance;
	uint8_t channel;

	uint32_t source_address;
	uint32_t destination_address;

	uint8_t source_request;
	uint8_t destination_request;
};

/** @brief Data port of an SCU module, or of an SSI of the linked SSIU. */
enum rcar_scu_port {
	/** SRC input, id is the SRC number */
	RCAR_SCU_PORT_SRC_IN,
	/** SRC output, id is the SRC number */
	RCAR_SCU_PORT_SRC_OUT,
	/** CMD output, id is the CMD number */
	RCAR_SCU_PORT_CMD_OUT,
	/** BUSIF 0 of an SSI of the SSIU of the same unit, id is the SSI number */
	RCAR_SCU_PORT_SSI,
};

/** @brief Addresses and request source of a data port. */
struct rcar_scu_port_info {
	/** Audio-DMAC data window (BUSIF), 0 when the port has none */
	uint32_t admac_address;
	/** Audio-DMACpp data window (BUSIFp) */
	uint32_t dmacpp_address;
	/** Audio-DMACpp request source (PDMACHCR SRS or DRS) */
	uint8_t dmacpp_request;
};

/** @brief Set of SRC, CMD and Audio-DMACpp resources operated on together. */
struct rcar_scu_resource_set {
	uint16_t src_mask;
	uint8_t cmd_mask;

	uint32_t dmacpp_mask[RCAR_SCU_DMACPP_INSTANCE_COUNT];
};

/**
 * @brief SCU status snapshot.
 *
 * The values are a hardware-derived snapshot taken by rcar_scu_get_status().
 */
struct rcar_scu_status {
	/**
	 * Raw SRC hardware status.
	 * src_status0[]: bit 16 is the SRC output overflow, bit 0 the SRC input underflow.
	 * src_status1[]: bit 16 is the SRC input overflow, bit 0 the SRC output underflow.
	 */
	uint32_t src_status0[RCAR_SCU_SRC_COUNT];
	uint32_t src_status1[RCAR_SCU_SRC_COUNT];

	/** Error masks decoded from STATUS0 and STATUS1 (bit n is SRC n) */
	uint16_t src_out_overflow_mask;
	uint16_t src_in_underflow_mask;
	uint16_t src_in_overflow_mask;
	uint16_t src_out_underflow_mask;

	/** Raw status of the DVC attached to each SRC (SRC[m].DVC.DVUSR) */
	uint32_t src_dvc_status[RCAR_SCU_SRC_COUNT];

	/** Control state of each SRC (SRC[m].CONTROL), not a transfer-completed flag */
	uint16_t src_start_in_mask;
	uint16_t src_start_out_mask;

	/**
	 * SRC (bit n is SRC n) and CMD (bit n is CMD n) whose error interrupts the driver masked
	 * after an error was reported. They are enabled again when the resource is started or
	 * with rcar_scu_set_event_mask().
	 */
	uint16_t src_error_masked_mask;
	uint8_t cmd_error_masked_mask;

	/** Raw CMD.SYSTEM_STATUS and the decoded output overflow mask (bit n is CMD n) */
	uint32_t cmd_system_status[RCAR_SCU_CMD_COUNT];
	uint8_t cmd_out_overflow_mask;

	/** Control state of the CMD outputs (bit n is CMD n) */
	uint8_t cmd_start_out_mask;

	/** Raw status of the DVC of each CMD (CMD[n].DVC.DVUSR) */
	uint32_t cmd_dvc_status[RCAR_SCU_CMD_COUNT];

	/** Raw MIX status and the decoded MRPSTS (0 is stable, 1 is ramp down, 2 is ramp up) */
	uint32_t mix_status[RCAR_SCU_CMD_COUNT];
	uint8_t mix_ramp_status[RCAR_SCU_CMD_COUNT];

	/** DE bit state of the Audio-DMACpp channels: bit n is channel n */
	uint32_t dmacpp_enable_mask[RCAR_SCU_DMACPP_INSTANCE_COUNT];
};

/**
 * @brief SCU event callback.
 *
 * Called in interrupt context. When the event has an error flag (RCAR_SCU_EVENT_W1C_MASK), the
 * driver masks the error interrupts of the SRC or CMD that raised it before the call, so that a
 * lasting underflow or overflow is reported once. rcar_scu_start() of that resource and
 * rcar_scu_set_event_mask() enable them again. The DVC events (RCAR_SCU_EVENT_DVC_MASK) are
 * reported once as well.
 *
 * @param dev SCU device.
 * @param event Event flags.
 * @param local_id Local SRC or CMD instance number that raised the event.
 * @param user_data User data registered with rcar_scu_set_callback().
 */
typedef void (*rcar_scu_callback_t)(const struct device *dev, uint32_t event, uint8_t local_id,
				    void *user_data);

/**
 * @brief Configure one SRC instance.
 *
 * @param dev SCU device.
 * @param src_id Local SRC instance number (0 to RCAR_SCU_SRC_COUNT - 1).
 * @param config SRC configuration.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_src_configure(const struct device *dev, uint8_t src_id,
			   const struct rcar_scu_src_config *config);

/**
 * @brief Configure one CMD instance.
 *
 * @param dev SCU device.
 * @param cmd_id Local CMD instance number (0 to RCAR_SCU_CMD_COUNT - 1).
 * @param config CMD configuration.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_cmd_configure(const struct device *dev, uint8_t cmd_id,
			   const struct rcar_scu_cmd_config *config);

/**
 * @brief Configure one Audio-DMACpp channel.
 *
 * @param dev SCU device.
 * @param config Audio-DMACpp channel configuration.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_dmacpp_configure(const struct device *dev,
			      const struct rcar_scu_dmacpp_link_config *config);

/**
 * @brief Check that a resource set is configured and not running.
 *
 * @param dev SCU device.
 * @param resources Resources to check.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_prepare(const struct device *dev,
		     const struct rcar_scu_resource_set *resources);

/**
 * @brief Start a resource set.
 *
 * @param dev SCU device.
 * @param resources Resources to start.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_start(const struct device *dev,
		   const struct rcar_scu_resource_set *resources);

/**
 * @brief Stop a resource set.
 *
 * @param dev SCU device.
 * @param resources Resources to stop.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_stop(const struct device *dev,
		  const struct rcar_scu_resource_set *resources);

/**
 * @brief Reset a stopped resource set.
 *
 * @param dev SCU device.
 * @param resources Resources to reset.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_reset(const struct device *dev,
		   const struct rcar_scu_resource_set *resources);

/**
 * @brief Set the DVC volume of a CMD instance.
 *
 * @param dev SCU device.
 * @param dvc_id Local CMD instance number that owns the DVC.
 * @param left_mdB Left volume in milli-decibels .
 * @param right_mdB Right volume in milli-decibels.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_set_volume(const struct device *dev, uint8_t dvc_id, int32_t left_mdB,
			int32_t right_mdB);

/**
 * @brief Mute or unmute the DVC of a CMD instance.
 *
 * @param dev SCU device.
 * @param dvc_id Local CMD instance number that owns the DVC.
 * @param mute true to mute, false to unmute.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_set_mute(const struct device *dev, uint8_t dvc_id, bool mute);

/**
 * @brief Set the gain of one MIX input.
 *
 * @param dev SCU device.
 * @param cmd_id Local CMD instance number.
 * @param input_id MIX input number (0 to RCAR_SCU_MAX_MIX_INPUTS - 1).
 * @param gain_mdB Finite gain from RCAR_SCU_MIX_MIN_GAIN_MDB to
 * RCAR_SCU_MIX_MAX_GAIN_MDB, in steps of RCAR_SCU_MIX_GAIN_STEP_MDB,
 * or RCAR_SCU_MIX_GAIN_NEG_INF_MDB to select minus infinity.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_set_mixer_gain(const struct device *dev, uint8_t cmd_id,
			    uint8_t input_id, int32_t gain_mdB);

/**
 * @brief Get the SCU status.
 *
 * @param dev SCU device.
 * @param status Output status.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_get_status(const struct device *dev, struct rcar_scu_status *status);

/**
 * @brief Clear latched SCU error flags.
 *
 * @param dev SCU device.
 * @param error_mask Error flags to clear.
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_clear_errors(const struct device *dev, uint32_t error_mask);

/**
 * @brief Select the events reported through the callback.
 *
 * The error events and the DVC events are enabled in all SRC and CMD of the SCU, and the error
 * interrupts that the driver masked after an error are enabled again.
 *
 * @param dev SCU device.
 * @param event_mask Events to report (RCAR_SCU_EVENT_*).
 *
 * @retval 0 On success.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_set_event_mask(const struct device *dev, uint32_t event_mask);

/**
 * @brief Register the event callback.
 *
 * An SCU has one callback. Registering the same callback and user data again is accepted, a
 * different one is rejected until the current one is removed with NULL.
 *
 * @param dev SCU device.
 * @param callback Callback function, or NULL to remove it.
 * @param user_data User data passed to the callback.
 *
 * @retval 0 On success.
 * @retval -EBUSY Another callback is registered.
 * @retval -errno Negative errno code on failure.
 */
int rcar_scu_set_callback(const struct device *dev, rcar_scu_callback_t callback,
			  void *user_data);

/**
 * @brief Get the DMA addresses and the Audio-DMACpp request source of a data port.
 *
 * Does not access the hardware and can be called from any context.
 *
 * @param dev SCU device.
 * @param port Data port.
 * @param id SRC, CMD or SSI number, depending on the port.
 * @param info Output port information.
 *
 * @retval 0 On success.
 * @retval -EINVAL If an argument is invalid.
 */
int rcar_scu_get_port(const struct device *dev, enum rcar_scu_port port, uint8_t id,
		      struct rcar_scu_port_info *info);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_SOC_RENESAS_RCAR_COMMON_SCU_H_ */
