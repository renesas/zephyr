/*
 * Copyright 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Sample rate conversion of the SCU, used through the I2S API only.
 *
 * SSI5 and the AK4619 run at SSI_RATE_HZ (48 kHz). The SSI driver routes both directions through
 * SRC0 of SCU0 and converts the rate; the memory rates come from the board devicetree
 * (renesas,scu-tx-memory-rate-hz and renesas,scu-rx-memory-rate-hz of ssi5):
 *
 * TX: RAM at TX_RATE_HZ -> Audio-DMAC -> SRC0 -> CMD0 -> Audio-DMACpp00 -> SSI5 at 48 kHz -> DAC
 * RX: ADC -> SSI5 at 48 kHz -> Audio-DMACpp00 -> SRC0 -> Audio-DMAC -> RAM at RX_RATE_HZ
 *
 * The samples are 16-bit in 16-bit slots (CONFIG_SAMPLE_WORD_SIZE_16) or 24-bit in 32-bit slots
 * (CONFIG_SAMPLE_WORD_SIZE_24), stereo.
 *
 * Checks:
 * - Rate check (automatic): the Audio-DMAC moves the data at the memory rate, so the number of
 *   frames per second taken by i2s_write() or given by i2s_read() is measured against the
 *   configured memory rate. Without conversion the SSI rate would be measured.
 * - Tone check (listening): a 1 kHz tone made at TX_RATE_HZ must be heard at 1 kHz.
 * - Record check: the frequency of a reference tone fed to the codec input is estimated from
 *   the recording at RX_RATE_HZ, and the recording is played back through the TX path.
 */

#include <errno.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/audio/codec.h>
#include <zephyr/console/console.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(i2s_scu_sample_rate_convert, LOG_LEVEL_INF);

#define SSI_NODE   DT_ALIAS(i2s_codec)
#define CODEC_NODE DT_ALIAS(audio_codec)
#define USER_NODE  DT_PATH(zephyr_user)

/* Rate of the I2S bus (SSI5 and the codec) */
#define SSI_RATE_HZ 48000U

#ifdef CONFIG_SAMPLE_FORMAT_LEFT_JUSTIFIED
#define SAMPLE_DATA_FORMAT I2S_FMT_DATA_FORMAT_LEFT_JUSTIFIED
#define SAMPLE_DAI_TYPE    AUDIO_DAI_TYPE_LEFT_JUSTIFIED
#else
#define SAMPLE_DATA_FORMAT I2S_FMT_DATA_FORMAT_I2S
#define SAMPLE_DAI_TYPE    AUDIO_DAI_TYPE_I2S
#endif

/* Rates in memory, 0 in the devicetree means the SSI rate */
#define MEM_RATE(prop)                                                                             \
	((DT_PROP(SSI_NODE, prop) != 0) ? (uint32_t)DT_PROP(SSI_NODE, prop) : SSI_RATE_HZ)
#define TX_RATE_HZ MEM_RATE(renesas_scu_tx_memory_rate_hz)
#define RX_RATE_HZ MEM_RATE(renesas_scu_rx_memory_rate_hz)

BUILD_ASSERT(DT_PROP_HAS_NAME(SSI_NODE, renesas_scu, src_tx) &&
		     DT_PROP_HAS_NAME(SSI_NODE, renesas_scu, src_rx),
	     "ssi5 must run TX and RX through the SCU");
BUILD_ASSERT((TX_RATE_HZ != SSI_RATE_HZ) || (RX_RATE_HZ != SSI_RATE_HZ),
	     "Set renesas,scu-tx-memory-rate-hz or renesas,scu-rx-memory-rate-hz");
BUILD_ASSERT(((TX_RATE_HZ % 1000U) == 0U) && ((RX_RATE_HZ % 1000U) == 0U),
	     "The memory rates must be multiples of 1 kHz (whole periods of the test tone)");

/* AK4619 DAC volume register value for 0 dB */
#define CODEC_DAC_VOL_0DB 0x18

/*
 * Sample format in memory and on the I2S bus. The test signals are computed as 24-bit values
 * and converted to the memory format.
 */
#ifdef CONFIG_SAMPLE_WORD_SIZE_24
/* 24-bit samples in bits [23:0] of 32-bit words, 32-bit slots */
typedef int32_t sample_t;
#define WORD_SIZE   24U
#define CODEC_WIDTH AUDIO_PCM_WIDTH_24_BITS
#else
/* 16-bit samples, 16-bit slots */
typedef int16_t sample_t;
#define WORD_SIZE   16U
#define CODEC_WIDTH AUDIO_PCM_WIDTH_16_BITS
#endif

/* Stereo */
#define FRAME_BYTES (2U * sizeof(sample_t))

/* One I2S block holds 20 ms of audio at the memory rate */
#define TX_BLOCK_FRAMES (TX_RATE_HZ / 50U)
#define RX_BLOCK_FRAMES (RX_RATE_HZ / 50U)
#define TX_BLOCK_SIZE   (TX_BLOCK_FRAMES * FRAME_BYTES)
#define RX_BLOCK_SIZE   (RX_BLOCK_FRAMES * FRAME_BYTES)
#define SLAB_BLOCKS     8
#define SLAB_ALIGN      32

K_MEM_SLAB_DEFINE_STATIC(rx_slab, RX_BLOCK_SIZE, SLAB_BLOCKS, SLAB_ALIGN);
K_MEM_SLAB_DEFINE_STATIC(tx_slab, TX_BLOCK_SIZE, SLAB_BLOCKS, SLAB_ALIGN);

/* Time to play the blocks left in the TX queue (20 ms each, at most SLAB_BLOCKS) */
#define TX_DRAIN_MS ((SLAB_BLOCKS * 20U) + 100U)

/* Each test runs CONFIG_TEST_SECONDS seconds, that is 50 blocks per second */
#define TEST_BLOCKS   (50U * CONFIG_TEST_SECONDS)
#define RECORD_FRAMES (RX_BLOCK_FRAMES * TEST_BLOCKS)

/* The first blocks fill the queues and are not timed */
#define METER_SKIP_BLOCKS 10U

BUILD_ASSERT(TEST_BLOCKS > (METER_SKIP_BLOCKS + 50U), "The rate is measured over 1 s at least");

/* Test tone: 1 kHz, -20 dBFS */
#define TONE_HZ   1000U
#define TONE_PEAK 838861 /* 0.1 x 0x7FFFFF */

static const struct device *const ssi = DEVICE_DT_GET(SSI_NODE);
static const struct device *const codec = DEVICE_DT_GET(CODEC_NODE);

static sample_t audio_buf[RECORD_FRAMES * 2U] __aligned(64);

/* Convert a 24-bit value to the memory format and back */
static sample_t to_sample(int32_t v24)
{
	return (sample_t)((WORD_SIZE == 24U) ? v24 : (v24 / 256));
}

/* The upper 8 bits of a received 24-bit sample are not a sign extension */
static int32_t from_sample(sample_t s)
{
	if (WORD_SIZE == 24U) {
		int32_t v24 = (int32_t)s & 0x00FFFFFF;

		return ((v24 & 0x00800000) != 0) ? (v24 - 0x01000000) : v24;
	}

	return (int32_t)s * 256;
}
static bool have_record;

/*
 * Console input. console_getchar() blocks, so a thread reads the keys and queues them.
 */
K_MSGQ_DEFINE(key_q, sizeof(uint8_t), 16, 1);
K_THREAD_STACK_DEFINE(input_stack, 1024);
static struct k_thread input_thread;

static void input_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	while (true) {
		uint8_t ch = console_getchar();

		(void)k_msgq_put(&key_q, &ch, K_NO_WAIT);
	}
}

/* ----------------------------------------------------------------------------------- codec */

/* AK4619 ADC volume register: 0x30 = 0 dB, 0.5 dB per step, lower value = more gain */
#define ADC_VOL_0DB  0x30
#define ADC_VOL_STEP 12 /* 6 dB */
static uint8_t adc_vol = ADC_VOL_0DB;

static int codec_setup(bool record)
{
	const struct gpio_dt_spec dir_gpio = GPIO_DT_SPEC_GET_OR(USER_NODE, audio_codec_gpios, {});
	struct audio_codec_cfg cfg = {
		.dai_type = SAMPLE_DAI_TYPE,
		.dai_route = record ? AUDIO_ROUTE_CAPTURE : AUDIO_ROUTE_PLAYBACK,
		.dai_cfg = {.i2s = {
				    .word_size = CODEC_WIDTH,
				    .channels = 2U,
				    .format = SAMPLE_DATA_FORMAT,
				    .options = I2S_OPT_BIT_CLK_TARGET | I2S_OPT_FRAME_CLK_TARGET,
				    .frame_clk_freq = SSI_RATE_HZ,
				    .mem_slab = NULL,
				    .block_size = 0U,
				    .timeout = 0,
			    }},
	};
	int ret;

	/* The board multiplexes the SSI5 data pin between the codec ADC and DAC */
	if (dir_gpio.port != NULL) {
		ret = gpio_pin_configure_dt(&dir_gpio, record ? GPIO_OUTPUT_HIGH : GPIO_OUTPUT_LOW);
		if (ret < 0) {
			LOG_ERR("Failed to set the audio direction GPIO: %d", ret);
			return ret;
		}
	}

	ret = audio_codec_configure(codec, &cfg);
	if (ret < 0) {
		return ret;
	}

	if (record) {
		const audio_property_value_t adc = {.vol = adc_vol};

		ret = audio_codec_set_property(codec, AUDIO_PROPERTY_INPUT_VOLUME,
					       AUDIO_CHANNEL_ALL, adc);
	} else {
		const audio_property_value_t vol = {.vol = CODEC_DAC_VOL_0DB};
		const audio_property_value_t unmute = {.mute = false};

		ret = audio_codec_set_property(codec, AUDIO_PROPERTY_OUTPUT_VOLUME,
					       AUDIO_CHANNEL_ALL, vol);
		if (ret == 0) {
			ret = audio_codec_set_property(codec, AUDIO_PROPERTY_OUTPUT_MUTE,
						       AUDIO_CHANNEL_ALL, unmute);
		}
	}
	if (ret == 0) {
		ret = audio_codec_apply_properties(codec);
	}

	return ret;
}

/* ------------------------------------------------------------------------------ rate meter */

/*
 * Frames per second at the memory side. A block is marked when i2s_write() or i2s_read()
 * returns, which follows the Audio-DMAC, so the measured rate is the memory rate of the SRC.
 */
struct rate_meter {
	int64_t t0;
	int64_t t1;
	uint32_t frames;
};

static void meter_mark(struct rate_meter *m, uint32_t block, uint32_t block_frames)
{
	int64_t now = k_uptime_ticks();

	if (block == METER_SKIP_BLOCKS) {
		m->t0 = now;
		m->frames = 0U;
	} else if (block > METER_SKIP_BLOCKS) {
		m->t1 = now;
		m->frames += block_frames;
	}
}

/* Print the measured rate and return true when it is within CONFIG_RATE_TOLERANCE_PPM */
static bool meter_report(const char *tag, const struct rate_meter *m, uint32_t expected_hz)
{
	uint64_t us = k_ticks_to_us_near64((uint64_t)(m->t1 - m->t0));
	uint64_t rate_x10;
	int64_t error_ppm;
	bool pass;

	if ((us == 0U) || (m->frames == 0U)) {
		printk("%s_RATE: no data -> FAIL\n", tag);
		return false;
	}

	rate_x10 = ((uint64_t)m->frames * 10000000ULL) / us;
	error_ppm = (((int64_t)rate_x10 - (int64_t)expected_hz * 10) * 100000) /
		    (int64_t)expected_hz;
	pass = (error_ppm <= CONFIG_RATE_TOLERANCE_PPM) &&
	       (error_ppm >= -CONFIG_RATE_TOLERANCE_PPM);

	printk("%s_RATE: expected=%u Hz measured=%u.%u Hz (%u frames in %u us) error=%d ppm -> "
	       "%s\n",
	       tag, expected_hz, (unsigned int)(rate_x10 / 10U), (unsigned int)(rate_x10 % 10U),
	       m->frames, (unsigned int)us, (int)error_ppm, pass ? "PASS" : "FAIL");

	return pass;
}

/* ------------------------------------------------------------------------------- signals */

/* sin(2 pi phase / period) x peak, Bhaskara approximation (error below 0.2 %) */
static int32_t tone_sample(uint32_t phase, uint32_t period)
{
	int64_t x = ((int64_t)(phase % period) * 360000) / period; /* millidegrees */
	int64_t sign = 1;
	int64_t p;

	if (x >= 180000) {
		x -= 180000;
		sign = -1;
	}

	p = x * (180000 - x);

	return (int32_t)(sign * ((int64_t)TONE_PEAK * 4 * p) / (40500000000LL - p));
}

/* Fill one TX block with the test tone, frame is the index of the first frame */
static void tone_fill(sample_t *block, uint32_t frame)
{
	const uint32_t period = TX_RATE_HZ / TONE_HZ;

	for (uint32_t n = 0U; n < TX_BLOCK_FRAMES; n++) {
		sample_t v = to_sample(tone_sample(frame + n, period));

		block[2U * n] = v;
		block[2U * n + 1U] = v;
	}
}

/* Fill one TX block from the recording, silence after its end */
static void record_fill(sample_t *block, uint32_t frame)
{
	for (uint32_t n = 0U; n < TX_BLOCK_FRAMES; n++) {
		bool in = (frame + n) < RECORD_FRAMES;

		block[2U * n] = in ? audio_buf[2U * (frame + n)] : 0;
		block[2U * n + 1U] = in ? audio_buf[2U * (frame + n) + 1U] : 0;
	}
}

/*
 * Peak, RMS and frequency of the left channel. The frequency is the number of rising zero
 * crossings (with a hysteresis of 1/8 of the peak) per second at RX_RATE_HZ: it is right only
 * if the SRC delivered the data at that rate.
 */
static void record_report(void)
{
	uint32_t peak = 0U;
	uint64_t sq = 0U;
	uint32_t crossings = 0U;
	uint32_t first = 0U;
	uint32_t last = 0U;
	bool low = false;
	int32_t thr;

	for (uint32_t n = 0U; n < RECORD_FRAMES; n++) {
		int32_t v = from_sample(audio_buf[2U * n]);
		uint32_t a = (uint32_t)((v < 0) ? -v : v);

		peak = MAX(peak, a);
		sq += (uint64_t)((int64_t)v * v);
	}

	printk("RECORD_STATS: frames=%u rate=%u Hz peak=%u rms_sq=%llu\n",
	       (unsigned int)RECORD_FRAMES, RX_RATE_HZ, (unsigned int)peak,
	       (unsigned long long)(sq / RECORD_FRAMES));

	if (peak < 1000U) {
		printk("RECORD_TONE: the input is silent, no frequency estimate\n");
		return;
	}

	thr = (int32_t)(peak / 8U);
	for (uint32_t n = 0U; n < RECORD_FRAMES; n++) {
		int32_t v = from_sample(audio_buf[2U * n]);

		if (v < -thr) {
			low = true;
		} else if (low && (v > thr)) {
			low = false;
			if (crossings == 0U) {
				first = n;
			}
			last = n;
			crossings++;
		}
	}

	if (crossings < 2U) {
		printk("RECORD_TONE: no periodic signal found\n");
		return;
	}

	/* (crossings - 1) whole periods between the first and the last crossing */
	printk("RECORD_TONE: about %u Hz on the left channel (%u periods), compare with the "
	       "reference tone fed to the input\n",
	       (unsigned int)(((uint64_t)(crossings - 1U) * RX_RATE_HZ) / (last - first)),
	       (unsigned int)(crossings - 1U));
}

/* ------------------------------------------------------------------------------------ I2S */

static int ssi5_configure(enum i2s_dir dir)
{
	const struct i2s_config cfg = {
		.word_size = WORD_SIZE,
		.channels = 2U,
		.format = SAMPLE_DATA_FORMAT,
		/* SSI5 is the bit clock and frame clock master */
		.options = I2S_OPT_FRAME_CLK_CONTROLLER | I2S_OPT_BIT_CLK_CONTROLLER,
		/* Rate on the I2S bus, the driver converts it to the memory rate */
		.frame_clk_freq = SSI_RATE_HZ,
		.mem_slab = (dir == I2S_DIR_RX) ? &rx_slab : &tx_slab,
		.block_size = (dir == I2S_DIR_RX) ? RX_BLOCK_SIZE : TX_BLOCK_SIZE,
		.timeout = 2000,
	};

	return i2s_configure(ssi, dir, &cfg);
}

static int play_block(void (*fill)(sample_t *block, uint32_t frame), uint32_t block_idx)
{
	void *block = NULL;
	int ret;

	ret = k_mem_slab_alloc(&tx_slab, &block, K_MSEC(2000));
	if (ret < 0) {
		LOG_ERR("No free TX block: %d", ret);
		return ret;
	}

	fill(block, block_idx * TX_BLOCK_FRAMES);

	ret = i2s_write(ssi, block, TX_BLOCK_SIZE);
	if (ret < 0) {
		LOG_ERR("i2s_write failed at block %u: %d", (unsigned int)block_idx, ret);
		k_mem_slab_free(&tx_slab, block);
	}

	return ret;
}

/* Play blocks through the TX path and measure the rate at which they are taken */
static int play(const char *tag, void (*fill)(sample_t *block, uint32_t frame), uint32_t blocks,
		bool *pass)
{
	struct rate_meter meter = {0};
	uint32_t idx = 0U;
	int ret;
	int stop_ret;

	*pass = false;

	ret = codec_setup(false);
	if (ret < 0) {
		LOG_ERR("Codec setup failed: %d", ret);
		return ret;
	}

	ret = ssi5_configure(I2S_DIR_TX);
	if (ret < 0) {
		LOG_ERR("SSI5 TX configure failed: %d", ret);
		return ret;
	}

	/* Queue a few blocks first so that the SSI does not start with an empty queue */
	for (; idx < CONFIG_I2S_INITIAL_BUFFERS; idx++) {
		ret = play_block(fill, idx);
		if (ret < 0) {
			goto stop;
		}
	}

	ret = i2s_trigger(ssi, I2S_DIR_TX, I2S_TRIGGER_START);
	if (ret < 0) {
		LOG_ERR("SSI5 TX start failed: %d", ret);
		goto stop;
	}

	for (; idx < blocks; idx++) {
		ret = play_block(fill, idx);
		if (ret < 0) {
			break;
		}
		meter_mark(&meter, idx, TX_BLOCK_FRAMES);
	}

stop:
	stop_ret = i2s_trigger(ssi, I2S_DIR_TX,
			       (ret == 0) ? I2S_TRIGGER_DRAIN : I2S_TRIGGER_DROP);
	if ((stop_ret == 0) && (ret == 0)) {
		k_sleep(K_MSEC(TX_DRAIN_MS));
		stop_ret = i2s_trigger(ssi, I2S_DIR_TX, I2S_TRIGGER_DROP);
	} else if ((stop_ret < 0) && (ret == 0)) {
		/* DRAIN was rejected: still try to leave the stream READY */
		(void)i2s_trigger(ssi, I2S_DIR_TX, I2S_TRIGGER_DROP);
	}
	if (stop_ret < 0) {
		LOG_ERR("SSI5 TX stop failed: %d", stop_ret);
		ret = (ret < 0) ? ret : stop_ret;
	}

	if (ret == 0) {
		*pass = meter_report(tag, &meter, TX_RATE_HZ);
	}

	printk("%s_RESULT: ret=%d\n", tag, ret);

	return ret;
}

/* ----------------------------------------------------------------------------- commands */

static int test_tx_tone(bool *pass)
{
	printk("TX test: 1 kHz tone made at %u Hz -> SRC0 -> SSI5 at %u Hz, %d s\n", TX_RATE_HZ,
	       SSI_RATE_HZ, CONFIG_TEST_SECONDS);
	printk("  Listen: the tone must be 1 kHz. Without conversion it would be %u Hz.\n",
	       (unsigned int)((TONE_HZ * SSI_RATE_HZ) / TX_RATE_HZ));

	return play("TX_TONE", tone_fill, TEST_BLOCKS, pass);
}

static int test_rx_record(bool *pass)
{
	struct rate_meter meter = {0};
	uint32_t offset = 0U;
	int ret;
	int stop_ret;

	*pass = false;
	memset(audio_buf, 0, sizeof(audio_buf));

	printk("RX test: SSI5 at %u Hz -> SRC0 -> RAM at %u Hz, %d s\n", SSI_RATE_HZ, RX_RATE_HZ,
	       CONFIG_TEST_SECONDS);

	ret = codec_setup(true);
	if (ret < 0) {
		LOG_ERR("Codec setup failed: %d", ret);
		return ret;
	}

	ret = ssi5_configure(I2S_DIR_RX);
	if (ret < 0) {
		LOG_ERR("SSI5 RX configure failed: %d", ret);
		return ret;
	}

	ret = i2s_trigger(ssi, I2S_DIR_RX, I2S_TRIGGER_START);
	if (ret < 0) {
		LOG_ERR("SSI5 RX start failed: %d", ret);
		return ret;
	}

	for (uint32_t i = 0U; i < TEST_BLOCKS; i++) {
		void *block = NULL;
		size_t size = 0U;

		ret = i2s_read(ssi, &block, &size);
		if (ret < 0) {
			LOG_ERR("i2s_read failed at block %u: %d", (unsigned int)i, ret);
			break;
		}
		meter_mark(&meter, i, RX_BLOCK_FRAMES);

		if (size != RX_BLOCK_SIZE) {
			LOG_ERR("Unexpected block size %u", (unsigned int)size);
			k_mem_slab_free(&rx_slab, block);
			ret = -EIO;
			break;
		}

		memcpy((uint8_t *)audio_buf + offset, block, size);
		offset += size;
		k_mem_slab_free(&rx_slab, block);
	}

	stop_ret = i2s_trigger(ssi, I2S_DIR_RX, I2S_TRIGGER_DROP);
	if (stop_ret < 0) {
		LOG_ERR("SSI5 RX stop failed: %d", stop_ret);
		ret = (ret < 0) ? ret : stop_ret;
	}

	if (ret == 0) {
		*pass = meter_report("RX_RECORD", &meter, RX_RATE_HZ);
		record_report();
		have_record = true;
	}

	printk("RX_RECORD_RESULT: ret=%d\n", ret);

	return ret;
}

static int test_playback(bool *pass)
{
	/* Whole TX blocks covering the recording */
	const uint32_t blocks = DIV_ROUND_UP(RECORD_FRAMES, TX_BLOCK_FRAMES);

	if (!have_record) {
		printk("No recorded data, please record first\n");
		*pass = false;
		return 0;
	}

	printk("Playback: recording at %u Hz -> TX at %u Hz -> SSI5 at %u Hz\n", RX_RATE_HZ,
	       TX_RATE_HZ, SSI_RATE_HZ);
	if (TX_RATE_HZ == RX_RATE_HZ) {
		printk("  Listen: the pitch and the speed must be the same as the original\n");
	} else {
		printk("  Listen: the pitch and the speed are scaled by %u/%u on purpose\n",
		       TX_RATE_HZ, RX_RATE_HZ);
	}

	return play("PLAYBACK", record_fill, blocks, pass);
}

static void print_summary(bool tx_pass, bool rx_pass)
{
	printk("SUMMARY: TX %u->%u Hz %s, RX %u->%u Hz %s\n", TX_RATE_HZ, SSI_RATE_HZ,
	       tx_pass ? "PASS" : "FAIL", SSI_RATE_HZ, RX_RATE_HZ, rx_pass ? "PASS" : "FAIL");
}

int main(void)
{
	bool tx_pass = false;
	bool rx_pass = false;
	bool pass;
	int ret;

	console_init();
	k_thread_create(&input_thread, input_stack, K_THREAD_STACK_SIZEOF(input_stack), input_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(8), 0, K_NO_WAIT);

	printk("Starting SCU sample rate conversion sample: I2S %u Hz %u-bit samples, "
	       "TX memory %u Hz, RX memory %u Hz\n",
	       SSI_RATE_HZ, WORD_SIZE, TX_RATE_HZ, RX_RATE_HZ);

	if (!device_is_ready(ssi) || !device_is_ready(codec)) {
		printk("Device not ready: ssi=%d codec=%d\n", device_is_ready(ssi),
		       device_is_ready(codec));
		return -ENODEV;
	}

	if (IS_ENABLED(CONFIG_SAMPLE_AUTO_RUN)) {
		ret = test_tx_tone(&tx_pass);
		if (ret == 0) {
			ret = test_rx_record(&rx_pass);
		}
		if (ret < 0) {
			return ret;
		}
		print_summary(tx_pass, rx_pass);
	}

	while (true) {
		uint8_t c;

		printk("Type 't' TX tone test, 'r' RX record test, 'p' play the recording, "
		       "'u'/'j' ADC gain +/-6 dB, 's' summary, 'e' exit\n");

		(void)k_msgq_get(&key_q, &c, K_FOREVER);
		console_putchar(c);
		console_putchar('\n');

		ret = 0;
		switch (c) {
		case 't':
			ret = test_tx_tone(&tx_pass);
			break;
		case 'r':
			ret = test_rx_record(&rx_pass);
			break;
		case 'p':
			ret = test_playback(&pass);
			break;
		case 'u':
			if (adc_vol >= ADC_VOL_STEP) {
				adc_vol -= ADC_VOL_STEP;
			}
			printk("ADC volume reg=0x%02X (%d dB)\n", adc_vol,
			       ((int)ADC_VOL_0DB - (int)adc_vol) / 2);
			break;
		case 'j':
			if (adc_vol <= ADC_VOL_0DB - ADC_VOL_STEP) {
				adc_vol += ADC_VOL_STEP;
			}
			printk("ADC volume reg=0x%02X (%d dB)\n", adc_vol,
			       ((int)ADC_VOL_0DB - (int)adc_vol) / 2);
			break;
		case 's':
			print_summary(tx_pass, rx_pass);
			break;
		case 'e':
			printk("Exit sample\n");
			return 0;
		default:
			break;
		}

		if (ret < 0) {
			return ret;
		}
	}

	return 0;
}
