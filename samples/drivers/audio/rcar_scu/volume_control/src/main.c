/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * SCU volume and mute listening test (see README.rst).
 *
 *   tone (RAM) --Audio-DMAC--> SCU0 SRC0 --> CMD0 (DVC) --> CMD0 out_BUSIFp
 *       --Audio-DMACpp00 ch0--> SSIU05 BUSIFp --> SSI5 --> AK4619 DAC --> analog output
 *
 * The path is set up by the R-Car SSI driver (renesas,scu in the board overlay). This sample
 * writes the tone with i2s_buf_write() and changes the CMD0 gain and mute with the SCU API.
 * Stereo, 48 kHz, 24-bit samples in the lower 24 bits of 32-bit words, left 1 kHz and right
 * 1.5 kHz, nominally -30 dBFS.
 *
 * An automatic sequence runs 0 dB, -6 dB, +6 dB, mute and unmute (3 s each), then the
 * "scu_live" shell command controls the gain. Software does not verify PCM content or the
 * analog output: listen to the result or measure it.
 *
 * With CONFIG_SAMPLE_CODEC_KEYS the tone starts right after boot, the CMD0 gain stays at 0 dB
 * and the shell commands "+", "=", "-", "m", "um" and "s" change the volume and mute of the
 * AK4619 codec or stop the playback.
 */
#include <stdlib.h>
#include <string.h>
#include <zephyr/audio/codec.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <renesas_rcar_scu.h>

#define SCU_NODE   DT_ALIAS(scu_volume)
#define SSI_NODE   DT_ALIAS(i2s_playback)
#define CODEC_NODE DT_ALIAS(audio_codec)

/* CMD0 carries the digital volume (DVC) of the SCU path configured by the I2S driver */
#define PLAY_CMD 0U

#define PLAY_RATE_HZ 48000U

/* 20 ms blocks: 960 frames hold a whole number of periods of both tones */
#define BLOCK_FRAMES  (PLAY_RATE_HZ / 50U)
#define BLOCK_SIZE    (BLOCK_FRAMES * 2U * sizeof(int32_t))
#define BLOCK_COUNT   8U
#define INITIAL_BLOCKS 4U
#define TX_TIMEOUT_MS 1000

/* AK4619 DAC1/DAC2 volume register value for 0 dB (AK4619_DAC_VOL_0DB in ak4619.h) */
#define CODEC_DAC_VOL_0DB 0x18

static const struct device *const scu = DEVICE_DT_GET(SCU_NODE);
static const struct device *const ssi = DEVICE_DT_GET(SSI_NODE);
static const struct device *const codec = DEVICE_DT_GET(CODEC_NODE);

K_MEM_SLAB_DEFINE_STATIC(tx_mem_slab, BLOCK_SIZE, BLOCK_COUNT, 32);

/* -30 dBFS at 24 bits: 0x7FFFFF * 10^(-30/20) = 265278 */
static const int32_t sine_1khz[48] = {
	0,       34626,   68659,   101517,  132639,  161491,  187580,  210459,  229737,  245085,
	256239,  263009,  265278,  263009,  256239,  245085,  229737,  210459,  187580,  161491,
	132639,  101517,  68659,   34626,   0,       -34626,  -68659,  -101517, -132639, -161491,
	-187580, -210459, -229737, -245085, -256239, -263009, -265278, -263009, -256239, -245085,
	-229737, -210459, -187580, -161491, -132639, -101517, -68659,  -34626};

static const int32_t sine_1k5hz[32] = {
	0,       51753,   101517,  147381,  187580,  220571,  245085,  260181,
	265278,  260181,  245085,  220571,  187580,  147381,  101517,  51753,
	0,       -51753,  -101517, -147381, -187580, -220571, -245085, -260181,
	-265278, -260181, -245085, -220571, -187580, -147381, -101517, -51753};

static int32_t tone[BLOCK_FRAMES * 2U] __aligned(32);

static void tone_fill(void)
{
	for (uint32_t n = 0; n < BLOCK_FRAMES; n++) {
		/* 24-bit sample in the lower 24 bits of a 32-bit word (sign extended) */
		tone[2U * n] = sine_1khz[n % ARRAY_SIZE(sine_1khz)];
		tone[2U * n + 1U] = sine_1k5hz[n % ARRAY_SIZE(sine_1k5hz)];
	}
}

static int codec_setup(void)
{
	struct audio_codec_cfg cfg = {
		.dai_type = AUDIO_DAI_TYPE_I2S,
		.dai_route = AUDIO_ROUTE_PLAYBACK,
		.dai_cfg = {.i2s = {
					    .word_size = AUDIO_PCM_WIDTH_24_BITS,
					    .channels = 2U,
					    .format = I2S_FMT_DATA_FORMAT_I2S,
					    .options = I2S_OPT_BIT_CLK_TARGET |
						       I2S_OPT_FRAME_CLK_TARGET,
					    .frame_clk_freq = PLAY_RATE_HZ,
					    .mem_slab = NULL,
					    .block_size = 0U,
					    .timeout = 0,
				    }},
	};
	const audio_property_value_t vol = {.vol = CODEC_DAC_VOL_0DB};
	const audio_property_value_t unmute = {.mute = false};
	int ret;

	ret = audio_codec_configure(codec, &cfg);
	if (ret == 0) {
		ret = audio_codec_set_property(codec, AUDIO_PROPERTY_OUTPUT_VOLUME,
					       AUDIO_CHANNEL_ALL, vol);
	}
	if (ret == 0) {
		ret = audio_codec_set_property(codec, AUDIO_PROPERTY_OUTPUT_MUTE, AUDIO_CHANNEL_ALL,
					       unmute);
	}
	if (ret == 0) {
		ret = audio_codec_apply_properties(codec);
	}

	return ret;
}

/*
 * The I2S driver routes the stream through the SCU (SRC0 -> CMD0 -> Audio-DMACpp -> SSI5), see
 * the ssi5 node in the board overlay. SSI5 is the bit clock and frame clock controller.
 */
static int ssi5_configure(void)
{
	struct i2s_config cfg = {
		.word_size = 24U,
		.channels = 2U,
		.format = I2S_FMT_DATA_FORMAT_I2S,
		.options = I2S_OPT_BIT_CLK_CONTROLLER | I2S_OPT_FRAME_CLK_CONTROLLER,
		.frame_clk_freq = PLAY_RATE_HZ,
		.mem_slab = &tx_mem_slab,
		.block_size = BLOCK_SIZE,
		.timeout = TX_TIMEOUT_MS,
	};

	return i2s_configure(ssi, I2S_DIR_TX, &cfg);
}

enum live_request {
	LIVE_REQUEST_UP,
	LIVE_REQUEST_DOWN,
	LIVE_REQUEST_MUTE,
	LIVE_REQUEST_UNMUTE,
	LIVE_REQUEST_STATUS,
	LIVE_REQUEST_STOP,
};

K_MSGQ_DEFINE(live_requests, sizeof(enum live_request), 8, 4);

static atomic_t live_control_ready;

static int live_queue(const struct shell *sh, enum live_request request)
{
	if (atomic_get(&live_control_ready) == 0) {
		shell_error(sh, "Playback is not ready.");
		return -EAGAIN;
	}

	if (k_msgq_put(&live_requests, &request, K_NO_WAIT) != 0) {
		shell_error(sh, "Command queue is full. Try again.");
		return -ENOSPC;
	}

	return 0;
}

#ifdef CONFIG_SAMPLE_CODEC_KEYS
/* AK4619 DAC volume register: 0x0C = +6 dB, 0x18 = 0 dB, 0x48 = -24 dB, 3 dB per step of 6 */
#define LIVE_VOL_STEP     0x06U
#define LIVE_VOL_LOUDEST  0x0CU
#define LIVE_VOL_QUIETEST 0x48U

/* Codec state after the last accepted request. Only the main thread changes it. */
static uint32_t live_codec_vol = CODEC_DAC_VOL_0DB;
static bool live_codec_mute;

/* The shell thread only queues the key; the main thread applies it. */
static int cmd_key(const struct shell *sh, size_t argc, char **argv)
{
	enum live_request request;

	ARG_UNUSED(argc);

	if ((strcmp(argv[0], "+") == 0) || (strcmp(argv[0], "=") == 0)) {
		request = LIVE_REQUEST_UP;
	} else if (strcmp(argv[0], "-") == 0) {
		request = LIVE_REQUEST_DOWN;
	} else if (strcmp(argv[0], "m") == 0) {
		request = LIVE_REQUEST_MUTE;
	} else if (strcmp(argv[0], "um") == 0) {
		request = LIVE_REQUEST_UNMUTE;
	} else {
		request = LIVE_REQUEST_STOP;
	}

	return live_queue(sh, request);
}

/*
 * Root commands with the names "+" and "-" cannot be created with SHELL_CMD_REGISTER(),
 * because it pastes the name into an identifier. Fill the same entry by hand.
 */
#define LIVE_KEY_CMD(_id, _syntax, _help)                                                          \
	static const struct shell_static_entry live_key_entry_##_id =                              \
		SHELL_CMD_ARG(_syntax, NULL, _help, cmd_key, 1, 0);                                \
	static const TYPE_SECTION_ITERABLE(union shell_cmd_entry, live_key_cmd_##_id,             \
					   shell_root_cmds, live_key_cmd_##_id) = {                \
		.entry = &live_key_entry_##_id}

LIVE_KEY_CMD(plus, +, "Volume up 3 dB");
LIVE_KEY_CMD(equal, =, "Volume up 3 dB");
LIVE_KEY_CMD(minus, -, "Volume down 3 dB");
LIVE_KEY_CMD(mute, m, "Mute");
LIVE_KEY_CMD(unmute, um, "Unmute");
LIVE_KEY_CMD(stop, s, "Stop playback");

static void live_status_print(void)
{
	printk("LIVE_STATUS: volume=0x%02X mute=%u\n", (unsigned int)live_codec_vol,
	       live_codec_mute ? 1U : 0U);
}

/* Change the codec volume or mute. The state changes only when the codec accepts it. */
static int live_request_apply(enum live_request request)
{
	audio_property_value_t value;
	int ret;

	switch (request) {
	case LIVE_REQUEST_UP:
	case LIVE_REQUEST_DOWN: {
		uint32_t vol = live_codec_vol;

		if (request == LIVE_REQUEST_UP) {
			vol = (vol > LIVE_VOL_LOUDEST + LIVE_VOL_STEP) ? vol - LIVE_VOL_STEP
								       : LIVE_VOL_LOUDEST;
		} else {
			vol = MIN(vol + LIVE_VOL_STEP, LIVE_VOL_QUIETEST);
		}

		if (vol == live_codec_vol) {
			printk("LIVE_CONTROL: volume limit reached\n");
			return 0;
		}

		value.vol = (int)vol;
		ret = audio_codec_set_property(codec, AUDIO_PROPERTY_OUTPUT_VOLUME,
					       AUDIO_CHANNEL_ALL, value);
		if (ret == 0) {
			live_codec_vol = vol;
		}
		return ret;
	}

	case LIVE_REQUEST_MUTE:
	case LIVE_REQUEST_UNMUTE:
		value.mute = (request == LIVE_REQUEST_MUTE);
		ret = audio_codec_set_property(codec, AUDIO_PROPERTY_OUTPUT_MUTE, AUDIO_CHANNEL_ALL,
					       value);
		if (ret == 0) {
			live_codec_mute = value.mute;
		}
		return ret;

#else
#define LIVE_GAIN_MIN_MDB  (-6000)
#define LIVE_GAIN_MAX_MDB  6000
#define LIVE_GAIN_STEP_MDB 6000

/* Each automatic step is held for this duration */
#define LISTEN_HOLD_MS 3000

struct listen_step {
	const char *name;
	int32_t volume_mdb;
	bool mute;
};

static const struct listen_step listen_steps[] = {
	{"reference", 0, false}, {"minus_6dB", -6000, false}, {"plus_6dB", 6000, false},
	{"mute", 0, true},       {"unmute", 0, false},
};

/* Software state of the last settings accepted by the SCU driver, not a hardware readback */
static int32_t current_mdb;
static bool current_mute;

static int cmd_scu_live(const struct shell *sh, size_t argc, char **argv)
{
	static const char *const names[] = {"up", "down", "mute", "unmute", "status", "stop"};

	ARG_UNUSED(argc);

	for (size_t i = 0; i < ARRAY_SIZE(names); i++) {
		if (strcmp(argv[1], names[i]) == 0) {
			int ret = live_queue(sh, (enum live_request)i);

			if (ret == 0) {
				shell_print(sh, "Queued: %s", argv[1]);
			}
			return ret;
		}
	}

	shell_error(sh, "Unknown action: %s", argv[1]);
	shell_print(sh, "Usage: scu_live <up|down|mute|unmute|status|stop>");
	return -EINVAL;
}

SHELL_CMD_ARG_REGISTER(scu_live, NULL, "Live SCU DVC control: up|down|mute|unmute|status|stop",
		       cmd_scu_live, 2, 0);

static void live_status_print(void)
{
	printk("LIVE_STATUS: gain_mdb=%d mute=%u\n", (int)current_mdb, current_mute ? 1U : 0U);
}

static int gain_apply(int32_t mdb, bool mute)
{
	int ret = rcar_scu_set_volume(scu, PLAY_CMD, mdb, mdb);

	if (ret == 0) {
		ret = rcar_scu_set_mute(scu, PLAY_CMD, mute);
	}
	if (ret == 0) {
		current_mdb = mdb;
		current_mute = mute;
	}

	return ret;
}

/* Runs in the main thread, the shell thread only queues the request */
static int live_request_apply(enum live_request request)
{
	int32_t mdb = current_mdb;

	switch (request) {
	case LIVE_REQUEST_UP:
	case LIVE_REQUEST_DOWN:
		mdb += (request == LIVE_REQUEST_UP) ? LIVE_GAIN_STEP_MDB : -LIVE_GAIN_STEP_MDB;
		mdb = CLAMP(mdb, LIVE_GAIN_MIN_MDB, LIVE_GAIN_MAX_MDB);
		if (mdb == current_mdb) {
			printk("LIVE_CONTROL: gain limit reached\n");
			return 0;
		}
		return gain_apply(mdb, current_mute);
	case LIVE_REQUEST_MUTE:
	case LIVE_REQUEST_UNMUTE:
		return gain_apply(current_mdb, request == LIVE_REQUEST_MUTE);
#endif
	case LIVE_REQUEST_STATUS:
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * Keep the transmit queue filled. i2s_buf_write() copies the tone into a slab block and waits
 * while the queue is full, so the loop is paced by the transfer itself.
 */
static int play_block(void)
{
	return i2s_buf_write(ssi, tone, BLOCK_SIZE);
}

int main(void)
{
	int ret;

#ifdef CONFIG_SAMPLE_CODEC_KEYS
	printk("SCU playback with shell keys (I2S driver, SCU path)\n");
#else
	printk("SCU volume control (I2S driver, SCU path)\n");
#endif

	if (!device_is_ready(ssi) || !device_is_ready(scu) || !device_is_ready(codec)) {
		printk("A device is not ready\n");
		return 0;
	}

	tone_fill();

	ret = codec_setup();
	if (ret < 0) {
		printk("Codec setup failed: %d\n", ret);
		return 0;
	}

	ret = ssi5_configure();
	if (ret < 0) {
		printk("i2s_configure failed: %d\n", ret);
		return 0;
	}

	for (int i = 0; i < INITIAL_BLOCKS; i++) {
		ret = play_block();
		if (ret < 0) {
			printk("Prefill failed: %d\n", ret);
			goto drop;
		}
	}

	ret = i2s_trigger(ssi, I2S_DIR_TX, I2S_TRIGGER_START);
	if (ret < 0) {
		printk("i2s_trigger START failed: %d\n", ret);
		goto drop;
	}

#ifdef CONFIG_SAMPLE_CODEC_KEYS
	/* The SCU gain stays at 0 dB, the volume is changed in the codec */
	ret = rcar_scu_set_volume(scu, PLAY_CMD, 0, 0);
	if (ret == 0) {
		ret = rcar_scu_set_mute(scu, PLAY_CMD, false);
	}
	if (ret < 0) {
		printk("Initial SCU gain failed: %d\n", ret);
		goto drop;
	}

	k_msgq_purge(&live_requests);
	atomic_set(&live_control_ready, 1);
	printk("\nLIVE_CONTROL_READY\n");
	printk("Keys: + or = (volume up), - (volume down), m (mute), um (unmute), s (stop)\n");
	live_status_print();

	for (;;) {
		enum live_request request;

#else
	ret = gain_apply(0, false);
	if (ret < 0) {
		printk("Initial gain failed: %d\n", ret);
		goto drop;
	}

	size_t step = 0;
	int64_t deadline = k_uptime_get();

	for (;;) {
		enum live_request request;

		if ((step < ARRAY_SIZE(listen_steps)) && (k_uptime_get() >= deadline)) {
			const struct listen_step *s = &listen_steps[step++];

			ret = gain_apply(s->volume_mdb, s->mute);
			if (ret < 0) {
				printk("Step %s failed: %d\n", s->name, ret);
				break;
			}
			printk("LIVE_STEP: %s gain_mdb=%d mute=%u\n", s->name, (int)s->volume_mdb,
			       s->mute ? 1U : 0U);
			deadline = k_uptime_get() + LISTEN_HOLD_MS;

		} else if ((step == ARRAY_SIZE(listen_steps)) && (k_uptime_get() >= deadline) &&
			   (atomic_get(&live_control_ready) == 0)) {
			k_msgq_purge(&live_requests);
			atomic_set(&live_control_ready, 1);
			printk("\nLIVE_CONTROL_READY\n");
			printk("Commands: scu_live up|down|mute|unmute|status|stop\n");
			printk("Gain range: %d to %d mdB; step: %d mdB\n", LIVE_GAIN_MIN_MDB,
			       LIVE_GAIN_MAX_MDB, LIVE_GAIN_STEP_MDB);
			live_status_print();
		}

#endif
		if (k_msgq_get(&live_requests, &request, K_NO_WAIT) == 0) {
			if (request == LIVE_REQUEST_STOP) {
				printk("LIVE_CONTROL: stop requested\n");
				break;
			}
			ret = live_request_apply(request);
			if (ret < 0) {
				printk("LIVE_CONTROL: request=%u failed: %d\n",
				       (unsigned int)request, ret);
				break;
			}
			live_status_print();
		}

		ret = play_block();
		if (ret < 0) {
			printk("Write failed: %d\n", ret);
			break;
		}
	}

	atomic_clear(&live_control_ready);
	k_msgq_purge(&live_requests);

drop:
	ret = i2s_trigger(ssi, I2S_DIR_TX, I2S_TRIGGER_DROP);
	if (ret < 0) {
		printk("i2s_trigger DROP failed: %d\n", ret);
	}

	printk("Playback stopped\n");

	return 0;
}
