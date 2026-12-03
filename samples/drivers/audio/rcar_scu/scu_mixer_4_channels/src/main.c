/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * SCU mixer listening test (see README.rst).
 *
 * Four clips are recorded through the codec, the SCU mixes the four clips into one stereo clip
 * and the result is played back:
 *
 *   record: AK4619 ADC -> SSI5 -> Audio-DMACpp00 -> SRC0 -> Audio-DMAC -> RAM clip[n]
 *   mix:    RAM clip[n] --Audio-DMAC--> SRC(n+1) --> CTU(n) --+
 *                                                             +--> MIX --> DVC (CMD1)
 *                                                             |    --Audio-DMAC--> RAM mix
 *           (the four SRC feed the four inputs of CMD1, route CTU -> MIX -> DVC)
 *   play:   RAM -> Audio-DMAC -> SRC0 -> CMD0 -> Audio-DMACpp00 -> SSI5 -> AK4619 DAC
 *
 * The I2S driver records and plays through SRC0 and CMD0 and programs them when a stream starts.
 * The mixer uses SRC1 to SRC4 and CMD1, so it does not share any SCU resource with the driver.
 * The mixer is configured once, before the Audio-DMAC and the SCU start, and not while it runs.
 * Software does not verify the PCM content: listen to the result.
 */
#include <string.h>
#include <zephyr/audio/codec.h>
#include <zephyr/cache.h>
#include <zephyr/console/console.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <renesas_rcar_scu.h>

LOG_MODULE_REGISTER(scu_mixer, LOG_LEVEL_INF);

#define SSI_NODE   DT_ALIAS(i2s_codec)
#define SCU_NODE   DT_ALIAS(scu_mixer)
#define CODEC_NODE DT_NODELABEL(audio_codec)
#define ADMAC_NODE DT_NODELABEL(audio_dmac0)
#define USER_NODE  DT_PATH(zephyr_user)

/* Stereo, 16-bit samples, two samples per 32-bit word (one frame is one DMA unit) */
#define RATE_HZ     CONFIG_SAMPLE_FREQUENCY
#define CHANNELS    2U
#define WORD_SIZE   16U
#define FRAME_BYTES (CHANNELS * sizeof(int16_t))

#define CLIP_COUNT  4U
#define CLIP_FRAMES (RATE_HZ * CONFIG_CLIP_SECONDS)
#define CLIP_BYTES  (CLIP_FRAMES * FRAME_BYTES)
#define CACHE_LINE  64U
#define CLIP_ALLOC  ROUND_UP(CLIP_BYTES, CACHE_LINE)

/* 20 ms blocks of the I2S driver */
#define BLOCK_FRAMES 50U
#define BLOCK_SIZE   ((RATE_HZ / BLOCK_FRAMES) * FRAME_BYTES)
#define BLOCK_COUNT  8U
#define TX_TIMEOUT   2000

BUILD_ASSERT((RATE_HZ % BLOCK_FRAMES) == 0U, "The rate must be a multiple of 50 Hz");
BUILD_ASSERT((BLOCK_SIZE % (2U * 4U)) == 0U, "The I2S driver needs whole 8-byte frame groups");
BUILD_ASSERT((CLIP_BYTES % BLOCK_SIZE) == 0U, "A clip must hold whole blocks");

/* Audio-DMAC requests of the SCU data ports (DMAC DREQ mapping, SCU0 and SCU1 alike) */
#define SRC_IN_SLOT(n)  (0x13U - 2U * (n))
#define CMD_OUT_SLOT(n) (0x94U - 2U * (n))

/* SRC and CMD of the mixer; the I2S driver uses SRC0 and CMD0 */
#define MIX_CMD 1U

static const uint8_t mix_src[CLIP_COUNT] = {1U, 2U, 3U, 4U};

/*
 * Audio-DMAC channels of the mixer. The Audio-DMAC raises one interrupt per pair of channels, so
 * every transfer gets the even channel of its own pair. The I2S driver uses the channels 0 and 2.
 */
#define MIX_OUT_DMA_CHANNEL 4U

static const uint8_t mix_in_dma_channel[CLIP_COUNT] = {6U, 8U, 10U, 12U};

static const char *const clip_hint[CLIP_COUNT] = {
	"a drum beat", "a piano", "singing", "a different counting sound",
};

static const struct device *const scu = DEVICE_DT_GET(SCU_NODE);
static const struct device *const ssi = DEVICE_DT_GET(SSI_NODE);
static const struct device *const codec = DEVICE_DT_GET(CODEC_NODE);
static const struct device *const admac = DEVICE_DT_GET(ADMAC_NODE);
static const struct gpio_dt_spec dir_gpio = GPIO_DT_SPEC_GET_OR(USER_NODE, audio_codec_gpios, {});

K_MEM_SLAB_DEFINE_STATIC(io_slab, BLOCK_SIZE, BLOCK_COUNT, 32);

static uint8_t clip[CLIP_COUNT][CLIP_ALLOC] __aligned(CACHE_LINE);
static uint8_t mix_out[CLIP_ALLOC] __aligned(CACHE_LINE);

static struct i2s_config i2s_cfg;
static struct audio_codec_cfg codec_cfg;
static bool have_clip[CLIP_COUNT];

static struct k_sem mix_done;
static int mix_dma_status;

/* Configure the codec route, the board direction switch and the I2S stream of one direction */
static int set_direction(bool tx)
{
	enum i2s_dir dir = tx ? I2S_DIR_TX : I2S_DIR_RX;
	int ret;

	codec_cfg.dai_route = tx ? AUDIO_ROUTE_PLAYBACK : AUDIO_ROUTE_CAPTURE;

	ret = gpio_pin_configure_dt(&dir_gpio, tx ? GPIO_OUTPUT_LOW : GPIO_OUTPUT_HIGH);
	if (ret < 0) {
		LOG_ERR("Direction switch failed: %d", ret);
		return ret;
	}

	ret = audio_codec_configure(codec, &codec_cfg);
	if (ret < 0) {
		LOG_ERR("Codec configure failed: %d", ret);
		return ret;
	}

	ret = i2s_configure(ssi, dir, &i2s_cfg);
	if (ret < 0) {
		LOG_ERR("I2S configure failed: %d", ret);
	}

	return ret;
}

static int init_audio(void)
{
	if (!device_is_ready(ssi) || !device_is_ready(codec) || !device_is_ready(scu) ||
	    !device_is_ready(admac)) {
		LOG_ERR("A device is not ready");
		return -ENODEV;
	}

	codec_cfg.dai_type = AUDIO_DAI_TYPE_I2S;
	codec_cfg.dai_cfg.i2s.word_size = WORD_SIZE;
	codec_cfg.dai_cfg.i2s.channels = CHANNELS;
	codec_cfg.dai_cfg.i2s.format = I2S_FMT_DATA_FORMAT_I2S;
	codec_cfg.dai_cfg.i2s.options = I2S_OPT_FRAME_CLK_TARGET | I2S_OPT_BIT_CLK_TARGET;
	codec_cfg.dai_cfg.i2s.frame_clk_freq = RATE_HZ;
	codec_cfg.dai_cfg.i2s.mem_slab = &io_slab;
	codec_cfg.dai_cfg.i2s.block_size = BLOCK_SIZE;

	i2s_cfg.word_size = WORD_SIZE;
	i2s_cfg.channels = CHANNELS;
	i2s_cfg.format = I2S_FMT_DATA_FORMAT_I2S;
	i2s_cfg.options = I2S_OPT_FRAME_CLK_CONTROLLER | I2S_OPT_BIT_CLK_CONTROLLER;
	i2s_cfg.frame_clk_freq = RATE_HZ;
	i2s_cfg.mem_slab = &io_slab;
	i2s_cfg.block_size = BLOCK_SIZE;
	i2s_cfg.timeout = TX_TIMEOUT;

	return 0;
}

/* Record one clip from the codec */
static int record_clip(unsigned int idx)
{
	size_t offset = 0U;
	int ret;

	ret = set_direction(false);
	if (ret < 0) {
		return ret;
	}

	memset(clip[idx], 0, CLIP_ALLOC);

	ret = i2s_trigger(ssi, I2S_DIR_RX, I2S_TRIGGER_START);
	if (ret < 0) {
		LOG_ERR("I2S RX start failed: %d", ret);
		return ret;
	}

	while (offset < CLIP_BYTES) {
		void *block;
		size_t size;

		ret = i2s_read(ssi, &block, &size);
		if (ret < 0) {
			LOG_ERR("i2s_read failed at %u bytes: %d", (unsigned int)offset, ret);
			break;
		}

		memcpy(&clip[idx][offset], block, MIN(size, CLIP_BYTES - offset));
		offset += size;
		k_mem_slab_free(&io_slab, block);
	}

	(void)i2s_trigger(ssi, I2S_DIR_RX, I2S_TRIGGER_DROP);

	if (ret == 0) {
		have_clip[idx] = true;
	}

	return ret;
}

/* Play a buffer of CLIP_BYTES bytes through the codec */
static int play_buffer(uint8_t *buf)
{
	size_t offset = 0U;
	int ret;

	ret = set_direction(true);
	if (ret < 0) {
		return ret;
	}

	for (unsigned int i = 0U; i < CONFIG_I2S_INITIAL_BUFFERS; i++) {
		ret = i2s_buf_write(ssi, &buf[offset], BLOCK_SIZE);
		if (ret < 0) {
			goto drop;
		}
		offset += BLOCK_SIZE;
	}

	ret = i2s_trigger(ssi, I2S_DIR_TX, I2S_TRIGGER_START);
	if (ret < 0) {
		LOG_ERR("I2S TX start failed: %d", ret);
		goto drop;
	}

	while (offset < CLIP_BYTES) {
		ret = i2s_buf_write(ssi, &buf[offset], BLOCK_SIZE);
		if (ret < 0) {
			LOG_ERR("i2s_buf_write failed at %u bytes: %d", (unsigned int)offset, ret);
			goto drop;
		}
		offset += BLOCK_SIZE;
	}

	ret = i2s_trigger(ssi, I2S_DIR_TX, I2S_TRIGGER_DRAIN);
	if (ret == 0) {
		/* Let the blocks that are still in the SCU reach the codec before the stop */
		k_sleep(K_MSEC((BLOCK_COUNT * 20U) + 100U));
	}

drop:
	(void)i2s_trigger(ssi, I2S_DIR_TX, I2S_TRIGGER_DROP);

	return ret;
}

/*
 * Timing of the SRC and of the CMD output: AUDIO_CLKA divided down to the sample rate. The index
 * in the table is the DIVRATIO_SEL value of the timing select registers.
 */
static int rate_timing(struct rcar_scu_timing_cfg *timing)
{
	static const uint32_t divratio[] = {
		2U,    4U,    6U,    8U,     12U,    16U,    24U,    32U,    48U,    64U,
		96U,   128U,  192U,  256U,   384U,   512U,   768U,   1024U,  1536U,  2048U,
		3072U, 4096U, 6144U, 8192U,  12288U, 16384U, 24576U, 32768U, 49152U, 98304U,
	};
	const uint32_t clka_hz = DT_PROP(DT_NODELABEL(audio_clk_a), clock_frequency);
	uint32_t clk_div;

	if ((clka_hz % RATE_HZ) != 0U) {
		LOG_ERR("AUDIO_CLKA (%u Hz) cannot be divided to %u Hz", clka_hz, RATE_HZ);
		return -EINVAL;
	}

	clk_div = clka_hz / RATE_HZ;
	for (size_t i = 0U; i < ARRAY_SIZE(divratio); i++) {
		if (divratio[i] == clk_div) {
			timing->source = RCAR_SCU_TIMING_AUDIO_CLKA;
			timing->divider = (uint8_t)i;
			timing->use_other_ssiu = false;
			return 0;
		}
	}

	LOG_ERR("No SCU timing divider for AUDIO_CLKA / %u", clk_div);

	return -EINVAL;
}

static void mix_out_callback(const struct device *dev, void *user_data, uint32_t channel,
			     int status)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	ARG_UNUSED(channel);

	mix_dma_status = status;
	k_sem_give(&mix_done);
}

/* Program one Audio-DMAC transfer of a whole clip between the RAM and an SCU data port */
static int dma_clip_config(uint32_t channel, uint32_t slot, bool to_scu, uint32_t ram,
			   uint32_t port, dma_callback_t callback)
{
	struct dma_block_config blk = {0};
	struct dma_config cfg = {0};

	cfg.channel_direction = to_scu ? MEMORY_TO_PERIPHERAL : PERIPHERAL_TO_MEMORY;
	cfg.dma_slot = slot;
	cfg.source_data_size = FRAME_BYTES;
	cfg.source_burst_length = FRAME_BYTES;
	cfg.dest_data_size = FRAME_BYTES;
	cfg.dest_burst_length = FRAME_BYTES;
	cfg.dma_callback = callback;
	cfg.complete_callback_en = (callback != NULL);
	cfg.block_count = 1;
	cfg.head_block = &blk;

	blk.block_size = CLIP_BYTES;
	if (to_scu) {
		blk.source_address = ram;
		blk.source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
		blk.dest_address = port;
		blk.dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
	} else {
		blk.source_address = port;
		blk.source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
		blk.dest_address = ram;
		blk.dest_addr_adj = DMA_ADDR_ADJ_INCREMENT;
	}

	return dma_config(admac, channel, &cfg);
}

/* Configure the four SRC, the CMD with its CTU, MIX and DVC, and the Audio-DMAC transfers */
static int mix_configure(void)
{
	struct rcar_scu_timing_cfg timing;
	struct rcar_scu_src_config src = {0};
	struct rcar_scu_cmd_config cmd = {0};
	struct rcar_scu_port_info port;
	int ret;

	ret = rate_timing(&timing);
	if (ret < 0) {
		return ret;
	}

	/*
	 * The SRC convert nothing (same rate on both sides), the SCU timing paces them. The
	 * asynchronous mode takes the timing of each side from its own timing source.
	 */
	src.input_rate_hz = RATE_HZ;
	src.output_rate_hz = RATE_HZ;
	src.channels = CHANNELS;
	src.bit_width = WORD_SIZE;
	src.dvc_bypass = true;
	src.input_timing = timing;
	src.output_timing = timing;
	for (size_t i = 0U; i < ARRAY_SIZE(src.channel_map); i++) {
		src.channel_map[i] = i;
	}

	for (unsigned int k = 0U; k < CLIP_COUNT; k++) {
		ret = rcar_scu_src_configure(scu, mix_src[k], &src);
		if (ret < 0) {
			LOG_ERR("SRC%u configure failed: %d", mix_src[k], ret);
			return ret;
		}
	}

	/* CTU in pass mode (stereo to stereo), MIX of the four inputs, DVC at 0 dB */
	cmd.cmd_case = RCAR_SCU_CMD_CASE_CTU_MIX_DVC;
	cmd.output_timing = timing;
	cmd.mix.channels = CHANNELS;
	cmd.mix.mode = RCAR_SCU_MIX_MODE_STEP;
	cmd.dvc.channels = CHANNELS;
	cmd.dvc.bit_width = RCAR_SCU_BIT_WIDTH_16;
	cmd.dvc.digital_volume_enable = true;
	for (unsigned int k = 0U; k < CLIP_COUNT; k++) {
		cmd.input_select[k] = mix_src[k];
		cmd.ctu[k].channels = CHANNELS;
		cmd.mix.gain[k] = CONFIG_MIX_ATTENUATION;
	}

	ret = rcar_scu_cmd_configure(scu, MIX_CMD, &cmd);
	if (ret < 0) {
		LOG_ERR("CMD%u configure failed: %d", MIX_CMD, ret);
		return ret;
	}

	/* The CMD output goes to the RAM, the clips come from the RAM */
	ret = rcar_scu_get_port(scu, RCAR_SCU_PORT_CMD_OUT, MIX_CMD, &port);
	if (ret == 0) {
		ret = dma_clip_config(MIX_OUT_DMA_CHANNEL, CMD_OUT_SLOT(MIX_CMD), false,
				      (uint32_t)mix_out, port.admac_address, mix_out_callback);
	}
	if (ret < 0) {
		LOG_ERR("Audio-DMAC of the CMD output failed: %d", ret);
		return ret;
	}

	for (unsigned int k = 0U; k < CLIP_COUNT; k++) {
		ret = rcar_scu_get_port(scu, RCAR_SCU_PORT_SRC_IN, mix_src[k], &port);
		if (ret == 0) {
			ret = dma_clip_config(mix_in_dma_channel[k], SRC_IN_SLOT(mix_src[k]), true,
					      (uint32_t)clip[k], port.admac_address, NULL);
		}
		if (ret < 0) {
			LOG_ERR("Audio-DMAC of SRC%u failed: %d", mix_src[k], ret);
			return ret;
		}
	}

	return 0;
}

static void mix_report(void)
{
	struct rcar_scu_status st;

	if (rcar_scu_get_status(scu, &st) < 0) {
		return;
	}

	printk("SCU status: SRC out overflow 0x%03x, SRC in underflow 0x%03x, SRC in overflow "
	       "0x%03x, SRC out underflow 0x%03x, CMD out overflow 0x%x\n",
	       st.src_out_overflow_mask, st.src_in_underflow_mask, st.src_in_overflow_mask,
	       st.src_out_underflow_mask, st.cmd_out_overflow_mask);
}

/* Mix the four clips into mix_out with SRC1 to SRC4 and CMD1 */
static int mix_clips(void)
{
	const struct rcar_scu_resource_set res = {
		.src_mask = BIT(mix_src[0]) | BIT(mix_src[1]) | BIT(mix_src[2]) | BIT(mix_src[3]),
		.cmd_mask = BIT(MIX_CMD),
	};
	int ret;

	k_sem_init(&mix_done, 0, 1);
	mix_dma_status = DMA_STATUS_COMPLETE;
	memset(mix_out, 0, CLIP_ALLOC);

	/* The CPU wrote the clips and the Audio-DMAC reads them; it writes the mix, CPU reads it */
	for (unsigned int k = 0U; k < CLIP_COUNT; k++) {
		sys_cache_data_flush_range(clip[k], CLIP_ALLOC);
	}
	sys_cache_data_flush_and_invd_range(mix_out, CLIP_ALLOC);

	ret = rcar_scu_reset(scu, &res);
	if (ret < 0) {
		LOG_ERR("SCU reset failed: %d", ret);
		return ret;
	}

	ret = mix_configure();
	if (ret < 0) {
		goto release;
	}

	/* The Audio-DMAC is ready before the SCU runs: output first, then the inputs */
	ret = dma_start(admac, MIX_OUT_DMA_CHANNEL);
	for (unsigned int k = 0U; (ret == 0) && (k < CLIP_COUNT); k++) {
		ret = dma_start(admac, mix_in_dma_channel[k]);
	}
	if (ret < 0) {
		LOG_ERR("Audio-DMAC start failed: %d", ret);
		goto stop;
	}

	ret = rcar_scu_start(scu, &res);
	if (ret < 0) {
		LOG_ERR("SCU start failed: %d", ret);
		goto stop;
	}

	ret = k_sem_take(&mix_done, K_SECONDS(CONFIG_CLIP_SECONDS + 5));
	if (ret < 0) {
		LOG_ERR("The mix did not finish in time");
	} else if (mix_dma_status != DMA_STATUS_COMPLETE) {
		LOG_ERR("Audio-DMAC error %d", mix_dma_status);
		ret = -EIO;
	}

	mix_report();

	(void)rcar_scu_stop(scu, &res);

stop:
	(void)dma_stop(admac, MIX_OUT_DMA_CHANNEL);
	for (unsigned int k = 0U; k < CLIP_COUNT; k++) {
		(void)dma_stop(admac, mix_in_dma_channel[k]);
	}

release:
	(void)rcar_scu_reset(scu, &res);

	sys_cache_data_invd_range(mix_out, CLIP_ALLOC);

	return ret;
}

static void wait_enter(void)
{
	uint8_t c;

	do {
		c = console_getchar();
	} while ((c != '\r') && (c != '\n'));
}

static int record_all(void)
{
	int ret;

	for (unsigned int i = 0U; i < CLIP_COUNT; i++) {
		printk("Clip %u of %u: make %s, then press Enter to record %u s\n", i + 1U,
		       CLIP_COUNT, clip_hint[i], CONFIG_CLIP_SECONDS);
		wait_enter();

		printk("Recording clip %u...\n", i + 1U);
		ret = record_clip(i);
		if (ret < 0) {
			return ret;
		}
		printk("Clip %u recorded\n", i + 1U);
	}

	return 0;
}

static bool all_clips(void)
{
	for (unsigned int i = 0U; i < CLIP_COUNT; i++) {
		if (!have_clip[i]) {
			return false;
		}
	}

	return true;
}

int main(void)
{
	int ret;

	printk("SCU mixer sample: %u clips of %u s, mixed by SRC%u..SRC%u -> CMD%u\n", CLIP_COUNT,
	       CONFIG_CLIP_SECONDS, mix_src[0], mix_src[CLIP_COUNT - 1U], MIX_CMD);

	console_init();

	ret = init_audio();
	if (ret < 0) {
		return 0;
	}

	while (true) {
		uint8_t c;

		printk("r: record the four clips, 1-4: play a clip, m: mix and play, e: exit\n");
		c = console_getchar();
		console_putchar(c);
		console_putchar('\n');

		if (c == 'e') {
			printk("Exit sample\n");
			return 0;
		} else if (c == 'r') {
			ret = record_all();
		} else if ((c >= '1') && (c <= '4')) {
			unsigned int idx = c - '1';

			if (!have_clip[idx]) {
				printk("Clip %u is not recorded yet\n", idx + 1U);
				continue;
			}
			printk("Playing clip %u\n", idx + 1U);
			ret = play_buffer(clip[idx]);
		} else if (c == 'm') {
			if (!all_clips()) {
				printk("Record the four clips first\n");
				continue;
			}
			printk("Mixing the four clips with the SCU\n");
			ret = mix_clips();
			if (ret == 0) {
				printk("Playing the mix\n");
				ret = play_buffer(mix_out);
			}
		} else {
			continue;
		}

		if (ret < 0) {
			printk("Failed: %d\n", ret);
		} else {
			printk("Done\n");
		}
	}

	return 0;
}
