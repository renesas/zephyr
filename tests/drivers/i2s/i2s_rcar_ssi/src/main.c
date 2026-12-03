/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Configuration checks of the R-Car SSI driver without the SCU path. The test is built in two
 * variants: DMA mode (CONFIG_DMA=y, the SSI node has no SCU property) and CPU mode
 * (CONFIG_DMA=n). SSI5 is the bit clock and frame clock controller, so no codec is needed.
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <string.h>

#define I2S_NODE DT_ALIAS(i2s_node0)

#define SAMPLE_RATE_HZ 48000U
#define WORD_SIZE      16U
#define CHANNELS       2U
#define FRAMES         64U
/* Each 16-bit sample takes one 32-bit word in memory (data register width of the SSI) */
#define BLOCK_SIZE     (FRAMES * CHANNELS * sizeof(uint32_t))
#define BLOCK_COUNT    4U
#define TIMEOUT_MS     100
/* One block lasts 64 / 48000 = 1.33 ms, so 2 ms lets the first block run and not the second */
#define RUN_ONE_BLOCK_MS 2
/* Time to play the two queued blocks (2.67 ms) with a margin */
#define PLAY_OUT_MS      20

static const struct device *const i2s_dev = DEVICE_DT_GET(I2S_NODE);

K_MEM_SLAB_DEFINE_STATIC(test_slab, BLOCK_SIZE, BLOCK_COUNT, 32);
K_MEM_SLAB_DEFINE_STATIC(test_slab2, BLOCK_SIZE, BLOCK_COUNT, 32);

static struct i2s_config test_cfg(void)
{
	return (struct i2s_config){
		.word_size = WORD_SIZE,
		.channels = CHANNELS,
		.format = I2S_FMT_DATA_FORMAT_I2S,
		.options = I2S_OPT_BIT_CLK_CONTROLLER | I2S_OPT_FRAME_CLK_CONTROLLER,
		.frame_clk_freq = SAMPLE_RATE_HZ,
		.mem_slab = &test_slab,
		.block_size = BLOCK_SIZE,
		.timeout = TIMEOUT_MS,
	};
}

static void *setup(void)
{
	zassert_true(device_is_ready(i2s_dev), "I2S device is not ready");

	return NULL;
}

/* A supported configuration is accepted in both directions */
ZTEST(i2s_rcar_ssi, test_configure_valid)
{
	struct i2s_config cfg = test_cfg();

	zassert_ok(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg));
	zassert_ok(i2s_configure(i2s_dev, I2S_DIR_RX, &cfg));
	zassert_not_null(i2s_config_get(i2s_dev, I2S_DIR_TX));
}

/* A block size that is not a whole number of frames is rejected */
ZTEST(i2s_rcar_ssi, test_configure_bad_block_size)
{
	struct i2s_config cfg = test_cfg();

	cfg.block_size = BLOCK_SIZE - 1U;
	zassert_equal(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg), -EINVAL);
}

/* Unsupported options and formats are rejected */
ZTEST(i2s_rcar_ssi, test_configure_unsupported)
{
	struct i2s_config cfg = test_cfg();

	cfg.format |= I2S_FMT_DATA_ORDER_LSB;
	zassert_equal(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg), -EINVAL);

	cfg = test_cfg();
	cfg.options |= I2S_OPT_BIT_CLK_GATED;
	zassert_equal(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg), -EINVAL);

	cfg = test_cfg();
	cfg.channels = 3U;
	zassert_equal(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg), -EINVAL);
}

/* Queue two blocks, start the TX stream and drop it */
ZTEST(i2s_rcar_ssi, test_tx_start_drop)
{
	struct i2s_config cfg = test_cfg();
	void *block;

	zassert_ok(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg));

	for (int i = 0; i < 2; i++) {
		zassert_ok(k_mem_slab_alloc(&test_slab, &block, K_NO_WAIT));
		memset(block, 0, BLOCK_SIZE);
		zassert_ok(i2s_write(i2s_dev, block, BLOCK_SIZE));
	}

	zassert_ok(i2s_trigger(i2s_dev, I2S_DIR_TX, I2S_TRIGGER_START));
	k_msleep(RUN_ONE_BLOCK_MS);
	zassert_ok(i2s_trigger(i2s_dev, I2S_DIR_TX, I2S_TRIGGER_DROP));

	/* All blocks are back in the slab */
	zassert_equal(k_mem_slab_num_free_get(&test_slab), BLOCK_COUNT);
}

/* DRAIN plays the queued blocks, then the stream is READY again and all blocks are free */
ZTEST(i2s_rcar_ssi, test_tx_drain)
{
	struct i2s_config cfg = test_cfg();
	void *block;

	zassert_ok(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg));

	for (int i = 0; i < 2; i++) {
		zassert_ok(k_mem_slab_alloc(&test_slab, &block, K_NO_WAIT));
		memset(block, 0, BLOCK_SIZE);
		zassert_ok(i2s_write(i2s_dev, block, BLOCK_SIZE));
	}

	zassert_ok(i2s_trigger(i2s_dev, I2S_DIR_TX, I2S_TRIGGER_START));
	zassert_ok(i2s_trigger(i2s_dev, I2S_DIR_TX, I2S_TRIGGER_DRAIN));
	k_msleep(PLAY_OUT_MS);

	zassert_equal(k_mem_slab_num_free_get(&test_slab), BLOCK_COUNT);

	/* The stream is READY: it can be configured again */
	zassert_ok(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg));
}

/* Unconfigure gives the queued blocks back to the slab of the old configuration */
ZTEST(i2s_rcar_ssi, test_unconfigure_frees_blocks)
{
	struct i2s_config cfg = test_cfg();
	void *block;

	zassert_ok(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg));

	for (int i = 0; i < 2; i++) {
		zassert_ok(k_mem_slab_alloc(&test_slab, &block, K_NO_WAIT));
		memset(block, 0, BLOCK_SIZE);
		zassert_ok(i2s_write(i2s_dev, block, BLOCK_SIZE));
	}
	zassert_equal(k_mem_slab_num_free_get(&test_slab), BLOCK_COUNT - 2U);

	cfg.frame_clk_freq = 0U;
	zassert_ok(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg));
	zassert_equal(k_mem_slab_num_free_get(&test_slab), BLOCK_COUNT);

	/* A different slab can be used afterwards, the blocks go back to that one */
	cfg = test_cfg();
	cfg.mem_slab = &test_slab2;
	zassert_ok(i2s_configure(i2s_dev, I2S_DIR_TX, &cfg));

	zassert_ok(k_mem_slab_alloc(&test_slab2, &block, K_NO_WAIT));
	memset(block, 0, BLOCK_SIZE);
	zassert_ok(i2s_write(i2s_dev, block, BLOCK_SIZE));
	zassert_ok(i2s_trigger(i2s_dev, I2S_DIR_TX, I2S_TRIGGER_DROP));
	zassert_equal(k_mem_slab_num_free_get(&test_slab2), BLOCK_COUNT);
	zassert_equal(k_mem_slab_num_free_get(&test_slab), BLOCK_COUNT);
}

ZTEST_SUITE(i2s_rcar_ssi, NULL, setup, NULL, NULL, NULL);
