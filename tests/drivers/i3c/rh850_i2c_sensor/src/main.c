/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Legacy I2C transfers of the RI3C controller to a GY-271 magnetometer module
 * (QMC5883P at 0x2C) declared on the I3C bus in devicetree. The bus has no I3C
 * device, so the bus init sends no CCC and the bus carries I2C frames only. The
 * sensor supports Standard-mode and Fast-mode only.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/i3c.h>
#include <zephyr/dt-bindings/i2c/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#define I3C_NODE   DT_NODELABEL(i3c1)
#define GY271_NODE DT_NODELABEL(gy271)

#define GY271_ADDR DT_PROP_BY_IDX(GY271_NODE, reg, 0)
#define GY271_LVR  DT_PROP_BY_IDX(GY271_NODE, reg, 2)

/* Merge buffer of the controller: longest write made of several messages */
#define CONCAT_BUF_SIZE DT_PROP(I3C_NODE, zephyr_concat_buf_size)

#define NACK_ADDR CONFIG_TEST_I2C_NACK_ADDR

#define GY271_ADDR_EXP 0x2CU
/* X, Y, Z, LSB first */
#define REG_DATA       0x01U
/* DRDY is cleared by the status read */
#define REG_STATUS     0x09U
/* Control 1: normal mode, 200 Hz, OSR1 8, OSR2 8 / suspend */
#define REG_CTRL       0x0AU
#define CTRL_RUN       0xCDU
#define CTRL_STOP      0x00U
/* Axis signs; control 2: set and reset on, 8 G */
static const uint8_t measure_setup[][2] = {{0x29U, 0x06U}, {0x0BU, 0x08U}};
/* Control 1 and control 2 */
#define REG_PAIR       0x0AU
/* Status to control 2, without the chip ID */
#define REG_BLOCK      0x09U
#define BLOCK_LEN      3U
#define REG_ID         0x00U
static const uint8_t gy271_id[] = {0x80U};
/* Suspend; set and reset on, 30 G */
static const uint8_t pair_default[] = {0x00U, 0x00U};
/* Suspend, OSR2 2, OSR1 4, 200 Hz; set only on, 2 G */
static const uint8_t pair_test[] = {0x5CU, 0x0DU};

#define STATUS_DRDY BIT(0)
#define ID_LEN      sizeof(gy271_id)
#define PAIR_LEN    sizeof(pair_default)
#define DATA_LEN    6U

/* ID reads per rate, so that a logic analyzer has more than one frame to trigger on */
#define ID_READS          4U
#define MEASURE_POLL_MS   5
#define MEASURE_WAIT_MS   200U

BUILD_ASSERT(GY271_ADDR == GY271_ADDR_EXP,
	     "the gy271 node address is not the QMC5883P address");
BUILD_ASSERT((NACK_ADDR != GY271_ADDR) && ((NACK_ADDR + 1) != GY271_ADDR),
	     "CONFIG_TEST_I2C_NACK_ADDR overlaps the sensor address");
BUILD_ASSERT((REG_PAIR >= REG_BLOCK) && ((REG_PAIR + PAIR_LEN) <= (REG_BLOCK + BLOCK_LEN)),
	     "the block read must cover the register pair");
BUILD_ASSERT((1U + PAIR_LEN) <= CONCAT_BUF_SIZE,
	     "zephyr,concat-buf-size too small for the burst write of the register pair");

static const struct device *const bus = DEVICE_DT_GET(I3C_NODE);

/* Attached at runtime: nothing answers at its address */
static struct i3c_i2c_device_desc nack_dev = {
	.addr = NACK_ADDR,
	.lvr = GY271_LVR,
};

/* I2C SCL rate of the devicetree, restored after each test */
static uint32_t i2c_scl_dt;

static int i2c_scl_set(uint32_t hz)
{
	struct i3c_config_controller cfg;
	int ret;

	ret = i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &cfg);
	if (ret == 0) {
		cfg.scl.i2c = hz;
		ret = i3c_configure(bus, I3C_CONFIG_CONTROLLER, &cfg);
	}

	return ret;
}

static int reg_read(uint8_t reg, uint8_t *buf, size_t len)
{
	(void)memset(buf, 0, len);

	return i2c_write_read(bus, GY271_ADDR, &reg, 1U, buf, len);
}

static void id_check(uint32_t hz, const char *step)
{
	uint8_t id[ID_LEN];
	int ret;

	ret = reg_read(REG_ID, id, sizeof(id));
	zassert_ok(ret, "%u Hz: %s: ID read: %d", hz, step, ret);
	zassert_mem_equal(id, gy271_id, sizeof(id), "%u Hz: %s: ID at 0x%02x starts with 0x%02x",
			  hz, step, REG_ID, id[0]);
}

/* One write of the register address and two data bytes, then read back */
static void pair_check(uint32_t hz, const uint8_t val[PAIR_LEN])
{
	uint8_t wr[1U + PAIR_LEN] = {REG_PAIR};
	uint8_t rd[PAIR_LEN];
	int ret;

	(void)memcpy(&wr[1], val, PAIR_LEN);

	ret = i2c_write(bus, wr, sizeof(wr), GY271_ADDR);
	zassert_ok(ret, "%u Hz: write 0x%02x: %d", hz, REG_PAIR, ret);

	ret = reg_read(REG_PAIR, rd, sizeof(rd));
	zassert_ok(ret, "%u Hz: read 0x%02x: %d", hz, REG_PAIR, ret);
	zassert_mem_equal(rd, val, PAIR_LEN, "%u Hz: read back 0x%02x: %02x %02x", hz, REG_PAIR,
			  rd[0], rd[1]);
}

/* i2c_burst_write(): register address and data in two write messages, then read back */
static void burst_check(const uint8_t val[PAIR_LEN])
{
	uint8_t rd[PAIR_LEN];
	int ret;

	ret = i2c_burst_write(bus, GY271_ADDR, REG_PAIR, val, PAIR_LEN);
	zassert_ok(ret, "burst write 0x%02x: %d", REG_PAIR, ret);

	ret = reg_read(REG_PAIR, rd, sizeof(rd));
	zassert_ok(ret, "read 0x%02x: %d", REG_PAIR, ret);
	zassert_mem_equal(rd, val, PAIR_LEN, "read back 0x%02x: %02x %02x", REG_PAIR, rd[0], rd[1]);
}

static void rate_check(uint32_t hz)
{
	uint8_t block[BLOCK_LEN];
	uint8_t reg = REG_ID;
	uint8_t id[ID_LEN];
	int ret;

	ret = i2c_scl_set(hz);
	zassert_ok(ret, "I2C SCL %u Hz: %d", hz, ret);
	TC_PRINT("I2C SCL %u Hz, address 0x%02x\n", hz, GY271_ADDR);

	/* Write, repeated START, read */
	for (uint32_t i = 0U; i < ID_READS; i++) {
		id_check(hz, "write Sr read");
	}

	/* Register address written, STOP, then read from it */
	(void)memset(id, 0, sizeof(id));
	ret = i2c_write(bus, &reg, 1U, GY271_ADDR);
	zassert_ok(ret, "%u Hz: write register address: %d", hz, ret);
	ret = i2c_read(bus, id, sizeof(id), GY271_ADDR);
	zassert_ok(ret, "%u Hz: read: %d", hz, ret);
	zassert_mem_equal(id, gy271_id, sizeof(id), "%u Hz: ID after STOP", hz);

	/* Multi-byte write with two values, the last one the default */
	pair_check(hz, pair_test);
	pair_check(hz, pair_default);

	/* Multi-byte read across the register pair */
	ret = reg_read(REG_BLOCK, block, sizeof(block));
	zassert_ok(ret, "%u Hz: block read: %d", hz, ret);
	zassert_mem_equal(&block[REG_PAIR - REG_BLOCK], pair_default, PAIR_LEN,
			  "%u Hz: block read, register pair", hz);

	/* Address NACK, then the sensor still answers */
	ret = i2c_write(bus, &reg, 1U, NACK_ADDR);
	zexpect_equal(ret, -EIO, "%u Hz: write to 0x%02x: %d", hz, NACK_ADDR, ret);
	ret = i2c_write_read(bus, NACK_ADDR, &reg, 1U, id, sizeof(id));
	zexpect_equal(ret, -EIO, "%u Hz: write Sr read to 0x%02x: %d", hz, NACK_ADDR, ret);
	id_check(hz, "after NACK");
}

static void *sensor_setup(void)
{
	struct i3c_config_controller cfg;

	zassert_true(device_is_ready(bus), "%s not ready", bus->name);
	zassert_ok(i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &cfg), "config_get");
	i2c_scl_dt = cfg.scl.i2c;

	nack_dev.bus = bus;
	zassert_ok(i3c_attach_i2c_device(&nack_dev), "attach I2C 0x%02x", NACK_ADDR);

	return NULL;
}

static void sensor_after(void *fixture)
{
	ARG_UNUSED(fixture);

	zexpect_ok(i2c_scl_set(i2c_scl_dt), "restore I2C SCL %u Hz", i2c_scl_dt);
}

static void sensor_teardown(void *fixture)
{
	int ret;

	ARG_UNUSED(fixture);

	/* ztest does not allow assertions in teardown */
	ret = i3c_detach_i2c_device(&nack_dev);
	if (ret != 0) {
		TC_PRINT("detach I2C 0x%02x: %d\n", NACK_ADDR, ret);
	}
}

/* The devicetree I2C device is attached by the driver init, the bus is a mixed bus */
ZTEST(i3c_rh850_i2c_sensor, test_descriptor)
{
	struct i3c_i2c_device_desc *desc;
	struct i3c_config_controller cfg;

	desc = i3c_dev_list_i2c_addr_find(bus, GY271_ADDR);
	zassert_not_null(desc, "no descriptor for 0x%02x", GY271_ADDR);
	zexpect_equal(desc->lvr, GY271_LVR, "LVR 0x%02x", desc->lvr);
	zexpect_not_null(i3c_dev_list_i2c_addr_find(bus, NACK_ADDR), "no descriptor for 0x%02x",
			 NACK_ADDR);

	zassert_ok(i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &cfg), "config_get");
	zexpect_equal(cfg.scl.i2c, DT_PROP(I3C_NODE, i2c_scl_hz), "I2C SCL %u Hz", cfg.scl.i2c);

	id_check(cfg.scl.i2c, "devicetree rate");
}

ZTEST(i3c_rh850_i2c_sensor, test_measure)
{
	const uint8_t run[] = {REG_CTRL, CTRL_RUN};
	const uint8_t stop[] = {REG_CTRL, CTRL_STOP};
	uint8_t data[DATA_LEN] = {0};
	uint8_t status = 0U;
	uint32_t waited = 0U;
	int ret;

	/* Setup of the data sheet example, from suspend */
	for (size_t i = 0U; i < ARRAY_SIZE(measure_setup); i++) {
		ret = i2c_write(bus, measure_setup[i], sizeof(measure_setup[i]), GY271_ADDR);
		zassert_ok(ret, "write 0x%02x: %d", measure_setup[i][0], ret);
	}

	ret = i2c_write(bus, run, sizeof(run), GY271_ADDR);
	zassert_ok(ret, "start measurements: %d", ret);

	do {
		k_msleep(MEASURE_POLL_MS);
		waited += MEASURE_POLL_MS;
		ret = reg_read(REG_STATUS, &status, 1U);
	} while ((ret == 0) && ((status & STATUS_DRDY) == 0U) && (waited < MEASURE_WAIT_MS));

	if ((ret == 0) && ((status & STATUS_DRDY) != 0U)) {
		ret = reg_read(REG_DATA, data, sizeof(data));
	}

	zexpect_ok(i2c_write(bus, stop, sizeof(stop), GY271_ADDR), "stop measurements");

	zassert_ok(ret, "read: %d", ret);
	zassert_true((status & STATUS_DRDY) != 0U, "no data after %u ms, status 0x%02x", waited,
		     status);
	TC_PRINT("data ready after %u ms, raw %02x %02x %02x %02x %02x %02x\n", waited, data[0],
		 data[1], data[2], data[3], data[4], data[5]);
}

/* The two messages of a burst write are one write on the bus; the last value is the default */
ZTEST(i3c_rh850_i2c_sensor, test_burst_write)
{
	burst_check(pair_test);
	burst_check(pair_default);
}

/* Requests that the driver rejects before the bus */
ZTEST(i3c_rh850_i2c_sensor, test_rejected)
{
	/* Register address and data: one byte more than the merge buffer */
	static const uint8_t over[CONCAT_BUF_SIZE] = {0};
	uint8_t b[2] = {REG_PAIR, 0U};
	uint8_t rd[2];
	struct i2c_msg msgs_rd[2] = {
		{.buf = &rd[0], .len = 1U, .flags = I2C_MSG_READ},
		{.buf = &rd[1], .len = 1U, .flags = I2C_MSG_READ | I2C_MSG_STOP},
	};
	struct i2c_msg msg_10bit = {
		.buf = b,
		.len = 1U,
		.flags = I2C_MSG_WRITE | I2C_MSG_STOP | I2C_MSG_ADDR_10_BITS,
	};
	int ret;

	ret = i2c_write(bus, b, 1U, NACK_ADDR + 1U);
	zexpect_equal(ret, -ENODEV, "address not attached: %d", ret);
	ret = i2c_write(bus, b, 1U, 0x80U);
	zexpect_equal(ret, -ENOTSUP, "address 0x80: %d", ret);
	ret = i2c_transfer(bus, &msg_10bit, 1U, GY271_ADDR);
	zexpect_equal(ret, -ENOTSUP, "10-bit address: %d", ret);
	ret = i2c_burst_write(bus, GY271_ADDR, REG_PAIR, over, sizeof(over));
	zexpect_equal(ret, -ENOTSUP, "burst write of %u bytes: %d", CONCAT_BUF_SIZE + 1U, ret);
	/* Read messages without STOP or RESTART are not merged */
	ret = i2c_transfer(bus, msgs_rd, ARRAY_SIZE(msgs_rd), GY271_ADDR);
	zexpect_equal(ret, -ENOTSUP, "joined reads: %d", ret);
	ret = i2c_write(bus, b, 0U, GY271_ADDR);
	zexpect_equal(ret, -EINVAL, "zero length: %d", ret);
	ret = i2c_configure(bus, I2C_SPEED_SET(I2C_SPEED_FAST) | I2C_MODE_CONTROLLER);
	zexpect_equal(ret, -ENOTSUP, "i2c_configure: %d", ret);

	/* Nothing reached the sensor */
	id_check(i2c_scl_dt, "after rejected requests");
}

/* 200 kHz: the lowest rate near Sm that the driver can set at TCLK 200 MHz */
ZTEST(i3c_rh850_i2c_sensor, test_scl_200khz)
{
	rate_check(KHZ(200));
}

/*
 * 100 kHz cannot be set: at TCLK 200 MHz the bit rate registers of the RI3C do not reach it
 * (driver limit, not a Fm limit). The request fails and the bus keeps working at the DT rate.
 */
ZTEST(i3c_rh850_i2c_sensor, test_scl_100khz_rejected)
{
	int ret = i2c_scl_set(I2C_BITRATE_STANDARD);

	zexpect_equal(ret, -EINVAL, "I2C SCL %u Hz: %d", I2C_BITRATE_STANDARD, ret);
	id_check(i2c_scl_dt, "after rejected 100 kHz");
}

ZTEST(i3c_rh850_i2c_sensor, test_scl_400khz)
{
	rate_check(I2C_BITRATE_FAST);
}

ZTEST_SUITE(i3c_rh850_i2c_sensor, NULL, sensor_setup, NULL, sensor_after, sensor_teardown);
