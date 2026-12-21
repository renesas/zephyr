Copyright (c) 2026 Renesas Electronics Corporation
SPDX-License-Identifier: Apache-2.0

I3C legacy I2C test for the Renesas RH850/U2C RI3C driver
==========================================================

One board, RI3C1 as primary controller, with a GY-271 magnetometer module
(QMC5883P at 0x2C) on the bus. The sensor supports Standard-mode (100 kHz)
and Fast-mode (400 kHz) only, so the test does not run the bus at 1 MHz
(Fm+). The driver accepts I2C SCL up to 400 kHz (Fm), but at TCLK 200 MHz it
cannot set 100 kHz (-EINVAL), so the test runs at 200 kHz and 400 kHz and
checks that 100 kHz is rejected. The sensor is declared in devicetree as an
I2C device on the I3C bus (boards/pb_rh850u2c_common.overlay, included by
every board overlay). The bus has no I3C device, so the bus init sends no CCC
and the bus carries I2C frames only.

Wiring
------

Connect RI3C1 SDA (P17_4), SCL (P17_5), GND and 3.3 V to the SDA, SCL, GND
and VCC pins of the module. The module has its own pull-ups; do not fit
the board pull-ups as well unless the parallel value stays within the
I2C limits.

Scenario
--------

drivers.i3c.rh850.i2c_sensor.qmc5883p
  Module with a QMC5883P at 0x2C (fixture i3c_rh850_gy271_qmc5883p).

The ID check fails with the value read when the chip is not a QMC5883P.

Suite i3c_rh850_i2c_sensor
----------------------------

An I2C device is attached at runtime at CONFIG_TEST_I2C_NACK_ADDR
(default 0x50), where nothing answers.

- test_descriptor: the driver init attached the devicetree device with
  its LVR; the runtime device is found; I2C SCL is the devicetree rate
  (400 kHz); the sensor ID reads back.
- test_measure: setup writes of the data sheet example, normal mode at
  200 Hz, poll the status until data ready (200 ms at most), read the six
  data bytes (printed), back to suspend.
- test_burst_write: i2c_burst_write() (two write messages without STOP or
  RESTART, sent as one write) of the register pair and read back (test
  values, then the defaults).
- test_rejected: address not attached (-ENODEV), address above 0x7F,
  10-bit address, i2c_burst_write() of a register address and
  zephyr,concat-buf-size data bytes, two read messages without STOP or
  RESTART, i2c_configure() (-ENOTSUP), zero length (-EINVAL); the sensor
  ID still reads back.
- test_scl_100khz_rejected: i3c_configure() with 100 kHz returns -EINVAL
  (limit of the bit rate registers at TCLK 200 MHz); the sensor ID still
  reads back at the devicetree rate.
- test_scl_200khz, test_scl_400khz: i3c_configure() sets the I2C SCL,
  then: four ID reads (write, repeated START, read), an ID read with a
  STOP after the register address, a 3-byte write of two registers and
  read back (test values, then the defaults), a block read over the
  register pair, a write and a write-read to the NACK address (-EIO), and
  an ID read after the NACK. The devicetree rate is restored after each
  test.

QMC5883P registers:

  ID             0x00 = 0x80
  Data           0x01..0x06 (X, Y, Z, LSB first)
  Status         0x09, bit 0 data ready (cleared by the status read)
  Register pair  0x0A..0x0B (control 1, 2): defaults 00 00, test 5C 0D
  Block read     0x09..0x0B

Measurement setup (data sheet example): 0x29 = 0x06, 0x0B = 0x08, then
0x0A = 0xCD (normal mode, 200 Hz), 0x0A = 0x00 to suspend.

The data sheet does not state that a multi-byte write increments the
register address; the 3-byte writes of the register pair rely on it.

SCL measurement
---------------

Capture the ID reads after the line "I2C SCL <hz> Hz" on the console
(four write frames of 9 clocks each) and measure H and L of clocks 1 to 8.
Periods set by the driver at TCLK 200 MHz: 200 kHz H 2.45 us / L 2.55 us,
400 kHz H 1.0 us / L 1.5 us (both DSBRPO = 1). The measured rate is lower by
the rise and fall times and the noise filter delay.

Running
-------

With twister, the hardware map entry listing the fixture of the module:

  west twister --device-testing --hardware-map map.yaml \
    -T tests/drivers/i3c/rh850_i2c_sensor

Without twister:

  west build -p -b pb_rh850u2c_292pin/r7f702600afabb-c \
    tests/drivers/i3c/rh850_i2c_sensor
  west flash

The result is printed on the console.
