Copyright (c) 2026 Renesas Electronics Corporation
SPDX-License-Identifier: Apache-2.0

I3C controller-target test for the Renesas RH850/U2C RI3C driver
================================================================

The controller board runs the ztest application in controller/, the target
board runs the target application in target/. No sensor is needed: the target
board answers the CCC and private transfers of the controller board.

Either board can be an RH850/U2C or an R-Car MCU (U5L): the protocol,
addresses and scenarios are the same as in the R-Car MCU test
(rcarmcu_controller_target), so the RH850/U2C application and the R-Car MCU
application work together in both roles. The R-Car MCU target application does
not have the command [0xFF, 0x04]: test_stop_count and
test_stop_count_after_ibi are skipped with it.

Wiring
------

RH850/U2C: RI3C1, SDA P17_4, SCL P17_5. R-Car MCU (pb_rcaru5l_100pin): I3C0,
SDA P10_2, SCL P10_3. Connect SDA, SCL and GND of both boards. Keep the wires
short and fit the pull-ups (1 kohm to 3.3 V) on one board only.

Protocol
--------

common/ctrl_tgt.h. The target board keeps 256 bytes of memory
(MRL = MWL = 256): a write [off, data...] stores data at off and sets the read
offset, a read returns the memory from that offset and the target board ends it
with the T-bit. The target board loads the memory after it NACKed a read, so the
controller board repeats a NACKed read once.

A write of two bytes or more starting with 0xFF is a command and changes
neither the memory nor the read offset:

- [0xFF, 0x01, seq, type, len, delay_ms, flags]: the target board waits delay_ms,
  then calls i3c_ibi_raise() with len payload bytes (byte i is
  ctrl_tgt_ibi_byte(seq, i), byte 0 the MDB), or a NULL payload if flags
  bit 0 is set. A command received while the previous IBI is still being
  raised is ignored and logged as an error.
- [0xFF, 0x00]: the next read returns the 8-byte status of the last IBI
  command [0x5A, 0xC3, seq, done, -ret, elapsed ms (LE16), -tx_ret], then
  the target board reloads its memory as after any read. tx_ret is the
  result of the second i3c_target_tx_write() of the last [0xFF, 0x03].
- [0xFF, 0x02] (handoff scenarios): the next read returns the 28-byte
  handoff report of the target board: the DEFTGTS it stored and the results
  of its last takeover (layout in common/ctrl_tgt.h).
- [0xFF, 0x03]: the target board loads 16 bytes ctrl_tgt_tx_byte(i) with
  i3c_target_tx_write() and calls it again with the inverted bytes. The next
  read returns the first 16 bytes.
- [0xFF, 0x04]: the next read returns [0x5A, 0x96, stops], stops being the
  number of stop_cb calls of the target board, modulo 256.

The target shell has i3ctgt state (counters), i3ctgt dump [off [len]] and
i3ctgt ibi <len> [type] (raise an IBI, payload of command 0).

Scenarios
---------

drivers.i3c.rh850.controller_target.target
  Target board, target only (BCR 0x06, static address 0x30). Build only.

drivers.i3c.rh850.controller_target.target.ibi_no_payload
  Target board with BCR 0x02: IBIs without payload. Build only.

drivers.i3c.rh850.controller_target.controller.setdasa
  Controller board. The bus init assigns DA 0x30 to the target board with
  SETDASA.

drivers.i3c.rh850.controller_target.controller.entdaa
  Controller board. The target board is declared without static address: the
  bus init runs ENTDAA, then SETNEWDA moves the target board to 0x32. Driver
  debug log enabled.

drivers.i3c.rh850.controller_target.controller.setdasa_ibi_no_payload
  Controller board as setdasa, with the target board running the
  ibi_no_payload scenario (fixture i3c_rh850_target_ibi_no_payload).

drivers.i3c.rh850.controller_target.target.handoff
  Target board (secondary controller, BCR 0x46, dual role). Build only.

drivers.i3c.rh850.controller_target.controller.handoff
drivers.i3c.rh850.controller_target.controller.handoff_entdaa
  Controller board built for the dual role, with the target board running the
  handoff scenario (fixture i3c_rh850_target_handoff). The target board gets
  its dynamic address by SETDASA, or by ENTDAA and SETNEWDA. The IBI suite is
  skipped, the handoff suite runs after the alignment suite.
  handoff_entdaa has no I3C debug log: the controller board logs in minimal
  mode, which prints from the interrupt handler, and in the target role it
  then misses the transfers of the target board (internal error, NACK).

drivers.i3c.rh850.controller_target.controller.handoff_default_identity
  Controller board as handoff, without bcr in its devicetree node, with the
  target board running the handoff scenario. The handoff suite is skipped, the
  handoff_refused suite runs.

drivers.i3c.rh850.controller_target.controller.no_ibi
  Controller board built for the dual role with CONFIG_I3C_USE_IBI=n, with the
  target board of the setdasa scenario. There is no IBI suite, the
  handoff_refused suite runs.

Both boards must be built with the same CONFIG_CTRL_TGT_IBI_PAYLOAD and
CONFIG_CTRL_TGT_HANDOFF.

Suites of the controller application, run in this order:

- i3c_ctrl_tgt_bus_init: descriptor (SA, DA, BCR, DCR, MRL, MWL),
  GETBCR, GETDCR, GETPID, GETMRL, GETMWL.
- i3c_ctrl_tgt_ccc: GETSTATUS, ENEC/DISEC direct and broadcast, RSTACT
  and GETCAPS return -ENOTSUP.
- i3c_ctrl_tgt_ibi: IBIs commanded by the controller board: payloads of 1 to
  16 bytes (none in the ibi_no_payload scenario), payloads of 17 and 32 bytes
  cut to 16 by the controller board, requests rejected by the target board,
  raise with IBIs disabled on either board (prints the result of the target
  board: -EIO or -ETIMEDOUT after 1 s), IBIs during private transfers, IBI
  after i3c_configure().
  test_payload runs before the first i3c_configure(). A raise that
  times out logs "IBI not completed" on the target board, which then restarts
  its RI3C; this error is expected in test_disabled only.
  test_stop_count_after_ibi: an IBI, then a write, a repeated START and a read.
  The STOP of the IBI does not lead to a stop_cb call at the repeated START.
- i3c_ctrl_tgt_xfer: writes of 1 to 256 bytes and read back, reads of 1
  to 256 bytes, write then read at once, write then read with a repeated
  START, read ended early by the target, transfers after the early end.
  test_write_restart_read: the write selects a new offset. The read after the
  repeated START is NACKed or returns the data of the new offset; the data of
  the old offset fails the test. The next read returns the data of the new
  offset.
  test_tx_write_twice: two i3c_target_tx_write() in a row on the target
  board. The second one returns -ENOSPC, the read returns the data of the first
  one, and i3c_target_tx_write() works again afterwards.
  test_tx_write_kept: data of i3c_target_tx_write(), then a private write, then
  a read of 1 to 16 of the 16 bytes and a read of the rest. No byte is lost;
  the next read returns the memory with the data of the write.
  test_tx_write_read_again: a read of a part of that data and at once a second
  read, after a STOP and after a repeated START. The second read returns the
  rest, or is NACKed while the target board loads the rest again; a later read
  then returns it. The test prints how often the second read is NACKed.
  test_broadcast_header: writes with and without I3C_MSG_NBCH, alone and after
  a STOP in the same i3c_transfer(). The data is checked; the broadcast header
  is only visible with a logic analyzer.
  test_write_merged: i3c_burst_write() and two write messages without STOP
  or RESTART reach the target board as one write (read back from the
  register address, num_xfer of each message). A register address and
  zephyr,concat-buf-size data bytes return -ENOTSUP and change nothing.
  test_stop_count: the stop_cb calls of the target board ([0xFF, 0x04]). A
  write and a read, each ended by STOP, add two calls; a write, a repeated
  START and a NACKed read add one, the repeated read another one. A write, a
  repeated START and a read of i3c_target_tx_write() data add one.
  test_scl_pp_min: i3c_configure() with 4 MHz and a push-pull high minimum of
  200 ns succeeds and transfers work; 12 MHz with 100 ns returns -EINVAL and
  keeps the configuration. The original one is restored. The high time is
  only visible with a logic analyzer.
  test_tcas: i3c_config_get() returns tcas-ps of the devicetree; the largest
  tCAS (1 us) is accepted and stored, 0 and values outside of 38.4 ns to 1 us
  return -EINVAL. The original configuration is restored.
  test_target_register_byte_only (dual role scenarios): i3c_target_register()
  with a byte callback but without the buffer callback of the same direction
  returns -ENOTSUP.
- i3c_ctrl_tgt_align: buffer alignment and lengths, in every scenario.
  Each read checks 4 canary bytes after the buffer and the bytes before an
  unaligned buffer.
  test_lengths: writes and reads of 1 to 33 bytes, aligned buffers.
  test_unaligned: buffers 1 to 3 bytes past a word boundary, 1 to 64
  bytes, and a write then read with a repeated START.
  test_target_offsets: reads of the whole memory from offsets 0xC0 to
  0xC3, 0x01 to 0x03 and 0xFD, twice each.
  test_long: an unaligned write and read, and an aligned read, of 65 bytes;
  GETBCR and transfers work after.
- i3c_ctrl_tgt_handoff (handoff scenarios only), in this order:
  test_1_deftgts: the target board (secondary controller) stored the
  DEFTGTS of the bus init (the controller board as active controller, the
  target board as the only target).
  test_2_cr_after_bus_init: the target board raises a controller role request
  after ENEC(CR); the controller board ACKs it and hands the role over by
  itself. The target board rebuilds its device list from the DEFTGTS, waits
  20 ms, enables the IBIs of the controller board (ENEC INTR and CR), writes
  16 bytes to it and reads 16 bytes from it. The controller board, now a
  target, waits for both transfers, raises a TIR that the target board
  receives (HAL clears MSDVAD.MDYADV of the main master when it gives the
  role), then raises CR until the target board ACKs it
  (the target board sends ENEC(CR) to the controller board after the
  takeover) and the target board hands the role back. The controller board
  checks the data it received, controller_handoff_cb and the report of the
  target board.
  test_3_after_handback: GETBCR of the target board reads 0x46 (its devicetree BCR),
  transfers to the target board and an IBI of the target board after
  i3c_ibi_enable().
  test_4_cr_after_handback: controller role request as in test 2.
  test_5_handoff_nacked: GETACCCR to 0x3A, where no device answers,
  returns -EIO and the controller board stays active controller. The driver
  enables the events of the target board again: its IBI is received and a
  controller role request as in test 2 works without a new i3c_ibi_enable().
  test_6_handoff_without_cr: the controller board hands the role to the
  target board without a request. The RI3C of the target board NACKs the
  GETACCCR (it did not raise CR), so the call returns -EIO, the controller
  board keeps the role and the target board stays target. Its IBI is received
  without a new i3c_ibi_enable(). It runs last, so that no round follows it.
- i3c_ctrl_tgt_handoff_refused (scenarios handoff_default_identity and no_ibi):
  i3c_device_controller_handoff() returns -EINVAL or -ENOTSUP before GETACCCR
  is sent, the controller board keeps the role; GETBCR, write and read work. With
  handoff_default_identity the IBI enabled before is received without a new
  i3c_ibi_enable().
- i3c_ctrl_tgt_attach (not in the handoff scenarios): devices attached and
  addresses assigned at run time. After each test that changed them, the
  devices attached by the test are detached and RSTDAA and ENTDAA give the
  target board its address and device table entry 0 again. The two ENTDAA
  tests run in the entdaa scenario only and are skipped otherwise.
  test_daa_fragmented: ENTDAA with device table entries 0 and 2 used by
  descriptors of devices that do not exist, and entry 1 free. The target board
  gets entry 1; GETBCR, write and read work.
  test_daa_reattach: broadcast RSTDAA, then the dynamic address of the
  attached descriptor of the target board is cleared without a detach. ENTDAA
  moves the descriptor to the entry it used (1) and releases entry 0; GETBCR,
  write and read work.
  test_i2c_attach: i3c_attach_i2c_device() of an I2C device with LVR index 2,
  FM, at 0x50, where no device answers. i3c_transfer(), GETBCR and
  i3c_do_daa() return -ENOTSUP until it is detached; GETBCR, write and read
  work afterwards.
  test_i2c_attach_ibi: the same device attached while the IBI of the target
  board is enabled. An IBI raised then is not received; after the detach IBIs
  work again, unless i3c_ibi_disable() was called in between. The attach sends
  a broadcast DISEC at an SCL of at most 400 kHz; the rate is only visible with
  a logic analyzer.

Known results of the handoff suite, measured on R-Car U5L boards, not yet on
RH850/U2C:

- The controller board logs "Did not receive DEFTGTS before Handoff" when it
  takes the role back: a primary controller never receives DEFTGTS and keeps
  its device list.
- The controller board boots as main master (MSDVAD set). Its RI3C NACKs a
  GETACCCR that it did not request with CR, so the target board never hands
  the role back on its own. The same holds for the target board as secondary
  controller (test 6).
- The controller role request of the target board is ACKed,
  although the Device Role of the target board in the DAT of the controller
  board is not 01b after the bus init.
- Workaround check (test 3): run the handoff scenario once with the target board
  built without the deviceCfgSet() call in i3c_rh850_target_role_enter()
  (temporary change, not committed). If the HAL clears SVDCT.TBCR, test 3
  fails with GETBCR 0x00 and the target board cannot raise the IBI.

Waveform checks (SCL timing, CCC order on the bus) need a logic analyzer
and are not part of the test. Legacy I2C transfers and the I2C SCL are
checked with a sensor by ../rh850_i2c_sensor.

Running
-------

Build and flash the target board, then reset it before the controller board:

  west build -p -b pb_rh850u2c_292pin/r7f702600afabb-c -d build_tgt \
    tests/drivers/i3c/rh850_controller_target/target
  west flash -d build_tgt

Run the controller board with twister, its hardware map entry listing the
fixture i3c_rh850_target (target board built from the default target
scenario) or i3c_rh850_target_ibi_no_payload (target board built from the
ibi_no_payload scenario):

  west twister --device-testing --hardware-map map.yaml \
    -T tests/drivers/i3c/rh850_controller_target/controller

When the other board is an R-Car MCU, build its application from the R-Car MCU
tree (tests/drivers/i3c/rcarmcu_controller_target, same scenario names and
Kconfig values).

The target board can keep running between scenarios: the bus init of the
controller board starts with RSTDAA. Without twister:

  west build -p -b pb_rh850u2c_292pin/r7f702600afabb-c -d build_ctrl \
    tests/drivers/i3c/rh850_controller_target/controller
  west flash -d build_ctrl

For the ENTDAA scenario add
-- -DEXTRA_DTC_OVERLAY_FILE=boards/entdaa.overlay -DCONFIG_I3C_LOG_LEVEL_DBG=y.
For the handoff, build the target board with
-- -DEXTRA_DTC_OVERLAY_FILE=boards/handoff.overlay -DCONFIG_I3C_DUAL_ROLE=y
-DCONFIG_CTRL_TGT_HANDOFF=y and the controller board with
-- -DCONFIG_I3C_DUAL_ROLE=y -DCONFIG_CTRL_TGT_HANDOFF=y. For handoff_entdaa
add only -DEXTRA_DTC_OVERLAY_FILE=boards/entdaa.overlay to the controller
board.
For the IBI without payload, build the controller board with
-- -DCONFIG_CTRL_TGT_IBI_PAYLOAD=n and the target board with
-- -DEXTRA_DTC_OVERLAY_FILE=boards/ibi_no_payload.overlay
-DCONFIG_CTRL_TGT_IBI_PAYLOAD=n.
The result is printed on the console of the controller board.
