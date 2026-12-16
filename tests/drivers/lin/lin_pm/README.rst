LIN device power management tests
#################################

Run this suite on a supported RH850 U2A, U2B, or U2C prototype board. Board overlays select LIN1 as
commander and LIN2 as responder by default. The U2A 144-pin board uses LIN2
and LIN3, and the U2A 156-pin board uses LIN3 and LIN4, respectively. Connect
both channels through external LIN transceivers on the same bus, with the
appropriate pull-up and common ground.

The suite covers suspend/resume before the first start, after stop, and while
the commander is idle. It checks busy transfers and responder listening,
API behavior while suspended, timeout and checksum errors, wakeup transmission,
100 suspend/resume cycles, and configuration retention.

The default build enables device PM. Add ``runtime_pm.conf`` to test the
reference held by the driver from ``lin_start()`` to ``lin_stop()`` and the
additional application get/put pair. The runtime tests also enable runtime PM
after start and disable/re-enable it while the commander is idle. They check
reference reacquisition for control calls and transfers, including when the
application already holds a reference.

Twister covers separate and common interrupts with device, system, and runtime
PM. From the Zephyr directory, build U2C runtime PM with common interrupts::

  west build -b pb_rh850u2c_292pin/r7f702600afabb-c tests/drivers/lin/lin_pm -- \
    "-DEXTRA_CONF_FILE=runtime_pm.conf" "-DEXTRA_DTC_OVERLAY_FILE=common_irq.overlay"

Use ``system_pm.conf`` in place of ``runtime_pm.conf`` to exercise
suspend-to-idle with the RH850 SoC power management support from the PIC PM
branch. The test skips system sleep on builds without SoC power management.
With system sleep enabled, it checks a PM entry notification and samples the
device state during sleep, then verifies communication.

Flash the firmware and inspect the ztest results on the board console.
