.. SPDX-License-Identifier: Apache-2.0

Renesas R-Car SCU Driver Test
#############################

Overview
********

This test suite exercises the Renesas R-Car Sampling Rate Converter Unit (SCU) Zephyr driver
(``renesas,rcar-scu``) through its public API and reads the SCU and Audio-DMACpp registers back to
check the programmed values.

The suite covers:

* Device readiness.
* Argument checking of every API function (IDs, resource masks, volume and gain range and step,
  event masks).
* SRC parameter checks: channel count per SRC instance, bit width, sampling rate, synchronous-mode
  rules and undividable ``ssi_ws`` timing.
* SRC register programming: BUSIF, DALIGN, MODE, SRCCR fixed bits, ADINR, IFSVR
  (FSI = 2^22 x Fin / Fout), IFSCR, BSISR, timing select, and release of SRCIR and the SRC_DVC DVUIR
  initialization.
* CMD register programming: ROUTE_SELECT (all routes), CTU, MIX and DVC initialization, VRCTR when
  the volume ramp is enabled.
* DVC volume conversion (-120 dB, -6 dB, 0 dB, +18 dB) and zero-cross mute.
* MIX gain programming.
* Prepare and reset state handling, including CMD routes that use only one input.
* SRC start and stop rules with and without a CMD route (SRC0, SRC7, SRC9), and rejection of a
  synchronous ``sync_out`` SRC that is routed through a CMD.
* Audio-DMACpp channel configuration (SRC0 out -> SSI5), request selector validation, alignment and
  duplicate detection, the slot to Audio-DMACpp instance mapping and the slots that are not
  available. Channels are never enabled.
* Error clearing, and the programming of the interrupt enable registers for the error events
  (``INT_ENABLE0/1``, ``SYSTEM_INT_ENABLE``) and for the DVC events (``DVIER`` of every SRC and CMD).

No audio stream is required. SRC instances are started without Audio-DMACpp, and Audio-DMACpp
channels are configured with ``DE = 0`` only, so no bus transfer is issued.

Requirements
************

The test uses the devicetree alias ``test-scu``. The board overlay in ``boards/`` points it to
``scu0`` and enables the SCU, ``audio_dmacpp00`` and ``audio_dmacpp10``. The SCU driver does not
depend on the SSI or the DMA driver, so no I2S node is needed.

Building and Running
********************

.. code-block:: console

   west build -p always -b rcar_ironhide_x5h/r8a78000/r52 \
     tests/drivers/audio/rcar_scu/unit
   west flash

or with Twister:

.. code-block:: console

   west twister -p rcar_ironhide_x5h/r8a78000/r52 \
     -T tests/drivers/audio/rcar_scu/unit

Twister has one scenario: ``drivers.audio.rcar_scu.unit``.
