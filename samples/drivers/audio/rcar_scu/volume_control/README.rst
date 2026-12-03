.. zephyr:code-sample:: rcar-scu-volume-control
   :name: R-Car SCU volume control

   Adjust the R-Car SCU digital volume while a tone plays on the board.

Renesas R-Car SCU Volume Control Listening Test
###############################################

Overview
********

This application plays a stereo tone through the SCU and changes the CMD0 digital volume (DVC)
and mute while it plays.

The playback path is set up by the R-Car SSI driver. The ``renesas,scu`` and
``scu-names`` properties of ``ssi5`` in the board overlay route the TX stream through
SRC0 and CMD0 of SCU0 and Audio-DMACpp00. The application only writes the tone with
``i2s_buf_write()`` and calls ``rcar_scu_set_volume()`` and ``rcar_scu_set_mute()`` on CMD0.

.. code-block:: none

   tone (RAM, 48 kHz stereo, 24-bit in the lower 24 bits of 32-bit words, 1 kHz / 1.5 kHz)
     --Audio-DMAC ch0--> SCU0 SRC0 --> CMD0 (DVC)
     --Audio-DMACpp00--> SSIU05 --> SSI5 --> AK4619 DAC

Software does not verify PCM content or the analog output. Check the gain and mute changes by
listening or with external measurement equipment.

The sample has a second scenario, ``sample.drivers.audio.rcar_scu.volume_control.codec_keys``
(``CONFIG_SAMPLE_CODEC_KEYS=y``). It plays the tone right after boot, keeps CMD0 at 0 dB and
changes the volume and mute of the AK4619 codec with the shell keys. See `Codec keys`_.

Requirements
************

* R-Car X5H board (``rcar_ironhide_x5h/r8a78000/r52``) with the AK4619 codec and a speaker or
  headphones. Start with a low output level.
* The ``hal_renesas`` module with the R-Car SCU driver (``CONFIG_USE_RCARSOC_DRV_SCU``).

Building and running
********************

.. code-block:: console

   west build -b rcar_ironhide_x5h/r8a78000/r52 samples/drivers/audio/rcar_scu/volume_control

Sequence
********

After boot the tone plays and the gain steps through the values below, 3 seconds each:

.. list-table::
   :header-rows: 1

   * - Step
     - CMD0 gain
     - Mute
   * - reference
     - 0 dB
     - off
   * - minus_6dB
     - -6 dB
     - off
   * - plus_6dB
     - +6 dB
     - off
   * - mute
     - 0 dB
     - on
   * - unmute
     - 0 dB
     - off

Then ``LIVE_CONTROL_READY`` is printed and the shell command ``scu_live`` controls the gain
(range -6 dB to +6 dB, 6 dB per step):

.. code-block:: none

   scu_live up | down | mute | unmute | status | stop

``stop`` stops the playback. The gain values are the settings accepted by the SCU driver, not a
hardware readback.

Codec keys
**********

Build the second scenario with the shell options of the codec and of the SCU driver:

.. code-block:: console

   west build -b rcar_ironhide_x5h/r8a78000/r52 samples/drivers/audio/rcar_scu/volume_control -- \
       -DCONFIG_SAMPLE_CODEC_KEYS=y -DCONFIG_AUDIO_CODEC_SHELL=y \
       -DCONFIG_AUDIO_SCU_RENESAS_RCAR_SHELL=y

The tone plays right after boot. Wait for ``LIVE_CONTROL_READY``, then type a command and press
Enter:

.. list-table::
   :header-rows: 1

   * - Command
     - Action
   * - ``+`` or ``=``
     - Volume up 3 dB
   * - ``-``
     - Volume down 3 dB
   * - ``m``
     - Mute
   * - ``um``
     - Unmute
   * - ``s``
     - Stop the playback

The volume and mute are changed in the AK4619 codec and CMD0 stays at 0 dB. The result is judged by
listening.
