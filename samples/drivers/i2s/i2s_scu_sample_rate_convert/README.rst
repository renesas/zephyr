.. zephyr:code-sample:: i2s_scu_sample_rate_convert
   :name: I2S sample rate conversion through the SCU on R-Car X5H
   :relevant-api: i2s_interface

   Convert the sample rate of the TX and RX streams with the SCU, through the I2S API.

Overview
********

The R-Car SSI driver routes both directions of ``ssi5`` through SRC0 of SCU0. The I2S bus (SSI5
and the AK4619) runs at 48 kHz, the data in memory runs at the rate given by the
``renesas,scu-tx-memory-rate-hz`` and ``renesas,scu-rx-memory-rate-hz`` properties of ``ssi5``
in the board overlay (12 kHz by default). The application uses only the I2S API and the codec
API; it does not call the SCU driver.

TX::

   RAM (12 kHz) -> Audio-DMAC -> SRC0 -> CMD0 -> Audio-DMACpp00 -> SSI5 (48 kHz) -> AK4619 DAC

RX::

   AK4619 ADC -> SSI5 (48 kHz) -> Audio-DMACpp00 -> SRC0 -> Audio-DMAC -> RAM (12 kHz)

At start the sample runs the TX test and the RX test once and prints a summary, then waits for
keys.

The samples are 16-bit in 16-bit slots by default (``CONFIG_SAMPLE_WORD_SIZE_16``).
``CONFIG_SAMPLE_WORD_SIZE_24`` selects 24-bit samples in 32-bit slots (64 x fs bit clock); in
memory a sample takes the lower 24 bits of a 32-bit word.

Checks
******

Rate check (automatic)
   The Audio-DMAC moves the data at the memory rate. The sample measures how many frames per
   second ``i2s_write()`` takes (TX) and ``i2s_read()`` gives (RX), and compares the result with
   the memory rate (``CONFIG_RATE_TOLERANCE_PPM``, 0.5 % by default). Without conversion the
   SSI rate (48 kHz) would be measured. Output lines: ``TX_TONE_RATE``, ``RX_RECORD_RATE``,
   ``PLAYBACK_RATE`` and ``SUMMARY``.

Tone check (listening, ``t``)
   A 1 kHz tone is made at the TX memory rate. It must be heard at 1 kHz on the headphone
   output. A wrong conversion changes the pitch (4 kHz if the 12 kHz data were sent at 48 kHz).

Record check (``r`` and ``p``)
   Feed a reference tone (for example 1 kHz from a tone generator) to the codec input and press
   ``r``. ``RECORD_TONE`` prints the frequency estimated from the recording at the RX memory
   rate; it must match the reference tone. ``p`` plays the recording through the TX path. With
   the same TX and RX memory rates, pitch and speed must be the same as the original.

Keys: ``t`` TX tone test, ``r`` RX record test, ``p`` play the recording, ``u`` and ``j`` ADC
gain +6 dB and -6 dB, ``s`` summary, ``e`` exit.

Other rates
***********

When the memory rate differs from the I2S frame rate, the SRC uses the
``scu-timing`` clock selected for the SSI node in devicetree. A memory
rate is usable only if the actual rate of that clock can be divided
exactly by a supported SRC timing divider to produce the requested rate.
The selected rates must also satisfy the SRC conversion-ratio limits.

Requirements
************

* R-Car X5H board (``rcar_ironhide_x5h/r8a78000/r52``) with the AK4619 codec.
* The ``hal_renesas`` module with the R-Car SCU driver (``CONFIG_USE_RCARSOC_DRV_SCU``).

Building
********

.. code-block:: console

   west build -b rcar_ironhide_x5h/r8a78000/r52 samples/drivers/i2s/i2s_scu_sample_rate_convert

   west build -b rcar_ironhide_x5h/r8a78000/r52 samples/drivers/i2s/i2s_scu_sample_rate_convert \
      -- -DEXTRA_DTC_OVERLAY_FILE=tx32k_rx16k.overlay

   west build -b rcar_ironhide_x5h/r8a78000/r52 samples/drivers/i2s/i2s_scu_sample_rate_convert \
      -- -DCONFIG_SAMPLE_WORD_SIZE_24=y

Run the TX and RX rate checks on the target board as described above.
