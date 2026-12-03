.. zephyr:code-sample:: rcar-scu-mixer-4-channels
   :name: R-Car SCU four-channel mixer

   Demonstrate four-channel mixing with the R-Car SCU.

Renesas R-Car SCU Mixer Listening Test (4 inputs)
#################################################

Overview
********

This application records four clips with the codec, lets the SCU mix them into one stereo clip
and plays the result, so that the mix can be confirmed by ear.

.. code-block:: none

   record  AK4619 ADC --> SSI5 --Audio-DMACpp00--> SRC0 --Audio-DMAC--> RAM  clip 1..4

   mix     RAM clip 1 --Audio-DMAC--> SRC1 --> CTU0 --+
           RAM clip 2 --Audio-DMAC--> SRC2 --> CTU1 --+--> MIX --> DVC (CMD1)
           RAM clip 3 --Audio-DMAC--> SRC3 --> CTU2 --+       --Audio-DMAC--> RAM mix
           RAM clip 4 --Audio-DMAC--> SRC4 --> CTU3 --+

   play    RAM --Audio-DMAC--> SRC0 --> CMD0 --Audio-DMACpp00--> SSI5 --> AK4619 DAC

The R-Car SSI driver records and plays through SRC0 and CMD0 (``renesas,scu`` and
``scu-names`` of ``ssi5``) and programs them when a stream starts. The mixer uses
SRC1 to SRC4 and CMD1 through the SCU API (``rcar_scu_src_configure()``,
``rcar_scu_cmd_configure()``, ``rcar_scu_start()``), so the two do not share an SCU resource.
The mixer is configured once before it starts, and not while it runs. The mix goes to the RAM
and is played by the I2S driver, because the I2S driver is the only code that programs the SSI
and the SSIU, and it programs the CMD0 of its own path when a stream starts.

Each input has the same attenuation (``CONFIG_MIX_ATTENUATION``, 96 steps of 0.125 dB is -12 dB)
so that four clips of the same level do not clip in the sum.

Console
*******

* ``r``: record the four clips of ``CONFIG_CLIP_SECONDS`` seconds. For each clip the sample says
  which sound to make (a drum beat, a piano, singing, a counting sound) and waits for Enter.
* ``1`` to ``4``: play one clip.
* ``m``: mix the four clips with the SCU and play the mix.
* ``e``: exit.

Requirements
************

* R-Car X5H board (``rcar_ironhide_x5h/r8a78000/r52``) with the AK4619 codec, a microphone or a
  line source on the input and a speaker or headphones on the output. Start with a low volume.
* The Renesas HAL with SCU support.

Building and running
********************

.. code-block:: console

   west build -b rcar_ironhide_x5h/r8a78000/r52 samples/drivers/audio/rcar_scu/scu_mixer_4_channels

Notes
*****

* The sample was only built. The SCU path with SRC1 to SRC4, the CTU pass mode, the MIX and the
  CMD output to the Audio-DMAC was not run on the board: if the mix is silent, noisy or one
  clip is missing, check the SCU status line printed after the mix (overflow and underflow
  masks) first.
* The Audio-DMAC requests are fixed in the source: SRCn input ``0x13 - 2 * n`` and CMD1 output
  ``0x92`` (DMAC DREQ mapping).
