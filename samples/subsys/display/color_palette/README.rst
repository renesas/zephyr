.. zephyr:code-sample:: color-palette
   :name: Color Palette Display
   :relevant-api: display_interface

   Display vertical color bands using indexed color palette.

Overview
********

This sample demonstrates the use of indexed color formats (I_4 and I_8) with
a color palette. The sample divides the display into vertical bands, with each
band filled using a different palette color index.

Indexed color formats use a lookup table (color palette) to map small index
values to full color values. This allows for significant memory savings when
the number of colors needed is limited. For example, the I_4 format uses only
4 bits per pixel (16 colors), compared to 32 bits for ARGB8888.

The sample:

* Reads the color palette from the display capabilities
* Counts the number of valid (non-null) palette entries
* Divides the display width evenly into vertical bands
* Fills each band with the corresponding palette color index
* Displays the result on screen

I_4 stores two indices per byte, high nibble first, with byte-rounded rows. I_8
stores one index per byte and supports up to 256 colors. The sample selects I_8
when the display Devicetree pixel format is I_8 and otherwise requests I_4.
Configure ``CONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE`` for the palette capacity.
The display width must be at least the number of active palette entries; the
sample rejects narrower displays rather than writing outside the image.

Testing
*******

The sample scenarios use a build-only harness. Run the sample on a supported
display to inspect the palette bands. The shared tests in
``tests/drivers/display/display_read_write`` verify framebuffer read/write
behavior; they do not verify this sample's rendering algorithm or physical colors.

Requirements
************

This sample requires a display that supports indexed color formats and has a
color palette defined in devicetree using the ``zephyr,panel-color-palette``
compatible.

Boards with integrated displays that support color palettes include:

- :zephyr:board:`inkplate_6color`

For simulation, the sample can also run on :zephyr:board:`native_sim <native_sim>`
with the SDL display driver configured for I_4 pixel format.

On :zephyr:board:`rza2m_evk`, select the :ref:`renesas_rsk_tft` shield for parallel
RGB output. The sample's board overlay selects I_4 and supplies an opaque
16-color palette. An extra overlay selects I_8 and a 256-color palette.
See the board documentation for CLUT8 build commands.

Building and Running
********************

Example building for :zephyr:board:`rza2m_evk`:

.. zephyr-app-commands::
   :zephyr-app: samples/subsys/display/color_palette
   :board: rza2m_evk
   :shield: renesas_rsk_tft
   :goals: build

Example building for :zephyr:board:`native_sim <native_sim>`:

.. zephyr-app-commands::
   :zephyr-app: samples/subsys/display/color_palette
   :board: native_sim/native/64
   :goals: build run

This will open an SDL window showing 16 vertical color bands, one for each
color in the palette (ranging from black through various colors to white).

Example building for :zephyr:board:`inkplate_6color`:

.. zephyr-app-commands::
   :zephyr-app: samples/subsys/display/color_palette
   :board: inkplate_6color/esp32/procpu
   :goals: build flash
