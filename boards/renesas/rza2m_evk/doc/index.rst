.. zephyr:board:: rza2m_evk

Overview
********

The RZ/A2M Evaluation Board Kit is a best evaluation board kit to evaluate RZ/A2M.

* On-board device: RZ/A2M (R7S921053VCBG: with DRP function, without encryption function, internal
  RAM 4MB) Evaluation of DRP (Dynamically Reconfigurable Processor) is possible.
* MIPI Camera Module (MIPI CSI) is bundled and image recognition processing etc. can be used with
  images input with MIPI camera.
* HyperMCP (Multi-chip package), in which HyperFlash and HyperRAM are installed in one package,
  is mounted. HyperFlash and HyperRAM can be evaluated.
* A Display Output Board is included and the graphic output is possible by connecting it to the
  external display.
* It is possible to evaluate 2ch Ethernet communication.
* Other peripheral functions such as SDHI and USB can also be evaluated.
* Allows for safe and secure connection to the AWS cloud.
  HyperFlash and HyperRAM are trademarks of Cypress Semiconductor Corporation of the U.S.

Hardware
********

The Renesas RZ/A2M MPU documentation can be found at `RZ/A2M Group Website`_

.. figure:: rza2m_block_diagram.webp
	:width: 600px
	:align: center
	:alt: RZ/A2M group feature

	RZ/A2M block diagram (Credit: Renesas Electronics Corporation)

Detailed hardware features for the board can be found at `RZ/A2M-EVK Website`_

Supported Features
==================

.. zephyr:board-supported-hw::

Programming and Debugging
*************************

.. zephyr:board-supported-runners::

Applications for the ``rza2m_evk`` board configuration can be
built and flashed in the usual way (see :ref:`build_an_application`
and :ref:`application_run` for more details).

Console
=======

The UART port is accessed by USB-Serial port (CN5).

Building & Flashing
===================

Here is an example for building and flashing the :zephyr:code-sample:`hello_world` application.

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: rza2m_evk
   :goals: build flash

Display
*******

The VDC6 driver supports parallel RGB output with RGB565 framebuffers and an RGB888
output bus. Native LVDS output is not supported.

The display sample and read/write test board overlays target an ER-TFT070-2 panel on
the RSK TFT application board. Connect CN15 on the RZ/A2M SUB board to CN32 on the
RSK TFT board and set SW6-6 and SW6-7 on the SUB board to ON. Follow the TFT board
application note for power and connector orientation.

The panel uses DE mode with HS and VS held high, an 800 x 480 active area and a
33 MHz pixel clock. P7_6 controls the active-high backlight enable. The board pinctrl
file defines the RGB, clock and DE pin state; each application overlay enables the
controller and provides the panel timing and backlight configuration. Applications
without these overlays leave VDC6 disabled.

Build the common display sample:

.. zephyr-app-commands::
   :zephyr-app: samples/drivers/display
   :board: rza2m_evk
   :gen-args: -DCONFIG_TEST=y
   :goals: build

The sample draws red, green and blue corner rectangles on a white background, with
a changing gray rectangle in the remaining corner. Test mode stops after 30 updates.

Build the common display read/write tests:

.. zephyr-app-commands::
   :zephyr-app: tests/drivers/display/display_read_write
   :board: rza2m_evk
   :goals: build

After loading and resetting the board, check the console for four passing tests,
three skipped format-specific tests and ``PROJECT EXECUTION SUCCESSFUL``.
Readback checks the active SRAM framebuffer;
it does not verify panel colors or electrical timing.

The driver reserves two non-cacheable framebuffers of 750 KiB each at 800 x 480.
The read/write test adds a 1500 KiB comparison buffer. Check the linker memory report
against the 3968 KiB internal SRAM budget; these allocations exclude application
stacks, heaps and other data. External DDR/SDRAM is not required.

CLUT1 black-and-white output
^^^^^^^^^^^^^^^^^^^^^^^^^^^

The same parallel RGB panel can display packed one-bit framebuffers through
the VDC6 GR0 CLUT1 hardware. Set ``pixel-format`` to
``PANEL_PIXEL_FORMAT_MONO01`` (zero is black, one is white) or
``PANEL_PIXEL_FORMAT_MONO10`` (zero is white, one is black). Include
``zephyr/dt-bindings/display/panel.h`` when using these constants in an overlay.
RGB565 remains the default. The format is selected at build time; changing it
through ``display_set_pixel_format()`` is not supported.

Build the common display sample with the extra CLUT1 overlay:

.. code-block:: console

   west build -p always -b rza2m_evk samples/drivers/display -d build-rza2m-clut1 -- \
     -DEXTRA_DTC_OVERLAY_FILE=boards/rza2m_evk_clut1.overlay

Use the same extra-overlay argument with
``tests/drivers/display/display_read_write`` to build the CLUT1 read/write tests.
The normal board overlay still supplies panel timing and wiring. Expect five
passing tests, two skipped indexed-only tests and
``PROJECT EXECUTION SUCCESSFUL`` on the board, then inspect the
sample on the panel for correct black/white polarity, left-to-right bit order and
partial updates. Readback alone does not verify physical scanout.

Buffers use horizontal, most-significant-bit-first pixels, with each caller row
rounded up to a whole byte from the descriptor pitch. Partial writes preserve
neighboring bits. At 800 x 480, the two scanout buffers occupy 120 KiB in total,
using 128-byte rows aligned to 32 bytes. The two opaque colors use GR0_AB10 and
GR0_AB11; this format does not use CLUT table RAM.

CLUT4 indexed output
^^^^^^^^^^^^^^^^^^^^

GR0 supports ``PANEL_PIXEL_FORMAT_I_4`` with a fixed 16-entry opaque palette.
Each byte stores two palette indices, with the left pixel in the high nibble.
Define the palette using a ``color-palette`` child with compatible
``zephyr,panel-color-palette`` and exactly 16 ARGB8888 colors, all with alpha 255.
Enable ``CONFIG_DISPLAY_COLOR_PALETTE`` and set
``CONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE`` to at least 16. The driver exposes these
colors through display capabilities. Format and palette are fixed at build time.

Build the existing color palette sample; its board overlay reuses the RGB panel setup:

.. code-block:: console

   west build -p always -b rza2m_evk samples/subsys/display/color_palette \
     -d build-rza2m-clut4

The panel should show 16 vertical bands, from the configured black entry through
red, green, blue and the remaining palette colors to white. Check color order
and left-to-right pixel order on the physical panel. The common
``samples/drivers/display`` application does not generate I_4 pixels.

Build the shared read/write tests with CLUT4:

.. code-block:: console

   west build -p always -b rza2m_evk tests/drivers/display/display_read_write \
     -d build-rza2m-clut4-rw -- \
     -DEXTRA_DTC_OVERLAY_FILE=boards/rza2m_evk_clut4.overlay \
     -DCONFIG_DISPLAY_COLOR_PALETTE=y -DCONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE=16

Expect five passing tests, two skipped format-specific tests and
``PROJECT EXECUTION SUCCESSFUL``. Readback verifies packed indices and neighboring
pixels; it does not verify palette lookup or physical scanout.

At 800 x 480, each scanout row is 416 bytes after 32-byte alignment. Two non-cacheable
buffers occupy 390 KiB. The palette sample adds a 187.5 KiB index buffer. These figures
exclude stacks, heaps and other data; inspect the linker memory report for the total.
Palette initialization writes the inactive hardware bank, performs the required CLUT
RAM dummy read and waits for register latch and actual bank status before allowing
unblanking. Runtime palette updates and indexed LVGL/2DG are not supported.

CLUT8 indexed output
^^^^^^^^^^^^^^^^^^^^

Set ``PANEL_PIXEL_FORMAT_I_8`` to use one palette index per byte through GR0 CLUT8.
The palette must contain exactly 256 opaque ARGB8888 entries. Enable
``CONFIG_DISPLAY_COLOR_PALETTE`` and set ``CONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE``
to at least 256. Format and palette remain fixed at build time.

Build the palette sample with the CLUT8 extra overlay and palette capacity:

.. code-block:: console

   west build -p always -b rza2m_evk samples/subsys/display/color_palette \
     -d build-rza2m-clut8 -- \
     -DEXTRA_DTC_OVERLAY_FILE=boards/rza2m_evk_clut8.overlay \
     -DCONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE=256

The overlay defines 256 distinct opaque RGB332 colors. Expect 256 static vertical
bands and console messages reporting pixel format 131072 and 256 active entries.
Compare colors and byte order on the panel. The default sample configuration
continues to use CLUT4; no CLUT8 support is provided by the common display sample.

Build the shared CLUT8 read/write tests:

.. code-block:: console

   west build -p always -b rza2m_evk tests/drivers/display/display_read_write \
     -d build-rza2m-clut8-rw -- \
     -DEXTRA_DTC_OVERLAY_FILE=boards/rza2m_evk_clut8.overlay \
     -DCONFIG_DISPLAY_COLOR_PALETTE=y -DCONFIG_DISPLAY_COLOR_PALETTE_MAX_SIZE=256

Expect five passing tests, two skipped format-specific tests and
``PROJECT EXECUTION SUCCESSFUL``. The indexed-byte test checks indices through 255,
odd coordinates and pitch, neighboring pixels and destination padding.

At 800 x 480, the scanout stride is 800 bytes and two non-cacheable framebuffers
occupy 750 KiB. The palette sample adds a 375 KiB index buffer. The capabilities
palette field occupies 1024 bytes, so the sample keeps it outside the main stack.
These figures exclude other data, stacks and heaps; inspect the linker memory report
against the 3968 KiB internal SRAM budget. CLUT8 reuses the mapped CLUT RAM and
bank initialization/completion mechanism of CLUT4.

See the `RSK TFT application board application note`_ for the panel board details.

References
**********

.. target-notes::

.. _RZ/A2M Group Website:
   https://www.renesas.com/us/en/products/microcontrollers-microprocessors/rz-mpus/rza2m-image-processing-rtos-mpu-drp-and-4mb-chip-ram

.. _RZ/A2M-EVK Website:
   https://www.renesas.com/en/products/microcontrollers-microprocessors/rz-mpus/rza2m-evkit-rza2m-evaluation-kit

.. _RSK TFT application board application note:
   https://www.renesas.com/us/en/document/apn/rskrza1h-rsk-tft-application-board-application-note
