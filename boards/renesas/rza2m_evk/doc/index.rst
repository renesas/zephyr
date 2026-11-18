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
one skipped monochrome-only test and ``PROJECT EXECUTION SUCCESSFUL``.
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
passing tests and ``PROJECT EXECUTION SUCCESSFUL`` on the board, then inspect the
sample on the panel for correct black/white polarity, left-to-right bit order and
partial updates. Readback alone does not verify physical scanout.

Buffers use horizontal, most-significant-bit-first pixels, with each caller row
rounded up to a whole byte from the descriptor pitch. Partial writes preserve
neighboring bits. At 800 x 480, the two scanout buffers occupy 120 KiB in total,
using 128-byte rows aligned to 32 bytes. The two opaque colors use GR0_AB10 and
GR0_AB11; CLUT table RAM, arbitrary palettes and CLUT4/CLUT8 are not supported.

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
