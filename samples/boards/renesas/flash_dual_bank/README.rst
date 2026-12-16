.. zephyr:code-sample:: renesas-ra-flash-dual-bank
   :name: Renesas RA flash dual bank
   :relevant-api: flash_interface mcuboot_api

   Update the inactive code flash bank while the application runs, swap the banks and boot the
   new image validated by MCUboot.

Overview
********

In dual bank mode the code flash of the Renesas RA Flash-HP MCUs is split in two banks. A new image
can be written to one bank while the application runs from the other one, and a bank swap makes the
MCU boot from the other bank after the next reset.

This sample uses MCUboot in **Direct XIP** mode (the scheme of the FSP application note
R11AN0570):

* Both banks have the same layout, ``[ MCUboot | image ]``, and MCUboot is installed in both.
* The application is always linked for ``slot0_partition`` (lower address window). Updates are
  uploaded to ``slot1_partition`` (upper address window), the bank that is not running.
* After a reset MCUboot validates (hash, signature) both slots and boots the valid image with the
  highest version. If it is in ``slot1_partition``, a ``boot_image_jump_hook()``
  (:file:`mcuboot_hook/ra_dual_bank_hook.c`) swaps the banks with the
  ``FLASH_EX_OP_RA_BANK_SWAP`` flash extended operation and resets the MCU. The new image is then
  mapped to ``slot0_partition`` and booted.
* The next update goes to the other bank, so updates alternate between the two banks.

Each image blinks a different LED, so the running image can be identified without the console.

Supported boards and flash layout
*********************************

Both banks have the same layout: ``boot_partition`` (``boot_bank1_partition`` in the second bank)
of 64 KB followed by the image partition. The banks are at the start of the code flash (lower
window, ``slot0_partition``) and at the start of the code flash + ``0x00200000`` (upper window,
``slot1_partition``).

================================================ ============ ========= ============== =====
Board                                            Lower window Bank      Image          LEDs
================================================ ============ ========= ============== =====
``ek_ra4l1``, ``ek_ra4c1``                       0x00000000   256 KB    192 KB         3
``ek_ra6m4``                                     0x00000000   512 KB    448 KB         3
``fpb_ra6e1``                                    0x00000000   512 KB    448 KB         2
``ek_ra6m5``                                     0x00000000   1 MB      960 KB         3
``fpb_ra8e1``                                    0x02000000   512 KB    448 KB         2
``ek_ra8m1``, ``ek_ra8d1``                       0x02000000   992 KB    928 KB         3
``mck_ra8t1``                                    0x02000000   992 KB    928 KB         4
================================================ ============ ========= ============== =====

On the RA8 products with 2 MB code flash the last 32 KB of each bank are not available in dual
bank mode. Only the LEDs LED1 to LED3 are used. The snippet also supports ``aik_ra8d1`` and
``cpkcor_ra8d1b``, but the sample does not, because these boards do not have the LED1 to LED3 of
the sample.

Requirements
************

* The ``renesas-ra-dual-bank`` snippet, which enables
  :kconfig:option:`CONFIG_FLASH_RENESAS_RA_HP_DUAL_BANK` and the partitions above. It is applied to
  the application and to MCUboot.
* ``hal_renesas`` that selects the ``DUALSEL`` option-setting according to
  :kconfig:option:`CONFIG_FLASH_RENESAS_RA_HP_DUAL_BANK`.
* The :program:`mcumgr` command line tool on the host. It is built with Go
  (``go install github.com/apache/mynewt-mcumgr-cli/mcumgr@latest``, the executable is installed
  in ``$GOPATH/bin``, ``%USERPROFILE%\go\bin`` on Windows, which must be in ``PATH``).
* A tool that programs the option-setting memory from a hex file (Renesas Flash Programmer,
  J-Flash, ``west flash`` with the J-Link runner).

Building
********

Build with sysbuild and the snippet (MCUboot gets the same snippet automatically). Use a separate
build directory for each image. The version of an image is
:kconfig:option:`CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION` (the highest version is booted) and the LED
it blinks is :kconfig:option:`CONFIG_SAMPLE_DUAL_BANK_LED_ID` (1 to 3, LED1 to LED3 of the board, 1 to 2 on the boards with two LEDs):

===== ============= ================= ===============
Image Version       LED               ``LED_ID``
===== ============= ================= ===============
v1    ``1.0.0+0``   LED1              1 (default)
v2    ``2.0.0+0``   LED2              2
v3    ``3.0.0+0``   LED3              3
===== ============= ================= ===============

Initial image (v1):

.. code-block:: console

   west build -p always -b ek_ra6m5 --sysbuild -S renesas-ra-dual-bank \
       samples/boards/renesas/flash_dual_bank -d build/v1

Update image (v2, blinks LED2):

.. code-block:: console

   west build -p always -b ek_ra6m5 --sysbuild -S renesas-ra-dual-bank \
       samples/boards/renesas/flash_dual_bank -d build/v2 -- \
       -Dflash_dual_bank_CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION=\"2.0.0+0\" \
       -Dflash_dual_bank_CONFIG_SAMPLE_DUAL_BANK_LED_ID=2

Build v3 the same way with version ``3.0.0+0`` and ``LED_ID`` 3. Use the name of your board for ``-b``.

.. note::
   The ``-Dflash_dual_bank_`` prefix passes the option to the application image of the sysbuild
   project. The file to upload is :file:`build/<vN>/flash_dual_bank/zephyr/zephyr.signed.bin`
   (the application only, a ``.bin`` file, not MCUboot).

The images are signed with the default MCUboot debug key, which is not secure. Use your own key for
real products (``SB_CONFIG_BOOT_SIGNATURE_KEY_FILE``), the same for all images.

Initial programming
*******************

A new MCU is in *linear mode*. The dual bank mode is selected by the ``DUALSEL`` option-setting,
which is part of the MCUboot image, and becomes active after the next reset. Program MCUboot, the
image and the MCUboot copy for the second bank **in one step, while the MCU is still in linear
mode**:

1. If the board was already used in dual bank mode, erase the whole MCU including the
   option-setting memory (Renesas Flash Programmer *Erase*, or ``J-Flash Lite``, see R11AN0570
   section 6.3).
2. Create the combined hex file from the v1 build:

   .. code-block:: console

      python3 samples/boards/renesas/flash_dual_bank/scripts/ra_dual_bank_provision.py \
          --board ek_ra6m5 --build-dir build/v1 -o build/v1/dual_bank_initial.hex

   It contains MCUboot with the option-settings, the signed v1 image and a copy of MCUboot for the
   second bank. In linear mode that bank starts at half of the code flash capacity from the start
   of the code flash: ``+0x00040000`` (512 KB code flash), ``+0x00080000`` (1 MB) or
   ``+0x00100000`` (2 MB).

3. Program :file:`build/v1/dual_bank_initial.hex` and reset the board.

.. note::

   On some boards the first programming only switches the MCU to dual bank mode and the image is not
   written to bank 0. If v1 does not boot after the first programming, program the same file a
   second time.

Running
*******

Open the serial console (115200 8N1). LED1 blinks and the expected output is (based on the log
messages, not captured on hardware):

.. code-block:: console

   <inf> mcuboot: Starting Direct-XIP bootloader
   <inf> mcuboot: Primary slot: version=1.0.0+0
   <inf> mcuboot: Image 0 loaded from the primary slot
   Flash dual bank sample, image version 1.0.0+0
   Code flash mode: dual bank, BANKSEL.BANKSWP: 0x7
   Blinking LED1
   uart:~$

Shell commands:

``dualbank info``
   Prints the image version, the code flash mode, ``BANKSEL.BANKSWP`` and whether the other bank
   holds an image.

``dualbank swap [force]``
   Swaps the banks and reboots. Refuses if the other bank has no image unless ``force`` is given.

Updating
********

Upload the image with MCUmgr over the shell UART, to the bank that is not running, while the
application keeps running. Close other programs that use the serial port first:

.. code-block:: console

   mcumgr --conntype serial --connstring "dev=/dev/ttyACM0,baud=115200" \
       image upload build/v2/flash_dual_bank/zephyr/zephyr.signed.bin
   mcumgr --conntype serial --connstring "dev=/dev/ttyACM0,baud=115200" reset

The serial port is ``/dev/ttyACM0`` on Linux (check with ``ls /dev/ttyACM*``). On Windows use the
``COM`` port of the board (see *Ports (COM & LPT)* in the Device Manager). Use ``^`` as the line
continuation in ``cmd.exe`` (a backtick in PowerShell), or write the command on one line:

.. code-block:: doscon

   mcumgr --conntype serial --connstring "dev=COM3,baud=115200" ^
       image upload build\v2\flash_dual_bank\zephyr\zephyr.signed.bin
   mcumgr --conntype serial --connstring "dev=COM3,baud=115200" reset

Check the connection first with ``mcumgr --conntype serial --connstring "dev=COM3,baud=115200"
image list``. On Windows a COM port number above 9 may need to be written as ``dev=\\.\COM10``
(not verified).

After the reset MCUboot swaps the banks and resets again, and v2 runs (**LED2** blinks):

.. code-block:: console

   <inf> mcuboot: Primary slot: version=1.0.0+0
   <inf> mcuboot: Secondary slot: version=2.0.0+0
   <inf> mcuboot: Image 0 loaded from the secondary slot
   <inf> mcuboot: Image in the secondary slot, swapping the code flash banks
   <inf> mcuboot: Primary slot: version=2.0.0+0
   <inf> mcuboot: Image 0 loaded from the primary slot
   Flash dual bank sample, image version 2.0.0+0
   Code flash mode: dual bank, BANKSEL.BANKSWP: 0x0
   Blinking LED2

Upload v3 and reset to swap back to the first bank: **LED1** blinks and ``BANKSWP`` is ``0x7``
again. The blinking LED is LED1, LED2, LED1, ... for v1, v2, v3.

Behavior
********

======================================================= ==================================
Situation after the reset                               Result
======================================================= ==================================
Valid image with a higher version in ``slot1``          Banks swapped, image booted
Image in ``slot1`` corrupted or signed with another key Erased by MCUboot, ``slot0`` boots
Image in ``slot1`` with a lower or equal version        Not selected, ``slot0`` keeps booting
``slot0`` invalid, previous version valid in ``slot1``  Banks swapped, previous image boots
Both images invalid                                     ``Unable to find bootable image``,
                                                        the MCU stops
======================================================= ==================================

Limitations of the Direct XIP mode:

* No revert: a valid image that does not work is not detected.
* No downgrade prevention: the highest version is booted.
* MCUboot is not updated by this scheme, both copies are programmed initially.
* The old image is erased by the next upload, so there is no fallback during an update.

Testing
*******

Twister only builds the sample (the v1 and v2 images for the supported boards):

.. code-block:: console

   west twister -T samples/boards/renesas/flash_dual_bank -p ek_ra6m5 -p ek_ra4l1 -p ek_ra8m1 --build-only

The behavior has to be checked on the boards, because the initial programming needs the combined
hex file. Suggested checks:

#. Initial programming: v1 boots, LED1 blinks, ``dualbank info`` shows dual bank mode.
#. Upload v2, then v3, and repeat at least 10 times: the LED alternates, ``BANKSWP`` toggles.
#. Upload an image with a modified byte, signed with another key, or with a lower version: the
   blinking LED does not change.
#. ``dualbank swap`` without an image in the other bank is refused.
#. Reset in the middle of an upload: the previous image keeps booting.

Recovery
********

If the board does not boot, erase the whole MCU (including the option-setting memory) to return to
linear mode and repeat the *Initial programming*.
