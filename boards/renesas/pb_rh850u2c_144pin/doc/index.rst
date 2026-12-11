.. zephyr:board:: pb_rh850u2c_144pin

Overview
********

This RH850/U2C is a 32-bit single-chip microcontroller with multiple CPU cores, Code Flash, Data Flash,
RAM modules, DMA controllers, A/D converters, timer units and many communication interfaces that
are used in the automotive applications. This microcontroller conforms to the Automotive Safety
Integrity Level (ASIL) that is highly demanded in the recent automotive field (ASIL D level).

The key features of the RH850/U2C are as follows:

**RH850 multi-core CPU**

- This microcontroller contains multiple RH850G4KH cores that support RISC-type instruction sets
  and have significantly improved the instruction execution speed with basic instructions (one
  clock cycle per instruction) and the optimized 10-stage pipeline configurations. Furthermore, this
  product also supports multiplication instructions using a 32-bit hardware multiplier, saturated
  product-sum operation instructions, and bit manipulation instructions as instructions best suited
  for various fields. In addition, this product also support CPU virtualization function.
  Two-byte basic instructions and high-level language instructions improve object code efficiency
  for the C compiler and reduce the program size. Furthermore, this product is suited for advanced
  real-time control applications by offering a high-speed response time including the processing
  time of the on-chip interrupt controller.

**On-Chip Code Flash and Data Flash**

- This microcontroller has high-speed Code Flash from which CPU can fetch the instructions and
  the constant data. Code Flash with a capacity of up to 24MB can be reprogrammed when the chip
  is implemented in the application system.
  This chip also has Data Flash capable of EEPROM emulation with a capacity of up to 512 KB
  and up to 160 KB exclusively for ICUMHB.

**Rich peripheral functionality**

- This microcontroller supports common communication interfaces such as SPI as well as
  automotive-oriented communication interfaces such as Ethernet, RHSIF, FlexRay, CAN-FD,
  LIN, SENT and PSI5. As internal peripheral modules, this microcontroller incorporates A/D
  Converter, System Timer, Generic Timer Module, and a dedicated Peripheral Interconnection
  module which connects the functionalities of these peripherals.

**Functional Safety support**

- This microcontroller includes several dedicated functionalities such as Dual-Core Lockstep
  configuration for CPU, the memory protection with ECC/EDC on data and the address feedback
  mechanism, the bus protection with ECC/EDC on data and address, the peripheral module
  protection, and clock monitors to support the functional safety standard (ISO26262) required in
  the automotive applications.

**Security support**

- This microcontroller supports various security features. The Intelligent Cryptographic Unit -
  Master (ICUMHB) has a dedicated secure CPU (RH850 G3K) and some secure peripherals such
  as AES engines, a public key cryptography coprocessor, an engine that supports a HASH
  function based on SHA and Random Number Generator (RNG). This microcontroller also
  realizes the HW-level domain separation between non-secure and secure domains. The internal
  resources such as Code and Data Flash can be assigned to either a non-secure or secure domain,
  and the secure domain is protected against non-secure accesses by the HW mechanism. This
  microcontroller also has the protection scheme for debug and test functionality.

Hardware
********
Detailed hardware features for the RH850/U2C MCU group can be found at `RH850 U2C Group User Manual Hardware`_

.. figure:: rh850u2c_144pin_block_diagram.webp
	:width: 442px
	:align: center
	:alt: RH850/U2C MCU group feature

	RH850/U2C Block diagram (Credit: Renesas Electronics Corporation)

Detailed hardware features for the RH850/U2C MCU can be found at `RH850 U2C 144pin User Manual Piggy Board`_

Supported Features
==================

.. zephyr:board-supported-hw::

Ethernet TSN (ETND)
===================

Ethernet is available on the ``r7f702606afafb-c``, ``r7f702606afafm-c``, ``r7f702614afafb-c``,
``r7f702614afafm-c``, ``r7f702616afafb-c`` and ``r7f702616afafm-c`` SoC variants. The
``r7f702615afafb-c`` and ``r7f702615afafm-c`` variants do not support Ethernet.

The Ethernet interface is selected at build time. By default, the board uses its 10BASE-T1S
Ethernet interface (ETNF). The SoC variants listed above also integrate an Ethernet TSN MAC
(ETND), which can be used instead with an external LAN8700 PHY module at MDIO address ``0x1f``.
To select ETND, add the board overlay
:zephyr_file:`boards/renesas/pb_rh850u2c_144pin/dts/etnd.overlay` to the build. It disables ETNF
and enables ETND, its MDIO controller and the PHY, so ETND becomes the only, and therefore
default, network interface:

.. code-block:: console

   west build -b pb_rh850u2c_144pin/<soc> samples/net/zperf -- \
      -DEXTRA_DTC_OVERLAY_FILE="etnd.overlay"

where ``<soc>`` is one of the SoC variants that support Ethernet.

Programming and Debugging
*************************

.. zephyr:board-supported-runners::

Applications for the ``pb_rh850u2c_144pin`` board target configuration can be built, flashed, and
debugged in the usual way. There are many supported soc in ``pb_rh850u2c_144pin`` board such as
``r7f702606afafb-c``, ``r7f702606afafm-c``, ``r7f702616afafm-c``, ``r7f702616afafb-c``, ``r7f702614afafm-c``,
``r7f702614afafb-c``, ``r7f702615afafb-c``, ``r7f702615afafm-c``.
. See :ref:`build_an_application` and :ref:`application_run` for more details on building and running.

**Note:** Currently, the pb_rh850u2c_144pin is built and programmed using the IAR for RH850 toolchain.
Please follow the steps below to program it onto the board:

  1. Download and install IAR toolchain:
     https://www.iar.com/embedded-development-tools/free-trials

  2. Set env variable:

   .. code-block:: console

      export ZEPHYR_TOOLCHAIN_VARIANT=iar
      export IAR_TOOLCHAIN_PATH=<Path/to/your/toolchain>/rh850

  3. Build the Blinky Sample for pb_rh850u2c_144pin

   .. code-block:: console

      cd ~/zephyrproject/zephyr
      west build -p always -b pb_rh850u2c_144pin/@socname samples/basic/blinky

Flashing
========

Program can be flashed to PB_RH850U2C_144PIN via 46-pin Aurora debug connector (e.g, for
using the Renesas standard emulator for RH850/U2C is the E2 emulator)

E2 emulator User's Manual at https://www.renesas.com/en/document/mat/e2-emulator-ie850a-additional-document-users-manual-notes-connection-rh850u2c-series?queryID=af55a2aaccb285dc5471452ce18f8651

Driver are available at https://www.renesas.com/en/document/uid/usb-driver-renesas-mcu-toolse2e2-liteie850ie850apg-fp5-v27700for-32-bit-version-windows-os?r=488796

To flash a program to the board:

1. Connect to E2 emulator via 46-pin Aurora debug connector to host PC

2. Make sure 46-pin Aurora debug connector is in default configuration as
described in `RH850 U2C 144pin User Manual Piggy Board`_

3. Execute west command

   .. code-block:: console

      west flash --runner rfp

.. note::

   ``board.cmake`` passes the default OCD ID (32 bytes of ``0xFF``) to the ``rfp`` runner with
   ``-auth id``. For a device with a different OCD ID, give it with ``--tool-opt``; it replaces
   the default:

   .. code-block:: console

      west flash --runner rfp --tool-opt="-auth id <OCD ID as 64 hex digits>"

Debugging
=========

You can use IAR Embedded Workbench for Renesas RH850 (`IAR Embedded Workbench Download`_) for a visual debug interface

Once downloaded and installed, open IarIdePm and configure the debug project
like so:

* Target Device: RH850 - R7F7026xx
* Driver: E2
* Power Supply: 5V
* Program File: <path/to/your/build/zephyr.elf>

**Note:** It's verified that we can debug OK on IAR Embedded Workbench for Renesas RH850 version 3.20.1 so please
use this or later version of IAR Embedded Workbench

References
**********
- `RH850 U2C Website`_
- `RH850 U2C MCU group Website`_

.. _RH850 U2C Website:
   https://www.renesas.com/en/products/rh850-u2c

.. _RH850 U2C MCU group Website:
   https://www.renesas.com/en/document/dst/rh850u2c-datasheet

.. _RH850 U2C Group User Manual Hardware:
   https://www.renesas.com/en/document/mah/rh850u2c-group-users-manual-hardware-rev100

.. _RH850 U2C 144pin User Manual Piggy Board:
   https://www.renesas.com/en/document/mat/rh850u2c-144-pin-piggyback-board-manual

.. _IAR Embedded Workbench Download:
   https://www.iar.com/embedded-development-tools/free-trials
