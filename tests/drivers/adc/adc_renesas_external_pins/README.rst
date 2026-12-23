Renesas ADC external multiplexer and trigger pins
#################################################

Overview
********

This test checks the optional pinctrl support for the MPX SEL outputs and the TRG inputs in
the Renesas ADCK and ADCJ drivers. It checks the ADC pins set by ``pinctrl-0``:

- SEL0 and SEL1: MPX outputs, driven by ``mpx-normal`` channels.
- TRG0: hardware trigger input of scan group 0.

.. list-table::
   :header-rows: 1

   * - Device
     - Board
     - ADC
     - Unit file

   * - U2A
     - ``pb_rh850u2a_516pin/r7f702300bebbc-c``
     - ADCJ0
     - ``boards/rh850_adcj0.dtsi``

   * - U2B
     - ``pb_rh850u2b_292pin/r7f70254xafabb-c``
     - ADCK0
     - ``boards/rh850_adck0.dtsi``

   * - U2B
     - ``pb_rh850u2b_468pin/r7f70254xafabg-c``
     - ADCK0
     - ``boards/rh850_adck0.dtsi``

   * - U2C
     - ``pb_rh850u2c_292pin/r7f702600afabb-c``
     - ADCKA
     - ``boards/rh850_adcka.dtsi``

- ``boards/external_pins_common.dtsi``: ADC channels and settings shared by all boards.
- ``boards/<unit>.dtsi`` (unit file): labels the pinctrl groups of the ADC unit, sets the TRG0
  route. It may also disable board nodes that use the same pins.
- ``boards/<board>.overlay``: fixture wiring of the board, and the MPX pins added to the TRG0 state.

Test cases
**********

``test_multiplexer_select_follows_value``
   The scan has 4 channels:

   .. list-table::
      :header-rows: 1

      * - Virtual channel
        - Channel
        - ADC input
        - SEL1, SEL0
        - Expected

      * - 0
        - MPX, MPX value 1
        - SEL0 input
        - 0, 1
        - high

      * - 1
        - normal
        - SEL1 input
        - 0, 1
        - low

      * - 2
        - MPX, MPX value 2
        - SEL1 input
        - 1, 0
        - high

      * - 3
        - normal
        - SEL0 input
        - 1, 0
        - low

   SEL0 and SEL1 keep the MPX value of the last MPX channel. The test checks that each SEL line
   reads high once and low once. A stuck, swapped or shorted SEL line fails the test.

``test_hardware_trigger_waits_for_edge``
   Runs in the ``hardware_trigger`` scenario only. It starts a read with ``adc_read_async()`` and
   checks that the read does not complete within 100 ms. It then sends one pulse on the trigger
   GPIO and checks that the read completes.

Scenarios
*********

.. list-table::
   :header-rows: 1

   * - Scenario
     - ``pinctrl-0``
     - Trigger

   * - ``drivers.adc.renesas_external_pins.multiplexer``
     - MPX group (SEL0..2)
     - Software, scan group 1

   * - ``drivers.adc.renesas_external_pins.hardware_trigger``
     - TRG0 state: TRG0 group and MPX group (SEL0..2)
     - TRG0 starts scan group 0

The Renesas pinctrl driver applies only the first node in ``pinctrl-0``. Each board overlay
therefore adds the MPX pins to the TRG0 state as ``group2``.

Run ``multiplexer`` first, because it needs only the SEL wiring.

The route from TRG0 to scan group 0 is set as follows:

- U2A and U2B: PIC, with ``&pic0 adc-trigger-selection`` in ``hardware_trigger.overlay``.
- U2C: ``renesas,trigger-source = "external-pin"`` in ``boards/rh850_adcka.dtsi``.

On U2A, U2B and U2C, TRG0 also goes through the digital noise filter (DNF), and on U2C through
the FCLA edge detector. The TRG0 pinctrl groups of these boards enable
them with ``renesas,dnf-signals``, and on U2C with ``renesas,dnf-edge = "rising"``.

Fixture wiring
**************

Each board needs three wires, all on the same board:

- Two SEL wires: SEL0 and SEL1 each go to one ADC input, which reads the SEL level back.
- One trigger wire: a GPIO output goes to TRG0.

U2A (ADCJ0):

.. list-table::
   :header-rows: 1

   * - From
     - To

   * - P20_5, ADCJ0SEL0, CN16 B12
     - ADCJ0I4, AP0_4, CN14 A28

   * - P20_6, ADCJ0SEL1, CN16 A16
     - ADCJ0I5, AP0_5, CN14 A29

   * - P20_15, GPIO, CN16 B22
     - P20_8, ADCJ0TRG0, CN16 A17

U2B 292pin (ADCK0):

.. list-table::
   :header-rows: 1

   * - From
     - To

   * - P34_0, ADCK0SEL0, CN5 pin 12 (E6)
     - AN010, CN5 pin 38 (E19)

   * - P34_2, ADCK0SEL1, CN5 pin 8 (E4)
     - AN011, CN15 pin 2 (A1)

   * - P23_3, GPIO, CN14 pin 13 (D7)
     - P33_6, ADCK0TRG0, CN5 pin 1 (F1)

U2B 468pin (ADCK0):

.. list-table::
   :header-rows: 1

   * - From
     - To

   * - P34_0, ADCK0SEL0, CN5 pin 7 (H4)
     - AN010, CN13 pin 13 (D7)

   * - P34_2, ADCK0SEL1, CN14 pin 7 (K4)
     - AN011, CN13 pin 16 (C8)

   * - P23_3, GPIO, CN14 pin 19 (K10)
     - P33_6, ADCK0TRG0, CN16 pin 9 (F5)

U2C (ADCKA):

.. list-table::
   :header-rows: 1

   * - From
     - To

   * - P02_0, ADCKASEL0, CN14 pin 42
     - ADCKAI4, AP0_4, CN15 pin 7

   * - P02_1, ADCKASEL1, CN14 pin 35
     - ADCKAI5, AP0_5, CN15 pin 8

   * - P06_4, GPIO, CN15 pin 27
     - P06_5, ADCKATRG0, CN15 pin 31

Building and running
********************

U2A (ADCJ0):

.. code-block:: powershell

   west build -p always -b "pb_rh850u2a_516pin/r7f702300bebbc-c" -d build_all/U2A_multiplexer tests/drivers/adc/adc_renesas_external_pins -T drivers.adc.renesas_external_pins.multiplexer
   west build -p always -b "pb_rh850u2a_516pin/r7f702300bebbc-c" -d build_all/U2A_hardware_trigger tests/drivers/adc/adc_renesas_external_pins -T drivers.adc.renesas_external_pins.hardware_trigger

U2B 292pin (ADCK0):

.. code-block:: powershell

   west build -p always -b "pb_rh850u2b_292pin/r7f70254xafabb-c" -d build_all/U2B_292pin_multiplexer tests/drivers/adc/adc_renesas_external_pins -T drivers.adc.renesas_external_pins.multiplexer
   west build -p always -b "pb_rh850u2b_292pin/r7f70254xafabb-c" -d build_all/U2B_292pin_hardware_trigger tests/drivers/adc/adc_renesas_external_pins -T drivers.adc.renesas_external_pins.hardware_trigger

U2B 468pin (ADCK0):

.. code-block:: powershell

   west build -p always -b "pb_rh850u2b_468pin/r7f70254xafabg-c" -d build_all/U2B_multiplexer tests/drivers/adc/adc_renesas_external_pins -T drivers.adc.renesas_external_pins.multiplexer
   west build -p always -b "pb_rh850u2b_468pin/r7f70254xafabg-c" -d build_all/U2B_hardware_trigger tests/drivers/adc/adc_renesas_external_pins -T drivers.adc.renesas_external_pins.hardware_trigger

U2C (ADCKA):

.. code-block:: powershell

   west build -p always -b "pb_rh850u2c_292pin/r7f702600afabb-c" -d build_all/U2C_multiplexer tests/drivers/adc/adc_renesas_external_pins -T drivers.adc.renesas_external_pins.multiplexer
   west build -p always -b "pb_rh850u2c_292pin/r7f702600afabb-c" -d build_all/U2C_hardware_trigger tests/drivers/adc/adc_renesas_external_pins -T drivers.adc.renesas_external_pins.hardware_trigger

Flash a build with ``west flash -d <build directory>``.

Building with twister
=====================

Each command builds both scenarios of one board.

U2A (ADCJ0):

.. code-block:: powershell

   west twister --short-build-path -p pb_rh850u2a_516pin/r7f702300bebbc-c -T "tests/drivers/adc/adc_renesas_external_pins" -s drivers.adc.renesas_external_pins.multiplexer -s drivers.adc.renesas_external_pins.hardware_trigger --fixture adc_renesas_external_pins --build-only -O twister-out-u2a

U2B 292pin (ADCK0):

.. code-block:: powershell

   west twister --short-build-path -p pb_rh850u2b_292pin/r7f70254xafabb-c -T "tests/drivers/adc/adc_renesas_external_pins" -s drivers.adc.renesas_external_pins.multiplexer -s drivers.adc.renesas_external_pins.hardware_trigger --fixture adc_renesas_external_pins --build-only -O twister-out-u2b-292

U2B 468pin (ADCK0):

.. code-block:: powershell

   west twister --short-build-path -p pb_rh850u2b_468pin/r7f70254xafabg-c -T "tests/drivers/adc/adc_renesas_external_pins" -s drivers.adc.renesas_external_pins.multiplexer -s drivers.adc.renesas_external_pins.hardware_trigger --fixture adc_renesas_external_pins --build-only -O twister-out-u2b-468

U2C (ADCKA):

.. code-block:: powershell

   west twister --short-build-path -p pb_rh850u2c_292pin/r7f702600afabb-c -T "tests/drivers/adc/adc_renesas_external_pins" -s drivers.adc.renesas_external_pins.multiplexer -s drivers.adc.renesas_external_pins.hardware_trigger --fixture adc_renesas_external_pins --build-only -O twister-out-u2c
