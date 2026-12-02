.. _pic_api:

Peripheral Interconnect Controller (PIC)
########################################

Overview
********

A Peripheral Interconnect Controller (PIC) is a hardware block that routes internal signals
between on-chip peripherals without involving the CPU or external pins. Typical uses are selecting
which timer event triggers an ADC conversion, selecting the input signals of a timer, or enabling
the signal paths used by a multi-phase PWM output.

The PIC is configured statically. There is no run-time API: an application does not call any
function to change the routing. Instead:

**Devicetree Integration**
  The routing is described by properties of the PIC node in the Devicetree. The properties, and
  the macros used to build their values, are defined by the binding of the PIC node.

**Boot-time Configuration**
  The driver reads the Devicetree properties at build time and applies the resulting configuration
  once during system initialization.

**Dependent Peripherals**
  A peripheral that relies on the routing, for example an ADC triggered by a timer, does not
  configure the PIC itself. It only needs the PIC to be enabled and initialized before it.

Devicetree Configuration
************************

A PIC controller is a node of its own in the Devicetree. The node is disabled by default, so a
board or an application enables it and sets the routing properties it needs.

Example of a PIC controller definition in a SoC Devicetree file:

.. code-block:: devicetree

   pic0: pic@40000000 {
       compatible = "vendor,soc-pic";
       reg = <0x40000000 0x400>;
       status = "disabled";
   };

Example of enabling and configuring the controller in a board or an application overlay:

.. code-block:: devicetree

   &pic0 {
       /* Routing properties are defined by the binding of the PIC node. */
       status = "okay";
   };

Refer to the binding of the PIC node for the list of supported properties, their possible values
and a complete example.

Basic Operation
***************

Since the configuration is applied during system initialization, using the PIC consists of the
following steps:

#. Enable the PIC node and set its routing properties in the Devicetree.
#. Enable the peripherals that use the routed signals.
#. Build the application. The PIC driver is enabled automatically when a PIC node is enabled in the
   Devicetree.

The configuration is checked at build time against the capabilities of the selected SoC. An
unsupported combination of routing properties is reported as a build error instead of failing at
run time.

Configuration Options
*********************

The PIC driver and its logging are enabled through Kconfig, with the symbols provided by the SoC
that implements the controller. Related configuration options are listed in the Kconfig
documentation of that SoC.
