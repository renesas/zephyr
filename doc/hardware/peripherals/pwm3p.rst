.. _pwm3p_api:

Three-Phase PWM (PWM3P)
#######################

Overview
********

A three-phase Pulse Width Modulation (PWM) controller drives three pairs of complementary outputs,
one pair per phase (U, V and W). Each pair has a high-side and a low-side output that are never
active at the same time. The controller inserts a dead time between the switching of the two
outputs of a pair to avoid shoot-through. Typical uses are driving a three-phase inverter for motor
control or power conversion.

The PWM3P API provides a generic method to control such a device. In a PWM3P device, the three
phases are updated together as a single unit. Key features include:

**Shared Period and Dead Time**
  All three phases share one PWM period and one dead time, which are configured in counter cycles
  of the device.

**Independent Duty Cycles**
  Each phase has its own duty cycle. The three duty cycles are set together in a single call.

**Output Control**
  The six outputs (high and low side of each phase) are enabled and disabled together.

**Per-period Callback**
  An application can register a callback that runs once per PWM period, in interrupt context. It
  can be used as a control-loop tick, for example to synchronize an ADC sampling to the PWM cycle.
  Not every device supports it.

Devicetree Configuration
************************

A PWM3P controller is a node of its own in the Devicetree. The node is disabled by default, so a
board or an application enables it. The outputs are routed to pins with the standard pin control
properties.

Example of a PWM3P controller definition in a SoC Devicetree file:

.. code-block:: devicetree

   pwm3p0: pwm3p@40010000 {
       compatible = "vendor,soc-pwm3p";
       reg = <0x40010000 0x400>;
       interrupts = <4 1>;
       status = "disabled";
   };

Example of enabling the controller and routing its outputs in a board or an application overlay:

.. code-block:: devicetree

   &pwm3p0 {
       pinctrl-0 = <&pwm3p0_default>;
       pinctrl-names = "default";
       status = "okay";
   };

The initial period and dead time, and the other properties of the controller, are defined by the
binding of the PWM3P node. Refer to it for the list of supported properties and their values.

Basic Operation
***************

PWM3P operations are performed on the device structure of the PWM3P controller. The period and the
duty cycles are expressed in counter cycles of the device. The rate of the counter is returned by
``pwm3p_get_cycles_per_sec()``, which allows converting between cycles and time.

.. code-block:: c
   :caption: Set a 50% duty cycle on the three phases and enable the outputs

   const struct device *const pwm3p = DEVICE_DT_GET(DT_NODELABEL(pwm3p0));
   uint32_t period;
   int ret;

   if (!device_is_ready(pwm3p)) {
       return -ENODEV;
   }

   ret = pwm3p_get_period_cycles(pwm3p, &period);
   if (ret < 0) {
       return ret;
   }

   ret = pwm3p_set_duty_cycles(pwm3p, period / 2, period / 2, period / 2);
   if (ret < 0) {
       return ret;
   }

   ret = pwm3p_enable_output(pwm3p, true);
   if (ret < 0) {
       return ret;
   }

The main functions of the API are:

* ``pwm3p_set_period_cycles()`` and ``pwm3p_get_period_cycles()`` set and read the shared period.
* ``pwm3p_set_duty_cycles()`` sets the duty cycle of each of the three phases.
* ``pwm3p_enable_output()`` enables or disables all six outputs together.
* ``pwm3p_get_cycles_per_sec()`` returns the rate of the counter.
* ``pwm3p_reset()`` resets the counters of the device.
* ``pwm3p_set_callback()`` registers, or unregisters, the per-period callback.

An update of the period or of the duty cycles is not necessarily applied immediately. If a
previous update has not been applied yet, a function returns ``-EBUSY`` and the application can
retry after the next period.

Configuration Options
*********************

The PWM3P driver and its logging are enabled through Kconfig, with the symbols provided by the SoC
that implements the controller. Related configuration options are listed in the Kconfig
documentation of that SoC.
