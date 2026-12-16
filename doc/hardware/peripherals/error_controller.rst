.. _error_controller_api:

Error Controller
################

Overview
********

An error controller collects error signals from other hardware blocks, such as watchdogs or
memories, and reacts to them. Each error signal is called an error source and is identified by a
number that is specific to the controller.

When a source reports an error, the controller can perform one or more of these reactions:

* :c:macro:`ERROR_CONTROLLER_ACTION_INTERRUPT`: raise an interrupt and call the registered callback
* :c:macro:`ERROR_CONTROLLER_ACTION_RESET`: trigger a reset
* :c:macro:`ERROR_CONTROLLER_ACTION_EXTERNAL_SIGNAL`: assert an external error signal

Use :c:macro:`ERROR_CONTROLLER_ACTION_NONE` for no reaction. Not every controller supports every
reaction.

Devicetree Configuration
************************

Use the ``errctls`` property to select an error source and its reactions:

.. code-block:: devicetree

   #include <zephyr/dt-bindings/error_controller/error_controller.h>

   / {
       zephyr,user {
           errctls = <&errctl0 10 ERROR_CONTROLLER_ACTION_INTERRUPT>;
       };
   };

In this example, source 10 of the controller ``errctl0`` raises an interrupt.

The binding of the consumer node defines how its driver uses the action cell. Most drivers
configure these reactions as they are. A driver that selects the reaction at run time, such as a
watchdog driver that resets or calls a callback depending on its timeout flags, can treat them as
the reactions it may select from.

Basic Operation
***************

To get a callback when an error occurs:

#. Read the devicetree entry with :c:macro:`ERROR_CONTROLLER_DT_SPEC_GET`.
#. Register a callback with :c:func:`error_controller_manage_callback`.
#. Set the reactions with :c:func:`error_controller_configure`.
#. Start monitoring the source with :c:func:`error_controller_source_enable`.

The following example shows these steps. Return value checks are omitted for brevity:

.. code-block:: c

   static const struct error_controller_dt_spec errctl =
           ERROR_CONTROLLER_DT_SPEC_GET(DT_PATH(zephyr_user), errctls);
   static struct error_controller_callback errctl_cb;

   static void error_handler(const struct device *dev, struct error_controller_callback *cb)
   {
           /* Handle the error of cb->source */
   }

   void error_reporting_init(void)
   {
           struct error_controller_source_cfg cfg = {
                   .actions = errctl.actions,
           };

           if (!device_is_ready(errctl.dev)) {
                   return;
           }

           error_controller_init_callback(&errctl_cb, error_handler, errctl.source);
           error_controller_manage_callback(errctl.dev, &errctl_cb, true);
           error_controller_configure(errctl.dev, errctl.source, &cfg);
           error_controller_source_enable(errctl.dev, errctl.source, true);
   }

Keep the following in mind when writing a callback:

* It may run in interrupt context, so it must not block.
* Each source accepts only one callback.
* The driver clears the error status after the callback returns.
* If the error is still present after the callback returns, the callback is called again
  immediately. To avoid an interrupt storm, remove the cause of the error or disable the interrupt
  reaction of the source in the callback.

To check for errors without an interrupt, read the status with
:c:func:`error_controller_status_get` and clear it with :c:func:`error_controller_status_clear`.

To test the error handling, inject an error with
:c:func:`error_controller_trigger_software_error`. See the :zephyr:code-sample:`error-controller`
sample for a complete application.

Some operations are optional. The following functions return ``-ENOSYS`` if the driver does not
implement them:

* :c:func:`error_controller_manage_callback`
* :c:func:`error_controller_source_enable`
* :c:func:`error_controller_trigger_software_error`

Configuration Options
*********************

Related configuration options:

* :kconfig:option:`CONFIG_ERROR_CONTROLLER`
* :kconfig:option:`CONFIG_ERROR_CONTROLLER_INIT_PRIORITY`

API Reference
*************

.. doxygengroup:: error_controller_interface
