.. zephyr:code-sample:: error-controller
   :name: Error controller
   :relevant-api: error_controller_interface

   Inject a software error and handle it in an error controller callback.

Overview
********

This sample demonstrates the error controller API on one error source:

#. Register a callback for the source with :c:func:`error_controller_manage_callback`.
#. Configure the reaction of the source with :c:func:`error_controller_configure` and enable its
   detection with :c:func:`error_controller_source_enable`.
#. Inject a software error with :c:func:`error_controller_trigger_software_error`.
#. In the callback, read the source status with :c:func:`error_controller_status_get`. The driver
   clears the status after the callback returns.
#. Disable the source, restore its reaction and unregister the callback.

The callback may run in interrupt context, so it only reads the source status and signals the
main thread, which prints the result.

Requirements
************

The board needs an error controller that supports software error injection and the interrupt
reaction. The controller, the error source and its reaction are taken from the ``errctls``
property of the ``/zephyr,user`` node, set in a board overlay. The reaction must include
``ERROR_CONTROLLER_ACTION_INTERRUPT``:

.. code-block:: devicetree

   #include <zephyr/dt-bindings/error_controller/error_controller.h>
   #include <zephyr/dt-bindings/error_controller/renesas_rcar_ecm.h>

   / {
       zephyr,user {
           /* WWDT0 error output in reset mode */
           errctls = <&ecm RCAR_ECM_SOURCE(1, 25) ERROR_CONTROLLER_ACTION_INTERRUPT>;
       };
   };

Pick a source that no enabled driver uses: such a driver configures the same source and its
reaction would be overwritten.

Building and Running
********************

The sample provides an overlay for ``rcar_ironhide_x5h/r8a78000/r52``:

.. zephyr-app-commands::
   :zephyr-app: samples/drivers/error_controller
   :board: rcar_ironhide_x5h/r8a78000/r52
   :goals: build flash
   :compact:

To build for another board, add a ``boards/<board>.overlay`` file that sets ``errctls``.

Sample Output
*************

.. code-block:: none

   Error controller sample
   Injecting software error on source 57
   Error reported on source 57 (status active)
   Error controller sample done
