.. zephyr:code-sample:: renesas_rcar_ucie
   :name: Renesas R-Car UCIe

   Exchange data with a partner die over a UCIe link using HDMA.

Overview
********

This sample uses the UCIe channel ``ucie0`` in Root Complex mode to
exchange data with the partner die:

1. Wait for the link. The driver brings the link up during its
   initialization. When the link is down, the sample retries the bring-up.
2. Write 64 MiB of data to the receive area of the partner die with HDMA, then
   write a transfer-done message to the message area of the partner die.
3. Wait for the transfer-done message of the partner die and check the data
   it wrote to the local receive area.

The partner die runs the Endpoint side of the exchange, with the same memory
layout, data pattern and transfer-done message.

Requirements
************

The UCIe channel ``ucie0`` is connected to a partner die that runs the UCIe
Endpoint side of the exchange. Both dies use these DRAM areas, reserved by the
board overlay in ``boards/``:

* ``0x90000000``: transfer-done message received from the other die (64-byte
  area, the message to send is built at offset ``0x20``)
* ``0xB0000000``: data to send (64 MiB)
* ``0xB4000000``: data received from the other die (64 MiB)

Other software on each die, for example an OS on other CPU cores, must not
use these areas.

Without a partner die, the link stays down and the sample reports a failed
exchange.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/boards/renesas/ucie
   :board: <board>
   :goals: build
   :compact:

Start the partner die before or shortly after this die, so that the link
comes up within the retries of the sample.

Sample Output
=============

With a partner die:

.. code-block:: console

   UCIe link is up
   HDMA write done: 67108864 bytes
   Data received: 67108864 bytes
   Data exchange passed

Without a partner die:

.. code-block:: console

   Link-up retry 1: -116
   ...
   Link-up retry 10: -116
   UCIe link is down
   Data exchange failed
