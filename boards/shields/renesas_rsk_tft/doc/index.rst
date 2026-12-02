..
   SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
   SPDX-License-Identifier: Apache-2.0

.. _renesas_rsk_tft:

RSK TFT Application Board
#########################

The RSK TFT application board connects an ER-TFT070-2 800 x 480 panel to the
:zephyr:board:`rza2m_evk` parallel RGB output. Connect CN15 on the RZ/A2M SUB
board to CN32 on the RSK TFT board and set SW6-6 and SW6-7 on the SUB board to ON.
Follow the `RSK TFT application board application note`_ for power and connector
orientation.

The board also carries an FT5x16 capacitive touch controller. The shield places it
on RIIC3 at address 0x38, with its interrupt on P5_7, and selects it as the
``zephyr,touch`` device, so LVGL samples get a pointer input without extra
configuration.

Build the display sample with the shield:

.. zephyr-app-commands::
   :zephyr-app: samples/drivers/display
   :board: rza2m_evk
   :shield: renesas_rsk_tft
   :goals: build

.. _RSK TFT application board application note:
   https://www.renesas.com/us/en/document/apn/rskrza1h-rsk-tft-application-board-application-note
