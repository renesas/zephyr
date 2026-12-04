# SPDX-License-Identifier: Apache-2.0
#
# RZ/A2M-EVK thermostat HMI (Elite skin), ported from the out-of-tree
# rza2m-zephyr-lvgl package onto the in-tree VDC6 driver and the
# renesas_rsk_tft shield.
#
# RGB565, two VDC6 framebuffers (default):
#   west build -b rza2m_evk --shield renesas_rsk_tft app/thermostat
# XRGB8888, VDC6 zero copy, LVGL direct rendering into one full-screen buffer:
#   west build -b rza2m_evk --shield renesas_rsk_tft app/thermostat -- \
#     -DEXTRA_CONF_FILE=xrgb8888.conf -DEXTRA_DTC_OVERLAY_FILE=xrgb8888.overlay

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(rza2m_thermostat_hmi)

target_include_directories(app PRIVATE src/thermostat)

target_sources(app PRIVATE
  src/main.c
  src/thermostat/thermostat_model.c
  src/thermostat/thermostat_service.c
  src/thermostat/thermostat_hal.c
  src/thermostat/thermostat_ui_elite.c
  src/thermostat/fonts/tstat_num_88.c
  src/thermostat/fonts/tstat_num_150.c
  src/thermostat/fonts/tstat_num_200.c
  src/thermostat/fonts/tstat_roboto_16.c
  src/thermostat/fonts/tstat_roboto_20.c
  src/thermostat/fonts/tstat_roboto_24.c
  src/thermostat/fonts/tstat_roboto_28.c
  src/thermostat/fonts/tstat_roboto_32.c
  src/thermostat/fonts/tstat_roboto_40.c
  src/thermostat/fonts/tstat_roboto_48.c
  src/thermostat/fonts/tstat_roboto_64.c
)
