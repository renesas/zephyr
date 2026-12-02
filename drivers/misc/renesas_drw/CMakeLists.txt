# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources_ifdef(CONFIG_RENESAS_RA_DRW renesas_ra_drw.c)

if(CONFIG_RENESAS_RZA2M_DRW)
  zephyr_library_sources(renesas_rza2m_drw.c renesas_rza2m_drw_d1.c)
  zephyr_include_directories(${ZEPHYR_HAL_RENESAS_MODULE_DIR}/drivers/tes/dave2d/inc)

  if(NOT EXISTS "${RZA2M_DAVE2D_LIBRARY}" OR IS_DIRECTORY "${RZA2M_DAVE2D_LIBRARY}")
    message(FATAL_ERROR "Set RZA2M_DAVE2D_LIBRARY to the Cortex-A9 core archive")
  endif()
  zephyr_link_libraries(${RZA2M_DAVE2D_LIBRARY})
  # Replace SDK polling loops with bounded D1 waits and propagate port faults
  # through the flush and error-query APIs without modifying the vendor archive.
  zephyr_ld_options(
    -Wl,--wrap=d2hw_finish
    -Wl,--wrap=d2hw_wait
    -Wl,--wrap=d2_flushframe
    -Wl,--wrap=d2_geterror
    -Wl,--wrap=d2_geterrorstring
  )
endif()
