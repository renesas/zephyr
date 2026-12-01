# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources_ifdef(CONFIG_RENESAS_RA_DRW renesas_ra_drw.c)

zephyr_library_sources_ifdef(CONFIG_RENESAS_RZA2M_DRW renesas_rza2m_drw.c)
