# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

# Register the header so that parse_syscalls.py finds its __subsystem struct
zephyr_syscall_header_ifdef(CONFIG_PWM3P_RENESAS_RH850_TAUD3P
  ${ZEPHYR_BASE}/soc/renesas/rh850/include/pwm3p_renesas_rh850.h)

zephyr_library_sources_ifdef(CONFIG_PWM3P_RENESAS_RH850_TAUD3P
  pwm3p_renesas_rh850_taud3p/pwm3p_renesas_rh850_taud3p.c)
zephyr_library_sources_ifdef(CONFIG_PIC_RENESAS_RH850 pic_renesas_rh850/pic_renesas_rh850.c)
zephyr_library_sources_ifdef(CONFIG_RENESAS_RH850_VMON vmon_renesas_rh850/vmon_renesas_rh850.c)
