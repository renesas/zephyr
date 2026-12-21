# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(
  reset.S
  switch.S
  vector_table.S
  fatal_s.S
  thread.c
  irq_manage.c
  isr_wrapper.S
  prep_c.c
  reboot.c
  fatal.c
)

zephyr_library_sources_ifdef(CONFIG_SMP atomic.c smp.c)
zephyr_library_sources_ifdef(CONFIG_IRQ_OFFLOAD irq_offload.c)
