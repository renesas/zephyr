# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

add_subdirectory_ifdef(CONFIG_RCAR_BACKUP_BUFFER backup_buffer)
add_subdirectory_ifdef(CONFIG_RENESAS_RCAR_UCIE ucie)
add_subdirectory_ifdef(CONFIG_AUDIO_SCU_RENESAS_RCAR scu)
