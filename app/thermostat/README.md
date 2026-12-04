# RZ/A2M thermostat HMI

LVGL thermostat demo (Elite skin) for the RZ/A2M-EVK with the `renesas_rsk_tft`
shield (800x480 panel, FT5x16 touch). It runs on the in-tree VDC6 display driver.

## Build

Build from the `zephyr/` directory. The app supports two display configurations.

```bash
# RGB565, two driver-owned framebuffers (default)
west build -p always -b rza2m_evk --shield renesas_rsk_tft app/thermostat

# XRGB8888, zero copy
west build -p always -b rza2m_evk --shield renesas_rsk_tft app/thermostat -- \
  -DEXTRA_CONF_FILE=xrgb8888.conf -DEXTRA_DTC_OVERLAY_FILE=xrgb8888.overlay
```

## Flash

```bash
west flash
```

## Display configurations

| | RGB565 double buffer (default) | XRGB8888 zero copy |
|---|---|---|
| Driver framebuffers | 2 × 750 KB (800 × 480 × 2 B)<br>`CONFIG_RENESAS_RZA2M_VDC6_FB_DOUBLE=y` (default) | None<br>`CONFIG_RENESAS_RZA2M_VDC6_FB_ZERO_COPY=y` |
| LVGL buffers | 2 × 75 KB (10% of the screen), partial refresh<br>`CONFIG_LV_Z_PARTIAL_REFRESH=y` (default)<br>`CONFIG_LV_Z_VDB_SIZE=10` (default)<br>`CONFIG_LV_Z_DOUBLE_VDB=y` | 1 × 1.5 MB (800 × 480 × 4 B), direct rendering<br>`CONFIG_LV_Z_DIRECT_RENDERING=y`<br>`CONFIG_LV_Z_VDB_SIZE=100` (default)<br>`CONFIG_LV_Z_DOUBLE_VDB=n`<br>`CONFIG_LV_Z_VDB_ALIGN=32` |
| RAM usage | 3404 KB (85.8%) | 3252 KB (82.0%) |

- **RGB565 double buffer:** LVGL renders the changed areas into two small
  buffers, 10% of the screen each, and the driver copies them into its back
  framebuffer. The back framebuffer is shown at the next Vsync, so the screen
  does not tear. Gradients may show some color banding.
- **XRGB8888 zero copy:** the driver owns no framebuffer. LVGL renders directly
  into one full-screen buffer, and the VDC6 scans that buffer out. No copy is
  needed and colors have no banding. However, LVGL redraws the buffer while it
  is on screen, so areas being redrawn may tear. A second 1.5 MB buffer does not
  fit in RAM while the image runs from RAM.

## Files

| File | Purpose |
|---|---|
| `prj.conf` | Common configuration, RGB565 double buffer by default |
| `xrgb8888.conf` | Kconfig changes for XRGB8888 zero copy |
| `xrgb8888.overlay` | Sets the VDC6 `input-pixel-format` to XRGB8888 |
| `src/main.c` | Display and touch checks, LVGL main loop |
| `src/thermostat/` | UI, model, service, HAL and fonts (MIT licensed, see `LICENSE`) |

## Changes needed outside the app

- **XRGB8888 needs an LVGL glue patch.** `modules/lvgl/lvgl_display.c` and
  `modules/lvgl/lvgl.c` must map `PIXEL_FORMAT_XRGB_8888`. Without the patch,
  LVGL init fails with `-ENOTSUP`.
