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

# XRGB8888, double buffer on LVGL, XiP
west build -p always -b rza2m_evk --shield renesas_rsk_tft app/thermostat -- \
  -DEXTRA_CONF_FILE=xrgb8888_xip.conf -DEXTRA_DTC_OVERLAY_FILE=xrgb8888.overlay

# XRGB8888, double buffer on LVGL, XiP, 2D GPU (D/AVE2D library)
west build -p always -b rza2m_evk --shield renesas_rsk_tft app/thermostat -- \
  '-DEXTRA_CONF_FILE=xrgb8888_xip.conf;dave2d.conf' \
  '-DEXTRA_DTC_OVERLAY_FILE=xrgb8888.overlay;dave2d.overlay' \
  -DRZA2M_DAVE2D_LIBRARY="$PWD/dave2d/libdave2d.a"
```

## Flash

```bash
west flash
```

## Display configurations

| | RGB565 double buffer (default) | XRGB8888 zero copy | XRGB8888 double buffer, XiP | XRGB8888 double buffer, XiP, 2D GPU |
|---|---|---|---|---|
| Code | RAM | RAM | Flash (XiP)<br>`CONFIG_XIP=y` | Flash (XiP)<br>`CONFIG_XIP=y` |
| Driver framebuffers | 2 × 750 KB (800 × 480 × 2 B)<br>`CONFIG_RENESAS_RZA2M_VDC6_FB_DOUBLE=y` (default) | None<br>`CONFIG_RENESAS_RZA2M_VDC6_FB_ZERO_COPY=y` | None<br>`CONFIG_RENESAS_RZA2M_VDC6_FB_ZERO_COPY=y` | None<br>`CONFIG_RENESAS_RZA2M_VDC6_FB_ZERO_COPY=y` |
| LVGL buffers | 2 × 75 KB (10% of the screen), partial refresh<br>`CONFIG_LV_Z_PARTIAL_REFRESH=y` (default)<br>`CONFIG_LV_Z_VDB_SIZE=10` (default)<br>`CONFIG_LV_Z_DOUBLE_VDB=y` | 1 × 1.5 MB (800 × 480 × 4 B), direct rendering<br>`CONFIG_LV_Z_DIRECT_RENDERING=y`<br>`CONFIG_LV_Z_VDB_SIZE=100` (default)<br>`CONFIG_LV_Z_DOUBLE_VDB=n`<br>`CONFIG_LV_DRAW_BUF_ALIGN=32` | 2 × 1.5 MB, direct rendering, static<br>`CONFIG_LV_Z_DIRECT_RENDERING=y`<br>`CONFIG_LV_Z_VDB_SIZE=100` (default)<br>`CONFIG_LV_Z_DOUBLE_VDB=y`<br>`CONFIG_LV_DRAW_BUF_ALIGN=32` | 2 × 1.5 MB, direct rendering, in the D1 pool<br>`CONFIG_LV_Z_BUFFER_ALLOC_D1=y`<br>`CONFIG_RENESAS_RZA2M_DRW_D1_POOL_SIZE=3371008`<br>Other options as XiP |
| Renderer | CPU | CPU | CPU | D/AVE 2D and NEON<br>`CONFIG_LV_USE_DRAW_DAVE2D=y`<br>`CONFIG_LV_DRAW_SW_ASM_NEON=y` |
| RAM usage | 3404 KB (85.8%) | 3256 KB (82.1%) | 3476 KB (87.6%) | 3924 KB (98.9%) |
| Flash usage | | | 1323528 B (31.6%) | 1405500 B (33.5%) |

- **RGB565 double buffer:** LVGL renders the changed areas into two small
  buffers, 10% of the screen each, and the driver copies them into its back
  framebuffer. The back framebuffer is shown at the next Vsync, so the screen
  does not tear. Gradients may show some color banding.
- **XRGB8888 zero copy:** the driver owns no framebuffer. LVGL renders directly
  into one full-screen buffer, and the VDC6 scans that buffer out. No copy is
  needed and colors have no banding. However, LVGL redraws the buffer while it
  is on screen, so areas being redrawn may tear. A second 1.5 MB buffer does not
  fit in RAM while the image runs from RAM.
- **XRGB8888 double buffer, XiP:** the code runs from flash, which leaves room
  for a second full-screen buffer. LVGL renders into the buffer that is not on
  screen and passes it to the driver, which switches the VDC6 to it at the next
  Vsync. LVGL then copies the redrawn areas into the other buffer to keep both
  up to date. The screen does not tear, at the cost of that copy and of slower
  code fetches from flash.
- **XRGB8888 double buffer, XiP, 2D GPU:** as above, but both buffers are
  allocated from the D1 pool, so that the D/AVE 2D engine can render into them.
  The pool holds the two frames plus 299008 bytes for D1 metadata, command
  lists and work buffers. Draw tasks the GPU does not take run on the CPU with
  NEON. RAM is almost full.

## Files

| File | Purpose |
|---|---|
| `prj.conf` | Common configuration, RGB565 double buffer by default |
| `xrgb8888.conf` | Kconfig changes for XRGB8888 zero copy |
| `xrgb8888_xip.conf` | Kconfig changes for XRGB8888 double buffer with XiP |
| `xrgb8888.overlay` | Sets the VDC6 `input-pixel-format` to XRGB8888 |
| `dave2d.conf` | Enables the D/AVE 2D renderer, NEON and the D1 pool, combined with an XRGB8888 configuration |
| `dave2d.overlay` | Enables the DRW node |
| `src/main.c` | Display and touch checks, LVGL main loop |
| `src/thermostat/` | UI, model, service, HAL and fonts (MIT licensed, see `LICENSE`) |

## Changes needed outside the app

- **XRGB8888 needs an LVGL glue patch.** `modules/lvgl/lvgl_display.c` and
  `modules/lvgl/lvgl.c` must map `PIXEL_FORMAT_XRGB_8888`. Without the patch,
  LVGL init fails with `-ENOTSUP`.
