# RZ/A2M LVGL builds

Run these commands from the Zephyr worktree with the Zephyr build environment
activated and `ZEPHYR_BASE` pointing to that worktree.

## Automatic patch application

- If `LVGL_APPLY_PATCHES` is omitted, it defaults to `ON`. CMake checks the
  LVGL module and automatically applies the series in `lvgl/patches/` using
  `git am` when the module is clean and at the base recorded in
  `lvgl/patches/base-revision`.
- If `LVGL_APPLY_PATCHES=ON` and the complete series is already committed,
  the script verifies that its contents match, then continues the build
  without applying the patches again.
- `LVGL_APPLY_PATCHES=OFF` skips patch processing. It does not remove patches
  already present, so the CPU command below uses the current LVGL source.

If the source matches neither the clean base nor the complete patch series,
the script reports an error. It does not reset the module or discard edits.

To reset the lvgl module to the in-tree version:

```bash
west update lvgl
```

## Patch coverage

The table summarizes each patch, its scope and the relevant scenes or conditions.

| Patch | Scope | Purpose | Scenes / conditions |
| --- | --- | --- | --- |
| [0000](patches/0000-feat-draw-dave2d-allow-a-platform-header-instead-of-.patch) | Support | Include a platform header instead of FSP `bsp_api.h`. | Required to build the D/AVE 2D renderer on RZ/A2M. |
| [0001](patches/0001-feat-draw-dave2d-accelerate-RGB565-fills-and-blits-o.patch) | Support | Enable RGB565 D1 fills and blits. | General 2DG support. |
| [0002](patches/0002-perf-draw-label-skip-text-outside-the-clip-area.patch) | Specific scenes | Skip text outside the clip. | Clipped text and scrolling labels. |
| [0003](patches/0003-fix-stdlib-handle-empty-ranges-in-lv_memcmp.patch) | Correctness | Handle zero-length lv_memcmp(). | Builtin strings. Inactive with Zephyr libc strings. |
| [0004](patches/0004-perf-draw-dave2d-batch-D1-rendering-tasks.patch) | Overall | Batch D1 tasks to reduce submissions. | Eligible GPU tasks, especially Multiple rectangles. |
| [0005](patches/0005-perf-draw-label-reuse-line-breaks-across-partial-buf.patch) | Specific scenes | Reuse static-text line layout. | Screen sized text. Requires the line cache. |
| [0006](patches/0006-perf-draw-dave2d-blend-and-reuse-D1-bitmap-label-mas.patch) | Specific scenes | Build and reuse D1 label masks. | Text scenes. D1 labels disabled in the default 2DG profile. |
| [0007](patches/0007-perf-draw-dave2d-select-GPU-or-NEON-for-solid-fills.patch) | Specific scenes | Select GPU or NEON for solid fills. | Empty screen, overlays and isolated fills. |
| [0008](patches/0008-perf-draw-dave2d-reject-CPU-tasks-before-D1-lookups.patch) | Overall | Reject software tasks before D1 lookups. | Software fallback: arcs, ARGB images and labels. |
| [0009](patches/0009-perf-draw-dave2d-accelerate-rotated-ARGB-images-in-D.patch) | Specific scenes | Offload rotated ARGB images. | Rotated ARGB images. RGB565 output. |
| [0010](patches/0010-perf-draw-dave2d-clear-aligned-full-width-RGB565-fil.patch) | Specific scenes | Clear aligned full-width RGB565 fills. | Empty screen and full-width backgrounds. |
| [0011](patches/0011-perf-draw-sw-optimize-NEON-RGB565-blending.patch) | Overall | Optimize NEON RGB565 blending. | Text, translucent containers and software fallback. |
| [0012](patches/0012-perf-draw-sw-cache-static-glyph-bitmaps-within-a-ren.patch) | Specific scenes | Cache static glyph bitmaps within a render. | Text scenes. Disabled by default. |
| [0013](patches/0013-perf-scale-reuse-tick-geometry-and-style-information.patch) | Specific scenes | Reuse scale tick geometry and styles. | Scale widgets in Widgets demo. |
| [0014](patches/0014-feat-draw-dave2d-support-XRGB8888-D1-fills-and-blits.patch) | Support | Enable XRGB8888 D1 fills and blits. | XRGB8888 apps, including thermostat. |

## All 16 Benchmark Scenes

This section compares the four configurations across all 16
benchmark scenes.

The settings used for each configuration are listed below.

| Setting | CPU | CPU + 2DG | CPU + NEON | CPU + NEON + 2DG |
| --- | --- | --- | --- | --- |
| LVGL patches | None | 0000 and 0001 (minimal for RZ/A2M) | 15 patches | 15 patches |
| Software renderer | C (`ASM_NONE`) | C (`ASM_NONE`) | NEON | NEON |
| 2DG | Disabled | Enabled | Disabled | Enabled |
| Draw buffers | Static | Cached D1 pool | Static | Cached D1 pool |
| D1 pool size | Not used | 384 KiB | Not used | 384 KiB |
| RAM usage | 3132 KiB | 3212 KiB | 3168 KiB | 3520 KiB |

The table below shows all 16 scenes and their reported average.
Each cell reads **CPU / CPU + 2DG / CPU + NEON / CPU + NEON + 2DG**.

| No. | Scene | CPU usage % | FPS | Total ms | Render ms | Flush ms |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 1 | Empty screen | 27 / 33 / 27 / 28 | 58 / 58 / 58 / 58 | 14 / 15 / 15 / **14** | 1 / 6 / 2 / 2 | 13 / 9 / 13 / **12** |
| 2 | **Moving wallpaper** | 40 / 46 / 40 / **39** | 59 / 59 / 59 / 59 | 16 / 15 / 16 / **14** | 4 / 8 / 4 / **3** | 12 / 7 / 12 / **11** |
| 3 | **Single rectangle** | 8 / 10 / 8 / 8 | 59 / 60 / 59 / **60** | 12 / 8 / 12 / **10** | 0 / 1 / 0 / 0 | 12 / 7 / 12 / **10** |
| 4 | Multiple rectangles | 30 / 46 / 30 / 31 | 60 / 58 / 60 / 60 | 10 / 15 / 10 / 10 | 1 / 7 / 1 / 3 | 9 / 8 / 9 / **7** |
| 5 | Multiple RGB images | 21 / 28 / 20 / 21 | 61 / 61 / 61 / 61 | 8 / 8 / 8 / 8 | 1 / 2 / 0 / 1 | 7 / 6 / 8 / **7** |
| 6 | **Multiple ARGB images** | 27 / 34 / 24 / 24 | 60 / 61 / 61 / 61 | 9 / 7 / 8 / **7** | 1 / 3 / 1 / 1 | 8 / 4 / 7 / **6** |
| 7 | Rotated ARGB images | 36 / 39 / 35 / **14** | 60 / 61 / 61 / 59 | 7 / 7 / 6 / 11 | 4 / 5 / 4 / 6 | 3 / 2 / 2 / 5 |
| 8 | **Multiple labels** | 53 / 53 / 52 / 52 | 59 / 58 / 59 / 59 | 14 / 15 / 14 / **13** | 5 / 6 / 5 / 5 | 9 / 9 / 9 / **8** |
| 9 | Screen sized text | 77 / 79 / 91 / 92 | 29 / 28 / 53 / 53 | 32 / 32 / 17 / 17 | 23 / 27 / 14 / 14 | 9 / 5 / 3 / 3 |
| 10 | Multiple arcs | 15 / 15 / 15 / 15 | 59 / 60 / 60 / 60 | 14 / 9 / 11 / 11 | 1 / 1 / 1 / 1 | 13 / 8 / 10 / 10 |
| 11 | **Containers** | 13 / 14 / 13 / 13 | 61 / 61 / 61 / 61 | 1 / 3 / 2 / **1** | 1 / 2 / 1 / 1 | 0 / 1 / 1 / **0** |
| 12 | **Containers with overlay** | 94 / 51 / 82 / **79** | 59 / 29 / 59 / 59 | 15 / 32 / 16 / **15** | 13 / 17 / 11 / 13 | 2 / 15 / 5 / **2** |
| 13 | Containers with opa | 17 / 18 / 15 / 15 | 61 / 61 / 61 / 61 | 2 / 4 / 1 / 2 | 2 / 3 / 1 / 2 | 0 / 1 / 0 / 0 |
| 14 | Containers with opa_layer | 28 / 29 / 22 / 23 | 61 / 61 / 61 / 61 | 6 / 6 / 3 / 4 | 5 / 5 / 3 / 3 | 1 / 1 / 0 / 1 |
| 15 | Containers with scrolling | 58 / 64 / 57 / 58 | 59 / 59 / 59 / 59 | 15 / 15 / 14 / 15 | 7 / 11 / 6 / 7 | 8 / 4 / 8 / 8 |
| 16 | Widgets demo | 75 / 68 / 72 / 73 | 53 / 46 / 53 / 53 | 18 / 21 / 17 / 17 | 12 / 16 / 11 / 11 | 6 / 5 / 6 / 6 |
| **—** | **All scenes avg.** | **38 / 39 / 37 / 36** | **57 / 55 / 59 / 59** | **12 / 12 / 10 / 10** | **5 / 7 / 4 / 4** | **7 / 5 / 6 / 6** |

Observed gains with **CPU + NEON + 2DG + 15 patches**, compared with
**CPU only (ASM_NONE), without NEON**:

- **Moving wallpaper:** CPU usage **40% to 39%**, Total **16 to 14 ms**.
- **Single rectangle:** FPS **59 to 60**, Total **12 to 10 ms**.
- **Multiple ARGB images:** FPS **60 to 61**, CPU usage **27% to 24%**, Total **9 to 7 ms**.
- **Multiple labels:** CPU usage **53% to 52%**, Total **14 to 13 ms**.
- **Screen sized text:** FPS **29 to 53**, Total **32 to 17 ms**.
  CPU usage also rises from **77% to 92%**.
- **Multiple arcs:** FPS **59 to 60**, Total **14 to 11 ms**.
- **Containers with overlay:** CPU usage **94% to 79%**.
- **Containers with opa:** CPU usage **17% to 15%**.
- **Containers with opa_layer:** CPU usage **28% to 23%**, Total **6 to 4 ms**.
- **Widgets demo:** CPU usage **75% to 73%**, Total **18 to 17 ms**.
- **All scenes avg.:** CPU usage **38% to 36%**,
  FPS **57 to 59**, Total **12 to 10 ms**.

## CPU Without Patches

Requires LVGL at the base revision in `lvgl/patches/base-revision`.
`LVGL_APPLY_PATCHES=OFF` does not remove existing patches.

```bash
west build -p always -b rza2m_evk samples/modules/lvgl/demos \
  -d build-lvgl-cpu \
  -- \
  -DSHIELD=renesas_rsk_tft \
  -DLVGL_APPLY_PATCHES=OFF \
  -DEXTRA_CONF_FILE=rza2m_lvgl_perf.conf \
  -DCONFIG_LV_Z_DEMO_BENCHMARK=y \
  -DCONFIG_FPU=y \
  -DCONFIG_LV_DRAW_SW_ASM_NONE=y
```

```bash
west flash -d build-lvgl-cpu
```

## CPU + 2DG + Patches 0000 and 0001

Requires LVGL at the base revision in `lvgl/patches/base-revision` and a
compatible Cortex-A9 D/AVE 2D archive at `dave2d/libdave2d.a`. Patches 0000
and 0001 are the minimum to run the D/AVE 2D renderer on RZ/A2M. Apply them
manually:

```bash
cd ../modules/lib/gui/lvgl
git am $ZEPHYR_BASE/lvgl/patches/0000-*.patch
git am $ZEPHYR_BASE/lvgl/patches/0001-*.patch
cd -
```

```bash
west build -p always -b rza2m_evk samples/modules/lvgl/demos \
  -d build-lvgl-2dg-min \
  -- \
  -DSHIELD=renesas_rsk_tft \
  -DLVGL_APPLY_PATCHES=OFF \
  '-DEXTRA_CONF_FILE=rza2m_lvgl_perf.conf;rza2m_2dg.conf' \
  -DEXTRA_DTC_OVERLAY_FILE=rza2m_2dg.overlay \
  -DRZA2M_DAVE2D_LIBRARY="$PWD/dave2d/libdave2d.a" \
  -DCONFIG_LV_Z_DEMO_BENCHMARK=y
```

```bash
west flash -d build-lvgl-2dg-min
```

Revert the patches with `west update lvgl` before building with `LVGL_APPLY_PATCHES=ON`.

## CPU + NEON + Patches

```bash
west build -p always -b rza2m_evk samples/modules/lvgl/demos \
  -d build-lvgl-neon \
  -- \
  -DSHIELD=renesas_rsk_tft \
  -DLVGL_APPLY_PATCHES=ON \
  '-DEXTRA_CONF_FILE=rza2m_lvgl_perf.conf;rza2m_neon.conf' \
  -DCONFIG_LV_Z_DEMO_BENCHMARK=y
```

```bash
west flash -d build-lvgl-neon
```

## CPU + NEON + 2DG Cached + Patches

Requires a compatible Cortex-A9 D/AVE 2D archive at `dave2d/libdave2d.a`.

```bash
west build -p always -b rza2m_evk samples/modules/lvgl/demos \
  -d build-lvgl-2dg-cached \
  -- \
  -DSHIELD=renesas_rsk_tft \
  -DLVGL_APPLY_PATCHES=ON \
  '-DEXTRA_CONF_FILE=rza2m_lvgl_perf.conf;rza2m_neon.conf;rza2m_2dg.conf' \
  -DEXTRA_DTC_OVERLAY_FILE=rza2m_2dg.overlay \
  -DRZA2M_DAVE2D_LIBRARY="$PWD/dave2d/libdave2d.a" \
  -DCONFIG_LV_Z_DEMO_BENCHMARK=y
```

```bash
west flash -d build-lvgl-2dg-cached
```