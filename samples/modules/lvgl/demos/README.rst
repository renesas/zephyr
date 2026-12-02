.. zephyr:code-sample:: lvgl-demos
   :name: LVGL demos
   :relevant-api: display_interface

   Run LVGL built-in demos.

Overview
********

A sample showcasing upstream LVGL demos.

Music
    The music player demo shows what kind of modern, smartphone-like user interfaces can be created on LVGL.
Benchmark
    The benchmark demo tests the performance in various cases. For example rectangle, border, shadow, text, image blending, image transformation, blending modes, etc.
Stress
    A stress test for LVGL. It contains a lot of object creation, deletion, animations, styles usage, and so on. It can be used if there is any memory corruption during heavy usage or any memory leaks.
Widgets
    Shows how the widgets look like out of the box using the built-in material theme.
Keypad and Encoder
    Shows how to control widget with a keypad and hardware encoder.
Render
    Collection of multiple rendering tests.

More details can be found in `LVGL demos Readme`_.

Requirements
************

* A board with display, ideally with 480x272 resolution or higher.
* A pointer input device: touchpad, mouse, or touch screen capable display, compatible with :dtcompatible:`zephyr,lvgl-pointer-input`.

Note that other input devices types are not demonstrated in these demos, namely keyboards, keypads (:dtcompatible:`zephyr,lvgl-keypad-input`) and hardware buttons (:dtcompatible:`zephyr,lvgl-button-input`).

Keypad and Encoder demo on native_sim
*************************************

On :zephyr:board:`native_sim` the Keypad and Encoder demo is driven by a rotary
encoder (:dtcompatible:`zephyr,lvgl-encoder-input`) emulated with the SDL mouse:
the mouse wheel rotates the encoder and the middle button (wheel-click) acts as
ENTER. No extra hardware is required.

Since this demo is meant to be navigated with the encoder, the LVGL pointer that
is otherwise derived from the ``zephyr,touch`` chosen device is disabled for it,
so that pointer clicks do not short-circuit the encoder navigation. The other
demos keep their pointer.

Building and Running
********************

These demos can be built for simulated display environment as follows. Replace ``native_sim`` with
your board name to build for a real board.

.. zephyr-app-commands::
   :zephyr-app: samples/modules/lvgl/demos
   :host-os: unix
   :board: native_sim
   :gen-args: -DCONFIG_LV_Z_DEMO_MUSIC=y
   :goals: run
   :compact:

.. zephyr-app-commands::
   :zephyr-app: samples/modules/lvgl/demos
   :host-os: unix
   :board: native_sim
   :gen-args: -DCONFIG_LV_Z_DEMO_BENCHMARK=y
   :goals: run
   :compact:

.. zephyr-app-commands::
   :zephyr-app: samples/modules/lvgl/demos
   :host-os: unix
   :board: native_sim
   :gen-args: -DCONFIG_LV_Z_DEMO_STRESS=y
   :goals: run
   :compact:

.. zephyr-app-commands::
   :zephyr-app: samples/modules/lvgl/demos
   :host-os: unix
   :board: native_sim
   :gen-args: -DCONFIG_LV_Z_DEMO_WIDGETS=y
   :goals: run
   :compact:

.. zephyr-app-commands::
   :zephyr-app: samples/modules/lvgl/demos
   :host-os: unix
   :board: native_sim
   :gen-args: -DCONFIG_LV_Z_DEMO_KEYPAD_AND_ENCODER=y
   :goals: run
   :compact:

.. zephyr-app-commands::
   :zephyr-app: samples/modules/lvgl/demos
   :host-os: unix
   :board: native_sim
   :gen-args: -DCONFIG_LV_Z_DEMO_RENDER=y
   :goals: run
   :compact:

Alternatively, if building from a 64-bit host machine, the previous target
board argument may also be replaced by ``native_sim/native/64``.

On :zephyr:board:`rza2m_evk`, build the benchmark with the :ref:`renesas_rsk_tft` shield:

.. zephyr-app-commands::
   :zephyr-app: samples/modules/lvgl/demos
   :board: rza2m_evk
   :shield: renesas_rsk_tft
   :gen-args: -DCONFIG_LV_Z_DEMO_BENCHMARK=y
   :goals: build

Add ``-DEXTRA_CONF_FILE=rza2m_neon.conf`` to the CMake arguments to benchmark the NEON
software renderer on the same board.

The RZ/A2M D1 backend also supports a hybrid RGB565 benchmark. It requires the
LVGL revision with D1 buffer support and a matching Cortex-A9 D/AVE 2D core archive.
Use the same NEON fragment for both runs. For the hybrid run, add the DRW overlay
and the D1 configuration fragment:

.. code-block:: console

   west build -p always -b rza2m_evk --shield renesas_rsk_tft -d build/lvgl-2dg \
     samples/modules/lvgl/demos -- -DCONFIG_LV_Z_DEMO_BENCHMARK=y \
     "-DEXTRA_CONF_FILE=rza2m_neon.conf;rza2m_2dg.conf" \
     -DEXTRA_DTC_OVERLAY_FILE=rza2m_2dg.overlay \
     -DRZA2M_DAVE2D_LIBRARY=/absolute/path/to/libdave2d.a

The RZ/A2M renderer defaults to allocating display draw buffers from the D1 SRAM
pool, which uses CPU L1 write-back caching and is non-cacheable in L2. The
backend requires the MMU, data cache and cache management. An explicit
rendering-buffer allocation choice overrides this default. GPU tasks require
D1-backed targets.
Size the pool for all display buffers, command lists and intermediate layers;
increase it when using larger or double draw buffers.

Opaque RGB565 fills and eligible D1-backed image copies can run on the GPU.
Other draws use the software renderer on the same buffer. Initialize LVGL and
run its rendering loop on the same thread. To capture the summary over UART,
add the following CMake arguments to both builds::

   -DCONFIG_LV_USE_LOG=y -DCONFIG_LOG_BUFFER_SIZE=16384
   -DCONFIG_SHELL_BACKEND_SERIAL_LOG_MESSAGE_QUEUE_SIZE=512

References
**********

.. target-notes::

.. _LVGL demos Readme: https://github.com/zephyrproject-rtos/lvgl/blob/zephyr/demos/README.md
