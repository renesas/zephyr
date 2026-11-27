.. _vmon_api:

Voltage Monitor (VMON)
######################

Overview
********

A voltage monitor is a hardware block that supervises the supply voltage rails of a device. For
each monitored rail, also called a factor, it compares the voltage with the allowed range and
latches a flag when the voltage goes below the range (low violation) or above it (high violation).
An application can read these flags to log abnormal supply conditions or to move the system to a
safe state.

Zephyr does not define a generic API class for voltage monitors, so the VMON driver provides a
device-specific API. The names of its functions, types and configuration options contain the name
of the device, written ``<device>`` (or ``<DEVICE>`` in upper case) in this document. Key features
include:

**Multiple Monitored Rails**
  All the rails of the device are monitored by a single VMON instance and reported together. The
  set of rails depends on the device.

**Violation Status**
  The status of each rail is reported as no violation, low voltage violation or high voltage
  violation. A reported violation is cleared when the status is read.

**Rail Names**
  Each rail has a name defined in the Devicetree, so that an application can match a status entry
  with its physical rail.

**Serialized Access**
  Calls on the same VMON instance are serialized by a mutex, so they can be made from several
  threads. They must not be made from an ISR. Serialization does not preserve the reported
  violations, see the note in `Basic Operation`_.

Devicetree Configuration
************************

A VMON is a node of its own in the Devicetree. The node is disabled by default, so a board or an
application enables it. The ``factor-names`` property is required. It lists one name for each
monitored rail, in the same order as the entries of the status reported by the driver. The number
of names is checked at build time against the number of factors of the device.

Example of a VMON definition in a SoC Devicetree file:

.. code-block:: devicetree

   vmon0: vmon@40020000 {
       compatible = "vendor,soc-vmon";
       reg = <0x40020000 0x400>;
       factor-names = "vdd_core", "vdd_io";
       status = "disabled";
   };

Example of enabling the VMON in a board or an application overlay:

.. code-block:: devicetree

   &vmon0 {
       status = "okay";
   };

Refer to the binding of the VMON node for the complete list of supported properties.

Basic Operation
***************

VMON operations are performed on the device structure of the VMON instance. The driver opens the
VMON when the system boots (``POST_KERNEL``), so an application only needs to read the status.

.. code-block:: c
   :caption: Read the status of all the monitored rails (``<device>`` is the name of the device)

   const struct device *const vmon = DEVICE_DT_GET(DT_NODELABEL(vmon0));
   struct vmon_renesas_<device>_factor status;
   int ret;

   if (!device_is_ready(vmon)) {
       return -ENODEV;
   }

   ret = vmon_renesas_<device>_factor_detect(vmon, &status);
   if (ret < 0) {
       return ret;
   }

   for (int i = 0; i < status.num_factors; i++) {
       if (status.factor[i] != VMON_RENESAS_<DEVICE>_NO_VIOLATION) {
           printk("Voltage violation on %s\n", status.rail_name[i]);
       }
   }

The main functions of the API are:

* ``vmon_renesas_<device>_factor_detect()`` reads the status of every monitored rail and clears the
  reported violations. It fills the number of valid entries, the violation of each rail and the
  name of each rail, in the same order. It returns ``-EINVAL`` if the status pointer is ``NULL``
  and ``-EIO`` if the VMON cannot be read.
* ``vmon_renesas_<device>_deinit()`` closes the VMON. It returns ``-EIO`` if the VMON reports a
  failure.
* ``vmon_renesas_<device>_init()`` opens the VMON again after ``vmon_renesas_<device>_deinit()``.
  It returns ``-EIO`` if the VMON reports a failure.

.. note::
   Reading the status clears the reported violations: a violation is reported only once, to the
   caller that reads it first, and a later call does not report it again. If several parts of an
   application need the status, use a single reader (for example one monitoring thread) and give
   the status it captured to the other users, instead of letting each of them call
   ``vmon_renesas_<device>_factor_detect()``.

The driver does not track whether the VMON is open. An application must call
``vmon_renesas_<device>_init()`` only after ``vmon_renesas_<device>_deinit()``, and must not call
``vmon_renesas_<device>_deinit()`` twice in a row.

The violation of each rail is reported with the values ``VMON_RENESAS_<DEVICE>_NO_VIOLATION``,
``VMON_RENESAS_<DEVICE>_LOW_VIOLATION`` and ``VMON_RENESAS_<DEVICE>_HIGH_VIOLATION``. The number of
rails that the status structure can hold is bounded by the maximum number of factors option.

Configuration Options
*********************

The driver is enabled automatically when a VMON node is enabled in the Devicetree. Main
configuration options, where ``*`` is the name of the device in upper case:

* ``CONFIG_RENESAS_*_VMON``
* ``CONFIG_RENESAS_*_VMON_MAX_FACTORS``
* ``CONFIG_RENESAS_*_VMON_INIT_PRIORITY``
* ``CONFIG_RENESAS_*_VMON_LOG_LEVEL``
