.. SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
.. SPDX-License-Identifier: Apache-2.0

.. _iommu_api:

IOMMU
#####

Overview
********

An Input/Output Memory Management Unit (IOMMU) controls memory access for DMA
requests routed through it. The Zephyr API creates DMA address spaces, called
domains, and attaches hardware streams to them. A stream uses its domain's
mappings and permissions when it accesses memory.

Enable :kconfig:option:`CONFIG_IOMMU` to use this experimental API from a
supervisor thread. Query the provider with :c:func:`iommu_get_capabilities` for
its mapping granule, address widths, and resource limits.

Managing a DMA stream
*********************

The consumer's ``iommus`` Devicetree property identifies the provider and the
hardware stream ID. A consumer declared as ``zephyr,user`` can obtain its first
stream specifier with :c:macro:`IOMMU_STREAM_DT_SPEC_GET_BY_IDX`.

.. code-block:: c

   #include <zephyr/drivers/iommu.h>

   static const struct iommu_stream_spec stream =
           IOMMU_STREAM_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 0);

#. Create a domain with :c:func:`iommu_domain_create` using ``stream.provider``.
#. Install mappings for the DMA buffers with :c:func:`iommu_map`, specifying the
   access permissions and memory type for each range.
#. Attach the stream with :c:func:`iommu_attach`. Supply consumer gate operations
   to hold submissions and drain outstanding DMA, or use the provider's defaults
   if available. Start DMA after mapping and attachment succeed.
#. Stop submissions and drain DMA before detaching with :c:func:`iommu_detach`.
   Reclaim the mappings with :c:func:`iommu_unmap` and destroy the domain with
   :c:func:`iommu_domain_destroy` after its streams are detached and its pending
   fault callbacks have completed.

After a hardware error or timeout during a mapping or stream operation, keep
the affected buffers reserved until the platform confirms safe reuse. See the
:zephyr_file:`IOMMU API tests <tests/drivers/iommu/iommu_api/src/main.c>` for
examples of creating domains, mapping buffers, and attaching streams.

Arm SMMUv3 backend
******************

:kconfig:option:`CONFIG_ARM_SMMU_V3` supports Non-secure stage-1 protected domains.
The backend uses identity mappings below 4 GiB, with addresses and sizes aligned
to 4 KiB. It supports read-only and read/write mappings of Normal non-cacheable
RAM within the approved DMA pools.

The :dtcompatible:`arm,smmu-v3` provider uses two required Devicetree properties
to reserve its memory.

* ``memory-region`` references reserved, identity-addressed Normal non-cacheable
  RAM for the provider's tables and queues.
* ``zephyr,dma-pools`` lists the reserved Normal non-cacheable RAM regions that
  can be mapped for DMA. These regions must be disjoint from the table and queue
  region.

The platform hooks provide exclusive ownership of the Non-secure SMMU instance
and hold and drain affected DMA masters before the driver programs the hardware.
See :zephyr_file:`include/zephyr/drivers/iommu/arm_smmu_v3_platform.h` for the
firmware handover and quiescence requirements.

API Reference
*************

.. doxygengroup:: iommu_interface
