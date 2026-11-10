/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Arm SMMUv3 firmware handover and DMA coordination hooks.
 * @ingroup iommu_interface_backend
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_IOMMU_ARM_SMMU_V3_PLATFORM_H_
#define ZEPHYR_INCLUDE_DRIVERS_IOMMU_ARM_SMMU_V3_PLATFORM_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @addtogroup iommu_interface_backend
 * @{
 */

/**
 * @brief Platform ownership and DMA coordination for a Non-secure SMMUv3 instance.
 *
 * The trusted platform supplies the instance ownership hooks. A consumer may
 * supply its own gate operations through iommu_attach(). The hooks run
 * in thread context. Keep the table valid for the lifetime of the device and
 * avoid calling the IOMMU API from within the hooks.
 */
struct arm_smmu_v3_platform_ops {
	/**
	 * @brief Claim the entire Non-secure instance and hold and drain its masters.
	 *
	 * Success guarantees a clean firmware handover, ordinary Non-secure
	 * ingress and the right to block the whole bank on failure. MMIO must
	 * remain powered and clocked, with read/write access to the Page 1 Event
	 * Queue indices and support for split 32-bit base register writes.
	 * The reserved DT regions must be identity-addressed by the CPU and SMMU,
	 * pinned Normal Non-cacheable RAM with ordered, single-copy 32-bit stores.
	 *
	 * @param dev SMMU instance to claim.
	 * @retval 0 Ownership obtained and all affected masters held and drained.
	 * @return A negative errno value when handover or its prerequisites cannot be confirmed.
	 */
	int (*claim_and_hold)(const struct device *dev);
	/**
	 * @brief Return the claim to the platform after a failed initialization.
	 *
	 * Called before the driver changes hardware state, or after it confirms
	 * the bank is blocked and all masters are drained. Keep submissions held
	 * until the platform owner has restored the bank for their use.
	 *
	 * @param dev SMMU instance whose claim is being returned.
	 * @retval 0 The claim was returned and initialization can be retried.
	 * @return A negative errno value when the claim could not be returned.
	 */
	int (*release_claim)(const struct device *dev);
	/**
	 * @brief Block submissions and drain all affected masters on an instance failure.
	 *
	 * This operation must be idempotent. Keep MMIO accessible and keep
	 * submission gates closed on failure. The driver retains all arena resources.
	 *
	 * @param dev SMMU instance whose masters must be held.
	 * @retval 0 All affected masters held and drained.
	 * @return A negative errno value when a complete hold or drain cannot be confirmed.
	 */
	int (*hold_masters)(const struct device *dev);
	/**
	 * @brief Acquire the submission gate for a stream using the platform defaults.
	 *
	 * Include descriptor fetches in the drain. Leave the prior state intact
	 * and the gate unacquired on failure. The provider lock is held. Provide
	 * this hook and stream_release together when supporting default consumers.
	 *
	 * @param dev SMMU instance that owns the stream.
	 * @param sid Hardware stream ID to quiesce.
	 * @retval 0 Submission gate held and all outstanding transactions drained.
	 * @retval -EBUSY The submission gate is busy or the stream could not be drained.
	 * @return Another negative errno value for a platform-specific failure.
	 */
	int (*stream_quiesce)(const struct device *dev, uint32_t sid);
	/**
	 * @brief Release an acquired submission gate.
	 *
	 * The provider lock is held. Leave DMA start under the stream owner's
	 * control. Detach and fatal failures request that submissions stay blocked.
	 *
	 * @param dev SMMU instance that owns the stream.
	 * @param sid Hardware stream ID whose gate is released.
	 * @param permit True to allow future submissions, false to keep them blocked.
	 */
	void (*stream_release)(const struct device *dev, uint32_t sid, bool permit);
};

/**
 * @brief Return the platform hooks for a supported SMMU instance.
 *
 * @param dev SMMU device.
 * @return The platform hook table, which remains valid for the lifetime of @p dev.
 * @retval NULL The instance has no platform owner.
 */
const struct arm_smmu_v3_platform_ops *arm_smmu_v3_platform_profile(const struct device *dev);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_IOMMU_ARM_SMMU_V3_PLATFORM_H_ */
