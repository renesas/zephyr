/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Renesas R-Car UCIe driver API
 */

#ifndef ZEPHYR_SOC_RENESAS_RCAR_COMMON_UCIE_RENESAS_RCAR_UCIE_H_
#define ZEPHYR_SOC_RENESAS_RCAR_COMMON_UCIE_RENESAS_RCAR_UCIE_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>

#include <ucie/r_ucie.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Renesas R-Car UCIe (Universal Chiplet Interconnect Express) driver
 * @defgroup renesas_rcar_ucie Renesas R-Car UCIe driver
 *
 * One device instance is one UCIe channel. The mode property selects the
 * operating mode. The hardware supports Root Complex ("rc") and Endpoint
 * ("ep"). The driver supports Root Complex only; "ep" fails the build.
 *
 * The driver brings up the link to the partner die during initialization. A
 * link-up timeout does not make the initialization fail: the device stays
 * ready with the link down and the module running, so the registers stay
 * accessible. The application can read the link status and retry.
 *
 * This API is temporary, until the driver moves to the Zephyr PCIe and DMA
 * APIs. The iATU and HDMA functions take the configuration structures of the
 * hal_renesas UCIe functions (st_ucie_iatu_cfg_t, st_ucie_hdma_cfg_t). Their
 * ucie_ch member must be the channel of the device instance.
 *
 * @{
 */

/**
 * Required alignment of the iATU addresses and sizes, in bytes. A region must
 * not cross a 4 GiB boundary.
 */
#define UCIE_RCAR_IATU_ALIGN 0x1000U

/**
 * @brief Get the link status of a UCIe channel.
 *
 * The link is up when the PCIe data link layer is up, as read from the
 * hardware, and the initialization flow is complete. When the PCIe link comes
 * up after a link-up timeout, the status stays false until
 * ucie_rcar_link_retry() completes the flow.
 *
 * @param dev UCIe device.
 * @param link_up Set to true when the link is up, false otherwise.
 *
 * @retval 0 Success.
 * @retval -EINVAL @p link_up is NULL.
 */
int ucie_rcar_link_status_get(const struct device *dev, bool *link_up);

/**
 * @brief Run the link bring-up of a UCIe channel again.
 *
 * When the link is already up, nothing is done. When the PCIe link came up
 * after a link-up timeout, only the rest of the initialization flow is done,
 * and the link stays up. Otherwise the module is reset and stopped, which
 * clears the iATU regions and stops the HDMA transfers, then the full
 * initialization flow runs again.
 *
 * @param dev UCIe device.
 *
 * @retval 0 Link is up.
 * @retval -ETIMEDOUT A link-up step timed out, the link is down.
 * @retval -EIO The PLL or the UCIe module could not be started.
 */
int ucie_rcar_link_retry(const struct device *dev);

/**
 * @brief Set an iATU region.
 *
 * Set the regions once the link is up: the module reset in
 * ucie_rcar_link_retry() clears them.
 *
 * @param dev UCIe device.
 * @param cfg Region configuration. mSrcAddr is the start of the address range
 *            that is translated (local AXI address for IATU_OUTBOUND, UCIe
 *            link address for IATU_INBOUND), mDestAddr the translated start
 *            address. Both addresses and size are aligned to
 *            UCIE_RCAR_IATU_ALIGN, size is not zero.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid configuration, or ucie_ch is not the channel of @p dev.
 * @retval -EIO The UCIe module is stopped.
 */
int ucie_rcar_iatu_set(const struct device *dev, const st_ucie_iatu_cfg_t *cfg);

/**
 * @brief Disable an iATU region.
 *
 * @param dev UCIe device.
 * @param cfg Region to disable. Only ucie_ch, rgn and type are used.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid region or type, or ucie_ch is not the channel of @p dev.
 * @retval -EIO The UCIe module is stopped.
 */
int ucie_rcar_iatu_unset(const struct device *dev, const st_ucie_iatu_cfg_t *cfg);

/**
 * @brief Configure and start an HDMA transfer.
 *
 * For HDMA_WRITE, mSrcAddr is local and mDestAddr is on the partner die. For
 * HDMA_READ, mSrcAddr is on the partner die and mDestAddr is local. Local
 * addresses are physical addresses that the UCIe HDMA can access. The caller
 * keeps the data cache coherent: clean the source buffer before a write
 * transfer and invalidate the destination buffer after a read transfer, or use
 * non-cacheable memory.
 *
 * @param dev UCIe device.
 * @param cfg Transfer configuration. size is not zero.
 *
 * @retval 0 Transfer started.
 * @retval -EINVAL Invalid configuration, or ucie_ch is not the channel of @p dev.
 * @retval -ENETDOWN The link is down.
 * @retval -EBUSY The HDMA channel is running.
 */
int ucie_rcar_hdma_start(const struct device *dev, const st_ucie_hdma_cfg_t *cfg);

/**
 * @brief Wait for the end of an HDMA transfer.
 *
 * Polls the channel status every millisecond. When the channel is stopped or
 * aborted, its interrupt status is cleared. Do not start a new transfer on the
 * same channel and direction before this function returns: the wait would then
 * end with the new transfer.
 *
 * @param dev UCIe device.
 * @param cfg Transfer configuration. Only ucie_ch, hdma_ch and rw are used.
 *
 * @retval 0 Transfer completed.
 * @retval -EINVAL Invalid channel or direction, or ucie_ch is not the channel
 *         of @p dev.
 * @retval -ECANCELED The transfer was stopped by ucie_rcar_hdma_stop() or by
 *         the module reset of ucie_rcar_link_retry().
 * @retval -EIO The UCIe module is stopped, or the transfer is aborted by an
 *         error. The error is logged.
 * @retval -ETIMEDOUT The channel did not stop within
 *         CONFIG_RENESAS_RCAR_UCIE_HDMA_TIMEOUT_MS.
 */
int ucie_rcar_hdma_wait(const struct device *dev, const st_ucie_hdma_cfg_t *cfg);

/**
 * @brief Stop and disable an HDMA channel.
 *
 * Stops the transfer that runs on the channel and direction when it is
 * called, polls the channel status every millisecond until the channel is
 * stopped, then clears its interrupt status and disables the channel. When an
 * error aborted the transfer, the error is logged.
 * A caller that stops a transfer from another thread must make sure
 * that no new transfer is started on the same channel and direction before
 * this function returns.
 *
 * @param dev UCIe device.
 * @param cfg Transfer configuration. Only ucie_ch, hdma_ch and rw are used.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid channel or direction, or ucie_ch is not the channel
 *         of @p dev.
 * @retval -EIO The UCIe module is stopped.
 * @retval -ETIMEDOUT The channel did not stop within
 *         CONFIG_RENESAS_RCAR_UCIE_HDMA_TIMEOUT_MS. The channel is not disabled.
 * @retval -EBUSY A new transfer was started on the channel before it was
 *         disabled. The channel is not disabled.
 */
int ucie_rcar_hdma_stop(const struct device *dev, const st_ucie_hdma_cfg_t *cfg);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_SOC_RENESAS_RCAR_COMMON_UCIE_RENESAS_RCAR_UCIE_H_ */
