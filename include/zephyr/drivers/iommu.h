/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Public interfaces for input/output memory management units.
 * @ingroup iommu_interface
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_IOMMU_H_
#define ZEPHYR_INCLUDE_DRIVERS_IOMMU_H_

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup iommu_interface IOMMU
 * @since 4.5
 * @version 0.1.0
 * @ingroup io_interfaces
 * @brief Manage DMA address spaces and their associated hardware streams.
 *
 * Call this experimental kernel interface from thread context. Providers and
 * their platform hooks may propagate additional negative errno values.
 * @{
 */

/**
 * @brief Opaque handle to a provider-owned DMA address space.
 *
 * Copy the handle by value. Keep its fields unchanged, and keep the caller's
 * handle storage stable while another thread uses it. Destroying the domain
 * invalidates every copy of the handle.
 */
struct iommu_domain {
	/** @cond INTERNAL_HIDDEN */
	const struct device *provider;
	uint32_t generation;
	uint16_t slot;
	/** @endcond */
};

/** @brief A hardware stream routed through a specific IOMMU provider. */
struct iommu_stream_spec {
	const struct device *provider; /**< IOMMU controlling the stream. */
	uint32_t sid; /**< Hardware stream ID. */
};

/**
 * @brief Initialize a stream specifier from a Devicetree consumer.
 *
 * @param node_id Consumer node identifier.
 * @param idx Zero-based index of the entry in the consumer's @c iommus property.
 * @return An @ref iommu_stream_spec initializer.
 */
#define IOMMU_STREAM_DT_SPEC_GET_BY_IDX(node_id, idx)	\
	{	\
		.provider = DEVICE_DT_GET(DT_PHANDLE_BY_IDX(node_id, iommus, idx)),	\
		.sid = DT_PHA_BY_IDX(node_id, iommus, idx, stream_id),				\
	}

/** @brief Translation policy requested for a new domain. */
enum iommu_domain_type {
	IOMMU_DOMAIN_PROTECTED, /**< Translate accesses through domain mappings. */
	IOMMU_DOMAIN_BYPASS, /**< Request untranslated access from a supporting provider. */
};

/** @brief Options supplied when creating a domain. */
struct iommu_domain_config {
	enum iommu_domain_type type; /**< Translation policy. */
};

/** @brief Memory types supported by the mapping interface. */
enum iommu_memory_type {
	IOMMU_MEMORY_NORMAL_NC, /**< Normal non-cacheable RAM. */
	IOMMU_MEMORY_DEVICE, /**< Device memory in a platform-approved MMIO range. */
};

/** @brief Access flags for a DMA mapping. */
enum iommu_map_access {
	IOMMU_MAP_READ = 1U, /**< DMA reads are permitted. */
	IOMMU_MAP_WRITE = 2U, /**< DMA writes are permitted. */
};

/** @brief Options supplied when creating a mapping. */
struct iommu_map_attrs {
	uint32_t access; /**< Combination of @ref iommu_map_access flags. */
	enum iommu_memory_type memory_type; /**< Attributes of the mapped physical range. */
};

/**
 * @brief DMA gate operations supplied by the consumer of a stream.
 *
 * The provider serializes calls in thread context under its control lock.
 * Implementations must avoid reentering the IOMMU API.
 */
struct iommu_consumer_ops {
	/**
	 * @brief Hold submissions and confirm that outstanding DMA has drained.
	 *
	 * Include descriptor fetches. A failure leaves the gate in its prior state.
	 * @param context Consumer context associated with the stream.
	 * @retval 0 Gate held and DMA drained.
	 * @retval -EBUSY The gate or drain could not be acquired.
	 * @return Other negative errno on a consumer-specific failure.
	 */
	int (*quiesce)(void *context);
	/**
	 * @brief Release a gate acquired by quiesce.
	 * @param context Consumer context associated with the stream.
	 * @param permit True to permit new submissions, false to keep submissions blocked.
	 */
	void (*release)(void *context, bool permit);
	/**
	 * @brief Close submissions after a provider failure without waiting for DMA.
	 * @param context Consumer context associated with the stream.
	 */
	void (*block)(void *context);
};

/** @brief Operations and context associated with an attached stream. */
struct iommu_consumer {
	const struct iommu_consumer_ops *ops; /**< Gate operations for this stream. */
	void *context; /**< Context owned by the consumer. */
};

/** @brief Runtime state of an IOMMU instance. */
struct iommu_status {
	bool online; /**< The provider accepts control operations. */
	bool hardware_blocked; /**< Rejection of new transactions is confirmed. */
	bool masters_drained; /**< Outstanding transactions have drained. */
	int error; /**< The negative errno that took the instance offline, or zero while online. */
};

/**
 * @brief Receive the provider state after it delivers retained fault records.
 * @param dev IOMMU provider that went offline.
 * @param status State snapshot valid for the duration of the call.
 * @param user Context supplied when registering the callback.
 */
typedef void (*iommu_status_cb_t)(const struct device *dev, const struct iommu_status *status,
				  void *user);

/** @brief Addressing modes and configured resource limits of an IOMMU provider. */
struct iommu_capabilities {
	uint32_t page_size; /**< Mapping granule in bytes. */
	uint16_t max_domains; /**< Domain slot limit. The shared pool may exhaust sooner. */
	uint16_t max_streams; /**< Number of approved hardware streams on this provider. */
	uint16_t max_mappings_per_domain; /**< Limit on mapped ranges in one domain. */
	uint16_t table_pool_pages; /**< Shared table pages, including stream table leaves. */
	uint8_t iova_bits; /**< Supported I/O virtual address width in bits. */
	uint8_t pa_bits; /**< Supported physical address width in bits. */
	uint8_t sid_bits; /**< Stream ID width covered by the programmed stream table. */
	bool stage1; /**< True when stage-1 translation is supported. */
	bool identity_only; /**< True when each mapping requires IOVA equal to PA. */
	bool fault_callback; /**< True when the provider can notify registered fault callbacks. */
};

/** @brief Provider-independent classification of a DMA fault. */
enum iommu_fault_reason {
	IOMMU_FAULT_OTHER, /**< Event without a dedicated classification. */
	IOMMU_FAULT_STREAM, /**< Unrecognized stream ID. */
	IOMMU_FAULT_CONFIG, /**< Invalid stream configuration. */
	IOMMU_FAULT_TRANSLATION, /**< Missing or invalid address translation. */
	IOMMU_FAULT_ADDRESS_SIZE, /**< Address outside the supported width. */
	IOMMU_FAULT_ACCESS_FLAG, /**< Translation entry access flag is clear. */
	IOMMU_FAULT_PERMISSION, /**< Access denied by mapping permissions. */
	IOMMU_FAULT_INFRASTRUCTURE, /**< Descriptor fetch, walk, or translation hardware fault. */
};

/** @brief Direction of the DMA access that caused a fault. */
enum iommu_fault_access {
	IOMMU_ACCESS_UNKNOWN, /**< The event did not report an access direction. */
	IOMMU_ACCESS_READ, /**< Read transaction. */
	IOMMU_ACCESS_WRITE, /**< Write transaction. */
};

/** @brief Information reported for one DMA fault. */
struct iommu_fault {
	uint64_t sequence; /**< Provider event sequence number, which saturates at @c UINT64_MAX. */
	uint64_t iova; /**< Faulting I/O virtual address when @c address_valid is true. */
	uint32_t stream_id; /**< Hardware stream that generated the event. */
	enum iommu_fault_reason reason; /**< Portable fault classification. */
	enum iommu_fault_access access; /**< Reported direction of the faulting transaction. */
	uint8_t event_id; /**< Provider-specific event code. */
	bool address_valid; /**< True when the event reported an I/O virtual address. */
	bool stalled; /**< True when the provider stalled the faulting transaction. */
	bool fatal; /**< True when the event causes the provider to take the instance offline. */
};

/**
 * @brief Receive a fault from an attached stream.
 *
 * The provider invokes the callback in worker thread context outside its lock.
 * Keep the callback short and avoid waiting for workqueue progress.
 *
 * @param domain Snapshot of the owning domain handle, valid for the duration of the call.
 * @param fault Fault record, valid for the duration of the call. Copy it to retain it.
 * @param user Context supplied when registering the callback.
 */
typedef void (*iommu_fault_cb_t)(const struct iommu_domain *domain,
				const struct iommu_fault *fault, void *user);

/**
 * @def_driverbackendgroup{IOMMU,iommu_interface}
 * @{
 */

/** @driver_ops{IOMMU} */
__subsystem struct iommu_driver_api {
	/** @driver_ops_mandatory @copybrief iommu_domain_create */
	int (*domain_create)(const struct device *dev, const struct iommu_domain_config *config,
			     struct iommu_domain *domain);
	/** @driver_ops_mandatory @copybrief iommu_domain_destroy */
	int (*domain_destroy)(const struct iommu_domain *domain);
	/** @driver_ops_mandatory @copybrief iommu_attach */
	int (*attach)(const struct iommu_domain *domain, const struct iommu_stream_spec *stream,
		      const struct iommu_consumer *consumer);
	/** @driver_ops_mandatory @copybrief iommu_detach */
	int (*detach)(const struct iommu_domain *domain, const struct iommu_stream_spec *stream);
	/** @driver_ops_mandatory @copybrief iommu_map */
	int (*map)(const struct iommu_domain *domain, uint64_t iova, uint64_t pa,
		   uint64_t size, const struct iommu_map_attrs *attrs);
	/** @driver_ops_mandatory @copybrief iommu_unmap */
	int (*unmap)(const struct iommu_domain *domain, uint64_t iova, uint64_t size);
	/** @driver_ops_optional @copybrief iommu_fault_callback_set */
	int (*fault_callback_set)(const struct iommu_domain *domain,
				  iommu_fault_cb_t cb, void *user);
	/** @driver_ops_mandatory @copybrief iommu_get_capabilities */
	int (*get_capabilities)(const struct device *dev, struct iommu_capabilities *caps);
	/** @driver_ops_optional @copybrief iommu_get_status */
	int (*get_status)(const struct device *dev, struct iommu_status *status);
	/** @driver_ops_optional @copybrief iommu_status_callback_set */
	int (*status_callback_set)(const struct device *dev, iommu_status_cb_t cb, void *user);
};

/** @} */

/** @cond INTERNAL_HIDDEN */
static inline const struct iommu_driver_api *z_iommu_api_get(const struct device *dev)
{
#if defined(CONFIG_IOMMU)
	if (dev != NULL && device_is_ready(dev) && DEVICE_API_IS(iommu, dev)) {
		return DEVICE_API_GET(iommu, dev);
	}
#else
	(void)dev;
#endif
	return NULL;
}

static inline const struct iommu_driver_api *z_iommu_domain_api(const struct iommu_domain *dom)
{
	return dom != NULL ? z_iommu_api_get(dom->provider) : NULL;
}
/** @endcond */

/**
 * @brief Create an empty DMA address space with the requested translation policy.
 *
 * @param dev Ready IOMMU provider that will own the domain.
 * @param config Domain options.
 * @param[out] dom Caller-provided storage for the new domain handle.
 *
 * @retval 0 Domain created.
 * @retval -EINVAL Null domain options or output handle.
 * @retval -ENODEV No ready IOMMU provider is available for @p dev.
 * @retval -ENOSYS The provider does not implement domain creation.
 * @retval -ENOTSUP The requested domain type is unsupported.
 * @retval -ENOSPC No free domain slot.
 * @retval -ENOSPC The page-table pool has no space for the new domain.
 * @retval -EIO The provider is offline or has detected a hardware error.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_domain_create(const struct device *dev,
				      const struct iommu_domain_config *config,
				      struct iommu_domain *dom)
{
	const struct iommu_driver_api *api = z_iommu_api_get(dev);

	if (dom == NULL || config == NULL) {
		return -EINVAL;
	}
	if (api == NULL) {
		return -ENODEV;
	}
	return api->domain_create != NULL ? api->domain_create(dev, config, dom) : -ENOSYS;
}

/**
 * @brief Destroy a domain and reclaim its mapping resources.
 *
 * Detach every stream and let queued and running fault callbacks finish before
 * destroying the domain. All copies of its handle become invalid on success.
 *
 * @param dom Domain to destroy.
 *
 * @retval 0 Domain destroyed.
 * @retval -EINVAL Null domain handle.
 * @retval -ENODEV The handle does not identify a ready IOMMU provider.
 * @retval -ENOSYS The provider does not implement domain destruction.
 * @retval -ENOENT The domain handle is invalid or stale.
 * @retval -EBUSY A stream is still attached to the domain.
 * @retval -EBUSY A fault callback for the domain is queued or running.
 * @retval -EIO The provider is offline or encountered a hardware error.
 * @retval -ETIMEDOUT Hardware command submission or synchronization timed out.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_domain_destroy(const struct iommu_domain *dom)
{
	const struct iommu_driver_api *api = z_iommu_domain_api(dom);

	if (api == NULL) {
		return dom == NULL ? -EINVAL : -ENODEV;
	}
	return api->domain_destroy != NULL ? api->domain_destroy(dom) : -ENOSYS;
}

/**
 * @brief Attach a verified hardware stream to a domain.
 *
 * The provider uses the stream's existing hardware ID. The
 * platform must be able to hold and drain the stream before it is attached.
 *
 * @param dom Domain whose mappings the stream will use.
 * @param stream Stream specifier for the same provider as @p dom.
 * @param consumer Gate operations and context, or @c NULL for provider defaults.
 *                 Keep both valid while attached or while the provider is offline
 *                 after an attachment failure.
 *
 * @retval 0 Stream attached and its translation configuration synchronized.
 * @retval -EINVAL Null argument.
 * @retval -EINVAL The stream and domain refer to different providers.
 * @retval -EINVAL The supplied consumer operations are incomplete.
 * @retval -ENODEV The domain provider is unavailable.
 * @retval -ENOSYS The provider does not implement stream attachment.
 * @retval -ENOTSUP The provider has no default consumer operations.
 * @retval -ENOENT The domain handle is invalid or stale.
 * @retval -EACCES The stream ID is outside the provider's approved routes.
 * @retval -EBUSY The stream is already attached.
 * @retval -EBUSY The platform cannot quiesce the stream.
 * @retval -EAGAIN Pending fault delivery must complete before retrying.
 * @retval -EOVERFLOW The event queue lost records after a prior stream attachment.
 * @retval -EIO The provider is offline or encountered a hardware error.
 * @retval -ETIMEDOUT Hardware command submission or synchronization timed out.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_attach(const struct iommu_domain *dom,
			       const struct iommu_stream_spec *stream,
			       const struct iommu_consumer *consumer)
{
	const struct iommu_driver_api *api = z_iommu_domain_api(dom);

	if (dom == NULL || stream == NULL || stream->provider != dom->provider) {
		return -EINVAL;
	}
	if (consumer != NULL && (consumer->ops == NULL || consumer->ops->quiesce == NULL ||
				 consumer->ops->release == NULL || consumer->ops->block == NULL)) {
		return -EINVAL;
	}
	if (api == NULL) {
		return -ENODEV;
	}
	return api->attach != NULL ? api->attach(dom, stream, consumer) : -ENOSYS;
}

/**
 * @brief Detach a hardware stream from its domain.
 *
 * The platform must be able to hold and drain the stream. On success the
 * provider has revoked and synchronized its translations, and the stream's
 * submission gate remains blocked. The domain and its mappings stay allocated.
 *
 * @param dom Domain currently associated with the stream.
 * @param stream Stream specifier for the same provider as @p dom.
 *
 * @retval 0 Stream detached.
 * @retval -EINVAL Null argument.
 * @retval -EINVAL The stream and domain refer to different providers.
 * @retval -ENODEV The domain provider is unavailable.
 * @retval -ENOSYS The provider does not implement stream detachment.
 * @retval -ENOENT The domain handle is invalid or stale.
 * @retval -ENOENT The stream is not attached to this domain.
 * @retval -EACCES The stream ID is outside the provider's approved routes.
 * @retval -EBUSY The platform cannot quiesce the stream.
 * @retval -EBUSY A fault callback for the stream is already queued or running.
 * @retval -EAGAIN Pending fault delivery must complete before retrying.
 * @retval -EOVERFLOW The event queue lost records.
 * @retval -EIO The provider is offline or encountered a hardware error.
 * @retval -ETIMEDOUT Hardware command submission or synchronization timed out.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_detach(const struct iommu_domain *dom,
			       const struct iommu_stream_spec *stream)
{
	const struct iommu_driver_api *api = z_iommu_domain_api(dom);

	if (dom == NULL || stream == NULL || stream->provider != dom->provider) {
		return -EINVAL;
	}
	if (api == NULL) {
		return -ENODEV;
	}
	return api->detach != NULL ? api->detach(dom, stream) : -ENOSYS;
}

/**
 * @brief Map a physical DMA range into a domain.
 *
 * The Arm SMMUv3 backend requires identity mappings below 4 GiB with both base
 * and size aligned to 4 KiB. The range must fit within one approved DMA pool.
 * The provider holds and drains attached streams while it changes the tables.
 * Check the result before submitting or reusing the affected buffers.
 *
 * @param dom Domain in which to create the mapping.
 * @param iova Base I/O virtual address of the mapping.
 * @param pa Base physical address of the DMA memory.
 * @param size Nonzero length of the range in bytes.
 * @param attrs DMA access flags and physical memory type for the range.
 *
 * @retval 0 Mapping installed.
 * @retval -EINVAL Null domain handle.
 * @retval -EINVAL Invalid range or access permissions.
 * @retval -ENODEV The domain provider is unavailable.
 * @retval -ENOSYS The provider does not implement mapping.
 * @retval -ENOENT The domain handle is invalid or stale.
 * @retval -ENOTSUP The provider supports only identity mappings and @p iova differs from @p pa.
 * @retval -ENOTSUP The memory type or access flags are unsupported.
 * @retval -EACCES The physical range is outside the approved DMA pools.
 * @retval -EEXIST The range overlaps an existing mapping on this provider.
 * @retval -ENOSPC Mapping metadata or the page-table pool is exhausted.
 * @retval -EBUSY The platform cannot quiesce an attached stream.
 * @retval -EIO The provider is offline or encountered a hardware error.
 * @retval -ETIMEDOUT Hardware command submission or synchronization timed out.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_map(const struct iommu_domain *dom, uint64_t iova, uint64_t pa,
			    uint64_t size, const struct iommu_map_attrs *attrs)
{
	const struct iommu_driver_api *api = z_iommu_domain_api(dom);

	if (attrs == NULL) {
		return -EINVAL;
	}
	if (api == NULL) {
		return dom == NULL ? -EINVAL : -ENODEV;
	}
	return api->map != NULL ? api->map(dom, iova, pa, size, attrs) : -ENOSYS;
}

/**
 * @brief Remove mappings for a fully mapped range in a domain.
 *
 * The Arm SMMUv3 backend requires a range below 4 GiB with its base and size
 * aligned to 4 KiB. It holds and drains attached streams and synchronizes
 * translation invalidation before returning success. After a hardware error
 * or timeout, keep the affected buffers reserved until safe reuse is confirmed.
 *
 * @param dom Domain from which to remove mappings.
 * @param iova Base I/O virtual address of the range.
 * @param size Nonzero length of the range in bytes.
 *
 * @retval 0 Range unmapped and stale translations invalidated.
 * @retval -EINVAL Null domain handle.
 * @retval -EINVAL Invalid range.
 * @retval -ENODEV The domain provider is unavailable.
 * @retval -ENOSYS The provider does not implement unmapping.
 * @retval -ENOENT The domain handle is invalid or stale.
 * @retval -ENOENT Part or all of the requested range is unmapped.
 * @retval -ENOSPC Insufficient metadata capacity for the resulting mapping ranges.
 * @retval -EBUSY The platform cannot quiesce an attached stream.
 * @retval -EIO The provider is offline or encountered a hardware error.
 * @retval -ETIMEDOUT Hardware command submission or synchronization timed out.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_unmap(const struct iommu_domain *dom, uint64_t iova, uint64_t size)
{
	const struct iommu_driver_api *api = z_iommu_domain_api(dom);

	if (api == NULL) {
		return dom == NULL ? -EINVAL : -ENODEV;
	}
	return api->unmap != NULL ? api->unmap(dom, iova, size) : -ENOSYS;
}

/**
 * @brief Register, replace, or remove a domain's fault callback.
 *
 * Keep the callback and its context valid until replacement, removal, or
 * domain destruction succeeds. The Arm SMMUv3 backend allows removal while the
 * instance is offline, once outstanding callbacks have finished.
 *
 * @param dom Domain whose fault callback to update.
 * @param cb Callback to register, or @c NULL to remove it.
 * @param[in] user Caller-owned context passed to @p cb. It may be @c NULL.
 *
 * @retval 0 Callback updated.
 * @retval -EINVAL Null domain handle.
 * @retval -ENODEV The domain provider is unavailable.
 * @retval -ENOSYS The provider does not implement fault callbacks.
 * @retval -ENOENT The domain handle is invalid or stale.
 * @retval -EBUSY A callback for the domain is queued or running.
 * @retval -EIO A callback was requested while the IOMMU instance is offline.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_fault_callback_set(const struct iommu_domain *dom,
					   iommu_fault_cb_t cb, void *user)
{
	const struct iommu_driver_api *api = z_iommu_domain_api(dom);

	if (api == NULL) {
		return dom == NULL ? -EINVAL : -ENODEV;
	}
	return api->fault_callback_set != NULL ? api->fault_callback_set(dom, cb, user) : -ENOSYS;
}

/**
 * @brief Get a provider's addressing modes and configured resource limits.
 *
 * @param dev Ready IOMMU provider to query.
 * @param[out] caps Caller-provided storage for the provider's capabilities.
 *
 * @retval 0 Capabilities returned.
 * @retval -EINVAL Null output pointer.
 * @retval -ENODEV No ready IOMMU provider is available for @p dev.
 * @retval -ENOSYS The provider does not implement the capability query.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_get_capabilities(const struct device *dev, struct iommu_capabilities *caps)
{
	const struct iommu_driver_api *api = z_iommu_api_get(dev);

	if (caps == NULL) {
		return -EINVAL;
	}
	if (api == NULL) {
		return -ENODEV;
	}
	return api->get_capabilities != NULL ? api->get_capabilities(dev, caps) : -ENOSYS;
}

/**
 * @brief Get the provider's runtime state, including after failure.
 * @param dev IOMMU provider to query.
 * @param[out] status Caller-provided storage for the snapshot.
 * @retval 0 State returned.
 * @retval -EINVAL Null output pointer.
 * @retval -ENODEV No ready IOMMU provider is available for @p dev.
 * @retval -ENOSYS The provider does not implement runtime status.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_get_status(const struct device *dev, struct iommu_status *status)
{
	const struct iommu_driver_api *api = z_iommu_api_get(dev);

	if (status == NULL) {
		return -EINVAL;
	}
	if (api == NULL) {
		return -ENODEV;
	}
	return api->get_status != NULL ? api->get_status(dev, status) : -ENOSYS;
}

/**
 * @brief Register, replace or remove the provider's offline callback.
 *
 * The callback runs outside the provider lock in worker context. Keep its
 * context valid until replacement or removal succeeds.
 * @param dev IOMMU provider to observe.
 * @param cb Callback to register or @c NULL to unregister.
 * @param user Optional caller-owned callback context.
 * @retval 0 Callback updated.
 * @retval -ENODEV No ready IOMMU provider is available for @p dev.
 * @retval -ENOSYS The provider does not implement status notifications.
 * @retval -EBUSY A status notification is queued or running.
 * @retval -EIO The provider is offline. Use @ref iommu_get_status to get its state.
 * @retval -EWOULDBLOCK Called from interrupt context.
 */
static inline int iommu_status_callback_set(const struct device *dev, iommu_status_cb_t cb,
					     void *user)
{
	const struct iommu_driver_api *api = z_iommu_api_get(dev);

	if (api == NULL) {
		return -ENODEV;
	}
	return api->status_callback_set != NULL ? api->status_callback_set(dev, cb, user) : -ENOSYS;
}

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_IOMMU_H_ */
