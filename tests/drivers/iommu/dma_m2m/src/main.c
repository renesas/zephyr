/*
 * SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#if defined(CONFIG_X5H_SMMU_M2M_DIRECT)

#include "rcar_smmu_m2m.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/ztest.h>

LOG_MODULE_REGISTER(smmu_dma_m2m, CONFIG_IOMMU_LOG_LEVEL);

#define TIMEOUT_MS     200U
#define EVENT_QUIET_MS MAX(2U * CONFIG_ARM_SMMU_V3_EVTQ_POLL_MS, 10U)
#define OBSERVE_MS     MAX(TIMEOUT_MS, 2U * EVENT_QUIET_MS)

static const struct iommu_stream_spec stream = IOMMU_STREAM_DT_SPEC_GET_BY_IDX(M2M_TEST_NODE, 0);

static const struct iommu_domain_config protected_domain = {.type = IOMMU_DOMAIN_PROTECTED};
static const struct iommu_map_attrs read_only = {
	.access = IOMMU_MAP_READ,
	.memory_type = IOMMU_MEMORY_NORMAL_NC,
};
static const struct iommu_map_attrs read_write = {
	.access = IOMMU_MAP_READ | IOMMU_MAP_WRITE,
	.memory_type = IOMMU_MEMORY_NORMAL_NC,
};

enum copy_case {
	COPY_ALLOWED,
	COPY_WRITE_RO,
	COPY_WRITE_GUARD,
	COPY_READ_GUARD,
	COPY_WRITE_UNMAPPED,
	COPY_WRITE_REMAPPED,
	COPY_UNATTACHED,
	COPY_AFTER_DETACH,
};

BUILD_ASSERT((COPY_READ_GUARD + 1U) * M2M_COPY_BYTES <= M2M_PAGE);

struct fault_evidence {
	uint64_t iova;
	enum iommu_fault_reason reason;
	enum iommu_fault_access access;
	bool active;
	bool matched;
	bool unexpected;
};

struct smmu_dma_m2m_fixture {
	uint64_t base;
	bool quarantined;
	struct k_spinlock lock;
	/* Suite lifetime, including when cleanup cannot unregister the callback. */
	struct fault_evidence evidence;
};

static void record_fault(const struct iommu_domain *domain, const struct iommu_fault *fault,
			 void *user)
{
	struct smmu_dma_m2m_fixture *fixture = user;
	struct fault_evidence *e = &fixture->evidence;
	k_spinlock_key_t key = k_spin_lock(&fixture->lock);

	ARG_UNUSED(domain);
	if (e->active && e->access != IOMMU_ACCESS_UNKNOWN && fault->reason == e->reason &&
	    fault->stream_id == stream.sid && !fault->fatal && !fault->stalled &&
	    fault->address_valid && fault->access == e->access && fault->iova >= e->iova &&
	    fault->iova - e->iova < M2M_COPY_BYTES) {
		e->matched = true;
	} else {
		e->unexpected = true;
	}
	k_spin_unlock(&fixture->lock, key);
}

static struct fault_evidence fault_snapshot(struct smmu_dma_m2m_fixture *fixture)
{
	k_spinlock_key_t key = k_spin_lock(&fixture->lock);
	struct fault_evidence e = fixture->evidence;

	k_spin_unlock(&fixture->lock, key);
	return e;
}

static void expect_fault(struct smmu_dma_m2m_fixture *fixture, uint64_t iova,
			 enum iommu_fault_reason reason, enum iommu_fault_access access)
{
	k_spinlock_key_t key = k_spin_lock(&fixture->lock);

	/* A multi-transfer case must not lose a fault from an earlier transfer. */
	fixture->evidence = (struct fault_evidence){
		.iova = iova, .reason = reason, .access = access, .active = true,
		.unexpected = fixture->evidence.unexpected,
	};
	k_spin_unlock(&fixture->lock, key);
}

static void end_transfer(struct smmu_dma_m2m_fixture *fixture)
{
	k_spinlock_key_t key = k_spin_lock(&fixture->lock);

	fixture->evidence.active = false;
	k_spin_unlock(&fixture->lock, key);
}

static uint8_t source_byte(size_t i)
{
	return (uint8_t)(i ^ (i >> 8) ^ 0x5aU);
}

static void initialize_buffers(uint8_t (*ram)[M2M_PAGE])
{
	for (size_t i = 0U; i < M2M_PAGE; ++i) {
		ram[0][i] = source_byte(i);
	}
	memset(ram[1], 0xcc, M2M_PAGE);
	memset(ram[2], 0x7b, M2M_PAGE);
}

static bool buffers_ok(uint8_t (*ram)[M2M_PAGE], bool allowed, size_t offset)
{
	for (size_t i = 0U; i < M2M_PAGE; ++i) {
		bool copied = allowed && i >= offset && i - offset < M2M_COPY_BYTES;
		uint8_t expected = copied ? source_byte(i) : 0xccU;

		if (ram[0][i] != source_byte(i) ||
		    ram[1][i] != expected || ram[2][i] != 0x7bU) {
			return false;
		}
	}
	return true;
}

static int observe_transfer(struct smmu_dma_m2m_fixture *fixture, bool allowed,
			    bool expect_callback, enum x5h_m2m_terminal *terminal)
{
	int64_t deadline = k_uptime_get() + OBSERVE_MS;

	do {
		struct fault_evidence e = fault_snapshot(fixture);

		*terminal = x5h_smmu_m2m_dma_terminal();
		if (x5h_smmu_m2m_stopped() || e.unexpected || *terminal == M2M_DMA_INVALID) {
			return -EIO;
		}
		if (*terminal == M2M_DMA_COMPLETE) {
			/* A completed transfer can be drained even if the case must fail. */
			return 0;
		}
		if (*terminal == M2M_DMA_ADDRESS_ERROR) {
			if (allowed) {
				return -EIO;
			}
			if (!expect_callback || e.matched) {
				return 0;
			}
		}
		k_msleep(1);
	} while (k_uptime_get() < deadline);

	return -ETIMEDOUT;
}

static int run_copy(struct smmu_dma_m2m_fixture *fixture, enum copy_case kind)
{
	bool allowed = kind == COPY_ALLOWED || kind == COPY_WRITE_REMAPPED;
	bool attached = kind != COPY_UNATTACHED && kind != COPY_AFTER_DETACH;
	/* The provider delivers fault callbacks only for attached streams. */
	bool expect_callback = attached && !allowed;
	enum iommu_fault_access access = IOMMU_ACCESS_WRITE;
	enum iommu_fault_reason reason = IOMMU_FAULT_TRANSLATION;
	size_t offset = kind < COPY_WRITE_UNMAPPED ? (size_t)kind * M2M_COPY_BYTES : 0U;
	uint8_t (*ram)[M2M_PAGE] = (void *)(uintptr_t)fixture->base;
	uint64_t src = fixture->base;
	uint64_t dst = fixture->base + M2M_PAGE;
	uint64_t guard = fixture->base + 2U * M2M_PAGE;
	enum x5h_m2m_terminal terminal = M2M_DMA_INVALID;
	struct fault_evidence e;
	int ret;
	int drain;

	if (kind == COPY_WRITE_RO) {
		src = dst;
		dst = fixture->base;
		reason = IOMMU_FAULT_PERMISSION;
	} else if (kind == COPY_WRITE_GUARD) {
		dst = guard;
	} else if (kind == COPY_READ_GUARD) {
		src = guard;
		access = IOMMU_ACCESS_READ;
	}

	ret = x5h_smmu_m2m_acquire(attached);
	if (ret != 0) {
		/* No lease was acquired or new DMA submitted. */
		return ret;
	}
	fixture->quarantined = true;
	initialize_buffers(ram);
	if (expect_callback) {
		expect_fault(fixture, (access == IOMMU_ACCESS_READ ? src : dst) + offset,
			     reason, access);
	}
	ret = x5h_smmu_m2m_submit(src + offset, dst + offset, attached);
	if (ret == 0) {
		ret = observe_transfer(fixture, allowed, expect_callback, &terminal);
	}

	drain = x5h_smmu_m2m_drain_and_release(ret == 0 ? terminal : M2M_DMA_INVALID, TIMEOUT_MS);
	if (drain != 0) {
		end_transfer(fixture);
		LOG_ERR("DMA drain not confirmed (%d); submit/observe=%d", drain, ret);
		return ret != 0 ? ret : drain;
	}

	fixture->quarantined = false;
	barrier_dsync_fence_full();
	/* Allow callback delivery; the wait itself is not evidence of DMA drain. */
	k_msleep(EVENT_QUIET_MS);
	end_transfer(fixture);
	e = fault_snapshot(fixture);

	if (ret != 0) {
		return ret;
	}
	if (e.unexpected || !buffers_ok(ram, allowed, offset)) {
		return -EIO;
	}
	if (allowed) {
		return terminal == M2M_DMA_COMPLETE ? 0 : -EIO;
	}
	return terminal == M2M_DMA_ADDRESS_ERROR && (!expect_callback || e.matched) ? 0 : -EIO;
}

static int set_attachment(const struct iommu_domain *domain, bool attach)
{
	int64_t deadline = k_uptime_get() + TIMEOUT_MS;
	int ret;

	do {
		ret = attach ? iommu_attach(domain, &stream, NULL) : iommu_detach(domain, &stream);
		if (ret != -EAGAIN && ret != -EBUSY) {
			return ret;
		}
		k_msleep(1);
	} while (k_uptime_get() < deadline);

	return ret;
}

static int unregister_callback(const struct iommu_domain *domain)
{
	int64_t deadline = k_uptime_get() + TIMEOUT_MS;
	int ret;

	do {
		ret = iommu_fault_callback_set(domain, NULL, NULL);
		if (ret != -EBUSY) {
			return ret;
		}
		k_msleep(1);
	} while (k_uptime_get() < deadline);

	return ret;
}

static int exercise(struct smmu_dma_m2m_fixture *fixture, const struct iommu_domain *domain,
		    enum copy_case kind)
{
	uint64_t dst = fixture->base + M2M_PAGE;
	int ret;

	if (kind == COPY_WRITE_UNMAPPED || kind == COPY_WRITE_REMAPPED) {
		/* Prime the same IOVA in this case, not in a preceding Ztest case. */
		ret = run_copy(fixture, COPY_ALLOWED);
		if (ret != 0) {
			return ret;
		}
		ret = iommu_unmap(domain, dst, M2M_PAGE);
		if (ret != 0) {
			return ret;
		}
		if (kind == COPY_WRITE_REMAPPED) {
			ret = iommu_map(domain, dst, dst, M2M_PAGE, &read_write);
			if (ret != 0) {
				return ret;
			}
		}
	}

	return run_copy(fixture, kind);
}

static void run_case(struct smmu_dma_m2m_fixture *fixture, enum copy_case kind)
{
	struct iommu_domain domain;
	uint64_t src = fixture->base;
	uint64_t dst = src + M2M_PAGE;
	bool callback_set = false;
	bool attached = false;
	int cleanup = 0;
	int ret;

	if (fixture->quarantined || x5h_smmu_m2m_stopped()) {
		ztest_test_skip();
		return;
	}

	/* The previous case detached and unregistered before allowing reuse. */
	fixture->evidence = (struct fault_evidence){0};
	ret = iommu_domain_create(stream.provider, &protected_domain, &domain);
	zassert_ok(ret, "Create IOMMU domain (%d)", ret);

	ret = iommu_map(&domain, src, src, M2M_PAGE, &read_only);
	if (ret == 0) {
		ret = iommu_map(&domain, dst, dst, M2M_PAGE, &read_write);
	}
	if (ret == 0) {
		ret = iommu_fault_callback_set(&domain, record_fault, fixture);
		callback_set = ret == 0;
	}
	if (ret == 0 && kind == COPY_UNATTACHED) {
		/* Probe the stream before attaching it to the mapped domain. */
		ret = run_copy(fixture, COPY_UNATTACHED);
		kind = COPY_ALLOWED;
	}
	if (ret == 0) {
		ret = set_attachment(&domain, true);
		attached = ret == 0;
	}
	if (ret == 0 && kind == COPY_AFTER_DETACH) {
		/* Prime both translations and retain the mappings while detaching. */
		ret = run_copy(fixture, COPY_ALLOWED);
		if (ret == 0) {
			ret = set_attachment(&domain, false);
			attached = ret != 0;
		}
	}
	if (ret == 0) {
		ret = exercise(fixture, &domain, kind);
	}

	if (fixture->quarantined || x5h_smmu_m2m_stopped()) {
		fixture->quarantined = true;
		zassert_true(false, "Unsafe DMA/SMMU state (%d); retain mappings and reboot", ret);
		return;
	}
	if (attached) {
		cleanup = set_attachment(&domain, false);
	}
	if (cleanup == 0 && callback_set) {
		cleanup = unregister_callback(&domain);
	}
	if (cleanup == 0) {
		cleanup = iommu_domain_destroy(&domain);
	}
	if (cleanup != 0) {
		fixture->quarantined = true;
		zassert_ok(cleanup, "IOMMU cleanup failed (%d); do not reuse buffers", cleanup);
		return;
	}

	zassert_ok(ret, "DMA isolation failed (%d)", ret);
	zassert_false(x5h_smmu_m2m_stopped(), "DMA/SMMU stopped during cleanup");
	zassert_false(fault_snapshot(fixture).unexpected, "Unexpected or late IOMMU fault");
}

static int prepare_fixture(struct smmu_dma_m2m_fixture *fixture)
{
	struct iommu_capabilities caps;
	int ret = x5h_smmu_m2m_prepare();

	if (ret != 0) {
		return ret;
	}
	ret = x5h_smmu_m2m_address(&fixture->base);
	if (ret != 0) {
		return ret;
	}
	ret = iommu_get_capabilities(stream.provider, &caps);
	if (ret != 0) {
		return ret;
	}

	return caps.stage1 && caps.identity_only && caps.fault_callback &&
	       caps.page_size == M2M_PAGE ? 0 : -ENOTSUP;
}

static void *suite_setup(void)
{
	static struct smmu_dma_m2m_fixture fixture;
	static bool attempted;
	static int result;

	if (!attempted) {
		attempted = true;
		result = prepare_fixture(&fixture);
	}
	zassert_ok(result, "X5H M2M setup blocked or failed (%d)", result);

	return &fixture;
}

ZTEST_F(smmu_dma_m2m, test_ro_to_rw)
{
	run_case(fixture, COPY_ALLOWED);
}

ZTEST_F(smmu_dma_m2m, test_write_read_only)
{
	run_case(fixture, COPY_WRITE_RO);
}

ZTEST_F(smmu_dma_m2m, test_write_guard)
{
	run_case(fixture, COPY_WRITE_GUARD);
}

ZTEST_F(smmu_dma_m2m, test_read_guard)
{
	run_case(fixture, COPY_READ_GUARD);
}

ZTEST_F(smmu_dma_m2m, test_write_after_unmap)
{
	run_case(fixture, COPY_WRITE_UNMAPPED);
}

ZTEST_F(smmu_dma_m2m, test_write_after_remap)
{
	run_case(fixture, COPY_WRITE_REMAPPED);
}

ZTEST_F(smmu_dma_m2m, test_unattached_sid)
{
	run_case(fixture, COPY_UNATTACHED);
}

ZTEST_F(smmu_dma_m2m, test_transfer_after_detach)
{
	run_case(fixture, COPY_AFTER_DETACH);
}

ZTEST_SUITE(smmu_dma_m2m, NULL, suite_setup, NULL, NULL, NULL);

#else

#include <zephyr/sys/printk.h>
#include <zephyr/ztest.h>

ZTEST(smmu_dma_m2m, test_requires_lab_overlay)
{
	printk("Select the Ironhide SMMU-RT lab overlay to run the M2M suite.\n");
	ztest_test_skip();
}

ZTEST_SUITE(smmu_dma_m2m, NULL, NULL, NULL, NULL, NULL);

#endif /* CONFIG_X5H_SMMU_M2M_DIRECT */
