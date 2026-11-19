/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <zephyr/drivers/iommu.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/ztest.h>

static const struct iommu_domain_config protected_domain = {.type = IOMMU_DOMAIN_PROTECTED};
static const struct iommu_map_attrs read_only = {
	.access = IOMMU_MAP_READ,
	.memory_type = IOMMU_MEMORY_NORMAL_NC,
};

DEVICE_DEFINE(non_iommu, "smmu_test_non_iommu", NULL, NULL, NULL, NULL, POST_KERNEL, 99, NULL);

ZTEST(smmu_api, test_wrapper_validation)
{
	const struct device *wrong = DEVICE_GET(non_iommu);
	struct iommu_domain domain = {.provider = wrong};
	struct iommu_stream_spec stream = {.provider = wrong};
	struct iommu_capabilities caps;

	zassert_true(device_is_ready(wrong));
	zassert_equal(iommu_domain_create(NULL, &protected_domain, NULL), -EINVAL);
	zassert_equal(iommu_domain_create(wrong, &protected_domain, &domain), -ENODEV);
	zassert_equal(iommu_domain_destroy(NULL), -EINVAL);
	zassert_equal(iommu_domain_destroy(&domain), -ENODEV);
	zassert_equal(iommu_attach(NULL, &stream, NULL), -EINVAL);
	zassert_equal(iommu_attach(&domain, NULL, NULL), -EINVAL);
	zassert_equal(iommu_attach(&domain, &stream, NULL), -ENODEV);
	zassert_equal(iommu_detach(&domain, NULL), -EINVAL);
	zassert_equal(iommu_detach(&domain, &stream), -ENODEV);
	zassert_equal(iommu_map(NULL, 0U, 0U, 4096U, &read_only), -EINVAL);
	zassert_equal(iommu_map(&domain, 0U, 0U, 4096U, &read_only), -ENODEV);
	zassert_equal(iommu_unmap(NULL, 0U, 4096U), -EINVAL);
	zassert_equal(iommu_unmap(&domain, 0U, 4096U), -ENODEV);
	zassert_equal(iommu_fault_callback_set(NULL, NULL, NULL), -EINVAL);
	zassert_equal(iommu_fault_callback_set(&domain, NULL, NULL), -ENODEV);
	zassert_equal(iommu_get_capabilities(wrong, NULL), -EINVAL);
	zassert_equal(iommu_get_capabilities(NULL, &caps), -ENODEV);
	zassert_equal(iommu_get_capabilities(wrong, &caps), -ENODEV);
}

#if defined(CONFIG_IOMMU) && !defined(CONFIG_ARM_SMMU_V3)
static int mock_get_capabilities(const struct device *dev, struct iommu_capabilities *caps)
{
	ARG_UNUSED(dev);
	*caps = (struct iommu_capabilities){.page_size = 8192U};
	return 0;
}

static DEVICE_API(iommu, mock_iommu_api) = {
	.get_capabilities = mock_get_capabilities,
};

DEVICE_DEFINE(mock_iommu, "mock_iommu", NULL, NULL, NULL, NULL, POST_KERNEL, 99, &mock_iommu_api);

ZTEST(smmu_api, test_generic_dispatch)
{
	const struct device *provider = DEVICE_GET(mock_iommu);
	struct iommu_capabilities caps;
	struct iommu_domain domain;

	zassert_true(device_is_ready(provider));
	zassert_ok(iommu_get_capabilities(provider, &caps));
	zassert_equal(caps.page_size, 8192U);
	zassert_equal(iommu_domain_create(provider, &protected_domain, &domain), -ENOSYS);
}
#endif

#if defined(CONFIG_X5H_SMMU_API_BENCH)
#define TEST_NODE DT_PATH(zephyr_user)
#define TEST_PAGE_SIZE UINT64_C(4096)
#define TEST_PA_LIMIT (UINT64_C(1) << 32)
#define TEST_SMMU     DT_PHANDLE_BY_IDX(TEST_NODE, iommus, 0)
#define TEST_POOL     DT_PHANDLE_BY_IDX(TEST_SMMU, zephyr_dma_pools, 0)
#define TEST_PA                                                                                    \
	COND_CODE_1(DT_PROP_HAS_IDX(TEST_SMMU, zephyr_dma_pools, 0), (DT_REG_ADDR(TEST_POOL)), (0U))
#define RETRY_MS 200
#define MAX_DOMAINS CONFIG_ARM_SMMU_V3_MAX_DOMAINS

BUILD_ASSERT(DT_PROP_LEN(TEST_NODE, iommus) == 1, "The API test needs one provider/SID");

static const struct iommu_stream_spec test_stream = IOMMU_STREAM_DT_SPEC_GET_BY_IDX(TEST_NODE, 0);

static const struct iommu_map_attrs read_write = {
	.access = IOMMU_MAP_READ | IOMMU_MAP_WRITE,
	.memory_type = IOMMU_MEMORY_NORMAL_NC,
};

struct smmu_api_x5h_fixture {
	struct iommu_domain domains[MAX_DOMAINS + 1U];
	uint64_t pa;
	atomic_t unexpected_events;
	bool attached;
	bool callback_registered;
	bool quarantined;
};

static void count_fault(const struct iommu_domain *domain, const struct iommu_fault *fault,
			void *user)
{
	struct smmu_api_x5h_fixture *fixture = user;

	ARG_UNUSED(domain);
	ARG_UNUSED(fault);
	atomic_inc(&fixture->unexpected_events);
}

static int set_attachment(struct smmu_api_x5h_fixture *fixture, bool attach)
{
	const struct iommu_domain *domain = &fixture->domains[0];
	int64_t deadline = k_uptime_get() + RETRY_MS;
	int ret;

	do {
		ret = attach ? iommu_attach(domain, &test_stream, NULL)
			     : iommu_detach(domain, &test_stream);
		if (ret != -EAGAIN && ret != -EBUSY) {
			break;
		}
		k_msleep(1);
	} while (k_uptime_get() < deadline);

	if (ret == 0) {
		fixture->attached = attach;
	}
	return ret;
}

static int set_callback(struct smmu_api_x5h_fixture *fixture, bool enable)
{
	const struct iommu_domain *domain = &fixture->domains[0];
	int64_t deadline = k_uptime_get() + RETRY_MS;
	int ret;

	do {
		ret = iommu_fault_callback_set(domain, enable ? count_fault : NULL,
					       enable ? fixture : NULL);
		if (enable || ret != -EBUSY) {
			break;
		}
		k_msleep(1);
	} while (k_uptime_get() < deadline);

	if (ret == 0) {
		fixture->callback_registered = enable;
	}
	return ret;
}

static int destroy_domain(struct iommu_domain *domain)
{
	int ret = 0;

	if (domain->provider != NULL) {
		ret = iommu_domain_destroy(domain);
		if (ret == 0) {
			*domain = (struct iommu_domain){0};
		}
	}
	return ret;
}

static int cleanup_case(struct smmu_api_x5h_fixture *fixture)
{
	int ret = 0;

	if (fixture->attached) {
		ret = set_attachment(fixture, false);
	}
	if (ret == 0 && fixture->callback_registered) {
		ret = set_callback(fixture, false);
	}
	for (size_t i = 0U; ret == 0 && i < ARRAY_SIZE(fixture->domains); ++i) {
		ret = destroy_domain(&fixture->domains[i]);
	}
	return ret;
}

static void api_before(void *data)
{
	struct smmu_api_x5h_fixture *fixture = data;

	if (fixture->quarantined) {
		ztest_test_skip();
		return;
	}
	atomic_clear(&fixture->unexpected_events);
}

static void api_after(void *data)
{
	struct smmu_api_x5h_fixture *fixture = data;
	atomic_val_t events;
	int ret;

	if (fixture == NULL || fixture->quarantined) {
		return;
	}
	ret = cleanup_case(fixture);
	events = atomic_get(&fixture->unexpected_events);
	fixture->quarantined = ret != 0 || events != 0;
	zexpect_ok(ret, "IOMMU cleanup failed (%d); stop the bench and reboot", ret);
	zexpect_equal(events, 0, "Unexpected SMMU event; no DMA was run");
}

static int prepare_test_page(uint64_t *pa)
{
	const struct device *smmu = test_stream.provider;
	int ret;

	if (device_is_ready(smmu)) {
		return -EALREADY;
	}
	ret = device_init(smmu);
	if (ret != 0) {
		return ret;
	}

	/* The provider validated the size, alignment and identity PA of the pool. */
	*pa = TEST_PA;
	return 0;
}

static void *api_setup(void)
{
	static struct smmu_api_x5h_fixture fixture;
	static bool attempted;
	static int result;

	if (!attempted) {
		attempted = true;
		result = prepare_test_page(&fixture.pa);
	}
	zassert_ok(result, "BLOCKED: X5H API setup (%d); check SMMU init, profile and test PA",
		   result);
	return &fixture;
}

static struct iommu_domain *create_watched_domain(struct smmu_api_x5h_fixture *fixture)
{
	struct iommu_domain *domain = &fixture->domains[0];

	zassert_ok(iommu_domain_create(test_stream.provider, &protected_domain, domain));
	zassert_ok(set_callback(fixture, true));
	return domain;
}

static void map_test_page(struct smmu_api_x5h_fixture *fixture)
{
	uint64_t pa = fixture->pa;

	zassert_ok(iommu_map(&fixture->domains[0], pa, pa, TEST_PAGE_SIZE, &read_only),
		   "Test page must be in a Devicetree DMA pool");
}

static struct iommu_domain *map_with_optional_peer(struct smmu_api_x5h_fixture *fixture)
{
	struct iommu_domain *peer = &fixture->domains[MAX_DOMAINS];
	int ret = iommu_domain_create(test_stream.provider, &protected_domain, peer);

	if (ret == -ENOSPC) {
		map_test_page(fixture);
		return NULL;
	}
	/* Probe capacity with two empty domains; do not hold the second root during map. */
	zassert_ok(ret);
	zassert_ok(destroy_domain(peer));
	map_test_page(fixture);
	zassert_ok(iommu_domain_create(test_stream.provider, &protected_domain, peer));
	return peer;
}

ZTEST(smmu_api_x5h, test_get_capabilities)
{
	struct iommu_capabilities caps;

	zassert_ok(iommu_get_capabilities(test_stream.provider, &caps));
	zassert_true(caps.stage1 && caps.identity_only && caps.fault_callback);
	zassert_equal(caps.page_size, TEST_PAGE_SIZE);
	zassert_equal(caps.iova_bits, 32U);
	zassert_equal(caps.pa_bits, 32U);
	zassert_true(caps.sid_bits < 32U && caps.max_streams > 0U);
	zassert_equal(caps.max_domains, MAX_DOMAINS);
	zassert_true(caps.max_mappings_per_domain >= 1U && caps.table_pool_pages >= 1U);
}

ZTEST_F(smmu_api_x5h, test_domain_create)
{
	struct iommu_domain *domains = fixture->domains;
	size_t allocated = 0U;
	int ret;

	/* The shared page pool can exhaust before the configured domain limit. */
	for (; allocated < MAX_DOMAINS; ++allocated) {
		ret = iommu_domain_create(test_stream.provider, &protected_domain,
					  &domains[allocated]);
		if (ret == -ENOSPC) {
			break;
		}
		zassert_ok(ret);
	}
	zassert_true(allocated > 0U);
	ret = iommu_domain_create(test_stream.provider, &protected_domain, &domains[MAX_DOMAINS]);
	zassert_equal(ret, -ENOSPC);
}

ZTEST_F(smmu_api_x5h, test_domain_destroy)
{
	struct iommu_domain *domain = create_watched_domain(fixture);
	const struct iommu_domain stale = *domain;

	map_test_page(fixture);
	zassert_ok(set_attachment(fixture, true));
	zassert_equal(iommu_domain_destroy(domain), -EBUSY);
	zassert_ok(set_attachment(fixture, false));
	zassert_ok(set_callback(fixture, false));
	zassert_ok(destroy_domain(domain));
	zassert_ok(iommu_domain_create(test_stream.provider, &protected_domain, domain));
	zassert_equal(iommu_domain_destroy(&stale), -ENOENT);
}

ZTEST_F(smmu_api_x5h, test_attach)
{
	const struct iommu_stream_spec wrong = {.provider = DEVICE_GET(non_iommu)};
	struct iommu_stream_spec unknown = test_stream;
	struct iommu_capabilities caps;
	struct iommu_domain *domain = create_watched_domain(fixture);
	struct iommu_domain *peer = map_with_optional_peer(fixture);

	zassert_equal(iommu_attach(domain, &wrong, NULL), -EINVAL);
	zassert_ok(iommu_get_capabilities(test_stream.provider, &caps));
	zassert_true(caps.sid_bits < 32U);
	unknown.sid = UINT32_C(1) << caps.sid_bits;
	zassert_equal(iommu_attach(domain, &unknown, NULL), -EACCES);
	zassert_ok(set_attachment(fixture, true), "BSP must approve and quiesce the selected SID");
	zassert_equal(iommu_attach(domain, &test_stream, NULL), -EBUSY);
	if (peer != NULL) {
		zassert_equal(iommu_attach(peer, &test_stream, NULL), -EBUSY);
	}
}

ZTEST_F(smmu_api_x5h, test_detach)
{
	struct iommu_domain *domain = create_watched_domain(fixture);
	struct iommu_domain *peer = map_with_optional_peer(fixture);

	zassert_equal(iommu_detach(domain, &test_stream), -ENOENT);
	zassert_ok(set_attachment(fixture, true));
	if (peer != NULL) {
		zassert_equal(iommu_detach(peer, &test_stream), -ENOENT);
	}
	zassert_ok(set_attachment(fixture, false));
}

ZTEST_F(smmu_api_x5h, test_map)
{
	const uint64_t pa = fixture->pa;
	const uint64_t page = TEST_PAGE_SIZE;
	struct iommu_domain *domain = create_watched_domain(fixture);
	struct iommu_domain *peer;

	zassert_equal(iommu_map(domain, pa, pa, 0U, &read_only), -EINVAL);
	zassert_equal(iommu_map(domain, pa + 1U, pa + 1U, page, &read_only), -EINVAL);
	zassert_equal(iommu_map(domain, pa, pa, page - 1U, &read_only), -EINVAL);
	zassert_equal(iommu_map(domain, pa, pa, page, &(const struct iommu_map_attrs){0}), -EINVAL);
	zassert_equal(iommu_map(domain, pa ^ page, pa, page, &read_only), -ENOTSUP);
	zassert_equal(iommu_map(domain, TEST_PA_LIMIT - page, TEST_PA_LIMIT - page, 2U * page,
				&read_only), -EINVAL);

	peer = map_with_optional_peer(fixture);
	zassert_equal(iommu_map(domain, pa, pa, page, &read_write), -EEXIST);
	if (peer != NULL) {
		zassert_equal(iommu_map(peer, pa, pa, page, &read_only), -EEXIST);
	}
}

ZTEST_F(smmu_api_x5h, test_unmap)
{
	const uint64_t pa = fixture->pa;
	const uint64_t page = TEST_PAGE_SIZE;
	struct iommu_domain *domain = create_watched_domain(fixture);

	zassert_equal(iommu_unmap(domain, pa, page), -ENOENT);
	zassert_equal(iommu_unmap(domain, pa + 1U, page), -EINVAL);
	map_test_page(fixture);
	zassert_ok(set_attachment(fixture, true));
	zassert_ok(iommu_unmap(domain, pa, page));
}

ZTEST_F(smmu_api_x5h, test_fault_callback_set)
{
	struct iommu_domain *domain = &fixture->domains[0];
	struct iommu_domain stale;

	zassert_ok(iommu_domain_create(test_stream.provider, &protected_domain, domain));
	stale = *domain;
	zassert_ok(destroy_domain(domain));
	zassert_ok(iommu_domain_create(test_stream.provider, &protected_domain, domain));
	zassert_equal(iommu_fault_callback_set(&stale, count_fault, fixture), -ENOENT);
	zassert_ok(set_callback(fixture, true));
	zassert_ok(set_callback(fixture, false));
}

ZTEST_SUITE(smmu_api_x5h, NULL, api_setup, api_before, api_after, NULL);
#endif /* CONFIG_X5H_SMMU_API_BENCH */

ZTEST_SUITE(smmu_api, NULL, NULL, NULL, NULL, NULL);
