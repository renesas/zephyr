/*
 * SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include "arm_smmu_v3_priv.h"

#include <zephyr/ztest.h>

#define MMIO_BASE  UINT32_C(0x10000000)
#define ARENA_PA   UINT32_C(0x20000000)
#define DATA_PA    UINT32_C(0x40000000)
#define DATA_SIZE  (28U * 1024U * 1024U)
#define SID_A      UINT32_C(0xe0001)
#define SID_B      UINT32_C(0xe0041)
#define UNKNOWN_ID 0xfeU

static const struct iommu_domain_config protected_domain = {.type = IOMMU_DOMAIN_PROTECTED};
static const struct iommu_map_attrs read_write = {
	.access = IOMMU_MAP_READ | IOMMU_MAP_WRITE,
	.memory_type = IOMMU_MEMORY_NORMAL_NC,
};

struct mock_gate {
	unsigned int holds;
	bool held;
	bool permitted;
	bool refuse;
	bool blocked;
};

static uint32_t registers[SMMU_EVTQ_CONS / sizeof(uint32_t) + 1U];
static struct smmu_arena arena;
static bool refuse_enable;
static bool refuse_disable;
static unsigned int work_requests;
static unsigned int tlbi_requests;
static size_t delivered;
static size_t status_delivered;
static struct iommu_status reported_status;

extern int mock_hold_error;
extern bool mock_claimed;
extern unsigned int mock_claim_releases;

static uintptr_t mock_mmio_get(const struct device *dev)
{
	ARG_UNUSED(dev);
	return MMIO_BASE;
}

static uint32_t mock_read32(uintptr_t address)
{
	return registers[(address - MMIO_BASE) / sizeof(uint32_t)];
}

static void mock_write32(uint32_t value, uintptr_t address)
{
	switch (address - MMIO_BASE) {
	case SMMU_GBPA:
		value &= ~SMMU_GBPA_UPDATE;
		break;
	case SMMU_CR0:
		if ((value != 0U || !refuse_disable) &&
		    ((value & SMMU_CR0_SMMUEN) == 0U || !refuse_enable)) {
			registers[SMMU_CR0ACK / sizeof(uint32_t)] = value;
		}
		break;
	case SMMU_IRQ_CTRL:
		registers[SMMU_IRQ_CTRLACK / sizeof(uint32_t)] = value;
		break;
	case SMMU_CMDQ_PROD: {
		uint32_t cons = registers[SMMU_CMDQ_CONS / sizeof(uint32_t)];

		while (cons != value) {
			const struct smmu_cmd *cmd = &arena.cmdq[cons & SMMU_CMDQ_INDEX_MASK];

			if ((sys_le64_to_cpu(cmd->w[0]) & 0xffU) == SMMU_CMD_TLBI_NH_ASID) {
				++tlbi_requests;
			}
			cons = (cons + 1U) & SMMU_CMDQ_PTR_MASK;
		}
		registers[SMMU_CMDQ_CONS / sizeof(uint32_t)] = value;
		break;
	}
	default:
		break;
	}
	registers[(address - MMIO_BASE) / sizeof(uint32_t)] = value;
}

static int mock_work_schedule(struct k_work_delayable *work, k_timeout_t delay)
{
	ARG_UNUSED(work);
	ARG_UNUSED(delay);
	++work_requests;
	return 1;
}

/* Run the actual driver with a deterministic register model and work step. */
#undef DEVICE_MMIO_GET
#undef DEVICE_MMIO_MAP
#undef sys_read32
#undef sys_write32
#define DEVICE_MMIO_GET(dev)       mock_mmio_get(dev)
#define DEVICE_MMIO_MAP(dev, mode) ARG_UNUSED(dev)
#define sys_read32                 mock_read32
#define sys_write32                mock_write32
#define k_work_schedule            mock_work_schedule
#define k_work_reschedule          mock_work_schedule
#include "arm_smmu_v3.c"

static const struct smmu_range pools[] = {{DATA_PA, DATA_SIZE}};
static const uint32_t sids[] = {SID_A, SID_B};
static const struct smmu_config mock_config = {
	.aperture = sizeof(registers),
	.arena = &arena,
	.arena_region = {ARENA_PA, sizeof(arena)},
	.dma_pools = pools,
	.pool_count = ARRAY_SIZE(pools),
	.stream_ids = sids,
	.stream_count = ARRAY_SIZE(sids),
};
static struct smmu_data mock_data;

DEVICE_DEFINE(mock_smmu, "mock_smmu", NULL, NULL, &mock_data, &mock_config, POST_KERNEL, 99,
	      &smmu_driver_api);

static const struct device *const smmu = DEVICE_GET(mock_smmu);
static const struct iommu_stream_spec stream_a = {.provider = DEVICE_GET(mock_smmu), .sid = SID_A};
static const struct iommu_stream_spec stream_b = {.provider = DEVICE_GET(mock_smmu), .sid = SID_B};

static void reset_model(void *fixture)
{
	ARG_UNUSED(fixture);
	memset(&mock_data, 0, sizeof(mock_data));
	memset(registers, 0, sizeof(registers));
	registers[SMMU_IDR0 / sizeof(uint32_t)] = SMMU_IDR0_S1P | (2U << 2) | (1U << 27);
	registers[SMMU_IDR1 / sizeof(uint32_t)] = 20U | (SMMU_EVTQ_LOG2 << 16) | (4U << 21);
	registers[SMMU_IDR5 / sizeof(uint32_t)] = SMMU_IDR5_GRAN4K;
	work_requests = 0U;
	tlbi_requests = 0U;
	delivered = 0U;
	status_delivered = 0U;
	mock_hold_error = 0;
	mock_claimed = false;
	mock_claim_releases = 0U;
	refuse_enable = false;
	refuse_disable = false;
}

static void work_step(void)
{
	smmu_event_work(&mock_data.event_work.work);
}

static void push_event(uint32_t sid, uint8_t id)
{
	uint32_t *prod = &registers[SMMU_EVTQ_PROD / sizeof(uint32_t)];
	uint32_t cons = registers[SMMU_EVTQ_CONS / sizeof(uint32_t)];
	uint32_t count = (*prod - cons) & SMMU_EVTQ_PTR_MASK;

	if (count == SMMU_EVTQ_ENTRIES || ((*prod ^ cons) & SMMU_EVTQ_OVERFLOW) != 0U) {
		uint32_t overflow = (cons ^ SMMU_EVTQ_OVERFLOW) & SMMU_EVTQ_OVERFLOW;

		*prod = (*prod & SMMU_EVTQ_PTR_MASK) | overflow;
		return;
	}
	arena.evtq[*prod & SMMU_EVTQ_INDEX_MASK].w[0] = sys_cpu_to_le64(((uint64_t)sid << 32) | id);
	*prod = (*prod & SMMU_EVTQ_OVERFLOW) | ((*prod + 1U) & SMMU_EVTQ_PTR_MASK);
}

static int mock_quiesce(void *context)
{
	struct mock_gate *gate = context;

	zassert_false(gate->held);
	if (gate->refuse) {
		return -EBUSY;
	}
	gate->held = true;
	++gate->holds;
	return 0;
}

static void mock_release(void *context, bool permit)
{
	struct mock_gate *gate = context;

	zassert_true(gate->held);
	gate->held = false;
	gate->permitted = permit;
}

static void mock_block(void *context)
{
	struct mock_gate *gate = context;

	gate->blocked = true;
	gate->permitted = false;
}

static void attach_stream(const struct iommu_domain *domain, const struct iommu_stream_spec *spec,
			  struct mock_gate *gate)
{
	static const struct iommu_consumer_ops ops = {
		.quiesce = mock_quiesce,
		.release = mock_release,
		.block = mock_block,
	};
	const struct iommu_consumer consumer = {.ops = &ops, .context = gate};

	zassert_ok(iommu_attach(domain, spec, &consumer));
	zassert_true(gate->permitted);
}

static void receive_fault(const struct iommu_domain *domain, const struct iommu_fault *fault,
			  void *user)
{
	const struct iommu_domain *expected = user;
	struct iommu_status status;

	zassert_equal(domain->slot, expected->slot);
	zassert_equal(status_delivered, 0U);
	zassert_equal(fault->sequence, ++delivered);
	zassert_ok(iommu_get_status(domain->provider, &status));
	zassert_false(status.online);
	zassert_true(status.hardware_blocked);
}

static void receive_status(const struct device *dev, const struct iommu_status *status, void *user)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user);
	reported_status = *status;
	++status_delivered;
}

ZTEST(arm_smmu_v3_mock, test_evtq_startup_overflow)
{
	struct iommu_domain domain;
	struct iommu_status status;

	zassert_ok(smmu_init(smmu));
	zassert_equal(work_requests, 1U);
	zassert_equal(registers[SMMU_EVTQ_BASE_LO / sizeof(uint32_t)] & 0x1fU, SMMU_EVTQ_LOG2);
	zassert_equal(registers[SMMU_CMDQ_BASE_LO / sizeof(uint32_t)] & 0x1fU, SMMU_CMDQ_LOG2);
	for (size_t i = 0; i < SMMU_EVTQ_ENTRIES + 1U; ++i) {
		push_event(SID_A, SMMU_EVT_BAD_STE);
	}
	work_step();
	zassert_equal(mock_data.event_count, SMMU_EVTQ_ENTRIES);
	zassert_ok(iommu_get_status(smmu, &status));
	zassert_true(status.online);
	zassert_ok(iommu_domain_create(smmu, &protected_domain, &domain));
	zassert_ok(iommu_domain_destroy(&domain));
}

ZTEST(arm_smmu_v3_mock, test_evtq_size_rejected_when_unsupported)
{
	registers[SMMU_IDR1 / sizeof(uint32_t)] &= ~(0x1fU << 16);
	zassert_equal(smmu_init(smmu), -ENOTSUP);
	zassert_equal(work_requests, 0U);
	zassert_equal(mock_claim_releases, 1U);
	zassert_false(mock_claimed);
}

ZTEST(arm_smmu_v3_mock, test_init_retry_blocks_on_runtime_failure)
{
	struct iommu_domain domain;
	struct iommu_status status;
	struct mock_gate gate = {0};

	refuse_enable = true;
	zassert_equal(smmu_init(smmu), -ETIMEDOUT);
	zassert_false(mock_claimed);
	zassert_equal(mock_claim_releases, 1U);
	zassert_equal(work_requests, 0U);

	refuse_enable = false;
	zassert_ok(smmu_init(smmu));
	zassert_ok(iommu_get_status(smmu, &status));
	zassert_true(status.online);
	zassert_equal(status.error, 0);
	zassert_equal(work_requests, 1U);
	zassert_ok(iommu_domain_create(smmu, &protected_domain, &domain));
	attach_stream(&domain, &stream_a, &gate);
	zassert_ok(iommu_status_callback_set(smmu, receive_status, NULL));

	registers[SMMU_GERROR / sizeof(uint32_t)] = BIT(0);
	work_step();
	zassert_true(gate.blocked);
	zassert_equal(status_delivered, 1U);
	zassert_false(reported_status.online);
	zassert_true(reported_status.hardware_blocked);
	zassert_true(reported_status.masters_drained);
	zassert_equal(reported_status.error, -EIO);
	zassert_equal(mock_claim_releases, 1U);
}

ZTEST(arm_smmu_v3_mock, test_init_failure_retains_unconfirmed_bank)
{
	refuse_enable = true;
	refuse_disable = true;
	zassert_equal(smmu_init(smmu), -ETIMEDOUT);
	zassert_true(mock_claimed);
	zassert_equal(mock_claim_releases, 0U);

	refuse_enable = false;
	refuse_disable = false;
	zassert_equal(smmu_init(smmu), -EIO);
	zassert_true(mock_claimed);
	zassert_equal(work_requests, 0U);
}

ZTEST(arm_smmu_v3_mock, test_evtq_overflow_reports_retained_records_then_offline)
{
	struct iommu_domain domain;
	struct mock_gate first = {0};
	struct mock_gate second = {0};

	zassert_ok(smmu_init(smmu));
	zassert_ok(iommu_domain_create(smmu, &protected_domain, &domain));
	attach_stream(&domain, &stream_a, &first);
	attach_stream(&domain, &stream_b, &second);
	zassert_ok(iommu_fault_callback_set(&domain, receive_fault, &domain));
	zassert_ok(iommu_status_callback_set(smmu, receive_status, NULL));
	for (size_t i = 0; i < SMMU_EVTQ_ENTRIES; ++i) {
		push_event(SID_A, SMMU_EVT_TRANSLATION);
	}
	zassert_ok(smmu_event_boundary(smmu));
	zassert_equal(k_msgq_num_used_get(&mock_data.deliveries), SMMU_EVTQ_ENTRIES);
	for (size_t i = 0; i < SMMU_EVTQ_ENTRIES + 1U; ++i) {
		push_event(SID_B, SMMU_EVT_PERMISSION);
	}
	mock_hold_error = -ENOTSUP;
	work_step();
	zassert_equal(delivered, 2U * SMMU_EVTQ_ENTRIES);
	zassert_equal(status_delivered, 1U);
	zassert_equal(reported_status.error, -EOVERFLOW);
	zassert_false(reported_status.online);
	zassert_true(reported_status.hardware_blocked);
	zassert_false(reported_status.masters_drained);
	zassert_true(first.blocked && second.blocked);
	zassert_equal(registers[SMMU_CR0ACK / sizeof(uint32_t)], 0U);
	zassert_equal(iommu_domain_destroy(&domain), -EIO);
	work_step();
	zassert_equal(status_delivered, 1U);
}

ZTEST(arm_smmu_v3_mock, test_fatal_event_with_full_backlog)
{
	struct iommu_domain first_domain;
	struct iommu_domain second_domain;
	struct mock_gate first = {0};
	struct mock_gate second = {0};
	struct iommu_status status;

	zassert_ok(smmu_init(smmu));
	zassert_ok(iommu_domain_create(smmu, &protected_domain, &first_domain));
	zassert_ok(iommu_domain_create(smmu, &protected_domain, &second_domain));
	attach_stream(&first_domain, &stream_a, &first);
	zassert_ok(iommu_fault_callback_set(&first_domain, receive_fault, &first_domain));
	zassert_ok(iommu_status_callback_set(smmu, receive_status, NULL));
	for (size_t i = 0; i < SMMU_EVTQ_ENTRIES; ++i) {
		push_event(SID_A, SMMU_EVT_TRANSLATION);
	}
	attach_stream(&second_domain, &stream_b, &second);
	zassert_equal(k_msgq_num_used_get(&mock_data.deliveries), SMMU_EVTQ_ENTRIES);
	push_event(SID_A, SMMU_EVT_BAD_CD);

	zassert_equal(iommu_detach(&second_domain, &stream_b), -EIO);
	zassert_ok(iommu_get_status(smmu, &status));
	zassert_false(status.online);
	zassert_true(status.hardware_blocked);
	zassert_equal(status.error, -EIO);
	zassert_true(first.blocked && second.blocked);
	zassert_equal(registers[SMMU_CR0ACK / sizeof(uint32_t)], 0U);
	zassert_equal(delivered, 0U);
	zassert_equal(status_delivered, 0U);

	work_step();
	zassert_equal(delivered, SMMU_EVTQ_ENTRIES + 1U);
	zassert_equal(status_delivered, 1U);
	zassert_equal(reported_status.error, -EIO);
}

ZTEST(arm_smmu_v3_mock, test_unknown_event_from_unowned_sid)
{
	struct iommu_domain domain;
	struct mock_gate consumer = {0};
	struct iommu_status status;

	zassert_ok(smmu_init(smmu));
	zassert_ok(iommu_domain_create(smmu, &protected_domain, &domain));
	attach_stream(&domain, &stream_a, &consumer);
	push_event(SID_B, UNKNOWN_ID);
	work_step();
	zassert_equal(mock_data.event_count, 1U);
	zassert_ok(iommu_get_status(smmu, &status));
	zassert_true(status.online);
	push_event(SID_A, UNKNOWN_ID);
	work_step();
	zassert_ok(iommu_get_status(smmu, &status));
	zassert_equal(status.error, -EIO);
	zassert_true(consumer.blocked);
}

ZTEST(arm_smmu_v3_mock, test_failed_hardware_block_is_reported)
{
	struct iommu_domain domain;
	struct mock_gate consumer = {0};

	zassert_ok(smmu_init(smmu));
	zassert_ok(iommu_domain_create(smmu, &protected_domain, &domain));
	attach_stream(&domain, &stream_a, &consumer);
	zassert_ok(iommu_status_callback_set(smmu, receive_status, NULL));
	refuse_disable = true;
	mock_hold_error = -EBUSY;
	registers[SMMU_GERROR / sizeof(uint32_t)] = BIT(0);
	work_step();
	zassert_equal(status_delivered, 1U);
	zassert_false(reported_status.hardware_blocked);
	zassert_false(reported_status.masters_drained);
	zassert_true(consumer.blocked);
}

static uint64_t read_leaf(const union smmu_page *root, uint64_t addr)
{
	uint64_t pte = sys_le64_to_cpu(root->pte[(addr >> 30) & 3U]);
	union smmu_page *table = smmu_page_at_pa(smmu, pte & SMMU_PT_ADDR_MASK, SMMU_PAGE_PT);

	zassert_not_null(table);
	pte = sys_le64_to_cpu(table->pte[(addr >> 21) & 0x1ffU]);
	table = smmu_page_at_pa(smmu, pte & SMMU_PT_ADDR_MASK, SMMU_PAGE_PT);
	zassert_not_null(table);
	return sys_le64_to_cpu(table->pte[(addr >> 12) & 0x1ffU]);
}

ZTEST(arm_smmu_v3_mock, test_unmap_without_a_second_tree)
{
	const uint64_t hole = DATA_PA + DATA_SIZE / 2U;
	struct iommu_domain domain;
	struct mock_gate first = {0};
	struct mock_gate second = {0};
	struct smmu_domain_slot *slot;
	const union smmu_page *root;
	unsigned int tlbi_before;

	zassert_ok(smmu_init(smmu));
	zassert_ok(iommu_domain_create(smmu, &protected_domain, &domain));
	zassert_ok(iommu_map(&domain, DATA_PA, DATA_PA, DATA_SIZE, &read_write));
	attach_stream(&domain, &stream_a, &first);
	attach_stream(&domain, &stream_b, &second);
	slot = &mock_data.domains[domain.slot];
	root = slot->root;
	tlbi_before = tlbi_requests;

	second.refuse = true;
	zassert_equal(iommu_unmap(&domain, hole, SMMU_PAGE_SIZE), -EBUSY);
	zassert_true((read_leaf(root, hole) & SMMU_PT_VALID) != 0U);
	zassert_true(first.permitted && !first.held);
	zassert_equal(tlbi_requests, tlbi_before);

	second.refuse = false;
	zassert_ok(iommu_unmap(&domain, hole, SMMU_PAGE_SIZE));
	zassert_equal(tlbi_requests, tlbi_before + 1U);
	zassert_equal_ptr(slot->root, root);
	zassert_equal(slot->map_count, 2U);
	zassert_equal(read_leaf(root, hole) & SMMU_PT_VALID, 0U);
	zassert_true((read_leaf(root, hole - SMMU_PAGE_SIZE) & SMMU_PT_VALID) != 0U);
	zassert_true((read_leaf(root, hole + SMMU_PAGE_SIZE) & SMMU_PT_VALID) != 0U);
	zassert_true(first.permitted && second.permitted);
	zassert_ok(iommu_unmap(&domain, DATA_PA, hole - DATA_PA));
	zassert_ok(iommu_unmap(&domain, hole + SMMU_PAGE_SIZE,
			       DATA_PA + DATA_SIZE - hole - SMMU_PAGE_SIZE));
	zassert_equal(slot->map_count, 0U);
	zassert_equal(root->pte[DATA_PA >> 30], 0U);
	zassert_ok(iommu_map(&domain, DATA_PA, DATA_PA, DATA_SIZE, &read_write));
	zassert_ok(iommu_detach(&domain, &stream_a));
	zassert_ok(iommu_detach(&domain, &stream_b));
	zassert_false(first.permitted || second.permitted);
	zassert_ok(iommu_domain_destroy(&domain));
}

ZTEST(arm_smmu_v3_mock, test_rejects_unsupported_domain_and_mapping_modes)
{
	const struct iommu_domain_config bypass = {.type = IOMMU_DOMAIN_BYPASS};
	const struct iommu_map_attrs mmio = {
		.access = IOMMU_MAP_READ,
		.memory_type = IOMMU_MEMORY_DEVICE,
	};
	const struct iommu_map_attrs write_only = {
		.access = IOMMU_MAP_WRITE,
		.memory_type = IOMMU_MEMORY_NORMAL_NC,
	};
	const struct iommu_consumer incomplete = {0};
	struct iommu_domain domain;

	zassert_ok(smmu_init(smmu));
	zassert_equal(iommu_domain_create(smmu, &bypass, &domain), -ENOTSUP);
	zassert_ok(iommu_domain_create(smmu, &protected_domain, &domain));
	zassert_equal(iommu_map(&domain, DATA_PA, DATA_PA, SMMU_PAGE_SIZE, &mmio),
		      -ENOTSUP);
	zassert_equal(iommu_map(&domain, DATA_PA, DATA_PA, SMMU_PAGE_SIZE, &write_only),
		      -ENOTSUP);
	zassert_equal(iommu_attach(&domain, &stream_a, &incomplete), -EINVAL);
	zassert_equal(iommu_attach(&domain, &stream_a, NULL), -ENOTSUP);
	zassert_ok(iommu_domain_destroy(&domain));
}

ZTEST_SUITE(arm_smmu_v3_mock, NULL, NULL, reset_model, NULL, NULL);
