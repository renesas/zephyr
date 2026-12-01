/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/timing/timing.h>

#define TOLERANCE 0.1

#define MONOTONIC_READS 1000U

static uint64_t measure_busy_wait_ns(uint32_t wait_us)
{
	timing_t start, end;

	start = soc_timing_counter_get();
	k_busy_wait(wait_us);
	end = soc_timing_counter_get();

	return soc_timing_cycles_to_ns(soc_timing_cycles_get(&start, &end));
}

void *test_setup(void)
{
	soc_timing_init();

	return NULL;
}

static void test_before(void *fixture)
{
	ARG_UNUSED(fixture);

	soc_timing_start();
}

static void test_after(void *fixture)
{
	ARG_UNUSED(fixture);

	soc_timing_stop();
}

/* The counter frequency is known after init and both getters agree */
ZTEST(soc_timing, test_soc_timing_freq)
{
	uint64_t freq_hz = soc_timing_freq_get();

	zassert_true(freq_hz > 0U, "Counter frequency is zero");
	zassert_true(freq_hz <= UINT32_MAX, "Counter frequency %llu Hz out of range", freq_hz);
	zassert_equal(soc_timing_freq_get_mhz(), (uint32_t)(freq_hz / 1000000ULL), NULL);

	TC_PRINT("Timing counter frequency: %llu Hz\n", freq_hz);
}

/* A second init with the counter running keeps the counter and frequency */
ZTEST(soc_timing, test_soc_timing_reinit)
{
	uint64_t freq_hz = soc_timing_freq_get();
	timing_t before, after;
	uint64_t diff_ns;

	before = soc_timing_counter_get();
	soc_timing_init();
	after = soc_timing_counter_get();

	zassert_equal(soc_timing_freq_get(), freq_hz, "Frequency changed after re-init");

	/* Re-init must not reload the counter: elapsed time stays small */
	diff_ns = soc_timing_cycles_to_ns(soc_timing_cycles_get(&before, &after));
	zassert_true(diff_ns < NSEC_PER_SEC, "Counter reloaded by re-init (%llu ns)", diff_ns);
}

/* Back-to-back reads never go backwards */
ZTEST(soc_timing, test_soc_timing_monotonic)
{
	uint64_t max_step = soc_timing_freq_get() / 100U; /* 10 ms */
	uint64_t sum = 0U;
	timing_t first, prev, cur;

	first = soc_timing_counter_get();
	prev = first;

	for (uint32_t i = 0U; i < MONOTONIC_READS; i++) {
		uint64_t step;

		cur = soc_timing_counter_get();
		step = soc_timing_cycles_get(&prev, &cur);
		zassert_true(step <= max_step, "Counter went backwards at read %u (%llu cycles)", i,
			     step);
		sum += step;
		prev = cur;
	}

	zassert_equal(sum, soc_timing_cycles_get(&first, &cur), NULL);
	zassert_true(sum > 0U, "Counter did not advance over %u reads", MONOTONIC_READS);
}

/* Measured intervals scale with the requested wait */
ZTEST(soc_timing, test_soc_timing_durations)
{
	static const uint32_t waits_us[] = {100U, 1000U, 10000U, 100000U};

	for (size_t i = 0; i < ARRAY_SIZE(waits_us); i++) {
		uint64_t expected_ns = (uint64_t)waits_us[i] * NSEC_PER_USEC;
		uint64_t measured_ns = measure_busy_wait_ns(waits_us[i]);

		TC_PRINT("wait %u us: measured %llu ns\n", waits_us[i], measured_ns);
		zassert_within(measured_ns, expected_ns, expected_ns * TOLERANCE,
			       "wait %u us: measured %llu ns", waits_us[i], measured_ns);
	}
}

/* A stopped counter holds its value and resumes from it on start */
ZTEST(soc_timing, test_soc_timing_stop_start)
{
	timing_t stopped, held, resumed;
	uint64_t diff_ns;

	soc_timing_stop();

	stopped = soc_timing_counter_get();
	k_busy_wait(1000U);
	held = soc_timing_counter_get();
	zassert_equal(stopped, held, "Counter changed while stopped");

	soc_timing_start();

	/* The counter resumes from the held value, it is not reloaded */
	resumed = soc_timing_counter_get();
	diff_ns = soc_timing_cycles_get(&held, &resumed);
	diff_ns = soc_timing_cycles_to_ns(diff_ns);
	zassert_true(diff_ns < NSEC_PER_MSEC, "Counter did not resume (%llu ns)", diff_ns);

	/* And it runs again */
	diff_ns = measure_busy_wait_ns(1000U);
	zassert_within(diff_ns, NSEC_PER_MSEC, NSEC_PER_MSEC * TOLERANCE, NULL);
}

/* The generic timing API dispatches to the SoC implementation */
ZTEST(soc_timing, test_timing_api)
{
	timing_t start, end;
	uint64_t cycles, diff_ns;

	/* Hand the counter over to the generic API reference count */
	soc_timing_stop();

	timing_init();
	timing_start();

	zassert_equal(timing_freq_get(), soc_timing_freq_get(), NULL);
	zassert_equal(timing_freq_get_mhz(), soc_timing_freq_get_mhz(), NULL);

	start = timing_counter_get();
	k_busy_wait(1000U);
	end = timing_counter_get();

	cycles = timing_cycles_get(&start, &end);
	zassert_equal(cycles, soc_timing_cycles_get(&start, &end), NULL);

	diff_ns = timing_cycles_to_ns(cycles);
	zassert_within(diff_ns, NSEC_PER_MSEC, NSEC_PER_MSEC * TOLERANCE, NULL);
	zassert_equal(timing_cycles_to_ns_avg(cycles, 2U), soc_timing_cycles_to_ns_avg(cycles, 2U),
		      NULL);

	timing_stop();
}

ZTEST_SUITE(soc_timing, NULL, test_setup, test_before, test_after, NULL);
