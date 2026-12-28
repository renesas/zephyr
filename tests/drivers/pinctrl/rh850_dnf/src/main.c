/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/pinctrl.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>
#include <bsp_api.h>
#include <r_ioport_api.h>

#define PINCTRL_STATE_SHARED (PINCTRL_STATE_PRIV_START + 0U)
#define PINCTRL_STATE_NOEDGE (PINCTRL_STATE_PRIV_START + 1U)
#define PINCTRL_STATE_FCLA   (PINCTRL_STATE_PRIV_START + 2U)

/*
 * Signals and registers under test, matching the board overlay. Parts without
 * TAUD and TAPA use the ERRORIN inputs and SENT0RX, which has no edge detector.
 */
#if defined(BSP_FEATURE_TAUD_IS_AVAILABLE) && (BSP_FEATURE_TAUD_IS_AVAILABLE == 0U)
#define TEST_SIG_DEFAULT   IOPORT_FILTER_SIGNAL_ERRORIN0
#define TEST_SIG_SHARED    IOPORT_FILTER_SIGNAL_ERRORIN1
#define TEST_SIG_FCLA      IOPORT_FILTER_SIGNAL_SENT0RX
#define TEST_FCLA_EDGE     IOPORT_FILTER_DETECTION_DISABLE_EDGE
#define TEST_GROUP_DNFACTL (R_DNFACTL->DNFACTL_ECM)
#define TEST_GROUP_DNFAEN  (R_DNFACTL->DNFAEN_ECM)
#define TEST_DEFAULT_BIT   0U
#define TEST_SHARED_BIT    1U
#define TEST_NOEDGE_BIT    2U
#define TEST_FCLA_DNFACTL  (R_DNFACTL->DNFACTL_RSENT_0)
#define TEST_FCLA_FCLACTL  (R_DNFACTL->FCLACTL0_RSENT_0)
#define TEST_FCLA_DNFAEN   (R_DNFACTL->DNFAEN_RSENT_0)
#else
#define TEST_SIG_DEFAULT   IOPORT_FILTER_SIGNAL_TAUD0I6
#define TEST_SIG_SHARED    IOPORT_FILTER_SIGNAL_TAUD0I7
#define TEST_SIG_FCLA      IOPORT_FILTER_SIGNAL_INTTAPA0ESO_TAPA0ESO
#define TEST_FCLA_EDGE     IOPORT_FILTER_DETECTION_FALLING_EDGE
#define TEST_GROUP_DNFACTL (R_DNFACTL->DNFACTL_TAUD0)
#define TEST_GROUP_DNFAEN  (R_DNFACTL->DNFAEN_TAUD0)
#define TEST_DEFAULT_BIT   6U
#define TEST_SHARED_BIT    7U
#define TEST_NOEDGE_BIT    5U
#define TEST_FCLA_DNFACTL  (R_DNFACTL->DNFACTL_TAPA)
#define TEST_FCLA_FCLACTL  (R_DNFACTL->FCLACTL0_TAPA)
#define TEST_FCLA_DNFAEN   (R_DNFACTL->DNFAEN_TAPA)
#endif

#define TEST_DEVICE DT_NODELABEL(test_device)
PINCTRL_DT_DEFINE(TEST_DEVICE);

/* DNFACTL: NFSTS (sample count - 2) in bits 6:5, PRS (log2 of divider) in bits 2:0 */
#define DNFACTL_VALUE(samples, div_log2) ((uint8_t)((((samples) - 2U) << 5U) | (div_log2)))
/* FCLACTL: BYPS in bit 7, INTR in bits 2:0 */
#define FCLACTL_VALUE(bypass, intr)      ((uint8_t)(((bypass) << 7U) | (intr)))

ZTEST(pinctrl_rh850_dnf, test_dt_extract)
{
	const struct pinctrl_dev_config *pcfg = PINCTRL_DT_DEV_CONFIG_GET(TEST_DEVICE);
	const struct pinctrl_state *scfg;

	zassert_equal(pcfg->state_cnt, 4U);

	scfg = &pcfg->states[0];
	zassert_equal(scfg->id, PINCTRL_STATE_DEFAULT);
	zassert_equal(scfg->pin_cnt, 1U);
	zassert_not_equal(scfg->pins[0].dnf_sig & RH850_DNF_VALID, 0U);
	zassert_equal(RH850_DNF_IDX(scfg->pins[0].dnf_sig), TEST_SIG_DEFAULT);
	zassert_equal(FIELD_GET(RH850_DNF_CFG_SAMPLES_MSK, scfg->pins[0].dnf_cfg),
		      IOPORT_FILTER_SAMPLE_3);
	zassert_equal(FIELD_GET(RH850_DNF_CFG_DIV_MSK, scfg->pins[0].dnf_cfg),
		      IOPORT_FILTER_CLOCK_DIV_16);
	zassert_equal(FIELD_GET(RH850_DNF_CFG_EDGE_MSK, scfg->pins[0].dnf_cfg),
		      IOPORT_FILTER_DETECTION_DISABLE_EDGE);
	zassert_equal(FIELD_GET(RH850_DNF_CFG_BYPASS_MSK, scfg->pins[0].dnf_cfg),
		      IOPORT_FILTER_SELECT_SIGNAL);

	scfg = &pcfg->states[1];
	zassert_equal(scfg->id, PINCTRL_STATE_SHARED);
	zassert_equal(RH850_DNF_IDX(scfg->pins[0].dnf_sig), TEST_SIG_SHARED);

	scfg = &pcfg->states[2];
	zassert_equal(scfg->id, PINCTRL_STATE_NOEDGE);
	zassert_equal(FIELD_GET(RH850_DNF_CFG_EDGE_MSK, scfg->pins[0].dnf_cfg),
		      IOPORT_FILTER_DETECTION_RISING_EDGE);

	scfg = &pcfg->states[3];
	zassert_equal(scfg->id, PINCTRL_STATE_FCLA);
	zassert_equal(RH850_DNF_IDX(scfg->pins[0].dnf_sig),
		      TEST_SIG_FCLA);
	zassert_equal(FIELD_GET(RH850_DNF_CFG_EDGE_MSK, scfg->pins[0].dnf_cfg),
		      TEST_FCLA_EDGE);
	zassert_equal(FIELD_GET(RH850_DNF_CFG_BYPASS_MSK, scfg->pins[0].dnf_cfg),
		      IOPORT_FILTER_SELECT_BYPASS_SIGNAL);
}

/* The group steps depend on each other: the three signals share one DNFACTL register */
ZTEST(pinctrl_rh850_dnf, test_apply)
{
	const struct pinctrl_dev_config *pcfg = PINCTRL_DT_DEV_CONFIG_GET(TEST_DEVICE);
	int ret;

	ret = pinctrl_apply_state(pcfg, PINCTRL_STATE_DEFAULT);
	zassert_equal(ret, 0, "default state: %d", ret);
	zassert_equal(TEST_GROUP_DNFACTL, DNFACTL_VALUE(3U, 4U));
	zassert_not_equal(TEST_GROUP_DNFAEN & BIT(TEST_DEFAULT_BIT), 0U);

	/* The last configured signal of a group sets DNFACTL for the group */
	ret = pinctrl_apply_state(pcfg, PINCTRL_STATE_SHARED);
	zassert_equal(ret, 0, "shared state: %d", ret);
	zassert_equal(TEST_GROUP_DNFACTL, DNFACTL_VALUE(4U, 4U));
	zassert_not_equal(TEST_GROUP_DNFAEN & BIT(TEST_SHARED_BIT), 0U);
	zassert_not_equal(TEST_GROUP_DNFAEN & BIT(TEST_DEFAULT_BIT), 0U,
			  "default signal filter disabled");

	/* renesas,dnf-edge on a signal without FCLACTL does not fail the state */
	ret = pinctrl_apply_state(pcfg, PINCTRL_STATE_NOEDGE);
	zassert_equal(ret, 0, "noedge state: %d", ret);
	zassert_equal(TEST_GROUP_DNFACTL, DNFACTL_VALUE(4U, 4U));
	zassert_not_equal(TEST_GROUP_DNFAEN & BIT(TEST_NOEDGE_BIT), 0U);

	/* Signal with bypass support: sampling in DNFACTL, bypass and edge detection in FCLACTL */
	ret = pinctrl_apply_state(pcfg, PINCTRL_STATE_FCLA);
	zassert_equal(ret, 0, "fcla state: %d", ret);
	zassert_equal(TEST_FCLA_DNFACTL, DNFACTL_VALUE(5U, 1U));
	zassert_equal(TEST_FCLA_FCLACTL, FCLACTL_VALUE(1U, (uint8_t)TEST_FCLA_EDGE));
	zassert_not_equal(TEST_FCLA_DNFAEN & BIT(0), 0U);
}

ZTEST_SUITE(pinctrl_rh850_dnf, NULL, NULL, NULL, NULL, NULL);
