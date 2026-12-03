/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Renesas R-Car SCU driver tests.
 *
 * The tests call the public SCU API on the devicetree node aliased as
 * "test-scu" and read the SCU and Audio-DMACpp registers back to check
 * the programmed values against the hardware manual.
 *
 * No audio stream is required. Only SRC instances are started (without
 * Audio-DMACpp), and Audio-DMACpp channels are configured but never
 * enabled, so no bus transfer is issued.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <renesas_rcar_scu.h>
#include <zephyr/sys/printk.h>
#include <zephyr/ztest.h>

#include <r_scu.h>

#define TEST_SCU_NODE DT_ALIAS(test_scu)
#define TEST_SCU_UNIT DT_PROP(TEST_SCU_NODE, channel)

/* SRC0 supports up to 8 channels, SRC2 is stereo only. */
#define TEST_SRC_MULTI  0U
#define TEST_SRC_STEREO 2U
#define TEST_SRC_OTHER  5U
#define TEST_CMD        0U

#define TEST_ALL_RESOURCES                                                                         \
	{                                                                                          \
		.src_mask = RCAR_SCU_SRC_MASK_ALL,                                                 \
		.cmd_mask = RCAR_SCU_CMD_MASK_ALL,                                                 \
	}

static const struct device *const scu = DEVICE_DT_GET(TEST_SCU_NODE);

static R_SCU_Type *scu_regs(void)
{
	return R_SCU(TEST_SCU_UNIT);
}

/*
 * Audio-DMACpp instances connected to each SCU, in slot order, written
 * from the hardware layout (not taken from the HAL):
 *   SCU0: Audio-DMACpp00, Audio-DMACpp10, Audio-DMACpp12 (to SSIU1)
 *   SCU1: Audio-DMACpp01, Audio-DMACpp11, Audio-DMACpp02 (to SSIU0)
 */
static const uintptr_t um_dmacpp_base[2][RCAR_SCU_DMACPP_INSTANCE_COUNT] = {
	{0xEC740000U, 0xEC760000U, 0xEC7A0000U},
	{0xED740000U, 0xED760000U, 0xEC780000U},
};

/*
 * Audio-DMACpp slots whose node is enabled in the devicetree. The driver switches on the
 * clock of the enabled nodes only, so a slot of a disabled node is refused with -ENODEV.
 */
#define TEST_SLOT_ENABLED(slot)                                                                    \
	DT_NODE_HAS_STATUS_OKAY(DT_PHANDLE_BY_IDX(TEST_SCU_NODE, renesas_audio_dmacpps, slot))

static const bool slot_enabled[RCAR_SCU_DMACPP_INSTANCE_COUNT] = {
	TEST_SLOT_ENABLED(0),
	TEST_SLOT_ENABLED(1),
	TEST_SLOT_ENABLED(2),
};

static R_AUDIO_DMACPP_Type *dmacpp_slot_regs(uint8_t slot)
{
	return (R_AUDIO_DMACPP_Type *)um_dmacpp_base[TEST_SCU_UNIT][slot];
}

/* SSI[i]_[5]_BUSIFp (H'EC40_5000 for SSIU0) and SRC out port. */
#define TEST_SSI5_BUSIF_ADDR ((TEST_SCU_UNIT == 0) ? 0xEC405000U : 0xED405000U)
#define TEST_SSI5_BUSIF_REQ  0x0EU
#define TEST_SRC0_OUT_ADDR   ((TEST_SCU_UNIT == 0) ? 0xEC304000U : 0xED304000U)
#define TEST_SRC0_OUT_REQ    0x2DU

/* SSIU data port base of group i. */
#define TEST_SSIU_PDMA(i) (((i) == 0) ? 0xEC400000U : 0xED400000U)

static struct rcar_scu_src_config src_config_default(void)
{
	struct rcar_scu_src_config config = {
		.input_rate_hz = 48000U,
		.output_rate_hz = 48000U,
		.channels = 2U,
		.bit_width = 24U,
		.synchronous = false,
		.zero_on_underflow = true,
		.dvc_bypass = true,
		.channel_map = {0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U},
		.input_timing = {.source = RCAR_SCU_TIMING_AUDIO_CLKA},
		.output_timing = {.source = RCAR_SCU_TIMING_AUDIO_CLKA},
	};

	return config;
}

static struct rcar_scu_cmd_config cmd_config_default(enum rcar_scu_cmd_case cmd_case)
{
	struct rcar_scu_cmd_config config = {0};

	config.cmd_case = cmd_case;
	config.output_timing.source = RCAR_SCU_TIMING_AUDIO_CLKA;

	for (uint8_t input = 0U; input < RCAR_SCU_CTU_INPUT_COUNT; input++) {
		config.input_select[input] = input;
		config.ctu[input].channels = 2U;
	}

	config.mix.channels = 2U;
	config.dvc.channels = 2U;
	config.dvc.bit_width = RCAR_SCU_BIT_WIDTH_24;

	return config;
}

static void scu_before(void *fixture)
{
	const struct rcar_scu_resource_set all = TEST_ALL_RESOURCES;

	ARG_UNUSED(fixture);

	/* Every test starts from stopped, unconfigured SRC and CMD blocks. */
	(void)rcar_scu_stop(scu, &all);
	(void)rcar_scu_reset(scu, &all);
}

ZTEST(rcar_scu, test_device_ready)
{
	zassert_true(device_is_ready(scu), "SCU device %s is not ready", scu->name);
}

ZTEST(rcar_scu, test_invalid_arguments)
{
	struct rcar_scu_src_config src = src_config_default();
	struct rcar_scu_cmd_config cmd = cmd_config_default(RCAR_SCU_CMD_CASE_CTU_MIX_DVC);
	const struct rcar_scu_resource_set bad_src = {.src_mask = BIT(RCAR_SCU_SRC_COUNT)};
	const struct rcar_scu_resource_set bad_cmd = {.cmd_mask = BIT(RCAR_SCU_CMD_COUNT)};
	const struct rcar_scu_resource_set bad_dmacpp = {.dmacpp_mask = {BIT(29)}};

	zassert_equal(rcar_scu_src_configure(scu, RCAR_SCU_SRC_COUNT, &src), -EINVAL);
	zassert_equal(rcar_scu_src_configure(scu, 0U, NULL), -EINVAL);
	zassert_equal(rcar_scu_cmd_configure(scu, RCAR_SCU_CMD_COUNT, &cmd), -EINVAL);
	zassert_equal(rcar_scu_cmd_configure(scu, 0U, NULL), -EINVAL);

	zassert_equal(rcar_scu_prepare(scu, NULL), -EINVAL);
	zassert_equal(rcar_scu_prepare(scu, &bad_src), -EINVAL);
	zassert_equal(rcar_scu_start(scu, &bad_cmd), -EINVAL);
	zassert_equal(rcar_scu_stop(scu, &bad_dmacpp), -EINVAL);

	zassert_equal(rcar_scu_set_volume(scu, RCAR_SCU_CMD_COUNT, 0, 0), -EINVAL);
	zassert_equal(rcar_scu_set_volume(scu, 0U, RCAR_SCU_DVC_MAX_VOLUME_MDB + 125, 0), -ERANGE);
	zassert_equal(rcar_scu_set_volume(scu, 0U, 0, RCAR_SCU_DVC_MIN_VOLUME_MDB - 125), -ERANGE);
	zassert_equal(rcar_scu_set_volume(scu, 0U, 100, 0), -EINVAL, "Volume step not enforced");
	zassert_equal(rcar_scu_set_mute(scu, RCAR_SCU_CMD_COUNT, true), -EINVAL);

	zassert_equal(rcar_scu_set_mixer_gain(scu, 0U, RCAR_SCU_MAX_MIX_INPUTS, 0), -EINVAL);
	zassert_equal(rcar_scu_set_mixer_gain(scu, 0U, 0U, 125), -ERANGE);
	/* One step below the minimum is minus infinity, two steps are out of range */
	zassert_equal(rcar_scu_set_mixer_gain(scu, 0U, 0U,
					      RCAR_SCU_MIX_MIN_GAIN_MDB - 2 * 125), -ERANGE);
	zassert_equal(rcar_scu_set_mixer_gain(scu, 0U, 0U, -100), -EINVAL,
		      "Gain step not enforced");

	zassert_equal(rcar_scu_get_status(scu, NULL), -EINVAL);
	zassert_equal(rcar_scu_clear_errors(scu, RCAR_SCU_EVENT_DVC_ZERO_CROSS), -EINVAL);
}

ZTEST(rcar_scu, test_src_parameter_checks)
{
	struct rcar_scu_src_config config;

	/* SRC2 and SRC5..SRC9 support at most two channels. */
	config = src_config_default();
	config.channels = 4U;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_STEREO, &config), -ENOTSUP);
	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config));

	/* Unsupported channel count, bit width and sampling rate. */
	config = src_config_default();
	config.channels = 3U;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config), -ENOTSUP);

	config = src_config_default();
	config.bit_width = 12U;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config), -ENOTSUP);

	config = src_config_default();
	config.input_rate_hz = 7000U;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config), -ENOTSUP);

	/* ssi_ws timing signals cannot be divided. */
	config = src_config_default();
	config.output_timing.source = RCAR_SCU_TIMING_SSI_WS5;
	config.output_timing.divider = 1U;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config), -EINVAL);

	/* Synchronous mode requires exactly one of sync_input/sync_output. */
	config = src_config_default();
	config.synchronous = true;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config), -EINVAL);
	config.sync_input = true;
	config.sync_output = true;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config), -EINVAL);
	config.sync_output = false;
	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config));

	/* Asynchronous mode must not set the sync bits. */
	config = src_config_default();
	config.sync_output = true;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config), -EINVAL);
}

ZTEST(rcar_scu, test_src_configure_registers)
{
	R_SCU_SRC_Type *src = &scu_regs()->SRC[TEST_SRC_MULTI];
	struct rcar_scu_src_config config = src_config_default();

	config.input_rate_hz = 44100U;
	config.output_rate_hz = 48000U;
	config.output_timing.source = RCAR_SCU_TIMING_SSI_WS5;

	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config));

	/* SRCIR/DVUIR stay in initialization until transfer start. */
	zassert_equal(src->SRCIR.WORD, R_SCU_INIT_Msk, "SRCIR.INIT released before start");
	zassert_equal(src->SWRSR.WORD, R_SCU_SWRSR_SWRST_Msk);
	zassert_equal(src->DVC.DVUIR.WORD, R_SCU_INIT_Msk, "SRC_DVC DVUIR released before start");
	zassert_equal(src->DVC.DVUCR2.WORD, R_SCU_DVC_DVUCR2_BYPASS_Msk);

	/* BUSIF: DMA access (the only permitted setting), no shift. */
	zassert_equal(src->in_BUSIF_MODE.WORD, R_SCU_BUSIF_DMA_Msk);
	zassert_equal(src->out_BUSIF_MODE.WORD, R_SCU_BUSIF_DMA_Msk);
	zassert_equal(src->BUSIF_DALIGN.WORD, R_SCU_SRC_DALIGN_IDENTITY_8CH);

	/* SRC used, zero output on underflow, asynchronous. */
	zassert_equal(src->MODE.WORD, R_SCU_MODE_SRC_Msk | R_SCU_MODE_UF_ZERO_Msk);
	zassert_equal(src->SRCCR.WORD, R_SCU_SRCCR_FIXED_Msk, "SRCCR bits 16/12/8/4 must be 1");

	/* 24-bit output (OTBL = 0), two channels. */
	zassert_equal(src->ADINR.WORD, 2U);

	/* FSI = 2^22 * Fin / Fout, INTIFS setting enabled. */
	zassert_equal(src->IFSVR.WORD, (uint32_t)((44100ULL << 22) / 48000U));
	zassert_equal(src->IFSCR.WORD, R_SCU_IFSCR_INTIFSEN_Msk);

	/* IJECPREC must be H'10; the buffer sizes depend on the channel count and the rates. */
	zassert_equal((src->BSISR.WORD & R_SCU_BSISR_IJECPREC_Msk) >> R_SCU_BSISR_IJECPREC_Pos,
		      R_SCU_BSISR_IJECPREC_FIXED);
	zassert_not_equal(src->BSISR.WORD & R_SCU_BSISR_IJECSIZE_Msk, 0U);
	zassert_not_equal(src->BSDSR.WORD & R_SCU_BSDSR_BUFDATA_Msk, 0U);

	/* Input: divided AUDIO_CLKA (/2). Output: ssi_ws5, not divided. */
	zassert_equal(src->IN_TIMSEL.WORD, 0U);
	zassert_equal(src->OUT_TIMSEL.WORD,
		      (uint32_t)RCAR_SCU_TIMING_SSI_WS5 << R_SCU_TIMSEL_DIVCLK_Pos);

	/* Not started by configuration. */
	zassert_equal(src->CONTROL.WORD, 0U);
}

ZTEST(rcar_scu, test_src_optional_fields)
{
	R_SCU_SRC_Type *src = &scu_regs()->SRC[TEST_SRC_MULTI];
	struct rcar_scu_src_config config = src_config_default();
	uint32_t expected;

	config.fast_ijc_enable = true;
	config.input_shift = 8U;
	config.input_shift_right = true;
	config.input_timing.source = RCAR_SCU_TIMING_BRGA;
	config.input_timing.divider = 3U;
	config.output_timing.source = RCAR_SCU_TIMING_SSI_WS5;
	config.output_timing.use_other_ssiu = true;

	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config));

	/* IFSCR: fast_ijc_en, [23:20] = H'2 and [19:16] = H'4 as required by the UM. */
	expected = R_SCU_IFSCR_INTIFSEN_Msk | R_SCU_IFSCR_FAST_IJC_Msk |
		   (R_SCU_IFSCR_FAST_STABLE_FIXED << R_SCU_IFSCR_FAST_STABLE_Pos) |
		   (R_SCU_IFSCR_FAST_RESTART_FIXED << R_SCU_IFSCR_FAST_RESTART_Pos);
	zassert_equal(src->IFSCR.WORD, expected);
	/* BUSIF: 8-bit right shift. */
	expected =
		R_SCU_BUSIF_DMA_Msk | (8U << R_SCU_BUSIF_SHIFT_NUM_Pos) | R_SCU_BUSIF_SHIFT_DIR_Msk;
	zassert_equal(src->in_BUSIF_MODE.WORD, expected);
	/* Divided BRGA, DIVRATIO B'00011 (divided by 8). */
	expected = ((uint32_t)RCAR_SCU_TIMING_BRGA << R_SCU_TIMSEL_DIVCLK_Pos) | 3U;
	zassert_equal(src->IN_TIMSEL.WORD, expected);
	/* ssi_ws5 of the other SSIU group (ws_sel = 1). */
	expected = R_SCU_TIMSEL_WS_SEL_Msk |
		   ((uint32_t)RCAR_SCU_TIMING_SSI_WS5 << R_SCU_TIMSEL_DIVCLK_Pos);
	zassert_equal(src->OUT_TIMSEL.WORD, expected);

	/* fast_ijc is only valid in asynchronous mode. */
	config.synchronous = true;
	config.sync_input = true;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &config), -EINVAL);
}

ZTEST(rcar_scu, test_src_channel_map_and_dvc)
{
	R_SCU_SRC_Type *src = &scu_regs()->SRC[TEST_SRC_STEREO];
	struct rcar_scu_src_config config = src_config_default();

	/* Stereo-only SRC: identity DALIGN is H'0000_0010. */
	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_STEREO, &config));
	zassert_equal(src->BUSIF_DALIGN.WORD, R_SCU_SRC_DALIGN_IDENTITY_2CH);

	/* Swap left/right: place0 <- input 1, place1 <- input 0. */
	config.channel_map_enable = true;
	config.channel_map[0] = 1U;
	config.channel_map[1] = 0U;
	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_STEREO, &config));
	zassert_equal(src->BUSIF_DALIGN.WORD, 0x00000001U);

	/* Out-of-range mapping is rejected. */
	config.channel_map[0] = 2U;
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_STEREO, &config), -EINVAL);

	/* Non-bypassed SRC_DVC must leave initialization with all functions asleep. */
	config = src_config_default();
	config.dvc_bypass = false;
	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_STEREO, &config));
	zassert_equal(src->DVC.DVUCR2.WORD, 0U);
	zassert_equal(src->DVC.DVUCR.WORD, 0U);
	zassert_equal(src->DVC.DVUIR.WORD, R_SCU_INIT_Msk, "SRC_DVC released before start");
}

ZTEST(rcar_scu, test_cmd_configure_registers)
{
	R_SCU_CMD_Type *cmd = &scu_regs()->CMD[TEST_CMD];
	struct rcar_scu_cmd_config config = cmd_config_default(RCAR_SCU_CMD_CASE_CTU_MIX_DVC);

	config.dvc.digital_volume_enable = true;
	config.dvc.volume_ramp_enable = true;

	printk("SCU-TRACE device=%p ready=%d\n", (void *)scu,
	       scu != NULL ? device_is_ready(scu) : 0);
	zassert_not_null(scu, "SCU device is NULL");
	zassert_true(device_is_ready(scu), "SCU device is not ready");

	int ret = rcar_scu_cmd_configure(scu, TEST_CMD, &config);

	printk("SCU-TRACE cmd_configure: scu=%p ret=%d\n", (void *)scu, ret);
	zassert_equal(ret, 0, "cmd_configure failed: %d", ret);

	uint32_t BUSIF_DALIGN = cmd->BUSIF_DALIGN.WORD;

	printk("SCU-TRACE TEST reading BUSIF_DALIGN: 0x%08x\n", (unsigned int)BUSIF_DALIGN);
	zassert_equal(BUSIF_DALIGN, 0x76543210U);

	/* Inputs 0..3 from SRC0..SRC3, route CTU -> MIX -> DVC. */
	zassert_equal(cmd->ROUTE_SELECT.WORD, 0x00003210U);
	printk("SCU-TRACE before reading ROUTE_SELECT, cmd=%p\n", (void *)cmd);
	uint32_t route_select = cmd->ROUTE_SELECT.WORD;

	printk("SCU-TRACE after reading ROUTE_SELECT: 0x%08x\n", (unsigned int)route_select);
	zassert_equal(cmd->out_BUSIF_MODE.WORD, R_SCU_BUSIF_DMA_Msk);
	zassert_equal(cmd->CONTROL.WORD, 0U);

	for (uint8_t ctu = 0U; ctu < RCAR_SCU_CTU_INPUT_COUNT; ctu++) {
		zassert_equal(cmd->CTU[ctu].CTUIR.WORD, R_SCU_INIT_Msk,
			      "CTU%u released before start", ctu);
		zassert_equal(cmd->CTU[ctu].ADINR.WORD, 2U);
	}

	zassert_equal(cmd->MIX.MIXIR.WORD, R_SCU_INIT_Msk, "MIX released before start");
	zassert_equal(cmd->MIX.MDBER.WORD, R_SCU_MIX_MDBER_MIXDBEN_Msk);

	zassert_equal(cmd->DVC.DVUIR.WORD, R_SCU_INIT_Msk, "DVC released before start");
	zassert_equal(cmd->DVC.DVUER.WORD, R_SCU_DVC_DVUER_DVCEN_Msk);
	zassert_equal(cmd->DVC.DVUCR.WORD, R_SCU_DVC_DVUCR_VVMD_Msk | R_SCU_DVC_DVUCR_VRMD_Msk);
	/* UM: all VRCTR bits must be 1 when VRMD is 1. */
	zassert_equal(cmd->DVC.VRCTR.WORD, R_SCU_DVC_CHANNEL_ALL_Msk);
	zassert_equal(cmd->DVC.VOL[0].WORD, R_SCU_DVC_VOL_0DB);
	zassert_equal(cmd->DVC.VOL[1].WORD, R_SCU_DVC_VOL_0DB);

	/* CTU matrix, MIX ramp, DVC ramp parameters and CMD output timing. */
	config = cmd_config_default(RCAR_SCU_CMD_CASE_CTU_MIX_DVC);
	config.output_timing.source = RCAR_SCU_TIMING_AUDIO_CLKB;
	config.output_timing.divider = 29U;
	config.ctu[0].matrix_row_count = 2U;
	config.ctu[0].output_select[0] = R_SCU_CTU_SELOT_MATRIX_ROW0;
	config.ctu[0].scale[0][0] = 0x00400000U;
	config.mix.mode = RCAR_SCU_MIX_MODE_RAMP;
	config.mix.ramp_up = 7U;
	config.mix.ramp_down = 10U;
	config.dvc.volume_ramp_enable = true;
	config.dvc.ramp_up = 23U;
	config.dvc.ramp_down = 1U;
	config.dvc.ramp_target = 0x3FFU;
	config.dvc.ramp_wait = 0x123456U;
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &config));
	zassert_equal(cmd->OUT_TIMSEL.WORD,
		      ((uint32_t)RCAR_SCU_TIMING_AUDIO_CLKB << R_SCU_TIMSEL_DIVCLK_Pos) | 29U);
	zassert_equal(cmd->CTU[0].SCMDR.WORD, 2U);
	zassert_equal(cmd->CTU[0].CPMDR.WORD, (uint32_t)R_SCU_CTU_SELOT_MATRIX_ROW0 << 28);
	zassert_equal(cmd->CTU[0].SV[0][0].WORD, 0x00400000U);
	zassert_equal(cmd->MIX.MIXMR.WORD, R_SCU_MIX_MIXMR_MIXMODE_Msk);
	zassert_equal(cmd->MIX.MVPDR.WORD, (7U << R_SCU_MIX_MVPDR_MXPDUP_Pos) | 10U);
	zassert_equal(cmd->DVC.VRPDR.WORD, (23U << R_SCU_DVC_VRPDR_VRPDUP_Pos) | 1U);
	zassert_equal(cmd->DVC.VRDBR.WORD, 0x3FFU);
	zassert_equal(cmd->DVC.VRWTR.WORD, 0x123456U);

	/* Reserved encodings are rejected (MXPD > B'1010, VRPD > B'10111, SELOT > B'1100). */
	config.mix.ramp_up = 11U;
	zassert_equal(rcar_scu_cmd_configure(scu, TEST_CMD, &config), -EINVAL);
	config.mix.ramp_up = 7U;
	config.dvc.ramp_up = 24U;
	zassert_equal(rcar_scu_cmd_configure(scu, TEST_CMD, &config), -EINVAL);
	config.dvc.ramp_up = 23U;
	config.ctu[0].output_select[0] = 0xDU;
	zassert_equal(rcar_scu_cmd_configure(scu, TEST_CMD, &config), -EINVAL);

	/* Route INPUT2 -> DVC: cmd_case field [18:16] = B'011. */
	config = cmd_config_default(RCAR_SCU_CMD_CASE_INPUT2_DVC);
	config.input_select[2] = 7U;
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &config));
	zassert_equal(cmd->ROUTE_SELECT.WORD,
		      ((uint32_t)RCAR_SCU_CMD_CASE_INPUT2_DVC << R_SCU_CMD_ROUTE_CASE_Pos) |
			      0x00003710U);

	/* Invalid route and input selection. */
	config.cmd_case = (enum rcar_scu_cmd_case)5;
	zassert_equal(rcar_scu_cmd_configure(scu, TEST_CMD, &config), -EINVAL);
	config = cmd_config_default(RCAR_SCU_CMD_CASE_CTU_MIX_DVC);
	config.input_select[0] = 12U;
	zassert_equal(rcar_scu_cmd_configure(scu, TEST_CMD, &config), -EINVAL);
}

ZTEST(rcar_scu, test_dvc_volume_and_mute)
{
	R_SCU_CMD_DVC_Type *dvc = &scu_regs()->CMD[TEST_CMD].DVC;
	struct rcar_scu_cmd_config config = cmd_config_default(RCAR_SCU_CMD_CASE_INPUT0_DVC);

	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &config));

	/* VOLVAL = round(2^20 * 10^(dB / 20)), 3.20 fixed point. */
	zassert_ok(rcar_scu_set_volume(scu, TEST_CMD, RCAR_SCU_DVC_MIN_VOLUME_MDB,
				       RCAR_SCU_DVC_MAX_VOLUME_MDB));
	zassert_equal(dvc->VOL[0].WORD, 0x000001U, "-120 dB");
	zassert_equal(dvc->VOL[1].WORD, 0x7F17AFU, "+18 dB");

	zassert_ok(rcar_scu_set_volume(scu, TEST_CMD, -6000, 0));
	zassert_equal(dvc->VOL[0].WORD, 0x0804DDU, "-6 dB");
	zassert_equal(dvc->VOL[1].WORD, R_SCU_DVC_VOL_0DB, "0 dB");

	zassert_true((dvc->DVUCR.WORD & R_SCU_DVC_DVUCR_VVMD_Msk) != 0U);
	zassert_equal(dvc->DVUER.WORD, R_SCU_DVC_DVUER_DVCEN_Msk);

	/* Zero-cross mute on the two configured channels. */
	zassert_ok(rcar_scu_set_mute(scu, TEST_CMD, true));
	zassert_true((dvc->DVUCR.WORD & R_SCU_DVC_DVUCR_ZCMD_Msk) != 0U);
	zassert_equal(dvc->ZCMCR.WORD, 0x03U);

	zassert_ok(rcar_scu_set_mute(scu, TEST_CMD, false));
	zassert_equal(dvc->ZCMCR.WORD, 0U);
	zassert_equal(dvc->DVUER.WORD, R_SCU_DVC_DVUER_DVCEN_Msk);
}

ZTEST(rcar_scu, test_mixer_gain)
{
	R_SCU_MIX_Type *mix = &scu_regs()->CMD[TEST_CMD].MIX;
	struct rcar_scu_cmd_config config = cmd_config_default(RCAR_SCU_CMD_CASE_INPUT0_DVC);

	/* MIX is only used by the CTU -> MIX -> DVC route. */
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &config));
	zassert_equal(rcar_scu_set_mixer_gain(scu, TEST_CMD, 0U, 0), -ENOTSUP);

	config = cmd_config_default(RCAR_SCU_CMD_CASE_CTU_MIX_DVC);
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &config));

	/* 0.125 dB per step: -6 dB -> 48, minimum -127.75 dB -> 1022. */
	zassert_ok(rcar_scu_set_mixer_gain(scu, TEST_CMD, 1U, -6000));
	zassert_equal(mix->MDBBR.WORD, 48U);
	zassert_ok(rcar_scu_set_mixer_gain(scu, TEST_CMD, 3U, RCAR_SCU_MIX_MIN_GAIN_MDB));
	zassert_equal(mix->MDBDR.WORD, 1022U);
	zassert_equal(mix->MDBER.WORD, R_SCU_MIX_MDBER_MIXDBEN_Msk);
}

ZTEST(rcar_scu, test_prepare_and_reset)
{
	struct rcar_scu_src_config src = src_config_default();
	struct rcar_scu_cmd_config cmd = cmd_config_default(RCAR_SCU_CMD_CASE_INPUT0_DVC);
	const struct rcar_scu_resource_set src_only = {.src_mask = BIT(TEST_SRC_OTHER)};
	const struct rcar_scu_resource_set with_cmd = {
		.src_mask = BIT(TEST_SRC_OTHER),
		.cmd_mask = BIT(TEST_CMD),
	};
	const struct rcar_scu_resource_set cmd_only = {.cmd_mask = BIT(TEST_CMD)};

	/* Unconfigured resources cannot be prepared. */
	zassert_equal(rcar_scu_prepare(scu, &src_only), -EACCES);

	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_OTHER, &src));
	zassert_ok(rcar_scu_prepare(scu, &src_only));

	/*
	 * Route INPUT0 -> DVC uses only input 0. The other input selectors
	 * (default 0 = SRC00) must not be required by prepare.
	 */
	cmd.input_select[0] = TEST_SRC_OTHER;
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &cmd));
	zassert_ok(rcar_scu_prepare(scu, &with_cmd));

	/* The CMD input SRC must be part of the resource set. */
	zassert_equal(rcar_scu_prepare(scu, &cmd_only), -EINVAL);

	/*
	 * The CMD output timing from a synchronous SRC (synco_cmd of ROUTE_SELECT) is only
	 * valid when that SRC has sync_out = 1.
	 */
	cmd.synchronous_timing_from_src = true;
	cmd.synchronous_src_id = TEST_SRC_OTHER;
	zassert_equal(rcar_scu_cmd_configure(scu, TEST_CMD, &cmd), -EINVAL);
	cmd.synchronous_timing_from_src = false;

	/* A sync_out SRC must not feed a CMD. */
	src.synchronous = true;
	src.sync_output = true;
	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_OTHER, &src));
	zassert_equal(rcar_scu_prepare(scu, &with_cmd), -EINVAL);
	zassert_ok(rcar_scu_prepare(scu, &src_only), "A sync_out SRC may still write to memory");

	/* The same SRC may provide the CMD output timing (synco_cmd). */
	cmd.input_select[0] = 9U;
	cmd.synchronous_timing_from_src = true;
	cmd.synchronous_src_id = TEST_SRC_OTHER;
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &cmd));
	zassert_equal(scu_regs()->CMD[TEST_CMD].ROUTE_SELECT.WORD,
		      R_SCU_CMD_ROUTE_SYNCO_EN_Msk |
			      ((uint32_t)TEST_SRC_OTHER << R_SCU_CMD_ROUTE_SYNCO_SRC_Pos) |
			      ((uint32_t)RCAR_SCU_CMD_CASE_INPUT0_DVC << R_SCU_CMD_ROUTE_CASE_Pos) |
			      0x00003219U);

	/* Reset returns the resources to the unconfigured state. */
	zassert_ok(rcar_scu_reset(scu, &with_cmd));
	zassert_equal(rcar_scu_prepare(scu, &src_only), -EACCES);
	zassert_equal(rcar_scu_set_volume(scu, TEST_CMD, 0, 0), -EACCES);
}

ZTEST(rcar_scu, test_src_start_stop)
{
	R_SCU_Type *regs = scu_regs();
	struct rcar_scu_src_config src = src_config_default();
	struct rcar_scu_cmd_config cmd = cmd_config_default(RCAR_SCU_CMD_CASE_INPUT0_DVC);
	const struct rcar_scu_resource_set src0 = {.src_mask = BIT(TEST_SRC_MULTI)};
	const struct rcar_scu_resource_set src7 = {.src_mask = BIT(7)};
	const struct rcar_scu_resource_set src9 = {.src_mask = BIT(9)};
	struct rcar_scu_status status;

	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &src));
	zassert_ok(rcar_scu_src_configure(scu, TEST_SRC_OTHER, &src));

	/* UM: when SRC0..SRC6/SRC9 feed a CMD, only in_start is set. */
	cmd.input_select[0] = TEST_SRC_MULTI;
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &cmd));
	zassert_ok(rcar_scu_start(scu, &src0));
	zassert_equal(regs->SRC[TEST_SRC_MULTI].CONTROL.WORD, R_SCU_CONTROL_START_IN_Msk);
	/* The SRC and its SRC_DVC are initialized at start, then released. */
	zassert_equal(regs->SRC[TEST_SRC_MULTI].SRCIR.WORD, 0U);
	zassert_equal(regs->SRC[TEST_SRC_MULTI].DVC.DVUIR.WORD, 0U, "SRC_DVC (bypassed) released");
	zassert_ok(rcar_scu_stop(scu, &src0));
	/* After the stop the INIT bits are set again. */
	zassert_equal(regs->SRC[TEST_SRC_MULTI].SRCIR.WORD, R_SCU_INIT_Msk);
	zassert_equal(regs->SRC[TEST_SRC_MULTI].DVC.DVUIR.WORD, R_SCU_INIT_Msk);

	/*
	 * Reconfigure CMD0 to take SRC5 only. The unused input selectors are
	 * left at 0, which encodes SRC00 in ROUTE_SELECT, so SRC0 must not be
	 * treated as a CMD input any more.
	 */
	cmd.input_select[0] = TEST_SRC_OTHER;
	cmd.input_select[1] = 0U;
	cmd.input_select[2] = 0U;
	cmd.input_select[3] = 0U;
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &cmd));

	/* UM: without CMD, in_start and out_start are set together. */
	zassert_ok(rcar_scu_start(scu, &src0));
	zassert_equal(regs->SRC[TEST_SRC_MULTI].CONTROL.WORD,
		      R_SCU_CONTROL_START_IN_Msk | R_SCU_CONTROL_START_OUT_Msk);

	zassert_ok(rcar_scu_get_status(scu, &status));
	zassert_equal(status.src_start_in_mask, BIT(TEST_SRC_MULTI));
	zassert_equal(status.src_start_out_mask, BIT(TEST_SRC_MULTI));

	/* A running SRC cannot be reconfigured, reset or prepared again. */
	zassert_equal(rcar_scu_src_configure(scu, TEST_SRC_MULTI, &src), -EBUSY);
	zassert_equal(rcar_scu_reset(scu, &src0), -EBUSY);
	zassert_equal(rcar_scu_prepare(scu, &src0), -EBUSY);

	zassert_ok(rcar_scu_stop(scu, &src0));
	zassert_equal(regs->SRC[TEST_SRC_MULTI].CONTROL.WORD, 0U);

	zassert_ok(rcar_scu_get_status(scu, &status));
	zassert_equal(status.src_start_in_mask, 0U);
	zassert_equal(status.src_start_out_mask, 0U);

	/*
	 * SRC9 behaves like SRC0..SRC6 (in_start only) when it feeds a CMD, whereas for SRC7
	 * and SRC8 in_start and out_start are always set together.
	 */
	zassert_ok(rcar_scu_src_configure(scu, 9U, &src));
	zassert_ok(rcar_scu_src_configure(scu, 7U, &src));

	cmd.input_select[0] = 9U;
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &cmd));
	zassert_ok(rcar_scu_start(scu, &src9));
	zassert_equal(regs->SRC[9].CONTROL.WORD, R_SCU_CONTROL_START_IN_Msk);
	zassert_ok(rcar_scu_stop(scu, &src9));

	cmd.input_select[0] = 7U;
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &cmd));
	zassert_ok(rcar_scu_start(scu, &src7));
	zassert_equal(regs->SRC[7].CONTROL.WORD,
		      R_SCU_CONTROL_START_IN_Msk | R_SCU_CONTROL_START_OUT_Msk);
	zassert_ok(rcar_scu_stop(scu, &src7));
}

ZTEST(rcar_scu, test_cmd_start_stop)
{
	R_SCU_Type *regs = scu_regs();
	R_SCU_CMD_Type *cmd = &regs->CMD[TEST_CMD];
	struct rcar_scu_src_config src = src_config_default();
	struct rcar_scu_cmd_config cmd_cfg = cmd_config_default(RCAR_SCU_CMD_CASE_CTU_MIX_DVC);
	const struct rcar_scu_resource_set route = {
		.src_mask = 0x000FU,
		.cmd_mask = BIT(TEST_CMD),
	};

	for (uint8_t id = 0U; id < 4U; id++) {
		zassert_ok(rcar_scu_src_configure(scu, id, &src));
	}
	zassert_ok(rcar_scu_cmd_configure(scu, TEST_CMD, &cmd_cfg));

	/* Run twice: a restart does not need a new configuration. */
	for (int run = 0; run < 2; run++) {
		zassert_ok(rcar_scu_start(scu, &route), "run %d", run);
		zassert_equal(cmd->CONTROL.WORD, R_SCU_CONTROL_START_OUT_Msk);
		zassert_equal(cmd->DVC.DVUIR.WORD, 0U, "DVC initialized and released at start");
		zassert_equal(cmd->MIX.MIXIR.WORD, 0U, "MIX initialized and released at start");
		for (uint8_t ctu = 0U; ctu < RCAR_SCU_CTU_INPUT_COUNT; ctu++) {
			zassert_equal(cmd->CTU[ctu].CTUIR.WORD, 0U, "CTU%u", ctu);
		}
		/* SRC0..SRC3 feed the CMD: in_start only. */
		zassert_equal(regs->SRC[0].CONTROL.WORD, R_SCU_CONTROL_START_IN_Msk);
		zassert_equal(regs->SRC[0].SRCIR.WORD, 0U);

		zassert_ok(rcar_scu_stop(scu, &route));
		zassert_equal(cmd->CONTROL.WORD, 0U);
		zassert_equal(cmd->DVC.DVUIR.WORD, R_SCU_INIT_Msk);
		zassert_equal(cmd->MIX.MIXIR.WORD, R_SCU_INIT_Msk);
		zassert_equal(cmd->CTU[0].CTUIR.WORD, R_SCU_INIT_Msk);
		zassert_equal(regs->SRC[0].CONTROL.WORD, 0U);
		zassert_equal(regs->SRC[0].SRCIR.WORD, R_SCU_INIT_Msk);
	}
}

ZTEST(rcar_scu, test_dmacpp_configure)
{
	if (!slot_enabled[0]) {
		ztest_test_skip();
	}

	R_AUDIO_DMACPP_Channel_Type * ch0 = &dmacpp_slot_regs(0U)->CHANNEL[0];
	/* SRC0 output -> SSI5 (same-index SSIU). */
	struct rcar_scu_dmacpp_link_config link = {
		.instance = 0U,
		.channel = 0U,
		.source_address = TEST_SRC0_OUT_ADDR,
		.destination_address = TEST_SSI5_BUSIF_ADDR,
		.source_request = TEST_SRC0_OUT_REQ,
		.destination_request = TEST_SSI5_BUSIF_REQ,
	};

	/* Initial setting: SAR, DAR, then SRS/DRS with DE = 0. */
	zassert_equal(ch0->PDMASAR, 0x0U);
	uint32_t PDMASAR = 0x123U;

	ch0->PDMASAR = PDMASAR;
	printk("SCU-TRACE TEST reading PDMASAR: 0x%08x\n", (unsigned int)ch0->PDMASAR);
	zassert_equal(ch0->PDMASAR, PDMASAR);

	zassert_ok(rcar_scu_dmacpp_configure(scu, &link));
	zassert_equal(ch0->PDMASAR, TEST_SRC0_OUT_ADDR);
	zassert_equal(ch0->PDMADAR, TEST_SSI5_BUSIF_ADDR);
	zassert_equal(ch0->PDMACHCR.WORD, 0x2D0E0000U, "SRS = H'2D, DRS = H'0E, DE = 0");

	/* SAR/DAR/SRS/DRS must not be shared by two channels. */
	link.channel = 1U;
	zassert_equal(rcar_scu_dmacpp_configure(scu, &link), -EBUSY);

	/* 32-bit transfers: addresses must be word aligned. */
	link.source_address = TEST_SRC0_OUT_ADDR + 0x402U;
	link.destination_address = TEST_SSI5_BUSIF_ADDR + 0x1000U;
	link.source_request = 0x2EU;
	link.destination_request = 0x0FU;
	zassert_equal(rcar_scu_dmacpp_configure(scu, &link), -EINVAL);
	link.source_address = TEST_SRC0_OUT_ADDR + 0x400U;

	/* Request selectors that are not listed for the Audio-DMACpp are rejected. */
	link.source_request = 0x16U;
	zassert_equal(rcar_scu_dmacpp_configure(scu, &link), -EINVAL, "SRS H'16 not listed");
	link.source_request = 0x57U;
	zassert_equal(rcar_scu_dmacpp_configure(scu, &link), -EINVAL, "SRS H'57 not listed");
	link.source_request = 0x2EU;
	link.destination_request = 0x37U;
	zassert_equal(rcar_scu_dmacpp_configure(scu, &link), -EINVAL, "CMD has no input port");
	link.destination_request = 0x0FU;
	zassert_ok(rcar_scu_dmacpp_configure(scu, &link));

	/* Invalid slot and channel. */
	link.instance = RCAR_SCU_DMACPP_INSTANCE_COUNT;
	zassert_equal(rcar_scu_dmacpp_configure(scu, &link), -EINVAL);
	link.instance = 0U;
	link.channel = RCAR_SCU_DMACPP_CHANNEL_COUNT;
	zassert_equal(rcar_scu_dmacpp_configure(scu, &link), -EINVAL);
}

ZTEST(rcar_scu, test_dmacpp_slot_mapping)
{
	/*
	 * Each slot must program the Audio-DMACpp instance that is connected to this SCU, and
	 * is read back at the base address of that instance. Channel 28 of each slot links
	 * SRC7/8/9 output to an SSI that the slot can reach:
	 *   slot 0: SRC7 out (H'34) -> SSI7 of the same-index SSIU (H'10)
	 *   slot 1: SRC8 out (H'35) -> SSI8 of the same-index SSIU (H'11)
	 *   slot 2: SRC9 out (H'36) -> SSI5 of the other SSIU      (H'0E)
	 */
	static const uint32_t ssi_offset[RCAR_SCU_DMACPP_INSTANCE_COUNT] = {0x7000U, 0x8000U,
									    0x5000U};
	static const uint8_t ssi_req[RCAR_SCU_DMACPP_INSTANCE_COUNT] = {0x10U, 0x11U, 0x0EU};

	for (uint8_t slot = 0U; slot < RCAR_SCU_DMACPP_INSTANCE_COUNT; slot++) {
		R_AUDIO_DMACPP_Channel_Type *ch = &dmacpp_slot_regs(slot)->CHANNEL[28];
		const uint32_t ssiu_group = (slot == 2U) ? (1U - TEST_SCU_UNIT) : TEST_SCU_UNIT;
		const struct rcar_scu_dmacpp_link_config link = {
			.instance = slot,
			.channel = 28U,
			.source_address = TEST_SRC0_OUT_ADDR + 0x400U * (7U + slot),
			.destination_address = TEST_SSIU_PDMA(ssiu_group) + ssi_offset[slot],
			.source_request = 0x34U + slot,
			.destination_request = ssi_req[slot],
		};

		if (!slot_enabled[slot]) {
			zassert_equal(rcar_scu_dmacpp_configure(scu, &link), -ENODEV,
				      "slot %u is disabled in the devicetree", slot);
			continue;
		}

		zassert_ok(rcar_scu_dmacpp_configure(scu, &link), "slot %u", slot);
		zassert_equal(ch->PDMASAR, link.source_address, "slot %u SAR", slot);
		zassert_equal(ch->PDMADAR, link.destination_address, "slot %u DAR", slot);
		zassert_equal(ch->PDMACHCR.WORD,
			      ((uint32_t)link.source_request << 24) |
				      ((uint32_t)link.destination_request << 16),
			      "slot %u CHCR", slot);
	}
}

ZTEST(rcar_scu, test_dmacpp_unavailable_slot)
{
	/* A resource set may only use slots of enabled Audio-DMACpp nodes. */
	for (uint8_t slot = 0U; slot < RCAR_SCU_DMACPP_INSTANCE_COUNT; slot++) {
		struct rcar_scu_resource_set res = {0};

		res.dmacpp_mask[slot] = BIT(0);

		if (slot_enabled[slot]) {
			/* Accepted by the availability check; refused later, nothing is configured.
			 */
			zassert_not_equal(rcar_scu_prepare(scu, &res), -ENODEV, "slot %u", slot);
		} else {
			zassert_equal(rcar_scu_prepare(scu, &res), -ENODEV, "prepare slot %u",
				      slot);
			zassert_equal(rcar_scu_start(scu, &res), -ENODEV, "start, slot %u", slot);
			zassert_equal(rcar_scu_stop(scu, &res), -ENODEV, "stop, slot %u", slot);
			zassert_equal(rcar_scu_reset(scu, &res), -ENODEV, "reset, slot %u", slot);
		}
	}
}

ZTEST(rcar_scu, test_errors_and_events)
{
	struct rcar_scu_status status;

	zassert_ok(rcar_scu_clear_errors(scu, RCAR_SCU_EVENT_W1C_MASK));

	zassert_ok(rcar_scu_get_status(scu, &status));
	zassert_equal(status.src_start_in_mask, 0U);
	zassert_equal(status.cmd_start_out_mask, 0U);

#ifdef CONFIG_AUDIO_SCU_RENESAS_RCAR_INTERRUPT
	/* An unknown event is rejected */
	zassert_equal(rcar_scu_set_event_mask(scu, BIT(8)), -EINVAL);

	/* The DVC events enable the matching bits of DVIER in all SRC and CMD */
	zassert_ok(rcar_scu_set_event_mask(scu, RCAR_SCU_EVENT_DVC_ZERO_CROSS));
	zassert_equal(scu_regs()->SRC[0].DVC.DVIER.WORD, R_SCU_DVC_DVIER_ZERO_CROSS_Msk);
	zassert_equal(scu_regs()->CMD[0].DVC.DVIER.WORD, R_SCU_DVC_DVIER_ZERO_CROSS_Msk);
	zassert_ok(rcar_scu_set_event_mask(scu, RCAR_SCU_EVENT_DVC_RAMP_LEVEL));
	zassert_equal(scu_regs()->SRC[0].DVC.DVIER.WORD, R_SCU_DVC_DVIER_RAMP_LEVEL_Msk);

	/*
	 * VRSTS_MUTE of DVUSR is 1 after reset, so the ramp mute interrupt is raised as soon as it
	 * is enabled and the driver disables it again after it reported the event. Only the other
	 * bits of DVIER are compared; the ramp mute bit may already be gone.
	 */
	zassert_ok(rcar_scu_set_event_mask(scu, RCAR_SCU_EVENT_DVC_RAMP_MUTE));
	zassert_equal(scu_regs()->CMD[1].DVC.DVIER.WORD & ~R_SCU_DVC_DVIER_RAMP_MUTE_Msk, 0U);
	zassert_ok(rcar_scu_set_event_mask(scu, RCAR_SCU_EVENT_DVC_MASK));
	zassert_equal(scu_regs()->SRC[9].DVC.DVIER.WORD & ~R_SCU_DVC_DVIER_RAMP_MUTE_Msk,
		      R_SCU_DVC_DVIER_VALID_Msk & ~R_SCU_DVC_DVIER_RAMP_MUTE_Msk);

	zassert_ok(rcar_scu_set_event_mask(scu, RCAR_SCU_EVENT_W1C_MASK));
	zassert_equal(scu_regs()->SRC[0].INT_ENABLE0.WORD,
		      R_SCU_SRC_STATUS0_OUTPUT_OF_Msk | R_SCU_SRC_STATUS0_INPUT_UF_Msk);
	zassert_equal(scu_regs()->CMD[0].SYSTEM_INT_ENABLE.WORD, R_SCU_CMD_STATUS_OUTPUT_OF_Msk);
	zassert_ok(rcar_scu_set_event_mask(scu, 0U));
	zassert_equal(scu_regs()->SRC[0].INT_ENABLE0.WORD, 0U);
	zassert_equal(scu_regs()->SRC[0].DVC.DVIER.WORD, 0U);
	zassert_equal(scu_regs()->CMD[0].DVC.DVIER.WORD, 0U);

	zassert_ok(rcar_scu_set_callback(scu, NULL, NULL));
#else
	zassert_equal(rcar_scu_set_event_mask(scu, 0U), -ENOTSUP);
	zassert_equal(rcar_scu_set_callback(scu, NULL, NULL), -ENOTSUP);
#endif
}

ZTEST_SUITE(rcar_scu, NULL, NULL, scu_before, NULL, NULL);
