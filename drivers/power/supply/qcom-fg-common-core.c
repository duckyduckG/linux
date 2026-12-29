// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qualcomm PMIC unified Fuel Gauge Gen3 (PMI8998/PM660) and Gen4
 * (PM8150B/PM7250B) driver for mainline Linux.
 *
 * Unified Qualcomm PMIC Gen3/Gen4 Fuel Gauge driver using mainline
 * power_supply, regmap, devres, and sysfs interfaces.
 */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/rwsem.h>

#include "qcom-fg-common.h"
#include "qcom-smb-common.h"
#include "qcom-jeita-common.h"

/* Active FG chip for cross-driver Qnovo hooks (cleared via devm on unbind) */
static DECLARE_RWSEM(qcom_fg_active_lock);
static struct qcom_fg_chip *qcom_fg_active_chip;

static int qcom_fg_awake_vote_cb(struct qcom_power_voter *voter, void *data,
				 int val, const char *client)
{
	struct qcom_fg_chip *chip = data;

	if (val > 0)
		pm_stay_awake(chip->dev);
	else
		pm_relax(chip->dev);

	return 0;
}

static void qcom_fg_stay_awake(struct qcom_fg_chip *chip, const char *client,
			 bool stay)
{
	if (stay && READ_ONCE(chip->suspending))
		return;
	if (chip->awake_voter.registered)
		qcom_voter_vote(&chip->awake_voter, client, stay, 1);
}

static int qcom_fg_vote_pl_disable(const char *voter, bool disable)
{
	struct qcom_power_voter *v;

	v = qcom_voter_find("PL_DISABLE");
	if (!v)
		return 0;

	return qcom_voter_vote(v, voter, disable, 0);
}


/*
 * Verbatim Gen4 DMA partition map
 */
static const struct qcom_fg_dma_part qcom_fg_gen4_dma_map[] = {
	{ .start = 0, .end = 63, .spmi_base = GEN4_FG_DMA0_BASE + FG_SRAM_ADDR_OFFSET },
	{ .start = 64, .end = 169, .spmi_base = GEN4_FG_DMA1_BASE + FG_SRAM_ADDR_OFFSET },
	{ .start = 170, .end = 274, .spmi_base = GEN4_FG_DMA2_BASE + FG_SRAM_ADDR_OFFSET },
	{ .start = 275, .end = 299, .spmi_base = GEN4_FG_DMA3_BASE + FG_SRAM_ADDR_OFFSET },
	{ .start = 300, .end = 405, .spmi_base = GEN4_FG_DMA4_BASE + FG_SRAM_ADDR_OFFSET },
	{ .start = 406, .end = 486, .spmi_base = GEN4_FG_DMA5_BASE + FG_SRAM_ADDR_OFFSET },
};

/*
 * Per-generation SRAM word/offset maps for Gen3 and Gen4 fuel gauges.
 */
static const struct qcom_fg_gen_data qcom_fg_gen3_v1_data = {
	.name = "qcom-fg-gen3-v1",
	.gen = QCOM_FG_GEN3,
	.temp_in_sram = false,
	.use_dma_sram = false,
	.volt_1b_v1 = true,
	.vbatt_ibatt_be = true,
	.bytes_per_word = 4,
	.ki_coeff_denr = 244141,
	.slope_limit_denr = 1000,
	.esr_pulse_numr = 100000,
	.esr_pulse_denr = 390625,
	.profile_load_word = 24,
	.profile_len = 224,
	.alg_flags = { .word = 120, .offset = 1, .len = 1 },
	.voltage_pred = { .word = 97, .offset = 0, .len = 2 },
	.ocv = { .word = 97, .offset = 2, .len = 2 },
	.vbatt_full = { .word = 7, .offset = 0, .len = 2 },
	.esr = { .word = 99, .offset = 0, .len = 2 },
	.esr_act = { .word = 99, .offset = 0, .len = 2 },
	.esr_mdl = { .word = 99, .offset = 0, .len = 2 },
	.rslow = { .word = 101, .offset = 0, .len = 2 },
	.act_batt_cap = { .word = 74, .offset = 0, .len = 2 },
	.nom_cap = { .word = 58, .offset = 0, .len = 2 },
	.batt_soc = { .word = 91, .offset = 0, .len = 4 },
	.full_soc = { .word = 93, .offset = 2, .len = 2 },
	.monotonic_soc = { .word = 94, .offset = 2, .len = 2 },
	.cc_soc = { .word = 95, .offset = 0, .len = 4 },
	.cc_soc_sw = { .word = 96, .offset = 0, .len = 4 },
	.cycle_count = { .word = 75, .offset = 0, .len = 16 },
	.cutoff_volt = { .word = 5, .offset = 0, .len = 2 },
	.empty_volt = { .word = 15, .offset = 0, .len = 1 },
	.vbatt_low = { .word = 15, .offset = 1, .len = 1 },
	.chg_term_curr = { .word = 14, .offset = 1, .len = 1 },
	.sys_term_curr = { .word = 6, .offset = 0, .len = 3 },
	.cutoff_curr = { .word = 4, .offset = 0, .len = 3 },
	.delta_msoc_thr = { .word = 12, .offset = 3, .len = 1 },
	.delta_bsoc_thr = { .word = 13, .offset = 2, .len = 1 },
	.recharge_soc_thr = { .word = 14, .offset = 0, .len = 1 },
	.sync_sleep_thr = { .word = 14, .offset = 3, .len = 1 },
	.esr_extract_en = { .word = 19, .offset = 0, .len = 1 },
	.esr_pulse_thresh = { .word = 2, .offset = 3, .len = 1 },
	.slope_limit = { .word = 3, .offset = 0, .len = 1 },
	.ki_coeff_low_dischg = { .word = 10, .offset = 2, .len = 1 },
	.ki_coeff_med_dischg = { .word = 9, .offset = 3, .len = 1 },
	.ki_coeff_hi_dischg = { .word = 10, .offset = 0, .len = 1 },
	.ki_coeff_full_soc = { .word = 12, .offset = 2, .len = 1 },
	.esr_tight_filter = { .word = 8, .offset = 0, .len = 1 },
	.esr_broad_filter = { .word = 8, .offset = 1, .len = 1 },
	.esr_timer_dischg_max = { .word = 17, .offset = 0, .len = 2 },
	.esr_timer_dischg_init = { .word = 17, .offset = 2, .len = 2 },
	.esr_timer_chg_max = { .word = 18, .offset = 0, .len = 2 },
	.esr_timer_chg_init = { .word = 18, .offset = 2, .len = 2 },
	.esr_rslow_dischg = { .word = 34, .offset = 0, .len = 1 },
	.esr_rslow_chg = { .word = 51, .offset = 0, .len = 1 },
	.sw_config = { .word = 79, .offset = 0, .len = 1 },
	.profile_integrity = { .word = 79, .offset = 3, .len = 1 },
};

static const struct qcom_fg_gen_data qcom_fg_gen3_v2_data = {
	.name = "qcom-fg-gen3-v2",
	.gen = QCOM_FG_GEN3,
	.temp_in_sram = false,
	.use_dma_sram = false,
	.volt_1b_v1 = false,
	.bytes_per_word = 4,
	.ki_coeff_denr = 244141,
	.slope_limit_denr = 1000,
	.esr_pulse_numr = 100000,
	.esr_pulse_denr = 390625,
	.profile_load_word = 24,
	.profile_len = 224,
	.alg_flags = { .word = 120, .offset = 1, .len = 1 },
	.voltage_pred = { .word = 97, .offset = 0, .len = 2 },
	.ocv = { .word = 97, .offset = 2, .len = 2 },
	.vbatt_full = { .word = 7, .offset = 0, .len = 2 },
	.esr = { .word = 99, .offset = 0, .len = 2 },
	.esr_act = { .word = 99, .offset = 0, .len = 2 },
	.esr_mdl = { .word = 99, .offset = 0, .len = 2 },
	.rslow = { .word = 101, .offset = 0, .len = 2 },
	.act_batt_cap = { .word = 74, .offset = 0, .len = 2 },
	.nom_cap = { .word = 58, .offset = 0, .len = 2 },
	.batt_soc = { .word = 91, .offset = 0, .len = 4 },
	.full_soc = { .word = 93, .offset = 2, .len = 2 },
	.monotonic_soc = { .word = 94, .offset = 2, .len = 2 },
	.cc_soc = { .word = 95, .offset = 0, .len = 4 },
	.cc_soc_sw = { .word = 96, .offset = 0, .len = 4 },
	.cycle_count = { .word = 75, .offset = 0, .len = 16 },
	.cutoff_volt = { .word = 5, .offset = 0, .len = 2 },
	.empty_volt = { .word = 15, .offset = 3, .len = 1 },
	.vbatt_low = { .word = 16, .offset = 0, .len = 1 },
	.float_volt = { .word = 16, .offset = 2, .len = 1 },
	.timebase = { .word = 9, .offset = 1, .len = 2 },
	.chg_term_curr = { .word = 15, .offset = 1, .len = 1 },
	.chg_term_base_curr = { .word = 15, .offset = 0, .len = 1 },
	.sys_term_curr = { .word = 6, .offset = 0, .len = 3 },
	.cutoff_curr = { .word = 4, .offset = 0, .len = 3 },
	.delta_msoc_thr = { .word = 13, .offset = 0, .len = 1 },
	.delta_bsoc_thr = { .word = 12, .offset = 3, .len = 1 },
	.recharge_soc_thr = { .word = 14, .offset = 1, .len = 1 },
	.recharge_vbatt_thr = { .word = 16, .offset = 1, .len = 1 },
	.sync_sleep_thr = { .word = 14, .offset = 2, .len = 1 },
	.esr_extract_en = { .word = 19, .offset = 0, .len = 1 },
	.esr_pulse_thresh = { .word = 2, .offset = 3, .len = 1 },
	.slope_limit = { .word = 3, .offset = 0, .len = 1 },
	.ki_coeff_low_dischg = { .word = 9, .offset = 3, .len = 1 },
	.ki_coeff_med_dischg = { .word = 10, .offset = 0, .len = 1 },
	.ki_coeff_hi_dischg = { .word = 10, .offset = 1, .len = 1 },
	.ki_coeff_hi_chg = { .word = 11, .offset = 2, .len = 1 },
	.ki_coeff_full_soc = { .word = 12, .offset = 2, .len = 1 },
	.esr_tight_filter = { .word = 8, .offset = 0, .len = 1 },
	.esr_broad_filter = { .word = 8, .offset = 1, .len = 1 },
	.esr_timer_dischg_max = { .word = 17, .offset = 0, .len = 2 },
	.esr_timer_dischg_init = { .word = 17, .offset = 2, .len = 2 },
	.esr_timer_chg_max = { .word = 18, .offset = 0, .len = 2 },
	.esr_timer_chg_init = { .word = 18, .offset = 2, .len = 2 },
	.esr_rslow_dischg = { .word = 34, .offset = 0, .len = 1 },
	.esr_rslow_chg = { .word = 51, .offset = 0, .len = 1 },
	.sw_config = { .word = 79, .offset = 0, .len = 1 },
	.profile_integrity = { .word = 79, .offset = 3, .len = 1 },
};

static const struct qcom_fg_gen_data qcom_fg_gen4_v1_data = {
	.name = "qcom-fg-gen4-v1",
	.gen = QCOM_FG_GEN4,
	.temp_in_sram = true,
	.use_dma_sram = true,
	.volt_1b_v1 = false,
	.bytes_per_word = 2,
	.ki_coeff_denr = 61035,
	.slope_limit_denr = 1000000,
	.esr_pulse_numr = 1000,
	.esr_pulse_denr = 15625,
	.profile_load_word = 65,
	.profile_len = 416,
	.batt_temp = { .word = 328, .offset = 0, .len = 2 },
	.voltage_pred = { .word = 432, .offset = 0, .len = 2 },
	.ocv = { .word = 417, .offset = 0, .len = 2 },
	.vbat_final = { .word = 321, .offset = 0, .len = 2 },
	.ibat_final = { .word = 320, .offset = 0, .len = 2 },
	.vbatt_full = { .word = 23, .offset = 0, .len = 2 },
	.esr = { .word = 331, .offset = 0, .len = 2 },
	.esr_act = { .word = 342, .offset = 0, .len = 2 },
	.esr_mdl = { .word = 335, .offset = 0, .len = 2 },
	.esr_char = { .word = 336, .offset = 0, .len = 2 },
	.esr_delta_dischg = { .word = 340, .offset = 0, .len = 2 },
	.esr_delta_chg = { .word = 341, .offset = 0, .len = 2 },
	.rslow = { .word = 368, .offset = 0, .len = 2 },
	.act_batt_cap = { .word = 285, .offset = 0, .len = 2 },
	.nom_cap = { .word = 271, .offset = 0, .len = 2 },
	.batt_soc = { .word = 449, .offset = 0, .len = 4 },
	.full_soc = { .word = 455, .offset = 0, .len = 2 },
	.monotonic_soc = { .word = 463, .offset = 0, .len = 2 },
	.cc_soc = { .word = 460, .offset = 0, .len = 4 },
	.cc_soc_sw = { .word = 458, .offset = 0, .len = 4 },
	.cycle_count = { .word = 291, .offset = 0, .len = 16 },
	.cutoff_volt = { .word = 20, .offset = 0, .len = 2 },
	.vbatt_low = { .word = 35, .offset = 1, .len = 1 },
	.sys_term_curr = { .word = 22, .offset = 0, .len = 2 },
	.cutoff_curr = { .word = 19, .offset = 0, .len = 2 },
	.delta_msoc_thr = { .word = 32, .offset = 1, .len = 1 },
	.delta_bsoc_thr = { .word = 30, .offset = 1, .len = 1 },
	.esr_pulse_thresh = { .word = 12, .offset = 1, .len = 1 },
	.esr_cal_soc_min = { .word = 10, .offset = 1, .len = 1 },
	.esr_cal_soc_max = { .word = 11, .offset = 0, .len = 1 },
	.esr_cal_temp_min = { .word = 11, .offset = 1, .len = 1 },
	.esr_cal_temp_max = { .word = 12, .offset = 0, .len = 1 },
	.delta_esr_thr = { .word = 14, .offset = 0, .len = 2 },
	.slope_limit = { .word = 32, .offset = 0, .len = 1 },
	.sys_config = { .word = 60, .offset = 0, .len = 1 },
	.batt_temp_hot = { .word = 9, .offset = 0, .len = 1 },
	.batt_temp_cold = { .word = 9, .offset = 1, .len = 1 },
	.batt_temp_hyst_delta = { .word = 10, .offset = 0, .len = 1 },
	.batt_therm_coeff = { .word = 4, .offset = 0, .len = 10 },
	.batt_therm_ctr_offset = { .word = 3, .offset = 1, .len = 1 },
	.rslow_coeff_dischg = { .word = 78, .offset = 0, .len = 4 },
	.batt_age_level = { .word = 288, .offset = 0, .len = 1 },
	.ki_coeff_low_dischg = { .word = 25, .offset = 1, .len = 1 },
	.ki_coeff_med_dischg = { .word = 26, .offset = 0, .len = 1 },
	.ki_coeff_hi_dischg = { .word = 26, .offset = 1, .len = 1 },
	.ki_coeff_low_chg = { .word = 28, .offset = 0, .len = 1 },
	.ki_coeff_med_chg = { .word = 28, .offset = 1, .len = 1 },
	.ki_coeff_hi_chg = { .word = 29, .offset = 0, .len = 1 },
	.ki_coeff_cutoff = { .word = 21, .offset = 0, .len = 1 },
	.ki_coeff_full_soc = { .word = 24, .offset = 1, .len = 1 },
	.ki_coeff_lo_med_chg_thr = { .word = 29, .offset = 1, .len = 1 },
	.ki_coeff_med_hi_chg_thr = { .word = 30, .offset = 0, .len = 1 },
	.ki_coeff_lo_med_dchg_thr = { .word = 27, .offset = 0, .len = 1 },
	.ki_coeff_med_hi_dchg_thr = { .word = 27, .offset = 1, .len = 1 },
	.esr_timer_dischg_max = { .word = 17, .offset = 0, .len = 1 },
	.esr_timer_dischg_init = { .word = 17, .offset = 1, .len = 1 },
	.esr_timer_chg_max = { .word = 18, .offset = 0, .len = 1 },
	.esr_timer_chg_init = { .word = 18, .offset = 1, .len = 1 },
	.rconn = { .word = 275, .offset = 0, .len = 2 },
	.profile_integrity = { .word = 299, .offset = 0, .len = 1 },
};

static const struct qcom_fg_gen_data qcom_fg_gen4_v2_data = {
	.name = "qcom-fg-gen4-v2",
	.gen = QCOM_FG_GEN4,
	.temp_in_sram = true,
	.use_dma_sram = true,
	.volt_1b_v1 = false,
	.bytes_per_word = 2,
	.ki_coeff_denr = 61035,
	.slope_limit_denr = 1000000,
	.esr_pulse_numr = 1000,
	.esr_pulse_denr = 15625,
	.profile_load_word = 65,
	.profile_len = 416,
	.batt_temp = { .word = 328, .offset = 0, .len = 2 },
	.vbat_tau = { .word = 3, .offset = 0, .len = 1 },
	.voltage_pred = { .word = 440, .offset = 0, .len = 2 },
	.ocv = { .word = 425, .offset = 0, .len = 2 },
	.vbat_flt = { .word = 326, .offset = 0, .len = 4 },
	.ibat_flt = { .word = 322, .offset = 0, .len = 4 },
	.vbat_final = { .word = 321, .offset = 0, .len = 2 },
	.ibat_final = { .word = 320, .offset = 0, .len = 2 },
	.vbatt_full = { .word = 23, .offset = 0, .len = 2 },
	.esr = { .word = 331, .offset = 0, .len = 2 },
	.esr_act = { .word = 342, .offset = 0, .len = 2 },
	.esr_mdl = { .word = 335, .offset = 0, .len = 2 },
	.esr_char = { .word = 336, .offset = 0, .len = 2 },
	.esr_delta_dischg = { .word = 340, .offset = 0, .len = 2 },
	.esr_delta_chg = { .word = 341, .offset = 0, .len = 2 },
	.rslow = { .word = 371, .offset = 0, .len = 2 },
	.act_batt_cap = { .word = 287, .offset = 0, .len = 2 },
	.nom_cap = { .word = 271, .offset = 0, .len = 2 },
	.batt_soc = { .word = 455, .offset = 0, .len = 4 },
	.full_soc = { .word = 461, .offset = 0, .len = 2 },
	.monotonic_soc = { .word = 469, .offset = 0, .len = 2 },
	.cc_soc = { .word = 466, .offset = 0, .len = 4 },
	.cc_soc_sw = { .word = 464, .offset = 0, .len = 4 },
	.cycle_count = { .word = 291, .offset = 0, .len = 16 },
	.cutoff_volt = { .word = 20, .offset = 0, .len = 2 },
	.vbatt_low = { .word = 35, .offset = 1, .len = 1 },
	.sys_term_curr = { .word = 22, .offset = 0, .len = 2 },
	.cutoff_curr = { .word = 19, .offset = 0, .len = 2 },
	.delta_msoc_thr = { .word = 32, .offset = 1, .len = 1 },
	.delta_bsoc_thr = { .word = 30, .offset = 1, .len = 1 },
	.esr_pulse_thresh = { .word = 12, .offset = 1, .len = 1 },
	.esr_cal_soc_min = { .word = 10, .offset = 1, .len = 1 },
	.esr_cal_soc_max = { .word = 11, .offset = 0, .len = 1 },
	.esr_cal_temp_min = { .word = 11, .offset = 1, .len = 1 },
	.esr_cal_temp_max = { .word = 12, .offset = 0, .len = 1 },
	.delta_esr_thr = { .word = 14, .offset = 0, .len = 2 },
	.slope_limit = { .word = 32, .offset = 0, .len = 1 },
	.sys_config = { .word = 60, .offset = 0, .len = 1 },
	.batt_temp_hot = { .word = 9, .offset = 0, .len = 1 },
	.batt_temp_cold = { .word = 9, .offset = 1, .len = 1 },
	.batt_temp_hyst_delta = { .word = 10, .offset = 0, .len = 1 },
	.batt_therm_coeff = { .word = 4, .offset = 0, .len = 10 },
	.batt_therm_ctr_offset = { .word = 3, .offset = 1, .len = 1 },
	.rslow_coeff_dischg = { .word = 78, .offset = 0, .len = 4 },
	.batt_age_level = { .word = 288, .offset = 0, .len = 1 },
	.ki_coeff_low_dischg = { .word = 25, .offset = 1, .len = 1 },
	.ki_coeff_med_dischg = { .word = 26, .offset = 0, .len = 1 },
	.ki_coeff_hi_dischg = { .word = 26, .offset = 1, .len = 1 },
	.ki_coeff_low_chg = { .word = 28, .offset = 0, .len = 1 },
	.ki_coeff_med_chg = { .word = 28, .offset = 1, .len = 1 },
	.ki_coeff_hi_chg = { .word = 29, .offset = 0, .len = 1 },
	.ki_coeff_cutoff = { .word = 21, .offset = 0, .len = 1 },
	.ki_coeff_full_soc = { .word = 24, .offset = 1, .len = 1 },
	.ki_coeff_lo_med_chg_thr = { .word = 29, .offset = 1, .len = 1 },
	.ki_coeff_med_hi_chg_thr = { .word = 30, .offset = 0, .len = 1 },
	.ki_coeff_lo_med_dchg_thr = { .word = 27, .offset = 0, .len = 1 },
	.ki_coeff_med_hi_dchg_thr = { .word = 27, .offset = 1, .len = 1 },
	.esr_timer_dischg_max = { .word = 17, .offset = 0, .len = 1 },
	.esr_timer_dischg_init = { .word = 17, .offset = 1, .len = 1 },
	.esr_timer_chg_max = { .word = 18, .offset = 0, .len = 1 },
	.esr_timer_chg_init = { .word = 18, .offset = 1, .len = 1 },
	.rconn = { .word = 275, .offset = 0, .len = 2 },
	.profile_integrity = { .word = 299, .offset = 0, .len = 1 },
};

static int qcom_fg_ima_clear_locked(struct qcom_fg_chip *chip)
{
	unsigned int val = 0, hw_sts = 0, exp_sts = 0;
	int ret, tries = 50;

	/* Verbatim IACS clear sequence */
	ret = regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_IMA_CFG,
				 IMA_CFG_IACS_CLR | IMA_CFG_STATIC_CLK_EN,
				 IMA_CFG_IACS_CLR | IMA_CFG_STATIC_CLK_EN);
	if (ret)
		return ret;

	ret = regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_IMA_CTL,
				 IMA_CTL_WR_EN, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_MEM_INTF_CFG,
				 MEM_INTF_CFG_RIF_MEM_ACCESS | MEM_INTF_CFG_IACS_SLCT,
				 MEM_INTF_CFG_RIF_MEM_ACCESS | MEM_INTF_CFG_IACS_SLCT);
	if (ret)
		return ret;

	usleep_range(35, 40);

	while (tries--) {
		if (chip->gen->gen == QCOM_FG_GEN4) {
			regmap_write(chip->regmap, chip->mem_if_base + MEM_IF_ADDR_MSB, 0x04);
			regmap_write(chip->regmap, chip->mem_if_base + MEM_IF_WR_DATA1, 0);
			regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_RD_DATA1, &val);
		} else {
			regmap_write(chip->regmap, chip->mem_if_base + MEM_IF_ADDR_MSB, 0);
			regmap_write(chip->regmap, chip->mem_if_base + MEM_IF_WR_DATA3, 0);
			regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_RD_DATA3, &val);
		}

		regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_IMA_HW_STS, &hw_sts);
		regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_IMA_EXP_STS, &exp_sts);
		if (!hw_sts && !exp_sts)
			break;
		usleep_range(500, 1000);
	}

	ret = regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_IMA_CFG,
				 IMA_CFG_IACS_CLR | IMA_CFG_STATIC_CLK_EN, 0);
	regmap_update_bits(chip->regmap,
			   chip->mem_if_base + MEM_IF_MEM_INTF_CFG,
			   MEM_INTF_CFG_RIF_MEM_ACCESS | MEM_INTF_CFG_IACS_SLCT,
			   0);
	usleep_range(35, 40);
	return ret;
}

static int qcom_fg_ima_wait_ready_locked(struct qcom_fg_chip *chip)
{
	unsigned int sts = 0;
	int i, ret;

	for (i = 0; i < IMA_POLL_TRIES; i++) {
		ret = regmap_read(chip->regmap,
				 chip->mem_if_base + MEM_IF_IMA_OPR_STS, &sts);
		if (ret)
			return ret;
		if (sts & IMA_OPR_STS_IACS_RDY)
			return 0;
		usleep_range(500, 1000);
	}

	return -ETIMEDOUT;
}

static int qcom_fg_get_beat_count_locked(struct qcom_fg_chip *chip, u8 *count)
{
	unsigned int val = 0;
	int ret;

	ret = regmap_read(chip->regmap,
			 chip->mem_if_base + MEM_IF_FG_BEAT_COUNT, &val);
	if (ret)
		return ret;

	*count = val & BEAT_COUNT_MASK;
	return 0;
}

static int qcom_fg_wait_alg_inactive_locked(struct qcom_fg_chip *chip)
{
	unsigned int val = 0;
	int retries = 35, ret;

	/*
	 * : ALG active should assert low within ~164ms
	 * (worst-case ~320ms during ESR pulsing).
 */
	while (retries--) {
		ret = regmap_read(chip->regmap,
				 chip->batt_info_base + BATT_INFO_PEEK_RD,
				 &val);
		if (ret)
			return ret;
		if (!(val & ALG_ACTIVE_BIT)) {
			usleep_range(1000, 1100);
			return 0;
		}
		usleep_range(10000, 10500);
	}

	return -ETIMEDOUT;
}

static int qcom_fg_dma_sram_rw_locked(struct qcom_fg_chip *chip, u16 word,
				 u8 offset, u8 *buf, size_t len,
				 bool is_write)
{
	u8 gnt_bit = (chip->gen->gen == QCOM_FG_GEN4) ?
		 MEM_IF_MEM_GNT_GEN4_BIT : MEM_IF_MEM_GNT_GEN3_BIT;
	unsigned int sts = 0;
	u16 spmi_addr = 0;
	int i, tries = 10, ret;

	for (i = 0; i < ARRAY_SIZE(qcom_fg_gen4_dma_map); i++) {
		if (word >= qcom_fg_gen4_dma_map[i].start &&
		 word <= qcom_fg_gen4_dma_map[i].end) {
			spmi_addr = qcom_fg_gen4_dma_map[i].spmi_base +
				 (word - qcom_fg_gen4_dma_map[i].start) *
				 chip->gen->bytes_per_word + offset;
			break;
		}
	}
	if (!spmi_addr)
		return -EINVAL;

	if (chip->gen == &qcom_fg_gen4_v1_data) {
		ret = qcom_fg_wait_alg_inactive_locked(chip);
		if (ret)
			return ret;
	}

	/* Request DMA access: MEM_ACCESS_REQ=1, IACS_SLCT=0 */
	ret = regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_MEM_INTF_CFG,
				 MEM_INTF_CFG_RIF_MEM_ACCESS |
				 MEM_INTF_CFG_IACS_SLCT,
				 MEM_INTF_CFG_RIF_MEM_ACCESS);
	if (ret)
		return ret;

	ret = regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_MEM_ARB_CFG,
				 MEM_IF_ARB_REQ_BIT, MEM_IF_ARB_REQ_BIT);
	if (ret)
		goto release;

	while (tries--) {
		ret = regmap_read(chip->regmap,
				 chip->mem_if_base + MEM_IF_INT_RT_STS, &sts);
		if (ret)
			goto release;
		if (sts & gnt_bit)
			break;
		usleep_range(5000, 10000);
	}
	if (!(sts & gnt_bit)) {
		ret = -ETIMEDOUT;
		goto release;
	}

	if (chip->gen == &qcom_fg_gen4_v1_data)
		usleep_range(1000, 1100);

	if (is_write)
		ret = regmap_bulk_write(chip->regmap, spmi_addr, buf, len);
	else
		ret = regmap_bulk_read(chip->regmap, spmi_addr, buf, len);

release:
	regmap_update_bits(chip->regmap,
			 chip->mem_if_base + MEM_IF_MEM_INTF_CFG,
			 MEM_INTF_CFG_RIF_MEM_ACCESS |
			 MEM_INTF_CFG_IACS_SLCT, 0);
	regmap_update_bits(chip->regmap,
			 chip->mem_if_base + MEM_IF_MEM_ARB_CFG,
			 MEM_IF_ARB_REQ_BIT, 0);
	return ret;
}

static int qcom_fg_ima_read_word_locked(struct qcom_fg_chip *chip, u16 word,
					u8 offset, u8 *buf, size_t len)
{
	u8 word_buf[4];
	u8 addr[2];
	u8 start_beat = 0, end_beat = 0;
	unsigned int err_sts = 0, exp_sts = 0;
	int attempt, ret = -EIO;

	for (attempt = 0; attempt < IMA_RETRY_COUNT; attempt++) {
		qcom_fg_get_beat_count_locked(chip, &start_beat);

		ret = regmap_update_bits(chip->regmap,
					 chip->mem_if_base + MEM_IF_MEM_INTF_CFG,
					 MEM_INTF_CFG_RIF_MEM_ACCESS | MEM_INTF_CFG_IACS_SLCT,
					 MEM_INTF_CFG_RIF_MEM_ACCESS | MEM_INTF_CFG_IACS_SLCT);
		if (ret)
			return ret;

		ret = regmap_update_bits(chip->regmap,
					 chip->mem_if_base + MEM_IF_IMA_CTL,
					 IMA_CTL_MEM_ACS_BURST | IMA_CTL_WR_EN,
					 0);
		if (ret)
			goto release_and_retry;

		ret = qcom_fg_ima_wait_ready_locked(chip);
		if (ret) {
			qcom_fg_ima_clear_locked(chip);
			goto release_and_retry;
		}

		addr[0] = word & 0xff;
		/* MSB must be 0 on GEN3 FG */
		addr[1] = (chip->gen->gen == QCOM_FG_GEN3) ? 0 : ((word >> 8) & 0xff);
		ret = regmap_bulk_write(chip->regmap,
					chip->mem_if_base + MEM_IF_ADDR_LSB, addr, 2);
		if (ret)
			goto release_and_retry;

		ret = qcom_fg_ima_wait_ready_locked(chip);
		if (ret) {
			qcom_fg_ima_clear_locked(chip);
			goto release_and_retry;
		}

		ret = regmap_bulk_read(chip->regmap,
				 chip->mem_if_base + MEM_IF_RD_DATA0, word_buf, 4);
		if (ret)
			goto release_and_retry;

		regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_IMA_ERR_STS, &err_sts);
		regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_IMA_EXP_STS, &exp_sts);
		if (err_sts || exp_sts) {
			qcom_fg_ima_clear_locked(chip);
			ret = -EIO;
			goto release_and_retry;
		}

		if (len > 1 && !qcom_fg_get_beat_count_locked(chip, &end_beat) &&
		 start_beat != end_beat && attempt + 1 < IMA_RETRY_COUNT) {
			ret = -EAGAIN;
			goto release_and_retry;
		}

		memcpy(buf, &word_buf[offset], len);
		ret = 0;

release_and_retry:
		regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_MEM_INTF_CFG,
				 MEM_INTF_CFG_RIF_MEM_ACCESS |
				 MEM_INTF_CFG_IACS_SLCT, 0);
		usleep_range(35, 40);
		if (!ret)
			return 0;
	}

	return ret;
}

int qcom_fg_sram_read(struct qcom_fg_chip *chip, u16 word, u8 offset,
			 u8 *buf, size_t len)
{
	size_t done = 0;
	int ret = 0;

	if (!buf || len == 0 || offset >= 4)
		return -EINVAL;

	guard(mutex)(&chip->sram_lock);
	qcom_fg_stay_awake(chip, "FG_SRAM", true);

	if (chip->gen->use_dma_sram) {
		ret = qcom_fg_dma_sram_rw_locked(chip, word, offset, buf, len,
						 false);
		goto out;
	}

	while (done < len) {
		size_t chunk = min_t(size_t, 4 - offset, len - done);

		ret = qcom_fg_ima_read_word_locked(chip, word, offset,
						   buf + done, chunk);
		if (ret)
			break;
		done += chunk;
		word++;
		offset = 0;
	}

out:
	qcom_fg_stay_awake(chip, "FG_SRAM", false);
	return ret;
}

int qcom_fg_sram_write(struct qcom_fg_chip *chip, u16 word, u8 offset,
			 const u8 *buf, size_t len)
{
	u8 word_buf[4] = {};
	u8 addr[2];
	u8 byte_en;
	unsigned int err_sts = 0, exp_sts = 0;
	int attempt, ret = -EIO;

	if (!buf || len == 0)
		return -EINVAL;

	guard(mutex)(&chip->sram_lock);
	qcom_fg_stay_awake(chip, "FG_SRAM", true);

	if (chip->gen->use_dma_sram) {
		ret = qcom_fg_dma_sram_rw_locked(chip, word, offset,
						 (u8 *)buf, len, true);
		goto out;
	}

	if (offset + len > 4) {
		ret = -EINVAL;
		goto out;
	}

	memcpy(&word_buf[offset], buf, len);
	byte_en = ((1U << len) - 1) << offset;

	for (attempt = 0; attempt < IMA_RETRY_COUNT; attempt++) {
		ret = regmap_update_bits(chip->regmap,
					 chip->mem_if_base + MEM_IF_MEM_INTF_CFG,
					 MEM_INTF_CFG_RIF_MEM_ACCESS |
					 MEM_INTF_CFG_IACS_SLCT,
					 MEM_INTF_CFG_RIF_MEM_ACCESS |
					 MEM_INTF_CFG_IACS_SLCT);
		if (ret)
			goto out;

		ret = regmap_update_bits(chip->regmap,
					 chip->mem_if_base + MEM_IF_IMA_CTL,
					 IMA_CTL_MEM_ACS_BURST | IMA_CTL_WR_EN,
					 IMA_CTL_WR_EN);
		if (ret)
			goto release_and_retry;

		ret = qcom_fg_ima_wait_ready_locked(chip);
		if (ret) {
			qcom_fg_ima_clear_locked(chip);
			goto release_and_retry;
		}

		ret = regmap_write(chip->regmap,
				 chip->mem_if_base + MEM_IF_IMA_BYTE_EN,
				 byte_en);
		if (ret)
			goto release_and_retry;

		addr[0] = word & 0xff;
		addr[1] = (chip->gen->gen == QCOM_FG_GEN3) ?
			 0 : ((word >> 8) & 0xff);
		ret = regmap_bulk_write(chip->regmap,
					chip->mem_if_base + MEM_IF_ADDR_LSB,
					addr, 2);
		if (ret)
			goto release_and_retry;

		ret = regmap_bulk_write(chip->regmap,
					chip->mem_if_base + MEM_IF_WR_DATA0,
					word_buf, 4);
		if (ret)
			goto release_and_retry;

		ret = qcom_fg_ima_wait_ready_locked(chip);
		if (ret) {
			qcom_fg_ima_clear_locked(chip);
			goto release_and_retry;
		}

		regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_IMA_ERR_STS,
			 &err_sts);
		regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_IMA_EXP_STS,
			 &exp_sts);
		if (err_sts || exp_sts) {
			qcom_fg_ima_clear_locked(chip);
			ret = -EIO;
			goto release_and_retry;
		}

		ret = 0;

release_and_retry:
		regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_MEM_INTF_CFG,
				 MEM_INTF_CFG_RIF_MEM_ACCESS |
				 MEM_INTF_CFG_IACS_SLCT, 0);
		usleep_range(35, 40);
		if (!ret)
			goto out;
	}

out:
	qcom_fg_stay_awake(chip, "FG_SRAM", false);
	return ret;
}

static int qcom_fg_sram_masked_write(struct qcom_fg_chip *chip, u16 word,
				 u8 offset, u8 mask, u8 val)
{
	u8 cur = 0;
	int ret;

	ret = qcom_fg_sram_read(chip, word, offset, &cur, 1);
	if (ret)
		return ret;

	cur &= ~mask;
	cur |= val & mask;
	return qcom_fg_sram_write(chip, word, offset, &cur, 1);
}

int qcom_fg_get_msoc_raw(struct qcom_fg_chip *chip, int *raw)
{
	u8 cap[2];
	int i, ret;

	for (i = 0; i < MAX_READ_TRIES; i++) {
		ret = regmap_bulk_read(chip->regmap,
				 chip->batt_soc_base + BATT_SOC_FG_MONOTONIC_SOC,
				 cap, 2);
		if (ret)
			return ret;
		if (cap[0] == cap[1]) {
			*raw = cap[0];
			return 0;
		}
	}

	return -EIO;
}

static int qcom_fg_get_current(struct qcom_fg_chip *chip, int *ua);
static int qcom_fg_get_voltage(struct qcom_fg_chip *chip, int *uv);
static int qcom_fg_get_cc_soc_sw(struct qcom_fg_chip *chip, int *cc_soc_sw);
int qcom_fg_get_charge_full(struct qcom_fg_chip *chip, int *uah);

bool qcom_fg_is_debug_batt(struct qcom_fg_chip *chip)
{
	u8 buf[2];
	u64 low_ohms, high_ohms;
	u16 code;
	int batt_id_ohms;

	if (!chip->rradc_base || chip->batt_id_kohm <= 0)
		return false;

	if (regmap_bulk_read(chip->regmap,
			 chip->rradc_base + ADC_RR_FAKE_BATT_LOW_LSB,
			 buf, 2))
		return false;
	code = (buf[1] << 8) | buf[0];
	if (chip->gen->gen == QCOM_FG_GEN4) {
		if (code >= MAX_BIAS_CODE)
			return false;
		low_ohms = div_u64((u64)30000 * code, MAX_BIAS_CODE - code);
	} else {
		low_ohms = div_u64((u64)code * 2500000ULL, 150 * 1024);
	}

	if (regmap_bulk_read(chip->regmap,
			 chip->rradc_base + ADC_RR_FAKE_BATT_HIGH_LSB,
			 buf, 2))
		return false;
	code = (buf[1] << 8) | buf[0];
	if (chip->gen->gen == QCOM_FG_GEN4) {
		if (code >= MAX_BIAS_CODE)
			return false;
		high_ohms = div_u64((u64)30000 * code, MAX_BIAS_CODE - code);
	} else {
		high_ohms = div_u64((u64)code * 2500000ULL, 150 * 1024);
	}

	batt_id_ohms = chip->batt_id_kohm * 1000;
	return batt_id_ohms >= low_ohms && batt_id_ohms <= high_ohms;
}

int qcom_fg_get_real_capacity(struct qcom_fg_chip *chip, int *soc)
{
	int raw, ret;

	ret = qcom_fg_get_msoc_raw(chip, &raw);
	if (ret)
		return ret;

	if (raw >= FULL_SOC_RAW)
		*soc = FULL_CAPACITY;
	else if (raw == 0)
		*soc = 0;
	else
		*soc = DIV_ROUND_CLOSEST((raw - 1) * (FULL_CAPACITY - 2),
					 FULL_SOC_RAW - 2) + 1;

	return 0;
}

static int qcom_fg_get_capacity(struct qcom_fg_chip *chip, int *soc)
{
	int msoc = 0, ret;

	if (qcom_fg_is_debug_batt(chip)) {
		*soc = DEBUG_BATT_SOC;
		return 0;
	}

	if (chip->fg_restarting) {
		*soc = chip->last_soc;
		return 0;
	}

	if (chip->battery_missing || !chip->soc_reporting_ready) {
		*soc = BATT_MISS_SOC;
		return 0;
	}

	if (chip->batt_empty) {
		*soc = 0;
		return 0;
	}

	if (chip->hold_soc_while_full &&
	 chip->charge_status == POWER_SUPPLY_STATUS_FULL) {
		*soc = FULL_CAPACITY;
		return 0;
	}

	{
		guard(mutex)(&chip->soc_scale_lock);
		if (chip->soc_scale_mode) {
			*soc = chip->soc_scale_msoc;
			return 0;
		}
	}

	ret = qcom_fg_get_real_capacity(chip, &msoc);
	if (ret)
		return ret;

	if (chip->linearize_soc) {
		guard(mutex)(&chip->charge_full_lock);
		if (chip->delta_soc > 0) {
			*soc = chip->maint_soc;
			return 0;
		}
	}

	*soc = msoc;
	return 0;
}

static int qcom_fg_get_present(struct qcom_fg_chip *chip, int *present)
{
	unsigned int sts = 0;
	int ret;

	if (chip->gen->gen == QCOM_FG_GEN4 && chip->rradc_base) {
		ret = regmap_read(chip->regmap,
				  chip->rradc_base + ADC_RR_INT_RT_STS, &sts);
		if (ret)
			return ret;

		*present = !(sts & ADC_RR_BT_MISS_BIT);
		return 0;
	}

	ret = regmap_read(chip->regmap,
			 chip->batt_info_base + BATT_INFO_BATT_MISSING_STS,
			 &sts);
	if (ret)
		return ret;

	*present = !(sts & (BATT_MISSING_HW_BIT | BATT_MISSING_ALG_BIT |
			 BATT_MISSING_CMP_BIT));
	return 0;
}

static int qcom_fg_read_cycle_buckets_sram(struct qcom_fg_chip *chip,
					 u16 buckets[FG_CYCLE_BUCKETS])
{
	u8 buf[4];
	int i, ret;

	if (!chip->gen->cycle_count.len)
		return -ENODATA;

	if (chip->gen->use_dma_sram) {
		u8 raw[16];

		ret = qcom_fg_sram_read(chip, chip->gen->cycle_count.word, 0,
					raw, sizeof(raw));
		if (ret)
			return ret;
		for (i = 0; i < FG_CYCLE_BUCKETS; i++)
			buckets[i] = (raw[i * 2 + 1] << 8) | raw[i * 2];
		return 0;
	}

	for (i = 0; i < 4; i++) {
		ret = qcom_fg_sram_read(chip, chip->gen->cycle_count.word + i,
					0, buf, 4);
		if (ret)
			return ret;
		buckets[i * 2] = (buf[1] << 8) | buf[0];
		buckets[i * 2 + 1] = (buf[3] << 8) | buf[2];
	}
	return 0;
}

static bool qcom_fg_sdam_cookie_valid(struct qcom_fg_chip *chip)
{
	u32 cookie = 0;

	if (!chip->fg_nvmem)
		return false;

	if (nvmem_device_read(chip->fg_nvmem, SDAM_COOKIE_OFFSET_4BYTE,
			 4, &cookie) != 4)
		return false;

	return cookie == SDAM_COOKIE_4BYTE;
}

static void qcom_fg_cycle_count_init(struct qcom_fg_chip *chip)
{
	u8 raw[16] = {};
	int i;

	guard(mutex)(&chip->cc.lock);

	chip->cc.last_bucket = -1;

	if (chip->fg_nvmem && qcom_fg_sdam_cookie_valid(chip)) {
		if (nvmem_device_read(chip->fg_nvmem, SDAM_CYCLE_COUNT_OFFSET,
				 16, raw) == 16) {
			for (i = 0; i < FG_CYCLE_BUCKETS; i++)
				chip->cc.count[i] = (raw[i * 2 + 1] << 8) |
						 raw[i * 2];
			chip->cc.restored = true;
			return;
		}
	}

	if (!qcom_fg_read_cycle_buckets_sram(chip, chip->cc.count)) {
		chip->cc.restored = true;
		if (chip->fg_nvmem) {
			u32 cookie = SDAM_COOKIE_4BYTE;

			for (i = 0; i < FG_CYCLE_BUCKETS; i++) {
				raw[i * 2] = chip->cc.count[i] & 0xff;
				raw[i * 2 + 1] = (chip->cc.count[i] >> 8) & 0xff;
			}
			nvmem_device_write(chip->fg_nvmem,
					 SDAM_CYCLE_COUNT_OFFSET, 16, raw);
			nvmem_device_write(chip->fg_nvmem,
					 SDAM_COOKIE_OFFSET_4BYTE, 4,
					 &cookie);
		}
	}
}

static int qcom_fg_store_cycle_bucket(struct qcom_fg_chip *chip, int id)
{
	u8 buf[2];
	u16 word;
	u8 offset;
	int ret = 0;

	if (id < 0 || id >= FG_CYCLE_BUCKETS)
		return -EINVAL;

	buf[0] = chip->cc.count[id] & 0xff;
	buf[1] = (chip->cc.count[id] >> 8) & 0xff;

	if (chip->gen->cycle_count.len) {
		if (chip->gen->use_dma_sram) {
			word = chip->gen->cycle_count.word + id;
			offset = 0;
		} else {
			word = chip->gen->cycle_count.word + (id / 2);
			offset = (id % 2) * 2;
		}
		ret = qcom_fg_sram_write(chip, word, offset, buf, 2);
	}

	if (chip->fg_nvmem) {
		u32 cookie = SDAM_COOKIE_4BYTE;

		nvmem_device_write(chip->fg_nvmem,
				 SDAM_CYCLE_COUNT_OFFSET + (id * 2), 2, buf);
		nvmem_device_write(chip->fg_nvmem, SDAM_COOKIE_OFFSET_4BYTE,
				 4, &cookie);
	}

	return ret;
}

static void qcom_fg_cycle_count_update(struct qcom_fg_chip *chip)
{
	int batt_soc = 0, id, i, soc_thresh;
	bool charge_done = (chip->charge_status == POWER_SUPPLY_STATUS_FULL);
	bool input_present = (chip->charge_status == POWER_SUPPLY_STATUS_CHARGING ||
			 chip->charge_status == POWER_SUPPLY_STATUS_FULL);

	if (!chip->cycle_counter_en || chip->battery_missing)
		return;

	if (qcom_fg_get_real_capacity(chip, &batt_soc))
		return;

	guard(mutex)(&chip->cc.lock);

	id = clamp_t(int, (batt_soc * FG_CYCLE_BUCKETS) / FULL_CAPACITY,
		 0, FG_CYCLE_BUCKETS - 1);

	if (chip->charge_status == POWER_SUPPLY_STATUS_CHARGING) {
		if (!chip->cc.started[id] && id != chip->cc.last_bucket) {
			chip->cc.started[id] = true;
			chip->cc.last_soc[id] = batt_soc;
		}
	} else if (charge_done || !input_present) {
		int bucket_pct = FULL_CAPACITY / FG_CYCLE_BUCKETS;

		for (i = 0; i < FG_CYCLE_BUCKETS; i++) {
			soc_thresh = chip->cc.last_soc[i] + (bucket_pct / 2);
			if (chip->cc.started[i] && batt_soc > soc_thresh) {
				if (chip->cc.count[i] < U16_MAX)
					chip->cc.count[i]++;
				qcom_fg_store_cycle_bucket(chip, i);
				chip->cc.last_soc[i] = 0;
				chip->cc.started[i] = false;
				chip->cc.last_bucket = i;
			}
		}
	}
}

static int qcom_fg_get_cycle_buckets(struct qcom_fg_chip *chip,
				 u16 buckets[FG_CYCLE_BUCKETS])
{
	{
		guard(mutex)(&chip->cc.lock);
		if (chip->cc.restored) {
			memcpy(buckets, chip->cc.count,
			 sizeof(u16) * FG_CYCLE_BUCKETS);
			return 0;
		}
	}

	return qcom_fg_read_cycle_buckets_sram(chip, buckets);
}

static int qcom_fg_get_cycle_count(struct qcom_fg_chip *chip, int *cycles)
{
	u16 buckets[FG_CYCLE_BUCKETS];
	u32 sum = 0;
	int i, ret;

	ret = qcom_fg_get_cycle_buckets(chip, buckets);
	if (ret)
		return ret;

	for (i = 0; i < FG_CYCLE_BUCKETS; i++)
		sum += buckets[i];

	*cycles = sum / FG_CYCLE_BUCKETS;
	return 0;
}

static void qcom_fg_ttf_sample_current(struct qcom_fg_chip *chip)
{
	int curr_ua = 0;

	if (qcom_fg_get_current(chip, &curr_ua))
		return;

	guard(mutex)(&chip->ttf.lock);
	chip->ttf.ibatt_buf[chip->ttf.head] = curr_ua;
	chip->ttf.head = (chip->ttf.head + 1) % TTF_CIRC_BUF_SIZE;
	if (chip->ttf.count < TTF_CIRC_BUF_SIZE)
		chip->ttf.count++;
}

static int qcom_fg_ttf_get_avg_current(struct qcom_fg_chip *chip, int *avg_ua)
{
	s64 sum = 0;
	int i, count;

	{
		guard(mutex)(&chip->ttf.lock);
		count = chip->ttf.count;
		if (count > 0) {
			for (i = 0; i < count; i++)
				sum += chip->ttf.ibatt_buf[i];
			*avg_ua = (int)div_s64(sum, count);
			return 0;
		}
	}

	return qcom_fg_get_current(chip, avg_ua);
}

int qcom_fg_get_ttf(struct qcom_fg_chip *chip, int *sec)
{
	int soc = 0, full_uah = 0, curr_ua = 0, vbatt_uv = 0, ret;
	int cv_soc = 80, iterm_ua;
	u64 cc_sec = 0, cv_sec = 0;

	if (chip->charge_status != POWER_SUPPLY_STATUS_CHARGING) {
		*sec = -1;
		return 0;
	}

	ret = qcom_fg_get_capacity(chip, &soc);
	if (ret)
		return ret;
	if (soc >= FULL_CAPACITY) {
		*sec = 0;
		return 0;
	}

	ret = qcom_fg_get_charge_full(chip, &full_uah);
	if (ret)
		return ret;

	qcom_fg_ttf_sample_current(chip);
	ret = qcom_fg_ttf_get_avg_current(chip, &curr_ua);
	if (ret)
		return ret;
	if (curr_ua <= 50000) {
		*sec = -1;
		return 0;
	}

	iterm_ua = chip->chg_term_curr_ma > 0 ?
		 chip->chg_term_curr_ma * 1000 : 100000;
	if (iterm_ua >= curr_ua)
		iterm_ua = curr_ua / 2;

	/*
	 * Model CC + CV taper phases:
	 * - Below CV threshold (80% SOC or VBAT < Vmax - 50mV): CC at avg curr
	 * - Above CV threshold: linear taper from curr_ua down to iterm_ua
 */
	if (chip->batt_info && chip->batt_info->voltage_max_design_uv > 0 &&
	 !qcom_fg_get_voltage(chip, &vbatt_uv) &&
	 vbatt_uv >= chip->batt_info->voltage_max_design_uv - 50000)
		cv_soc = soc;

	if (soc < cv_soc) {
		cc_sec = div_u64((u64)full_uah * (cv_soc - soc) * 36, curr_ua);
		cv_sec = div_u64((u64)full_uah * (FULL_CAPACITY - cv_soc) * 36,
				 (curr_ua + iterm_ua) / 2);
	} else {
		cv_sec = div_u64((u64)full_uah * (FULL_CAPACITY - soc) * 36,
				 (curr_ua + iterm_ua) / 2);
	}

	*sec = (int)(cc_sec + cv_sec);
	return 0;
}

int qcom_fg_get_tte(struct qcom_fg_chip *chip, int *sec)
{
	int soc = 0, full_uah = 0, curr_ua = 0, ret;

	qcom_fg_ttf_sample_current(chip);
	ret = qcom_fg_ttf_get_avg_current(chip, &curr_ua);
	if (ret)
		return ret;
	if (curr_ua >= -50000) {
		*sec = -1;
		return 0;
	}

	ret = qcom_fg_get_capacity(chip, &soc);
	if (ret)
		return ret;

	ret = qcom_fg_get_charge_full(chip, &full_uah);
	if (ret)
		return ret;

	*sec = div_u64((u64)full_uah * soc * 36, -curr_ua);
	return 0;
}

static int qcom_fg_get_voltage(struct qcom_fg_chip *chip, int *uv)
{
	u8 buf[2], cp[2];
	u16 raw;
	int i, ret;

	for (i = 0; i < MAX_READ_TRIES; i++) {
		ret = regmap_bulk_read(chip->regmap,
				 chip->batt_info_base + BATT_INFO_VBATT_LSB,
				 buf, 2);
		if (ret)
			return ret;

		ret = regmap_bulk_read(chip->regmap,
				 chip->batt_info_base + BATT_INFO_VBATT_LSB_CP,
				 cp, 2);
		if (ret)
			return ret;

		if (buf[0] == cp[0] && buf[1] == cp[1]) {
			raw = chip->gen->vbatt_ibatt_be ?
			      ((buf[0] << 8) | buf[1]) :
			      ((buf[1] << 8) | buf[0]);
			*uv = div_u64((u64)raw * BATT_VOLTAGE_NUMR,
				 BATT_VOLTAGE_DENR);
			return 0;
		}
	}

	return -EIO;
}

static int qcom_fg_get_current(struct qcom_fg_chip *chip, int *ua)
{
	u8 buf[2], cp[2];
	s32 raw;
	int i, ret;

	for (i = 0; i < MAX_READ_TRIES; i++) {
		ret = regmap_bulk_read(chip->regmap,
				 chip->batt_info_base + BATT_INFO_IBATT_LSB,
				 buf, 2);
		if (ret)
			return ret;

		ret = regmap_bulk_read(chip->regmap,
				 chip->batt_info_base + BATT_INFO_IBATT_LSB_CP,
				 cp, 2);
		if (ret)
			return ret;

		if (buf[0] == cp[0] && buf[1] == cp[1]) {
			u16 raw16 = chip->gen->vbatt_ibatt_be ?
				    ((buf[0] << 8) | buf[1]) :
				    ((buf[1] << 8) | buf[0]);

			raw = sign_extend32(raw16, 15);
			/*
			 * Hardware reports positive on discharge; negate to
			 * mainline power_supply convention (+charging, -discharging).
 */
			*ua = -div_s64((s64)raw * BATT_CURRENT_NUMR,
				 BATT_CURRENT_DENR);
			return 0;
		}
	}

	return -EIO;
}

static int qcom_fg_get_temperature(struct qcom_fg_chip *chip, int *decidegc)
{
	u8 buf[2];
	int ret;

	if (chip->gen->temp_in_sram) {
		u16 raw;

		ret = qcom_fg_sram_read(chip, chip->gen->batt_temp.word,
					chip->gen->batt_temp.offset, buf, 2);
		if (ret)
			return ret;

		raw = (buf[1] << 8) | buf[0];
		*decidegc = sign_extend32(raw, 9) * 100 / 40;
		return 0;
	}

	ret = regmap_bulk_read(chip->regmap,
			 chip->batt_info_base + BATT_INFO_BATT_TEMP_LSB,
			 buf, 2);
	if (ret)
		return ret;

	{
		int temp = ((buf[1] & BATT_TEMP_MSB_MASK) << 8) |
			 (buf[0] & BATT_TEMP_LSB_MASK);
		temp = DIV_ROUND_CLOSEST(temp, 4);
		*decidegc = (temp - 273) * 10;
	}

	return 0;
}

static int qcom_fg_get_sram_u16_scaled(struct qcom_fg_chip *chip,
				 const struct qcom_fg_sram_loc *loc,
				 u32 numr, u32 denr, bool mask_15b,
				 int *out)
{
	u8 buf[2];
	u16 raw;
	int ret;

	ret = qcom_fg_sram_read(chip, loc->word, loc->offset, buf, 2);
	if (ret)
		return ret;

	raw = (buf[1] << 8) | buf[0];
	if (mask_15b)
		raw &= GENMASK(14, 0);

	*out = div_u64((u64)raw * numr, denr);
	return 0;
}

int qcom_fg_get_esr(struct qcom_fg_chip *chip, int *uohm)
{
	const struct qcom_fg_sram_loc *loc = chip->gen->esr_act.len ?
					 &chip->gen->esr_act :
					 &chip->gen->esr;

	return qcom_fg_get_sram_u16_scaled(chip, loc,
					 SRAM_VOLT_15B_NUMR,
					 SRAM_VOLT_15B_DENR, false, uohm);
}

int qcom_fg_get_esr_actual(struct qcom_fg_chip *chip, int *uohm)
{
	if (chip->esr_actual_override > 0) {
		*uohm = chip->esr_actual_override;
		return 0;
	}
	return qcom_fg_get_esr(chip, uohm);
}

int qcom_fg_get_esr_nominal(struct qcom_fg_chip *chip, int *uohm)
{
	const struct qcom_fg_sram_loc *loc = chip->gen->esr_mdl.len ?
					 &chip->gen->esr_mdl :
					 &chip->gen->esr;

	if (chip->esr_nominal_override > 0) {
		*uohm = chip->esr_nominal_override;
		return 0;
	}
	return qcom_fg_get_sram_u16_scaled(chip, loc,
					 SRAM_VOLT_15B_NUMR,
					 SRAM_VOLT_15B_DENR, false, uohm);
}

static int qcom_fg_get_rslow(struct qcom_fg_chip *chip, int *uohm)
{
	return qcom_fg_get_sram_u16_scaled(chip, &chip->gen->rslow,
					 SRAM_VOLT_15B_NUMR,
					 SRAM_VOLT_15B_DENR, false, uohm);
}

static int qcom_fg_get_battery_resistance(struct qcom_fg_chip *chip, int *uohm)
{
	int esr_uohm = 0, rslow_uohm = 0, ret;

	ret = qcom_fg_get_esr(chip, &esr_uohm);
	if (ret)
		return ret;

	if (!qcom_fg_get_rslow(chip, &rslow_uohm))
		esr_uohm += rslow_uohm;

	/*
	 * 5-pin battery sensing: deduct connector /
	 * protection resistance when dedicated sense pins isolate pack terminals.
 */
	if (chip->five_pin_battery) {
		int rprot_uohm = 0;

		if (chip->gen->vbat_final.len == 2 &&
		 chip->gen->ibat_final.len == 2) {
			struct qcom_power_voter *fv_voter = qcom_voter_find("FV");
			int fv_uv = fv_voter ? qcom_voter_get_effective(fv_voter) : 0;
			int vbat_final_uv = 0;
			u8 ibuf[2];

			if (fv_uv > 0 &&
			 !qcom_fg_get_sram_u16_scaled(chip, &chip->gen->vbat_final,
							 SRAM_VOLT_15B_NUMR,
							 SRAM_VOLT_15B_DENR,
							 true, &vbat_final_uv) &&
			 !qcom_fg_sram_read(chip, chip->gen->ibat_final.word,
					 chip->gen->ibat_final.offset,
					 ibuf, 2)) {
				s32 iraw = sign_extend32((ibuf[1] << 8) | ibuf[0], 15);
				int ibat_final_ua = div_s64((s64)iraw * 488282, 1000);

				if (ibat_final_ua) {
					int v_delta = abs(vbat_final_uv - fv_uv);

					rprot_uohm = div64_u64((u64)v_delta * 1000000ULL,
							 abs(ibat_final_ua));
				}
			}
		}

		if (rprot_uohm > 0 && esr_uohm > rprot_uohm)
			esr_uohm -= rprot_uohm;
		else if (chip->rconn_uohm > 0 && esr_uohm > chip->rconn_uohm)
			esr_uohm -= chip->rconn_uohm;
	}

	*uohm = esr_uohm;
	return 0;
}

int qcom_fg_get_ocv(struct qcom_fg_chip *chip, int *uv)
{
	return qcom_fg_get_sram_u16_scaled(chip, &chip->gen->ocv,
					 SRAM_VOLT_15B_NUMR,
					 SRAM_VOLT_15B_DENR, true, uv);
}

int qcom_fg_get_voltage_avg(struct qcom_fg_chip *chip, int *uv)
{
	/* Gen4 v2 VBAT_FLT 24-bit filtered voltage */
	if (chip->gen->vbat_flt.len == 4) {
		u8 buf[4];
		u32 raw;
		int msb, lsb, val, ret;

		ret = qcom_fg_sram_read(chip, chip->gen->vbat_flt.word,
					chip->gen->vbat_flt.offset, buf, 4);
		if (!ret) {
			raw = (buf[3] << 24) | (buf[2] << 16) |
			 (buf[1] << 8) | buf[0];
			msb = raw & GENMASK(27, 16);
			lsb = raw & GENMASK(11, 0);
			val = (msb >> 4) | lsb;
			*uv = div_s64((s64)val * 19073, 10000);
			return 0;
		}
	}

	if (chip->gen->vbat_final.len == 2) {
		if (!qcom_fg_get_sram_u16_scaled(chip, &chip->gen->vbat_final,
						 SRAM_VOLT_15B_NUMR,
						 SRAM_VOLT_15B_DENR, true, uv))
			return 0;
	}

	return qcom_fg_get_voltage(chip, uv);
}

int qcom_fg_get_current_avg(struct qcom_fg_chip *chip, int *ua)
{
	/* Gen4 v2 IBAT_FLT 24-bit filtered current */
	if (chip->gen->ibat_flt.len == 4) {
		u8 buf[4];
		u32 raw;
		int msb, lsb, val, ret;

		ret = qcom_fg_sram_read(chip, chip->gen->ibat_flt.word,
					chip->gen->ibat_flt.offset, buf, 4);
		if (!ret) {
			raw = (buf[3] << 24) | (buf[2] << 16) |
			 (buf[1] << 8) | buf[0];
			msb = raw & GENMASK(27, 16);
			lsb = raw & GENMASK(11, 0);
			val = sign_extend32((msb >> 4) | lsb, 23);
			/* Negate hardware discharge-positive to mainline sign */
			*ua = -div_s64((s64)val * 19073, 10000);
			return 0;
		}
	}

	if (chip->gen->ibat_final.len == 2) {
		u8 buf[2];
		s32 raw;

		if (!qcom_fg_sram_read(chip, chip->gen->ibat_final.word,
				 chip->gen->ibat_final.offset, buf, 2)) {
			raw = sign_extend32((buf[1] << 8) | buf[0], 15);
			*ua = -div_s64((s64)raw * 488282, 1000);
			return 0;
		}
	}

	return qcom_fg_ttf_get_avg_current(chip, ua);
}

int qcom_fg_get_batt_power_max(struct qcom_fg_chip *chip, int *uw, bool average)
{
	int v_min, v_pred = 0, esr_uohm = 0, rslow_uohm = 0, denom, ret;
	s64 power;

	if (chip->gen->voltage_pred.len == 2)
		ret = qcom_fg_get_sram_u16_scaled(chip, &chip->gen->voltage_pred,
						 SRAM_VOLT_15B_NUMR,
						 SRAM_VOLT_15B_DENR, true,
						 &v_pred);
	else
		ret = qcom_fg_get_voltage(chip, &v_pred);
	if (ret)
		return ret;

	v_min = (chip->sys_min_volt_mv > 0 ?
		 chip->sys_min_volt_mv : DEFAULT_SYS_MIN_VOLT_MV) * 1000;
	if (v_pred <= v_min) {
		*uw = 0;
		return 0;
	}

	ret = qcom_fg_get_esr(chip, &esr_uohm);
	if (ret)
		return ret;

	denom = esr_uohm;
	if (average && !qcom_fg_get_rslow(chip, &rslow_uohm))
		denom += rslow_uohm;
	if (denom <= 0)
		return -ENODATA;

	/* : P_uW = Vmin_uV * (Vpred_uV - Vmin_uV) / R_uOhm */
	power = div_s64((s64)v_min * (v_pred - v_min), denom);
	*uw = (int)clamp_t(s64, power, 0, INT_MAX);
	return 0;
}

int qcom_fg_get_charge_counter(struct qcom_fg_chip *chip, int *uah)
{
	int cc_soc_sw = 0, full_uah = 0, ret;

	ret = qcom_fg_get_cc_soc_sw(chip, &cc_soc_sw);
	if (ret)
		return ret;

	{
		guard(mutex)(&chip->cl.lock);
		full_uah = (int)chip->cl.learned_cap_uah;
	}
	if (full_uah <= 0) {
		ret = qcom_fg_get_charge_full(chip, &full_uah);
		if (ret)
			return ret;
	}

	*uah = (int)div_s64((s64)cc_soc_sw * full_uah, CC_SOC_30BIT);
	return 0;
}

int qcom_fg_get_charge_counter_shadow(struct qcom_fg_chip *chip, int *uah)
{
	u8 raw[4];
	u32 batt_soc;
	int full_uah = 0, ret;

	ret = qcom_fg_sram_read(chip, chip->gen->batt_soc.word,
				chip->gen->batt_soc.offset, raw, 4);
	if (ret)
		return ret;

	batt_soc = (raw[3] << 24) | (raw[2] << 16) | (raw[1] << 8) | raw[0];
	{
		guard(mutex)(&chip->cl.lock);
		full_uah = (int)chip->cl.learned_cap_uah;
	}
	if (full_uah <= 0) {
		ret = qcom_fg_get_charge_full(chip, &full_uah);
		if (ret)
			return ret;
	}

	*uah = (int)div_u64((u64)batt_soc * full_uah, BATT_SOC_32BIT);
	return 0;
}

int qcom_fg_get_charge_raw(struct qcom_fg_chip *chip, int *uah)
{
	u8 raw[4];
	int cc_soc, nom_uah = 0, ret;

	ret = qcom_fg_sram_read(chip, chip->gen->cc_soc.word,
				chip->gen->cc_soc.offset, raw, 4);
	if (ret)
		return ret;

	cc_soc = (s32)((raw[3] << 24) | (raw[2] << 16) |
		       (raw[1] << 8) | raw[0]);
	{
		guard(mutex)(&chip->cl.lock);
		nom_uah = (int)chip->cl.nom_cap_uah;
	}
	if (nom_uah <= 0) {
		ret = qcom_fg_get_charge_full(chip, &nom_uah);
		if (ret)
			return ret;
	}

	*uah = (int)div_s64((s64)cc_soc * nom_uah, CC_SOC_30BIT);
	return 0;
}

static int qcom_fg_read_act_batt_cap(struct qcom_fg_chip *chip, int *uah)
{
	u8 buf[2];
	u16 cap_mah;
	int ret;

	ret = qcom_fg_sram_read(chip, chip->gen->act_batt_cap.word,
				chip->gen->act_batt_cap.offset, buf, 2);
	if (ret)
		return ret;

	cap_mah = (buf[1] << 8) | buf[0];
	if (cap_mah == 0 && chip->batt_info &&
	    chip->batt_info->charge_full_design_uah > 0) {
		*uah = chip->batt_info->charge_full_design_uah;
		return 0;
	}

	*uah = (int)cap_mah * 1000;
	return 0;
}

int qcom_fg_get_charge_full(struct qcom_fg_chip *chip, int *uah)
{
	s64 learned_uah;

	scoped_guard(mutex, &chip->cl.lock)
		learned_uah = chip->cl.learned_cap_uah;
	if (learned_uah > 0) {
		*uah = (int)learned_uah;
		return 0;
	}

	return qcom_fg_read_act_batt_cap(chip, uah);
}

static int qcom_fg_get_temp_threshold(struct qcom_fg_chip *chip,
				 enum power_supply_property psp,
				 int *decidegc)
{
	unsigned int reg, val;
	int ret;

	if (chip->gen->gen == QCOM_FG_GEN4) {
		const struct qcom_fg_sram_loc *loc;
		u8 raw = 0;

		if (psp == POWER_SUPPLY_PROP_TEMP_MIN)
			loc = &chip->gen->batt_temp_cold;
		else if (psp == POWER_SUPPLY_PROP_TEMP_MAX)
			loc = &chip->gen->batt_temp_hot;
		else
			return -ENODATA;

		if (!loc->len)
			return -ENODATA;

		ret = qcom_fg_sram_read(chip, loc->word, loc->offset, &raw, 1);
		if (ret)
			return ret;

		*decidegc = (s8)raw * 10;
		return 0;
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_TEMP_MIN:
		reg = BATT_INFO_JEITA_TOO_COLD;
		break;
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:
		reg = BATT_INFO_JEITA_COLD;
		break;
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:
		reg = BATT_INFO_JEITA_HOT;
		break;
	case POWER_SUPPLY_PROP_TEMP_MAX:
		reg = BATT_INFO_JEITA_TOO_HOT;
		break;
	default:
		return -EINVAL;
	}

	ret = regmap_read(chip->regmap, chip->batt_info_base + reg, &val);
	if (ret)
		return ret;

	/* Hardware resolution is 0.5 degC/LSB with -30 degC offset */
	*decidegc = ((int)val * 5) - (JEITA_TEMP_OFFSET_DEGC * 10);
	return 0;
}

static int qcom_fg_get_health(struct qcom_fg_chip *chip, int *health)
{
	unsigned int sts = 0;
	int ret;

	if (chip->gen->gen == QCOM_FG_GEN4) {
		*health = POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	}

	ret = regmap_read(chip->regmap,
			 chip->batt_info_base + BATT_INFO_BATT_TEMP_STS, &sts);
	if (ret)
		return ret;

	if (sts & JEITA_TOO_HOT_BIT)
		*health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (sts & JEITA_TOO_COLD_BIT)
		*health = POWER_SUPPLY_HEALTH_COLD;
	else if (sts & JEITA_HOT_BIT)
		*health = POWER_SUPPLY_HEALTH_WARM;
	else if (sts & JEITA_COLD_BIT)
		*health = POWER_SUPPLY_HEALTH_COOL;
	else
		*health = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

int qcom_fg_get_telemetry(struct power_supply *psy,
			 struct qcom_fg_telemetry *out)
{
	struct qcom_fg_chip *chip;
	int ret;

	if (!psy || !out)
		return -EINVAL;

	chip = power_supply_get_drvdata(psy);
	if (!chip)
		return -ENODEV;

	memset(out, 0, sizeof(*out));

	ret = qcom_fg_get_capacity(chip, &out->soc_pct);
	if (ret)
		return ret;

	ret = qcom_fg_get_voltage(chip, &out->vbatt_uv);
	if (ret)
		return ret;

	ret = qcom_fg_get_current(chip, &out->ibatt_ua);
	if (ret)
		return ret;

	ret = qcom_fg_get_temperature(chip, &out->temp_decidegc);
	if (ret)
		return ret;

	qcom_fg_get_esr(chip, &out->esr_uohm);
	qcom_fg_get_ocv(chip, &out->ocv_uv);
	if (qcom_fg_get_voltage_avg(chip, &out->vbatt_avg_uv))
		out->vbatt_avg_uv = out->vbatt_uv;

	return 0;
}
EXPORT_SYMBOL_GPL(qcom_fg_get_telemetry);

static enum power_supply_property qcom_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_MIN,			/* DOWNSTREAM: VOLTAGE_MIN / EMPTY_VOLT */
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_POWER_NOW,			/* V * I (BCL peak -> sysfs batt_power_max_uw) */
	POWER_SUPPLY_PROP_POWER_AVG,			/* V_avg * I_avg */
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,		/* DOWNSTREAM: RESISTANCE (ESR) */
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,		/* DOWNSTREAM: SOH */
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TEMP_MIN,			/* DOWNSTREAM: COLD_TEMP */
	POWER_SUPPLY_PROP_TEMP_MAX,			/* DOWNSTREAM: HOT_TEMP */
	POWER_SUPPLY_PROP_TEMP_ALERT_MIN,		/* DOWNSTREAM: COOL_TEMP */
	POWER_SUPPLY_PROP_TEMP_ALERT_MAX,		/* DOWNSTREAM: WARM_TEMP */
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,			/* DOWNSTREAM: CHARGE_FULL (learned CC) */
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_TIME_TO_FULL_NOW,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
};

static bool qcom_fg_sync_charge_status(struct qcom_fg_chip *chip)
{
	union power_supply_propval val = {};
	int prev_status = chip->charge_status;

	if (!chip->batt_psy)
		return false;

	if (!power_supply_get_property_from_supplier(chip->batt_psy,
						 POWER_SUPPLY_PROP_STATUS,
						 &val))
		chip->charge_status = val.intval;

	return chip->charge_status != prev_status;
}

static int qcom_fg_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct qcom_fg_chip *chip = power_supply_get_drvdata(psy);
	int full_uah = 0, soc = 0;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (chip->charge_status == POWER_SUPPLY_STATUS_UNKNOWN)
			qcom_fg_sync_charge_status(chip);
		val->intval = chip->charge_status;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		return qcom_fg_get_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		return qcom_fg_get_present(chip, &val->intval);
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = chip->batt_info ?
			 chip->batt_info->technology :
			 POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		return qcom_fg_get_capacity(chip, &val->intval);
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		return qcom_fg_get_cycle_count(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return qcom_fg_get_voltage(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		return qcom_fg_get_voltage_avg(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		return qcom_fg_get_ocv(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_MIN: {
		int mv = 0;

		ret = qcom_fg_get_cutoff_volt(chip, &mv);
		if (ret)
			return ret;
		val->intval = mv * 1000;
		return 0;
	}
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		if (!chip->batt_info || chip->batt_info->voltage_min_design_uv <= 0)
			return -ENODATA;
		val->intval = chip->batt_info->voltage_min_design_uv;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		if (!chip->batt_info || chip->batt_info->voltage_max_design_uv <= 0)
			return -ENODATA;
		val->intval = chip->batt_info->voltage_max_design_uv;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		if (!chip->gen->vbatt_full.len)
			return -ENODATA;
		return qcom_fg_get_sram_u16_scaled(chip, &chip->gen->vbatt_full,
						 SRAM_VOLT_15B_NUMR,
						 SRAM_VOLT_15B_DENR, true,
						 &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return qcom_fg_get_current(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		return qcom_fg_get_current_avg(chip, &val->intval);
	case POWER_SUPPLY_PROP_POWER_NOW: {
		int v_uv = 0, i_ua = 0;

		ret = qcom_fg_get_voltage(chip, &v_uv);
		if (ret)
			return ret;
		ret = qcom_fg_get_current(chip, &i_ua);
		if (ret)
			return ret;
		val->intval = (int)div_s64((s64)v_uv * i_ua, 1000000);
		return 0;
	}
	case POWER_SUPPLY_PROP_POWER_AVG: {
		int v_uv = 0, i_ua = 0;

		ret = qcom_fg_get_voltage_avg(chip, &v_uv);
		if (ret)
			return ret;
		ret = qcom_fg_get_current_avg(chip, &i_ua);
		if (ret)
			return ret;
		val->intval = (int)div_s64((s64)v_uv * i_ua, 1000000);
		return 0;
	}
	case POWER_SUPPLY_PROP_INTERNAL_RESISTANCE:	/* DOWNSTREAM: RESISTANCE (ESR) */
		return qcom_fg_get_battery_resistance(chip, &val->intval);
	case POWER_SUPPLY_PROP_STATE_OF_HEALTH: {	/* DOWNSTREAM: SOH */
		int design_uah;

		if (!chip->batt_info ||
		 chip->batt_info->charge_full_design_uah <= 0)
			return -ENODATA;
		ret = qcom_fg_get_charge_full(chip, &full_uah);
		if (ret)
			return ret;
		design_uah = chip->batt_info->charge_full_design_uah;
		val->intval = clamp_t(int,
				 div_u64((u64)full_uah * 100, design_uah),
				 0, 100);
		return 0;
	}
	case POWER_SUPPLY_PROP_TEMP:
		return qcom_fg_get_temperature(chip, &val->intval);
	case POWER_SUPPLY_PROP_TEMP_MIN:		/* DOWNSTREAM: COLD_TEMP */
	case POWER_SUPPLY_PROP_TEMP_MAX:		/* DOWNSTREAM: HOT_TEMP */
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:		/* DOWNSTREAM: COOL_TEMP */
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:		/* DOWNSTREAM: WARM_TEMP */
		return qcom_fg_get_temp_threshold(chip, psp, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (!chip->batt_info || chip->batt_info->charge_full_design_uah <= 0)
			return -ENODATA;
		val->intval = chip->batt_info->charge_full_design_uah;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		return qcom_fg_get_charge_full(chip, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		ret = qcom_fg_get_charge_full(chip, &full_uah);
		if (ret)
			return ret;
		ret = qcom_fg_get_capacity(chip, &soc);
		if (ret)
			return ret;
		val->intval = div_s64((s64)full_uah * soc, 100);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		return qcom_fg_get_charge_counter(chip, &val->intval);
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		if (!chip->batt_info || chip->batt_info->energy_full_design_uwh <= 0)
			return -ENODATA;
		val->intval = chip->batt_info->energy_full_design_uwh;
		return 0;
	case POWER_SUPPLY_PROP_TIME_TO_FULL_NOW:
	case POWER_SUPPLY_PROP_TIME_TO_FULL_AVG:
		return qcom_fg_get_ttf(chip, &val->intval);
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW:
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG:
		return qcom_fg_get_tte(chip, &val->intval);
	default:
		return -EINVAL;
	}
}

int qcom_fg_set_cutoff_volt(struct qcom_fg_chip *chip, int mv)
{
	u16 raw;
	u8 buf[2];

	if (mv <= 0 || chip->gen->cutoff_volt.len != 2)
		return -EOPNOTSUPP;

	raw = div_u64((u64)mv * 1000000ULL, SRAM_VOLT_15B_NUMR);
	buf[0] = raw & 0xff;
	buf[1] = (raw >> 8) & 0xff;
	return qcom_fg_sram_write(chip, chip->gen->cutoff_volt.word,
				 chip->gen->cutoff_volt.offset, buf, 2);
}

int qcom_fg_get_cutoff_volt(struct qcom_fg_chip *chip, int *mv)
{
	int uv = 0, ret;

	if (chip->gen->cutoff_volt.len != 2)
		return -EOPNOTSUPP;

	ret = qcom_fg_get_sram_u16_scaled(chip, &chip->gen->cutoff_volt,
					 SRAM_VOLT_15B_NUMR,
					 SRAM_VOLT_15B_DENR, false, &uv);
	if (ret)
		return ret;

	*mv = uv / 1000;
	return 0;
}

static u8 qcom_fg_encode_1b_volt(struct qcom_fg_chip *chip, int mv)
{
	if (chip->gen->volt_1b_v1)
		return clamp_t(int, div_u64((u64)(mv - 2500) * 100000ULL,
					 390625), 0, 255);

	/* Gen3 v2 & Gen4: (mv - 2000) * 1000 / 15625 */
	return clamp_t(int, div_u64((u64)(mv - 2000) * 1000ULL, 15625), 0, 255);
}

static int qcom_fg_set_empty_volt(struct qcom_fg_chip *chip, int mv)
{
	int min_mv = chip->gen->volt_1b_v1 ? 2500 : 2000;
	u8 raw;

	if (mv <= min_mv || chip->gen->empty_volt.len != 1)
		return -EOPNOTSUPP;

	raw = qcom_fg_encode_1b_volt(chip, mv);
	return qcom_fg_sram_write(chip, chip->gen->empty_volt.word,
				 chip->gen->empty_volt.offset, &raw, 1);
}

static int qcom_fg_set_float_volt(struct qcom_fg_chip *chip, int mv)
{
	u8 raw;

	if (mv <= 2000 || chip->gen->float_volt.len != 1)
		return 0;

	raw = qcom_fg_encode_1b_volt(chip, mv);
	return qcom_fg_sram_write(chip, chip->gen->float_volt.word,
				 chip->gen->float_volt.offset, &raw, 1);
}

static int qcom_fg_adjust_timebase(struct qcom_fg_chip *chip)
{
	s32 encoded;
	u8 buf[2];

	if (chip->timebase_us <= 0 || chip->gen->timebase.len != 2)
		return 0;

	/* : timebase * 1000 / 61000 */
	encoded = clamp_t(s64, div_s64((s64)chip->timebase_us * 1000LL, 61000),
			 SHRT_MIN, SHRT_MAX);
	buf[0] = encoded & 0xff;
	buf[1] = (encoded >> 8) & 0xff;
	return qcom_fg_sram_write(chip, chip->gen->timebase.word,
				 chip->gen->timebase.offset, buf, 2);
}

static int qcom_fg_set_vbatt_tau(struct qcom_fg_chip *chip, u8 vbatt_tau)
{
	u8 buf = 0;
	int ret;

	if (chip->gen->vbat_tau.len != 1)
		return 0;

	ret = qcom_fg_sram_read(chip, chip->gen->vbat_tau.word,
				chip->gen->vbat_tau.offset, &buf, 1);
	if (ret)
		return ret;

	buf &= IBATT_TAU_MASK;
	buf |= (vbatt_tau << 4);
	return qcom_fg_sram_write(chip, chip->gen->vbat_tau.word,
				 chip->gen->vbat_tau.offset, &buf, 1);
}

static int qcom_fg_write_ki_coeff(struct qcom_fg_chip *chip,
				 const struct qcom_fg_sram_loc *loc, int val)
{
	u8 encoded;

	if (!loc->len || !chip->gen->ki_coeff_denr)
		return 0;

	encoded = clamp_t(int, div_u64((u64)val * 1000ULL,
				 chip->gen->ki_coeff_denr), 0, 255);
	return qcom_fg_sram_write(chip, loc->word, loc->offset, &encoded, 1);
}

static int qcom_fg_adjust_ki_coeff(struct qcom_fg_chip *chip)
{
	int msoc = 0, batt_temp = 250;
	int ki_low = KI_COEFF_LOW_DISCHG_DEFAULT;
	int ki_med = KI_COEFF_MED_DISCHG_DEFAULT;
	int ki_hi = KI_COEFF_HI_DISCHG_DEFAULT;
	int ki_full, i, ret;

	if (!chip->ki_coeff_dischg_en)
		return 0;

	ret = qcom_fg_get_capacity(chip, &msoc);
	if (ret)
		return ret;

	qcom_fg_get_temperature(chip, &batt_temp);

	if (chip->charge_status == POWER_SUPPLY_STATUS_DISCHARGING) {
		for (i = KI_COEFF_SOC_LEVELS - 1; i >= 0; i--) {
			if (msoc < chip->ki_coeff_soc[i]) {
				ki_low = chip->ki_coeff_low_dischg[i];
				ki_med = chip->ki_coeff_med_dischg[i];
				ki_hi = chip->ki_coeff_hi_dischg[i];
			}
		}
	}

	if (ki_low != chip->active_ki_low) {
		ret = qcom_fg_write_ki_coeff(chip,
					 &chip->gen->ki_coeff_low_dischg,
					 ki_low);
		if (!ret)
			chip->active_ki_low = ki_low;
	}
	if (ki_med != chip->active_ki_med) {
		ret = qcom_fg_write_ki_coeff(chip,
					 &chip->gen->ki_coeff_med_dischg,
					 ki_med);
		if (!ret)
			chip->active_ki_med = ki_med;
	}
	if (ki_hi != chip->active_ki_hi) {
		ret = qcom_fg_write_ki_coeff(chip,
					 &chip->gen->ki_coeff_hi_dischg,
					 ki_hi);
		if (!ret)
			chip->active_ki_hi = ki_hi;
	}

	if (batt_temp < 0)
		ki_full = 0;
	else if (chip->charge_status == POWER_SUPPLY_STATUS_DISCHARGING &&
		 chip->ki_coeff_full_soc_dischg >= 0)
		ki_full = chip->ki_coeff_full_soc_dischg;
	else
		ki_full = KI_COEFF_FULL_SOC_DEFAULT;

	if (ki_full != chip->active_ki_full_soc) {
		ret = qcom_fg_write_ki_coeff(chip,
					 &chip->gen->ki_coeff_full_soc,
					 ki_full);
		if (!ret)
			chip->active_ki_full_soc = ki_full;
	}

	return 0;
}

static int qcom_fg_set_esr_timer(struct qcom_fg_chip *chip, int cycles_init,
				 int cycles_max, bool charging)
{
	const struct qcom_fg_sram_loc *loc_max, *loc_init;
	u8 buf[2];
	int ret;

	if (cycles_init < 0 || cycles_max < 0)
		return 0;

	if (charging) {
		loc_max = &chip->gen->esr_timer_chg_max;
		loc_init = &chip->gen->esr_timer_chg_init;
	} else {
		loc_max = &chip->gen->esr_timer_dischg_max;
		loc_init = &chip->gen->esr_timer_dischg_init;
	}

	if (!loc_max->len || !loc_init->len)
		return 0;

	buf[0] = cycles_max & 0xff;
	buf[1] = (cycles_max >> 8) & 0xff;
	ret = qcom_fg_sram_write(chip, loc_max->word, loc_max->offset,
				 buf, loc_max->len);
	if (ret)
		return ret;

	buf[0] = cycles_init & 0xff;
	buf[1] = (cycles_init >> 8) & 0xff;
	return qcom_fg_sram_write(chip, loc_init->word, loc_init->offset,
				 buf, loc_init->len);
}

static int qcom_fg_rconn_rslow_config(struct qcom_fg_chip *chip)
{
	int esr_uohm = 0, ret;

	if (chip->rconn_uohm <= 0)
		return 0;

	if (chip->gen->gen == QCOM_FG_GEN4 && chip->gen->rconn.len == 2) {
		u8 cur[2] = {};
		u16 raw = div_u64((u64)chip->rconn_uohm * 1000ULL, 122070);
		u8 buf[2] = { raw & 0xff, (raw >> 8) & 0xff };

		if (!qcom_fg_sram_read(chip, chip->gen->rconn.word,
				       chip->gen->rconn.offset, cur, 2) &&
		    (cur[0] || cur[1]))
			return 0;

		return qcom_fg_sram_write(chip, chip->gen->rconn.word,
					 chip->gen->rconn.offset, buf, 2);
	}

	/* Gen3: scale ESR_RSLOW_CHG / DISCHG by esr / (esr + rconn) once */
	if (chip->gen->sw_config.len && chip->gen->esr_rslow_chg.len &&
	 chip->gen->esr_rslow_dischg.len) {
		u8 sw_cfg = 0, val = 0;
		u64 scale;

		ret = qcom_fg_sram_read(chip, chip->gen->sw_config.word,
					chip->gen->sw_config.offset,
					&sw_cfg, 1);
		if (ret || (sw_cfg & RCONN_CONFIG_BIT))
			return ret;

		ret = qcom_fg_get_esr(chip, &esr_uohm);
		if (ret || esr_uohm <= 0)
			return ret;

		scale = div64_u64((u64)esr_uohm * 1000ULL,
				 esr_uohm + chip->rconn_uohm);

		if (!qcom_fg_sram_read(chip, chip->gen->esr_rslow_chg.word,
				 chip->gen->esr_rslow_chg.offset,
				 &val, 1)) {
			val = div64_u64((u64)val * scale, 1000);
			qcom_fg_sram_write(chip, chip->gen->esr_rslow_chg.word,
					 chip->gen->esr_rslow_chg.offset,
					 &val, 1);
		}

		if (!qcom_fg_sram_read(chip, chip->gen->esr_rslow_dischg.word,
				 chip->gen->esr_rslow_dischg.offset,
				 &val, 1)) {
			val = div64_u64((u64)val * scale, 1000);
			qcom_fg_sram_write(chip, chip->gen->esr_rslow_dischg.word,
					 chip->gen->esr_rslow_dischg.offset,
					 &val, 1);
		}

		sw_cfg |= RCONN_CONFIG_BIT;
		return qcom_fg_sram_write(chip, chip->gen->sw_config.word,
					 chip->gen->sw_config.offset,
					 &sw_cfg, 1);
	}

	return 0;
}

static void qcom_fg_handle_cold_temp(struct qcom_fg_chip *chip)
{
	int temp = 250, esr_uohm = 0;

	if (qcom_fg_get_temperature(chip, &temp))
		return;

	if (temp < chip->cold_temp_thr_decidegc) {
		if (chip->cutoff_lt_volt_mv > 0 && !chip->cold_cutoff_active) {
			if (!qcom_fg_set_cutoff_volt(chip,
						 chip->cutoff_lt_volt_mv))
				chip->cold_cutoff_active = true;
		}
		if (chip->esr_clamp_mohms > 0 &&
		 !qcom_fg_get_esr(chip, &esr_uohm) &&
		 esr_uohm < chip->esr_clamp_mohms * 1000) {
			u16 raw = div_u64((u64)chip->esr_clamp_mohms * 1000000ULL,
					 SRAM_VOLT_15B_NUMR);
			u8 buf[2] = { raw & 0xff, (raw >> 8) & 0xff };

			qcom_fg_sram_write(chip, chip->gen->esr.word,
					 chip->gen->esr.offset, buf, 2);
		}
	} else if (chip->cold_cutoff_active && chip->cutoff_volt_mv > 0) {
		if (!qcom_fg_set_cutoff_volt(chip, chip->cutoff_volt_mv))
			chip->cold_cutoff_active = false;
	}
}

static int qcom_fg_set_esr_meas_curr(struct qcom_fg_chip *chip, int ma)
{
	u8 code;

	if (ma <= 0)
		return 0;

	if (ma <= 60)
		code = ESR_MEAS_CUR_60MA;
	else if (ma <= 120)
		code = ESR_MEAS_CUR_120MA;
	else if (ma <= 180)
		code = ESR_MEAS_CUR_180MA;
	else
		code = ESR_MEAS_CUR_240MA;

	return regmap_update_bits(chip->regmap,
				 chip->batt_info_base + BATT_INFO_ESR_PULL_DN_CFG,
				 ESR_PULL_DOWN_IVAL_MASK,
				 code << ESR_PULL_DOWN_IVAL_SHIFT);
}

static int qcom_fg_esr_filter_config(struct qcom_fg_chip *chip, int batt_temp,
				 bool override)
{
	enum qcom_fg_esr_flt_sts target;
	bool input_present, count_temp_irq = false;
	int tight_upct, broad_upct;
	u8 raw_tight, raw_broad;
	int ret;

	if (!chip->gen->esr_tight_filter.len || !chip->gen->esr_broad_filter.len)
		return 0;

	/* Skip modifying ESR filter below -21 degC */
	if (batt_temp < -210)
		return 0;

	input_present = (chip->charge_status == POWER_SUPPLY_STATUS_CHARGING ||
			 chip->charge_status == POWER_SUPPLY_STATUS_FULL);

	/*
	 * DT_IRQ_COUNT storm guard:
	 * When Qnovo is enabled and charging, count rising delta-temp IRQs
	 * starting below esr_flt_rt_switch_temp (6 C). If >= 3 IRQs arrive
	 * within 5 min, switch to relaxed filter for 15 min.
 */
	if (chip->qnovo_enable && !override) {
		if (input_present) {
			if (chip->esr_flt_sts == ESR_FLT_RELAX_TEMP)
				return 0;

			count_temp_irq = true;
			if (chip->delta_temp_irq_count) {
				if (batt_temp <= chip->last_batt_temp)
					count_temp_irq = false;
			} else {
				if (batt_temp > chip->esr_flt_rt_switch_temp)
					count_temp_irq = false;
				else
					chip->last_delta_temp_time = ktime_get();
			}
		} else {
			chip->delta_temp_irq_count = 0;
			cancel_delayed_work(&chip->esr_filter_work);
		}
	} else if (chip->qnovo_enable && !input_present) {
		chip->delta_temp_irq_count = 0;
		cancel_delayed_work(&chip->esr_filter_work);
	}

	if (batt_temp > chip->esr_flt_switch_temp) {
		target = ESR_FLT_ROOM_TEMP;
		tight_upct = chip->esr_tight_filter_upct;
		broad_upct = chip->esr_broad_filter_upct;
	} else {
		target = ESR_FLT_LOW_TEMP;
		tight_upct = chip->esr_tight_lt_filter_upct;
		broad_upct = chip->esr_broad_lt_filter_upct;
	}

	if (count_temp_irq) {
		s64 time_ms = ktime_ms_delta(ktime_get(),
					 chip->last_delta_temp_time);

		chip->delta_temp_irq_count++;
		if (chip->delta_temp_irq_count >= DT_IRQ_COUNT &&
		 time_ms <= DELTA_TEMP_IRQ_TIME_MS) {
			target = ESR_FLT_RELAX_TEMP;
			tight_upct = chip->esr_tight_rt_filter_upct;
			broad_upct = chip->esr_broad_rt_filter_upct;
		}
	}

	if (target == chip->esr_flt_sts)
		return 0;

	raw_tight = clamp_t(int, div_u64((u64)tight_upct * 512ULL, 1000000),
			 0, 255);
	ret = qcom_fg_sram_write(chip, chip->gen->esr_tight_filter.word,
				 chip->gen->esr_tight_filter.offset,
				 &raw_tight, 1);
	if (ret)
		return ret;

	raw_broad = clamp_t(int, div_u64((u64)broad_upct * 512ULL, 1000000),
			 0, 255);
	ret = qcom_fg_sram_write(chip, chip->gen->esr_broad_filter.word,
				 chip->gen->esr_broad_filter.offset,
				 &raw_broad, 1);
	if (!ret) {
		chip->esr_flt_sts = target;
		if (target == ESR_FLT_RELAX_TEMP && !READ_ONCE(chip->removing))
			mod_delayed_work(system_percpu_wq, &chip->esr_filter_work,
					 msecs_to_jiffies(ESR_FILTER_ALARM_TIME_MS));
	}
	return ret;
}

static void qcom_fg_esr_filter_work(struct work_struct *work)
{
	struct qcom_fg_chip *chip = container_of(work, struct qcom_fg_chip,
						 esr_filter_work.work);
	int batt_temp = 250, ret;

	if (READ_ONCE(chip->removing))
		return;

	qcom_fg_stay_awake(chip, "FG_ESR_FLT", true);

	ret = qcom_fg_get_temperature(chip, &batt_temp);
	if (ret) {
		if (!READ_ONCE(chip->removing))
			mod_delayed_work(system_percpu_wq, &chip->esr_filter_work,
					 msecs_to_jiffies(FG_ESR_FILTER_RESTART_MS));
		goto out;
	}

	ret = qcom_fg_esr_filter_config(chip, batt_temp, true);
	if (ret && !READ_ONCE(chip->removing))
		mod_delayed_work(system_percpu_wq, &chip->esr_filter_work,
				 msecs_to_jiffies(FG_ESR_FILTER_RESTART_MS));

out:
	chip->delta_temp_irq_count = 0;
	qcom_fg_stay_awake(chip, "FG_ESR_FLT", false);
}

int qcom_fg_set_qnovo_enable_chip(struct qcom_fg_chip *chip, bool enable)
{
	int ret = 0;

	if (READ_ONCE(chip->removing))
		return -ENODEV;

	guard(mutex)(&chip->qnovo_esr_ctrl_lock);

	if (chip->gen->gen == QCOM_FG_GEN3) {
		if (chip->gen->esr_extract_en.len) {
			ret = qcom_fg_sram_masked_write(chip,
							chip->gen->esr_extract_en.word,
							chip->gen->esr_extract_en.offset,
							BIT(0),
							enable ? 0 : BIT(0));
			if (ret)
				return ret;
		}

		ret = regmap_update_bits(chip->regmap,
					 chip->batt_info_base + BATT_INFO_QNOVO_CFG,
					 LD_REG_CTRL_BIT,
					 enable ? LD_REG_CTRL_BIT : 0);
		if (ret)
			return ret;
	}

	chip->qnovo_enable = enable;
	return 0;
}

int qcom_fg_set_qnovo_enable(bool enable)
{
	int ret;

	down_read(&qcom_fg_active_lock);
	if (!qcom_fg_active_chip) {
		up_read(&qcom_fg_active_lock);
		return -ENODEV;
	}

	ret = qcom_fg_set_qnovo_enable_chip(qcom_fg_active_chip, enable);
	up_read(&qcom_fg_active_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(qcom_fg_set_qnovo_enable);

int qcom_fg_qnovo_esr_extract(int *esr_uohms)
{
	struct qcom_fg_chip *chip;
	int esr = 0, ret;

	down_read(&qcom_fg_active_lock);
	chip = qcom_fg_active_chip;
	if (!chip || READ_ONCE(chip->removing)) {
		up_read(&qcom_fg_active_lock);
		return -ENODEV;
	}

	qcom_fg_vote_pl_disable("FG_ESR_VOTER", true);

	if (chip->gen->gen == QCOM_FG_GEN4) {
		ret = qcom_fg_get_esr(chip, &esr);
		if (!ret && esr_uohms)
			*esr_uohms = esr;
		qcom_fg_vote_pl_disable("FG_ESR_VOTER", false);
		up_read(&qcom_fg_active_lock);
		return ret;
	}

	/* Exact Gen3 sequence from */
	mutex_lock(&chip->qnovo_esr_ctrl_lock);
	if (chip->gen->esr_extract_en.len) {
		ret = qcom_fg_sram_masked_write(chip,
						chip->gen->esr_extract_en.word,
						chip->gen->esr_extract_en.offset,
						BIT(0), BIT(0));
		if (ret)
			goto out_unlock;
	}

	ret = regmap_update_bits(chip->regmap,
				 chip->batt_info_base + BATT_INFO_QNOVO_CFG,
				 LD_REG_CTRL_BIT, 0);
	if (ret)
		goto out_unlock;

	ret = regmap_update_bits(chip->regmap,
				 chip->batt_info_base + BATT_INFO_TM_MISC1,
				 ESR_REQ_CTL_BIT | ESR_REQ_CTL_EN_BIT,
				 ESR_REQ_CTL_BIT | ESR_REQ_CTL_EN_BIT);
	if (ret)
		goto out_unlock;

	/*
	 * Release lock during 1.5s measurement wait so qcom_fg_set_qnovo_enable()
	 * can proceed concurrently if Qnovo state changes in between.
 */
	mutex_unlock(&chip->qnovo_esr_ctrl_lock);
	msleep(1500);
	mutex_lock(&chip->qnovo_esr_ctrl_lock);

	ret = regmap_update_bits(chip->regmap,
				 chip->batt_info_base + BATT_INFO_TM_MISC1,
				 ESR_REQ_CTL_BIT | ESR_REQ_CTL_EN_BIT, 0);
	if (ret)
		goto out_unlock;

	if (chip->qnovo_enable) {
		ret = regmap_update_bits(chip->regmap,
					 chip->batt_info_base + BATT_INFO_QNOVO_CFG,
					 LD_REG_CTRL_BIT, LD_REG_CTRL_BIT);
		if (ret)
			goto out_unlock;

		if (chip->gen->esr_extract_en.len) {
			ret = qcom_fg_sram_masked_write(chip,
							chip->gen->esr_extract_en.word,
							chip->gen->esr_extract_en.offset,
							BIT(0), 0);
			if (ret)
				goto out_unlock;
		}
	}

	ret = qcom_fg_get_esr(chip, &esr);
	if (!ret && esr_uohms)
		*esr_uohms = esr;

out_unlock:
	mutex_unlock(&chip->qnovo_esr_ctrl_lock);
	qcom_fg_vote_pl_disable("FG_ESR_VOTER", false);
	up_read(&qcom_fg_active_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(qcom_fg_qnovo_esr_extract);

static int qcom_fg_slope_limit_config(struct qcom_fg_chip *chip, int batt_temp)
{
	enum qcom_fg_slope_limit_sts sts;
	u8 encoded;
	int ret;

	if (!chip->slope_limit_en || chip->rapid_soc_dec_active ||
	 !chip->gen->slope_limit.len || !chip->gen->slope_limit_denr)
		return 0;

	if (chip->charge_status == POWER_SUPPLY_STATUS_CHARGING ||
	 chip->charge_status == POWER_SUPPLY_STATUS_FULL) {
		sts = (batt_temp < chip->slope_limit_temp_thr) ?
		 SLOPE_LIMIT_LOW_TEMP_CHG : SLOPE_LIMIT_HIGH_TEMP_CHG;
	} else {
		sts = (batt_temp < chip->slope_limit_temp_thr) ?
		 SLOPE_LIMIT_LOW_TEMP_DISCHG : SLOPE_LIMIT_HIGH_TEMP_DISCHG;
	}

	if (sts == chip->slope_limit_sts)
		return 0;

	encoded = clamp_t(int,
			 div_u64((u64)chip->slope_limit_coeffs[sts] * 8192ULL,
				 chip->gen->slope_limit_denr), 0, 255);
	ret = qcom_fg_sram_write(chip, chip->gen->slope_limit.word,
				 chip->gen->slope_limit.offset, &encoded, 1);
	if (!ret)
		chip->slope_limit_sts = sts;
	return ret;
}

static void qcom_fg_update_rslow_coeff(struct qcom_fg_chip *chip, int batt_temp)
{
	bool rslow_low = batt_temp < 0;
	u8 buf[RSLOW_NUM_COEFFS];
	int i;

	if (!chip->has_rslow_coeffs || chip->gen->rslow_coeff_dischg.len != RSLOW_NUM_COEFFS)
		return;

	if (chip->rslow_low_active == rslow_low)
		return;

	for (i = 0; i < RSLOW_NUM_COEFFS; i++)
		buf[i] = (rslow_low ? chip->rslow_low_coeffs[i] :
				 chip->rslow_normal_coeffs[i]) & 0xff;

	if (!qcom_fg_sram_write(chip, chip->gen->rslow_coeff_dischg.word,
				chip->gen->rslow_coeff_dischg.offset,
				buf, RSLOW_NUM_COEFFS))
		chip->rslow_low_active = rslow_low;
}

static void qcom_fg_write_gen4_profile_coeffs(struct qcom_fg_chip *chip)
{
	int i;

	if (chip->has_gen4_therm_coeffs &&
	 chip->gen->batt_therm_coeff.len == GEN4_BATT_THERM_NUM_COEFFS * 2) {
		u8 buf[GEN4_BATT_THERM_NUM_COEFFS * 2];

		for (i = 0; i < GEN4_BATT_THERM_NUM_COEFFS; i++) {
			buf[i * 2] = chip->gen4_therm_coeffs[i] & 0xff;
			buf[i * 2 + 1] = (chip->gen4_therm_coeffs[i] >> 8) & 0xff;
		}
		qcom_fg_sram_write(chip, chip->gen->batt_therm_coeff.word,
				 chip->gen->batt_therm_coeff.offset,
				 buf, sizeof(buf));
	}

	if (chip->therm_ctr_offset >= 0 && chip->gen->batt_therm_ctr_offset.len) {
		u8 off = chip->therm_ctr_offset & 0xff;

		qcom_fg_sram_write(chip, chip->gen->batt_therm_ctr_offset.word,
				 chip->gen->batt_therm_ctr_offset.offset,
				 &off, 1);
	}

	if (chip->has_rslow_coeffs &&
	 chip->gen->rslow_coeff_dischg.len == RSLOW_NUM_COEFFS) {
		u8 cur[RSLOW_NUM_COEFFS] = {};

		if (!qcom_fg_sram_read(chip, chip->gen->rslow_coeff_dischg.word,
				 chip->gen->rslow_coeff_dischg.offset,
				 cur, RSLOW_NUM_COEFFS)) {
			chip->rslow_low_active = true;
			for (i = 0; i < RSLOW_NUM_COEFFS; i++) {
				if (cur[i] != (chip->rslow_low_coeffs[i] & 0xff)) {
					chip->rslow_low_active = false;
					break;
				}
			}
		}
	}
}

static int qcom_fg_config_therm_pull_up(struct qcom_fg_chip *chip, int kohms)
{
	u8 code;

	if (!chip->rradc_base || kohms <= 0)
		return 0;

	switch (kohms) {
	case 30:
		code = BATT_THERM_PULL_UP_30K;
		break;
	case 100:
		code = BATT_THERM_PULL_UP_100K;
		break;
	case 400:
		code = BATT_THERM_PULL_UP_400K;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(chip->regmap,
				 chip->rradc_base + ADC_RR_BATT_THERM_BASE_CFG1,
				 BATT_THERM_PULL_UP_MASK, code);
}

static int qcom_fg_batt_missing_config(struct qcom_fg_chip *chip, bool enable)
{
	if (chip->gen->gen != QCOM_FG_GEN3)
		return 0;

	return regmap_update_bits(chip->regmap,
				 chip->batt_info_base + BATT_INFO_BATT_MISS_CFG,
				 BM_FROM_BATT_ID_BIT,
				 enable ? BM_FROM_BATT_ID_BIT : 0);
}

int qcom_fg_read_batt_id_kohm(struct qcom_fg_chip *chip)
{
	static const struct {
		u16 sts_reg;
		u16 lsb_reg;
		int bias_kohms;
	} id_table[] = {
		{ ADC_RR_BATT_ID_HI_BIAS_STS, ADC_RR_BATT_ID_HI_BIAS_LSB, 400 },
		{ ADC_RR_BATT_ID_MED_BIAS_STS, ADC_RR_BATT_ID_MED_BIAS_LSB, 100 },
		{ ADC_RR_BATT_ID_LO_BIAS_STS, ADC_RR_BATT_ID_LO_BIAS_LSB, 30 },
	};
	unsigned int sts = 0;
	u8 raw[2];
	u16 best_code = 0;
	int best_bias = 0, best_delta = INT_MAX, i, ret;

	if (!chip->rradc_base)
		return -EOPNOTSUPP;

	qcom_fg_batt_missing_config(chip, false);

	for (i = 0; i < ARRAY_SIZE(id_table); i++) {
		u16 code;
		int delta;

		ret = regmap_read(chip->regmap,
				 chip->rradc_base + id_table[i].sts_reg, &sts);
		if (ret || !(sts & BIAS_STS_READY))
			continue;

		ret = regmap_bulk_read(chip->regmap,
				 chip->rradc_base + id_table[i].lsb_reg,
				 raw, 2);
		if (ret)
			continue;

		code = (raw[1] << 8) | raw[0];
		delta = abs((int)code - (MAX_BIAS_CODE / 2));
		if (delta < best_delta) {
			best_delta = delta;
			best_code = code;
			best_bias = id_table[i].bias_kohms;
		}
	}

	if (chip->gen->gen == QCOM_FG_GEN3 && chip->bmd_en_delay_ms > 0)
		msleep(chip->bmd_en_delay_ms);
	qcom_fg_batt_missing_config(chip, true);

	if (!best_bias || best_code >= MAX_BIAS_CODE)
		return -ENODATA;

	chip->batt_id_kohm = div_u64((u64)best_bias * best_code,
				 MAX_BIAS_CODE - best_code);
	return 0;
}

int qcom_fg_set_calibrate_level(struct qcom_fg_chip *chip, int level)
{
	int val = (chip->force_calib_level >= 0) ? chip->force_calib_level : level;
	int ret;

	if (chip->gen->gen != QCOM_FG_GEN4)
		return -EOPNOTSUPP;

	if (val < 0 || val > 0x83)
		return -EINVAL;

	if (val == chip->calib_level)
		return 0;

	ret = regmap_write(chip->regmap, SDAM1_MEM_124_REG, val & 0xff);
	if (!ret)
		chip->calib_level = val;
	return ret;
}

int qcom_fg_clear_first_profile_load(struct qcom_fg_chip *chip)
{
	int ret;

	if (!chip->first_profile_load || !chip->gen->profile_integrity.len)
		return 0;

	ret = qcom_fg_sram_masked_write(chip, chip->gen->profile_integrity.word,
					chip->gen->profile_integrity.offset,
					FIRST_PROFILE_LOAD_BIT, 0);
	if (!ret)
		chip->first_profile_load = false;
	return ret;
}

int qcom_fg_esr_fast_calib_config(struct qcom_fg_chip *chip, bool enable)
{
	int ret = 0;

	if (chip->gen->gen != QCOM_FG_GEN4)
		return -EOPNOTSUPP;

	guard(mutex)(&chip->esr_calib_lock);

	if (enable) {
		if (chip->has_esr_timer_chg_fast)
			ret = qcom_fg_set_esr_timer(chip,
						 chip->esr_timer_chg_fast[0],
						 chip->esr_timer_chg_fast[1],
						 true);
		if (!ret && chip->has_esr_timer_dischg_fast)
			ret = qcom_fg_set_esr_timer(chip,
						 chip->esr_timer_dischg_fast[0],
						 chip->esr_timer_dischg_fast[1],
						 false);
		if (!ret) {
			chip->esr_fast_calib_en = true;
			chip->esr_fast_calib_done = false;
			chip->delta_esr_count = 0;
		}
	} else {
		if (chip->has_esr_timer_chg_slow)
			ret = qcom_fg_set_esr_timer(chip,
						 chip->esr_timer_chg_slow[0],
						 chip->esr_timer_chg_slow[1],
						 true);
		if (!ret && chip->has_esr_timer_dischg_slow)
			ret = qcom_fg_set_esr_timer(chip,
						 chip->esr_timer_dischg_slow[0],
						 chip->esr_timer_dischg_slow[1],
						 false);
		if (!ret) {
			chip->esr_fast_calib_en = false;
			chip->esr_fast_calib_done = true;
		}
	}

	return ret;
}

static void qcom_fg_esr_calib_work(struct work_struct *work)
{
	struct qcom_fg_chip *chip = container_of(work, struct qcom_fg_chip,
						 esr_calib_work);
	s16 esr_raw, esr_char_raw, esr_delta, esr_meas_diff, esr_filtered;
	int fg_esr_meas_diff;
	u8 buf[2];

	if (!chip->gen->esr_char.len || !chip->gen->esr_delta_dischg.len ||
	 !chip->gen->esr_delta_chg.len)
		return;

	qcom_fg_stay_awake(chip, "FG_ESR_CALIB", true);
	guard(mutex)(&chip->esr_calib_lock);

	if (chip->esr_fast_calib_done ||
	 (chip->delta_esr_disable_count > 0 &&
	 chip->delta_esr_count >= chip->delta_esr_disable_count)) {
		if (chip->esr_fast_calib_en) {
			if (chip->has_esr_timer_chg_slow)
				qcom_fg_set_esr_timer(chip,
						 chip->esr_timer_chg_slow[0],
						 chip->esr_timer_chg_slow[1],
						 true);
			if (chip->has_esr_timer_dischg_slow)
				qcom_fg_set_esr_timer(chip,
						 chip->esr_timer_dischg_slow[0],
						 chip->esr_timer_dischg_slow[1],
						 false);
			chip->esr_fast_calib_en = false;
			chip->esr_fast_calib_done = true;
		}
		goto out;
	}

	if (qcom_fg_sram_read(chip, chip->gen->esr.word,
			 chip->gen->esr.offset, buf, 2))
		goto out;
	esr_raw = (s16)((buf[1] << 8) | buf[0]);

	if (qcom_fg_sram_read(chip, chip->gen->esr_char.word,
			 chip->gen->esr_char.offset, buf, 2))
		goto out;
	esr_char_raw = (s16)((buf[1] << 8) | buf[0]);

	esr_meas_diff = esr_raw - esr_char_raw;

	if (qcom_fg_sram_read(chip, chip->gen->esr_delta_dischg.word,
			 chip->gen->esr_delta_dischg.offset, buf, 2))
		goto out;
	esr_delta = (s16)((buf[1] << 8) | buf[0]);

	fg_esr_meas_diff = esr_meas_diff - (esr_delta / 32);
	if (!chip->delta_esr_count)
		esr_filtered = fg_esr_meas_diff;
	else
		esr_filtered = fg_esr_meas_diff >>
			 clamp_t(int, chip->esr_filter_factor, 0, 8);

	esr_delta = clamp_t(int, (int)esr_delta + (esr_filtered * 32),
			 SHRT_MIN, SHRT_MAX);

	buf[0] = esr_delta & 0xff;
	buf[1] = (esr_delta >> 8) & 0xff;
	qcom_fg_sram_write(chip, chip->gen->esr_delta_dischg.word,
			 chip->gen->esr_delta_dischg.offset, buf, 2);
	qcom_fg_sram_write(chip, chip->gen->esr_delta_chg.word,
			 chip->gen->esr_delta_chg.offset, buf, 2);
	chip->delta_esr_count++;

out:
	qcom_fg_stay_awake(chip, "FG_ESR_CALIB", false);
}

static void qcom_fg_linearize_soc_update(struct qcom_fg_chip *chip)
{
	int msoc = 0;

	if (!chip->linearize_soc)
		return;

	if (qcom_fg_get_real_capacity(chip, &msoc))
		return;

	guard(mutex)(&chip->charge_full_lock);

	if (chip->charge_status == POWER_SUPPLY_STATUS_FULL) {
		chip->charge_full = true;
		chip->delta_soc = 0;
		chip->maint_soc = FULL_CAPACITY;
		chip->last_msoc = msoc;
		return;
	}

	if (chip->charge_full) {
		chip->charge_full = false;
		chip->delta_soc = FULL_CAPACITY - msoc;
		if (chip->delta_soc > 9 || chip->delta_soc <= 0) {
			chip->delta_soc = 0;
			chip->maint_soc = 0;
		} else {
			chip->maint_soc = FULL_CAPACITY;
			chip->last_msoc = msoc;
		}
		return;
	}

	if (chip->delta_soc <= 0)
		return;

	if (msoc > chip->maint_soc) {
		chip->delta_soc = 0;
		chip->maint_soc = 0;
	} else if (msoc < chip->last_msoc) {
		chip->maint_soc--;
		if (!(msoc % 10)) {
			chip->maint_soc--;
			chip->delta_soc--;
		}
		if (chip->maint_soc < 0)
			chip->maint_soc = 0;
	}

	chip->last_msoc = msoc;
}

static void qcom_fg_exit_soc_scale(struct qcom_fg_chip *chip)
{
	bool was_active;
	int scaled_soc = 0;

	{
		guard(mutex)(&chip->soc_scale_lock);
		was_active = chip->soc_scale_mode;
		scaled_soc = chip->soc_scale_msoc;
		chip->soc_scale_mode = false;
	}

	if (!was_active)
		return;

	cancel_delayed_work(&chip->soc_scale_work);

	if (chip->gen->monotonic_soc.len == 2 &&
	 chip->charge_status != POWER_SUPPLY_STATUS_FULL) {
		u16 soc_raw = DIV_ROUND_CLOSEST(scaled_soc * 0xffff,
						FULL_CAPACITY);
		u8 buf[2] = { soc_raw & 0xff, (soc_raw >> 8) & 0xff };

		qcom_fg_sram_write(chip, chip->gen->monotonic_soc.word,
				 chip->gen->monotonic_soc.offset, buf, 2);
	}
}

static void qcom_fg_validate_soc_scale_mode(struct qcom_fg_chip *chip)
{
	int vbatt_avg_uv = 0, curr_ua = 0, msoc = 0, vbatt_avg_mv, vbatt_res;
	int period_ms;

	if (!chip->soc_scale_mode_en || chip->gen->gen != QCOM_FG_GEN4 ||
	 chip->soc_scale_vbatt_mv <= 0 || chip->cutoff_volt_mv <= 0)
		return;

	if (qcom_fg_get_voltage_avg(chip, &vbatt_avg_uv) ||
	 qcom_fg_get_current(chip, &curr_ua) ||
	 qcom_fg_get_real_capacity(chip, &msoc)) {
		qcom_fg_exit_soc_scale(chip);
		return;
	}

	vbatt_avg_mv = vbatt_avg_uv / 1000;
	vbatt_res = vbatt_avg_mv - chip->cutoff_volt_mv;
	period_ms = chip->soc_scale_time_ms > 0 ?
		 chip->soc_scale_time_ms : DEFAULT_SOC_SCALE_TIME_MS;

	{
		guard(mutex)(&chip->soc_scale_lock);
		if (!chip->soc_scale_mode &&
		 chip->charge_status == POWER_SUPPLY_STATUS_DISCHARGING &&
		 vbatt_avg_mv < chip->soc_scale_vbatt_mv &&
		 vbatt_res > 0 && msoc > 0) {
			chip->soc_scale_msoc = msoc;
			chip->prev_soc_scale_msoc = msoc;
			chip->soc_scale_slope = DIV_ROUND_CLOSEST(vbatt_res, msoc);
			if (chip->soc_scale_slope > 0 && !READ_ONCE(chip->removing)) {
				chip->soc_scale_mode = true;
				schedule_delayed_work(&chip->soc_scale_work,
						 msecs_to_jiffies(period_ms));
			}
			return;
		}
		if (chip->soc_scale_mode && curr_ua > 0 &&
		 msoc >= chip->soc_scale_msoc) {
			/* Exit after releasing soc_scale_lock */
		} else {
			return;
		}
	}

	qcom_fg_exit_soc_scale(chip);
}

static void qcom_fg_soc_scale_work(struct work_struct *work)
{
	struct qcom_fg_chip *chip = container_of(work, struct qcom_fg_chip,
						 soc_scale_work.work);
	int vbatt_avg_uv = 0, msoc = 0, vbatt_res, soc;
	int period_ms = chip->soc_scale_time_ms > 0 ?
			chip->soc_scale_time_ms : DEFAULT_SOC_SCALE_TIME_MS;
	bool changed = false, keep_going = false;

	qcom_fg_validate_soc_scale_mode(chip);

	if (qcom_fg_get_voltage_avg(chip, &vbatt_avg_uv) ||
	 qcom_fg_get_real_capacity(chip, &msoc)) {
		qcom_fg_exit_soc_scale(chip);
		return;
	}

	vbatt_res = (vbatt_avg_uv / 1000) - chip->cutoff_volt_mv;

	{
		guard(mutex)(&chip->soc_scale_lock);
		if (!chip->soc_scale_mode || chip->soc_scale_slope <= 0)
			return;

		soc = vbatt_res > 0 ?
		 DIV_ROUND_CLOSEST(vbatt_res, chip->soc_scale_slope) : 0;
		if (soc > chip->prev_soc_scale_msoc)
			soc = chip->prev_soc_scale_msoc;
		else if (chip->prev_soc_scale_msoc - soc > 1)
			soc = chip->prev_soc_scale_msoc - 1;

		chip->soc_scale_msoc = clamp_t(int, soc, 0, FULL_CAPACITY);
		if (chip->prev_soc_scale_msoc != chip->soc_scale_msoc)
			changed = true;
		chip->prev_soc_scale_msoc = chip->soc_scale_msoc;
		keep_going = chip->soc_scale_mode;
	}

	if (changed && chip->batt_psy)
		power_supply_changed(chip->batt_psy);

	if (keep_going && !READ_ONCE(chip->removing))
		schedule_delayed_work(&chip->soc_scale_work,
				 msecs_to_jiffies(period_ms));
}

int qcom_fg_restart(struct qcom_fg_chip *chip, bool hard_reset)
{
	unsigned int sts = 0;
	int soc = 50, ret;

	guard(mutex)(&chip->restart_lock);

	if (!qcom_fg_get_capacity(chip, &soc))
		chip->last_soc = soc;

	chip->fg_restarting = true;
	reinit_completion(&chip->soc_ready);

	if (hard_reset) {
		ret = regmap_update_bits(chip->regmap,
					 chip->batt_soc_base + BATT_SOC_RST_CTRL0,
					 ALG_RST_BIT | MEM_RST_BIT,
					 ALG_RST_BIT | MEM_RST_BIT);
		if (ret)
			goto out;
		usleep_range(1000, 2000);
		ret = regmap_update_bits(chip->regmap,
					 chip->batt_soc_base + BATT_SOC_RST_CTRL0,
					 ALG_RST_BIT | MEM_RST_BIT, 0);
		if (ret)
			goto out;
	}

	ret = regmap_update_bits(chip->regmap,
				 chip->batt_soc_base + BATT_SOC_RESTART,
				 RESTART_GO_BIT, RESTART_GO_BIT);
	if (ret)
		goto out;

	if (chip->has_soc_ready_irq) {
		unsigned long rem;

		rem = wait_for_completion_timeout(&chip->soc_ready,
						 msecs_to_jiffies(SOC_READY_WAIT_TIME_MS));
		if (!rem)
			dev_warn(chip->dev, "Timed out waiting for soc-ready IRQ\n");
	} else {
		int tries = SOC_READY_WAIT_TIME_MS / 20;

		while (tries--) {
			if (!regmap_read(chip->regmap,
					 chip->batt_soc_base + BATT_SOC_INT_RT_STS,
					 &sts) &&
			 (sts & SOC_READY_BIT))
				break;
			msleep(20);
		}
	}

	ret = regmap_update_bits(chip->regmap,
				 chip->batt_soc_base + BATT_SOC_RESTART,
				 RESTART_GO_BIT, 0);

out:
	chip->fg_restarting = false;
	return ret;
}

/* Autonomous Capacity Learning state machine */
static int qcom_fg_get_nom_cap(struct qcom_fg_chip *chip, s64 *nom_cap_uah)
{
	u8 buf[2];
	u16 cap_mah;
	int ret;

	ret = qcom_fg_sram_read(chip, chip->gen->nom_cap.word,
				chip->gen->nom_cap.offset, buf, 2);
	if (!ret) {
		cap_mah = (buf[1] << 8) | buf[0];
		if (cap_mah > 0) {
			*nom_cap_uah = (s64)cap_mah * 1000;
			return 0;
		}
	}

	if (chip->batt_info && chip->batt_info->charge_full_design_uah > 0) {
		*nom_cap_uah = chip->batt_info->charge_full_design_uah;
		return 0;
	}

	return -ENODATA;
}

static int qcom_fg_get_cc_soc_sw(struct qcom_fg_chip *chip, int *cc_soc_sw)
{
	u8 buf[4];
	u32 raw;
	int ret;

	if (!chip->gen->cc_soc_sw.len)
		return -EOPNOTSUPP;

	ret = qcom_fg_sram_read(chip, chip->gen->cc_soc_sw.word,
				chip->gen->cc_soc_sw.offset, buf, 4);
	if (ret)
		return ret;

	raw = (buf[3] << 24) | (buf[2] << 16) | (buf[1] << 8) | buf[0];
	*cc_soc_sw = (s32)raw;
	return 0;
}

static int qcom_fg_prime_cc_soc_sw(struct qcom_fg_chip *chip, u32 batt_soc)
{
	u32 cc_soc_sw;
	u8 buf[4];

	if (!chip->gen->cc_soc_sw.len)
		return 0;

	if (batt_soc == CC_SOC_30BIT)
		cc_soc_sw = batt_soc;
	else
		cc_soc_sw = div64_u64((u64)batt_soc * CC_SOC_30BIT,
				 BATT_SOC_32BIT);

	buf[0] = cc_soc_sw & 0xff;
	buf[1] = (cc_soc_sw >> 8) & 0xff;
	buf[2] = (cc_soc_sw >> 16) & 0xff;
	buf[3] = (cc_soc_sw >> 24) & 0xff;
	return qcom_fg_sram_write(chip, chip->gen->cc_soc_sw.word,
				 chip->gen->cc_soc_sw.offset, buf, 4);
}

int qcom_fg_get_batt_soc_cp(struct qcom_fg_chip *chip, int *batt_soc_cp)
{
	u8 raw[4];
	u32 bsoc;
	int soc = 0, ret;

	ret = qcom_fg_sram_read(chip, chip->gen->batt_soc.word,
				chip->gen->batt_soc.offset, raw, 4);
	if (!ret) {
		bsoc = (raw[3] << 24) | (raw[2] << 16) | (raw[1] << 8) | raw[0];
		*batt_soc_cp = div_u64((u64)bsoc * CENTI_FULL_SOC,
				 BATT_SOC_32BIT);
		return 0;
	}

	ret = qcom_fg_get_capacity(chip, &soc);
	if (ret)
		return ret;

	*batt_soc_cp = soc * 100;
	return 0;
}

static int qcom_fg_store_learned_cap(struct qcom_fg_chip *chip,
				 s64 learned_cap_uah)
{
	u16 cc_mah;
	u8 raw[2];
	int ret;

	if (learned_cap_uah <= 0)
		return -EINVAL;

	cc_mah = clamp_t(u64, div64_s64(learned_cap_uah, 1000), 100, 20000);
	raw[0] = cc_mah & 0xff;
	raw[1] = (cc_mah >> 8) & 0xff;

	ret = qcom_fg_sram_write(chip, chip->gen->act_batt_cap.word,
				 chip->gen->act_batt_cap.offset, raw, 2);
	if (ret)
		return ret;

	if (chip->fg_nvmem) {
		u32 cookie = SDAM_COOKIE_4BYTE;

		nvmem_device_write(chip->fg_nvmem, SDAM_CAP_LEARN_OFFSET,
				 2, raw);
		nvmem_device_write(chip->fg_nvmem, SDAM_COOKIE_OFFSET_4BYTE,
				 4, &cookie);
	}

	return 0;
}

static void qcom_fg_cl_post_process(struct qcom_fg_chip *chip)
{
	struct qcom_fg_cap_learning *cl = &chip->cl;
	s64 max_inc_val, min_dec_val;

	if (cl->skew_decipct) {
		cl->final_cap_uah = div64_s64(cl->final_cap_uah *
					 (1000 + cl->skew_decipct), 1000);
	}

	max_inc_val = div64_s64(cl->learned_cap_uah * (1000 + cl->max_cap_inc),
				1000);
	min_dec_val = div64_s64(cl->learned_cap_uah * (1000 - cl->max_cap_dec),
				1000);

	if (cl->final_cap_uah > max_inc_val)
		cl->learned_cap_uah = max_inc_val;
	else if (cl->final_cap_uah < min_dec_val)
		cl->learned_cap_uah = min_dec_val;
	else
		cl->learned_cap_uah = cl->final_cap_uah;

	if (cl->max_cap_limit && cl->nom_cap_uah > 0) {
		max_inc_val = div64_s64(cl->nom_cap_uah *
					(1000 + cl->max_cap_limit), 1000);
		if (cl->learned_cap_uah > max_inc_val)
			cl->learned_cap_uah = max_inc_val;
	}

	if (cl->min_cap_limit && cl->nom_cap_uah > 0) {
		min_dec_val = div64_s64(cl->nom_cap_uah *
					(1000 - cl->min_cap_limit), 1000);
		if (cl->learned_cap_uah < min_dec_val)
			cl->learned_cap_uah = min_dec_val;
	}

	qcom_fg_store_learned_cap(chip, cl->learned_cap_uah);
}

static int qcom_fg_cl_process_full_data(struct qcom_fg_chip *chip,
					int batt_soc_cp)
{
	struct qcom_fg_cap_learning *cl = &chip->cl;
	int cc_soc_sw = 0, batt_soc_pct, delta_batt_soc_pct;
	int cc_soc_delta_pct, ret;
	s32 cc_soc_fraction = 0;
	s64 cc_soc_cap_uah, cc_soc_fraction_uah;

	ret = qcom_fg_get_cc_soc_sw(chip, &cc_soc_sw);
	if (ret)
		return ret;

	batt_soc_pct = DIV_ROUND_CLOSEST(batt_soc_cp, 100);
	delta_batt_soc_pct = batt_soc_pct - cl->init_batt_soc;
	cc_soc_delta_pct = div_s64_rem((s64)(cc_soc_sw - cl->init_cc_soc_sw) * 100,
				 CC_SOC_30BIT, &cc_soc_fraction);
	cc_soc_fraction_uah = div64_s64(cl->learned_cap_uah * cc_soc_fraction,
					(s64)CC_SOC_30BIT * 100);
	cc_soc_cap_uah = div64_s64(cl->learned_cap_uah * cc_soc_delta_pct, 100);
	cl->delta_cap_uah = cc_soc_cap_uah + cc_soc_fraction_uah;

	if (cl->cl_wt_enable) {
		s64 res_cap_uah, total_cap_uah, del_cap_uah, wt_cap_uah;
		int delta_batt_soc_cp, res_batt_soc_cp;

		if (delta_batt_soc_pct < cl->min_delta_batt_soc)
			return -ERANGE;

		delta_batt_soc_cp = batt_soc_cp - cl->init_batt_soc_cp;
		res_batt_soc_cp = CENTI_FULL_SOC - batt_soc_cp;
		res_cap_uah = div64_s64(cl->learned_cap_uah * res_batt_soc_cp,
					CENTI_FULL_SOC);
		total_cap_uah = cl->init_cap_uah + cl->delta_cap_uah + res_cap_uah;
		del_cap_uah = total_cap_uah - cl->learned_cap_uah;
		wt_cap_uah = div64_s64(del_cap_uah * delta_batt_soc_cp,
				 CENTI_FULL_SOC);
		cl->final_cap_uah = cl->learned_cap_uah + wt_cap_uah;
		return 0;
	}

	if (cc_soc_delta_pct < 50)
		return -ERANGE;

	cl->final_cap_uah = cl->init_cap_uah + cl->delta_cap_uah;
	return 0;
}

static int qcom_fg_cl_begin(struct qcom_fg_chip *chip, int batt_soc_cp)
{
	struct qcom_fg_cap_learning *cl = &chip->cl;
	int batt_soc_pct = DIV_ROUND_CLOSEST(batt_soc_cp, 100);
	int cc_soc_sw = 0, ibatt_ua = 0, ret;
	u32 batt_soc_prime;

	if (cl->max_start_soc >= 0 && batt_soc_pct > cl->max_start_soc)
		return -EINVAL;

	if (cl->ibat_flt_thr_ma > 0 && !qcom_fg_get_current_avg(chip, &ibatt_ua) &&
	 abs(DIV_ROUND_CLOSEST(ibatt_ua, 1000)) > cl->ibat_flt_thr_ma)
		return -EINVAL;

	cl->init_cap_uah = div64_s64(cl->learned_cap_uah * batt_soc_cp,
				 CENTI_FULL_SOC);
	batt_soc_prime = div64_u64((u64)batt_soc_cp * BATT_SOC_32BIT,
				 CENTI_FULL_SOC);
	ret = qcom_fg_prime_cc_soc_sw(chip, batt_soc_prime);
	if (ret)
		return ret;

	ret = qcom_fg_get_cc_soc_sw(chip, &cc_soc_sw);
	if (ret)
		return ret;

	cl->init_cc_soc_sw = cc_soc_sw;
	cl->init_batt_soc = batt_soc_pct;
	cl->init_batt_soc_cp = batt_soc_cp;
	return 0;
}

static int qcom_fg_cl_done(struct qcom_fg_chip *chip, int batt_soc_cp)
{
	int ret;

	ret = qcom_fg_cl_process_full_data(chip, batt_soc_cp);
	if (ret)
		return ret;

	ret = qcom_fg_prime_cc_soc_sw(chip, CC_SOC_30BIT);
	if (ret)
		return ret;

	qcom_fg_cl_post_process(chip);
	return 0;
}

static void qcom_fg_cl_update(struct qcom_fg_chip *chip)
{
	struct qcom_fg_cap_learning *cl = &chip->cl;
	int batt_temp = 250, batt_soc_cp = 0;
	bool charge_done = (chip->charge_status == POWER_SUPPLY_STATUS_FULL);
	bool input_present = (chip->charge_status == POWER_SUPPLY_STATUS_CHARGING ||
			 chip->charge_status == POWER_SUPPLY_STATUS_FULL);
	bool prime_cc = false;

	if (!chip->gen->cc_soc_sw.len)
		return;

	qcom_fg_stay_awake(chip, "FG_CL", true);
	guard(mutex)(&cl->lock);

	if (qcom_fg_get_temperature(chip, &batt_temp) ||
	 qcom_fg_get_batt_soc_cp(chip, &batt_soc_cp))
		goto out;

	if (batt_temp > cl->max_temp || batt_temp < cl->min_temp ||
	 cl->learned_cap_uah <= 0) {
		cl->active = false;
		cl->init_cap_uah = 0;
		goto out;
	}

	if (cl->active && cl->cl_wt_enable && !input_present) {
		qcom_fg_cl_done(chip, batt_soc_cp);
		cl->active = false;
		cl->init_cap_uah = 0;
	}

	if (!cl->active) {
		if (chip->charge_status == POWER_SUPPLY_STATUS_CHARGING) {
			cl->active = (qcom_fg_cl_begin(chip, batt_soc_cp) == 0);
		} else if (chip->charge_status == POWER_SUPPLY_STATUS_DISCHARGING ||
			 charge_done) {
			prime_cc = true;
		}
	} else {
		if (charge_done) {
			qcom_fg_cl_done(chip, batt_soc_cp);
			cl->active = false;
			cl->init_cap_uah = 0;
		} else if (chip->charge_status == POWER_SUPPLY_STATUS_DISCHARGING ||
			 (chip->charge_status == POWER_SUPPLY_STATUS_NOT_CHARGING &&
			 !cl->cl_wt_enable)) {
			cl->active = false;
			cl->init_cap_uah = 0;
			prime_cc = true;
		}
	}

	if (prime_cc) {
		u32 prime = charge_done ? CC_SOC_30BIT :
			 div64_u64((u64)batt_soc_cp * BATT_SOC_32BIT,
				 CENTI_FULL_SOC);
		qcom_fg_prime_cc_soc_sw(chip, prime);
	}

out:
	qcom_fg_stay_awake(chip, "FG_CL", false);
}

static void qcom_fg_cl_init(struct qcom_fg_chip *chip)
{
	struct qcom_fg_cap_learning *cl = &chip->cl;
	int cap_uah = 0;

	guard(mutex)(&cl->lock);

	qcom_fg_get_nom_cap(chip, &cl->nom_cap_uah);

	if (chip->fg_nvmem && qcom_fg_sdam_cookie_valid(chip)) {
		u8 raw[2] = {};

		if (nvmem_device_read(chip->fg_nvmem, SDAM_CAP_LEARN_OFFSET,
				 2, raw) == 2) {
			u16 mah = (raw[1] << 8) | raw[0];

			if (mah >= 100 && mah <= 20000)
				cl->learned_cap_uah = (s64)mah * 1000;
		}
	}

	if (cl->learned_cap_uah <= 0 && !qcom_fg_read_act_batt_cap(chip, &cap_uah) &&
	    cap_uah > 0)
		cl->learned_cap_uah = cap_uah;

	if (cl->learned_cap_uah <= 0 && cl->nom_cap_uah > 0)
		cl->learned_cap_uah = cl->nom_cap_uah;
}

static int qcom_fg_load_dt_profile(struct qcom_fg_chip *chip,
				 struct device_node *np, bool force)
{
	struct device_node *batt_node, *child, *best_node = NULL, *fallback = NULL;
	const u8 *profile_data = NULL;
	u32 range_pct = DEFAULT_BATT_ID_RANGE_PCT;
	u32 therm_pull_up = 0;
	int best_delta = INT_MAX;
	int len = 0, words, i, ret;
	u8 integrity = 0;

	if (!chip->gen->profile_len || !chip->gen->profile_integrity.len)
		return 0;

	batt_node = of_parse_phandle(np, "qcom,battery-data", 0);
	if (!batt_node)
		batt_node = of_find_node_by_name(np, "qcom,battery-data");
	if (!batt_node)
		return 0;

	of_property_read_u32(batt_node, "qcom,batt-id-range-pct", &range_pct);
	if (chip->batt_id_kohm <= 0)
		qcom_fg_read_batt_id_kohm(chip);

	if (chip->batt_age_level < 0 && chip->gen->batt_age_level.len) {
		u8 age_raw = 0;

		if (!qcom_fg_sram_read(chip, chip->gen->batt_age_level.word,
				 chip->gen->batt_age_level.offset,
				 &age_raw, 1))
			chip->batt_age_level = age_raw;
	}

	for_each_child_of_node(batt_node, child) {
		const u8 *cand = of_get_property(child, "qcom,fg-profile-data",
						 &len);
		u32 ids[MAX_BATT_ID_NUM];
		u32 child_age = 0;
		bool has_age;
		int count;

		if (!cand || len != chip->gen->profile_len)
			continue;

		has_age = !of_property_read_u32(child, "qcom,batt-age-level",
						&child_age);
		if (has_age && chip->batt_age_level >= 0 &&
		 (int)child_age != chip->batt_age_level) {
			if (!fallback)
				fallback = of_node_get(child);
			continue;
		}

		if (!fallback)
			fallback = of_node_get(child);

		if (chip->batt_id_kohm <= 0)
			continue;

		count = of_property_count_u32_elems(child, "qcom,batt-id-kohm");
		if (count <= 0)
			continue;
		count = min(count, MAX_BATT_ID_NUM);
		if (of_property_read_u32_array(child, "qcom,batt-id-kohm",
					 ids, count))
			continue;

		for (i = 0; i < count; i++) {
			int delta = abs((int)ids[i] - chip->batt_id_kohm);
			int limit = (ids[i] * range_pct) / 100;

			if ((range_pct == 0 || delta <= limit) &&
			 delta < best_delta) {
				of_node_put(best_node);
				best_node = of_node_get(child);
				best_delta = delta;
			}
		}
	}
	of_node_put(batt_node);

	if (!best_node)
		best_node = fallback;
	else
		of_node_put(fallback);

	if (!best_node)
		return 0;

	if (!of_property_read_u32(best_node, "qcom,therm-pull-up", &therm_pull_up))
		qcom_fg_config_therm_pull_up(chip, therm_pull_up);

	if (!of_property_read_u32_array(best_node, "qcom,therm-coefficients",
					chip->gen4_therm_coeffs,
					GEN4_BATT_THERM_NUM_COEFFS))
		chip->has_gen4_therm_coeffs = true;
	of_property_read_u32(best_node, "qcom,therm-center-offset",
			 &chip->therm_ctr_offset);
	if (!of_property_read_u32_array(best_node, "qcom,rslow-normal-coeffs",
					chip->rslow_normal_coeffs,
					RSLOW_NUM_COEFFS) &&
	 !of_property_read_u32_array(best_node, "qcom,rslow-low-coeffs",
					chip->rslow_low_coeffs,
					RSLOW_NUM_COEFFS))
		chip->has_rslow_coeffs = true;
	{
		u32 age = 0;

		if (!of_property_read_u32(best_node, "qcom,batt-age-level", &age))
			chip->batt_age_level = age;
	}
	if (!of_property_read_u32_array(best_node, "qcom,soh-range",
					chip->soh_range, 2))
		chip->has_soh_range = true;

	qcom_fg_write_gen4_profile_coeffs(chip);

	profile_data = of_get_property(best_node, "qcom,fg-profile-data", &len);
	if (!profile_data || len != chip->gen->profile_len) {
		of_node_put(best_node);
		return 0;
	}

	ret = qcom_fg_sram_read(chip, chip->gen->profile_integrity.word,
				chip->gen->profile_integrity.offset,
				&integrity, 1);
	if (ret) {
		of_node_put(best_node);
		return ret;
	}

	if ((integrity & PROFILE_LOAD_BIT) && !force) {
		u8 status = integrity & ~PROFILE_LOAD_BIT;
		bool valid_integrity = false;

		if (chip->gen->gen == QCOM_FG_GEN3) {
			valid_integrity =
				(status == HLOS_RESTART_BIT) ||
				(status == BOOTLOADER_LOAD_BIT) ||
				(status == (BOOTLOADER_LOAD_BIT |
					 BOOTLOADER_RESTART_BIT));
		} else {
			static const u8 gen4_whitelist[] = {
				HLOS_RESTART_BIT,
				HLOS_RESTART_BIT | FIRST_PROFILE_LOAD_BIT,
				BOOTLOADER_LOAD_BIT,
				BOOTLOADER_LOAD_BIT | BOOTLOADER_RESTART_BIT,
				BOOTLOADER_RESTART_BIT | HLOS_RESTART_BIT,
				BOOTLOADER_LOAD_BIT | FIRST_PROFILE_LOAD_BIT,
				BOOTLOADER_LOAD_BIT | BOOTLOADER_RESTART_BIT |
					FIRST_PROFILE_LOAD_BIT,
				HLOS_RESTART_BIT | BOOTLOADER_RESTART_BIT |
					FIRST_PROFILE_LOAD_BIT,
			};

			for (i = 0; i < ARRAY_SIZE(gen4_whitelist); i++) {
				if (status == gen4_whitelist[i]) {
					valid_integrity = true;
					break;
				}
			}
		}

		if (valid_integrity) {
			size_t comp_len = chip->gen->gen == QCOM_FG_GEN3 ?
					 FG_GEN3_PROFILE_COMP_LEN :
					 FG_GEN4_PROFILE_COMP_LEN;
			u8 loaded_buf[FG_GEN3_PROFILE_COMP_LEN];
			bool profiles_same = false;

			comp_len = min_t(size_t, comp_len, len);
			ret = qcom_fg_sram_read(chip,
						chip->gen->profile_load_word,
						0, loaded_buf, comp_len);
			if (!ret)
				profiles_same = !memcmp(profile_data,
							loaded_buf, comp_len);

			if (profiles_same || !chip->force_load_profile) {
				if (profiles_same)
					dev_dbg(chip->dev,
						"Battery profile matches SRAM (integrity=0x%02x, bl=%d), skipping reload\n",
						integrity,
						!!(integrity & BOOTLOADER_LOAD_BIT));
				else
					dev_warn(chip->dev,
						 "Battery profile differs from SRAM (integrity=0x%02x), skipping reload (force_load_profile=0)\n",
						 integrity);
				chip->first_profile_load =
					!!(integrity & FIRST_PROFILE_LOAD_BIT);
				chip->profile_loaded = true;
				of_node_put(best_node);
				return 0;
			}
		} else {
			dev_warn(chip->dev,
				 "Unexpected profile integrity 0x%02x, reloading profile\n",
				 integrity);
		}
	}

	qcom_fg_vote_pl_disable("FG_PROFILE_VOTER", true);

	words = len / chip->gen->bytes_per_word;
	for (i = 0; i < words; i++) {
		ret = qcom_fg_sram_write(chip, chip->gen->profile_load_word + i,
					 0,
					 profile_data + i * chip->gen->bytes_per_word,
					 chip->gen->bytes_per_word);
		if (ret) {
			qcom_fg_vote_pl_disable("FG_PROFILE_VOTER", false);
			of_node_put(best_node);
			return ret;
		}
	}
	of_node_put(best_node);

	integrity = HLOS_RESTART_BIT | PROFILE_LOAD_BIT;
	if (chip->gen->gen == QCOM_FG_GEN4)
		integrity |= FIRST_PROFILE_LOAD_BIT;
	ret = qcom_fg_sram_write(chip, chip->gen->profile_integrity.word,
				 chip->gen->profile_integrity.offset,
				 &integrity, 1);
	if (!ret) {
		if (chip->batt_age_level >= 0 && chip->gen->batt_age_level.len) {
			u8 age = chip->batt_age_level & 0xff;

			qcom_fg_sram_write(chip, chip->gen->batt_age_level.word,
					 chip->gen->batt_age_level.offset,
					 &age, 1);
		}
		chip->first_profile_load = (chip->gen->gen == QCOM_FG_GEN4);
		chip->profile_loaded = true;
		qcom_fg_restart(chip, false);
	}

	qcom_fg_vote_pl_disable("FG_PROFILE_VOTER", false);
	return ret;
}

int qcom_fg_set_batt_age_level(struct qcom_fg_chip *chip, int level)
{
	if (level < 0 || level > 255)
		return -EINVAL;
	if (chip->batt_age_level == level)
		return 0;

	chip->batt_age_level = level;
	return qcom_fg_load_dt_profile(chip, chip->dev->of_node, true);
}

static void qcom_fg_external_power_changed(struct power_supply *psy)
{
	struct qcom_fg_chip *chip = power_supply_get_drvdata(psy);
	int batt_temp = 250;
	bool status_changed;

	status_changed = qcom_fg_sync_charge_status(chip);

	if (chip->batt_empty &&
	 (chip->charge_status == POWER_SUPPLY_STATUS_CHARGING ||
	 chip->charge_status == POWER_SUPPLY_STATUS_FULL))
		chip->batt_empty = false;

	if (chip->rapid_soc_dec_active &&
	 (chip->charge_status == POWER_SUPPLY_STATUS_CHARGING ||
	 chip->charge_status == POWER_SUPPLY_STATUS_FULL)) {
		chip->rapid_soc_dec_active = false;
		chip->slope_limit_sts = SLOPE_LIMIT_NONE;
	}

	qcom_fg_ttf_sample_current(chip);
	qcom_fg_linearize_soc_update(chip);
	qcom_fg_validate_soc_scale_mode(chip);
	qcom_fg_cycle_count_update(chip);
	qcom_fg_adjust_ki_coeff(chip);
	if (!qcom_fg_get_temperature(chip, &batt_temp)) {
		qcom_fg_esr_filter_config(chip, batt_temp, true);
		chip->last_batt_temp = batt_temp;
		qcom_fg_slope_limit_config(chip, batt_temp);
		qcom_fg_update_rslow_coeff(chip, batt_temp);
	}
	qcom_fg_handle_cold_temp(chip);
	qcom_fg_cl_update(chip);
	if (status_changed)
		power_supply_changed(psy);
}

static int qcom_fg_set_property(struct power_supply *psy,
				enum power_supply_property psp,
				const union power_supply_propval *val)
{
	struct qcom_fg_chip *chip = power_supply_get_drvdata(psy);
	int mv, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_VOLTAGE_MIN:
		mv = val->intval / 1000;
		ret = qcom_fg_set_cutoff_volt(chip, mv);
		if (!ret)
			chip->cutoff_volt_mv = mv;
		return ret;
	default:
		return -EINVAL;
	}
}

static int qcom_fg_property_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_VOLTAGE_MIN;
}

static const struct power_supply_desc qcom_fg_psy_desc = {
	.name = "qcom-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = qcom_fg_props,
	.num_properties = ARRAY_SIZE(qcom_fg_props),
	.get_property = qcom_fg_get_property,
	.set_property = qcom_fg_set_property,
	.property_is_writeable = qcom_fg_property_is_writeable,
	.external_power_changed = qcom_fg_external_power_changed,
};


static irqreturn_t qcom_fg_soc_ready_irq_handler(int irq, void *data)
{
	struct qcom_fg_chip *chip = data;

	complete_all(&chip->soc_ready);
	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_fg_noop_irq_handler(int irq, void *data)
{
	return IRQ_HANDLED;
}

static irqreturn_t qcom_fg_mem_xcp_irq_handler(int irq, void *data)
{
	struct qcom_fg_chip *chip = data;
	unsigned int sts = 0, dma_sts = 0;

	regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_INT_RT_STS, &sts);

	guard(mutex)(&chip->sram_lock);
	if (chip->gen->use_dma_sram &&
	 !regmap_read(chip->regmap, chip->mem_if_base + MEM_IF_DMA_STS,
			 &dma_sts) && dma_sts) {
		regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_DMA_CTL,
				 DMA_CLEAR_LOG_BIT, DMA_CLEAR_LOG_BIT);
		regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_DMA_CTL,
				 DMA_CLEAR_LOG_BIT, 0);
	}

	if (sts & MEM_XCP_BIT)
		qcom_fg_ima_clear_locked(chip);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_fg_msoc_empty_irq_handler(int irq, void *data)
{
	struct qcom_fg_chip *chip = data;
	unsigned int sts = 0;

	if (!regmap_read(chip->regmap,
			 chip->batt_soc_base + BATT_SOC_INT_RT_STS, &sts))
		chip->batt_empty = !!(sts & MSOC_EMPTY_BIT);

	qcom_fg_adjust_timebase(chip);

	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_fg_batt_missing_irq_handler(int irq, void *data)
{
	struct qcom_fg_chip *chip = data;
	unsigned int sts = 0;
	bool missing;

	if (chip->gen->gen == QCOM_FG_GEN4 && chip->rradc_base) {
		if (regmap_read(chip->regmap,
				chip->rradc_base + ADC_RR_INT_RT_STS, &sts))
			return IRQ_HANDLED;
		missing = !!(sts & ADC_RR_BT_MISS_BIT);
	} else {
		if (regmap_read(chip->regmap,
				chip->batt_info_base + BATT_INFO_INT_RT_STS,
				&sts))
			return IRQ_HANDLED;
		missing = !!(sts & BT_MISS_BIT);
	}

	chip->battery_missing = missing;

	if (missing) {
		chip->profile_loaded = false;
		chip->soc_reporting_ready = false;
		chip->batt_id_kohm = -1;
		{
			guard(mutex)(&chip->cl.lock);
			chip->cl.active = false;
			chip->cl.init_cap_uah = 0;
		}
		{
			guard(mutex)(&chip->esr_calib_lock);
			chip->delta_esr_count = 0;
			chip->esr_fast_calib_done = false;
		}
		qcom_fg_exit_soc_scale(chip);
	} else {
		if (chip->gen->profile_integrity.len) {
			u8 zero = 0;

			qcom_fg_sram_write(chip,
					 chip->gen->profile_integrity.word,
					 chip->gen->profile_integrity.offset,
					 &zero, 1);
		}
		qcom_fg_read_batt_id_kohm(chip);
		qcom_fg_load_dt_profile(chip, chip->dev->of_node, false);
		chip->soc_reporting_ready = true;
	}

	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_fg_esr_delta_irq_handler(int irq, void *data)
{
	struct qcom_fg_chip *chip = data;

	if (chip->gen->gen == QCOM_FG_GEN4 &&
	 chip->delta_esr_disable_count > 0 &&
	 !READ_ONCE(chip->removing))
		schedule_work(&chip->esr_calib_work);

	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_fg_batt_id_irq_handler(int irq, void *data)
{
	struct qcom_fg_chip *chip = data;

	qcom_fg_read_batt_id_kohm(chip);
	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_fg_vbatt_low_irq_handler(int irq, void *data)
{
	struct qcom_fg_chip *chip = data;
	int vbatt_uv = 0;

	if (chip->rapid_soc_dec_en && chip->cutoff_volt_mv > 0 &&
	 chip->gen->slope_limit.len &&
	 !qcom_fg_get_voltage(chip, &vbatt_uv) &&
	 (vbatt_uv / 1000) < chip->cutoff_volt_mv) {
		u8 max_slope = 0xff;

		chip->rapid_soc_dec_active = true;
		qcom_fg_sram_write(chip, chip->gen->slope_limit.word,
				 chip->gen->slope_limit.offset,
				 &max_slope, 1);
	}

	qcom_fg_validate_soc_scale_mode(chip);

	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_fg_delta_batt_temp_irq(int irq, void *data)
{
	struct qcom_fg_chip *chip = data;
	int batt_temp = 250;

	if (!qcom_fg_get_temperature(chip, &batt_temp)) {
		qcom_fg_esr_filter_config(chip, batt_temp, false);
		chip->last_batt_temp = batt_temp;
		qcom_fg_slope_limit_config(chip, batt_temp);
		qcom_fg_update_rslow_coeff(chip, batt_temp);
		qcom_fg_adjust_timebase(chip);
	}
	qcom_fg_handle_cold_temp(chip);
	qcom_fg_cl_update(chip);

	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_fg_irq_handler(int irq, void *data)
{
	struct qcom_fg_chip *chip = data;
	int batt_temp = 250;

	qcom_fg_ttf_sample_current(chip);
	qcom_fg_linearize_soc_update(chip);
	qcom_fg_validate_soc_scale_mode(chip);
	qcom_fg_cycle_count_update(chip);
	qcom_fg_adjust_ki_coeff(chip);
	if (!qcom_fg_get_temperature(chip, &batt_temp)) {
		qcom_fg_esr_filter_config(chip, batt_temp, true);
		chip->last_batt_temp = batt_temp;
		qcom_fg_slope_limit_config(chip, batt_temp);
		qcom_fg_update_rslow_coeff(chip, batt_temp);
	}
	qcom_fg_handle_cold_temp(chip);
	qcom_fg_cl_update(chip);

	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);

	return IRQ_HANDLED;
}

static int qcom_fg_set_delta_msoc_thr(struct qcom_fg_chip *chip, int pct)
{
	u32 denom = (chip->gen->gen == QCOM_FG_GEN4) ? 1000 : 100;
	u8 val;
	int ret = 0;

	val = clamp_t(int, div_u64((u64)pct * 2048ULL, denom), 1, 255);

	if (chip->gen->delta_msoc_thr.len) {
		ret = qcom_fg_sram_write(chip, chip->gen->delta_msoc_thr.word,
					 chip->gen->delta_msoc_thr.offset,
					 &val, 1);
		if (ret)
			return ret;
	}

	if (chip->gen->delta_bsoc_thr.len)
		ret = qcom_fg_sram_write(chip, chip->gen->delta_bsoc_thr.word,
					 chip->gen->delta_bsoc_thr.offset,
					 &val, 1);

	return ret;
}

static int qcom_fg_write_ki_curr_thr(struct qcom_fg_chip *chip,
				 const struct qcom_fg_sram_loc *loc, int ma)
{
	u8 encoded;

	if (!loc->len || ma < 0)
		return 0;

	/* Gen4 Ki current threshold encoding: val * 1000 / 15625 */
	encoded = clamp_t(int, div_u64((u64)ma * 1000ULL, 15625), 0, 255);
	return qcom_fg_sram_write(chip, loc->word, loc->offset, &encoded, 1);
}

static int qcom_fg_hw_init(struct qcom_fg_chip *chip)
{
	int batt_temp = 250;
	int ret;

	if (chip->has_jeita_dt && chip->gen->gen == QCOM_FG_GEN3) {
		u8 vals[4];
		int i;

		/* Resolution is 0.5C, base is -30C */
		for (i = 0; i < 4; i++)
			vals[i] = clamp((chip->jeita_thresholds[i] +
					 JEITA_TEMP_OFFSET_DEGC) * 2, 0, 255);

		ret = regmap_bulk_write(chip->regmap,
					chip->batt_info_base + BATT_INFO_JEITA_TOO_COLD,
					vals, 4);
		if (ret)
			return ret;
	}

	if (chip->has_therm_coeff) {
		ret = regmap_bulk_write(chip->regmap,
					chip->batt_info_base + BATT_INFO_THERM_C1,
					chip->therm_coeff, 3);
		if (ret)
			return ret;
	}

	if (chip->jeita_hyst_degc >= 0 && chip->gen->gen == QCOM_FG_GEN3) {
		u8 hyst = clamp_t(int, chip->jeita_hyst_degc, 0, 3);

		regmap_update_bits(chip->regmap,
				 chip->batt_info_base + BATT_INFO_BATT_TEMP_CFG,
				 JEITA_TEMP_HYST_MASK,
				 hyst << JEITA_TEMP_HYST_SHIFT);
	}

	if (chip->batt_temp_delta_k > 0 && chip->gen->gen == QCOM_FG_GEN3) {
		u8 code = chip->batt_temp_delta_k <= 2 ? 0 :
			 chip->batt_temp_delta_k <= 4 ? 1 :
			 chip->batt_temp_delta_k <= 6 ? 2 : 3;

		regmap_update_bits(chip->regmap,
				 chip->batt_info_base + BATT_INFO_BATT_TMPR_INTR,
				 BATT_TEMP_DELTA_MASK, code);
	}

	/* Gen4 MEM_IF low-latency / clear-log & PEEK_MUX4 ALG_ACTIVE config */
	if (chip->gen->gen == QCOM_FG_GEN4) {
		regmap_update_bits(chip->regmap,
				 chip->mem_if_base + MEM_IF_MEM_ARB_CFG,
				 MEM_ARB_LO_LATENCY_EN_BIT | MEM_CLR_LOG_BIT,
				 MEM_ARB_LO_LATENCY_EN_BIT);
		regmap_write(chip->regmap,
			 chip->batt_info_base + BATT_INFO_PEEK_MUX4,
			 ALG_ACTIVE_PEEK_CFG);
	}

	/* Gen4 SRAM battery temperature thresholds, hyst/delta, and RRADC therm config */
	if (chip->gen->gen == QCOM_FG_GEN4) {
		if (chip->batt_temp_hot_degc != -EINVAL &&
		 chip->gen->batt_temp_hot.len) {
			u8 raw = clamp_t(int, chip->batt_temp_hot_degc, 0, 255);

			qcom_fg_sram_write(chip, chip->gen->batt_temp_hot.word,
					 chip->gen->batt_temp_hot.offset,
					 &raw, 1);
		}
		if (chip->batt_temp_cold_degc != -EINVAL &&
		 chip->gen->batt_temp_cold.len) {
			u8 raw = (u8)clamp_t(int, chip->batt_temp_cold_degc, -128, 127);

			qcom_fg_sram_write(chip, chip->gen->batt_temp_cold.word,
					 chip->gen->batt_temp_cold.offset,
					 &raw, 1);
		}
		if (chip->gen->batt_temp_hyst_delta.len &&
		 (chip->batt_temp_hyst_degc >= 0 || chip->batt_temp_delta_k >= 0)) {
			u8 cur = 0;

			if (!qcom_fg_sram_read(chip,
					 chip->gen->batt_temp_hyst_delta.word,
					 chip->gen->batt_temp_hyst_delta.offset,
					 &cur, 1)) {
				if (chip->batt_temp_hyst_degc >= 0) {
					cur &= ~GEN4_BATT_TEMP_HYST_MASK;
					cur |= chip->batt_temp_hyst_degc &
					 GEN4_BATT_TEMP_HYST_MASK;
				}
				if (chip->batt_temp_delta_k >= 0) {
					cur &= ~GEN4_BATT_TEMP_DELTA_MASK;
					cur |= (chip->batt_temp_delta_k <<
						GEN4_BATT_TEMP_DELTA_SHIFT) &
					 GEN4_BATT_TEMP_DELTA_MASK;
				}
				qcom_fg_sram_write(chip,
						 chip->gen->batt_temp_hyst_delta.word,
						 chip->gen->batt_temp_hyst_delta.offset,
						 &cur, 1);
			}
		}
		if (chip->rradc_base && chip->batt_therm_freq > 0)
			regmap_write(chip->regmap,
				 chip->rradc_base + ADC_RR_BATT_THERM_FREQ,
				 (u8)clamp_t(int, chip->batt_therm_freq, 1, 255));
	}

	if (chip->therm_pull_up_kohms > 0)
		qcom_fg_config_therm_pull_up(chip, chip->therm_pull_up_kohms);

	if (chip->rsense_sel >= 0 && chip->gen->gen == QCOM_FG_GEN3) {
		regmap_update_bits(chip->regmap,
				 chip->batt_info_base + BATT_INFO_IBATT_SENSING_CFG,
				 SOURCE_SELECT_MASK, chip->rsense_sel & 0x3);
	}

	/* Program SRAM voltage/SOC/current thresholds if explicitly provided in DT */
	if (chip->cutoff_volt_mv > 0)
		qcom_fg_set_cutoff_volt(chip, chip->cutoff_volt_mv);

	if (chip->empty_volt_mv > (chip->gen->volt_1b_v1 ? 2500 : 2000))
		qcom_fg_set_empty_volt(chip, chip->empty_volt_mv);

	if (chip->float_volt_mv > 2000)
		qcom_fg_set_float_volt(chip, chip->float_volt_mv);

	qcom_fg_adjust_timebase(chip);

	if (chip->soc_scale_mode_en && chip->gen->vbat_tau.len)
		qcom_fg_set_vbatt_tau(chip, VBATT_TAU_DEFAULT);

	{
		int vbatt_low = chip->vbatt_low_mv;

		if (chip->gen->gen == QCOM_FG_GEN4 && vbatt_low <= 2000 &&
		    chip->empty_volt_mv > 2000)
			vbatt_low = chip->empty_volt_mv;

		if (vbatt_low > (chip->gen->volt_1b_v1 ? 2500 : 2000) &&
		    chip->gen->vbatt_low.len == 1) {
			u8 raw = qcom_fg_encode_1b_volt(chip, vbatt_low);

			qcom_fg_sram_write(chip, chip->gen->vbatt_low.word,
					   chip->gen->vbatt_low.offset, &raw, 1);
		}
	}

	if (chip->chg_term_curr_ma > 0 && chip->gen->chg_term_curr.len == 1) {
		u8 raw = clamp_t(int,
				 div_s64((s64)chip->chg_term_curr_ma * 100000LL,
					 390625), 0, 255);
		qcom_fg_sram_write(chip, chip->gen->chg_term_curr.word,
				 chip->gen->chg_term_curr.offset, &raw, 1);
	}

	if (chip->chg_term_base_curr_ma > 0 && chip->gen->chg_term_base_curr.len) {
		u8 raw = clamp_t(int,
				 div_u64((u64)chip->chg_term_base_curr_ma * 1024ULL,
					 1000), 0, 255);
		qcom_fg_sram_write(chip, chip->gen->chg_term_base_curr.word,
				 chip->gen->chg_term_base_curr.offset, &raw, 1);
	}

	if (chip->sys_term_curr_ma && chip->gen->sys_term_curr.len) {
		s64 encoded;
		u8 buf[3] = {};
		int j;

		if (chip->gen->gen == QCOM_FG_GEN4)
			encoded = div_s64((s64)chip->sys_term_curr_ma * 100000LL,
					 48828);
		else
			encoded = div_s64((s64)chip->sys_term_curr_ma * 1000000LL,
					 122070);
		for (j = 0; j < chip->gen->sys_term_curr.len && j < 3; j++) {
			buf[j] = encoded & 0xff;
			encoded >>= 8;
		}
		qcom_fg_sram_write(chip, chip->gen->sys_term_curr.word,
				 chip->gen->sys_term_curr.offset, buf,
				 chip->gen->sys_term_curr.len);
	}

	if (chip->cutoff_curr_ma > 0 && chip->gen->cutoff_curr.len) {
		s64 encoded;
		u8 buf[3] = {};
		int j;

		if (chip->gen->gen == QCOM_FG_GEN4)
			encoded = div_s64((s64)chip->cutoff_curr_ma * 100000LL,
					 48828);
		else
			encoded = div_s64((s64)chip->cutoff_curr_ma * 1000000LL,
					 122070);
		for (j = 0; j < chip->gen->cutoff_curr.len && j < 3; j++) {
			buf[j] = encoded & 0xff;
			encoded >>= 8;
		}
		qcom_fg_sram_write(chip, chip->gen->cutoff_curr.word,
				 chip->gen->cutoff_curr.offset, buf,
				 chip->gen->cutoff_curr.len);
	}

	if (chip->auto_recharge_soc) {
		if (chip->recharge_soc_thr > 0 && chip->gen->recharge_soc_thr.len == 1) {
			u8 raw = clamp_t(int, DIV_ROUND_CLOSEST(chip->recharge_soc_thr * 256, 100),
					 1, 255);
			qcom_fg_sram_write(chip, chip->gen->recharge_soc_thr.word,
					 chip->gen->recharge_soc_thr.offset, &raw, 1);
		}
	} else {
		if (chip->recharge_soc_thr > 0 && chip->gen->recharge_soc_thr.len == 1) {
			u8 raw = clamp_t(int, DIV_ROUND_CLOSEST(chip->recharge_soc_thr * 256, 100),
					 1, 255);
			qcom_fg_sram_write(chip, chip->gen->recharge_soc_thr.word,
					 chip->gen->recharge_soc_thr.offset, &raw, 1);
		}
		if (chip->recharge_volt_mv > 2000 && chip->gen->recharge_vbatt_thr.len == 1) {
			/* Gen3 RECHARGE_VBATT_THR_v2: (mv - 2000) * 1000 / 15625 */
			u8 raw = clamp_t(int,
					 div_u64((u64)(chip->recharge_volt_mv - 2000) * 1000ULL,
						 15625), 0, 255);
			qcom_fg_sram_write(chip, chip->gen->recharge_vbatt_thr.word,
					 chip->gen->recharge_vbatt_thr.offset, &raw, 1);
		}
	}

	if (chip->sync_sleep_thr_ma >= 0 && chip->gen->sync_sleep_thr.len == 1) {
		/* Gen3 SYNC_SLEEP_THR_v2: ma * 100000 / 390625 */
		u8 raw = clamp_t(int,
				 div_u64((u64)chip->sync_sleep_thr_ma * 100000ULL,
					 390625), 0, 255);
		qcom_fg_sram_write(chip, chip->gen->sync_sleep_thr.word,
				 chip->gen->sync_sleep_thr.offset, &raw, 1);
	}

	if (chip->delta_soc_thr > 0)
		qcom_fg_set_delta_msoc_thr(chip, chip->delta_soc_thr);

	/* Program ESR pulse threshold, measurement current, SW ESR, and Delta-ESR */
	if (chip->esr_pulse_thresh_ma > 0 && chip->gen->esr_pulse_thresh.len &&
	 chip->gen->esr_pulse_denr) {
		u8 raw = clamp_t(int,
				 div_u64((u64)chip->esr_pulse_thresh_ma *
					 chip->gen->esr_pulse_numr,
					 chip->gen->esr_pulse_denr), 0, 255);
		qcom_fg_sram_write(chip, chip->gen->esr_pulse_thresh.word,
				 chip->gen->esr_pulse_thresh.offset, &raw, 1);
	}

	if (chip->esr_meas_curr_ma > 0)
		qcom_fg_set_esr_meas_curr(chip, chip->esr_meas_curr_ma);

	if (chip->disable_esr_pull_dn || qcom_fg_is_debug_batt(chip))
		regmap_update_bits(chip->regmap,
				 chip->batt_info_base + BATT_INFO_ESR_PULL_DN_CFG,
				 ESR_PULL_DOWN_MODE_MASK, ESR_NO_PULL_DOWN);

	if (chip->esr_calib_dischg && chip->gen->sys_config.len)
		qcom_fg_sram_masked_write(chip, chip->gen->sys_config.word,
					 chip->gen->sys_config.offset,
					 GEN4_SYS_CFG_ESR_DISCHG_MASK,
					 GEN4_SYS_CFG_ESR_DISCHG_EN);

	if (chip->has_esr_cal_soc_thresh &&
	 chip->gen->esr_cal_soc_min.len && chip->gen->esr_cal_soc_max.len) {
		u8 smin = clamp_t(u32, chip->esr_cal_soc_thresh[0], 0, FULL_SOC_RAW);
		u8 smax = clamp_t(u32, chip->esr_cal_soc_thresh[1], 0, FULL_SOC_RAW);

		qcom_fg_sram_write(chip, chip->gen->esr_cal_soc_min.word,
				 chip->gen->esr_cal_soc_min.offset, &smin, 1);
		qcom_fg_sram_write(chip, chip->gen->esr_cal_soc_max.word,
				 chip->gen->esr_cal_soc_max.offset, &smax, 1);
	}

	if (chip->has_esr_cal_temp_thresh &&
	 chip->gen->esr_cal_temp_min.len && chip->gen->esr_cal_temp_max.len) {
		u8 tmin = (u8)clamp_t(int, chip->esr_cal_temp_thresh[0],
				 ESR_CAL_TEMP_MIN, ESR_CAL_TEMP_MAX);
		u8 tmax = (u8)clamp_t(int, chip->esr_cal_temp_thresh[1],
				 ESR_CAL_TEMP_MIN, ESR_CAL_TEMP_MAX);

		qcom_fg_sram_write(chip, chip->gen->esr_cal_temp_min.word,
				 chip->gen->esr_cal_temp_min.offset, &tmin, 1);
		qcom_fg_sram_write(chip, chip->gen->esr_cal_temp_max.word,
				 chip->gen->esr_cal_temp_max.offset, &tmax, 1);
	}

	if (chip->use_sw_esr && chip->gen->esr_extract_en.len) {
		u8 en = 1;

		qcom_fg_sram_write(chip, chip->gen->esr_extract_en.word,
				 chip->gen->esr_extract_en.offset, &en, 1);
	}

	if (chip->delta_esr_thr_uohm > 0 && chip->gen->delta_esr_thr.len == 2) {
		u16 raw = clamp_t(u64,
				 div_u64((u64)chip->delta_esr_thr_uohm * 1000ULL,
					 61036), 0, U16_MAX);
		u8 buf[2] = { raw & 0xff, (raw >> 8) & 0xff };

		qcom_fg_sram_write(chip, chip->gen->delta_esr_thr.word,
				 chip->gen->delta_esr_thr.offset, buf, 2);
	}

	/* Program optional ESR timers */
	if (chip->has_esr_timer_dischg)
		qcom_fg_set_esr_timer(chip, chip->esr_timer_dischg[0],
				 chip->esr_timer_dischg[1], false);
	else if (chip->has_esr_timer_dischg_slow)
		qcom_fg_set_esr_timer(chip, chip->esr_timer_dischg_slow[0],
				 chip->esr_timer_dischg_slow[1], false);

	if (chip->has_esr_timer_chg)
		qcom_fg_set_esr_timer(chip, chip->esr_timer_chg[0],
				 chip->esr_timer_chg[1], true);
	else if (chip->has_esr_timer_chg_slow)
		qcom_fg_set_esr_timer(chip, chip->esr_timer_chg_slow[0],
				 chip->esr_timer_chg_slow[1], true);

	/* Program optional Ki coefficients & current thresholds */
	if (chip->ki_coeff_low_chg >= 0)
		qcom_fg_write_ki_coeff(chip, &chip->gen->ki_coeff_low_chg,
				 chip->ki_coeff_low_chg);
	if (chip->ki_coeff_med_chg >= 0)
		qcom_fg_write_ki_coeff(chip, &chip->gen->ki_coeff_med_chg,
				 chip->ki_coeff_med_chg);
	if (chip->ki_coeff_hi_chg > 0)
		qcom_fg_write_ki_coeff(chip, &chip->gen->ki_coeff_hi_chg,
				 chip->ki_coeff_hi_chg);
	if (chip->ki_coeff_cutoff >= 0)
		qcom_fg_write_ki_coeff(chip, &chip->gen->ki_coeff_cutoff,
				 chip->ki_coeff_cutoff);
	qcom_fg_write_ki_curr_thr(chip, &chip->gen->ki_coeff_lo_med_chg_thr,
				 chip->ki_coeff_chg_lo_med_thr_ma);
	qcom_fg_write_ki_curr_thr(chip, &chip->gen->ki_coeff_med_hi_chg_thr,
				 chip->ki_coeff_chg_med_hi_thr_ma);
	qcom_fg_write_ki_curr_thr(chip, &chip->gen->ki_coeff_lo_med_dchg_thr,
				 chip->ki_coeff_dchg_lo_med_thr_ma);
	qcom_fg_write_ki_curr_thr(chip, &chip->gen->ki_coeff_med_hi_dchg_thr,
				 chip->ki_coeff_dchg_med_hi_thr_ma);
	qcom_fg_adjust_ki_coeff(chip);

	/* Optional DT battery profile load + Rconn/Rslow scaling */
	qcom_fg_load_dt_profile(chip, chip->dev->of_node, false);
	qcom_fg_write_gen4_profile_coeffs(chip);
	qcom_fg_rconn_rslow_config(chip);

	if (!qcom_fg_get_temperature(chip, &batt_temp)) {
		qcom_fg_esr_filter_config(chip, batt_temp, true);
		chip->last_batt_temp = batt_temp;
		qcom_fg_slope_limit_config(chip, batt_temp);
		qcom_fg_update_rslow_coeff(chip, batt_temp);
	}
	qcom_fg_handle_cold_temp(chip);
	qcom_fg_cl_init(chip);
	qcom_fg_cycle_count_init(chip);
	{
		int present = 1;

		if (!qcom_fg_get_present(chip, &present))
			chip->battery_missing = !present;
		chip->soc_reporting_ready = !chip->battery_missing;
	}

	return 0;
}

static void qcom_fg_disable_irq_wake_action(void *data)
{
	disable_irq_wake((int)(long)data);
}

static void qcom_fg_clear_active_chip_action(void *data)
{
	struct qcom_fg_chip *chip = data;

	down_write(&qcom_fg_active_lock);
	if (qcom_fg_active_chip == chip)
		qcom_fg_active_chip = NULL;
	up_write(&qcom_fg_active_lock);
}

static void qcom_fg_cancel_works_action(void *data)
{
	struct qcom_fg_chip *chip = data;

	WRITE_ONCE(chip->removing, true);
	cancel_work_sync(&chip->esr_calib_work);
	cancel_delayed_work_sync(&chip->soc_scale_work);
	cancel_delayed_work_sync(&chip->esr_filter_work);
	qcom_fg_stay_awake(chip, "FG_ESR_FLT", false);
	qcom_fg_stay_awake(chip, "FG_ESR_CALIB", false);
	qcom_fg_stay_awake(chip, "FG_CL", false);
	qcom_fg_stay_awake(chip, "FG_SRAM", false);
}

static int qcom_fg_suspend(struct device *dev)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	/*
	 * Prevent suspend-path SRAM writes from calling pm_stay_awake() and
	 * aborting suspend with -EBUSY (matches QTI FG_IMA_NO_WLOCK).
	 */
	WRITE_ONCE(chip->suspending, true);
	qcom_fg_exit_soc_scale(chip);
	chip->esr_calib_resume = cancel_work_sync(&chip->esr_calib_work);
	chip->esr_filter_resume =
		cancel_delayed_work_sync(&chip->esr_filter_work);
	if (chip->gen->gen == QCOM_FG_GEN3 && chip->has_esr_timer_asleep)
		qcom_fg_set_esr_timer(chip, chip->esr_timer_asleep[0],
				 chip->esr_timer_asleep[1], false);
	return 0;
}

static int qcom_fg_resume(struct device *dev)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	if (chip->gen->gen == QCOM_FG_GEN3 && chip->has_esr_timer_asleep) {
		if (chip->has_esr_timer_dischg)
			qcom_fg_set_esr_timer(chip, chip->esr_timer_dischg[0],
					 chip->esr_timer_dischg[1], false);
		else if (chip->has_esr_timer_dischg_slow)
			qcom_fg_set_esr_timer(chip, chip->esr_timer_dischg_slow[0],
					 chip->esr_timer_dischg_slow[1], false);
	}
	WRITE_ONCE(chip->suspending, false);

	if (chip->esr_calib_resume) {
		chip->esr_calib_resume = false;
		if (!READ_ONCE(chip->removing))
			schedule_work(&chip->esr_calib_work);
	}
	if (chip->esr_filter_resume) {
		chip->esr_filter_resume = false;
		if (!READ_ONCE(chip->removing))
			mod_delayed_work(system_percpu_wq,
					 &chip->esr_filter_work, 0);
	}
	return 0;
}

static void qcom_fg_shutdown(struct platform_device *pdev)
{
	struct qcom_fg_chip *chip = platform_get_drvdata(pdev);

	if (!chip)
		return;

	WRITE_ONCE(chip->removing, true);
	qcom_fg_exit_soc_scale(chip);
	cancel_work_sync(&chip->esr_calib_work);
	cancel_delayed_work_sync(&chip->soc_scale_work);
	cancel_delayed_work_sync(&chip->esr_filter_work);
	qcom_fg_stay_awake(chip, "FG_ESR_FLT", false);
	qcom_fg_stay_awake(chip, "FG_ESR_CALIB", false);
	qcom_fg_stay_awake(chip, "FG_CL", false);
	qcom_fg_stay_awake(chip, "FG_SRAM", false);

	if (chip->has_esr_timer_shutdown)
		qcom_fg_set_esr_timer(chip, chip->esr_timer_shutdown[0],
				 chip->esr_timer_shutdown[1], false);
}

static DEFINE_SIMPLE_DEV_PM_OPS(qcom_fg_pm_ops, qcom_fg_suspend, qcom_fg_resume);

static void qcom_fg_unregister_telemetry(void *data)
{
	qcom_smb_register_fg_telemetry(NULL);
}

static int qcom_fg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct power_supply_config psy_cfg = {};
	struct qcom_fg_chip *chip;
	int irq, ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	chip->gen = of_device_get_match_data(dev);
	if (!chip->gen)
		return -ENODEV;

	chip->regmap = dev_get_regmap(dev->parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get parent regmap\n");

	ret = of_property_read_u32_index(np, "reg", 0, &chip->batt_soc_base);
	if (ret)
		return dev_err_probe(dev, ret, "Missing BATT_SOC base address\n");

	if (of_property_read_u32_index(np, "reg", 1, &chip->batt_info_base))
		chip->batt_info_base = chip->batt_soc_base + FG_BATT_INFO_OFFSET;

	if (of_property_read_u32_index(np, "reg", 2, &chip->mem_if_base))
		chip->mem_if_base = chip->batt_soc_base + FG_MEM_IF_OFFSET;

	of_property_read_u32_index(np, "reg", 3, &chip->rradc_base);

	if (of_find_property(np, "nvmem", NULL)) {
		struct nvmem_device *nvmem = devm_nvmem_device_get(dev, "fg_sdam");

		if (IS_ERR(nvmem)) {
			if (PTR_ERR(nvmem) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
		} else {
			chip->fg_nvmem = nvmem;
		}
	}

	mutex_init(&chip->sram_lock);
	mutex_init(&chip->restart_lock);
	mutex_init(&chip->charge_full_lock);
	mutex_init(&chip->esr_calib_lock);
	mutex_init(&chip->soc_scale_lock);
	mutex_init(&chip->qnovo_esr_ctrl_lock);
	mutex_init(&chip->cl.lock);
	mutex_init(&chip->cc.lock);
	mutex_init(&chip->ttf.lock);
	init_completion(&chip->soc_ready);
	init_completion(&chip->mem_attn);
	INIT_WORK(&chip->esr_calib_work, qcom_fg_esr_calib_work);
	INIT_DELAYED_WORK(&chip->soc_scale_work, qcom_fg_soc_scale_work);
	INIT_DELAYED_WORK(&chip->esr_filter_work, qcom_fg_esr_filter_work);

	chip->charge_status = POWER_SUPPLY_STATUS_UNKNOWN;
	chip->jeita_hyst_degc = -1;
	chip->batt_temp_delta_k = -1;
	chip->batt_temp_hot_degc = -EINVAL;
	chip->batt_temp_cold_degc = -EINVAL;
	chip->batt_temp_hyst_degc = -1;
	chip->rsense_sel = -1;
	chip->ki_coeff_full_soc_dischg = -1;
	chip->ki_coeff_low_chg = -1;
	chip->ki_coeff_med_chg = -1;
	chip->ki_coeff_cutoff = -1;
	chip->ki_coeff_chg_lo_med_thr_ma = -1;
	chip->ki_coeff_chg_med_hi_thr_ma = -1;
	chip->ki_coeff_dchg_lo_med_thr_ma = -1;
	chip->ki_coeff_dchg_med_hi_thr_ma = -1;
	chip->active_ki_low = -1;
	chip->active_ki_med = -1;
	chip->active_ki_hi = -1;
	chip->active_ki_full_soc = -1;
	chip->slope_limit_sts = SLOPE_LIMIT_NONE;
	chip->esr_pulse_en = true;
	chip->esr_flt_switch_temp = DEFAULT_ESR_FLT_TEMP_DECIDEGC;
	chip->esr_flt_rt_switch_temp = DEFAULT_ESR_FLT_RT_DECIDEGC;
	chip->esr_tight_filter_upct = DEFAULT_ESR_TIGHT_FLT_UPCT;
	chip->esr_broad_filter_upct = DEFAULT_ESR_BROAD_FLT_UPCT;
	chip->esr_tight_lt_filter_upct = DEFAULT_ESR_TIGHT_LT_FLT_UPCT;
	chip->esr_broad_lt_filter_upct = DEFAULT_ESR_BROAD_LT_FLT_UPCT;
	chip->esr_tight_rt_filter_upct = DEFAULT_ESR_TIGHT_RT_FLT_UPCT;
	chip->esr_broad_rt_filter_upct = DEFAULT_ESR_BROAD_RT_FLT_UPCT;
	chip->force_calib_level = -1;
	chip->bmd_en_delay_ms = DEFAULT_BMD_EN_DELAY_MS;
	chip->sync_sleep_thr_ma = -1;
	chip->therm_ctr_offset = -1;
	chip->batt_age_level = -1;

	/* Capacity learning defaults */
	chip->cl.max_start_soc = DEFAULT_CL_START_SOC;
	chip->cl.min_temp = DEFAULT_CL_MIN_TEMP_DECIDEGC;
	chip->cl.max_temp = DEFAULT_CL_MAX_TEMP_DECIDEGC;
	chip->cl.max_cap_inc = DEFAULT_CL_MAX_INC_DECIPERC;
	chip->cl.max_cap_dec = DEFAULT_CL_MAX_DEC_DECIPERC;
	chip->cl.min_delta_batt_soc = DEFAULT_CL_MIN_DELTA_BATT_SOC;

	if (!of_property_read_u32_array(np, "qcom,fg-jeita-thresholds",
					(u32 *)chip->jeita_thresholds, 4))
		chip->has_jeita_dt = true;

	if (!of_property_read_u8_array(np, "qcom,battery-thermal-coefficients",
				 chip->therm_coeff, 3))
		chip->has_therm_coeff = true;

	of_property_read_u32(np, "qcom,fg-cutoff-voltage", &chip->cutoff_volt_mv);
	of_property_read_u32(np, "qcom,fg-cutoff-voltage-mv", &chip->cutoff_volt_mv);
	of_property_read_u32(np, "qcom,fg-cutoff-lt-voltage-mv",
			 &chip->cutoff_lt_volt_mv);
	of_property_read_u32(np, "qcom,fg-empty-voltage", &chip->empty_volt_mv);
	of_property_read_u32(np, "qcom,fg-empty-voltage-mv", &chip->empty_volt_mv);
	of_property_read_u32(np, "qcom,fg-float-voltage", &chip->float_volt_mv);
	of_property_read_u32(np, "qcom,fg-float-voltage-mv", &chip->float_volt_mv);
	of_property_read_u32(np, "qcom,fg-timebase-us", &chip->timebase_us);
	of_property_read_u32(np, "qcom,fg-vbatt-low-thr", &chip->vbatt_low_mv);
	of_property_read_u32(np, "qcom,fg-vbatt-low-mv", &chip->vbatt_low_mv);
	of_property_read_u32(np, "qcom,fg-chg-term-current", &chip->chg_term_curr_ma);
	of_property_read_u32(np, "qcom,fg-chg-term-current-ma", &chip->chg_term_curr_ma);
	of_property_read_u32(np, "qcom,fg-chg-term-base-current",
			 &chip->chg_term_base_curr_ma);
	of_property_read_s32(np, "qcom,fg-sys-term-current", &chip->sys_term_curr_ma);
	of_property_read_u32(np, "qcom,fg-cutoff-current", &chip->cutoff_curr_ma);
	of_property_read_u32(np, "qcom,fg-recharge-soc-thr", &chip->recharge_soc_thr);
	of_property_read_u32(np, "qcom,fg-recharge-voltage", &chip->recharge_volt_mv);
	of_property_read_u32(np, "qcom,fg-recharge-voltage-mv", &chip->recharge_volt_mv);
	chip->auto_recharge_soc = of_property_read_bool(np, "qcom,fg-auto-recharge-soc");
	of_property_read_u32(np, "qcom,fg-sync-sleep-threshold-ma",
			 &chip->sync_sleep_thr_ma);
	chip->linearize_soc = of_property_read_bool(np, "qcom,linearize-soc");
	chip->rapid_soc_dec_en = of_property_read_bool(np, "qcom,rapid-soc-dec-en");
	chip->soc_scale_mode_en = of_property_read_bool(np, "qcom,soc-scale-mode-en");
	chip->five_pin_battery = of_property_read_bool(np, "qcom,five-pin-battery");
	of_property_read_u32(np, "qcom,fg-delta-soc-thr", &chip->delta_soc_thr);
	if (chip->delta_soc_thr) {
		u32 max_thr = (chip->gen->gen == QCOM_FG_GEN4) ? 124 : 99;

		if (chip->delta_soc_thr > max_thr) {
			dev_err(dev, "Invalid qcom,fg-delta-soc-thr=%u for %s (max %u)\n",
				chip->delta_soc_thr, chip->gen->name,
				max_thr);
			return -EINVAL;
		}
	}
	of_property_read_u32(np, "qcom,fg-jeita-hyst-temp", &chip->jeita_hyst_degc);
	of_property_read_u32(np, "qcom,fg-batt-temp-delta", &chip->batt_temp_delta_k);
	of_property_read_u32(np, "qcom,fg-rsense-sel", &chip->rsense_sel);
	{
		u32 rconn_mohms = 0;

		if (!of_property_read_u32(np, "qcom,fg-rconn-uohms",
					 &chip->rconn_uohm)) {
			/* Gen4 native uOhm property */
		} else if (!of_property_read_u32(np, "qcom,fg-rconn-mohms",
						 &rconn_mohms)) {
			chip->rconn_uohm = rconn_mohms * 1000;
		}
	}
	of_property_read_s32(np, "qcom,fg-cold-temp-threshold",
			 &chip->cold_temp_thr_decidegc);
	of_property_read_u32(np, "qcom,fg-esr-clamp-mohms",
			 &chip->esr_clamp_mohms);
	of_property_read_u32(np, "qcom,fg-esr-meas-curr-ma",
			 &chip->esr_meas_curr_ma);
	of_property_read_u32(np, "qcom,fg-esr-pulse-thresh-ma",
			 &chip->esr_pulse_thresh_ma);
	of_property_read_s32(np, "qcom,fg-esr-filter-switch-temp",
			 &chip->esr_flt_switch_temp);
	of_property_read_s32(np, "qcom,fg-esr-rt-filter-switch-temp",
			 &chip->esr_flt_rt_switch_temp);
	of_property_read_u32(np, "qcom,fg-esr-tight-flt-upct",
			 &chip->esr_tight_filter_upct);
	of_property_read_u32(np, "qcom,fg-esr-tight-filter-micro-pct",
			 &chip->esr_tight_filter_upct);
	of_property_read_u32(np, "qcom,fg-esr-broad-flt-upct",
			 &chip->esr_broad_filter_upct);
	of_property_read_u32(np, "qcom,fg-esr-broad-filter-micro-pct",
			 &chip->esr_broad_filter_upct);
	of_property_read_u32(np, "qcom,fg-esr-tight-lt-filter-micro-pct",
			 &chip->esr_tight_lt_filter_upct);
	of_property_read_u32(np, "qcom,fg-esr-broad-lt-filter-micro-pct",
			 &chip->esr_broad_lt_filter_upct);
	of_property_read_u32(np, "qcom,fg-esr-tight-rt-filter-micro-pct",
			 &chip->esr_tight_rt_filter_upct);
	of_property_read_u32(np, "qcom,fg-esr-broad-rt-filter-micro-pct",
			 &chip->esr_broad_rt_filter_upct);
	of_property_read_u32(np, "qcom,fg-esr-filter-factor",
			 &chip->esr_filter_factor);
	of_property_read_u32(np, "qcom,fg-delta-esr-thr",
			 &chip->delta_esr_thr_uohm);
	of_property_read_u32(np, "qcom,fg-delta-esr-disable-count",
			 &chip->delta_esr_disable_count);
	chip->use_sw_esr = of_property_read_bool(np, "qcom,fg-use-sw-esr");
	chip->disable_esr_pull_dn = of_property_read_bool(np, "qcom,fg-disable-esr-pull-dn");
	chip->esr_calib_dischg = of_property_read_bool(np, "qcom,fg-esr-calib-dischg");
	if (!of_property_read_u32_array(np, "qcom,fg-esr-timer-awake",
					(u32 *)chip->esr_timer_dischg, 2))
		chip->has_esr_timer_dischg = true;
	if (!of_property_read_u32_array(np, "qcom,fg-esr-timer-charging",
					(u32 *)chip->esr_timer_chg, 2))
		chip->has_esr_timer_chg = true;
	if (!of_property_read_u32_array(np, "qcom,fg-esr-timer-asleep",
					(u32 *)chip->esr_timer_asleep, 2))
		chip->has_esr_timer_asleep = true;
	if (!of_property_read_u32_array(np, "qcom,fg-esr-timer-shutdown",
					(u32 *)chip->esr_timer_shutdown, 2))
		chip->has_esr_timer_shutdown = true;
	if (!of_property_read_u32_array(np, "qcom,fg-esr-timer-chg-fast",
					(u32 *)chip->esr_timer_chg_fast, 2))
		chip->has_esr_timer_chg_fast = true;
	if (!of_property_read_u32_array(np, "qcom,fg-esr-timer-chg-slow",
					(u32 *)chip->esr_timer_chg_slow, 2))
		chip->has_esr_timer_chg_slow = true;
	if (!of_property_read_u32_array(np, "qcom,fg-esr-timer-dischg-fast",
					(u32 *)chip->esr_timer_dischg_fast, 2))
		chip->has_esr_timer_dischg_fast = true;
	if (!of_property_read_u32_array(np, "qcom,fg-esr-timer-dischg-slow",
					(u32 *)chip->esr_timer_dischg_slow, 2))
		chip->has_esr_timer_dischg_slow = true;
	if (!of_property_read_u32_array(np, "qcom,fg-esr-cal-soc-thresh",
					chip->esr_cal_soc_thresh, ESR_CAL_LEVELS))
		chip->has_esr_cal_soc_thresh = true;
	if (!of_property_read_u32_array(np, "qcom,fg-esr-cal-temp-thresh",
					(u32 *)chip->esr_cal_temp_thresh, ESR_CAL_LEVELS))
		chip->has_esr_cal_temp_thresh = true;

	/* Optional top-level Gen4 profile / thermistor / Rslow / age-level fallbacks */
	if (!of_property_read_u32_array(np, "qcom,therm-coefficients",
					chip->gen4_therm_coeffs,
					GEN4_BATT_THERM_NUM_COEFFS))
		chip->has_gen4_therm_coeffs = true;
	of_property_read_u32(np, "qcom,therm-center-offset",
			 &chip->therm_ctr_offset);
	if (!of_property_read_u32_array(np, "qcom,rslow-normal-coeffs",
					chip->rslow_normal_coeffs,
					RSLOW_NUM_COEFFS) &&
	 !of_property_read_u32_array(np, "qcom,rslow-low-coeffs",
					chip->rslow_low_coeffs,
					RSLOW_NUM_COEFFS))
		chip->has_rslow_coeffs = true;
	of_property_read_u32(np, "qcom,batt-age-level", &chip->batt_age_level);
	if (!of_property_read_u32_array(np, "qcom,soh-range",
					chip->soh_range, 2))
		chip->has_soh_range = true;

	/* Gen4 temp, thermistor, SOC scaling, calib, and BMD delay */
	of_property_read_s32(np, "qcom,fg-batt-temp-hot",
			 &chip->batt_temp_hot_degc);
	of_property_read_s32(np, "qcom,fg-batt-temp-cold",
			 &chip->batt_temp_cold_degc);
	of_property_read_u32(np, "qcom,fg-batt-temp-hyst",
			 &chip->batt_temp_hyst_degc);
	of_property_read_u32(np, "qcom,fg-batt-therm-freq",
			 &chip->batt_therm_freq);
	of_property_read_u32(np, "qcom,therm-pull-up",
			 &chip->therm_pull_up_kohms);
	of_property_read_u32(np, "qcom,batt-id-pullup-kohms",
			 &chip->batt_id_pullup_kohms);
	of_property_read_u32(np, "qcom,fg-sys-min-voltage",
			 &chip->sys_min_volt_mv);
	chip->soc_hi_res = of_property_read_bool(np, "qcom,soc-hi-res");
	of_property_read_u32(np, "qcom,soc-scale-vbatt-mv",
			 &chip->soc_scale_vbatt_mv);
	of_property_read_u32(np, "qcom,soc-scale-time-ms",
			 &chip->soc_scale_time_ms);
	{
		u32 calib = 0;

		if (!of_property_read_u32(np, "qcom,force-calib-level", &calib) &&
		 calib <= 0x83)
			chip->force_calib_level = calib;
	}
	of_property_read_u32(np, "qcom,fg-bmd-en-delay-ms",
			 &chip->bmd_en_delay_ms);

	/* Full Ki & Slope Limit DT properties */
	if ((!of_property_read_u32_array(np, "qcom,ki-coeff-soc",
					 (u32 *)chip->ki_coeff_soc,
					 KI_COEFF_SOC_LEVELS) ||
	 !of_property_read_u32_array(np, "qcom,ki-coeff-soc-dischg",
					 (u32 *)chip->ki_coeff_soc,
					 KI_COEFF_SOC_LEVELS)) &&
	 !of_property_read_u32_array(np, "qcom,ki-coeff-low-dischg",
					(u32 *)chip->ki_coeff_low_dischg,
					KI_COEFF_SOC_LEVELS) &&
	 !of_property_read_u32_array(np, "qcom,ki-coeff-med-dischg",
					(u32 *)chip->ki_coeff_med_dischg,
					KI_COEFF_SOC_LEVELS) &&
	 !of_property_read_u32_array(np, "qcom,ki-coeff-hi-dischg",
					(u32 *)chip->ki_coeff_hi_dischg,
					KI_COEFF_SOC_LEVELS))
		chip->ki_coeff_dischg_en = true;
	of_property_read_u32(np, "qcom,ki-coeff-full-soc-dischg",
			 &chip->ki_coeff_full_soc_dischg);
	of_property_read_u32(np, "qcom,ki-coeff-full-dischg",
			 &chip->ki_coeff_full_soc_dischg);
	of_property_read_u32(np, "qcom,ki-coeff-low-chg",
			 &chip->ki_coeff_low_chg);
	of_property_read_u32(np, "qcom,ki-coeff-med-chg",
			 &chip->ki_coeff_med_chg);
	of_property_read_u32(np, "qcom,ki-coeff-hi-chg",
			 &chip->ki_coeff_hi_chg);
	of_property_read_u32(np, "qcom,ki-coeff-cutoff",
			 &chip->ki_coeff_cutoff);
	of_property_read_u32(np, "qcom,ki-coeff-chg-low-med-thresh-ma",
			 &chip->ki_coeff_chg_lo_med_thr_ma);
	of_property_read_u32(np, "qcom,ki-coeff-chg-med-hi-thresh-ma",
			 &chip->ki_coeff_chg_med_hi_thr_ma);
	of_property_read_u32(np, "qcom,ki-coeff-dischg-low-med-thresh-ma",
			 &chip->ki_coeff_dchg_lo_med_thr_ma);
	of_property_read_u32(np, "qcom,ki-coeff-dischg-med-hi-thresh-ma",
			 &chip->ki_coeff_dchg_med_hi_thr_ma);

	of_property_read_s32(np, "qcom,slope-limit-temp-threshold",
			 &chip->slope_limit_temp_thr);
	if (!of_property_read_u32_array(np, "qcom,slope-limit-coeffs",
					chip->slope_limit_coeffs,
					SLOPE_LIMIT_NUM_COEFFS))
		chip->slope_limit_en = true;

	/* Autonomous capacity learning DT properties */
	of_property_read_u32(np, "qcom,cl-start-capacity",
			 &chip->cl.max_start_soc);
	of_property_read_s32(np, "qcom,cl-min-temp", &chip->cl.min_temp);
	of_property_read_s32(np, "qcom,cl-max-temp", &chip->cl.max_temp);
	of_property_read_u32(np, "qcom,cl-max-increment",
			 &chip->cl.max_cap_inc);
	of_property_read_u32(np, "qcom,cl-max-decrement",
			 &chip->cl.max_cap_dec);
	of_property_read_u32(np, "qcom,cl-min-limit", &chip->cl.min_cap_limit);
	of_property_read_u32(np, "qcom,cl-max-limit", &chip->cl.max_cap_limit);
	of_property_read_u32(np, "qcom,cl-min-delta-batt-soc",
			 &chip->cl.min_delta_batt_soc);
	of_property_read_s32(np, "qcom,cl-skew", &chip->cl.skew_decipct);
	chip->cl.cl_wt_enable = of_property_read_bool(np, "qcom,cl-wt-enable");
	of_property_read_u32(np, "qcom,cl-ibat-flt-thresh-ma",
			 &chip->cl.ibat_flt_thr_ma);

	chip->force_load_profile = of_property_read_bool(np,
							 "qcom,fg-force-load-profile");
	chip->hold_soc_while_full = of_property_read_bool(np,
							 "qcom,hold-soc-while-full");
	chip->cycle_counter_en = of_property_read_bool(np, "qcom,cycle-counter-en");

	device_init_wakeup(dev, true);
	ret = devm_qcom_voter_init(dev, &chip->awake_voter, "FG_WS",
				 QCOM_VOTE_OR, qcom_fg_awake_vote_cb, chip);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register FG_WS voter\n");

	ret = qcom_fg_hw_init(chip);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize FG hardware\n");

	platform_set_drvdata(pdev, chip);

	psy_cfg.drv_data = chip;
	psy_cfg.fwnode = dev_fwnode(dev);

	chip->batt_psy = devm_power_supply_register(dev, &qcom_fg_psy_desc, &psy_cfg);
	if (IS_ERR(chip->batt_psy))
		return dev_err_probe(dev, PTR_ERR(chip->batt_psy),
				 "Failed to register battery power supply\n");

	/*
	 * Register work cancellation AFTER batt_psy and BEFORE IRQs so LIFO
	 * teardown frees IRQs first, cancels all works while batt_psy is still
	 * alive, and only then unregisters batt_psy.
 */
	ret = devm_add_action_or_reset(dev, qcom_fg_cancel_works_action, chip);
	if (ret)
		return ret;

	down_write(&qcom_fg_active_lock);
	qcom_fg_active_chip = chip;
	up_write(&qcom_fg_active_lock);

	ret = devm_add_action_or_reset(dev, qcom_fg_clear_active_chip_action,
				 chip);
	if (ret)
		return ret;

	ret = power_supply_get_battery_info(chip->batt_psy, &chip->batt_info);
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "Failed to parse monitored-battery\n");

	if (chip->float_volt_mv <= 0 && chip->batt_info &&
	 chip->batt_info->constant_charge_voltage_max_uv > 0) {
		chip->float_volt_mv =
			chip->batt_info->constant_charge_voltage_max_uv / 1000;
		qcom_fg_set_float_volt(chip, chip->float_volt_mv);
	}

	if (chip->cl.learned_cap_uah <= 0 || chip->cl.nom_cap_uah <= 0)
		qcom_fg_cl_init(chip);

	static const struct {
		const char *name;
		bool wakeable_gen3;
		bool wakeable_gen4;
	} opt_irqs[] = {
		{ "soc-delta", true, true },
		{ "msoc-delta", true, true },
		{ "msoc-empty", true, true },
		{ "msoc-full", false, false },
		{ "msoc-high", true, true },
		{ "msoc-low", true, true },
		{ "soc-ready", true, true },
		{ "vbatt-low", true, true },
		/*
		 * Gen3: non-wakeable in 5.15 (qpnp-fg-gen3.c:4585).
		 * Gen4: 5.15 disables esr-delta IRQ+wake via DELTA_ESR_IRQ_VOTER
		 * outside fast calibration (qpnp-fg-gen4.c:4524); keep non-wakeable
		 * so idle sleep is never woken by ESR delta interrupts.
		 */
		{ "esr-delta", false, false },
		{ "batt-id", false, false },
		{ "batt-missing", true, true },
		{ "batt-temp-delta", true, true },
		{ "batt-temp-cold", false, true },
		{ "batt-temp-hot", false, true },
		/*
		 * This driver keeps Gen3 on the IMA path; Gen4 DMA grant only
		 * fires on an explicit CPU DMA request.
		 */
		{ "dma-grant", false, true },
		{ "dma-xcp", false, true },
		{ "ima-rdy", false, false },
		{ "mem-xcp", false, false },
		{ "ima-xcp", false, true },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(opt_irqs); i++) {
		irq_handler_t thread_fn = qcom_fg_irq_handler;
		bool wakeable = (chip->gen->gen == QCOM_FG_GEN4) ?
				opt_irqs[i].wakeable_gen4 :
				opt_irqs[i].wakeable_gen3;

		irq = platform_get_irq_byname_optional(pdev, opt_irqs[i].name);
		if (irq == -ENXIO)
			continue;
		if (irq < 0)
			return dev_err_probe(dev, irq, "Failed to get %s irq\n",
					 opt_irqs[i].name);
		if (!strcmp(opt_irqs[i].name, "soc-ready")) {
			thread_fn = qcom_fg_soc_ready_irq_handler;
			chip->has_soc_ready_irq = true;
		} else if (!strcmp(opt_irqs[i].name, "dma-grant") ||
			 !strcmp(opt_irqs[i].name, "ima-rdy")) {
			thread_fn = qcom_fg_noop_irq_handler;
		} else if (!strcmp(opt_irqs[i].name, "dma-xcp") ||
			 !strcmp(opt_irqs[i].name, "mem-xcp") ||
			 !strcmp(opt_irqs[i].name, "ima-xcp")) {
			thread_fn = qcom_fg_mem_xcp_irq_handler;
		} else if (!strcmp(opt_irqs[i].name, "msoc-empty")) {
			thread_fn = qcom_fg_msoc_empty_irq_handler;
		} else if (!strcmp(opt_irqs[i].name, "batt-missing")) {
			thread_fn = qcom_fg_batt_missing_irq_handler;
		} else if (!strcmp(opt_irqs[i].name, "esr-delta")) {
			thread_fn = qcom_fg_esr_delta_irq_handler;
		} else if (!strcmp(opt_irqs[i].name, "batt-id")) {
			thread_fn = qcom_fg_batt_id_irq_handler;
		} else if (!strcmp(opt_irqs[i].name, "vbatt-low")) {
			thread_fn = qcom_fg_vbatt_low_irq_handler;
		} else if (!strcmp(opt_irqs[i].name, "batt-temp-delta")) {
			thread_fn = qcom_fg_delta_batt_temp_irq;
		}
		ret = devm_request_threaded_irq(dev, irq, NULL,
						thread_fn,
						IRQF_ONESHOT, opt_irqs[i].name,
						chip);
		if (ret)
			return dev_err_probe(dev, ret,
					 "Failed to request %s irq\n",
					 opt_irqs[i].name);

		if (wakeable && !enable_irq_wake(irq)) {
			ret = devm_add_action_or_reset(dev,
						 qcom_fg_disable_irq_wake_action,
						 (void *)(long)irq);
			if (ret)
				return ret;
		}
	}

	qcom_smb_register_fg_telemetry(qcom_fg_get_telemetry);
	ret = devm_add_action_or_reset(dev, qcom_fg_unregister_telemetry, NULL);
	if (ret)
		return ret;

	/* Sync initial charging status if supplier already probed */
	qcom_fg_sync_charge_status(chip);

	dev_info(dev, "Initialized %s (gen%d, soc=0x%x info=0x%x mem=0x%x)\n",
		 chip->gen->name, chip->gen->gen,
		 chip->batt_soc_base, chip->batt_info_base, chip->mem_if_base);

	return 0;
}

static const struct of_device_id qcom_fg_match_table[] = {
	{ .compatible = "qcom,pmi8998-v1-fg-gen3", .data = &qcom_fg_gen3_v1_data },
	{ .compatible = "qcom,pmi8998-v2-fg-gen3", .data = &qcom_fg_gen3_v2_data },
	{ .compatible = "qcom,pmi8998-fg-gen3", .data = &qcom_fg_gen3_v2_data },
	{ .compatible = "qcom,pm660-fg-gen3", .data = &qcom_fg_gen3_v2_data },
	{ .compatible = "qcom,pm8150b-v1-fg-gen4", .data = &qcom_fg_gen4_v1_data },
	{ .compatible = "qcom,pm8150b-v2-fg-gen4", .data = &qcom_fg_gen4_v2_data },
	{ .compatible = "qcom,pm8150b-fg-gen4", .data = &qcom_fg_gen4_v2_data },
	{ .compatible = "qcom,pm7250b-fg-gen4", .data = &qcom_fg_gen4_v2_data },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_fg_match_table);

static struct platform_driver qcom_fg_driver = {
	.probe = qcom_fg_probe,
	.shutdown = qcom_fg_shutdown,
	.driver = {
		.name = "qcom-fg-common",
		.of_match_table = qcom_fg_match_table,
		.dev_groups = qcom_fg_sysfs_groups,
		.pm = pm_sleep_ptr(&qcom_fg_pm_ops),
	},
};
module_platform_driver(qcom_fg_driver);

MODULE_AUTHOR("Aman <duckyduckg65@gmail.com>");
MODULE_DESCRIPTION("Qualcomm PMIC Unified Fuel Gauge Gen3/Gen4 Driver");
MODULE_LICENSE("GPL");
