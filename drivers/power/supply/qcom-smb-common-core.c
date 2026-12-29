// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qualcomm PMIC unified SMB Gen2 (PMI8998, PM660) and SMB Gen5 (PM8150B,
 * PM7250B, PM6150, PMI632) Switch-Mode Battery Charger driver for mainline
 * Linux.
 *
 * Unified Qualcomm PMIC Gen2/Gen5 Switch-Mode Battery Charger driver
 * with OTG VBUS regulator, HVDCP/APSD, and thermal/JEITA control.
 *
 * Rewritten for mainline standards:
 * - Reuses upstream TCPM / qcom_pmic_typec for USB Type-C & USB-PD (does not
 * touch Type-C CC/PD PHY registers or claim shared Type-C IRQs).
 * - Uses power_supply external_power_changed to accept negotiated USB-PD
 * voltage/current from tcpm-source-psy.
 * - Uses qcom-jeita-common for voter arbitration, step-charging, SW JEITA,
 * and thermal mitigation with standard power_supply and sysfs interfaces.
 * - Exposes non-standard diagnostics and controls via sysfs attributes.
 */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/workqueue.h>

#include "qcom-fg-common.h"
#include "qcom-jeita-common.h"
#include "qcom-smb-common.h"

static const struct qcom_smb_gen_data qcom_smb2_pmi8998_data = {
	.name = "qcom-smb2-pmi8998",
	.gen = QCOM_SMB_GEN2,
	.wa_flags = SMB_WA_OTG_HALT_1_8 | SMB_WA_BOOST_BACK,
	.fcc = { "fcc", SMB_FAST_CHARGE_CURRENT_CFG, 0, 4500000, 25000 },
	.fv = { "fv", SMB_FLOAT_VOLTAGE_CFG, 3487500, 4920000, 7500 },
	.usb_icl = { "usb_icl", SMB_USBIN_CURRENT_LIMIT_CFG, 0, 4800000, 25000 },
	.dc_icl = { "dc_icl", SMB_DCIN_CURRENT_LIMIT_CFG, 0, 6000000, 25000 },
	.icl_stat = { "icl_stat", SMB_ICL_STATUS_GEN2, 0, 4800000, 25000 },
	.otg_cl = { "otg_cl", SMB_OTG_CURRENT_LIMIT_CFG, 250000, 2000000, 250000 },
	.power_path_reg = SMB_POWER_PATH_STATUS_GEN2,
	.aicl_status_reg = SMB_AICL_STATUS_GEN2,
	.otg_status_reg = SMB_OTG_STATUS_GEN2,
	.otg_cmd_reg = SMB_CMD_OTG,
	.otg_cfg_reg = SMB_OTG_CFG,
	.otg_eng_cfg_reg = SMB_OTG_ENG_OTG_CFG_GEN2,
	.freq_reg = SMB_CFG_BUCKBOOST_FREQ_GEN2,
	.freq_min_khz = 600,
	.freq_max_khz = 2000,
	.typec_vbus_reg = SMB_TYPE_C_STATUS_4_GEN2,
	.typec_vbus_mask = SMB_TYPEC_VBUS_STATUS_BIT,
	.hvdcp_adapter_allow = SMB_ADAPTER_ALLOW_5V_9V_12V_GEN2,
	.qc_pulse_cnt_reg = SMB_QC_PULSE_CNT_STATUS_PMI8998,
	.qc_pulse_cnt_16bit = false,
	.has_precharge_reg = true,
};

static const struct qcom_smb_gen_data qcom_smb2_pm660_data = {
	.name = "qcom-smb2-pm660",
	.gen = QCOM_SMB_GEN2,
	.wa_flags = SMB_WA_OTG_SOFTSTART | SMB_WA_OTG_HALT_1_8 |
		 SMB_WA_BOOST_BACK | SMB_WA_OV_IRQ,
	.fcc = { "fcc", SMB_FAST_CHARGE_CURRENT_CFG, 0, 4500000, 25000 },
	.fv = { "fv", SMB_FLOAT_VOLTAGE_CFG, 3487500, 4920000, 7500 },
	.usb_icl = { "usb_icl", SMB_USBIN_CURRENT_LIMIT_CFG, 0, 4800000, 25000 },
	.dc_icl = { "dc_icl", SMB_DCIN_CURRENT_LIMIT_CFG, 0, 6000000, 25000 },
	.icl_stat = { "icl_stat", SMB_ICL_STATUS_GEN2, 0, 4800000, 25000 },
	.otg_cl = { "otg_cl", SMB_OTG_CURRENT_LIMIT_CFG, 250000, 2000000, 250000 },
	.power_path_reg = SMB_POWER_PATH_STATUS_GEN2,
	.aicl_status_reg = SMB_AICL_STATUS_GEN2,
	.otg_status_reg = SMB_OTG_STATUS_GEN2,
	.otg_cmd_reg = SMB_CMD_OTG,
	.otg_cfg_reg = SMB_OTG_CFG,
	.otg_eng_cfg_reg = SMB_OTG_ENG_OTG_CFG_GEN2,
	.freq_reg = SMB_FREQ_CLK_DIV_GEN2,
	.freq_min_khz = 600,
	.freq_max_khz = 1600,
	.typec_vbus_reg = SMB_TYPE_C_STATUS_4_GEN2,
	.typec_vbus_mask = SMB_TYPEC_VBUS_STATUS_BIT,
	.hvdcp_adapter_allow = SMB_ADAPTER_ALLOW_5V_TO_9V_GEN2,
	.qc_pulse_cnt_reg = SMB_QC_PULSE_CNT_STATUS_1_PM660,
	.qc_pulse_cnt_16bit = true,
	.has_precharge_reg = true,
};

static const struct qcom_smb_gen_data qcom_smb5_pm8150b_data = {
	.name = "qcom-smb5-pm8150b",
	.gen = QCOM_SMB_GEN5,
	.wa_flags = SMB_WA_CHG_TERMINATION | SMB_WA_DCDC_HPWR_3P6V,
	.fcc = { "fcc", SMB_FAST_CHARGE_CURRENT_CFG, 0, 8000000, 50000 },
	.fv = { "fv", SMB_FLOAT_VOLTAGE_CFG, 3600000, 4790000, 10000 },
	.usb_icl = { "usb_icl", SMB_USBIN_CURRENT_LIMIT_CFG, 0, 5000000, 50000 },
	.dc_icl = { "dc_icl", SMB_DCDC_CFG_REF_MAX_PSNS_GEN5, 0, 1500000, 50000 },
	.icl_max_stat = { "icl_max_stat", SMB_DCDC_ICL_MAX_STATUS_GEN5, 0, 5000000, 50000 },
	.icl_stat = { "icl_stat", SMB_DCDC_AICL_ICL_STATUS_GEN5, 0, 5000000, 50000 },
	.otg_cl = { "otg_cl", SMB_OTG_CURRENT_LIMIT_CFG, 500000, 3000000, 500000 },
	.power_path_reg = SMB_DCDC_POWER_PATH_GEN5,
	.aicl_status_reg = SMB_DCDC_AICL_STATUS_GEN5,
	.otg_cmd_reg = SMB_CMD_OTG,
	.otg_cfg_reg = SMB_OTG_CFG,
	.freq_reg = SMB_DCDC_FSW_SEL_GEN5,
	.freq_min_khz = 600,
	.freq_max_khz = 1200,
	.iterm_limit_ma = SMB_ITERM_LIMIT_PM8150B_MA,
	.aicl_cont_max_mv = 11800,
	.has_pm8150b_adc_term_cfg = true,
	.has_precharge_reg = false,
};

static const struct qcom_smb_gen_data qcom_smb5_pm6150_data = {
	.name = "qcom-smb5-pm6150",
	.gen = QCOM_SMB_GEN5,
	.wa_flags = SMB_WA_CHG_TERMINATION | SMB_WA_DCDC_HPWR_3P6V |
		 SMB_WA_SW_THERM_REG,
	.fcc = { "fcc", SMB_FAST_CHARGE_CURRENT_CFG, 0, 3000000, 50000 },
	.fv = { "fv", SMB_FLOAT_VOLTAGE_CFG, 3600000, 4790000, 10000 },
	.usb_icl = { "usb_icl", SMB_USBIN_CURRENT_LIMIT_CFG, 0, 5000000, 50000 },
	.dc_icl = { "dc_icl", SMB_DCDC_CFG_REF_MAX_PSNS_GEN5, 0, 1500000, 50000 },
	.icl_max_stat = { "icl_max_stat", SMB_DCDC_ICL_MAX_STATUS_GEN5, 0, 5000000, 50000 },
	.icl_stat = { "icl_stat", SMB_DCDC_AICL_ICL_STATUS_GEN5, 0, 5000000, 50000 },
	.otg_cl = { "otg_cl", SMB_OTG_CURRENT_LIMIT_CFG, 500000, 3000000, 500000 },
	.power_path_reg = SMB_DCDC_POWER_PATH_GEN5,
	.aicl_status_reg = SMB_DCDC_AICL_STATUS_GEN5,
	.otg_cmd_reg = SMB_CMD_OTG,
	.otg_cfg_reg = SMB_OTG_CFG,
	.freq_reg = SMB_DCDC_FSW_SEL_GEN5,
	.freq_min_khz = 600,
	.freq_max_khz = 1200,
	.iterm_limit_ma = SMB_ITERM_LIMIT_PM8150B_MA,
	.aicl_cont_max_mv = 11800,
	.has_precharge_reg = false,
};

static const struct qcom_smb_gen_data qcom_smb5_pmi632_data = {
	.name = "qcom-smb5-pmi632",
	.gen = QCOM_SMB_GEN5,
	.wa_flags = SMB_WA_CHG_TERMINATION | SMB_WA_DCDC_HPWR_3P6V |
		 SMB_WA_WEAK_ADAPTER | SMB_WA_USBIN_OV_DBC,
	.fcc = { "fcc", SMB_FAST_CHARGE_CURRENT_CFG, 0, 3000000, 50000 },
	.fv = { "fv", SMB_FLOAT_VOLTAGE_CFG, 3600000, 4800000, 10000 },
	.usb_icl = { "usb_icl", SMB_USBIN_CURRENT_LIMIT_CFG, 0, 3000000, 50000 },
	.dc_icl = { "dc_icl", SMB_DCIN_CURRENT_LIMIT_CFG, 0, 1500000, 50000 },
	.icl_max_stat = { "icl_max_stat", SMB_DCDC_ICL_MAX_STATUS_GEN5, 0, 3000000, 50000 },
	.icl_stat = { "icl_stat", SMB_DCDC_ICL_STATUS_GEN5, 0, 3000000, 50000 },
	.otg_cl = { "otg_cl", SMB_OTG_CURRENT_LIMIT_CFG, 500000, 1000000, 250000 },
	.power_path_reg = SMB_DCDC_POWER_PATH_GEN5,
	.aicl_status_reg = SMB_DCDC_AICL_STATUS_GEN5,
	.otg_cmd_reg = SMB_CMD_OTG,
	.otg_cfg_reg = SMB_OTG_CFG,
	.freq_reg = SMB_DCDC_FSW_SEL_GEN5,
	.freq_min_khz = 600,
	.freq_max_khz = 1200,
	.iterm_limit_ma = SMB_ITERM_LIMIT_PMI632_MA,
	.aicl_cont_max_mv = 8800,
	.has_precharge_reg = false,
	.is_pmi632 = true,
};


int qcom_smb_sec_update_bits(struct qcom_smb_chip *chip, u16 offset,
			     u8 mask, u8 val)
{
	unsigned int addr = chip->base + offset;
	unsigned int sec_addr = (addr & ~0xffU) + SMB_SEC_ACCESS_OFFSET;
	unsigned int cur = 0;
	u8 next;
	int ret;

	guard(mutex)(&chip->sec_lock);

	ret = regmap_read(chip->regmap, addr, &cur);
	if (ret)
		return ret;

	next = (cur & ~mask) | (val & mask);
	if (next == cur)
		return 0;

	ret = regmap_write(chip->regmap, sec_addr, SMB_SEC_ACCESS_MAGIC);
	if (ret)
		return ret;

	return regmap_write(chip->regmap, addr, next);
}

static int qcom_smb_set_param(struct qcom_smb_chip *chip,
			 const struct qcom_smb_param *p, u32 val)
{
	u32 clamped, raw;

	if (!p->step_u)
		return -EINVAL;

	clamped = clamp(val, p->min_u, p->max_u);
	raw = (clamped - p->min_u) / p->step_u;

	return regmap_write(chip->regmap, chip->base + p->reg, raw);
}

int qcom_smb_get_param(struct qcom_smb_chip *chip,
			 const struct qcom_smb_param *p, u32 *val)
{
	unsigned int raw = 0;
	int ret;

	if (!p->step_u)
		return -EINVAL;

	ret = regmap_read(chip->regmap, chip->base + p->reg, &raw);
	if (ret)
		return ret;

	*val = p->min_u + raw * p->step_u;
	return 0;
}

/*
 * Verbatim buck/boost switching frequency tables:
 * - Gen2: values are FSW * 2 in kHz, index is raw register value
 * - Gen5: freq_khz is FSW * 2 in kHz, val is DCDC_FSW_SEL raw
 */
static const u32 qcom_smb2_freq_list[] = {
	9600, 9600, 6400, 4800, 3800, 3200, 2700, 2400,
	2100, 1900, 1700, 1600, 1500, 1400, 1300, 1200,
};

struct qcom_smb5_freq_entry {
	u32 freq_khz_x2;
	u8 raw;
};

static const struct qcom_smb5_freq_entry qcom_smb5_freq_list[] = {
	{ 2400, 7 },
	{ 2100, 8 },
	{ 1600, 11 },
	{ 1200, 15 },
};

static int qcom_smb_set_freq_khz(struct qcom_smb_chip *chip, u32 freq_khz)
{
	u32 target = freq_khz * 2;
	u8 raw;
	int i;

	if (freq_khz < chip->min_freq_khz || freq_khz > chip->max_freq_khz)
		return -EINVAL;

	if (chip->gen->gen == QCOM_SMB_GEN2) {
		if (chip->gen->freq_reg == SMB_CFG_BUCKBOOST_FREQ_GEN2) {
			u32 clamped = clamp_t(u32, freq_khz, 600, 2000);

			raw = (clamped - 600) / 200;
			return qcom_smb_sec_update_bits(chip,
							SMB_CFG_BUCKBOOST_FREQ_GEN2,
							0xff, raw);
		}
		for (i = 0; i < ARRAY_SIZE(qcom_smb2_freq_list); i++) {
			if (qcom_smb2_freq_list[i] == target) {
				raw = i;
				/* FREQ_CLK_DIV_REG (0x950) requires SEC_ACCESS */
				return qcom_smb_sec_update_bits(chip,
								chip->gen->freq_reg,
								0xff, raw);
			}
		}
		return -EINVAL;
	}

	for (i = 0; i < ARRAY_SIZE(qcom_smb5_freq_list); i++) {
		if (qcom_smb5_freq_list[i].freq_khz_x2 == target) {
			raw = qcom_smb5_freq_list[i].raw;
			return regmap_write(chip->regmap,
					 chip->base + chip->gen->freq_reg,
					 raw);
		}
	}

	return -EINVAL;
}

static int qcom_smb_set_boost_freq_khz(struct qcom_smb_chip *chip, u32 freq_khz)
{
	if (!freq_khz)
		return 0;

	if (chip->gen->gen == QCOM_SMB_GEN2 &&
	    chip->gen->freq_reg == SMB_CFG_BUCKBOOST_FREQ_GEN2) {
		u32 clamped = clamp_t(u32, freq_khz, 600, 2000);
		u8 raw = (clamped - 600) / 200;

		return qcom_smb_sec_update_bits(chip,
						SMB_CFG_BUCKBOOST_FREQ_BOOST_GEN2,
						0xff, raw);
	}

	return qcom_smb_set_freq_khz(chip, freq_khz);
}

static struct power_supply *qcom_smb_get_fg_psy(struct qcom_smb_chip *chip)
{
	guard(mutex)(&chip->lock);
	if (!chip->fg_psy)
		chip->fg_psy = power_supply_get_by_name("qcom-battery");
	return chip->fg_psy;
}

static struct power_supply *qcom_smb_get_pl_psy(struct qcom_smb_chip *chip)
{
	guard(mutex)(&chip->lock);
	if (!chip->pl_psy) {
		chip->pl_psy = power_supply_get_by_name("parallel");
		if (!chip->pl_psy)
			chip->pl_psy = power_supply_get_by_name("charge_pump_master");
	}
	return chip->pl_psy;
}

static int qcom_smb_set_adapter_allowance(struct qcom_smb_chip *chip,
					 bool allow_hvdcp)
{
	if (chip->gen->gen == QCOM_SMB_GEN2) {
		u8 val = allow_hvdcp ? chip->gen->hvdcp_adapter_allow :
				 SMB_ADAPTER_ALLOW_5V_GEN2;

		return regmap_update_bits(chip->regmap,
					 chip->base + SMB_USBIN_ADAPTER_ALLOW_GEN2,
					 SMB_USBIN_ADAPTER_ALLOW_MASK, val);
	}

	return regmap_write(chip->regmap,
			 chip->base + SMB_ADAPTER_ALLOW_OVR_GEN5,
			 allow_hvdcp ? SMB_ADAPTER_FORCE_NULL_GEN5 :
					 SMB_ADAPTER_FORCE_5V_GEN5);
}

static void qcom_smb_fcc_stepper_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 fcc_stepper_work.work);
	u32 next_ua;
	bool reschedule = false;

	scoped_guard(mutex, &chip->fcc_step_lock) {
		if (chip->fcc_current_ua >= chip->fcc_target_ua)
			return;

		next_ua = min(chip->fcc_current_ua + chip->fcc_step_size_ua,
			 chip->fcc_target_ua);
		if (!qcom_smb_set_param(chip, &chip->gen->fcc, next_ua))
			chip->fcc_current_ua = next_ua;

		reschedule = chip->fcc_current_ua < chip->fcc_target_ua;
	}

	if (reschedule)
		schedule_delayed_work(&chip->fcc_stepper_work,
				 msecs_to_jiffies(chip->fcc_step_delay_ms));
}

/* Voter callbacks */
static int qcom_smb_fcc_main_vote_cb(struct qcom_power_voter *voter, void *data,
				 int val, const char *client)
{
	struct qcom_smb_chip *chip = data;
	u32 capped = min_t(u32, max(val, 0), chip->fcc_max_ua);

	dev_dbg(chip->dev, "FCC_MAIN vote: %u uA (winner=%s)\n", capped,
		client ?: "none");

	guard(mutex)(&chip->fcc_step_lock);
	chip->fcc_target_ua = capped;
	if (chip->fcc_stepper_enable && capped > chip->fcc_current_ua &&
	 chip->fcc_current_ua > 0) {
		mod_delayed_work(system_percpu_wq, &chip->fcc_stepper_work,
				 msecs_to_jiffies(chip->fcc_step_delay_ms));
		return 0;
	}

	cancel_delayed_work(&chip->fcc_stepper_work);
	chip->fcc_current_ua = capped;
	return qcom_smb_set_param(chip, &chip->gen->fcc, capped);
}

static int qcom_smb_fcc_vote_cb(struct qcom_power_voter *voter, void *data,
				int val, const char *client)
{
	struct qcom_smb_chip *chip = data;
	u32 total_ua = min_t(u32, max(val, 0), chip->fcc_max_ua);

	dev_dbg(chip->dev, "FCC vote: %u uA (winner=%s)\n", total_ua,
		client ?: "none");

	/*
	 * Dormant-by-default parallel / charge-pump FCC splitting:
	 * when PL_DISABLE is asserted or no slave PSY exists, 100% of FCC
	 * flows straight to FCC_MAIN with zero overhead.
 */
	if (!READ_ONCE(chip->pl_disabled)) {
		struct power_supply *pl_psy = qcom_smb_get_pl_psy(chip);

		if (pl_psy) {
			u32 slave_ua = total_ua / 2;
			u32 main_ua = total_ua - slave_ua;
			union power_supply_propval pval = {
				.intval = (int)slave_ua,
			};

			power_supply_set_property(pl_psy,
						 POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
						 &pval);
			qcom_voter_vote(&chip->cp_ilim_voter, "PL_FCC",
					slave_ua > 0, slave_ua / 2);
			return qcom_voter_vote(&chip->fcc_main_voter, "PL_FCC",
					 true, main_ua);
		}
	}

	return qcom_voter_vote(&chip->fcc_main_voter, "PL_FCC", true, total_ua);
}

static int qcom_smb_pl_disable_vote_cb(struct qcom_power_voter *voter,
				 void *data, int disable,
				 const char *client)
{
	struct qcom_smb_chip *chip = data;

	WRITE_ONCE(chip->pl_disabled, !!disable);
	dev_dbg(chip->dev, "PL_DISABLE vote: %d (winner=%s)\n", disable,
		client ?: "none");

	if (disable) {
		struct power_supply *pl_psy;

		scoped_guard(mutex, &chip->lock)
			pl_psy = chip->pl_psy;
		if (pl_psy) {
			union power_supply_propval pval = { .intval = 0 };

			power_supply_set_property(pl_psy,
						 POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
						 &pval);
		}
		qcom_voter_vote(&chip->cp_ilim_voter, "PL_FCC", false, 0);
	}

	return qcom_voter_rerun(&chip->fcc_voter);
}

static int qcom_smb_pl_awake_vote_cb(struct qcom_power_voter *voter,
				 void *data, int awake,
				 const char *client)
{
	struct qcom_smb_chip *chip = data;

	return qcom_voter_vote(&chip->awake_voter, "PL_AWAKE", !!awake,
			 awake ? 1 : 0);
}

static int qcom_smb_pl_enable_indirect_vote_cb(struct qcom_power_voter *voter,
					 void *data, int enable,
					 const char *client)
{
	struct qcom_smb_chip *chip = data;

	return qcom_voter_vote(&chip->pl_disable_voter, "PL_INDIRECT",
			 !enable, !enable ? 1 : 0);
}

static int qcom_smb_cp_ilim_vote_cb(struct qcom_power_voter *voter, void *data,
				 int val, const char *client)
{
	struct qcom_smb_chip *chip = data;
	struct power_supply *pl_psy;

	scoped_guard(mutex, &chip->lock)
		pl_psy = chip->pl_psy;
	if (pl_psy && val >= 0) {
		union power_supply_propval pval = { .intval = val };

		power_supply_set_property(pl_psy,
					 POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
					 &pval);
	}
	return 0;
}

static int qcom_smb_cp_disable_vote_cb(struct qcom_power_voter *voter,
				 void *data, int disable,
				 const char *client)
{
	struct qcom_smb_chip *chip = data;

	if (chip->gen->gen != QCOM_SMB_GEN5)
		return 0;

	return regmap_update_bits(chip->regmap,
				 chip->base + SMB_MISC_SMB_EN_CMD_GEN5,
				 SMB_EN_CP_CMD_BIT,
				 disable ? 0 : SMB_EN_CP_CMD_BIT);
}

static int qcom_smb_override_vote_cb(struct qcom_power_voter *voter,
				 void *data, int disable_smb,
				 const char *client)
{
	struct qcom_smb_chip *chip = data;

	if (chip->gen->gen != QCOM_SMB_GEN5)
		return 0;

	/* Enable/disable SMB_EN pin override */
	return regmap_update_bits(chip->regmap,
				 chip->base + SMB_MISC_SMB_EN_CMD_GEN5,
				 SMB_EN_OVERRIDE_BIT |
				 SMB_EN_OVERRIDE_VALUE_BIT,
				 disable_smb ? SMB_EN_OVERRIDE_BIT : 0);
}

static int qcom_smb_fv_vote_cb(struct qcom_power_voter *voter, void *data,
			 int val, const char *client)
{
	struct qcom_smb_chip *chip = data;
	u32 capped = min_t(u32, val, chip->fv_max_uv);

	dev_dbg(chip->dev, "FV vote: %u uV (winner=%s)\n", capped,
		client ?: "none");
	return qcom_smb_set_param(chip, &chip->gen->fv, capped);
}

static int qcom_smb_icl_override(struct qcom_smb_chip *chip, bool override);

/*
 * Program the exact SDP USB2/USB3 current option bits.  Returns -EINVAL
 * for currents that the hardware SDP mode cannot represent, so the caller
 * can fall back to the high-current ICL register instead of rounding up
 * past the requested cap.
 */
static int qcom_smb_set_sdp_current(struct qcom_smb_chip *chip, u32 icl_ua)
{
	u8 options;

	switch (icl_ua) {
	case 100000:
		options = 0;
		break;
	case 150000:
		options = SMB_CFG_USB3P0_SEL_BIT;
		break;
	case 500000:
		options = SMB_USB51_MODE_BIT;
		break;
	case 900000:
		options = SMB_CFG_USB3P0_SEL_BIT | SMB_USB51_MODE_BIT;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(chip->regmap,
				  chip->base + SMB_USBIN_ICL_OPTIONS,
				  SMB_CFG_USB3P0_SEL_BIT |
				  SMB_USB51_MODE_BIT, options);
}

static int qcom_smb_icl_vote_cb(struct qcom_power_voter *voter, void *data,
				int val, const char *client)
{
	struct qcom_smb_chip *chip = data;
	u32 capped = min_t(u32, max(val, 0), chip->usb_icl_max_ua);
	bool is_sdp;
	bool override;
	int ret;

	dev_dbg(chip->dev, "USB_ICL vote: %u uA (winner=%s)\n", capped,
		client ?: "none");

	/* Suspend USBIN if 25 mA or less is requested (matches 5.15 USBIN_25MA) */
	if (capped <= 25000) {
		return regmap_update_bits(chip->regmap,
					 chip->base + SMB_USBIN_CMD_IL,
					 SMB_USBIN_SUSPEND_BIT,
					 SMB_USBIN_SUSPEND_BIT);
	}

	is_sdp = chip->usb_type == POWER_SUPPLY_USB_TYPE_SDP &&
		 !chip->pd_max_ua;

	if (chip->gen->gen == QCOM_SMB_GEN2) {
		/*
		 * SMB2 only uses the SDP option bits for an actual SDP
		 * source; other adapters use the HC ICL register.  Standard
		 * SDP and CDP 1.5 A also disable the APSD override, matching
		 * QTI smblib_set_icl_current().
		 */
		if (is_sdp) {
			ret = qcom_smb_set_sdp_current(chip, capped);
			if (!ret) {
				ret = regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_ICL_OPTIONS,
					SMB_USBIN_MODE_CHG_BIT, 0);
				if (ret)
					return ret;
				ret = regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_LOAD_CFG,
					SMB_ICL_OVERRIDE_AFTER_APSD_BIT, 0);
				if (ret)
					return ret;
				return regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_CMD_IL,
					SMB_USBIN_SUSPEND_BIT, 0);
			}
		}

		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_USBIN_ICL_OPTIONS,
					 SMB_CFG_USB3P0_SEL_BIT |
					 SMB_USB51_MODE_BIT, 0);
		if (ret)
			return ret;
		ret = qcom_smb_set_param(chip, &chip->gen->usb_icl, capped);
		if (ret)
			return ret;

		override = !(chip->usb_type == POWER_SUPPLY_USB_TYPE_CDP &&
			     capped == 1500000);
		ret = regmap_update_bits(chip->regmap,
				chip->base + SMB_USBIN_ICL_OPTIONS,
				SMB_USBIN_MODE_CHG_BIT,
				override ? SMB_USBIN_MODE_CHG_BIT : 0);
		if (ret)
			return ret;
		ret = regmap_update_bits(chip->regmap,
				chip->base + SMB_USBIN_LOAD_CFG,
				SMB_ICL_OVERRIDE_AFTER_APSD_BIT,
				override ? SMB_ICL_OVERRIDE_AFTER_APSD_BIT : 0);
		if (ret)
			return ret;
	} else {
		/*
		 * SMB5 tries the exact SDP/USB3 option first for <= 500 mA
		 * for accuracy, then falls back to HC mode.  SDP mode uses
		 * CMD_ICL_OVERRIDE; HC mode uses ICL_OVERRIDE_AFTER_APSD.
		 */
		if (is_sdp) {
			ret = qcom_smb_set_sdp_current(chip, capped);
			if (!ret) {
				ret = regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_ICL_OPTIONS,
					SMB_USBIN_MODE_CHG_BIT,
					SMB_USBIN_MODE_CHG_BIT);
				if (ret)
					return ret;
				ret = regmap_update_bits(chip->regmap,
					chip->base + SMB_CMD_ICL_OVERRIDE_GEN5,
					SMB_ICL_OVERRIDE_GEN5_BIT, 0);
				if (ret)
					return ret;
				ret = regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_LOAD_CFG,
					SMB_ICL_OVERRIDE_AFTER_APSD_BIT, 0);
				if (ret)
					return ret;
				return regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_CMD_IL,
					SMB_USBIN_SUSPEND_BIT, 0);
			}
		}

		if (capped <= 500000) {
			ret = qcom_smb_set_sdp_current(chip, capped);
			if (!ret) {
				ret = regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_ICL_OPTIONS,
					SMB_USBIN_MODE_CHG_BIT, 0);
				if (ret)
					return ret;
				ret = regmap_update_bits(chip->regmap,
					chip->base + SMB_CMD_ICL_OVERRIDE_GEN5,
					SMB_ICL_OVERRIDE_GEN5_BIT,
					SMB_ICL_OVERRIDE_GEN5_BIT);
				if (ret)
					return ret;
				ret = regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_LOAD_CFG,
					SMB_ICL_OVERRIDE_AFTER_APSD_BIT, 0);
				if (ret)
					return ret;
				return regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_CMD_IL,
					SMB_USBIN_SUSPEND_BIT, 0);
			}
		}

		ret = qcom_smb_set_param(chip, &chip->gen->usb_icl, capped);
		if (ret)
			return ret;
		ret = regmap_update_bits(chip->regmap,
				chip->base + SMB_USBIN_ICL_OPTIONS,
				SMB_USBIN_MODE_CHG_BIT, SMB_USBIN_MODE_CHG_BIT);
		if (ret)
			return ret;
		ret = regmap_update_bits(chip->regmap,
				chip->base + SMB_CMD_ICL_OVERRIDE_GEN5,
				SMB_ICL_OVERRIDE_GEN5_BIT, 0);
		if (ret)
			return ret;
		ret = regmap_update_bits(chip->regmap,
				chip->base + SMB_USBIN_LOAD_CFG,
				SMB_ICL_OVERRIDE_AFTER_APSD_BIT,
				SMB_ICL_OVERRIDE_AFTER_APSD_BIT);
		if (ret)
			return ret;
	}

	/* Unsuspend only after configuring current limit and override */
	return regmap_update_bits(chip->regmap, chip->base + SMB_USBIN_CMD_IL,
				 SMB_USBIN_SUSPEND_BIT, 0);
}

static int qcom_smb_chg_disable_vote_cb(struct qcom_power_voter *voter,
					void *data, int disable,
					const char *client)
{
	struct qcom_smb_chip *chip = data;

	dev_dbg(chip->dev, "CHG_DISABLE vote: %d (winner=%s)\n", disable,
		client ?: "none");
	return regmap_update_bits(chip->regmap,
				 chip->base + SMB_CHARGING_ENABLE_CMD,
				 SMB_CHARGING_ENABLE_BIT,
				 disable ? 0 : SMB_CHARGING_ENABLE_BIT);
}

static int qcom_smb_dc_suspend_vote_cb(struct qcom_power_voter *voter,
				 void *data, int suspend,
				 const char *client)
{
	struct qcom_smb_chip *chip = data;

	dev_dbg(chip->dev, "DC_SUSPEND vote: %d (winner=%s)\n", suspend,
		client ?: "none");
	return regmap_update_bits(chip->regmap, chip->base + SMB_DCIN_CMD_IL,
				 SMB_DCIN_SUSPEND_BIT,
				 suspend ? SMB_DCIN_SUSPEND_BIT : 0);
}

static int qcom_smb_dc_icl_vote_cb(struct qcom_power_voter *voter,
				 void *data, int val, const char *client)
{
	struct qcom_smb_chip *chip = data;
	u32 max_ua = chip->dc_icl_max_ua ?
		 min(chip->dc_icl_max_ua, chip->gen->dc_icl.max_u) :
		 chip->gen->dc_icl.max_u;
	u32 capped = min_t(u32, max(val, 0), max_ua);

	dev_dbg(chip->dev, "DC_ICL vote: %u uA (winner=%s)\n", capped,
		client ?: "none");

	if (capped <= 25000)
		return qcom_voter_vote(&chip->dc_suspend_voter, "DC_ICL",
				 true, 1);

	qcom_voter_vote(&chip->dc_suspend_voter, "DC_ICL", false, 0);
	return qcom_smb_set_param(chip, &chip->gen->dc_icl, capped);
}

static int qcom_smb_apsd_disable_vote_cb(struct qcom_power_voter *voter,
					 void *data, int disable,
					 const char *client)
{
	struct qcom_smb_chip *chip = data;

	dev_dbg(chip->dev, "APSD_DISABLE vote: %d (winner=%s)\n", disable,
		client ?: "none");
	return regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_OPTIONS_1_CFG,
				 SMB_AUTO_SRC_DETECT_BIT,
				 disable ? 0 : SMB_AUTO_SRC_DETECT_BIT);
}

static int qcom_smb_irq_throttle_apply(int irq, bool *disabled, int disable)
{
	if (irq <= 0)
		return 0;

	if (disable && !*disabled) {
		disable_irq_nosync(irq);
		*disabled = true;
	} else if (!disable && *disabled) {
		enable_irq(irq);
		*disabled = false;
	}
	return 0;
}

static int qcom_smb_limited_irq_dis_vote_cb(struct qcom_power_voter *voter,
					 void *data, int disable,
					 const char *client)
{
	struct qcom_smb_chip *chip = data;

	return qcom_smb_irq_throttle_apply(chip->irq_limited,
					 &chip->irq_limited_disabled,
					 disable);
}

static int qcom_smb_hdc_irq_dis_vote_cb(struct qcom_power_voter *voter,
					void *data, int disable,
					const char *client)
{
	struct qcom_smb_chip *chip = data;

	return qcom_smb_irq_throttle_apply(chip->irq_hdc,
					 &chip->irq_hdc_disabled, disable);
}

static int qcom_smb_icl_irq_dis_vote_cb(struct qcom_power_voter *voter,
					void *data, int disable,
					const char *client)
{
	struct qcom_smb_chip *chip = data;

	return qcom_smb_irq_throttle_apply(chip->irq_icl_change,
					 &chip->irq_icl_change_disabled,
					 disable);
}

static int qcom_smb_temp_change_irq_dis_vote_cb(struct qcom_power_voter *voter,
						void *data, int disable,
						const char *client)
{
	struct qcom_smb_chip *chip = data;

	return qcom_smb_irq_throttle_apply(chip->irq_temp_change,
					 &chip->irq_temp_change_disabled,
					 disable);
}

static int qcom_smb_bat_temp_irq_dis_vote_cb(struct qcom_power_voter *voter,
					 void *data, int disable,
					 const char *client)
{
	struct qcom_smb_chip *chip = data;

	return qcom_smb_irq_throttle_apply(chip->irq_bat_temp,
					 &chip->irq_bat_temp_disabled,
					 disable);
}

static int qcom_smb_awake_vote_cb(struct qcom_power_voter *voter, void *data,
				 int awake, const char *client)
{
	struct qcom_smb_chip *chip = data;

	if (awake && READ_ONCE(chip->suspending))
		return 0;

	if (awake)
		pm_stay_awake(chip->dev);
	else
		pm_relax(chip->dev);
	return 0;
}

static int qcom_smb_get_hw_pulse_cnt(struct qcom_smb_chip *chip, int *count)
{
	u8 buf[2] = {};
	unsigned int val = 0;
	int ret;

	if (chip->gen->gen == QCOM_SMB_GEN5 || !chip->gen->qc_pulse_cnt_reg) {
		*count = chip->hvdcp_pulse_cnt;
		return 0;
	}

	if (chip->gen->qc_pulse_cnt_16bit) {
		ret = regmap_bulk_read(chip->regmap,
				 chip->base + chip->gen->qc_pulse_cnt_reg,
				 buf, 2);
		if (ret)
			return ret;
		*count = buf[0] | (buf[1] << 8);
		return 0;
	}

	ret = regmap_read(chip->regmap,
			 chip->base + chip->gen->qc_pulse_cnt_reg, &val);
	if (ret)
		return ret;

	*count = val & SMB_QC_PULSE_CNT_MASK;
	return 0;
}

int qcom_smb_rerun_apsd(struct qcom_smb_chip *chip);

/* HVDCP voters */
static int qcom_smb_hvdcp_hw_inov_dis_vote_cb(struct qcom_power_voter *voter,
					 void *data, int disable,
					 const char *client)
{
	struct qcom_smb_chip *chip = data;

	if (disable)
		qcom_smb_get_hw_pulse_cnt(chip, &chip->hvdcp_pulse_cnt);

	return regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_OPTIONS_1_CFG,
				 SMB_HVDCP_AUTONOMOUS_EN_BIT,
				 disable ? 0 : SMB_HVDCP_AUTONOMOUS_EN_BIT);
}

static int qcom_smb_hvdcp_enable_vote_cb(struct qcom_power_voter *voter,
					 void *data, int enable,
					 const char *client)
{
	struct qcom_smb_chip *chip = data;
	unsigned int stat = 0;
	u8 val = SMB_HVDCP_AUTH_ALG_EN_BIT | SMB_HVDCP_EN_BIT;
	int ret;

	qcom_voter_vote(&chip->hvdcp_hw_inov_dis_voter,
			"HVDCP_ENABLE", !enable, !enable ? 1 : 0);

	if (!enable)
		val = SMB_HVDCP_EN_BIT;

	ret = regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_OPTIONS_1_CFG,
				 SMB_HVDCP_EN_BIT | SMB_HVDCP_AUTH_ALG_EN_BIT,
				 val);
	if (ret)
		return ret;

	if (enable)
		qcom_smb_set_adapter_allowance(chip, true);
	if (chip->gen->gen == QCOM_SMB_GEN2 && enable)
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_SRC_CHG_INT_ENB_GEN2,
				 SMB_AUTH_IRQ_EN_CFG_BIT,
				 SMB_AUTH_IRQ_EN_CFG_BIT);

	if (!regmap_read(chip->regmap, chip->base + SMB_APSD_STATUS, &stat) &&
	 (stat & SMB_APSD_QC_CHARGER_BIT))
		qcom_smb_rerun_apsd(chip);

	return 0;
}

static int qcom_smb_hvdcp_disable_indirect_vote_cb(struct qcom_power_voter *voter,
						 void *data, int disable,
						 const char *client)
{
	struct qcom_smb_chip *chip = data;

	return qcom_voter_vote(&chip->hvdcp_enable_voter, "HVDCP_INDIRECT",
			 !disable, !disable ? 1 : 0);
}

/* Verbatim Gen5 thermal ADC lookup table */
static const s16 qcom_smb5_therm_lookup_table[] = {
	0x6C92, 0x6C43, 0x6BF0, 0x6B98, 0x6B3A, 0x6AD8, 0x6A70, 0x6A03,
	0x6990, 0x6916, 0x6897, 0x6811, 0x6785, 0x66F2, 0x6658, 0x65B7,
	0x650F, 0x6460, 0x63AA, 0x62EC, 0x6226, 0x6159, 0x6084, 0x5FA8,
	0x5EC3, 0x5DD8, 0x5CE4, 0x5BE9, 0x5AE7, 0x59DD, 0x58CD, 0x57B5,
	0x5696, 0x5571, 0x5446, 0x5314, 0x51DD, 0x50A0, 0x4F5E, 0x4E17,
	0x4CCC, 0x4B7D, 0x4A2A, 0x48D4, 0x477C, 0x4621, 0x44C4, 0x4365,
	0x4206, 0x40A6, 0x3F45, 0x3DE6, 0x3C86, 0x3B28, 0x39CC, 0x3872,
	0x3719, 0x35C4, 0x3471, 0x3322, 0x31D7, 0x308F, 0x2F4C, 0x2E0D,
	0x2CD3, 0x2B9E, 0x2A6E, 0x2943, 0x281D, 0x26FE, 0x25E3, 0x24CF,
	0x23C0, 0x22B8, 0x21B5, 0x20B8, 0x1FC2, 0x1ED1, 0x1DE6, 0x1D01,
	0x1C22, 0x1B49, 0x1A75, 0x19A8, 0x18E0, 0x181D, 0x1761, 0x16A9,
	0x15F7, 0x154A, 0x14A2, 0x13FF, 0x1361, 0x12C8, 0x1234, 0x11A4,
	0x1119, 0x1091, 0x100F, 0x0F90, 0x0F15, 0x0E9E, 0x0E2B, 0x0DBC,
	0x0D50, 0x0CE8, 0x0C83, 0x0C21, 0x0BC3, 0x0B67, 0x0B0F, 0x0AB9,
	0x0A66, 0x0A16, 0x09C9, 0x097E,
};

static int qcom_smb5_get_thermal_threshold(struct qcom_smb_chip *chip,
					 u16 offset, int *ddegc)
{
	u8 buf[2] = {};
	int i = 0, lower = 0, upper = ARRAY_SIZE(qcom_smb5_therm_lookup_table) - 1;
	s16 temp;
	int ret;

	ret = regmap_bulk_read(chip->regmap, chip->base + offset, buf, 2);
	if (ret)
		return ret;

	temp = (s16)((buf[0] << 8) | buf[1]);
	while (lower <= upper) {
		i = (upper + lower) / 2;
		if (qcom_smb5_therm_lookup_table[i] < temp)
			upper = i - 1;
		else if (qcom_smb5_therm_lookup_table[i] > temp)
			lower = i + 1;
		else
			break;
	}

	*ddegc = (i - 30) * 10;
	return 0;
}

static int qcom_smb5_configure_iterm(struct qcom_smb_chip *chip)
{
	s32 max_limit_ma = chip->gen->iterm_limit_ma;
	u8 buf[2];
	s16 raw;
	int ret;

	if (chip->gen->gen != QCOM_SMB_GEN5 ||
	 chip->chg_term_src != SMB_ITERM_SRC_ADC || !max_limit_ma)
		return 0;

	if (chip->chg_term_hi_ma < -max_limit_ma ||
	 chip->chg_term_hi_ma > max_limit_ma ||
	 chip->chg_term_lo_ma < -max_limit_ma ||
	 chip->chg_term_lo_ma > max_limit_ma) {
		dev_err(chip->dev, "ADC ITERM threshold out of range (+/-%d mA)\n",
			max_limit_ma);
		return -EINVAL;
	}

	if (chip->gen->has_pm8150b_adc_term_cfg) {
		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_CHGR_ADC_TERM_CFG,
					 SMB_TERM_BASED_ON_SAMPLE_CNT,
					 SMB_TERM_BASED_ON_SAMPLE_CNT);
		if (ret)
			return ret;
	}

	if (chip->chg_term_hi_ma) {
		raw = (s16)SMB_RAW_ITERM(chip->chg_term_hi_ma, max_limit_ma);
		buf[0] = (raw >> 8) & 0xff;
		buf[1] = raw & 0xff;
		ret = regmap_bulk_write(chip->regmap,
					chip->base + SMB_CHGR_ADC_ITERM_UP_THD_MSB,
					buf, 2);
		if (ret)
			return ret;
	}

	if (chip->chg_term_lo_ma) {
		raw = (s16)SMB_RAW_ITERM(chip->chg_term_lo_ma, max_limit_ma);
		buf[0] = (raw >> 8) & 0xff;
		buf[1] = raw & 0xff;
		ret = regmap_bulk_write(chip->regmap,
					chip->base + SMB_CHGR_ADC_ITERM_LO_THD_MSB,
					buf, 2);
		if (ret)
			return ret;
	}

	return 0;
}

static int qcom_smb5_configure_recharging(struct qcom_smb_chip *chip)
{
	int ret;

	if (chip->gen->gen != QCOM_SMB_GEN5)
		return 0;

	if (chip->auto_recharge_vbat_mv >= 0) {
		u32 raw = SMB_VBAT_TO_VRAW_ADC(chip->auto_recharge_vbat_mv);
		u8 buf[2] = { (raw >> 8) & 0xff, raw & 0xff };

		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_CHGR_CFG2,
					 SMB_RECHG_MASK_GEN5,
					 SMB_VBAT_BASED_RECHG_GEN5_BIT);
		if (ret)
			return ret;

		ret = regmap_bulk_write(chip->regmap,
					chip->base + SMB_CHGR_ADC_RECHG_THR_MSB_GEN5,
					buf, 2);
		if (ret)
			return ret;

		/* Sample count = 3 for VBAT-based recharge */
		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_CHGR_NO_SAMPLE_TERM_RCHG,
					 SMB_NO_OF_SAMPLE_FOR_RCHG_MASK,
					 2 << SMB_NO_OF_SAMPLE_FOR_RCHG_SHIFT);
		if (ret)
			return ret;
	}

	if (chip->auto_recharge_soc) {
		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_CHGR_CFG2,
					 SMB_RECHG_MASK_GEN5,
					 SMB_SOC_BASED_RECHG_GEN5_BIT);
		if (ret)
			return ret;

		if (chip->auto_recharge_soc_pct > 0 &&
		    chip->auto_recharge_soc_pct <= 100) {
			u8 raw = DIV_ROUND_CLOSEST(chip->auto_recharge_soc_pct * 255,
						   100);

			ret = regmap_write(chip->regmap,
					   chip->base + SMB_CHGR_RCHG_SOC_THR_GEN5,
					   raw);
			if (ret)
				return ret;
		}

		/* Sample count = 1 for SOC-based recharge */
		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_CHGR_NO_SAMPLE_TERM_RCHG,
					 SMB_NO_OF_SAMPLE_FOR_RCHG_MASK, 0);
		if (ret)
			return ret;
	}

	return 0;
}

static int qcom_smb_configure_mitigation(struct qcom_smb_chip *chip)
{
	u8 chan = 0, src_cfg = 0;
	int ret;

	if (chip->gen->gen == QCOM_SMB_GEN2) {
		if (!chip->hw_die_temp_mitigation &&
		 !chip->hw_skin_temp_mitigation)
			return 0;

		if (chip->hw_die_temp_mitigation)
			src_cfg |= SMB_THERMREG_DIE_ADC_SRC_BIT |
				 SMB_THERMREG_DIE_CMP_SRC_EN_BIT;
		if (chip->hw_skin_temp_mitigation)
			src_cfg |= SMB_THERMREG_SKIN_ADC_SRC_BIT;

		return regmap_update_bits(chip->regmap,
					 chip->base + SMB_MISC_THERMREG_SRC_CFG,
					 SMB_THERMREG_DIE_ADC_SRC_BIT |
					 SMB_THERMREG_DIE_CMP_SRC_EN_BIT |
					 SMB_THERMREG_SKIN_ADC_SRC_BIT,
					 src_cfg);
	}

	/* Gen5 HW thermal regulation */
	if (!chip->hw_die_temp_mitigation && !chip->hw_connector_mitigation &&
	 !chip->hw_skin_temp_mitigation) {
		src_cfg = SMB_THERMREG_SW_ICL_ADJUST_BIT;
	} else {
		if (chip->hw_die_temp_mitigation) {
			chan |= SMB_DIE_TEMP_CHAN_EN_BIT;
			src_cfg |= SMB_THERMREG_DIE_ADC_SRC_BIT |
				 SMB_THERMREG_DIE_CMP_SRC_EN_BIT;
		}
		if (chip->hw_connector_mitigation) {
			chan |= SMB_CONN_THM_CHAN_EN_BIT;
			src_cfg |= SMB_THERMREG_CONN_ADC_SRC_BIT;
			/* Configure 100k internal pull-up on connector thermistor */
			regmap_update_bits(chip->regmap,
					 chip->base + SMB_BATIF_ADC_PULL_UP_GEN5,
					 SMB_CONN_THM_PULL_UP_MASK,
					 SMB_INTERNAL_PULL_100K <<
					 SMB_CONN_THM_PULL_UP_SHIFT);
		}
		if (chip->hw_skin_temp_mitigation) {
			chan |= SMB_MISC_THM_CHAN_EN_BIT;
			src_cfg |= SMB_THERMREG_SKIN_ADC_SRC_BIT;
		}

		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_BATIF_ADC_CHAN_EN_GEN5,
					 SMB_CONN_THM_CHAN_EN_BIT |
					 SMB_DIE_TEMP_CHAN_EN_BIT |
					 SMB_MISC_THM_CHAN_EN_BIT, chan);
		if (ret)
			return ret;
	}

	return regmap_update_bits(chip->regmap,
				 chip->base + SMB_MISC_THERMREG_SRC_CFG,
				 SMB_THERMREG_SW_ICL_ADJUST_BIT |
				 SMB_THERMREG_DIE_ADC_SRC_BIT |
				 SMB_THERMREG_DIE_CMP_SRC_EN_BIT |
				 SMB_THERMREG_SKIN_ADC_SRC_BIT |
				 SMB_THERMREG_SKIN_ADC_CFG_BIT |
				 SMB_THERMREG_CONN_ADC_SRC_BIT, src_cfg);
}

/* OTG VBUS Regulator with full Gen2 PM660 hardware workarounds */
static int qcom_smb_set_otg_cl(struct qcom_smb_chip *chip, u32 ua)
{
	const struct qcom_smb_param *p = &chip->gen->otg_cl;
	u32 clamped = clamp(ua, p->min_u, p->max_u);
	u32 raw = (clamped - p->min_u) / p->step_u;

	return regmap_update_bits(chip->regmap, chip->base + p->reg,
				 SMB_OTG_CURRENT_LIMIT_MASK, raw);
}

static int qcom_smb_enable_otg_softstart(struct qcom_smb_chip *chip)
{
	static const u32 steps[] = { 250000, 500000, 1000000, 1500000 };
	unsigned int stat = 0;
	int i, retry, ret;

	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		if (steps[i] > chip->otg_max_ua)
			break;

		ret = qcom_smb_set_otg_cl(chip, steps[i]);
		if (ret)
			return ret;

		ret = regmap_write(chip->regmap,
				 chip->base + chip->gen->otg_cmd_reg,
				 SMB_OTG_EN_BIT);
		if (ret)
			return ret;

		for (retry = 0; retry < SMB_OTG_MAX_RETRIES; retry++) {
			unsigned int delay = retry > 5 ?
					 SMB_OTG_MAX_DELAY_US :
					 SMB_OTG_MIN_DELAY_US;

			usleep_range(delay, delay + 100);

			ret = regmap_read(chip->regmap,
					 chip->base + chip->gen->otg_status_reg,
					 &stat);
			if (ret)
				goto fail;

			if (stat & SMB_BOOST_SOFTSTART_DONE_BIT)
				return qcom_smb_set_otg_cl(chip,
							 chip->otg_max_ua);
		}

		ret = regmap_write(chip->regmap,
				 chip->base + chip->gen->otg_cmd_reg, 0);
		if (ret)
			return ret;
	}

	return -ETIMEDOUT;

fail:
	regmap_write(chip->regmap, chip->base + chip->gen->otg_cmd_reg, 0);
	return ret;
}

static void qcom_smb_wait_vbus_safe0v(struct qcom_smb_chip *chip, int tries)
{
	int vbus_uv = 0;
	int i;

	if (IS_ERR_OR_NULL(chip->usbin_v_chan)) {
		msleep(100);
		return;
	}

	for (i = 0; i < tries; i++) {
		if (!iio_read_channel_processed(chip->usbin_v_chan, &vbus_uv) &&
		    vbus_uv <= SMB_VSAFE0V_UV) {
			/*
			 * Lingering VBUS needs to settle before enabling the
			 * OTG boost; boards may require tCCDebounce here.
			 */
			if (i > 0)
				msleep(chip->otg_vbus_linger_ms);
			return;
		}
		usleep_range(20000, 30000);
	}

	/* Measurement timed out; still give the output time to discharge. */
	msleep(100);
}

static void qcom_smb_wait_vbus_safe5v(struct qcom_smb_chip *chip)
{
	unsigned long deadline;
	int vbus_uv = 0;
	int ret = 0;

	if (!chip->otg_vsafe5v_timeout_ms)
		return;

	if (IS_ERR_OR_NULL(chip->usbin_v_chan)) {
		msleep(chip->otg_vsafe5v_timeout_ms);
		return;
	}

	/*
	 * Wait for VBUS to reach vSafe5Vmin (4.75 V) before handing the
	 * port to the host controller.  Zero timeout keeps the historical
	 * behavior of returning immediately after enabling OTG.
	 */
	deadline = jiffies + msecs_to_jiffies(chip->otg_vsafe5v_timeout_ms);
	while (time_before(jiffies, deadline)) {
		ret = iio_read_channel_processed(chip->usbin_v_chan, &vbus_uv);
		if (ret || vbus_uv >= SMB_VSAFE5V_UV) {
			if (!ret)
				return;
			break;
		}
		usleep_range(10000, 12000);
	}

	if (ret) {
		dev_warn(chip->dev, "OTG VBUS measurement failed: %d\n", ret);
		return;
	}

	dev_warn(chip->dev, "OTG VBUS did not reach vSafe5V (last=%d uV)\n",
		 vbus_uv);
}

static int qcom_smb_vbus_enable_locked(struct qcom_smb_chip *chip)
{
	unsigned int pwr_stat = 0, typec_stat = 0;
	int ret;

	dev_dbg(chip->dev, "vbus_enable: enter (max=%u uA)\n",
		 chip->otg_max_ua);

	/* Refuse OTG boost if external VBUS is present */
	if (chip->gen->typec_vbus_reg) {
		ret = regmap_read(chip->regmap,
				 chip->base + chip->gen->typec_vbus_reg,
				 &typec_stat);
		if (ret)
			return ret;
		if (typec_stat & chip->gen->typec_vbus_mask) {
			dev_warn(chip->dev,
				 "Refusing OTG boost while external VBUS present\n");
			return -EBUSY;
		}
	}

	ret = regmap_read(chip->regmap, chip->base + chip->gen->power_path_reg,
			 &pwr_stat);
	if (ret)
		return ret;

	if ((pwr_stat & SMB_P_PATH_USE_USBIN_BIT) &&
	 (pwr_stat & SMB_P_PATH_VALID_INPUT_BIT)) {
		dev_warn(chip->dev,
			 "Refusing OTG boost while valid USBIN power path active\n");
		return -EBUSY;
	}

	/* Wait for VBUS <= vSafe0V (800 mV) before enabling OTG boost */
	qcom_smb_wait_vbus_safe0v(chip, 25);

	/* Suspend USBIN path while boosting OTG (USBIN_USBIN_BOOST_VOTER) */
	qcom_voter_vote(&chip->icl_voter, "OTG_BOOST", true, 0);

	/* Gen5: disable USBIN mid-comp/collapse faults during OTG source */
	if (chip->gen->gen == QCOM_SMB_GEN5)
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_OTG_FAULT_COND_CFG_GEN5,
				 SMB_USBIN_MID_COMP_FAULT_EN_BIT |
				 SMB_USBIN_COLLAPSE_FAULT_EN_BIT, 0);

	/* Apply boost switching frequency based on boost_threshold_ua */
	if (chip->boost_threshold_ua) {
		bool use_below = chip->boost_threshold_inclusive ?
				 chip->otg_max_ua <= chip->boost_threshold_ua :
				 chip->otg_max_ua < chip->boost_threshold_ua;
		u32 fsw = use_below ? chip->freq_below_otg_threshold :
				      chip->freq_above_otg_threshold;

		dev_dbg(chip->dev, "vbus_enable: boost fsw=%u kHz\n", fsw);
		qcom_smb_set_boost_freq_khz(chip, fsw);
	}

	if (chip->gen->wa_flags & SMB_WA_OTG_HALT_1_8) {
		ret = qcom_smb_sec_update_bits(chip, chip->gen->otg_eng_cfg_reg,
					 SMB_ENG_BUCKBOOST_HALT1_8_BIT,
					 SMB_ENG_BUCKBOOST_HALT1_8_BIT);
		if (ret)
			goto err_unvote;
	}

	if (chip->gen->wa_flags & SMB_WA_OTG_SOFTSTART) {
		ret = qcom_smb_enable_otg_softstart(chip);
	} else {
		ret = qcom_smb_set_otg_cl(chip, chip->otg_max_ua);
		if (!ret)
			ret = regmap_write(chip->regmap,
					 chip->base + chip->gen->otg_cmd_reg,
					 SMB_OTG_EN_BIT);
	}

	if (ret)
		goto err_halt;

	qcom_smb_wait_vbus_safe5v(chip);
	chip->otg_en = true;
	dev_dbg(chip->dev, "vbus_enable: complete\n");
	return 0;

err_halt:
	if (chip->gen->wa_flags & SMB_WA_OTG_HALT_1_8)
		qcom_smb_sec_update_bits(chip, chip->gen->otg_eng_cfg_reg,
					 SMB_ENG_BUCKBOOST_HALT1_8_BIT, 0);
err_unvote:
	if (chip->gen->gen == QCOM_SMB_GEN5)
		regmap_update_bits(chip->regmap,
				   chip->base + SMB_OTG_FAULT_COND_CFG_GEN5,
				   SMB_USBIN_MID_COMP_FAULT_EN_BIT |
				   SMB_USBIN_COLLAPSE_FAULT_EN_BIT,
				   SMB_USBIN_MID_COMP_FAULT_EN_BIT |
				   SMB_USBIN_COLLAPSE_FAULT_EN_BIT);
	qcom_voter_vote(&chip->icl_voter, "OTG_BOOST", false, 0);
	dev_err(chip->dev, "vbus_enable: failed ret=%d\n", ret);
	return ret;
}

static int qcom_smb_vbus_disable_locked(struct qcom_smb_chip *chip)
{
	int ret, rc;

	dev_dbg(chip->dev, "vbus_disable: enter\n");
	ret = qcom_smb_set_otg_cl(chip, chip->gen->otg_cl.min_u);

	rc = regmap_write(chip->regmap, chip->base + chip->gen->otg_cmd_reg, 0);
	if (!ret && rc)
		ret = rc;

	if (chip->gen->wa_flags & SMB_WA_OTG_HALT_1_8) {
		rc = qcom_smb_sec_update_bits(chip, chip->gen->otg_eng_cfg_reg,
					 SMB_ENG_BUCKBOOST_HALT1_8_BIT, 0);
		if (!ret && rc)
			ret = rc;
	}

	/* Gen5: re-enable USBIN mid-comp/collapse faults after OTG source */
	if (chip->gen->gen == QCOM_SMB_GEN5)
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_OTG_FAULT_COND_CFG_GEN5,
				 SMB_USBIN_MID_COMP_FAULT_EN_BIT |
				 SMB_USBIN_COLLAPSE_FAULT_EN_BIT,
				 SMB_USBIN_MID_COMP_FAULT_EN_BIT |
				 SMB_USBIN_COLLAPSE_FAULT_EN_BIT);

	qcom_voter_vote(&chip->icl_voter, "OTG_BOOST", false, 0);
	chip->otg_en = false;

	return ret;
}

static int qcom_smb_vbus_enable(struct regulator_dev *rdev)
{
	struct qcom_smb_chip *chip = rdev_get_drvdata(rdev);

	guard(mutex)(&chip->otg_lock);
	if (chip->otg_en)
		return 0;

	return qcom_smb_vbus_enable_locked(chip);
}

static int qcom_smb_vbus_disable(struct regulator_dev *rdev)
{
	struct qcom_smb_chip *chip = rdev_get_drvdata(rdev);
	unsigned int val = 0;

	guard(mutex)(&chip->otg_lock);
	if (!chip->otg_en) {
		if (regmap_read(chip->regmap,
				chip->base + chip->gen->otg_cmd_reg, &val) ||
		    !(val & SMB_OTG_EN_BIT))
			return 0;
	}

	return qcom_smb_vbus_disable_locked(chip);
}

static int qcom_smb_vbus_is_enabled(struct regulator_dev *rdev)
{
	struct qcom_smb_chip *chip = rdev_get_drvdata(rdev);
	unsigned int val = 0;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + chip->gen->otg_cmd_reg,
			 &val);
	if (ret)
		return ret;

	return !!(val & SMB_OTG_EN_BIT);
}

static int qcom_smb_vbus_set_current_limit(struct regulator_dev *rdev,
					 int min_uA, int max_uA)
{
	struct qcom_smb_chip *chip = rdev_get_drvdata(rdev);
	u32 target;
	int ret;

	if (min_uA < 0 || max_uA < min_uA)
		return -EINVAL;

	target = clamp_t(u32, max_uA, chip->gen->otg_cl.min_u,
			 chip->gen->otg_cl.max_u);
	if (target < (u32)min_uA || target > (u32)max_uA)
		return -EINVAL;

	guard(mutex)(&chip->otg_lock);
	ret = qcom_smb_set_otg_cl(chip, target);
	if (!ret)
		chip->otg_max_ua = target;
	return ret;
}

static int qcom_smb_vbus_get_current_limit(struct regulator_dev *rdev)
{
	struct qcom_smb_chip *chip = rdev_get_drvdata(rdev);
	unsigned int raw = 0;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + chip->gen->otg_cl.reg,
			  &raw);
	if (ret)
		return ret;

	return min_t(u32, chip->gen->otg_cl.min_u +
		     (raw & GENMASK(2, 0)) * chip->gen->otg_cl.step_u,
		     chip->gen->otg_cl.max_u);
}

static const struct regulator_ops qcom_smb_vbus_ops = {
	.enable = qcom_smb_vbus_enable,
	.disable = qcom_smb_vbus_disable,
	.is_enabled = qcom_smb_vbus_is_enabled,
	.set_current_limit = qcom_smb_vbus_set_current_limit,
	.get_current_limit = qcom_smb_vbus_get_current_limit,
};

static const struct regulator_desc qcom_smb_vbus_desc = {
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.ops = &qcom_smb_vbus_ops,
	.of_match = "vbus",
	.name = "qcom-smb-vbus",
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

/* OTG OC hiccup recovery */
static void qcom_smb_otg_ss_done_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 otg_ss_done_work.work);

	guard(mutex)(&chip->otg_lock);
	chip->otg_oc_attempts = 0;
	regmap_update_bits(chip->regmap, chip->base + chip->gen->otg_cfg_reg,
			 SMB_QUICKSTART_OTG_FRS_BIT, 0);
}

static void qcom_smb_otg_oc_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 otg_oc_work);

	guard(mutex)(&chip->otg_lock);
	if (!chip->otg_en)
		return;

	dev_warn(chip->dev, "OTG over-current detected (attempt %d)\n",
		 chip->otg_oc_attempts + 1);

	regmap_update_bits(chip->regmap, chip->base + chip->gen->otg_cfg_reg,
			 SMB_QUICKSTART_OTG_FRS_BIT,
			 SMB_QUICKSTART_OTG_FRS_BIT);

	mod_delayed_work(system_percpu_wq, &chip->otg_ss_done_work,
			 msecs_to_jiffies(SMB_OTG_SS_DONE_DELAY_MS));

	qcom_smb_vbus_disable_locked(chip);

	if (++chip->otg_oc_attempts <= 3) {
		msleep(chip->otg_delay_ms);
		qcom_smb_vbus_enable_locked(chip);
	} else {
		dev_err(chip->dev, "OTG soft-start exceeded max OC retries\n");
		regmap_update_bits(chip->regmap,
				 chip->base + chip->gen->otg_cfg_reg,
				 SMB_QUICKSTART_OTG_FRS_BIT, 0);
		chip->otg_oc_attempts = 0;
	}
}

static int qcom_smb_get_usb_online(struct qcom_smb_chip *chip, int *online);

static void qcom_smb_boost_back_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 boost_back_work.work);

	qcom_voter_vote(&chip->icl_voter, "BOOST_BACK", false, 0);
	qcom_voter_vote(&chip->awake_voter, "BOOST_BACK", false, 0);
	qcom_storm_watch_reset(&chip->boost_back_storm);
}

static void qcom_smb_usbov_dbc_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 usbov_dbc_work.work);

	chip->dbc_usbov = false;
	qcom_voter_vote(&chip->awake_voter, "USBOV_DBC", false, 0);
}

static void qcom_smb_sw_therm_reg_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 sw_therm_reg_work.work);
	int die_mc = 0, conn_mc = 0, skin_mc = 0;
	int die_ddeg = -EINVAL, conn_ddeg = -EINVAL, skin_ddeg = -EINVAL;
	int online = 0;
	u32 delay_ms = SMB_THERM_REG_RECHECK_8S_MS;
	u8 wdog_tmout = SMB_SNARL_WDOG_TMOUT_8S;

	if (qcom_smb_get_usb_online(chip, &online) || !online) {
		qcom_voter_vote(&chip->icl_voter, "SW_THERM_REG", false, 0);
		qcom_voter_vote(&chip->awake_voter, "SW_THERM_REG", false, 0);
		chip->sw_therm_icl_ua = -EINVAL;
		return;
	}

	if (!IS_ERR_OR_NULL(chip->die_temp_chan) &&
	 !iio_read_channel_processed(chip->die_temp_chan, &die_mc))
		die_ddeg = die_mc / 100;

	if (!IS_ERR_OR_NULL(chip->conn_temp_chan) &&
	 !iio_read_channel_processed(chip->conn_temp_chan, &conn_mc))
		conn_ddeg = conn_mc / 100;

	if (!IS_ERR_OR_NULL(chip->skin_temp_chan) &&
	 !iio_read_channel_processed(chip->skin_temp_chan, &skin_mc))
		skin_ddeg = skin_mc / 100;

	/* Verbatim SW_THERM_REGULATION_WA state machine */
	if (conn_ddeg > SMB_CONN_TEMP_SHDN_THRESH ||
	 skin_ddeg > SMB_SKIN_TEMP_SHDN_THRESH) {
		qcom_voter_vote(&chip->awake_voter, "SW_THERM_REG", true, 1);
		qcom_voter_vote(&chip->icl_voter, "SW_THERM_REG", true, 0);
		chip->sw_therm_icl_ua = 0;
		wdog_tmout = SMB_SNARL_WDOG_TMOUT_1S;
		delay_ms = SMB_THERM_REG_RECHECK_1S_MS;
	} else if (conn_ddeg > SMB_CONN_TEMP_RST_THRESH ||
		 skin_ddeg > SMB_SKIN_TEMP_RST_THRESH ||
		 die_ddeg > SMB_DIE_TEMP_RST_THRESH) {
		/* Alert level: hold reduced ICL and recheck closely */
		if (chip->sw_therm_icl_ua < 0 || chip->sw_therm_icl_ua > 500000)
			chip->sw_therm_icl_ua = 500000;
		qcom_voter_vote(&chip->icl_voter, "SW_THERM_REG", true,
				chip->sw_therm_icl_ua);
		wdog_tmout = SMB_SNARL_WDOG_TMOUT_1S;
		delay_ms = SMB_THERM_REG_RECHECK_1S_MS;
	} else if (conn_ddeg > SMB_CONN_TEMP_REG_H_THRESH ||
		 skin_ddeg > SMB_SKIN_TEMP_REG_H_THRESH ||
		 die_ddeg > SMB_DIE_TEMP_REG_H_THRESH) {
		int cur = chip->sw_therm_icl_ua > 0 ?
			 chip->sw_therm_icl_ua : chip->usb_icl_max_ua;

		chip->sw_therm_icl_ua = max(cur - 500000, 500000);
		qcom_voter_vote(&chip->icl_voter, "SW_THERM_REG", true,
				chip->sw_therm_icl_ua);
		wdog_tmout = SMB_SNARL_WDOG_TMOUT_1S;
		delay_ms = SMB_THERM_REG_RECHECK_1S_MS;
	} else if (conn_ddeg <= SMB_CONN_TEMP_REG_L_THRESH &&
		 skin_ddeg <= SMB_SKIN_TEMP_REG_L_THRESH &&
		 die_ddeg <= SMB_DIE_TEMP_REG_L_THRESH) {
		qcom_voter_vote(&chip->icl_voter, "SW_THERM_REG", false, 0);
		qcom_voter_vote(&chip->awake_voter, "SW_THERM_REG", false, 0);
		chip->sw_therm_icl_ua = -EINVAL;
	}

	regmap_update_bits(chip->regmap,
			 chip->base + SMB_SNARL_BARK_BITE_WD_CFG,
			 SMB_SNARL_WDOG_TIMEOUT_MASK, wdog_tmout);
	schedule_delayed_work(&chip->sw_therm_reg_work,
			 msecs_to_jiffies(delay_ms));
}

static qcom_fg_telemetry_fn qcom_smb_fg_telemetry_cb;

void qcom_smb_register_fg_telemetry(qcom_fg_telemetry_fn fn)
{
	WRITE_ONCE(qcom_smb_fg_telemetry_cb, fn);
}
EXPORT_SYMBOL_GPL(qcom_smb_register_fg_telemetry);

static int qcom_smb_read_fg_telemetry(struct power_supply *fg_psy,
				      struct qcom_fg_telemetry *tel)
{
	qcom_fg_telemetry_fn fn = READ_ONCE(qcom_smb_fg_telemetry_cb);

	if (!fg_psy || !fn)
		return -EPROBE_DEFER;

	return fn(fg_psy, tel);
}

static void qcom_smb_chg_term_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 chg_term_work.work);
	struct power_supply *fg_psy;
	struct qcom_fg_telemetry tel;
	unsigned int st = 0;
	int online = 0, chg_stat;
	bool has_tel = false;

	qcom_voter_vote(&chip->awake_voter, "CHG_TERM", true, 1);

	if (qcom_smb_get_usb_online(chip, &online) || !online) {
		if (chip->gen->gen == QCOM_SMB_GEN5)
			regmap_update_bits(chip->regmap,
					 chip->base + SMB_CHARGING_PAUSE_CMD_GEN5,
					 SMB_CHARGING_PAUSE_CMD_BIT, 0);
		qcom_voter_vote(&chip->icl_voter, "CHG_TERM", false, 0);
		qcom_voter_vote(&chip->dc_suspend_voter, "CHG_TERM", false, 0);
		chip->term_vbat_uv = 0;
		goto out;
	}

	if (regmap_read(chip->regmap, chip->base + SMB_CHGR_STATUS_1, &st))
		goto out;

	chg_stat = st & SMB_CHG_STATUS_MASK;
	fg_psy = qcom_smb_get_fg_psy(chip);
	if (fg_psy && !qcom_smb_read_fg_telemetry(fg_psy, &tel))
		has_tel = true;

	/*
	 * CHG_TERMINATION_WA:
	 * - In TAPER: poll IBAT against chg_term_hi_ma; if IBAT drops at/below
	 * threshold, pause charging via SMB_CHARGING_PAUSE_CMD_GEN5 (0x043).
	 * - In TERMINATE: monitor VBAT/SOC to prevent post-termination BSM
	 * overcharging above fv_max_uv by suspending input until SOC < 100%.
 */
	if (chg_stat == SMB_CHG_TAPER) {
		if (has_tel && chip->chg_term_hi_ma != 0 &&
		    tel.ibatt_ua > 0 &&
		    tel.ibatt_ua <= abs(chip->chg_term_hi_ma) * 1000) {
			if (chip->gen->gen == QCOM_SMB_GEN5)
				regmap_update_bits(chip->regmap,
						 chip->base + SMB_CHARGING_PAUSE_CMD_GEN5,
						 SMB_CHARGING_PAUSE_CMD_BIT,
						 SMB_CHARGING_PAUSE_CMD_BIT);
			if (chip->usb_psy)
				power_supply_changed(chip->usb_psy);
		} else {
			schedule_delayed_work(&chip->chg_term_work,
					 msecs_to_jiffies(5000));
		}
	} else if (chg_stat == SMB_CHG_TERMINATE) {
		if (has_tel) {
			if (!chip->term_vbat_uv)
				chip->term_vbat_uv = tel.vbatt_uv;

			if (tel.soc_pct >= 100 &&
			 tel.vbatt_uv > chip->term_vbat_uv &&
			 tel.vbatt_uv > (int)chip->fv_max_uv) {
				if (chip->gen->gen == QCOM_SMB_GEN5)
					regmap_update_bits(chip->regmap,
							 chip->base + SMB_CHARGING_PAUSE_CMD_GEN5,
							 SMB_CHARGING_PAUSE_CMD_BIT,
							 SMB_CHARGING_PAUSE_CMD_BIT);
				qcom_voter_vote(&chip->icl_voter, "CHG_TERM",
						true, 0);
				qcom_voter_vote(&chip->dc_suspend_voter,
						"CHG_TERM", true, 1);
				schedule_delayed_work(&chip->chg_term_work,
						 msecs_to_jiffies(10000));
			} else if (tel.soc_pct < 100) {
				if (chip->gen->gen == QCOM_SMB_GEN5)
					regmap_update_bits(chip->regmap,
							 chip->base + SMB_CHARGING_PAUSE_CMD_GEN5,
							 SMB_CHARGING_PAUSE_CMD_BIT, 0);
				qcom_voter_vote(&chip->icl_voter, "CHG_TERM",
						false, 0);
				qcom_voter_vote(&chip->dc_suspend_voter,
						"CHG_TERM", false, 0);
				chip->term_vbat_uv = 0;
			} else {
				schedule_delayed_work(&chip->chg_term_work,
						 msecs_to_jiffies(10000));
			}
		}
		if (chip->usb_psy)
			power_supply_changed(chip->usb_psy);
	} else {
		if (chip->gen->gen == QCOM_SMB_GEN5)
			regmap_update_bits(chip->regmap,
					 chip->base + SMB_CHARGING_PAUSE_CMD_GEN5,
					 SMB_CHARGING_PAUSE_CMD_BIT, 0);
		qcom_voter_vote(&chip->icl_voter, "CHG_TERM", false, 0);
		qcom_voter_vote(&chip->dc_suspend_voter, "CHG_TERM", false, 0);
		chip->term_vbat_uv = 0;
	}

out:
	qcom_voter_vote(&chip->awake_voter, "CHG_TERM", false, 0);
}

static bool qcom_smb_rsbux_low(struct qcom_smb_chip *chip, int r_thr)
{
	int r_sbu1 = 0, r_sbu2 = 0;
	bool ret = false;
	int rc;

	if (IS_ERR_OR_NULL(chip->sbux_chan))
		return false;

	/* Disable crude sensors before SBU resistance measurement */
	rc = regmap_update_bits(chip->regmap,
				chip->base + SMB_TYPE_C_CRUDE_SENSOR_CFG_GEN5,
				SMB_EN_SRC_CRUDE_SENSOR_BIT |
				SMB_EN_SNK_CRUDE_SENSOR_BIT, 0);
	if (rc)
		return false;

	/* Select SBU1 as current source */
	rc = regmap_write(chip->regmap, chip->base + SMB_TYPE_C_SBU_CFG_GEN5,
			 SMB_SEL_SBU1_ISRC_VAL);
	if (rc)
		goto cleanup;

	rc = iio_read_channel_processed(chip->sbux_chan, &r_sbu1);
	if (rc)
		goto cleanup;

	if (r_sbu1 < r_thr) {
		ret = true;
		goto cleanup;
	}

	/* Select SBU2 as current source */
	rc = regmap_write(chip->regmap, chip->base + SMB_TYPE_C_SBU_CFG_GEN5,
			 SMB_SEL_SBU2_ISRC_VAL);
	if (rc)
		goto cleanup;

	rc = iio_read_channel_processed(chip->sbux_chan, &r_sbu2);
	if (rc)
		goto cleanup;

	if (r_sbu2 < r_thr)
		ret = true;

cleanup:
	/* Re-enable crude sensors and disable SBU current source */
	regmap_update_bits(chip->regmap,
			 chip->base + SMB_TYPE_C_CRUDE_SENSOR_CFG_GEN5,
			 SMB_EN_SRC_CRUDE_SENSOR_BIT |
			 SMB_EN_SNK_CRUDE_SENSOR_BIT,
			 SMB_EN_SRC_CRUDE_SENSOR_BIT |
			 SMB_EN_SNK_CRUDE_SENSOR_BIT);
	regmap_write(chip->regmap, chip->base + SMB_TYPE_C_SBU_CFG_GEN5, 0);

	return ret;
}

static void qcom_smb_moisture_protection_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 moisture_protection_work);
	u16 water_cfg = chip->gen->is_pmi632 ? SMB_PMI632_WATER_PROT_CFG_GEN5 :
					 SMB_TYPEC_WATER_PROT_CFG_GEN5;
	unsigned int st = 0;
	bool wet;

	if (chip->gen->gen != QCOM_SMB_GEN5)
		return;

	qcom_voter_vote(&chip->awake_voter, "MOISTURE", true, 1);

	/* Disable periodic CC_ID duty cycling briefly to sample status cleanly */
	regmap_write(chip->regmap, chip->base + water_cfg, 0);
	msleep(100);

	if (regmap_read(chip->regmap, chip->base + SMB_TYPE_C_MISC_STATUS_GEN5,
			&st))
		goto out;

	wet = !!(st & SMB_WATER_DET_STS_GEN5_BIT);
	if (wet && !IS_ERR_OR_NULL(chip->sbux_chan)) {
		/* Wait 1.5ms for SBUx settle and verify low resistance */
		usleep_range(1500, 1510);
		wet = qcom_smb_rsbux_low(chip, SMB_RSBU_K_300K_UV);
	}
	chip->moisture_present = wet;

	if (wet) {
		dev_warn(chip->dev, "Moisture detected on USB port, suspending USBIN\n");
		qcom_voter_vote(&chip->icl_voter, "MOISTURE", true, 0);
		regmap_update_bits(chip->regmap, chip->base + water_cfg,
				   SMB_EN_UUSB_WATER_PROT_BIT | GENMASK(3, 0),
				   SMB_EN_UUSB_WATER_PROT_BIT |
				   SMB_WATER_PROT_ON_TIME_20MS |
				   SMB_WATER_PROT_PERIOD_X100);
	} else {
		qcom_voter_vote(&chip->icl_voter, "MOISTURE", false, 0);
		regmap_write(chip->regmap, chip->base + water_cfg, 0);
	}

	if (chip->usb_psy)
		power_supply_changed(chip->usb_psy);

out:
	qcom_voter_vote(&chip->awake_voter, "MOISTURE", false, 0);
}

static int qcom_smb_icl_override(struct qcom_smb_chip *chip, bool override)
{
	int ret;

	/* Clear/set ICL_OVERRIDE_AFTER_APSD_BIT (BIT(4) on 0x365, both Gen2 & Gen5) */
	ret = regmap_update_bits(chip->regmap, chip->base + SMB_USBIN_LOAD_CFG,
				 SMB_ICL_OVERRIDE_AFTER_APSD_BIT,
				 override ? SMB_ICL_OVERRIDE_AFTER_APSD_BIT : 0);
	if (ret)
		return ret;

	/* Gen5 has an additional CMD_ICL_OVERRIDE bit for USB51 mode */
	if (chip->gen->gen == QCOM_SMB_GEN5) {
		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_CMD_ICL_OVERRIDE_GEN5,
					 SMB_ICL_OVERRIDE_GEN5_BIT,
					 override ? SMB_ICL_OVERRIDE_GEN5_BIT : 0);
		if (ret)
			return ret;
		/* HW_AUTO_MODE selects USBIN_MODE_CHG when not in USB51 */
		if (!override)
			ret = regmap_update_bits(chip->regmap,
					chip->base + SMB_USBIN_ICL_OPTIONS,
					SMB_USBIN_MODE_CHG_BIT,
					SMB_USBIN_MODE_CHG_BIT);
	}

	return ret;
}

int qcom_smb_rerun_aicl(struct qcom_smb_chip *chip)
{
	unsigned int pwr_stat = 0;
	u32 settled_ua = 0;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + chip->gen->power_path_reg,
			 &pwr_stat);
	if (ret)
		return ret;

	/* Skip AICL rerun if USBIN is suspended */
	if (pwr_stat & SMB_P_PATH_USBIN_SUSPEND_BIT)
		return 0;

	if (chip->gen->gen == QCOM_SMB_GEN5)
		return regmap_update_bits(chip->regmap,
					 chip->base + SMB_AICL_CMD_GEN5,
					 SMB_RERUN_AICL_GEN5_BIT,
					 SMB_RERUN_AICL_GEN5_BIT);

	/* Gen2: drop ICL by 1 step via AICL_RERUN voter then unvote */
	ret = qcom_smb_get_param(chip, &chip->gen->icl_stat, &settled_ua);
	if (ret)
		return ret;

	qcom_voter_vote(&chip->icl_voter, "AICL_RERUN", true,
			max_t(u32, settled_ua > chip->gen->usb_icl.step_u ?
			 settled_ua - chip->gen->usb_icl.step_u :
			 chip->gen->usb_icl.step_u,
			 chip->gen->usb_icl.step_u));
	qcom_voter_vote(&chip->icl_voter, "AICL_RERUN", false, 0);
	return 0;
}

int qcom_smb_rerun_apsd(struct qcom_smb_chip *chip)
{
	if (chip->gen->gen == QCOM_SMB_GEN2 && !chip->hvdcp_disable)
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_SRC_CHG_INT_ENB_GEN2,
				 SMB_AUTH_IRQ_EN_CFG_BIT,
				 SMB_AUTH_IRQ_EN_CFG_BIT);

	return regmap_update_bits(chip->regmap, chip->base + SMB_CMD_APSD,
				 SMB_APSD_RERUN_BIT, SMB_APSD_RERUN_BIT);
}

int qcom_smb_force_recharge(struct qcom_smb_chip *chip)
{
	int ret;

	ret = qcom_voter_vote(&chip->chg_disable_voter, "FORCE_RECHARGE",
			 true, 1);
	if (ret)
		return ret;

	msleep(50);
	return qcom_voter_vote(&chip->chg_disable_voter, "FORCE_RECHARGE",
			 false, 0);
}

int qcom_smb_get_die_health(struct qcom_smb_chip *chip, int *health)
{
	unsigned int stat = 0;
	int ret;

	if ((chip->gen->wa_flags & SMB_WA_SW_THERM_REG) &&
	 !chip->disable_sw_therm_reg && !IS_ERR_OR_NULL(chip->die_temp_chan)) {
		int die_mc = 0, die_ddeg;

		if (iio_read_channel_processed(chip->die_temp_chan, &die_mc)) {
			*health = POWER_SUPPLY_HEALTH_UNKNOWN;
			return 0;
		}
		die_ddeg = die_mc / 100;
		if (die_ddeg > SMB_DIE_TEMP_RST_THRESH)
			*health = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (die_ddeg > SMB_DIE_TEMP_REG_H_THRESH)
			*health = POWER_SUPPLY_HEALTH_HOT;
		else if (die_ddeg > SMB_DIE_TEMP_REG_L_THRESH)
			*health = POWER_SUPPLY_HEALTH_WARM;
		else
			*health = POWER_SUPPLY_HEALTH_COOL;
		return 0;
	}

	if (chip->gen->gen == QCOM_SMB_GEN5) {
		ret = regmap_read(chip->regmap,
				  chip->base + SMB_DIE_TEMP_STATUS_GEN5, &stat);
		if (ret)
			return ret;

		if (stat & SMB_DIE_TEMP_RST_BIT)
			*health = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (stat & SMB_DIE_TEMP_UB_BIT)
			*health = POWER_SUPPLY_HEALTH_HOT;
		else if (stat & SMB_DIE_TEMP_LB_BIT)
			*health = POWER_SUPPLY_HEALTH_WARM;
		else
			*health = POWER_SUPPLY_HEALTH_COOL;
		return 0;
	}

	ret = regmap_read(chip->regmap, chip->base + SMB_TEMP_RANGE_STATUS,
			 &stat);
	if (ret)
		return ret;

	if (stat & SMB_ALERT_LEVEL_BIT)
		*health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & SMB_TEMP_ABOVE_RANGE_BIT)
		*health = POWER_SUPPLY_HEALTH_HOT;
	else if (stat & SMB_TEMP_WITHIN_RANGE_BIT)
		*health = POWER_SUPPLY_HEALTH_WARM;
	else if (stat & SMB_TEMP_BELOW_RANGE_BIT)
		*health = POWER_SUPPLY_HEALTH_COOL;
	else
		*health = POWER_SUPPLY_HEALTH_UNKNOWN;

	return 0;
}

static int qcom_smb_disable_hw_jeita(struct qcom_smb_chip *chip, bool disable)
{
	u8 mask = SMB_JEITA_EN_COLD_SL_FCV_BIT | SMB_JEITA_EN_HOT_SL_FCV_BIT |
		 SMB_JEITA_EN_HOT_SL_CCC_BIT | SMB_JEITA_EN_COLD_SL_CCC_BIT;

	return regmap_update_bits(chip->regmap, chip->base + SMB_JEITA_EN_CFG,
				 mask, disable ? 0 : mask);
}

/* Charger state, APSD, and PD coupling */
static int qcom_smb_get_usb_online(struct qcom_smb_chip *chip, int *online)
{
	unsigned int val = 0;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + SMB_USBIN_INT_RT_STS, &val);
	if (ret)
		return ret;

	*online = !!(val & SMB_USBIN_PLUGIN_RT_STS_BIT);
	return 0;
}

static int qcom_smb_get_status(struct qcom_smb_chip *chip, int *status)
{
	unsigned int val = 0;
	int online = 0, ret;

	if (chip->fake_chg_status_on_debug_batt && chip->debug_battery) {
		*status = POWER_SUPPLY_STATUS_UNKNOWN;
		return 0;
	}

	ret = qcom_smb_get_usb_online(chip, &online);
	if (ret)
		return ret;

	if (!online) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	ret = regmap_read(chip->regmap, chip->base + SMB_CHGR_STATUS_1, &val);
	if (ret)
		return ret;

	if (chip->gen->gen == QCOM_SMB_GEN5) {
		unsigned int pause = 0;

		switch (val & SMB_CHG_STATUS_MASK) {
		case SMB5_CHG_TRICKLE:
		case SMB5_CHG_PRE:
		case SMB5_CHG_FULLON:
		case SMB5_CHG_TAPER:
			*status = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case SMB5_CHG_TERMINATE:
		case SMB5_CHG_INHIBIT:
			*status = POWER_SUPPLY_STATUS_FULL;
			break;
		case SMB5_CHG_PAUSE:
		case SMB5_CHG_DISABLE:
			*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
			break;
		default:
			*status = POWER_SUPPLY_STATUS_UNKNOWN;
			break;
		}

		/* QTI reports charging while the SW pause command is active */
		if (!regmap_read(chip->regmap,
				 chip->base + SMB_CHARGING_PAUSE_CMD_GEN5,
				 &pause) && (pause & SMB_CHARGING_PAUSE_CMD_BIT)) {
			*status = POWER_SUPPLY_STATUS_CHARGING;
			return 0;
		}

		/* Charge-termination WA suspends input but reports FULL */
		if (qcom_voter_get_client_vote(&chip->icl_voter,
					       "CHG_TERM") >= 0)
			*status = POWER_SUPPLY_STATUS_FULL;
		return 0;
	}

	switch (val & SMB_CHG_STATUS_MASK) {
	case SMB_CHG_TRICKLE:
	case SMB_CHG_PRE:
	case SMB_CHG_FAST:
	case SMB_CHG_FULLON:
	case SMB_CHG_TAPER: {
		unsigned int st7 = 0, pt_en = 0;
		bool qnovo_en = chip->qnovo_pt_enable;

		*status = POWER_SUPPLY_STATUS_CHARGING;
		if (!regmap_read(chip->regmap,
				 chip->base + SMB_QNOVO_PT_ENABLE_CMD, &pt_en))
			qnovo_en = !!(pt_en & SMB_QNOVO_PT_ENABLE_CMD_BIT) ||
				   chip->qnovo_pt_enable;

		/* Ignore STATUS_7 when Qnovo PT is active */
		if (!qnovo_en &&
		    !regmap_read(chip->regmap, chip->base + SMB_CHGR_STATUS_7,
				 &st7) &&
		    !(st7 & (SMB_ENABLE_TRICKLE_BIT | SMB_ENABLE_PRE_CHG_BIT |
			     SMB_ENABLE_FAST_CHG_BIT | SMB_ENABLE_FULLON_BIT)))
			*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	}
	case SMB_CHG_TERMINATE:
		*status = POWER_SUPPLY_STATUS_FULL;
		break;
	case SMB_CHG_INHIBIT:
	case SMB_CHG_DISABLE:
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:
		*status = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	}

	return 0;
}

static int qcom_smb_get_charge_type(struct qcom_smb_chip *chip, int *type)
{
	unsigned int val = 0;
	int online = 0, ret;

	ret = qcom_smb_get_usb_online(chip, &online);
	if (ret)
		return ret;

	if (!online) {
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		return 0;
	}

	ret = regmap_read(chip->regmap, chip->base + SMB_CHGR_STATUS_1, &val);
	if (ret)
		return ret;

	if (chip->gen->gen == QCOM_SMB_GEN5) {
		switch (val & SMB_CHG_STATUS_MASK) {
		case SMB5_CHG_TRICKLE:
		case SMB5_CHG_PRE:
			*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case SMB5_CHG_FULLON:
			*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		case SMB5_CHG_TAPER:
			*type = POWER_SUPPLY_CHARGE_TYPE_ADAPTIVE;
			break;
		case SMB5_CHG_TERMINATE:
		case SMB5_CHG_INHIBIT:
		case SMB5_CHG_PAUSE:
		case SMB5_CHG_DISABLE:
			*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		default:
			*type = POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
			break;
		}
		return 0;
	}

	switch (val & SMB_CHG_STATUS_MASK) {
	case SMB_CHG_TRICKLE:
	case SMB_CHG_PRE:
		*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case SMB_CHG_FAST:
	case SMB_CHG_FULLON:
		*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case SMB_CHG_TAPER:
		*type = POWER_SUPPLY_CHARGE_TYPE_ADAPTIVE;
		break;
	case SMB_CHG_TERMINATE:
	case SMB_CHG_INHIBIT:
	case SMB_CHG_DISABLE:
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	default:
		*type = POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
		break;
	}

	return 0;
}

static int qcom_smb_get_health(struct qcom_smb_chip *chip, int *health)
{
	unsigned int val = 0, st = 0;
	int ret;

	if (chip->bat_ov_detected) {
		*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		return 0;
	}

	ret = regmap_read(chip->regmap, chip->base + SMB_USBIN_INT_RT_STS, &val);
	if (ret)
		return ret;

	if (val & SMB_USBIN_OV_RT_STS_BIT) {
		*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		return 0;
	}
	if ((val & SMB_USBIN_PLUGIN_RT_STS_BIT) &&
	    (val & SMB_USBIN_UV_RT_STS_BIT)) {
		*health = POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
		return 0;
	}

	/* HW JEITA battery temperature health */
	if (chip->gen->gen == QCOM_SMB_GEN5) {
		ret = regmap_read(chip->regmap, chip->base + SMB_CHGR_STATUS_7,
				 &st);
		if (ret)
			return ret;

		if (st & SMB_BAT_TEMP_TOO_COLD_GEN5_BIT)
			*health = POWER_SUPPLY_HEALTH_COLD;
		else if (st & SMB_BAT_TEMP_TOO_HOT_GEN5_BIT)
			*health = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (st & SMB_BAT_TEMP_COLD_SOFT_GEN5_BIT)
			*health = POWER_SUPPLY_HEALTH_COOL;
		else if (st & SMB_BAT_TEMP_HOT_SOFT_GEN5_BIT)
			*health = POWER_SUPPLY_HEALTH_WARM;
		else
			*health = POWER_SUPPLY_HEALTH_GOOD;
	} else {
		ret = regmap_read(chip->regmap, chip->base + SMB_CHGR_STATUS_2,
				 &st);
		if (ret)
			return ret;

		if (st & SMB_BAT_TEMP_TOO_COLD_GEN2_BIT)
			*health = POWER_SUPPLY_HEALTH_COLD;
		else if (st & SMB_BAT_TEMP_TOO_HOT_GEN2_BIT)
			*health = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (st & SMB_BAT_TEMP_COLD_SOFT_GEN2_BIT)
			*health = POWER_SUPPLY_HEALTH_COOL;
		else if (st & SMB_BAT_TEMP_HOT_SOFT_GEN2_BIT)
			*health = POWER_SUPPLY_HEALTH_WARM;
		else
			*health = POWER_SUPPLY_HEALTH_GOOD;
	}

	return 0;
}

static void qcom_smb5_write_jeita_thlds(struct qcom_smb_chip *chip, u16 reg,
					const u32 thlds[2])
{
	u8 buf[4] = {
		(thlds[1] >> 8) & 0xff,
		thlds[1] & 0xff,
		(thlds[0] >> 8) & 0xff,
		thlds[0] & 0xff,
	};

	regmap_bulk_write(chip->regmap, chip->base + reg, buf, sizeof(buf));
}

static void qcom_smb5_handle_hw_jeita(struct qcom_smb_chip *chip)
{
	int health = POWER_SUPPLY_HEALTH_GOOD;
	bool soft_jeita;

	if (chip->gen->gen != QCOM_SMB_GEN5 || chip->jeita.cfg.sw_jeita_en ||
	 !chip->has_jeita_soft_fcc || !chip->has_jeita_soft_fv)
		return;

	if (qcom_smb_get_health(chip, &health))
		return;

	soft_jeita = (health == POWER_SUPPLY_HEALTH_COOL ||
		 health == POWER_SUPPLY_HEALTH_WARM);

	if (chip->jeita_arb_flag == soft_jeita)
		return;

	qcom_voter_vote(&chip->chg_disable_voter, "JEITA_ARB", true, 1);

	if (soft_jeita) {
		if (chip->has_jeita_soft_hys_thlds)
			qcom_smb5_write_jeita_thlds(chip,
						 SMB_JEITA_SOFT_THR_BASE_GEN5,
						 chip->jeita_soft_hys_thlds);
		if (health == POWER_SUPPLY_HEALTH_COOL) {
			qcom_voter_vote(&chip->fcc_voter, "JEITA_ARB", true,
					chip->jeita_soft_fcc_ua[0]);
			qcom_voter_vote(&chip->fv_voter, "JEITA_ARB", true,
					chip->jeita_soft_fv_uv[0]);
		} else {
			qcom_voter_vote(&chip->fcc_voter, "JEITA_ARB", true,
					chip->jeita_soft_fcc_ua[1]);
			qcom_voter_vote(&chip->fv_voter, "JEITA_ARB", true,
					chip->jeita_soft_fv_uv[1]);
		}
		chip->jeita_arb_flag = true;
	} else {
		if (chip->has_jeita_soft_thlds)
			qcom_smb5_write_jeita_thlds(chip,
						 SMB_JEITA_SOFT_THR_BASE_GEN5,
						 chip->jeita_soft_thlds);
		qcom_voter_vote(&chip->fcc_voter, "JEITA_ARB", false, 0);
		qcom_voter_vote(&chip->fv_voter, "JEITA_ARB", false, 0);
		chip->jeita_arb_flag = false;
	}

	qcom_voter_vote(&chip->chg_disable_voter, "JEITA_ARB", false, 0);
}

static enum power_supply_usb_type qcom_smb_detect_apsd(struct qcom_smb_chip *chip)
{
	unsigned int st = 0, res = 0;

	if (regmap_read(chip->regmap, chip->base + SMB_APSD_STATUS, &st) ||
	 !(st & SMB_APSD_DTC_STATUS_DONE_BIT))
		return POWER_SUPPLY_USB_TYPE_UNKNOWN;

	if (regmap_read(chip->regmap, chip->base + SMB_APSD_RESULT_STATUS, &res))
		return POWER_SUPPLY_USB_TYPE_UNKNOWN;

	if (res & (SMB_APSD_DCP_BIT | SMB_APSD_OCP_BIT |
		   SMB_APSD_QC2_BIT | SMB_APSD_QC3_BIT))
		return POWER_SUPPLY_USB_TYPE_DCP;
	if (res & SMB_APSD_CDP_BIT)
		return POWER_SUPPLY_USB_TYPE_CDP;
	if (res & SMB_APSD_SDP_BIT)
		return POWER_SUPPLY_USB_TYPE_SDP;
	if (res & SMB_APSD_FLOAT_BIT) {
		/* Apply DT qcom,float-option policy (1=DCP, 2=SDP, 3=dis_chg, 4=suspend) */
		switch (chip->float_option) {
		case 1:
			return POWER_SUPPLY_USB_TYPE_DCP;
		case 2:
			return POWER_SUPPLY_USB_TYPE_SDP;
		default:
			return POWER_SUPPLY_USB_TYPE_UNKNOWN;
		}
	}

	return POWER_SUPPLY_USB_TYPE_UNKNOWN;
}

static bool qcom_smb_usb_type_is_pd(int type)
{
	switch (type) {
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
	case POWER_SUPPLY_USB_TYPE_PD_SPR_AVS:
	case POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS:
		return true;
	default:
		return false;
	}
}

static int qcom_smb_tcpm_match_cb(struct power_supply *psy, void *data)
{
	struct qcom_smb_chip *chip = data;
	union power_supply_propval cur_max = {}, volt_max = {}, online = {};
	union power_supply_propval usb_type = {};
	bool is_pd;

	if (!psy || !psy->desc || !psy->desc->name)
		return 0;
	if (!strstarts(psy->desc->name, "tcpm-source-psy-"))
		return 0;

	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &online) ||
	 !online.intval)
		return 0;

	chip->tcpm_online = true;
	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_USB_TYPE,
				 &usb_type))
		chip->tcpm_usb_type = usb_type.intval;
	else
		chip->tcpm_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	is_pd = qcom_smb_usb_type_is_pd(chip->tcpm_usb_type);

	if (is_pd &&
	    !power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_MAX,
				 &cur_max) &&
	 cur_max.intval > 0) {
		u32 cap_ua = min(chip->usb_icl_max_ua, chip->qc4_max_icl_ua);

		chip->pd_max_ua = min_t(u32, cur_max.intval, cap_ua);
		qcom_voter_vote(&chip->icl_voter, "APSD", false, 0);
		qcom_voter_vote(&chip->icl_voter, "TCPM_PD", true,
				chip->pd_max_ua);
	}

	if (is_pd &&
	    !power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_MAX,
				 &volt_max) &&
	 volt_max.intval > 0)
		chip->pd_max_uv = volt_max.intval;

	return 1;
}

static bool qcom_smb_sync_tcpm_pd(struct qcom_smb_chip *chip)
{
	bool tcpm_online, pd_active;

	chip->tcpm_online = false;
	chip->tcpm_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	tcpm_online = power_supply_for_each_psy(chip, qcom_smb_tcpm_match_cb);
	pd_active = tcpm_online &&
		    qcom_smb_usb_type_is_pd(chip->tcpm_usb_type);

	if (!pd_active) {
		chip->pd_max_ua = 0;
		chip->pd_max_uv = 0;
		qcom_voter_vote(&chip->icl_voter, "TCPM_PD", false, 0);
	}

	/* Gen2 SW/HW CC_OUT control on PD active/inactive */
	if (chip->gen->gen == QCOM_SMB_GEN2)
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_TAPER_TIMER_SEL_CFG_GEN2,
				 SMB_TYPEC_SPARE_CFG_BIT,
				 pd_active ? SMB_TYPEC_SPARE_CFG_BIT : 0);

	return pd_active;
}

static void qcom_smb_status_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 status_work.work);
	int online = 0;
	u32 icl_ua = 500000;
	bool pd_active;
	bool hvdcp_just_enabled = false;

	dev_dbg(chip->dev, "status_work: start\n");
	if (qcom_smb_get_usb_online(chip, &online))
		return;
	dev_dbg(chip->dev, "status_work: online=%d\n", online);

	if (!online) {
		chip->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		chip->pd_max_ua = 0;
		chip->pd_max_uv = 0;
		chip->weak_charger = false;
		chip->bat_ov_detected = false;
		chip->dbc_usbov = false;
		chip->is_hdc = false;
		chip->aicl_max_reached = false;
		chip->aicl_5v_threshold_mv = SMB_AICL_5V_MIN_MV;
		chip->aicl_cont_threshold_mv = SMB_AICL_5V_MIN_MV;
		chip->hvdcp_pulse_cnt = 0;
		chip->term_vbat_uv = 0;
		if (chip->gen->gen == QCOM_SMB_GEN5) {
			/* Enable USBIN pulldown on detach */
			regmap_update_bits(chip->regmap,
					 chip->base + SMB_USB_CMD_PULLDOWN_GEN5,
					 SMB_EN_PULLDOWN_USB_IN_BIT,
					 SMB_EN_PULLDOWN_USB_IN_BIT);
			regmap_update_bits(chip->regmap,
					 chip->base + SMB_CHARGING_PAUSE_CMD_GEN5,
					 SMB_CHARGING_PAUSE_CMD_BIT, 0);
			/* Reset AICL 5V/CONT thresholds on detach */
			regmap_write(chip->regmap,
				 chip->base + SMB_USBIN_5V_AICL_THR_GEN5, 0);
			regmap_write(chip->regmap,
				 chip->base + SMB_USBIN_CONT_AICL_THR_GEN5, 0);
		}
		if (chip->qc2_non_compliant) {
			regmap_update_bits(chip->regmap,
					 chip->base + SMB_HVDCP_PULSE_COUNT_MAX,
					 SMB_HVDCP_PULSE_CNT_MAX_QC2_MASK,
					 chip->qc2_max_pulses_saved);
			chip->qc2_non_compliant = false;
		}
		cancel_delayed_work(&chip->usbov_dbc_work);
		cancel_delayed_work(&chip->sw_therm_reg_work);
		cancel_delayed_work(&chip->chg_term_work);
		qcom_voter_vote(&chip->awake_voter, "USBOV_DBC", false, 0);
		qcom_voter_vote(&chip->awake_voter, "SW_THERM_REG", false, 0);
		qcom_voter_vote(&chip->icl_voter, "SW_THERM_REG", false, 0);
		qcom_voter_vote(&chip->icl_voter, "APSD", false, 0);
		qcom_voter_vote(&chip->icl_voter, "USER", false, 0);
		qcom_voter_vote(&chip->icl_voter, "TCPM_PD", false, 0);
		qcom_voter_vote(&chip->icl_voter, "WEAK_CHARGER", false, 0);
		qcom_voter_vote(&chip->icl_voter, "AICL_THRESHOLD", false, 0);
		qcom_voter_vote(&chip->icl_voter, "CHG_TERM", false, 0);
		qcom_voter_vote(&chip->dc_suspend_voter, "CHG_TERM", false, 0);
		qcom_voter_vote(&chip->icl_voter, "FLOAT_SUSPEND", false, 0);
		chip->jeita.step_index = -1;
		chip->jeita.step_active = false;
		chip->apsd_detect_deadline = 0;
		chip->hvdcp_deadline = 0;
		chip->tcpm_settle_deadline = 0;
		if (!chip->hvdcp_disable) {
			qcom_voter_vote(&chip->hvdcp_disable_indirect_voter,
					"DT", false, 0);
		} else {
			qcom_voter_vote(&chip->hvdcp_disable_indirect_voter,
					"DT", true, 1);
			qcom_smb_set_adapter_allowance(chip, false);
		}
		chip->hvdcp_pending = false;
		qcom_voter_vote(&chip->fcc_voter, "STEP_CHG", false, 0);
		if (chip->fcc_stepper_enable)
			qcom_voter_vote(&chip->fcc_voter, "FCC_STEPPER", true,
					min_t(u32, SMB_FCC_STEPPER_INIT_UA,
					 chip->fcc_max_ua));
		cancel_delayed_work(&chip->jeita_work);
		if (chip->usb_psy)
			power_supply_changed(chip->usb_psy);
		return;
	}

	if (chip->gen->gen == QCOM_SMB_GEN5) {
		/* Clear USBIN pulldown on attach */
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_USB_CMD_PULLDOWN_GEN5,
				 SMB_EN_PULLDOWN_USB_IN_BIT, 0);
	}

	if (chip->fcc_stepper_enable)
		qcom_voter_vote(&chip->fcc_voter, "FCC_STEPPER", false, 0);

	pd_active = qcom_smb_sync_tcpm_pd(chip);

	/*
	 * TCPM may still be probing/negotiating when status_work runs right
	 * after module load or hotplug. Give it a short window before
	 * deciding that a Type-C charger is legacy or toggling HVDCP/APSD.
	 */
	if (chip->tcpm_online && !pd_active &&
	    chip->tcpm_usb_type == POWER_SUPPLY_USB_TYPE_C) {
		if (!chip->tcpm_settle_deadline)
			chip->tcpm_settle_deadline = jiffies +
						   msecs_to_jiffies(800);
		if (time_before(jiffies, chip->tcpm_settle_deadline)) {
			mod_delayed_work(system_percpu_wq,
					 &chip->status_work,
					 msecs_to_jiffies(200));
		}
	} else {
		chip->tcpm_settle_deadline = 0;
	}

	if (pd_active) {
		chip->hvdcp_pending = false;
		chip->hvdcp_deadline = 0;
		if (qcom_voter_get_effective(&chip->hvdcp_enable_voter) > 0)
			qcom_voter_vote(&chip->hvdcp_disable_indirect_voter,
					"DT", true, 1);
	} else if (chip->hvdcp_pending) {
		if (!chip->hvdcp_deadline) {
			chip->hvdcp_deadline = jiffies +
					       msecs_to_jiffies(1000);
			qcom_voter_vote(&chip->hvdcp_disable_indirect_voter,
					"DT", true, 1);
		}
		if (time_before(jiffies, chip->hvdcp_deadline)) {
			mod_delayed_work(system_percpu_wq,
					 &chip->status_work,
					 msecs_to_jiffies(200));
		} else {
			qcom_voter_vote(&chip->hvdcp_disable_indirect_voter,
					"DT", false, 0);
			chip->hvdcp_pending = false;
			chip->hvdcp_deadline = 0;
			hvdcp_just_enabled = true;
		}
	}

	chip->usb_type = qcom_smb_detect_apsd(chip);
	if (chip->otg_en || pd_active ||
	    chip->usb_type != POWER_SUPPLY_USB_TYPE_UNKNOWN) {
		chip->apsd_detect_deadline = 0;
	} else {
		/* APSD is still running; poll briefly for result. */
		if (!chip->apsd_detect_deadline)
			chip->apsd_detect_deadline = jiffies +
						     msecs_to_jiffies(1000);
		if (time_before(jiffies, chip->apsd_detect_deadline))
			mod_delayed_work(system_percpu_wq,
					 &chip->status_work,
					 msecs_to_jiffies(200));
		else
			chip->apsd_detect_deadline = 0;
	}
	if (hvdcp_just_enabled && !pd_active)
		qcom_smb_rerun_apsd(chip);
	if (chip->float_option == 4 &&
	 chip->usb_type == POWER_SUPPLY_USB_TYPE_UNKNOWN) {
		unsigned int res = 0;

		if (!regmap_read(chip->regmap,
				 chip->base + SMB_APSD_RESULT_STATUS, &res) &&
		 (res & SMB_APSD_FLOAT_BIT)) {
			qcom_voter_vote(&chip->icl_voter, "FLOAT_SUSPEND",
					true, 0);
		}
	} else {
		qcom_voter_vote(&chip->icl_voter, "FLOAT_SUSPEND", false, 0);
	}

	switch (chip->usb_type) {
	case POWER_SUPPLY_USB_TYPE_DCP: {
		unsigned int res = 0;

		icl_ua = min_t(u32, 2000000, chip->usb_icl_max_ua);
		if (!regmap_read(chip->regmap,
				 chip->base + SMB_APSD_RESULT_STATUS, &res)) {
			if (res & SMB_APSD_QC3_BIT)
				icl_ua = min(chip->hvdcp3_standalone_config ?
					 chip->hvdcp3_max_icl_ua :
					 min(chip->hvdcp3_max_icl_ua,
						 chip->usb_icl_max_ua),
					 chip->usb_icl_max_ua);
			else if (res & SMB_APSD_QC2_BIT)
				icl_ua = min(chip->hvdcp2_max_icl_ua,
					 chip->usb_icl_max_ua);
		}
		break;
	}
	case POWER_SUPPLY_USB_TYPE_CDP:
		icl_ua = min_t(u32, 1500000, chip->usb_icl_max_ua);
		break;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		icl_ua = 500000;
		break;
	}

	if (!chip->pd_max_ua)
		qcom_voter_vote(&chip->icl_voter, "APSD", true, icl_ua);

	if (chip->jeita.cfg.step_chg_en || chip->jeita.cfg.sw_jeita_en)
		mod_delayed_work(system_percpu_wq, &chip->jeita_work, 0);

	if ((chip->gen->wa_flags & SMB_WA_SW_THERM_REG) &&
	 !chip->disable_sw_therm_reg)
		mod_delayed_work(system_percpu_wq, &chip->sw_therm_reg_work, 0);

	if (chip->usb_psy)
		power_supply_changed(chip->usb_psy);
	dev_dbg(chip->dev, "status_work: done type=%d icl=%u uA\n",
		 chip->usb_type, icl_ua);
}

static void qcom_smb_jeita_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 jeita_work.work);
	struct power_supply *fg_psy;
	struct qcom_fg_telemetry tel;
	int online = 0;

	if (qcom_smb_get_usb_online(chip, &online) || !online)
		return;

	fg_psy = qcom_smb_get_fg_psy(chip);
	if (fg_psy) {
		if (!qcom_smb_read_fg_telemetry(fg_psy, &tel)) {
			qcom_jeita_evaluate_all(&chip->jeita, tel.vbatt_uv,
						tel.ocv_uv, tel.soc_pct,
						tel.temp_decidegc,
						chip->fv_max_uv,
						&chip->fcc_voter,
						&chip->fv_voter,
						&chip->icl_voter,
						&chip->chg_disable_voter);
		}
	}

	schedule_delayed_work(&chip->jeita_work,
			 msecs_to_jiffies(SMB_JEITA_POLL_MS));
}

static void qcom_smb_external_power_changed(struct power_supply *psy)
{
	struct qcom_smb_chip *chip = power_supply_get_drvdata(psy);
	union power_supply_propval cur_max = {}, volt_max = {}, online = {};
	bool pd_online = false;

	/*
	 * Accept negotiated USB-PD current/voltage from mainline TCPM
	 * (tcpm-source-psy) via power-supplies phandle.
	 */
	if (!power_supply_get_property_from_supplier(psy,
						     POWER_SUPPLY_PROP_ONLINE,
						     &online))
		pd_online = !!online.intval;

	if (pd_online &&
	    !power_supply_get_property_from_supplier(psy,
						     POWER_SUPPLY_PROP_CURRENT_MAX,
						     &cur_max) &&
	    cur_max.intval > 0) {
		u32 cap = min(chip->usb_icl_max_ua, chip->qc4_max_icl_ua);

		chip->pd_max_ua = min_t(u32, cur_max.intval, cap);
		qcom_voter_vote(&chip->icl_voter, "APSD", false, 0);
		qcom_voter_vote(&chip->icl_voter, "TCPM_PD", true,
				chip->pd_max_ua);
		if (!power_supply_get_property_from_supplier(psy,
							     POWER_SUPPLY_PROP_VOLTAGE_MAX,
							     &volt_max) &&
		    volt_max.intval > 0)
			chip->pd_max_uv = volt_max.intval;
	} else {
		chip->pd_max_ua = 0;
		chip->pd_max_uv = 0;
		qcom_voter_vote(&chip->icl_voter, "TCPM_PD", false, 0);
	}

	power_supply_changed(psy);
}

static int qcom_smb_get_usb_voltage_max(struct qcom_smb_chip *chip, int *uv)
{
	unsigned int apsd_res = 0;
	int online = 0;

	if (chip->pd_max_uv > 5000000) {
		*uv = chip->pd_max_uv;
		return 0;
	}

	if (!qcom_smb_get_usb_online(chip, &online) && online &&
	 !regmap_read(chip->regmap, chip->base + SMB_APSD_RESULT_STATUS,
			 &apsd_res) &&
	 (apsd_res & (SMB_APSD_QC2_BIT | SMB_APSD_QC3_BIT))) {
		/* PM660 / PMI632 cap HVDCP at 9V; PMI8998 / PM8150B / PM7250B allow 12V */
		if (chip->gen->is_pmi632 ||
		 !strcmp(chip->gen->name, "qcom-smb2-pm660"))
			*uv = 9000000;
		else
			*uv = 12000000;
		return 0;
	}

	*uv = chip->pd_max_uv > 0 ? chip->pd_max_uv : 5000000;
	return 0;
}

static enum power_supply_property qcom_smb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,		/* DOWNSTREAM: USB_ICL */
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,		/* DOWNSTREAM: VOLTAGE_MAX_LIMIT */
	POWER_SUPPLY_PROP_CURRENT_MAX,			/* DOWNSTREAM: INPUT_CURRENT_SETTLED / CURRENT_MAX */
	POWER_SUPPLY_PROP_VOLTAGE_MAX,			/* DOWNSTREAM: USB VOLTAGE_MAX */
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,	/* DOWNSTREAM: FCC (active voter) */
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,	/* DOWNSTREAM: CONSTANT_CHARGE_CURRENT_MAX */
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,	/* DOWNSTREAM: FV (active voter) */
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,	/* DOWNSTREAM: VOLTAGE_MAX */
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,		/* DOWNSTREAM: CHARGE_TERM_CURRENT (ADC ITERM) */
	POWER_SUPPLY_PROP_PRECHARGE_CURRENT,		/* DOWNSTREAM: PRECHARGE_CURRENT */
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,		/* DOWNSTREAM: SYSTEM_TEMP_LEVEL */
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX,	/* DOWNSTREAM: SYSTEM_TEMP_LEVEL_MAX */
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,		/* DOWNSTREAM: BATTERY_CHARGING_ENABLED / INPUT_SUSPEND */
	POWER_SUPPLY_PROP_SCOPE,			/* DOWNSTREAM: USB_SCOPE */
};

static int qcom_smb_get_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	struct qcom_smb_chip *chip = power_supply_get_drvdata(psy);
	unsigned int regval = 0;
	u32 uval = 0;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_PRESENT:
		return qcom_smb_get_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return qcom_smb_get_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return qcom_smb_get_charge_type(chip, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return qcom_smb_get_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = chip->pd_max_ua > 0 ?
			 POWER_SUPPLY_USB_TYPE_PD : chip->usb_type;
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = qcom_smb_get_param(chip, &chip->gen->usb_icl, &uval);
		if (!ret)
			val->intval = uval;
		return ret;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		return qcom_smb_get_usb_voltage_max(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_MAX: {
		int online = 0;

		if (qcom_smb_get_usb_online(chip, &online) || !online) {
			val->intval = 0;
			return 0;
		}
		ret = qcom_smb_get_param(chip, &chip->gen->icl_stat, &uval);
		if (!ret)
			val->intval = uval;
		return ret;
	}
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = qcom_smb_get_param(chip, &chip->gen->fcc, &uval);
		if (!ret)
			val->intval = uval;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = chip->fcc_max_ua;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = qcom_smb_get_param(chip, &chip->gen->fv, &uval);
		if (!ret)
			val->intval = uval;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = chip->fv_max_uv;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT: {
		unsigned int eng_cfg = 0;
		u8 raw_buf[2] = {};
		s32 raw, ma;

		if (chip->gen->gen != QCOM_SMB_GEN5 ||
		 !chip->gen->iterm_limit_ma)
			return -ENODATA;
		/* Proceed only if analog ITERM is not selected */
		ret = regmap_read(chip->regmap,
				 chip->base + SMB_CHGR_ENG_CHARGING_CFG_GEN5,
				 &eng_cfg);
		if (ret)
			return ret;
		if (eng_cfg & SMB_CHGR_ITERM_USE_ANALOG_BIT)
			return -EINVAL;
		ret = regmap_bulk_read(chip->regmap,
				 chip->base + SMB_CHGR_ADC_ITERM_UP_THD_MSB,
				 raw_buf, 2);
		if (ret)
			return ret;
		raw = sign_extend32((raw_buf[0] << 8) | raw_buf[1], 15);
		ma = DIV_ROUND_CLOSEST(raw * (s32)chip->gen->iterm_limit_ma,
				 SMB_ADC_CHG_ITERM_MASK);
		val->intval = ma * 1000;
		return 0;
	}
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		if (!chip->gen->has_precharge_reg)
			return -ENODATA;
		ret = regmap_read(chip->regmap,
				 chip->base + SMB_PRE_CHARGE_CURRENT_CFG,
				 &regval);
		if (ret)
			return ret;
		val->intval = (regval & GENMASK(5, 0)) * 25000;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:	/* DOWNSTREAM: SYSTEM_TEMP_LEVEL */
		val->intval = chip->jeita.thermal_level;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX: /* DOWNSTREAM: SYSTEM_TEMP_LEVEL_MAX */
		val->intval = chip->jeita.cfg.num_thermal_levels > 0 ?
			 chip->jeita.cfg.num_thermal_levels - 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (IS_ERR_OR_NULL(chip->usbin_v_chan))
			return -ENODATA;
		return iio_read_channel_processed(chip->usbin_v_chan,
						 &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (IS_ERR_OR_NULL(chip->usbin_i_chan))
			return -ENODATA;
		return iio_read_channel_processed(chip->usbin_i_chan,
						 &val->intval);
	case POWER_SUPPLY_PROP_POWER_NOW: {
		int v_uv = 0, i_ua = 0;

		if (IS_ERR_OR_NULL(chip->usbin_v_chan) ||
		 IS_ERR_OR_NULL(chip->usbin_i_chan))
			return -ENODATA;
		ret = iio_read_channel_processed(chip->usbin_v_chan, &v_uv);
		if (ret)
			return ret;
		ret = iio_read_channel_processed(chip->usbin_i_chan, &i_ua);
		if (ret)
			return ret;
		val->intval = div_s64((s64)v_uv * i_ua, 1000000);
		return 0;
	}
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:	/* DOWNSTREAM: BATTERY_CHARGING_ENABLED / INPUT_SUSPEND */
		ret = regmap_read(chip->regmap, chip->base + SMB_USBIN_CMD_IL,
				 &regval);
		if (ret)
			return ret;
		if (regval & SMB_USBIN_SUSPEND_BIT) {
			val->intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
			return 0;
		}
		ret = regmap_read(chip->regmap,
				 chip->base + SMB_CHARGING_ENABLE_CMD, &regval);
		if (ret)
			return ret;
		val->intval = (regval & SMB_CHARGING_ENABLE_BIT) ?
			 POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
			 POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		return 0;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		return 0;
	default:
		return -EINVAL;
	}
}

static int qcom_smb_set_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 const union power_supply_propval *val)
{
	struct qcom_smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (val->intval < 0)
			return -EINVAL;
		return qcom_voter_vote(&chip->icl_voter, "USER", true,
				 min_t(u32, val->intval,
					 chip->usb_icl_max_ua));
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		if (val->intval < 0)
			return -EINVAL;
		return qcom_voter_vote(&chip->fcc_voter, "USER", true,
				 min_t(u32, val->intval,
					 chip->fcc_max_ua));
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		if (val->intval < 0)
			return -EINVAL;
		return qcom_voter_vote(&chip->fv_voter, "USER", true,
				 min_t(u32, val->intval,
					 chip->fv_max_uv));
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:	/* DOWNSTREAM: SYSTEM_TEMP_LEVEL */
		return qcom_jeita_set_thermal_level(&chip->jeita, val->intval,
						 &chip->fcc_voter);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:	/* DOWNSTREAM: BATTERY_CHARGING_ENABLED / INPUT_SUSPEND */
		switch (val->intval) {
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
			qcom_voter_vote(&chip->icl_voter, "USER_SUSPEND", false, 0);
			return qcom_voter_vote(&chip->chg_disable_voter, "USER",
					 false, 0);
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
			qcom_voter_vote(&chip->icl_voter, "USER_SUSPEND", false, 0);
			return qcom_voter_vote(&chip->chg_disable_voter, "USER",
					 true, 1);
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
			return qcom_voter_vote(&chip->icl_voter, "USER_SUSPEND",
					 true, 0);
		default:
			return -EINVAL;
		}
	default:
		return -EINVAL;
	}
}

static int qcom_smb_property_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return 1;
	default:
		return 0;
	}
}

static const struct power_supply_desc qcom_smb_psy_desc = {
	.name = "qcom-smb-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		 BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		 BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		 BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		 BIT(POWER_SUPPLY_USB_TYPE_PD),
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
			 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE),
	.properties = qcom_smb_props,
	.num_properties = ARRAY_SIZE(qcom_smb_props),
	.get_property = qcom_smb_get_property,
	.set_property = qcom_smb_set_property,
	.property_is_writeable = qcom_smb_property_is_writeable,
	.external_power_changed = qcom_smb_external_power_changed,
};

/*
 * Gen2 DCIN/WiPower impedance ICL configuration.
 * Dormant unless qcom,wipower-max-uw is configured in DT.
 */
static const struct qcom_smb_param qcom_smb2_zin_icl_params[] = {
	{ "dc_icl_pt_lv",	SMB_ZIN_ICL_PT,		0, 3000000, 25000 },
	{ "dc_icl_pt_hv",	SMB_ZIN_ICL_PT_HV,	0, 3000000, 25000 },
	{ "dc_icl_div2_lv",	SMB_ZIN_ICL_LV,		0, 3000000, 25000 },
	{ "dc_icl_div2_mid_lv",	SMB_ZIN_ICL_MID_LV,	0, 3000000, 25000 },
	{ "dc_icl_div2_mid_hv",	SMB_ZIN_ICL_MID_HV,	0, 3000000, 25000 },
	{ "dc_icl_div2_hv",	SMB_ZIN_ICL_HV,		0, 3000000, 25000 },
};

static const u32 qcom_smb2_zin_icl_max_mv[] = {
	SMB_ZIN_ICL_PT_MAX_MV,
	SMB_ZIN_ICL_PT_HV_MAX_MV,
	SMB_ZIN_ICL_LV_MAX_MV,
	SMB_ZIN_ICL_MID_LV_MAX_MV,
	SMB_ZIN_ICL_MID_HV_MAX_MV,
	SMB_ZIN_ICL_HV_MAX_MV,
};

static int qcom_smb_gen2_config_wipower(struct qcom_smb_chip *chip)
{
	u64 nw;
	int i, ret;

	if (chip->gen->gen != QCOM_SMB_GEN2 || !chip->wipower_max_uw)
		return 0;

	nw = (u64)chip->wipower_max_uw * 1000ULL;
	for (i = 0; i < ARRAY_SIZE(qcom_smb2_zin_icl_params); i++) {
		u32 ua = div_u64(nw, qcom_smb2_zin_icl_max_mv[i]);

		ret = qcom_smb_set_param(chip, &qcom_smb2_zin_icl_params[i],
					 ua);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Gen5 DCIN PON / MID discharge reset on wireless charger removal
 *.
 */
int qcom_smb_gen5_dcin_pon_reset(struct qcom_smb_chip *chip)
{
	int ret;

	if (chip->gen->gen != QCOM_SMB_GEN5 || chip->gen->is_pmi632)
		return 0;

	ret = qcom_voter_vote(&chip->dc_suspend_voter, "VOUT_VOTER", true, 1);
	if (ret)
		return ret;

	ret = regmap_update_bits(chip->regmap, chip->base + SMB_DCIN_CMD_IL,
				 SMB_DCIN_EN_MASK, SMB_DCIN_EN_OVERRIDE_BIT);
	if (ret)
		goto out_unsuspend;

	ret = regmap_write(chip->regmap, chip->base + SMB_DCIN_CMD_PON_GEN5,
			 SMB_DCIN_PON_BIT | SMB_MID_CHG_BIT);
	if (ret)
		goto out_clear_en;

	/* Wait 10 ms to allow residual DCIN charge to drain */
	usleep_range(10000, 10010);

	ret = regmap_write(chip->regmap, chip->base + SMB_DCIN_CMD_PON_GEN5, 0);

out_clear_en:
	regmap_update_bits(chip->regmap, chip->base + SMB_DCIN_CMD_IL,
			 SMB_DCIN_EN_MASK, 0);
out_unsuspend:
	qcom_voter_vote(&chip->dc_suspend_voter, "VOUT_VOTER", false, 0);
	return ret;
}

/* IRQ handlers */
static irqreturn_t qcom_smb_plugin_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	dev_dbg(chip->dev, "irq: usb-plugin\n");
	mod_delayed_work(system_percpu_wq, &chip->status_work, msecs_to_jiffies(100));
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_dcin_plugin_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;
	unsigned int st = 0;

	dev_dbg(chip->dev, "irq: dcin-plugin\n");
	if (chip->gen->gen == QCOM_SMB_GEN5 && !chip->gen->is_pmi632 &&
	 !regmap_read(chip->regmap, chip->base + SMB_DCIN_INT_RT_STS, &st) &&
	 !(st & SMB_DCIN_PLUGIN_RT_STS_BIT))
		qcom_smb_gen5_dcin_pon_reset(chip);

	mod_delayed_work(system_percpu_wq, &chip->status_work, msecs_to_jiffies(100));
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_source_change_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	dev_dbg(chip->dev, "irq: source-change\n");
	if ((chip->gen->wa_flags & SMB_WA_BOOST_BACK) &&
	 qcom_storm_watch_is_storming(&chip->boost_back_storm)) {
		dev_warn(chip->dev,
			 "Boost-back storm detected, pausing USBIN\n");
		qcom_voter_vote(&chip->awake_voter, "BOOST_BACK", true, 1);
		qcom_voter_vote(&chip->icl_voter, "BOOST_BACK", true, 0);
		mod_delayed_work(system_percpu_wq, &chip->boost_back_work,
				 msecs_to_jiffies(SMB_BOOST_BACK_UNVOTE_MS));
	}

	mod_delayed_work(system_percpu_wq, &chip->status_work, msecs_to_jiffies(50));
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_otg_oc_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;
	unsigned int rt_sts = 0;

	/*
	 * Boards whose OTG boost is disabled by hardware on over-current
	 * can opt out of software hiccup recovery via DT.
	 */
	if (chip->disable_otg_oc_hiccup) {
		if (!regmap_read(chip->regmap,
				 chip->base + SMB_OTG_INT_RT_STS_GEN2,
				 &rt_sts) &&
		    (rt_sts & SMB_OTG_OC_DIS_SW_RT_STS_BIT))
			dev_err(chip->dev,
				"OTG disabled by hardware (OTG_INT_RT_STS=0x%02x)\n",
				rt_sts);
		return IRQ_HANDLED;
	}

	dev_dbg(chip->dev, "irq: otg-oc\n");
	schedule_work(&chip->otg_oc_work);
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_icl_change_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;
	u32 settled_ua = 0;

	if (!qcom_smb_get_param(chip, &chip->gen->icl_stat, &settled_ua))
		dev_dbg(chip->dev, "irq: usbin-icl-change (settled=%u uA)\n",
			settled_ua);
	else
		dev_dbg(chip->dev, "irq: usbin-icl-change\n");

	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_wdog_bark_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	regmap_write(chip->regmap, chip->base + SMB_BARK_BITE_WDOG_PET,
		 SMB_BARK_BITE_WDOG_PET_BIT);
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb5_wdog_snarl_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	if ((chip->gen->wa_flags & SMB_WA_SW_THERM_REG) &&
	 !chip->disable_sw_therm_reg && !READ_ONCE(chip->suspending))
		mod_delayed_work(system_percpu_wq, &chip->sw_therm_reg_work, 0);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_usbin_ov_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;
	unsigned int rt_sts = 0;
	int vbus_uv = 0;

	if ((chip->gen->wa_flags & SMB_WA_OV_IRQ) &&
	 !IS_ERR_OR_NULL(chip->usbin_v_chan) &&
	 !iio_read_channel_processed(chip->usbin_v_chan, &vbus_uv) &&
	 vbus_uv > SMB_OV_THRESHOLD_UV) {
		dev_warn(chip->dev,
			 "USBIN OV detected (%d uV > 10.3V), forcing 5V\n",
			 vbus_uv);
		regmap_update_bits(chip->regmap, chip->base + SMB_CMD_HVDCP_2,
				 SMB_HVDCP_FORCE_5V_BIT,
				 SMB_HVDCP_FORCE_5V_BIT);
	}

	if ((chip->gen->wa_flags & SMB_WA_USBIN_OV_DBC) &&
	 !regmap_read(chip->regmap, chip->base + SMB_USBIN_INT_RT_STS,
			 &rt_sts) &&
	 (rt_sts & SMB_USBIN_OV_RT_STS_BIT)) {
		chip->dbc_usbov = true;
		qcom_voter_vote(&chip->awake_voter, "USBOV_DBC", true, 1);
		mod_delayed_work(system_percpu_wq, &chip->usbov_dbc_work,
				 msecs_to_jiffies(SMB_USB_OV_DBC_PERIOD_MS));
	}

	if (chip->usb_psy)
		power_supply_changed(chip->usb_psy);
	return IRQ_HANDLED;
}

static void qcom_smb_handle_qc2_non_compliant(struct qcom_smb_chip *chip)
{
	unsigned int apsd_res = 0, qc_stat = 0, max_pulses = 0;

	/*
	 * Non-compliant QC2.0 adapter fallback:
	 * step down max QC2 voltage (12V -> 9V, 9V -> 5V) on USBIN UV.
 */
	if (chip->qc2_non_compliant)
		return;

	if (regmap_read(chip->regmap, chip->base + SMB_APSD_RESULT_STATUS,
			&apsd_res) ||
	 !(apsd_res & SMB_APSD_QC2_BIT))
		return;

	if (regmap_read(chip->regmap, chip->base + SMB_QC_CHANGE_STATUS,
			&qc_stat) ||
	 (qc_stat & SMB_QC_5V_BIT))
		return;

	if (regmap_read(chip->regmap, chip->base + SMB_HVDCP_PULSE_COUNT_MAX,
			&max_pulses))
		return;

	chip->qc2_max_pulses_saved =
		max_pulses & SMB_HVDCP_PULSE_CNT_MAX_QC2_MASK;
	if (qc_stat & SMB_QC_12V_BIT) {
		chip->qc2_non_compliant = true;
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_HVDCP_PULSE_COUNT_MAX,
				 SMB_HVDCP_PULSE_CNT_MAX_QC2_MASK,
				 SMB_HVDCP_PULSE_CNT_MAX_QC2_9V);
	} else if (qc_stat & SMB_QC_9V_BIT) {
		chip->qc2_non_compliant = true;
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_HVDCP_PULSE_COUNT_MAX,
				 SMB_HVDCP_PULSE_CNT_MAX_QC2_MASK,
				 SMB_HVDCP_PULSE_CNT_MAX_QC2_5V);
	}

	if (chip->qc2_non_compliant)
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_AICL_OPTIONS_CFG,
				 SMB_SUSPEND_ON_COLLAPSE_BIT, 0);
}

static irqreturn_t qcom_smb_usbin_uv_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	if ((chip->gen->wa_flags & SMB_WA_WEAK_ADAPTER) &&
	 qcom_storm_watch_is_storming(&chip->usbin_uv_storm)) {
		if (!chip->aicl_max_reached) {
			qcom_voter_vote(&chip->icl_voter, "AICL_THRESHOLD",
					true, 0);
			msleep(20);

			if (chip->aicl_5v_threshold_mv > SMB_AICL_MAX_THRESHOLD_MV) {
				chip->aicl_max_reached = true;
			} else {
				u32 next_5v = min_t(u32,
						 chip->aicl_5v_threshold_mv +
						 SMB_AICL_STEP_MV,
						 SMB_AICL_5V_MAX_MV);
				u32 cont_max = chip->gen->aicl_cont_max_mv ?:
					 8800;
				u32 next_cont = min_t(u32,
						 chip->aicl_cont_threshold_mv +
						 SMB_AICL_STEP_MV,
						 cont_max);

				if (!regmap_write(chip->regmap,
						 chip->base + SMB_USBIN_5V_AICL_THR_GEN5,
						 (next_5v - SMB_AICL_5V_MIN_MV) / 100))
					chip->aicl_5v_threshold_mv = next_5v;
				if (!regmap_write(chip->regmap,
						 chip->base + SMB_USBIN_CONT_AICL_THR_GEN5,
						 (next_cont - SMB_AICL_5V_MIN_MV) / 100))
					chip->aicl_cont_threshold_mv = next_cont;
			}

			if (chip->aicl_max_reached) {
				qcom_voter_vote(&chip->icl_voter,
						"AICL_THRESHOLD", true, 100000);
				qcom_smb_rerun_aicl(chip);
			} else {
				qcom_smb_rerun_aicl(chip);
				qcom_voter_vote(&chip->icl_voter,
						"AICL_THRESHOLD", false, 0);
			}
			qcom_storm_watch_reset(&chip->usbin_uv_storm);
		}
	}

	qcom_storm_watch_reset(&chip->boost_back_storm);
	qcom_smb_handle_qc2_non_compliant(chip);
	mod_delayed_work(system_percpu_wq, &chip->status_work, msecs_to_jiffies(100));
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_aicl_fail_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	chip->aicl_fail_count++;
	chip->weak_charger = true;

	if (chip->gen->wa_flags & SMB_WA_WEAK_ADAPTER)
		qcom_voter_vote(&chip->icl_voter, "WEAK_CHARGER", true, 500000);
	else
		qcom_smb_rerun_aicl(chip);

	if (chip->usb_psy)
		power_supply_changed(chip->usb_psy);
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_bat_ov_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;
	unsigned int val = 0;

	if (!regmap_read(chip->regmap, chip->base + SMB_CHGR_STATUS_2, &val)) {
		u8 ov_bit = (chip->gen->gen == QCOM_SMB_GEN2) ?
			 SMB_CHGR_ERR_BAT_OV_GEN2_BIT :
			 SMB_CHGR_ERR_BAT_OV_GEN5_BIT;
		chip->bat_ov_detected = !!(val & ov_bit);
	}

	if (chip->usb_psy)
		power_supply_changed(chip->usb_psy);
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_chg_notify_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	if (chip->gen->wa_flags & SMB_WA_CHG_TERMINATION)
		mod_delayed_work(system_percpu_wq, &chip->chg_term_work,
				 msecs_to_jiffies(250));
	if (chip->jeita.cfg.step_chg_en || chip->jeita.cfg.sw_jeita_en)
		mod_delayed_work(system_percpu_wq, &chip->jeita_work, 0);
	if (chip->usb_psy)
		power_supply_changed(chip->usb_psy);
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_fault_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	dev_warn_ratelimited(chip->dev, "Charger fault/status IRQ %d triggered\n",
			 irq);
	if (chip->usb_psy)
		power_supply_changed(chip->usb_psy);
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_bat_temp_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	qcom_smb5_handle_hw_jeita(chip);
	if (chip->jeita.cfg.step_chg_en || chip->jeita.cfg.sw_jeita_en)
		mod_delayed_work(system_percpu_wq, &chip->jeita_work, 0);
	if (chip->usb_psy)
		power_supply_changed(chip->usb_psy);
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb5_moisture_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	schedule_work(&chip->moisture_protection_work);
	return IRQ_HANDLED;
}

static void qcom_smb_hdc_clear_work(struct work_struct *work)
{
	struct qcom_smb_chip *chip = container_of(work, struct qcom_smb_chip,
						 hdc_clear_work.work);

	chip->is_hdc = false;
	qcom_voter_vote(&chip->hdc_irq_disable_voter, "HDC_IRQ", false, 0);
}

static irqreturn_t qcom_smb_input_limit_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	if (irq == chip->irq_hdc) {
		chip->is_hdc = true;
		qcom_voter_vote(&chip->hdc_irq_disable_voter,
				"HDC_IRQ", true, 0);
		mod_delayed_work(system_percpu_wq, &chip->hdc_clear_work,
				 msecs_to_jiffies(60));
	}
	dev_dbg(chip->dev, "Input limit / high duty cycle IRQ %d triggered\n",
		irq);
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb_switcher_power_ok_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	dev_dbg(chip->dev, "Switcher power-ok IRQ %d triggered\n", irq);
	if ((chip->gen->wa_flags & SMB_WA_BOOST_BACK) &&
	 qcom_storm_watch_is_storming(&chip->boost_back_storm)) {
		dev_warn(chip->dev,
			 "Switcher power-ok boost-back storm, pausing USBIN\n");
		qcom_voter_vote(&chip->awake_voter, "BOOST_BACK", true, 1);
		qcom_voter_vote(&chip->icl_voter, "BOOST_BACK", true, 0);
		mod_delayed_work(system_percpu_wq, &chip->boost_back_work,
				 msecs_to_jiffies(SMB_BOOST_BACK_UNVOTE_MS));
	}

	if (chip->usb_psy)
		power_supply_changed(chip->usb_psy);
	return IRQ_HANDLED;
}

static int qcom_smb5_flash_init(struct qcom_smb_chip *chip)
{
	unsigned int val = 0;
	u8 reg;
	int ret;

	if (chip->gen->gen != QCOM_SMB_GEN5)
		return 0;

	if (chip->flash_derating_soc == -EINVAL &&
	 chip->flash_disable_soc == -EINVAL &&
	 chip->flash_headroom_mode == -EINVAL)
		return 0;

	if (chip->flash_derating_soc != -EINVAL) {
		ret = regmap_write(chip->regmap, SMB5_SCHGM_FLASH_DERATE_TH,
				 chip->flash_derating_soc);
		if (ret)
			return ret;
	}

	if (chip->flash_disable_soc != -EINVAL) {
		ret = regmap_write(chip->regmap, SMB5_SCHGM_FLASH_DISABLE_TH,
				 chip->flash_disable_soc);
		if (ret)
			return ret;
	}

	if (chip->flash_headroom_mode != -EINVAL) {
		reg = (chip->flash_headroom_mode == SMB5_FLASH_HEADROOM_FIXED) ?
		 SMB5_SCHGM_FORCE_BOOST_5V_BIT : 0;
		ret = regmap_write(chip->regmap, SMB5_SCHGM_FORCE_BOOST_CTL, reg);
		if (ret)
			return ret;

		reg = (chip->flash_headroom_mode == SMB5_FLASH_HEADROOM_FIXED) ?
		 SMB5_SCHGM_TORCH_PRIO_BIT : 0;
		ret = regmap_write(chip->regmap, SMB5_SCHGM_TORCH_PRIO_CTL, reg);
		if (ret)
			return ret;
	}

	if (chip->flash_derating_soc != -EINVAL ||
	 chip->flash_disable_soc != -EINVAL) {
		ret = regmap_read(chip->regmap, SMB5_SCHGM_FLASH_CONTROL, &val);
		if (ret)
			return ret;
		if (!(val & SMB5_SCHGM_SOC_LOW_FLASH_EN_BIT))
			dev_warn(chip->dev,
				 "SOC-based flash derating not enabled in HW\n");
	}

	chip->flash_init_done = true;
	return 0;
}

static irqreturn_t qcom_smb5_flash_ilim2_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;

	regmap_write(chip->regmap, SMB5_SCHGM_S2_LATCH_RST_CMD,
		 SMB5_SCHGM_S2_LATCH_RST_BIT);
	return IRQ_HANDLED;
}

static irqreturn_t qcom_smb5_flash_state_irq(int irq, void *data)
{
	struct qcom_smb_chip *chip = data;
	unsigned int reg = 0;

	if (!regmap_read(chip->regmap, SMB5_SCHGM_FLASH_STATUS_3, &reg))
		dev_dbg(chip->dev, "Flash state changed: 0x%x\n",
			(unsigned int)(reg & SMB5_SCHGM_FLASH_STATE_MASK));
	return IRQ_HANDLED;
}

static int qcom_smb_init_hw(struct qcom_smb_chip *chip)
{
	unsigned int apsd_st = 0, otg_cmd = 0, otg_st = 0;
	bool otg_was_active;
	int online = 0, ret;
	u8 val;

	/* Detect if bootloader/HW-autonomous OTG boost is active at probe */
	regmap_read(chip->regmap, chip->base + chip->gen->otg_cmd_reg, &otg_cmd);
	if (chip->gen->otg_status_reg)
		regmap_read(chip->regmap,
			    chip->base + chip->gen->otg_status_reg, &otg_st);
	otg_was_active = !!(otg_cmd & SMB_OTG_EN_BIT) ||
			 !!(otg_st & GENMASK(2, 0));

	/*
	 * Stop any bootloader/HW-enabled OTG boost before reconfiguring the
	 * OTG engine.  Touching DC_ENG_SSUPPLY_CFG2 or the current-limit
	 * selector while the boost is live can trip PM660 GP_FAULT0.
	 */
	ret = regmap_write(chip->regmap,
			   chip->base + chip->gen->otg_cmd_reg, 0);
	if (ret)
		return ret;

	/* Configure software OTG control and ensure OTG boost is cleanly off */
	ret = regmap_update_bits(chip->regmap,
				 chip->base + chip->gen->otg_cfg_reg,
				 SMB_OTG_EN_SRC_CFG_BIT, 0);
	if (ret)
		return ret;

	ret = regmap_write(chip->regmap,
			   chip->base + chip->gen->otg_cmd_reg, 0);
	if (ret)
		return ret;

	if (chip->gen->wa_flags & SMB_WA_OTG_HALT_1_8) {
		ret = qcom_smb_sec_update_bits(chip, chip->gen->otg_eng_cfg_reg,
					       SMB_ENG_BUCKBOOST_HALT1_8_BIT, 0);
		if (ret)
			return ret;
	}
	chip->otg_en = false;

	/*
	 * If OTG boost was active before probe, wait for actual VBUS to decay
	 * to vSafe0V before unsuspending USBIN or touching the OTG engine.
	 */
	if (otg_was_active) {
		int i;

		qcom_smb_wait_vbus_safe0v(chip, 50);
		for (i = 0; i < 10; i++) {
			if (!qcom_smb_get_usb_online(chip, &online) && !online)
				break;
			usleep_range(10000, 12000);
		}
	}

	/* Apply OTG/DCDC stability workarounds before enabling USBIN/OTG */
	if (chip->gen->gen == QCOM_SMB_GEN2) {
		/* Gen2 OTG slow soft-start */
		ret = qcom_smb_sec_update_bits(chip, SMB_DC_ENG_SSUPPLY_CFG2_GEN2,
					       GENMASK(2, 0),
					       SMB_OTG_SS_SLOW_VAL);
		if (ret)
			return ret;
	} else if (chip->gen->wa_flags & SMB_WA_DCDC_HPWR_3P6V) {
		/* Gen5 DCDC high-power boost threshold 3.6V */
		ret = qcom_smb_sec_update_bits(chip, SMB_DCDC_ENG_SDCDC_CFG5_GEN5,
					       SMB_ENG_SDCDC_BAT_HPWR_MASK,
					       SMB_BOOST_MODE_THRESH_3P6_V);
		if (ret)
			return ret;
	}

	ret = qcom_smb_set_otg_cl(chip, chip->gen->otg_cl.min_u);
	if (ret)
		return ret;

	/* Clear any stale USBIN_SUSPEND left by bootloader */
	ret = regmap_update_bits(chip->regmap, chip->base + SMB_USBIN_CMD_IL,
				 SMB_USBIN_SUSPEND_BIT, 0);
	if (ret)
		return ret;

	/* Clear bootloader-latched ICL_OVERRIDE so voted ICL takes effect */
	qcom_smb_icl_override(chip, false);

	/*
	 * PM6150 SW thermal regulation WA: disable HW
	 * thermal regulation comparators except DIE_TEMP analog SHDN comparator.
	 * Otherwise configure HW thermal regulation per DT flags.
 */
	if ((chip->gen->wa_flags & SMB_WA_SW_THERM_REG) &&
	 !chip->disable_sw_therm_reg) {
		regmap_write(chip->regmap,
			 chip->base + SMB_MISC_THERMREG_SRC_CFG,
			 SMB_THERMREG_SW_ICL_ADJUST_BIT |
			 SMB_THERMREG_DIE_CMP_SRC_EN_BIT);
	} else {
		ret = qcom_smb_configure_mitigation(chip);
		if (ret)
			return ret;
	}

	/* Read Gen5 charger_temp_max from DIE_REG_H_THRESHOLD if unset in DT */
	if (chip->gen->gen == QCOM_SMB_GEN5 && chip->charger_temp_max == -EINVAL)
		qcom_smb5_get_thermal_threshold(chip,
						SMB_DIE_REG_H_THR_MSB_GEN5,
						&chip->charger_temp_max);

	ret = qcom_smb5_flash_init(chip);
	if (ret)
		return ret;

	/* Software charging enable control, active high (Gen2 CHGR_CFG2) */
	if (chip->gen->gen == QCOM_SMB_GEN2) {
		ret = regmap_update_bits(chip->regmap, chip->base + SMB_CHGR_CFG2,
					 SMB_CHG_EN_SRC_BIT |
					 SMB_CHG_EN_POLARITY_BIT, 0);
		if (ret)
			return ret;

		/* Configure DRP.DFP time */
		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_TAPER_TIMER_SEL_CFG_GEN2,
					 SMB_TYPEC_DRP_DFP_TIME_CFG_BIT,
					 SMB_TYPEC_DRP_DFP_TIME_CFG_BIT);
		if (ret)
			return ret;

		/* Disable h/w autonomous parallel charging control */
		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_MISC_CFG_GEN2,
					 SMB_STAT_PARALLEL_1400MA_EN_CFG_BIT, 0);
		if (ret)
			return ret;

		/* Configure Gen2 WiPower ZIN ICL registers if set in DT */
		ret = qcom_smb_gen2_config_wipower(chip);
		if (ret)
			return ret;
	} else {
		/* Gen5 fast-charge safety timer = 768 min */
		ret = regmap_write(chip->regmap,
				 chip->base + SMB_CHGR_FAST_CHG_SAFETY_GEN5,
				 SMB_FAST_CHG_SAFETY_768_MIN);
		if (ret)
			return ret;

		/* Disable DC input missing poller */
		if (!chip->gen->is_pmi632) {
			ret = regmap_update_bits(chip->regmap,
						 chip->base + SMB_DCIN_LOAD_CFG_GEN5,
						 SMB_INPUT_MISS_POLL_EN_BIT, 0);
			if (ret)
				return ret;
		}
	}

	/* Configure float charger options */
	switch (chip->float_option) {
	case 1:
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_OPTIONS_2_CFG,
				 SMB_FLOAT_OPTIONS_MASK, 0);
		break;
	case 2:
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_OPTIONS_2_CFG,
				 SMB_FLOAT_OPTIONS_MASK,
				 SMB_FORCE_FLOAT_SDP_BIT);
		break;
	case 3:
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_OPTIONS_2_CFG,
				 SMB_FLOAT_OPTIONS_MASK,
				 SMB_FLOAT_DIS_CHGING_BIT);
		break;
	case 4:
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_USBIN_OPTIONS_2_CFG,
				 SMB_FLOAT_OPTIONS_MASK,
				 SMB_SUSPEND_FLOAT_BIT);
		break;
	default:
		break;
	}

	/* Configure charge inhibit threshold */
	switch (chip->chg_inhibit_thr_mv) {
	case 50:
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_CHARGE_INHIBIT_THR_CFG,
				 SMB_CHARGE_INHIBIT_THR_MASK,
				 SMB_CHARGE_INHIBIT_50MV);
		break;
	case 100:
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_CHARGE_INHIBIT_THR_CFG,
				 SMB_CHARGE_INHIBIT_THR_MASK,
				 SMB_CHARGE_INHIBIT_100MV);
		break;
	case 200:
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_CHARGE_INHIBIT_THR_CFG,
				 SMB_CHARGE_INHIBIT_THR_MASK,
				 SMB_CHARGE_INHIBIT_200MV);
		break;
	case 300:
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_CHARGE_INHIBIT_THR_CFG,
				 SMB_CHARGE_INHIBIT_THR_MASK,
				 SMB_CHARGE_INHIBIT_300MV);
		break;
	default:
		if (chip->gen->gen == QCOM_SMB_GEN2)
			regmap_update_bits(chip->regmap,
					 chip->base + SMB_CHGR_CFG2,
					 SMB_CHARGER_INHIBIT_BIT, 0);
		break;
	}

	/* Auto-recharge SOC vs VBAT selection on Gen2 / Gen5 */
	if (chip->gen->gen == QCOM_SMB_GEN2) {
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_FG_UPDATE_CFG_2_SEL_GEN2,
				 SMB_SOC_LT_CHG_RECHG_SEL_BIT |
				 SMB_VBT_LT_CHG_RECHG_SEL_BIT,
				 chip->auto_recharge_soc ?
				 SMB_VBT_LT_CHG_RECHG_SEL_BIT :
				 SMB_SOC_LT_CHG_RECHG_SEL_BIT);
		if (chip->disable_stat_sw_override)
			regmap_update_bits(chip->regmap,
					 chip->base + SMB_STAT_CFG_GEN2,
					 SMB_STAT_SW_OVERRIDE_CFG_BIT, 0);
	} else {
		ret = qcom_smb5_configure_iterm(chip);
		if (ret)
			return ret;
		ret = qcom_smb5_configure_recharging(chip);
		if (ret)
			return ret;
	}

	/* Disable HW JEITA soft limits when SW JEITA is enabled */
	if (chip->jeita.cfg.sw_jeita_en) {
		qcom_smb_disable_hw_jeita(chip, true);
	} else {
		if (chip->has_jeita_soft_fcc) {
			u32 cold_red = chip->fcc_max_ua > chip->jeita_soft_fcc_ua[0] ?
				 chip->fcc_max_ua - chip->jeita_soft_fcc_ua[0] : 0;
			u32 hot_red = chip->fcc_max_ua > chip->jeita_soft_fcc_ua[1] ?
				 chip->fcc_max_ua - chip->jeita_soft_fcc_ua[1] : 0;

			if (chip->gen->gen == QCOM_SMB_GEN2) {
				u32 raw = min_t(u32, cold_red, 1575000) / 25000;

				regmap_write(chip->regmap,
					 chip->base + SMB_JEITA_CCCOMP_CFG_GEN2,
					 raw);
			} else {
				u32 cc_max = chip->gen->is_pmi632 ?
					     1575000 : 6375000;
				u32 hot_raw = min_t(u32, hot_red, cc_max) / 25000;
				u32 cold_raw = min_t(u32, cold_red, cc_max) / 25000;

				regmap_write(chip->regmap,
					 chip->base + SMB_JEITA_CCCOMP_CFG_HOT_GEN5,
					 hot_raw);
				regmap_write(chip->regmap,
					 chip->base + SMB_JEITA_CCCOMP_CFG_COLD_GEN5,
					 cold_raw);
			}
		}

		if (chip->has_jeita_soft_fv && chip->gen->gen == QCOM_SMB_GEN2) {
			u32 fv_red = chip->fv_max_uv > chip->jeita_soft_fv_uv[0] ?
				 chip->fv_max_uv - chip->jeita_soft_fv_uv[0] : 0;
			u32 step = chip->gen->fv.step_u ?: 7500;
			u32 raw = min_t(u32, fv_red / step, 0xff);

			regmap_write(chip->regmap,
				 chip->base + SMB_JEITA_FVCOMP_CFG, raw);
		}

		if (chip->gen->gen == QCOM_SMB_GEN5) {
			/* Program Gen5 HW JEITA thresholds if provided in DT */
			if (chip->has_jeita_hard_thlds)
				qcom_smb5_write_jeita_thlds(chip,
							 SMB_JEITA_HARD_THR_BASE_GEN5,
							 chip->jeita_hard_thlds);
			if (chip->has_jeita_soft_thlds)
				qcom_smb5_write_jeita_thlds(chip,
							 SMB_JEITA_SOFT_THR_BASE_GEN5,
							 chip->jeita_soft_thlds);
		}
	}

	/*
	 * Configure HVDCP enable/disable & autonomous HW INOV via HVDCP voters.
	 * If USBIN is already online at probe, keep autonomous HVDCP/QC
	 * negotiation disabled until status_work has let TCPM report whether a
	 * PD contract is active. Reconfiguring HVDCP/adapter allowance on a
	 * live 9 V PD contract can trip PM660 GP_FAULT0.
	 */
	online = 0;
	qcom_smb_get_usb_online(chip, &online);
	if (!online) {
		chip->hvdcp_pending = false;
		chip->hvdcp_deadline = 0;
		qcom_voter_vote(&chip->hvdcp_disable_indirect_voter, "DT",
				chip->hvdcp_disable,
				chip->hvdcp_disable ? 1 : 0);
		if (chip->hvdcp_disable)
			qcom_smb_set_adapter_allowance(chip, false);
	} else {
		qcom_voter_vote(&chip->hvdcp_disable_indirect_voter, "DT",
				true, 1);
		chip->hvdcp_pending = !chip->hvdcp_disable;
		chip->hvdcp_deadline = 0;
	}
	if (chip->gen->gen == QCOM_SMB_GEN5)
		qcom_voter_vote(&chip->hvdcp_hw_inov_dis_voter, "DT",
				!chip->hvdcp_autonomous &&
				!chip->hvdcp3_standalone_config,
				(!chip->hvdcp_autonomous &&
				 !chip->hvdcp3_standalone_config) ? 1 : 0);
	if (chip->hvdcp_disable) {
		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_USBIN_OPTIONS_1_CFG,
					 SMB_HVDCP_EN_BIT, 0);
		if (ret)
			return ret;
	}

	/* Configure hardware watchdog bark/bite/snarl timeout */
	if (chip->wd_bark_secs == 0) {
		regmap_write(chip->regmap,
			 chip->base + SMB_SNARL_BARK_BITE_WD_CFG, 0);
		regmap_write(chip->regmap, chip->base + SMB_WD_CFG, 0);
	} else {
		u32 secs = max_t(u32, chip->wd_bark_secs, SMB_MIN_WD_BARK_SECS);
		u8 wd_mask = SMB_BITE_WDOG_DIS_CHG_BIT |
			 SMB_BARK_WDOG_TIMEOUT_MASK |
			 SMB_BITE_WDOG_TIMEOUT_MASK;

		val = (ilog2(secs / SMB_MIN_WD_BARK_SECS) <<
		 SMB_BARK_WDOG_TIMEOUT_SHIFT) &
		 SMB_BARK_WDOG_TIMEOUT_MASK;
		val |= SMB_BITE_WDOG_TIMEOUT_8S;
		if (chip->gen->gen == QCOM_SMB_GEN5) {
			wd_mask |= SMB_SNARL_WDOG_TIMEOUT_MASK;
			val |= (chip->wd_snarl_cfg <<
				SMB_SNARL_WDOG_TIMEOUT_SHIFT) &
			 SMB_SNARL_WDOG_TIMEOUT_MASK;
		}
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_SNARL_BARK_BITE_WD_CFG,
				 wd_mask, val);
		regmap_update_bits(chip->regmap, chip->base + SMB_WD_CFG,
				 SMB_WATCHDOG_TRIGGER_AFP_BIT |
				 SMB_WDOG_TIMER_EN_ON_PLUGIN_BIT |
				 SMB_BARK_WDOG_INT_EN_BIT,
				 SMB_WDOG_TIMER_EN_ON_PLUGIN_BIT |
				 SMB_BARK_WDOG_INT_EN_BIT);
		regmap_write(chip->regmap, chip->base + SMB_BARK_BITE_WDOG_PET,
			 SMB_BARK_BITE_WDOG_PET_BIT);
	}

	/* AICL configuration: start from min, ADC per DT, rerun timer enabled if configured */
	regmap_update_bits(chip->regmap,
			 chip->base + SMB_USBIN_AICL_OPTIONS_CFG,
			 SMB_USBIN_AICL_START_MAX_BIT |
			 SMB_USBIN_AICL_RERUN_EN_BIT |
			 SMB_USBIN_AICL_ADC_EN_BIT |
			 SMB_USBIN_AICL_EN_BIT |
			 (chip->disable_suspend_on_collapse ?
			 SMB_SUSPEND_ON_COLLAPSE_BIT : 0),
			 SMB_USBIN_AICL_EN_BIT |
			 (chip->aicl_rerun_time_s ?
			 SMB_USBIN_AICL_RERUN_EN_BIT : 0) |
			 (chip->adc_based_aicl ? SMB_USBIN_AICL_ADC_EN_BIT : 0));
	if (chip->aicl_rerun_time_s) {
		u8 rerun_val = SMB_AICL_RERUN_TIME_12S_VAL;

		if (chip->aicl_rerun_time_s <= 3)
			rerun_val = SMB_AICL_RERUN_TIME_3S_VAL;
		else if (chip->aicl_rerun_time_s <= 12)
			rerun_val = SMB_AICL_RERUN_TIME_12S_VAL;
		else if (chip->aicl_rerun_time_s <= 45)
			rerun_val = SMB_AICL_RERUN_TIME_45S_VAL;
		else
			rerun_val = SMB_AICL_RERUN_TIME_180S_VAL;

		regmap_write(chip->regmap, chip->base + SMB_AICL_RERUN_TIME_CFG,
			 rerun_val);
	}

	/* Pre-charge current (Gen2) */
	if (chip->gen->has_precharge_reg && chip->precharge_ua) {
		u32 raw = min_t(u32, chip->precharge_ua / 25000, 0x3f);

		regmap_write(chip->regmap,
			 chip->base + SMB_PRE_CHARGE_CURRENT_CFG, raw);
	}

	/* Apply baseline DT ceilings via voters */
	qcom_voter_vote(&chip->fcc_voter, BATT_PROFILE_VOTER, true,
			chip->fcc_max_ua);
	qcom_voter_vote(&chip->fv_voter, BATT_PROFILE_VOTER, true,
			chip->fv_max_uv);
	qcom_voter_vote(&chip->icl_voter, "DT_MAX", true, chip->usb_icl_max_ua);
	if (chip->dc_icl_max_ua)
		qcom_voter_vote(&chip->dc_icl_voter, "DT_MAX", true,
				chip->dc_icl_max_ua);
	if (chip->batteryless)
		qcom_voter_vote(&chip->icl_voter, "BATTERYLESS", true, 0);
	qcom_voter_vote(&chip->chg_disable_voter, "INIT", false, 0);
	qcom_voter_rerun(&chip->chg_disable_voter);

	/* Rerun APSD if cable was already plugged in at boot and APSD didn't finish */
	if (!qcom_smb_get_usb_online(chip, &online) && online &&
	 !regmap_read(chip->regmap, chip->base + SMB_APSD_STATUS, &apsd_st) &&
	 !(apsd_st & SMB_APSD_DTC_STATUS_DONE_BIT))
		qcom_smb_rerun_apsd(chip);

	return 0;
}

static void qcom_smb_cancel_works(void *data)
{
	struct qcom_smb_chip *chip = data;

	cancel_delayed_work_sync(&chip->status_work);
	cancel_delayed_work_sync(&chip->jeita_work);
	cancel_delayed_work_sync(&chip->otg_ss_done_work);
	cancel_delayed_work_sync(&chip->boost_back_work);
	cancel_delayed_work_sync(&chip->chg_term_work);
	cancel_delayed_work_sync(&chip->usbov_dbc_work);
	cancel_delayed_work_sync(&chip->sw_therm_reg_work);
	cancel_delayed_work_sync(&chip->fcc_stepper_work);
	cancel_delayed_work_sync(&chip->hdc_clear_work);
	cancel_work_sync(&chip->otg_oc_work);
	cancel_work_sync(&chip->moisture_protection_work);
	scoped_guard(mutex, &chip->lock) {
		if (chip->fg_psy) {
			power_supply_put(chip->fg_psy);
			chip->fg_psy = NULL;
		}
		if (chip->pl_psy) {
			power_supply_put(chip->pl_psy);
			chip->pl_psy = NULL;
		}
	}
}

/* Module-global active chip reference for dormant-by-default Qnovo hooks */
static DEFINE_MUTEX(qcom_smb_active_lock);
static struct qcom_smb_chip *qcom_smb_active_chip;

static void qcom_smb_clear_active_chip(void *data)
{
	struct qcom_smb_chip *chip = data;

	guard(mutex)(&qcom_smb_active_lock);
	if (qcom_smb_active_chip == chip)
		qcom_smb_active_chip = NULL;
}

int qcom_smb_qnovo_set_pt_enable(bool enable)
{
	struct qcom_smb_chip *chip;
	int ret;

	guard(mutex)(&qcom_smb_active_lock);
	chip = qcom_smb_active_chip;
	if (!chip)
		return -ENODEV;

	if (chip->gen->gen != QCOM_SMB_GEN2)
		return 0;

	ret = regmap_update_bits(chip->regmap,
				 chip->base + SMB_QNOVO_PT_ENABLE_CMD,
				 SMB_QNOVO_PT_ENABLE_CMD_BIT,
				 enable ? SMB_QNOVO_PT_ENABLE_CMD_BIT : 0);
	if (!ret)
		chip->qnovo_pt_enable = enable;
	return ret;
}
EXPORT_SYMBOL_GPL(qcom_smb_qnovo_set_pt_enable);

int qcom_smb_qnovo_get_pt_enable(bool *enabled)
{
	struct qcom_smb_chip *chip;
	unsigned int val = 0;
	int ret;

	if (!enabled)
		return -EINVAL;

	guard(mutex)(&qcom_smb_active_lock);
	chip = qcom_smb_active_chip;
	if (!chip)
		return -ENODEV;

	if (chip->gen->gen != QCOM_SMB_GEN2) {
		*enabled = false;
		return 0;
	}

	ret = regmap_read(chip->regmap, chip->base + SMB_QNOVO_PT_ENABLE_CMD,
			 &val);
	if (ret)
		return ret;

	*enabled = !!(val & SMB_QNOVO_PT_ENABLE_CMD_BIT);
	return 0;
}
EXPORT_SYMBOL_GPL(qcom_smb_qnovo_get_pt_enable);

int qcom_smb_qnovo_set_fv_uv(int uv)
{
	struct qcom_smb_chip *chip;
	int ret;

	guard(mutex)(&qcom_smb_active_lock);
	chip = qcom_smb_active_chip;
	if (!chip)
		return -ENODEV;

	/* Exact 3e25fb716135 logic */
	if (uv == -EINVAL) {
		ret = qcom_voter_vote(&chip->fv_voter, BATT_PROFILE_VOTER, true,
				 chip->fv_max_uv);
		if (ret)
			return ret;
		return qcom_voter_vote(&chip->fv_voter, QNOVO_VOTER, false, 0);
	}

	ret = qcom_voter_vote(&chip->fv_voter, QNOVO_VOTER, true, uv);
	if (ret)
		return ret;
	return qcom_voter_vote(&chip->fv_voter, BATT_PROFILE_VOTER, false, 0);
}
EXPORT_SYMBOL_GPL(qcom_smb_qnovo_set_fv_uv);

int qcom_smb_qnovo_get_fv_uv(void)
{
	struct qcom_smb_chip *chip;

	guard(mutex)(&qcom_smb_active_lock);
	chip = qcom_smb_active_chip;
	if (!chip)
		return -ENODEV;

	return qcom_voter_get_client_vote(&chip->fv_voter, QNOVO_VOTER);
}
EXPORT_SYMBOL_GPL(qcom_smb_qnovo_get_fv_uv);

int qcom_smb_qnovo_set_fcc_ua(int ua)
{
	struct qcom_smb_chip *chip;
	int ret;

	guard(mutex)(&qcom_smb_active_lock);
	chip = qcom_smb_active_chip;
	if (!chip)
		return -ENODEV;

	/* Exact 3e25fb716135 logic */
	qcom_voter_vote(&chip->pl_disable_voter, PL_QNOVO_VOTER,
			ua != -EINVAL && ua < 2000000, 1);

	if (ua == -EINVAL) {
		ret = qcom_voter_vote(&chip->fcc_voter, BATT_PROFILE_VOTER,
				 true, chip->fcc_max_ua);
		if (ret)
			return ret;
		return qcom_voter_vote(&chip->fcc_voter, QNOVO_VOTER, false, 0);
	}

	ret = qcom_voter_vote(&chip->fcc_voter, QNOVO_VOTER, true, ua);
	if (ret)
		return ret;
	return qcom_voter_vote(&chip->fcc_voter, BATT_PROFILE_VOTER, false, 0);
}
EXPORT_SYMBOL_GPL(qcom_smb_qnovo_set_fcc_ua);

int qcom_smb_qnovo_get_fcc_ua(void)
{
	struct qcom_smb_chip *chip;

	guard(mutex)(&qcom_smb_active_lock);
	chip = qcom_smb_active_chip;
	if (!chip)
		return -ENODEV;

	return qcom_voter_get_client_vote(&chip->fcc_voter, QNOVO_VOTER);
}
EXPORT_SYMBOL_GPL(qcom_smb_qnovo_get_fcc_ua);

int qcom_smb_qnovo_set_chg_disable(bool disable)
{
	struct qcom_smb_chip *chip;

	guard(mutex)(&qcom_smb_active_lock);
	chip = qcom_smb_active_chip;
	if (!chip)
		return -ENODEV;

	return qcom_voter_vote(&chip->chg_disable_voter, QNOVO_VOTER,
			 disable, disable ? 1 : 0);
}
EXPORT_SYMBOL_GPL(qcom_smb_qnovo_set_chg_disable);

bool qcom_smb_qnovo_is_ok(void)
{
	struct qcom_smb_chip *chip;
	struct power_supply *fg_psy;
	unsigned int dc_st = 0, usb_il = 0;
	int usb_online = 0;
	bool dc_online = false;

	guard(mutex)(&qcom_smb_active_lock);
	chip = qcom_smb_active_chip;
	if (!chip || chip->batteryless)
		return false;

	qcom_smb_get_usb_online(chip, &usb_online);
	if (!regmap_read(chip->regmap, chip->base + SMB_DCIN_INT_RT_STS,
			 &dc_st))
		dc_online = !!(dc_st & SMB_DCIN_PLUGIN_RT_STS_BIT);

	if (!usb_online && !dc_online)
		return false;

	if (qcom_voter_get_effective(&chip->chg_disable_voter) > 0)
		return false;

	if (usb_online && !dc_online &&
	 !regmap_read(chip->regmap, chip->base + SMB_USBIN_CMD_IL, &usb_il) &&
	 (usb_il & SMB_USBIN_SUSPEND_BIT))
		return false;

	fg_psy = qcom_smb_get_fg_psy(chip);
	if (fg_psy) {
		union power_supply_propval pval = {};

		if (!power_supply_get_property(fg_psy,
					 POWER_SUPPLY_PROP_PRESENT,
					 &pval) &&
		 !pval.intval)
			return false;
	}

	return true;
}
EXPORT_SYMBOL_GPL(qcom_smb_qnovo_is_ok);

static void qcom_smb_disable_wake_irqs(void *data)
{
	struct qcom_smb_chip *chip = data;
	int i;

	for (i = 0; i < chip->num_wake_irqs; i++)
		disable_irq_wake(chip->wake_irqs[i]);
	chip->num_wake_irqs = 0;
}

static void qcom_smb_put_batt_info(void *data)
{
	struct qcom_smb_chip *chip = data;

	if (chip->usb_psy && chip->batt_info)
		power_supply_put_battery_info(chip->usb_psy, chip->batt_info);
}

static int qcom_smb_request_opt_irq(struct platform_device *pdev,
				 struct qcom_smb_chip *chip,
				 const char *name, irq_handler_t handler,
				 bool wake)
{
	int irq, ret;

	irq = platform_get_irq_byname_optional(pdev, name);
	if (irq == -ENXIO)
		return 0;
	if (irq < 0)
		return irq;

	ret = devm_request_threaded_irq(chip->dev, irq, NULL, handler,
					IRQF_ONESHOT, name, chip);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				 "Failed to request irq %s\n", name);

	if (!strcmp(name, "input-current-limiting"))
		chip->irq_limited = irq;
	else if (!strcmp(name, "high-duty-cycle"))
		chip->irq_hdc = irq;
	else if (!strcmp(name, "usbin-icl-change"))
		chip->irq_icl_change = irq;
	else if (!strcmp(name, "temp-change") ||
		 !strcmp(name, "temperature-change"))
		chip->irq_temp_change = irq;
	else if (!strcmp(name, "bat-temp"))
		chip->irq_bat_temp = irq;

	if (wake && chip->num_wake_irqs < ARRAY_SIZE(chip->wake_irqs)) {
		if (!enable_irq_wake(irq))
			chip->wake_irqs[chip->num_wake_irqs++] = irq;
	}

	return 0;
}

struct qcom_smb_irq_desc {
	const char *name;
	irq_handler_t handler;
	bool wake;
	bool gen5_only;
};

static const struct qcom_smb_irq_desc qcom_smb_irqs[] = {
	/* USBIN / DCIN plugin and source detection (Gen2 & Gen5 aliases) */
	{ "usb-plugin",			qcom_smb_plugin_irq,		true, false },
	{ "usbin-plugin",		qcom_smb_plugin_irq,		true, false },
	{ "dcin-plugin",		qcom_smb_dcin_plugin_irq,	true, false },
	{ "usbin-icl-change",		qcom_smb_icl_change_irq,	false, false },
	{ "chg-state-change",		qcom_smb_chg_notify_irq,	true, false },
	{ "usbin-source-change",	qcom_smb_source_change_irq,	true, false },
	{ "usbin-src-change",		qcom_smb_source_change_irq,	true, false },
	/* OTG fault / overcurrent (Gen2 & Gen5 aliases) */
	{ "otg-oc-hiccup",		qcom_smb_otg_oc_irq,		false, false },
	{ "otg-overcurrent",		qcom_smb_otg_oc_irq,		false, false },
	{ "otg-oc-dis-sw-sts",		qcom_smb_otg_oc_irq,		false, false },
	{ "otg-oc-disable-sw",		qcom_smb_otg_oc_irq,		false, false },
	{ "otg-fail",			qcom_smb_otg_oc_irq,		false, false },
	/* Watchdog (Gen2 does not use wdog-snarl; Gen5 uses it for SW therm reg) */
	{ "wdog-bark",			qcom_smb_wdog_bark_irq,		true, false },
	{ "wdog-snarl",			qcom_smb5_wdog_snarl_irq,	false, true },
	/* Input voltage / AICL / switcher status */
	{ "usbin-ov",			qcom_smb_usbin_ov_irq,		false, false },
	{ "usbin-uv",			qcom_smb_usbin_uv_irq,		true, false },
	{ "usbin-collapse",		qcom_smb_aicl_fail_irq,		false, false },
	{ "aicl-fail",			qcom_smb_aicl_fail_irq,		false, false },
	{ "aicl-done",			qcom_smb_chg_notify_irq,	false, false },
	{ "high-duty-cycle",		qcom_smb_input_limit_irq,	false, false },
	{ "input-current-limiting",	qcom_smb_input_limit_irq,	false, false },
	{ "switcher-power-ok",		qcom_smb_switcher_power_ok_irq,	false, false },
	/* Battery / charger faults and notifications */
	{ "bat-ov",			qcom_smb_bat_ov_irq,		false, false },
	{ "bat-temp",			qcom_smb_bat_temp_irq,		true, false },
	{ "bat-terminal-missing",	qcom_smb_fault_irq,		false, false },
	{ "bat-therm-or-id-missing",	qcom_smb_fault_irq,		false, false },
	{ "bat-ocp",			qcom_smb_fault_irq,		false, false },
	{ "vph-ov",			qcom_smb_fault_irq,		false, false },
	{ "chg-error",			qcom_smb_fault_irq,		false, false },
	{ "chgr-error",			qcom_smb_fault_irq,		false, false },
	{ "chg-term",			qcom_smb_chg_notify_irq,	true, false },
	{ "temp-change",		qcom_smb_bat_temp_irq,		false, false },
	{ "temperature-change",		qcom_smb_bat_temp_irq,		false, false },
	/* Gen5 moisture / water detection */
	{ "typec-water-detection",	qcom_smb5_moisture_irq,		true, true },
	{ "moisture-detection",		qcom_smb5_moisture_irq,		true, true },
	/* Gen5 SCHGM flash */
	{ "flash-ilim2",		qcom_smb5_flash_ilim2_irq,	false, true },
	{ "ilim2-s2",			qcom_smb5_flash_ilim2_irq,	false, true },
	{ "flash-state-change",		qcom_smb5_flash_state_irq,	false, true },
};

static int qcom_smb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct device_node *vbus_np;
	struct power_supply_config psy_cfg = {};
	struct regulator_config rcfg = {};
	struct qcom_smb_chip *chip;
	u32 uval;
	int ret;

	dev_dbg(dev, "qcom_smb_probe: start\n");

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	chip->gen = of_device_get_match_data(dev);
	if (!chip->gen)
		return -ENODEV;

	dev_dbg(dev, "qcom_smb_probe: gen=%s\n", chip->gen->name);

	chip->regmap = dev_get_regmap(dev->parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get parent regmap\n");

	ret = of_property_read_u32(np, "reg", &chip->base);
	if (ret)
		return dev_err_probe(dev, ret, "Missing charger reg base\n");

	dev_dbg(dev, "qcom_smb_probe: regmap/base ready (base=0x%x)\n",
		 chip->base);

	/* Parse DT hardware ceilings, clamped safely to silicon maximums */
	chip->disable_fcc_restriction =
		of_property_read_bool(np, "qcom,disable-fcc-restriction");
	chip->fcc_max_ua = chip->disable_fcc_restriction ?
			 chip->gen->fcc.max_u :
			 min_t(u32, 1500000, chip->gen->fcc.max_u);
	of_property_read_u32(np, "qcom,fcc-max-ua", &chip->fcc_max_ua);
	chip->fcc_max_ua = clamp(chip->fcc_max_ua, chip->gen->fcc.min_u,
				 chip->gen->fcc.max_u);

	chip->fv_max_uv = min_t(u32, 4350000, chip->gen->fv.max_u);
	of_property_read_u32(np, "qcom,fv-max-uv", &chip->fv_max_uv);
	chip->fv_max_uv = clamp(chip->fv_max_uv, chip->gen->fv.min_u,
				chip->gen->fv.max_u);

	chip->usb_icl_max_ua = min_t(u32, 1500000, chip->gen->usb_icl.max_u);
	of_property_read_u32(np, "qcom,usb-icl-ua", &chip->usb_icl_max_ua);
	chip->usb_icl_max_ua = clamp(chip->usb_icl_max_ua,
				 chip->gen->usb_icl.min_u,
				 chip->gen->usb_icl.max_u);

	of_property_read_u32(np, "qcom,dc-icl-ua", &chip->dc_icl_max_ua);
	of_property_read_u32(np, "qcom,wipower-max-uw", &chip->wipower_max_uw);
	chip->adc_based_aicl = of_property_read_bool(np, "qcom,adc-based-aicl");
	chip->hvdcp_autonomous =
		of_property_read_bool(np, "qcom,hvdcp-autonomous-enable");
	if (!of_property_read_u32_array(np, "qcom,jeita-hard-thresholds",
					chip->jeita_hard_thlds, 2))
		chip->has_jeita_hard_thlds = true;
	if (!of_property_read_u32_array(np, "qcom,jeita-soft-thresholds",
					chip->jeita_soft_thlds, 2))
		chip->has_jeita_soft_thlds = true;
	if (!of_property_read_u32_array(np, "qcom,jeita-soft-hys-thresholds",
					chip->jeita_soft_hys_thlds, 2))
		chip->has_jeita_soft_hys_thlds = true;
	if (!of_property_read_u32_array(np, "qcom,jeita-soft-fcc-ua",
					chip->jeita_soft_fcc_ua, 2))
		chip->has_jeita_soft_fcc = true;
	if (!of_property_read_u32_array(np, "qcom,jeita-soft-fv-uv",
					chip->jeita_soft_fv_uv, 2))
		chip->has_jeita_soft_fv = true;

	chip->aicl_rerun_time_s = 12;
	of_property_read_u32(np, "qcom,aicl-rerun-time-s",
			 &chip->aicl_rerun_time_s);
	chip->aicl_5v_threshold_mv = SMB_AICL_5V_MIN_MV;
	chip->aicl_cont_threshold_mv = SMB_AICL_5V_MIN_MV;

	chip->precharge_ua = 500000;
	of_property_read_u32(np, "qcom,precharge-ua", &chip->precharge_ua);
	of_property_read_u32(np, "qcom,wd-bark-time-secs", &chip->wd_bark_secs);
	chip->wd_snarl_cfg = SMB_DEFAULT_WD_SNARL_8S;
	of_property_read_u32(np, "qcom,wd-snarl-time-config",
			 &chip->wd_snarl_cfg);
	chip->wd_snarl_cfg = min_t(u32, chip->wd_snarl_cfg, 7);
	of_property_read_u32(np, "qcom,float-option", &chip->float_option);
	of_property_read_u32(np, "qcom,chg-inhibit-threshold-mv",
			 &chip->chg_inhibit_thr_mv);

	chip->auto_recharge_vbat_mv = -EINVAL;
	{
		u32 rechg_mv = 0;

		if (!of_property_read_u32(np, "qcom,auto-recharge-vbat-mv",
					 &rechg_mv))
			chip->auto_recharge_vbat_mv = (int)rechg_mv;
	}

	chip->chg_term_src = SMB_ITERM_SRC_UNSPECIFIED;
	of_property_read_u32(np, "qcom,chg-term-src", &chip->chg_term_src);
	of_property_read_s32(np, "qcom,chg-term-current-ma",
			 &chip->chg_term_hi_ma);
	if (chip->chg_term_src == SMB_ITERM_SRC_ADC)
		of_property_read_s32(np, "qcom,chg-term-base-current-ma",
				 &chip->chg_term_lo_ma);

	chip->hvdcp2_max_icl_ua = SMB_DEFAULT_HVDCP2_ICL_UA;
	of_property_read_u32(np, "qcom,hvdcp2-max-icl-ua",
			 &chip->hvdcp2_max_icl_ua);
	chip->hvdcp3_max_icl_ua = SMB_DEFAULT_HVDCP3_ICL_UA;
	of_property_read_u32(np, "qcom,hvdcp3-max-icl-ua",
			 &chip->hvdcp3_max_icl_ua);
	chip->qc4_max_icl_ua = SMB_DEFAULT_QC4_ICL_UA;
	of_property_read_u32(np, "qcom,qc4-max-icl-ua",
			 &chip->qc4_max_icl_ua);
	chip->hvdcp3_standalone_config =
		of_property_read_bool(np, "qcom,hvdcp3-standalone-config");

	chip->hw_die_temp_mitigation =
		of_property_read_bool(np, "qcom,hw-die-temp-mitigation");
	chip->hw_skin_temp_mitigation =
		of_property_read_bool(np, "qcom,hw-skin-temp-mitigation");
	chip->hw_connector_mitigation =
		of_property_read_bool(np, "qcom,hw-connector-mitigation");
	chip->en_skin_therm_mitigation =
		of_property_read_bool(np, "qcom,en-skin-therm-mitigation");
	chip->charger_temp_max = -EINVAL;
	of_property_read_s32(np, "qcom,charger-temp-max",
			 &chip->charger_temp_max);

	chip->min_freq_khz = chip->gen->freq_min_khz;
	chip->max_freq_khz = chip->gen->freq_max_khz;
	of_property_read_u32(np, "qcom,min-freq-khz", &chip->min_freq_khz);
	of_property_read_u32(np, "qcom,max-freq-khz", &chip->max_freq_khz);
	chip->min_freq_khz = clamp(chip->min_freq_khz, chip->gen->freq_min_khz,
				 chip->gen->freq_max_khz);
	chip->max_freq_khz = clamp(chip->max_freq_khz, chip->min_freq_khz,
				 chip->gen->freq_max_khz);
	of_property_read_u32(np, "qcom,boost-threshold-ua",
			 &chip->boost_threshold_ua);
	chip->boost_threshold_inclusive =
		of_property_read_bool(np, "qcom,boost-threshold-inclusive");
	chip->freq_above_otg_threshold = chip->max_freq_khz;
	chip->freq_below_otg_threshold = chip->min_freq_khz;
	of_property_read_u32(np, "qcom,freq-above-otg-threshold",
			 &chip->freq_above_otg_threshold);
	of_property_read_u32(np, "qcom,freq-below-otg-threshold",
			 &chip->freq_below_otg_threshold);

	chip->fcc_stepper_enable = of_property_read_bool(np,
							 "qcom,fcc-stepping-enable");
	chip->fcc_step_size_ua = SMB_DEFAULT_FCC_STEP_SIZE_UA;
	of_property_read_u32(np, "qcom,fcc-step-size-ua",
			 &chip->fcc_step_size_ua);
	if (!chip->fcc_step_size_ua)
		chip->fcc_step_size_ua = SMB_DEFAULT_FCC_STEP_SIZE_UA;
	chip->fcc_step_delay_ms = SMB_DEFAULT_FCC_STEP_DELAY_MS;
	of_property_read_u32(np, "qcom,fcc-step-delay-ms",
			 &chip->fcc_step_delay_ms);
	if (!chip->fcc_step_delay_ms)
		chip->fcc_step_delay_ms = SMB_DEFAULT_FCC_STEP_DELAY_MS;
	chip->disable_sw_therm_reg =
		of_property_read_bool(np, "qcom,disable-sw-thermal-regulation");
	chip->disable_stat_sw_override =
		of_property_read_bool(np, "qcom,disable-stat-sw-override");
	chip->sw_therm_icl_ua = -EINVAL;

	chip->hvdcp_disable = of_property_read_bool(np, "qcom,hvdcp-disable");
	chip->auto_recharge_soc_pct = -EINVAL;
	if (!of_property_read_u32(np, "qcom,auto-recharge-soc", &uval) &&
	    uval <= 100) {
		chip->auto_recharge_soc = true;
		chip->auto_recharge_soc_pct = uval;
	} else {
		chip->auto_recharge_soc = of_property_read_bool(np,
								"qcom,auto-recharge-soc");
	}
	chip->disable_suspend_on_collapse =
		of_property_read_bool(np, "qcom,disable-suspend-on-collapse");
	chip->batteryless = of_property_read_bool(np, "qcom,batteryless-platform");
	chip->suspend_input_on_debug_batt =
		of_property_read_bool(np, "qcom,suspend-input-on-debug-batt");
	chip->fake_chg_status_on_debug_batt =
		of_property_read_bool(np, "qcom,fake-chg-status-on-debug-batt");

	chip->otg_max_ua = min_t(u32, 500000, chip->gen->otg_cl.max_u);
	of_property_read_u32(np, "qcom,otg-cl-ua", &chip->otg_max_ua);
	chip->otg_max_ua = clamp(chip->otg_max_ua, chip->gen->otg_cl.min_u,
				 chip->gen->otg_cl.max_u);
	chip->otg_delay_ms = SMB_OTG_DEFAULT_DEGLITCH_MS;
	of_property_read_u32(np, "qcom,otg-deglitch-time-ms",
			 &chip->otg_delay_ms);
	chip->otg_vbus_linger_ms = SMB_OTG_LINGER_DEFAULT_MS;
	of_property_read_u32(np, "qcom,otg-vbus-linger-ms",
			 &chip->otg_vbus_linger_ms);
	of_property_read_u32(np, "qcom,otg-vsafe5v-timeout-ms",
			 &chip->otg_vsafe5v_timeout_ms);
	chip->disable_otg_oc_hiccup =
		of_property_read_bool(np, "qcom,disable-otg-oc-hiccup");

	chip->flash_derating_soc = -EINVAL;
	if (!of_property_read_u32(np, "qcom,flash-derating-soc", &uval) &&
	 uval <= 100)
		chip->flash_derating_soc = (uval * 255) / 100;

	chip->flash_disable_soc = -EINVAL;
	if (!of_property_read_u32(np, "qcom,flash-disable-soc", &uval) &&
	 uval <= 100)
		chip->flash_disable_soc = (uval * 255) / 100;

	chip->flash_headroom_mode = -EINVAL;
	if (!of_property_read_u32(np, "qcom,headroom-mode", &uval) &&
	 uval <= SMB5_FLASH_HEADROOM_ADAPTIVE)
		chip->flash_headroom_mode = uval;

	/* Parse step-charging / SW JEITA / thermal mitigation from DT */
	chip->jeita.step_index = -1;
	chip->jeita.jeita_fcc_index = -1;
	chip->jeita.jeita_fv_index = -1;
	chip->jeita.jeita_last_update_temp = INT_MIN;
	ret = qcom_jeita_parse_dt(dev, np, &chip->jeita.cfg);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to parse JEITA DT\n");

	/* Optional ADC channels (strictly actual hardware ADC channels only) */
	chip->usbin_i_chan = devm_iio_channel_get(dev, "usbin_i");
	if (IS_ERR(chip->usbin_i_chan) && PTR_ERR(chip->usbin_i_chan) == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	chip->usbin_v_chan = devm_iio_channel_get(dev, "usbin_v");
	if (IS_ERR(chip->usbin_v_chan) && PTR_ERR(chip->usbin_v_chan) == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	chip->die_temp_chan = devm_iio_channel_get(dev, "die_temp");
	if (IS_ERR(chip->die_temp_chan) && PTR_ERR(chip->die_temp_chan) == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	chip->conn_temp_chan = devm_iio_channel_get(dev, "conn_temp");
	if (IS_ERR(chip->conn_temp_chan) && PTR_ERR(chip->conn_temp_chan) == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	chip->skin_temp_chan = devm_iio_channel_get(dev, "skin_temp");
	if (IS_ERR(chip->skin_temp_chan) && PTR_ERR(chip->skin_temp_chan) == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	chip->sbux_chan = devm_iio_channel_get(dev, "sbux");
	if (IS_ERR(chip->sbux_chan) && PTR_ERR(chip->sbux_chan) == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	chip->pl_disabled = true;

	mutex_init(&chip->lock);
	mutex_init(&chip->sec_lock);
	mutex_init(&chip->otg_lock);
	mutex_init(&chip->fcc_step_lock);
	qcom_storm_watch_init(&chip->boost_back_storm,
			 SMB_BOOST_BACK_UNVOTE_MS,
			 SMB_BOOST_BACK_STORM_COUNT, true);
	qcom_storm_watch_init(&chip->usbin_uv_storm, 1000, 3, true);
	INIT_WORK(&chip->otg_oc_work, qcom_smb_otg_oc_work);
	INIT_WORK(&chip->moisture_protection_work,
		 qcom_smb_moisture_protection_work);
	INIT_DELAYED_WORK(&chip->otg_ss_done_work, qcom_smb_otg_ss_done_work);
	INIT_DELAYED_WORK(&chip->boost_back_work, qcom_smb_boost_back_work);
	INIT_DELAYED_WORK(&chip->chg_term_work, qcom_smb_chg_term_work);
	INIT_DELAYED_WORK(&chip->usbov_dbc_work, qcom_smb_usbov_dbc_work);
	INIT_DELAYED_WORK(&chip->sw_therm_reg_work, qcom_smb_sw_therm_reg_work);
	INIT_DELAYED_WORK(&chip->fcc_stepper_work, qcom_smb_fcc_stepper_work);
	INIT_DELAYED_WORK(&chip->hdc_clear_work, qcom_smb_hdc_clear_work);
	INIT_DELAYED_WORK(&chip->status_work, qcom_smb_status_work);
	INIT_DELAYED_WORK(&chip->jeita_work, qcom_smb_jeita_work);

	ret = devm_qcom_voter_init(dev, &chip->fcc_main_voter, "FCC_MAIN",
				 QCOM_VOTE_MIN, qcom_smb_fcc_main_vote_cb,
				 chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->fcc_voter, "FCC", QCOM_VOTE_MIN,
				 qcom_smb_fcc_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->fv_voter, "FV", QCOM_VOTE_MIN,
				 qcom_smb_fv_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->icl_voter, "USB_ICL",
				 QCOM_VOTE_MIN, qcom_smb_icl_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->dc_icl_voter, "DC_ICL",
				 QCOM_VOTE_MIN, qcom_smb_dc_icl_vote_cb,
				 chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->dc_suspend_voter, "DC_SUSPEND",
				 QCOM_VOTE_OR, qcom_smb_dc_suspend_vote_cb,
				 chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->smb_override_voter,
				 "SMB_EN_OVERRIDE", QCOM_VOTE_OR,
				 qcom_smb_override_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->chg_disable_voter, "CHG_DISABLE",
				 QCOM_VOTE_OR, qcom_smb_chg_disable_vote_cb,
				 chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->awake_voter, "AWAKE",
				 QCOM_VOTE_OR, qcom_smb_awake_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->apsd_disable_voter,
				 "APSD_DISABLE", QCOM_VOTE_OR,
				 qcom_smb_apsd_disable_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->hvdcp_hw_inov_dis_voter,
				 "HVDCP_HW_INOV_DIS", QCOM_VOTE_OR,
				 qcom_smb_hvdcp_hw_inov_dis_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->hvdcp_enable_voter,
				 "HVDCP_ENABLE", QCOM_VOTE_OR,
				 qcom_smb_hvdcp_enable_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->hvdcp_disable_indirect_voter,
				 "HVDCP_DISABLE_INDIRECT", QCOM_VOTE_OR,
				 qcom_smb_hvdcp_disable_indirect_vote_cb,
				 chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->limited_irq_disable_voter,
				 "USB_LIMITED_IRQ_DISABLE", QCOM_VOTE_OR,
				 qcom_smb_limited_irq_dis_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->hdc_irq_disable_voter,
				 "USB_HDC_IRQ_DISABLE", QCOM_VOTE_OR,
				 qcom_smb_hdc_irq_dis_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->icl_irq_disable_voter,
				 "USB_ICL_IRQ_DISABLE", QCOM_VOTE_OR,
				 qcom_smb_icl_irq_dis_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->temp_change_irq_disable_voter,
				 "TEMP_CHANGE_IRQ_DISABLE", QCOM_VOTE_OR,
				 qcom_smb_temp_change_irq_dis_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->bat_temp_irq_disable_voter,
				 "BAT_TEMP_IRQ_DISABLE", QCOM_VOTE_OR,
				 qcom_smb_bat_temp_irq_dis_vote_cb, chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->cp_ilim_voter, "CP_ILIM",
				 QCOM_VOTE_MIN, qcom_smb_cp_ilim_vote_cb,
				 chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->cp_disable_voter, "CP_DISABLE",
				 QCOM_VOTE_OR, qcom_smb_cp_disable_vote_cb,
				 chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->pl_disable_voter, "PL_DISABLE",
				 QCOM_VOTE_OR, qcom_smb_pl_disable_vote_cb,
				 chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->pl_awake_voter, "PL_AWAKE",
				 QCOM_VOTE_OR, qcom_smb_pl_awake_vote_cb,
				 chip);
	if (ret)
		return ret;
	ret = devm_qcom_voter_init(dev, &chip->pl_enable_indirect_voter,
				 "PL_ENABLE_INDIRECT", QCOM_VOTE_OR,
				 qcom_smb_pl_enable_indirect_vote_cb, chip);
	if (ret)
		return ret;

	/* Parallel / CP hooks stay dormant until an external slave enables them */
	qcom_voter_vote(&chip->pl_disable_voter, "PARALLEL_PSY", true, 1);
	qcom_voter_vote(&chip->pl_disable_voter, "PL_INDIRECT", true, 1);
	qcom_voter_vote(&chip->cp_disable_voter, "CP_SLAVE", true, 1);

	platform_set_drvdata(pdev, chip);

	dev_dbg(dev, "qcom_smb_probe: initializing hardware\n");
	ret = qcom_smb_init_hw(chip);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init SMB hardware\n");
	dev_dbg(dev, "qcom_smb_probe: hardware initialized\n");

	/* Register OTG VBUS regulator if child node is present */
	vbus_np = of_get_child_by_name(np, "vbus");
	if (vbus_np) {
		u32 max_ua = 0;

		if (!of_property_read_u32(vbus_np, "regulator-max-microamp",
					 &max_ua) && max_ua > 0) {
			chip->otg_max_ua = clamp(max_ua,
						 chip->gen->otg_cl.min_u,
						 chip->gen->otg_cl.max_u);
		}

		rcfg.dev = dev;
		rcfg.driver_data = chip;
		rcfg.of_node = vbus_np;
		rcfg.init_data = of_get_regulator_init_data(dev, vbus_np,
							 &qcom_smb_vbus_desc);
		chip->vbus_rdev = devm_regulator_register(dev,
							 &qcom_smb_vbus_desc,
							 &rcfg);
		of_node_put(vbus_np);
		if (IS_ERR(chip->vbus_rdev))
			return dev_err_probe(dev, PTR_ERR(chip->vbus_rdev),
					 "Failed to register VBUS regulator\n");
		dev_dbg(dev, "qcom_smb_probe: VBUS regulator registered (otg_max=%u uA)\n",
			 chip->otg_max_ua);
	} else {
		dev_warn(dev, "qcom_smb_probe: no vbus child node; OTG regulator disabled\n");
	}

	static char * const qcom_smb_supplied_to[] = { "qcom-battery" };

	psy_cfg.drv_data = chip;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.supplied_to = (char **)qcom_smb_supplied_to;
	psy_cfg.num_supplicants = ARRAY_SIZE(qcom_smb_supplied_to);
	dev_dbg(dev, "qcom_smb_probe: registering USB power supply\n");
	chip->usb_psy = devm_power_supply_register(dev, &qcom_smb_psy_desc,
						 &psy_cfg);
	if (IS_ERR(chip->usb_psy))
		return dev_err_probe(dev, PTR_ERR(chip->usb_psy),
				 "Failed to register USB power supply\n");
	dev_dbg(dev, "qcom_smb_probe: USB power supply registered\n");

	ret = power_supply_get_battery_info(chip->usb_psy, &chip->batt_info);
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "Failed to parse monitored-battery\n");
	if (!ret) {
		ret = devm_add_action_or_reset(dev, qcom_smb_put_batt_info,
					 chip);
		if (ret)
			return ret;
	}

	/*
	 * Register work cancellation AFTER psy/regulator registration and BEFORE
	 * IRQ requests so devm LIFO teardown frees IRQs first, then cancels all
	 * works synchronously, and only then unregisters psy/regulator.
 */
	ret = devm_add_action_or_reset(dev, qcom_smb_cancel_works, chip);
	if (ret)
		return ret;

	devm_device_init_wakeup(dev);

	dev_dbg(dev, "qcom_smb_probe: requesting optional IRQs\n");
	/* Request optional IRQs (never claims Type-C CC/PD PHY IRQs) */
	for (unsigned int i = 0; i < ARRAY_SIZE(qcom_smb_irqs); i++) {
		const struct qcom_smb_irq_desc *irq_desc = &qcom_smb_irqs[i];

		if (irq_desc->gen5_only && chip->gen->gen != QCOM_SMB_GEN5)
			continue;

		ret = qcom_smb_request_opt_irq(pdev, chip, irq_desc->name,
					 irq_desc->handler,
					 irq_desc->wake);
		if (ret) {
			qcom_smb_disable_wake_irqs(chip);
			return ret;
		}
	}

	/* Disable wake IRQs BEFORE devm frees the IRQs (LIFO order) */
	ret = devm_add_action_or_reset(dev, qcom_smb_disable_wake_irqs, chip);
	if (ret)
		return ret;

	scoped_guard(mutex, &qcom_smb_active_lock)
		qcom_smb_active_chip = chip;
	ret = devm_add_action_or_reset(dev, qcom_smb_clear_active_chip, chip);
	if (ret)
		return ret;

	dev_dbg(dev, "qcom_smb_probe: starting status work and completing\n");
	schedule_delayed_work(&chip->status_work, 0);

	dev_info(dev, "Initialized %s (gen%d, fcc=%u uA, fv=%u uV, icl=%u uA, otg=%u uA)\n",
		 chip->gen->name, chip->gen->gen, chip->fcc_max_ua,
		 chip->fv_max_uv, chip->usb_icl_max_ua, chip->otg_max_ua);

	return 0;
}

static int qcom_smb_suspend(struct device *dev)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);

	WRITE_ONCE(chip->suspending, true);
	cancel_delayed_work_sync(&chip->status_work);
	cancel_delayed_work_sync(&chip->jeita_work);
	cancel_delayed_work_sync(&chip->sw_therm_reg_work);
	cancel_delayed_work_sync(&chip->chg_term_work);
	cancel_delayed_work_sync(&chip->fcc_stepper_work);
	return 0;
}

static int qcom_smb_resume(struct device *dev)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	int online = 0;

	WRITE_ONCE(chip->suspending, false);
	qcom_smb_get_usb_online(chip, &online);

	if (online) {
		if (chip->jeita.cfg.step_chg_en || chip->jeita.cfg.sw_jeita_en)
			mod_delayed_work(system_percpu_wq, &chip->jeita_work,
					 msecs_to_jiffies(SMB_JEITA_POLL_MS));
		if ((chip->gen->wa_flags & SMB_WA_SW_THERM_REG) &&
		 !chip->disable_sw_therm_reg)
			mod_delayed_work(system_percpu_wq,
					 &chip->sw_therm_reg_work,
					 msecs_to_jiffies(SMB_THERM_REG_RECHECK_8S_MS));
		if (chip->gen->wa_flags & SMB_WA_CHG_TERMINATION)
			mod_delayed_work(system_percpu_wq,
					 &chip->chg_term_work, 0);
	}

	/* Pending work was cancelled across suspend; refresh all state. */
	mod_delayed_work(system_percpu_wq, &chip->status_work, 0);
	if (chip->fcc_stepper_enable &&
	    READ_ONCE(chip->fcc_current_ua) < READ_ONCE(chip->fcc_target_ua))
		mod_delayed_work(system_percpu_wq, &chip->fcc_stepper_work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(qcom_smb_pm_ops, qcom_smb_suspend, qcom_smb_resume);

static void qcom_smb_shutdown(struct platform_device *pdev)
{
	struct qcom_smb_chip *chip = platform_get_drvdata(pdev);

	if (!chip)
		return;

	/* Force HVDCP back to 5V and re-enable APSD for clean next boot */
	regmap_update_bits(chip->regmap, chip->base + SMB_USBIN_OPTIONS_1_CFG,
			   SMB_HVDCP_AUTONOMOUS_EN_BIT | SMB_AUTO_SRC_DETECT_BIT,
			   SMB_AUTO_SRC_DETECT_BIT);
	regmap_write(chip->regmap, chip->base + SMB_CMD_HVDCP_2,
		     SMB_HVDCP_FORCE_5V_BIT);

	/* Disable SMB_EN charge-pump command bit on shutdown */
	if (chip->gen->gen == QCOM_SMB_GEN5)
		regmap_update_bits(chip->regmap,
				 chip->base + SMB_MISC_SMB_EN_CMD_GEN5,
				 SMB_EN_CP_CMD_BIT, 0);
}

static const struct of_device_id qcom_smb_match_table[] = {
	{ .compatible = "qcom,pmi8998-smb2", .data = &qcom_smb2_pmi8998_data },
	{ .compatible = "qcom,pm660-smb2", .data = &qcom_smb2_pm660_data },
	{ .compatible = "qcom,pm8150b-smb5", .data = &qcom_smb5_pm8150b_data },
	{ .compatible = "qcom,pm7250b-smb5", .data = &qcom_smb5_pm8150b_data },
	{ .compatible = "qcom,pm6150-smb5", .data = &qcom_smb5_pm6150_data },
	{ .compatible = "qcom,pmi632-smb5", .data = &qcom_smb5_pmi632_data },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_smb_match_table);

static struct platform_driver qcom_smb_driver = {
	.probe = qcom_smb_probe,
	.shutdown = qcom_smb_shutdown,
	.driver = {
		.name = "qcom-smb-common",
		.of_match_table = qcom_smb_match_table,
		.dev_groups = qcom_smb_sysfs_groups,
		.pm = pm_sleep_ptr(&qcom_smb_pm_ops),
	},
};
module_platform_driver(qcom_smb_driver);

MODULE_AUTHOR("Aman <duckyduckg65@gmail.com>");
MODULE_DESCRIPTION("Qualcomm PMIC Unified SMB Gen2/Gen5 Charger Driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
