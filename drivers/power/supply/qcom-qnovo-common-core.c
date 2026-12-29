// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qualcomm PMIC unified Qnovo Gen2 (PMI8998, PM660) and Gen5 (PM8150B,
 * PM7250B) pulse-charging engine core driver.
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/string.h>

#include "qcom-qnovo-common.h"

static bool qnovo2_is_secure(u16 addr)
{
	return addr >= 0x40;
}

int qcom_qnovo_read(struct qcom_qnovo_chip *chip, u16 addr, u8 *buf, int len)
{
	return regmap_bulk_read(chip->regmap, chip->base + addr, buf, len);
}

int qcom_qnovo_masked_write(struct qcom_qnovo_chip *chip, u16 addr, u8 mask,
			 u8 val)
{
	int rc;

	if (!chip->gen->secure_access)
		return regmap_update_bits(chip->regmap, chip->base + addr,
					 mask, val);

	guard(mutex)(&chip->write_lock);
	if (qnovo2_is_secure(addr)) {
		rc = regmap_write(chip->regmap,
				 ((chip->base + addr) & ~0xFFU) |
				 QNOVO2_SEC_ACCESS,
				 QNOVO2_SEC_ACCESS_KEY);
		if (rc < 0)
			return rc;
	}

	return regmap_update_bits(chip->regmap, chip->base + addr, mask, val);
}

int qcom_qnovo_write(struct qcom_qnovo_chip *chip, u16 addr, const u8 *buf,
		 int len)
{
	int i, rc;

	if (!chip->gen->secure_access)
		return regmap_bulk_write(chip->regmap, chip->base + addr,
					 buf, len);

	guard(mutex)(&chip->write_lock);
	if (!qnovo2_is_secure(addr) && !qnovo2_is_secure(addr + len))
		return regmap_bulk_write(chip->regmap, chip->base + addr,
					 buf, len);

	for (i = 0; i < len; i++) {
		u16 cur = addr + i;

		if (qnovo2_is_secure(cur)) {
			rc = regmap_write(chip->regmap,
					 ((chip->base + cur) & ~0xFFU) |
					 QNOVO2_SEC_ACCESS,
					 QNOVO2_SEC_ACCESS_KEY);
			if (rc < 0)
				return rc;
		}
		rc = regmap_write(chip->regmap, chip->base + cur, buf[i]);
		if (rc < 0)
			return rc;
	}

	return 0;
}

static bool qnovo_is_batt_available(struct qcom_qnovo_chip *chip)
{
	if (!chip->batt_psy)
		chip->batt_psy = power_supply_get_by_name("qcom-battery");
	if (!chip->batt_psy)
		chip->batt_psy = power_supply_get_by_name("battery");

	return chip->batt_psy != NULL;
}

static bool qnovo_is_usb_available(struct qcom_qnovo_chip *chip)
{
	if (!chip->usb_psy)
		chip->usb_psy = power_supply_get_by_name("qcom-smb-charger");
	if (!chip->usb_psy)
		chip->usb_psy = power_supply_get_by_name("usb");

	return chip->usb_psy != NULL;
}

static bool qnovo_is_dc_available(struct qcom_qnovo_chip *chip)
{
	if (!chip->dc_psy)
		chip->dc_psy = power_supply_get_by_name("dc");

	return chip->dc_psy != NULL;
}

int qcom_qnovo_get_batt_prop(struct qcom_qnovo_chip *chip,
			 enum power_supply_property prop, int *val)
{
	union power_supply_propval pval = { 0 };
	int rc;

	if (!qnovo_is_batt_available(chip))
		return -ENODEV;

	rc = power_supply_get_property(chip->batt_psy, prop, &pval);
	if (rc < 0)
		return rc;

	*val = pval.intval;
	return 0;
}

int qcom_qnovo_batt_psy_update(struct qcom_qnovo_chip *chip, bool disable)
{
	int rc = 0;

	if (chip->fv_uv_request != -EINVAL) {
		int fv = disable ? -EINVAL : chip->fv_uv_request;

		rc = qcom_smb_qnovo_set_fv_uv(fv);
		if (rc < 0 && rc != -ENODEV) {
			dev_err(chip->dev, "Couldn't set qnovo FV %d: %d\n",
				fv, rc);
			return rc;
		}
	}

	if (chip->fcc_ua_request != -EINVAL) {
		int fcc = disable ? -EINVAL : chip->fcc_ua_request;

		rc = qcom_smb_qnovo_set_fcc_ua(fcc);
		if (rc < 0 && rc != -ENODEV) {
			dev_err(chip->dev, "Couldn't set qnovo FCC %d: %d\n",
				fcc, rc);
			return rc;
		}
	}

	return 0;
}

void qcom_qnovo_pe_ctrl2_written(struct qcom_qnovo_chip *chip, u8 val)
{
	if (chip->gen->gen != QCOM_QNOVO_GEN2)
		return;

	if (qcom_voter_get_effective(&chip->disable_voter) == 0)
		qcom_qnovo_vote_or(&chip->auto_esr_voter,
				 QNOVO_REG_WRITE_VOTER, val == 0);
}

static int qnovo_disable_cb(struct qcom_power_voter *voter, void *data,
			 int disable, const char *client)
{
	struct qcom_qnovo_chip *chip = data;
	bool pt_enabled = false;
	int rc;

	if (chip->gen->gen == QCOM_QNOVO_GEN2) {
		rc = qcom_smb_qnovo_set_pt_enable(!disable);
		if (rc < 0 && rc != -ENODEV) {
			dev_err(chip->dev, "Couldn't set SMB qnovo enable=%d: %d\n",
				!disable, rc);
			return rc;
		}

		if (!disable && qcom_smb_qnovo_get_pt_enable(&pt_enabled) == 0 &&
		    !pt_enabled)
			dev_dbg(chip->dev, "SMB qnovo PT enable not yet latched\n");

		qcom_qnovo_vote_or(&chip->auto_esr_voter,
				   QNOVO_OVERALL_VOTER, !!disable);
	}

	qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_OVERALL_VOTER, !!disable);

	return qcom_qnovo_batt_psy_update(chip, !!disable);
}

static int qnovo_pt_dis_cb(struct qcom_power_voter *voter, void *data,
			 int disable, const char *client)
{
	struct qcom_qnovo_chip *chip = data;
	int rc;

	if (chip->gen->gen == QCOM_QNOVO_GEN2) {
		if (disable) {
			cancel_delayed_work_sync(&chip->ptrain_restart_work);
			qcom_qnovo_vote_or(&chip->awake_voter,
					 QNOVO_PT_RESTART_VOTER, false);
		}

		rc = qcom_qnovo_masked_write(chip, QNOVO2_PTRAIN_EN,
					 QNOVO2_PTRAIN_EN_BIT,
					 disable ? 0 : QNOVO2_PTRAIN_EN_BIT);
		if (rc < 0) {
			dev_err(chip->dev, "Couldn't %s Gen2 pulse train: %d\n",
				disable ? "disable" : "enable", rc);
			return rc;
		}

		if (!disable) {
			qcom_qnovo_vote_or(&chip->awake_voter,
					 QNOVO_PT_RESTART_VOTER, true);
			schedule_delayed_work(&chip->ptrain_restart_work,
					 msecs_to_jiffies(20));
		}

		return 0;
	}

	/* Gen5: clear phase and tick counters before enabling pulse train */
	if (!disable) {
		u8 zero = 0;

		rc = qcom_qnovo_write(chip, QNOVO5_PHASE, &zero, 1);
		if (rc < 0)
			dev_err(chip->dev, "Couldn't clear QNOVO5_PHASE: %d\n",
				rc);

		rc = qcom_qnovo_write(chip, QNOVO5_P2_TICK, &zero, 1);
		if (rc < 0)
			dev_err(chip->dev, "Couldn't clear QNOVO5_P2_TICK: %d\n",
				rc);
	}

	rc = qcom_qnovo_masked_write(chip, QNOVO5_PE_CTRL,
				 QNOVO5_PTRAIN_EN_BIT,
				 disable ? 0 : QNOVO5_PTRAIN_EN_BIT);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't %s Gen5 pulse train: %d\n",
			disable ? "disable" : "enable", rc);
		return rc;
	}

	return 0;
}

static int qnovo_not_ok_cb(struct qcom_power_voter *voter, void *data,
			 int not_ok, const char *client)
{
	struct qcom_qnovo_chip *chip = data;

	qcom_qnovo_vote_or(&chip->disable_voter, QNOVO_OK_TO_QNOVO_VOTER,
			 !!not_ok);
	if (not_ok)
		qcom_qnovo_vote_or(&chip->disable_voter, QNOVO_USER_VOTER,
				 true);

	kobject_uevent(&chip->dev->kobj, KOBJ_CHANGE);
	return 0;
}

static int qnovo_chg_ready_cb(struct qcom_power_voter *voter, void *data,
			 int ready, const char *client)
{
	struct qcom_qnovo_chip *chip = data;

	qcom_qnovo_vote_or(&chip->not_ok_voter, QNOVO_CHG_READY_VOTER, !ready);
	return 0;
}

static int qnovo_awake_cb(struct qcom_power_voter *voter, void *data,
			 int awake, const char *client)
{
	struct qcom_qnovo_chip *chip = data;

	if (awake)
		pm_stay_awake(chip->dev);
	else
		pm_relax(chip->dev);

	return 0;
}

static int qnovo_auto_esr_cb(struct qcom_power_voter *voter, void *data,
			 int auto_esr, const char *client)
{
	/* auto_esr == 0 means Qnovo owns ESR extraction -> enable Qnovo in FG */
	qcom_fg_set_qnovo_enable(!auto_esr);
	return 0;
}

static void qnovo2_update_status(struct qcom_qnovo_chip *chip)
{
	u8 val = 0;
	int rc;
	bool hw_ok;

	rc = qcom_qnovo_read(chip, QNOVO2_ERROR_STS2, &val, 1);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read ERROR_STS2: %d\n", rc);
		hw_ok = false;
	} else {
		/* Keep Qnovo enabled in CV mode; userspace stops after runs */
		hw_ok = (val == QNOVO2_ERR_CV_MODE || val == 0) &&
			qcom_smb_qnovo_is_ok();
	}

	qcom_qnovo_vote_or(&chip->not_ok_voter, QNOVO_HW_OK_VOTER, !hw_ok);
}

static void qnovo_usb_debounce_work(struct work_struct *work)
{
	struct qcom_qnovo_chip *chip = container_of(work,
						 struct qcom_qnovo_chip,
						 usb_debounce_work.work);

	qcom_qnovo_vote_or(&chip->chg_ready_voter, QNOVO_USB_READY_VOTER, true);
	qcom_qnovo_vote_or(&chip->awake_voter, QNOVO_USB_READY_VOTER, false);
}

static void qnovo_dc_debounce_work(struct work_struct *work)
{
	struct qcom_qnovo_chip *chip = container_of(work,
						 struct qcom_qnovo_chip,
						 dc_debounce_work.work);

	qcom_qnovo_vote_or(&chip->chg_ready_voter, QNOVO_DC_READY_VOTER, true);
	qcom_qnovo_vote_or(&chip->awake_voter, QNOVO_DC_READY_VOTER, false);
}

static void qnovo2_ptrain_restart_work(struct work_struct *work)
{
	struct qcom_qnovo_chip *chip = container_of(work,
						 struct qcom_qnovo_chip,
						 ptrain_restart_work.work);
	u8 pt_en = 0, pt_t1 = 0, pt_t2 = 0;
	int rc;

	rc = qcom_qnovo_read(chip, QNOVO2_PTRAIN_EN, &pt_en, 1);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read PTRAIN_EN: %d\n", rc);
		goto out;
	}

	if (!pt_en) {
		rc = qcom_qnovo_masked_write(chip, QNOVO2_PTRAIN_EN,
					 QNOVO2_PTRAIN_EN_BIT,
					 QNOVO2_PTRAIN_EN_BIT);
		if (rc < 0) {
			dev_err(chip->dev, "Couldn't re-enable PTRAIN: %d\n",
				rc);
			goto out;
		}
		msleep(20);
	}

	rc = qcom_qnovo_read(chip, QNOVO2_PTTIME_STS, &pt_t1, 1);
	if (rc < 0)
		goto out;

	/* PTTIME_STS increments every 2 seconds */
	msleep(2100);

	rc = qcom_qnovo_read(chip, QNOVO2_PTTIME_STS, &pt_t2, 1);
	if (rc < 0 || pt_t1 != pt_t2)
		goto out;

	/* Pulse train stalled: toggle PTRAIN_EN to restart */
	rc = qcom_qnovo_masked_write(chip, QNOVO2_PTRAIN_EN,
				 QNOVO2_PTRAIN_EN_BIT, 0);
	if (rc < 0)
		goto out;
	msleep(1000);
	qcom_qnovo_masked_write(chip, QNOVO2_PTRAIN_EN,
				QNOVO2_PTRAIN_EN_BIT, QNOVO2_PTRAIN_EN_BIT);

out:
	qcom_qnovo_vote_or(&chip->awake_voter, QNOVO_PT_RESTART_VOTER, false);
}

static void qnovo_status_change_work(struct work_struct *work)
{
	struct qcom_qnovo_chip *chip = container_of(work,
						 struct qcom_qnovo_chip,
						 status_change_work);
	union power_supply_propval pval = { 0 };
	bool usb_present = false, dc_present = false;
	int rc;

	if (qnovo_is_usb_available(chip)) {
		rc = power_supply_get_property(chip->usb_psy,
					 POWER_SUPPLY_PROP_ONLINE, &pval);
		if (rc < 0)
			rc = power_supply_get_property(chip->usb_psy,
						 POWER_SUPPLY_PROP_PRESENT,
						 &pval);
		usb_present = (rc == 0) && !!pval.intval;
	}

	if (chip->usb_present && !usb_present) {
		chip->usb_present = false;
		cancel_delayed_work_sync(&chip->usb_debounce_work);
		qcom_qnovo_vote_or(&chip->awake_voter, QNOVO_USB_READY_VOTER,
				 false);
		qcom_qnovo_vote_or(&chip->chg_ready_voter,
				 QNOVO_USB_READY_VOTER, false);

		if (chip->gen->gen == QCOM_QNOVO_GEN5) {
			struct qcom_power_voter *cp_dis =
				qcom_voter_find("CP_DISABLE");

			if (cp_dis)
				qcom_qnovo_vote_or(cp_dis, QNOVO_CLIENT_VOTER,
						 false);

			if (chip->pinctrl) {
				pinctrl_select_state(chip->pinctrl,
						 chip->pinctrl_state1);
				pinctrl_select_state(chip->pinctrl,
						 chip->pinctrl_state2);
			}
		}
	} else if (!chip->usb_present && usb_present) {
		chip->usb_present = true;
		qcom_qnovo_vote_or(&chip->awake_voter, QNOVO_USB_READY_VOTER,
				 true);
		schedule_delayed_work(&chip->usb_debounce_work,
				 msecs_to_jiffies(QNOVO_DEBOUNCE_MS));
	}

	if (chip->gen->gen == QCOM_QNOVO_GEN2) {
		if (chip->enable_for_dc && !usb_present &&
		 qnovo_is_dc_available(chip)) {
			rc = power_supply_get_property(chip->dc_psy,
						 POWER_SUPPLY_PROP_PRESENT,
						 &pval);
			dc_present = (rc == 0) && !!pval.intval;
		}

		if (chip->dc_present && !dc_present) {
			chip->dc_present = false;
			cancel_delayed_work_sync(&chip->dc_debounce_work);
			qcom_qnovo_vote_or(&chip->awake_voter,
					 QNOVO_DC_READY_VOTER, false);
			qcom_qnovo_vote_or(&chip->chg_ready_voter,
					 QNOVO_DC_READY_VOTER, false);
		} else if (!chip->dc_present && dc_present) {
			chip->dc_present = true;
			qcom_qnovo_vote_or(&chip->awake_voter,
					 QNOVO_DC_READY_VOTER, true);
			schedule_delayed_work(&chip->dc_debounce_work,
					 msecs_to_jiffies(QNOVO_DEBOUNCE_MS));
		}

		qnovo2_update_status(chip);
		return;
	}

	/* Gen5 hardware-ok evaluation via battery health, status, and SMB */
	if (chip->usb_present) {
		int health = POWER_SUPPLY_HEALTH_UNKNOWN;
		int status = POWER_SUPPLY_STATUS_UNKNOWN;
		bool hw_ok = false;

		if (qcom_qnovo_get_batt_prop(chip, POWER_SUPPLY_PROP_HEALTH,
					 &health) == 0 &&
		 qcom_qnovo_get_batt_prop(chip, POWER_SUPPLY_PROP_STATUS,
					 &status) == 0) {
			hw_ok = (health == POWER_SUPPLY_HEALTH_GOOD) &&
				(status == POWER_SUPPLY_STATUS_CHARGING) &&
				qcom_smb_qnovo_is_ok();
		}

		qcom_qnovo_vote_or(&chip->not_ok_voter, QNOVO_HW_OK_VOTER,
				 !hw_ok);
	}
}

static int qnovo_notifier_call(struct notifier_block *nb, unsigned long ev,
			 void *v)
{
	struct power_supply *psy = v;
	struct qcom_qnovo_chip *chip = container_of(nb, struct qcom_qnovo_chip,
						 nb);

	if (ev != PSY_EVENT_PROP_CHANGED || !psy || !psy->desc ||
	 !psy->desc->name)
		return NOTIFY_OK;

	if (!strcmp(psy->desc->name, "qcom-battery") ||
	 !strcmp(psy->desc->name, "battery") ||
	 !strcmp(psy->desc->name, "bms") ||
	 !strcmp(psy->desc->name, "qcom-smb-charger") ||
	 !strcmp(psy->desc->name, "usb") ||
	 !strcmp(psy->desc->name, "dc"))
		schedule_work(&chip->status_change_work);

	return NOTIFY_OK;
}

static irqreturn_t qnovo_ptrain_done_irq(int irq, void *data)
{
	struct qcom_qnovo_chip *chip = data;

	if (chip->gen->gen == QCOM_QNOVO_GEN2)
		qnovo2_update_status(chip);

	/*
	 * Hardware clears PTRAIN_EN on completion; reflect that in the voter
	 * so the next userspace enable triggers the callback.
 */
	qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_QNI_PT_VOTER, true);

	if (chip->gen->gen == QCOM_QNOVO_GEN2) {
		int esr_uohms = 0;

		qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_ESR_VOTER, true);
		if (!qcom_voter_get_client_vote(&chip->disable_voter,
						QNOVO_USER_VOTER) &&
		 !qcom_voter_get_effective(&chip->not_ok_voter))
			qcom_fg_qnovo_esr_extract(&esr_uohms);
		qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_ESR_VOTER, false);
	}

	kobject_uevent(&chip->dev->kobj, KOBJ_CHANGE);
	return IRQ_HANDLED;
}

static int qnovo2_hw_init(struct qcom_qnovo_chip *chip)
{
	u8 iadc_off_ext = 0, iadc_off_int = 0;
	u8 iadc_gain_ext = 0, iadc_gain_int = 0;
	u8 vadc_off = 0, vadc_gain = 0;
	u8 val;
	int rc;

	qcom_qnovo_vote_or(&chip->chg_ready_voter, QNOVO_USB_READY_VOTER,
			 false);
	qcom_qnovo_vote_or(&chip->chg_ready_voter, QNOVO_DC_READY_VOTER, false);
	qcom_qnovo_vote_or(&chip->disable_voter, QNOVO_USER_VOTER, true);
	qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_QNI_PT_VOTER, true);
	qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_OVERALL_VOTER, true);
	qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_ESR_VOTER, false);
	qcom_qnovo_vote_or(&chip->auto_esr_voter, QNOVO_OVERALL_VOTER, true);
	qcom_smb_qnovo_set_chg_disable(false);

	val = 0;
	rc = qcom_qnovo_write(chip, QNOVO2_STRM_CTRL, &val, 1);
	if (rc < 0)
		return rc;

	rc = qcom_qnovo_read(chip, QNOVO2_IADC_OFFSET_0, &iadc_off_ext, 1);
	if (rc < 0)
		return rc;

	/* Trim registers take 8-bit 2's complement negation of factory offset */
	val = (u8)(-(s8)iadc_off_ext);
	rc = qcom_qnovo_write(chip, QNOVO2_TR_IADC_OFFSET_0, &val, 1);
	if (rc < 0)
		return rc;

	rc = qcom_qnovo_read(chip, QNOVO2_IADC_OFFSET_1, &iadc_off_int, 1);
	if (rc < 0)
		return rc;

	val = (u8)(-(s8)iadc_off_int);
	rc = qcom_qnovo_write(chip, QNOVO2_TR_IADC_OFFSET_1, &val, 1);
	if (rc < 0)
		return rc;

	rc = qcom_qnovo_read(chip, QNOVO2_IADC_GAIN_0, &iadc_gain_ext, 1);
	if (rc < 0)
		return rc;

	rc = qcom_qnovo_read(chip, QNOVO2_IADC_GAIN_1, &iadc_gain_int, 1);
	if (rc < 0)
		return rc;

	rc = qcom_qnovo_read(chip, QNOVO2_VADC_OFFSET, &vadc_off, 1);
	if (rc < 0)
		return rc;

	rc = qcom_qnovo_read(chip, QNOVO2_VADC_GAIN, &vadc_gain, 1);
	if (rc < 0)
		return rc;

	chip->external_offset_na = (s64)(s8)iadc_off_ext * QNOVO2_IADC_LSB_NA;
	chip->internal_offset_na = (s64)(s8)iadc_off_int * QNOVO2_IADC_LSB_NA;
	chip->offset_nv = (s64)(s8)vadc_off * QNOVO2_VADC_LSB_NA;

	chip->external_i_gain_mega =
		div_s64(1000000000LL +
			(s64)(s8)iadc_gain_ext * QNOVO2_GAIN_LSB_FACTOR, 1000);
	chip->internal_i_gain_mega =
		div_s64(1000000000LL +
			(s64)(s8)iadc_gain_int * QNOVO2_GAIN_LSB_FACTOR, 1000);
	chip->v_gain_mega =
		div_s64(1000000000LL +
			(s64)(s8)vadc_gain * QNOVO2_GAIN_LSB_FACTOR, 1000);

	/* Allow charger errors to disable Qnovo, excluding CV mode */
	val = QNOVO2_ERR_SWITCHER_DISABLED | QNOVO2_ERR_JEITA_SOFT_CONDITION |
	 QNOVO2_ERR_BAT_OV | QNOVO2_ERR_BATTERY_MISSING |
	 QNOVO2_ERR_SAFETY_TIMER_EXPIRED | QNOVO2_ERR_CHARGING_DISABLED |
	 QNOVO2_ERR_JEITA_HARD_CONDITION;
	return qcom_qnovo_write(chip, QNOVO2_DISABLE_CHARGING, &val, 1);
}

static int qnovo5_hw_init(struct qcom_qnovo_chip *chip)
{
	u8 val;

	qcom_qnovo_vote_or(&chip->chg_ready_voter, QNOVO_USB_READY_VOTER,
			 false);
	qcom_qnovo_vote_or(&chip->disable_voter, QNOVO_USER_VOTER, true);
	qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_QNI_PT_VOTER, true);
	qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_OVERALL_VOTER, true);
	qcom_smb_qnovo_set_chg_disable(false);

	/* Allow charger errors to disable Qnovo, excluding CV mode */
	val = QNOVO5_ERR_JEITA_SOFT_CONDITION | QNOVO5_ERR_BAT_OV |
	 QNOVO5_ERR_BATTERY_MISSING | QNOVO5_ERR_SAFETY_TIMER_EXPIRED |
	 QNOVO5_ERR_CHARGING_DISABLED | QNOVO5_ERR_JEITA_HARD_CONDITION;
	return qcom_qnovo_write(chip, QNOVO5_ERROR_MASK, &val, 1);
}

static int qnovo_parse_dt(struct qcom_qnovo_chip *chip)
{
	struct device_node *np = chip->dev->of_node;
	int rc;

	if (!np)
		return -EINVAL;

	rc = of_property_read_u32(np, "reg", &chip->base);
	if (rc < 0)
		return rc;

	chip->external_rsense = of_property_read_bool(np,
						 "qcom,external-rsense");
	chip->enable_for_dc = of_property_read_bool(np, "qcom,enable-for-dc");

	if (chip->gen->gen == QCOM_QNOVO_GEN5) {
		chip->pinctrl = devm_pinctrl_get(chip->dev);
		if (IS_ERR(chip->pinctrl)) {
			chip->pinctrl = NULL;
		} else {
			chip->pinctrl_state1 =
				pinctrl_lookup_state(chip->pinctrl, "q_state1");
			chip->pinctrl_state2 =
				pinctrl_lookup_state(chip->pinctrl, "q_state2");
			if (IS_ERR(chip->pinctrl_state1) ||
			 IS_ERR(chip->pinctrl_state2)) {
				chip->pinctrl = NULL;
				chip->pinctrl_state1 = NULL;
				chip->pinctrl_state2 = NULL;
			}
		}
	}

	return 0;
}

static int qnovo_init_voters(struct qcom_qnovo_chip *chip)
{
	int rc;

	rc = devm_qcom_voter_init(chip->dev, &chip->disable_voter,
				 "QNOVO_DISABLE", QCOM_VOTE_OR,
				 qnovo_disable_cb, chip);
	if (rc)
		return rc;

	rc = devm_qcom_voter_init(chip->dev, &chip->pt_dis_voter,
				 "QNOVO_PT_DIS", QCOM_VOTE_OR,
				 qnovo_pt_dis_cb, chip);
	if (rc)
		return rc;

	rc = devm_qcom_voter_init(chip->dev, &chip->not_ok_voter,
				 "QNOVO_NOT_OK", QCOM_VOTE_OR,
				 qnovo_not_ok_cb, chip);
	if (rc)
		return rc;

	rc = devm_qcom_voter_init(chip->dev, &chip->chg_ready_voter,
				 "QNOVO_CHG_READY", QCOM_VOTE_OR,
				 qnovo_chg_ready_cb, chip);
	if (rc)
		return rc;

	rc = devm_qcom_voter_init(chip->dev, &chip->awake_voter,
				 "QNOVO_AWAKE", QCOM_VOTE_OR,
				 qnovo_awake_cb, chip);
	if (rc)
		return rc;

	if (chip->gen->gen == QCOM_QNOVO_GEN2) {
		rc = devm_qcom_voter_init(chip->dev, &chip->auto_esr_voter,
					 "QNOVO_AUTO_ESR", QCOM_VOTE_OR,
					 qnovo_auto_esr_cb, chip);
		if (rc)
			return rc;
	}

	return 0;
}

static void qnovo_cleanup(struct qcom_qnovo_chip *chip)
{
	if (chip->class_registered) {
		class_unregister(&chip->qnovo_class);
		chip->class_registered = false;
	}

	if (chip->nb_registered) {
		power_supply_unreg_notifier(&chip->nb);
		chip->nb_registered = false;
	}

	if (chip->irq_ptrain_done > 0) {
		disable_irq_wake(chip->irq_ptrain_done);
		disable_irq(chip->irq_ptrain_done);
	}

	cancel_work_sync(&chip->status_change_work);
	cancel_delayed_work_sync(&chip->usb_debounce_work);
	cancel_delayed_work_sync(&chip->dc_debounce_work);
	cancel_delayed_work_sync(&chip->ptrain_restart_work);

	qcom_qnovo_vote_or(&chip->not_ok_voter, QNOVO_SHUTDOWN_VOTER, true);
	qcom_smb_qnovo_set_chg_disable(false);

	if (chip->batt_psy) {
		power_supply_put(chip->batt_psy);
		chip->batt_psy = NULL;
	}
	if (chip->usb_psy) {
		power_supply_put(chip->usb_psy);
		chip->usb_psy = NULL;
	}
	if (chip->dc_psy) {
		power_supply_put(chip->dc_psy);
		chip->dc_psy = NULL;
	}
}

static int qcom_qnovo_probe(struct platform_device *pdev)
{
	struct qcom_qnovo_chip *chip;
	int rc;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	chip->gen = of_device_get_match_data(&pdev->dev);
	if (!chip->gen)
		return -EINVAL;

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(&pdev->dev, -ENODEV,
				 "Parent SPMI regmap missing\n");

	chip->fv_uv_request = -EINVAL;
	chip->fcc_ua_request = -EINVAL;
	mutex_init(&chip->write_lock);

	rc = qnovo_parse_dt(chip);
	if (rc < 0)
		return dev_err_probe(&pdev->dev, rc, "Failed to parse DT\n");

	platform_set_drvdata(pdev, chip);

	INIT_WORK(&chip->status_change_work, qnovo_status_change_work);
	INIT_DELAYED_WORK(&chip->usb_debounce_work, qnovo_usb_debounce_work);
	INIT_DELAYED_WORK(&chip->dc_debounce_work, qnovo_dc_debounce_work);
	INIT_DELAYED_WORK(&chip->ptrain_restart_work,
			 qnovo2_ptrain_restart_work);

	rc = qnovo_init_voters(chip);
	if (rc < 0)
		return dev_err_probe(&pdev->dev, rc,
				 "Failed to initialize voters\n");

	if (chip->gen->gen == QCOM_QNOVO_GEN2)
		rc = qnovo2_hw_init(chip);
	else
		rc = qnovo5_hw_init(chip);
	if (rc < 0)
		return dev_err_probe(&pdev->dev, rc,
				 "Failed to initialize Qnovo HW\n");

	chip->nb.notifier_call = qnovo_notifier_call;
	rc = power_supply_reg_notifier(&chip->nb);
	if (rc < 0)
		return dev_err_probe(&pdev->dev, rc,
				 "Failed to register PSY notifier\n");
	chip->nb_registered = true;

	qnovo_status_change_work(&chip->status_change_work);

	chip->irq_ptrain_done = of_irq_get_byname(pdev->dev.of_node,
						 "ptrain-done");
	if (chip->irq_ptrain_done > 0) {
		rc = devm_request_threaded_irq(chip->dev, chip->irq_ptrain_done,
					 NULL, qnovo_ptrain_done_irq,
					 chip->gen->irq_flags,
					 "ptrain-done", chip);
		if (rc < 0) {
			chip->irq_ptrain_done = 0;
			qnovo_cleanup(chip);
			return dev_err_probe(&pdev->dev, rc,
					 "Failed to request ptrain-done IRQ\n");
		}
		enable_irq_wake(chip->irq_ptrain_done);
	}

	chip->qnovo_class.name = "qnovo";
	chip->qnovo_class.class_groups =
		(chip->gen->gen == QCOM_QNOVO_GEN2) ?
		qcom_qnovo_gen2_class_groups : qcom_qnovo_gen5_class_groups;

	rc = class_register(&chip->qnovo_class);
	if (rc < 0) {
		qnovo_cleanup(chip);
		return dev_err_probe(&pdev->dev, rc,
				 "Failed to register qnovo class\n");
	}
	chip->class_registered = true;

	device_init_wakeup(chip->dev, true);
	dev_info(chip->dev, "Registered %s at 0x%04x\n", chip->gen->name,
		 chip->base);

	return 0;
}

static void qcom_qnovo_remove(struct platform_device *pdev)
{
	struct qcom_qnovo_chip *chip = platform_get_drvdata(pdev);

	if (chip)
		qnovo_cleanup(chip);
}

static void qcom_qnovo_shutdown(struct platform_device *pdev)
{
	struct qcom_qnovo_chip *chip = platform_get_drvdata(pdev);

	if (!chip)
		return;

	qcom_qnovo_vote_or(&chip->not_ok_voter, QNOVO_SHUTDOWN_VOTER, true);
	if (chip->gen->gen == QCOM_QNOVO_GEN2)
		qcom_smb_qnovo_set_pt_enable(false);
	qcom_smb_qnovo_set_chg_disable(false);
	if (chip->gen->gen == QCOM_QNOVO_GEN2)
		qcom_fg_set_qnovo_enable(false);
}

static const struct qcom_qnovo_gen_data qnovo_pmi8998_data = {
	.name = "qcom-pmi8998-qnovo",
	.gen = QCOM_QNOVO_GEN2,
	.drv_major = 1,
	.drv_minor = 0,
	.secure_access = true,
	.irq_flags = IRQF_ONESHOT,
};

static const struct qcom_qnovo_gen_data qnovo_pm660_data = {
	.name = "qcom-pm660-qnovo",
	.gen = QCOM_QNOVO_GEN2,
	.drv_major = 1,
	.drv_minor = 0,
	.secure_access = true,
	.irq_flags = IRQF_ONESHOT,
};

static const struct qcom_qnovo_gen_data qnovo_pm8150b_data = {
	.name = "qcom-pm8150b-qnovo5",
	.gen = QCOM_QNOVO_GEN5,
	.drv_major = 1,
	.drv_minor = 1,
	.secure_access = false,
	.irq_flags = IRQF_TRIGGER_RISING | IRQF_ONESHOT,
};

static const struct qcom_qnovo_gen_data qnovo_pm7250b_data = {
	.name = "qcom-pm7250b-qnovo5",
	.gen = QCOM_QNOVO_GEN5,
	.drv_major = 1,
	.drv_minor = 1,
	.secure_access = false,
	.irq_flags = IRQF_TRIGGER_RISING | IRQF_ONESHOT,
};

static const struct of_device_id qcom_qnovo_of_match[] = {
	{ .compatible = "qcom,pmi8998-qnovo", .data = &qnovo_pmi8998_data },
	{ .compatible = "qcom,pm660-qnovo", .data = &qnovo_pm660_data },
	{ .compatible = "qcom,pm8150b-qnovo5", .data = &qnovo_pm8150b_data },
	{ .compatible = "qcom,pm7250b-qnovo5", .data = &qnovo_pm7250b_data },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_qnovo_of_match);

static struct platform_driver qcom_qnovo_driver = {
	.driver = {
		.name = "qcom-qnovo-common",
		.of_match_table = qcom_qnovo_of_match,
	},
	.probe = qcom_qnovo_probe,
	.remove = qcom_qnovo_remove,
	.shutdown = qcom_qnovo_shutdown,
};
module_platform_driver(qcom_qnovo_driver);

MODULE_DESCRIPTION("Qualcomm PMIC Unified Qnovo Gen2/Gen5 Driver");
MODULE_AUTHOR("Aman <duckyduckg65@gmail.com>");
MODULE_LICENSE("GPL");
