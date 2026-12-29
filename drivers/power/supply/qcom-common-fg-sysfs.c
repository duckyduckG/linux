// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qcom-specific sysfs diagnostics and controls for qcom-fg-common.
 */

#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/power_supply.h>
#include <linux/sysfs.h>

#include "qcom-fg-common.h"

static ssize_t msoc_raw_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int val = 0, ret;

	if (chip->soc_hi_res)
		ret = qcom_fg_get_batt_soc_cp(chip, &val);
	else
		ret = qcom_fg_get_msoc_raw(chip, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(msoc_raw);

static ssize_t cc_soc_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	u8 raw[4];
	int ret;

	ret = qcom_fg_sram_read(chip, chip->gen->cc_soc.word,
				chip->gen->cc_soc.offset, raw, 4);
	if (ret)
		return ret;

	return sysfs_emit(buf, "0x%08x\n",
			 (raw[3] << 24) | (raw[2] << 16) | (raw[1] << 8) | raw[0]);
}
static DEVICE_ATTR_RO(cc_soc);

static ssize_t fg_restart_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 0, &mode);
	if (ret)
		return ret;

	if (mode == 0)
		return count;
	if (mode > 2)
		return -EINVAL;

	ret = qcom_fg_restart(chip, mode == 2);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(fg_restart);

static ssize_t batt_id_kohm_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	if (chip->batt_id_kohm <= 0)
		qcom_fg_read_batt_id_kohm(chip);

	return sysfs_emit(buf, "%d\n", chip->batt_id_kohm);
}
static DEVICE_ATTR_RO(batt_id_kohm);

static ssize_t real_capacity_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int soc = 0, ret;

	ret = qcom_fg_get_real_capacity(chip, &soc);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", soc);
}
static DEVICE_ATTR_RO(real_capacity);

static ssize_t esr_actual_uohm_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int uohm = 0, ret;

	ret = qcom_fg_get_esr_actual(chip, &uohm);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", uohm);
}

static ssize_t esr_actual_uohm_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int val, ret;

	ret = kstrtoint(buf, 0, &val);
	if (ret)
		return ret;

	chip->esr_actual_override = val;
	return count;
}
static DEVICE_ATTR_RW(esr_actual_uohm);

static ssize_t esr_nominal_uohm_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int uohm = 0, ret;

	ret = qcom_fg_get_esr_nominal(chip, &uohm);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", uohm);
}

static ssize_t esr_nominal_uohm_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int val, ret;

	ret = kstrtoint(buf, 0, &val);
	if (ret)
		return ret;

	chip->esr_nominal_override = val;
	return count;
}
static DEVICE_ATTR_RW(esr_nominal_uohm);

static ssize_t charge_now_raw_uah_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int uah = 0, ret;

	ret = qcom_fg_get_charge_raw(chip, &uah);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", uah);
}
static DEVICE_ATTR_RO(charge_now_raw_uah);

static ssize_t charge_counter_shadow_uah_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int uah = 0, ret;

	ret = qcom_fg_get_charge_counter_shadow(chip, &uah);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", uah);
}
static DEVICE_ATTR_RO(charge_counter_shadow_uah);

static ssize_t soc_reporting_ready_show(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->soc_reporting_ready ? 1 : 0);
}
static DEVICE_ATTR_RO(soc_reporting_ready);

static ssize_t debug_battery_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", qcom_fg_is_debug_batt(chip) ? 1 : 0);
}
static DEVICE_ATTR_RO(debug_battery);

static ssize_t clear_soh_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->first_profile_load ? 1 : 0);
}

static ssize_t clear_soh_store(struct device *dev,
			 struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	if (!val) {
		ret = qcom_fg_clear_first_profile_load(chip);
		if (ret)
			return ret;
	}
	return count;
}
static DEVICE_ATTR_RW(clear_soh);

static ssize_t batt_age_level_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->batt_age_level);
}

static ssize_t batt_age_level_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int level, ret;

	ret = kstrtoint(buf, 0, &level);
	if (ret)
		return ret;

	ret = qcom_fg_set_batt_age_level(chip, level);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(batt_age_level);

static ssize_t scale_mode_en_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	guard(mutex)(&chip->soc_scale_lock);
	return sysfs_emit(buf, "%d\n", chip->soc_scale_mode ? 1 : 0);
}
static DEVICE_ATTR_RO(scale_mode_en);

static ssize_t calibrate_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->calib_level);
}

static ssize_t calibrate_store(struct device *dev,
			 struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int level, ret;

	ret = kstrtoint(buf, 0, &level);
	if (ret)
		return ret;

	ret = qcom_fg_set_calibrate_level(chip, level);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(calibrate);

static ssize_t cc_step_sel_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	guard(mutex)(&chip->ttf.lock);
	return sysfs_emit(buf, "%d\n", chip->ttf.cc_step_sel);
}

static ssize_t cc_step_sel_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int sel, ret;

	ret = kstrtoint(buf, 0, &sel);
	if (ret)
		return ret;
	if (sel < 0 || sel >= FG_MAX_CC_STEPS)
		return -EINVAL;

	guard(mutex)(&chip->ttf.lock);
	chip->ttf.cc_step_sel = sel;
	return count;
}
static DEVICE_ATTR_RW(cc_step_sel);

static ssize_t cc_step_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	guard(mutex)(&chip->ttf.lock);
	if (chip->ttf.cc_step_sel < 0 ||
	 chip->ttf.cc_step_sel >= FG_MAX_CC_STEPS)
		return -EINVAL;

	return sysfs_emit(buf, "%d\n",
			 chip->ttf.cc_step_arr[chip->ttf.cc_step_sel]);
}

static ssize_t cc_step_store(struct device *dev,
			 struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int val, ret;

	ret = kstrtoint(buf, 0, &val);
	if (ret)
		return ret;

	guard(mutex)(&chip->ttf.lock);
	if (chip->ttf.cc_step_sel < 0 ||
	 chip->ttf.cc_step_sel >= FG_MAX_CC_STEPS)
		return -EINVAL;

	chip->ttf.cc_step_arr[chip->ttf.cc_step_sel] = val;
	return count;
}
static DEVICE_ATTR_RW(cc_step);

static ssize_t esr_fast_cal_en_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	guard(mutex)(&chip->esr_calib_lock);
	return sysfs_emit(buf, "%d\n", chip->esr_fast_calib_en ? 1 : 0);
}

static ssize_t esr_fast_cal_en_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	bool en;
	int ret;

	ret = kstrtobool(buf, &en);
	if (ret)
		return ret;

	ret = qcom_fg_esr_fast_calib_config(chip, en);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(esr_fast_cal_en);

static ssize_t qnovo_enable_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);

	guard(mutex)(&chip->qnovo_esr_ctrl_lock);
	return sysfs_emit(buf, "%d\n", chip->qnovo_enable ? 1 : 0);
}

static ssize_t qnovo_enable_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	bool en;
	int ret;

	ret = kstrtobool(buf, &en);
	if (ret)
		return ret;

	ret = qcom_fg_set_qnovo_enable_chip(chip, en);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(qnovo_enable);

static ssize_t batt_power_max_uw_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_fg_chip *chip = dev_get_drvdata(dev);
	int uw = 0, ret;

	ret = qcom_fg_get_batt_power_max(chip, &uw, false);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", uw);
}
static DEVICE_ATTR_RO(batt_power_max_uw);

static struct attribute *qcom_fg_sysfs_attrs[] = {
	&dev_attr_batt_power_max_uw.attr,
	&dev_attr_msoc_raw.attr,
	&dev_attr_real_capacity.attr,
	&dev_attr_cc_soc.attr,
	&dev_attr_fg_restart.attr,
	&dev_attr_batt_id_kohm.attr,
	&dev_attr_esr_fast_cal_en.attr,
	&dev_attr_esr_actual_uohm.attr,
	&dev_attr_esr_nominal_uohm.attr,
	&dev_attr_charge_now_raw_uah.attr,
	&dev_attr_charge_counter_shadow_uah.attr,
	&dev_attr_soc_reporting_ready.attr,
	&dev_attr_debug_battery.attr,
	&dev_attr_clear_soh.attr,
	&dev_attr_batt_age_level.attr,
	&dev_attr_scale_mode_en.attr,
	&dev_attr_calibrate.attr,
	&dev_attr_cc_step_sel.attr,
	&dev_attr_cc_step.attr,
	&dev_attr_qnovo_enable.attr,
	NULL,
};
static const struct attribute_group qcom_fg_sysfs_group = {
	.attrs = qcom_fg_sysfs_attrs,
};

const struct attribute_group *qcom_fg_sysfs_groups[] = {
	&qcom_fg_sysfs_group,
	NULL,
};
