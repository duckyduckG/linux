// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qcom-specific sysfs diagnostics and controls for qcom-smb-common.
 */

#include <linux/device.h>
#include <linux/iio/consumer.h>
#include <linux/kernel.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>

#include "qcom-smb-common.h"

/* Sysfs attributes exposing Qualcomm-specific charger controls and telemetry */
static ssize_t input_current_settled_ua_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	u32 val = 0;
	int ret;

	ret = qcom_smb_get_param(chip, &chip->gen->icl_stat, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%u\n", val);
}
static DEVICE_ATTR_RO(input_current_settled_ua);

static ssize_t jeita_active_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->jeita.jeita_active ? 1 : 0);
}
static DEVICE_ATTR_RO(jeita_active);

static ssize_t step_chg_active_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->jeita.step_active ? 1 : 0);
}
static DEVICE_ATTR_RO(step_chg_active);

static ssize_t input_suspend_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int val = 0;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + SMB_USBIN_CMD_IL, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", !!(val & SMB_USBIN_SUSPEND_BIT));
}

static ssize_t input_suspend_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	bool suspend;
	int ret;

	ret = kstrtobool(buf, &suspend);
	if (ret)
		return ret;

	ret = qcom_voter_vote(&chip->icl_voter, "USER_SUSPEND", suspend, 0);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(input_suspend);

static ssize_t charging_enabled_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int val = 0;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + SMB_CHARGING_ENABLE_CMD,
			 &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", !!(val & SMB_CHARGING_ENABLE_BIT));
}

static ssize_t charging_enabled_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	ret = qcom_voter_vote(&chip->chg_disable_voter, "USER", !enable,
			 !enable ? 1 : 0);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(charging_enabled);

static ssize_t rerun_aicl_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	bool trigger;
	int ret;

	ret = kstrtobool(buf, &trigger);
	if (ret)
		return ret;
	if (!trigger)
		return count;

	ret = qcom_smb_rerun_aicl(chip);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(rerun_aicl);

static ssize_t rerun_apsd_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	bool trigger;
	int ret;

	ret = kstrtobool(buf, &trigger);
	if (ret)
		return ret;
	if (!trigger)
		return count;

	ret = qcom_smb_rerun_apsd(chip);
	if (!ret)
		mod_delayed_work(system_percpu_wq, &chip->status_work,
				 msecs_to_jiffies(250));
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(rerun_apsd);

static ssize_t ship_mode_store(struct device *dev,
			 struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	bool en;
	int ret;

	ret = kstrtobool(buf, &en);
	if (ret)
		return ret;

	if (chip->gen->gen == QCOM_SMB_GEN2)
		ret = qcom_smb_sec_update_bits(chip, SMB_SHIP_MODE,
					       SMB_SHIP_MODE_EN_BIT,
					       en ? SMB_SHIP_MODE_EN_BIT : 0);
	else
		ret = regmap_update_bits(chip->regmap,
					 chip->base + SMB_SHIP_MODE,
					 SMB_SHIP_MODE_EN_BIT,
					 en ? SMB_SHIP_MODE_EN_BIT : 0);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(ship_mode);

static ssize_t die_temp_mc_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	int temp = 0, ret;

	if (IS_ERR_OR_NULL(chip->die_temp_chan))
		return -ENODATA;

	ret = iio_read_channel_processed(chip->die_temp_chan, &temp);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", temp);
}
static DEVICE_ATTR_RO(die_temp_mc);

static ssize_t usb_real_type_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int st = 0, res = 0;

	if (chip->pd_max_ua > 0)
		return sysfs_emit(buf, "USB_PD\n");

	if (regmap_read(chip->regmap, chip->base + SMB_APSD_STATUS, &st) ||
	 !(st & SMB_APSD_DTC_STATUS_DONE_BIT))
		return sysfs_emit(buf, "UNKNOWN\n");

	if (regmap_read(chip->regmap, chip->base + SMB_APSD_RESULT_STATUS, &res))
		return sysfs_emit(buf, "UNKNOWN\n");

	if (res & SMB_APSD_QC3_BIT)
		return sysfs_emit(buf, "USB_HVDCP_3\n");
	if (res & SMB_APSD_QC2_BIT)
		return sysfs_emit(buf, "USB_HVDCP\n");
	if (res & SMB_APSD_DCP_BIT)
		return sysfs_emit(buf, "USB_DCP\n");
	if (res & SMB_APSD_OCP_BIT)
		return sysfs_emit(buf, "USB_OCP\n");
	if (res & SMB_APSD_CDP_BIT)
		return sysfs_emit(buf, "USB_CDP\n");
	if (res & SMB_APSD_SDP_BIT)
		return sysfs_emit(buf, "USB_SDP\n");
	if (res & SMB_APSD_FLOAT_BIT)
		return sysfs_emit(buf, "USB_FLOAT\n");

	return sysfs_emit(buf, "UNKNOWN\n");
}
static DEVICE_ATTR_RO(usb_real_type);

static ssize_t dp_dm_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	u8 bit;
	int ret;

	if (sysfs_streq(buf, "dp_pulse")) {
		bit = SMB_HVDCP_SINGLE_INC_BIT;
		chip->hvdcp_pulse_cnt++;
	} else if (sysfs_streq(buf, "dm_pulse")) {
		bit = SMB_HVDCP_SINGLE_DEC_BIT;
		if (chip->hvdcp_pulse_cnt > 0)
			chip->hvdcp_pulse_cnt--;
	} else if (sysfs_streq(buf, "force_5v")) {
		bit = SMB_HVDCP_FORCE_5V_BIT;
		chip->hvdcp_pulse_cnt = 0;
	} else if (sysfs_streq(buf, "force_9v")) {
		bit = SMB_HVDCP_FORCE_9V_BIT;
	} else if (sysfs_streq(buf, "force_12v")) {
		bit = SMB_HVDCP_FORCE_12V_BIT;
	} else {
		return -EINVAL;
	}

	ret = regmap_update_bits(chip->regmap, chip->base + SMB_CMD_HVDCP_2,
				 bit, bit);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(dp_dm);

static ssize_t qc_opt_status_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int stat = 0;
	const char *str = "NONE";
	int ret;

	ret = regmap_read(chip->regmap, chip->base + SMB_QC_CHANGE_STATUS,
			 &stat);
	if (ret)
		return ret;

	if (stat & SMB_QC_CONTINUOUS_BIT)
		str = "CONTINUOUS";
	else if (stat & SMB_QC_12V_BIT)
		str = "12V";
	else if (stat & SMB_QC_9V_BIT)
		str = "9V";
	else if (stat & SMB_QC_5V_BIT)
		str = "5V";

	return sysfs_emit(buf, "%s\n", str);
}
static DEVICE_ATTR_RO(qc_opt_status);

static ssize_t charger_temp_max_ddegc_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);

	if (chip->charger_temp_max == -EINVAL)
		return -ENODATA;

	return sysfs_emit(buf, "%d\n", chip->charger_temp_max);
}
static DEVICE_ATTR_RO(charger_temp_max_ddegc);

static ssize_t skin_temp_health_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int stat = 0;
	const char *str = "UNKNOWN";
	int ret;

	if (chip->gen->gen != QCOM_SMB_GEN5 || !chip->en_skin_therm_mitigation)
		return sysfs_emit(buf, "UNKNOWN\n");

	ret = regmap_read(chip->regmap, chip->base + SMB_SKIN_TEMP_STATUS_GEN5,
			 &stat);
	if (ret)
		return ret;

	if (stat & SMB_SKIN_TEMP_RST_BIT)
		str = "OVERHEAT";
	else if (stat & SMB_SKIN_TEMP_UB_BIT)
		str = "HOT";
	else if (stat & SMB_SKIN_TEMP_LB_BIT)
		str = "WARM";
	else
		str = "COOL";

	return sysfs_emit(buf, "%s\n", str);
}
static DEVICE_ATTR_RO(skin_temp_health);

static ssize_t dc_online_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int val = 0;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + SMB_DCIN_INT_RT_STS, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", !!(val & SMB_DCIN_PLUGIN_RT_STS_BIT));
}
static DEVICE_ATTR_RO(dc_online);

static ssize_t dc_suspend_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int val = 0;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + SMB_DCIN_CMD_IL, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", !!(val & SMB_DCIN_SUSPEND_BIT));
}

static ssize_t dc_suspend_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	bool suspend;
	int ret;

	ret = kstrtobool(buf, &suspend);
	if (ret)
		return ret;

	ret = qcom_voter_vote(&chip->dc_suspend_voter, "USER", suspend,
			 suspend ? 1 : 0);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(dc_suspend);

static ssize_t moisture_detected_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int val = 0;
	int ret;

	if (chip->gen->gen != QCOM_SMB_GEN5)
		return sysfs_emit(buf, "0\n");

	ret = regmap_read(chip->regmap,
			 chip->base + SMB_TYPE_C_MISC_STATUS_GEN5, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", !!(val & SMB_WATER_DET_STS_GEN5_BIT));
}
static DEVICE_ATTR_RO(moisture_detected);

static ssize_t input_current_limited_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int aicl = 0;

	if (chip->gen->aicl_status_reg)
		regmap_read(chip->regmap,
			    chip->base + chip->gen->aicl_status_reg, &aicl);

	return sysfs_emit(buf, "%d\n",
			  !!((aicl & SMB_SOFT_ILIMIT_BIT) || chip->is_hdc));
}
static DEVICE_ATTR_RO(input_current_limited);

static ssize_t die_health_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	int health = POWER_SUPPLY_HEALTH_UNKNOWN;
	const char *str = "UNKNOWN";
	int ret;

	ret = qcom_smb_get_die_health(chip, &health);
	if (ret)
		return ret;

	switch (health) {
	case POWER_SUPPLY_HEALTH_OVERHEAT:
		str = "OVERHEAT";
		break;
	case POWER_SUPPLY_HEALTH_HOT:
		str = "HOT";
		break;
	case POWER_SUPPLY_HEALTH_WARM:
		str = "WARM";
		break;
	case POWER_SUPPLY_HEALTH_COOL:
		str = "COOL";
		break;
	default:
		str = "UNKNOWN";
		break;
	}

	return sysfs_emit(buf, "%s\n", str);
}
static DEVICE_ATTR_RO(die_health);

static ssize_t connector_health_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int stat = 0;
	const char *str = "UNKNOWN";
	int ret;

	if (chip->gen->gen != QCOM_SMB_GEN5)
		return sysfs_emit(buf, "UNKNOWN\n");

	ret = regmap_read(chip->regmap, chip->base + SMB_CONN_TEMP_STATUS_GEN5,
			 &stat);
	if (ret)
		return ret;

	if (stat & SMB_SKIN_TEMP_RST_BIT)
		str = "OVERHEAT";
	else if (stat & SMB_SKIN_TEMP_UB_BIT)
		str = "HOT";
	else if (stat & SMB_SKIN_TEMP_LB_BIT)
		str = "WARM";
	else
		str = "COOL";

	return sysfs_emit(buf, "%s\n", str);
}
static DEVICE_ATTR_RO(connector_health);

static ssize_t charge_done_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int st = 0;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + SMB_CHGR_STATUS_1, &st);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n",
			 (st & SMB_CHG_STATUS_MASK) == SMB_CHG_TERMINATE ? 1 : 0);
}
static DEVICE_ATTR_RO(charge_done);

static ssize_t aicl_done_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	unsigned int st = 0;
	int ret;

	if (!chip->gen->aicl_status_reg)
		return -ENODATA;

	ret = regmap_read(chip->regmap, chip->base + chip->gen->aicl_status_reg,
			 &st);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", !!(st & SMB_AICL_DONE_BIT));
}
static DEVICE_ATTR_RO(aicl_done);

static ssize_t pd_active_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->pd_max_ua > 0 ? 1 : 0);
}
static DEVICE_ATTR_RO(pd_active);

static ssize_t pd_current_max_ua_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->pd_max_ua);
}
static DEVICE_ATTR_RO(pd_current_max_ua);

static ssize_t fcc_stepper_enable_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->fcc_stepper_enable ? 1 : 0);
}
static DEVICE_ATTR_RO(fcc_stepper_enable);

static ssize_t force_recharge_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	bool trigger;
	int ret;

	ret = kstrtobool(buf, &trigger);
	if (ret)
		return ret;
	if (!trigger)
		return count;

	ret = qcom_smb_force_recharge(chip);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(force_recharge);

static ssize_t moisture_detection_en_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	u16 reg;
	unsigned int val = 0;
	int ret;

	if (chip->gen->gen != QCOM_SMB_GEN5)
		return sysfs_emit(buf, "0\n");

	reg = chip->gen->is_pmi632 ? SMB_PMI632_WATER_PROT_CFG_GEN5 :
				 SMB_TYPEC_WATER_PROT_CFG_GEN5;
	ret = regmap_read(chip->regmap, chip->base + reg, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", !!(val & SMB_EN_UUSB_WATER_PROT_BIT));
}

static ssize_t moisture_detection_en_store(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	u16 reg;
	bool en;
	int ret;

	if (chip->gen->gen != QCOM_SMB_GEN5)
		return -EOPNOTSUPP;

	ret = kstrtobool(buf, &en);
	if (ret)
		return ret;

	reg = chip->gen->is_pmi632 ? SMB_PMI632_WATER_PROT_CFG_GEN5 :
				 SMB_TYPEC_WATER_PROT_CFG_GEN5;
	ret = regmap_update_bits(chip->regmap, chip->base + reg,
				 SMB_EN_UUSB_WATER_PROT_BIT,
				 en ? SMB_EN_UUSB_WATER_PROT_BIT : 0);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(moisture_detection_en);

static ssize_t therm_icl_limit_ua_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);

	if (chip->sw_therm_icl_ua < 0)
		return -ENODATA;

	return sysfs_emit(buf, "%d\n", chip->sw_therm_icl_ua);
}
static DEVICE_ATTR_RO(therm_icl_limit_ua);

static ssize_t dc_icl_ua_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	u32 val = 0;
	int ret;

	ret = qcom_smb_get_param(chip, &chip->gen->dc_icl, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t dc_icl_ua_store(struct device *dev,
			 struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	u32 ua;
	int ret;

	ret = kstrtou32(buf, 0, &ua);
	if (ret)
		return ret;

	ret = qcom_voter_vote(&chip->dc_icl_voter, "USER", true, ua);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(dc_icl_ua);

static ssize_t flash_active_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", chip->flash_active ? 1 : 0);
}

static ssize_t flash_active_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_smb_chip *chip = dev_get_drvdata(dev);
	bool active;
	int ret;

	ret = kstrtobool(buf, &active);
	if (ret)
		return ret;

	chip->flash_active = active;
	if (chip->flash_init_done &&
	 chip->flash_headroom_mode != SMB5_FLASH_HEADROOM_FIXED) {
		regmap_update_bits(chip->regmap, SMB5_SCHGM_TORCH_PRIO_CTL,
				 SMB5_SCHGM_TORCH_PRIO_BIT,
				 active ? SMB5_SCHGM_TORCH_PRIO_BIT : 0);
	}
	return count;
}
static DEVICE_ATTR_RW(flash_active);

static ssize_t qnovo_pt_enable_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	bool enabled = false;
	int ret;

	ret = qcom_smb_qnovo_get_pt_enable(&enabled);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", enabled ? 1 : 0);
}

static ssize_t qnovo_pt_enable_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	ret = qcom_smb_qnovo_set_pt_enable(enable);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(qnovo_pt_enable);

static ssize_t voltage_qnovo_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", qcom_smb_qnovo_get_fv_uv());
}

static ssize_t voltage_qnovo_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	int uv, ret;

	ret = kstrtoint(buf, 0, &uv);
	if (ret)
		return ret;

	ret = qcom_smb_qnovo_set_fv_uv(uv);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(voltage_qnovo);

static ssize_t current_qnovo_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", qcom_smb_qnovo_get_fcc_ua());
}

static ssize_t current_qnovo_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	int ua, ret;

	ret = kstrtoint(buf, 0, &ua);
	if (ret)
		return ret;

	ret = qcom_smb_qnovo_set_fcc_ua(ua);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(current_qnovo);

static struct attribute *qcom_smb_sysfs_attrs[] = {
	&dev_attr_input_current_settled_ua.attr,
	&dev_attr_jeita_active.attr,
	&dev_attr_step_chg_active.attr,
	&dev_attr_input_suspend.attr,
	&dev_attr_charging_enabled.attr,
	&dev_attr_rerun_aicl.attr,
	&dev_attr_rerun_apsd.attr,
	&dev_attr_ship_mode.attr,
	&dev_attr_die_temp_mc.attr,
	&dev_attr_usb_real_type.attr,
	&dev_attr_dp_dm.attr,
	&dev_attr_qc_opt_status.attr,
	&dev_attr_charger_temp_max_ddegc.attr,
	&dev_attr_skin_temp_health.attr,
	&dev_attr_dc_online.attr,
	&dev_attr_dc_suspend.attr,
	&dev_attr_dc_icl_ua.attr,
	&dev_attr_moisture_detected.attr,
	&dev_attr_moisture_detection_en.attr,
	&dev_attr_input_current_limited.attr,
	&dev_attr_die_health.attr,
	&dev_attr_connector_health.attr,
	&dev_attr_charge_done.attr,
	&dev_attr_aicl_done.attr,
	&dev_attr_pd_active.attr,
	&dev_attr_pd_current_max_ua.attr,
	&dev_attr_fcc_stepper_enable.attr,
	&dev_attr_force_recharge.attr,
	&dev_attr_therm_icl_limit_ua.attr,
	&dev_attr_flash_active.attr,
	&dev_attr_qnovo_pt_enable.attr,
	&dev_attr_voltage_qnovo.attr,
	&dev_attr_current_qnovo.attr,
	NULL,
};
static const struct attribute_group qcom_smb_sysfs_group = {
	.attrs = qcom_smb_sysfs_attrs,
};

const struct attribute_group *qcom_smb_sysfs_groups[] = {
	&qcom_smb_sysfs_group,
	NULL,
};

