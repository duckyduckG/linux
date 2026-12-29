// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * /sys/class/qnovo sysfs interface for Qualcomm PMIC Qnovo Gen2 / Gen5.
 */

#include <linux/bits.h>
#include <linux/device/class.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/power_supply.h>
#include <linux/sysfs.h>

#include "qcom-qnovo-common.h"

struct qnovo_param_info {
	const char *name;
	int start_addr;
	int num_regs;
	int mult;
	int div;
	int offset;
	int min_val;
	int max_val;
	bool pe_ctrl2_cb;
	const char *units;
};

struct qnovo_param_attr {
	struct class_attribute cattr;
	const struct qnovo_param_info *param;
};

static inline const struct qnovo_param_info *
to_param_info(const struct class_attribute *attr)
{
	return container_of_const(attr, struct qnovo_param_attr, cattr)->param;
}

/* ---------- Common class attributes ---------- */

static ssize_t version_show(const struct class *c,
			 const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);

	return sysfs_emit(buf, "%u.%u\n", chip->gen->drv_major,
			 chip->gen->drv_minor);
}
static CLASS_ATTR_RO(version);

static ssize_t ok_to_qnovo_show(const struct class *c,
				const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	int val = !qcom_voter_get_effective(&chip->not_ok_voter);

	if (chip->gen->gen == QCOM_QNOVO_GEN5) {
		struct qcom_power_voter *cp_dis =
			qcom_voter_find("CP_DISABLE");

		if (cp_dis)
			val = val && !!qcom_voter_get_effective(cp_dis);
	}

	return sysfs_emit(buf, "%d\n", val);
}
static CLASS_ATTR_RO(ok_to_qnovo);

static ssize_t qnovo_enable_show(const struct class *c,
				 const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	int disabled = qcom_voter_get_effective(&chip->disable_voter);

	return sysfs_emit(buf, "%d\n", !disabled);
}

static ssize_t qnovo_enable_store(const struct class *c,
				 const struct class_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	unsigned long val;

	if (kstrtoul(buf, 0, &val))
		return -EINVAL;

	qcom_qnovo_vote_or(&chip->disable_voter, QNOVO_USER_VOTER, !val);
	return count;
}
static CLASS_ATTR_RW(qnovo_enable);

static ssize_t pt_enable_show(const struct class *c,
			 const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	int disabled = qcom_voter_get_effective(&chip->pt_dis_voter);

	return sysfs_emit(buf, "%d\n", !disabled);
}

static ssize_t pt_enable_store(const struct class *c,
			 const struct class_attribute *attr,
			 const char *buf, size_t count)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	unsigned long val;

	if (kstrtoul(buf, 0, &val))
		return -EINVAL;

	qcom_qnovo_vote_or(&chip->pt_dis_voter, QNOVO_QNI_PT_VOTER, !val);
	return count;
}
static CLASS_ATTR_RW(pt_enable);

static ssize_t standalone_show(const struct class *c,
			 const struct class_attribute *attr, char *buf)
{
	struct qcom_power_voter *cp_dis = qcom_voter_find("CP_DISABLE");
	int val;

	if (!cp_dis)
		return -ENODEV;

	val = qcom_voter_get_client_vote(cp_dis, QNOVO_CLIENT_VOTER);
	return sysfs_emit(buf, "%d\n", val > 0 ? 1 : 0);
}

static ssize_t standalone_store(const struct class *c,
				const struct class_attribute *attr,
				const char *buf, size_t count)
{
	struct qcom_power_voter *cp_dis;
	unsigned long val;

	if (kstrtoul(buf, 0, &val))
		return -EINVAL;

	cp_dis = qcom_voter_find("CP_DISABLE");
	if (!cp_dis)
		return -ENODEV;

	qcom_qnovo_vote_or(cp_dis, QNOVO_CLIENT_VOTER, !!val);
	return count;
}
static CLASS_ATTR_RW(standalone);

static ssize_t fv_uV_request_show(const struct class *c,
				 const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	int val = chip->fv_uv_request;

	if (val == -EINVAL) {
		int smb_fv = qcom_smb_qnovo_get_fv_uv();

		if (smb_fv > 0)
			val = smb_fv;
	}

	return sysfs_emit(buf, "%d\n", val);
}

static ssize_t fv_uV_request_store(const struct class *c,
				 const struct class_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	unsigned long val;

	if (kstrtoul(buf, 0, &val))
		return -EINVAL;

	chip->fv_uv_request = val;
	if (!qcom_voter_get_effective(&chip->disable_voter))
		qcom_qnovo_batt_psy_update(chip, false);

	return count;
}
static CLASS_ATTR_RW(fv_uV_request);

static ssize_t fcc_uA_request_show(const struct class *c,
				 const struct class_attribute *attr,
				 char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	int val = chip->fcc_ua_request;

	if (val == -EINVAL) {
		int smb_fcc = qcom_smb_qnovo_get_fcc_ua();

		if (smb_fcc > 0)
			val = smb_fcc;
	}

	return sysfs_emit(buf, "%d\n", val);
}

static ssize_t fcc_uA_request_store(const struct class *c,
				 const struct class_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	unsigned long val;

	if (kstrtoul(buf, 0, &val))
		return -EINVAL;

	chip->fcc_ua_request = val;
	if (!qcom_voter_get_effective(&chip->disable_voter))
		qcom_qnovo_batt_psy_update(chip, false);

	return count;
}
static CLASS_ATTR_RW(fcc_uA_request);

/* ---------- Parameterized accessors ---------- */

static ssize_t qnovo_reg_show(const struct class *c,
			 const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	u16 regval;
	int rc;

	rc = qcom_qnovo_read(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	regval = (raw[1] << 8) | raw[0];
	return sysfs_emit(buf, "0x%04x\n", regval);
}

static ssize_t qnovo_reg_store(const struct class *c,
			 const struct class_attribute *attr,
			 const char *buf, size_t count)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	unsigned long val;
	int rc;

	if (kstrtoul(buf, 0, &val))
		return -EINVAL;

	raw[0] = val & 0xFF;
	raw[1] = (val >> 8) & 0xFF;

	rc = qcom_qnovo_write(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	if (p->pe_ctrl2_cb)
		qcom_qnovo_pe_ctrl2_written(chip, raw[0]);

	return count;
}

static ssize_t qnovo_time_show(const struct class *c,
			 const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	u16 regval;
	int val, rc;

	rc = qcom_qnovo_read(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	regval = (raw[1] << 8) | raw[0];
	val = ((regval * p->mult) / p->div) - p->offset;
	return sysfs_emit(buf, "%d\n", val);
}

static ssize_t qnovo_time_store(const struct class *c,
				const struct class_attribute *attr,
				const char *buf, size_t count)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	unsigned long val;
	u16 regval;
	int rc;

	if (kstrtoul(buf, 0, &val))
		return -EINVAL;

	if (val < (unsigned long)p->min_val || val > (unsigned long)p->max_val)
		return -ERANGE;

	regval = (((int)val + p->offset) * p->div) / p->mult;
	raw[0] = regval & 0xFF;
	raw[1] = (regval >> 8) & 0xFF;

	rc = qcom_qnovo_write(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	return count;
}

static ssize_t qnovo_current_show(const struct class *c,
				 const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	s64 regval_na, comp_na;
	int rc;

	rc = qcom_qnovo_read(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	/* Gen2 uses 14-bit two's complement current ADC readings */
	if (chip->gen->gen == QCOM_QNOVO_GEN2 && (raw[1] & BIT(5)))
		raw[1] |= GENMASK(7, 6);

	regval_na = (s16)((raw[1] << 8) | raw[0]);
	regval_na = div_s64(regval_na * p->mult, p->div) - p->offset;

	if (chip->gen->gen == QCOM_QNOVO_GEN2) {
		s64 gain = chip->external_rsense ? chip->external_i_gain_mega :
						 chip->internal_i_gain_mega;
		s64 off = chip->external_rsense ? chip->external_offset_na :
						 chip->internal_offset_na;

		comp_na = div_s64(regval_na * gain, 1000000) - off;
	} else {
		comp_na = regval_na;
	}

	return sysfs_emit(buf, "%d\n", (int)div_s64(comp_na, 1000));
}

static ssize_t qnovo_current_store(const struct class *c,
				 const struct class_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	long val_ua;
	s64 regval_na;
	int rc;

	if (kstrtol(buf, 0, &val_ua))
		return -EINVAL;

	if (val_ua < p->min_val || val_ua > p->max_val)
		return -ERANGE;

	regval_na = (s64)val_ua * 1000;
	regval_na = div_s64((regval_na + p->offset) * p->div, p->mult);
	raw[0] = regval_na & 0xFF;
	raw[1] = (regval_na >> 8) & 0xFF;

	rc = qcom_qnovo_write(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	return count;
}

static ssize_t qnovo_voltage_show(const struct class *c,
				 const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	s64 regval_nv, comp_nv;
	int rc;

	rc = qcom_qnovo_read(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	regval_nv = (raw[1] << 8) | raw[0];
	regval_nv = div_s64(regval_nv * p->mult, p->div) - p->offset;

	if (chip->gen->gen == QCOM_QNOVO_GEN2)
		comp_nv = div_s64(regval_nv * chip->v_gain_mega, 1000000) +
			 chip->offset_nv;
	else
		comp_nv = regval_nv;

	return sysfs_emit(buf, "%d\n", (int)div_s64(comp_nv, 1000));
}

static ssize_t qnovo_voltage_store(const struct class *c,
				 const struct class_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	unsigned long val_uv;
	s64 regval_nv;
	int rc;

	if (kstrtoul(buf, 0, &val_uv))
		return -EINVAL;

	if (val_uv < (unsigned long)p->min_val ||
	 val_uv > (unsigned long)p->max_val)
		return -ERANGE;

	if (chip->gen->gen == QCOM_QNOVO_GEN2) {
		regval_nv = (s64)val_uv * 1000 - chip->offset_nv;
		regval_nv = div_s64(regval_nv * 1000000, chip->v_gain_mega);
	} else {
		regval_nv = (s64)val_uv * 1000;
	}

	regval_nv = div_s64((regval_nv + p->offset) * p->div, p->mult);
	raw[0] = regval_nv & 0xFF;
	raw[1] = ((u64)regval_nv >> 8) & 0xFF;

	rc = qcom_qnovo_write(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	return count;
}

static ssize_t qnovo_coulomb_show(const struct class *c,
				 const struct class_attribute *attr, char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	s64 regval_uc, gain;
	int rc;

	rc = qcom_qnovo_read(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	regval_uc = (raw[1] << 8) | raw[0];
	regval_uc = div_s64(regval_uc * p->mult, p->div) - p->offset;
	gain = chip->external_rsense ? chip->external_i_gain_mega :
				 chip->internal_i_gain_mega;

	return sysfs_emit(buf, "%d\n",
			 (int)div_s64(regval_uc * gain, 1000000));
}

static ssize_t qnovo_coulomb_store(const struct class *c,
				 const struct class_attribute *attr,
				 const char *buf, size_t count)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	u8 raw[2] = { 0, 0 };
	unsigned long val_uc;
	s64 regval, gain;
	int rc;

	if (kstrtoul(buf, 0, &val_uc))
		return -EINVAL;

	if (val_uc < (unsigned long)p->min_val ||
	 val_uc > (unsigned long)p->max_val)
		return -ERANGE;

	gain = chip->external_rsense ? chip->external_i_gain_mega :
				 chip->internal_i_gain_mega;
	regval = div_s64((s64)val_uc * 1000000, gain);
	regval = div_s64((regval + p->offset) * p->div, p->mult);

	raw[0] = regval & 0xFF;
	raw[1] = ((u64)regval >> 8) & 0xFF;

	rc = qcom_qnovo_write(chip, p->start_addr, raw, p->num_regs);
	if (rc < 0)
		return rc;

	return count;
}

static ssize_t qnovo_batt_prop_show(const struct class *c,
				 const struct class_attribute *attr,
				 char *buf)
{
	struct qcom_qnovo_chip *chip = to_qnovo_chip(c);
	const struct qnovo_param_info *p = to_param_info(attr);
	int val = 0, rc;

	rc = qcom_qnovo_get_batt_prop(chip, p->start_addr, &val);
	if (rc < 0)
		return rc;

	return sysfs_emit(buf, "%d\n", val);
}

#define QNOVO_ATTR_RO(_sym, _name, _show, _param)			\
static struct qnovo_param_attr qnovo_attr_##_sym = {			\
	.cattr = __ATTR(_name, 0444, _show, NULL),			\
	.param = &(_param),						\
}

#define QNOVO_ATTR_RW(_sym, _name, _show, _store, _param)		\
static struct qnovo_param_attr qnovo_attr_##_sym = {			\
	.cattr = __ATTR(_name, 0644, _show, _store),			\
	.param = &(_param),						\
}

/* ---------- Shared battery telemetry parameters ---------- */

static const struct qnovo_param_info param_vbatt = {
	.name = "VBATT_uV",
	.start_addr = POWER_SUPPLY_PROP_VOLTAGE_NOW,
	.units = "uV",
};
static const struct qnovo_param_info param_ibatt = {
	.name = "IBATT_uA",
	.start_addr = POWER_SUPPLY_PROP_CURRENT_NOW,
	.units = "uA",
};
static const struct qnovo_param_info param_batttemp = {
	.name = "BATTTEMP_deciDegC",
	.start_addr = POWER_SUPPLY_PROP_TEMP,
	.units = "deciDegC",
};
static const struct qnovo_param_info param_battsoc = {
	.name = "BATTSOC",
	.start_addr = POWER_SUPPLY_PROP_CAPACITY,
	.units = "%",
};

QNOVO_ATTR_RO(vbatt, VBATT_uV, qnovo_batt_prop_show, param_vbatt);
QNOVO_ATTR_RO(ibatt, IBATT_uA, qnovo_batt_prop_show, param_ibatt);
QNOVO_ATTR_RO(batttemp, BATTTEMP_deciDegC, qnovo_batt_prop_show,
	 param_batttemp);
QNOVO_ATTR_RO(battsoc, BATTSOC, qnovo_batt_prop_show, param_battsoc);

/* ---------- Gen2 parameter table & attributes ---------- */

static const struct qnovo_param_info g2_pe_ctrl = {
	.name = "CTRL_REG", .start_addr = QNOVO2_PE_CTRL, .num_regs = 1,
};
static const struct qnovo_param_info g2_pe_ctrl2 = {
	.name = "PE_CTRL2_REG", .start_addr = QNOVO2_PE_CTRL2, .num_regs = 1,
	.pe_ctrl2_cb = true,
};
static const struct qnovo_param_info g2_ptrain_sts = {
	.name = "PTRAIN_STS", .start_addr = QNOVO2_PTRAIN_STS, .num_regs = 1,
};
static const struct qnovo_param_info g2_int_rt_sts = {
	.name = "INT_RT_STS", .start_addr = QNOVO2_INT_RT_STS, .num_regs = 1,
};
static const struct qnovo_param_info g2_err_sts2 = {
	.name = "RAW_CHGR_ERR", .start_addr = QNOVO2_ERROR_STS2, .num_regs = 1,
};
static const struct qnovo_param_info g2_prest1 = {
	.name = "PREST1", .start_addr = QNOVO2_PREST1_CTRL, .num_regs = 1,
	.mult = 5, .div = 1, .min_val = 5, .max_val = 255, .units = "mS",
};
static const struct qnovo_param_info g2_ppuls1 = {
	.name = "PPULS1", .start_addr = QNOVO2_PPULS1_LSB_CTRL, .num_regs = 2,
	.mult = 1600, .div = 1, .min_val = 30000, .max_val = 65535000,
	.units = "uC",
};
static const struct qnovo_param_info g2_nrest1 = {
	.name = "NREST1", .start_addr = QNOVO2_NREST1_CTRL, .num_regs = 1,
	.mult = 5, .div = 1, .min_val = 5, .max_val = 255, .units = "mS",
};
static const struct qnovo_param_info g2_npuls1 = {
	.name = "NPULS1", .start_addr = QNOVO2_NPULS1_CTRL, .num_regs = 1,
	.mult = 5, .div = 1, .min_val = 0, .max_val = 255, .units = "mS",
};
static const struct qnovo_param_info g2_ppcnt = {
	.name = "PPCNT", .start_addr = QNOVO2_PPCNT_CTRL, .num_regs = 1,
	.mult = 1, .div = 1, .min_val = 1, .max_val = 255, .units = "pulses",
};
static const struct qnovo_param_info g2_vlim1 = {
	.name = "VLIM1", .start_addr = QNOVO2_VLIM1_LSB_CTRL, .num_regs = 2,
	.mult = 610350, .div = 1, .min_val = 2200000, .max_val = 4500000,
	.units = "uV",
};
static const struct qnovo_param_info g2_pvolt1 = {
	.name = "PVOLT1", .start_addr = QNOVO2_PVOLT1_LSB, .num_regs = 2,
	.mult = 610350, .div = 1, .units = "uV",
};
static const struct qnovo_param_info g2_pcur1 = {
	.name = "PCUR1", .start_addr = QNOVO2_PCUR1_LSB, .num_regs = 2,
	.mult = 1220700, .div = 1, .units = "uA",
};
static const struct qnovo_param_info g2_pttime = {
	.name = "PTTIME", .start_addr = QNOVO2_PTTIME_STS, .num_regs = 1,
	.mult = 2, .div = 1, .units = "S",
};
static const struct qnovo_param_info g2_prest2 = {
	.name = "PREST2", .start_addr = QNOVO2_PREST2_LSB_CTRL, .num_regs = 2,
	.mult = 5, .div = 1, .min_val = 5, .max_val = 65535, .units = "mS",
};
static const struct qnovo_param_info g2_ppuls2 = {
	.name = "PPULS2", .start_addr = QNOVO2_PPULS2_LSB_CTRL, .num_regs = 2,
	.mult = 1600, .div = 1, .min_val = 30000, .max_val = 65535000,
	.units = "uC",
};
static const struct qnovo_param_info g2_nrest2 = {
	.name = "NREST2", .start_addr = QNOVO2_NREST2_CTRL, .num_regs = 1,
	.mult = 5, .div = 1, .offset = -5, .min_val = 5, .max_val = 255,
	.units = "mS",
};
static const struct qnovo_param_info g2_npuls2 = {
	.name = "NPULS2", .start_addr = QNOVO2_NPULS2_CTRL, .num_regs = 1,
	.mult = 5, .div = 1, .min_val = 0, .max_val = 255, .units = "mS",
};
static const struct qnovo_param_info g2_vlim2 = {
	.name = "VLIM2", .start_addr = QNOVO2_VLIM2_LSB_CTRL, .num_regs = 2,
	.mult = 610350, .div = 1, .min_val = 2200000, .max_val = 4500000,
	.units = "uV",
};
static const struct qnovo_param_info g2_pvolt2 = {
	.name = "PVOLT2", .start_addr = QNOVO2_PVOLT2_LSB, .num_regs = 2,
	.mult = 610350, .div = 1, .units = "uV",
};
static const struct qnovo_param_info g2_rvolt2 = {
	.name = "RVOLT2", .start_addr = QNOVO2_RVOLT2_LSB, .num_regs = 2,
	.mult = 610350, .div = 1, .units = "uV",
};
static const struct qnovo_param_info g2_pcur2 = {
	.name = "PCUR2", .start_addr = QNOVO2_PCUR2_LSB, .num_regs = 2,
	.mult = 1220700, .div = 1, .units = "uA",
};
static const struct qnovo_param_info g2_scnt = {
	.name = "SCNT", .start_addr = QNOVO2_SCNT, .num_regs = 1,
	.mult = 1, .div = 1, .min_val = 0, .max_val = 255, .units = "pulses",
};
static const struct qnovo_param_info g2_vmax = {
	.name = "VMAX", .start_addr = QNOVO2_VMAX_LSB, .num_regs = 2,
	.mult = 814000, .div = 1, .units = "uV",
};
static const struct qnovo_param_info g2_snum = {
	.name = "SNUM", .start_addr = QNOVO2_SNUM, .num_regs = 1,
	.mult = 1, .div = 1, .units = "pulses",
};

QNOVO_ATTR_RW(g2_pe_ctrl, PE_CTRL_REG, qnovo_reg_show, qnovo_reg_store,
	 g2_pe_ctrl);
QNOVO_ATTR_RW(g2_pe_ctrl2, PE_CTRL2_REG, qnovo_reg_show, qnovo_reg_store,
	 g2_pe_ctrl2);
QNOVO_ATTR_RO(g2_ptrain_sts, PTRAIN_STS_REG, qnovo_reg_show, g2_ptrain_sts);
QNOVO_ATTR_RO(g2_int_rt_sts, INT_RT_STS_REG, qnovo_reg_show, g2_int_rt_sts);
QNOVO_ATTR_RO(g2_err_sts2, ERR_STS2_REG, qnovo_reg_show, g2_err_sts2);
QNOVO_ATTR_RW(g2_prest1, PREST1_mS, qnovo_time_show, qnovo_time_store,
	 g2_prest1);
QNOVO_ATTR_RW(g2_ppuls1, PPULS1_uC, qnovo_coulomb_show, qnovo_coulomb_store,
	 g2_ppuls1);
QNOVO_ATTR_RW(g2_nrest1, NREST1_mS, qnovo_time_show, qnovo_time_store,
	 g2_nrest1);
QNOVO_ATTR_RW(g2_npuls1, NPULS1_mS, qnovo_time_show, qnovo_time_store,
	 g2_npuls1);
QNOVO_ATTR_RW(g2_ppcnt, PPCNT, qnovo_time_show, qnovo_time_store, g2_ppcnt);
QNOVO_ATTR_RW(g2_vlim1, VLIM1_uV, qnovo_voltage_show, qnovo_voltage_store,
	 g2_vlim1);
QNOVO_ATTR_RO(g2_pvolt1, PVOLT1_uV, qnovo_voltage_show, g2_pvolt1);
QNOVO_ATTR_RO(g2_pcur1, PCUR1_uA, qnovo_current_show, g2_pcur1);
QNOVO_ATTR_RO(g2_pttime, PTTIME_S, qnovo_time_show, g2_pttime);
QNOVO_ATTR_RW(g2_prest2, PREST2_mS, qnovo_time_show, qnovo_time_store,
	 g2_prest2);
QNOVO_ATTR_RW(g2_ppuls2, PPULS2_uC, qnovo_coulomb_show, qnovo_coulomb_store,
	 g2_ppuls2);
QNOVO_ATTR_RW(g2_nrest2, NREST2_mS, qnovo_time_show, qnovo_time_store,
	 g2_nrest2);
QNOVO_ATTR_RW(g2_npuls2, NPULS2_mS, qnovo_time_show, qnovo_time_store,
	 g2_npuls2);
QNOVO_ATTR_RW(g2_vlim2, VLIM2_uV, qnovo_voltage_show, qnovo_voltage_store,
	 g2_vlim2);
QNOVO_ATTR_RO(g2_pvolt2, PVOLT2_uV, qnovo_voltage_show, g2_pvolt2);
QNOVO_ATTR_RO(g2_rvolt2, RVOLT2_uV, qnovo_voltage_show, g2_rvolt2);
QNOVO_ATTR_RO(g2_pcur2, PCUR2_uA, qnovo_current_show, g2_pcur2);
QNOVO_ATTR_RW(g2_scnt, SCNT, qnovo_time_show, qnovo_time_store, g2_scnt);
QNOVO_ATTR_RO(g2_vmax, VMAX_uV, qnovo_voltage_show, g2_vmax);
QNOVO_ATTR_RO(g2_snum, SNUM, qnovo_time_show, g2_snum);

static struct attribute *qnovo_gen2_attrs[] = {
	&class_attr_version.attr,
	&class_attr_ok_to_qnovo.attr,
	&class_attr_qnovo_enable.attr,
	&class_attr_pt_enable.attr,
	&class_attr_fv_uV_request.attr,
	&class_attr_fcc_uA_request.attr,
	&qnovo_attr_g2_pe_ctrl.cattr.attr,
	&qnovo_attr_g2_pe_ctrl2.cattr.attr,
	&qnovo_attr_g2_ptrain_sts.cattr.attr,
	&qnovo_attr_g2_int_rt_sts.cattr.attr,
	&qnovo_attr_g2_err_sts2.cattr.attr,
	&qnovo_attr_g2_prest1.cattr.attr,
	&qnovo_attr_g2_ppuls1.cattr.attr,
	&qnovo_attr_g2_nrest1.cattr.attr,
	&qnovo_attr_g2_npuls1.cattr.attr,
	&qnovo_attr_g2_ppcnt.cattr.attr,
	&qnovo_attr_g2_vlim1.cattr.attr,
	&qnovo_attr_g2_pvolt1.cattr.attr,
	&qnovo_attr_g2_pcur1.cattr.attr,
	&qnovo_attr_g2_pttime.cattr.attr,
	&qnovo_attr_g2_prest2.cattr.attr,
	&qnovo_attr_g2_ppuls2.cattr.attr,
	&qnovo_attr_g2_nrest2.cattr.attr,
	&qnovo_attr_g2_npuls2.cattr.attr,
	&qnovo_attr_g2_vlim2.cattr.attr,
	&qnovo_attr_g2_pvolt2.cattr.attr,
	&qnovo_attr_g2_rvolt2.cattr.attr,
	&qnovo_attr_g2_pcur2.cattr.attr,
	&qnovo_attr_g2_scnt.cattr.attr,
	&qnovo_attr_g2_vmax.cattr.attr,
	&qnovo_attr_g2_snum.cattr.attr,
	&qnovo_attr_vbatt.cattr.attr,
	&qnovo_attr_ibatt.cattr.attr,
	&qnovo_attr_batttemp.cattr.attr,
	&qnovo_attr_battsoc.cattr.attr,
	NULL
};

static const struct attribute_group qnovo_gen2_group = {
	.attrs = qnovo_gen2_attrs,
};

const struct attribute_group *const qcom_qnovo_gen2_class_groups[] = {
	&qnovo_gen2_group,
	NULL
};

/* ---------- Gen5 parameter table & attributes ---------- */

static const struct qnovo_param_info g5_pe_ctrl = {
	.name = "CTRL_REG", .start_addr = QNOVO5_PE_CTRL, .num_regs = 1,
};
static const struct qnovo_param_info g5_ptrain_sts = {
	.name = "PTRAIN_STS", .start_addr = QNOVO5_PTRAIN_STS, .num_regs = 1,
};
static const struct qnovo_param_info g5_err_sts = {
	.name = "RAW_CHGR_ERR", .start_addr = QNOVO5_ERROR_STS, .num_regs = 1,
};
static const struct qnovo_param_info g5_error_mask = {
	.name = "ERROR_MASK", .start_addr = QNOVO5_ERROR_MASK, .num_regs = 1,
};
static const struct qnovo_param_info g5_prest1 = {
	.name = "PREST1", .start_addr = QNOVO5_PREST1_CTRL, .num_regs = 1,
	.mult = 976650, .div = 1000, .min_val = 0, .max_val = 249135,
	.units = "uS",
};
static const struct qnovo_param_info g5_nrest1 = {
	.name = "NREST1", .start_addr = QNOVO5_NREST1_CTRL, .num_regs = 1,
	.mult = 976650, .div = 1000, .min_val = 0, .max_val = 249135,
	.units = "uS",
};
static const struct qnovo_param_info g5_npuls1 = {
	.name = "NPULS1", .start_addr = QNOVO5_NPULS1_CTRL, .num_regs = 1,
	.mult = 976650, .div = 1000, .min_val = 0, .max_val = 249135,
	.units = "uS",
};
static const struct qnovo_param_info g5_ppcnt = {
	.name = "PPCNT", .start_addr = QNOVO5_PPCNT, .num_regs = 1,
	.mult = 1, .div = 1, .min_val = 1, .max_val = 255, .units = "pulses",
};
static const struct qnovo_param_info g5_ppcnt_max = {
	.name = "PPCNT_MAX", .start_addr = QNOVO5_PPCNT_MAX_CTRL, .num_regs = 1,
	.mult = 1, .div = 1, .min_val = 1, .max_val = 255, .units = "pulses",
};
static const struct qnovo_param_info g5_vlim1 = {
	.name = "VLIM1", .start_addr = QNOVO5_VLIM1_LSB_CTRL, .num_regs = 2,
	.mult = 194637, .div = 1, .min_val = 2200000, .max_val = 4500000,
	.units = "uV",
};
static const struct qnovo_param_info g5_pvolt1 = {
	.name = "PVOLT1", .start_addr = QNOVO5_PVOLT1_LSB, .num_regs = 2,
	.mult = 194637, .div = 1, .units = "uV",
};
static const struct qnovo_param_info g5_pcurr1 = {
	.name = "PCURR1", .start_addr = QNOVO5_PCURR1_LSB, .num_regs = 2,
	.mult = 488281, .div = 1, .units = "uA",
};
static const struct qnovo_param_info g5_pcurr1_sum = {
	.name = "PCURR1_SUM", .start_addr = QNOVO5_PCURR1_SUM_LSB,
	.num_regs = 2, .mult = 488281, .div = 1, .units = "uA",
};
static const struct qnovo_param_info g5_pcurr1_terminal = {
	.name = "PCURR1_TERMINAL", .start_addr = QNOVO5_PCURR1_TERMINAL_LSB,
	.num_regs = 2, .mult = 488281, .div = 1, .min_val = -10000000,
	.max_val = 10000000, .units = "uA",
};
static const struct qnovo_param_info g5_pttime = {
	.name = "PTTIME", .start_addr = QNOVO5_PTTIME_LSB, .num_regs = 2,
	.mult = 1, .div = 1, .units = "S",
};
static const struct qnovo_param_info g5_pttime_max = {
	.name = "PTTIME_MAX", .start_addr = QNOVO5_PTTIME_MAX_LSB,
	.num_regs = 2, .mult = 1, .div = 1, .min_val = 0, .max_val = 65535,
	.units = "S",
};
static const struct qnovo_param_info g5_nrest2 = {
	.name = "NREST2", .start_addr = QNOVO5_NREST2_CTRL, .num_regs = 1,
	.mult = 976650, .div = 1000, .min_val = 0, .max_val = 249135,
	.units = "uS",
};
static const struct qnovo_param_info g5_npuls2 = {
	.name = "NPULS2", .start_addr = QNOVO5_NPULS2_CTRL, .num_regs = 1,
	.mult = 976650, .div = 1000, .min_val = 0, .max_val = 249135,
	.units = "uS",
};
static const struct qnovo_param_info g5_vlim2 = {
	.name = "VLIM2", .start_addr = QNOVO5_VLIM2_LSB_CTRL, .num_regs = 2,
	.mult = 194637, .div = 1, .min_val = 2200000, .max_val = 4500000,
	.units = "uV",
};
static const struct qnovo_param_info g5_pvolt2 = {
	.name = "PVOLT2", .start_addr = QNOVO5_PVOLT2_LSB, .num_regs = 2,
	.mult = 194637, .div = 1, .units = "uV",
};
static const struct qnovo_param_info g5_rvolt2 = {
	.name = "RVOLT2", .start_addr = QNOVO5_RVOLT2_LSB, .num_regs = 2,
	.mult = 194637, .div = 1, .units = "uV",
};
static const struct qnovo_param_info g5_pcurr2 = {
	.name = "PCURR2", .start_addr = QNOVO5_PCURR2_LSB, .num_regs = 2,
	.mult = 488281, .div = 1, .units = "uA",
};
static const struct qnovo_param_info g5_nrest3 = {
	.name = "NREST3", .start_addr = QNOVO5_NREST3_CTRL, .num_regs = 1,
	.mult = 976650, .div = 1000, .min_val = 0, .max_val = 249135,
	.units = "uS",
};
static const struct qnovo_param_info g5_npuls3 = {
	.name = "NPULS3", .start_addr = QNOVO5_NPULS3_CTRL, .num_regs = 1,
	.mult = 976650, .div = 1000, .min_val = 0, .max_val = 249135,
	.units = "uS",
};
static const struct qnovo_param_info g5_rvolt3_vmax = {
	.name = "RVOLT3_VMAX", .start_addr = QNOVO5_RVOLT3_VMAX_LSB,
	.num_regs = 2, .mult = 194637, .div = 1, .units = "uV",
};
static const struct qnovo_param_info g5_rvolt3_vmax_snum = {
	.name = "SNUM", .start_addr = QNOVO5_RVOLT3_VMAX_SNUM, .num_regs = 1,
	.mult = 1, .div = 1, .units = "pulses",
};

QNOVO_ATTR_RW(g5_pe_ctrl, PE_CTRL_REG, qnovo_reg_show, qnovo_reg_store,
	 g5_pe_ctrl);
QNOVO_ATTR_RO(g5_ptrain_sts, PTRAIN_STS_REG, qnovo_reg_show, g5_ptrain_sts);
QNOVO_ATTR_RO(g5_err_sts, ERR_STS_REG, qnovo_reg_show, g5_err_sts);
QNOVO_ATTR_RW(g5_error_mask, ERROR_MASK, qnovo_reg_show, qnovo_reg_store,
	 g5_error_mask);
QNOVO_ATTR_RW(g5_prest1, PREST1_uS, qnovo_time_show, qnovo_time_store,
	 g5_prest1);
QNOVO_ATTR_RW(g5_nrest1, NREST1_uS, qnovo_time_show, qnovo_time_store,
	 g5_nrest1);
QNOVO_ATTR_RW(g5_npuls1, NPULS1_uS, qnovo_time_show, qnovo_time_store,
	 g5_npuls1);
QNOVO_ATTR_RO(g5_ppcnt, PPCNT, qnovo_time_show, g5_ppcnt);
QNOVO_ATTR_RW(g5_ppcnt_max, PPCNT_MAX, qnovo_time_show, qnovo_time_store,
	 g5_ppcnt_max);
QNOVO_ATTR_RW(g5_vlim1, VLIM1_uV, qnovo_voltage_show, qnovo_voltage_store,
	 g5_vlim1);
QNOVO_ATTR_RO(g5_pvolt1, PVOLT1_uV, qnovo_voltage_show, g5_pvolt1);
QNOVO_ATTR_RO(g5_pcurr1, PCURR1_uA, qnovo_current_show, g5_pcurr1);
QNOVO_ATTR_RO(g5_pcurr1_sum, PCURR1_SUM_uA, qnovo_current_show, g5_pcurr1_sum);
QNOVO_ATTR_RW(g5_pcurr1_terminal, PCURR1_TERMINAL_uA, qnovo_current_show,
	 qnovo_current_store, g5_pcurr1_terminal);
QNOVO_ATTR_RO(g5_pttime, PTTIME_S, qnovo_time_show, g5_pttime);
QNOVO_ATTR_RW(g5_pttime_max, PTTIME_MAX_S, qnovo_time_show, qnovo_time_store,
	 g5_pttime_max);
QNOVO_ATTR_RW(g5_nrest2, NREST2_uS, qnovo_time_show, qnovo_time_store,
	 g5_nrest2);
QNOVO_ATTR_RW(g5_npuls2, NPULS2_uS, qnovo_time_show, qnovo_time_store,
	 g5_npuls2);
QNOVO_ATTR_RW(g5_vlim2, VLIM2_uV, qnovo_voltage_show, qnovo_voltage_store,
	 g5_vlim2);
QNOVO_ATTR_RO(g5_pvolt2, PVOLT2_uV, qnovo_voltage_show, g5_pvolt2);
QNOVO_ATTR_RO(g5_rvolt2, RVOLT2_uV, qnovo_voltage_show, g5_rvolt2);
QNOVO_ATTR_RO(g5_pcurr2, PCURR2_uA, qnovo_current_show, g5_pcurr2);
QNOVO_ATTR_RW(g5_nrest3, NREST3_uS, qnovo_time_show, qnovo_time_store,
	 g5_nrest3);
QNOVO_ATTR_RW(g5_npuls3, NPULS3_uS, qnovo_time_show, qnovo_time_store,
	 g5_npuls3);
QNOVO_ATTR_RO(g5_rvolt3_vmax, RVOLT3_VMAX_uV, qnovo_voltage_show,
	 g5_rvolt3_vmax);
QNOVO_ATTR_RO(g5_rvolt3_vmax_snum, RVOLT3_VMAX_SNUM, qnovo_time_show,
	 g5_rvolt3_vmax_snum);

static struct attribute *qnovo_gen5_attrs[] = {
	&class_attr_version.attr,
	&class_attr_ok_to_qnovo.attr,
	&class_attr_qnovo_enable.attr,
	&class_attr_pt_enable.attr,
	&class_attr_standalone.attr,
	&class_attr_fv_uV_request.attr,
	&class_attr_fcc_uA_request.attr,
	&qnovo_attr_g5_pe_ctrl.cattr.attr,
	&qnovo_attr_g5_ptrain_sts.cattr.attr,
	&qnovo_attr_g5_err_sts.cattr.attr,
	&qnovo_attr_g5_error_mask.cattr.attr,
	&qnovo_attr_g5_prest1.cattr.attr,
	&qnovo_attr_g5_nrest1.cattr.attr,
	&qnovo_attr_g5_npuls1.cattr.attr,
	&qnovo_attr_g5_ppcnt.cattr.attr,
	&qnovo_attr_g5_ppcnt_max.cattr.attr,
	&qnovo_attr_g5_vlim1.cattr.attr,
	&qnovo_attr_g5_pvolt1.cattr.attr,
	&qnovo_attr_g5_pcurr1.cattr.attr,
	&qnovo_attr_g5_pcurr1_sum.cattr.attr,
	&qnovo_attr_g5_pcurr1_terminal.cattr.attr,
	&qnovo_attr_g5_pttime.cattr.attr,
	&qnovo_attr_g5_pttime_max.cattr.attr,
	&qnovo_attr_g5_nrest2.cattr.attr,
	&qnovo_attr_g5_npuls2.cattr.attr,
	&qnovo_attr_g5_vlim2.cattr.attr,
	&qnovo_attr_g5_pvolt2.cattr.attr,
	&qnovo_attr_g5_rvolt2.cattr.attr,
	&qnovo_attr_g5_pcurr2.cattr.attr,
	&qnovo_attr_g5_nrest3.cattr.attr,
	&qnovo_attr_g5_npuls3.cattr.attr,
	&qnovo_attr_g5_rvolt3_vmax.cattr.attr,
	&qnovo_attr_g5_rvolt3_vmax_snum.cattr.attr,
	&qnovo_attr_vbatt.cattr.attr,
	&qnovo_attr_ibatt.cattr.attr,
	&qnovo_attr_batttemp.cattr.attr,
	&qnovo_attr_battsoc.cattr.attr,
	NULL
};

static const struct attribute_group qnovo_gen5_group = {
	.attrs = qnovo_gen5_attrs,
};

const struct attribute_group *const qcom_qnovo_gen5_class_groups[] = {
	&qnovo_gen5_group,
	NULL
};
