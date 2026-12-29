/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qualcomm PMIC unified Qnovo Gen2 / Gen5 pulse-charging engine header.
 */

#ifndef __QCOM_QNOVO_COMMON_H__
#define __QCOM_QNOVO_COMMON_H__

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/device/class.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pinctrl/consumer.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include "qcom-fg-common.h"
#include "qcom-jeita-common.h"
#include "qcom-smb-common.h"

enum qcom_qnovo_gen {
	QCOM_QNOVO_GEN2 = 2,
	QCOM_QNOVO_GEN5 = 5,
};

/*
 * Gen2 Qnovo registers (PMI8998 / PM660) — offsets relative to peripheral base.
 * Registers >= 0x40 require SPMI secure unlock (0xA5 to page offset 0xD0).
 */
#define QNOVO2_REVISION1		0x00
#define QNOVO2_REVISION2		0x01
#define QNOVO2_PERPH_TYPE		0x04
#define QNOVO2_PERPH_SUBTYPE		0x05
#define QNOVO2_PTTIME_STS		0x07
#define QNOVO2_PTRAIN_STS		0x08
#define QNOVO2_ERROR_STS		0x09
#define QNOVO2_ERROR_BIT		BIT(0)
#define QNOVO2_ERROR_STS2		0x0A
#define QNOVO2_ERROR_CHARGING_DISABLED	BIT(1)
#define QNOVO2_INT_RT_STS		0x10
#define QNOVO2_INT_SET_TYPE		0x11
#define QNOVO2_INT_POLARITY_HIGH	0x12
#define QNOVO2_INT_POLARITY_LOW		0x13
#define QNOVO2_INT_LATCHED_CLR		0x14
#define QNOVO2_INT_EN_SET		0x15
#define QNOVO2_INT_EN_CLR		0x16
#define QNOVO2_INT_LATCHED_STS		0x18
#define QNOVO2_INT_PENDING_STS		0x19
#define QNOVO2_INT_MID_SEL		0x1A
#define QNOVO2_INT_PRIORITY		0x1B

#define QNOVO2_PE_CTRL			0x40
#define QNOVO2_PREST1_CTRL		0x41
#define QNOVO2_PPULS1_LSB_CTRL		0x42
#define QNOVO2_PPULS1_MSB_CTRL		0x43
#define QNOVO2_NREST1_CTRL		0x44
#define QNOVO2_NPULS1_CTRL		0x45
#define QNOVO2_PPCNT_CTRL		0x46
#define QNOVO2_VLIM1_LSB_CTRL		0x47
#define QNOVO2_VLIM1_MSB_CTRL		0x48
#define QNOVO2_PTRAIN_EN		0x49
#define QNOVO2_PTRAIN_EN_BIT		BIT(0)
#define QNOVO2_PE_CTRL2			0x4A

#define QNOVO2_PREST2_LSB_CTRL		0x50
#define QNOVO2_PREST2_MSB_CTRL		0x51
#define QNOVO2_PPULS2_LSB_CTRL		0x52
#define QNOVO2_PPULS2_MSB_CTRL		0x53
#define QNOVO2_NREST2_CTRL		0x54
#define QNOVO2_NPULS2_CTRL		0x55
#define QNOVO2_VLIM2_LSB_CTRL		0x56
#define QNOVO2_VLIM2_MSB_CTRL		0x57

#define QNOVO2_PVOLT1_LSB		0x60
#define QNOVO2_PVOLT1_MSB		0x61
#define QNOVO2_PCUR1_LSB		0x62
#define QNOVO2_PCUR1_MSB		0x63

#define QNOVO2_PVOLT2_LSB		0x70
#define QNOVO2_PVOLT2_MSB		0x71
#define QNOVO2_RVOLT2_LSB		0x72
#define QNOVO2_RVOLT2_MSB		0x73
#define QNOVO2_PCUR2_LSB		0x74
#define QNOVO2_PCUR2_MSB		0x75

#define QNOVO2_SCNT			0x80
#define QNOVO2_VMAX_LSB			0x90
#define QNOVO2_VMAX_MSB			0x91
#define QNOVO2_SNUM			0x92

/* Gen2 calibration & control registers (suffix 0 = external rsense) */
#define QNOVO2_IADC_OFFSET_0		0xA0
#define QNOVO2_IADC_OFFSET_1		0xA1
#define QNOVO2_IADC_GAIN_0		0xA2
#define QNOVO2_IADC_GAIN_1		0xA3
#define QNOVO2_VADC_OFFSET		0xA4
#define QNOVO2_VADC_GAIN		0xA5
#define QNOVO2_IADC_GAIN_2		0xA6
#define QNOVO2_SPARE			0xA7
#define QNOVO2_STRM_CTRL		0xA8
#define QNOVO2_IADC_OFFSET_OVR_VAL	0xA9
#define QNOVO2_IADC_OFFSET_OVR		0xAA

#define QNOVO2_DISABLE_CHARGING		0xAB
#define QNOVO2_ERR_SWITCHER_DISABLED	BIT(7)
#define QNOVO2_ERR_JEITA_SOFT_CONDITION	BIT(6)
#define QNOVO2_ERR_BAT_OV		BIT(5)
#define QNOVO2_ERR_CV_MODE		BIT(4)
#define QNOVO2_ERR_BATTERY_MISSING	BIT(3)
#define QNOVO2_ERR_SAFETY_TIMER_EXPIRED	BIT(2)
#define QNOVO2_ERR_CHARGING_DISABLED	BIT(1)
#define QNOVO2_ERR_JEITA_HARD_CONDITION	BIT(0)

#define QNOVO2_TR_IADC_OFFSET_0		0xF1
#define QNOVO2_TR_IADC_OFFSET_1		0xF2

#define QNOVO2_SEC_ACCESS		0xD0
#define QNOVO2_SEC_ACCESS_KEY		0xA5

#define QNOVO2_IADC_LSB_NA		2441400LL
#define QNOVO2_VADC_LSB_NA		1220700LL
#define QNOVO2_GAIN_LSB_FACTOR		976560LL

/*
 * Gen5 Qnovo5 registers (PM8150B / PM7250B) — offsets relative to base.
 */
#define QNOVO5_PE_CTRL			0x45
#define QNOVO5_PTRAIN_EN_BIT		BIT(7)

#define QNOVO5_NREST1_CTRL		0x4A
#define QNOVO5_NPULS1_CTRL		0x4B
#define QNOVO5_PREST1_CTRL		0x4C
#define QNOVO5_NREST2_CTRL		0x4D
#define QNOVO5_NPULS2_CTRL		0x4E
#define QNOVO5_NREST3_CTRL		0x4F
#define QNOVO5_NPULS3_CTRL		0x50
#define QNOVO5_ERROR_MASK		0x51
#define QNOVO5_VLIM1_LSB_CTRL		0x52
#define QNOVO5_VLIM1_MSB_CTRL		0x53
#define QNOVO5_VLIM2_LSB_CTRL		0x54
#define QNOVO5_VLIM2_MSB_CTRL		0x55
#define QNOVO5_PVOLT1_LSB		0x56
#define QNOVO5_PVOLT1_MSB		0x57
#define QNOVO5_RVOLT2_LSB		0x58
#define QNOVO5_RVOLT2_MSB		0x59
#define QNOVO5_PVOLT2_LSB		0x5A
#define QNOVO5_PVOLT2_MSB		0x5B
#define QNOVO5_PCURR1_LSB		0x5C
#define QNOVO5_PCURR1_MSB		0x5D
#define QNOVO5_PCURR2_LSB		0x5E
#define QNOVO5_PCURR2_MSB		0x5F
#define QNOVO5_PCURR1_SUM_LSB		0x60
#define QNOVO5_PCURR1_SUM_MSB		0x61
#define QNOVO5_PCURR1_TERMINAL_LSB	0x62
#define QNOVO5_PCURR1_TERMINAL_MSB	0x63
#define QNOVO5_PTTIME_LSB		0x64
#define QNOVO5_PTTIME_MSB		0x65
#define QNOVO5_PPCNT			0x66
#define QNOVO5_PPCNT_MAX_CTRL		0x67
#define QNOVO5_RVOLT3_VMAX_LSB		0x68
#define QNOVO5_RVOLT3_VMAX_MSB		0x69
#define QNOVO5_RVOLT3_VMAX_SNUM		0x6A
#define QNOVO5_PTTIME_MAX_LSB		0x6C
#define QNOVO5_PTTIME_MAX_MSB		0x6D
#define QNOVO5_PHASE			0x6E
#define QNOVO5_P2_TICK			0x6F
#define QNOVO5_PTRAIN_STS		0x70
#define QNOVO5_ERROR_STS		0x71

#define QNOVO5_ERR_CHARGING_DISABLED	BIT(6)
#define QNOVO5_ERR_JEITA_HARD_CONDITION	BIT(5)
#define QNOVO5_ERR_JEITA_SOFT_CONDITION	BIT(4)
#define QNOVO5_ERR_CV_MODE		BIT(3)
#define QNOVO5_ERR_SAFETY_TIMER_EXPIRED	BIT(2)
#define QNOVO5_ERR_BAT_OV		BIT(1)
#define QNOVO5_ERR_BATTERY_MISSING	BIT(0)

/* Internal voter client identifiers */
#define QNOVO_USER_VOTER		"user_voter"
#define QNOVO_SHUTDOWN_VOTER		"shutdown_voter"
#define QNOVO_OK_TO_QNOVO_VOTER		"ok_to_qnovo_voter"
#define QNOVO_HW_OK_VOTER		"HW_OK_TO_QNOVO_VOTER"
#define QNOVO_OVERALL_VOTER		"QNOVO_OVERALL_VOTER"
#define QNOVO_QNI_PT_VOTER		"QNI_PT_VOTER"
#define QNOVO_ESR_VOTER			"ESR_VOTER"
#define QNOVO_CHG_READY_VOTER		"CHG_READY_VOTER"
#define QNOVO_USB_READY_VOTER		"USB_READY_VOTER"
#define QNOVO_DC_READY_VOTER		"DC_READY_VOTER"
#define QNOVO_PT_RESTART_VOTER		"PT_RESTART_VOTER"
#define QNOVO_REG_WRITE_VOTER		"REG_WRITE_VOTER"
#define QNOVO_CLIENT_VOTER		"qnovo_voter"

#define QNOVO_DEBOUNCE_MS		15000

struct qcom_qnovo_gen_data {
	const char *name;
	enum qcom_qnovo_gen gen;
	u8 drv_major;
	u8 drv_minor;
	bool secure_access;
	unsigned long irq_flags;
};

struct qcom_qnovo_chip {
	struct device *dev;
	struct regmap *regmap;
	const struct qcom_qnovo_gen_data *gen;
	u32 base;
	int irq_ptrain_done;

	struct mutex write_lock;
	struct class qnovo_class;
	bool class_registered;

	/* DT properties */
	bool external_rsense;
	bool enable_for_dc;

	/* Optional Gen5 pinctrl states */
	struct pinctrl *pinctrl;
	struct pinctrl_state *pinctrl_state1;
	struct pinctrl_state *pinctrl_state2;

	/* Gen2 ADC calibration constants */
	s64 external_offset_na;
	s64 internal_offset_na;
	s64 offset_nv;
	s64 external_i_gain_mega;
	s64 internal_i_gain_mega;
	s64 v_gain_mega;

	/* Internal voters */
	struct qcom_power_voter disable_voter;
	struct qcom_power_voter pt_dis_voter;
	struct qcom_power_voter not_ok_voter;
	struct qcom_power_voter chg_ready_voter;
	struct qcom_power_voter awake_voter;
	struct qcom_power_voter auto_esr_voter;

	/* Power supply telemetry & notifications */
	struct notifier_block nb;
	bool nb_registered;
	struct power_supply *batt_psy;
	struct power_supply *usb_psy;
	struct power_supply *dc_psy;

	/* Requested charger ceilings */
	int fv_uv_request;
	int fcc_ua_request;

	/* Debounced source presence */
	bool usb_present;
	bool dc_present;

	struct work_struct status_change_work;
	struct delayed_work usb_debounce_work;
	struct delayed_work dc_debounce_work;
	struct delayed_work ptrain_restart_work;
};

static inline struct qcom_qnovo_chip *to_qnovo_chip(const struct class *c)
{
	return container_of((struct class *)c, struct qcom_qnovo_chip,
			 qnovo_class);
}

static inline int qcom_qnovo_vote_or(struct qcom_power_voter *voter,
				 const char *client, bool enable)
{
	return qcom_voter_vote(voter, client, enable, enable ? 1 : 0);
}

/* Core register and coordination helpers shared with sysfs */
int qcom_qnovo_read(struct qcom_qnovo_chip *chip, u16 addr, u8 *buf, int len);
int qcom_qnovo_write(struct qcom_qnovo_chip *chip, u16 addr, const u8 *buf,
		 int len);
int qcom_qnovo_masked_write(struct qcom_qnovo_chip *chip, u16 addr, u8 mask,
			 u8 val);
int qcom_qnovo_batt_psy_update(struct qcom_qnovo_chip *chip, bool disable);
int qcom_qnovo_get_batt_prop(struct qcom_qnovo_chip *chip,
			 enum power_supply_property prop, int *val);
void qcom_qnovo_pe_ctrl2_written(struct qcom_qnovo_chip *chip, u8 val);

/* Sysfs class groups (defined in qcom-common-qnovo-sysfs.c) */
extern const struct attribute_group *const qcom_qnovo_gen2_class_groups[];
extern const struct attribute_group *const qcom_qnovo_gen5_class_groups[];

#endif /* __QCOM_QNOVO_COMMON_H__ */
