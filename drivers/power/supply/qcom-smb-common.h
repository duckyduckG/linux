/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qualcomm PMIC unified SMB Gen2 / Gen5 Switch-Mode Battery Charger header.
 */

#ifndef __QCOM_SMB_COMMON_H__
#define __QCOM_SMB_COMMON_H__

#include <linux/types.h>

enum qcom_smb_gen {
	QCOM_SMB_GEN2 = 2,
	QCOM_SMB_GEN5 = 5,
};

struct qcom_smb_param {
	const char *name;
	u16 reg;		/* Offset from CHGR_BASE (0x1000) */
	u32 min_u;
	u32 max_u;
	u32 step_u;
};

#define SMB_WA_OTG_SOFTSTART	BIT(0)
#define SMB_WA_OTG_HALT_1_8	BIT(1)
#define SMB_WA_BOOST_BACK	BIT(2)
#define SMB_WA_OV_IRQ		BIT(3)
#define SMB_WA_CHG_TERMINATION	BIT(4)
#define SMB_WA_DCDC_HPWR_3P6V	BIT(5)
#define SMB_WA_SW_THERM_REG	BIT(6)
#define SMB_WA_WEAK_ADAPTER	BIT(7)
#define SMB_WA_USBIN_OV_DBC	BIT(8)

struct qcom_smb_gen_data {
	const char *name;
	enum qcom_smb_gen gen;
	u32 wa_flags;

	struct qcom_smb_param fcc;
	struct qcom_smb_param fv;
	struct qcom_smb_param usb_icl;
	struct qcom_smb_param dc_icl;
	struct qcom_smb_param icl_max_stat;
	struct qcom_smb_param icl_stat;
	struct qcom_smb_param otg_cl;

	/* Relative offsets from CHGR_BASE (0x1000) */
	u16 power_path_reg;
	u16 aicl_status_reg;
	u16 otg_status_reg;
	u16 otg_cmd_reg;
	u16 otg_cfg_reg;
	u16 otg_eng_cfg_reg;
	u16 freq_reg;
	u32 freq_min_khz;
	u32 freq_max_khz;
	u16 typec_vbus_reg;
	u8 typec_vbus_mask;
	u8 hvdcp_adapter_allow;
	u16 qc_pulse_cnt_reg;
	bool qc_pulse_cnt_16bit;
	u32 iterm_limit_ma;
	u32 aicl_cont_max_mv;
	bool has_pm8150b_adc_term_cfg;
	bool has_precharge_reg;
	bool is_pmi632;
};


#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include "qcom-jeita-common.h"

struct iio_channel;
struct regulator_dev;

/*
 * All register offsets below are relative to CHGR_BASE (0x1000) so the driver
 * works with reg = <0x1000> on both Gen2 and Gen5 PMICs.
 */
#define SMB_CHGR_STATUS_1		0x006
#define SMB_CHG_STATUS_MASK		GENMASK(2, 0)
#define SMB_CHG_TRICKLE			0
#define SMB_CHG_PRE			1
#define SMB_CHG_FAST			2
#define SMB_CHG_FULLON			3
#define SMB_CHG_TAPER			4
#define SMB_CHG_TERMINATE		5
#define SMB_CHG_INHIBIT			6
#define SMB_CHG_DISABLE			7
/* Gen5 CHGR_STATUS_1 enum differs from Gen2 */
#define SMB5_CHG_INHIBIT		0
#define SMB5_CHG_TRICKLE		1
#define SMB5_CHG_PRE			2
#define SMB5_CHG_FULLON			3
#define SMB5_CHG_TAPER			4
#define SMB5_CHG_TERMINATE		5
#define SMB5_CHG_PAUSE			6
#define SMB5_CHG_DISABLE		7
#define SMB_CHGR_STATUS_2		0x007
#define SMB_INPUT_CURRENT_LIMITED_BIT	BIT(7)
#define SMB_CHGR_ERR_BAT_OV_GEN2_BIT	BIT(5)
#define SMB_BAT_TEMP_HOT_SOFT_GEN2_BIT	BIT(3)
#define SMB_BAT_TEMP_COLD_SOFT_GEN2_BIT	BIT(2)
#define SMB_BAT_TEMP_TOO_HOT_GEN2_BIT	BIT(1)
#define SMB_BAT_TEMP_TOO_COLD_GEN2_BIT	BIT(0)
#define SMB_CHGR_ERR_BAT_OV_GEN5_BIT	BIT(1)
#define SMB_CHGR_STATUS_5		0x00B
#define SMB_TAPER_BIT_GEN2		BIT(3)
#define SMB_CHGR_STATUS_7		0x00D
#define SMB_ENABLE_TRICKLE_BIT		BIT(7)
#define SMB_ENABLE_PRE_CHG_BIT		BIT(6)
#define SMB_ENABLE_FAST_CHG_BIT		BIT(5)
#define SMB_ENABLE_FULLON_BIT		BIT(4)
#define SMB_BAT_TEMP_HOT_SOFT_GEN5_BIT	BIT(5)
#define SMB_BAT_TEMP_COLD_SOFT_GEN5_BIT	BIT(4)
#define SMB_BAT_TEMP_TOO_HOT_GEN5_BIT	BIT(3)
#define SMB_BAT_TEMP_TOO_COLD_GEN5_BIT	BIT(2)

#define SMB_CHARGING_ENABLE_CMD		0x042
#define SMB_CHARGING_ENABLE_BIT		BIT(0)
#define SMB_CHARGING_PAUSE_CMD_GEN5	0x043
#define SMB_CHARGING_PAUSE_CMD_BIT	BIT(0)
#define SMB_QNOVO_PT_ENABLE_CMD		0x044
#define SMB_QNOVO_PT_ENABLE_CMD_BIT	BIT(0)
#define QNOVO_VOTER			"QNOVO_VOTER"
#define PL_QNOVO_VOTER			"PL_QNOVO_VOTER"
#define BATT_PROFILE_VOTER		"BATT_PROFILE_VOTER"
#define SMB_CHGR_CFG2			0x051
#define SMB_CHG_EN_SRC_BIT		BIT(7)
#define SMB_CHG_EN_POLARITY_BIT		BIT(6)
#define SMB_RECHG_MASK_GEN5		GENMASK(2, 1)
#define SMB_VBAT_BASED_RECHG_GEN5_BIT	BIT(2)
#define SMB_SOC_BASED_RECHG_GEN5_BIT	GENMASK(2, 1)
#define SMB_CHARGER_INHIBIT_BIT		BIT(0)
#define SMB_PRE_CHARGE_CURRENT_CFG	0x060
#define SMB_FAST_CHARGE_CURRENT_CFG	0x061
#define SMB_CHGR_ADC_ITERM_UP_THD_MSB	0x067
#define SMB_CHGR_ADC_ITERM_LO_THD_MSB	0x069
#define SMB_CHGR_NO_SAMPLE_TERM_RCHG	0x06B
#define SMB_NO_OF_SAMPLE_FOR_RCHG_SHIFT	2
#define SMB_NO_OF_SAMPLE_FOR_RCHG_MASK	GENMASK(3, 2)
#define SMB_CHGR_ADC_TERM_CFG		0x06C
#define SMB_TERM_BASED_ON_SAMPLE_CNT	BIT(0)
#define SMB_FLOAT_VOLTAGE_CFG		0x070
#define SMB_CHARGE_INHIBIT_THR_CFG	0x072
#define SMB_CHARGE_INHIBIT_THR_MASK	GENMASK(1, 0)
#define SMB_CHARGE_INHIBIT_50MV		0
#define SMB_CHARGE_INHIBIT_100MV	1
#define SMB_CHARGE_INHIBIT_200MV	2
#define SMB_CHARGE_INHIBIT_300MV	3
#define SMB_FG_UPDATE_CFG_2_SEL_GEN2	0x07D
#define SMB_CHGR_RCHG_SOC_THR_GEN5	0x07D
#define SMB_SOC_LT_CHG_RECHG_SEL_BIT	BIT(2)
#define SMB_VBT_LT_CHG_RECHG_SEL_BIT	BIT(1)
#define SMB_CHGR_ADC_RECHG_THR_MSB_GEN5	0x07E
#define SMB_ADC_CHG_ITERM_MASK		32767
#define SMB_ITERM_SRC_UNSPECIFIED	0
#define SMB_ITERM_SRC_ADC		1
#define SMB_ITERM_SRC_ANALOG		2
#define SMB_ITERM_LIMIT_PMI632_MA	5000
#define SMB_ITERM_LIMIT_PM8150B_MA	10000
#define SMB_VBAT_TO_VRAW_ADC(mv)	div_u64((u64)(mv) * 1000000ULL, 194637ULL)
#define SMB_RAW_ITERM(ma, max_ma)	div_s64((s64)(ma) * SMB_ADC_CHG_ITERM_MASK, (max_ma))
#define SMB_JEITA_EN_CFG		0x090
#define SMB_JEITA_EN_HARDLIMIT_BIT	BIT(4)
#define SMB_JEITA_EN_HOT_SL_FCV_BIT	BIT(3)
#define SMB_JEITA_EN_COLD_SL_FCV_BIT	BIT(2)
#define SMB_JEITA_EN_HOT_SL_CCC_BIT	BIT(1)
#define SMB_JEITA_EN_COLD_SL_CCC_BIT	BIT(0)
#define SMB_JEITA_FVCOMP_CFG		0x091
#define SMB_JEITA_CCCOMP_CFG_GEN2	0x092
#define SMB_JEITA_CCCOMP_CFG_HOT_GEN5	0x092
#define SMB_JEITA_CCCOMP_CFG_COLD_GEN5	0x093
#define SMB_JEITA_SOFT_THR_BASE_GEN5	0x094
#define SMB_JEITA_HARD_THR_BASE_GEN5	0x098
#define SMB_CHGR_FAST_CHG_SAFETY_GEN5	0x0A2
#define SMB_FAST_CHG_SAFETY_768_MIN	0x02
#define SMB_CHGR_ENG_CHARGING_CFG_GEN5	0x0C0
#define SMB_CHGR_ITERM_USE_ANALOG_BIT	BIT(3)

/* OTG / DCDC peripheral (+0x100 from CHGR_BASE) */
#define SMB_DCDC_ICL_MAX_STATUS_GEN5	0x106
#define SMB_OTG_STATUS_GEN2		0x109
#define SMB_BOOST_SOFTSTART_DONE_BIT	BIT(3)
#define SMB_OTG_INT_RT_STS_GEN2		0x110
#define SMB_OTG_OVER_CURRENT_RT_STS_BIT	BIT(1)
#define SMB_OTG_OC_DIS_SW_RT_STS_BIT	BIT(2)
#define SMB_DCDC_ICL_STATUS_GEN5	0x107
#define SMB_DCDC_AICL_ICL_STATUS_GEN5	0x108
#define SMB_DCDC_AICL_STATUS_GEN5	0x10A
#define SMB_SOFT_ILIMIT_BIT		BIT(6)
#define SMB_AICL_DONE_BIT		BIT(0)
#define SMB_DCDC_POWER_PATH_GEN5	0x10B
#define SMB_CMD_OTG			0x140
#define SMB_OTG_EN_BIT			BIT(0)
#define SMB_DCDC_FSW_SEL_GEN5		0x150
#define SMB_OTG_CURRENT_LIMIT_CFG	0x152
#define SMB_OTG_CURRENT_LIMIT_MASK	GENMASK(2, 0)
#define SMB_OTG_CFG			0x153
#define SMB_QUICKSTART_OTG_FRS_BIT	BIT(4)
#define SMB_OTG_EN_SRC_CFG_BIT		BIT(1)
#define SMB_OTG_FAULT_COND_CFG_GEN5	0x156
#define SMB_USBIN_MID_COMP_FAULT_EN_BIT	BIT(5)
#define SMB_USBIN_COLLAPSE_FAULT_EN_BIT	BIT(4)
#define SMB_DCDC_CFG_REF_MAX_PSNS_GEN5	0x18C
#define SMB_OTG_ENG_OTG_CFG_GEN2	0x1C0
#define SMB_ENG_BUCKBOOST_HALT1_8_BIT	BIT(0)
#define SMB_DCDC_ENG_SDCDC_CFG5_GEN5	0x1C4
#define SMB_ENG_SDCDC_BAT_HPWR_MASK	GENMASK(7, 6)
#define SMB_BOOST_MODE_THRESH_3P6_V	0xC0

/* BATIF peripheral (+0x200 from CHGR_BASE) */
#define SMB_SHIP_MODE			0x240
#define SMB_SHIP_MODE_EN_BIT		BIT(0)
#define SMB_BATIF_ADC_CHAN_EN_GEN5	0x282
#define SMB_CONN_THM_CHAN_EN_BIT	BIT(4)
#define SMB_DIE_TEMP_CHAN_EN_BIT	BIT(2)
#define SMB_MISC_THM_CHAN_EN_BIT	BIT(1)
#define SMB_BATIF_ADC_PULL_UP_GEN5	0x286
#define SMB_CONN_THM_PULL_UP_MASK	GENMASK(5, 4)
#define SMB_CONN_THM_PULL_UP_SHIFT	4
#define SMB_INTERNAL_PULL_100K		0x02

/* USBIN peripheral (+0x300 from CHGR_BASE) */
#define SMB_APSD_STATUS			0x307
#define SMB_APSD_QC_CHARGER_BIT		BIT(1)
#define SMB_APSD_DTC_STATUS_DONE_BIT	BIT(0)
#define SMB_APSD_RESULT_STATUS		0x308
#define SMB_APSD_SDP_BIT		BIT(0)
#define SMB_APSD_OCP_BIT		BIT(1)
#define SMB_APSD_CDP_BIT		BIT(2)
#define SMB_APSD_DCP_BIT		BIT(3)
#define SMB_APSD_FLOAT_BIT		BIT(4)
#define SMB_APSD_QC2_BIT		BIT(5)
#define SMB_APSD_QC3_BIT		BIT(6)
#define SMB_QC_CHANGE_STATUS		0x309
#define SMB_QC_CONTINUOUS_BIT		BIT(3)
#define SMB_QC_12V_BIT			BIT(2)
#define SMB_QC_9V_BIT			BIT(1)
#define SMB_QC_5V_BIT			BIT(0)
#define SMB_QC_PULSE_CNT_STATUS_PMI8998	0x30A
#define SMB_QC_PULSE_CNT_MASK		GENMASK(5, 0)
#define SMB_TYPE_C_STATUS_4_GEN2	0x30E
#define SMB_TYPEC_VBUS_STATUS_BIT	BIT(6)
#define SMB_USBIN_INT_RT_STS		0x310
#define SMB_USBIN_PLUGIN_RT_STS_BIT	BIT(4)
#define SMB_USBIN_OV_RT_STS_BIT		BIT(3)
#define SMB_USBIN_UV_RT_STS_BIT		BIT(2)
#define SMB_USBIN_COLLAPSE_RT_STS_BIT	BIT(0)
#define SMB_QC_PULSE_CNT_STATUS_1_PM660	0x330
#define SMB_USBIN_CMD_IL		0x340
#define SMB_USBIN_SUSPEND_BIT		BIT(0)
#define SMB_CMD_APSD			0x341
#define SMB_ICL_OVERRIDE_BIT		BIT(1)
#define SMB_APSD_RERUN_BIT		BIT(0)
#define SMB_CMD_ICL_OVERRIDE_GEN5	0x342
#define SMB_ICL_OVERRIDE_GEN5_BIT	BIT(0)
#define SMB_CMD_HVDCP_2			0x343
#define SMB_HVDCP_FORCE_12V_BIT		BIT(5)
#define SMB_HVDCP_FORCE_9V_BIT		BIT(4)
#define SMB_HVDCP_FORCE_5V_BIT		BIT(3)
#define SMB_HVDCP_SINGLE_DEC_BIT	BIT(1)
#define SMB_HVDCP_SINGLE_INC_BIT	BIT(0)
#define SMB_ADAPTER_ALLOW_OVR_GEN5	0x344
#define SMB_ADAPTER_FORCE_5V_GEN5	BIT(0)
#define SMB_ADAPTER_FORCE_NULL_GEN5	0
#define SMB_USB_CMD_PULLDOWN_GEN5	0x345
#define SMB_EN_PULLDOWN_USB_IN_BIT	BIT(0)
#define SMB_HVDCP_PULSE_COUNT_MAX	0x35B
#define SMB_HVDCP_PULSE_CNT_MAX_QC2_MASK GENMASK(7, 6)
#define SMB_HVDCP_PULSE_CNT_MAX_QC2_5V	0x00
#define SMB_HVDCP_PULSE_CNT_MAX_QC2_9V	0x40
#define SMB_HVDCP_PULSE_CNT_MAX_QC2_12V	0x80
#define SMB_USBIN_ADAPTER_ALLOW_GEN2	0x360
#define SMB_USBIN_ADAPTER_ALLOW_MASK	GENMASK(3, 0)
#define SMB_ADAPTER_ALLOW_5V_GEN2	0x00
#define SMB_ADAPTER_ALLOW_5V_OR_9V_GEN2	0x03
#define SMB_ADAPTER_ALLOW_5V_9V_12V_GEN2 0x07
#define SMB_ADAPTER_ALLOW_5V_TO_9V_GEN2	0x08
#define SMB_USBIN_OPTIONS_1_CFG		0x362
#define SMB_HVDCP_AUTH_ALG_EN_BIT	BIT(6)
#define SMB_HVDCP_AUTONOMOUS_EN_BIT	BIT(5)
#define SMB_AUTO_SRC_DETECT_BIT		BIT(3)
#define SMB_HVDCP_EN_BIT		BIT(2)
#define SMB_USBIN_OPTIONS_2_CFG		0x363
#define SMB_FLOAT_OPTIONS_MASK		GENMASK(2, 0)
#define SMB_FLOAT_DIS_CHGING_BIT	BIT(2)
#define SMB_SUSPEND_FLOAT_BIT		BIT(1)
#define SMB_FORCE_FLOAT_SDP_BIT		BIT(0)
#define SMB_TAPER_TIMER_SEL_CFG_GEN2	0x364
#define SMB_TYPEC_SPARE_CFG_BIT		BIT(7)
#define SMB_TYPEC_DRP_DFP_TIME_CFG_BIT	BIT(5)
#define SMB_USBIN_LOAD_CFG		0x365
#define SMB_ICL_OVERRIDE_AFTER_APSD_BIT	BIT(4)
#define SMB_USBIN_ICL_OPTIONS		0x366
#define SMB_CFG_USB3P0_SEL_BIT		BIT(2)
#define SMB_USB51_MODE_BIT		BIT(1)
#define SMB_USBIN_MODE_CHG_BIT		BIT(0)
#define SMB_USBIN_SRC_CHG_INT_ENB_GEN2	0x369
#define SMB_AUTH_IRQ_EN_CFG_BIT		BIT(2)
#define SMB_USBIN_CURRENT_LIMIT_CFG	0x370
#define SMB_USBIN_AICL_OPTIONS_CFG	0x380
#define SMB_SUSPEND_ON_COLLAPSE_BIT	BIT(7)
#define SMB_USBIN_AICL_START_MAX_BIT	BIT(5)
#define SMB_USBIN_AICL_RERUN_EN_BIT	BIT(4)
#define SMB_USBIN_AICL_ADC_EN_BIT	BIT(3)
#define SMB_USBIN_AICL_EN_BIT		BIT(2)
#define SMB_USBIN_5V_AICL_THR_GEN5	0x381
#define SMB_USBIN_CONT_AICL_THR_GEN5	0x384
#define SMB_AICL_5V_MIN_MV		4000
#define SMB_AICL_5V_MAX_MV		4700
#define SMB_AICL_STEP_MV		200
#define SMB_AICL_MAX_THRESHOLD_MV	4600

/* DCIN peripheral (+0x400 from CHGR_BASE) */
#define SMB_DCIN_INT_RT_STS		0x410
#define SMB_DCIN_PLUGIN_RT_STS_BIT	BIT(4)
#define SMB_DCIN_CMD_IL			0x440
#define SMB_DCIN_SUSPEND_BIT		BIT(0)
#define SMB_DCIN_EN_OVERRIDE_BIT	BIT(1)
#define SMB_DCIN_EN_MASK		GENMASK(2, 1)
#define SMB_DCIN_CMD_PON_GEN5		0x445
#define SMB_DCIN_PON_BIT		BIT(0)
#define SMB_MID_CHG_BIT			BIT(1)
#define SMB_DCIN_LOAD_CFG_GEN5		0x465
#define SMB_INPUT_MISS_POLL_EN_BIT	BIT(5)
#define SMB_DCIN_CURRENT_LIMIT_CFG	0x470
#define SMB_ZIN_ICL_PT			0x492
#define SMB_ZIN_ICL_LV			0x493
#define SMB_ZIN_ICL_HV			0x494
#define SMB_ZIN_ICL_PT_HV		0x496
#define SMB_ZIN_ICL_MID_LV		0x497
#define SMB_ZIN_ICL_MID_HV		0x498
#define SMB_ZIN_ICL_PT_MAX_MV		8000
#define SMB_ZIN_ICL_PT_HV_MAX_MV	9000
#define SMB_ZIN_ICL_LV_MAX_MV		5500
#define SMB_ZIN_ICL_MID_LV_MAX_MV	6500
#define SMB_ZIN_ICL_MID_HV_MAX_MV	8000
#define SMB_ZIN_ICL_HV_MAX_MV		11000
#define SMB_DC_ENG_SSUPPLY_CFG2_GEN2	0x4C1
#define SMB_OTG_SS_SLOW_VAL		0x03

/* TYPEC peripheral (Gen5 +0x500 from CHGR_BASE) */
#define SMB_TYPE_C_MISC_STATUS_GEN5	0x50B
#define SMB_WATER_DET_STS_GEN5_BIT	BIT(7)
#define SMB_TYPE_C_CRUDE_SENSOR_CFG_GEN5 0x54E
#define SMB_EN_SRC_CRUDE_SENSOR_BIT	BIT(1)
#define SMB_EN_SNK_CRUDE_SENSOR_BIT	BIT(0)
#define SMB_TYPE_C_SBU_CFG_GEN5		0x56A
#define SMB_SEL_SBU1_ISRC_VAL		0x04
#define SMB_SEL_SBU2_ISRC_VAL		0x01
#define SMB_RSBU_K_300K_UV		3000000
#define SMB_PMI632_WATER_PROT_CFG_GEN5	0x572
#define SMB_TYPEC_WATER_PROT_CFG_GEN5	0x573
#define SMB_EN_UUSB_WATER_PROT_BIT	BIT(4)
#define SMB_WATER_PROT_ON_TIME_20MS	BIT(3)
#define SMB_WATER_PROT_PERIOD_X100	0x03

/* MISC peripheral (+0x600 from CHGR_BASE) */
#define SMB_TEMP_RANGE_STATUS		0x606
#define SMB_THERM_REG_ACTIVE_BIT	BIT(6)
#define SMB_ALERT_LEVEL_BIT		BIT(4)
#define SMB_TEMP_ABOVE_RANGE_BIT	BIT(3)
#define SMB_TEMP_WITHIN_RANGE_BIT	BIT(2)
#define SMB_TEMP_BELOW_RANGE_BIT	BIT(1)
#define SMB_ICL_STATUS_GEN2		0x607
#define SMB_DIE_TEMP_STATUS_GEN5	0x607
#define SMB_DIE_TEMP_RST_BIT		BIT(2)
#define SMB_DIE_TEMP_UB_BIT		BIT(1)
#define SMB_DIE_TEMP_LB_BIT		BIT(0)
#define SMB_SKIN_TEMP_STATUS_GEN5	0x608
#define SMB_SKIN_TEMP_SHDN_BIT		BIT(3)
#define SMB_SKIN_TEMP_RST_BIT		BIT(2)
#define SMB_SKIN_TEMP_UB_BIT		BIT(1)
#define SMB_SKIN_TEMP_LB_BIT		BIT(0)
#define SMB_CONN_TEMP_STATUS_GEN5	0x609
#define SMB_AICL_STATUS_GEN2		0x60A
#define SMB_POWER_PATH_STATUS_GEN2	0x60B
#define SMB_P_PATH_USBIN_SUSPEND_BIT	BIT(6)
#define SMB_P_PATH_USE_USBIN_BIT	BIT(4)
#define SMB_P_PATH_USE_DCIN_BIT		BIT(3)
#define SMB_P_PATH_VALID_INPUT_BIT	BIT(0)
#define SMB_BARK_BITE_WDOG_PET		0x643
#define SMB_BARK_BITE_WDOG_PET_BIT	BIT(0)
#define SMB_AICL_CMD_GEN5		0x644
#define SMB_RESTART_AICL_GEN5_BIT	BIT(1)
#define SMB_RERUN_AICL_GEN5_BIT		BIT(0)
#define SMB_MISC_SMB_EN_CMD_GEN5	0x648
#define SMB_EN_OVERRIDE_VALUE_BIT	BIT(4)
#define SMB_EN_OVERRIDE_BIT		BIT(3)
#define SMB_EN_STAT_CMD_BIT		BIT(2)
#define SMB_EN_CP_FPF_CMD_BIT		BIT(1)
#define SMB_EN_CP_CMD_BIT		BIT(0)
#define SMB_WD_CFG			0x651
#define SMB_WATCHDOG_TRIGGER_AFP_BIT	BIT(7)
#define SMB_BARK_WDOG_INT_EN_BIT	BIT(6)
#define SMB_BITE_WDOG_INT_EN_BIT	BIT(5)
#define SMB_WDOG_TIMER_EN_ON_PLUGIN_BIT	BIT(1)
#define SMB_WDOG_TIMER_EN_BIT		BIT(0)
#define SMB_MISC_CFG_GEN2		0x652
#define SMB_STAT_PARALLEL_1400MA_EN_CFG_BIT BIT(3)
#define SMB_SNARL_BARK_BITE_WD_CFG	0x653
#define SMB_BITE_WDOG_DIS_CHG_BIT	BIT(7)
#define SMB_SNARL_WDOG_TIMEOUT_MASK	GENMASK(6, 4)
#define SMB_SNARL_WDOG_TIMEOUT_SHIFT	4
#define SMB_DEFAULT_WD_SNARL_8S		0x07
#define SMB_SNARL_WDOG_TMOUT_62P5MS	0x00
#define SMB_SNARL_WDOG_TMOUT_1S		0x40
#define SMB_SNARL_WDOG_TMOUT_8S		0x70
#define SMB_BARK_WDOG_TIMEOUT_MASK	GENMASK(3, 2)
#define SMB_BARK_WDOG_TIMEOUT_SHIFT	2
#define SMB_BITE_WDOG_TIMEOUT_MASK	GENMASK(1, 0)
#define SMB_BITE_WDOG_TIMEOUT_8S	0x03
#define SMB_MIN_WD_BARK_SECS		16
#define SMB_AICL_RERUN_TIME_CFG		0x661
#define SMB_AICL_RERUN_TIME_3S_VAL	0x00
#define SMB_AICL_RERUN_TIME_12S_VAL	0x01
#define SMB_AICL_RERUN_TIME_45S_VAL	0x02
#define SMB_AICL_RERUN_TIME_180S_VAL	0x03
#define SMB_MISC_THERMREG_SRC_CFG	0x670
#define SMB_THERMREG_SW_ICL_ADJUST_BIT	BIT(7)
#define SMB_THERMREG_CONN_ADC_SRC_BIT	BIT(4)
#define SMB_THERMREG_SKIN_ADC_CFG_BIT	BIT(3)
#define SMB_THERMREG_SKIN_ADC_SRC_BIT	BIT(2)
#define SMB_THERMREG_DIE_ADC_SRC_BIT	BIT(1)
#define SMB_THERMREG_DIE_CMP_SRC_EN_BIT	BIT(0)
#define SMB_STAT_CFG_GEN2		0x690
#define SMB_STAT_SW_OVERRIDE_CFG_BIT	BIT(6)
#define SMB_DIE_REG_H_THR_MSB_GEN5	0x6A0
#define SMB_CFG_BUCKBOOST_FREQ_GEN2	0x6A0
#define SMB_CFG_BUCKBOOST_FREQ_BOOST_GEN2 0x6A1
#define SMB_TM_IO_DTEST4_SEL_GEN2	0x6E9

/* Gen5 SCHGM Flash peripheral */
#define SMB5_SCHGM_FLASH_BASE		0xA600
#define SMB5_SCHGM_FLASH_STATUS_2	(SMB5_SCHGM_FLASH_BASE + 0x07)
#define SMB5_SCHGM_VREG_OK_BIT		BIT(4)
#define SMB5_SCHGM_FLASH_STATUS_3	(SMB5_SCHGM_FLASH_BASE + 0x08)
#define SMB5_SCHGM_FLASH_STATE_MASK	GENMASK(2, 0)
#define SMB5_SCHGM_FLASH_ERROR_VAL	0x7
#define SMB5_SCHGM_FLASH_STATUS_5	(SMB5_SCHGM_FLASH_BASE + 0x0B)
#define SMB5_SCHGM_FORCE_BOOST_CTL	(SMB5_SCHGM_FLASH_BASE + 0x41)
#define SMB5_SCHGM_FORCE_BOOST_5V_BIT	BIT(0)
#define SMB5_SCHGM_S2_LATCH_RST_CMD	(SMB5_SCHGM_FLASH_BASE + 0x44)
#define SMB5_SCHGM_S2_LATCH_RST_BIT	BIT(0)
#define SMB5_SCHGM_FLASH_CONTROL	(SMB5_SCHGM_FLASH_BASE + 0x60)
#define SMB5_SCHGM_SOC_LOW_FLASH_EN_BIT	BIT(7)
#define SMB5_SCHGM_TORCH_PRIO_CTL	(SMB5_SCHGM_FLASH_BASE + 0x63)
#define SMB5_SCHGM_TORCH_PRIO_BIT	BIT(0)
#define SMB5_SCHGM_FLASH_DERATE_TH	(SMB5_SCHGM_FLASH_BASE + 0x67)
#define SMB5_SCHGM_FLASH_DISABLE_TH	(SMB5_SCHGM_FLASH_BASE + 0x68)
#define SMB5_FLASH_HEADROOM_FIXED	0
#define SMB5_FLASH_HEADROOM_ADAPTIVE	1
#define SMB_OV_THRESHOLD_UV		10300000
#define SMB_OTG_DEFAULT_DEGLITCH_MS	50
#define SMB_OTG_LINGER_DEFAULT_MS	20
#define SMB_DEFAULT_HVDCP2_ICL_UA	3000000
#define SMB_DEFAULT_HVDCP3_ICL_UA	3000000
#define SMB_DEFAULT_QC4_ICL_UA		4000000

/* CHGR FREQ peripheral (Gen2 +0x900 from CHGR_BASE) */
#define SMB_FREQ_CLK_DIV_GEN2		0x950

#define SMB_SEC_ACCESS_OFFSET		0xD0
#define SMB_SEC_ACCESS_MAGIC		0xA5

/* OTG, storm, OV debounce, SW thermal reg, and FCC stepper constants */
#define SMB_OTG_MAX_RETRIES		15
#define SMB_OTG_MIN_DELAY_US		2000
#define SMB_OTG_MAX_DELAY_US		9000
#define SMB_VSAFE0V_UV			800000
#define SMB_VSAFE5V_UV			4750000
#define SMB_OTG_SS_DONE_DELAY_MS	500
#define SMB_BOOST_BACK_UNVOTE_MS	750
#define SMB_BOOST_BACK_STORM_COUNT	3
#define SMB_USB_OV_DBC_PERIOD_MS	1000
#define SMB_JEITA_POLL_MS		10000
#define SMB_DEFAULT_FCC_STEP_SIZE_UA	100000
#define SMB_DEFAULT_FCC_STEP_DELAY_MS	1000
#define SMB_FCC_STEPPER_INIT_UA		1500000

/* SW thermal regulation thresholds in deciDegC */
#define SMB_DIE_TEMP_RST_THRESH		1000
#define SMB_DIE_TEMP_REG_H_THRESH	800
#define SMB_DIE_TEMP_REG_L_THRESH	600
#define SMB_CONN_TEMP_SHDN_THRESH	700
#define SMB_CONN_TEMP_RST_THRESH	600
#define SMB_CONN_TEMP_REG_H_THRESH	550
#define SMB_CONN_TEMP_REG_L_THRESH	500
#define SMB_SKIN_TEMP_SHDN_THRESH	700
#define SMB_SKIN_TEMP_RST_THRESH	600
#define SMB_SKIN_TEMP_REG_H_THRESH	550
#define SMB_SKIN_TEMP_REG_L_THRESH	500
#define SMB_THERM_REG_RECHECK_1S_MS	1000
#define SMB_THERM_REG_RECHECK_8S_MS	8000

/*
 * Per-PMIC hardware parameter tables for Gen2 and Gen5 chargers.
 */

struct qcom_smb_chip {
	struct device *dev;
	struct regmap *regmap;
	const struct qcom_smb_gen_data *gen;
	u32 base;

	struct power_supply *usb_psy;
	struct power_supply *fg_psy;
	struct power_supply *pl_psy;
	struct power_supply_battery_info *batt_info;
	struct regulator_dev *vbus_rdev;
	unsigned long apsd_detect_deadline;

	struct iio_channel *usbin_i_chan;
	struct iio_channel *usbin_v_chan;
	struct iio_channel *die_temp_chan;
	struct iio_channel *conn_temp_chan;
	struct iio_channel *skin_temp_chan;
	struct iio_channel *sbux_chan;

	/* DT hardware ceilings (zero guessing — bounded by gen max) */
	u32 fcc_max_ua;
	u32 fv_max_uv;
	u32 usb_icl_max_ua;
	u32 dc_icl_max_ua;
	u32 wipower_max_uw;
	u32 precharge_ua;
	u32 otg_max_ua;
	u32 otg_delay_ms;
	u32 wd_bark_secs;
	u32 wd_snarl_cfg;
	u32 float_option;
	u32 chg_inhibit_thr_mv;
	int auto_recharge_vbat_mv;
	int auto_recharge_soc_pct;
	u32 chg_term_src;
	s32 chg_term_hi_ma;
	s32 chg_term_lo_ma;
	u32 hvdcp2_max_icl_ua;
	u32 hvdcp3_max_icl_ua;
	u32 qc4_max_icl_ua;
	u32 min_freq_khz;
	u32 max_freq_khz;
	u32 boost_threshold_ua;
	u32 freq_above_otg_threshold;
	u32 freq_below_otg_threshold;
	bool boost_threshold_inclusive;
	u32 otg_vbus_linger_ms;
	u32 otg_vsafe5v_timeout_ms;
	bool disable_otg_oc_hiccup;
	u32 aicl_rerun_time_s;
	u32 aicl_5v_threshold_mv;
	u32 aicl_cont_threshold_mv;
	bool aicl_max_reached;
	u32 fcc_step_size_ua;
	u32 fcc_step_delay_ms;
	int charger_temp_max;
	bool fcc_stepper_enable;
	bool disable_fcc_restriction;
	bool disable_sw_therm_reg;
	bool disable_stat_sw_override;
	bool hw_die_temp_mitigation;
	bool hw_skin_temp_mitigation;
	bool hw_connector_mitigation;
	bool en_skin_therm_mitigation;
	bool hvdcp_disable;
	bool hvdcp_autonomous;
	bool hvdcp3_standalone_config;
	bool adc_based_aicl;
	bool auto_recharge_soc;
	u32 jeita_hard_thlds[2];
	u32 jeita_soft_thlds[2];
	u32 jeita_soft_hys_thlds[2];
	u32 jeita_soft_fcc_ua[2];
	u32 jeita_soft_fv_uv[2];
	bool has_jeita_hard_thlds;
	bool has_jeita_soft_thlds;
	bool has_jeita_soft_hys_thlds;
	bool has_jeita_soft_fcc;
	bool has_jeita_soft_fv;
	bool jeita_arb_flag;
	bool disable_suspend_on_collapse;
	bool batteryless;
	bool suspend_input_on_debug_batt;
	bool fake_chg_status_on_debug_batt;
	bool debug_battery;
	bool bat_ov_detected;
	bool weak_charger;
	bool otg_fastroleswap;
	bool dbc_usbov;
	bool moisture_present;
	bool is_hdc;
	u8 qc2_max_pulses_saved;
	bool qc2_non_compliant;
	int hvdcp_pulse_cnt;
	u32 aicl_fail_count;
	u32 fcc_current_ua;
	u32 fcc_target_ua;
	int sw_therm_icl_ua;
	int term_vbat_uv;

	/* Gen5 SCHGM flash VPH/SOC mitigation */
	int flash_derating_soc;
	int flash_disable_soc;
	int flash_headroom_mode;
	bool flash_init_done;
	bool flash_active;
	bool qnovo_pt_enable;
	bool pl_disabled;

	/* Voters & JEITA/step-charging */
	struct qcom_power_voter fcc_voter;
	struct qcom_power_voter fcc_main_voter;
	struct qcom_power_voter fv_voter;
	struct qcom_power_voter icl_voter;
	struct qcom_power_voter dc_icl_voter;
	struct qcom_power_voter dc_suspend_voter;
	struct qcom_power_voter smb_override_voter;
	struct qcom_power_voter chg_disable_voter;
	struct qcom_power_voter awake_voter;
	struct qcom_power_voter apsd_disable_voter;
	struct qcom_power_voter hvdcp_enable_voter;
	struct qcom_power_voter hvdcp_disable_indirect_voter;
	struct qcom_power_voter hvdcp_hw_inov_dis_voter;
	struct qcom_power_voter limited_irq_disable_voter;
	struct qcom_power_voter hdc_irq_disable_voter;
	struct qcom_power_voter icl_irq_disable_voter;
	struct qcom_power_voter temp_change_irq_disable_voter;
	struct qcom_power_voter bat_temp_irq_disable_voter;
	struct qcom_power_voter pl_disable_voter;
	struct qcom_power_voter pl_awake_voter;
	struct qcom_power_voter pl_enable_indirect_voter;
	struct qcom_power_voter cp_ilim_voter;
	struct qcom_power_voter cp_disable_voter;
	struct qcom_jeita_state jeita;

	/* Tracked IRQ numbers & disable states for throttling voters and wake */
	int irq_limited;
	int irq_hdc;
	int irq_icl_change;
	int irq_temp_change;
	int irq_bat_temp;
	bool irq_limited_disabled;
	bool irq_hdc_disabled;
	bool irq_icl_change_disabled;
	bool irq_temp_change_disabled;
	bool irq_bat_temp_disabled;
	int wake_irqs[24];
	int num_wake_irqs;

	/* Locks, OTG, boost-back, OV debounce, SW thermal, FCC stepper, moisture & termination WA state */
	struct mutex lock;
	struct mutex sec_lock;
	struct mutex otg_lock;
	struct mutex fcc_step_lock;
	bool otg_en;
	bool suspending;
	int otg_oc_attempts;
	struct work_struct otg_oc_work;
	struct work_struct moisture_protection_work;
	struct delayed_work otg_ss_done_work;
	struct delayed_work boost_back_work;
	struct delayed_work chg_term_work;
	struct delayed_work usbov_dbc_work;
	struct delayed_work sw_therm_reg_work;
	struct delayed_work fcc_stepper_work;
	struct delayed_work hdc_clear_work;
	struct qcom_storm_watch boost_back_storm;
	struct qcom_storm_watch usbin_uv_storm;

	/* Status & periodic JEITA/step-chg work */
	struct delayed_work status_work;
	struct delayed_work jeita_work;
	enum power_supply_usb_type usb_type;
	int pd_max_ua;
	int pd_max_uv;
	bool tcpm_online;
	int tcpm_usb_type;
	unsigned long tcpm_settle_deadline;
	bool hvdcp_pending;
	unsigned long hvdcp_deadline;
};

int qcom_smb_sec_update_bits(struct qcom_smb_chip *chip, u16 offset,
			     u8 mask, u8 val);
int qcom_smb_get_param(struct qcom_smb_chip *chip,
		 const struct qcom_smb_param *p, u32 *val);
int qcom_smb_gen5_dcin_pon_reset(struct qcom_smb_chip *chip);
int qcom_smb_get_die_health(struct qcom_smb_chip *chip, int *health);
int qcom_smb_rerun_aicl(struct qcom_smb_chip *chip);
int qcom_smb_rerun_apsd(struct qcom_smb_chip *chip);
int qcom_smb_force_recharge(struct qcom_smb_chip *chip);

struct qcom_fg_telemetry;

typedef int (*qcom_fg_telemetry_fn)(struct power_supply *psy,
				    struct qcom_fg_telemetry *out);

void qcom_smb_register_fg_telemetry(qcom_fg_telemetry_fn fn);

/* Dormant-by-default Qnovo hooks */
int qcom_smb_qnovo_set_pt_enable(bool enable);
int qcom_smb_qnovo_get_pt_enable(bool *enabled);
int qcom_smb_qnovo_set_fv_uv(int uv);
int qcom_smb_qnovo_get_fv_uv(void);
int qcom_smb_qnovo_set_fcc_ua(int ua);
int qcom_smb_qnovo_get_fcc_ua(void);
int qcom_smb_qnovo_set_chg_disable(bool disable);
bool qcom_smb_qnovo_is_ok(void);

extern const struct attribute_group *qcom_smb_sysfs_groups[];

#endif /* __QCOM_SMB_COMMON_H__ */
