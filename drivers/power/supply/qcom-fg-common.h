/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qualcomm PMIC unified Fuel Gauge Gen3 / Gen4 driver header.
 */

#ifndef __QCOM_FG_COMMON_H__
#define __QCOM_FG_COMMON_H__

#include <linux/types.h>

struct power_supply;

struct qcom_fg_telemetry {
	int soc_pct;		/* 0..100 % */
	int vbatt_uv;		/* microvolts */
	int vbatt_avg_uv;	/* filtered microvolts */
	int ibatt_ua;		/* microamps (+charging, -discharging) */
	int temp_decidegc;	/* tenths of degree C */
	int esr_uohm;		/* micro-ohms */
	int ocv_uv;		/* microvolts */
};

int qcom_fg_get_telemetry(struct power_supply *psy,
			 struct qcom_fg_telemetry *out);


#include <linux/completion.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include "qcom-jeita-common.h"

/* Peripheral default offsets relative to BATT_SOC base (0x4000) */
#define FG_BATT_INFO_OFFSET		0x100
#define FG_MEM_IF_OFFSET		0x400

/* RRADC registers */
#define ADC_RR_INT_RT_STS		0x10
#define ADC_RR_BT_MISS_BIT		BIT(0)
#define ADC_RR_FAKE_BATT_LOW_LSB	0x58
#define ADC_RR_FAKE_BATT_HIGH_LSB	0x5A
#define ADC_RR_BATT_ID_HI_BIAS_STS	0x65
#define ADC_RR_BATT_ID_HI_BIAS_LSB	0x66
#define ADC_RR_BATT_ID_MED_BIAS_STS	0x6D
#define ADC_RR_BATT_ID_MED_BIAS_LSB	0x6E
#define ADC_RR_BATT_ID_LO_BIAS_STS	0x75
#define ADC_RR_BATT_ID_LO_BIAS_LSB	0x76
#define BIAS_STS_READY			BIT(0)
#define MAX_BIAS_CODE			0x70E4
#define ADC_RR_BATT_THERM_BASE_CFG1	0x81
#define BATT_THERM_PULL_UP_30K		1
#define BATT_THERM_PULL_UP_100K		2
#define BATT_THERM_PULL_UP_400K		3
#define BATT_THERM_PULL_UP_MASK		GENMASK(1, 0)
#define ADC_RR_BATT_THERM_FREQ		0x82

/* BATT_SOC registers */
#define BATT_SOC_FG_ALG_STS		0x06
#define BATT_SOC_FG_MONOTONIC_SOC	0x09
#define BATT_SOC_FG_MONOTONIC_SOC_CP	0x0A
#define BATT_SOC_INT_RT_STS		0x10
#define MSOC_EMPTY_BIT			BIT(5)
#define SOC_READY_BIT			BIT(1)
#define BATT_SOC_EN_CTL			0x46
#define FG_ALGORITHM_EN_BIT		BIT(7)
#define BATT_SOC_RESTART		0x48
#define RESTART_GO_BIT			BIT(0)
#define BATT_SOC_RST_CTRL0		0xBA
#define BCL_RST_BIT			BIT(2)
#define MEM_RST_BIT			BIT(1)
#define ALG_RST_BIT			BIT(0)
#define SOC_READY_WAIT_TIME_MS		2000

/* BATT_INFO registers */
#define BATT_INFO_BATT_TEMP_STS		0x06
#define JEITA_TOO_COLD_BIT		BIT(4)
#define JEITA_COLD_BIT			BIT(5)
#define JEITA_HOT_BIT			BIT(6)
#define JEITA_TOO_HOT_BIT		BIT(7)
#define BATT_INFO_BATT_MISSING_STS	0x07
#define BATT_MISSING_HW_BIT		BIT(2)
#define BATT_MISSING_ALG_BIT		BIT(1)
#define BATT_MISSING_CMP_BIT		BIT(0)
#define BATT_INFO_INT_RT_STS		0x10
#define BT_MISS_BIT			BIT(3)

#define BATT_INFO_BATT_TEMP_LSB		0x50
#define BATT_INFO_BATT_TEMP_MSB		0x51
#define BATT_TEMP_LSB_MASK		GENMASK(7, 0)
#define BATT_TEMP_MSB_MASK		GENMASK(2, 0)
#define BATT_INFO_BATT_TEMP_CFG		0x56
#define JEITA_TEMP_HYST_MASK		GENMASK(5, 4)
#define JEITA_TEMP_HYST_SHIFT		4
#define BATT_INFO_BATT_TMPR_INTR	0x59
#define BATT_TEMP_DELTA_MASK		GENMASK(1, 0)

#define BATT_INFO_THERM_C1		0x5C
#define BATT_INFO_THERM_C2		0x5D
#define BATT_INFO_THERM_C3		0x5E

#define BATT_INFO_JEITA_TOO_COLD	0x62
#define BATT_INFO_JEITA_COLD		0x63
#define BATT_INFO_JEITA_HOT		0x64
#define BATT_INFO_JEITA_TOO_HOT		0x65
#define JEITA_TEMP_OFFSET_DEGC		30
#define BATT_INFO_ESR_PULL_DN_CFG	0x69
#define ESR_PULL_DOWN_IVAL_MASK		GENMASK(3, 2)
#define ESR_PULL_DOWN_IVAL_SHIFT	2
#define ESR_MEAS_CUR_60MA		0x0
#define ESR_MEAS_CUR_120MA		0x1
#define ESR_MEAS_CUR_180MA		0x2
#define ESR_MEAS_CUR_240MA		0x3
#define ESR_PULL_DOWN_MODE_MASK		GENMASK(1, 0)
#define ESR_NO_PULL_DOWN		0x0
#define BATT_INFO_ESR_FAST_CRG_CFG	0x6A
#define ESR_FAST_CRG_IVAL_MASK		GENMASK(3, 1)
#define ESR_FCC_300MA			0x0
#define ESR_FAST_CRG_CTL_EN_BIT		BIT(0)
#define GEN4_ESR_FAST_CRG_IVAL_MASK	GENMASK(7, 4)
#define GEN4_ESR_FAST_CRG_IVAL_SHIFT	4
#define GEN4_ESR_FCC_300MA		0x0
#define GEN4_ESR_FCC_1A			0x2
#define BATT_INFO_BATT_MISS_CFG		0x6B
#define BM_FROM_BATT_ID_BIT		BIT(0)
#define BATT_INFO_IBATT_SENSING_CFG	0x73
#define SOURCE_SELECT_MASK		GENMASK(1, 0)
#define BATT_INFO_QNOVO_CFG		0x74
#define LD_REG_FORCE_CTL_BIT		BIT(2)
#define LD_REG_CTRL_BIT			BIT(1)
#define BATT_INFO_FG_CNV_CHAR_CFG	0xB7
#define SMB_MEASURE_EN_BIT		BIT(2)
#define BATT_INFO_TM_MISC1		0xE6
#define ESR_REQ_CTL_BIT			BIT(1)
#define ESR_REQ_CTL_EN_BIT		BIT(0)
#define BATT_INFO_PEEK_MUX1		0xEB
#define BATT_INFO_PEEK_MUX4		0xEE
#define ALG_ACTIVE_PEEK_CFG		0xAC
#define BATT_INFO_RDBACK		0xEF
#define BATT_INFO_PEEK_RD		0xEF
#define PEEK_MUX1_BIT			BIT(0)
#define ALG_ACTIVE_BIT			BIT(3)

/* Gen4 BATT_TEMP_CONFIG2 bitmasks */
#define GEN4_BATT_TEMP_HYST_MASK	GENMASK(3, 0)
#define GEN4_BATT_TEMP_DELTA_MASK	GENMASK(7, 4)
#define GEN4_BATT_TEMP_DELTA_SHIFT	4
#define IBATT_TAU_MASK			GENMASK(3, 0)
#define VBATT_TAU_DEFAULT		3

/* Gen4 SDAM NVMEM offsets */
#define SDAM_CYCLE_COUNT_OFFSET		0x81
#define SDAM_CAP_LEARN_OFFSET		0x91
#define SDAM_FG_PARAM_LENGTH		20
#define SDAM_COOKIE_OFFSET_4BYTE	0x95
#define SDAM_COOKIE_4BYTE		0x12345678
#define SDAM1_MEM_124_REG		0xB0BC

/* Capacity learning & ESR defaults */
#define CENTI_FULL_SOC			10000
#define CC_SOC_30BIT			GENMASK(29, 0)
#define BATT_SOC_32BIT			GENMASK(31, 0)
#define DEFAULT_CL_START_SOC		15
#define DEFAULT_CL_MIN_TEMP_DECIDEGC	150
#define DEFAULT_CL_MAX_TEMP_DECIDEGC	500
#define DEFAULT_CL_MAX_INC_DECIPERC	5
#define DEFAULT_CL_MAX_DEC_DECIPERC	100
#define DEFAULT_CL_MIN_DELTA_BATT_SOC	10
#define DEFAULT_ESR_FLT_TEMP_DECIDEGC	100
#define DEFAULT_ESR_FLT_RT_DECIDEGC	60
#define DEFAULT_ESR_TIGHT_FLT_UPCT	3907
#define DEFAULT_ESR_BROAD_FLT_UPCT	99610
#define DEFAULT_ESR_TIGHT_LT_FLT_UPCT	30000
#define DEFAULT_ESR_BROAD_LT_FLT_UPCT	30000
#define DEFAULT_ESR_TIGHT_RT_FLT_UPCT	5860
#define DEFAULT_ESR_BROAD_RT_FLT_UPCT	156250
#define DT_IRQ_COUNT			3
#define DELTA_TEMP_IRQ_TIME_MS		300000
#define ESR_FILTER_ALARM_TIME_MS	900000
#define FG_ESR_FILTER_RESTART_MS	60000
#define DEFAULT_BMD_EN_DELAY_MS		200
#define DEFAULT_BATT_ID_RANGE_PCT	15
#define SLOPE_LIMIT_NUM_COEFFS		4
#define RSLOW_NUM_COEFFS		4
#define GEN4_BATT_THERM_NUM_COEFFS	5
#define ESR_CAL_LEVELS			2
#define ESR_CAL_TEMP_MIN		(-127)
#define ESR_CAL_TEMP_MAX		127
#define GEN4_SYS_CFG_ESR_DISCHG_MASK	(BIT(1) | BIT(6) | BIT(7))
#define GEN4_SYS_CFG_ESR_DISCHG_EN	(BIT(6) | BIT(7))
#define MAX_BATT_ID_NUM			8

/* Profile integrity & Rconn SW config bits */
#define RCONN_CONFIG_BIT		BIT(0)
#define PROFILE_LOAD_BIT		BIT(0)
#define BOOTLOADER_LOAD_BIT		BIT(1)
#define BOOTLOADER_RESTART_BIT		BIT(2)
#define HLOS_RESTART_BIT		BIT(3)
#define FIRST_PROFILE_LOAD_BIT		BIT(4)
#define FG_GEN3_PROFILE_COMP_LEN	148
#define FG_GEN4_PROFILE_COMP_LEN	24
#define DEBUG_BATT_SOC			67
#define BATT_MISS_SOC			50
#define DEFAULT_SYS_MIN_VOLT_MV		3200
#define DEFAULT_SOC_SCALE_TIME_MS	5000
#define TTF_CIRC_BUF_SIZE		8
#define FG_MAX_CC_STEPS			10
#define KI_COEFF_SOC_LEVELS		3
#define KI_COEFF_LOW_DISCHG_DEFAULT	800
#define KI_COEFF_MED_DISCHG_DEFAULT	1500
#define KI_COEFF_HI_DISCHG_DEFAULT	2200
#define KI_COEFF_FULL_SOC_DEFAULT	733

#define BATT_INFO_VBATT_LSB		0xA0
#define BATT_INFO_IBATT_LSB		0xA2
#define BATT_INFO_VBATT_LSB_CP		0xA6
#define BATT_INFO_IBATT_LSB_CP		0xA8

/* MEM_IF (Gen3 IMA & Gen4 DMA SRAM) registers */
#define MEM_IF_INT_RT_STS		0x10
#define MEM_XCP_BIT			BIT(1)
#define MEM_IF_MEM_GNT_GEN3_BIT		BIT(2)
#define MEM_IF_MEM_GNT_GEN4_BIT		BIT(3)
#define MEM_IF_MEM_ARB_CFG		0x40
#define MEM_CLR_LOG_BIT			BIT(2)
#define MEM_ARB_LO_LATENCY_EN_BIT	BIT(1)
#define MEM_IF_ARB_REQ_BIT		BIT(0)
#define MEM_IF_MEM_INTF_CFG		0x50
#define MEM_INTF_CFG_RIF_MEM_ACCESS	BIT(7)
#define MEM_INTF_CFG_IACS_SLCT		BIT(5)
#define MEM_IF_IMA_CTL			0x51
#define IMA_CTL_MEM_ACS_BURST		BIT(7)
#define IMA_CTL_WR_EN			BIT(6)
#define MEM_IF_IMA_CFG			0x52
#define IMA_CFG_IACS_CLR		BIT(2)
#define IMA_CFG_STATIC_CLK_EN		BIT(4)
#define MEM_IF_IMA_OPR_STS		0x54
#define IMA_OPR_STS_IACS_RDY		BIT(1)
#define MEM_IF_IMA_EXP_STS		0x55
#define MEM_IF_IMA_HW_STS		0x56
#define MEM_IF_FG_BEAT_COUNT		0x57
#define BEAT_COUNT_MASK			GENMASK(3, 0)
#define MEM_IF_IMA_ERR_STS		0x5F
#define MEM_IF_IMA_BYTE_EN		0x60
#define MEM_IF_ADDR_LSB			0x61
#define MEM_IF_ADDR_MSB			0x62
#define MEM_IF_WR_DATA0			0x63
#define MEM_IF_WR_DATA1			0x64
#define MEM_IF_WR_DATA3			0x66
#define MEM_IF_RD_DATA0			0x67
#define MEM_IF_RD_DATA1			0x68
#define MEM_IF_RD_DATA3			0x6A
#define MEM_IF_DMA_STS			0x70
#define MEM_IF_DMA_CTL			0x71
#define DMA_CLEAR_LOG_BIT		BIT(0)
#define IMA_RETRY_COUNT			3

/* Gen4 SPMI DMA partition base addresses */
#define FG_SRAM_ADDR_OFFSET		0x20
#define GEN4_FG_DMA0_BASE		0x4400
#define GEN4_FG_DMA1_BASE		0x4500
#define GEN4_FG_DMA2_BASE		0x4600
#define GEN4_FG_DMA3_BASE		0x4700
#define GEN4_FG_DMA4_BASE		0x4800
#define GEN4_FG_DMA5_BASE		0x4900
#define FG_CYCLE_BUCKETS		8

/* Scaling constants */
#define BATT_CURRENT_NUMR		488281
#define BATT_CURRENT_DENR		1000
#define BATT_VOLTAGE_NUMR		122070
#define BATT_VOLTAGE_DENR		1000
#define SRAM_VOLT_15B_NUMR		244141
#define SRAM_VOLT_15B_DENR		1000
#define FULL_SOC_RAW			255
#define FULL_CAPACITY			100
#define MAX_READ_TRIES			5
#define IMA_POLL_TRIES			40

enum qcom_fg_gen {
	QCOM_FG_GEN3 = 3,
	QCOM_FG_GEN4 = 4,
};

enum qcom_fg_esr_flt_sts {
	ESR_FLT_NONE = 0,
	ESR_FLT_ROOM_TEMP,
	ESR_FLT_LOW_TEMP,
	ESR_FLT_RELAX_TEMP,
};

enum qcom_fg_slope_limit_sts {
	SLOPE_LIMIT_NONE = -1,
	SLOPE_LIMIT_LOW_TEMP_CHG = 0,
	SLOPE_LIMIT_LOW_TEMP_DISCHG = 1,
	SLOPE_LIMIT_HIGH_TEMP_CHG = 2,
	SLOPE_LIMIT_HIGH_TEMP_DISCHG = 3,
};

struct qcom_fg_sram_loc {
	u16 word;
	u8 offset;
	u8 len;
};

struct qcom_fg_dma_part {
	u16 start;
	u16 end;
	u16 spmi_base;
};

struct qcom_fg_gen_data {
	const char *name;
	enum qcom_fg_gen gen;
	bool temp_in_sram;
	bool use_dma_sram;
	bool volt_1b_v1;	/* true on Gen3 v1 ((mv-2500)*100000/390625) */
	bool vbatt_ibatt_be;	/* true on Gen3 v1 (PMI8998 v1 swapped LSB/MSB) */
	u8 bytes_per_word;
	u32 ki_coeff_denr;
	u32 slope_limit_denr;
	u32 esr_pulse_numr;
	u32 esr_pulse_denr;
	u16 profile_load_word;
	u16 profile_len;
	struct qcom_fg_sram_loc batt_temp;
	struct qcom_fg_sram_loc alg_flags;
	struct qcom_fg_sram_loc timebase;
	struct qcom_fg_sram_loc float_volt;
	struct qcom_fg_sram_loc vbat_tau;
	struct qcom_fg_sram_loc voltage_pred;
	struct qcom_fg_sram_loc ocv;
	struct qcom_fg_sram_loc vbat_flt;
	struct qcom_fg_sram_loc ibat_flt;
	struct qcom_fg_sram_loc vbat_final;
	struct qcom_fg_sram_loc ibat_final;
	struct qcom_fg_sram_loc vbatt_full;
	struct qcom_fg_sram_loc esr;
	struct qcom_fg_sram_loc esr_act;
	struct qcom_fg_sram_loc esr_mdl;
	struct qcom_fg_sram_loc esr_char;
	struct qcom_fg_sram_loc esr_delta_dischg;
	struct qcom_fg_sram_loc esr_delta_chg;
	struct qcom_fg_sram_loc rslow;
	struct qcom_fg_sram_loc act_batt_cap;
	struct qcom_fg_sram_loc nom_cap;
	struct qcom_fg_sram_loc batt_soc;
	struct qcom_fg_sram_loc full_soc;
	struct qcom_fg_sram_loc monotonic_soc;
	struct qcom_fg_sram_loc cc_soc;
	struct qcom_fg_sram_loc cc_soc_sw;
	struct qcom_fg_sram_loc cycle_count;
	struct qcom_fg_sram_loc cutoff_volt;
	struct qcom_fg_sram_loc empty_volt;
	struct qcom_fg_sram_loc vbatt_low;
	struct qcom_fg_sram_loc chg_term_curr;
	struct qcom_fg_sram_loc chg_term_base_curr;
	struct qcom_fg_sram_loc sys_term_curr;
	struct qcom_fg_sram_loc cutoff_curr;
	struct qcom_fg_sram_loc delta_msoc_thr;
	struct qcom_fg_sram_loc delta_bsoc_thr;
	struct qcom_fg_sram_loc recharge_soc_thr;
	struct qcom_fg_sram_loc recharge_vbatt_thr;
	struct qcom_fg_sram_loc sync_sleep_thr;
	struct qcom_fg_sram_loc esr_extract_en;
	struct qcom_fg_sram_loc esr_pulse_thresh;
	struct qcom_fg_sram_loc esr_cal_soc_min;
	struct qcom_fg_sram_loc esr_cal_soc_max;
	struct qcom_fg_sram_loc esr_cal_temp_min;
	struct qcom_fg_sram_loc esr_cal_temp_max;
	struct qcom_fg_sram_loc delta_esr_thr;
	struct qcom_fg_sram_loc slope_limit;
	struct qcom_fg_sram_loc sys_config;
	struct qcom_fg_sram_loc batt_temp_hot;
	struct qcom_fg_sram_loc batt_temp_cold;
	struct qcom_fg_sram_loc batt_temp_hyst_delta;
	struct qcom_fg_sram_loc batt_therm_coeff;
	struct qcom_fg_sram_loc batt_therm_ctr_offset;
	struct qcom_fg_sram_loc rslow_coeff_dischg;
	struct qcom_fg_sram_loc batt_age_level;
	struct qcom_fg_sram_loc ki_coeff_low_dischg;
	struct qcom_fg_sram_loc ki_coeff_med_dischg;
	struct qcom_fg_sram_loc ki_coeff_hi_dischg;
	struct qcom_fg_sram_loc ki_coeff_low_chg;
	struct qcom_fg_sram_loc ki_coeff_med_chg;
	struct qcom_fg_sram_loc ki_coeff_hi_chg;
	struct qcom_fg_sram_loc ki_coeff_cutoff;
	struct qcom_fg_sram_loc ki_coeff_full_soc;
	struct qcom_fg_sram_loc ki_coeff_lo_med_chg_thr;
	struct qcom_fg_sram_loc ki_coeff_med_hi_chg_thr;
	struct qcom_fg_sram_loc ki_coeff_lo_med_dchg_thr;
	struct qcom_fg_sram_loc ki_coeff_med_hi_dchg_thr;
	struct qcom_fg_sram_loc esr_tight_filter;
	struct qcom_fg_sram_loc esr_broad_filter;
	struct qcom_fg_sram_loc esr_timer_dischg_max;
	struct qcom_fg_sram_loc esr_timer_dischg_init;
	struct qcom_fg_sram_loc esr_timer_chg_max;
	struct qcom_fg_sram_loc esr_timer_chg_init;
	struct qcom_fg_sram_loc esr_rslow_dischg;
	struct qcom_fg_sram_loc esr_rslow_chg;
	struct qcom_fg_sram_loc rconn;
	struct qcom_fg_sram_loc sw_config;
	struct qcom_fg_sram_loc profile_integrity;
};

struct qcom_fg_cap_learning {
	struct mutex lock;
	bool active;
	int init_cc_soc_sw;
	int init_batt_soc;
	int init_batt_soc_cp;
	s64 nom_cap_uah;
	s64 init_cap_uah;
	s64 final_cap_uah;
	s64 learned_cap_uah;
	s64 delta_cap_uah;

	/* DT parameters */
	int max_start_soc;
	int min_temp;
	int max_temp;
	int max_cap_inc;
	int max_cap_dec;
	int min_cap_limit;
	int max_cap_limit;
	int min_delta_batt_soc;
	int skew_decipct;
	int ibat_flt_thr_ma;
	bool cl_wt_enable;
};

struct qcom_fg_cycle_counter {
	struct mutex lock;
	u16 count[FG_CYCLE_BUCKETS];
	bool started[FG_CYCLE_BUCKETS];
	int last_soc[FG_CYCLE_BUCKETS];
	int last_bucket;
	bool restored;
};

struct qcom_fg_ttf_state {
	struct mutex lock;
	int ibatt_buf[TTF_CIRC_BUF_SIZE];
	int head;
	int count;
	int cc_step_arr[FG_MAX_CC_STEPS];
	int cc_step_sel;
};

struct qcom_fg_chip {
	struct device *dev;
	struct regmap *regmap;
	const struct qcom_fg_gen_data *gen;
	struct nvmem_device *fg_nvmem;

	u32 batt_soc_base;
	u32 batt_info_base;
	u32 mem_if_base;
	u32 rradc_base;

	struct mutex sram_lock;
	struct mutex restart_lock;
	struct mutex charge_full_lock;
	struct mutex esr_calib_lock;
	struct mutex soc_scale_lock;
	struct mutex qnovo_esr_ctrl_lock;
	struct qcom_power_voter awake_voter;
	struct completion soc_ready;
	struct completion mem_attn;
	struct work_struct esr_calib_work;
	struct delayed_work soc_scale_work;
	struct delayed_work esr_filter_work;
	ktime_t last_delta_temp_time;
	int delta_temp_irq_count;
	int last_batt_temp;
	bool qnovo_enable;
	bool has_soc_ready_irq;
	bool has_mem_attn_irq;
	bool removing;
	bool suspending;
	bool esr_calib_resume;
	bool esr_filter_resume;
	bool fg_restarting;
	bool battery_missing;
	bool batt_empty;
	bool soc_reporting_ready;
	bool first_profile_load;
	bool smb_measure_en;
	int last_soc;
	int delta_soc;
	int maint_soc;
	int last_msoc;
	bool charge_full;
	int delta_esr_count;
	bool esr_fast_calib_en;
	bool esr_fast_calib_done;
	bool soc_scale_mode;
	int soc_scale_msoc;
	int prev_soc_scale_msoc;
	int soc_scale_slope;
	int calib_level;
	int esr_actual_override;
	int esr_nominal_override;

	struct power_supply *batt_psy;
	struct power_supply_battery_info *batt_info;

	int charge_status;
	bool has_jeita_dt;
	s32 jeita_thresholds[4];	/* too_cold, cold, hot, too_hot (degC) */
	bool has_therm_coeff;
	u8 therm_coeff[3];

	/* DT hardware thresholds & algorithm options */
	int cutoff_volt_mv;
	int cutoff_lt_volt_mv;
	int empty_volt_mv;
	int float_volt_mv;
	int timebase_us;
	int vbatt_low_mv;
	int chg_term_curr_ma;
	int chg_term_base_curr_ma;
	int sys_term_curr_ma;
	int cutoff_curr_ma;
	int recharge_soc_thr;
	int recharge_volt_mv;
	bool auto_recharge_soc;
	int sync_sleep_thr_ma;
	bool linearize_soc;
	bool rapid_soc_dec_en;
	bool rapid_soc_dec_active;
	bool soc_scale_mode_en;
	bool five_pin_battery;
	int delta_soc_thr;
	int jeita_hyst_degc;
	int batt_temp_delta_k;
	int rsense_sel;
	int rconn_uohm;
	int cold_temp_thr_decidegc;
	int esr_clamp_mohms;
	int esr_meas_curr_ma;
	int esr_pulse_thresh_ma;
	int esr_flt_switch_temp;
	int esr_flt_rt_switch_temp;
	int esr_tight_filter_upct;
	int esr_broad_filter_upct;
	int esr_tight_lt_filter_upct;
	int esr_broad_lt_filter_upct;
	int esr_tight_rt_filter_upct;
	int esr_broad_rt_filter_upct;
	enum qcom_fg_esr_flt_sts esr_flt_sts;
	int esr_filter_factor;
	int delta_esr_thr_uohm;
	int delta_esr_disable_count;
	bool use_sw_esr;
	bool disable_esr_pull_dn;
	bool esr_calib_dischg;
	int esr_timer_dischg[2];	/* [init, max] */
	int esr_timer_chg[2];		/* [init, max] */
	int esr_timer_asleep[2];	/* [init, max] */
	int esr_timer_shutdown[2];	/* [init, max] */
	int esr_timer_chg_fast[2];	/* [init, max] */
	int esr_timer_chg_slow[2];	/* [init, max] */
	int esr_timer_dischg_fast[2];	/* [init, max] */
	int esr_timer_dischg_slow[2];	/* [init, max] */
	bool has_esr_timer_dischg;
	bool has_esr_timer_chg;
	bool has_esr_timer_asleep;
	bool has_esr_timer_shutdown;
	bool has_esr_timer_chg_fast;
	bool has_esr_timer_chg_slow;
	bool has_esr_timer_dischg_fast;
	bool has_esr_timer_dischg_slow;
	u32 esr_cal_soc_thresh[ESR_CAL_LEVELS];
	s32 esr_cal_temp_thresh[ESR_CAL_LEVELS];
	bool has_esr_cal_soc_thresh;
	bool has_esr_cal_temp_thresh;

	/* Gen4 profile / thermistor / Rslow / age-level config */
	u32 gen4_therm_coeffs[GEN4_BATT_THERM_NUM_COEFFS];
	bool has_gen4_therm_coeffs;
	int therm_ctr_offset;
	u32 rslow_normal_coeffs[RSLOW_NUM_COEFFS];
	u32 rslow_low_coeffs[RSLOW_NUM_COEFFS];
	bool has_rslow_coeffs;
	bool rslow_low_active;
	int batt_age_level;
	u32 soh_range[2];
	bool has_soh_range;

	/* Gen4 temp / thermistor / SOC scaling DT config */
	int batt_temp_hot_degc;
	int batt_temp_cold_degc;
	int batt_temp_hyst_degc;
	int batt_therm_freq;
	int therm_pull_up_kohms;
	int batt_id_pullup_kohms;
	int batt_id_kohm;
	int sys_min_volt_mv;
	bool soc_hi_res;
	int soc_scale_vbatt_mv;
	int soc_scale_time_ms;
	int force_calib_level;
	int bmd_en_delay_ms;

	/* Ki coefficient & slope limit state */
	bool ki_coeff_dischg_en;
	int ki_coeff_soc[KI_COEFF_SOC_LEVELS];
	int ki_coeff_low_dischg[KI_COEFF_SOC_LEVELS];
	int ki_coeff_med_dischg[KI_COEFF_SOC_LEVELS];
	int ki_coeff_hi_dischg[KI_COEFF_SOC_LEVELS];
	int ki_coeff_full_soc_dischg;
	int ki_coeff_low_chg;
	int ki_coeff_med_chg;
	int ki_coeff_hi_chg;
	int ki_coeff_cutoff;
	int ki_coeff_chg_lo_med_thr_ma;
	int ki_coeff_chg_med_hi_thr_ma;
	int ki_coeff_dchg_lo_med_thr_ma;
	int ki_coeff_dchg_med_hi_thr_ma;
	int active_ki_low;
	int active_ki_med;
	int active_ki_hi;
	int active_ki_full_soc;

	bool slope_limit_en;
	int slope_limit_temp_thr;
	u32 slope_limit_coeffs[SLOPE_LIMIT_NUM_COEFFS];
	enum qcom_fg_slope_limit_sts slope_limit_sts;

	struct qcom_fg_cap_learning cl;
	struct qcom_fg_cycle_counter cc;
	struct qcom_fg_ttf_state ttf;

	bool hold_soc_while_full;
	bool cycle_counter_en;
	bool esr_pulse_en;
	bool esr_sw_fcc_en;
	bool force_load_profile;
	bool profile_loaded;
	bool cold_cutoff_active;
	u16 diag_sram_word;
};

int qcom_fg_sram_read(struct qcom_fg_chip *chip, u16 word, u8 offset,
			 u8 *buf, size_t len);
int qcom_fg_sram_write(struct qcom_fg_chip *chip, u16 word, u8 offset,
			 const u8 *buf, size_t len);
int qcom_fg_get_esr(struct qcom_fg_chip *chip, int *uohm);
int qcom_fg_get_esr_actual(struct qcom_fg_chip *chip, int *uohm);
int qcom_fg_get_esr_nominal(struct qcom_fg_chip *chip, int *uohm);
int qcom_fg_get_ocv(struct qcom_fg_chip *chip, int *uv);
int qcom_fg_get_voltage_avg(struct qcom_fg_chip *chip, int *uv);
int qcom_fg_get_current_avg(struct qcom_fg_chip *chip, int *ua);
int qcom_fg_get_msoc_raw(struct qcom_fg_chip *chip, int *raw);
int qcom_fg_get_real_capacity(struct qcom_fg_chip *chip, int *soc);
int qcom_fg_get_batt_soc_cp(struct qcom_fg_chip *chip, int *batt_soc_cp);
int qcom_fg_get_charge_full(struct qcom_fg_chip *chip, int *uah);
int qcom_fg_get_charge_counter(struct qcom_fg_chip *chip, int *uah);
int qcom_fg_get_charge_counter_shadow(struct qcom_fg_chip *chip, int *uah);
int qcom_fg_get_batt_power_max(struct qcom_fg_chip *chip, int *uw, bool average);
int qcom_fg_get_charge_raw(struct qcom_fg_chip *chip, int *uah);
int qcom_fg_get_ttf(struct qcom_fg_chip *chip, int *sec);
int qcom_fg_get_tte(struct qcom_fg_chip *chip, int *sec);
int qcom_fg_restart(struct qcom_fg_chip *chip, bool hard_reset);
int qcom_fg_read_batt_id_kohm(struct qcom_fg_chip *chip);
bool qcom_fg_is_debug_batt(struct qcom_fg_chip *chip);
int qcom_fg_get_cutoff_volt(struct qcom_fg_chip *chip, int *mv);
int qcom_fg_set_cutoff_volt(struct qcom_fg_chip *chip, int mv);
int qcom_fg_esr_fast_calib_config(struct qcom_fg_chip *chip, bool enable);
int qcom_fg_set_calibrate_level(struct qcom_fg_chip *chip, int level);
int qcom_fg_clear_first_profile_load(struct qcom_fg_chip *chip);
int qcom_fg_set_batt_age_level(struct qcom_fg_chip *chip, int level);
int qcom_fg_set_qnovo_enable_chip(struct qcom_fg_chip *chip, bool enable);
int qcom_fg_set_qnovo_enable(bool enable);
int qcom_fg_qnovo_esr_extract(int *esr_uohms);

extern const struct attribute_group *qcom_fg_sysfs_groups[];

#endif /* __QCOM_FG_COMMON_H__ */
