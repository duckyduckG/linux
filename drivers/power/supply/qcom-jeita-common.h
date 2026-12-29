/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qualcomm PMIC shared voter, step-charging, SW JEITA, and thermal mitigation
 * helper for SMB Gen2/Gen5 chargers.
 */

#ifndef __QCOM_JEITA_COMMON_H__
#define __QCOM_JEITA_COMMON_H__

#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/types.h>

#define QCOM_VOTER_MAX_CLIENTS	32
#define QCOM_JEITA_MAX_RANGES	8
#define QCOM_THERM_MAX_LEVELS	16

enum qcom_voter_type {
	QCOM_VOTE_MIN,
	QCOM_VOTE_MAX,
	QCOM_VOTE_OR,
};

struct qcom_storm_watch {
	bool enabled;
	int storm_period_ms;
	int max_storm_count;
	int storm_count;
	ktime_t last_kt;
	struct mutex lock;
};

enum qcom_step_chg_src {
	QCOM_STEP_SRC_VBAT = 0,
	QCOM_STEP_SRC_SOC,
	QCOM_STEP_SRC_OCV,
	QCOM_STEP_SRC_VBAT_AVG,
};

struct qcom_voter_client {
	const char *name;
	bool enabled;
	int val;
};

struct qcom_power_voter {
	const char *name;
	enum qcom_voter_type type;
	struct list_head list;
	bool registered;
	bool voted_on;
	struct mutex lock;
	struct qcom_voter_client clients[QCOM_VOTER_MAX_CLIENTS];
	int num_clients;
	int effective_val;
	const char *effective_client;
	int (*callback)(struct qcom_power_voter *voter, void *data,
			int val, const char *client);
	void *data;
};

struct qcom_range_data {
	int low_threshold;
	int high_threshold;
	u32 value;
};

struct qcom_jeita_config {
	bool step_chg_en;
	bool sw_jeita_en;
	bool jeita_arb_en;
	bool taper_fcc;
	enum qcom_step_chg_src step_src;
	int step_hysteresis;	/* uV (default 50000 uV, 0 for SOC/OCV/VBAT_AVG) */
	int jeita_hysteresis;	/* deciDegC (default 10 = 1.0 C) */
	int jeita_rise_hyst;	/* FCC rising hysteresis (default 10) */
	int jeita_fall_hyst;	/* FCC falling hysteresis (default 10) */
	int jeita_fv_rise_hyst;	/* FV rising hysteresis (default 10) */
	int jeita_fv_fall_hyst;	/* FV falling hysteresis (default 10) */

	/* Linear JEITA FCC scaling */
	bool jeita_fcc_scaling;
	s32 jeita_fcc_scaling_temp_thr[2];	/* [low, high] deciDegC */
	u32 jeita_scaling_min_fcc_ua;
	u32 jeita_scaling_max_fcc_ua;
	s64 jeita_fcc_step_size;		/* uA per deciDegC */

	struct qcom_range_data step_ranges[QCOM_JEITA_MAX_RANGES];
	int num_step_ranges;

	struct qcom_range_data jeita_fcc_ranges[QCOM_JEITA_MAX_RANGES];
	int num_jeita_fcc_ranges;

	struct qcom_range_data jeita_fv_ranges[QCOM_JEITA_MAX_RANGES];
	int num_jeita_fv_ranges;

	u32 thermal_mitigation[QCOM_THERM_MAX_LEVELS];
	int num_thermal_levels;
};

struct qcom_jeita_state {
	struct qcom_jeita_config cfg;
	int step_index;
	int jeita_fcc_index;
	int jeita_fv_index;
	int jeita_last_update_temp;
	int thermal_level;
	bool step_active;
	bool jeita_active;
};

struct device;
struct device_node;

void qcom_storm_watch_init(struct qcom_storm_watch *sw, int period_ms,
			 int max_count, bool enabled);
bool qcom_storm_watch_is_storming(struct qcom_storm_watch *sw);
void qcom_storm_watch_reset(struct qcom_storm_watch *sw);
void qcom_storm_watch_update_max(struct qcom_storm_watch *sw, int max_count);

int qcom_voter_init(struct qcom_power_voter *voter, const char *name,
		 enum qcom_voter_type type,
		 int (*callback)(struct qcom_power_voter *, void *, int,
				 const char *),
		 void *data);
int devm_qcom_voter_init(struct device *dev, struct qcom_power_voter *voter,
			 const char *name, enum qcom_voter_type type,
			 int (*callback)(struct qcom_power_voter *, void *,
					 int, const char *),
			 void *data);
void qcom_voter_destroy(struct qcom_power_voter *voter);
struct qcom_power_voter *qcom_voter_find(const char *name);
int qcom_voter_vote(struct qcom_power_voter *voter, const char *client,
		 bool enable, int val);
int qcom_voter_get_effective(struct qcom_power_voter *voter);
int qcom_voter_get_client_vote(struct qcom_power_voter *voter,
			 const char *client);
int qcom_voter_rerun(struct qcom_power_voter *voter);

int qcom_jeita_parse_dt(struct device *dev, struct device_node *np,
			struct qcom_jeita_config *cfg);
int qcom_jeita_eval_range_hys(const struct qcom_range_data *ranges,
			 int num_ranges, int rise_hys, int fall_hys,
			 int val, int *cur_index, u32 *out_val);
int qcom_jeita_eval_range(const struct qcom_range_data *ranges, int num_ranges,
			 int hysteresis, int val, int *cur_index, u32 *out_val);
void qcom_jeita_evaluate_all(struct qcom_jeita_state *st, int vbatt_uv,
			 int ocv_uv, int soc_pct, int temp_decidegc,
			 u32 fv_max_uv,
			 struct qcom_power_voter *fcc_voter,
			 struct qcom_power_voter *fv_voter,
			 struct qcom_power_voter *icl_voter,
			 struct qcom_power_voter *chg_disable_voter);
void qcom_jeita_evaluate_ex(struct qcom_jeita_state *st, int vbatt_uv,
			 int ocv_uv, int soc_pct, int temp_decidegc,
			 struct qcom_power_voter *fcc_voter,
			 struct qcom_power_voter *fv_voter,
			 struct qcom_power_voter *chg_disable_voter);
void qcom_jeita_evaluate(struct qcom_jeita_state *st, int vbatt_uv,
			 int temp_decidegc,
			 struct qcom_power_voter *fcc_voter,
			 struct qcom_power_voter *fv_voter,
			 struct qcom_power_voter *chg_disable_voter);
int qcom_jeita_set_thermal_level(struct qcom_jeita_state *st, int level,
				 struct qcom_power_voter *fcc_voter);

#endif /* __QCOM_JEITA_COMMON_H__ */
