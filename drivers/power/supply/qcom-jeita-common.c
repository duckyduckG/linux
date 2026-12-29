// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * Qualcomm PMIC shared voter, step-charging, SW JEITA, and thermal mitigation
 * library for mainline SMB Gen2/Gen5 chargers.
 *
 * Rewritten from and using mainline
 * locking idioms and direct driver-data coupling instead of IIO channel sprawl.
 */

#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/string.h>

#include "qcom-jeita-common.h"

#define DEFAULT_STEP_HYST_UV		50000
#define DEFAULT_JEITA_HYST_DECIDEGC	10
#define DEFAULT_JEITA_FV_HYST_DECIDEGC	10
#define JEITA_SUSPEND_HYST_UV		50000
#define TAPERED_STEP_CHG_FCC_STEP_UA	50000

void qcom_storm_watch_init(struct qcom_storm_watch *sw, int period_ms,
			 int max_count, bool enabled)
{
	if (!sw)
		return;

	memset(sw, 0, sizeof(*sw));
	sw->enabled = enabled;
	sw->storm_period_ms = period_ms;
	sw->max_storm_count = max_count;
	mutex_init(&sw->lock);
}
EXPORT_SYMBOL_GPL(qcom_storm_watch_init);

bool qcom_storm_watch_is_storming(struct qcom_storm_watch *sw)
{
	ktime_t curr_kt, delta_kt;
	bool storming = false;

	if (!sw || !sw->enabled || sw->max_storm_count <= 0 ||
	 sw->storm_period_ms <= 0)
		return false;

	guard(mutex)(&sw->lock);
	curr_kt = ktime_get_boottime();
	delta_kt = ktime_sub(curr_kt, sw->last_kt);

	if (ktime_to_ms(delta_kt) < sw->storm_period_ms)
		sw->storm_count++;
	else
		sw->storm_count = 0;

	if (sw->storm_count > sw->max_storm_count) {
		storming = true;
		sw->storm_count = 0;
	}

	sw->last_kt = curr_kt;
	return storming;
}
EXPORT_SYMBOL_GPL(qcom_storm_watch_is_storming);

void qcom_storm_watch_reset(struct qcom_storm_watch *sw)
{
	if (!sw)
		return;

	guard(mutex)(&sw->lock);
	sw->storm_count = 0;
}
EXPORT_SYMBOL_GPL(qcom_storm_watch_reset);

void qcom_storm_watch_update_max(struct qcom_storm_watch *sw, int max_count)
{
	if (!sw)
		return;

	guard(mutex)(&sw->lock);
	sw->max_storm_count = max_count;
}
EXPORT_SYMBOL_GPL(qcom_storm_watch_update_max);

static int qcom_voter_compute_locked(struct qcom_power_voter *voter,
				 int *out_val, const char **out_client)
{
	const char *winner = NULL;
	int best = 0;
	bool found = false;
	int i;

	for (i = 0; i < voter->num_clients; i++) {
		struct qcom_voter_client *c = &voter->clients[i];

		if (!c->enabled)
			continue;

		if (!found) {
			best = (voter->type == QCOM_VOTE_OR) ? 1 : c->val;
			winner = c->name;
			found = true;
			continue;
		}

		switch (voter->type) {
		case QCOM_VOTE_MIN:
			if (c->val < best) {
				best = c->val;
				winner = c->name;
			}
			break;
		case QCOM_VOTE_MAX:
			if (c->val > best) {
				best = c->val;
				winner = c->name;
			}
			break;
		case QCOM_VOTE_OR:
			best = 1;
			winner = c->name;
			break;
		}
	}

	if (!found) {
		*out_val = (voter->type == QCOM_VOTE_OR) ? 0 : -EINVAL;
		*out_client = NULL;
		return 0;
	}

	*out_val = best;
	*out_client = winner;
	return 0;
}

static LIST_HEAD(qcom_voter_list);
static DEFINE_MUTEX(qcom_voter_list_lock);

int qcom_voter_init(struct qcom_power_voter *voter, const char *name,
		 enum qcom_voter_type type,
		 int (*callback)(struct qcom_power_voter *, void *, int,
				 const char *),
		 void *data)
{
	if (!voter || !name)
		return -EINVAL;

	memset(voter, 0, sizeof(*voter));
	voter->name = name;
	voter->type = type;
	voter->callback = callback;
	voter->data = data;
	voter->effective_val = (type == QCOM_VOTE_OR) ? 0 : -EINVAL;
	INIT_LIST_HEAD(&voter->list);
	mutex_init(&voter->lock);

	mutex_lock(&qcom_voter_list_lock);
	list_add_tail(&voter->list, &qcom_voter_list);
	voter->registered = true;
	mutex_unlock(&qcom_voter_list_lock);

	return 0;
}
EXPORT_SYMBOL_GPL(qcom_voter_init);

void qcom_voter_destroy(struct qcom_power_voter *voter)
{
	if (!voter)
		return;

	mutex_lock(&qcom_voter_list_lock);
	if (voter->registered) {
		list_del_init(&voter->list);
		voter->registered = false;
	}
	mutex_unlock(&qcom_voter_list_lock);
}
EXPORT_SYMBOL_GPL(qcom_voter_destroy);

static void devm_qcom_voter_release(void *data)
{
	qcom_voter_destroy(data);
}

int devm_qcom_voter_init(struct device *dev, struct qcom_power_voter *voter,
			 const char *name, enum qcom_voter_type type,
			 int (*callback)(struct qcom_power_voter *, void *,
					 int, const char *),
			 void *data)
{
	int ret;

	ret = qcom_voter_init(voter, name, type, callback, data);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, devm_qcom_voter_release, voter);
}
EXPORT_SYMBOL_GPL(devm_qcom_voter_init);

struct qcom_power_voter *qcom_voter_find(const char *name)
{
	struct qcom_power_voter *v;

	if (!name)
		return NULL;

	guard(mutex)(&qcom_voter_list_lock);
	list_for_each_entry(v, &qcom_voter_list, list) {
		if (!strcmp(v->name, name))
			return v;
	}

	return NULL;
}
EXPORT_SYMBOL_GPL(qcom_voter_find);

int qcom_voter_vote(struct qcom_power_voter *voter, const char *client,
		 bool enable, int val)
{
	struct qcom_voter_client *slot = NULL;
	const char *winner = NULL;
	int new_val = 0;
	int i, ret = 0;

	if (!voter || !client)
		return -EINVAL;

	guard(mutex)(&voter->lock);

	for (i = 0; i < voter->num_clients; i++) {
		if (!strcmp(voter->clients[i].name, client)) {
			slot = &voter->clients[i];
			break;
		}
	}

	if (!slot) {
		if (voter->num_clients >= QCOM_VOTER_MAX_CLIENTS)
			return -ENOSPC;
		slot = &voter->clients[voter->num_clients++];
		slot->name = client;
	}

	if (voter->type == QCOM_VOTE_OR)
		val = enable ? 1 : 0;

	if (voter->voted_on && slot->enabled == enable &&
	    (!enable || slot->val == val))
		return 0;

	slot->enabled = enable;
	slot->val = enable ? val : 0;

	qcom_voter_compute_locked(voter, &new_val, &winner);

	if (!voter->voted_on || new_val != voter->effective_val ||
	    winner != voter->effective_client) {
		voter->effective_val = new_val;
		voter->effective_client = winner;
		if (voter->callback && (voter->type == QCOM_VOTE_OR || new_val >= 0))
			ret = voter->callback(voter, voter->data, new_val, winner);
	}
	voter->voted_on = true;

	return ret;
}
EXPORT_SYMBOL_GPL(qcom_voter_vote);

int qcom_voter_get_effective(struct qcom_power_voter *voter)
{
	if (!voter)
		return -EINVAL;

	guard(mutex)(&voter->lock);
	return voter->effective_val;
}
EXPORT_SYMBOL_GPL(qcom_voter_get_effective);

int qcom_voter_get_client_vote(struct qcom_power_voter *voter,
			 const char *client)
{
	int i;

	if (!voter || !client)
		return -EINVAL;

	guard(mutex)(&voter->lock);
	for (i = 0; i < voter->num_clients; i++) {
		if (!strcmp(voter->clients[i].name, client)) {
			if (voter->type == QCOM_VOTE_OR)
				return voter->clients[i].enabled ? 1 : 0;
			return voter->clients[i].enabled ?
				voter->clients[i].val : -EINVAL;
		}
	}

	return (voter->type == QCOM_VOTE_OR) ? 0 : -EINVAL;
}
EXPORT_SYMBOL_GPL(qcom_voter_get_client_vote);

int qcom_voter_rerun(struct qcom_power_voter *voter)
{
	const char *winner = NULL;
	int new_val = 0;

	if (!voter)
		return -EINVAL;

	guard(mutex)(&voter->lock);

	qcom_voter_compute_locked(voter, &new_val, &winner);
	voter->effective_val = new_val;
	voter->effective_client = winner;

	if (voter->callback && (voter->type == QCOM_VOTE_OR || new_val >= 0))
		return voter->callback(voter, voter->data, new_val, winner);

	return 0;
}
EXPORT_SYMBOL_GPL(qcom_voter_rerun);

static int qcom_jeita_parse_ranges(struct device *dev, struct device_node *np,
				 const char *prop,
				 struct qcom_range_data *ranges,
				 int *num_ranges)
{
	int count, entries, i, ret;
	u32 raw[QCOM_JEITA_MAX_RANGES * 3];

	count = of_property_count_u32_elems(np, prop);
	if (count <= 0)
		return 0;

	if (count % 3) {
		dev_err(dev, "%s must have triplets (<low high val>)\n", prop);
		return -EINVAL;
	}

	entries = count / 3;
	if (entries > QCOM_JEITA_MAX_RANGES) {
		dev_warn(dev, "%s truncated from %d to %d entries\n",
			 prop, entries, QCOM_JEITA_MAX_RANGES);
		entries = QCOM_JEITA_MAX_RANGES;
	}

	ret = of_property_read_u32_array(np, prop, raw, entries * 3);
	if (ret)
		return ret;

	for (i = 0; i < entries; i++) {
		ranges[i].low_threshold = (s32)raw[i * 3];
		ranges[i].high_threshold = (s32)raw[i * 3 + 1];
		ranges[i].value = raw[i * 3 + 2];
		if (ranges[i].low_threshold > ranges[i].high_threshold) {
			dev_err(dev, "%s[%d]: low (%d) > high (%d)\n",
				prop, i, ranges[i].low_threshold,
				ranges[i].high_threshold);
			return -EINVAL;
		}
	}

	*num_ranges = entries;
	return 0;
}

int qcom_jeita_parse_dt(struct device *dev, struct device_node *np,
			struct qcom_jeita_config *cfg)
{
	u32 min_fcc_ua = 0, max_fcc_ua = 0;
	int count, ret;

	if (!dev || !np || !cfg)
		return -EINVAL;

	cfg->step_chg_en = of_property_read_bool(np, "qcom,step-charging-enable");
	cfg->sw_jeita_en = of_property_read_bool(np, "qcom,sw-jeita-enable");
	cfg->jeita_arb_en = of_property_read_bool(np, "qcom,jeita-arb-enable");
	cfg->taper_fcc = of_property_read_bool(np, "qcom,taper-fcc");
	cfg->step_src = QCOM_STEP_SRC_VBAT;
	cfg->step_hysteresis = DEFAULT_STEP_HYST_UV;
	cfg->jeita_hysteresis = DEFAULT_JEITA_HYST_DECIDEGC;
	cfg->jeita_rise_hyst = DEFAULT_JEITA_HYST_DECIDEGC;
	cfg->jeita_fall_hyst = DEFAULT_JEITA_HYST_DECIDEGC;
	cfg->jeita_fv_rise_hyst = DEFAULT_JEITA_FV_HYST_DECIDEGC;
	cfg->jeita_fv_fall_hyst = DEFAULT_JEITA_FV_HYST_DECIDEGC;

	{
		u32 hyst[2];

		if (!of_property_read_u32_array(np, "qcom,step-jeita-hysteresis",
						hyst, 2)) {
			cfg->jeita_rise_hyst = hyst[0];
			cfg->jeita_fall_hyst = hyst[1];
			cfg->jeita_hysteresis = hyst[0];
		}
	}

	/* Step-charging input source overrides */
	if (of_property_read_bool(np, "qcom,soc-based-step-chg")) {
		cfg->step_src = QCOM_STEP_SRC_SOC;
		cfg->step_hysteresis = 0;
	} else if (of_property_read_bool(np, "qcom,ocv-based-step-chg")) {
		cfg->step_src = QCOM_STEP_SRC_OCV;
		cfg->step_hysteresis = 0;
	} else if (of_property_read_bool(np, "qcom,vbat-avg-based-step-chg")) {
		cfg->step_src = QCOM_STEP_SRC_VBAT_AVG;
		cfg->step_hysteresis = 0;
	}

	ret = qcom_jeita_parse_ranges(dev, np, "qcom,step-chg-ranges",
				 cfg->step_ranges, &cfg->num_step_ranges);
	if (ret)
		return ret;

	ret = qcom_jeita_parse_ranges(dev, np, "qcom,jeita-fcc-ranges",
				 cfg->jeita_fcc_ranges,
				 &cfg->num_jeita_fcc_ranges);
	if (ret)
		return ret;

	ret = qcom_jeita_parse_ranges(dev, np, "qcom,jeita-fv-ranges",
				 cfg->jeita_fv_ranges,
				 &cfg->num_jeita_fv_ranges);
	if (ret)
		return ret;

	/* Linear JEITA FCC scaling */
	if (of_property_read_bool(np, "qcom,jeita-fcc-scaling")) {
		u32 thr[2];

		if (!of_property_read_u32_array(np,
						"qcom,jeita-fcc-scaling-temp-threshold",
						thr, 2)) {
			cfg->jeita_fcc_scaling_temp_thr[0] = (s32)thr[0];
			cfg->jeita_fcc_scaling_temp_thr[1] = (s32)thr[1];
		}
		of_property_read_u32(np, "qcom,jeita-scaling-min-fcc-ua",
				 &min_fcc_ua);
		of_property_read_u32(np, "qcom,fcc-max-ua", &max_fcc_ua);
		cfg->jeita_scaling_min_fcc_ua = min_fcc_ua;
		cfg->jeita_scaling_max_fcc_ua = max_fcc_ua;

		if (min_fcc_ua && max_fcc_ua > min_fcc_ua &&
		 cfg->jeita_fcc_scaling_temp_thr[0] <
		 cfg->jeita_fcc_scaling_temp_thr[1]) {
			cfg->jeita_fcc_step_size = div_s64(
				(s64)(max_fcc_ua - min_fcc_ua),
				cfg->jeita_fcc_scaling_temp_thr[1] -
				cfg->jeita_fcc_scaling_temp_thr[0]);
			if (cfg->jeita_fcc_step_size > 0)
				cfg->jeita_fcc_scaling = true;
		}
	}

	count = of_property_count_u32_elems(np, "qcom,thermal-mitigation");
	if (count > 0) {
		if (count > QCOM_THERM_MAX_LEVELS)
			count = QCOM_THERM_MAX_LEVELS;
		ret = of_property_read_u32_array(np, "qcom,thermal-mitigation",
						 cfg->thermal_mitigation, count);
		if (ret)
			return ret;
		cfg->num_thermal_levels = count;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(qcom_jeita_parse_dt);

static int qcom_jeita_eval_range_internal(const struct qcom_range_data *ranges,
					  int num_ranges, int rise_hys,
					  int fall_hys, int val,
					  int *cur_index, u32 *out_val,
					  bool clip_high)
{
	int idx = *cur_index;
	int i;

	if (!ranges || num_ranges <= 0 || !out_val)
		return -EINVAL;

	if (val < ranges[0].low_threshold) {
		*cur_index = -1;
		return -ERANGE;
	}

	if (val > ranges[num_ranges - 1].high_threshold) {
		if (clip_high) {
			*cur_index = num_ranges - 1;
			*out_val = ranges[num_ranges - 1].value;
			return 0;
		}
		*cur_index = -1;
		return -ERANGE;
	}

	/* Check asymmetric rising/falling hysteresis around current index */
	if (idx >= 0 && idx < num_ranges) {
		if (val >= ranges[idx].low_threshold &&
		 val <= ranges[idx].high_threshold) {
			*out_val = ranges[idx].value;
			return 0;
		}

		if (val > ranges[idx].high_threshold &&
		 val <= ranges[idx].high_threshold + rise_hys) {
			*out_val = ranges[idx].value;
			return 0;
		}

		if (val < ranges[idx].low_threshold &&
		 val >= ranges[idx].low_threshold - fall_hys) {
			*out_val = ranges[idx].value;
			return 0;
		}
	}

	for (i = 0; i < num_ranges; i++) {
		if (val >= ranges[i].low_threshold &&
		 val <= ranges[i].high_threshold) {
			*cur_index = i;
			*out_val = ranges[i].value;
			return 0;
		}
	}

	*cur_index = -1;
	return -ERANGE;
}

int qcom_jeita_eval_range_hys(const struct qcom_range_data *ranges,
			 int num_ranges, int rise_hys, int fall_hys,
			 int val, int *cur_index, u32 *out_val)
{
	return qcom_jeita_eval_range_internal(ranges, num_ranges, rise_hys,
					      fall_hys, val, cur_index,
					      out_val, false);
}
EXPORT_SYMBOL_GPL(qcom_jeita_eval_range_hys);

int qcom_jeita_eval_range(const struct qcom_range_data *ranges, int num_ranges,
			 int hysteresis, int val, int *cur_index, u32 *out_val)
{
	return qcom_jeita_eval_range_hys(ranges, num_ranges, hysteresis,
					 hysteresis, val, cur_index, out_val);
}
EXPORT_SYMBOL_GPL(qcom_jeita_eval_range);

static void qcom_jeita_taper_fcc_step_chg(struct qcom_jeita_state *st,
					 int index, int step_val,
					 struct qcom_power_voter *fcc_voter)
{
	int cur_eff = qcom_voter_get_effective(fcc_voter);
	u32 current_fcc = cur_eff > 0 ? (u32)cur_eff : 0;
	u32 target_fcc, prev_fcc;

	if (index < 0 || index >= st->cfg.num_step_ranges)
		return;

	target_fcc = st->cfg.step_ranges[index].value;

	/* verbatim tapered FCC reduction */
	if (index == 0 || current_fcc == 0) {
		qcom_voter_vote(fcc_voter, "STEP_CHG", true, target_fcc);
		return;
	}

	prev_fcc = st->cfg.step_ranges[index - 1].value;
	if (step_val > (st->cfg.step_ranges[index - 1].high_threshold +
			st->cfg.step_hysteresis)) {
		u32 next_fcc = current_fcc > TAPERED_STEP_CHG_FCC_STEP_UA ?
			 current_fcc - TAPERED_STEP_CHG_FCC_STEP_UA : 0;

		qcom_voter_vote(fcc_voter, "STEP_CHG", true,
				max(target_fcc, next_fcc));
	} else if (current_fcc > prev_fcc &&
		 step_val > (st->cfg.step_ranges[index - 1].low_threshold +
			 st->cfg.step_hysteresis)) {
		u32 next_fcc = current_fcc > TAPERED_STEP_CHG_FCC_STEP_UA ?
			 current_fcc - TAPERED_STEP_CHG_FCC_STEP_UA : 0;

		qcom_voter_vote(fcc_voter, "STEP_CHG", true,
				max(prev_fcc, next_fcc));
	}
}

static void qcom_jeita_handle_fcc_scaling(struct qcom_jeita_state *st,
					 int temp_decidegc,
					 struct qcom_power_voter *fcc_voter)
{
	int low = st->cfg.jeita_fcc_scaling_temp_thr[0];
	int high = st->cfg.jeita_fcc_scaling_temp_thr[1];
	bool first_time_entry;
	int temp_diff, fcc_ua;

	/* verbatim linear scaling */
	if (temp_decidegc < low || temp_decidegc > high) {
		st->jeita_last_update_temp = temp_decidegc;
		qcom_voter_vote(fcc_voter, "JEITA_FCC_SCALE", false, 0);
		return;
	}

	first_time_entry = (st->jeita_last_update_temp < low ||
			 st->jeita_last_update_temp > high);

	if (first_time_entry ||
	 temp_decidegc > st->jeita_last_update_temp + st->cfg.jeita_rise_hyst ||
	 temp_decidegc < st->jeita_last_update_temp - st->cfg.jeita_fall_hyst) {
		temp_diff = temp_decidegc - low;
		fcc_ua = div_s64((s64)st->cfg.jeita_scaling_max_fcc_ua -
				 (st->cfg.jeita_fcc_step_size * temp_diff),
				 100) * 100;
		if (fcc_ua < (int)st->cfg.jeita_scaling_min_fcc_ua)
			fcc_ua = st->cfg.jeita_scaling_min_fcc_ua;
		qcom_voter_vote(fcc_voter, "JEITA_FCC_SCALE", true, fcc_ua);
		st->jeita_last_update_temp = temp_decidegc;
	}
}

void qcom_jeita_evaluate_all(struct qcom_jeita_state *st, int vbatt_uv,
			 int ocv_uv, int soc_pct, int temp_decidegc,
			 u32 fv_max_uv,
			 struct qcom_power_voter *fcc_voter,
			 struct qcom_power_voter *fv_voter,
			 struct qcom_power_voter *icl_voter,
			 struct qcom_power_voter *chg_disable_voter)
{
	u32 val, jeita_fv_uv = 0;
	int step_val;

	if (!st)
		return;

	if (st->cfg.step_chg_en && st->cfg.num_step_ranges > 0 && fcc_voter) {
		switch (st->cfg.step_src) {
		case QCOM_STEP_SRC_SOC:
			step_val = soc_pct;
			break;
		case QCOM_STEP_SRC_OCV:
			step_val = ocv_uv;
			break;
		case QCOM_STEP_SRC_VBAT_AVG: {
			struct power_supply *fg_psy;
			union power_supply_propval pval = {};

			step_val = vbatt_uv;
			fg_psy = power_supply_get_by_name("qcom-battery");
			if (fg_psy) {
				if (!power_supply_get_property(fg_psy,
							 POWER_SUPPLY_PROP_VOLTAGE_AVG,
							 &pval) &&
				 pval.intval > 0)
					step_val = pval.intval;
				power_supply_put(fg_psy);
			}
			break;
		}
		case QCOM_STEP_SRC_VBAT:
		default:
			step_val = vbatt_uv;
			break;
		}

		if (step_val >= 0) {
			int prev_idx = st->step_index;
			int rc;

			rc = qcom_jeita_eval_range_internal(st->cfg.step_ranges,
							    st->cfg.num_step_ranges,
							    st->cfg.step_hysteresis,
							    st->cfg.step_hysteresis,
							    step_val,
							    &st->step_index,
							    &val, true);
			if (!rc) {
				/*
				 * Latch step_index monotonically upward while
				 * charging so I*R voltage drop after stepping
				 * down FCC does not oscillate back to a lower
				 * step index.
				 */
				if (prev_idx >= 0 &&
				    prev_idx < st->cfg.num_step_ranges &&
				    st->step_index < prev_idx) {
					st->step_index = prev_idx;
					val = st->cfg.step_ranges[prev_idx].value;
				}
				if (st->cfg.taper_fcc)
					qcom_jeita_taper_fcc_step_chg(st,
								      st->step_index,
								      step_val,
								      fcc_voter);
				else
					qcom_voter_vote(fcc_voter, "STEP_CHG",
							true, val);
				st->step_active = true;
			} else {
				/* Below the minimum range: release the cap like QTI */
				qcom_voter_vote(fcc_voter, "STEP_CHG", false, 0);
				st->step_active = false;
			}
		} else {
			qcom_voter_vote(fcc_voter, "STEP_CHG", false, 0);
			st->step_active = false;
		}
	}

	if (st->cfg.sw_jeita_en && fcc_voter) {
		bool active = false;
		bool hard_trip = false;

		if (st->cfg.jeita_fcc_scaling)
			qcom_jeita_handle_fcc_scaling(st, temp_decidegc,
						 fcc_voter);

		if (st->cfg.num_jeita_fcc_ranges > 0) {
			if (!qcom_jeita_eval_range_hys(st->cfg.jeita_fcc_ranges,
						 st->cfg.num_jeita_fcc_ranges,
						 st->cfg.jeita_rise_hyst,
						 st->cfg.jeita_fall_hyst,
						 temp_decidegc,
						 &st->jeita_fcc_index,
						 &val)) {
				qcom_voter_vote(fcc_voter, "SW_JEITA", true, val);
				active = true;
			} else {
				/*
				 * Outside all JEITA temperature ranges (hard
				 * cold or hard hot): disable charging rather
				 * than releasing the FCC cap.
 */
				hard_trip = true;
				qcom_voter_vote(fcc_voter, "SW_JEITA", true, 0);
				active = true;
			}
		}

		if (fv_voter && st->cfg.num_jeita_fv_ranges > 0) {
			if (!qcom_jeita_eval_range_hys(st->cfg.jeita_fv_ranges,
						 st->cfg.num_jeita_fv_ranges,
						 st->cfg.jeita_fv_rise_hyst,
						 st->cfg.jeita_fv_fall_hyst,
						 temp_decidegc,
						 &st->jeita_fv_index,
						 &val)) {
				jeita_fv_uv = val;
				qcom_voter_vote(fv_voter, "SW_JEITA", true, val);
				active = true;
			} else {
				hard_trip = true;
				active = true;
			}
		}

		/*
		 * JEITA ARB: suspend USB input path
		 * when VBAT exceeds reduced JEITA FV threshold, resuming once
		 * VBAT drops below (jeita_fv_uv - JEITA_SUSPEND_HYST_UV).
 */
		if (icl_voter) {
			if (st->cfg.jeita_arb_en && jeita_fv_uv > 0 &&
			 (!fv_max_uv || jeita_fv_uv < fv_max_uv) &&
			 vbatt_uv > 0) {
				if (vbatt_uv > (int)jeita_fv_uv)
					qcom_voter_vote(icl_voter, "JEITA_ARB",
							true, 0);
				else if (vbatt_uv < (int)jeita_fv_uv -
					 JEITA_SUSPEND_HYST_UV)
					qcom_voter_vote(icl_voter, "JEITA_ARB",
							false, 0);
			} else {
				qcom_voter_vote(icl_voter, "JEITA_ARB",
						false, 0);
			}
		}

		if (chg_disable_voter)
			qcom_voter_vote(chg_disable_voter, "SW_JEITA_HARD",
					hard_trip, hard_trip ? 1 : 0);

		st->jeita_active = active;
	}
}
EXPORT_SYMBOL_GPL(qcom_jeita_evaluate_all);

void qcom_jeita_evaluate_ex(struct qcom_jeita_state *st, int vbatt_uv,
			 int ocv_uv, int soc_pct, int temp_decidegc,
			 struct qcom_power_voter *fcc_voter,
			 struct qcom_power_voter *fv_voter,
			 struct qcom_power_voter *chg_disable_voter)
{
	qcom_jeita_evaluate_all(st, vbatt_uv, ocv_uv, soc_pct, temp_decidegc,
				0, fcc_voter, fv_voter, NULL,
				chg_disable_voter);
}
EXPORT_SYMBOL_GPL(qcom_jeita_evaluate_ex);

void qcom_jeita_evaluate(struct qcom_jeita_state *st, int vbatt_uv,
			 int temp_decidegc,
			 struct qcom_power_voter *fcc_voter,
			 struct qcom_power_voter *fv_voter,
			 struct qcom_power_voter *chg_disable_voter)
{
	qcom_jeita_evaluate_ex(st, vbatt_uv, vbatt_uv, -1, temp_decidegc,
			 fcc_voter, fv_voter, chg_disable_voter);
}
EXPORT_SYMBOL_GPL(qcom_jeita_evaluate);

int qcom_jeita_set_thermal_level(struct qcom_jeita_state *st, int level,
				 struct qcom_power_voter *fcc_voter)
{
	if (!st || !fcc_voter)
		return -EINVAL;

	if (st->cfg.num_thermal_levels <= 0)
		return -EOPNOTSUPP;

	if (level < 0 || level >= st->cfg.num_thermal_levels)
		return -EINVAL;

	st->thermal_level = level;

	if (level == 0)
		return qcom_voter_vote(fcc_voter, "THERMAL", false, 0);

	return qcom_voter_vote(fcc_voter, "THERMAL", true,
			 st->cfg.thermal_mitigation[level]);
}
EXPORT_SYMBOL_GPL(qcom_jeita_set_thermal_level);
