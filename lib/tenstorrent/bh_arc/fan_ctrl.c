/*
 * Copyright (c) 2025 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "fan_ctrl.h"

#include "cm2dm_msg.h"
#include "gddr.h"
#include "telemetry_internal.h"
#include "telemetry.h"
#include "timer.h"
#include "harvesting.h"

#include <tenstorrent/msgqueue.h>
#include <tenstorrent/smc_msg.h>
#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/misc/bh_fwtable.h>

#ifdef CONFIG_ZTEST
#define STATIC
#else
#define STATIC static
#endif

LOG_MODULE_REGISTER(fan_ctrl, CONFIG_TT_APP_LOG_LEVEL);

static struct k_timer fan_ctrl_update_timer;
static struct k_work fan_ctrl_update_worker;
static int fan_ctrl_update_interval = 1000;

static uint16_t fan_rpm;   /* Fan RPM from tach */
static uint32_t fan_speed; /* % */
static bool fan_speed_forced;
static struct FanCtrlOverrideState safe_override;
static uint8_t fan_command_sequence;
K_MUTEX_DEFINE(fan_ctrl_mutex);

static void fan_ctrl_lease_expiry_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(fan_ctrl_lease_expiry_worker, fan_ctrl_lease_expiry_handler);

static uint32_t fan_speed_feedback; /* %, feedback from DMC for telemetry */

static float max_gddr_temp;
static float max_asic_temp;
static float alpha = CONFIG_TT_BH_ARC_FAN_CTRL_ALPHA / 100.0f;

static float effective_gddr_temp = -1.0f;

static const struct device *const fwtable_dev = DEVICE_DT_GET(DT_NODELABEL(fwtable));

void FanCtrlOverrideClear(struct FanCtrlOverrideState *state)
{
	if (state == NULL) {
		return;
	}

	state->active = false;
	state->requested_speed = UINT32_MAX;
	state->effective_speed = UINT32_MAX;
	state->expires_at_ms = 0;
}

int FanCtrlOverrideStart(struct FanCtrlOverrideState *state, uint32_t requested_speed,
			 uint32_t lease_ms, int64_t now_ms, uint32_t thermal_speed)
{
	if ((state == NULL) || (requested_speed > 100) || (thermal_speed > 100) ||
	    (lease_ms < TT_FAN_CONTROL_MIN_LEASE_MS) || (lease_ms > TT_FAN_CONTROL_MAX_LEASE_MS) ||
	    (now_ms > INT64_MAX - lease_ms)) {
		return -EINVAL;
	}

	state->active = true;
	state->requested_speed = requested_speed;
	state->effective_speed = MAX(requested_speed, thermal_speed);
	state->expires_at_ms = now_ms + lease_ms;

	return 0;
}

bool FanCtrlOverrideUpdate(struct FanCtrlOverrideState *state, int64_t now_ms,
			   uint32_t thermal_speed)
{
	if ((state == NULL) || !state->active) {
		return false;
	}

	if (now_ms >= state->expires_at_ms) {
		FanCtrlOverrideClear(state);
		return false;
	}

	state->effective_speed = MAX(state->requested_speed, MIN(thermal_speed, 100U));
	return true;
}

uint32_t FanCtrlOverrideLeaseRemaining(const struct FanCtrlOverrideState *state, int64_t now_ms)
{
	int64_t remaining;

	if ((state == NULL) || !state->active || (now_ms >= state->expires_at_ms)) {
		return 0;
	}

	remaining = state->expires_at_ms - now_ms;
	return MIN((uint64_t)remaining, UINT32_MAX);
}

static uint8_t next_fan_command_sequence_locked(void)
{
	uint8_t sequence = ++fan_command_sequence;

	if (sequence == 0) {
		sequence = ++fan_command_sequence;
	}

	return sequence;
}

STATIC uint32_t fan_curve(float max_asic_temp, float max_gddr_temp)
{
	/* P150 fan curve: could be a part of device tree once added to the driver model */
	uint32_t fan_speed1;
	uint32_t fan_speed2;

	if (max_asic_temp < 60) {
		fan_speed1 = 20;
	} else if (max_asic_temp < 72) {
		fan_speed1 = (uint32_t)(0.833f * max_asic_temp - 29.98f);
	} else if (max_asic_temp < 75) {
		fan_speed1 = (uint32_t)(3.333f * max_asic_temp - 209.976f);
	} else if (max_asic_temp < 90) {
		fan_speed1 = (uint32_t)(4.0f * max_asic_temp - 260.0f);
	} else {
		fan_speed1 = 100;
	}

	/* GDDR Hysteresis: track peak temp since last decrease */
	if (effective_gddr_temp < 0) {
		effective_gddr_temp = max_gddr_temp;
	} else {
		if (max_gddr_temp > effective_gddr_temp) {
			/* Rising temp, follow it immediately for safety. */
			effective_gddr_temp = max_gddr_temp;
		} else if (max_gddr_temp <= effective_gddr_temp - 5.0f) {
			/* If temperature has dropped by 5 degrees or more (cumulatively), */
			/* drop effective temp */
			effective_gddr_temp = max_gddr_temp;
		}
	}

	if (effective_gddr_temp < 45) {
		fan_speed2 = 20;
	} else if (effective_gddr_temp < 60) {
		fan_speed2 = (uint32_t)(effective_gddr_temp - 25.0f);
	} else if (effective_gddr_temp < 82) {
		fan_speed2 = (uint32_t)(2.955f * effective_gddr_temp - 142.3f);
	} else {
		fan_speed2 = 100;
	}

	return MAX(fan_speed1, fan_speed2);
}

static void update_fan_speed(void)
{
	TelemetryInternalData telemetry_internal_data;
	uint32_t remaining_ms;
	uint32_t thermal_speed;

	/* Telemetry & computations continue to run even when speed is forced so that they stay
	 * up-to-date.
	 */
	ReadTelemetryInternal(1, &telemetry_internal_data);

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	max_asic_temp =
		alpha * telemetry_internal_data.asic_temperature + (1 - alpha) * max_asic_temp;

	if (IS_ENABLED(CONFIG_TT_BH_ARC_FAN_CTRL_GDDR_TEMP)) {
		max_gddr_temp = alpha * telemetry_internal_data.gddr_temps.max_temp +
				(1 - alpha) * max_gddr_temp;
	} else {
		max_gddr_temp = 0;
	}

	if (safe_override.active) {
		thermal_speed = fan_curve(max_asic_temp, max_gddr_temp);
		if (FanCtrlOverrideUpdate(&safe_override, k_uptime_get(), thermal_speed)) {
			fan_speed = safe_override.effective_speed;
			UpdateFanSpeedRequest(thermal_speed);
			remaining_ms =
				FanCtrlOverrideLeaseRemaining(&safe_override, k_uptime_get());
			UpdateSafeFanControlRequest(0, true, safe_override.effective_speed,
						    remaining_ms);
		} else {
			fan_speed = thermal_speed;
			UpdateFanSpeedRequest(fan_speed);
			UpdateSafeFanControlRequest(0, false, 0, 0);
		}
	} else if (!fan_speed_forced) {
		fan_speed = fan_curve(max_asic_temp, max_gddr_temp);
		UpdateFanSpeedRequest(fan_speed);
	}
	k_mutex_unlock(&fan_ctrl_mutex);
}

uint16_t GetFanRPM(void)
{
	return fan_rpm;
}

void SetFanRPM(uint16_t rpm)
{
	fan_rpm = rpm;
}

uint32_t GetFanSpeed(void)
{
	uint32_t speed;

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	speed = fan_speed_feedback ? fan_speed_feedback : fan_speed;
	k_mutex_unlock(&fan_ctrl_mutex);

	return speed;
}

static void fan_ctrl_lease_expiry_handler(struct k_work *work)
{
	uint32_t thermal_speed;
	uint32_t remaining_ms;
	int64_t now_ms = k_uptime_get();

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	if (!safe_override.active) {
		k_mutex_unlock(&fan_ctrl_mutex);
		return;
	}

	thermal_speed = fan_curve(max_asic_temp, max_gddr_temp);
	if (!FanCtrlOverrideUpdate(&safe_override, now_ms, thermal_speed)) {
		fan_speed = thermal_speed;
		UpdateFanSpeedRequest(fan_speed);
		UpdateSafeFanControlRequest(0, false, 0, 0);
	} else {
		remaining_ms = FanCtrlOverrideLeaseRemaining(&safe_override, now_ms);
		k_work_reschedule(&fan_ctrl_lease_expiry_worker, K_MSEC(remaining_ms));
	}
	k_mutex_unlock(&fan_ctrl_mutex);
}

static void fan_ctrl_work_handler(struct k_work *work)
{
	/* do the processing that needs to be done periodically */
	update_fan_speed();
}
static K_WORK_DEFINE(fan_ctrl_update_worker, fan_ctrl_work_handler);

static void fan_ctrl_timer_handler(struct k_timer *timer)
{
	k_work_submit(&fan_ctrl_update_worker);
}
static K_TIMER_DEFINE(fan_ctrl_update_timer, fan_ctrl_timer_handler, NULL);

void init_fan_ctrl(void)
{
	/* Get initial asic temp */
	TelemetryInternalData telemetry_internal_data;

	ReadTelemetryInternal(1, &telemetry_internal_data);
	max_asic_temp = telemetry_internal_data.asic_temperature;

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	FanCtrlOverrideClear(&safe_override);
	fan_speed_forced = false;
	k_mutex_unlock(&fan_ctrl_mutex);

	/* start a periodic timer that expires once every fan_ctrl_update_interval */
	k_timer_start(&fan_ctrl_update_timer, K_MSEC(fan_ctrl_update_interval),
		      K_MSEC(fan_ctrl_update_interval));
}

static uint8_t force_fan_speed(const union request *request, struct response *response)
{
	if (!tt_bh_fwtable_get_fw_table(fwtable_dev)->feature_enable.fan_ctrl_en) {
		return 1;
	}

	uint32_t raw_speed = request->force_fan_speed.raw_speed;

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	k_work_cancel_delayable(&fan_ctrl_lease_expiry_worker);
	FanCtrlOverrideClear(&safe_override);
	UpdateSafeFanControlRequest(0, false, 0, 0);
	if (raw_speed == UINT32_MAX) {
		fan_speed_forced = false;
		fan_speed = fan_curve(max_asic_temp, max_gddr_temp);
	} else {
		fan_speed_forced = true;
		fan_speed = CLAMP(raw_speed, 0, 100);
	}

	if (fan_speed_forced) {
		UpdateForcedFanSpeedRequest(fan_speed);
	} else {
		CancelForcedFanSpeedRequest();
		UpdateFanSpeedRequest(fan_speed);
	}
	k_mutex_unlock(&fan_ctrl_mutex);

	return 0;
}
REGISTER_MESSAGE(TT_SMC_MSG_FORCE_FAN_SPEED, force_fan_speed);

void DmcFanSpeedFeedback(uint32_t speed_percentage)
{
	fan_speed_feedback = speed_percentage;
}

uint8_t ReserveFanControlToken(void)
{
	uint8_t token;

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	token = next_fan_command_sequence_locked();
	k_mutex_unlock(&fan_ctrl_mutex);

	return token;
}

int SetSafeFanSpeedOverride(uint32_t requested_speed, uint32_t lease_ms, uint8_t token)
{
	uint32_t remaining_ms;
	uint32_t thermal_speed;
	int rc;

	if (token == 0) {
		return -EINVAL;
	}

	if (!tt_bh_fwtable_get_fw_table(fwtable_dev)->feature_enable.fan_ctrl_en) {
		return -ENOTSUP;
	}

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	thermal_speed = fan_curve(max_asic_temp, max_gddr_temp);
	rc = FanCtrlOverrideStart(&safe_override, requested_speed, lease_ms, k_uptime_get(),
				  thermal_speed);
	if (rc == 0) {
		fan_speed_forced = false;
		fan_speed = safe_override.effective_speed;
		remaining_ms = FanCtrlOverrideLeaseRemaining(&safe_override, k_uptime_get());
		UpdateFanSpeedRequest(thermal_speed);
		/* The correlated request carries the effective floor so DMC can apply it
		 * safely even if this message is dequeued before the separate thermal update.
		 */
		UpdateSafeFanControlRequest(token, true, safe_override.effective_speed,
					    remaining_ms);
		k_work_reschedule(&fan_ctrl_lease_expiry_worker, K_MSEC(remaining_ms));
	}
	k_mutex_unlock(&fan_ctrl_mutex);

	return rc;
}

int ClearSafeFanSpeedOverride(uint8_t token)
{
	uint32_t thermal_speed;

	if (token == 0) {
		return -EINVAL;
	}

	if (!tt_bh_fwtable_get_fw_table(fwtable_dev)->feature_enable.fan_ctrl_en) {
		return -ENOTSUP;
	}

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	k_work_cancel_delayable(&fan_ctrl_lease_expiry_worker);
	FanCtrlOverrideClear(&safe_override);
	fan_speed_forced = false;
	thermal_speed = fan_curve(max_asic_temp, max_gddr_temp);
	fan_speed = thermal_speed;
	UpdateFanSpeedRequest(fan_speed);
	UpdateSafeFanControlRequest(token, false, 0, 0);
	k_mutex_unlock(&fan_ctrl_mutex);

	return 0;
}

enum FanCtrlMode GetFanControlMode(void)
{
	enum FanCtrlMode mode;

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	if (safe_override.active) {
		mode = FAN_CTRL_MODE_SAFE_OVERRIDE;
	} else if (fan_speed_forced) {
		mode = FAN_CTRL_MODE_LEGACY_FORCED;
	} else {
		mode = FAN_CTRL_MODE_AUTOMATIC;
	}
	k_mutex_unlock(&fan_ctrl_mutex);

	return mode;
}

uint32_t GetFanRequestedSpeed(void)
{
	uint32_t speed;

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	if (safe_override.active) {
		speed = safe_override.requested_speed;
	} else if (fan_speed_forced) {
		speed = fan_speed;
	} else {
		speed = UINT32_MAX;
	}
	k_mutex_unlock(&fan_ctrl_mutex);

	return speed;
}

uint32_t GetFanEffectiveSpeed(void)
{
	uint32_t speed;

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	speed = fan_speed;
	k_mutex_unlock(&fan_ctrl_mutex);

	return speed;
}

uint32_t GetFanOverrideLeaseRemainingMs(void)
{
	uint32_t remaining_ms;

	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	remaining_ms = FanCtrlOverrideLeaseRemaining(&safe_override, k_uptime_get());
	k_mutex_unlock(&fan_ctrl_mutex);

	return remaining_ms;
}

uint32_t GetFanControlCapabilities(void)
{
	struct DmcFanControlStatusSnapshot dmc_status = {0};

	GetDmcFanControlStatus(&dmc_status);
	return dmc_status.available ? TT_FAN_CONTROL_CAPABILITIES : 0U;
}

uint32_t GetFanControlStatus(void)
{
	struct DmcFanControlStatusSnapshot dmc_status = {0};
	uint32_t requested_speed;
	uint32_t effective_speed;
	uint32_t mode;
	uint32_t status;

	GetDmcFanControlStatus(&dmc_status);
	k_mutex_lock(&fan_ctrl_mutex, K_FOREVER);
	requested_speed =
		safe_override.active ? safe_override.requested_speed : TT_FAN_STATUS_SPEED_UNKNOWN;
	effective_speed = MIN(fan_speed, TT_FAN_STATUS_PERCENT_MASK);
	if (safe_override.active) {
		mode = TT_FAN_STATUS_MODE_SAFE_OVERRIDE;
	} else if (fan_speed_forced) {
		mode = TT_FAN_STATUS_MODE_LEGACY_FORCED;
	} else {
		mode = TT_FAN_STATUS_MODE_AUTO;
	}

	status = ((requested_speed & TT_FAN_STATUS_PERCENT_MASK) << TT_FAN_STATUS_REQUESTED_SHIFT) |
		 ((effective_speed & TT_FAN_STATUS_PERCENT_MASK) << TT_FAN_STATUS_EFFECTIVE_SHIFT) |
		 (((uint32_t)(dmc_status.applied_valid ? dmc_status.applied_speed
						       : TT_FAN_STATUS_SPEED_UNKNOWN) &
		   TT_FAN_STATUS_PERCENT_MASK)
		  << TT_FAN_STATUS_APPLIED_SHIFT) |
		 ((mode << TT_FAN_STATUS_MODE_SHIFT) & TT_FAN_STATUS_MODE_MASK);
	if (safe_override.active) {
		status |= TT_FAN_STATUS_LEASE_ACTIVE;
		if (safe_override.effective_speed > safe_override.requested_speed) {
			status |= TT_FAN_STATUS_THERMAL_LIMITED;
		}
	}
	k_mutex_unlock(&fan_ctrl_mutex);

	if (dmc_status.applied_valid) {
		status |= TT_FAN_STATUS_APPLIED_VALID;
	}
	if (dmc_status.current_faults != 0U) {
		status |= TT_FAN_STATUS_PWM_FAULT;
	}
	if (dmc_status.timed_out) {
		status |= TT_FAN_STATUS_DMC_TIMEOUT;
	}

	return status;
}

uint32_t GetFanControlFaults(void)
{
	struct DmcFanControlStatusSnapshot dmc_status = {0};

	GetDmcFanControlStatus(&dmc_status);
	return dmc_status.current_faults | ((uint32_t)dmc_status.latched_faults << 8U) |
	       ((uint32_t)dmc_status.fault_count << 16U);
}
