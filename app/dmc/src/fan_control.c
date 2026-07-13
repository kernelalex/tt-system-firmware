/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "fan_control.h"

#include <errno.h>
#include <stddef.h>

static uint32_t percent_to_pwm(uint8_t percent)
{
	return ((uint32_t)percent * DMC_FAN_PWM_PERIOD + DMC_FAN_PERCENT_MAX - 1U) /
	       DMC_FAN_PERCENT_MAX;
}

static uint8_t max_u8(uint8_t a, uint8_t b)
{
	return a > b ? a : b;
}

void dmc_fan_actuator_init(struct dmc_fan_actuator *actuator, dmc_fan_set_cycles_t set_cycles,
			   void *context)
{
	*actuator = (struct dmc_fan_actuator){
		.set_cycles = set_cycles,
		.context = context,
	};
}

int dmc_fan_actuator_apply(struct dmc_fan_actuator *actuator, uint8_t requested_percent)
{
	int request_error;
	int fallback_error;

	if (actuator == NULL || actuator->set_cycles == NULL ||
	    requested_percent > DMC_FAN_PERCENT_MAX) {
		return -EINVAL;
	}

	actuator->requested_percent = requested_percent;
	request_error = actuator->set_cycles(actuator->context, DMC_FAN_PWM_PERIOD,
					     percent_to_pwm(requested_percent));
	if (request_error == 0) {
		actuator->applied_percent = requested_percent;
		actuator->applied_valid = true;
		actuator->fault = false;
		actuator->last_error = 0;
		return 0;
	}

	actuator->fault = true;
	actuator->last_error = request_error;

	/* A failed reduced-speed request gets one best-effort full-speed fallback. */
	if (requested_percent == DMC_FAN_PERCENT_MAX) {
		return request_error;
	}

	fallback_error =
		actuator->set_cycles(actuator->context, DMC_FAN_PWM_PERIOD, DMC_FAN_PWM_PERIOD);
	if (fallback_error == 0) {
		actuator->applied_percent = DMC_FAN_PERCENT_MAX;
		actuator->applied_valid = true;
	} else {
		actuator->last_error = fallback_error;
	}

	return request_error;
}

uint32_t dmc_fan_actuator_status_word(const struct dmc_fan_actuator *actuator, uint8_t token)
{
	uint32_t status = (uint32_t)token << TT_FAN_DMC_STATUS_TOKEN_SHIFT;

	if (actuator->applied_valid) {
		status |= TT_FAN_DMC_STATUS_APPLIED_VALID | actuator->applied_percent;
	}
	if (actuator->fault) {
		status |= TT_FAN_DMC_STATUS_PWM_FAULT;
	}

	return status;
}

uint8_t dmc_fan_select_target(const struct dmc_fan_target_candidate *candidates, size_t count)
{
	uint8_t automatic_and_safe = 0;
	uint8_t legacy_forced = 0;

	for (size_t i = 0; i < count; ++i) {
		automatic_and_safe = max_u8(automatic_and_safe, candidates[i].automatic_percent);
		automatic_and_safe = max_u8(automatic_and_safe, candidates[i].safe_percent);
		if (candidates[i].legacy_forced) {
			legacy_forced = max_u8(legacy_forced, candidates[i].legacy_forced_percent);
		}
	}

	/* Preserve the existing behavior where a forced value of zero is ignored. */
	return legacy_forced != 0 ? legacy_forced : automatic_and_safe;
}

int dmc_safe_fan_candidate_update(struct dmc_safe_fan_candidate *candidate, uint32_t payload,
				  int64_t now_ms)
{
	uint32_t speed = (payload >> TT_FAN_CM2DM_SPEED_SHIFT) & TT_FAN_CM2DM_SPEED_MASK;
	uint32_t lease_ms = (payload >> TT_FAN_CM2DM_LEASE_MS_SHIFT) & TT_FAN_CM2DM_LEASE_MS_MASK;
	uint8_t token = (payload >> TT_FAN_CM2DM_TOKEN_SHIFT) & TT_FAN_CM2DM_TOKEN_MASK;
	bool manual = (payload & TT_FAN_CM2DM_MANUAL) != 0;

	if (candidate == NULL || (!manual && (speed != 0 || lease_ms != 0)) ||
	    (manual && (speed > DMC_FAN_PERCENT_MAX || lease_ms == 0 ||
			lease_ms > TT_FAN_CONTROL_MAX_LEASE_MS || now_ms > INT64_MAX - lease_ms))) {
		return -EINVAL;
	}

	candidate->speed = speed;
	candidate->token = token;
	candidate->manual = manual;
	candidate->expires_at_ms = manual ? now_ms + lease_ms : 0;

	return 0;
}

bool dmc_safe_fan_candidate_takes_ownership(const struct dmc_safe_fan_candidate *candidate)
{
	return candidate != NULL && candidate->token != 0U;
}

bool dmc_fan_ready_supports_status(uint32_t ready_payload)
{
	return (ready_payload & TT_FAN_CM2DM_READY_FAN_STATUS_V1) != 0U;
}

bool dmc_fan_update_supports_status(uint32_t fan_payload)
{
	return (fan_payload & TT_FAN_CM2DM_AUTO_FAN_STATUS_V1) != 0U;
}

void dmc_safe_fan_candidate_mark_reported(struct dmc_safe_fan_candidate *candidate)
{
	if (candidate != NULL) {
		candidate->token = 0;
	}
}

bool dmc_safe_fan_candidate_expire(struct dmc_safe_fan_candidate *candidate, int64_t now_ms)
{
	if (candidate == NULL || !candidate->manual || now_ms < candidate->expires_at_ms) {
		return false;
	}

	*candidate = (struct dmc_safe_fan_candidate){0};
	return true;
}
