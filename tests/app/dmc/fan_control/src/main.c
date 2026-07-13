/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/ztest.h>

#include "fan_control.h"

struct fake_pwm {
	int returns[2];
	uint32_t periods[2];
	uint32_t pulses[2];
	uint8_t call_count;
};

static int fake_set_cycles(void *context, uint32_t period, uint32_t pulse)
{
	struct fake_pwm *fake = context;
	uint8_t call = fake->call_count++;

	fake->periods[call] = period;
	fake->pulses[call] = pulse;
	return fake->returns[call];
}

ZTEST(dmc_fan_control, test_success_tracks_applied_speed)
{
	struct fake_pwm fake = {0};
	struct dmc_fan_actuator actuator;

	dmc_fan_actuator_init(&actuator, fake_set_cycles, &fake);

	zassert_ok(dmc_fan_actuator_apply(&actuator, 50));
	zassert_equal(fake.call_count, 1);
	zassert_equal(fake.periods[0], DMC_FAN_PWM_PERIOD);
	zassert_equal(fake.pulses[0], 128);
	zassert_equal(actuator.requested_percent, 50);
	zassert_equal(actuator.applied_percent, 50);
	zassert_true(actuator.applied_valid);
	zassert_false(actuator.fault);
	zassert_equal(actuator.last_error, 0);
	zassert_equal(dmc_fan_actuator_status_word(&actuator, 7),
		      TT_FAN_DMC_STATUS_APPLIED_VALID | (7U << TT_FAN_DMC_STATUS_TOKEN_SHIFT) |
			      50U);
}

ZTEST(dmc_fan_control, test_failure_falls_back_to_full_speed)
{
	struct fake_pwm fake = {.returns = {-EIO, 0}};
	struct dmc_fan_actuator actuator;

	dmc_fan_actuator_init(&actuator, fake_set_cycles, &fake);

	zassert_equal(dmc_fan_actuator_apply(&actuator, 20), -EIO);
	zassert_equal(fake.call_count, 2);
	zassert_equal(fake.pulses[0], 51);
	zassert_equal(fake.pulses[1], DMC_FAN_PWM_PERIOD);
	zassert_equal(actuator.requested_percent, 20);
	zassert_equal(actuator.applied_percent, 100);
	zassert_true(actuator.applied_valid);
	zassert_true(actuator.fault);
	zassert_equal(actuator.last_error, -EIO);
	zassert_equal(dmc_fan_actuator_status_word(&actuator, 8),
		      TT_FAN_DMC_STATUS_APPLIED_VALID | TT_FAN_DMC_STATUS_PWM_FAULT |
			      (8U << TT_FAN_DMC_STATUS_TOKEN_SHIFT) | 100U);
}

ZTEST(dmc_fan_control, test_failed_fallback_reports_unknown_applied_speed)
{
	struct fake_pwm fake = {.returns = {-EIO, -ENODEV}};
	struct dmc_fan_actuator actuator;

	dmc_fan_actuator_init(&actuator, fake_set_cycles, &fake);

	zassert_equal(dmc_fan_actuator_apply(&actuator, 20), -EIO);
	zassert_equal(fake.call_count, 2);
	zassert_false(actuator.applied_valid);
	zassert_true(actuator.fault);
	zassert_equal(actuator.last_error, -ENODEV);
	zassert_equal(dmc_fan_actuator_status_word(&actuator, 9),
		      TT_FAN_DMC_STATUS_PWM_FAULT | (9U << TT_FAN_DMC_STATUS_TOKEN_SHIFT));
}

ZTEST(dmc_fan_control, test_failed_full_speed_does_not_retry)
{
	struct fake_pwm fake = {.returns = {-EIO, 0}};
	struct dmc_fan_actuator actuator;

	dmc_fan_actuator_init(&actuator, fake_set_cycles, &fake);

	zassert_equal(dmc_fan_actuator_apply(&actuator, 100), -EIO);
	zassert_equal(fake.call_count, 1);
	zassert_true(actuator.fault);
}

ZTEST(dmc_fan_control, test_failed_update_keeps_last_applied_speed)
{
	struct fake_pwm fake = {.returns = {0, -EIO}};
	struct dmc_fan_actuator actuator;

	dmc_fan_actuator_init(&actuator, fake_set_cycles, &fake);
	zassert_ok(dmc_fan_actuator_apply(&actuator, 60));

	/* Use a full-speed request so the second call is not followed by a fallback. */
	zassert_equal(dmc_fan_actuator_apply(&actuator, 100), -EIO);
	zassert_equal(fake.call_count, 2);
	zassert_equal(actuator.applied_percent, 60);
	zassert_true(actuator.applied_valid);
	zassert_true(actuator.fault);
}

ZTEST(dmc_fan_control, test_safe_candidate_is_a_floor_over_automatic_candidates)
{
	const struct dmc_fan_target_candidate candidates[] = {
		{.automatic_percent = 70, .safe_percent = 20},
		{.automatic_percent = 40, .safe_percent = 80},
	};

	zassert_equal(dmc_fan_select_target(candidates, ARRAY_SIZE(candidates)), 80);
}

ZTEST(dmc_fan_control, test_legacy_forced_candidate_keeps_override_semantics)
{
	const struct dmc_fan_target_candidate candidates[] = {
		{.automatic_percent = 70, .safe_percent = 80},
		{.automatic_percent = 40,
		 .safe_percent = 20,
		 .legacy_forced_percent = 30,
		 .legacy_forced = true},
	};

	zassert_equal(dmc_fan_select_target(candidates, ARRAY_SIZE(candidates)), 30);
}

ZTEST(dmc_fan_control, test_zero_legacy_forced_candidate_is_ignored)
{
	const struct dmc_fan_target_candidate candidates[] = {
		{.automatic_percent = 70, .safe_percent = 80},
		{.legacy_forced_percent = 0, .legacy_forced = true},
	};

	zassert_equal(dmc_fan_select_target(candidates, ARRAY_SIZE(candidates)), 80);
}

ZTEST(dmc_fan_control, test_safe_manual_request_tracks_token_and_expiry)
{
	struct dmc_safe_fan_candidate candidate = {0};
	uint32_t payload = (1000U << TT_FAN_CM2DM_LEASE_MS_SHIFT) |
			   (42U << TT_FAN_CM2DM_TOKEN_SHIFT) | TT_FAN_CM2DM_MANUAL | 50U;

	zassert_ok(dmc_safe_fan_candidate_update(&candidate, payload, 5000));
	zassert_true(candidate.manual);
	zassert_equal(candidate.speed, 50);
	zassert_equal(candidate.token, 42);
	zassert_equal(candidate.expires_at_ms, 6000);
	zassert_true(dmc_safe_fan_candidate_takes_ownership(&candidate));
	zassert_false(dmc_safe_fan_candidate_expire(&candidate, 5999));
	zassert_true(dmc_safe_fan_candidate_expire(&candidate, 6000));
	zassert_false(candidate.manual);
	zassert_equal(candidate.speed, 0);
	zassert_equal(candidate.token, 0);
}

ZTEST(dmc_fan_control, test_safe_manual_refresh_uses_zero_token_without_taking_ownership)
{
	struct dmc_safe_fan_candidate candidate = {
		.speed = 70,
		.token = 9,
		.expires_at_ms = 7000,
		.manual = true,
	};
	uint32_t payload = (1000U << TT_FAN_CM2DM_LEASE_MS_SHIFT) | TT_FAN_CM2DM_MANUAL | 50U;

	zassert_ok(dmc_safe_fan_candidate_update(&candidate, payload, 5000));
	zassert_true(candidate.manual);
	zassert_equal(candidate.speed, 50);
	zassert_equal(candidate.token, 0);
	zassert_equal(candidate.expires_at_ms, 6000);
	zassert_false(dmc_safe_fan_candidate_takes_ownership(&candidate));
}

ZTEST(dmc_fan_control, test_safe_refresh_lowers_a_stale_thermal_floor)
{
	struct dmc_safe_fan_candidate candidate = {0};
	struct dmc_fan_target_candidate target = {.automatic_percent = 80};
	uint32_t initial = (2000U << TT_FAN_CM2DM_LEASE_MS_SHIFT) |
			   (42U << TT_FAN_CM2DM_TOKEN_SHIFT) | TT_FAN_CM2DM_MANUAL | 80U;
	uint32_t refresh = (1000U << TT_FAN_CM2DM_LEASE_MS_SHIFT) | TT_FAN_CM2DM_MANUAL | 30U;

	zassert_ok(dmc_safe_fan_candidate_update(&candidate, initial, 5000));
	target.safe_percent = candidate.speed;
	zassert_equal(dmc_fan_select_target(&target, 1), 80);

	zassert_ok(dmc_safe_fan_candidate_update(&candidate, refresh, 6000));
	target.automatic_percent = 20;
	target.safe_percent = candidate.speed;
	zassert_equal(dmc_fan_select_target(&target, 1), 30);
	zassert_equal(candidate.expires_at_ms, 7000);
}

ZTEST(dmc_fan_control, test_safe_manual_request_accepts_remaining_short_lease)
{
	struct dmc_safe_fan_candidate candidate = {0};
	uint32_t payload = (1U << TT_FAN_CM2DM_LEASE_MS_SHIFT) | (42U << TT_FAN_CM2DM_TOKEN_SHIFT) |
			   TT_FAN_CM2DM_MANUAL | 50U;

	zassert_ok(dmc_safe_fan_candidate_update(&candidate, payload, 5000));
	zassert_true(candidate.manual);
	zassert_equal(candidate.expires_at_ms, 5001);
}

ZTEST(dmc_fan_control, test_ready_payload_negotiates_status_support)
{
	zassert_false(dmc_fan_ready_supports_status(0));
	zassert_true(dmc_fan_ready_supports_status(TT_FAN_CM2DM_READY_FAN_STATUS_V1));
	zassert_false(dmc_fan_update_supports_status(35));
	zassert_true(dmc_fan_update_supports_status(TT_FAN_CM2DM_AUTO_FAN_STATUS_V1 | 35U));
}

ZTEST(dmc_fan_control, test_reported_candidate_clears_only_response_token)
{
	struct dmc_safe_fan_candidate candidate = {
		.speed = 50,
		.token = 42,
		.expires_at_ms = 6000,
		.manual = true,
	};

	dmc_safe_fan_candidate_mark_reported(&candidate);
	zassert_true(candidate.manual);
	zassert_equal(candidate.speed, 50);
	zassert_equal(candidate.token, 0);
	zassert_equal(candidate.expires_at_ms, 6000);
}

ZTEST(dmc_fan_control, test_safe_auto_request_preserves_response_token)
{
	struct dmc_safe_fan_candidate candidate = {
		.speed = 50,
		.token = 1,
		.expires_at_ms = 6000,
		.manual = true,
	};
	uint32_t payload = 43U << TT_FAN_CM2DM_TOKEN_SHIFT;

	zassert_ok(dmc_safe_fan_candidate_update(&candidate, payload, 5000));
	zassert_false(candidate.manual);
	zassert_equal(candidate.speed, 0);
	zassert_equal(candidate.token, 43);
	zassert_equal(candidate.expires_at_ms, 0);
	zassert_true(dmc_safe_fan_candidate_takes_ownership(&candidate));
}

ZTEST(dmc_fan_control, test_token_zero_safe_clear_preserves_legacy_ownership)
{
	struct dmc_safe_fan_candidate candidate = {
		.speed = 50,
		.token = 1,
		.expires_at_ms = 6000,
		.manual = true,
	};
	bool legacy_forced = true;

	zassert_ok(dmc_safe_fan_candidate_update(&candidate, 0, 5000));
	if (dmc_safe_fan_candidate_takes_ownership(&candidate)) {
		legacy_forced = false;
	}
	zassert_true(legacy_forced);
}

ZTEST(dmc_fan_control, test_invalid_safe_request_does_not_replace_candidate)
{
	struct dmc_safe_fan_candidate candidate = {
		.speed = 50,
		.token = 42,
		.expires_at_ms = 6000,
		.manual = true,
	};
	uint32_t payload = TT_FAN_CM2DM_MANUAL | 60U;

	zassert_equal(dmc_safe_fan_candidate_update(&candidate, payload, 5000), -EINVAL);
	zassert_true(candidate.manual);
	zassert_equal(candidate.speed, 50);
	zassert_equal(candidate.token, 42);
	zassert_equal(candidate.expires_at_ms, 6000);
}

ZTEST_SUITE(dmc_fan_control, NULL, NULL, NULL, NULL, NULL);
