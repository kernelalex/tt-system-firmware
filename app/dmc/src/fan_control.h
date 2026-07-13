/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef APP_DMC_FAN_CONTROL_H_
#define APP_DMC_FAN_CONTROL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <tenstorrent/fan_control.h>

#define DMC_FAN_PWM_PERIOD  UINT8_MAX
#define DMC_FAN_PERCENT_MAX 100U

typedef int (*dmc_fan_set_cycles_t)(void *context, uint32_t period, uint32_t pulse);

struct dmc_fan_actuator {
	dmc_fan_set_cycles_t set_cycles;
	void *context;
	int last_error;
	uint8_t requested_percent;
	uint8_t applied_percent;
	bool applied_valid;
	bool fault;
};

struct dmc_fan_target_candidate {
	uint8_t automatic_percent;
	uint8_t safe_percent;
	uint8_t legacy_forced_percent;
	bool legacy_forced;
};

struct dmc_safe_fan_candidate {
	uint8_t speed;
	uint8_t token;
	int64_t expires_at_ms;
	bool manual;
};

void dmc_fan_actuator_init(struct dmc_fan_actuator *actuator, dmc_fan_set_cycles_t set_cycles,
			   void *context);
int dmc_fan_actuator_apply(struct dmc_fan_actuator *actuator, uint8_t requested_percent);
uint32_t dmc_fan_actuator_status_word(const struct dmc_fan_actuator *actuator, uint8_t token);
uint8_t dmc_fan_select_target(const struct dmc_fan_target_candidate *candidates, size_t count);
int dmc_safe_fan_candidate_update(struct dmc_safe_fan_candidate *candidate, uint32_t payload,
				  int64_t now_ms);
bool dmc_safe_fan_candidate_takes_ownership(const struct dmc_safe_fan_candidate *candidate);
void dmc_safe_fan_candidate_mark_reported(struct dmc_safe_fan_candidate *candidate);
bool dmc_safe_fan_candidate_expire(struct dmc_safe_fan_candidate *candidate, int64_t now_ms);
bool dmc_fan_ready_supports_status(uint32_t ready_payload);
bool dmc_fan_update_supports_status(uint32_t fan_payload);

#endif /* APP_DMC_FAN_CONTROL_H_ */
