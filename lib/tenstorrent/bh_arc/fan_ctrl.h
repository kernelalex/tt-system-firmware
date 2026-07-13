/*
 * Copyright (c) 2024 Tenstorrent AI ULC
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef FAN_CTRL_H
#define FAN_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include <tenstorrent/fan_control.h>

enum FanCtrlMode {
	FAN_CTRL_MODE_AUTOMATIC,
	FAN_CTRL_MODE_SAFE_OVERRIDE,
	FAN_CTRL_MODE_LEGACY_FORCED,
};

struct FanCtrlOverrideState {
	bool active;
	uint32_t requested_speed;
	uint32_t effective_speed;
	int64_t expires_at_ms;
};

int FanCtrlOverrideStart(struct FanCtrlOverrideState *state, uint32_t requested_speed,
			 uint32_t lease_ms, int64_t now_ms, uint32_t thermal_speed);
bool FanCtrlOverrideUpdate(struct FanCtrlOverrideState *state, int64_t now_ms,
			   uint32_t thermal_speed);
void FanCtrlOverrideClear(struct FanCtrlOverrideState *state);
uint32_t FanCtrlOverrideLeaseRemaining(const struct FanCtrlOverrideState *state, int64_t now_ms);

void init_fan_ctrl(void);
uint32_t GetFanSpeed(void);
uint16_t GetFanRPM(void);
void SetFanRPM(uint16_t rpm);
void DmcFanSpeedFeedback(uint32_t speed_percentage);

uint8_t ReserveFanControlToken(void);
int SetSafeFanSpeedOverride(uint32_t requested_speed, uint32_t lease_ms, uint8_t token);
int ClearSafeFanSpeedOverride(uint8_t token);
enum FanCtrlMode GetFanControlMode(void);
uint32_t GetFanRequestedSpeed(void);
uint32_t GetFanEffectiveSpeed(void);
uint32_t GetFanOverrideLeaseRemainingMs(void);
uint32_t GetFanControlCapabilities(void);
uint32_t GetFanControlStatus(void);
uint32_t GetFanControlFaults(void);

#endif
