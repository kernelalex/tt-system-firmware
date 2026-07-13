/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef TENSTORRENT_FAN_CONTROL_H_
#define TENSTORRENT_FAN_CONTROL_H_

#include <stdint.h>

/* Host-to-CMFW fan control protocol. */
#define TT_FAN_CONTROL_PROTOCOL_VERSION  1U
#define TT_FAN_CONTROL_MIN_LEASE_MS      1000U
#define TT_FAN_CONTROL_MAX_LEASE_MS      30000U
#define TT_FAN_CONTROL_MAX_LEASE_SECONDS (TT_FAN_CONTROL_MAX_LEASE_MS / 1000U)

enum tt_fan_control_mode {
	TT_FAN_CONTROL_MODE_AUTO = 0,
	TT_FAN_CONTROL_MODE_MANUAL = 1,
};

/* Stable response values carried on the host wire; do not use target libc values. */
enum tt_fan_control_result {
	TT_FAN_CONTROL_RESULT_OK = 0,
	TT_FAN_CONTROL_RESULT_IO = 5,
	TT_FAN_CONTROL_RESULT_INVALID = 22,
	TT_FAN_CONTROL_RESULT_TIMEOUT = 116,
	TT_FAN_CONTROL_RESULT_UNSUPPORTED = 134,
};

/* Advertised in kCm2DmMsgIdReady by CMFW implementations supporting fan status v1. */
#define TT_FAN_CM2DM_READY_FAN_STATUS_V1 (UINT32_C(1) << 0)

/* Re-advertised in periodic fan-speed updates so DMC-only resets recover negotiation. */
#define TT_FAN_CM2DM_AUTO_FAN_STATUS_V1 (UINT32_C(1) << 31)

#define TT_FAN_CONTROL_CAP_SAFE_OVERRIDE    (UINT32_C(1) << 0)
#define TT_FAN_CONTROL_CAP_LEASE            (UINT32_C(1) << 1)
#define TT_FAN_CONTROL_CAP_THERMAL_FLOOR    (UINT32_C(1) << 2)
#define TT_FAN_CONTROL_CAP_APPLIED_STATUS   (UINT32_C(1) << 3)
#define TT_FAN_CONTROL_CAP_STATUS_TELEMETRY (UINT32_C(1) << 4)
#define TT_FAN_CONTROL_CAP_VERSION_SHIFT    8U
#define TT_FAN_CONTROL_CAP_MAX_LEASE_SHIFT  16U
#define TT_FAN_CONTROL_CAPABILITIES                                                                \
	(TT_FAN_CONTROL_CAP_SAFE_OVERRIDE | TT_FAN_CONTROL_CAP_LEASE |                             \
	 TT_FAN_CONTROL_CAP_THERMAL_FLOOR | TT_FAN_CONTROL_CAP_APPLIED_STATUS |                    \
	 TT_FAN_CONTROL_CAP_STATUS_TELEMETRY |                                                     \
	 (TT_FAN_CONTROL_PROTOCOL_VERSION << TT_FAN_CONTROL_CAP_VERSION_SHIFT) |                   \
	 (TT_FAN_CONTROL_MAX_LEASE_SECONDS << TT_FAN_CONTROL_CAP_MAX_LEASE_SHIFT))

/* CMFW telemetry/response status word. */
#define TT_FAN_STATUS_REQUESTED_SHIFT 0U
#define TT_FAN_STATUS_EFFECTIVE_SHIFT 8U
#define TT_FAN_STATUS_APPLIED_SHIFT   16U
#define TT_FAN_STATUS_PERCENT_MASK    UINT32_C(0xFF)
#define TT_FAN_STATUS_MODE_SHIFT      24U
#define TT_FAN_STATUS_MODE_MASK       (UINT32_C(0x3) << TT_FAN_STATUS_MODE_SHIFT)
#define TT_FAN_STATUS_LEASE_ACTIVE    (UINT32_C(1) << 26)
#define TT_FAN_STATUS_THERMAL_LIMITED (UINT32_C(1) << 27)
#define TT_FAN_STATUS_APPLIED_VALID   (UINT32_C(1) << 28)
#define TT_FAN_STATUS_PWM_FAULT       (UINT32_C(1) << 29)
#define TT_FAN_STATUS_DMC_TIMEOUT     (UINT32_C(1) << 30)
#define TT_FAN_STATUS_SPEED_UNKNOWN   UINT32_C(0xFF)

enum tt_fan_status_mode {
	TT_FAN_STATUS_MODE_AUTO = 0,
	TT_FAN_STATUS_MODE_SAFE_OVERRIDE = 1,
	TT_FAN_STATUS_MODE_LEGACY_FORCED = 2,
};

/* CMFW-to-DMFW safe fan request payload. Speed is the CM-computed effective floor. */
#define TT_FAN_CM2DM_SPEED_SHIFT    0U
#define TT_FAN_CM2DM_SPEED_MASK     UINT32_C(0x7F)
#define TT_FAN_CM2DM_MANUAL         (UINT32_C(1) << 7)
#define TT_FAN_CM2DM_TOKEN_SHIFT    8U
#define TT_FAN_CM2DM_TOKEN_MASK     UINT32_C(0xFF)
#define TT_FAN_CM2DM_LEASE_MS_SHIFT 16U
#define TT_FAN_CM2DM_LEASE_MS_MASK  UINT32_C(0xFFFF)

/* DMFW-to-CMFW applied status payload. */
#define TT_FAN_DMC_STATUS_APPLIED_SHIFT 0U
#define TT_FAN_DMC_STATUS_TOKEN_SHIFT   8U
#define TT_FAN_DMC_STATUS_BYTE_MASK     UINT32_C(0xFF)
#define TT_FAN_DMC_STATUS_PWM_FAULT     (UINT32_C(1) << 16)
#define TT_FAN_DMC_STATUS_APPLIED_VALID (UINT32_C(1) << 17)

#endif /* TENSTORRENT_FAN_CONTROL_H_ */
