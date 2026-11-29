/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/maths.h"
#include "pg/pg.h"

typedef struct legacyPositionConfig_s {
    uint16_t hoverThrottle; // Throttle before pilot limits, per mille. Zero disables Position with Legacy PID.
} legacyPositionConfig_t;

PG_DECLARE(legacyPositionConfig_t, legacyPositionConfig);

typedef struct {
    fp_vector_t rateDps;
    float throttle;
    float throttleBlend;
} legacyPositionSetpoint_t;

float legacyPositionProtectVerticalThrust(const fp_quaternion_t *attitude,
    float bodySpecificForce, float nedVerticalSpecificForce);
bool legacyPositionUpdate(const fp_quaternion_t *target, const fp_quaternion_t *current,
    const fp_vector_t *rateFeedforward, bool trackYaw, float thrustSpecificForce,
    float levelGain, float yawGain, const uint16_t rateLimit[3], uint16_t hoverThrottle,
    uint32_t nowUs);
bool legacyPositionClear(void);
const legacyPositionSetpoint_t *legacyPositionGetSetpoint(void);
