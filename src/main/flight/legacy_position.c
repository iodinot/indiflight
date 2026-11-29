/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <math.h>
#include <stddef.h>

#include "platform.h"

#ifdef USE_LEGACY_PID_POSITION
#include "common/maths.h"
#include "flight/legacy_position.h"
#include "pg/pg_ids.h"

#define LEGACY_POSITION_THROTTLE_TRANSITION_US 250000U

PG_REGISTER_WITH_RESET_TEMPLATE(legacyPositionConfig_t, legacyPositionConfig, PG_LEGACY_POSITION, 0);

PG_RESET_TEMPLATE(legacyPositionConfig_t, legacyPositionConfig,
    .hoverThrottle = 0,
);

static legacyPositionSetpoint_t setpoint;
static bool active;
static uint32_t startedUs;

float legacyPositionProtectVerticalThrust(const fp_quaternion_t *attitude,
    float bodySpecificForce, float nedVerticalSpecificForce)
{
    const float cosTilt = 1.f - 2.f * (sq(attitude->x) + sq(attitude->y));
    const float cos45 = 0.70710678f;
    const float cos35 = 0.81915204f;
    if (!(cosTilt > cos45) || !(bodySpecificForce < 0.f) || !(nedVerticalSpecificForce < 0.f)
        || !isfinite(bodySpecificForce) || !isfinite(nedVerticalSpecificForce)) {
        return bodySpecificForce;
    }

    // Retain the commanded thrust vector but cover a shortage in its vertical projection.
    const float existingThrust = -bodySpecificForce;
    const float requiredThrust = -nedVerticalSpecificForce / cosTilt;
    const float correction = constrainf(requiredThrust - existingThrust, 0.f, 0.20f * existingThrust);
    // Fade the protection out at large attitude errors.
    const float authority = constrainf((cosTilt - cos45) / (cos35 - cos45), 0.f, 1.f);
    return -(existingThrust + correction * authority);
}

bool legacyPositionUpdate(const fp_quaternion_t *target, const fp_quaternion_t *current,
    const fp_vector_t *rateFeedforward, bool trackYaw, float thrustSpecificForce,
    float levelGain, float yawGain, const uint16_t rateLimit[3], uint16_t hoverThrottle,
    uint32_t nowUs)
{
    if (!hoverThrottle || hoverThrottle >= 1000 || !isfinite(thrustSpecificForce) || thrustSpecificForce > 0.f) {
        return legacyPositionClear();
    }

    const fp_quaternion_t inverse = { .w = current->w, .x = -current->x, .y = -current->y, .z = -current->z };
    const fp_quaternion_t error = chain_quaternion(&inverse, target);
    if (!isfinite(error.w) || !isfinite(error.x) || !isfinite(error.y) || !isfinite(error.z)) {
        return legacyPositionClear();
    }

    // Twice the vector part of the shortest-arc error is the body angle error for small tilts.
    const float sign = error.w < 0.f ? -2.f : 2.f;
    const float rate[3] = {
        rateFeedforward->V.X + sign * levelGain * error.x,
        rateFeedforward->V.Y + sign * levelGain * error.y,
        rateFeedforward->V.Z + (trackYaw ? sign * yawGain * error.z : 0.f),
    };
    for (int axis = 0; axis < 3; ++axis) {
        if (!isfinite(rate[axis])) {
            return legacyPositionClear();
        }
        const float limit = rateLimit[axis];
        setpoint.rateDps.A[axis] = constrainf(RADIANS_TO_DEGREES(rate[axis]), -limit, limit);
    }

    // Approximate thrust proportional to squared throttle, anchored at the measured hover input.
    setpoint.throttle = constrainf(0.001f * hoverThrottle * sqrtf(-thrustSpecificForce / GRAVITYf), 0.f, 1.f);
    const bool entering = !active;
    if (entering) {
        startedUs = nowUs;
        active = true;
    }
    if (entering || setpoint.throttleBlend < 1.f) {
        setpoint.throttleBlend = MIN(nowUs - startedUs, LEGACY_POSITION_THROTTLE_TRANSITION_US)
            / (float)LEGACY_POSITION_THROTTLE_TRANSITION_US;
    }
    return entering;
}

bool legacyPositionClear(void)
{
    const bool changed = active;
    active = false;
    return changed;
}

const legacyPositionSetpoint_t *legacyPositionGetSetpoint(void)
{
    return active ? &setpoint : NULL;
}
#endif
