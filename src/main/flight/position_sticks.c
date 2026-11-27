// SPDX-License-Identifier: GPL-3.0-or-later
#include <math.h>

#include "position_sticks.h"

#define POSITION_STICK_HORIZONTAL_DEADBAND 0.10f
#define POSITION_STICK_THROTTLE_DEADBAND_US 50.f
#define POSITION_STICK_STOP_TIME_US 150000u

positionStickAction_e positionStickStep(positionStickAxis_t *axis,
    bool commandedMotion, bool nearlyStopped, uint32_t now)
{
    if (commandedMotion) {
        axis->velocityActive = true;
        axis->settling = false;
    } else if (!axis->velocityActive) {
        return POSITION_STICK_HOLD;
    } else if (!nearlyStopped) {
        axis->settling = false;
    } else if (!axis->settling) {
        axis->settling = true;
        axis->slowSinceUs = now;
    } else if (now - axis->slowSinceUs >= POSITION_STICK_STOP_TIME_US) {
        axis->velocityActive = false;
        axis->settling = false;
        return POSITION_STICK_CAPTURE;
    }

    return POSITION_STICK_VELOCITY;
}

void positionStickHorizontalVelocity(float roll, float pitch,
    float cosYaw, float sinYaw, float maxSpeed, float *north, float *east)
{
    const float forward = -pitch;
    const float right = roll;
    const float length = sqrtf(forward * forward + right * right);
    if (length <= POSITION_STICK_HORIZONTAL_DEADBAND) {
        *north = 0.f;
        *east = 0.f;
        return;
    }
    const float deflection = (length - POSITION_STICK_HORIZONTAL_DEADBAND) / (1.f - POSITION_STICK_HORIZONTAL_DEADBAND);
    const float speedScale = maxSpeed * fminf(1.f, deflection) / length;
    *north = (forward * cosYaw - right * sinYaw) * speedScale;
    *east = (forward * sinYaw + right * cosYaw) * speedScale;
}

float positionStickVerticalVelocity(float throttle, float center,
    float pwmMin, float pwmMax, float maxUp, float maxDown)
{
    const float climbStart = center + POSITION_STICK_THROTTLE_DEADBAND_US;
    const float descentStart = center - POSITION_STICK_THROTTLE_DEADBAND_US;
    if (throttle > climbStart && pwmMax > climbStart) {
        return -maxUp * fminf(1.f, (throttle - climbStart) / (pwmMax - climbStart));
    }
    if (throttle < descentStart && pwmMin < descentStart) {
        return maxDown * fminf(1.f, (descentStart - throttle) / (descentStart - pwmMin));
    }
    return 0.f;
}
