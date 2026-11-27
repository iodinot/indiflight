// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define POSITION_STICK_STOP_SPEED_MPS 0.10f

typedef struct positionStickAxis_s {
    bool velocityActive;
    bool settling;
    uint32_t slowSinceUs;
} positionStickAxis_t;

typedef enum {
    POSITION_STICK_HOLD,
    POSITION_STICK_VELOCITY,
    POSITION_STICK_CAPTURE,
} positionStickAction_e;

positionStickAction_e positionStickStep(positionStickAxis_t *axis,
    bool commandedMotion, bool nearlyStopped, uint32_t now);
void positionStickHorizontalVelocity(float roll, float pitch,
    float cosYaw, float sinYaw, float maxSpeed, float *north, float *east);
float positionStickVerticalVelocity(float throttle, float center,
    float pwmMin, float pwmMax, float maxUp, float maxDown);
