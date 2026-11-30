// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>

#include "common/streambuf.h"
#include "common/time.h"

typedef enum {
    POLICY_SWITCH_OFF,
    POLICY_SWITCH_SHADOW,
    POLICY_SWITCH_CONTROL,
} policySwitchMode_e;

policySwitchMode_e policySwitchPosition(float aux4, bool highRangeActive);
bool policyTakeoverMotors(timeUs_t now, bool armed, policySwitchMode_e mode, bool permitted,
    float motorLow, float motorHigh, const float previous[4], float output[4]);

bool policyShadowCheck(timeUs_t now, timeDelta_t sinceLastRun);
void policyShadowRun(timeUs_t now);
bool policyShadowWrite(sbuf_t *out);
