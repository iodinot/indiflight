// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>

#include "common/streambuf.h"
#include "common/time.h"

bool policyTakeoverMotors(timeUs_t now, bool armed, bool selected, bool permitted,
    float motorLow, float motorHigh, const float previous[4], float output[4]);

bool policyShadowCheck(timeUs_t now, timeDelta_t sinceLastRun);
void policyShadowRun(timeUs_t now);
bool policyShadowWrite(sbuf_t *out);
