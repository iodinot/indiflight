// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdbool.h>

typedef enum {
    POSITION_HOLD_IDLE,
    POSITION_HOLD_ACTIVE,
    POSITION_HOLD_BLOCKED,
    POSITION_HOLD_HEIGHT_ONLY,
} positionHoldState_e;

typedef enum {
    POSITION_HOLD_NONE,
    POSITION_HOLD_CAPTURE,
    POSITION_HOLD_KEEP,
    POSITION_HOLD_FALLBACK,
    POSITION_HOLD_KEEP_HEIGHT,
} positionHoldAction_e;

// A failed engagement or a lost fix is latched until the mode switch is released.
static inline positionHoldAction_e positionHoldStep(positionHoldState_e *state, bool selected,
    bool armed, bool canCapture, bool haveFix, bool haveHeight)
{
    if (!selected) {
        *state = POSITION_HOLD_IDLE;
        return POSITION_HOLD_NONE;
    }
    if (!armed) {
        *state = POSITION_HOLD_BLOCKED;
        return POSITION_HOLD_NONE;
    }
    if (*state == POSITION_HOLD_IDLE && canCapture) {
        *state = POSITION_HOLD_ACTIVE;
        return POSITION_HOLD_CAPTURE;
    }
    if (*state == POSITION_HOLD_ACTIVE && haveFix) {
        return POSITION_HOLD_KEEP;
    }
    // A recovered XY estimate may have a different origin. Re-enter the mode to capture it.
    if ((*state == POSITION_HOLD_ACTIVE || *state == POSITION_HOLD_HEIGHT_ONLY) && haveHeight) {
        *state = POSITION_HOLD_HEIGHT_ONLY;
        return POSITION_HOLD_KEEP_HEIGHT;
    }
    *state = POSITION_HOLD_BLOCKED;
    return POSITION_HOLD_FALLBACK;
}
