/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <stdbool.h>
#include <stdint.h>
#include "platform.h"

#ifdef USE_MOTOR_TEST_TIMEOUT
#include "flight/motor_test.h"

// Kept independent of motor protocol: mixer reset uses its configured stop value.
void mixerResetDisarmedMotors(void);

static bool testActive;
static timeUs_t lastCommandUs;

void motorTestRefresh(timeUs_t nowUs)
{
    lastCommandUs = nowUs;
    testActive = true;
}

void motorTestUpdate(timeUs_t nowUs, bool armed)
{
    if (testActive && (armed || cmpTimeUs(nowUs, lastCommandUs) >= MOTOR_TEST_TIMEOUT_US)) {
        mixerResetDisarmedMotors();
        testActive = false;
    }
}
#endif
