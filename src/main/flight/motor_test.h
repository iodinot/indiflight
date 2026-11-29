/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

#include <stdbool.h>
#include "common/time.h"

// A host must renew manual motor output within this interval.
#define MOTOR_TEST_TIMEOUT_US 500000

#ifdef USE_MOTOR_TEST_TIMEOUT
void motorTestRefresh(timeUs_t nowUs);
void motorTestUpdate(timeUs_t nowUs, bool armed);
#endif
