// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/streambuf.h"
#include "common/time.h"

#define POLICY_OBSERVATION_VERSION 1
#define POLICY_OBSERVATION_WIRE_SIZE 120
#define POLICY_OBSERVATION_WIDTH 16
#define POLICY_OBSERVATION_MOTORS 4
#define POLICY_OBSERVATION_PERIOD_US 10000U
#define POLICY_GYRO_MAX_AGE_US 10000U
#define POLICY_RPM_MAX_AGE_US 50000U
#define POLICY_AGE_UNKNOWN UINT32_MAX

enum {
    POLICY_EKF_INITIALIZED = 1 << 0,
    POLICY_EKF_VALID = 1 << 1,
    POLICY_EKF_PREDICTING = 1 << 2,
    POLICY_GYRO_VALID = 1 << 3,
    POLICY_GOAL_LATCHED = 1 << 4,
    POLICY_RPM_VALID_1 = 1 << 5,
    POLICY_EKF_COASTING = 1 << 9,
};

typedef struct policyTimestamp_s {
    timeUs_t time;
    bool seen;
} policyTimestamp_t;

static inline void policyTimestampRecord(policyTimestamp_t *stamp, timeUs_t now)
{
    stamp->time = now;
    stamp->seen = true;
}

static inline uint32_t policyTimestampAge(policyTimestamp_t *stamp, timeUs_t now)
{
    const timeUs_t age = now - stamp->time;
    // Retire old samples permanently before a full timer wrap can make them look fresh.
    if (age > INT32_MAX) {
        stamp->seen = false;
    }
    return stamp->seen ? (uint32_t)age : POLICY_AGE_UNKNOWN;
}

void policyObservationUpdate(timeUs_t loopTimeUs);
bool policyObservationWrite(sbuf_t *out);
