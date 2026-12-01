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
    POLICY_GOAL_OPERATOR = 1 << 10,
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

typedef struct policyObservation_s {
    uint16_t flags;
    uint8_t motorCount;
    uint32_t sequence;
    timeUs_t sampledAt;
    uint32_t poseAge;
    uint32_t fusionAge;
    uint32_t gyroAge;
    uint32_t goalGeneration;
    uint32_t goalRevision;
    uint32_t rpmAge[POLICY_OBSERVATION_MOTORS];
    float goalNed[3];
    float values[POLICY_OBSERVATION_WIDTH];
} policyObservation_t;

const policyObservation_t *policyObservationLatest(void);
void policyObservationRelatchGoal(void);
void policyObservationUpdate(timeUs_t loopTimeUs);
bool policyObservationWrite(sbuf_t *out);
bool policyEstimateWrite(sbuf_t *out);
bool policyObservationSetGoal(sbuf_t *in, sbuf_t *out);
