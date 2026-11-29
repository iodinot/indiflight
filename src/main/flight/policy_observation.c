// SPDX-License-Identifier: GPL-3.0-or-later
#include <math.h>
#include <string.h>

#include "platform.h"

#include "flight/policy_observation.h"

#include "common/maths.h"
#include "drivers/dshot.h"
#include "drivers/motor.h"
#include "drivers/time.h"
#include "flight/ekf.h"
#include "io/external_pos.h"
#include "pg/motor.h"
#include "sensors/gyro.h"

typedef struct policyObservation_s {
    uint16_t flags;
    uint8_t motorCount;
    uint32_t sequence;
    timeUs_t sampledAt;
    uint32_t poseAge;
    uint32_t fusionAge;
    uint32_t gyroAge;
    uint32_t goalGeneration;
    uint32_t rpmAge[POLICY_OBSERVATION_MOTORS];
    float goalNed[3];
    float values[POLICY_OBSERVATION_WIDTH];
} policyObservation_t;

static policyObservation_t latest;
static bool available;
static bool scheduled;
static timeUs_t scheduledAt;
static uint32_t lastPoseCount;
static policyTimestamp_t poseTime;

static bool finiteVector(const float *values, unsigned count)
{
    for (unsigned i = 0; i < count; i++) {
        if (!isfinite(values[i])) {
            return false;
        }
    }
    return true;
}

static void observeEkf(policyObservation_t *sample, timeUs_t now)
{
    uint32_t generation;
    sample->fusionAge = ekfPolicyFusionAge(now, &generation);
    if (externalPoseMspCount != lastPoseCount) {
        lastPoseCount = externalPoseMspCount;
        policyTimestampRecord(&poseTime, externalPoseMspLastRx);
    }
    sample->poseAge = policyTimestampAge(&poseTime, now);
    sample->goalGeneration = latest.goalGeneration;
    const bool haveGoal = (latest.flags & POLICY_GOAL_LATCHED) && latest.goalGeneration == generation;
    if (haveGoal) {
        sample->flags |= POLICY_GOAL_LATCHED;
        memcpy(sample->goalNed, latest.goalNed, sizeof(sample->goalNed));
    }
    if (!ekf_initialized) {
        return;
    }

    sample->flags |= POLICY_EKF_INITIALIZED;
    if (sample->fusionAge == POLICY_AGE_UNKNOWN
        || (available && sample->fusionAge >= (timeUs_t)(now - latest.sampledAt))) {
        sample->flags |= POLICY_EKF_PREDICTING;
    }
#ifdef USE_EKF_BENCH_RECOVERY
    if (ekfBenchPredicting()) {
        sample->flags |= POLICY_EKF_COASTING;
        return;
    }
#endif
    const float *x = ekf_get_X();
    if (extPosState == EXT_POS_NO_SIGNAL || sample->poseAge >= EXT_POS_TIMEOUT_US
        || sample->fusionAge >= EXT_POS_TIMEOUT_US || !finiteVector(x, 9)) {
        return;
    }

    sample->flags |= POLICY_EKF_VALID | POLICY_GOAL_LATCHED;
    if (!haveGoal) {
        memcpy(sample->goalNed, x, sizeof(sample->goalNed));
        sample->goalGeneration = generation;
    }
    const fp_euler_t euler = { .angles = { .roll = x[6], .pitch = x[7], .yaw = x[8] } };
    fp_rotationMatrix_t bodyToWorld;
    rotationMatrix_of_fp_euler(&bodyToWorld, &euler);
    for (unsigned bodyAxis = 0; bodyAxis < 3; bodyAxis++) {
        for (unsigned worldAxis = 0; worldAxis < 3; worldAxis++) {
            const float projection = bodyToWorld.m[worldAxis][bodyAxis];
            sample->values[bodyAxis] += projection * (sample->goalNed[worldAxis] - x[worldAxis]);
            sample->values[3 + bodyAxis] += projection * x[3 + worldAxis];
        }
        sample->values[6 + bodyAxis] = bodyToWorld.m[2][bodyAxis];
    }
}

void policyObservationUpdate(timeUs_t loopTimeUs)
{
    if (!scheduled) {
        scheduledAt = loopTimeUs - POLICY_OBSERVATION_PERIOD_US;
        scheduled = true;
    }
    const timeUs_t elapsed = loopTimeUs - scheduledAt;
    if (elapsed < POLICY_OBSERVATION_PERIOD_US) {
        return;
    }
    // Keep the nominal phase through jitter and skip missed periods.
    scheduledAt = loopTimeUs - elapsed % POLICY_OBSERVATION_PERIOD_US;

    const timeUs_t now = micros();
    policyObservation_t sample = {
        .sampledAt = now,
        .sequence = latest.sequence + 1,
        .motorCount = motorDeviceCount(),
    };
    observeEkf(&sample, now);
    sample.gyroAge = gyroPolicySampleAge(now);
    if (sample.gyroAge < POLICY_GYRO_MAX_AGE_US && finiteVector(gyro.gyroADCf, 3)) {
        sample.flags |= POLICY_GYRO_VALID;
        for (unsigned i = 0; i < 3; i++) {
            sample.values[9 + i] = DEGREES_TO_RADIANS(gyro.gyroADCf[i]);
        }
    }

    const unsigned poleCount = motorConfig()->motorPoleCount;
    for (unsigned i = 0; i < POLICY_OBSERVATION_MOTORS; i++) {
        sample.rpmAge[i] = POLICY_AGE_UNKNOWN;
#ifdef USE_DSHOT_TELEMETRY
        if (useDshotTelemetry && i < sample.motorCount) {
            uint16_t erpm;
            sample.rpmAge[i] = dshotPolicyErpm(i, now, &erpm);
            if (sample.rpmAge[i] < POLICY_RPM_MAX_AGE_US && poleCount > 0 && !(poleCount & 1)) {
                sample.flags |= POLICY_RPM_VALID_1 << i;
                // Logical motor order M1, M2, M3, M4. Both backends associate pins at init.
                const float scale = (200.0f * (2.0f * M_PIf) / (60.0f * 1989.2923818869797f)) / poleCount;
                sample.values[12 + i] = erpm * scale;
            }
        }
#else
        UNUSED(poleCount);
#endif
    }
    // MSP, gyro, EKF and this sampler are all cooperative tasks. DMA ISRs do not write latest.
    latest = sample;
    available = true;
}

static void writeFloat(sbuf_t *out, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    sbufWriteU32(out, bits);
}

bool policyObservationWrite(sbuf_t *out)
{
    if (!available || sbufBytesRemaining(out) < POLICY_OBSERVATION_WIRE_SIZE) {
        return false;
    }
    sbufWriteU8(out, POLICY_OBSERVATION_VERSION);
    sbufWriteU8(out, latest.motorCount);
    sbufWriteU16(out, latest.flags);
    sbufWriteU32(out, latest.sequence);
    sbufWriteU32(out, (uint32_t)latest.sampledAt);
    sbufWriteU32(out, latest.poseAge);
    sbufWriteU32(out, latest.fusionAge);
    sbufWriteU32(out, latest.gyroAge);
    sbufWriteU32(out, latest.goalGeneration);
    for (unsigned i = 0; i < POLICY_OBSERVATION_MOTORS; i++) {
        sbufWriteU32(out, latest.rpmAge[i]);
    }
    for (unsigned i = 0; i < 3; i++) {
        writeFloat(out, latest.goalNed[i]);
    }
    for (unsigned i = 0; i < POLICY_OBSERVATION_WIDTH; i++) {
        writeFloat(out, latest.values[i]);
    }
    return true;
}
