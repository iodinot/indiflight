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
#include "flight/flow_position.h"
#ifdef USE_FLOW_COLD_START
#include "flight/imu.h"
#endif
#include "io/external_pos.h"
#include "pg/motor.h"
#include "sensors/gyro.h"

static policyObservation_t latest;
static bool available;
static bool scheduled;
static timeUs_t scheduledAt;
static uint32_t lastPoseCount;
static policyTimestamp_t poseTime;
static float operatorGoalNed[3];
static uint32_t operatorGoalGeneration, goalRevision;
static bool operatorGoal;


static bool finiteVector(const float *values, unsigned count)
{
    for (unsigned i = 0; i < count; i++) {
        if (!isfinite(values[i])) {
            return false;
        }
    }
    return true;
}

static bool relatchGoal;

void policyObservationRelatchGoal(void)
{
    relatchGoal = true;
}

// One sample is consumed both by onboard inference and the ROS telemetry packet.
typedef struct {
    fp_vector_t position, velocity;
    fp_rotationMatrix_t bodyToWorld;
    flowBootSource_e source;
    uint32_t generation, poseAge, fusionAge;
    bool initialized, aided, coasting;
} selectedEstimate_t;

static selectedEstimate_t selected;

static selectedEstimate_t readEstimate(timeUs_t now)
{
    selectedEstimate_t e = { .source = FLOW_BOOT_MOCAP, .poseAge = POLICY_AGE_UNKNOWN,
        .fusionAge = POLICY_AGE_UNKNOWN };
#ifdef USE_FLOW_COLD_START
    const flowPosition_t *flow = flowPositionGet();
    e.source = flow->source;
    if (e.source == FLOW_BOOT_WAIT) {
        return e;
    }
    if (e.source == FLOW_BOOT_FLOW) {
        e.generation = flow->generation;
        if (flowPositionUsable(now)) {
            e.initialized = true;
            e.position = flow->pos;
            e.velocity = flow->vel;
            e.bodyToWorld = rMat;
            e.fusionAge = e.poseAge = (uint32_t)(now - flow->lastGoodUs);
            if (finiteVector(e.position.A, 3) && finiteVector(e.velocity.A, 3)
                && finiteVector(e.bodyToWorld.m[0], 3) && finiteVector(e.bodyToWorld.m[1], 3)
                && finiteVector(e.bodyToWorld.m[2], 3)) {
                e.aided = flowPositionFresh(now);
                e.coasting = !e.aided;
            }
        }
        return e;
    }
#endif
    e.fusionAge = ekfPolicyFusionAge(now, &e.generation);
    if (externalPoseMspCount != lastPoseCount) {
        lastPoseCount = externalPoseMspCount;
        policyTimestampRecord(&poseTime, externalPoseMspLastRx);
    }
    e.poseAge = policyTimestampAge(&poseTime, now);
#ifdef USE_MICOVIO
    if (e.source == FLOW_BOOT_MICOVIO && extPosState != EXT_POS_NO_SIGNAL)
        e.poseAge = now - externalPoseAcceptedAt();
#endif
    e.initialized = ekf_initialized;
    if (!e.initialized) {
        return e;
    }
#ifdef USE_EKF_BENCH_RECOVERY
    e.coasting = ekfBenchPredicting();
#endif
    const float *x = ekf_get_X();
    if (!finiteVector(x, 9)) {
        e.coasting = false;
        return e;
    }
    e.aided = !e.coasting && extPosState != EXT_POS_NO_SIGNAL &&
        e.poseAge < EXT_POS_TIMEOUT_US && e.fusionAge < EXT_POS_TIMEOUT_US;
    if (e.aided || e.coasting) {
        memcpy(e.position.A, x, sizeof(e.position.A));
        memcpy(e.velocity.A, x + 3, sizeof(e.velocity.A));
        const fp_euler_t euler = { .angles = { .roll = x[6], .pitch = x[7], .yaw = x[8] } };
        rotationMatrix_of_fp_euler(&e.bodyToWorld, &euler);
    }
    return e;
}

static void observeEkf(policyObservation_t *sample, timeUs_t now)
{
    const selectedEstimate_t e = readEstimate(now);
    const bool sameSource = e.source == selected.source;
    selected = e;
    const uint32_t generation = e.generation;
    sample->fusionAge = e.fusionAge;
    sample->poseAge = e.poseAge;
    sample->goalGeneration = latest.goalGeneration;
    if (operatorGoal && (!sameSource || operatorGoalGeneration != generation)) {
        operatorGoal = false;
    }
    sample->goalRevision = goalRevision;
    const bool haveGoal = operatorGoal || (sameSource && !relatchGoal && (latest.flags & POLICY_GOAL_LATCHED) && latest.goalGeneration == generation);
    if (operatorGoal) {
        sample->flags |= POLICY_GOAL_LATCHED | POLICY_GOAL_OPERATOR;
        sample->goalGeneration = generation;
        memcpy(sample->goalNed, operatorGoalNed, sizeof(sample->goalNed));
    } else if (haveGoal) {
        sample->flags |= POLICY_GOAL_LATCHED;
        memcpy(sample->goalNed, latest.goalNed, sizeof(sample->goalNed));
    }
    if (!e.initialized) {
        return;
    }

    sample->flags |= POLICY_EKF_INITIALIZED;
    if (sample->fusionAge == POLICY_AGE_UNKNOWN
        || (available && sample->fusionAge >= (timeUs_t)(now - latest.sampledAt))) {
        sample->flags |= POLICY_EKF_PREDICTING;
    }
    if (e.coasting) {
        sample->flags |= POLICY_EKF_COASTING | POLICY_EKF_PREDICTING;
    }
    if (!e.aided) {
        return;
    }

    sample->flags |= POLICY_EKF_VALID | POLICY_GOAL_LATCHED;
    relatchGoal = false;
    if (!haveGoal) {
        memcpy(sample->goalNed, e.position.A, sizeof(sample->goalNed));
        sample->goalGeneration = generation;
    }
    for (unsigned bodyAxis = 0; bodyAxis < 3; bodyAxis++) {
        for (unsigned worldAxis = 0; worldAxis < 3; worldAxis++) {
            const float projection = e.bodyToWorld.m[worldAxis][bodyAxis];
            sample->values[bodyAxis] += projection * (sample->goalNed[worldAxis] - e.position.A[worldAxis]);
            sample->values[3 + bodyAxis] += projection * e.velocity.A[worldAxis];
        }
        sample->values[6 + bodyAxis] = e.bodyToWorld.m[2][bodyAxis];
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
                const float scale = (200.0f * (2.0f * M_PIf) / (60.0f * 2020.4923623f)) / poleCount;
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

const policyObservation_t *policyObservationLatest(void)
{
    return available ? &latest : NULL;
}

bool policyEstimateWrite(sbuf_t *out)
{
    // Follows the matching observation and shadow in 0x4014.
    if (!available || sbufBytesRemaining(out) < 48) {
        return false;
    }
    sbufWriteU8(out, 1);
    sbufWriteU8(out, selected.source);
    sbufWriteU8(out, selected.aided ? 1 : selected.coasting ? 2 : 0);
    sbufWriteU8(out, 0);
    sbufWriteU32(out, selected.generation);
    for (unsigned i = 0; i < 3; ++i) {
        writeFloat(out, selected.position.A[i]);
    }
    for (unsigned i = 0; i < 3; ++i) {
        writeFloat(out, selected.velocity.A[i]);
    }
    fp_quaternion_t q = {0};
    if (selected.aided || selected.coasting) {
        quaternion_of_rotationMatrix(&q, &selected.bodyToWorld);
    }
    writeFloat(out, q.x);
    writeFloat(out, q.y);
    writeFloat(out, q.z);
    writeFloat(out, q.w);
    return true;
}

bool policyObservationSetGoal(sbuf_t *in, sbuf_t *out)
{
    enum { SET_COORDINATES = 1, CAPTURE_POSITION = 2 };
    const int size = sbufBytesRemaining(in);
    if (size < 2 || sbufBytesRemaining(out) < 18) {
        return false;
    }
    const uint8_t version = sbufReadU8(in);
    const uint8_t mode = sbufReadU8(in);
    const int prefix = version == 2 ? 7 : 2;
    if ((version != 1 && version != 2) ||
        !((mode == SET_COORDINATES && size == prefix + 12) || (mode == CAPTURE_POSITION && size == prefix))) {
        return false;
    }
    const timeUs_t now = micros();
    const selectedEstimate_t current = readEstimate(now);
    const uint32_t generation = current.generation;
    if (!available || !(latest.flags & POLICY_EKF_VALID) || !current.aided ||
        selected.source != current.source || latest.goalGeneration != generation ||
        now - latest.sampledAt >= EXT_POS_TIMEOUT_US) {
        return false;
    }
    if (version == 2) {
        if (sbufReadU8(in) != current.source || sbufReadU32(in) != generation) {
            return false;
        }
    } else if (current.source != FLOW_BOOT_MOCAP) {
        return false; // Legacy coordinate requests use the mocap frame.
    }

    float goal[3];
    if (mode == CAPTURE_POSITION) {
        memcpy(goal, current.position.A, sizeof(goal));
    } else {
        for (unsigned i = 0; i < 3; i++) {
            const uint32_t bits = sbufReadU32(in);
            memcpy(&goal[i], &bits, sizeof(bits));
        }
    }
    for (unsigned i = 0; i < 3; i++) {
        if (!isfinite(goal[i]) || fabsf(goal[i]) > 10000.0f) {
            return false;
        }
    }

    operatorGoal = true;
    operatorGoalGeneration = generation;
    memcpy(operatorGoalNed, goal, sizeof(goal));
    ++goalRevision;

    sbufWriteU8(out, version);
    sbufWriteU8(out, mode);
    sbufWriteU32(out, generation);
    for (unsigned i = 0; i < 3; i++) {
        writeFloat(out, goal[i]);
    }
    return true;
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
