// SPDX-License-Identifier: GPL-3.0-or-later
#include <cmath>
#include <cstring>

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "common/maths.h"
#include "drivers/dshot.h"
#include "flight/ekf.h"
#include "flight/flow_position.h"
#include "flight/policy_observation.h"
#include "io/external_pos.h"
#include "pg/motor.h"
#include "sensors/gyro.h"

static flowPosition_t local;
static bool usable, fresh;
fp_rotationMatrix_t rMat;
const flowPosition_t *flowPositionGet(void) { return &local; }
bool flowPositionUsable(uint32_t) { return usable; }
bool flowPositionFresh(uint32_t) { return fresh; }
uint8_t atomic_BASEPRI;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
gyro_t gyro;
motorConfig_t motorConfig_System;
bool ekf_initialized;
bool useDshotTelemetry = true;
uint32_t externalPoseMspCount;
timeUs_t externalPoseMspLastRx;
ext_pos_state_t extPosState;
}

#include "gtest/gtest.h"

namespace {
timeUs_t nowUs;
timeUs_t fusionAtUs;
uint32_t generation;
uint32_t gyroAge = POLICY_AGE_UNKNOWN;
float state[N_STATES] = {};

float readFloat(sbuf_t *sbuf)
{
    uint32_t bits = sbufReadU32(sbuf);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

struct Observation {
    uint16_t flags;
    uint32_t seq, sampledAt, poseAge, fusionAge, gyroAge, generation;
    uint32_t rpmAge[4];
    float goal[3], values[16];
};

Observation readObservation()
{
    uint8_t wire[120] = {};
    sbuf_t buffer = {wire, wire + sizeof(wire)};
    EXPECT_TRUE(policyObservationWrite(&buffer));
    EXPECT_EQ(buffer.ptr, wire + sizeof(wire));
    sbufSwitchToReader(&buffer, wire);
    EXPECT_EQ(sbufReadU8(&buffer), 1);
    EXPECT_EQ(sbufReadU8(&buffer), 4);
    Observation obs = {};
    obs.flags = sbufReadU16(&buffer);
    obs.seq = sbufReadU32(&buffer);
    obs.sampledAt = sbufReadU32(&buffer);
    obs.poseAge = sbufReadU32(&buffer);
    obs.fusionAge = sbufReadU32(&buffer);
    obs.gyroAge = sbufReadU32(&buffer);
    obs.generation = sbufReadU32(&buffer);
    for (auto &age : obs.rpmAge) {
        age = sbufReadU32(&buffer);
    }
    for (auto &goal : obs.goal) {
        goal = readFloat(&buffer);
    }
    for (auto &value : obs.values) {
        value = readFloat(&buffer);
    }
    return obs;
}

void receivePose()
{
    externalPoseMspCount++;
    externalPoseMspLastRx = nowUs;
    extPosState = EXT_POS_NEW_MESSAGE;
}

void advance(timeUs_t us)
{
    nowUs += us;
    policyObservationUpdate(nowUs);
}
}

extern "C" timeUs_t micros(void) { return nowUs; }
extern "C" unsigned motorDeviceCount(void) { return 4; }
extern "C" bool featureIsEnabled(uint32_t) { return false; }
extern "C" float getDigitalIdleOffset(const motorConfig_t *) { return 0.f; }
extern "C" float *ekf_get_X(void) { return state; }
extern "C" uint32_t gyroPolicySampleAge(timeUs_t) { return gyroAge; }
extern "C" uint32_t ekfPolicyFusionAge(timeUs_t now, uint32_t *id)
{
    *id = generation;
    return now - fusionAtUs;
}

TEST(PolicyObservation, TimestampDoesNotBecomeFreshAfterWrap)
{
    policyTimestamp_t stamp = {};
    EXPECT_EQ(policyTimestampAge(&stamp, 0), POLICY_AGE_UNKNOWN);
    policyTimestampRecord(&stamp, UINT32_MAX - 4);
    EXPECT_EQ(policyTimestampAge(&stamp, 5), 10u);
    EXPECT_EQ(policyTimestampAge(&stamp, INT32_MAX), POLICY_AGE_UNKNOWN);
    EXPECT_EQ(policyTimestampAge(&stamp, 5), POLICY_AGE_UNKNOWN);
    policyTimestampRecord(&stamp, 0);
    EXPECT_EQ(policyTimestampAge(&stamp, 0), 0u);
}

TEST(PolicyObservation, SerializesAlignedSnapshotsAcrossDataLossAndWrap)
{
    local.source = FLOW_BOOT_MOCAP;
    nowUs = UINT32_MAX - 5000;
    ekf_initialized = true;
    generation = 1;
    receivePose();
    fusionAtUs = nowUs;
    state[0] = 2;
    gyroAge = 1000;
    gyro.gyroADCf[0] = 90;
    gyro.gyroADCf[1] = -45;
    gyro.gyroADCf[2] = 180;
    motorConfig_System.motorPoleCount = 14;
    dshotTelemetryState.motorState[0].telemetryTypes = DSHOT_NORMAL_TELEMETRY_MASK;
    dshotPolicyRecordErpm(0, 0x0258, nowUs); // 88 * 2 us period, 3409 eRPM units.
    dshotPolicyRecordErpm(1, 0x0fff, nowUs); // Valid stopped ESC.

    policyObservationUpdate(nowUs);
    const Observation first = readObservation();
    const auto firstSeq = first.seq;
    EXPECT_EQ(first.sampledAt, nowUs);
    EXPECT_EQ(first.generation, 1u);
    EXPECT_EQ(first.flags, POLICY_EKF_INITIALIZED | POLICY_EKF_VALID | POLICY_GYRO_VALID | POLICY_GOAL_LATCHED
        | POLICY_RPM_VALID_1 | (POLICY_RPM_VALID_1 << 1));
    EXPECT_EQ(first.poseAge, 0u);
    EXPECT_EQ(first.fusionAge, 0u);
    EXPECT_EQ(first.gyroAge, 1000u);
    EXPECT_EQ(first.rpmAge[1], 0u);
    EXPECT_EQ(first.rpmAge[2], POLICY_AGE_UNKNOWN);
    EXPECT_FLOAT_EQ(first.goal[0], 2.0f);
    EXPECT_FLOAT_EQ(first.values[0], 0.0f);
    EXPECT_NEAR(first.values[8], 1.0f, 3e-6f);
    EXPECT_NEAR(first.values[9], M_PIf / 2, 1e-6);
    EXPECT_NEAR(first.values[10], -M_PIf / 4, 1e-6);
    EXPECT_NEAR(first.values[11], M_PIf, 1e-6);
    EXPECT_NEAR(first.values[12], 3409.0 * 100.0 * 2.0 * M_PIf / (60 * 7 * 2020.4923623), 1e-6);
    EXPECT_FLOAT_EQ(first.values[13], 0.0f);

    advance(2000);
    EXPECT_EQ(readObservation().seq, firstSeq);
    dshotTelemetryState.motorState[0].telemetryTypes |= (1 << DSHOT_TELEMETRY_TYPE_TEMPERATURE);
    dshotPolicyRecordErpm(0, 0x0237, nowUs); // EDT temperature leaves the eRPM stamp alone.
    dshotPolicyRecordErpm(0, DSHOT_TELEMETRY_INVALID, nowUs);
    dshotPolicyRecordErpm(0, DSHOT_TELEMETRY_NOEDGE, nowUs);
    state[0] = 1;
    state[3] = 2;
    state[8] = M_PIf / 2;
    advance(8000);

    const Observation yaw = readObservation();
    EXPECT_EQ(yaw.seq, firstSeq + 1u);
    EXPECT_EQ(yaw.sampledAt, 4999u);
    EXPECT_EQ(yaw.flags & POLICY_EKF_PREDICTING, POLICY_EKF_PREDICTING);
    EXPECT_EQ(yaw.poseAge, 10000u);
    EXPECT_EQ(yaw.fusionAge, 10000u);
    EXPECT_EQ(yaw.rpmAge[0], 10000u);
    EXPECT_NEAR(yaw.values[0], 0.0, 1e-5);
    EXPECT_NEAR(yaw.values[1], -1.0, 1e-5);
    EXPECT_NEAR(yaw.values[4], -2.0, 1e-5);
    EXPECT_NEAR(yaw.values[8], 1.0, 1e-5);

    advance(40000);
    const Observation staleRpm = readObservation();
    EXPECT_EQ(staleRpm.flags & POLICY_RPM_VALID_1, 0);
    EXPECT_EQ(staleRpm.rpmAge[0], 50000u);
    EXPECT_FLOAT_EQ(staleRpm.values[12], 0.0f);

    // Fresh pose received but not fused. No usable estimator observation.
    nowUs += EXT_POS_TIMEOUT_US;
    receivePose();
    policyObservationUpdate(nowUs);
    const Observation rejected = readObservation();
    EXPECT_EQ(rejected.poseAge, 0u);
    EXPECT_GT(rejected.fusionAge, EXT_POS_TIMEOUT_US);
    EXPECT_EQ(rejected.flags & POLICY_EKF_VALID, 0);

    ekf_initialized = false;
    extPosState = EXT_POS_NO_SIGNAL;
    gyroAge = 10000;
    advance(10000);
    const Observation lost = readObservation();
    EXPECT_EQ(lost.flags & (POLICY_EKF_INITIALIZED | POLICY_EKF_VALID | POLICY_GYRO_VALID), 0);
    EXPECT_EQ(lost.flags & POLICY_GOAL_LATCHED, POLICY_GOAL_LATCHED);

    nowUs += 10000;
    generation++;
    state[0] = 4;
    state[6] = M_PIf / 2;
    state[8] = 0;
    receivePose();
    fusionAtUs = nowUs;
    ekf_initialized = true;
    policyObservationUpdate(nowUs);
    const Observation reacquired = readObservation();
    EXPECT_NE(reacquired.flags & POLICY_EKF_VALID, 0);
    EXPECT_EQ(reacquired.generation, 2u);
    EXPECT_FLOAT_EQ(reacquired.goal[0], 4.0f);
    EXPECT_NEAR(reacquired.values[7], 1.0f, 1e-5);
    EXPECT_NEAR(reacquired.values[8], 0.0f, 1e-5);
}

TEST(PolicyObservation, SelectedFlowSuppliesPoseVelocityAttitudeAndScopedGoals)
{
    local = {};
    local.source = FLOW_BOOT_FLOW;
    local.generation = 9;
    local.pos.V.X = 4;
    local.vel.V.Y = 2;
    rMat = {};
    rMat.m[0][1] = -1;
    rMat.m[1][0] = rMat.m[2][2] = 1;
    extPosState = EXT_POS_NO_SIGNAL;
    ekf_initialized = false;
    usable = fresh = true;
    nowUs += 100000;
    local.lastGoodUs = nowUs;
    policyObservationUpdate(nowUs);
    const Observation o = readObservation();
    EXPECT_TRUE(o.flags & POLICY_EKF_VALID);
    EXPECT_EQ(o.generation, 9u);
    EXPECT_FLOAT_EQ(o.goal[0], 4);
    EXPECT_FLOAT_EQ(o.values[3], 2);
    EXPECT_FLOAT_EQ(o.values[8], 1);
    uint8_t wire[48], ack[18];
    sbuf_t buf = {wire, wire + sizeof(wire)};
    ASSERT_TRUE(policyEstimateWrite(&buf));
    EXPECT_EQ(buf.ptr - wire, 48);
    EXPECT_EQ(wire[1], FLOW_BOOT_FLOW);
    EXPECT_EQ(wire[2], 1);
    sbufSwitchToReader(&buf, wire);
    buf.ptr += 8;
    EXPECT_FLOAT_EQ(readFloat(&buf), 4.f);
    buf.ptr += 28;
    EXPECT_NEAR(readFloat(&buf), sqrtf(.5f), 1e-5);
    EXPECT_NEAR(readFloat(&buf), sqrtf(.5f), 1e-5);
    auto capture = [&](uint8_t source, uint8_t epoch) {
        uint8_t data[] = {2, 2, source, epoch, 0, 0, 0};
        sbuf_t in = {data, data + sizeof(data)}, out = {ack, ack + sizeof(ack)};
        return policyObservationSetGoal(&in, &out);
    };
    EXPECT_FALSE(capture(FLOW_BOOT_MOCAP, 9));
    EXPECT_FALSE(capture(FLOW_BOOT_FLOW, 8));
    EXPECT_TRUE(capture(FLOW_BOOT_FLOW, 9));
    fresh = false;
    advance(10000);
    EXPECT_TRUE(readObservation().flags & POLICY_EKF_COASTING);
    EXPECT_FALSE(readObservation().flags & POLICY_EKF_VALID);
    EXPECT_FALSE(capture(FLOW_BOOT_FLOW, 9));
    usable = false;
    advance(10000);
    EXPECT_FALSE(readObservation().flags & POLICY_EKF_INITIALIZED);
    usable = fresh = true;
    local.generation++;
    local.pos.V.X = 7;
    advance(10000);
    const auto reacquired = readObservation();
    EXPECT_FALSE(reacquired.flags & POLICY_GOAL_OPERATOR);
    EXPECT_FLOAT_EQ(reacquired.goal[0], 7);
}
