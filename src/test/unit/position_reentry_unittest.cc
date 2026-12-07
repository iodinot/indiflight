// SPDX-License-Identifier: GPL-3.0-or-later
#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"
#include "flight/ekf.h"
#include "flight/flow_position.h"
#include "flight/imu.h"
#include "flight/pos_ctl.h"
#include "io/external_pos.h"
#include "pg/rx.h"
#include "rx/rx.h"

armingFlag_e armingFlags;
flightModeFlags_e flightModeFlags;
bool ekf_initialized;
ekfConfig_t ekfConfig_System;
rxConfig_t rxConfig_System;
systemConfig_t systemConfig_System;
timeUs_t extLatestMsgTime;
ext_pos_state_t extPosState;
ext_pos_state_t posSetpointState;
pos_setpoint_ned_t posSpNed;
fp_vector_t posEstNed;
fp_vector_t velEstNed;
fp_rotationMatrix_t rMat = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
}

namespace {
float pitch;
float yaw;
flowPosition_t local;
bool trajectoryActive;
}

extern "C" {
bool rxIsReceivingSignal(void) { return true; }
bool failsafeIsActive(void) { return false; }
bool isLaunchControlActive(void) { return false; }
bool isFlipOverAfterCrashActive(void) { return false; }
float getRcDeflection(int axis) { return axis == PITCH ? pitch : 0.f; }
float getYawWithoutSingularity(void) { return yaw; }
void getAttitudeQuaternion(fp_quaternion_t *q) { *q = {}; q->w = 1.f; }
const flowPosition_t *flowPositionGet(void) { return &local; }
bool flowPositionUsable(uint32_t) { return false; }
bool flowPositionFresh(uint32_t) { return false; }
bool flowPositionHeightFresh(uint32_t) { return false; }
bool isActiveTrajectoryTracker(void) { return trajectoryActive; }
bool isActiveTrajectoryTrackerRecovery(void) { return false; }
void stopTrajectoryTracker(void) { trajectoryActive = false; }
void updateTrajectoryTracker(timeUs_t) {}
}

class PositionReentry : public ::testing::Test {
protected:
    timeUs_t now = 1000000;

    void SetUp() override
    {
        armingFlags = ARMED;
        flightModeFlags = static_cast<flightModeFlags_e>(0);
        posCtlUpdateMode(now);
        ekf_initialized = true;
        ekfConfig_System.use_position_estimate = 1;
        rxConfig_System.midrc = 1500;
        rcData[THROTTLE] = 1500;
        pitch = yaw = 0.f;
        velEstNed = {};
        trajectoryActive = false;
        posRuntime = {};
        posRuntime.horz_p = posRuntime.horz_d = posRuntime.vert_p = posRuntime.vert_d = 2.f;
        posRuntime.horz_max_v = posRuntime.horz_max_a = 3.f;
        posRuntime.vert_max_v_up = posRuntime.vert_max_v_down = 1.f;
        posRuntime.vert_max_a_up = posRuntime.vert_max_a_down = 2.f;
    }

    void sample(float north, float east, float down, timeUs_t advance = 2000)
    {
        now += advance;
        extLatestMsgTime = now;
        extPosState = EXT_POS_STILL_VALID;
        posEstNed.V.X = north;
        posEstNed.V.Y = east;
        posEstNed.V.Z = down;
    }

    void enterPosition()
    {
        flightModeFlags = POSITION_MODE;
        sample(1.f, 2.f, -1.f);
        ASSERT_TRUE(posCtlUpdateMode(now));
        ASSERT_TRUE(posCtlHasLocalHoldCommand());
        ASSERT_FLOAT_EQ(1.f, posSpNed.pos.V.X);
    }
};

TEST_F(PositionReentry, NnHandbackCapturesNewTargetInTheSameIteration)
{
    enterPosition();
    flightModeFlags = static_cast<flightModeFlags_e>(POSITION_MODE | NN_MODE);
    EXPECT_TRUE(posCtlUpdateMode(now));
    EXPECT_FALSE(posCtlHasLocalHoldCommand());
    EXPECT_EQ(EXT_POS_NO_SIGNAL, posSetpointState);
    EXPECT_FALSE(posSpNed.trackPsi);

    // Both edges are observed even without a scheduled position tick between them.
    flightModeFlags = POSITION_MODE;
    trajectoryActive = true;
    yaw = 0.9f;
    sample(4.f, -3.f, -2.f);
    EXPECT_TRUE(posCtlUpdateMode(now));
    EXPECT_TRUE(posCtlHasLocalHoldCommand());
    EXPECT_FALSE(trajectoryActive);
    EXPECT_FLOAT_EQ(4.f, posSpNed.pos.V.X);
    EXPECT_FLOAT_EQ(-3.f, posSpNed.pos.V.Y);
    EXPECT_FLOAT_EQ(-2.f, posSpNed.pos.V.Z);
    EXPECT_FLOAT_EQ(0.9f, posSpNed.psi);
    EXPECT_FLOAT_EQ(0.f, accSpNedFromPos.V.X);
    EXPECT_FLOAT_EQ(0.f, accSpNedFromPos.V.Y);
    EXPECT_FLOAT_EQ(0.f, accSpNedFromPos.V.Z);
}

TEST_F(PositionReentry, AngleHandbackBrakesBeforeLocking)
{
    enterPosition();
    flightModeFlags = ANGLE_MODE;
    ASSERT_TRUE(posCtlUpdateMode(now));

    flightModeFlags = POSITION_MODE;
    velEstNed.V.X = 0.7f;
    velEstNed.V.Z = -0.2f;
    sample(2.f, 2.f, -1.5f);
    ASSERT_TRUE(posCtlUpdateMode(now));
    EXPECT_LT(accSpNedFromPos.V.X, 0.f);
    EXPECT_GT(accSpNedFromPos.V.Z, 0.f);

    sample(2.4f, 2.f, -1.7f);
    updatePosCtl(now);
    EXPECT_FLOAT_EQ(0.f, posSpNed.vel.V.X);
    EXPECT_FLOAT_EQ(0.f, posSpNed.vel.V.Z);

    velEstNed = {};
    sample(2.6f, 2.f, -1.8f);
    updatePosCtl(now);
    sample(2.7f, 2.f, -1.9f, 150000);
    updatePosCtl(now);
    sample(2.8f, 2.f, -2.f);
    updatePosCtl(now);
    EXPECT_FLOAT_EQ(2.7f, posSpNed.pos.V.X);
    EXPECT_FLOAT_EQ(-1.9f, posSpNed.pos.V.Z);
}

TEST_F(PositionReentry, DeflectedSticksCommandVelocityAtHandback)
{
    enterPosition();
    flightModeFlags = static_cast<flightModeFlags_e>(POSITION_MODE | NN_MODE);
    ASSERT_TRUE(posCtlUpdateMode(now));

    flightModeFlags = POSITION_MODE;
    pitch = -1.f;
    rcData[THROTTLE] = 2000;
    sample(2.f, 2.f, -1.5f);
    ASSERT_TRUE(posCtlUpdateMode(now));
    EXPECT_NEAR(3.f, posSpNed.vel.V.X, 1e-5f);
    EXPECT_FLOAT_EQ(-1.f, posSpNed.vel.V.Z);
}

TEST_F(PositionReentry, StaleEstimateCannotReinstateOldHold)
{
    enterPosition();
    flightModeFlags = static_cast<flightModeFlags_e>(POSITION_MODE | NN_MODE);
    ASSERT_TRUE(posCtlUpdateMode(now));
    flightModeFlags = POSITION_MODE;
    now += EXT_POS_TIMEOUT_US;
    ASSERT_TRUE(posCtlUpdateMode(now));
    EXPECT_FALSE(posCtlHasLocalHoldCommand());
    EXPECT_EQ(EXT_POS_NO_SIGNAL, posSetpointState);

    sample(4.f, 3.f, -1.f);
    updatePosCtl(now);
    EXPECT_FALSE(posCtlHasLocalHoldCommand());
    flightModeFlags = ANGLE_MODE;
    ASSERT_TRUE(posCtlUpdateMode(now));
    flightModeFlags = POSITION_MODE;
    ASSERT_TRUE(posCtlUpdateMode(now));
    EXPECT_FLOAT_EQ(4.f, posSpNed.pos.V.X);
}

TEST_F(PositionReentry, ShadowInferenceWithoutMotorTakeoverKeepsExistingTarget)
{
    enterPosition();
    // Shadow inference has no NN_MODE flag and leaves the position loop in control.
    sample(1.2f, 2.f, -1.f);
    EXPECT_FALSE(posCtlUpdateMode(now));
    updatePosCtl(now);
    EXPECT_TRUE(posCtlHasLocalHoldCommand());
    EXPECT_FLOAT_EQ(1.f, posSpNed.pos.V.X);
    EXPECT_LT(posSpNed.vel.V.X, 0.f);
}
