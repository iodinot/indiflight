/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <cmath>
#include <cstdint>

extern "C" {
#include "platform.h"
#include "common/maths.h"
#include "fc/runtime_config.h"
#include "flight/ekf.h"
#include "flight/imu.h"
#include "io/external_pos.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"

gyro_t gyro;
armingFlag_e armingFlags;
acc_t acc;
ext_pos_ned_t extPosNed;
ext_pos_state_t extPosState;
timeUs_t extLatestMsgTime;
extern bool ekf_initialized;
extern const ekfConfig_t pgResetTemplate_ekfConfig;
}

#include "gtest/gtest.h"

namespace {
unsigned fallbackCalls, attitudeCalls, positionCalls;
armingDisableFlags_e disableFlags;
fp_quaternion_t outputAttitude;
fp_vector_t outputPosition, outputVelocity;

class ExternalPoseEkf : public testing::Test {
protected:
    void SetUp() override
    {
        armingFlags = {};
        disableFlags = {};
        extPosState = EXT_POS_NO_SIGNAL;
        updateEkf(0);
        ekfConfig_System = pgResetTemplate_ekfConfig;
        gyro = {};
        acc = {};
        acc.dev.acc_1G = 2048;
        // A level, stationary FRD IMU measures negative gravity along D.
        acc.accADCf[2] = -2048;
        extPosNed = {};
        extLatestMsgTime = 0;
        fallbackCalls = attitudeCalls = positionCalls = 0;
        outputAttitude = {};
        outputPosition = outputVelocity = {};
    }

    void start(timeUs_t now = 1000000)
    {
        extLatestMsgTime = now;
        extPosState = EXT_POS_NEW_MESSAGE;
        updateEkf(now);
    }

    void expectFiniteStateAndCovariance()
    {
        for (int i = 0; i < N_STATES; ++i) {
            EXPECT_TRUE(std::isfinite(ekf_get_X()[i])) << "state " << i;
            EXPECT_GE(ekf_P_index(i, i), 0.0f) << "variance " << i;
        }
        for (int i = 0; i < N_STATES * (N_STATES + 1) / 2; ++i) {
            EXPECT_TRUE(std::isfinite(ekf_get_P()[i])) << "covariance " << i;
        }
    }
};
}

extern "C" armingDisableFlags_e getArmingDisableFlags(void) { return disableFlags; }

extern "C" void imuUpdateAttitude(timeUs_t)
{
    ++fallbackCalls;
}

extern "C" void setAttitudeWithQuaternion(const fp_quaternion_t *q)
{
    ++attitudeCalls;
    outputAttitude = *q;
}

extern "C" void setPositionState(fp_vector_t position, fp_vector_t velocity)
{
    ++positionCalls;
    outputPosition = position;
    outputVelocity = velocity;
}

TEST_F(ExternalPoseEkf, NoExternalSignalKeepsFallbackWithoutPublishingEkf)
{
    updateEkf(1000000);
    EXPECT_FALSE(ekf_initialized);
    EXPECT_EQ(1u, fallbackCalls);
    EXPECT_EQ(0u, attitudeCalls);
    EXPECT_EQ(0u, positionCalls);
}

TEST_F(ExternalPoseEkf, InitializesAndPublishesConfiguredExternalPose)
{
    extPosNed.pos.V.X = 2.0f;
    extPosNed.pos.V.Y = -3.0f;
    extPosNed.pos.V.Z = -1.0f;
    extPosNed.att.angles.yaw = M_PIf / 2;
    start();
    ASSERT_TRUE(ekf_initialized);
    EXPECT_EQ(1u, fallbackCalls);
    EXPECT_EQ(1u, attitudeCalls);
    EXPECT_EQ(1u, positionCalls);
    EXPECT_FLOAT_EQ(2.0f, outputPosition.V.X);
    EXPECT_FLOAT_EQ(-3.0f, outputPosition.V.Y);
    EXPECT_FLOAT_EQ(-1.0f, outputPosition.V.Z);
    EXPECT_NEAR(std::sqrt(0.5f), outputAttitude.w, 1e-6f);
    EXPECT_NEAR(std::sqrt(0.5f), outputAttitude.z, 1e-6f);
}

TEST_F(ExternalPoseEkf, StationaryImuAnd50HzPoseRemainStableForTenSeconds)
{
    extPosNed.pos.V.Z = -2.0f;
    start();
    for (unsigned i = 1; i <= 5000; ++i) {
        const timeUs_t now = 1000000 + i * 2000;
        if (i % 10 == 0) {
            extLatestMsgTime = now;
        }
        updateEkf(now);
    }
    expectFiniteStateAndCovariance();
    EXPECT_NEAR(0.0f, outputPosition.V.X, 1e-3f);
    EXPECT_NEAR(0.0f, outputPosition.V.Y, 1e-3f);
    EXPECT_NEAR(-2.0f, outputPosition.V.Z, 1e-3f);
    for (unsigned i = 0; i < 3; ++i) {
        EXPECT_NEAR(0.0f, outputVelocity.A[i], 1e-3f);
    }
}

TEST_F(ExternalPoseEkf, ConsumesEachNewMeasurementOnlyOnce)
{
    start();
    extPosNed.pos.V.X = 1.0f;
    updateEkf(1002000);
    EXPECT_FLOAT_EQ(0.0f, outputPosition.V.X);
    // Initial covariance must not shrink by reusing the initialization pose.
    EXPECT_GT(ekf_P_index(0, 0), 0.99f);
    extLatestMsgTime = 1020000;
    updateEkf(1020000);
    EXPECT_GT(outputPosition.V.X, 0.95f);
    EXPECT_LT(ekf_P_index(0, 0), 0.01f);
    expectFiniteStateAndCovariance();
}

TEST_F(ExternalPoseEkf, ReacquiresAfterDropoutAndMeasurementClockRestart)
{
    start(2000000000);
    extLatestMsgTime += 20000;
    updateEkf(2000020000);
    extPosState = EXT_POS_NO_SIGNAL;
    updateEkf(2000400000);
    EXPECT_FALSE(ekf_initialized);
    const unsigned publishedBeforeRestart = positionCalls;
    updateEkf(2000402000);
    EXPECT_EQ(publishedBeforeRestart, positionCalls);

    extPosNed.pos.V.X = 3.0f;
    extLatestMsgTime = 100000;
    extPosState = EXT_POS_NEW_MESSAGE;
    updateEkf(2000500000);
    EXPECT_FLOAT_EQ(3.0f, outputPosition.V.X);
    extLatestMsgTime += 20000;
    extPosNed.pos.V.X = 4.0f;
    updateEkf(2000520000);
    EXPECT_GT(outputPosition.V.X, 3.95f);
    expectFiniteStateAndCovariance();
}

TEST_F(ExternalPoseEkf, HandlesPredictionAndMeasurementClockRollover)
{
    const timeUs_t now = TIMEUS_MAX - 1000;
    start(now);
    extLatestMsgTime = now + 2000;
    extPosNed.pos.V.X = 1.0f;
    updateEkf(now + 2000);
    EXPECT_GT(outputPosition.V.X, 0.95f);
    expectFiniteStateAndCovariance();
}

TEST_F(ExternalPoseEkf, YawCrossingPiDoesNotCauseFullTurnInnovation)
{
    extPosNed.att.angles.yaw = DEGREES_TO_RADIANS(179.0f);
    start();
    extLatestMsgTime += 20000;
    extPosNed.att.angles.yaw = DEGREES_TO_RADIANS(-179.0f);
    updateEkf(1020000);
    EXPECT_NEAR(DEGREES_TO_RADIANS(181.0f), ekf_get_X()[8], 1e-3f);
    expectFiniteStateAndCovariance();
}

TEST_F(ExternalPoseEkf, OutputSwitchesKeepFallbackAvailable)
{
    ekfConfigMutable()->use_attitude_estimate = 0;
    ekfConfigMutable()->use_position_estimate = 0;
    start();
    ASSERT_TRUE(ekf_initialized);
    EXPECT_EQ(1u, fallbackCalls);
    EXPECT_EQ(0u, attitudeCalls);
    EXPECT_EQ(0u, positionCalls);
}

TEST_F(ExternalPoseEkf, BenchPredictsAndRecoversOnlyOnFiveCompatibleSamplesThenLatchesOnPersistentShift)
{
    disableFlags = ARMING_DISABLED_RX_FAILSAFE;
    timeUs_t now = 1000000;
    start(now);
    auto step = [&](unsigned ticks, bool visual, float p = 0.0f) {
        for (unsigned i = 0; i < ticks; i++) {
            now += 2000;
            extPosState = EXT_POS_NO_SIGNAL;
            if (visual && i + 1 == ticks) {
                extPosNed.pos.V.X = p;
                extLatestMsgTime = now;
                extPosState = EXT_POS_NEW_MESSAGE;
            }
            updateEkf(now);
        }
    };
    for (unsigned i = 0; i < 180; i++) {
        // Retain the normal receiver state between 50 Hz observations.
        for (unsigned j = 0; j < 10; j++) {
            now += 2000;
            extPosState = j ? EXT_POS_STILL_VALID : EXT_POS_NEW_MESSAGE;
            if (!j) extLatestMsgTime = now;
            updateEkf(now);
        }
    }
    ASSERT_TRUE(ekf_initialized);
    ASSERT_FALSE(ekfBenchPredicting());
    const unsigned published = positionCalls;
    acc.accADCf[0] = 200;
    step(210, false);
    ASSERT_TRUE(ekf_initialized);
    EXPECT_TRUE(ekfBenchPredicting());
    EXPECT_TRUE(ekfBenchWithholdsVision());
    EXPECT_GT(ekf_get_X()[0], 0.05f);
    EXPECT_EQ(published, positionCalls);
    acc.accADCf[0] = 0;
    step(17, true, 1.61f);
    EXPECT_TRUE(ekfBenchPredicting());
    EXPECT_LT(ekf_get_X()[0], 0.15f);
    for (unsigned i = 0; i < 4; i++) {
        step(17, true, ekf_get_X()[0]);
        EXPECT_TRUE(ekfBenchPredicting());
    }
    step(17, true, ekf_get_X()[0]);
    EXPECT_FALSE(ekfBenchPredicting());
    EXPECT_FALSE(ekfBenchWithholdsVision());
    EXPECT_EQ(published + 1, positionCalls);
    const float frozen = outputPosition.V.X;
    for (unsigned i = 0; i < 40; i++) step(17, true, 1.61f);
    EXPECT_FALSE(ekf_initialized);
    step(17, true);
    EXPECT_FALSE(ekf_initialized);
    EXPECT_TRUE(ekfBenchWithholdsVision());
    EXPECT_TRUE(ekfBenchRequestFixtureRecovery(now));
    step(17, true, 1.61f);
    EXPECT_FALSE(ekf_initialized);
    step(17, true, frozen);
    EXPECT_FALSE(ekf_initialized);
    EXPECT_TRUE(ekfBenchRequestFixtureRecovery(now));
    for (unsigned i = 0; i < 4; i++) {
        step(17, true, frozen);
        EXPECT_FALSE(ekf_initialized);
    }
    step(17, true, frozen);
    EXPECT_TRUE(ekf_initialized);
    EXPECT_FALSE(ekfBenchWithholdsVision());
    EXPECT_NEAR(frozen, outputPosition.V.X, 1e-6f);
    expectFiniteStateAndCovariance();
}
