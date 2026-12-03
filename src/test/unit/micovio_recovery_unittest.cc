// SPDX-License-Identifier: GPL-3.0-or-later
#include <array>
#include <cstring>
#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "fc/runtime_config.h"
#include "flight/ekf.h"
#include "flight/flow_position.h"
#include "flight/imu.h"
#include "io/external_pos.h"
#include "io/gps.h"
#include "io/micovio.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "pi-messages.h"
#include "checksum.h"

acc_t acc;
bool realGPSConfigured;
gpsSolutionData_t gpsSol;
pi_FAKE_GPS_t *piMsgFakeGpsRx;
gyro_t gyro;
armingFlag_e armingFlags;
flightModeFlags_e flightModeFlags;
uint8_t stateFlags;
fp_rotationMatrix_t rMat;
fp_vector_t posEstNed, velEstNed;
pi_EXTERNAL_POSE_t *piMsgExternalPoseRx;
pi_msg_rx_state_t piMsgExternalPoseRxState = PI_MSG_RX_STATE_NONE;
pi_POS_SETPOINT_t *piMsgPosSetpointRx;
extern const ekfConfig_t pgResetTemplate_ekfConfig;
}

namespace {
timeUs_t clockUs;
uint64_t moduleUs;
armingDisableFlags_e disableFlags = ARMING_DISABLED_RX_FAILSAFE;

micoEvent_e sendPose(uint8_t counter, int8_t quality, float north, float downVelocity = 0)
{
    std::array<uint8_t,245> frame{};
    frame[0] = 0xfd;
    frame[1] = 233;
    frame[7] = 331 & 255;
    frame[8] = 331 >> 8;
    uint8_t *payload = frame.data() + 10;
    moduleUs += 20000;
    const float w = 1;
    memcpy(payload, &moduleUs, 8);
    memcpy(payload + 8, &north, 4);
    memcpy(payload + 20, &w, 4);
    memcpy(payload + 44, &downVelocity, 4);
    payload[228] = 20;
    payload[229] = 12;
    payload[230] = counter;
    payload[232] = static_cast<uint8_t>(quality);
    uint16_t crc = crc_calculate(frame.data()+1, 242);
    crc_accumulate(91, &crc);
    frame[243] = crc & 255;
    frame[244] = crc >> 8;

    clockUs += 20000;
    micoEvent_e event = MICO_NONE;
    for (auto byte : frame) event = micoVioByte(byte, clockUs);
    if (event == MICO_POSE) {
        const auto *s = micoVioStatus();
        externalPoseMicoReceive(s->pose, clockUs, s->reset);
    } else if (event == MICO_INVALID) {
        externalPoseMicoUnavailable();
    }
    getExternalPos(clockUs);
    updateEkf(clockUs);
    return event;
}

uint32_t generation()
{
    uint32_t value;
    ekfPolicyFusionAge(clockUs, &value);
    return value;
}
}

extern "C" timeUs_t micros(void) { return clockUs; }
extern "C" void sensorsSet(uint32_t) {}
extern "C" armingDisableFlags_e getArmingDisableFlags(void) { return disableFlags; }
extern "C" void imuUpdateAttitude(timeUs_t) {}
extern "C" bool imuHasFlowAttitude(void) { return false; }
extern "C" void setAttitudeWithQuaternion(const fp_quaternion_t *) {}
extern "C" void setPositionState(fp_vector_t pos, fp_vector_t vel) { posEstNed = pos; velEstNed = vel; }
extern "C" const mtf01pStatus_t *mtf01pGetStatus(void) { return nullptr; }
extern "C" uint8_t mtf01pGetFlags(void) { return 0; }

TEST(MicoVioRecovery, RecoversFromDisarmedLossRegardlessOfMode)
{
    clockUs = 1000;
    moduleUs = 8000000;
    acc.dev.acc_1G = 2048;
    acc.accADCf[2] = -2048;
    ekfConfig_System = pgResetTemplate_ekfConfig;
    flowPositionInit(clockUs);
    ASSERT_TRUE(flowPositionPrefer(FLOW_BOOT_MICOVIO));
    ASSERT_EQ(MICO_POSE, sendPose(4, 71, 6));
    ASSERT_TRUE(ekf_initialized);
    const auto initial = generation();

    // Log sequence: invalid quality at ground level, without a good frame before arming.
    for (unsigned i = 0; i < 65; i++) ASSERT_EQ(MICO_INVALID, sendPose(4, -1, 6));
    ASSERT_FALSE(ekf_initialized);
    EXPECT_EQ(initial, generation());
    armingFlags = ARMED;
    flightModeFlags = ANGLE_MODE;
    disableFlags = {};
    // The module also restarts its measurement clock when its counter changes.
    moduleUs = 0;
    for (unsigned i = 0; i < 4; i++) {
        ASSERT_EQ(MICO_POSE, sendPose(5, 72, 0.1f, -0.4f));
        ASSERT_FALSE(ekf_initialized);
    }
    ASSERT_EQ(MICO_INVALID, sendPose(5, -1, 0.1f));
    for (unsigned i = 0; i < 4; i++) {
        ASSERT_EQ(MICO_POSE, sendPose(5, 70, 0.1f, -0.4f));
        ASSERT_FALSE(ekf_initialized);
    }
    ASSERT_EQ(MICO_POSE, sendPose(5, 70, 0.1f, -0.4f));
    ASSERT_TRUE(ekf_initialized);
    EXPECT_EQ(initial+1, generation());
    EXPECT_FLOAT_EQ(0.1f, posEstNed.V.X);
    EXPECT_FLOAT_EQ(-0.4f, velEstNed.V.Z);
    EXPECT_EQ(FLOW_BOOT_MICOVIO, flowPositionGet()->source);

    // An unplanned in-flight change must remain blocked even after many good frames.
    for (unsigned i = 0; i < 75; i++) {
        sendPose(6, 75, 20);
        ASSERT_EQ(EXT_POS_NO_SIGNAL, extPosState);
        ASSERT_EQ(initial+1, generation());
    }
    armingFlags = {};
    for (unsigned i = 0; i < 5; i++) sendPose(6, 75, 20);
    ASSERT_TRUE(ekf_initialized);
    EXPECT_EQ(initial+2, generation());
    EXPECT_FLOAT_EQ(20, posEstNed.V.X);

    // Qualify a new fix on the ground or after rearming, across different mode flags.
    const struct {
        bool rearm;
        flightModeFlags_e mode;
    } cases[] = {
        {false, {}}, {true, {}}, {true, HORIZON_MODE}, {true, PID_MODE},
        {true, POSITION_MODE}, {true, VELOCITY_MODE}, {true, GPS_RESCUE_MODE},
    };
    for (const auto &scenario : cases) {
        SCOPED_TRACE(testing::Message() << "rearm=" << scenario.rearm << " mode=" << scenario.mode);
        armingFlags = {};
        flightModeFlags = {};
        clockUs += 1200000;
        getExternalPos(clockUs);
        updateEkf(clockUs);
        ASSERT_FALSE(ekf_initialized);
        const auto before = generation();
        if (scenario.rearm) armingFlags = ARMED;
        flightModeFlags = scenario.mode;
        for (unsigned i = 0; i < 4; i++) {
            ASSERT_EQ(MICO_POSE, sendPose(6, 70, 22));
            ASSERT_FALSE(ekf_initialized);
        }
        ASSERT_EQ(MICO_POSE, sendPose(6, 70, 22));
        ASSERT_TRUE(ekf_initialized);
        EXPECT_EQ(before + 1, generation());
        EXPECT_FLOAT_EQ(22, posEstNed.V.X);
    }
    EXPECT_EQ(0u, externalPoseMspCount);
}
