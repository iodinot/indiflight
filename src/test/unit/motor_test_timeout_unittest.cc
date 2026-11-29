/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <cstdint>
#include "gtest/gtest.h"

extern "C" {
#include "flight/motor_test.h"
}

namespace {
unsigned resetCalls;

class MotorTestTimeout : public testing::Test {
protected:
    void SetUp() override
    {
        motorTestRefresh(0);
        motorTestUpdate(0, true);
        resetCalls = 0;
    }
};
}

extern "C" void mixerResetDisarmedMotors(void)
{
    resetCalls++;
}

TEST_F(MotorTestTimeout, ExpiresAtBoundaryAndOnlyResetsOnce)
{
    motorTestRefresh(100);
    motorTestUpdate(100 + MOTOR_TEST_TIMEOUT_US - 1, false);
    EXPECT_EQ(0u, resetCalls);
    motorTestUpdate(100 + MOTOR_TEST_TIMEOUT_US, false);
    EXPECT_EQ(1u, resetCalls);
    motorTestUpdate(100 + MOTOR_TEST_TIMEOUT_US + 100, false);
    EXPECT_EQ(1u, resetCalls);
}

TEST_F(MotorTestTimeout, HostRefreshExtendsDeadline)
{
    motorTestRefresh(100);
    motorTestRefresh(400000);
    motorTestUpdate(500100, false);
    EXPECT_EQ(0u, resetCalls);
    motorTestUpdate(400000 + MOTOR_TEST_TIMEOUT_US, false);
    EXPECT_EQ(1u, resetCalls);
}

TEST_F(MotorTestTimeout, HandlesClockRollover)
{
    const timeUs_t start = TIMEUS_MAX - 100000;
    motorTestRefresh(start);
    motorTestUpdate(start + MOTOR_TEST_TIMEOUT_US - 1, false);
    EXPECT_EQ(0u, resetCalls);
    motorTestUpdate(start + MOTOR_TEST_TIMEOUT_US, false);
    EXPECT_EQ(1u, resetCalls);
}

TEST_F(MotorTestTimeout, DoesNotResetOutputsWithoutManualTest)
{
    motorTestUpdate(1000000, false);
    motorTestUpdate(2000000, true);
    EXPECT_EQ(0u, resetCalls);
}

TEST_F(MotorTestTimeout, ArmingCancelsManualOverride)
{
    motorTestRefresh(200);
    motorTestUpdate(201, true);
    EXPECT_EQ(1u, resetCalls);
    motorTestUpdate(202, true);
    EXPECT_EQ(1u, resetCalls);
}
