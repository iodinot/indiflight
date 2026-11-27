// SPDX-License-Identifier: GPL-3.0-or-later
#include <cmath>

#include "gtest/gtest.h"

extern "C" {
#include "flight/position_sticks.h"
}

TEST(PositionSticks, HorizontalVelocityFollowsHeading)
{
    float north, east;
    positionStickHorizontalVelocity(0.f, -0.55f, 1.f, 0.f, 2.f, &north, &east);
    EXPECT_FLOAT_EQ(1.f, north);
    EXPECT_FLOAT_EQ(0.f, east);

    positionStickHorizontalVelocity(0.55f, 0.f, 1.f, 0.f, 2.f, &north, &east);
    EXPECT_FLOAT_EQ(0.f, north);
    EXPECT_FLOAT_EQ(1.f, east);

    positionStickHorizontalVelocity(0.f, -0.55f, 0.f, 1.f, 2.f, &north, &east);
    EXPECT_FLOAT_EQ(0.f, north);
    EXPECT_FLOAT_EQ(1.f, east);

    positionStickHorizontalVelocity(0.55f, 0.f, 0.f, 1.f, 2.f, &north, &east);
    EXPECT_FLOAT_EQ(-1.f, north);
    EXPECT_FLOAT_EQ(0.f, east);
}

TEST(PositionSticks, DiagonalSpeedUsesSameLimit)
{
    float north, east;
    positionStickHorizontalVelocity(1.f, -1.f, 1.f, 0.f, 2.f, &north, &east);
    EXPECT_FLOAT_EQ(north, east);
    EXPECT_FLOAT_EQ(2.f, hypotf(north, east));
}

TEST(PositionSticks, SmallSmoothedStickDeflectionCommandsZero)
{
    float north, east;
    positionStickHorizontalVelocity(0.05f, -0.05f, 0.f, 1.f, 2.f, &north, &east);
    EXPECT_FLOAT_EQ(0.f, north);
    EXPECT_FLOAT_EQ(0.f, east);
}

TEST(PositionSticks, ThrottleDeadbandAndAsymmetricLimits)
{
    const auto verticalVelocity = [](float pwm) {
        return positionStickVerticalVelocity(pwm, 1520.f, 1000.f, 2000.f, 1.f, 0.5f);
    };
    EXPECT_FLOAT_EQ(0.f, verticalVelocity(1470.f));
    EXPECT_FLOAT_EQ(0.f, verticalVelocity(1520.f));
    EXPECT_FLOAT_EQ(0.f, verticalVelocity(1570.f));
    EXPECT_FLOAT_EQ(0.25f, verticalVelocity(1235.f));
    EXPECT_FLOAT_EQ(-0.5f, verticalVelocity(1785.f));
    EXPECT_FLOAT_EQ(0.5f, verticalVelocity(885.f));
    EXPECT_FLOAT_EQ(-1.f, verticalVelocity(2020.f));
}

TEST(PositionSticks, CaptureOnlyAfterContinuousSettling)
{
    positionStickAxis_t xy{};
    EXPECT_EQ(POSITION_STICK_HOLD, positionStickStep(&xy, false, true, 0));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&xy, true, true, 1000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&xy, false, false, 200000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&xy, false, true, 210000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&xy, false, false, 355000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&xy, false, true, 360000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&xy, false, true, 509999));
    EXPECT_EQ(POSITION_STICK_CAPTURE, positionStickStep(&xy, false, true, 510000));
    EXPECT_EQ(POSITION_STICK_HOLD, positionStickStep(&xy, false, false, 511000));
}

TEST(PositionSticks, AxisGroupsSettleIndependently)
{
    positionStickAxis_t xy{}, z{};
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&xy, true, true, 0));
    EXPECT_EQ(POSITION_STICK_HOLD, positionStickStep(&z, false, true, 0));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&z, true, true, 10000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&xy, false, true, 20000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&z, true, true, 170000));
    EXPECT_EQ(POSITION_STICK_CAPTURE, positionStickStep(&xy, false, true, 170000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&z, false, true, 180000));
    EXPECT_EQ(POSITION_STICK_CAPTURE, positionStickStep(&z, false, true, 330000));
}

TEST(PositionSticks, NewDeflectionResetsSettlingAcrossClockWrap)
{
    positionStickAxis_t z{};
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&z, true, false, UINT32_MAX - 120000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&z, false, true, UINT32_MAX - 110000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&z, true, true, UINT32_MAX - 100000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&z, false, true, UINT32_MAX - 90000));
    EXPECT_EQ(POSITION_STICK_VELOCITY, positionStickStep(&z, false, true, 59998));
    EXPECT_EQ(POSITION_STICK_CAPTURE, positionStickStep(&z, false, true, 59999));
}
