/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <cmath>
#include <cstdint>
#include <limits>

#include "gtest/gtest.h"

extern "C" {
#include "flight/legacy_position.h"
}

namespace {
const fp_quaternion_t level = { 1.f, 0.f, 0.f, 0.f };
const fp_vector_t noRate = {{0.f, 0.f, 0.f}};
const uint16_t limits[3] = {180, 180, 100};
constexpr uint16_t testHoverThrottle = 400;

class LegacyPosition : public testing::Test {
protected:
    void SetUp() override { legacyPositionClear(); }

    bool update(const fp_quaternion_t& target, float force = -GRAVITYf,
        bool trackYaw = true, uint32_t now = 1000, uint16_t hover = testHoverThrottle)
    {
        return legacyPositionUpdate(&target, &level, &noRate, trackYaw, force,
            4.f, 3.f, limits, hover, now);
    }
};

TEST_F(LegacyPosition, MapsHoverAndThrustIncreases)
{
    EXPECT_TRUE(update(level));
    const auto *command = legacyPositionGetSetpoint();
    ASSERT_NE(nullptr, command);
    EXPECT_NEAR(0.4f, command->throttle, 0.0001f);
    for (float rate : command->rateDps.A) EXPECT_FLOAT_EQ(0.f, rate);

    EXPECT_FALSE(update(level, -4.f * GRAVITYf));
    EXPECT_NEAR(0.8f, command->throttle, 0.0001f);
    update(level, -100.f * GRAVITYf);
    EXPECT_FLOAT_EQ(1.f, command->throttle);
}

TEST_F(LegacyPosition, PreservesVerticalProjectionDuringTilt)
{
    const fp_quaternion_t roll25 = {std::cos(0.21816616f), std::sin(0.21816616f), 0.f, 0.f};
    const float result = legacyPositionProtectVerticalThrust(&roll25, -GRAVITYf, -GRAVITYf);
    EXPECT_NEAR(-GRAVITYf / std::cos(0.43633231f), result, 0.0001f);
    EXPECT_FLOAT_EQ(-GRAVITYf, legacyPositionProtectVerticalThrust(&level, -GRAVITYf, -GRAVITYf));
    EXPECT_FLOAT_EQ(-12.f, legacyPositionProtectVerticalThrust(&roll25, -12.f, -GRAVITYf));
}

TEST_F(LegacyPosition, BoundsCorrectionAndFadesOutAtLargeTilt)
{
    const fp_quaternion_t roll40 = {std::cos(0.34906585f), std::sin(0.34906585f), 0.f, 0.f};
    const fp_quaternion_t inverted = {0.f, 1.f, 0.f, 0.f};
    const float result = legacyPositionProtectVerticalThrust(&roll40, -5.f, -GRAVITYf);
    EXPECT_LT(result, -5.f);
    EXPECT_GT(result, -6.f);
    EXPECT_FLOAT_EQ(-6.f, legacyPositionProtectVerticalThrust(&level, -5.f, -GRAVITYf));
    EXPECT_FLOAT_EQ(-5.f, legacyPositionProtectVerticalThrust(&inverted, -5.f, -GRAVITYf));
    EXPECT_FLOAT_EQ(0.f, legacyPositionProtectVerticalThrust(&level, 0.f, -GRAVITYf));
}

TEST_F(LegacyPosition, UsesShortestBodyAxisRotationAndLimit)
{
    const fp_quaternion_t roll10 = {std::cos(0.08726646f), std::sin(0.08726646f), 0.f, 0.f};
    update(roll10);
    const auto *command = legacyPositionGetSetpoint();
    ASSERT_NE(nullptr, command);
    EXPECT_NEAR(40.f, command->rateDps.V.X, 0.1f);
    EXPECT_FLOAT_EQ(0.f, command->rateDps.V.Y);
    const fp_quaternion_t equivalent = {-roll10.w, -roll10.x, 0.f, 0.f};
    update(equivalent);
    EXPECT_NEAR(40.f, command->rateDps.V.X, 0.1f);

    const fp_quaternion_t yaw90 = {0.70710678f, 0.f, 0.f, 0.70710678f};
    update(yaw90);
    EXPECT_FLOAT_EQ(100.f, command->rateDps.V.Z);
    update(yaw90, -GRAVITYf, false);
    EXPECT_FLOAT_EQ(0.f, command->rateDps.V.Z);
}

TEST_F(LegacyPosition, UsesBodyFrameAtNonzeroHeading)
{
    const fp_quaternion_t yaw90 = {0.70710678f, 0.f, 0.f, 0.70710678f};
    const fp_quaternion_t pitch10 = {std::cos(0.08726646f), 0.f, std::sin(0.08726646f), 0.f};
    const fp_quaternion_t target = chain_quaternion(&yaw90, &pitch10);
    ASSERT_TRUE(legacyPositionUpdate(&target, &yaw90, &noRate, true, -GRAVITYf,
        4.f, 3.f, limits, testHoverThrottle, 1000));
    const auto *command = legacyPositionGetSetpoint();
    ASSERT_NE(nullptr, command);
    EXPECT_NEAR(0.f, command->rateDps.V.X, 0.01f);
    EXPECT_NEAR(40.f, command->rateDps.V.Y, 0.1f);
    EXPECT_NEAR(0.f, command->rateDps.V.Z, 0.01f);
}

TEST_F(LegacyPosition, UncalibratedOrInvalidInputReturnsToManual)
{
    EXPECT_FALSE(update(level, -GRAVITYf, true, 1000, 0));
    EXPECT_EQ(nullptr, legacyPositionGetSetpoint());
    EXPECT_TRUE(update(level));
    EXPECT_TRUE(update(level, std::numeric_limits<float>::quiet_NaN()));
    EXPECT_EQ(nullptr, legacyPositionGetSetpoint());
    EXPECT_FALSE(update(level, 1.f));
    EXPECT_EQ(nullptr, legacyPositionGetSetpoint());
}

TEST_F(LegacyPosition, BlendsCollectiveOnEntryOnlyAndClearsOnExit)
{
    EXPECT_TRUE(update(level, -GRAVITYf, true, UINT32_MAX - 49999U));
    const auto *command = legacyPositionGetSetpoint();
    ASSERT_NE(nullptr, command);
    EXPECT_FLOAT_EQ(0.f, command->throttleBlend);
    EXPECT_FALSE(update(level, -GRAVITYf, true, 75000));
    EXPECT_FLOAT_EQ(0.5f, command->throttleBlend);
    EXPECT_FALSE(update(level, -GRAVITYf, true, 200000));
    EXPECT_FLOAT_EQ(1.f, command->throttleBlend);
    EXPECT_TRUE(legacyPositionClear());
    EXPECT_FALSE(legacyPositionClear());
    EXPECT_EQ(nullptr, legacyPositionGetSetpoint());
    EXPECT_TRUE(update(level));
    EXPECT_FLOAT_EQ(0.f, command->throttleBlend);
}
} // namespace
