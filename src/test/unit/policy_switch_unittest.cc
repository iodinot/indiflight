// SPDX-License-Identifier: GPL-3.0-or-later
#include <array>
#include <cmath>
#include <cstring>
#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "flight/policy_observation.h"
#include "flight/policy_shadow.h"
#include "flight/sparrone0_policy.h"

armingFlag_e armingFlags;
static timeUs_t clockUs;
static policyObservation_t sample;
static unsigned relatches;

timeUs_t micros(void) { return clockUs; }
const policyObservation_t *policyObservationLatest(void) { return &sample; }
void policyObservationRelatchGoal(void) { ++relatches; }
}

namespace {
const float original[4] = {0.1f, 0.2f, 0.3f, 0.4f};
constexpr unsigned valid = POLICY_EKF_VALID | POLICY_GYRO_VALID | POLICY_GOAL_LATCHED | (15 << 5);

struct State {
    uint8_t flags;
    uint32_t count;
    std::array<float, 4> output;
};

State readStatus()
{
    uint8_t wire[56];
    sbuf_t stream;
    sbufInit(&stream, wire, wire + sizeof(wire));
    EXPECT_TRUE(policyShadowWrite(&stream));
    State state = {};
    state.flags = wire[1];
    memcpy(&state.count, wire + 20, sizeof(state.count));
    memcpy(state.output.data(), wire + 32, sizeof(state.output));
    return state;
}

bool tick(policySwitchMode_e mode, bool armed, bool permitted = true)
{
    armingFlags = static_cast<armingFlag_e>(armed ? ARMED : 0);
    float motors[4] = {-1, -1, -1, -1};
    bool taken = policyTakeoverMotors(clockUs, armed, mode, permitted, 158, 2047, original, motors);
    for (float motor : motors) {
        if (taken) {
            EXPECT_GE(motor, 0);
            EXPECT_LE(motor, 1);
        } else {
            EXPECT_EQ(motor, -1);
        }
    }
    return taken;
}

void frame()
{
    clockUs += 10000;
    ++sample.sequence;
    sample.sampledAt = clockUs;
    unsigned slices = 0;
    while (policyShadowCheck(clockUs, 0) && slices++ < SPARRONE0_GATE_SLICES + 4)
        policyShadowRun(clockUs);
    EXPECT_LE(slices, unsigned(SPARRONE0_GATE_SLICES + 2));
}

TEST(PolicySwitch, Aux4BoundariesAndBinding)
{
    EXPECT_EQ(policySwitchPosition(1100, true), POLICY_SWITCH_OFF);
    EXPECT_EQ(policySwitchPosition(1299.9f, false), POLICY_SWITCH_OFF);
    EXPECT_EQ(policySwitchPosition(1300, false), POLICY_SWITCH_SHADOW);
    EXPECT_EQ(policySwitchPosition(1699.9f, false), POLICY_SWITCH_SHADOW);
    EXPECT_EQ(policySwitchPosition(1700, true), POLICY_SWITCH_CONTROL);
    EXPECT_EQ(policySwitchPosition(1939, true), POLICY_SWITCH_CONTROL);
    EXPECT_EQ(policySwitchPosition(1939, false), POLICY_SWITCH_OFF);
    EXPECT_EQ(policySwitchPosition(2101, true), POLICY_SWITCH_OFF);
    EXPECT_EQ(policySwitchPosition(NAN, false), POLICY_SWITCH_OFF);
}

TEST(PolicySwitch, ColdEntryShadowTransitionsAndFaults)
{
    const auto off = POLICY_SWITCH_OFF, middle = POLICY_SWITCH_SHADOW, high = POLICY_SWITCH_CONTROL;
    sample.motorCount = 4;
    sample.flags = valid;
    sample.goalGeneration = 1;
    sample.values[8] = 1;
    EXPECT_FALSE(tick(off, false));
    frame();
    EXPECT_FALSE(policyShadowCheck(clockUs, 0));
    EXPECT_EQ(readStatus().flags, 0);
    EXPECT_FALSE(tick(off, true));
    EXPECT_FALSE(tick(high, true));
    EXPECT_EQ(readStatus().flags & 192, 64);
    frame();
    EXPECT_FALSE(tick(high, true));
    frame();
    EXPECT_FALSE(tick(high, true));
    frame();
    EXPECT_EQ(readStatus().flags & 3, 3);
    EXPECT_FALSE(tick(high, true));
    frame();
    EXPECT_TRUE(tick(high, true));
    EXPECT_EQ(readStatus().flags & 192, 192);
    const auto firstControl = readStatus().output;
    EXPECT_FALSE(tick(middle, true, false));
    EXPECT_EQ(readStatus().flags & (192 | 4), 0);
    frame();
    EXPECT_FALSE(tick(middle, true, false));
    EXPECT_EQ(readStatus().flags & (192 | 4), 4);
    EXPECT_EQ(readStatus().output, firstControl);
    const auto midCount = readStatus().count;
    frame();
    EXPECT_FALSE(tick(middle, false, false));
    frame();
    EXPECT_EQ(readStatus().count, midCount + 2);
    EXPECT_EQ(readStatus().flags & (192 | 8 | 4), 4);

    // Entering high before arming must never transfer, even with a valid shadow result.
    EXPECT_FALSE(tick(high, false));
    EXPECT_FALSE(tick(high, true));
    frame();
    EXPECT_FALSE(tick(high, true));
    EXPECT_FALSE(tick(middle, true));
    frame();
    EXPECT_FALSE(tick(high, true));
    EXPECT_EQ(readStatus().flags & (192 | 4), 64);
    frame();
    EXPECT_TRUE(tick(high, true));
    EXPECT_EQ(readStatus().output, firstControl);

    sample.flags &= ~POLICY_RPM_VALID_1;
    EXPECT_FALSE(tick(high, true));
    sample.flags = valid;
    frame();
    EXPECT_FALSE(tick(high, true));
    EXPECT_FALSE(tick(middle, true));
    frame();
    const auto beforeLoss = readStatus().count;
    sample.flags |= POLICY_EKF_COASTING;
    frame();
    EXPECT_EQ(readStatus().flags & (192 | 4), 0);
    EXPECT_EQ(readStatus().count, beforeLoss);
    sample.flags = valid;
    frame();
    EXPECT_EQ(readStatus().flags & (192 | 4), 4);

    EXPECT_FALSE(tick(high, true, false));
    EXPECT_FALSE(tick(high, true));
    EXPECT_FALSE(tick(middle, true));
    frame();
    EXPECT_FALSE(tick(high, true));
    frame();
    EXPECT_TRUE(tick(high, true));
    EXPECT_FALSE(tick(high, true, false));
    EXPECT_FALSE(tick(high, true));
    EXPECT_FALSE(tick(off, true));
    EXPECT_FALSE(tick(high, true));
    frame();
    EXPECT_TRUE(tick(high, true));
    // RX loss maps to off + unarmed, so recovery while still high cannot produce an edge.
    EXPECT_FALSE(tick(off, false));
    EXPECT_FALSE(tick(high, true));
    EXPECT_FALSE(tick(off, false));
    const auto stopped = readStatus().count;
    frame();
    frame();
    EXPECT_EQ(readStatus().count, stopped);
    EXPECT_EQ(readStatus().flags & (192 | 4), 0);
    EXPECT_GE(relatches, 6u);
}
}
