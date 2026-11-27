/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <cstdint>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "io/mtf01p.h"
}

namespace {
constexpr uint16_t rangeCommand = 0x1F01;
constexpr uint16_t flowCommand = 0x1F02;

uint8_t referenceCrc(uint8_t crc, uint8_t byte)
{
    uint16_t value = crc ^ byte;
    for (int bit = 0; bit < 8; bit++) {
        value <<= 1;
        if (value & 0x100) {
            value ^= 0x1D5;
        }
    }
    return value;
}

std::vector<uint8_t> frame(uint16_t cmd, const std::vector<uint8_t>& payload, uint8_t direction = '<')
{
    std::vector<uint8_t> bytes{
        '$', 'X', direction, 0,
        static_cast<uint8_t>(cmd), static_cast<uint8_t>(cmd >> 8),
        static_cast<uint8_t>(payload.size()), 0
    };
    bytes.insert(bytes.end(), payload.begin(), payload.end());
    uint8_t crc = 0;
    for (size_t i = 3; i < bytes.size(); i++) {
        crc = referenceCrc(crc, bytes[i]);
    }
    bytes.push_back(crc);
    return bytes;
}

void receive(const std::vector<uint8_t>& bytes, uint32_t timestamp)
{
    for (uint8_t byte : bytes) {
        mtf01pReceiveByte(byte, timestamp);
    }
}

class Mtf01pTest : public testing::Test {
protected:
    void SetUp() override { mtf01pInit(1); }
};

TEST_F(Mtf01pTest, ReadsBothDirectionsAndKeepsSignedSensorFields)
{
    receive(frame(rangeCommand, {220, 0x6C, 0x03, 0, 0}), 1000);
    receive(frame(flowCommand, {95, 0x9B, 0xFF, 0xFF, 0xFF, 0x64, 0x01, 0, 0}, '>'), 2000);
    const auto *status = mtf01pGetStatus();
    EXPECT_EQ(1, status->portIdentifier);
    EXPECT_EQ('<', status->range.direction);
    EXPECT_EQ('>', status->flow.direction);
    EXPECT_EQ(220, status->range.quality);
    EXPECT_EQ(95, status->flow.quality);
    EXPECT_EQ(876, status->range.value[0]);
    EXPECT_EQ(-101, status->flow.value[0]);
    EXPECT_EQ(356, status->flow.value[1]);
    EXPECT_EQ(1000u, status->range.receivedAtUs);
    EXPECT_EQ(2000u, status->flow.receivedAtUs);
    EXPECT_EQ(1u, status->range.frames);
    EXPECT_EQ(1u, status->flow.frames);
    EXPECT_TRUE(mtf01pGetFlags() & MTF01P_RANGE_VALID);
    EXPECT_TRUE(mtf01pGetFlags() & MTF01P_FLOW_QUALITY_OK);
    EXPECT_FALSE(mtf01pGetFlags() & MTF01P_FLOW_INTERVAL_OK);
}

TEST_F(Mtf01pTest, RejectsBadCrcAndIgnoresUnrelatedMspFrames)
{
    auto bad = frame(rangeCommand, {200, 100, 0, 0, 0});
    bad.back() ^= 0x80;
    receive(bad, 1000);
    receive(frame(5, {}), 1000);
    EXPECT_EQ(1u, mtf01pGetStatus()->crcErrors);
    EXPECT_EQ(1u, mtf01pGetStatus()->otherFrames);
    EXPECT_EQ(0u, mtf01pGetStatus()->range.frames);
    EXPECT_EQ(0u, mtf01pGetStatus()->flow.frames);
    EXPECT_EQ(0, mtf01pGetFlags());
}

TEST_F(Mtf01pTest, RejectsInvalidLengthsAndResynchronizes)
{
    receive({'$', 'X', '<', 0, 1, 0x1F, 0xFF, 0xFF}, 1000);
    receive(frame(rangeCommand, {200, 100, 0, 0}), 2000);
    receive(frame(flowCommand, {}), 3000);
    EXPECT_EQ(3u, mtf01pGetStatus()->lengthErrors);
    EXPECT_EQ(0u, mtf01pGetStatus()->range.frames);
    EXPECT_EQ(0u, mtf01pGetStatus()->flow.frames);
    receive(frame(rangeCommand, {200, 100, 0, 0, 0}), 4000);
    EXPECT_EQ(1u, mtf01pGetStatus()->range.frames);
}

TEST_F(Mtf01pTest, SupportsFragmentedInputAndDiscardsAbandonedFrames)
{
    const auto good = frame(rangeCommand, {200, 100, 0, 0, 0});
    receive(std::vector<uint8_t>(good.begin(), good.begin() + 6), 1000);
    mtf01pPoll(3000, 42);
    receive(std::vector<uint8_t>(good.begin() + 6, good.end()), 3000);
    EXPECT_EQ(1u, mtf01pGetStatus()->range.frames);
    EXPECT_EQ(3000u, mtf01pGetStatus()->range.receivedAtUs);
    EXPECT_EQ(42u, mtf01pGetStatus()->maxRxBacklog);
    receive({'$', 'X', '<', 0}, 4000);
    mtf01pPoll(24001, 8);
    receive(good, 25000);
    EXPECT_EQ(1u, mtf01pGetStatus()->partialTimeouts);
    EXPECT_EQ(2u, mtf01pGetStatus()->range.frames);
    EXPECT_EQ(42u, mtf01pGetStatus()->maxRxBacklog);
}

TEST_F(Mtf01pTest, TracksIdenticalSamplesAndAgeAcrossClockWrap)
{
    const auto flow = frame(flowCommand, {100, 0, 0, 0, 0, 0, 0, 0, 0});
    receive(flow, UINT32_MAX - 8000);
    mtf01pPoll(1999, 0);
    receive(flow, 1999);
    EXPECT_EQ(2u, mtf01pGetStatus()->flow.frames);
    EXPECT_EQ(10000u, mtf01pGetStatus()->flow.intervalUs);
    EXPECT_TRUE(mtf01pGetFlags() & MTF01P_FLOW_INTERVAL_OK);
    receive(flow, 1999);
    EXPECT_FALSE(mtf01pGetFlags() & MTF01P_FLOW_INTERVAL_OK);
    mtf01pPoll(52000, 0);
    EXPECT_FALSE(mtf01pGetFlags() & MTF01P_FLOW_FRESH);
    receive(flow, 53000);
    EXPECT_FALSE(mtf01pGetFlags() & MTF01P_FLOW_INTERVAL_OK);
}

TEST_F(Mtf01pTest, FlagsOutOfRangeAndStaleDistanceIndependentlyOfFlow)
{
    receive(frame(rangeCommand, {255, 0xFF, 0xFF, 0xFF, 0xFF}), 0);
    EXPECT_EQ(-1, mtf01pGetStatus()->range.value[0]);
    EXPECT_FALSE(mtf01pGetFlags() & MTF01P_RANGE_VALID);
    receive(frame(rangeCommand, {255, 79, 0, 0, 0}), 1000);
    EXPECT_TRUE(mtf01pGetFlags() & MTF01P_RANGE_VALID);
    EXPECT_FALSE(mtf01pGetFlags() & MTF01P_FLOW_RANGE_OK);
    receive(frame(rangeCommand, {255, 80, 0, 0, 0}), 2000);
    EXPECT_TRUE(mtf01pGetFlags() & MTF01P_FLOW_RANGE_OK);
    receive(frame(flowCommand, {76, 0, 0, 0, 0, 0, 0, 0, 0}), 12000);
    EXPECT_FALSE(mtf01pGetFlags() & MTF01P_FLOW_QUALITY_OK);
    mtf01pPoll(52001, 0);
    EXPECT_FALSE(mtf01pGetFlags() & MTF01P_RANGE_FRESH);
    EXPECT_FALSE(mtf01pGetFlags() & MTF01P_FLOW_RANGE_OK);
    EXPECT_TRUE(mtf01pGetFlags() & MTF01P_FLOW_FRESH);
}
} // namespace
