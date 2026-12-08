#include <array>
#include <vector>
#include <cstring>
#include <cmath>
#include "gtest/gtest.h"
extern "C" {
#include "platform.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "flight/policy_bank.h"
#include "flight/column_shadow.h"
#include "flight/policy_shadow.h"
armingFlag_e armingFlags;
static timeUs_t clockUs;
static policyObservation_t sample;
timeUs_t micros(void) { return clockUs; }
const policyObservation_t *policyObservationLatest(void) { return &sample; }
void policyObservationRelatchGoal(void) {}
}

namespace {
uint32_t crc32(const std::vector<uint8_t> &data) {
    uint32_t crc = ~0u;
    for (auto byte : data) {
        crc ^= byte;
        for (int i=0; i<8; ++i) crc = (crc >> 1) ^ ((0u-(crc & 1u)) & 0xedb88320u);
    }
    return ~crc;
}
std::array<uint8_t,32> bank(int op, std::vector<uint32_t> values = {}, bool armed=false) {
    std::vector<uint8_t> msg{1,2,uint8_t(op),0};
    for (auto v : values) for (unsigned shift=0; shift<32; shift+=8) msg.push_back(v >> shift);
    std::array<uint8_t,32> reply{};
    sbuf_t in{msg.data(),msg.data()+msg.size()}, out{reply.data(),reply.data()+32};
    EXPECT_TRUE(policyBankCommand(&in,&out,armed));
    return reply;
}
bool tick(policySwitchMode_e mode, bool armed) {
    armingFlags = static_cast<armingFlag_e>(armed ? ARMED : 0);
    float motors[4], previous[4]{.1f,.2f,.3f,.4f};
    bool applied = policyTakeoverMotors(clockUs,armed,mode,true,158,2047,previous,motors);
    if(applied) for (float v:motors) EXPECT_TRUE(std::isfinite(v) && v >= 0 && v <= 1);
    return applied;
}
void frame(bool camera=true) {
    clockUs+=10000; sample.sampledAt=clockUs; ++sample.sequence;
    if (camera) {
        std::array<uint32_t,50> packet{};
        packet[0]=clockUs; packet[1]=20000;
        uint8_t reply[244], *p=reinterpret_cast<uint8_t *>(packet.data());
        sbuf_t in{p,p+sizeof(packet)}, out{reply,reply+sizeof(reply)};
        ASSERT_TRUE(columnShadowReceive(&in,&out,clockUs));
    }
    unsigned slices=0;
    while(policyShadowCheck(clockUs,0) && slices++ < 28) policyShadowRun(clockUs);
    ASSERT_LT(slices,28u);
}
uint8_t flags() {
    uint8_t buf[56];
    sbuf_t out{buf,buf+56};
    EXPECT_TRUE(policyShadowWrite(&out)); return buf[1];
}
TEST(PolicyRoute, SingleMissedObservationDropsTakeoverUntilSwitchCycles) {
    std::vector<uint8_t> zero(COLUMN_DIRECT_BYTES);
    auto crc=crc32(zero);
    auto reply=bank(7,{123,crc,COLUMN_DIRECT_BYTES});
    ASSERT_EQ(0,reply[3]);
    uint32_t session;
    memcpy(&session,reply.data()+20,4);
    for(unsigned off=0;off<COLUMN_DIRECT_BYTES;off+=192) {
        std::vector<uint32_t> chunk{session,off};
        chunk.resize(2+std::min(192u,unsigned(COLUMN_DIRECT_BYTES)-off)/4);
        ASSERT_EQ(0,bank(2,chunk)[3]);
    }
    ASSERT_EQ(0,bank(3,{session})[3]);
    const std::vector<uint32_t> selection{123,crc,0x3f000000,0x3f000000,0x3f000000,0x3f000000};
    EXPECT_EQ(1,bank(5,selection,true)[3]); EXPECT_EQ(0,policyBankRoute());
    auto wrong=selection; wrong[0]=42; EXPECT_NE(0,bank(5,wrong)[3]);
    ASSERT_EQ(0,bank(5,selection)[3]); ASSERT_EQ(2,bank(6)[28]);
    sample.motorCount=4; sample.goalGeneration=1; sample.values[8]=1;
    sample.flags=POLICY_GYRO_VALID | POLICY_GOAL_LATCHED | (15*POLICY_RPM_VALID_1);
    EXPECT_FALSE(tick(POLICY_SWITCH_OFF,false)); frame(); EXPECT_EQ(0,flags()&7);
    EXPECT_FALSE(tick(POLICY_SWITCH_SHADOW,false)); frame(); frame();
    EXPECT_EQ(3,flags()&7); // self-test passed, missing EKF prevents live commands
    sample.flags |= POLICY_EKF_VALID;
    frame(); EXPECT_EQ(7,flags()&7);
    EXPECT_FALSE(tick(POLICY_SWITCH_CONTROL,false)); frame();
    EXPECT_FALSE(tick(POLICY_SWITCH_CONTROL,true)); // held high across arming
    EXPECT_FALSE(tick(POLICY_SWITCH_SHADOW,true)); frame();
    EXPECT_FALSE(tick(POLICY_SWITCH_CONTROL,true)); frame();
    EXPECT_TRUE(tick(POLICY_SWITCH_CONTROL,true)); EXPECT_TRUE(flags()&128);
    for(unsigned i=0;i<21;++i) {frame(false); tick(POLICY_SWITCH_CONTROL,true);}
    EXPECT_FALSE(flags()&128);
    frame(); EXPECT_FALSE(tick(POLICY_SWITCH_CONTROL,true));
    EXPECT_FALSE(tick(POLICY_SWITCH_SHADOW,true)); frame();
    EXPECT_FALSE(tick(POLICY_SWITCH_CONTROL,true)); frame(); ASSERT_TRUE(tick(POLICY_SWITCH_CONTROL,true));
    // One observation arrives, but the worker cannot finish it before the next observation.
    const auto completedBeforeGap = sample.sequence;
    clockUs += 10000;
    sample.sampledAt = clockUs;
    ++sample.sequence;
    ASSERT_TRUE(policyShadowCheck(clockUs,0));
    policyShadowRun(clockUs);
    EXPECT_TRUE(tick(POLICY_SWITCH_CONTROL,true));
    frame();
    EXPECT_EQ(completedBeforeGap + 2, sample.sequence);
    EXPECT_FALSE(tick(POLICY_SWITCH_CONTROL,true));
    frame(); // Hardware observations and camera input remain valid.
    EXPECT_FALSE(tick(POLICY_SWITCH_CONTROL,true));
    EXPECT_FALSE(tick(POLICY_SWITCH_SHADOW,true)); frame();
    EXPECT_FALSE(tick(POLICY_SWITCH_CONTROL,true)); frame();
    ASSERT_TRUE(tick(POLICY_SWITCH_CONTROL,true));
    sample.flags |= POLICY_EKF_COASTING; EXPECT_FALSE(tick(POLICY_SWITCH_CONTROL,true));
    tick(POLICY_SWITCH_OFF,false); frame(); EXPECT_FALSE(flags()&128);
    wrong=selection; wrong[2]=0x3e800000; ASSERT_EQ(0,bank(5,wrong)[3]);
    tick(POLICY_SWITCH_SHADOW,false); frame(); EXPECT_EQ(1,flags()&3);
}
}
