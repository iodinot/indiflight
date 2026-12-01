// SPDX-License-Identifier: GPL-3.0-or-later
#include "gtest/gtest.h"
extern "C" {
#include "flight/flow_position.h"
}
namespace {
class FlowPosition : public testing::Test {
protected:
    mtf01pStatus_t sensor{};
    fp_rotationMatrix_t r{};
    uint32_t now = 300000;
    void SetUp() override {
        flowPositionInit(now);
        ASSERT_TRUE(flowPositionSelect(FLOW_BOOT_FLOW,now));
        r.m[0][0] = r.m[1][1] = r.m[2][2] = 1.f;
        sensor.range.value[0] = 500;
        sensor.range.quality = 255;
        sensor.flow.intervalUs = 10000;
    }
    void step(int x=0, int y=0, uint8_t flags=63, float p=0.f, float q=0.f) {
        now += 10000;
        sensor.flow.frames++;
        sensor.flow.receivedAtUs = sensor.range.receivedAtUs = now;
        sensor.flow.value[0] = x;
        sensor.flow.value[1] = y;
        update(flags,p,q);
    }
    void update(uint8_t flags=63, float p=0.f, float q=0.f) {
        flowPositionUpdate(now,true,&sensor,flags,&r,p,q);
    }
    void warm() { for (int i=0; i<23; i++) step(); }
};
TEST_F(FlowPosition, NeedFreshContinuousFlowAndUsableRange) {
    for (int i=0; i<30; i++) step(1,2,15);
    EXPECT_FALSE(flowPositionFresh(now));
    step(); EXPECT_FALSE(flowPositionFresh(now));
    warm(); ASSERT_TRUE(flowPositionFresh(now));
    const auto stamp=flowPositionGet()->lastGoodUs;
    now+=60000; update();
    EXPECT_FALSE(flowPositionFresh(now));
    EXPECT_EQ(stamp,flowPositionGet()->lastGoodUs);
    step(0,0); EXPECT_FALSE(flowPositionFresh(now));
}
TEST_F(FlowPosition, BodyAxesAndNoDoubleIntegration) {
    warm();
    for (int i=0;i<100;i++) step(-5,5);
    auto pos=flowPositionGet()->pos;
    EXPECT_NEAR(pos.V.X,.564f,.002f);
    EXPECT_NEAR(pos.V.Y,.467f,.002f);
    update(); EXPECT_FLOAT_EQ(pos.V.X,flowPositionGet()->pos.V.X);
}
TEST_F(FlowPosition, HeadingRotatesBodyVelocityAndHeightIsDown) {
    r.m[0][0]=r.m[1][1]=0.f; r.m[0][1]=-1.f; r.m[1][0]=1.f;
    warm(); sensor.range.value[0]=700;
    for (int i=0;i<50;i++) step(0,5);
    const auto *s=flowPositionGet();
    EXPECT_GT(s->pos.V.Y,.34f);
    EXPECT_LT(fabs(s->pos.V.X),.03f);
    EXPECT_NEAR(s->pos.V.Z,-.2f,.0001f);
}
TEST_F(FlowPosition, SubtractsApparentRollAndPitch) {
    for (int i=0;i<80;i++) step(5,5,63,.95f,1.f);
    EXPECT_LT(fabs(flowPositionGet()->pos.V.X),.025f);
    EXPECT_LT(fabs(flowPositionGet()->pos.V.Y),.025f);
}
TEST_F(FlowPosition, PreferenceAllowsOnlyConfiguredPrimaryOrTimedFlow) {
    flowPositionInit(now);
    EXPECT_TRUE(flowPositionPrefer(FLOW_BOOT_VIO));
    EXPECT_FALSE(flowPositionPrefer(FLOW_BOOT_MOCAP));
    EXPECT_FALSE(flowPositionSelect(FLOW_BOOT_MOCAP,now));
    EXPECT_FALSE(flowPositionSelect(FLOW_BOOT_FLOW,now));
    now+=91000000; warm(); EXPECT_EQ(FLOW_BOOT_FLOW,flowPositionGet()->source);
    EXPECT_FALSE(flowPositionSelect(FLOW_BOOT_VIO,now));
    flowPositionInit(now); EXPECT_TRUE(flowPositionPrefer(FLOW_BOOT_FLOW));
    EXPECT_FALSE(flowPositionSelect(FLOW_BOOT_MOCAP,now));
    EXPECT_FALSE(flowPositionFresh(now)); warm(); EXPECT_TRUE(flowPositionFresh(now));
}
TEST_F(FlowPosition, PrimaryIsExclusiveForTheEntireBoot) {
    for (flowBootSource_e source : {FLOW_BOOT_MOCAP, FLOW_BOOT_VIO}) {
        flowPositionInit(now);
        EXPECT_TRUE(flowPositionSelect(source,now));
        EXPECT_FALSE(flowPositionSelect(source==FLOW_BOOT_MOCAP ? FLOW_BOOT_VIO : FLOW_BOOT_MOCAP,now));
        now += 40000000;
        warm(); EXPECT_FALSE(flowPositionFresh(now));
        EXPECT_FALSE(flowPositionSelect(FLOW_BOOT_FLOW,now));
        EXPECT_TRUE(flowPositionSelect(source,now));
    }
}
TEST_F(FlowPosition, NoPrimaryAtDeadlineSelectsFlowAndRejectsLatePrimary) {
    now=UINT32_MAX-2500000; flowPositionInit(now);
    warm(); EXPECT_FALSE(flowPositionFresh(now)); EXPECT_EQ(FLOW_BOOT_WAIT,flowPositionGet()->source);
    now+=90000000; update(0);
    EXPECT_EQ(FLOW_BOOT_WAIT,flowPositionGet()->source);
    EXPECT_FALSE(flowPositionFresh(now));
    warm(); EXPECT_TRUE(flowPositionFresh(now));
    EXPECT_EQ(FLOW_BOOT_FLOW,flowPositionGet()->source);
    now+=60000; update(0); EXPECT_FALSE(flowPositionFresh(now));
    EXPECT_FALSE(flowPositionSelect(FLOW_BOOT_MOCAP,now)); EXPECT_FALSE(flowPositionSelect(FLOW_BOOT_VIO,now));
    flowPositionInit(now); EXPECT_TRUE(flowPositionSelect(FLOW_BOOT_VIO,now));
}
TEST_F(FlowPosition, PrimaryMayArriveAfterDeadlineWhileFlowIsUnusable) {
    flowPositionInit(now); now+=90500000;
    for (int i=0; i<30; i++) step(0,0,15);
    EXPECT_EQ(FLOW_BOOT_WAIT,flowPositionGet()->source);
    EXPECT_TRUE(flowPositionSelect(FLOW_BOOT_VIO,now));
    warm(); EXPECT_EQ(FLOW_BOOT_VIO,flowPositionGet()->source);
}
TEST_F(FlowPosition, RejectsStaleRangeTiltAndVelocityOutlier) {
    warm(); auto stamp=flowPositionGet()->lastGoodUs;
    now+=10000; sensor.flow.frames++; sensor.flow.receivedAtUs=now;
    sensor.range.receivedAtUs=now-70000; update();
    EXPECT_EQ(stamp,flowPositionGet()->lastGoodUs);
    r.m[2][2]=.3f;step(); EXPECT_EQ(stamp,flowPositionGet()->lastGoodUs);
    r.m[2][2]=1.f;step(2000000,2000000); EXPECT_EQ(stamp,flowPositionGet()->lastGoodUs);
}
TEST_F(FlowPosition, WrapsBothTimeAndFrameCount) {
    now=UINT32_MAX-110000; sensor.flow.frames=UINT32_MAX-15;
    warm(); EXPECT_TRUE(flowPositionFresh(now));
    now+=51000; EXPECT_FALSE(flowPositionFresh(now));
}
}
