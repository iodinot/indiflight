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
    fp_vector_t accel{};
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
        flowPositionUpdate(now,true,&sensor,flags,&r,p,q,&accel);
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
    // Allow the filtered velocity to settle after the synthetic step, then
    // measure exactly one second of travel and retain the original axis tolerances.
    for (int i=0;i<20;i++) step(-5,5);
    const auto start=flowPositionGet()->pos;
    for (int i=0;i<100;i++) step(-5,5);
    auto pos=flowPositionGet()->pos;
    EXPECT_NEAR(pos.V.X-start.V.X,.564f,.002f);
    EXPECT_NEAR(pos.V.Y-start.V.Y,.467f,.002f);
    update(); EXPECT_FLOAT_EQ(pos.V.X,flowPositionGet()->pos.V.X);
}
TEST_F(FlowPosition, HeadingRotatesBodyVelocityAndHeightIsDown) {
    r.m[0][0]=r.m[1][1]=0.f; r.m[0][1]=-1.f; r.m[1][0]=1.f;
    warm();
    // Climb to 0.7 m before the horizontal leg; the range innovation gate
    // treats the old 0.2 m instantaneous jump as a suspect measurement.
    for (int i = 1; i <= 20; ++i) { sensor.range.value[0] = 500 + 10*i; step(); }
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
TEST_F(FlowPosition, GroundThenLiftKeepsFirstObservableHeightDatum) {
    for (int i=0;i<80;i++) step(0,0,0);
    EXPECT_FALSE(flowPositionUsable(now));
    warm();
    ASSERT_TRUE(flowPositionFresh(now));
    EXPECT_FLOAT_EQ(flowPositionGet()->pos.V.Z,0.f);
    sensor.range.value[0]=700;
    for (int i=0;i<60;i++) step();
    EXPECT_NEAR(flowPositionGet()->pos.V.Z,-.2f,.004f);
}
TEST_F(FlowPosition, ShortGapPredictsAccelerationAndKeepsOrigin) {
    warm();
    for(int i=0;i<100;i++) step(-5,5);
    const auto before=*flowPositionGet();
    accel.V.X=1.f;
    for(int i=0;i<10;i++) step(0,0,0);
    ASSERT_FALSE(flowPositionFresh(now));
    ASSERT_TRUE(flowPositionUsable(now));
    EXPECT_NEAR(flowPositionGet()->vel.V.X,before.vel.V.X+.1f,.0002f);
    EXPECT_NEAR(flowPositionGet()->pos.V.X,before.pos.V.X+before.vel.V.X*.1f+.005f,.0002f);
    accel.V.X=0.f;
    for(int i=0;i<5;i++) step(-5,5);
    EXPECT_TRUE(flowPositionFresh(now));
    EXPECT_GT(flowPositionGet()->pos.V.X,before.pos.V.X);
}
TEST_F(FlowPosition, LongGapFreezesXYAndReacquiresWithoutHeightReset) {
    warm();
    sensor.range.value[0]=700;
    for (int i=0;i<100;i++) step(-5,5);
    for (int i=0;i<30;i++) step(0,0,0);
    ASSERT_FALSE(flowPositionUsable(now));
    const auto frozen=flowPositionGet()->pos;
    EXPECT_GT(frozen.V.X,.5f);
    for (int i=0;i<200;i++) step(0,0,0);
    EXPECT_FLOAT_EQ(frozen.V.X,flowPositionGet()->pos.V.X);
    sensor.range.value[0]=900;
    step();
    EXPECT_FALSE(flowPositionUsable(now));
    EXPECT_FLOAT_EQ(frozen.V.X,flowPositionGet()->pos.V.X);
    warm();
    EXPECT_TRUE(flowPositionFresh(now));
    EXPECT_NEAR(flowPositionGet()->pos.V.Z,-.4f,.001f);
}
TEST_F(FlowPosition, RejectedRecoveryFramesCannotExtendPrediction) {
    warm();
    for(int i=0;i<7;i++) step(0,0,0);
    sensor.range.value[0]=1800;
    for(int i=0;i<17;i++) step();
    EXPECT_TRUE(flowPositionUsable(now));
    EXPECT_FALSE(flowPositionFresh(now));
    for(int i=0;i<3;i++) step();
    EXPECT_FALSE(flowPositionUsable(now));
}
TEST_F(FlowPosition, IsolatedFramesCannotKeepHoldActive) {
    warm();
    for (int i=0;i<20;i++) { step(0,0,0); step(); }
    EXPECT_FALSE(flowPositionFresh(now));
    EXPECT_FALSE(flowPositionUsable(now));
    warm();
    EXPECT_TRUE(flowPositionFresh(now));
}
TEST_F(FlowPosition, InvalidAccelerationStopsPrediction) {
    warm();
    accel.V.X=NAN;
    step();
    EXPECT_FALSE(flowPositionUsable(now));
    EXPECT_TRUE(isfinite(flowPositionGet()->pos.V.X));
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
TEST_F(FlowPosition, RejectsContinuousOutliersWithoutMovingTheTrack) {
    warm();
    const uint32_t lastGood = flowPositionGet()->lastGoodUs;
    // About 3 m/s sideways at 0.5 m, within the sensor's angular envelope.
    for (int i = 0; i < 12; ++i) {
        step(i % 2 ? 29 : -29);
        EXPECT_EQ(lastGood, flowPositionGet()->lastGoodUs);
        EXPECT_NEAR(flowPositionGet()->vel.V.Y, 0.f, .01f);
    }
    EXPECT_FALSE(flowPositionFresh(now));
    EXPECT_TRUE(flowPositionUsable(now));
    for (int i = 0; i < 4; ++i) step();
    EXPECT_TRUE(flowPositionFresh(now));
    EXPECT_NEAR(flowPositionGet()->pos.V.Y, 0.f, .01f);
}

// Exercise the same motion with calibrated timing and with a 10 ms
// mismatch between the actual exposure and the assumed exposure.
TEST_F(FlowPosition, RapidRollWithUncertainExposureTiming) {
    for (float centreLag : {.010f, .020f}) {
        flowPositionInit(now);
        ASSERT_TRUE(flowPositionPrefer(FLOW_BOOT_FLOW));
        sensor.range.value[0] = 1500;
        warm();
        const float omega = 2.f * 3.14159265f * 15.f;
        const uint32_t start = now;
        float peak = 0.f;
        for (int i = 1; i <= 500; ++i) {
            now += 2000;
            const float t = (now - start) * 1e-6f;
            const float rate = 5.f * sinf(omega*t);
            if (i % 5 == 0) {
                const float a = fmaxf(0.f,t-centreLag-.005f), b = fmaxf(0.f,t-centreLag+.005f);
                const float rollAngle = 5.f / omega * (cosf(omega*a) - cosf(omega*b));
                sensor.flow.value[0] = lroundf(545.68f * rollAngle);
                sensor.flow.value[1] = lroundf(6.04f * rollAngle);
                ++sensor.flow.frames;
                sensor.flow.receivedAtUs = sensor.range.receivedAtUs = now;
            }
            update(63, rate, 0.f);
            peak = fmaxf(peak, fabsf(flowPositionGet()->vel.V.Y));
            ASSERT_TRUE(flowPositionFresh(now)) << centreLag << " at " << t << "s";
        }
        EXPECT_LT(peak, centreLag < .015f ? .15f : .45f);
    }
}


TEST_F(FlowPosition, InconsistentXyEventuallyExpiresEvenWithFreshPackets) {
    warm();
    for (int i = 0; i < 25; ++i) step(i % 2 ? 29 : -29);
    EXPECT_FALSE(flowPositionFresh(now));
    for (int i = 0; i < 12; ++i) {
        step(i % 2 ? -29 : 29);
        EXPECT_FALSE(flowPositionUsable(now));
    }
    for (int i = 0; i < 65; ++i) step();
    EXPECT_TRUE(flowPositionFresh(now));
    EXPECT_NEAR(flowPositionGet()->vel.V.Y,0.f,.02f);
}
TEST_F(FlowPosition, RangeTracksClimbWhileFlowIsRejectedOrMissing) {
    warm();
    const uint32_t lastXY = flowPositionGet()->lastGoodUs;
    for (int i = 1; i <= 100; ++i) {
        now += 10000;
        sensor.range.value[0] = 500 + 3 * i;
        sensor.range.receivedAtUs = now;
        ++sensor.range.frames;
        if (i <= 12) {
            sensor.flow.receivedAtUs = now;
            ++sensor.flow.frames;
            sensor.flow.value[0] = i % 2 ? 29 : -29;
        }
        update(i <= 12 ? 63 : (MTF01P_RANGE_FRESH | MTF01P_RANGE_VALID));
    }
    EXPECT_TRUE(flowPositionHeightFresh(now));
    EXPECT_EQ(lastXY, flowPositionGet()->lastGoodUs);
    EXPECT_FALSE(flowPositionUsable(now));
    EXPECT_NEAR(-.30f, flowPositionGet()->pos.V.Z, .015f);
    EXPECT_NEAR(-.30f, flowPositionGet()->vel.V.Z, .03f);
}

TEST_F(FlowPosition, RepeatedRejectedOrStaleRangeCannotQualifyHeight) {
    warm();
    ASSERT_TRUE(flowPositionHeightFresh(now));
    const uint32_t first = sensor.range.receivedAtUs;
    for (int i = 0; i < 7; ++i) {
        now += 10000;
        ++sensor.flow.frames;
        sensor.flow.receivedAtUs = now;
        update();
    }
    EXPECT_FALSE(flowPositionHeightFresh(now));
    EXPECT_EQ(first, sensor.range.receivedAtUs);
    sensor.range.value[0] = 2200;
    for (int i = 0; i < 10; ++i) step();
    EXPECT_FALSE(flowPositionHeightFresh(now));
    EXPECT_NEAR(0.f, flowPositionGet()->pos.V.Z, .001f);
    sensor.range.value[0] = 500;
    step();
    EXPECT_FALSE(flowPositionHeightFresh(now));
    warm();
    EXPECT_TRUE(flowPositionHeightFresh(now));
    accel.V.Z = NAN;
    step();
    EXPECT_FALSE(flowPositionHeightFresh(now));
}

TEST_F(FlowPosition, BadQualityOrTiltCannotKeepHeightFreshWithoutFlow) {
    warm();
    sensor.range.quality = 0;
    for (int i = 0; i < 6; ++i) step();
    EXPECT_FALSE(flowPositionHeightFresh(now));
    sensor.range.quality = 255;
    warm();
    ASSERT_TRUE(flowPositionHeightFresh(now));
    r.m[2][2] = .5f;
    for (int i = 0; i < 6; ++i) step();
    EXPECT_FALSE(flowPositionHeightFresh(now));
}

}
