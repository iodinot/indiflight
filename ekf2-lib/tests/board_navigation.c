// Host test of the scheduler entry point. Hardware and clocks are injected.
#include "platform.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fc/runtime_config.h"
#include "fc/rc_controls.h"
#include "flight/ekf.h"
#include "flight/flow_position.h"
#include "flight/imu.h"
#include "flight/px4_imu.h"
#include "io/external_pos.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"

armingFlag_e armingFlags;
gyro_t gyro;
acc_t acc;
ext_pos_ned_t extPosNed;
ext_pos_state_t extPosState;
externalPoseMeta_t extPoseMeta = {.quality=-1};
fp_quaternion_t extPoseQuaternion;
timeUs_t extLatestMsgTime;
static mtf01pStatus_t mtf;
static float yaw, pitch;
static fp_vector_t outputPos;
static uint32_t now = UINT32_MAX - 2000000u;
static int closeEnough(float x, float y) { return fabsf(x-y)<.12f; }
bool gyroIsCalibrationComplete(void) { return true; }
throttleStatus_e calculateThrottleStatus(void) { return THROTTLE_LOW; }
const mtf01pStatus_t *mtf01pGetStatus(void) { return &mtf; }
uint8_t mtf01pGetFlags(void) { return mtf.flow.quality >= 77 ? 63 : 47; }
void setPositionState(fp_vector_t pos, fp_vector_t vel) { (void)vel; outputPos = pos; }
void setAttitudeWithQuaternion(const fp_quaternion_t *q) {
    yaw = atan2f(2*(q->w*q->z+q->x*q->y),1-2*(q->y*q->y+q->z*q->z));
    pitch = asinf(2*(q->w*q->y-q->z*q->x));
}
void imuInvalidateEkfAttitude(void) {}
void imuUpdateAttitude(timeUs_t now) { (void)now; }

static void runMs(unsigned ms, int external, int optical, int quality, int range, int forward)
{
    for (unsigned t=0; t<ms; t+=2) {
        now += 2000;
        if (t%10==0) {
            if (range) {
                mtf.range.frames++; mtf.range.receivedAtUs=now;
                mtf.range.quality=255; mtf.range.value[0]=550;
            }
            if (optical) {
                mtf.flow.frames++; mtf.flow.receivedAtUs=now;
                mtf.flow.intervalUs=10000; mtf.flow.quality=quality;
                mtf.flow.value[1]=forward;
            }
            if (external) {
                quaternion_of_fp_euler(&extPoseQuaternion, &extPosNed.att);
                extLatestMsgTime=now; extPosState=EXT_POS_NEW_MESSAGE;
            } else extPosState=EXT_POS_NO_SIGNAL;
        }
        px4RecordGyro(now,gyro.gyroADCf);
        px4RecordAccel(now,acc.accADCf,acc.dev.acc_1G,0);
        updateEkf(now);
    }
}
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s, selected=%d ekf=%d pos=(%.3f,%.3f,%.3f) yaw=%.3f\n",__LINE__,#x,flowPositionGet()->source,ekf_initialized,outputPos.A[0],outputPos.A[1],outputPos.A[2],yaw); return 1; } } while(0)

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    acc.isAccelUpdatedAtLeastOnce=true; acc.dev.acc_1G=2048; acc.accADCf[2]=-2048;
    flowPositionInit(now);
    if (!strcmp(argv[1],"mocap") || !strcmp(argv[1],"vio") || !strcmp(argv[1],"mico")) {
        flowBootSource_e s = !strcmp(argv[1],"mico") ? FLOW_BOOT_MICOVIO :
                             !strcmp(argv[1],"vio") ? FLOW_BOOT_VIO : FLOW_BOOT_MOCAP;
        CHECK(flowPositionPrefer(s));
        CHECK(!flowPositionSelect(s == FLOW_BOOT_VIO ? FLOW_BOOT_MOCAP : FLOW_BOOT_VIO, now));
        CHECK(s == FLOW_BOOT_MICOVIO ? flowPositionSelectMico(now) : flowPositionSelect(s,now));
        extPosNed.pos = (fp_vector_t){.A={1.3f,-.7f,-.45f}};
        extPosNed.att.angles.yaw=.4f;
        runMs(10000,1,1,255,1,0);
        CHECK(ekf_initialized && closeEnough(yaw,.4f) && closeEnough(pitch,0));
        CHECK(closeEnough(outputPos.A[0],1.3f) && closeEnough(outputPos.A[1],-.7f) && closeEnough(outputPos.A[2],-.45f));
        if (s == FLOW_BOOT_VIO) {
            uint32_t original = flowPositionGet()->generation;
            extPoseMeta.resetCounter++;
            extPoseMeta.ageUs = 60000;
            extPosNed.pos.A[0] += 2.f;
            runMs(3000,1,0,0,0,0);
            CHECK(ekf_initialized && closeEnough(outputPos.A[0],3.3f) && original != flowPositionGet()->generation);
        }
        if (s == FLOW_BOOT_MICOVIO) {
            const uint32_t original = flowPositionGet()->generation;
            armingFlags = ARMED;
            ekfClearDisarmedMicoOrigin();
            CHECK(ekf_initialized && flowPositionGet()->generation == original);
            armingFlags = 0;
            ekfClearDisarmedMicoOrigin();
            CHECK(!ekf_initialized);
            runMs(2000,0,0,0,0,0);
            CHECK(!ekf_initialized && original != flowPositionGet()->generation);
            extPosNed.pos.A[0] = -.5f;
            runMs(10000,1,0,0,0,0);
            CHECK(ekf_initialized && closeEnough(outputPos.A[0],-.5f));
        }
        runMs(700,0,1,255,1,0);
        CHECK(!ekf_initialized && flowPositionGet()->source==s && !flowPositionFresh(now));
        runMs(10000,1,0,0,0,0);
        CHECK(ekf_initialized && !flowPositionSelect(FLOW_BOOT_FLOW,now));
    } else if (!strcmp(argv[1],"late")) {
        CHECK(flowPositionPrefer(FLOW_BOOT_VIO));
        runMs(93000,0,0,0,0,0);
        CHECK(flowPositionGet()->source==FLOW_BOOT_WAIT);
        CHECK(flowPositionSelect(FLOW_BOOT_VIO,now));
        runMs(8000,1,1,255,1,0);
        CHECK(ekf_initialized && flowPositionGet()->source==FLOW_BOOT_VIO);
    } else if (!strcmp(argv[1],"fallback")) {
        CHECK(flowPositionPrefer(FLOW_BOOT_MOCAP));
        runMs(89000,0,1,255,1,0);
        CHECK(flowPositionGet()->source==FLOW_BOOT_WAIT && !ekf_initialized);
        runMs(8000,0,1,255,1,0);
        CHECK(flowPositionFresh(now) && ekf_initialized);
        CHECK(!flowPositionSelect(FLOW_BOOT_MOCAP,now));
        float x0=outputPos.A[0];
        runMs(2000,0,1,255,1,2);
        CHECK(outputPos.A[0]>x0+.12f);
        runMs(650,0,1,0,1,0);
        CHECK(!flowPositionUsable(now) && flowPositionHeightFresh(now));
        runMs(6000,0,1,255,1,0);
        CHECK(flowPositionFresh(now));
        runMs(800,0,1,255,0,0);
        CHECK(!flowPositionHeightFresh(now) && !flowPositionUsable(now));
    } else return 2;
    printf("%s passed, source=%d x=%.3f y=%.3f z=%.3f yaw=%.3f\n",argv[1],flowPositionGet()->source,outputPos.A[0],outputPos.A[1],outputPos.A[2],yaw);
    return 0;
}

