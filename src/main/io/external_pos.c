/*
 * Get local NED position from difference sources (uplink/GPS)
 *
 * Copyright 2024 Till Blaha (Delft University of Technology)
 *
 * This file is part of Indiflight.
 *
 * Indiflight is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Indiflight is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.
 *
 * If not, see <https://www.gnu.org/licenses/>.
 */


#include "pi-messages.h"
#include "external_pos.h"
#ifdef USE_MICOVIO
#include "flight/ekf.h"
#endif
#ifdef USE_FLOW_COLD_START
#include "flight/flow_position.h"
#endif
#include "common/maths.h"
#include "drivers/time.h"
#include "common/time.h"
#include "io/gps.h"
#include "fc/runtime_config.h"
#include "sensors/sensors.h"
#include "flight/imu.h"
#include "io/gps.h"

#ifdef USE_GPS_PI

#ifndef USE_TELEMETRY_PI
#error "USE_GPS_PI requires the use of USE_TELEMETRY_PI"
#endif

//extern
ext_pos_ned_t extPosNed;
ext_pos_state_t extPosState = EXT_POS_NO_SIGNAL;
timeUs_t extLatestMsgTime = 0;

vio_pos_ned_t vioPosNed;
ext_pos_state_t vioPosState = EXT_POS_NO_SIGNAL;
timeUs_t vioLatestMsgTime = 0;

pos_setpoint_ned_t posSpNed;
ext_pos_state_t posSetpointState = EXT_POS_NO_SIGNAL;


static pi_EXTERNAL_POSE_t mspPose;
static bool mspPoseSeen;
#ifdef USE_PX4_EKF2
externalPoseMeta_t extPoseMeta;
fp_quaternion_t extPoseQuaternion;
static externalPoseMeta_t mspMeta;

bool externalPoseMetaValid(const externalPoseMeta_t *meta)
{
    if (meta->ageUs > 120000 || meta->quality < -1 || meta->quality > 100) {
        return false;
    }
    for (unsigned k = 0; k < 9; k++) {
        if (!isfinite(meta->variance[k]) || meta->variance[k] < 0.f) {
            return false;
        }
    }
    return true;
}

void externalPoseSetPendingMeta(const externalPoseMeta_t *meta)
{
    mspMeta = *meta;
}
#endif
static timeUs_t acceptedPoseTime;
static const pi_EXTERNAL_POSE_t *activeExternalPose;
uint32_t externalPoseMspCount;
timeUs_t externalPoseMspLastRx;

bool externalPoseValid(const float values[EXT_POSE_MSP_FLOAT_COUNT])
{
    for (unsigned i = 0; i < EXT_POSE_MSP_FLOAT_COUNT; i++) {
        if (!isfinite(values[i]) || fabsf(values[i]) > (i < 3 ? 10000.0f : (i < 6 ? 100.0f : 1.01f))) {
            return false;
        }
    }
    const float norm2 = sq(values[6]) + sq(values[7]) + sq(values[8]) + sq(values[9]);
    return norm2 >= 0.96f && norm2 <= 1.04f;
}

static bool storeExternalPose(const float values[EXT_POSE_MSP_FLOAT_COUNT], timeUs_t receivedAt)
{
    if (!externalPoseValid(values)) {
        return false;
    }
    const float invNorm = 1.0f / sqrtf(sq(values[6]) + sq(values[7]) + sq(values[8]) + sq(values[9]));
    mspPose = (pi_EXTERNAL_POSE_t) {
        .time_us = receivedAt,
        .ned_x = values[0], .ned_y = values[1], .ned_z = values[2],
        .ned_xd = values[3], .ned_yd = values[4], .ned_zd = values[5],
        .body_qi = invNorm * values[6], .body_qx = invNorm * values[7],
        .body_qy = invNorm * values[8], .body_qz = invNorm * values[9],
    };
    acceptedPoseTime = receivedAt;
    mspPoseSeen = true;
#ifdef USE_PX4_EKF2
    mspMeta = (externalPoseMeta_t){.quality = -1};
#endif
    return true;
}

bool externalPoseMspReceive(const float values[EXT_POSE_MSP_FLOAT_COUNT], timeUs_t receivedAt)
{
    if (!storeExternalPose(values, receivedAt)) return false;
    externalPoseMspLastRx = receivedAt;
    externalPoseMspCount++;
    return true;
}

#ifdef USE_MICOVIO
// Invalidate the old origin while disarmed. Qualify the next fix in any flight mode.
#define MICO_GROUND_LOSS_US 1000000U
#define MICO_RECOVERY_FRAMES 5
static enum { MICO_FIRST_FIX, MICO_TRACKING, MICO_ORIGIN_BLOCKED, MICO_WAIT_FIX } micoState;
static uint8_t micoCounter, micoGoodFrames;
static timeUs_t micoGoodAt;

static void prepareMicoOrigin(timeUs_t now)
{
    if (ARMING_FLAG(ARMED) || flowPositionGet()->source != FLOW_BOOT_MICOVIO) return;
    if (micoState != MICO_ORIGIN_BLOCKED &&
        !(micoState == MICO_TRACKING && now - acceptedPoseTime >= MICO_GROUND_LOSS_US)) return;

    mspPoseSeen = false;
    activeExternalPose = NULL;
    extPosState = EXT_POS_NO_SIGNAL;
    posSetpointState = EXT_POS_NO_SIGNAL;
    micoGoodFrames = 0;
    micoState = MICO_WAIT_FIX;
    ekfClearDisarmedMicoOrigin();
}

void externalPoseMicoUnavailable(void)
{
    if (flowPositionGet()->source == FLOW_BOOT_MICOVIO) {
        micoGoodFrames = 0;
        mspPoseSeen = false;
    }
}

void externalPoseMicoReceive(const float values[EXT_POSE_MSP_FLOAT_COUNT], timeUs_t now, uint8_t reset)
{
    if (!externalPoseValid(values) || !flowPositionSelectMico(now)) return;
    if (micoState == MICO_TRACKING && reset != micoCounter) {
        micoState = MICO_ORIGIN_BLOCKED;
        extPosState = EXT_POS_NO_SIGNAL;
        activeExternalPose = NULL;
        externalPoseMicoUnavailable();
    }
    prepareMicoOrigin(now);
    if (micoState == MICO_ORIGIN_BLOCKED) return;
    if (micoState == MICO_WAIT_FIX) {
        if (reset != micoCounter || now - micoGoodAt >= EXT_POS_TIMEOUT_US / 2) {
            micoGoodFrames = 0;
        }
        micoCounter = reset;
        micoGoodAt = now;
        if (++micoGoodFrames < MICO_RECOVERY_FRAMES) return;
    }
    micoCounter = reset;
    micoState = MICO_TRACKING;
    storeExternalPose(values, now);
#ifdef USE_PX4_EKF2
    mspMeta.resetCounter = reset;
#endif
}

timeUs_t externalPoseAcceptedAt(void) { return acceptedPoseTime; }
#endif

void checkNewPos(void) {
    const timeUs_t now = micros();
    const pi_EXTERNAL_POSE_t *pose = NULL;
    if (mspPoseSeen && cmpTimeUs(now, acceptedPoseTime) >= EXT_POS_TIMEOUT_US) {
        mspPoseSeen = false;
    }
    if (mspPoseSeen) {
        pose = &mspPose;
    } else if (piMsgExternalPoseRxState < PI_MSG_RX_STATE_NONE &&
               cmpTimeUs(now, piMsgExternalPoseRx->time_us) <= EXT_POS_TIMEOUT_US) {
        pose = piMsgExternalPoseRx;
    }

#ifdef USE_FLOW_COLD_START
    if (pose && pose != &mspPose) {
        const float values[] = {pose->ned_x,pose->ned_y,pose->ned_z,pose->ned_xd,pose->ned_yd,pose->ned_zd,
            pose->body_qi,pose->body_qx,pose->body_qy,pose->body_qz};
        if (now - pose->time_us > EXT_POS_TIMEOUT_US || !externalPoseValid(values)
            || !flowPositionSelect(FLOW_BOOT_MOCAP, now)) {
            pose = NULL;
        }
    }
#endif
    if (!pose) {
        extPosState = EXT_POS_NO_SIGNAL;
    } else if (!activeExternalPose || pose->time_us != extLatestMsgTime) {
        extPosState = EXT_POS_NEW_MESSAGE;
        extLatestMsgTime = pose->time_us;
    } else {
        extPosState = EXT_POS_STILL_VALID;
    }
    activeExternalPose = pose;
}

void getExternalPos(timeUs_t current) {
    UNUSED(current);

#ifdef USE_GPS
    if (realGPSConfigured) {
        return;
    }
#endif

#ifdef USE_MICOVIO
    // Also runs while the UART is silent or sending only unusable odometry.
    prepareMicoOrigin(current);
#endif
    checkNewPos();

    switch (extPosState) {
        case EXT_POS_NEW_MESSAGE:
            // time stamp
            extPosNed.time_us = activeExternalPose->time_us;
#ifdef USE_PX4_EKF2
            extPoseMeta = activeExternalPose == &mspPose ? mspMeta : (externalPoseMeta_t){.quality = -1};
#endif
            // process new message (should be NED)
            extPosNed.pos.V.X = activeExternalPose->ned_x;
            extPosNed.pos.V.Y = activeExternalPose->ned_y;
            extPosNed.pos.V.Z = activeExternalPose->ned_z;
            extPosNed.vel.V.X = activeExternalPose->ned_xd;
            extPosNed.vel.V.Y = activeExternalPose->ned_yd;
            extPosNed.vel.V.Z = activeExternalPose->ned_zd;
            fp_euler_t eulers;
            fp_quaternion_t quat;
            // the quaternion x,y,z should be NED
            quat.w = activeExternalPose->body_qi;
            quat.x = activeExternalPose->body_qx;
            quat.y = activeExternalPose->body_qy;
            quat.z = activeExternalPose->body_qz;
#ifdef USE_PX4_EKF2
            extPoseQuaternion = quat;
#endif
            fp_quaternionProducts_t qP;
            quaternionProducts_of_quaternion(&qP, &quat);
            fp_euler_of_quaternionProducts (&eulers, &qP);
            extPosNed.att.angles.roll = eulers.angles.roll;
            extPosNed.att.angles.pitch = eulers.angles.pitch;
            extPosNed.att.angles.yaw = eulers.angles.yaw;

            sensorsSet(SENSOR_GPS);
            ENABLE_STATE(GPS_FIX);
            ENABLE_STATE(GPS_FIX_EVER);
            break;
        case EXT_POS_NO_SIGNAL:
            DISABLE_STATE(GPS_FIX);
            break;
        default:
            break;
    }
}

#ifdef USE_VIO_POSE
void checkNewVioPos(void) {
    if (piMsgVioPoseRxState < PI_MSG_RX_STATE_NONE) {
        // data (already) message available
        timeUs_t currentMsgTime = piMsgVioPoseRx->time_us;
        timeDelta_t deltaMsgs = cmpTimeUs(currentMsgTime, vioLatestMsgTime);
        if (deltaMsgs != 0) {
            // new message available
            vioPosState = EXT_POS_NEW_MESSAGE;
            vioLatestMsgTime = currentMsgTime;
        } else {
            // assume still valid for now
            vioPosState = EXT_POS_STILL_VALID;
        }

        // regardless of new or old message, we may have timeout
        timeDelta_t delta = cmpTimeUs(micros(), vioLatestMsgTime);
        if (delta > VIO_POS_TIMEOUT_US) {
            // signal lost
            vioPosState = EXT_POS_NO_SIGNAL;
        }
    } else {
        // data (noy yet) message available
        vioPosState = EXT_POS_NO_SIGNAL;
    }
}

void getVioPos(timeUs_t current) {
    UNUSED(current);

    checkNewVioPos();
    if (vioPosState == EXT_POS_NO_SIGNAL)
        return;

    if (vioPosState == EXT_POS_NEW_MESSAGE) {
        // time stamp
        vioPosNed.time_us = piMsgVioPoseRx->time_us;
        // process new message from UNKNOWN REFERENCE FRAME to NED
        vioPosNed.x = piMsgVioPoseRx->x;
        vioPosNed.y = piMsgVioPoseRx->y;
        vioPosNed.z = piMsgVioPoseRx->z;
        vioPosNed.vx = piMsgVioPoseRx->vx;
        vioPosNed.vy = piMsgVioPoseRx->vy;
        vioPosNed.vz = piMsgVioPoseRx->vz;
        vioPosNed.p = piMsgVioPoseRx->p;
        vioPosNed.q = piMsgVioPoseRx->q;
        vioPosNed.r = piMsgVioPoseRx->r;
        vioPosNed.qw = piMsgVioPoseRx->qw;
        vioPosNed.qx = piMsgVioPoseRx->qx;
        vioPosNed.qy = piMsgVioPoseRx->qy;
        vioPosNed.qz = piMsgVioPoseRx->qz;
    }
}
#endif

void getFakeGps(timeUs_t current) {
    // not that critical, because this is only for display purposes
    // just dump without checking anything
    UNUSED(current);

#ifdef USE_GPS
    if (!realGPSConfigured && piMsgFakeGpsRx) {
        gpsSol.llh.lat = piMsgFakeGpsRx->lat;
        gpsSol.llh.lon = piMsgFakeGpsRx->lon;
        gpsSol.llh.altCm = piMsgFakeGpsRx->altCm;
        gpsSol.dop.hdop = piMsgFakeGpsRx->hdop;
        gpsSol.groundSpeed = piMsgFakeGpsRx->groundSpeed;
        gpsSol.groundCourse = piMsgFakeGpsRx->groundCourse;
        gpsSol.numSat = piMsgFakeGpsRx->numSat;
    }
#endif
}

void getPosSetpoint(timeUs_t current) {
    static timeUs_t latestSetpointTime = 0;
    static timeUs_t lastAcceptedAt = 0;

    if (piMsgPosSetpointRx) {
        timeUs_t currentSetpointTime = piMsgPosSetpointRx->time_us;
        timeDelta_t deltaMsgs = cmpTimeUs(currentSetpointTime, latestSetpointTime);
        bool newMsg = (latestSetpointTime == 0) || deltaMsgs > 0;
        if (newMsg) {
            latestSetpointTime = currentSetpointTime;
            lastAcceptedAt = current;
            posSpNed.pos.V.X = piMsgPosSetpointRx->ned_x;
            posSpNed.pos.V.Y = piMsgPosSetpointRx->ned_y;
            posSpNed.pos.V.Z = piMsgPosSetpointRx->ned_z;
            posSpNed.vel.V.X = piMsgPosSetpointRx->ned_xd;
            posSpNed.vel.V.Y = piMsgPosSetpointRx->ned_yd;
            posSpNed.vel.V.Z = piMsgPosSetpointRx->ned_zd;
            posSpNed.psi = DEGREES_TO_RADIANS(piMsgPosSetpointRx->yaw);
            posSpNed.trackPsi = true;
            posSetpointState = EXT_POS_NEW_MESSAGE;
        }

        // A target is fresh only for a bounded interval measured by the
        // flight controller's monotonic receive clock. Replayed, duplicate,
        // or out-of-order frames never renew this interval.
        if (lastAcceptedAt == 0 || cmpTimeUs(current, lastAcceptedAt) >= POS_SETPOINT_OUTDATED_US) {
            posSetpointState = EXT_POS_NO_SIGNAL;
        } else if (posSetpointState != EXT_POS_NO_SIGNAL && !newMsg) {
            posSetpointState = EXT_POS_STILL_VALID;
        }
    } else {
        posSetpointState = EXT_POS_NO_SIGNAL;
    }
}

#endif
