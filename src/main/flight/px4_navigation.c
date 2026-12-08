// SPDX-License-Identifier: GPL-3.0-or-later
#include "platform.h"
#include <math.h>
#include <string.h>
#include "common/maths.h"
#include "flight/ekf.h"
#include "flight/flow_position.h"
#include "flight/imu.h"
#include "fc/runtime_config.h"
#include "fc/rc_controls.h"
#include "io/external_pos.h"
#include "sensors/gyro.h"
#include "sensors/acceleration.h"
#include "pg/pg_ids.h"
#include "indiflight_ekf2.h"
#include "px4_imu.h"
#include "flow_gyro_window.h"
#include "px4_debug.h"

// Preserve the on-flash parameter group layout and legacy CLI readers.
PG_REGISTER_WITH_RESET_TEMPLATE(ekfConfig_t, ekfConfig, PG_EKF_CONFIG, 0);
PG_RESET_TEMPLATE(ekfConfig_t, ekfConfig,
    .use_attitude_estimate = 1, .use_position_estimate = 1,
    .use_angle_measurements = {1,1,1}, .proc_noise_acc = {5000,5000,5000},
    .proc_noise_gyro = {1000,1000,1000}, .meas_noise_position = {10,10,10},
    .meas_noise_angles = {100,100,100},
);

static flowPosition_t nav;
static ifekf_state_t estimate;
static float legacyState[N_STATES];
static uint64_t now64, boot64, lastRangeUs, lastFlowUs, lastEvUs, fusionUs;
static uint32_t prevTick, rangeFrame, flowFrame, motionTick;
static bool running, airborne, heightReady, everUsable;
static bool resetRequested;
static enum ifekf_source activeSource;
bool ekf_initialized;
typedef struct {
    float previous[3], integral[3];
    uint32_t stamp, duration;
    bool seen;
} imuIntegral_t;
static imuIntegral_t gyroSum, accelSum;
static uint8_t clippedAxes;
static uint64_t lastPairUs, lastAidedHorizon;

static px4DebugInput_t debugInput;
static uint32_t tuningRevision;

void px4DebugReadInput(px4DebugInput_t *out)
{
    *out = debugInput;
}

void px4DebugReadState(px4DebugState_t *out)
{
    *out = (px4DebugState_t){
        .sampleUs = estimate.time_us,
        .horizonUs = estimate.fusion_horizon_us,
        .source = nav.source,
        .generation = nav.generation,
        .flags = (running ? 1 : 0) | (estimate.attitude_valid ? 2 : 0) |
            (estimate.xy_valid ? 4 : 0) | (estimate.z_valid ? 8 : 0) |
            (estimate.vz_valid ? 16 : 0) | (nav.valid ? 32 : 0) |
            (ekf_initialized ? 64 : 0) | (estimate.terrain_valid ? 128 : 0),
        .fusion = estimate.ev_xy | (estimate.ev_height << 1) | (estimate.ev_vel << 2) |
            (estimate.ev_yaw << 3) | (estimate.flow << 4) | (estimate.range_height << 5),
        .xyResets = estimate.xy_resets,
        .zResets = estimate.z_resets,
        .attitudeResets = estimate.quat_resets,
        .hagl = estimate.hagl,
    };
    memcpy(out->pos, estimate.pos, sizeof(out->pos));
    memcpy(out->vel, estimate.vel, sizeof(out->vel));
    memcpy(out->quat, estimate.quat_wxyz, sizeof(out->quat));
    memcpy(out->accelBias, estimate.accel_bias, sizeof(out->accelBias));
    memcpy(out->gyroBias, estimate.gyro_bias, sizeof(out->gyroBias));
}

void px4DebugReadConfig(px4DebugConfig_t *out)
{
    *out = (px4DebugConfig_t){ .revision = tuningRevision, .pending = resetRequested };
    ifekf_get_tuning(&out->tuning);
}

bool px4DebugSetConfig(uint32_t revision, const ifekf_tuning_t *tuning)
{
    if (ARMING_FLAG(ARMED) || revision != tuningRevision) return false;
    ifekf_tuning_t current;
    ifekf_get_tuning(&current);
    if (!memcmp(&current, tuning, sizeof(current))) return true;
    if (!ifekf_set_tuning(tuning)) return false;
    tuningRevision++;
    ekf_initialized = nav.valid = heightReady = false;
    resetRequested = true;
    return true;
}

static void integrate(imuIntegral_t *s, uint32_t now, const float sample[3], float scale)
{
    uint32_t elapsed = now - s->stamp;
    const bool continuous = s->seen && elapsed <= 15000 && elapsed + s->duration <= 50000;
    if (!continuous) {
        memset(s->integral, 0, sizeof(s->integral));
        s->duration = 0;
    }
    for (unsigned k = 0; k < 3; ++k) {
        const float value = sample[k] * scale;
        if (continuous) s->integral[k] += .5e-6f * elapsed * (s->previous[k] + value);
        s->previous[k] = value;
    }
    if (continuous) s->duration += elapsed;
    s->stamp = now;
    s->seen = true;
}
void px4RecordGyro(uint32_t stamp, const float rateDps[3])
{
    integrate(&gyroSum, stamp, rateDps, DEGREES_TO_RADIANS(1.f));
}
void px4RecordAccel(uint32_t stamp, const float counts[3], uint16_t oneG, uint8_t clip)
{
    if (!oneG) return;
    integrate(&accelSum, stamp, counts, GRAVITYf / oneG);
    clippedAxes |= clip;
}

float *ekf_get_X(void) { return legacyState; }
const flowPosition_t *flowPositionGet(void) { return &nav; }
void flowPositionInit(uint32_t now)
{
    prevTick = now;
    boot64 = now64 = now;
}

bool flowPositionPrefer(flowBootSource_e source)
{
    if (source <= FLOW_BOOT_WAIT || source > FLOW_BOOT_MICOVIO) return false;
    if (nav.preferred == FLOW_BOOT_WAIT && (nav.source == FLOW_BOOT_WAIT || nav.source == source)) {
        nav.preferred = source;
        if (source == FLOW_BOOT_FLOW) nav.source = source;
    }
    return nav.preferred == source;
}
bool flowPositionSelect(flowBootSource_e source, uint32_t now)
{
    (void)now;
    if (source <= FLOW_BOOT_WAIT || source > FLOW_BOOT_FLOW) return false;
    if (nav.source == FLOW_BOOT_WAIT && (nav.preferred == FLOW_BOOT_WAIT || nav.preferred == source)) {
        nav.source = source;
    }
    return source == nav.source;
}
bool flowPositionSelectMico(uint32_t now)
{
    UNUSED(now);
    if (nav.source == FLOW_BOOT_WAIT &&
        (nav.preferred == FLOW_BOOT_MICOVIO || now64 - boot64 >= 90000000ULL)) {
        nav.source = FLOW_BOOT_MICOVIO;
    }
    return nav.source == FLOW_BOOT_MICOVIO;
}

void ekfClearDisarmedMicoOrigin(void)
{
    if (ARMING_FLAG(ARMED)) return;
    ekf_initialized = nav.valid = heightReady = false;
    resetRequested = true;
}

bool flowPositionFresh(uint32_t now)
{
    return nav.source == FLOW_BOOT_FLOW && nav.valid && now - nav.lastGoodUs <= 50000;
}
bool flowPositionUsable(uint32_t now)
{
    return nav.source == FLOW_BOOT_FLOW && ekf_initialized && now - nav.lastGoodUs <= 250000;
}
bool flowPositionHeightFresh(uint32_t now)
{
    return nav.source == FLOW_BOOT_FLOW && heightReady && now - (uint32_t)lastRangeUs <= 50000;
}
uint32_t ekfPolicyFusionAge(timeUs_t now, uint32_t *generation)
{
    *generation = nav.generation;
    if (!fusionUs || now64 < fusionUs || now64 - fusionUs > INT32_MAX) return UINT32_MAX;
    return (uint32_t)now - (uint32_t)fusionUs;
}
static enum ifekf_source requestedSource(void)
{
    switch (nav.source) {
    case FLOW_BOOT_MOCAP: return IFEKF_MOCAP;
    case FLOW_BOOT_VIO:
    case FLOW_BOOT_MICOVIO: return IFEKF_VIO;
    case FLOW_BOOT_FLOW: return IFEKF_FLOW;
    default: return now64 - boot64 >= 90000000ULL ? IFEKF_FLOW : IFEKF_WAIT;
    }
}
static void discardFilter(void)
{
    ifekf_deinit();
    running = heightReady = nav.valid = ekf_initialized = false;
    lastRangeUs = lastFlowUs = lastEvUs = fusionUs = lastAidedHorizon = 0;
    gyroSum = (imuIntegral_t){0};
    accelSum = (imuIntegral_t){0};
    clippedAxes = 0;
    rateCount = 0;
    everUsable = false;
    estimate = (ifekf_state_t){0};
    debugInput = (px4DebugInput_t){0};
    ++nav.generation;
    imuInvalidateEkfAttitude();
}

static bool configureFilter(enum ifekf_source source, uint32_t interval)
{
    if (running && source == activeSource) return true;
    // A late primary may arrive during preliminary flow alignment. Do not carry
    // the provisional flow origin over to the external coordinate system.
    if (running && activeSource != IFEKF_WAIT) discardFilter();
    const ifekf_config_t config = {
        .source = source, .north_aligned = false, // both rooms and VIO are local FRD
        .min_flow_height_m = .08f, .max_flow_height_m = 12.f, .max_flow_rate_rad_s = 7.f,
        .min_range_m = .02f, .max_range_m = 12.f,
    };
    bool ok = running ? ifekf_select(&config) : ifekf_init(&config, now64 - interval);
    if (ok) {
        running = true;
        activeSource = source;
    }
    return ok;
}

static void submitFlow(uint32_t now)
{
    const mtf01pStatus_t *s = mtf01pGetStatus();
    const uint8_t flags = mtf01pGetFlags();
    const uint32_t rangeAge = now - s->range.receivedAtUs;
    if (rangeFrame != s->range.frames && rangeAge <= 50000 && (flags & MTF01P_RANGE_VALID) && s->range.quality) {
        uint64_t stamp = now64 - rangeAge;
        if (ifekf_range(stamp, .001f * s->range.value[0], (int8_t)((s->range.quality * 100 + 254) / 255))) {
            lastRangeUs = stamp;
            debugInput.rangeUs = stamp;
            debugInput.rangeM = .001f * s->range.value[0];
            debugInput.rangeQuality = (s->range.quality * 100 + 254) / 255;
            rangeFrame = s->range.frames;
        }
    }
    const mtf01pSample_t *f = &s->flow;
    const uint8_t needed = MTF01P_FLOW_FRESH | MTF01P_FLOW_INTERVAL_OK | MTF01P_FLOW_RANGE_OK;
    if (flowFrame == f->frames || (flags & needed) != needed || now - f->receivedAtUs > 50000 ||
        f->intervalUs < 4000 || f->intervalUs > 25000) return;
    flowFrame = f->frames;
    float p, q, span;
    if (!opticalWindowRates(now, f, &p, &q, &span)) return;
    const float invDt = 1e6f / f->intervalUs;
    const float x = f->value[0] * invDt - (545.68f*p - 17.40f*q);
    const float y = f->value[1] * invDt - (6.04f*p + 497.58f*q);
    // PX4 scene LOS uses right / range and -forward / range. Put back the
    // ideal gyro contribution because EKF2 removes the supplied gyro itself.
    const float gyroXY[2] = {-p, -q};
    const float los[2] = {-.001945208f*x - .000077862f*y - p, .000206916f*x - .002047962f*y - q};
    const uint64_t mid = now64 - (now - f->receivedAtUs) - FLOW_END_LAG_US - f->intervalUs / 2;
    if (ifekf_flow_with_gyro(mid, los, gyroXY, f->quality)) {
        if (flags & MTF01P_FLOW_QUALITY_OK) lastFlowUs = mid;
        debugInput.flowUs = mid;
        debugInput.flowQuality = f->quality;
        memcpy(debugInput.los, los, sizeof(los));
        memcpy(debugInput.flowGyro, gyroXY, sizeof(gyroXY));
    }
}

static void submitOdometry(uint32_t now)
{
    const uint32_t age = now - (uint32_t)extLatestMsgTime;
    if (extPosState == EXT_POS_NO_SIGNAL || age >= EXT_POS_TIMEOUT_US ||
        now64 <= (uint64_t)age + extPoseMeta.ageUs || age + extPoseMeta.ageUs >= EXT_POS_TIMEOUT_US) return;
    ifekf_odometry_t s = {.time_us = now64 - age - extPoseMeta.ageUs, .quality = extPoseMeta.quality,
                          .reset_counter = extPoseMeta.resetCounter};
    if (lastEvUs >= s.time_us) return;
    memcpy(s.pos, extPosNed.pos.A, sizeof(s.pos));
    memcpy(s.vel, extPosNed.vel.A, sizeof(s.vel));
    memcpy(s.quat_wxyz, &extPoseQuaternion, sizeof(s.quat_wxyz));
    // Legacy MSP has no covariance. Upstream EKF2 applies its noise floors.
    for (unsigned k = 0; k < 3; ++k) {
        s.pos_var[k] = extPoseMeta.variance[k] > 0 ? extPoseMeta.variance[k] : .01f;
        s.vel_var[k] = extPoseMeta.variance[3+k] > 0 ? extPoseMeta.variance[3+k] : .04f;
        s.att_var[k] = extPoseMeta.variance[6+k] > 0 ? extPoseMeta.variance[6+k] : .01f;
    }
    if (ifekf_odometry(activeSource, &s)) {
        lastEvUs = s.time_us;
        debugInput.evUs = s.time_us;
        debugInput.evReceiveUs = extLatestMsgTime;
        debugInput.evQuality = s.quality;
        debugInput.evReset = s.reset_counter;
        memcpy(debugInput.evPos, s.pos, sizeof(s.pos));
        memcpy(debugInput.evVel, s.vel, sizeof(s.vel));
        memcpy(debugInput.evQuat, s.quat_wxyz, sizeof(s.quat_wxyz));
        memcpy(debugInput.evVariance, s.pos_var, sizeof(s.pos_var));
        memcpy(debugInput.evVariance + 3, s.vel_var, sizeof(s.vel_var));
        memcpy(debugInput.evVariance + 6, s.att_var, sizeof(s.att_var));
    }
}

static bool fusedRecently(uint64_t stamp, uint32_t interval)
{
    return stamp && estimate.fusion_horizon_us >= stamp && estimate.fusion_horizon_us - stamp <= interval;
}
static void publish(void)
{
    const bool optical = activeSource == IFEKF_FLOW;
    const bool aidedXY = optical ? estimate.flow : (estimate.ev_xy && estimate.ev_vel && estimate.ev_yaw);
    const bool aidedZ = optical ? estimate.range_height : estimate.ev_height;
    const uint64_t latestXY = optical ? lastFlowUs : lastEvUs;
    const uint64_t latestZ = optical ? lastRangeUs : lastEvUs;
    const uint32_t timeout = optical ? 250000 : EXT_POS_TIMEOUT_US;
    // With optical flow, EKF2 estimates vertical speed from range height updates.
    // Its separate vertical velocity aided flag requires a direct velocity observation.
    const bool usableZ = aidedZ && estimate.z_valid && (optical || estimate.vz_valid) &&
        isfinite(estimate.vel[2]) && latestZ && now64 - latestZ <= timeout &&
        fusedRecently(estimate.vertical_fuse_us, timeout);
    const bool usable = aidedXY && usableZ && estimate.xy_valid && latestXY && now64 - latestXY <= timeout &&
        fusedRecently(estimate.horizontal_fuse_us, timeout) &&
        (optical || (fusedRecently(estimate.ev_velocity_fuse_us, timeout) &&
                     fusedRecently(estimate.ev_yaw_fuse_us, timeout)));
    if (nav.source == FLOW_BOOT_WAIT && optical && usable) nav.source = FLOW_BOOT_FLOW;
    if (!estimate.attitude_valid) {
        heightReady = nav.valid = ekf_initialized = false;
        return;
    }
    fp_quaternion_t q;
    memcpy(&q, estimate.quat_wxyz, sizeof(q));
    setAttitudeWithQuaternion(&q);
    fp_quaternionProducts_t products;
    fp_euler_t e;
    quaternionProducts_of_quaternion(&products, &q);
    fp_euler_of_quaternionProducts(&e, &products);
    memcpy(legacyState+6, e.raw, sizeof(e.raw));
    memcpy(legacyState+9, estimate.accel_bias, sizeof(estimate.accel_bias));
    memcpy(legacyState+12, estimate.gyro_bias, sizeof(estimate.gyro_bias));
    if (nav.source == FLOW_BOOT_WAIT) return;
    memcpy(legacyState, estimate.pos, sizeof(estimate.pos));
    memcpy(legacyState+3, estimate.vel, sizeof(estimate.vel));
    memcpy(nav.pos.A, estimate.pos, sizeof(estimate.pos));
    memcpy(nav.vel.A, estimate.vel, sizeof(estimate.vel));
    setPositionState(nav.pos, nav.vel);
    heightReady = usableZ;
    if (usable && !ekf_initialized && everUsable) ++nav.generation;
    ekf_initialized = usable;
    everUsable |= usable;
    nav.valid = usable && fusedRecently(estimate.horizontal_fuse_us, 50000) && now64 - latestXY <= 50000;
    if (usable) {
        const uint64_t older = estimate.horizontal_fuse_us < estimate.vertical_fuse_us ?
                               estimate.horizontal_fuse_us : estimate.vertical_fuse_us;
        uint64_t oldest = older;
        if (!optical) {
            if (estimate.ev_velocity_fuse_us < oldest) oldest = estimate.ev_velocity_fuse_us;
            if (estimate.ev_yaw_fuse_us < oldest) oldest = estimate.ev_yaw_fuse_us;
        }
        if (oldest != lastAidedHorizon) {
            fusionUs = now64 - (estimate.fusion_horizon_us - oldest);
            lastAidedHorizon = oldest;
        }
        const uint64_t good = latestXY < fusionUs ? latestXY : fusionUs;
        nav.lastGoodUs = (uint32_t)good;
    }
}

void updateEkf(timeUs_t tick)
{
    const uint32_t now = (uint32_t)tick;
    const uint32_t interval = now - prevTick;
    prevTick = now;
    now64 += interval;
    if (resetRequested) {
        discardFilter();
        resetRequested = false;
    }
    if (!estimate.attitude_valid) imuUpdateAttitude(tick);
    if (!interval) return;
    if (interval > 50000 || !acc.isAccelUpdatedAtLeastOnce || !gyroIsCalibrationComplete() || !acc.dev.acc_1G) {
        if (running) discardFilter();
        return;
    }
    if (!gyroSum.duration || !accelSum.duration || now - gyroSum.stamp > 15000 || now - accelSum.stamp > 15000) {
        if (running && now64 - lastPairUs > 50000) discardFilter();
        return;
    }
    if (!configureFilter(requestedSource(), interval) || !gyroSum.duration || !accelSum.duration) return;
    lastPairUs = now64;
    recordRate(gyroSum.stamp, gyroSum.previous[0], gyroSum.previous[1]);
    const uint8_t prevXY = estimate.xy_resets, prevZ = estimate.z_resets, prevQuat = estimate.quat_resets;
    const uint64_t stamp = now64 - (now - gyroSum.stamp);
    if (!ifekf_imu(stamp, gyroSum.integral, gyroSum.duration * 1e-6f,
                   accelSum.integral, accelSum.duration * 1e-6f, clippedAxes)) { discardFilter(); return; }
    debugInput.imuUs = stamp;
    debugInput.gyroDtUs = gyroSum.duration;
    debugInput.accelDtUs = accelSum.duration;
    debugInput.clip = clippedAxes;
    memcpy(debugInput.deltaAngle, gyroSum.integral, sizeof(gyroSum.integral));
    memcpy(debugInput.deltaVelocity, accelSum.integral, sizeof(accelSum.integral));
    gyroSum.duration = accelSum.duration = 0;
    memset(gyroSum.integral, 0, sizeof(gyroSum.integral));
    memset(accelSum.integral, 0, sizeof(accelSum.integral));
    clippedAxes = 0;
    if (now - motionTick >= 20000) {
        motionTick = now;
        airborne = ARMING_FLAG(ARMED) && (airborne || calculateThrottleStatus() != THROTTLE_LOW);
        // Held by hand and disarmed does not establish zero velocity.
        ifekf_motion(stamp, airborne, false);
    }
    if (activeSource == IFEKF_FLOW) submitFlow(now);
    else if (activeSource != IFEKF_WAIT) submitOdometry(now);
    if (!ifekf_read(&estimate)) { discardFilter(); return; }
    if (prevXY != estimate.xy_resets || prevZ != estimate.z_resets || prevQuat != estimate.quat_resets) ++nav.generation;
    publish();
}

