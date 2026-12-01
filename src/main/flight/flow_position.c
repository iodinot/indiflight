// SPDX-License-Identifier: GPL-3.0-or-later
#include "platform.h"
#ifdef USE_FLOW_COLD_START
#include <math.h>
#include "flight/flow_position.h"

#define MAX_AGE_US 50000u
#define WARMUP_US 200000u
#define MIN_COS_TILT 0.7f
// MicoAir specifies 7 m/s at 1 m. Apply that angular envelope to the tangential speed.
#define MAX_TRANSLATION_RATE 7.f

static flowPosition_t state;
static uint32_t lastFrame, previousUs, warmupUs;
static bool haveFrame, warming, windowExpired;
// Local position and velocity are estimated independently on each NED axis.
typedef struct { float pp, pv, vv; } axisCovariance_t;
static axisCovariance_t cov[3];
static bool originSet, propagating, qualified;
static uint32_t estimateTimeUs, lastQualifiedUs;
#define MAX_COAST_US 250000u
#define REACQUIRE_US 30000u
#define FLOW_VELOCITY_VAR (.12f * .12f)
#define HEIGHT_VAR (.025f * .025f)
// Continuous white acceleration noise density squared, in m^2/s^3.
#define ACCEL_NOISE_PSD 2.25f
static uint32_t bootTimeUs;
#define EXTERNAL_STARTUP_US 90000000u
static float originHeight, previousHeight, previousRollRate, previousPitchRate;

void flowPositionInit(uint32_t now)
{
    state = (flowPosition_t){0};
    haveFrame = warming = windowExpired = false;
    originSet = propagating = qualified = false;
    estimateTimeUs = lastQualifiedUs = bootTimeUs = now;
    for (unsigned i = 0; i < 3; ++i) {
        cov[i] = (axisCovariance_t){ .pp = HEIGHT_VAR, .vv = 1.f };
    }
    warmupUs = 0;
}

const flowPosition_t *flowPositionGet(void)
{
    return &state;
}

bool flowPositionFresh(uint32_t now)
{
    return state.source == FLOW_BOOT_FLOW && state.valid && (uint32_t)(now - state.lastGoodUs) <= MAX_AGE_US;
}

bool flowPositionUsable(uint32_t now)
{
    return state.source == FLOW_BOOT_FLOW && qualified && propagating &&
        (uint32_t)(now - lastQualifiedUs) <= MAX_COAST_US;
}

static void predict(const fp_vector_t *accel, float dt)
{
    const float dt2 = dt * dt;
    for (unsigned i = 0; i < 3; i++) {
        axisCovariance_t *c = &cov[i];
        state.pos.A[i] += state.vel.A[i] * dt + .5f * accel->A[i] * dt2;
        state.vel.A[i] += accel->A[i] * dt;
        c->pp += 2.f * dt * c->pv + dt2 * c->vv + ACCEL_NOISE_PSD * dt2 * dt / 3.f;
        c->pv += dt * c->vv + .5f * ACCEL_NOISE_PSD * dt2;
        c->vv += ACCEL_NOISE_PSD * dt;
    }
}

static void correctVelocity(unsigned axis, float measured)
{
    axisCovariance_t *c = &cov[axis];
    const float variance = c->vv + FLOW_VELOCITY_VAR;
    const float kp = c->pv / variance, kv = c->vv / variance;
    const float innovation = measured - state.vel.A[axis];
    state.pos.A[axis] += kp * innovation;
    state.vel.A[axis] += kv * innovation;
    c->pp = fmaxf(0.f, c->pp - kp * c->pv);
    c->pv *= FLOW_VELOCITY_VAR / variance;
    c->vv *= FLOW_VELOCITY_VAR / variance;
}

static void correctHeight(float z)
{
    axisCovariance_t *c = &cov[2];
    const float variance = c->pp + HEIGHT_VAR;
    const float kp = c->pp / variance, kv = c->pv / variance;
    const float innovation = z - state.pos.V.Z;
    state.pos.V.Z += kp * innovation;
    state.vel.V.Z += kv * innovation;
    c->vv = fmaxf(0.f, c->vv - kv * c->pv);
    c->pv *= HEIGHT_VAR / variance;
    c->pp *= HEIGHT_VAR / variance;
}

static void finishStartupWindow(uint32_t now)
{
    if (now - bootTimeUs >= EXTERNAL_STARTUP_US) {
        windowExpired = true;
    }
}

bool flowPositionPrefer(flowBootSource_e source)
{
    if (source <= FLOW_BOOT_WAIT || source > FLOW_BOOT_FLOW) {
        return false;
    }
    if (state.preferred == FLOW_BOOT_WAIT && (state.source == FLOW_BOOT_WAIT || state.source == source)) {
        state.preferred = source;
        if (source == FLOW_BOOT_FLOW) {
            state.source = source;
        }
    }
    return state.preferred == source;
}

// A selected source remains selected through outages, disarm and USB reconnection.
bool flowPositionSelect(flowBootSource_e source, uint32_t now)
{
    finishStartupWindow(now);
    if (source <= FLOW_BOOT_WAIT || source > FLOW_BOOT_FLOW) {
        return false;
    }
    if (state.source == FLOW_BOOT_WAIT) {
        if (state.preferred != FLOW_BOOT_WAIT && source != state.preferred) {
            return false;
        }
        state.source = source;
    }
    return state.source == source;
}

void flowPositionUpdate(uint32_t now, bool attitudeReady,
    const mtf01pStatus_t *sensor, uint8_t flags, const fp_rotationMatrix_t *r,
    float rollRate, float pitchRate, const fp_vector_t *accelNed)
{
    finishStartupWindow(now);
    if (state.source != FLOW_BOOT_FLOW && !(state.source == FLOW_BOOT_WAIT && windowExpired)) {
        return;
    }
    const uint32_t elapsedUs = now - estimateTimeUs;
    estimateTimeUs = now;
    const bool imuReady = attitudeReady && isfinite(accelNed->V.X) &&
        isfinite(accelNed->V.Y) && isfinite(accelNed->V.Z);
    if (!imuReady || elapsedUs > MAX_AGE_US ||
        (qualified && now - lastQualifiedUs > MAX_COAST_US) ||
        (propagating && now - state.lastGoodUs > MAX_COAST_US)) {
        propagating = qualified = false;
        state.valid = warming = false;
        warmupUs = 0;
    }
    if (propagating) {
        predict(accelNed, elapsedUs * 1e-6f);
    }
    if (now - previousUs > MAX_AGE_US) {
        warming = false;
    }
    if (state.valid && now - state.lastGoodUs > MAX_AGE_US) {
        state.valid = false;
        warmupUs = 0;
    }
    const mtf01pSample_t *flow = &sensor->flow;
    if (haveFrame && flow->frames == lastFrame) {
        return;
    }
    const bool adjacent = haveFrame && (uint32_t)(flow->frames - lastFrame) == 1u;
    haveFrame = true;
    lastFrame = flow->frames;
    const float down = r->m[2][2];
    const uint8_t needed = MTF01P_RANGE_VALID | MTF01P_FLOW_FRESH | MTF01P_FLOW_INTERVAL_OK
        | MTF01P_FLOW_QUALITY_OK | MTF01P_FLOW_RANGE_OK;
    if (!imuReady || (flags & needed) != needed || !sensor->range.quality
        || now - sensor->range.receivedAtUs > MAX_AGE_US || now - flow->receivedAtUs > MAX_AGE_US
        || flow->intervalUs < 4000 || flow->intervalUs > 25000 || !(down >= MIN_COS_TILT)
        || !isfinite(rollRate) || !isfinite(pitchRate)) {
        return;
    }
    const float range = sensor->range.value[0] * .001f;
    const float height = range * down;
    const uint32_t elapsed = flow->receivedAtUs - previousUs;
    const bool continuous = warming && adjacent && elapsed == flow->intervalUs;
    // Calibrated at Sparrone0's IMU against Goku, using raw per-frame counts
    // and FRD angular rate in rad/s. Use the preceding rate for the flow latency.
    const float p = continuous ? previousRollRate : rollRate;
    const float q = continuous ? previousPitchRate : pitchRate;
    const float dt = flow->intervalUs * 1e-6f;
    const float fx = flow->value[0] / dt - (545.68f*p - 17.40f*q);
    const float fy = flow->value[1] / dt - (6.04f*p + 497.58f*q);
    const float forward = range * (-.000206916f*fx + .002047962f*fy);
    const float right = range * (-.001945208f*fx - .000077862f*fy);
    if (!(forward*forward + right*right <= sq(MAX_TRANSLATION_RATE*range))) {
        return;
    }
    if (!continuous) {
        // Prime timing for an adjacent pair. An isolated frame supplies no new velocity.
        previousUs = flow->receivedAtUs;
        previousHeight = height;
        previousRollRate = rollRate;
        previousPitchRate = pitchRate;
        warming = true;
        if (!state.valid) {
            warmupUs = 0;
        }
        return;
    }
    const float vz = (previousHeight - height) / dt;
    const float bodyDown = (vz - r->m[2][0]*forward - r->m[2][1]*right) / down;
    float measured[2];
    for (unsigned i = 0; i < 2; ++i) {
        measured[i] = r->m[i][0]*forward + r->m[i][1]*right + r->m[i][2]*bodyDown;
    }
    // While coasting, require recovered observations to agree with the inertial track.
    if (qualified && !state.valid) {
        const float dz = originHeight - height - state.pos.V.Z;
        if (dz*dz > 25.f * (cov[2].pp + HEIGHT_VAR)) {
            return;
        }
        for (unsigned i = 0; i < 2; ++i) {
            const float dv = measured[i] - state.vel.A[i];
            if (dv*dv > 25.f * (cov[i].vv + FLOW_VELOCITY_VAR)) {
                return;
            }
        }
    }
    if (!originSet) {
        originHeight = height;
        originSet = true;
    }
    if (!propagating) {
        ++state.generation;  // Motion during an unbridged gap is unobservable.
        // There is no horizontal position observation after an unbridged gap.
        // Restart the velocity prior at rest with high uncertainty, retaining XY.
        for (unsigned i = 0; i < 3; ++i) {
            state.vel.A[i] = 0.f;
            cov[i].pv = 0.f;
            cov[i].vv = 1.f;
        }
        state.pos.V.Z = originHeight - height;
        cov[2].pp = HEIGHT_VAR;
        propagating = true;
    }
    correctHeight(originHeight - height);
    for (unsigned i = 0; i < 2; ++i) {
        correctVelocity(i, measured[i]);
    }
    if (warmupUs < WARMUP_US) {
        warmupUs += flow->intervalUs;
    }
    state.lastGoodUs = previousUs = flow->receivedAtUs;
    previousHeight = height;
    previousRollRate = rollRate;
    previousPitchRate = pitchRate;
    state.valid = warmupUs >= (qualified ? REACQUIRE_US : WARMUP_US);
    if (state.valid) {
        qualified = true;
        lastQualifiedUs = state.lastGoodUs;
    }
    if (state.valid && state.source == FLOW_BOOT_WAIT) {
        state.source = FLOW_BOOT_FLOW;
    }
}
#endif
