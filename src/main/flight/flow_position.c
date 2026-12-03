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
// Optical corrections remove low-frequency inertial drift. A measurement
// must not inject the equivalent of an unobserved large acceleration.
#define MAX_FLOW_CORRECTION_MPS2 2.f
#define HEIGHT_VAR (.025f * .025f)
// Continuous white acceleration noise density squared, in m^2/s^3.
#define ACCEL_NOISE_PSD 2.25f
static uint32_t bootTimeUs;
#define EXTERNAL_STARTUP_US 90000000u
static float originHeight;
static bool heightTracking, rangeQualified, rangeSeen;
static uint32_t lastRangeUs, seenRangeUs, rangeStartUs;

// Calibration against Goku placed the centre of a nominal 10 ms optical
// integration 10 ms before receipt. Store rates on the FC clock; each packet
// provides its own interval, but has no exposure timestamp.
#define FLOW_END_LAG_US 5000u
#define FLOW_TIMING_MARGIN_US 10000u
#define RATE_HISTORY_SIZE 32
#define MAX_RATE_GAP_US 12000u
typedef struct { uint32_t time; float p, q; } flowRateSample_t;
static flowRateSample_t rates[RATE_HISTORY_SIZE];
static unsigned rateHead, rateCount;

static void recordRate(uint32_t now, float p, float q)
{
    if (!isfinite(p) || !isfinite(q)) {
        rateCount = 0;
        return;
    }
    if (rateCount && rates[rateHead].time == now) {
        return;
    }
    if (rateCount && now - rates[rateHead].time > MAX_RATE_GAP_US) {
        rateCount = 0;
    }
    rateHead = (rateHead + 1u) % RATE_HISTORY_SIZE;
    rates[rateHead] = (flowRateSample_t){now, p, q};
    if (rateCount < RATE_HISTORY_SIZE) {
        ++rateCount;
    }
}

// Integrate the linearly interpolated gyro over exactly the delayed optical
// window. The rate span estimates sensitivity to uncertainty in its timing.
static bool opticalWindowRates(uint32_t now, const mtf01pSample_t *flow,
    float *meanP, float *meanQ, float *rateSpanSquared)
{
    const uint32_t endAge = now - flow->receivedAtUs + FLOW_END_LAG_US;
    const uint32_t startAge = endAge + flow->intervalUs;
    float integralP = 0.f, integralQ = 0.f;
    float minP = INFINITY, maxP = -INFINITY, minQ = INFINITY, maxQ = -INFINITY;
    const uint32_t earliest = startAge + FLOW_TIMING_MARGIN_US;
    const uint32_t latest = endAge > FLOW_TIMING_MARGIN_US ? endAge - FLOW_TIMING_MARGIN_US : 0;
    bool covered = false;
    unsigned i = rateHead;
    for (unsigned n = 1; n < rateCount; ++n) {
        const flowRateSample_t newer = rates[i];
        i = (i + RATE_HISTORY_SIZE - 1u) % RATE_HISTORY_SIZE;
        const flowRateSample_t older = rates[i];
        const uint32_t a = now - newer.time, b = now - older.time;
        if (a >= earliest) {
            break;
        }
        if (b > latest) {
            // Timing was calibrated on a 10 ms grid. Include the neighbouring
            // frame when bounding rotation sensitivity near a rate extremum.
            minP = fminf(minP, fminf(older.p, newer.p));
            maxP = fmaxf(maxP, fmaxf(older.p, newer.p));
            minQ = fminf(minQ, fminf(older.q, newer.q));
            maxQ = fmaxf(maxQ, fmaxf(older.q, newer.q));
        }
        if (a >= startAge || b <= endAge) {
            continue;
        }
        const uint32_t lo = a > endAge ? a : endAge;
        const uint32_t hi = b < startAge ? b : startAge;
        // Midpoint of a linear segment equals its average.
        const float midpoint = (.5f * ((hi - a) + (lo - a))) / (b - a);
        integralP += (newer.p + midpoint * (older.p - newer.p)) * (hi - lo);
        integralQ += (newer.q + midpoint * (older.q - newer.q)) * (hi - lo);
        if (b >= startAge) {
            covered = true;
        }
    }
    if (covered) {
        *meanP = integralP / flow->intervalUs;
        *meanQ = integralQ / flow->intervalUs;
        *rateSpanSquared = sq(maxP - minP) + sq(maxQ - minQ);
    }
    return covered;
}

void flowPositionInit(uint32_t now)
{
    state = (flowPosition_t){0};
    haveFrame = warming = windowExpired = false;
    originSet = propagating = qualified = heightTracking = false;
    rangeQualified = rangeSeen = false;
    estimateTimeUs = lastQualifiedUs = bootTimeUs = now;
    for (unsigned i = 0; i < 3; ++i) {
        cov[i] = (axisCovariance_t){ .pp = HEIGHT_VAR, .vv = 1.f };
    }
    warmupUs = rateHead = rateCount = 0;
}

const flowPosition_t *flowPositionGet(void)
{
    return &state;
}

bool flowPositionHeightFresh(uint32_t now)
{
    return state.source == FLOW_BOOT_FLOW && heightTracking && rangeQualified && now - lastRangeUs <= MAX_AGE_US;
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

static void predictAxis(unsigned i, float accel, float dt)
{
    const float dt2 = dt * dt;
    axisCovariance_t *c = &cov[i];
    state.pos.A[i] += state.vel.A[i] * dt + .5f * accel * dt2;
    state.vel.A[i] += accel * dt;
    c->pp += 2.f * dt * c->pv + dt2 * c->vv + ACCEL_NOISE_PSD * dt2 * dt / 3.f;
    c->pv += dt * c->vv + .5f * ACCEL_NOISE_PSD * dt2;
    c->vv += ACCEL_NOISE_PSD * dt;
}

static void correctVelocity(unsigned axis, float measured, float measurementVar)
{
    axisCovariance_t *c = &cov[axis];
    const float variance = c->vv + measurementVar;
    const float kp = c->pv / variance, kv = c->vv / variance;
    const float innovation = measured - state.vel.A[axis];
    state.pos.A[axis] += kp * innovation;
    state.vel.A[axis] += kv * innovation;
    c->pp = fmaxf(0.f, c->pp - kp * c->pv);
    c->pv *= measurementVar / variance;
    c->vv *= measurementVar / variance;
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

// Accept a range packet once, independently of the optical frame cadence.
// After an unobservable gap a new datum can re-seed Z in the original local frame.
static bool updateRange(uint32_t stamp, float height)
{
    if (rangeSeen && seenRangeUs == stamp) {
        return heightTracking && lastRangeUs == stamp;
    }
    rangeSeen = true;
    seenRangeUs = stamp;
    if (!heightTracking) {
        state.pos.V.Z = originHeight - height;
        state.vel.V.Z = 0.f;
        cov[2] = (axisCovariance_t){ .pp = HEIGHT_VAR, .vv = 1.f };
        heightTracking = true;
        rangeStartUs = stamp;
    } else {
        const float z = originHeight - height;
        if (sq(z - state.pos.V.Z) > 25.f * (cov[2].pp + HEIGHT_VAR)) {
            return false;
        }
        correctHeight(z);
    }
    if (stamp - lastRangeUs > MAX_AGE_US) {
        rangeStartUs = stamp;
        rangeQualified = false;
    }
    if (stamp - rangeStartUs >= WARMUP_US) {
        rangeQualified = true;
    }
    lastRangeUs = stamp;
    return true;
}

static void finishStartupWindow(uint32_t now)
{
    if (now - bootTimeUs >= EXTERNAL_STARTUP_US) {
        windowExpired = true;
    }
}

bool flowPositionPrefer(flowBootSource_e source)
{
    if (source <= FLOW_BOOT_WAIT || source > FLOW_BOOT_MICOVIO) {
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

bool flowPositionSelectMico(uint32_t now)
{
    finishStartupWindow(now);
    if (state.source == FLOW_BOOT_WAIT && (state.preferred == FLOW_BOOT_MICOVIO || windowExpired)) {
        state.source = FLOW_BOOT_MICOVIO;
    }
    return state.source == FLOW_BOOT_MICOVIO;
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
    recordRate(now, rollRate, pitchRate);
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
    const float dtImu = elapsedUs * 1e-6f;
    if (propagating) {
        predictAxis(0, accelNed->V.X, dtImu);
        predictAxis(1, accelNed->V.Y, dtImu);
    }
    if (!imuReady || elapsedUs > MAX_AGE_US || now - lastRangeUs > MAX_COAST_US) {
        heightTracking = rangeQualified = false;
    }
    if (heightTracking) {
        predictAxis(2, accelNed->V.Z, dtImu);
    }
    const float down = r->m[2][2];
    const float range = sensor->range.value[0] * .001f;
    const float height = range * down;
    const bool rangeUsable = imuReady && (flags & MTF01P_RANGE_VALID) && sensor->range.quality
        && now - sensor->range.receivedAtUs <= MAX_AGE_US && down >= MIN_COS_TILT && down <= 1.0001f;
    const bool rangeAccepted = rangeUsable && (!originSet || updateRange(sensor->range.receivedAtUs, height));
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
    const uint8_t needed = MTF01P_FLOW_FRESH | MTF01P_FLOW_INTERVAL_OK
        | MTF01P_FLOW_QUALITY_OK | MTF01P_FLOW_RANGE_OK;
    if (!rangeAccepted || (flags & needed) != needed || now - flow->receivedAtUs > MAX_AGE_US
        || flow->intervalUs < 4000 || flow->intervalUs > 25000 || !isfinite(rollRate) || !isfinite(pitchRate)) {
        return;
    }
    const uint32_t elapsed = flow->receivedAtUs - previousUs;
    const bool continuous = warming && adjacent && elapsed == flow->intervalUs;
    previousUs = flow->receivedAtUs;
    warming = true;
    float p, q, spanSquared;
    if (!continuous || !opticalWindowRates(now, flow, &p, &q, &spanSquared)) {
        if (!state.valid) {
            warmupUs = 0;
        }
        return;
    }
    const float dt = flow->intervalUs * 1e-6f;
    const float fx = flow->value[0] / dt - (545.68f*p - 17.40f*q);
    const float fy = flow->value[1] / dt - (6.04f*p + 497.58f*q);
    const float forward = range * (-.000206916f*fx + .002047962f*fy);
    const float right = range * (-.001945208f*fx - .000077862f*fy);
    if (!(forward*forward + right*right <= sq(MAX_TRANSLATION_RATE*range))) {
        return;
    }
    // Range and optical packets are asynchronous. Z velocity is already in local NED.
    const float vz = heightTracking ? state.vel.V.Z : 0.f;
    const float bodyDown = (vz - r->m[2][0]*forward - r->m[2][1]*right) / down;
    float measured[2];
    for (unsigned i = 0; i < 2; ++i) {
        measured[i] = r->m[i][0]*forward + r->m[i][1]*right + r->m[i][2]*bodyDown;
    }
    // Timing uncertainty during rotation grows into metric velocity uncertainty
    // in proportion to slant range. Use half the peak-to-peak rate variation
    // in the timestamp uncertainty window as the rate error scale.
    const float rotationVar = .25f * range * range * spanSquared;
    const float measurementVar = FLOW_VELOCITY_VAR + rotationVar;
    // An uncertain observation must not establish a new local origin/velocity.
    if (!qualified && rotationVar > sq(.5f)) {
        warmupUs = 0;
        return;
    }
    // Use angular uncertainty in the innovation test only on an established
    // track. Acquisition and recovery must agree with the inertial prior.
    if (propagating) {
        float nis = 0.f;
        for (unsigned i = 0; i < 2; ++i) {
            const float gateVar = state.valid ? measurementVar : FLOW_VELOCITY_VAR;
            nis += sq(measured[i] - state.vel.A[i]) / (cov[i].vv + gateVar);
        }
        if (!(nis <= 25.f)) {
            warmupUs = 0;
            return;
        }
    }
    if (!originSet) {
        originHeight = height;
        originSet = true;
        updateRange(sensor->range.receivedAtUs, height);
    }
    const bool continuing = propagating;
    if (!propagating) {
        ++state.generation;  // Motion during an unbridged gap is unobservable.
        // There is no horizontal position observation after an unbridged gap.
        // Restart the velocity prior at rest with high uncertainty, retaining XY.
        for (unsigned i = 0; i < 2; ++i) {
            state.vel.A[i] = 0.f;
            cov[i].pv = 0.f;
            cov[i].vv = 1.f;
        }
        propagating = true;
    }
    float updateVar = measurementVar;
    if (continuing && rotationVar > FLOW_VELOCITY_VAR) {
        // Both horizontal axes use the same effective observation variance.
        // Bound the correction vector per optical interval and update the
        // covariance with the actual gain used, including after a missed frame.
        const float dv = sqrtf(sq(measured[0]-state.vel.V.X) + sq(measured[1]-state.vel.V.Y));
        const float maxPrior = fmaxf(cov[0].vv, cov[1].vv);
        updateVar = fmaxf(updateVar, maxPrior * (dv / (MAX_FLOW_CORRECTION_MPS2 * dt) - 1.f));
    }
    for (unsigned i = 0; i < 2; ++i) {
        correctVelocity(i, measured[i], updateVar);
    }
    if (warmupUs < WARMUP_US) {
        warmupUs += flow->intervalUs;
    }
    state.lastGoodUs = flow->receivedAtUs;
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
