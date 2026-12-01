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
static uint32_t bootTimeUs;
#define EXTERNAL_STARTUP_US 90000000u
static float originHeight, previousHeight, previousRollRate, previousPitchRate;

void flowPositionInit(uint32_t now)
{
    state = (flowPosition_t){0};
    haveFrame = warming = windowExpired = false;
    bootTimeUs = now;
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
    float rollRate, float pitchRate)
{
    finishStartupWindow(now);
    if (state.source != FLOW_BOOT_FLOW && !(state.source == FLOW_BOOT_WAIT && windowExpired)) {
        return;
    }
    if (!attitudeReady || (uint32_t)(now - state.lastGoodUs) > MAX_AGE_US) {
        state.valid = warming = false;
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
    if (!attitudeReady || (flags & needed) != needed || !sensor->range.quality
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
    if (!warming) {
        originHeight = height;
        state.pos = state.vel = (fp_vector_t){0};
        warming = true;
    }
    if (continuous) {
        // The range derivative supplies world vertical speed. Complete the
        // missing body-Z velocity before rotating the tangential components.
        const float alpha = dt / (.07f + dt);
        const float vz = (previousHeight - height) / dt;
        const float bodyDown = (vz - r->m[2][0]*forward - r->m[2][1]*right) / down;
        for (unsigned i = 0; i < 3; i++) {
            const float v = i == 2 ? vz : r->m[i][0]*forward + r->m[i][1]*right + r->m[i][2]*bodyDown;
            state.vel.A[i] += alpha * (v - state.vel.A[i]);
            if (i < 2) {
                state.pos.A[i] += dt*v;
            }
        }
        if (warmupUs < WARMUP_US) {
            warmupUs += flow->intervalUs;
        }
    } else if (!state.valid) {
        warmupUs = 0;
    }
    state.pos.V.Z = originHeight - height;
    state.lastGoodUs = previousUs = flow->receivedAtUs;
    previousHeight = height;
    previousRollRate = rollRate;
    previousPitchRate = pitchRate;
    state.valid = warmupUs >= WARMUP_US;
    if (state.valid && state.source == FLOW_BOOT_WAIT) {
        state.source = FLOW_BOOT_FLOW;
    }
}
#endif
