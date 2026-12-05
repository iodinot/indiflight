// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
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

