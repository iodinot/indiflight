#include <string.h>
#include "platform.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "flight/policy_observation.h"
#include "flight/visual_feature.h"
#include "column_head.h"
#include "policy_bank.h"
#include "column_shadow.h"

enum { MAX_AGE_US = 200000, TRACE_DEPTH = 5, REQUIRED = POLICY_GYRO_VALID | (15 * POLICY_RPM_VALID_1) };
typedef struct {
    uint32_t observation, exposure, age;
    float rates[3], output[4];
} columnTrace_t;
_Static_assert(sizeof(columnTrace_t) == 40, "wire trace size");

static columnState_t model;
static columnWork_t work;
static columnTrace_t trace[TRACE_DEPTH], pending;
static uint32_t received, previousExposure, startedObs, steps, resets, lastUs, peakUs, cost;
static uint32_t generation, revision, traceCount, writeIndex;
static bool active, working, fixture;
static unsigned slice;

static void stop(void)
{
    if (active) ++resets;
    active = working = false;
    traceCount = writeIndex = 0;
}

void columnShadowBankReset(void)
{
    stop();
    received = previousExposure = startedObs = steps = resets = peakUs = lastUs = 0;
}

bool columnShadowReceive(sbuf_t *in, sbuf_t *out, timeUs_t now)
{
    if (ARMING_FLAG(ARMED) || !policyBankColumnModel() || sbufBytesRemaining(out) < 244 || !visualFeatureReceive(in, out, now)) return false;
    received = visualFeatureLatest()->accepted;
    sbufWriteU32(out, policyBankColumnModel());
    sbufWriteU32(out, steps);
    sbufWriteU32(out, resets);
    sbufWriteU32(out, lastUs);
    sbufWriteU32(out, peakUs);
    sbufWriteU32(out, traceCount);
    sbufWriteU32(out, (active ? 1 : 0) | (fixture ? 2 : 0));
    for (unsigned i = 0; i < traceCount; i++) {
        const unsigned slot = (writeIndex + TRACE_DEPTH - traceCount + i) % TRACE_DEPTH;
        sbufWriteData(out, &trace[slot], sizeof(columnTrace_t));
    }
    return true;
}

bool columnShadowWeights(sbuf_t *in, sbuf_t *out)
{
    if (policyBankColumnManaged() || ARMING_FLAG(ARMED) || sbufBytesRemaining(in) < 4 || sbufBytesRemaining(out) < 12) return false;
    uint32_t offset = sbufReadU32(in);
    uint32_t loaded = columnWeightsLoad(offset, sbufConstPtr(in), sbufBytesRemaining(in));
    sbufWriteU32(out, columnWeightsCrc());
    sbufWriteU32(out, loaded);
    sbufWriteU32(out, columnWeightsReady());
    return true;
}

bool columnShadowCheck(timeUs_t now, timeDelta_t sinceLastRun)
{
    (void)sinceLastRun;
    if (!received) return false;
    const visualFeature_t *f = visualFeatureLatest();
    const policyObservation_t *o = policyObservationLatest();
    if (ARMING_FLAG(ARMED) || !f || f->accepted != received || (uint32_t)(now-f->receivedAtUs) > MAX_AGE_US ||
        f->ageAtSendUs > MAX_AGE_US-(uint32_t)(now-f->receivedAtUs)) return true;
    return o && (working || o->sequence != startedObs);
}

void columnShadowRun(timeUs_t now)
{
    const visualFeature_t *f = visualFeatureLatest();
    const policyObservation_t *o = policyObservationLatest();
    uint32_t elapsed = f ? (uint32_t)(now-f->receivedAtUs) : UINT32_MAX;
    if (ARMING_FLAG(ARMED) || !f || f->accepted != received || elapsed > MAX_AGE_US || f->ageAtSendUs > MAX_AGE_US-elapsed) {
        stop();
        received = 0;
        return;
    }
    if (!o) return;
    const bool useFixture = !(o->flags & POLICY_EKF_VALID);
    if ((o->flags & REQUIRED) != REQUIRED || o->motorCount != 4 ||
        (!useFixture && (!(o->flags & POLICY_GOAL_LATCHED) || (o->flags & POLICY_EKF_COASTING))) ||
        (uint32_t)(now-o->sampledAt) >= 15000) {
        stop();
        startedObs = o->sequence;
        return;
    }
    if (working && startedObs != o->sequence) stop();
    const timeUs_t start = micros();
    if (!working) {
        if (active && (o->sequence-startedObs != 1 || o->goalGeneration != generation ||
                       o->goalRevision != revision || fixture != useFixture)) stop();
        if (!active) {
            columnReset(&model);
            traceCount = writeIndex = 0;
        }
        float observation[16];
        memcpy(observation, o->values, sizeof(observation));
        if (useFixture) {
            memset(observation, 0, 9*sizeof(float));
            observation[8] = 1;
        }
        pending.observation = startedObs = o->sequence;
        pending.exposure = f->sequence;
        pending.age = elapsed + f->ageAtSendUs;
        memcpy(pending.rates, observation+9, sizeof(pending.rates));
        columnBegin(&work, &model, observation, f->values, !active || f->sequence != previousExposure, pending.age * 1e-6f);
        generation = o->goalGeneration;
        revision = o->goalRevision;
        fixture = useFixture;
        working = active = true;
        cost = micros()-start;
        slice = work.fresh ? 0 : 8;
        return;
    }
    if (!columnSlice(&work, &model, slice++)) {
        stop();
        return;
    }
    cost += micros()-start;
    if (slice < COLUMN_SLICES) return;
    previousExposure = pending.exposure;
    memcpy(pending.output, model.command, sizeof(pending.output));
    trace[writeIndex] = pending;
    writeIndex = (writeIndex+1) % TRACE_DEPTH;
    if (traceCount < TRACE_DEPTH) traceCount++;
    steps++;
    lastUs = cost;
    if (cost > peakUs) peakUs = cost;
    working = false;
}
