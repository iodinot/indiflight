#include <string.h>
#include "platform.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "flight/policy_observation.h"
#include "flight/visual_feature.h"
#include "column_head.h"
#include "policy_bank.h"
#include "column_shadow.h"

enum { MAX_AGE_US = 200000, TRACE_DEPTH = 5 };
typedef struct {
    uint32_t observation, exposure, age;
    float rates[3], output[4];
} columnTrace_t;
_Static_assert(sizeof(columnTrace_t) == 40, "wire trace size");

static columnState_t model;
static columnWork_t work;
static columnTrace_t trace[TRACE_DEPTH], pending;
static uint32_t received, steps, resets, previousExposure, lastUs, peakUs;
static timeUs_t pendingExpiry, outputExpiry;
static unsigned traceCount, writeIndex, slice;
static bool haveOutput;

void columnPolicyReset(void)
{
    if (haveOutput) ++resets;
    haveOutput = false;
    traceCount = writeIndex = 0;
    columnReset(&model);
}

void columnShadowBankReset(void)
{
    columnPolicyReset();
    received = steps = resets = lastUs = peakUs = 0;
}

bool columnShadowReceive(sbuf_t *in, sbuf_t *out, timeUs_t now)
{
    if (policyBankRoute() != POLICY_COLUMN || !policyBankColumnModel() ||
        sbufBytesRemaining(out) < 244 || !visualFeatureReceive(in, out, now)) return false;
    received = visualFeatureLatest()->accepted;
    sbufWriteU32(out, policyBankColumnModel());
    sbufWriteU32(out, steps);
    sbufWriteU32(out, resets);
    sbufWriteU32(out, lastUs);
    sbufWriteU32(out, peakUs);
    sbufWriteU32(out, traceCount);
    sbufWriteU32(out, columnOutputFresh(now) ? 1 : 0);
    for (unsigned i = 0; i < traceCount; ++i) {
        sbufWriteData(out, &trace[(writeIndex + TRACE_DEPTH - traceCount + i) % TRACE_DEPTH], sizeof(columnTrace_t));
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

bool columnFeatureFresh(timeUs_t now)
{
    const visualFeature_t *f = visualFeatureLatest();
    if (!received || !f || f->accepted != received) return false;
    uint32_t elapsed = now - f->receivedAtUs;
    if (elapsed >= MAX_AGE_US || f->ageAtSendUs >= MAX_AGE_US - elapsed) {
        received = 0;
        return false;
    }
    return true;
}

bool columnOutputFresh(timeUs_t now)
{
    return haveOutput && cmpTimeUs(outputExpiry, now) > 0;
}

bool columnPolicyBegin(const policyObservation_t *obs, timeUs_t now, bool reference)
{
    static const float refObs[16] = { [8] = 1.0f };
    static const float refFeature[48] = {0};
    if (reference) {
        columnReset(&model);
        columnBegin(&work, &model, refObs, refFeature, true, .021f);
    } else {
        if (!columnFeatureFresh(now)) return false;
        const visualFeature_t *f = visualFeatureLatest();
        pending.observation = obs->sequence;
        pending.exposure = f->sequence;
        pending.age = (uint32_t)(now - f->receivedAtUs) + f->ageAtSendUs;
        pendingExpiry = now + (MAX_AGE_US - pending.age);
        memcpy(pending.rates, obs->values + 9, sizeof(pending.rates));
        columnBegin(&work, &model, obs->values, f->values, !haveOutput || f->sequence != previousExposure, pending.age * 1e-6f);
    }
    slice = work.fresh ? 0 : 8;
    return true;
}

bool columnPolicyContinue(float command[4], bool *finished)
{
    if (slice == 8 && policyBankColumnDirect()) slice = 16;
    if (!columnSlice(&work, &model, slice++)) return false;
    *finished = slice == COLUMN_SLICES;
    if (*finished) memcpy(command, model.command, sizeof(model.command));
    return true;
}

void columnPolicyPublish(uint32_t cost)
{
    outputExpiry = pendingExpiry;
    previousExposure = pending.exposure;
    memcpy(pending.output, model.command, sizeof(pending.output));
    trace[writeIndex] = pending;
    writeIndex = (writeIndex + 1) % TRACE_DEPTH;
    if (traceCount < TRACE_DEPTH) ++traceCount;
    ++steps;
    lastUs = cost;
    if (cost > peakUs) peakUs = cost;
    haveOutput = true;
}
