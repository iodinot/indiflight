// SPDX-License-Identifier: GPL-3.0-or-later
#include <math.h>
#include <string.h>

#include "platform.h"
#include "common/maths.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "flight/policy_observation.h"
#include "flight/policy_shadow.h"
#include "flight/sparrone0_policy.h"

#include "sparrone0_policy_references.inc"

enum {
    SHADOW_WIRE_SIZE = 56,
    SHADOW_REFERENCE_DONE = 1 << 0,
    SHADOW_REFERENCE_PASS = 1 << 1,
    SHADOW_OUTPUT_VALID = 1 << 2,
    SHADOW_ARMED = 1 << 3,
    SHADOW_INPUT_VALID = 1 << 4,
    SHADOW_INFERENCE_ERROR = 1 << 5,
    SHADOW_REQUIRED_INPUTS = POLICY_EKF_VALID | POLICY_GOAL_LATCHED | POLICY_GYRO_VALID
        | POLICY_RPM_VALID_1 | (POLICY_RPM_VALID_1 << 1) | (POLICY_RPM_VALID_1 << 2)
        | (POLICY_RPM_VALID_1 << 3),
};

static sparrone0PolicyState_t model;
static unsigned referenceStep;
static bool referenceFailed;
static float referenceCommandError, referenceHiddenError;
static uint32_t referencePeakUs;

static bool processed, recurrent, inputValid, outputValid, inferenceError;
static uint32_t sequence, generation, lastRuntimeUs, peakRuntimeUs, outputCount, resetCount;
static timeUs_t sampledAt;
static float command[SPARRONE0_COMMAND_SIZE];

static void checkReference(void)
{
    const timeUs_t start = micros();
    float action[SPARRONE0_COMMAND_SIZE];
    if (sparrone0PolicyStep(&model, referenceObservation[referenceStep], action)) {
        for (unsigned i = 0; i < SPARRONE0_COMMAND_SIZE; i++) {
            referenceCommandError = MAX(referenceCommandError, fabsf(action[i] - referenceCommand[referenceStep][i]));
        }
        for (unsigned i = 0; i < SPARRONE0_HIDDEN_SIZE; i++) {
            referenceHiddenError = MAX(referenceHiddenError, fabsf(model.hidden[i] - referenceHidden[referenceStep][i]));
        }
    } else {
        referenceFailed = true;
    }
    referenceFailed |= MAX(referenceCommandError, referenceHiddenError) > referenceTolerance;
    const uint32_t runtime = micros() - start;
    referencePeakUs = MAX(referencePeakUs, runtime);
    if (++referenceStep == ARRAYLEN(referenceObservation)) {
        sparrone0PolicyReset(&model);
    }
}

bool policyShadowCheck(timeUs_t now, timeDelta_t sinceLastRun)
{
    UNUSED(now);
    UNUSED(sinceLastRun);
    const policyObservation_t *obs = policyObservationLatest();
    return !ARMING_FLAG(ARMED) && obs && (!processed || obs->sequence != sequence);
}

void policyShadowRun(timeUs_t now)
{
    const policyObservation_t *obs = policyObservationLatest();
    if (!obs || ARMING_FLAG(ARMED) || (processed && obs->sequence == sequence)) {
        return;
    }
    const bool contiguous = recurrent && obs->goalGeneration == generation
        && (uint32_t)(obs->sequence - sequence) == 1
        && (timeUs_t)(obs->sampledAt - sampledAt) < 15000U;
    sequence = obs->sequence;
    sampledAt = obs->sampledAt;
    generation = obs->goalGeneration;
    processed = true;
    outputValid = false;
    inputValid = obs->motorCount == SPARRONE0_COMMAND_SIZE
        && (obs->flags & SHADOW_REQUIRED_INPUTS) == SHADOW_REQUIRED_INPUTS
        && cmpTimeUs(now, sampledAt) < 10000;

    if (referenceStep < ARRAYLEN(referenceObservation)) {
        checkReference();
        return;
    }
    if ((!inputValid || !contiguous) && recurrent) {
        sparrone0PolicyReset(&model);
        recurrent = false;
        resetCount++;
    }
    if (!inputValid || referenceFailed) {
        return;
    }

    const timeUs_t start = micros();
    outputValid = sparrone0PolicyStep(&model, obs->values, command);
    lastRuntimeUs = micros() - start;
    peakRuntimeUs = MAX(peakRuntimeUs, lastRuntimeUs);
    inferenceError = !outputValid;
    if (outputValid) {
        recurrent = true;
        outputCount++;
    } else {
        sparrone0PolicyReset(&model);
        recurrent = false;
        resetCount++;
    }
}

static void writeFloat(sbuf_t *out, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    sbufWriteU32(out, bits);
}

bool policyShadowWrite(sbuf_t *out)
{
    if (sbufBytesRemaining(out) < SHADOW_WIRE_SIZE) {
        return false;
    }
    const bool referenceDone = referenceStep == ARRAYLEN(referenceObservation);
    const bool armed = ARMING_FLAG(ARMED);
    const bool fresh = processed && !armed && (timeUs_t)(micros() - sampledAt) < 20000;
    const bool valid = fresh && outputValid;
    const uint8_t flags = (referenceDone ? SHADOW_REFERENCE_DONE : 0)
        | (referenceDone && !referenceFailed ? SHADOW_REFERENCE_PASS : 0)
        | (valid ? SHADOW_OUTPUT_VALID : 0)
        | (armed ? SHADOW_ARMED : 0)
        | (fresh && inputValid ? SHADOW_INPUT_VALID : 0)
        | (inferenceError ? SHADOW_INFERENCE_ERROR : 0);
    sbufWriteU8(out, 1);
    sbufWriteU8(out, flags);
    sbufWriteU16(out, 0);
    sbufWriteU32(out, sequence);
    sbufWriteU32(out, sampledAt);
    sbufWriteU32(out, lastRuntimeUs);
    sbufWriteU32(out, peakRuntimeUs);
    sbufWriteU32(out, outputCount);
    sbufWriteU32(out, resetCount);
    sbufWriteU32(out, referencePeakUs);
    for (unsigned i = 0; i < SPARRONE0_COMMAND_SIZE; i++) {
        writeFloat(out, valid ? command[i] : 0.0f);
    }
    writeFloat(out, referenceCommandError);
    writeFloat(out, referenceHiddenError);
    return true;
}
