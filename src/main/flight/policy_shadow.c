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
#ifdef USE_POLICY_BANK
#include "policy_bank.h"
#include "column_shadow.h"
#define referenceObservation (pointBankActive ? (const float (*)[16])(pointBankReferences + 0) : referenceObservation)
#define referenceCommand (pointBankActive ? (const float (*)[4])(pointBankReferences + 48) : referenceCommand)
#define referenceHidden (pointBankActive ? (const float (*)[176])(pointBankReferences + 60) : referenceHidden)
#endif

enum {
    REFERENCE_STEPS = 3,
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
static uint32_t goalRevision;
static float command[SPARRONE0_COMMAND_SIZE];

static sparrone0PolicyWork_t work;
static bool working;
static unsigned slice;
static uint32_t workSequence, computeUs;

static void resetRecurrent(void)
{
#ifdef USE_POLICY_BANK
    if (policyBankRoute() == POLICY_COLUMN) columnPolicyReset();
#endif
    if (recurrent) {
        sparrone0PolicyReset(&model);
        recurrent = false;
        resetCount++;
    }
}

static void finishReference(bool success)
{
    if (success) {
        for (unsigned i = 0; i < SPARRONE0_COMMAND_SIZE; i++) {
            referenceCommandError = MAX(referenceCommandError, fabsf(command[i] - referenceCommand[referenceStep][i]));
        }
        for (unsigned i = 0; i < SPARRONE0_HIDDEN_SIZE; i++) {
            referenceHiddenError = MAX(referenceHiddenError, fabsf(model.hidden[i] - referenceHidden[referenceStep][i]));
        }
    }
    referenceFailed |= !success || MAX(referenceCommandError, referenceHiddenError) > referenceTolerance;
    referencePeakUs = MAX(referencePeakUs, computeUs);
    if (++referenceStep == REFERENCE_STEPS) {
        sparrone0PolicyReset(&model);
    }
}

static policySwitchMode_e switchMode;
static bool switchReady, requested, controlling;
static timeUs_t requestedAt, appliedAt;
static uint32_t entrySequence, entryGeneration;
static float entryMotors[SPARRONE0_COMMAND_SIZE];

static bool observationUsable(const policyObservation_t *obs, timeUs_t now)
{
    return obs && obs->motorCount == SPARRONE0_COMMAND_SIZE
        && (obs->flags & SHADOW_REQUIRED_INPUTS) == SHADOW_REQUIRED_INPUTS
        && !(obs->flags & POLICY_EKF_COASTING)
        && cmpTimeUs(now, obs->sampledAt) >= 0 && cmpTimeUs(now, obs->sampledAt) < 20000;
}

static void endTakeover(void)
{
    requested = controlling = working = inputValid = outputValid = false;
    resetRecurrent();
}

#ifdef USE_POLICY_BANK
void policyShadowBankReset(void)
{
    endTakeover();
    sparrone0PolicyReset(&model);
    switchReady = processed = inferenceError = referenceFailed = false;
    referenceCommandError = referenceHiddenError = 0;
    referenceStep = referencePeakUs = 0;
    outputCount = resetCount = lastRuntimeUs = peakRuntimeUs = 0;
    memset(command, 0, sizeof(command));
}
#endif

policySwitchMode_e policySwitchPosition(float aux4, bool highRangeActive)
{
    if (aux4 >= 1300 && aux4 < 1700) {
        return POLICY_SWITCH_SHADOW;
    }
    if (aux4 >= 1700 && aux4 <= 2100 && highRangeActive) {
        return POLICY_SWITCH_CONTROL;
    }
    return POLICY_SWITCH_OFF;
}

bool policyTakeoverMotors(timeUs_t now, bool armed, policySwitchMode_e mode, bool permitted,
    float motorLow, float motorHigh, const float previous[4], float output[4])
{
    const policyObservation_t *obs = policyObservationLatest();
#ifdef USE_POLICY_BANK
    if (!policyBankRoute()) return false;
    if (policyBankRoute() == POLICY_COLUMN && (!columnFeatureFresh(now) ||
        (outputValid && !columnOutputFresh(now)))) permitted = false;
#endif
    if (mode != switchMode) {
        // Drop any old output and unfinished work before changing its destination.
        endTakeover();
        switchMode = mode;
        if (mode == POLICY_SWITCH_SHADOW) {
            inferenceError = false;
            entrySequence = obs ? obs->sequence : 0;
            policyObservationRelatchGoal();
        }
    }
    if (!armed || mode != POLICY_SWITCH_CONTROL) {
        switchReady = armed && mode != POLICY_SWITCH_CONTROL;
        if (requested) {
            endTakeover();
        }
        return false;
    }
    const bool rising = switchReady;
    switchReady = false;
    if (!permitted || !isfinite(motorLow) || !isfinite(motorHigh)
        || motorLow < 48 || motorHigh > 2047 || motorHigh <= motorLow
        || referenceFailed
        || !observationUsable(obs, now)) {
        if (requested) {
            endTakeover();
        }
        return false;
    }
    if (rising) {
        endTakeover();
        // endTakeover clears live GRU history. Preserve an unfinished reference sequence.
        inferenceError = false;
        requested = true;
        requestedAt = now;
        entryGeneration = obs->goalGeneration;
        entrySequence = obs->sequence;
        policyObservationRelatchGoal();
    }
    if (!requested) {
        return false;
    }
    const bool checkingReference = referenceStep < REFERENCE_STEPS;
    // Three reference inputs normally take three 10 ms periods on a cold high entry.
    const timeUs_t firstOutputDeadline = checkingReference ? 60000U : 20000U;
    if (obs->goalGeneration != entryGeneration || inferenceError
        || (!outputValid && (controlling || (timeUs_t)(now - requestedAt) >= firstOutputDeadline))) {
        endTakeover();
        return false;
    }
    if (!outputValid) {
        return false;
    }
    if ((timeUs_t)(now - sampledAt) >= 20000U || generation != entryGeneration) {
        endTakeover();
        return false;
    }
    for (unsigned i = 0; i < SPARRONE0_COMMAND_SIZE; i++) {
        if (!isfinite(command[i]) || command[i] < 0 || command[i] > 1
            || (!controlling && !isfinite(previous[i]))) {
            endTakeover();
            return false;
        }
    }
    if (!controlling) {
        memcpy(entryMotors, previous, sizeof(entryMotors));
        appliedAt = now;
        controlling = true;
    }
    const float blend = MIN((timeUs_t)(now - appliedAt), 100000U) / 100000.0f;
    for (unsigned i = 0; i < SPARRONE0_COMMAND_SIZE; i++) {
        const float dshot = 158.0f + 1889.0f * command[i];
        const float target = constrainf((dshot - motorLow) / (motorHigh - motorLow), 0.0f, 1.0f);
        output[i] = constrainf(entryMotors[i] + blend * (target - entryMotors[i]), 0.0f, 1.0f);
    }
    if (blend == 1.0f) {
        // Saturate the ramp clock even through a 32-bit micros() rollover.
        appliedAt = now - 100000U;
    }
    return true;
}

static bool shouldCompute(const policyObservation_t *obs)
{
#ifdef USE_POLICY_BANK
    if (!policyBankRoute()) return false;
#endif
    if (referenceStep < REFERENCE_STEPS) {
        return switchMode == POLICY_SWITCH_SHADOW ||
            (switchMode == POLICY_SWITCH_CONTROL && (!ARMING_FLAG(ARMED) || requested));
    }
    return !referenceFailed && obs->sequence != entrySequence
        && (switchMode == POLICY_SWITCH_SHADOW || (requested && ARMING_FLAG(ARMED)));
}

bool policyShadowCheck(timeUs_t now, timeDelta_t sinceLastRun)
{
    UNUSED(now);
    UNUSED(sinceLastRun);
    const policyObservation_t *obs = policyObservationLatest();
    return obs && shouldCompute(obs) && (working || !processed || obs->sequence != sequence);
}

void policyShadowRun(timeUs_t now)
{
    const policyObservation_t *obs = policyObservationLatest();
    if (!obs || !shouldCompute(obs)) {
        return;
    }
    const bool reference = referenceStep < REFERENCE_STEPS;
    if (working && workSequence != obs->sequence) {
        // Partial gate results only occupy scratch. The last completed hidden state is intact.
        working = false;
    }
    if (!working && processed && sequence == obs->sequence) {
        return;
    }

    const timeUs_t start = micros();
    bool success;
    if (!working) {
        const bool contiguous = recurrent && obs->goalGeneration == generation && obs->goalRevision == goalRevision
            && (uint32_t)(obs->sequence - sequence) == 1
            && (timeUs_t)(obs->sampledAt - sampledAt) < 15000U;
        const bool usable = observationUsable(obs, now) && cmpTimeUs(now, obs->sampledAt) < 10000;
        bool featureReady = true;
#ifdef USE_POLICY_BANK
        if (policyBankRoute() == POLICY_COLUMN) featureReady = columnFeatureFresh(now);
#endif
        if (!reference && (!usable || !featureReady || (recurrent && !contiguous))) {
            endTakeover();
            sequence = obs->sequence;
            sampledAt = obs->sampledAt;
            generation = obs->goalGeneration;
            goalRevision = obs->goalRevision;
            processed = true;
            inputValid = usable;
            outputValid = false;
            return;
        }
        slice = 0;
        computeUs = 0;
        workSequence = obs->sequence;
#ifdef USE_POLICY_BANK
        if (policyBankRoute() == POLICY_COLUMN) success = columnPolicyBegin(obs, now, reference);
        else
#endif
        success = sparrone0PolicyProject(&model, reference ? referenceObservation[referenceStep] : obs->values, &work);
        working = success;
#ifdef USE_POLICY_BANK
    } else if (policyBankRoute() == POLICY_COLUMN) {
        bool finished = false;
        success = columnPolicyContinue(command, &finished);
        working = success && !finished;
#endif
    } else if (slice < SPARRONE0_GATE_SLICES) {
        success = sparrone0PolicyGateSlice(&model, &work, slice++);
        working = success;
    } else {
        success = sparrone0PolicyFinish(&model, &work, command);
        working = false;
    }
    computeUs += micros() - start;
    if (working) {
        return;
    }

    // Publish sequence, timestamp and actions together, only after completing the step.
    sequence = obs->sequence;
    sampledAt = obs->sampledAt;
    generation = obs->goalGeneration;
    goalRevision = obs->goalRevision;
    processed = true;
    if (reference) {
#ifdef USE_POLICY_BANK
        if (policyBankRoute() == POLICY_COLUMN) {
            for (unsigned i = 0; i < 4 && success; ++i)
                referenceCommandError = MAX(referenceCommandError, fabsf(command[i] - columnReference[i]));
            referenceFailed = !success || referenceCommandError > referenceTolerance;
            referencePeakUs = computeUs;
            referenceStep = REFERENCE_STEPS;
            columnPolicyReset();
        } else
#endif
        finishReference(success);
        if (requested && referenceStep == REFERENCE_STEPS) {
            requestedAt = micros();
        }
        return;
    }
    inputValid = true;
    outputValid = success;
    inferenceError = !success;
    lastRuntimeUs = computeUs;
    peakRuntimeUs = MAX(peakRuntimeUs, computeUs);
    if (success) {
#ifdef USE_POLICY_BANK
        if (policyBankRoute() == POLICY_COLUMN) columnPolicyPublish(computeUs);
#endif
        recurrent = true;
        outputCount++;
    } else {
        resetRecurrent();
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
    const bool referenceDone = referenceStep == REFERENCE_STEPS;
    const bool armed = ARMING_FLAG(ARMED);
    const bool reporting = switchMode == POLICY_SWITCH_SHADOW || (requested && armed);
    const bool fresh = processed && reporting && (timeUs_t)(micros() - sampledAt) < 20000;
    const bool valid = fresh && outputValid;
    const uint8_t flags = (referenceDone ? SHADOW_REFERENCE_DONE : 0)
        | (referenceDone && !referenceFailed ? SHADOW_REFERENCE_PASS : 0)
        | (valid ? SHADOW_OUTPUT_VALID : 0)
        | (armed ? SHADOW_ARMED : 0)
        | (fresh && inputValid ? SHADOW_INPUT_VALID : 0)
        | (inferenceError ? SHADOW_INFERENCE_ERROR : 0)
        | (requested ? (1U << 6) : 0) | (controlling ? (1U << 7) : 0);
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
