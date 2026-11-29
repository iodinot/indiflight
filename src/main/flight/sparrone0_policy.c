#include "sparrone0_policy.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "sparrone0_policy_weights.inc"

enum { HEAD_SIZE = 32 };

static float affineRow(const float *input, const float *weights, size_t count, float bias)
{
    float sum = 0.0f;
    for (size_t i = 0; i < count; i++) {
        sum += input[i] * weights[i];
    }
    return sum + bias;
}

static float leakyRelu(float value)
{
    return value < 0.0f ? 0.05f * value : value;
}

static float sigmoid(float value)
{
    const float scale = expf(-fabsf(value));
    return (value >= 0.0f ? 1.0f : scale) / (1.0f + scale);
}

void sparrone0PolicyReset(sparrone0PolicyState_t *state)
{
    memset(state->hidden, 0, sizeof(state->hidden));
}

bool sparrone0PolicyStep(sparrone0PolicyState_t *state,
    const float observation[SPARRONE0_OBSERVATION_SIZE],
    float command[SPARRONE0_COMMAND_SIZE])
{
    float centered[SPARRONE0_OBSERVATION_SIZE];
    for (unsigned i = 0; i < SPARRONE0_OBSERVATION_SIZE; i++) {
        if (!isfinite(observation[i])) {
            return false;
        }
        centered[i] = observation[i] - policyCenter[i];
    }

    float features[SPARRONE0_HIDDEN_SIZE];
    float next[SPARRONE0_HIDDEN_SIZE];
    for (unsigned i = 0; i < SPARRONE0_HIDDEN_SIZE; i++) {
        features[i] = leakyRelu(affineRow(centered, projectionWeight[i], SPARRONE0_OBSERVATION_SIZE,
            projectionBias[i]));
        if (!isfinite(features[i]) || !isfinite(state->hidden[i])) {
            return false;
        }
    }

    for (unsigned i = 0; i < SPARRONE0_HIDDEN_SIZE; i++) {
        const unsigned updateIndex = SPARRONE0_HIDDEN_SIZE + i;
        const unsigned candidateIndex = 2 * SPARRONE0_HIDDEN_SIZE + i;
        const float resetLogit = affineRow(features, inputWeight[i], SPARRONE0_HIDDEN_SIZE, inputBias[i])
            + affineRow(state->hidden, recurrentWeight[i], SPARRONE0_HIDDEN_SIZE, recurrentBias[i]);
        const float updateLogit = affineRow(features, inputWeight[updateIndex],
            SPARRONE0_HIDDEN_SIZE, inputBias[updateIndex])
            + affineRow(state->hidden, recurrentWeight[updateIndex],
                SPARRONE0_HIDDEN_SIZE, recurrentBias[updateIndex]);
        const float candidateInput = affineRow(features, inputWeight[candidateIndex],
            SPARRONE0_HIDDEN_SIZE, inputBias[candidateIndex]);
        const float candidateRecurrent = affineRow(state->hidden, recurrentWeight[candidateIndex],
            SPARRONE0_HIDDEN_SIZE, recurrentBias[candidateIndex]);
        if (!isfinite(resetLogit) || !isfinite(updateLogit)
            || !isfinite(candidateInput) || !isfinite(candidateRecurrent)) {
            return false;
        }
        const float reset = sigmoid(resetLogit);
        const float update = sigmoid(updateLogit);
        const float candidate = tanhf(candidateInput + reset * candidateRecurrent);
        next[i] = candidate + (state->hidden[i] - candidate) * update;
        if (!isfinite(next[i])) {
            return false;
        }
    }

    float head[HEAD_SIZE];
    for (unsigned i = 0; i < HEAD_SIZE; i++) {
        head[i] = leakyRelu(affineRow(next, headWeight[i], SPARRONE0_HIDDEN_SIZE, headBias[i]));
    }

    float output[SPARRONE0_COMMAND_SIZE];
    for (unsigned i = 0; i < SPARRONE0_COMMAND_SIZE; i++) {
        const float logit = affineRow(head, commandWeight[i], HEAD_SIZE, commandBias[i]) + trimLogit[i];
        if (!isfinite(logit)) {
            return false;
        }
        output[i] = 0.5f * (1.0f + tanhf(logit));
    }

    memcpy(state->hidden, next, sizeof(next));
    memcpy(command, output, sizeof(output));
    return true;
}
