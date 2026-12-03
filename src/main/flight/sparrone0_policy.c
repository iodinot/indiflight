// SPDX-License-Identifier: GPL-3.0-or-later
#include "sparrone0_policy.h"
#include <math.h>
#include <string.h>
#include "sparrone0_policy_weights.inc"
#ifdef USE_POLICY_BANK
#include "policy_bank.h"
#define zeroDepthEncoding (pointBankActive ? (const float *)(pointBankWeights + 0) : zeroDepthEncoding)
#define hoverProjectionWeight (pointBankActive ? (const float (*)[16])(pointBankWeights + 48) : hoverProjectionWeight)
#define hoverProjectionBias (pointBankActive ? (const float *)(pointBankWeights + 1072) : hoverProjectionBias)
#define hoverHeadWeight (pointBankActive ? (const float (*)[64])(pointBankWeights + 1136) : hoverHeadWeight)
#define hoverHeadBias (pointBankActive ? (const float *)(pointBankWeights + 3184) : hoverHeadBias)
#define hoverOutputWeight (pointBankActive ? (const float (*)[32])(pointBankWeights + 3216) : hoverOutputWeight)
#define hoverOutputBias (pointBankActive ? (const float *)(pointBankWeights + 3344) : hoverOutputBias)
#define proprioInputWeight (pointBankActive ? (const float (*)[18])(pointBankWeights + 3348) : proprioInputWeight)
#define proprioInputBias (pointBankActive ? (const float *)(pointBankWeights + 4212) : proprioInputBias)
#define proprioOutputWeight (pointBankActive ? (const float (*)[48])(pointBankWeights + 4260) : proprioOutputWeight)
#define proprioOutputBias (pointBankActive ? (const float *)(pointBankWeights + 6564) : proprioOutputBias)
#define residualHeadWeight (pointBankActive ? (const float (*)[64])(pointBankWeights + 6612) : residualHeadWeight)
#define residualHeadBias (pointBankActive ? (const float *)(pointBankWeights + 8660) : residualHeadBias)
#define residualOutputWeight (pointBankActive ? (const float (*)[32])(pointBankWeights + 8692) : residualOutputWeight)
#define residualOutputBias (pointBankActive ? (const float *)(pointBankWeights + 8820) : residualOutputBias)
#define hoverInputWeight (pointBankActive ? (const float (*)[64])(pointBankWeights + 8824) : hoverInputWeight)
#define hoverInputBias (pointBankActive ? (const float *)(pointBankWeights + 21112) : hoverInputBias)
#define hoverHiddenWeight (pointBankActive ? (const float (*)[64])(pointBankWeights + 21304) : hoverHiddenWeight)
#define hoverHiddenBias (pointBankActive ? (const float *)(pointBankWeights + 33592) : hoverHiddenBias)
#define residualInputWeight (pointBankActive ? (const float (*)[96])(pointBankWeights + 33784) : residualInputWeight)
#define residualInputBias (pointBankActive ? (const float *)(pointBankWeights + 52216) : residualInputBias)
#define residualHiddenWeight (pointBankActive ? (const float (*)[64])(pointBankWeights + 52408) : residualHiddenWeight)
#define residualHiddenBias (pointBankActive ? (const float *)(pointBankWeights + 64696) : residualHiddenBias)
#define hoverTrim (pointBankActive ? (const float *)(pointBankWeights + 64888) : hoverTrim)
#endif

enum { VISION_SIZE = 48, GRU_SIZE = 64, POLICY_OFFSET = 48, HOVER_OFFSET = 112 };

static float affine(const float *x, const float *w, unsigned size, float bias)
{
    float sum = 0.0f;
    for (unsigned i = 0; i < size; ++i) {
        sum += x[i] * w[i];
    }
    return sum + bias;
}

static float sigmoid(float x)
{
    const float e = expf(-fabsf(x));
    return (x >= 0.0f ? 1.0f : e) / (1.0f + e);
}

static float leaky(float x) { return x < 0 ? .05f * x : x; }
static float silu(float x) { return x * sigmoid(x); }

static float norm3(const float *v)
{
    return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

void sparrone0PolicyReset(sparrone0PolicyState_t *state)
{
    memset(state, 0, sizeof(*state));
}

bool sparrone0PolicyProject(const sparrone0PolicyState_t *state, const float obs[16], sparrone0PolicyWork_t *work)
{
    const float speedCap = 0.90f;
    for (unsigned i = 0; i < 16; ++i) {
        if (!isfinite(obs[i])) return false;
    }
    const float vertical = obs[0]*obs[6] + obs[1]*obs[7] + obs[2]*obs[8];
    float horizontal[3];
    for (unsigned i = 0; i < 3; ++i) horizontal[i] = obs[i] - vertical * obs[6+i];
    const float divisor = fmaxf(1.0f, norm3(horizontal) / (speedCap * .48f));
    const float clippedVertical = fminf(.30f, fmaxf(-.30f, vertical));
    float hover[16], proprio[18];
    memcpy(hover, obs, sizeof(hover));
    memcpy(proprio, obs, sizeof(hover));
    for (unsigned i = 0; i < 3; ++i) hover[i] = horizontal[i] / divisor + clippedVertical * obs[6+i];
    hover[8] -= 1.0f;
    for (unsigned i = 12; i < 16; ++i) hover[i] -= 1.0f;
    for (unsigned i = 0; i < 6; ++i) proprio[i] /= 5.0f;
    proprio[16] = speedCap / 5.0f;
    proprio[17] = norm3(obs) / 5.0f;
    for (unsigned i = 0; i < GRU_SIZE; ++i)
        work->hoverFeatures[i] = leaky(affine(hover, hoverProjectionWeight[i], 16, hoverProjectionBias[i]));
    for (unsigned i = 0; i < 48; ++i)
        work->proprio[i] = silu(affine(proprio, proprioInputWeight[i], 18, proprioInputBias[i]));
    // For n = tick - 2, fresh iff n >= 0 and (30*n) % 100 < 30.
    const bool fresh = state->phase == 2 || state->phase == 6 || state->phase == 9;
    memcpy(work->next, fresh ? zeroDepthEncoding : state->hidden, VISION_SIZE * sizeof(float));
    return true;
}

// ONNX GRUCell stores reset, update, candidate rows in that order.
static void gruRows(const float *x, unsigned width, const float *old, float *next,
    const float wi[][width], const float *bi, const float wh[][GRU_SIZE], const float *bh, unsigned first)
{
    for (unsigned i = first; i < first + 8; ++i) {
        const unsigned update = i + GRU_SIZE, candidate = i + 2 * GRU_SIZE;
        const float r = sigmoid(affine(x, wi[i], width, bi[i]) +
                                affine(old, wh[i], GRU_SIZE, bh[i]));
        const float z = sigmoid(affine(x, wi[update], width, bi[update]) +
                                affine(old, wh[update], GRU_SIZE, bh[update]));
        const float n = tanhf(affine(x, wi[candidate], width, bi[candidate]) +
                              r * affine(old, wh[candidate], GRU_SIZE, bh[candidate]));
        next[i] = n + z * (old[i] - n);
    }
}

bool sparrone0PolicyGateSlice(const sparrone0PolicyState_t *state, sparrone0PolicyWork_t *w, unsigned slice)
{
    if (slice == 0) {
        memcpy(w->residualFeatures, w->next, VISION_SIZE * sizeof(float));
        for (unsigned i = 0; i < 48; ++i)
            w->residualFeatures[48+i] = affine(w->proprio, proprioOutputWeight[i], 48, proprioOutputBias[i]);
    } else if (slice <= 8) {
        gruRows(w->hoverFeatures, 64, state->hidden+HOVER_OFFSET, w->next+HOVER_OFFSET,
                hoverInputWeight, hoverInputBias, hoverHiddenWeight, hoverHiddenBias, 8*(slice-1));
    } else if (slice <= 16) {
        gruRows(w->residualFeatures, 96, state->hidden+POLICY_OFFSET, w->next+POLICY_OFFSET,
                residualInputWeight, residualInputBias, residualHiddenWeight, residualHiddenBias, 8*(slice-9));
    } else if (slice == 17) {
        float head[32];
        for (unsigned i = 0; i < 32; ++i)
            head[i] = leaky(affine(w->next+HOVER_OFFSET, hoverHeadWeight[i], 64, hoverHeadBias[i]));
        for (unsigned i = 0; i < 4; ++i) {
            const float value = tanhf(affine(head, hoverOutputWeight[i], 32, hoverOutputBias[i]) + hoverTrim[i]);
            w->hoverAction[i] = fmaxf(-.995f, fminf(.995f, value));
        }
    } else {
        return false;
    }
    return true;
}

bool sparrone0PolicyFinish(sparrone0PolicyState_t *state, const sparrone0PolicyWork_t *w, float command[4])
{
    for (unsigned i = 0; i < SPARRONE0_HIDDEN_SIZE; ++i) {
        if (!isfinite(w->next[i])) return false;
    }
    float head[32], output[4];
    for (unsigned i = 0; i < 32; ++i)
        head[i] = silu(affine(w->next+POLICY_OFFSET, residualHeadWeight[i], 64, residualHeadBias[i]));
    for (unsigned i = 0; i < 4; ++i) {
        const float delta = tanhf(.30f * tanhf(affine(head, residualOutputWeight[i], 32, residualOutputBias[i])));
        const float base = w->hoverAction[i];
        output[i] = .5f + (.5f * (base + delta)) / (1.0f + base * delta);
        if (!isfinite(output[i]) || output[i] < 0 || output[i] > 1) return false;
    }
    memcpy(state->hidden, w->next, sizeof(w->next));
    memcpy(command, output, sizeof(output));
    state->phase = (state->phase + 1) % 10;
    return true;
}

bool sparrone0PolicyStep(sparrone0PolicyState_t *state, const float observation[16], float command[4])
{
    sparrone0PolicyWork_t work;
    if (!sparrone0PolicyProject(state, observation, &work)) return false;
    for (unsigned i = 0; i < SPARRONE0_GATE_SLICES; ++i)
        if (!sparrone0PolicyGateSlice(state, &work, i)) return false;
    return sparrone0PolicyFinish(state, &work, command);
}
