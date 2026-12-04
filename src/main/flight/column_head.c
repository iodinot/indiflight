#include "column_head.h"
#include "policy_bank.h"
#include <math.h>
#include <string.h>
#include "column_weights.inc"

static uint32_t loaded, crc = UINT32_MAX;
_Static_assert(sizeof(weights) == COLUMN_BYTES, "column bank size");
_Static_assert((61168 - 28280) * sizeof(float) == COLUMN_DIRECT_BYTES, "direct head layout");
uint8_t *columnBankData(void) { return (uint8_t *)weights; }
void columnLegacyReset(void) { loaded = 0; crc = UINT32_MAX; }
bool columnWeightsReady(void) { return loaded == sizeof(weights); }
uint32_t columnWeightsCrc(void) { return COLUMN_WEIGHTS_CRC; }
uint32_t columnWeightsLoad(uint32_t offset, const uint8_t *data, unsigned bytes)
{
    if (!bytes || columnWeightsReady() || offset != loaded || bytes > sizeof(weights)-loaded) return loaded;
    memcpy((uint8_t *)weights+loaded, data, bytes);
    for (unsigned i=0; i<bytes; i++) {
        crc ^= data[i];
        for (unsigned bit=0; bit<8; bit++) crc = (crc >> 1) ^ ((0u-(crc&1u)) & 0xedb88320u);
    }
    loaded += bytes;
    if (loaded == sizeof(weights) && ~crc != COLUMN_WEIGHTS_CRC) {
        loaded = 0;
        crc = UINT32_MAX;
    }
    return loaded;
}

static float affine(const float *input, const float *weights, const float *bias, unsigned row, unsigned width)
{
    float sum = 0;
    weights += row * width;
    for (unsigned j = 0; j < width; j++) sum += input[j] * weights[j];
    return sum + bias[row];
}

static float sigmoid(float x)
{
    float e = expf(-fabsf(x));
    return (x >= 0 ? 1 : e) / (1 + e);
}

static float silu(float x) { return x * sigmoid(x); }
static float leaky(float x) { return x < 0 ? .05f * x : x; }

void columnReset(columnState_t *state)
{
    memset(state, 0, sizeof(*state));
    memcpy(state->command, initial_command, sizeof(state->command));
}

void columnBegin(columnWork_t *w, const columnState_t *s, const float obs[16], const float feature[48], bool fresh, float age)
{
    w->fresh = fresh;
    memcpy(w->visual, feature, sizeof(w->visual));
    if (!fresh) memcpy(w->nextVision, s->vision, sizeof(w->nextVision));
    float proprio[23];
    if (!policyBankColumnDirect()) {
        float hover[16];
        memcpy(hover, obs, sizeof(hover));
        float v = obs[0]*obs[6] + obs[1]*obs[7] + obs[2]*obs[8];
        float sq = 0;
        for (unsigned i = 0; i < 3; ++i) {
            hover[i] -= v * obs[6+i];
            sq += hover[i]*hover[i];
        }
        const float div = fmaxf(1, sqrtf(sq)/(.48f * 1.15f));
        for (unsigned i = 0; i < 3; ++i) hover[i] = hover[i]/div + obs[6+i]*fminf(.30f, fmaxf(-.30f, v));
        for (unsigned i = 0; i < 16; ++i) hover[i] -= hover_center[i];
        for (unsigned i = 0; i < 64; ++i)
            w->projected[i] = leaky(affine(hover, hover_state_projection_0_weight, hover_state_projection_0_bias, i, 16));
    }
    memcpy(proprio, obs, 16 * sizeof(float));
    for (unsigned i = 0; i < 6; ++i) proprio[i] /= 5;
    proprio[16] = 2.0f/5.0f;
    memcpy(&proprio[17], s->command, sizeof(s->command));
    proprio[21] = fresh;
    proprio[22] = age;
    for (unsigned i = 0; i < 48; ++i)
        w->proprio[i] = silu(affine(proprio, proprio_0_weight, proprio_0_bias, i, 23));
}

static void gru8(const float *x, unsigned width, const float old[64], float next[64],
    const float *wi, const float *bi, const float *wh, const float *bh, unsigned start)
{
    for (unsigned i = start; i < start + 8; i++) {
        unsigned z = i+64, n = i+128;
        float reset = sigmoid(affine(x, wi, bi, i, width) + affine(old, wh, bh, i, 64));
        float update = sigmoid(affine(x, wi, bi, z, width) + affine(old, wh, bh, z, 64));
        float candidate = tanhf(affine(x, wi, bi, n, width) + reset*affine(old, wh, bh, n, 64));
        next[i] = candidate + update*(old[i]-candidate);
    }
}

bool columnSlice(columnWork_t *w, columnState_t *s, unsigned slice)
{
    if (slice < 8) {
        if (w->fresh)
            gru8(w->visual, 48, s->vision, w->nextVision, depth_memory_weight_ih, depth_memory_bias_ih,
                 depth_memory_weight_hh, depth_memory_bias_hh, 8*slice);
    } else if (slice < 16) {
        if (policyBankColumnDirect()) return true;
        gru8(w->projected, 64, s->hover, w->nextHover, hover_memory_weight_ih, hover_memory_bias_ih,
             hover_memory_weight_hh, hover_memory_bias_hh, 8*(slice-8));
    } else if (slice == 16) {
        for (unsigned i = 0; i < 48; i++)
            w->combined[i] = silu(affine(w->proprio, proprio_2_weight, proprio_2_bias, i, 48));
        memcpy(w->combined+48, w->nextVision, sizeof(w->nextVision));
    } else if (slice < 20) {
        unsigned start = (slice-17)*24;
        for (unsigned i = start; i < start+24 && i < 64; i++)
            w->motor[i] = silu(affine(w->combined, motor_0_weight, motor_0_bias, i, 112));
    } else if (slice == 20) {
        float head[32], cmd[4];
        const bool direct = policyBankColumnDirect();
        if (!direct) {
            for (unsigned i=0; i<32; i++)
                head[i] = leaky(affine(w->nextHover, hover_action_head_0_weight, hover_action_head_0_bias, i, 64));
        }
        for (unsigned i=0; i<4; i++) {
            const float logit = affine(w->motor, motor_2_weight, motor_2_bias, i, 64);
            if (direct) {
                cmd[i] = sigmoid(logit);
            } else {
                float hover = tanhf(affine(head, hover_action_head_2_weight, hover_action_head_2_bias, i, 32) + hover_trim_logit[i]);
                float base = fmaxf(.0001f, fminf(.9999f, (hover+1)*.5f));
                float residual = 1.2f * tanhf(logit);
                cmd[i] = sigmoid(logf(base/(1-base)) + residual);
            }
            if (!isfinite(cmd[i])) return false;
        }
        for (unsigned i=0; i<64; i++)
            if ((!direct && !isfinite(w->nextHover[i])) || !isfinite(w->nextVision[i])) return false;
        memcpy(s->command,cmd,sizeof(cmd));
        memcpy(s->vision,w->nextVision,sizeof(s->vision));
        if (!direct) memcpy(s->hover,w->nextHover,sizeof(s->hover));
    } else return false;
    return true;
}
