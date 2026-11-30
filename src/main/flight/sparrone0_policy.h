// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum {
    SPARRONE0_OBSERVATION_SIZE = 16, SPARRONE0_COMMAND_SIZE = 4,
    SPARRONE0_HIDDEN_SIZE = 48 + 64 + 64, SPARRONE0_GATE_SLICES = 18
};
typedef struct {
    float hidden[SPARRONE0_HIDDEN_SIZE];  // vision, policy GRU, hover GRU
    uint32_t phase;
} sparrone0PolicyState_t;

typedef struct {
    float next[SPARRONE0_HIDDEN_SIZE];
    float hoverFeatures[64];
    float residualFeatures[96];
    float proprio[48];
    float hoverAction[4];
} sparrone0PolicyWork_t;

void sparrone0PolicyReset(sparrone0PolicyState_t *state);
bool sparrone0PolicyProject(const sparrone0PolicyState_t *state, const float observation[16], sparrone0PolicyWork_t *work);
bool sparrone0PolicyGateSlice(const sparrone0PolicyState_t *state, sparrone0PolicyWork_t *work, unsigned slice);
bool sparrone0PolicyFinish(sparrone0PolicyState_t *state, const sparrone0PolicyWork_t *work, float command[4]);
bool sparrone0PolicyStep(sparrone0PolicyState_t *state, const float observation[16], float command[4]);
