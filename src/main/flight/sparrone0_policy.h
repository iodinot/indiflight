#ifndef SPARRONE0_HOVER_POLICY_H
#define SPARRONE0_HOVER_POLICY_H

#include <stdbool.h>

enum {
    SPARRONE0_OBSERVATION_SIZE = 16,
    SPARRONE0_HIDDEN_SIZE = 64,
    SPARRONE0_COMMAND_SIZE = 4,
    SPARRONE0_GATE_SLICES = 8,
};

typedef struct {
    float hidden[SPARRONE0_HIDDEN_SIZE];
} sparrone0PolicyState_t;

typedef struct {
    float features[SPARRONE0_HIDDEN_SIZE];
    float next[SPARRONE0_HIDDEN_SIZE];
} sparrone0PolicyWork_t;

// Run project, all gate slices in order, then finish. Only finish commits model state.
bool sparrone0PolicyProject(const sparrone0PolicyState_t *state,
    const float observation[SPARRONE0_OBSERVATION_SIZE], sparrone0PolicyWork_t *work);
bool sparrone0PolicyGateSlice(const sparrone0PolicyState_t *state, sparrone0PolicyWork_t *work,
    unsigned slice);
bool sparrone0PolicyFinish(sparrone0PolicyState_t *state, const sparrone0PolicyWork_t *work,
    float command[SPARRONE0_COMMAND_SIZE]);

void sparrone0PolicyReset(sparrone0PolicyState_t *state);

// The caller supplies one fresh observation per 10 ms step.
// Returns false on invalid input or arithmetic without advancing the hidden state.
bool sparrone0PolicyStep(sparrone0PolicyState_t *state,
    const float observation[SPARRONE0_OBSERVATION_SIZE],
    float command[SPARRONE0_COMMAND_SIZE]);

#endif

