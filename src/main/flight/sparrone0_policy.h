#ifndef SPARRONE0_HOVER_POLICY_H
#define SPARRONE0_HOVER_POLICY_H

#include <stdbool.h>

enum {
    SPARRONE0_OBSERVATION_SIZE = 16,
    SPARRONE0_HIDDEN_SIZE = 64,
    SPARRONE0_COMMAND_SIZE = 4,
};

typedef struct {
    float hidden[SPARRONE0_HIDDEN_SIZE];
} sparrone0PolicyState_t;

void sparrone0PolicyReset(sparrone0PolicyState_t *state);

// The caller supplies one fresh observation per 10 ms step.
// Returns false on invalid input or arithmetic without advancing the hidden state.
bool sparrone0PolicyStep(sparrone0PolicyState_t *state,
    const float observation[SPARRONE0_OBSERVATION_SIZE],
    float command[SPARRONE0_COMMAND_SIZE]);

#endif
