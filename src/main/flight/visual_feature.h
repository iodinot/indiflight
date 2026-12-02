#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "common/streambuf.h"

#define VISUAL_FEATURE_DIM 48
#define VISUAL_FEATURE_BYTES (8 + VISUAL_FEATURE_DIM * 4)

typedef struct {
    uint32_t sequence;
    uint32_t receivedAtUs;
    uint32_t ageAtSendUs;
    uint32_t accepted;
    float values[VISUAL_FEATURE_DIM];
} visualFeature_t;

// Accessed only by cooperative FC scheduler tasks.
const visualFeature_t *visualFeatureLatest(void);
bool visualFeatureReceive(sbuf_t *input, sbuf_t *reply, uint32_t nowUs);
