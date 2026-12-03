#pragma once
#include <stdbool.h>
#include <stdint.h>

bool columnWeightsReady(void);
uint32_t columnWeightsLoad(uint32_t offset, const uint8_t *data, unsigned bytes);
uint32_t columnWeightsCrc(void);

typedef struct {
    float vision[64], hover[64], command[4];
} columnState_t;

typedef struct {
    float nextVision[64], nextHover[64], visual[48], projected[64], proprio[48], combined[112], motor[64];
    bool fresh;
} columnWork_t;

void columnReset(columnState_t *state);
void columnBegin(columnWork_t *work, const columnState_t *state, const float obs[16], const float feature[48], bool fresh, float age);
enum { COLUMN_SLICES = 21 };
bool columnSlice(columnWork_t *work, columnState_t *state, unsigned slice);
