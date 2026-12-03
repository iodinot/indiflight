// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "common/maths.h"
#include "io/mtf01p.h"

typedef enum {
    FLOW_BOOT_WAIT, FLOW_BOOT_MOCAP, FLOW_BOOT_VIO, FLOW_BOOT_FLOW, FLOW_BOOT_MICOVIO,
} flowBootSource_e;

typedef struct {
    fp_vector_t pos, vel;
    uint32_t lastGoodUs, generation;
    flowBootSource_e source, preferred;
    bool valid;
} flowPosition_t;

void flowPositionInit(uint32_t now);
bool flowPositionPrefer(flowBootSource_e source);
bool flowPositionSelectMico(uint32_t now);
bool flowPositionSelect(flowBootSource_e source, uint32_t now);
void flowPositionUpdate(uint32_t now, bool attitudeReady,
    const mtf01pStatus_t *sensor, uint8_t flags, const fp_rotationMatrix_t *bodyToLocal,
    float rollRate, float pitchRate, const fp_vector_t *accelNed);
const flowPosition_t *flowPositionGet(void);
bool flowPositionHeightFresh(uint32_t now);
bool flowPositionFresh(uint32_t now);
bool flowPositionUsable(uint32_t now);
