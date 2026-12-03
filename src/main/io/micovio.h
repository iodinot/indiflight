// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t odometry, ranges, crcErrors, invalid, lastPoseUs;
    uint16_t rangeCm;
    int8_t quality;
    uint8_t reset, frame, child;
    uint64_t stamp;
    float pose[10]; // Local FRD position, local FRD velocity, local <- body (wxyz).
} micoVio_t;

typedef enum { MICO_NONE, MICO_RANGE, MICO_INVALID, MICO_POSE } micoEvent_e;
micoEvent_e micoVioByte(uint8_t byte, uint32_t now);
const micoVio_t *micoVioStatus(void);
