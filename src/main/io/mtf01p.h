/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MTF01P_NO_PORT UINT8_MAX

enum {
    MTF01P_RANGE_FRESH       = 1 << 0,
    MTF01P_RANGE_VALID       = 1 << 1,
    MTF01P_FLOW_FRESH        = 1 << 2,
    MTF01P_FLOW_INTERVAL_OK  = 1 << 3,
    MTF01P_FLOW_QUALITY_OK   = 1 << 4,
    MTF01P_FLOW_RANGE_OK     = 1 << 5,
};

typedef struct {
    uint32_t frames;
    uint32_t receivedAtUs;
    uint32_t intervalUs;
    int32_t value[2];
    uint8_t quality;
    uint8_t direction;
    bool fresh;
} mtf01pSample_t;

typedef struct {
    mtf01pSample_t range;
    mtf01pSample_t flow;
    uint32_t crcErrors;
    uint32_t lengthErrors;
    uint32_t partialTimeouts;
    uint32_t otherFrames;
    uint32_t maxRxBacklog;
    uint8_t portIdentifier;
} mtf01pStatus_t;

void mtf01pInit(uint8_t portIdentifier);
void mtf01pPoll(uint32_t nowUs, uint32_t rxBacklog);
void mtf01pReceiveByte(uint8_t byte, uint32_t nowUs);
const mtf01pStatus_t *mtf01pGetStatus(void);
uint8_t mtf01pGetFlags(void);
