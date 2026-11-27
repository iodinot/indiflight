/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_MTF01P
#include "common/crc.h"
#include "io/mtf01p.h"

#define MSP2_SENSOR_RANGEFINDER 0x1F01
#define MSP2_SENSOR_OPTICALFLOW 0x1F02
#define MSP2_HEADER_SIZE 5
#define RANGE_PAYLOAD_SIZE 5
#define FLOW_PAYLOAD_SIZE 9
#define FRAME_TIMEOUT_US 20000
#define SAMPLE_TIMEOUT_US 50000
#define RANGE_MIN_MM 20
#define RANGE_MAX_MM 12000
#define FLOW_MIN_RANGE_MM 80
#define FLOW_MIN_QUALITY_PERCENT 30

typedef enum {
    MTF01P_WAIT_START,
    MTF01P_WAIT_MARKER,
    MTF01P_WAIT_DIRECTION,
    MTF01P_READ_HEADER,
    MTF01P_READ_PAYLOAD,
    MTF01P_READ_CRC,
} mtf01pParserState_e;

static mtf01pStatus_t diagnostics = { .portIdentifier = MTF01P_NO_PORT };
static struct {
    mtf01pParserState_e state;
    uint8_t frame[MSP2_HEADER_SIZE + FLOW_PAYLOAD_SIZE];
    uint8_t written;
    uint8_t payloadLength;
    uint8_t direction;
    uint8_t crc;
    uint32_t lastByteUs;
} parser;

static uint16_t readU16LE(const uint8_t *bytes)
{
    return (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8);
}

static int32_t readI32LE(const uint8_t *bytes)
{
    const uint32_t bits = (uint32_t)readU16LE(bytes) | ((uint32_t)readU16LE(bytes + 2) << 16);
    return (int32_t)bits;
}

static void acceptSample(mtf01pSample_t *sample, const uint8_t *payload, uint32_t nowUs)
{
    const uint32_t elapsedUs = nowUs - sample->receivedAtUs;
    sample->intervalUs = sample->fresh && elapsedUs <= SAMPLE_TIMEOUT_US ? elapsedUs : 0;
    sample->receivedAtUs = nowUs;
    sample->quality = payload[0];
    sample->direction = parser.direction;
    sample->value[0] = readI32LE(payload + 1);
    sample->fresh = true;
    sample->frames++;
}

static void acceptFrame(uint32_t nowUs)
{
    const uint16_t command = readU16LE(parser.frame + 1);
    const uint8_t *payload = parser.frame + MSP2_HEADER_SIZE;

    switch (command) {
    case MSP2_SENSOR_RANGEFINDER:
        if (parser.payloadLength != RANGE_PAYLOAD_SIZE) {
            diagnostics.lengthErrors++;
            return;
        }
        acceptSample(&diagnostics.range, payload, nowUs);
        break;
    case MSP2_SENSOR_OPTICALFLOW:
        if (parser.payloadLength != FLOW_PAYLOAD_SIZE) {
            diagnostics.lengthErrors++;
            return;
        }
        acceptSample(&diagnostics.flow, payload, nowUs);
        diagnostics.flow.value[1] = readI32LE(payload + 5);
        break;
    default:
        diagnostics.otherFrames++;
        break;
    }
}

void mtf01pInit(uint8_t portIdentifier)
{
    memset(&diagnostics, 0, sizeof(diagnostics));
    memset(&parser, 0, sizeof(parser));
    diagnostics.portIdentifier = portIdentifier;
}

void mtf01pPoll(uint32_t nowUs, uint32_t rxBacklog)
{
    if (rxBacklog > diagnostics.maxRxBacklog) {
        diagnostics.maxRxBacklog = rxBacklog;
    }
    if (diagnostics.range.fresh && nowUs - diagnostics.range.receivedAtUs > SAMPLE_TIMEOUT_US) {
        diagnostics.range.fresh = false;
    }
    if (diagnostics.flow.fresh && nowUs - diagnostics.flow.receivedAtUs > SAMPLE_TIMEOUT_US) {
        diagnostics.flow.fresh = false;
    }
    if (parser.state != MTF01P_WAIT_START && nowUs - parser.lastByteUs > FRAME_TIMEOUT_US) {
        parser.state = MTF01P_WAIT_START;
        diagnostics.partialTimeouts++;
    }
}

void mtf01pReceiveByte(uint8_t byte, uint32_t nowUs)
{
    parser.lastByteUs = nowUs;

    switch (parser.state) {
    case MTF01P_WAIT_START:
        if (byte == '$') {
            parser.state = MTF01P_WAIT_MARKER;
        }
        break;
    case MTF01P_WAIT_MARKER:
        if (byte == 'X') {
            parser.state = MTF01P_WAIT_DIRECTION;
        } else if (byte != '$') {
            parser.state = MTF01P_WAIT_START;
        }
        break;
    case MTF01P_WAIT_DIRECTION:
        if (byte == '<' || byte == '>') {
            parser.direction = byte;
            parser.written = 0;
            parser.crc = 0;
            parser.state = MTF01P_READ_HEADER;
        } else {
            parser.state = byte == '$' ? MTF01P_WAIT_MARKER : MTF01P_WAIT_START;
        }
        break;
    case MTF01P_READ_HEADER:
        parser.frame[parser.written++] = byte;
        parser.crc = crc8_dvb_s2(parser.crc, byte);
        if (parser.written == MSP2_HEADER_SIZE) {
            const uint16_t length = readU16LE(parser.frame + 3);
            if (length > FLOW_PAYLOAD_SIZE) {
                diagnostics.lengthErrors++;
                parser.state = MTF01P_WAIT_START;
                break;
            }
            parser.payloadLength = length;
            parser.state = length ? MTF01P_READ_PAYLOAD : MTF01P_READ_CRC;
        }
        break;
    case MTF01P_READ_PAYLOAD:
        parser.frame[parser.written++] = byte;
        parser.crc = crc8_dvb_s2(parser.crc, byte);
        if (parser.written == MSP2_HEADER_SIZE + parser.payloadLength) {
            parser.state = MTF01P_READ_CRC;
        }
        break;
    case MTF01P_READ_CRC:
        parser.state = MTF01P_WAIT_START;
        if (parser.crc == byte) {
            acceptFrame(nowUs);
        } else {
            diagnostics.crcErrors++;
            if (byte == '$') {
                parser.state = MTF01P_WAIT_MARKER;
            }
        }
        break;
    }
}

const mtf01pStatus_t *mtf01pGetStatus(void)
{
    return &diagnostics;
}

uint8_t mtf01pGetFlags(void)
{
    uint8_t flags = 0;
    if (diagnostics.range.fresh) {
        flags |= MTF01P_RANGE_FRESH;
        if (diagnostics.range.value[0] >= RANGE_MIN_MM && diagnostics.range.value[0] <= RANGE_MAX_MM) {
            flags |= MTF01P_RANGE_VALID;
            if (diagnostics.range.value[0] >= FLOW_MIN_RANGE_MM) {
                flags |= MTF01P_FLOW_RANGE_OK;
            }
        }
    }
    if (diagnostics.flow.fresh) {
        flags |= MTF01P_FLOW_FRESH;
        if (diagnostics.flow.intervalUs != 0) {
            flags |= MTF01P_FLOW_INTERVAL_OK;
        }
        if (diagnostics.flow.quality * 100 >= FLOW_MIN_QUALITY_PERCENT * 255) {
            flags |= MTF01P_FLOW_QUALITY_OK;
        }
    }
    return flags;
}
#endif
