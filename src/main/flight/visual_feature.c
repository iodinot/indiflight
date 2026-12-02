#include "visual_feature.h"
#include <string.h>

static visualFeature_t latest;

const visualFeature_t *visualFeatureLatest(void)
{
    return latest.accepted ? &latest : NULL;
}

bool visualFeatureReceive(sbuf_t *input, sbuf_t *reply, uint32_t nowUs)
{
    if (sbufBytesRemaining(input) != VISUAL_FEATURE_BYTES) {
        return false;
    }
    const uint32_t sequence = sbufReadU32(input);
    const uint32_t age = sbufReadU32(input);
    // Sequence is the low 32 bits of NX monotonic exposure time in microseconds.
    // Allow a new producer epoch after an idle second.
    if (age > 1000000 || (latest.accepted && nowUs - latest.receivedAtUs < 1000000
        && (int32_t)(sequence - latest.sequence) <= 0)) {
        return false;
    }
    const uint8_t *bytes = sbufConstPtr(input);
    for (unsigned i = 0; i < VISUAL_FEATURE_DIM; i++) {
        uint32_t bits;
        memcpy(&bits, bytes + i * sizeof bits, sizeof bits);
        if ((bits & 0x7f800000u) == 0x7f800000u) {
            return false;
        }
    }
    sbufReadData(input, latest.values, sizeof latest.values);
    latest.sequence = sequence;
    latest.receivedAtUs = nowUs;
    latest.ageAtSendUs = age;
    if (++latest.accepted == 0) {
        latest.accepted = 1;
    }
    const uint8_t *stored = (const uint8_t *)latest.values;
    uint32_t hash = 2166136261u;
    for (unsigned i = 0; i < sizeof latest.values; i++) {
        hash = (hash ^ stored[i]) * 16777619u;
    }
    sbufWriteU32(reply, sequence);
    sbufWriteU32(reply, latest.accepted);
    sbufWriteU32(reply, nowUs);
    sbufWriteU32(reply, hash);
    return true;
}
