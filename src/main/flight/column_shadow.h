#pragma once
#include <stdbool.h>
#include "common/time.h"
#include "common/streambuf.h"

bool columnShadowReceive(sbuf_t *in, sbuf_t *out, timeUs_t now);
bool columnShadowWeights(sbuf_t *in, sbuf_t *out);
bool columnShadowCheck(timeUs_t now, timeDelta_t sinceLastRun);
void columnShadowRun(timeUs_t now);
