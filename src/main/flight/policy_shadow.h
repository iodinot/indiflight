// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>

#include "common/streambuf.h"
#include "common/time.h"

bool policyShadowCheck(timeUs_t now, timeDelta_t sinceLastRun);
void policyShadowRun(timeUs_t now);
bool policyShadowWrite(sbuf_t *out);
