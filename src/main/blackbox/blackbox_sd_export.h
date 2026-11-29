/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

#include <stdbool.h>

#include "common/streambuf.h"
#include "common/time.h"

// Called only from USB VCP MSP and the existing SD scheduler task.
bool blackboxSdExportCommand(sbuf_t *request, sbuf_t *reply);
void blackboxSdExportPoll(timeUs_t now);
