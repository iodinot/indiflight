/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include "flight/ekf.h"
#include "pg/pg.h"

typedef struct { uint32_t motorProtocol; } savedAirframeConfig_t;
PG_DECLARE(savedAirframeConfig_t, savedAirframeConfig);
PG_DECLARE(ekfConfig_t, savedEkfConfig);
