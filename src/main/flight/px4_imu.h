// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
void px4RecordGyro(uint32_t nowUs, const float rateDps[3]);
void px4RecordAccel(uint32_t nowUs, const float accelCounts[3], uint16_t oneG, uint8_t clip);

