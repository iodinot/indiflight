/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

#include <stdbool.h>
#include <stdint.h>

struct extDevice_s;
struct gyroDev_s;
struct accDev_s;
struct gyroDeviceConfig_s;

void bmi088SpiPreInit(const struct gyroDeviceConfig_s *config);
uint8_t bmi088SpiDetect(const struct extDevice_s *dev);
bool bmi088SpiGyroDetect(struct gyroDev_s *gyro);
bool bmi088SpiAccDetect(struct accDev_s *acc);
