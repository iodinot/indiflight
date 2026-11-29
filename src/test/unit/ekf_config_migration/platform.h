/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include "../platform.h"

#define CONFIG_IN_RAM
#define EEPROM_SIZE 512
extern uint8_t eepromData[EEPROM_SIZE];
#define __config_start eepromData[0]
#define __config_end eepromData[EEPROM_SIZE]
