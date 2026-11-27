/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "platform.h"
#include "config_fixture.h"
#include "flight/legacy_position.h"
#include "pg/pg_ids.h"

uint8_t eepromData[EEPROM_SIZE];
PG_REGISTER_WITH_RESET_TEMPLATE(legacyPositionConfig_t, legacyPositionConfig, PG_LEGACY_POSITION, 0);
PG_RESET_TEMPLATE(legacyPositionConfig_t, legacyPositionConfig, .hoverThrottle = 0);
PG_REGISTER_WITH_RESET_TEMPLATE(savedAirframeConfig_t, savedAirframeConfig, PG_MOTOR_CONFIG, 0);
PG_RESET_TEMPLATE(savedAirframeConfig_t, savedAirframeConfig, .motorProtocol = 0);
PG_REGISTER_WITH_RESET_TEMPLATE(ekfConfig_t, savedEkfConfig, PG_EKF_CONFIG, 0);
PG_RESET_TEMPLATE(ekfConfig_t, savedEkfConfig,
    .use_attitude_estimate = 1,
    .use_position_estimate = 1
);
