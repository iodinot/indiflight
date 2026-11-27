/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <cstring>

extern "C" {
#include "ekf_config_migration/platform.h"
#include "ekf_config_migration/config_fixture.h"
#include "common/crc.h"
#include "config/config_eeprom.h"
#include "config/config_streamer.h"
#include "drivers/system.h"
#include "flight/ekf.h"
#include "flight/legacy_position.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"

}

#include "gtest/gtest.h"

namespace {
size_t writeOffset;
unsigned writeCalls, failureCalls;

class EkfConfigMigration : public testing::Test {
protected:
    size_t recordOffset;

    void SetUp() override
    {
        std::memset(eepromData, 0xff, sizeof(eepromData));
        eepromData[0] = EEPROM_CONF_VERSION;
        eepromData[1] = 0xbe;
        recordOffset = 2;
        writeCalls = failureCalls = 0;
        pgResetAll();
    }

    void addRecord(pgn_t id, const void *data, uint16_t size, uint8_t version = 0)
    {
        const uint16_t recordSize = size + 6;
        std::memcpy(eepromData + recordOffset, &recordSize, 2);
        std::memcpy(eepromData + recordOffset + 2, &id, 2);
        eepromData[recordOffset + 4] = version;
        eepromData[recordOffset + 5] = 0;
        std::memcpy(eepromData + recordOffset + 6, data, size);
        recordOffset += recordSize;
    }

    void finishImage()
    {
        eepromData[recordOffset++] = 0;
        eepromData[recordOffset++] = 0;
        const uint16_t crc = crc16_ccitt_update(0xffff, eepromData, recordOffset);
        eepromData[recordOffset++] = ~(crc >> 8);
        eepromData[recordOffset++] = ~crc;
        ASSERT_TRUE(isEEPROMStructureValid());
    }

    void addAirframe(uint8_t version = 0)
    {
        const savedAirframeConfig_t airframe = { 600 };
        addRecord(PG_MOTOR_CONFIG, &airframe, sizeof(airframe), version);
    }
};
}

extern "C" void config_streamer_init(config_streamer_t *streamer)
{
    std::memset(streamer, 0, sizeof(*streamer));
}

extern "C" void config_streamer_start(config_streamer_t *, uintptr_t base, int size)
{
    EXPECT_EQ(reinterpret_cast<uintptr_t>(eepromData), base);
    EXPECT_EQ(EEPROM_SIZE, size);
    writeOffset = 0;
    ++writeCalls;
    std::memset(eepromData, 0xff, sizeof(eepromData));
}

extern "C" int config_streamer_write(config_streamer_t *, const uint8_t *data, uint32_t size)
{
    if (writeOffset + size > sizeof(eepromData)) {
        ADD_FAILURE() << "Config write exceeds test Flash buffer";
        return -1;
    }
    std::memcpy(eepromData + writeOffset, data, size);
    writeOffset += size;
    return 0;
}

extern "C" int config_streamer_flush(config_streamer_t *) { return 0; }
extern "C" int config_streamer_finish(config_streamer_t *) { return 0; }
extern "C" void failureMode(failureMode_e) { ++failureCalls; }

TEST_F(EkfConfigMigration, MissingNewEkfGroupPreservesExistingAirframe)
{
    addAirframe();
    finishImage();
    EXPECT_TRUE(loadEEPROM());
    EXPECT_EQ(600u, savedAirframeConfig()->motorProtocol);
    EXPECT_EQ(1, savedEkfConfig()->use_attitude_estimate);
    EXPECT_EQ(1, savedEkfConfig()->use_position_estimate);
    EXPECT_EQ(0, legacyPositionConfig()->hoverThrottle);
}

TEST_F(EkfConfigMigration, NextSavePersistsNewGroupWithoutChangingDefaults)
{
    addAirframe();
    finishImage();
    ASSERT_TRUE(loadEEPROM());
    writeConfigToEEPROM();
    ASSERT_EQ(0u, failureCalls);
    ASSERT_EQ(1u, writeCalls);
    ASSERT_TRUE(isEEPROMStructureValid());
    EXPECT_EQ(2u + 6u + sizeof(savedAirframeConfig_t) + 6u + sizeof(ekfConfig_t) + 6u + sizeof(legacyPositionConfig_t) + 4u,
              writeOffset);
    pgResetAll();
    ASSERT_TRUE(loadEEPROM());
    EXPECT_EQ(600u, savedAirframeConfig()->motorProtocol);
    writeConfigToEEPROM();
    EXPECT_EQ(1u, writeCalls); // Second load/save finds both groups unchanged.
}

TEST_F(EkfConfigMigration, ExistingEkfOutputChoicesArePreserved)
{
    addAirframe();
    const ekfConfig_t disabled = {};
    addRecord(PG_EKF_CONFIG, &disabled, sizeof(disabled));
    finishImage();
    ASSERT_TRUE(loadEEPROM());
    EXPECT_EQ(0, savedEkfConfig()->use_attitude_estimate);
    EXPECT_EQ(0, savedEkfConfig()->use_position_estimate);
}

TEST_F(EkfConfigMigration, ExistingLegacyHoverCalibrationPersists)
{
    addAirframe();
    const legacyPositionConfig_t hover = { 400 };
    addRecord(PG_LEGACY_POSITION, &hover, sizeof(hover));
    finishImage();
    ASSERT_TRUE(loadEEPROM());
    EXPECT_EQ(400, legacyPositionConfig()->hoverThrottle);
}

TEST_F(EkfConfigMigration, MissingExistingGroupStillFails)
{
    const ekfConfig_t config = {};
    addRecord(PG_EKF_CONFIG, &config, sizeof(config));
    finishImage();
    EXPECT_FALSE(loadEEPROM());
}

TEST_F(EkfConfigMigration, IncompatibleExistingGroupVersionStillFails)
{
    addAirframe(1);
    finishImage();
    EXPECT_FALSE(loadEEPROM());
}

TEST_F(EkfConfigMigration, IncompatibleEkfGroupVersionStillFails)
{
    addAirframe();
    const ekfConfig_t config = {};
    addRecord(PG_EKF_CONFIG, &config, sizeof(config), 1);
    finishImage();
    EXPECT_FALSE(loadEEPROM());
}
