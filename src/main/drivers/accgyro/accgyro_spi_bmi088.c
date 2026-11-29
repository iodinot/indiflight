/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Bosch BMI088: independent SPI devices for the gyro and accelerometer.
 * Register definitions and timings: Bosch BST-BMI088-DS001.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_ACCGYRO_BMI088

#include "common/axis.h"
#include "common/utils.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_spi_bmi088.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/time.h"
#include "pg/gyrodev.h"

#define BMI088_SPI_HZ 10000000
#define BMI088_CHIP_ID_REG 0x00
#define BMI088_GYRO_ID 0x0f
#define BMI088_ACC_ID 0x1e
#define BMI088_RESET 0xb6
#define BMI088_GYRO_DATA 0x02
#define BMI088_GYRO_RANGE 0x0f
#define BMI088_GYRO_BANDWIDTH 0x10
#define BMI088_GYRO_POWER 0x11
#define BMI088_GYRO_HIGH_BANDWIDTH 0x13
#define BMI088_GYRO_RESET 0x14
#define BMI088_ACC_DATA 0x12
#define BMI088_ACC_TEMPERATURE 0x22
#define BMI088_ACC_CONFIG 0x40
#define BMI088_ACC_RANGE 0x41
#define BMI088_ACC_POWER_CONFIG 0x7c
#define BMI088_ACC_POWER_CONTROL 0x7d
#define BMI088_ACC_RESET 0x7e

// Separate chip selects are part of the board definition, not MPU CS aliases.
#ifndef BMI088_ACC_1_CS_PIN
#error BMI088 requires BMI088_ACC_1_CS_PIN
#endif
#ifndef BMI088_ACC_2_CS_PIN
#define BMI088_ACC_2_CS_PIN NONE
#endif

static const ioTag_t accCsnTags[] = {
    IO_TAG(BMI088_ACC_1_CS_PIN),
#ifdef USE_MULTI_GYRO
    IO_TAG(BMI088_ACC_2_CS_PIN),
#endif
};

typedef struct bmi088State_s {
    extDevice_t accDev;
    bool gyroReady;
    bool accReady;
} bmi088State_t;

static bmi088State_t states[ARRAYLEN(accCsnTags)];

static int bmi088DeviceIndex(const extDevice_t *dev)
{
    for (unsigned i = 0; i < ARRAYLEN(accCsnTags); i++) {
        const gyroDeviceConfig_t *config = gyroDeviceConfig(i);
        if (dev->busType_u.spi.csnPin == IOGetByTag(config->csnTag)
            && dev->bus->busType_u.spi.instance == spiInstanceByDevice(SPI_CFG_TO_DEV(config->spiBus))) {
            return i;
        }
    }
    return -1;
}

void bmi088SpiPreInit(const gyroDeviceConfig_t *config)
{
    if (config->index >= 0 && (unsigned)config->index < ARRAYLEN(accCsnTags)) {
        spiPreinitRegister(accCsnTags[config->index], IOCFG_IPU, 1);
    }
}

static bool gyroWriteChecked(const extDevice_t *dev, uint8_t reg, uint8_t value)
{
    spiWriteReg(dev, reg, value);
    delayMicroseconds(450);
    return spiReadRegMsk(dev, reg) == value;
}

uint8_t bmi088SpiDetect(const extDevice_t *dev)
{
    const int index = bmi088DeviceIndex(dev);
    if (index < 0) {
        return MPU_NONE;
    }
    states[index].gyroReady = false;
    spiSetClkPhasePolarity(dev, false); // mode 3
    if (spiReadRegMsk(dev, BMI088_CHIP_ID_REG) != BMI088_GYRO_ID) {
        return MPU_NONE;
    }

    spiWriteReg(dev, BMI088_GYRO_RESET, BMI088_RESET);
    delay(30);
    // 2000 dps, 2000 Hz ODR, 230 Hz bandwidth, normal power, filtered data.
    // Check configuration during detection: an init callback cannot report failure.
    if (spiReadRegMsk(dev, BMI088_CHIP_ID_REG) != BMI088_GYRO_ID
        || !gyroWriteChecked(dev, BMI088_GYRO_RANGE, 0x00)
        || !gyroWriteChecked(dev, BMI088_GYRO_BANDWIDTH, 0x81)
        || !gyroWriteChecked(dev, BMI088_GYRO_POWER, 0x00)
        || !gyroWriteChecked(dev, BMI088_GYRO_HIGH_BANDWIDTH, 0x00)) {
        return MPU_NONE;
    }
    return BMI_088_SPI;
}

// The accelerometer adds one dummy byte after the address; the gyro does not.
static bool accReadRegisters(const extDevice_t *dev, uint8_t reg, uint8_t *data, unsigned length)
{
    uint8_t tx[8] = { reg | 0x80, 0 };
    uint8_t rx[8];
    if (length > sizeof(tx) - 2 || !spiReadWriteBufRB(dev, tx, rx, length + 2)) {
        return false;
    }
    memcpy(data, &rx[2], length);
    return true;
}

static bool accWriteChecked(const extDevice_t *dev, uint8_t reg, uint8_t value)
{
    for (unsigned attempt = 0; attempt < 8; attempt++) {
        uint8_t actual;
        spiWriteReg(dev, reg, value);
        delay(1);
        if (accReadRegisters(dev, reg, &actual, 1) && actual == value) {
            return true;
        }
    }
    return false;
}

static bool bmi088GyroRead(gyroDev_t *gyro)
{
    const int index = bmi088DeviceIndex(&gyro->dev);
    uint8_t data[6];
    if (index < 0 || !states[index].gyroReady
        || !spiReadRegMskBufRB(&gyro->dev, BMI088_GYRO_DATA, data, sizeof(data))) {
        return false;
    }
    for (unsigned axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        gyro->gyroADCRaw[axis] = (int16_t)((uint16_t)data[axis * 2] | ((uint16_t)data[axis * 2 + 1] << 8));
    }
    return true;
}

static bool bmi088AccRead(accDev_t *acc)
{
    const int index = bmi088DeviceIndex(&acc->gyro->dev);
    uint8_t data[6];
    if (index < 0 || !states[index].accReady
        || !accReadRegisters(&states[index].accDev, BMI088_ACC_DATA, data, sizeof(data))) {
        return false;
    }
    for (unsigned axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        acc->ADCRaw[axis] = (int16_t)((uint16_t)data[axis * 2] | ((uint16_t)data[axis * 2 + 1] << 8));
    }
    return true;
}

static bool bmi088TemperatureRead(gyroDev_t *gyro, int16_t *temperature)
{
    const int index = bmi088DeviceIndex(&gyro->dev);
    uint8_t data[2];
    if (index < 0 || !states[index].accReady
        || !accReadRegisters(&states[index].accDev, BMI088_ACC_TEMPERATURE, data, sizeof(data))) {
        return false;
    }
    int16_t raw = ((uint16_t)data[0] << 3) | (data[1] >> 5);
    if (raw > 1023) {
        raw -= 2048;
    }
    *temperature = 23 + raw / 8; // Betaflight temperature API uses integer degrees C.
    return true;
}

static void bmi088GyroInit(gyroDev_t *gyro)
{
    // NxtPX4v2 does not expose a data-ready pin in its published hardware definition.
    // Use the existing timed polling path, at the actual BMI088 output rate.
    gyro->gyroModeSPI = GYRO_EXTI_NO_INT;
    const int index = bmi088DeviceIndex(&gyro->dev);
    if (index < 0) {
        return;
    }
    spiSetClkDivisor(&gyro->dev, spiCalculateDivider(1000000));
    // Both filter choices retain 2 kHz ODR. NORMAL uses 230 Hz;
    // OPTION_1 selects the wider 532 Hz filter for bench comparisons.
    const uint8_t bandwidth = gyro->hardware_lpf == GYRO_HARDWARE_LPF_OPTION_1 ? 0x80 : 0x81;
    states[index].gyroReady = gyroWriteChecked(&gyro->dev, BMI088_GYRO_BANDWIDTH, bandwidth);
    spiSetClkDivisor(&gyro->dev, spiCalculateDivider(BMI088_SPI_HZ));
}

static void bmi088AccInit(accDev_t *acc)
{
    acc->acc_1G = 1365; // 32768 / 24 for the +/-24g range (integer API).
}

bool bmi088SpiGyroDetect(gyroDev_t *gyro)
{
    if (gyro->mpuDetectionResult.sensor != BMI_088_SPI) {
        return false;
    }
    gyro->initFn = bmi088GyroInit;
    gyro->readFn = bmi088GyroRead;
    gyro->temperatureFn = bmi088TemperatureRead;
    gyro->scale = GYRO_SCALE_2000DPS;
    return true;
}

bool bmi088SpiAccDetect(accDev_t *acc)
{
    if (acc->mpuDetectionResult.sensor != BMI_088_SPI) {
        return false;
    }
    const int index = bmi088DeviceIndex(&acc->gyro->dev);
    if (index < 0 || !accCsnTags[index]) {
        return false;
    }
    bmi088State_t *state = &states[index];
    state->accReady = false;
    extDevice_t *dev = &state->accDev;
    if (!spiSetBusInstance(dev, gyroDeviceConfig(index)->spiBus)) {
        return false;
    }
    dev->busType_u.spi.csnPin = IOGetByTag(accCsnTags[index]);
    IOInit(dev->busType_u.spi.csnPin, OWNER_GYRO_CS, RESOURCE_INDEX(index));
    IOConfigGPIO(dev->busType_u.spi.csnPin, SPI_IO_CS_CFG);
    IOHi(dev->busType_u.spi.csnPin);
    spiSetClkPhasePolarity(dev, false);
    spiSetClkDivisor(dev, spiCalculateDivider(1000000));

    uint8_t id;
    // The first access following power-up/reset switches the accelerometer to SPI.
    accReadRegisters(dev, BMI088_CHIP_ID_REG, &id, 1);
    delay(1);
    if (!accReadRegisters(dev, BMI088_CHIP_ID_REG, &id, 1) || id != BMI088_ACC_ID) {
        return false;
    }
    spiWriteReg(dev, BMI088_ACC_RESET, BMI088_RESET);
    delay(5);
    accReadRegisters(dev, BMI088_CHIP_ID_REG, &id, 1);
    delay(1);
    if (!accReadRegisters(dev, BMI088_CHIP_ID_REG, &id, 1) || id != BMI088_ACC_ID
        || !accWriteChecked(dev, BMI088_ACC_POWER_CONTROL, 0x04)
        || !accWriteChecked(dev, BMI088_ACC_POWER_CONFIG, 0x00)
        || !accWriteChecked(dev, BMI088_ACC_CONFIG, 0x9c) // 1600 Hz, OSR2
        || !accWriteChecked(dev, BMI088_ACC_RANGE, 0x03)) { // +/-24g
        return false;
    }
    delay(50);
    spiSetClkDivisor(dev, spiCalculateDivider(BMI088_SPI_HZ));
    busDeviceRegister(dev);
    state->accReady = true;
    acc->initFn = bmi088AccInit;
    acc->readFn = bmi088AccRead;
    return true;
}
#endif
