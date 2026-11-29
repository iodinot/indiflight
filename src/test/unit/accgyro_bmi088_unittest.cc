/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <cstring>
#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_spi_bmi088.h"
#include "drivers/accgyro/gyro_sync.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "pg/gyrodev.h"

gyroDeviceConfig_t gyroDeviceConfig_SystemArray[MAX_GYRODEV_COUNT];
}

namespace {
SPI_TypeDef instances[4];
busDevice_t buses[4];
uint8_t registers[4][256]; // G0, A0, G1, A1; separate register files and CS.
bool accSpiActive[2];
bool busy;
bool dropBandwidthWrite;
ioTag_t preinitTags[2];
unsigned preinitCount;

const ioTag_t csTags[] = {IO_TAG(PA3), IO_TAG(PA2), IO_TAG(PC2), IO_TAG(PC13)};

int chipIndex(const extDevice_t *dev)
{
    for (unsigned i = 0; i < 4; i++) {
        if (dev->busType_u.spi.csnPin == IOGetByTag(csTags[i])) {
            return i;
        }
    }
    ADD_FAILURE() << "Access to an unexpected chip select";
    return 0;
}

void resetChip(unsigned chip)
{
    std::memset(registers[chip], 0, 256);
    registers[chip][0] = (chip & 1) ? 0x1e : 0x0f;
    if (chip & 1) {
        accSpiActive[chip / 2] = false;
    }
}

class Bmi088Test : public testing::Test {
protected:
    gyroDev_t gyros[2];
    accDev_t accelerometers[2];
    void SetUp() override
    {
        std::memset(gyros, 0, sizeof(gyros));
        std::memset(accelerometers, 0, sizeof(accelerometers));
        std::memset(buses, 0, sizeof(buses));
        std::memset(gyroDeviceConfig_SystemArray, 0, sizeof(gyroDeviceConfig_SystemArray));
        busy = false;
        dropBandwidthWrite = false;
        preinitCount = 0;
        for (unsigned i = 0; i < 4; i++) {
            resetChip(i);
        }
        for (unsigned i = 0; i < 2; i++) {
            auto &config = gyroDeviceConfig_SystemArray[i];
            config.index = i;
            config.spiBus = i ? 4 : 1;
            config.csnTag = csTags[i * 2];
            spiSetBusInstance(&gyros[i].dev, config.spiBus);
            gyros[i].dev.busType_u.spi.csnPin = IOGetByTag(config.csnTag);
            gyros[i].mpuDetectionResult.sensor = BMI_088_SPI;
            accelerometers[i].gyro = &gyros[i];
            accelerometers[i].mpuDetectionResult.sensor = BMI_088_SPI;
        }
    }
};

TEST_F(Bmi088Test, BothAccelerometerSelectsArePreinitializedHigh)
{
    bmi088SpiPreInit(gyroDeviceConfig(0));
    bmi088SpiPreInit(gyroDeviceConfig(1));
    ASSERT_EQ(2u, preinitCount);
    EXPECT_EQ(csTags[1], preinitTags[0]);
    EXPECT_EQ(csTags[3], preinitTags[1]);
}

TEST_F(Bmi088Test, GyroRequiresCorrectIdAndConfigurationReadback)
{
    EXPECT_EQ(BMI_088_SPI, bmi088SpiDetect(&gyros[0].dev));
    registers[2][0] = 0xff;
    EXPECT_EQ(MPU_NONE, bmi088SpiDetect(&gyros[1].dev));
    dropBandwidthWrite = true;
    EXPECT_EQ(MPU_NONE, bmi088SpiDetect(&gyros[0].dev));
}

TEST_F(Bmi088Test, GyroReadsSignedLittleEndianSamples)
{
    ASSERT_TRUE(bmi088SpiGyroDetect(&gyros[0]));
    gyros[0].initFn(&gyros[0]);
    const uint8_t sample[] = {0x00, 0x80, 0xff, 0x7f, 0xff, 0xff};
    std::memcpy(&registers[0][2], sample, sizeof(sample));
    ASSERT_TRUE(gyros[0].readFn(&gyros[0]));
    EXPECT_EQ(-32768, gyros[0].gyroADCRaw[0]);
    EXPECT_EQ(32767, gyros[0].gyroADCRaw[1]);
    EXPECT_EQ(-1, gyros[0].gyroADCRaw[2]);
    busy = true;
    EXPECT_FALSE(gyros[0].readFn(&gyros[0]));
}

TEST_F(Bmi088Test, AccelerometerDiscardsDummyByteAndUsesMatchingImu)
{
    ASSERT_TRUE(bmi088SpiAccDetect(&accelerometers[0]));
    ASSERT_TRUE(bmi088SpiAccDetect(&accelerometers[1]));
    const uint8_t sample0[] = {0x34, 0x12, 0x00, 0x80, 0xff, 0x7f};
    const uint8_t sample1[] = {0xfe, 0xff, 0x02, 0x00, 0x03, 0x00};
    std::memcpy(&registers[1][0x12], sample0, sizeof(sample0));
    std::memcpy(&registers[3][0x12], sample1, sizeof(sample1));
    ASSERT_TRUE(accelerometers[0].readFn(&accelerometers[0]));
    ASSERT_TRUE(accelerometers[1].readFn(&accelerometers[1]));
    EXPECT_EQ(0x1234, accelerometers[0].ADCRaw[0]);
    EXPECT_EQ(-32768, accelerometers[0].ADCRaw[1]);
    EXPECT_EQ(32767, accelerometers[0].ADCRaw[2]);
    EXPECT_EQ(-2, accelerometers[1].ADCRaw[0]);
    EXPECT_EQ(2, accelerometers[1].ADCRaw[1]);
    EXPECT_EQ(3, accelerometers[1].ADCRaw[2]);
    busy = true;
    EXPECT_FALSE(accelerometers[0].readFn(&accelerometers[0]));
}

TEST_F(Bmi088Test, MissingAccelerometerIsNotReportedAsPresent)
{
    registers[1][0] = 0xff;
    EXPECT_FALSE(bmi088SpiAccDetect(&accelerometers[0]));
    EXPECT_EQ(nullptr, accelerometers[0].readFn);
}

TEST_F(Bmi088Test, TemperatureSignExtensionAndSensorPairing)
{
    ASSERT_TRUE(bmi088SpiGyroDetect(&gyros[0]));
    ASSERT_TRUE(bmi088SpiGyroDetect(&gyros[1]));
    ASSERT_TRUE(bmi088SpiAccDetect(&accelerometers[0]));
    ASSERT_TRUE(bmi088SpiAccDetect(&accelerometers[1]));
    registers[1][0x22] = 1; // +1C
    registers[3][0x22] = 246; // raw -80, -10C offset
    int16_t temperature;
    ASSERT_TRUE(gyros[0].temperatureFn(&gyros[0], &temperature));
    EXPECT_EQ(24, temperature);
    ASSERT_TRUE(gyros[1].temperatureFn(&gyros[1], &temperature));
    EXPECT_EQ(13, temperature);
}

TEST_F(Bmi088Test, SamplingRatesMatchConfiguredHardware)
{
    EXPECT_EQ(2000, gyroSetSampleRate(&gyros[0]));
    EXPECT_EQ(1600, gyros[0].accSampleRateHz);
    EXPECT_EQ(GYRO_RATE_2000_Hz, gyros[0].gyroRateKHz);
    ASSERT_TRUE(bmi088SpiGyroDetect(&gyros[0]));
    gyros[0].initFn(&gyros[0]);
    EXPECT_EQ(GYRO_EXTI_NO_INT, gyros[0].gyroModeSPI);
}

TEST_F(Bmi088Test, FailedFilterConfigurationPreventsGyroSamples)
{
    ASSERT_TRUE(bmi088SpiGyroDetect(&gyros[0]));
    registers[0][0x10] = 0;
    dropBandwidthWrite = true;
    gyros[0].initFn(&gyros[0]);
    EXPECT_FALSE(gyros[0].readFn(&gyros[0]));
    dropBandwidthWrite = false;
    gyros[0].initFn(&gyros[0]);
    EXPECT_TRUE(gyros[0].readFn(&gyros[0]));
    EXPECT_EQ(0x81, registers[0][0x10]);
    gyros[0].hardware_lpf = GYRO_HARDWARE_LPF_OPTION_1;
    gyros[0].initFn(&gyros[0]);
    EXPECT_EQ(0x80, registers[0][0x10]);
}
} // namespace

extern "C" {
IO_t IOGetByTag(ioTag_t tag) { return reinterpret_cast<IO_t>(static_cast<uintptr_t>(tag)); }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}
void IOConfigGPIO(IO_t, ioConfig_t) {}
void IOHi(IO_t) {}
void delay(uint32_t) {}
void delayMicroseconds(uint32_t) {}
void busDeviceRegister(const extDevice_t *) {}
void spiPreinitRegister(ioTag_t tag, uint8_t, uint8_t)
{
    ASSERT_LT(preinitCount, 2u);
    preinitTags[preinitCount++] = tag;
}
SPI_TypeDef *spiInstanceByDevice(SPIDevice device) { return &instances[device]; }
bool spiSetBusInstance(extDevice_t *dev, uint32_t device)
{
    dev->bus = &buses[device - 1];
    dev->bus->busType_u.spi.instance = &instances[device - 1];
    return true;
}
uint16_t spiCalculateDivider(uint32_t) { return 2; }
void spiSetClkDivisor(const extDevice_t *, uint16_t) {}
void spiSetClkPhasePolarity(const extDevice_t *, bool) {}
uint8_t spiReadRegMsk(const extDevice_t *dev, uint8_t reg)
{
    return registers[chipIndex(dev)][reg];
}
void spiWriteReg(const extDevice_t *dev, uint8_t reg, uint8_t value)
{
    const unsigned chip = chipIndex(dev);
    if (value == 0xb6 && (reg == 0x14 || reg == 0x7e)) {
        resetChip(chip);
    } else if (!(dropBandwidthWrite && !(chip & 1) && reg == 0x10)) {
        registers[chip][reg] = value;
    }
}
bool spiReadRegMskBufRB(const extDevice_t *dev, uint8_t reg, uint8_t *data, uint8_t length)
{
    if (busy) return false;
    const int chip = chipIndex(dev);
    EXPECT_EQ(0, chip & 1) << "Gyro protocol must not be used for the accelerometer";
    std::memcpy(data, &registers[chip][reg], length);
    return true;
}
bool spiReadWriteBufRB(const extDevice_t *dev, uint8_t *tx, uint8_t *rx, int length)
{
    if (busy) return false;
    const int chip = chipIndex(dev);
    EXPECT_EQ(1, chip & 1);
    EXPECT_NE(0, tx[0] & 0x80);
    EXPECT_GE(length, 3);
    rx[0] = 0xaa;
    rx[1] = 0x55; // Dummy byte deliberately differs from the data.
    const unsigned reg = tx[0] & 0x7f;
    for (int i = 2; i < length; i++) {
        rx[i] = accSpiActive[chip / 2] ? registers[chip][reg + i - 2] : 0;
    }
    accSpiActive[chip / 2] = true;
    return true;
}
}
