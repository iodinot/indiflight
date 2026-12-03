/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

// Pin source: ArduPilot libraries/AP_HAL_ChibiOS/hwdef/NxtPX4v2/hwdef.dat.
#define TARGET_BOARD_IDENTIFIER "NXV2"
#define USBD_PRODUCT_STRING "IndiFlight NxtPX4v2"
#define USE_TARGET_CONFIG
#define USE_MOTOR_TEST_TIMEOUT
#define USE_MTF01P
#define USE_MICOVIO
#define UART_RX_BUFFER_SIZE 512
#define USE_FLOW_COLD_START
#define USE_MSP_BLACKBOX_SD_EXPORT
#define USE_RESET_STATUS_DIAGNOSTICS

// Fuse the companion computer's EXTERNAL_POSE with the onboard IMU.
#define DEFAULT_EKF_USE_ATTITUDE_ESTIMATE 1
#define DEFAULT_EKF_USE_POSITION_ESTIMATE 1
#define USE_EKF_CONFIG_MIGRATION
#define USE_EKF_BENCH_RECOVERY
#define USE_POSITION_HOLD_ON_ENTRY
#define USE_LEGACY_PID_POSITION

#define USE_VCP
#define USE_MSP_BLACKBOX_STREAM
#define USE_USB_DETECT
#define USB_DETECT_PIN PD0

#define LED0_PIN PD15
#define LED1_PIN PD11
#define LED2_PIN PB15
#define LED0_INVERTED
#define LED1_INVERTED
#define LED2_INVERTED

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN PA5
#define SPI1_MISO_PIN PA6
#define SPI1_MOSI_PIN PA7
#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN PB3
#define SPI3_MISO_PIN PB4
#define SPI3_MOSI_PIN PB2
#define USE_SPI_DEVICE_4
#define SPI4_SCK_PIN PE2
#define SPI4_MISO_PIN PE5
#define SPI4_MOSI_PIN PE6

#define GYRO_1_SPI_INSTANCE SPI1
#define GYRO_1_CS_PIN PA3
#define BMI088_ACC_1_CS_PIN PA2
#define GYRO_1_EXTI_PIN NONE
#define GYRO_1_ALIGN CW90_DEG_FLIP
#define GYRO_2_SPI_INSTANCE SPI4
#define GYRO_2_CS_PIN PC2
#define BMI088_ACC_2_CS_PIN PC13
#define GYRO_2_EXTI_PIN NONE
#define GYRO_2_ALIGN CW90_DEG_FLIP

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C1_SCL PB6
#define I2C1_SDA PB7
#define USE_I2C_DEVICE_4
#define I2C4_SCL PD12
#define I2C4_SDA PD13
#define I2C_DEVICE I2CDEV_1
#define BARO_I2C_INSTANCE I2CDEV_1
#define DEFAULT_BARO_DPS310
#define MAG_I2C_INSTANCE I2CDEV_4

#define USE_UART1
#define UART1_TX_PIN PA9
#define UART1_RX_PIN PA10
#define USE_UART2
#define UART2_TX_PIN PD5
#define UART2_RX_PIN PD6
#define USE_UART3
#define UART3_TX_PIN PD8
#define UART3_RX_PIN PD9
#define USE_UART4
#define UART4_TX_PIN PB9
#define UART4_RX_PIN PB8
#define USE_UART5
#define UART5_TX_PIN PB13
#define UART5_RX_PIN PB12
#define INVERTER_PIN_UART5 PD14
#define USE_UART7
#define UART7_TX_PIN NONE
#define UART7_RX_PIN PE7
#define USE_UART8
#define UART8_TX_PIN PE1
#define UART8_RX_PIN PE0
#define SERIAL_PORT_COUNT 8
#define DEFAULT_RX_FEATURE FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER SERIALRX_SBUS
#define SERIALRX_UART SERIAL_PORT_UART5

#define USE_SDCARD_SDIO
#undef USE_SDCARD_SPI
#define SDIO_DEVICE SDIODEV_1
#define SDIO_USE_4BIT true
// Keep the card at standard speed until a higher-speed mode is negotiated.
// The H7 SDMMC kernel runs at 200 MHz: 200 / (2 * 8) = 12.5 MHz.
#define SDCARD_SDIO_CLOCK_DIV 8
// Absorb SD write latency spikes at the full 500 Hz Blackbox rate.
#define AFATFS_NUM_CACHE_SECTORS 96
#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT
// Store configuration in the internal Flash sector reserved by the H743 linker.
// SD media is optional and remains available for blackbox logging.
#define SDIO_CK_PIN PC12
#define SDIO_CMD_PIN PD2
#define SDIO_D0_PIN PC8
#define SDIO_D1_PIN PC9
#define SDIO_D2_PIN PC10
#define SDIO_D3_PIN PC11

#define USE_ADC
#define ADC_INSTANCE ADC1
#define VBAT_ADC_PIN PC4
#define VBAT_ADC_INSTANCE ADC1
#define CURRENT_METER_ADC_PIN PC5
#define CURRENT_METER_ADC_INSTANCE ADC2
// DMAMUX options 8-10 reserve DMA2 streams 0-2 for ADC1-3.
#define ADC1_DMA_OPT 8
#define ADC2_DMA_OPT 9
#define ADC3_DMA_OPT 10
#define VBAT_SCALE_DEFAULT 102
#define CURRENT_METER_SCALE_DEFAULT 490
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define PINIO1_PIN PA4
#define PINIO2_PIN PC1
#define PINIO3_PIN PC0

#define USE_ESCSERIAL
#define USABLE_TIMER_CHANNEL_COUNT 8
#define TARGET_IO_PORTA 0xffff
#define TARGET_IO_PORTB 0xffff
#define TARGET_IO_PORTC 0xffff
#define TARGET_IO_PORTD 0xffff
#define TARGET_IO_PORTE 0xffff
#define TARGET_IO_PORTF 0xffff
#define TARGET_IO_PORTG 0xffff

