LD_SCRIPT = $(LINKER_DIR)/stm32_flash_h743_2m.ld
H743xI_TARGETS += $(TARGET)
HSE_VALUE = 16000000
INDIFLIGHT_STACK_BYTES = 0x4000
FEATURES += VCP SDCARD_SDIO

# Define feature gates before common_pre.h is processed.
EXTRA_FLAGS += -DCLOUD_BUILD -DH7_EXTERNAL_CORE_SUPPLY -DBOARD_NAME=DMFC01 -DMANUFACTURER_ID=DMIA \
    -DUSE_GYRO -DUSE_ACC -DUSE_ACCGYRO_BMI088 -DUSE_DSHOT \
    -DUSE_BLACKBOX -DUSE_SDCARD -DUSE_BARO -DUSE_BARO_DPS310 -DUSE_MAG \
    -DUSE_SERIALRX -DUSE_SERIALRX_SBUS -DUSE_SERIALRX_CRSF \
    -DUSE_TELEMETRY -DUSE_TELEMETRY_CRSF -DUSE_TELEMETRY_PI \
    -DPI_STATS -DPI_USE_PRINT_MSGS -DUSE_GPS_PI -DUSE_GPS \
    -DUSE_INDI -DUSE_POS_CTL -DUSE_VEL_CTL -DUSE_TRAJECTORY_TRACKER -DUSE_PINIO -DUSE_EKF -DUSE_VISUAL_FEATURE -DUSE_POLICY_OBSERVATION -DUSE_POLICY_BANK -DUSE_POLICY_SHADOW -DUSE_STACK_CHECK -DUSE_POLICY_TAKEOVER

TARGET_SRC = \
    flight/policy_bank.c \
    flight/column_shadow.c \
    flight/column_head.c \
    flight/visual_feature.c \
    flight/flow_position.c \
    flight/motor_test.c \
    flight/policy_observation.c \
    flight/policy_shadow.c \
    flight/sparrone0_policy.c \
    blackbox/blackbox_sd_export.c \
    drivers/accgyro/accgyro_mpu.c \
    drivers/accgyro/accgyro_spi_bmi088.c \
    drivers/inverter.c \
    $(addprefix drivers/barometer/,$(notdir $(wildcard $(SRC_DIR)/drivers/barometer/*.c))) \
    $(addprefix drivers/compass/,$(notdir $(wildcard $(SRC_DIR)/drivers/compass/*.c)))
