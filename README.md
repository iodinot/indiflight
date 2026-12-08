# Sparrone0 · IndiFlight

Sparrone0 在 TU Delft 的 IndiFlight 研究固件上增加了两款 STM32H743 板卡支持、室内定位和板上神经网络控制。原项目提供 INDI 控制器和串口位姿接口，以下改动均以 `tudelft/indiflight` 的 `15b7626` 为比较基线。[上游基线](https://github.com/tudelft/indiflight/tree/15b762626a35be4be4c9af92d138072ed36911f3) · [Sparrone0 固件分支](https://github.com/iodinot/indiflight/tree/sparrone0/firmware) · [构建与验证](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/docs/Sparrone0.md)

## 相对上游的改进

1. **DM-FC01 移植 PX4 EKF2。** 飞控将陀螺仪和加速度计按各自采样时间积分，把增量角和增量速度送入 PX4 v1.16.0 的单实例估计器。使用动捕或 VIO 时，EKF2 融合外部水平位置、高度、速度和偏航。使用光流时，由光流辅助水平运动估计，测距提供高度参考。输出预测器把姿态、速度和位置推算到当前 IMU 时刻，供飞控控制链读取。该配置关闭气压计、GNSS 和磁罗盘融合。[PX4 源码版本](https://github.com/PX4/PX4-Autopilot/tree/6ea3539157ca358c70a515878b77077af7d4611d) · [EKF2 适配层](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/ekf2-lib/indiflight_ekf2.cpp) · [飞控调度与输出](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/px4_navigation.c)

2. **回移 Betaflight 4.5 的 EzLanding 混控。** 上游 IndiFlight 基于 Betaflight 4.4 维护线。本分支按功能引入了 Betaflight 的油门相关 EzLanding 算法。手动降落时，如果姿态修正要求混控器抬高总油门，算法会限制这部分增量；飞手加大姿态杆偏转时，可用的修正幅度随之增大。实现通过 `mixer_type = EZLANDING` 选择，默认值为 `LEGACY`。Legacy PID 的 Position 模式有独立的推力处理路径。[Betaflight PR #12094](https://github.com/betaflight/betaflight/pull/12094) · [混控实现](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/mixer_ezlanding.h) · [生效条件](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/mixer.c)

3. **支持四种室内定位输入。** 飞控可接收经 MSP 转发的动捕或外部 VIO，也可直接从串口接收微空 VIO 里程计或 MTF-01P 光流与测距。飞控在启动时选择主源；等待主源超时后，可在备用传感器数据有效时选用机载来源。同次启动会保留已选来源，避免切入另一套局部坐标。微空 VIO 在地面失跟后，固件支持在锁定状态下重建定位原点。[选源与融合](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/px4_navigation.c) · [微空 VIO](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/io/micovio.c) · [MTF-01P](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/io/mtf01p.c)

4. **Position 支持速度摇杆和 Legacy PID 内环。** 水平杆按当前航向生成水平目标速度，油门杆以中位为零竖直速度。水平杆回中后先减速，速度降下来并稳定后再捕获保持点。切出 Position 后重新进入时，控制器按当前位置重新捕获目标。接入 Legacy PID 时，用标定的悬停油门把外环推力换算为电机油门，并补偿倾斜造成的竖直推力损失。[摇杆逻辑](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/position_sticks.c) · [推力换算](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/legacy_position.c) · [重复进模回归](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/test/unit/position_reentry_unittest.cc)

5. **Jetson NX 与 H743 分担视觉策略推理。** 视觉策略在 NX 上编码深度图，经 USB MSP 将带时间戳的特征送入 H743。飞控侧组装目标相对位置、机体系速度、重力方向、角速度和四路机械转速，运行剩余网络并生成四路电机指令。遥控器三档分别选择停算、影子推理和有条件接管。飞控锁定时可通过 MSP 更新已支持网络结构的权重，按长度和 CRC 校验后再选用。[观测定义](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/policy_observation.c) · [视觉特征接口](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/visual_feature.c) · [权重管理](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/policy_bank.c) · [接管与退出](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/policy_shadow.c)

6. **适配 NXTPX4V2 和达妙 DM-FC01，改进记录与诊断。** 增加两块板的外设映射和 BMI088 驱动。H7 的 SDIO 写卡路径处理 DMA 传输状态，飞控锁定后支持按块导出 TF 卡上的 Blackbox 日志。USB CDC 增加接收缓冲及断开重连处理。DM-FC01 还通过 MSP 提供 EKF2 的融合时间、创新量、拒绝状态和复位计数，便于排查定位失效。[NXTPX4V2 配置](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/target/NXTPX4V2/target.h) · [DM-FC01 配置](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/target/DMFC01/target.h) · [日志导出](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/blackbox/blackbox_sd_export.c) · [EKF2 诊断接口](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/main/flight/px4_debug.h)

## 验证范围

发布记录覆盖 DM-FC01 固件编译和链接，以及 11 组共 70 项主机回归。本次文档核对还单独运行了 EzLanding 的场景与边界测试。以上结果覆盖构建和相应代码行为；实飞性能需结合具体机体、传感器和配置评估。[验证项目与复现命令](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/docs/Sparrone0.md) · [EzLanding 测试](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/src/test/unit/mixer_ezlanding_smoke.c)

## 上游 IndiFlight 项目说明

![Indiflight](docs/assets/images/IndiflightLogoFull.png)

This is a direct fork of the 4.4-maintenance branch of Betaflight, implementing an Incremental Nonlinear Dynamic Inversion controller. Also, UART serial telemetry and uplink is improved, so that offboard position estimation via optical cameras, or even offboard control is possible. This version is meant as research software into the control of UAV and is extremely experimental: you will probably hurt yourself or others if you just flash it and expect it to work.

Supporting software:
[![Github](https://img.shields.io/badge/Github-indiflight_support-blue?logo=github)](https://github.com/tudelft/indiflightSupport) Contains simulation, groundstation softare, information on research papers connected with Indiflight and  Documentation on Drone builds/setups.

## Building using docker -- the preferred way

(tested on Ubuntu 22.04, install docker like https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository).

### Step 1 -- Create a docker image:

    docker build . -t indiflight


### Step 2 -- Create a `make/local.mk`

This defines the build configuration. For the Mateksys H743 you can use the 
following file (to do that for other FCs, check https://github.com/betaflight/config/):

```Makefile
########## TARGET CONFIG
TARGET = STM32H743
EXTRA_FLAGS = $(EXTRA_FLAGS_CMDLINE) -D'BUILD_KEY=4880cd41e59e44642e41c3f6344b3993' -D'RELEASE_NAME=4.4.2' -D'BOARD_NAME=MATEKH743' -D'MANUFACTURER_ID=MTKS' -DCLOUD_BUILD -DUSE_GYRO -DUSE_GYRO_SPI_ICM42605 -DUSE_GYRO_SPI_ICM42688P -DUSE_GYRO_SPI_MPU6000 -DUSE_GYRO_SPI_MPU6500 -DUSE_ACC -DUSE_ACC_SPI_ICM42605 -DUSE_ACC_SPI_ICM42688P -DUSE_ACC_SPI_MPU6000 -DUSE_ACC_SPI_MPU6500 -DUSE_DSHOT -DUSE_LED_STRIP -DUSE_MAX7456 -DUSE_OSD -DUSE_OSD_HD -DUSE_OSD_SD -DUSE_PINIO -DUSE_BLACKBOX -DUSE_SDCARD -DUSE_SERIALRX -DUSE_SERIALRX_SBUS -DUSE_SERIALRX_CRSF -DUSE_TELEMETRY -DUSE_TELEMETRY_SMARTPORT

########## FURTHER OPTIONS
# Developer options
#EXTRA_FLAGS += -DUSE_BENCHMARK -DUSE_STACK_CHECK

# indi config:
EXTRA_FLAGS += -DUSE_INDI

# telemetry config:
EXTRA_FLAGS += -DUSE_TELEMETRY -DUSE_TELEMETRY_PI -DPI_STATS -DPI_USE_PRINT_MSGS -DUSE_GPS_PI

# higher level controllers / estimators
#EXTRA_FLAGS += -DUSE_EKF
EXTRA_FLAGS += -DUSE_POS_CTL -DUSE_VEL_CTL
EXTRA_FLAGS += -DUSE_GPS
EXTRA_FLAGS += -DUSE_TRAJECTORY_TRACKER

# DANGEROUS modes!!
#EXTRA_FLAGS += -DUSE_ACCEL_RPM_FILTER 
#EXTRA_FLAGS += -DUSE_THROW_TO_ARM -DUSE_THROWING_WITHOUT_POSITION
#EXTRA_FLAGS += -DUSE_CATAPULT
#EXTRA_FLAGS += -DUSE_LEARNER
#EXTRA_FLAGS += -DUSE_NN_CONTROL
```

### Step 3 -- First flash and configuration

Run docker image, which outputs a `./obj/*.hex` file, which can be flashed via
the [configurator](https://github.com/tudelft/indiflight-configurator) (**use "Full chip erase" option**):

    docker run -v ./:/indiflight indiflight

Now you still need to load a suitable profile via the [configurator](https://github.com/tudelft/indiflight-configurator) 
that defines the runtime-config, which is board-dependent, but also drone-dependent.
See https://github.com/tudelft/indiflightSupport for that.


### Step 4 -- Subsequent compilations

The next compilations can be much faster, without full chip erase, and even
without the configurator at all. Boot the flight controller into DFU-mode by
pressing the boot button while powering on. Then compile and flash at the same
time:

    docker run --privileged -v ./:/indiflight indiflight dfu_flash

See below for how to use a companion computer to flash and debug even faster


### Step 5 -- Other useful arguments to the container

All arguments after the image tag `indiflight`, are directly passed to `make`. Examples are:
```sh
clean                       # delete all relevant object files
DEBUG=GDB                   # no optimisations and with debug symbols (run clean before!)
DEBUG=GDB dfu_flash         # dito, but then flash via dfu after
DEBUG=GDB remote_flash_swd  # dito, but then flash via swd on a companion computer
```


## Flashing and Debugging over raspberry pi companion computer

For context, see REAMDME's of https://github.com/tudelft/racebian.

Furthermore, install:

    apt install gdb-multiarch binutils-multiarch sshpass

If connected to the racebian raspberry via wifi (such that it has ip 10.0.0.1, user pi and password pi), the following can be used to flash:

    docker run -v ./:/indiflight indiflight remote_flash_swd
    #docker run -v ./:/indiflight indiflight DEBUG=GDB remote_flash_swd

To debug within VScode, just hit `CTRL+SHIFT+D`, hit play and be a little bit patient (15sec or so? Then youll be taken to the start of `main()`).

DO NOT CLICK ON `Global` variables, this froze and crashed by VScode.

You can reset and execution of betaflight by typing `monitor reset` in the `DEBUG CONSOLE`.


# From Original Betaflight README

## Betaflight Releases

https://github.com/betaflight/betaflight/releases

## Open Source / Contributors

Betaflight is software that is **open source** and is available free of charge without warranty to all users.

Betaflight is forked from Cleanflight, so thanks goes to all those whom have contributed to Cleanflight and its origins.

Origins for this fork (Thanks!):
* **Alexinparis** (for MultiWii),
* **timecop** (for Baseflight),
* **Dominic Clifton** (for Cleanflight),
* **borisbstyle** (for Betaflight), and
* **Sambas** (for the original STM32F4 port).

The Betaflight Configurator is forked from Cleanflight Configurator and its origins.

Origins for Betaflight Configurator:
* **Dominic Clifton** (for Cleanflight configurator), and
* **ctn** (for the original Configurator).

Big thanks to current and past contributors:
* Budden, Martin (martinbudden)
* Bardwell, Joshua (joshuabardwell)
* Blackman, Jason (blckmn)
* ctzsnooze
* Höglund, Anders (andershoglund)
* Ledvina, Petr (ledvinap) - **IO code awesomeness!**
* kc10kevin
* Keeble, Gary (MadmanK)
* Keller, Michael (mikeller) - **Configurator brilliance**
* Kravcov, Albert (skaman82) - **Configurator brilliance**
* MJ666
* Nathan (nathantsoi)
* ravnav
* sambas - **bringing us the F4**
* savaga
* Stålheim, Anton (KiteAnton)

And many many others who haven't been mentioned....
