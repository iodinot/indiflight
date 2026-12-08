# Sparrone0 的 IndiFlight 固件

本分支基于 tudelft/indiflight 的 `indi` 分支提交 `15b762626a35be4be4c9af92d138072ed36911f3`。板级目标为 NXTPX4V2 和 DMFC01。本次发布验证的目标为 DMFC01。

| 模块 | 项目修改 | 代码入口 |
| --- | --- | --- |
| 硬件和记录 | 飞控引脚、BMI088、SDIO 写卡与 Blackbox 日志导出、USB CDC 重连 | `src/main/target/{NXTPX4V2,DMFC01}`、`src/main/blackbox`、`src/main/vcp_hal` |
| 定位 | 动捕、外部 VIO、机载光流的冷启动选源，微空串口里程计及地面失效后的恢复 | `src/main/io/{external_pos,micovio,mtf01p}.c`、`src/main/flight/flow_position.c` |
| 状态估计 | 在 DMFC01 接入 PX4 EKF2，提供融合、调参和输出诊断 | `ekf2-lib`、`src/main/flight/px4_navigation.c` |
| 位置控制 | Legacy PID 接入位置外环、速度摇杆和停杆捕获、控制权交回后重新捕获目标 | `src/main/flight/{pos_ctl,legacy_position,position_sticks}.c` |
| 板上策略 | Policy 观测、影子推理与实际接管、USB 权重切换、NX 特征输入、H743 直接电机输出头 | `src/main/flight/{policy_observation,policy_shadow,policy_bank,visual_feature,column_head}.c` |

## 构建 DMFC01

需要 GNU Arm Embedded 10.3.1（含 C++ 标准库头文件）、GNU Make、Python 3、PyYAML、Jinja2 和 semver。以下命令从本仓库根目录执行。在相邻目录检出 PX4 v1.16.0 的固定版本，并应用跟随固件保存的光流与测距补丁。补丁只应用一次。

```bash
git submodule update --init --recursive
git clone --depth 1 --branch v1.16.0 https://github.com/PX4/PX4-Autopilot.git ../PX4-Autopilot-v1.16.0
test "$(git -C ../PX4-Autopilot-v1.16.0 rev-parse HEAD)" = 6ea3539157ca358c70a515878b77077af7d4611d
git -C ../PX4-Autopilot-v1.16.0 apply "$PWD/ekf2-lib/patches/px4-v1.16.0-flow-range.patch"
python3 ekf2-lib/build.py --px4 ../PX4-Autopilot-v1.16.0 --arm-bin "$(dirname "$(command -v arm-none-eabi-g++)")"
make -j6 TARGET=DMFC01 ./obj/indiflight_5.0.0_DMFC01.hex
```

## 验证范围

在 Linux 构建机以项目留存的 PX4 源码编译了 51 个 EKF2 编译单元，链接生成 DMFC01 HEX。以下 11 组主机回归共通过 70 项测试，覆盖位置模式重新进入、两种视觉策略输出路径、观测构造、Legacy PID 位置控制、微空恢复、摇杆、SDIO、光流定位、MTF 和 BMI088。飞行稳定性、装机参数及具体 TF 卡的可写状态需要在相应实机上验证。

```bash
make -C lib/main/pi-protocol generate CONFIG=config.yaml
make -C src/test -j4 CC=gcc CXX=g++ \
  COMMON_FLAGS='-g -O0 -DUNIT_TEST -isystem ../../lib/test/gtest/inc -MMD -MP -fcommon -pthread' \
  test_policy_direct_route_unittest test_policy_route_unittest \
  test_position_reentry_unittest test_policy_observation_unittest \
  test_legacy_position_unittest test_micovio_recovery_unittest \
  test_position_sticks_unittest test_sdcard_sdio_unittest test_flow_position_unittest \
  test_mtf01p_unittest test_accgyro_bmi088_unittest
```
