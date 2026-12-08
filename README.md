# IndiFlight for Sparrone0

Research flight firmware for the NXTPX4V2 and DM-FC01 boards, based on TU Delft's IndiFlight. The Sparrone0 source lives on the `sparrone0/firmware` branch. [Firmware source](https://github.com/iodinot/indiflight/tree/sparrone0/firmware) · [Upstream IndiFlight](https://github.com/tudelft/indiflight/tree/15b762626a35be4be4c9af92d138072ed36911f3)

## Changes

- **State estimation.** Ported PX4 v1.16.0 EKF2 to DM-FC01. It fuses IMU data with external odometry or optical flow and range.
- **Landing.** Backported Betaflight 4.5 EzLanding to limit how much the mixer can raise throttle during manual landings. [Betaflight PR #12094](https://github.com/betaflight/betaflight/pull/12094)
- **Indoor localization.** Added startup selection for motion capture, external VIO, MicoVIO and MTF-01P optical flow. Optical flow can take over at startup if the preferred source is unavailable.
- **Position control.** Added velocity commands from the sticks and support for the legacy PID controller. Re-entering Position mode captures a fresh hold point.
- **Neural control.** The Jetson NX encodes depth images. The H743 receives the features over USB and runs the control policy in shadow or active mode.
- **Hardware and logging.** Added board support and a BMI088 driver, revised SDIO writes, and added Blackbox log export over USB.

## Build and test

The DM-FC01 build and 70 host tests passed for the documented firmware revision. [Build instructions and test commands](https://github.com/iodinot/indiflight/blob/sparrone0/firmware/docs/Sparrone0.md)
