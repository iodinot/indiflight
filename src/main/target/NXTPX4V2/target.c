/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <stdbool.h>
#include <stdint.h>
#include "platform.h"
#include "drivers/io.h"
#include "drivers/timer.h"
#include "drivers/dma.h"
#include "common/time.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "pg/pg.h"

// Preserve connector numbering M1-M8; this is not a vehicle motor-order preset.
const timerHardware_t timerHardware[USABLE_TIMER_CHANNEL_COUNT] = {
    DEF_TIM(TIM1, CH1, PE9,  TIM_USE_MOTOR, 0, 0, 0),
    DEF_TIM(TIM1, CH2, PE11, TIM_USE_MOTOR, 0, 1, 0),
    DEF_TIM(TIM1, CH3, PE13, TIM_USE_MOTOR, 0, 2, 0),
    DEF_TIM(TIM1, CH4, PE14, TIM_USE_MOTOR, 0, 3, 0),
    DEF_TIM(TIM2, CH3, PB10, TIM_USE_MOTOR, 0, 4, 1),
    DEF_TIM(TIM2, CH4, PB11, TIM_USE_MOTOR, 0, 5, 1),
    DEF_TIM(TIM3, CH3, PB0,  TIM_USE_MOTOR, 0, 6, 2),
    DEF_TIM(TIM3, CH4, PB1,  TIM_USE_MOTOR, 0, 7, 2),
};

void targetConfiguration(void)
{
    // SPL06 is register-compatible with DPS310; its address on this board is 0x77.
    barometerConfigMutable()->baro_i2c_address = 0x77;
    // Board-independent motor/INDI parameters require the actual airframe data.
    // Leave the upstream motor protocol default DISABLED until bench validation.
}
