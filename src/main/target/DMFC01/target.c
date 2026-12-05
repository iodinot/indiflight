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

// Physical PWM1 through PWM8 as labeled on the DM-FC01 connectors.
const timerHardware_t timerHardware[USABLE_TIMER_CHANNEL_COUNT] = {
    DEF_TIM(TIM1, CH1, PE9,  TIM_USE_MOTOR, 0, 0, 0),
    DEF_TIM(TIM1, CH2, PE11, TIM_USE_MOTOR, 0, 1, 0),
    DEF_TIM(TIM1, CH3, PE13, TIM_USE_MOTOR, 0, 2, 0),
    DEF_TIM(TIM1, CH4, PE14, TIM_USE_MOTOR, 0, 3, 0),
    DEF_TIM(TIM3, CH4, PB1,  TIM_USE_MOTOR, 0, 7, 2),
    DEF_TIM(TIM3, CH3, PB0,  TIM_USE_MOTOR, 0, 6, 2),
    DEF_TIM(TIM2, CH3, PB10, TIM_USE_MOTOR, 0, 4, 1),
    DEF_TIM(TIM2, CH4, PB11, TIM_USE_MOTOR, 0, 5, 1),
};

static void setBoardOutput(ioTag_t tag, bool high)
{
    const IO_t pin = IOGetByTag(tag);
    IOInit(pin, OWNER_SYSTEM, 0);
    IOWrite(pin, high);
    IOConfigGPIO(pin, IOCFG_OUT_PP);
}

void targetPreInit(void)
{
    setBoardOutput(IO_TAG(PB5), true);   // SPA06 address select, 0x77.
    setBoardOutput(IO_TAG(PD14), false); // BMI088 heater.
    setBoardOutput(IO_TAG(PD15), false); // ICM45686 heater.
}

void targetConfiguration(void)
{
    // The internal pressure sensor is at 0x77.
    barometerConfigMutable()->baro_i2c_address = 0x77;
    // Board-independent motor/INDI parameters require the actual airframe data.
    // Leave the upstream motor protocol default DISABLED until bench validation.
}
