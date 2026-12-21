//
// Created by matthias on 5/4/25.
//

#ifndef TIMER_H
#define TIMER_H

#include "../main.h"

// Time in microseconds since systemTimerStart(). It reads TIM5, a 32-bit timer that counts at 1 MHz in hardware.
// Upstream counted this time in the 1 MHz TIM6 interrupt. That interrupt has a low priority and lost about 12 %
// of the ticks while the motors ran (lotb measurement, 2026-12-21).
#define microSeconds (TIM5->CNT)

void delayus(uint32_t delay);

void systemTimerStart(void);

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef * htim);

HAL_TIM_ActiveChannel convertChanalToActiveChanal(uint16_t chanal);

#define doEveryXuSeconds(func, interval, lastExecutionTime)\
{ \
        if((microSeconds) - (lastExecutionTime) >= (interval)){ \
            lastExecutionTime = microSeconds; \
            func; \
        } \
}

#define doAfterXuSeconds(func, interval, startTime) \
{ \
    if((microSeconds) - (startTime) >=  (interval)){ \
        func; \
    } \
}


#endif //TIMER_H