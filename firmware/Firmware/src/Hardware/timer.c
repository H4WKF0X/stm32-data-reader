//
// Created by matthias on 5/4/25.
//
#include "main.h"
#include "Sensors/adcPorts-batteryVoltage.h"
#include "Sensors/adcInit.h"
#include "Sensors/bemf.h"
#include "Actors/motor.h"
#include "Hardware/timer.h"
#include "communication_with_pi.h"
#include "Hardware/timerInit.h"
#include <stdio.h>

void systemTimerStart(void)
{
    // TIM5 is on APB1. With an APB1 prescaler above 1, its timer clock is two times PCLK1.
    const uint32_t apb1_multiplier = ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) ? 1u : 2u;
    const uint32_t timer_clock_hz = apb1_multiplier * HAL_RCC_GetPCLK1Freq();
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->CR1 = 0;
    TIM5->PSC = timer_clock_hz / 1000000u - 1u;
    TIM5->ARR = 0xFFFFFFFFu;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CNT = 0;
    TIM5->CR1 = TIM_CR1_CEN;

    // TIM6 still runs the BEMF scheduling and the analog update at 1 MHz. It no longer keeps the time.
    HAL_TIM_Base_Start_IT(&htim6);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    //timer for time measurement - is called every
    if (htim->Instance == TIM6)
    {

        if (!(rxBuffer.systemShutdown & SHUTDOWN_MOTOR) && !(rxBuffer.featureFlags & FEATURE_BEMF_DISABLE))
        {
            bemf_watchdog_check(microSeconds);

            static uint32_t bemfLastStart = 0;
            doEveryXuSeconds(stop_motors_for_bemf_conv(), BEMF_SAMPLING_INTERVAL, bemfLastStart);

            if (bemfState == WAITING_TO_START)
            {
                doAfterXuSeconds(startBemfReading(), BEMF_CONVERSION_START_DELAY_TIME, bemfLastStart);
            }

            // Detect BEMF stall — if the ADC callback hasn't fired for
            // a full sampling interval, something is stuck.
            static uint32_t lastSeenBemfConv = 0;
            static uint32_t bemfStallStart = 0;
            if (bemfConvCount != lastSeenBemfConv)
            {
                lastSeenBemfConv = bemfConvCount;
                bemfStallStart = microSeconds;
            }
            else if (microSeconds - bemfStallStart >= BEMF_SAMPLING_INTERVAL * 2)
            {
                printf("[stp] ERROR: BEMF stall! st=%d mot=%d conv=%lu\r\n",
                       (int)bemfState, (int)bemfCurrentMotor,
                       (unsigned long)bemfConvCount);
                bemfStallStart = microSeconds; // rate-limit to once per 2*interval
            }
        }
        else if (rxBuffer.featureFlags & FEATURE_BEMF_DISABLE)
        {
            // BEMF disabled — ensure ADC isn't stuck mid-conversion
            if (bemfState != STOPPED)
            {
                HAL_ADC_Stop_DMA(&hadc2);
                bemfState = STOPPED;
            }

            // Normally update_motor() runs from the BEMF ADC-DMA callback
            // (once per motor per BEMF cycle). With BEMF off that callback
            // never fires, so motorControlMode / motorTarget changes from
            // the Pi never reach the PWM peripheral. Drive a synthetic
            // refresh here at the same cadence (~BEMF_SAMPLING_INTERVAL)
            // so PWM-mode setSpeed commands actually take effect.
            static uint32_t bemfDisabledMotorRefreshLast = 0;
            if (microSeconds - bemfDisabledMotorRefreshLast >= BEMF_SAMPLING_INTERVAL)
            {
                bemfDisabledMotorRefreshLast = microSeconds;
                for (uint8_t ch = 0; ch < MOTOR_COUNT; ++ch)
                {
                    update_motor(ch, 0); // bemf_filtered unused outside MAV
                }
            }
        }

        static uint32_t analogOutputLastStart = 0;
        doEveryXuSeconds(updatingAnalogValuesInSpiBuffer(), ANALOG_OUTPUT_INTERVAL, analogOutputLastStart);
    }
}

HAL_TIM_ActiveChannel convertChanalToActiveChanal(uint16_t chanal)
{
    switch (chanal)
    {
    case TIM_CHANNEL_1:
        return HAL_TIM_ACTIVE_CHANNEL_1;
    case TIM_CHANNEL_2:
        return HAL_TIM_ACTIVE_CHANNEL_2;
    case TIM_CHANNEL_3:
        return HAL_TIM_ACTIVE_CHANNEL_3;
    case TIM_CHANNEL_4:
        return HAL_TIM_ACTIVE_CHANNEL_4;
    default:
        return HAL_TIM_ACTIVE_CHANNEL_CLEARED;
    }
}