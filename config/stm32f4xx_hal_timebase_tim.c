/**
 * @file    stm32f4xx_hal_timebase_tim.c
 * @brief   Dedicated TIM6 1 ms timebase for ST HAL drivers.
 *
 * Isolates ST HAL's uwTick from Cortex-M SysTick so FreeRTOS owns SysTick
 * exclusively without interrupt priority or tick-rate conflicts.
 */

#include "stm32f4xx_hal.h"

TIM_HandleTypeDef g_hal_timebase_tim;

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    RCC_ClkInitTypeDef clkconfig;
    uint32_t uwTimclock;
    uint32_t uwPrescalerValue;
    uint32_t pFLatency;

    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, TickPriority, 0U);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

    __HAL_RCC_TIM6_CLK_ENABLE();

    HAL_RCC_GetClockConfig(&clkconfig, &pFLatency);

    if (clkconfig.APB1CLKDivider == RCC_HCLK_DIV1) {
        uwTimclock = HAL_RCC_GetPCLK1Freq();
    } else {
        uwTimclock = 2U * HAL_RCC_GetPCLK1Freq();
    }

    /* Configure TIM6 counter clock to 1 MHz, then overflow every 1000 ticks (1 ms) */
    uwPrescalerValue = (uwTimclock / 1000000U) - 1U;

    g_hal_timebase_tim.Instance               = TIM6;
    g_hal_timebase_tim.Init.Period            = (1000000U / 1000U) - 1U;
    g_hal_timebase_tim.Init.Prescaler         = uwPrescalerValue;
    g_hal_timebase_tim.Init.ClockDivision     = 0U;
    g_hal_timebase_tim.Init.CounterMode       = TIM_COUNTERMODE_UP;
    g_hal_timebase_tim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&g_hal_timebase_tim) == HAL_OK) {
        return HAL_TIM_Base_Start_IT(&g_hal_timebase_tim);
    }

    return HAL_ERROR;
}

void HAL_SuspendTick(void)
{
    __HAL_TIM_DISABLE_IT(&g_hal_timebase_tim, TIM_IT_UPDATE);
}

void HAL_ResumeTick(void)
{
    __HAL_TIM_ENABLE_IT(&g_hal_timebase_tim, TIM_IT_UPDATE);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        HAL_IncTick();
    }
}
