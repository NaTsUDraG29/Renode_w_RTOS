/**
 * @file    stm32f4xx_hal_msp.c
 * @brief   Global HAL MSP initialization (system clocks and NVIC priority grouping).
 */

#include "stm32f4xx_hal.h"

void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();

    /* FreeRTOS on Cortex-M requires 4 preemption priority bits, 0 subpriority bits */
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);

    /* Ensure PendSV and SysTick are at lowest priority; SVC at 0 before start */
    HAL_NVIC_SetPriority(SVCall_IRQn, 0U, 0U);
    HAL_NVIC_SetPriority(PendSV_IRQn, 15U, 0U);
}
