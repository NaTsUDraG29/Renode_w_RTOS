/**
 * @file    stm32f4xx_it.c
 * @brief   Core Cortex-M4F exception handlers and RTOS/HAL tick dispatchers.
 */

#include "stm32f4xx_it.h"
#include "stm32f4xx_hal.h"
#include "bsp_encoder.h"
#include "FreeRTOS.h"
#include "task.h"

extern TIM_HandleTypeDef g_hal_timebase_tim;
extern void xPortSysTickHandler(void);

void NMI_Handler(void)
{
    while (1) {
    }
}

void HardFault_Handler(void)
{
    while (1) {
    }
}

void MemManage_Handler(void)
{
    while (1) {
    }
}

void BusFault_Handler(void)
{
    while (1) {
    }
}

void UsageFault_Handler(void)
{
    while (1) {
    }
}

void DebugMon_Handler(void)
{
}

void SysTick_Handler(void)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xPortSysTickHandler();
    }
}

void TIM6_DAC_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&g_hal_timebase_tim);
}

void TIM1_UP_TIM10_IRQHandler(void)
{
    BSP_Encoder_UpIrqHandler();
}

void TIM1_CC_IRQHandler(void)
{
    BSP_Encoder_CcIrqHandler();
}
