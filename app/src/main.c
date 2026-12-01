/**
 * @file    main.c
 * @brief   Minimal production entry point.
 *
 * Boot sequence:
 *   1. HAL_Init()   -> Flash prefetch, NVIC priority grouping, TIM6 HAL timebase
 *   2. BSP_Init()   -> Clocks, GPIO/LED, Console UART, board peripherals/sensors
 *   3. RTOS_Init()  -> OS synchronization primitives + application task registration
 *   4. RTOS_Start() -> Transfers control to the FreeRTOS scheduler
 */

#include "stm32f4xx_hal.h"
#include "bsp.h"
#include "rtos_app.h"

static void system_fault_trap(void)
{
    __disable_irq();
    for (;;) {
    }
}

int main(void)
{
    if (HAL_Init() != HAL_OK) {
        system_fault_trap();
    }

    if (BSP_Init() != BSP_OK) {
        system_fault_trap();
    }

    if (RTOS_Init() != RTOS_OK) {
        system_fault_trap();
    }

    RTOS_Start();

    /* Unreachable */
    system_fault_trap();
    return 0;
}
