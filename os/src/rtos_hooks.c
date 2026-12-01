/**
 * @file    rtos_hooks.c
 * @brief   FreeRTOS runtime fault hooks and static Idle/Timer task allocation.
 */

#include "rtos_hooks.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_uart.h"
#include "stm32f4xx_hal.h"

static StaticTask_t s_idle_task_tcb;
static StackType_t  s_idle_task_stack[configMINIMAL_STACK_SIZE];

static StaticTask_t s_timer_task_tcb;
static StackType_t  s_timer_task_stack[configTIMER_TASK_STACK_DEPTH];

void rtos_assert_failed(const char *file, uint32_t line)
{
    taskDISABLE_INTERRUPTS();
    (void)BSP_UART_Printf("\r\n[RTOS ASSERT] %s:%lu\r\n", file, (unsigned long)line);
    for (;;) {
    }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    taskDISABLE_INTERRUPTS();
    (void)BSP_UART_Printf("\r\n[RTOS STACK OVERFLOW] task=%s\r\n",
                          (pcTaskName != NULL) ? pcTaskName : "unknown");
    for (;;) {
    }
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    (void)BSP_UART_WriteString("\r\n[RTOS MALLOC FAILED] FreeRTOS heap exhausted\r\n");
    for (;;) {
    }
}

void vApplicationIdleHook(void)
{
    __WFI();
}

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t  **ppxIdleTaskStackBuffer,
                                   uint32_t      *pulIdleTaskStackSize)
{
    *ppxIdleTaskTCBBuffer   = &s_idle_task_tcb;
    *ppxIdleTaskStackBuffer = s_idle_task_stack;
    *pulIdleTaskStackSize   = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
                                    StackType_t  **ppxTimerTaskStackBuffer,
                                    uint32_t      *pulTimerTaskStackSize)
{
    *ppxTimerTaskTCBBuffer   = &s_timer_task_tcb;
    *ppxTimerTaskStackBuffer = s_timer_task_stack;
    *pulTimerTaskStackSize   = configTIMER_TASK_STACK_DEPTH;
}
