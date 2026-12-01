/**
 * @file    app_main.c
 * @brief   Application task registration and baseline heartbeat/telemetry task.
 */

#include "app_main.h"
#include "bsp_led.h"
#include "stm32f4xx_hal.h"

#define HEARTBEAT_PERIOD_MS     (500U)
#define HEARTBEAT_STACK_WORDS   (256U)

static StaticTask_t s_heartbeat_tcb;
static StackType_t  s_heartbeat_stack[HEARTBEAT_STACK_WORDS];

static void heartbeat_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t beat_count = 0U;

    for (;;) {
        BSP_LED_Toggle();
        beat_count++;

        RTOS_Log("[HEARTBEAT] #%lu | rtos_tick=%lu | hal_tick=%lu | led=%s | heap_free=%u\r\n",
                 (unsigned long)beat_count,
                 (unsigned long)xTaskGetTickCount(),
                 (unsigned long)HAL_GetTick(),
                 BSP_LED_IsOn() ? "ON" : "OFF",
                 (unsigned int)xPortGetFreeHeapSize());

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(HEARTBEAT_PERIOD_MS));
    }
}

rtos_status_t APP_Init(void)
{
    TaskHandle_t handle = xTaskCreateStatic(
        heartbeat_task,
        "heartbeat",
        HEARTBEAT_STACK_WORDS,
        NULL,
        RTOS_PRIO_NORMAL,
        s_heartbeat_stack,
        &s_heartbeat_tcb
    );

    if (handle == NULL) {
        return RTOS_ERR_MEM;
    }

    return RTOS_OK;
}
