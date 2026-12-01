/**
 * @file    rtos_app.c
 * @brief   FreeRTOS kernel initialization, thread-safe logging, and scheduler launch.
 */

#include "rtos_app.h"
#include "semphr.h"
#include "bsp_clock.h"
#include "bsp_uart.h"

#include <stdarg.h>
#include <stdio.h>

#define RTOS_LOG_BUF_SIZE       (256U)
#define RTOS_LOG_MUTEX_WAIT_MS  (50U)

static StaticSemaphore_t s_uart_mutex_buf;
static SemaphoreHandle_t s_uart_mutex = NULL;

/* Application hook implemented in app/src/app_main.c */
extern rtos_status_t APP_Init(void);

rtos_status_t RTOS_Init(void)
{
    s_uart_mutex = xSemaphoreCreateMutexStatic(&s_uart_mutex_buf);
    if (s_uart_mutex == NULL) {
        return RTOS_ERR_INIT;
    }

    return APP_Init();
}

void RTOS_Start(void)
{
    /* Trigger heap_4 initialization if dynamic allocation is enabled */
    void *probe = pvPortMalloc(1U);
    if (probe != NULL) {
        vPortFree(probe);
    }

    (void)BSP_UART_Printf(
        "\r\n==================================================\r\n"
        " STM32F446ZET6 | HAL + BSP + FreeRTOS v10.3.1\r\n"
        " SYSCLK: %lu Hz | RTOS Tick: %u Hz | Heap: %u B\r\n"
        "==================================================\r\n",
        (unsigned long)BSP_Clock_GetSysClkHz(),
        (unsigned int)configTICK_RATE_HZ,
        (unsigned int)xPortGetFreeHeapSize()
    );

    vTaskStartScheduler();

    /* Should never reach here unless Idle/Timer task allocation failed */
    (void)BSP_UART_WriteString("[RTOS FATAL] Scheduler exited unexpectedly\r\n");
    for (;;) {
    }
}

void RTOS_Log(const char *fmt, ...)
{
    char buf[RTOS_LOG_BUF_SIZE];
    va_list args;
    int written;
    bool locked = false;

    if (fmt == NULL) {
        return;
    }

    va_start(args, fmt);
    written = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (written <= 0) {
        return;
    }

    size_t len = (size_t)written;
    if (len >= sizeof(buf)) {
        len = sizeof(buf) - 1U;
    }

    if ((xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) && (s_uart_mutex != NULL)) {
        if (xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(RTOS_LOG_MUTEX_WAIT_MS)) == pdTRUE) {
            locked = true;
        } else {
            return;
        }
    }

    (void)BSP_UART_Write((const uint8_t *)buf, len, 100U);

    if (locked) {
        (void)xSemaphoreGive(s_uart_mutex);
    }
}
