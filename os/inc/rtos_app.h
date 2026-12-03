/**
 * @file    rtos_app.h
 * @brief   FreeRTOS bootstrap, priority taxonomy, and thread-safe OS services.
 */

#ifndef RTOS_APP_H
#define RTOS_APP_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RTOS_OK = 0,
    RTOS_ERR_INIT,
    RTOS_ERR_MEM,
    RTOS_ERR_PARAM
} rtos_status_t;

/**
 * @brief  Standardized task priority bands (configMAX_PRIORITIES = 8 -> 0..7).
 */
typedef enum {
    RTOS_PRIO_IDLE         = 0U, /* Reserved for FreeRTOS Idle task */
    RTOS_PRIO_LOW          = 1U, /* Background diagnostics, non-critical logging */
    RTOS_PRIO_NORMAL       = 2U, /* Heartbeat, CLI, telemetry formatting */
    RTOS_PRIO_ABOVE_NORMAL = 3U, /* Slow environmental sensor polling (I2C/Temp) */
    RTOS_PRIO_HIGH         = 4U, /* High-rate sensor acquisition (SPI IMU / ADC) */
    RTOS_PRIO_REALTIME     = 5U, /* Deterministic closed-loop PID / motor control */
    RTOS_PRIO_TIMER_DAEMON = 6U  /* Reserved for FreeRTOS timer service task */
} rtos_priority_t;

/**
 * @brief  Initialize RTOS kernel synchronization primitives and register app tasks.
 * @retval RTOS_OK on success.
 */
rtos_status_t RTOS_Init(void);

/**
 * @brief  Start the FreeRTOS scheduler (does not return under normal operation).
 */
void RTOS_Start(void);

/**
 * @brief  Thread-safe formatted console logger backed by BSP_UART.
 * @note   Safe to call both before and after vTaskStartScheduler() starts.
 *         Do NOT call from ISRs.
 */
void RTOS_Log(const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif /* RTOS_APP_H */
