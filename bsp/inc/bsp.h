/**
 * @file    bsp.h
 * @brief   Top-level Board Support Package (BSP) facade and status codes.
 */

#ifndef BSP_H
#define BSP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_OK = 0,
    BSP_ERR_PARAM,
    BSP_ERR_HAL,
    BSP_ERR_TIMEOUT,
    BSP_ERR_NOT_INIT,
    BSP_ERR_INVALID_STATE
} bsp_status_t;

/**
 * @brief  Initialize all board-level hardware (clocks, LED, console UART, sensors).
 * @note   Must be called once from main() after HAL_Init() and before RTOS startup.
 * @retval BSP_OK on success, or specific bsp_status_t error code.
 */
bsp_status_t BSP_Init(void);

/**
 * @brief  Check whether BSP_Init() has completed successfully.
 */
bool BSP_IsInitialized(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_H */
