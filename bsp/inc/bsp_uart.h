/**
 * @file    bsp_uart.h
 * @brief   Board console/telemetry UART (USART2) driver API.
 */

#ifndef BSP_UART_H
#define BSP_UART_H

#include <stddef.h>
#include <stdint.h>
#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Initialize the board console UART (USART2, 8N1).
 * @param  baudrate Desired baud rate (e.g., 115200). Pass 0 to use BSP_CONSOLE_DEFAULT_BAUD.
 * @retval BSP_OK on success, BSP_ERR_HAL on HAL initialization failure.
 */
bsp_status_t BSP_UART_Init(uint32_t baudrate);

/**
 * @brief  Transmit raw bytes over console UART with timeout.
 */
bsp_status_t BSP_UART_Write(const uint8_t *data, size_t len, uint32_t timeout_ms);

/**
 * @brief  Transmit a null-terminated string over console UART.
 */
bsp_status_t BSP_UART_WriteString(const char *str);

/**
 * @brief  Format and transmit a string (max 160 chars per call) over console UART.
 * @note   BSP is OS-agnostic; callers sharing UART across FreeRTOS tasks should
 *         serialize access via a mutex or dedicated logger task.
 */
bsp_status_t BSP_UART_Printf(const char *fmt, ...);

/**
 * @brief  Poll for a single received byte within timeout_ms.
 */
bsp_status_t BSP_UART_ReadByte(uint8_t *out_byte, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
