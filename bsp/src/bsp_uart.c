/**
 * @file    bsp_uart.c
 * @brief   Board console UART (USART2) HAL implementation.
 */

#include "bsp_uart.h"
#include "bsp_board_pinout.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define BSP_UART_PRINTF_BUF_SIZE    (256U)
#define BSP_UART_DEFAULT_TIMEOUT_MS (100U)

static UART_HandleTypeDef s_uart_handle;
static bool s_uart_ready = false;

static bsp_status_t map_hal_status(HAL_StatusTypeDef hal_status)
{
    switch (hal_status) {
        case HAL_OK:
            return BSP_OK;
        case HAL_TIMEOUT:
            return BSP_ERR_TIMEOUT;
        default:
            return BSP_ERR_HAL;
    }
}

bsp_status_t BSP_UART_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio = {0};

    if (baudrate == 0U) {
        baudrate = BSP_CONSOLE_DEFAULT_BAUD;
    }

    BSP_CONSOLE_TX_CLK_ENABLE();
    BSP_CONSOLE_RX_CLK_ENABLE();
    BSP_CONSOLE_UART_CLK_ENABLE();

    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;

    gpio.Pin       = BSP_CONSOLE_TX_PIN;
    gpio.Alternate = BSP_CONSOLE_TX_AF;
    HAL_GPIO_Init(BSP_CONSOLE_TX_PORT, &gpio);

    gpio.Pin       = BSP_CONSOLE_RX_PIN;
    gpio.Alternate = BSP_CONSOLE_RX_AF;
    HAL_GPIO_Init(BSP_CONSOLE_RX_PORT, &gpio);

    s_uart_handle.Instance          = BSP_CONSOLE_UART;
    s_uart_handle.Init.BaudRate     = baudrate;
    s_uart_handle.Init.WordLength   = UART_WORDLENGTH_8B;
    s_uart_handle.Init.StopBits     = UART_STOPBITS_1;
    s_uart_handle.Init.Parity       = UART_PARITY_NONE;
    s_uart_handle.Init.Mode         = UART_MODE_TX_RX;
    s_uart_handle.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    s_uart_handle.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&s_uart_handle) != HAL_OK) {
        s_uart_ready = false;
        return BSP_ERR_HAL;
    }

    s_uart_ready = true;
    return BSP_OK;
}

bsp_status_t BSP_UART_Write(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (!s_uart_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if ((data == NULL) && (len > 0U)) {
        return BSP_ERR_PARAM;
    }
    if (len == 0U) {
        return BSP_OK;
    }

    HAL_StatusTypeDef hal_st = HAL_UART_Transmit(
        &s_uart_handle,
        (uint8_t *)(uintptr_t)data,
        (uint16_t)len,
        timeout_ms
    );
    return map_hal_status(hal_st);
}

bsp_status_t BSP_UART_WriteString(const char *str)
{
    if (str == NULL) {
        return BSP_ERR_PARAM;
    }
    return BSP_UART_Write((const uint8_t *)str, strlen(str), BSP_UART_DEFAULT_TIMEOUT_MS);
}

bsp_status_t BSP_UART_Printf(const char *fmt, ...)
{
    char buf[BSP_UART_PRINTF_BUF_SIZE];
    va_list args;
    int written;

    if (!s_uart_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (fmt == NULL) {
        return BSP_ERR_PARAM;
    }

    va_start(args, fmt);
    written = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (written <= 0) {
        return BSP_ERR_PARAM;
    }

    size_t tx_len = (size_t)written;
    if (tx_len >= sizeof(buf)) {
        tx_len = sizeof(buf) - 1U;
    }

    return BSP_UART_Write((const uint8_t *)buf, tx_len, BSP_UART_DEFAULT_TIMEOUT_MS);
}

bsp_status_t BSP_UART_ReadByte(uint8_t *out_byte, uint32_t timeout_ms)
{
    if (!s_uart_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (out_byte == NULL) {
        return BSP_ERR_PARAM;
    }

    HAL_StatusTypeDef hal_st = HAL_UART_Receive(&s_uart_handle, out_byte, 1U, timeout_ms);
    return map_hal_status(hal_st);
}
