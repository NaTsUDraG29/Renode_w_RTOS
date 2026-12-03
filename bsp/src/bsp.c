/**
 * @file    bsp.c
 * @brief   Board Support Package initialization orchestrator.
 */

#include "bsp.h"
#include "bsp_board_pinout.h"
#include "bsp_clock.h"
#include "bsp_encoder.h"
#include "bsp_led.h"
#include "bsp_loadcell.h"
#include "bsp_motor_drive.h"
#include "bsp_timebase.h"
#include "bsp_uart.h"

static bool s_bsp_initialized = false;

bsp_status_t BSP_Init(void)
{
    bsp_status_t status;

    status = BSP_Clock_Init();
    if (status != BSP_OK) {
        return status;
    }

    status = BSP_Timebase_Init();
    if (status != BSP_OK) {
        return status;
    }

    status = BSP_LED_Init();
    if (status != BSP_OK) {
        return status;
    }

    status = BSP_UART_Init(BSP_CONSOLE_DEFAULT_BAUD);
    if (status != BSP_OK) {
        return status;
    }

    status = BSP_MotorDrive_Init();
    if (status != BSP_OK) {
        return status;
    }

    status = BSP_LoadCell_Init();
    if (status != BSP_OK) {
        return status;
    }

    status = BSP_Encoder_Init();
    if (status != BSP_OK) {
        return status;
    }

    s_bsp_initialized = true;
    return BSP_OK;
}

bool BSP_IsInitialized(void)
{
    return s_bsp_initialized;
}
