/**
 * @file    bsp_led.c
 * @brief   Board status LED GPIO driver implementation.
 */

#include "bsp_led.h"
#include "bsp_board_pinout.h"

bsp_status_t BSP_LED_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    BSP_LED_CLK_ENABLE();

    HAL_GPIO_WritePin(BSP_LED_PORT, BSP_LED_PIN, GPIO_PIN_RESET);

    gpio.Pin   = BSP_LED_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BSP_LED_PORT, &gpio);

    return BSP_OK;
}

void BSP_LED_On(void)
{
    HAL_GPIO_WritePin(BSP_LED_PORT, BSP_LED_PIN, GPIO_PIN_SET);
}

void BSP_LED_Off(void)
{
    HAL_GPIO_WritePin(BSP_LED_PORT, BSP_LED_PIN, GPIO_PIN_RESET);
}

void BSP_LED_Toggle(void)
{
    HAL_GPIO_TogglePin(BSP_LED_PORT, BSP_LED_PIN);
}

bool BSP_LED_IsOn(void)
{
    return (HAL_GPIO_ReadPin(BSP_LED_PORT, BSP_LED_PIN) == GPIO_PIN_SET);
}
