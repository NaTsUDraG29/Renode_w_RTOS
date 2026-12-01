/**
 * @file    bsp_board_pinout.h
 * @brief   Single source of truth for STM32F446ZET6 board pinout and bus assignments.
 *
 * Every GPIO pin, alternate function, peripheral instance, and clock macro used
 * by the BSP layer is centralized here to prevent pin conflicts as sensors,
 * timers, ADC channels, and motor/actuator interfaces are added.
 */

#ifndef BSP_BOARD_PINOUT_H
#define BSP_BOARD_PINOUT_H

#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Board Status LED (Active High -> Renode gpioPortB pin 0)
 * ============================================================================ */
#define BSP_LED_PORT                    GPIOB
#define BSP_LED_PIN                     GPIO_PIN_0
#define BSP_LED_CLK_ENABLE()            __HAL_RCC_GPIOB_CLK_ENABLE()

/* ============================================================================
 * 2. Debug / Telemetry Console UART (USART2: PA2 TX, PA3 RX @ AF7)
 * ============================================================================ */
#define BSP_CONSOLE_UART                USART2
#define BSP_CONSOLE_UART_CLK_ENABLE()   __HAL_RCC_USART2_CLK_ENABLE()
#define BSP_CONSOLE_UART_IRQn           USART2_IRQn

#define BSP_CONSOLE_TX_PORT             GPIOA
#define BSP_CONSOLE_TX_PIN              GPIO_PIN_2
#define BSP_CONSOLE_TX_AF               GPIO_AF7_USART2
#define BSP_CONSOLE_TX_CLK_ENABLE()     __HAL_RCC_GPIOA_CLK_ENABLE()

#define BSP_CONSOLE_RX_PORT             GPIOA
#define BSP_CONSOLE_RX_PIN              GPIO_PIN_3
#define BSP_CONSOLE_RX_AF               GPIO_AF7_USART2
#define BSP_CONSOLE_RX_CLK_ENABLE()     __HAL_RCC_GPIOA_CLK_ENABLE()

#define BSP_CONSOLE_DEFAULT_BAUD        (115200U)

/* ============================================================================
 * 3. Reserved Pin Allocations for Planned BSP Expansion
 *    (Do not assign other peripherals to these pins without updating this map)
 * ============================================================================
 * - SPI1 Sensor/Flash Bus (AF5):
 *     SCK  = PA5, MISO = PA6, MOSI = PA7
 *     CS0 (MT25Q Flash) = PA4
 *     CS1 (LSM6DSO IMU) = PB1
 * - I2C1 Environmental Sensor Bus (AF4):
 *     SCL = PB6 (or PB8), SDA = PB7 (or PB9) -> BMP180 @ 0x77
 * - Analog / ADC1 Sensor Inputs:
 *     CH0 = PA0, CH1 = PA1 (e.g., NTC thermistor, motor current sense)
 * - Timer / Motor PWM & Encoder:
 *     TIM3_CH1 = PA6 / PC6, TIM3_CH2 = PA7 / PC7 (ensure no conflict with SPI1)
 *     Recommended PWM port: TIM4 (PD12..PD15) or TIM1 (PE9, PE11, PE13, PE14)
 */

#ifdef __cplusplus
}
#endif

#endif /* BSP_BOARD_PINOUT_H */
