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
 * 3. High-Resolution Microsecond Timebase (TIM2, 32-bit 1 MHz up-counter)
 * ============================================================================ */
#define BSP_TIMEBASE_TIM                TIM2
#define BSP_TIMEBASE_TIM_CLK_ENABLE()   __HAL_RCC_TIM2_CLK_ENABLE()

/* ============================================================================
 * 4. Motor Driver Stage (BD62220 Shared Power-Save / Fault + Axis 1)
 * ============================================================================ */
#define BSP_ROHM_PS_PORT                GPIOB
#define BSP_ROHM_PS_PIN                 GPIO_PIN_12
#define BSP_ROHM_PS_CLK_ENABLE()        __HAL_RCC_GPIOB_CLK_ENABLE()

#define BSP_ROHM_FAIL_PORT              GPIOD
#define BSP_ROHM_FAIL_PIN               GPIO_PIN_10
#define BSP_ROHM_FAIL_CLK_ENABLE()      __HAL_RCC_GPIOD_CLK_ENABLE()

/* MOTOR_ONE (VT - Vertical Tray): Rohm BD62220
 *   INA = PC12, INB = PA11, Vref PWM = TIM9_CH1 on PE5 (AF3, 40 kHz)
 *   (PE5 avoids PA2/PA3 used by USART2 debug console)
 */
#define BSP_M1_INA_PORT                 GPIOC
#define BSP_M1_INA_PIN                  GPIO_PIN_12
#define BSP_M1_INA_CLK_ENABLE()         __HAL_RCC_GPIOC_CLK_ENABLE()

#define BSP_M1_INB_PORT                 GPIOA
#define BSP_M1_INB_PIN                  GPIO_PIN_11
#define BSP_M1_INB_CLK_ENABLE()         __HAL_RCC_GPIOA_CLK_ENABLE()

#define BSP_M1_PWM_TIM                  TIM9
#define BSP_M1_PWM_TIM_CHANNEL          TIM_CHANNEL_1
#define BSP_M1_PWM_TIM_CLK_ENABLE()     __HAL_RCC_TIM9_CLK_ENABLE()
#define BSP_M1_PWM_PORT                 GPIOE
#define BSP_M1_PWM_PIN                  GPIO_PIN_5
#define BSP_M1_PWM_AF                   GPIO_AF3_TIM9
#define BSP_M1_PWM_CLK_ENABLE()         __HAL_RCC_GPIOE_CLK_ENABLE()

/* ============================================================================
 * 5. Load Cell SPI2 Bus (24-bit Bridge ADC: SCK=PB13, MISO=PC2, MOSI=PC3)
 * ============================================================================ */
#define BSP_LC_SPI                      SPI2
#define BSP_LC_SPI_CLK_ENABLE()         __HAL_RCC_SPI2_CLK_ENABLE()

#define BSP_LC_SCK_PORT                 GPIOB
#define BSP_LC_SCK_PIN                  GPIO_PIN_13
#define BSP_LC_SCK_AF                   GPIO_AF5_SPI2
#define BSP_LC_SCK_CLK_ENABLE()         __HAL_RCC_GPIOB_CLK_ENABLE()

#define BSP_LC_MISO_PORT                GPIOC
#define BSP_LC_MISO_PIN                 GPIO_PIN_2
#define BSP_LC_MISO_AF                  GPIO_AF5_SPI2
#define BSP_LC_MISO_CLK_ENABLE()        __HAL_RCC_GPIOC_CLK_ENABLE()

#define BSP_LC_MOSI_PORT                GPIOC
#define BSP_LC_MOSI_PIN                 GPIO_PIN_3
#define BSP_LC_MOSI_AF                  GPIO_AF5_SPI2
#define BSP_LC_MOSI_CLK_ENABLE()        __HAL_RCC_GPIOC_CLK_ENABLE()

#define BSP_LC_CS_PORT                  GPIOC
#define BSP_LC_CS_PIN                   GPIO_PIN_4
#define BSP_LC_CS_CLK_ENABLE()          __HAL_RCC_GPIOC_CLK_ENABLE()

#define BSP_LC_DRDY_PORT                GPIOC
#define BSP_LC_DRDY_PIN                 GPIO_PIN_5
#define BSP_LC_DRDY_CLK_ENABLE()        __HAL_RCC_GPIOC_CLK_ENABLE()

/* ============================================================================
 * 6. Encoder Axis 1 (TIM1 Quadrature: PA8=CH1, PA9=CH2 @ AF1_TIM1)
 * ============================================================================ */
#define BSP_M1_ENC_TIM                  TIM1
#define BSP_M1_ENC_TIM_CLK_ENABLE()     __HAL_RCC_TIM1_CLK_ENABLE()
#define BSP_M1_ENC_UP_IRQn              TIM1_UP_TIM10_IRQn
#define BSP_M1_ENC_CC_IRQn              TIM1_CC_IRQn
#define BSP_M1_ENC_IRQ_PRIO             (6U) /* >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY */

#define BSP_M1_ENC_PORT                 GPIOA
#define BSP_M1_ENC_CHA_PIN              GPIO_PIN_8
#define BSP_M1_ENC_CHB_PIN              GPIO_PIN_9
#define BSP_M1_ENC_AF                   GPIO_AF1_TIM1
#define BSP_M1_ENC_CLK_ENABLE()         __HAL_RCC_GPIOA_CLK_ENABLE()

/* ============================================================================
 * 7. Reserved Pin Allocations for Planned BSP Expansion
 *    (Do not assign other peripherals to these pins without updating this map)
 * ============================================================================
 * - SPI1 Sensor/Flash Bus (AF5):
 *     SCK  = PA5, MISO = PA6, MOSI = PA7
 *     CS0 (MT25Q Flash) = PA4
 *     CS1 (LSM6DSO IMU) = PB1
 * - I2C1 Environmental Sensor Bus (AF4):
 *     SCL = PB8, SDA = PB9 -> BMP180 @ 0x77
 * - Analog / ADC1 Sensor Inputs:
 *     CH0 = PA0, CH1 = PA1 (e.g., NTC 100k thermistor, 24V monitor)
 */

#ifdef __cplusplus
}
#endif

#endif /* BSP_BOARD_PINOUT_H */
