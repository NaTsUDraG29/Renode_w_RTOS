/**
 * @file    bsp_clock.c
 * @brief   STM32F446ZET6 RCC clock tree initialization via ST HAL.
 */

#include "bsp_clock.h"
#include "stm32f4xx_hal.h"

bsp_status_t BSP_Clock_Init(void)
{
    RCC_OscInitTypeDef osc_init = {0};
    RCC_ClkInitTypeDef clk_init = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

#if (BSP_CLOCK_USE_PLL == 1U)
    /* 84 MHz profile: HSI (16 MHz) / 16 * 168 / 2 = 84 MHz */
    osc_init.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc_init.HSIState            = RCC_HSI_ON;
    osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc_init.PLL.PLLState        = RCC_PLL_ON;
    osc_init.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    osc_init.PLL.PLLM            = 16U;
    osc_init.PLL.PLLN            = 168U;
    osc_init.PLL.PLLP            = RCC_PLLP_DIV2;
    osc_init.PLL.PLLQ            = 4U;
    osc_init.PLL.PLLR            = 2U;

    if (HAL_RCC_OscConfig(&osc_init) != HAL_OK) {
        return BSP_ERR_HAL;
    }

    clk_init.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                              RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk_init.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk_init.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk_init.APB1CLKDivider = RCC_HCLK_DIV2; /* 42 MHz (max 45 MHz) */
    clk_init.APB2CLKDivider = RCC_HCLK_DIV1; /* 84 MHz (max 90 MHz) */

    if (HAL_RCC_ClockConfig(&clk_init, FLASH_LATENCY_2) != HAL_OK) {
        return BSP_ERR_HAL;
    }
#else
    /* 16 MHz HSI profile: 1:1 with Renode default systickFrequency */
    osc_init.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc_init.HSIState            = RCC_HSI_ON;
    osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc_init.PLL.PLLState        = RCC_PLL_NONE;

    if (HAL_RCC_OscConfig(&osc_init) != HAL_OK) {
        return BSP_ERR_HAL;
    }

    clk_init.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                              RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk_init.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
    clk_init.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk_init.APB1CLKDivider = RCC_HCLK_DIV1;
    clk_init.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&clk_init, FLASH_LATENCY_0) != HAL_OK) {
        return BSP_ERR_HAL;
    }
#endif

    SystemCoreClockUpdate();
    return BSP_OK;
}

uint32_t BSP_Clock_GetSysClkHz(void)
{
    return HAL_RCC_GetSysClockFreq();
}
