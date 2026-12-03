/**
 * @file    bsp_timebase.c
 * @brief   TIM2 32-bit 1 MHz free-running microsecond counter implementation.
 */

#include "bsp_timebase.h"
#include "bsp_board_pinout.h"
#include "stm32f4xx_hal.h"

static TIM_HandleTypeDef s_timebase_tim;
static bool s_timebase_ready = false;

static uint32_t get_apb1_timer_clock_hz(void)
{
    RCC_ClkInitTypeDef clk_cfg;
    uint32_t flash_latency;

    HAL_RCC_GetClockConfig(&clk_cfg, &flash_latency);

    if (clk_cfg.APB1CLKDivider == RCC_HCLK_DIV1) {
        return HAL_RCC_GetPCLK1Freq();
    }
    return 2U * HAL_RCC_GetPCLK1Freq();
}

bsp_status_t BSP_Timebase_Init(void)
{
    uint32_t tim_clk_hz = get_apb1_timer_clock_hz();
    uint32_t prescaler  = (tim_clk_hz / 1000000U);

    if (prescaler == 0U) {
        return BSP_ERR_HAL;
    }

    BSP_TIMEBASE_TIM_CLK_ENABLE();

    s_timebase_tim.Instance               = BSP_TIMEBASE_TIM;
    s_timebase_tim.Init.Prescaler         = prescaler - 1U;
    s_timebase_tim.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_timebase_tim.Init.Period            = 0xFFFFFFFFU;
    s_timebase_tim.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_timebase_tim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&s_timebase_tim) != HAL_OK) {
        s_timebase_ready = false;
        return BSP_ERR_HAL;
    }

    if (HAL_TIM_Base_Start(&s_timebase_tim) != HAL_OK) {
        s_timebase_ready = false;
        return BSP_ERR_HAL;
    }

    s_timebase_ready = true;
    return BSP_OK;
}

uint32_t BSP_Timebase_GetUs(void)
{
    if (!s_timebase_ready) {
        return 0U;
    }
    return __HAL_TIM_GET_COUNTER(&s_timebase_tim);
}

void BSP_Timebase_DelayUs(uint32_t us)
{
    if (!s_timebase_ready || (us == 0U)) {
        return;
    }

    uint32_t start = __HAL_TIM_GET_COUNTER(&s_timebase_tim);
    while ((__HAL_TIM_GET_COUNTER(&s_timebase_tim) - start) < us) {
    }
}
