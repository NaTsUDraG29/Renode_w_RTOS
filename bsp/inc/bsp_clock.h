/**
 * @file    bsp_clock.h
 * @brief   Board system clock tree configuration API.
 */

#ifndef BSP_CLOCK_H
#define BSP_CLOCK_H

#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Clock profile selection:
 *   0 = 16 MHz HSI (1:1 Renode simulation timing, zero PLL/OverDrive dependencies)
 *   1 = 84 MHz HSI + PLL (physical hardware / high-throughput profile)
 */
#ifndef BSP_CLOCK_USE_PLL
#define BSP_CLOCK_USE_PLL   (0U)
#endif

/**
 * @brief  Configure RCC oscillators, bus prescalers, and Flash wait states.
 * @retval BSP_OK on success, BSP_ERR_HAL if HAL RCC configuration fails.
 */
bsp_status_t BSP_Clock_Init(void);

/**
 * @brief  Return current SYSCLK frequency in Hz.
 */
uint32_t BSP_Clock_GetSysClkHz(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_CLOCK_H */
