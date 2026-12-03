/**
 * @file    bsp_timebase.h
 * @brief   High-resolution 32-bit 1 MHz microsecond timebase (TIM2).
 *
 * Provides non-blocking timestamping (for encoder period measurement) and
 * short busy-wait microsecond delays (e.g., BD62220 INA/INB dead-time)
 * without touching Cortex-M SysTick (owned by FreeRTOS) or TIM6 (ST HAL).
 */

#ifndef BSP_TIMEBASE_H
#define BSP_TIMEBASE_H

#include <stdint.h>
#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Initialize TIM2 as a free-running 1 MHz (1 us/tick) 32-bit up-counter.
 * @retval BSP_OK on success, BSP_ERR_HAL on timer configuration failure.
 */
bsp_status_t BSP_Timebase_Init(void);

/**
 * @brief  Return elapsed microseconds since TIM2 start (wraps at 2^32 us ~71.5 min).
 */
uint32_t BSP_Timebase_GetUs(void);

/**
 * @brief  Busy-wait for at least `us` microseconds using TIM2.
 * @note   Intended only for short sub-millisecond hardware settling delays.
 */
void BSP_Timebase_DelayUs(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif /* BSP_TIMEBASE_H */
