/**
 * @file    bsp_led.h
 * @brief   Board status LED driver API.
 */

#ifndef BSP_LED_H
#define BSP_LED_H

#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Configure the board status LED GPIO pin as push-pull output (off).
 */
bsp_status_t BSP_LED_Init(void);

void BSP_LED_On(void);
void BSP_LED_Off(void);
void BSP_LED_Toggle(void);
bool BSP_LED_IsOn(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_LED_H */
