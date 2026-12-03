/**
 * @file    app_dispenser.h
 * @brief   Closed-loop flour dispenser FreeRTOS task (State Machine + P-Controller).
 */

#ifndef APP_DISPENSER_H
#define APP_DISPENSER_H

#include <stdint.h>
#include "rtos_app.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DISP_STATE_IDLE = 0,
    DISP_STATE_TARE,
    DISP_STATE_DISPENSING,
    DISP_STATE_SETTLING,
    DISP_STATE_DONE,
    DISP_STATE_FAULT
} disp_state_t;

/**
 * @brief  Create the dispenser command queue and FreeRTOS control task.
 * @retval RTOS_OK on success.
 */
rtos_status_t APP_Dispenser_Init(void);

/**
 * @brief  Queue a new closed-loop dispense cycle to reach `target_mg` milligrams.
 * @param  target_mg Target weight in milligrams (e.g., 100000 = 100.0 g).
 * @retval RTOS_OK if queued successfully.
 */
rtos_status_t APP_Dispenser_Start(int32_t target_mg);

/**
 * @brief  Request an immediate stop/abort back to IDLE.
 */
rtos_status_t APP_Dispenser_Stop(void);

/**
 * @brief  Return current state machine state.
 */
disp_state_t APP_Dispenser_GetState(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_DISPENSER_H */
