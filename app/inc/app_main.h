/**
 * @file    app_main.h
 * @brief   Application-layer bootstrap interface.
 */

#ifndef APP_MAIN_H
#define APP_MAIN_H

#include "rtos_app.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Register application tasks, queues, and control modules before scheduler start.
 * @retval RTOS_OK on success.
 */
rtos_status_t APP_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MAIN_H */
