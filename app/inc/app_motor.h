/**
 * @file    app_motor.h
 * @brief   Closed-loop FreeRTOS motor controller (Position P + Slew -> Speed PID + Stall Supervisor).
 */

#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_motor_drive.h"
#include "q16_math.h"
#include "rtos_app.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_MOTOR_STATE_STOPPED = 0,
    APP_MOTOR_STATE_POSITION_RUN,
    APP_MOTOR_STATE_SPEED_RUN,
    APP_MOTOR_STATE_STOPPING,
    APP_MOTOR_STATE_RECOVERY,
    APP_MOTOR_STATE_ERROR
} app_motor_state_t;

typedef enum {
    APP_MOTOR_ERR_NONE = 0,
    APP_MOTOR_ERR_STALL,
    APP_MOTOR_ERR_DRIVER_FAULT
} app_motor_err_t;

typedef struct {
    app_motor_state_t state;
    app_motor_err_t   err;
    q16_t             pos_rad_q16;
    q16_t             target_pos_rad_q16;
    q16_t             speed_rad_s_q16;
    q16_t             ref_speed_rad_s_q16;
    q16_t             current_ref_q16;
    uint32_t          edges_per_int;
    bool              move_done;
} app_motor_telemetry_t;

rtos_status_t APP_Motor_Init(void);

rtos_status_t APP_Motor_MovePos(bsp_motor_id_t id, q16_t target_rad_q16, q16_t jog_speed_q16);
rtos_status_t APP_Motor_MoveRel(bsp_motor_id_t id, q16_t delta_rad_q16, q16_t jog_speed_q16);
rtos_status_t APP_Motor_RunSpeed(bsp_motor_id_t id, q16_t target_speed_q16);
rtos_status_t APP_Motor_Stop(bsp_motor_id_t id);
rtos_status_t APP_Motor_Recovery(bsp_motor_id_t id, bool forward, uint32_t duration_ms);
rtos_status_t APP_Motor_SetMaxCurrent(bsp_motor_id_t id, q16_t max_amps_q16);
rtos_status_t APP_Motor_InitPosition(bsp_motor_id_t id, q16_t pos_rad_q16);

rtos_status_t APP_Motor_GetTelemetry(bsp_motor_id_t id, app_motor_telemetry_t *out_tlm);
bool          APP_Motor_IsMoveDone(bsp_motor_id_t id);

#ifdef __cplusplus
}
#endif

#endif /* APP_MOTOR_H */
