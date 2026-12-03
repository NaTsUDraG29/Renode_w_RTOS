/**
 * @file    app_motor.c
 * @brief   FreeRTOS closed-loop motor controller (200 Hz control + 100 Hz stall supervisor).
 */

#include "app_motor.h"
#include "bsp_encoder.h"
#include "pid_vel.h"
#include "queue.h"

#define MOTOR_TASK_STACK_WORDS      (512U)
#define MOTOR_CMD_QUEUE_LEN         (12U)
#define MOTOR_CTRL_PERIOD_ACTIVE_MS (5U)   /* 200 Hz active control */
#define MOTOR_CTRL_PERIOD_IDLE_MS   (10U)  /* 100 Hz idle refresh */

/* Tuning constants in Q16.16 */
#define MOTOR_POS_KP_Q16            (327680) /* 5.0 (rad/s) / rad */
#define MOTOR_MIN_JOG_SPEED_Q16     (131072) /* 2.0 rad/s */
#define MOTOR_MAX_SPEED_Q16         (2293760)/* 35.0 rad/s */
#define MOTOR_STOP_TOLERANCE_Q16    (4096)   /* ~0.0625 rad (~3.6 deg) */
#define MOTOR_MIN_POS_MOVE_Q16      (2048)   /* ~0.031 rad */
#define MOTOR_ACCEL_STEP_5MS_Q16    (26214)  /* 80.0 rad/s^2 * 0.005s = 0.40 rad/s */

/* Velocity-form PI speed controller (Kp=0.12, Ki=0.80, Ts=0.005s) */
#define MOTOR_SPD_PID_A_Q16         (8126)   /* Kp + Ki*Ts = 0.124 */
#define MOTOR_SPD_PID_B_Q16         (-7864)  /* -Kp = -0.120 */
#define MOTOR_SPD_PID_C_Q16         (0)

#define MOTOR_DEF_MAX_CURR_Q16      (131072) /* 2.0 A */
#define MOTOR_RECOVERY_DUTY_Q16     (42598)  /* ~65% duty */
#define MOTOR_STALL_THRESHOLD_MS    (500U)

typedef enum {
    MCMD_MOVE_POS = 0,
    MCMD_MOVE_REL,
    MCMD_RUN_SPEED,
    MCMD_STOP,
    MCMD_RECOVERY,
    MCMD_SET_MAX_CURR,
    MCMD_INIT_POS
} motor_cmd_type_t;

typedef struct {
    bsp_motor_id_t   id;
    motor_cmd_type_t type;
    q16_t            arg1;
    q16_t            arg2;
    uint32_t         arg3_u32;
    bool             flag;
} motor_cmd_t;

typedef struct {
    app_motor_state_t state;
    app_motor_err_t   err;
    pid_vel_t         spd_pid;

    q16_t             pos_fb_q16;
    q16_t             spd_fb_q16;
    q16_t             target_pos_q16;
    q16_t             jog_speed_q16;
    q16_t             final_ref_speed_q16;
    q16_t             ref_speed_q16;
    q16_t             pending_current_q16;
    q16_t             applied_current_q16;
    q16_t             max_current_q16;
    q16_t             stall_min_curr_q16;

    int8_t            motion_dir;
    bool              move_done;
    uint32_t          stall_ms;
    uint32_t          recovery_ms_left;
    uint32_t          edges_per_int;
    uint8_t           sv_divider;
} motor_ctx_t;

static StaticTask_t  s_motor_tcb;
static StackType_t   s_motor_stack[MOTOR_TASK_STACK_WORDS];
static StaticQueue_t s_motor_q_buf;
static uint8_t       s_motor_q_storage[MOTOR_CMD_QUEUE_LEN * sizeof(motor_cmd_t)];
static QueueHandle_t s_motor_q = NULL;

static motor_ctx_t s_mot[BSP_MOTOR_COUNT];

static void apply_pending_current(bsp_motor_id_t id, motor_ctx_t *m)
{
    if (m->pending_current_q16 == 0) {
        if (m->applied_current_q16 != 0) {
            (void)BSP_MotorDrive_SetCurrentRef(id, 0);
            m->applied_current_q16 = 0;
        }
        return;
    }

    /* Respect reversal guard by passing through 0 A if sign flipped */
    if (((m->applied_current_q16 > 0) && (m->pending_current_q16 < 0)) ||
        ((m->applied_current_q16 < 0) && (m->pending_current_q16 > 0))) {
        (void)BSP_MotorDrive_SetCurrentRef(id, 0);
        m->applied_current_q16 = 0;
        return;
    }

    if (BSP_MotorDrive_SetCurrentRef(id, m->pending_current_q16) == BSP_OK) {
        m->applied_current_q16 = m->pending_current_q16;
    }
}

static void refresh_encoder_feedback(bsp_motor_id_t id, motor_ctx_t *m)
{
    bsp_encoder_data_t enc = {0};
    (void)BSP_Encoder_Update(id);
    if (BSP_Encoder_GetData(id, &enc) == BSP_OK) {
        m->pos_fb_q16    = enc.pos_rad_q16;
        m->spd_fb_q16    = enc.speed_rad_s_q16;
        m->edges_per_int = enc.edges_per_int;
    }
}

static void enter_error_state(bsp_motor_id_t id, motor_ctx_t *m, app_motor_err_t err, const char *msg)
{
    m->pending_current_q16 = 0;
    m->applied_current_q16 = 0;
    m->ref_speed_q16       = 0;
    (void)BSP_MotorDrive_Brake(id);
    m->state = APP_MOTOR_STATE_ERROR;
    m->err   = err;
    RTOS_Log("[MOTOR%d] ERROR (%s) pos=%ld mrad\r\n",
             (int)id + 1,
             msg,
             (long)q16_to_milli(m->pos_fb_q16));
}

static void run_stall_supervisor_10ms(bsp_motor_id_t id, motor_ctx_t *m)
{
    if (BSP_MotorDrive_IsFaultActive()) {
        enter_error_state(id, m, APP_MOTOR_ERR_DRIVER_FAULT, "BD62220 FAIL");
        return;
    }

    if ((m->state != APP_MOTOR_STATE_POSITION_RUN) && (m->state != APP_MOTOR_STATE_SPEED_RUN)) {
        m->stall_ms = 0U;
        return;
    }

    if (!BSP_Encoder_IsEdgeValid(id) && (q16_abs(m->applied_current_q16) >= m->stall_min_curr_q16)) {
        m->stall_ms += 10U;
        if (m->stall_ms >= MOTOR_STALL_THRESHOLD_MS) {
            enter_error_state(id, m, APP_MOTOR_ERR_STALL, "STALL DETECTED");
        }
    } else {
        m->stall_ms = 0U;
    }
}

static void slew_ref_speed(motor_ctx_t *m, q16_t target_speed_q16)
{
    q16_t diff = q16_ssub(target_speed_q16, m->ref_speed_q16);
    if (diff > MOTOR_ACCEL_STEP_5MS_Q16) {
        m->ref_speed_q16 = q16_sadd(m->ref_speed_q16, MOTOR_ACCEL_STEP_5MS_Q16);
    } else if (diff < -MOTOR_ACCEL_STEP_5MS_Q16) {
        m->ref_speed_q16 = q16_ssub(m->ref_speed_q16, MOTOR_ACCEL_STEP_5MS_Q16);
    } else {
        m->ref_speed_q16 = target_speed_q16;
    }
}

static void configure_pid_bounds_for_dir(motor_ctx_t *m, int8_t dir)
{
    m->motion_dir = dir;
    if (dir >= 0) {
        PidVel_SetLimits(&m->spd_pid, 0, m->max_current_q16);
    } else {
        PidVel_SetLimits(&m->spd_pid, -m->max_current_q16, 0);
    }
}

static void start_position_move(bsp_motor_id_t id, motor_ctx_t *m, q16_t target_rad, q16_t jog_speed)
{
    refresh_encoder_feedback(id, m);

    q16_t err_pos = q16_ssub(target_rad, m->pos_fb_q16);
    if (q16_abs(err_pos) < MOTOR_MIN_POS_MOVE_Q16) {
        m->target_pos_q16 = target_rad;
        m->move_done      = true;
        m->state          = APP_MOTOR_STATE_STOPPED;
        return;
    }

    q16_t jog = q16_clamp(q16_abs(jog_speed), MOTOR_MIN_JOG_SPEED_Q16, MOTOR_MAX_SPEED_Q16);

    m->target_pos_q16 = target_rad;
    m->jog_speed_q16  = jog;
    m->move_done      = false;
    m->stall_ms       = 0U;
    m->err            = APP_MOTOR_ERR_NONE;

    if (m->state == APP_MOTOR_STATE_STOPPED) {
        PidVel_Reset(&m->spd_pid);
        m->ref_speed_q16 = m->spd_fb_q16;
    }

    configure_pid_bounds_for_dir(m, (err_pos >= 0) ? 1 : -1);
    m->state = APP_MOTOR_STATE_POSITION_RUN;
}

static void start_speed_run(motor_ctx_t *m, q16_t target_speed)
{
    q16_t clamped = q16_clamp(target_speed, -MOTOR_MAX_SPEED_Q16, MOTOR_MAX_SPEED_Q16);
    if (clamped == 0) {
        m->final_ref_speed_q16 = 0;
        m->state               = APP_MOTOR_STATE_STOPPING;
        return;
    }

    m->final_ref_speed_q16 = clamped;
    m->stall_ms            = 0U;
    m->err                 = APP_MOTOR_ERR_NONE;

    if (m->state == APP_MOTOR_STATE_STOPPED) {
        PidVel_Reset(&m->spd_pid);
        m->ref_speed_q16 = m->spd_fb_q16;
    }

    configure_pid_bounds_for_dir(m, (clamped >= 0) ? 1 : -1);
    m->state = APP_MOTOR_STATE_SPEED_RUN;
}

static void process_commands(void)
{
    motor_cmd_t cmd;
    while (xQueueReceive(s_motor_q, &cmd, 0U) == pdTRUE) {
        if (cmd.id >= BSP_MOTOR_COUNT) {
            continue;
        }
        motor_ctx_t *m = &s_mot[cmd.id];

        switch (cmd.type) {
            case MCMD_MOVE_POS:
                start_position_move(cmd.id, m, cmd.arg1, cmd.arg2);
                break;

            case MCMD_MOVE_REL:
                refresh_encoder_feedback(cmd.id, m);
                start_position_move(cmd.id, m, q16_sadd(m->pos_fb_q16, cmd.arg1), cmd.arg2);
                break;

            case MCMD_RUN_SPEED:
                start_speed_run(m, cmd.arg1);
                break;

            case MCMD_STOP:
                if (m->state != APP_MOTOR_STATE_STOPPED) {
                    m->final_ref_speed_q16 = 0;
                    m->state               = APP_MOTOR_STATE_STOPPING;
                }
                break;

            case MCMD_RECOVERY: {
                q16_t duty = cmd.flag ? MOTOR_RECOVERY_DUTY_Q16 : -MOTOR_RECOVERY_DUTY_Q16;
                m->recovery_ms_left    = cmd.arg3_u32;
                m->pending_current_q16 = 0;
                m->err                 = APP_MOTOR_ERR_NONE;
                (void)BSP_MotorDrive_SetDuty(cmd.id, duty);
                m->state = APP_MOTOR_STATE_RECOVERY;
                break;
            }

            case MCMD_SET_MAX_CURR:
                m->max_current_q16    = q16_clamp(q16_abs(cmd.arg1), 0, MOTOR_DEF_MAX_CURR_Q16);
                m->stall_min_curr_q16 = q16_smul(m->max_current_q16, 49152); /* 0.75 * max */
                configure_pid_bounds_for_dir(m, m->motion_dir);
                break;

            case MCMD_INIT_POS:
                (void)BSP_Encoder_ResetPosition(cmd.id, cmd.arg1);
                m->pos_fb_q16     = cmd.arg1;
                m->target_pos_q16 = cmd.arg1;
                break;

            default:
                break;
        }
    }
}

static void step_axis_control(bsp_motor_id_t id, motor_ctx_t *m, uint32_t dt_ms)
{
    /* 1. Apply previous tick's current command cleanly at start of tick */
    if ((m->state == APP_MOTOR_STATE_POSITION_RUN) ||
        (m->state == APP_MOTOR_STATE_SPEED_RUN) ||
        (m->state == APP_MOTOR_STATE_STOPPING)) {
        apply_pending_current(id, m);
    }

    /* 2. Refresh encoder position & speed */
    refresh_encoder_feedback(id, m);

    /* 3. Run 100 Hz (10 ms) stall supervisor */
    if (dt_ms >= MOTOR_CTRL_PERIOD_IDLE_MS) {
        run_stall_supervisor_10ms(id, m);
    } else {
        m->sv_divider++;
        if (m->sv_divider >= 2U) {
            m->sv_divider = 0U;
            run_stall_supervisor_10ms(id, m);
        }
    }

    /* 4. Execute state machine */
    switch (m->state) {
        case APP_MOTOR_STATE_STOPPED:
        case APP_MOTOR_STATE_ERROR:
            m->pending_current_q16 = 0;
            break;

        case APP_MOTOR_STATE_POSITION_RUN: {
            q16_t e_pos = q16_ssub(m->target_pos_q16, m->pos_fb_q16);
            bool reached = ((m->motion_dir >= 0) && (e_pos <= MOTOR_STOP_TOLERANCE_Q16)) ||
                           ((m->motion_dir < 0)  && (e_pos >= -MOTOR_STOP_TOLERANCE_Q16));

            if (reached) {
                m->pending_current_q16 = 0;
                m->applied_current_q16 = 0;
                m->ref_speed_q16       = 0;
                (void)BSP_MotorDrive_Brake(id);
                m->move_done = true;
                m->state     = APP_MOTOR_STATE_STOPPING;
                break;
            }

            q16_t lo_lim = (m->motion_dir >= 0) ? 0 : -m->jog_speed_q16;
            q16_t hi_lim = (m->motion_dir >= 0) ? m->jog_speed_q16 : 0;
            q16_t u_pos  = q16_smul(MOTOR_POS_KP_Q16, e_pos);
            bool  is_decel = (u_pos > lo_lim) && (u_pos < hi_lim);
            u_pos = q16_clamp(u_pos, lo_lim, hi_lim);

            if (is_decel) {
                /* Inside linear P-zone: bypass slew limiter for smooth landing */
                m->ref_speed_q16 = u_pos;
            } else {
                slew_ref_speed(m, u_pos);
            }

            q16_t e_spd = q16_ssub(m->ref_speed_q16, m->spd_fb_q16);
            m->pending_current_q16 = PidVel_Execute(&m->spd_pid, e_spd);
            break;
        }

        case APP_MOTOR_STATE_SPEED_RUN: {
            slew_ref_speed(m, m->final_ref_speed_q16);
            q16_t e_spd = q16_ssub(m->ref_speed_q16, m->spd_fb_q16);
            m->pending_current_q16 = PidVel_Execute(&m->spd_pid, e_spd);
            break;
        }

        case APP_MOTOR_STATE_STOPPING:
            slew_ref_speed(m, 0);
            if (m->ref_speed_q16 == 0) {
                m->pending_current_q16 = 0;
                m->applied_current_q16 = 0;
                (void)BSP_MotorDrive_Brake(id);
                if (!BSP_Encoder_IsEdgeValid(id)) {
                    (void)BSP_MotorDrive_Coast(id);
                    m->state = APP_MOTOR_STATE_STOPPED;
                }
            } else {
                q16_t e_spd = q16_ssub(m->ref_speed_q16, m->spd_fb_q16);
                m->pending_current_q16 = PidVel_Execute(&m->spd_pid, e_spd);
            }
            break;

        case APP_MOTOR_STATE_RECOVERY:
            if (m->recovery_ms_left <= dt_ms) {
                m->recovery_ms_left = 0U;
                (void)BSP_MotorDrive_Coast(id);
                m->state = APP_MOTOR_STATE_STOPPED;
            } else {
                m->recovery_ms_left -= dt_ms;
            }
            break;

        default:
            break;
    }
}

static bool any_axis_active(void)
{
    for (uint32_t i = 0U; i < (uint32_t)BSP_MOTOR_COUNT; i++) {
        if ((s_mot[i].state != APP_MOTOR_STATE_STOPPED) &&
            (s_mot[i].state != APP_MOTOR_STATE_ERROR)) {
            return true;
        }
    }
    return false;
}

static void motor_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        process_commands();

        uint32_t period_ms = any_axis_active()
                           ? MOTOR_CTRL_PERIOD_ACTIVE_MS
                           : MOTOR_CTRL_PERIOD_IDLE_MS;

        for (uint32_t i = 0U; i < (uint32_t)BSP_MOTOR_COUNT; i++) {
            step_axis_control((bsp_motor_id_t)i, &s_mot[i], period_ms);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(period_ms));
    }
}

static rtos_status_t post_cmd(const motor_cmd_t *cmd)
{
    if ((s_motor_q == NULL) || (cmd->id >= BSP_MOTOR_COUNT)) {
        return RTOS_ERR_INIT;
    }
    return (xQueueSend(s_motor_q, cmd, 0U) == pdTRUE) ? RTOS_OK : RTOS_ERR_MEM;
}

rtos_status_t APP_Motor_Init(void)
{
    for (uint32_t i = 0U; i < (uint32_t)BSP_MOTOR_COUNT; i++) {
        motor_ctx_t *m = &s_mot[i];
        m->state               = APP_MOTOR_STATE_STOPPED;
        m->err                 = APP_MOTOR_ERR_NONE;
        m->max_current_q16     = MOTOR_DEF_MAX_CURR_Q16;
        m->stall_min_curr_q16  = q16_smul(MOTOR_DEF_MAX_CURR_Q16, 49152);
        m->motion_dir          = 1;
        m->move_done           = true;

        PidVel_Init(&m->spd_pid,
                    MOTOR_SPD_PID_A_Q16,
                    MOTOR_SPD_PID_B_Q16,
                    MOTOR_SPD_PID_C_Q16,
                    0,
                    MOTOR_DEF_MAX_CURR_Q16);
    }

    s_motor_q = xQueueCreateStatic(MOTOR_CMD_QUEUE_LEN,
                                   sizeof(motor_cmd_t),
                                   s_motor_q_storage,
                                   &s_motor_q_buf);
    if (s_motor_q == NULL) {
        return RTOS_ERR_MEM;
    }

    TaskHandle_t h = xTaskCreateStatic(motor_task,
                                       "motor1",
                                       MOTOR_TASK_STACK_WORDS,
                                       NULL,
                                       RTOS_PRIO_REALTIME,
                                       s_motor_stack,
                                       &s_motor_tcb);
    return (h != NULL) ? RTOS_OK : RTOS_ERR_MEM;
}

rtos_status_t APP_Motor_MovePos(bsp_motor_id_t id, q16_t target_rad_q16, q16_t jog_speed_q16)
{
    motor_cmd_t cmd = { .id = id, .type = MCMD_MOVE_POS, .arg1 = target_rad_q16, .arg2 = jog_speed_q16 };
    return post_cmd(&cmd);
}

rtos_status_t APP_Motor_MoveRel(bsp_motor_id_t id, q16_t delta_rad_q16, q16_t jog_speed_q16)
{
    motor_cmd_t cmd = { .id = id, .type = MCMD_MOVE_REL, .arg1 = delta_rad_q16, .arg2 = jog_speed_q16 };
    return post_cmd(&cmd);
}

rtos_status_t APP_Motor_RunSpeed(bsp_motor_id_t id, q16_t target_speed_q16)
{
    motor_cmd_t cmd = { .id = id, .type = MCMD_RUN_SPEED, .arg1 = target_speed_q16 };
    return post_cmd(&cmd);
}

rtos_status_t APP_Motor_Stop(bsp_motor_id_t id)
{
    motor_cmd_t cmd = { .id = id, .type = MCMD_STOP };
    return post_cmd(&cmd);
}

rtos_status_t APP_Motor_Recovery(bsp_motor_id_t id, bool forward, uint32_t duration_ms)
{
    motor_cmd_t cmd = { .id = id, .type = MCMD_RECOVERY, .arg3_u32 = duration_ms, .flag = forward };
    return post_cmd(&cmd);
}

rtos_status_t APP_Motor_SetMaxCurrent(bsp_motor_id_t id, q16_t max_amps_q16)
{
    motor_cmd_t cmd = { .id = id, .type = MCMD_SET_MAX_CURR, .arg1 = max_amps_q16 };
    return post_cmd(&cmd);
}

rtos_status_t APP_Motor_InitPosition(bsp_motor_id_t id, q16_t pos_rad_q16)
{
    motor_cmd_t cmd = { .id = id, .type = MCMD_INIT_POS, .arg1 = pos_rad_q16 };
    return post_cmd(&cmd);
}

rtos_status_t APP_Motor_GetTelemetry(bsp_motor_id_t id, app_motor_telemetry_t *out_tlm)
{
    if ((id >= BSP_MOTOR_COUNT) || (out_tlm == NULL)) {
        return RTOS_ERR_PARAM;
    }

    taskENTER_CRITICAL();
    const motor_ctx_t *m = &s_mot[id];
    out_tlm->state                 = m->state;
    out_tlm->err                   = m->err;
    out_tlm->pos_rad_q16           = m->pos_fb_q16;
    out_tlm->target_pos_rad_q16    = m->target_pos_q16;
    out_tlm->speed_rad_s_q16       = m->spd_fb_q16;
    out_tlm->ref_speed_rad_s_q16   = m->ref_speed_q16;
    out_tlm->current_ref_q16       = m->applied_current_q16;
    out_tlm->edges_per_int         = m->edges_per_int;
    out_tlm->move_done             = m->move_done;
    taskEXIT_CRITICAL();

    return RTOS_OK;
}

bool APP_Motor_IsMoveDone(bsp_motor_id_t id)
{
    if (id >= BSP_MOTOR_COUNT) {
        return false;
    }
    return s_mot[id].move_done;
}
