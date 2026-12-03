/**
 * @file    app_dispenser.c
 * @brief   FreeRTOS closed-loop flour dispenser using SPI load cell feedback
 *          commanding target speed (rad/s) on the closed-loop motor controller.
 */

#include "app_dispenser.h"
#include "app_motor.h"
#include "bsp_loadcell.h"
#include "q16_math.h"
#include "queue.h"

#define DISP_TASK_PERIOD_MS             (50U)     /* 20 Hz outer weight loop */
#define DISP_TASK_STACK_WORDS           (384U)
#define DISP_CMD_QUEUE_LEN              (4U)
#define DISP_TARE_SAMPLES               (4U)
#define DISP_STOP_TOLERANCE_MG          (1000)    /* Stop within 1.0 g of target */
#define DISP_SETTLE_TICKS               (4U)      /* 200 ms settle after stop */
#define DISP_LOG_DIVIDER                (4U)      /* Log every 200 ms */

/* Outer P-controller: weight error (g) -> target motor speed (rad/s)
 *   Kp_speed = 0.50 (rad/s) / gram -> 32768 in Q16.16
 *   Max bulk speed  = 28.0 rad/s (1835008 Q16)
 *   Min crawl speed =  5.0 rad/s ( 327680 Q16)
 */
#define DISP_KP_SPEED_PER_GRAM_Q16      (32768)
#define DISP_MAX_SPEED_Q16              (1835008)
#define DISP_MIN_CRAWL_SPEED_Q16        (327680)

typedef enum {
    DISP_CMD_START = 0,
    DISP_CMD_STOP
} disp_cmd_type_t;

typedef struct {
    disp_cmd_type_t type;
    int32_t         target_mg;
} disp_cmd_t;

static StaticTask_t  s_disp_tcb;
static StackType_t   s_disp_stack[DISP_TASK_STACK_WORDS];
static StaticQueue_t s_cmd_queue_buf;
static uint8_t       s_cmd_queue_storage[DISP_CMD_QUEUE_LEN * sizeof(disp_cmd_t)];
static QueueHandle_t s_cmd_queue = NULL;

static volatile disp_state_t s_state = DISP_STATE_IDLE;
static int32_t  s_target_mg = 0;
static uint32_t s_settle_counter = 0U;
static uint32_t s_log_tick = 0U;

static void enter_fault(const char *reason)
{
    (void)APP_Motor_Stop(BSP_MOTOR_ONE);
    s_state = DISP_STATE_FAULT;
    RTOS_Log("[DISPENSER] FAULT: %s\r\n", reason);
}

static void process_commands(void)
{
    disp_cmd_t cmd;
    while (xQueueReceive(s_cmd_queue, &cmd, 0U) == pdTRUE) {
        if (cmd.type == DISP_CMD_STOP) {
            (void)APP_Motor_Stop(BSP_MOTOR_ONE);
            s_state = DISP_STATE_IDLE;
            RTOS_Log("[DISPENSER] STOPPED -> IDLE\r\n");
        } else if ((cmd.type == DISP_CMD_START) && (cmd.target_mg > 0)) {
            s_target_mg = cmd.target_mg;
            s_state     = DISP_STATE_TARE;
            RTOS_Log("[DISPENSER] CMD START target=%ld.%03ld g\r\n",
                     (long)(s_target_mg / 1000),
                     (long)(s_target_mg % 1000));
        }
    }
}

static void step_state_machine(void)
{
    int32_t weight_mg = 0;
    app_motor_telemetry_t mtlm = {0};

    (void)APP_Motor_GetTelemetry(BSP_MOTOR_ONE, &mtlm);
    if ((mtlm.state == APP_MOTOR_STATE_ERROR) && (s_state != DISP_STATE_FAULT)) {
        enter_fault("Motor controller entered ERROR state");
        return;
    }

    switch (s_state) {
        case DISP_STATE_IDLE:
        case DISP_STATE_DONE:
        case DISP_STATE_FAULT:
            break;

        case DISP_STATE_TARE:
            if (BSP_LoadCell_Tare(DISP_TARE_SAMPLES) != BSP_OK) {
                enter_fault("LoadCell tare SPI failure");
                return;
            }
            s_log_tick = 0U;
            RTOS_Log("[DISPENSER] TARE OK (offset=%ld counts) -> DISPENSING\r\n",
                     (long)BSP_LoadCell_GetTareOffset());
            s_state = DISP_STATE_DISPENSING;
            break;

        case DISP_STATE_DISPENSING:
            if (BSP_LoadCell_ReadMilligrams(&weight_mg) != BSP_OK) {
                enter_fault("LoadCell read SPI failure");
                return;
            }

            int32_t error_mg = s_target_mg - weight_mg;
            if (error_mg <= DISP_STOP_TOLERANCE_MG) {
                (void)APP_Motor_Stop(BSP_MOTOR_ONE);
                s_settle_counter = 0U;
                s_state          = DISP_STATE_SETTLING;
                RTOS_Log("[DISPENSER] TARGET REACHED w=%ld.%03ld g -> STOPPING MOTOR\r\n",
                         (long)(weight_mg / 1000),
                         (long)((weight_mg >= 0) ? (weight_mg % 1000) : (-weight_mg % 1000)));
                break;
            }

            q16_t error_g_q16   = (q16_t)(((int64_t)error_mg << 16) / 1000LL);
            q16_t spd_cmd_q16   = q16_smul(DISP_KP_SPEED_PER_GRAM_Q16, error_g_q16);
            spd_cmd_q16         = q16_clamp(spd_cmd_q16, DISP_MIN_CRAWL_SPEED_Q16, DISP_MAX_SPEED_Q16);

            (void)APP_Motor_RunSpeed(BSP_MOTOR_ONE, spd_cmd_q16);

            if ((s_log_tick % DISP_LOG_DIVIDER) == 0U) {
                RTOS_Log("[DISP] w=%3ld.%03ld g | spd_ref=%2ld.%02ld | spd_fb=%2ld.%02ld rad/s | I=%4ld mA | N=%lu\r\n",
                         (long)(weight_mg / 1000),
                         (long)((weight_mg >= 0) ? (weight_mg % 1000) : (-weight_mg % 1000)),
                         (long)(q16_to_milli(spd_cmd_q16) / 1000),
                         (long)((q16_to_milli(spd_cmd_q16) % 1000) / 10),
                         (long)(q16_to_milli(mtlm.speed_rad_s_q16) / 1000),
                         (long)((q16_to_milli(mtlm.speed_rad_s_q16) >= 0) ? ((q16_to_milli(mtlm.speed_rad_s_q16) % 1000) / 10) : 0),
                         (long)q16_to_milli(mtlm.current_ref_q16),
                         (unsigned long)mtlm.edges_per_int);
            }
            s_log_tick++;
            break;

        case DISP_STATE_SETTLING:
            s_settle_counter++;
            if ((s_settle_counter >= DISP_SETTLE_TICKS) &&
                (mtlm.state == APP_MOTOR_STATE_STOPPED)) {
                if (BSP_LoadCell_ReadMilligrams(&weight_mg) == BSP_OK) {
                    RTOS_Log("[DISPENSER] DONE: target=%ld.%03ld g, settled=%ld.%03ld g\r\n",
                             (long)(s_target_mg / 1000),
                             (long)(s_target_mg % 1000),
                             (long)(weight_mg / 1000),
                             (long)((weight_mg >= 0) ? (weight_mg % 1000) : (-weight_mg % 1000)));
                }
                s_state = DISP_STATE_DONE;
            }
            break;

        default:
            enter_fault("Invalid dispenser state");
            break;
    }
}

static void dispenser_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        process_commands();
        step_state_machine();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DISP_TASK_PERIOD_MS));
    }
}

rtos_status_t APP_Dispenser_Init(void)
{
    s_cmd_queue = xQueueCreateStatic(DISP_CMD_QUEUE_LEN,
                                     sizeof(disp_cmd_t),
                                     s_cmd_queue_storage,
                                     &s_cmd_queue_buf);
    if (s_cmd_queue == NULL) {
        return RTOS_ERR_MEM;
    }

    TaskHandle_t handle = xTaskCreateStatic(dispenser_task,
                                            "dispenser",
                                            DISP_TASK_STACK_WORDS,
                                            NULL,
                                            RTOS_PRIO_HIGH,
                                            s_disp_stack,
                                            &s_disp_tcb);
    if (handle == NULL) {
        return RTOS_ERR_MEM;
    }

    return RTOS_OK;
}

rtos_status_t APP_Dispenser_Start(int32_t target_mg)
{
    if ((s_cmd_queue == NULL) || (target_mg <= 0)) {
        return RTOS_ERR_INIT;
    }

    disp_cmd_t cmd = {
        .type      = DISP_CMD_START,
        .target_mg = target_mg
    };

    return (xQueueSend(s_cmd_queue, &cmd, 0U) == pdTRUE) ? RTOS_OK : RTOS_ERR_MEM;
}

rtos_status_t APP_Dispenser_Stop(void)
{
    if (s_cmd_queue == NULL) {
        return RTOS_ERR_INIT;
    }

    disp_cmd_t cmd = {
        .type      = DISP_CMD_STOP,
        .target_mg = 0
    };

    return (xQueueSend(s_cmd_queue, &cmd, 0U) == pdTRUE) ? RTOS_OK : RTOS_ERR_MEM;
}

disp_state_t APP_Dispenser_GetState(void)
{
    return s_state;
}
