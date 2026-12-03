/**
 * @file    app_main.c
 * @brief   Application task registration & Position-then-Dispenser sequencer.
 */

#include "app_main.h"
#include "app_dispenser.h"
#include "app_motor.h"
#include "bsp_led.h"
#include "q16_math.h"
#include "stm32f4xx_hal.h"

#define DEMO_POS_TARGET_RAD_Q16 (2 * Q16_TWO_PI)       /* 2.0 rev = 12.566 rad */
#define DEMO_POS_JOG_SPD_Q16    (20 * Q16_ONE)         /* 20.0 rad/s */
#define DEMO_DISP_TARGET_MG     (100000)               /* 100.000 g */

#define SEQ_PERIOD_MS           (200U)
#define SEQ_STACK_WORDS         (384U)

static StaticTask_t s_seq_tcb;
static StackType_t  s_seq_stack[SEQ_STACK_WORDS];

static void format_q16_2dp(q16_t val, int32_t *out_whole, int32_t *out_frac)
{
    int32_t milli = q16_to_milli(val);
    int32_t abs_m = (milli < 0) ? -milli : milli;
    *out_whole = milli / 1000;
    *out_frac  = (abs_m % 1000) / 10;
}

static void supervisor_demo_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    app_motor_telemetry_t mtlm = {0};

    /* Phase 1: Closed-loop Position Move (0 -> +12.57 rad @ 20 rad/s) */
    RTOS_Log("[DEMO] Phase 1: Position Move -> 12.57 rad (2 rev) @ 20.00 rad/s\r\n");
    (void)APP_Motor_MovePos(BSP_MOTOR_ONE, DEMO_POS_TARGET_RAD_Q16, DEMO_POS_JOG_SPD_Q16);

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SEQ_PERIOD_MS));
        (void)APP_Motor_GetTelemetry(BSP_MOTOR_ONE, &mtlm);

        int32_t pos_w, pos_f, spd_w, spd_f, ref_w, ref_f;
        format_q16_2dp(mtlm.pos_rad_q16, &pos_w, &pos_f);
        format_q16_2dp(mtlm.speed_rad_s_q16, &spd_w, &spd_f);
        format_q16_2dp(mtlm.ref_speed_rad_s_q16, &ref_w, &ref_f);

        RTOS_Log("[POS_TEST] st=%d pos=%2ld.%02ld rad | ref=%2ld.%02ld | fb=%2ld.%02ld rad/s | I=%4ld mA | N=%lu\r\n",
                 (int)mtlm.state,
                 (long)pos_w, (long)pos_f,
                 (long)ref_w, (long)ref_f,
                 (long)spd_w, (long)spd_f,
                 (long)q16_to_milli(mtlm.current_ref_q16),
                 (unsigned long)mtlm.edges_per_int);

        if (mtlm.move_done && (mtlm.state == APP_MOTOR_STATE_STOPPED)) {
            RTOS_Log("[DEMO] Phase 1 DONE at pos=%2ld.%02ld rad\r\n", (long)pos_w, (long)pos_f);
            break;
        }
    }

    /* Phase 2: Closed-loop Load-Cell P-Controller driving Motor Speed */
    RTOS_Log("[DEMO] Phase 2: Starting Load-Cell Speed-Controlled Dispenser (100.000 g)\r\n");
    (void)APP_Dispenser_Start(DEMO_DISP_TARGET_MG);

    uint32_t beat = 0U;
    for (;;) {
        BSP_LED_Toggle();
        beat++;
        if ((beat % 5U) == 0U) {
            RTOS_Log("[HEARTBEAT] #%lu | tick=%lu | led=%s | disp_st=%d | heap_free=%u\r\n",
                     (unsigned long)(beat / 5U),
                     (unsigned long)xTaskGetTickCount(),
                     BSP_LED_IsOn() ? "ON" : "OFF",
                     (int)APP_Dispenser_GetState(),
                     (unsigned int)xPortGetFreeHeapSize());
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SEQ_PERIOD_MS));
    }
}

rtos_status_t APP_Init(void)
{
    if (APP_Motor_Init() != RTOS_OK) {
        return RTOS_ERR_MEM;
    }

    if (APP_Dispenser_Init() != RTOS_OK) {
        return RTOS_ERR_MEM;
    }

    TaskHandle_t handle = xTaskCreateStatic(
        supervisor_demo_task,
        "demo_seq",
        SEQ_STACK_WORDS,
        NULL,
        RTOS_PRIO_NORMAL,
        s_seq_stack,
        &s_seq_tcb
    );

    return (handle != NULL) ? RTOS_OK : RTOS_ERR_MEM;
}
