/**
 * @file    bsp_encoder.c
 * @brief   TIM1 4x quadrature encoder + TIM2 adaptive reciprocal speed measurement.
 */

#include "bsp_encoder.h"
#include "bsp_board_pinout.h"
#include "bsp_timebase.h"
#include "stm32f4xx_hal.h"

#define ENC_MIN_EDGES_PER_INT       (4U)
#define ENC_MAX_EDGES_PER_INT       (64U)
#define ENC_STEP_EDGES_PER_INT      (4U)

/* Target ISR interval: 333 us (3 kHz) to 1000 us (1 kHz) */
#define ENC_TARGET_MIN_DT_US        (333U)
#define ENC_TARGET_MAX_DT_US        (1000U)

/* Low-speed silent decay & stall edge timeout */
#define ENC_ALT_CALC_THRES_US       (10000U)  /* 10 ms */
#define ENC_EDGE_TIMEOUT_US         (100000U) /* 100 ms */

#define Q16_TWO_PI_U64              (411775ULL) /* round(2 * pi * 65536) */

typedef struct {
    TIM_HandleTypeDef tim;
    uint32_t          edges_per_rev;

    /* ISR-owned state */
    volatile int32_t  s32_count;
    volatile uint32_t enc_edge_per_int;
    volatile uint32_t prev_edge_per_int;
    volatile uint32_t pending_edge_per_int;
    volatile uint32_t last_ts_us;
    volatile uint32_t us_per_edge_q7;
    volatile int8_t   last_dir_sign;
    volatile bool     first_edge_seen;
    volatile bool     prescale_changed;
    volatile bool     edge_valid;

    /* Task-refreshed snapshot */
    bsp_encoder_data_t data;
} encoder_rt_t;

static encoder_rt_t s_enc[BSP_MOTOR_COUNT];
static bool s_enc_ready = false;

static uint32_t enter_crit_section(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void exit_crit_section(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static void reset_axis_state(encoder_rt_t *e, int32_t initial_pos_rad_q16)
{
    int64_t initial_counts = ((int64_t)initial_pos_rad_q16 * (int64_t)e->edges_per_rev) / (int64_t)Q16_TWO_PI_U64;

    e->s32_count            = (int32_t)initial_counts;
    e->enc_edge_per_int     = ENC_MIN_EDGES_PER_INT;
    e->prev_edge_per_int    = ENC_MIN_EDGES_PER_INT;
    e->pending_edge_per_int = ENC_MIN_EDGES_PER_INT;
    e->last_ts_us           = BSP_Timebase_GetUs();
    e->us_per_edge_q7       = 0U;
    e->last_dir_sign        = 1;
    e->first_edge_seen      = false;
    e->prescale_changed     = false;
    e->edge_valid           = false;

    __HAL_TIM_SET_COUNTER(&e->tim, 0U);
    __HAL_TIM_SET_AUTORELOAD(&e->tim, ENC_MIN_EDGES_PER_INT - 1U);
    __HAL_TIM_SET_COMPARE(&e->tim, TIM_CHANNEL_3, ENC_MIN_EDGES_PER_INT / 2U);

    e->data.count_raw       = (int32_t)initial_counts;
    e->data.pos_rad_q16     = initial_pos_rad_q16;
    e->data.speed_rad_s_q16 = 0;
    e->data.edges_per_int   = ENC_MIN_EDGES_PER_INT;
    e->data.edge_valid      = false;
}

bsp_status_t BSP_Encoder_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_Encoder_InitTypeDef enc_cfg = {0};

    BSP_M1_ENC_CLK_ENABLE();
    BSP_M1_ENC_TIM_CLK_ENABLE();

    gpio.Pin       = BSP_M1_ENC_CHA_PIN | BSP_M1_ENC_CHB_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = BSP_M1_ENC_AF;
    HAL_GPIO_Init(BSP_M1_ENC_PORT, &gpio);

    encoder_rt_t *e = &s_enc[BSP_MOTOR_ONE];
    e->edges_per_rev = BSP_ENC_M1_EDGES_PER_REV;

    e->tim.Instance               = BSP_M1_ENC_TIM;
    e->tim.Init.Prescaler         = 0U;
    e->tim.Init.CounterMode       = TIM_COUNTERMODE_UP;
    e->tim.Init.Period            = ENC_MIN_EDGES_PER_INT - 1U;
    e->tim.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    e->tim.Init.RepetitionCounter = 0U;
    e->tim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    enc_cfg.EncoderMode  = TIM_ENCODERMODE_TI12;
    enc_cfg.IC1Polarity  = TIM_ICPOLARITY_RISING;
    enc_cfg.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc_cfg.IC1Prescaler = TIM_ICPSC_DIV1;
    enc_cfg.IC1Filter    = 4U;
    enc_cfg.IC2Polarity  = TIM_ICPOLARITY_RISING;
    enc_cfg.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc_cfg.IC2Prescaler = TIM_ICPSC_DIV1;
    enc_cfg.IC2Filter    = 4U;

    if (HAL_TIM_Encoder_Init(&e->tim, &enc_cfg) != HAL_OK) {
        s_enc_ready = false;
        return BSP_ERR_HAL;
    }

    reset_axis_state(e, 0);

    if (HAL_TIM_Encoder_Start(&e->tim, TIM_CHANNEL_ALL) != HAL_OK) {
        s_enc_ready = false;
        return BSP_ERR_HAL;
    }

    __HAL_TIM_CLEAR_FLAG(&e->tim, TIM_FLAG_UPDATE | TIM_FLAG_CC3);
    __HAL_TIM_ENABLE_IT(&e->tim, TIM_IT_UPDATE);

    HAL_NVIC_SetPriority(BSP_M1_ENC_UP_IRQn, BSP_M1_ENC_IRQ_PRIO, 0U);
    HAL_NVIC_EnableIRQ(BSP_M1_ENC_UP_IRQn);

    HAL_NVIC_SetPriority(BSP_M1_ENC_CC_IRQn, BSP_M1_ENC_IRQ_PRIO, 0U);
    HAL_NVIC_EnableIRQ(BSP_M1_ENC_CC_IRQn);

    s_enc_ready = true;
    return BSP_OK;
}

bsp_status_t BSP_Encoder_ResetPosition(bsp_motor_id_t id, int32_t pos_rad_q16)
{
    if (!s_enc_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (id >= BSP_MOTOR_COUNT) {
        return BSP_ERR_PARAM;
    }

    uint32_t key = enter_crit_section();
    reset_axis_state(&s_enc[id], pos_rad_q16);
    __HAL_TIM_CLEAR_FLAG(&s_enc[id].tim, TIM_FLAG_UPDATE | TIM_FLAG_CC3);
    __HAL_TIM_DISABLE_IT(&s_enc[id].tim, TIM_IT_CC3);
    exit_crit_section(key);

    return BSP_OK;
}

bsp_status_t BSP_Encoder_Update(bsp_motor_id_t id)
{
    if (!s_enc_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (id >= BSP_MOTOR_COUNT) {
        return BSP_ERR_PARAM;
    }

    encoder_rt_t *e = &s_enc[id];

    uint32_t key = enter_crit_section();
    int32_t  base_cnt    = e->s32_count;
    uint32_t hw_cnt      = __HAL_TIM_GET_COUNTER(&e->tim);
    uint32_t now_us      = BSP_Timebase_GetUs();
    uint32_t last_ts     = e->last_ts_us;
    uint32_t us_per_q7   = e->us_per_edge_q7;
    uint32_t edges_int   = e->enc_edge_per_int;
    int8_t   dir_sign    = e->last_dir_sign;
    bool     first_seen  = e->first_edge_seen;
    bool     valid       = e->edge_valid;
    exit_crit_section(key);

    int32_t  total_cnt = base_cnt + (int32_t)hw_cnt;
    uint32_t silent_us = now_us - last_ts;

    int32_t pos_rad_q16 = (int32_t)(((int64_t)total_cnt * (int64_t)Q16_TWO_PI_U64) / (int64_t)e->edges_per_rev);
    int32_t speed_q16   = 0;

    if (!first_seen || (silent_us >= ENC_EDGE_TIMEOUT_US)) {
        key = enter_crit_section();
        e->edge_valid      = false;
        e->first_edge_seen = false;
        exit_crit_section(key);
        valid     = false;
        speed_q16 = 0;
    } else if (valid && (us_per_q7 > 0U)) {
        uint32_t eff_us_q7 = us_per_q7;
        if (silent_us >= ENC_ALT_CALC_THRES_US) {
            uint32_t alt_q7 = (silent_us << 7) / ((edges_int > 0U) ? edges_int : 1U);
            if (alt_q7 > eff_us_q7) {
                eff_us_q7 = alt_q7;
            }
        }

        uint64_t num = (Q16_TWO_PI_U64 * 1000000ULL) << 7;
        uint64_t den = (uint64_t)e->edges_per_rev * (uint64_t)eff_us_q7;
        uint32_t mag = (den > 0ULL) ? (uint32_t)(num / den) : 0U;
        if (mag > (uint32_t)INT32_MAX) {
            mag = (uint32_t)INT32_MAX;
        }
        speed_q16 = (dir_sign >= 0) ? (int32_t)mag : -(int32_t)mag;
    }

    e->data.count_raw       = total_cnt;
    e->data.pos_rad_q16     = pos_rad_q16;
    e->data.speed_rad_s_q16 = speed_q16;
    e->data.edges_per_int   = edges_int;
    e->data.edge_valid      = valid;

    return BSP_OK;
}

bsp_status_t BSP_Encoder_GetData(bsp_motor_id_t id, bsp_encoder_data_t *out_data)
{
    if (!s_enc_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if ((id >= BSP_MOTOR_COUNT) || (out_data == NULL)) {
        return BSP_ERR_PARAM;
    }

    *out_data = s_enc[id].data;
    return BSP_OK;
}

bool BSP_Encoder_IsEdgeValid(bsp_motor_id_t id)
{
    if (!s_enc_ready || (id >= BSP_MOTOR_COUNT)) {
        return false;
    }
    return s_enc[id].edge_valid;
}

void BSP_Encoder_UpIrqHandler(void)
{
    encoder_rt_t *e = &s_enc[BSP_MOTOR_ONE];

    if (__HAL_TIM_GET_FLAG(&e->tim, TIM_FLAG_UPDATE) == RESET) {
        return;
    }
    __HAL_TIM_CLEAR_FLAG(&e->tim, TIM_FLAG_UPDATE);

    bool down = __HAL_TIM_IS_TIM_COUNTING_DOWN(&e->tim);
    e->s32_count += down ? -(int32_t)e->enc_edge_per_int : (int32_t)e->enc_edge_per_int;

    if (e->pending_edge_per_int != e->enc_edge_per_int) {
        e->enc_edge_per_int = e->pending_edge_per_int;
        __HAL_TIM_SET_AUTORELOAD(&e->tim, e->enc_edge_per_int - 1U);
        e->prescale_changed = true;
    }

    /* Arm CH3 compare at midpoint N/2 for jitter-free period timestamping */
    __HAL_TIM_SET_COMPARE(&e->tim, TIM_CHANNEL_3, e->enc_edge_per_int / 2U);
    __HAL_TIM_CLEAR_FLAG(&e->tim, TIM_FLAG_CC3);
    __HAL_TIM_ENABLE_IT(&e->tim, TIM_IT_CC3);
}

void BSP_Encoder_CcIrqHandler(void)
{
    encoder_rt_t *e = &s_enc[BSP_MOTOR_ONE];

    if (__HAL_TIM_GET_FLAG(&e->tim, TIM_FLAG_CC3) == RESET) {
        return;
    }
    __HAL_TIM_CLEAR_FLAG(&e->tim, TIM_FLAG_CC3);
    __HAL_TIM_DISABLE_IT(&e->tim, TIM_IT_CC3);

    uint32_t now_us = BSP_Timebase_GetUs();
    uint32_t dt_us  = now_us - e->last_ts_us;
    e->last_ts_us   = now_us;

    bool down = __HAL_TIM_IS_TIM_COUNTING_DOWN(&e->tim);
    e->last_dir_sign = down ? -1 : 1;

    if (!e->first_edge_seen) {
        e->first_edge_seen   = true;
        e->edge_valid        = true;
        e->prev_edge_per_int = e->enc_edge_per_int;
        return;
    }

    if (e->prescale_changed) {
        e->prescale_changed  = false;
        e->prev_edge_per_int = e->enc_edge_per_int;
        return;
    }

    if (dt_us == 0U) {
        dt_us = 1U;
    }

    uint32_t n_prev = (e->prev_edge_per_int > 0U) ? e->prev_edge_per_int : ENC_MIN_EDGES_PER_INT;
    uint32_t q7_val = (dt_us << 7) / n_prev;
    e->us_per_edge_q7 = (q7_val > 0U) ? q7_val : 1U;
    e->edge_valid     = true;

    /* Adaptive prescaling keeps ISR frequency between 1 kHz and 3 kHz */
    if ((dt_us < ENC_TARGET_MIN_DT_US) && (e->enc_edge_per_int < ENC_MAX_EDGES_PER_INT)) {
        e->pending_edge_per_int = e->enc_edge_per_int + ENC_STEP_EDGES_PER_INT;
    } else if ((dt_us > ENC_TARGET_MAX_DT_US) && (e->enc_edge_per_int > ENC_MIN_EDGES_PER_INT)) {
        e->pending_edge_per_int = e->enc_edge_per_int - ENC_STEP_EDGES_PER_INT;
    }

    e->prev_edge_per_int = e->enc_edge_per_int;
}
