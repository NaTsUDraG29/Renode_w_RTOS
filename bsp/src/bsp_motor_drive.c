/**
 * @file    bsp_motor_drive.c
 * @brief   Descriptor-driven BD62220 motor driver BSP implementation.
 */

#include "bsp_motor_drive.h"
#include "bsp_board_pinout.h"
#include "bsp_timebase.h"
#include "stm32f4xx_hal.h"

#define BSP_MOTOR_SWITCH_DEADTIME_US    (200U)
#define BSP_MOTOR_DEADBAND_Q16          (3277)   /* ~5.0% Vref deadband offset */
#define BSP_MOTOR_GAIN_M1_Q16           (26214)  /* 0.40 duty / Amp (2.0 A -> 80% Vref) */
#define BSP_MOTOR_MAX_CURR_M1_Q16       (131072) /* +2.0 A in Q16.16 */
#define BSP_MOTOR_MIN_CURR_M1_Q16       (-131072)/* -2.0 A in Q16.16 */

typedef struct {
    GPIO_TypeDef *ina_port;
    uint16_t      ina_pin;
    GPIO_TypeDef *inb_port;
    uint16_t      inb_pin;
    GPIO_TypeDef *pwm_port;
    uint16_t      pwm_pin;
    uint8_t       pwm_af;
    TIM_TypeDef  *tim_instance;
    uint32_t      tim_channel;
    int32_t       min_current_q16;
    int32_t       max_current_q16;
    int32_t       current_to_duty_q16;
    int32_t       deadband_q16;
    bool          invert_polarity;
} motor_hw_cfg_t;

typedef struct {
    TIM_HandleTypeDef tim_handle;
    uint32_t          pwm_period;
    uint32_t          pwm_ccr;
    int32_t           q16_current_ref;
    int32_t           q16_duty;
    bsp_motor_dir_t   dir;
} motor_runtime_t;

static const motor_hw_cfg_t s_motor_cfg[BSP_MOTOR_COUNT] = {
    [BSP_MOTOR_ONE] = {
        .ina_port            = BSP_M1_INA_PORT,
        .ina_pin             = BSP_M1_INA_PIN,
        .inb_port            = BSP_M1_INB_PORT,
        .inb_pin             = BSP_M1_INB_PIN,
        .pwm_port            = BSP_M1_PWM_PORT,
        .pwm_pin             = BSP_M1_PWM_PIN,
        .pwm_af              = BSP_M1_PWM_AF,
        .tim_instance        = BSP_M1_PWM_TIM,
        .tim_channel         = BSP_M1_PWM_TIM_CHANNEL,
        .min_current_q16     = BSP_MOTOR_MIN_CURR_M1_Q16,
        .max_current_q16     = BSP_MOTOR_MAX_CURR_M1_Q16,
        .current_to_duty_q16 = BSP_MOTOR_GAIN_M1_Q16,
        .deadband_q16        = BSP_MOTOR_DEADBAND_Q16,
        .invert_polarity     = false
    }
};

static motor_runtime_t s_motor_rt[BSP_MOTOR_COUNT];
static bool s_drive_ready = false;

static int32_t q16_mul_sat(int32_t a, int32_t b)
{
    int64_t prod = ((int64_t)a * (int64_t)b) >> 16;
    if (prod > INT32_MAX) {
        return INT32_MAX;
    }
    if (prod < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)prod;
}

static int32_t clamp_i32(int32_t val, int32_t lo, int32_t hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static uint32_t get_apb2_timer_clock_hz(void)
{
    RCC_ClkInitTypeDef clk_cfg;
    uint32_t flash_latency;

    HAL_RCC_GetClockConfig(&clk_cfg, &flash_latency);

    if (clk_cfg.APB2CLKDivider == RCC_HCLK_DIV1) {
        return HAL_RCC_GetPCLK2Freq();
    }
    return 2U * HAL_RCC_GetPCLK2Freq();
}

static void apply_bridge_pins(const motor_hw_cfg_t *cfg,
                              motor_runtime_t *rt,
                              bsp_motor_dir_t target_dir)
{
    GPIO_PinState ina_state = GPIO_PIN_RESET;
    GPIO_PinState inb_state = GPIO_PIN_RESET;

    switch (target_dir) {
        case BSP_MOTOR_DIR_FWD:
            ina_state = GPIO_PIN_SET;
            inb_state = GPIO_PIN_RESET;
            break;
        case BSP_MOTOR_DIR_REV:
            ina_state = GPIO_PIN_RESET;
            inb_state = GPIO_PIN_SET;
            break;
        case BSP_MOTOR_DIR_BRAKE:
            ina_state = GPIO_PIN_SET;
            inb_state = GPIO_PIN_SET;
            break;
        case BSP_MOTOR_DIR_COAST:
        default:
            ina_state = GPIO_PIN_RESET;
            inb_state = GPIO_PIN_RESET;
            break;
    }

    if (rt->dir != target_dir) {
        /* Drop Vref PWM to 0 before changing H-bridge logic pins */
        __HAL_TIM_SET_COMPARE(&rt->tim_handle, cfg->tim_channel, 0U);
        HAL_GPIO_WritePin(cfg->ina_port, cfg->ina_pin, ina_state);
        BSP_Timebase_DelayUs(BSP_MOTOR_SWITCH_DEADTIME_US);
        HAL_GPIO_WritePin(cfg->inb_port, cfg->inb_pin, inb_state);
        rt->dir = target_dir;
    }
}

static bsp_status_t init_axis_hardware(bsp_motor_id_t id)
{
    const motor_hw_cfg_t *cfg = &s_motor_cfg[id];
    motor_runtime_t *rt       = &s_motor_rt[id];
    GPIO_InitTypeDef gpio     = {0};
    TIM_OC_InitTypeDef oc     = {0};

    /* Configure INA & INB as push-pull outputs, default LOW (Coast) */
    HAL_GPIO_WritePin(cfg->ina_port, cfg->ina_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(cfg->inb_port, cfg->inb_pin, GPIO_PIN_RESET);

    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_MEDIUM;

    gpio.Pin = cfg->ina_pin;
    HAL_GPIO_Init(cfg->ina_port, &gpio);

    gpio.Pin = cfg->inb_pin;
    HAL_GPIO_Init(cfg->inb_port, &gpio);

    /* Configure Vref PWM pin (AF3 TIM9) */
    gpio.Pin       = cfg->pwm_pin;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = cfg->pwm_af;
    HAL_GPIO_Init(cfg->pwm_port, &gpio);

    uint32_t tim_clk = get_apb2_timer_clock_hz();
    uint32_t period  = (tim_clk / BSP_MOTOR_PWM_FREQ_HZ);
    if (period == 0U) {
        return BSP_ERR_HAL;
    }
    period -= 1U;

    rt->tim_handle.Instance               = cfg->tim_instance;
    rt->tim_handle.Init.Prescaler         = 0U;
    rt->tim_handle.Init.CounterMode       = TIM_COUNTERMODE_UP;
    rt->tim_handle.Init.Period            = period;
    rt->tim_handle.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    rt->tim_handle.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_PWM_Init(&rt->tim_handle) != HAL_OK) {
        return BSP_ERR_HAL;
    }

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&rt->tim_handle, &oc, cfg->tim_channel) != HAL_OK) {
        return BSP_ERR_HAL;
    }

    if (HAL_TIM_PWM_Start(&rt->tim_handle, cfg->tim_channel) != HAL_OK) {
        return BSP_ERR_HAL;
    }

    rt->pwm_period      = period;
    rt->pwm_ccr         = 0U;
    rt->q16_current_ref = 0;
    rt->q16_duty        = 0;
    rt->dir             = BSP_MOTOR_DIR_COAST;

    return BSP_OK;
}

bsp_status_t BSP_MotorDrive_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* Enable clocks for shared control/fault and Motor 1 pins/timer */
    BSP_ROHM_PS_CLK_ENABLE();
    BSP_ROHM_FAIL_CLK_ENABLE();
    BSP_M1_INA_CLK_ENABLE();
    BSP_M1_INB_CLK_ENABLE();
    BSP_M1_PWM_CLK_ENABLE();
    BSP_M1_PWM_TIM_CLK_ENABLE();

    /* Shared ROHM_PS (PB12): drive HIGH to wake BD62220 driver stage */
    HAL_GPIO_WritePin(BSP_ROHM_PS_PORT, BSP_ROHM_PS_PIN, GPIO_PIN_SET);
    gpio.Pin   = BSP_ROHM_PS_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BSP_ROHM_PS_PORT, &gpio);

    /* Shared DIN_ROHM_FAIL (PD10): active-low fault input with pull-up */
    gpio.Pin  = BSP_ROHM_FAIL_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(BSP_ROHM_FAIL_PORT, &gpio);

    for (uint32_t i = 0U; i < (uint32_t)BSP_MOTOR_COUNT; i++) {
        bsp_status_t status = init_axis_hardware((bsp_motor_id_t)i);
        if (status != BSP_OK) {
            s_drive_ready = false;
            return status;
        }
    }

    s_drive_ready = true;
    return BSP_OK;
}

bsp_status_t BSP_MotorDrive_SetDuty(bsp_motor_id_t id, int32_t q16_duty)
{
    if (!s_drive_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (id >= BSP_MOTOR_COUNT) {
        return BSP_ERR_PARAM;
    }

    const motor_hw_cfg_t *cfg = &s_motor_cfg[id];
    motor_runtime_t *rt       = &s_motor_rt[id];

    int32_t effective_duty = clamp_i32(q16_duty, -BSP_Q16_ONE, BSP_Q16_ONE);
    if (cfg->invert_polarity) {
        effective_duty = -effective_duty;
    }

    if (effective_duty == 0) {
        apply_bridge_pins(cfg, rt, BSP_MOTOR_DIR_COAST);
        rt->pwm_ccr  = 0U;
        rt->q16_duty = 0;
        __HAL_TIM_SET_COMPARE(&rt->tim_handle, cfg->tim_channel, 0U);
        return BSP_OK;
    }

    bsp_motor_dir_t target_dir = (effective_duty > 0) ? BSP_MOTOR_DIR_FWD : BSP_MOTOR_DIR_REV;
    int32_t mag_q16 = (effective_duty > 0) ? effective_duty : -effective_duty;

    /* Apply deadband offset to overcome driver/stiction threshold, then clamp to 100% */
    mag_q16 = clamp_i32(mag_q16 + cfg->deadband_q16, 0, BSP_Q16_ONE);

    apply_bridge_pins(cfg, rt, target_dir);

    uint32_t ccr = (uint32_t)(((uint64_t)mag_q16 * (uint64_t)(rt->pwm_period + 1U) + 32768ULL) >> 16);
    if (ccr > (rt->pwm_period + 1U)) {
        ccr = rt->pwm_period + 1U;
    }

    rt->pwm_ccr  = ccr;
    rt->q16_duty = (target_dir == BSP_MOTOR_DIR_FWD) ? mag_q16 : -mag_q16;
    __HAL_TIM_SET_COMPARE(&rt->tim_handle, cfg->tim_channel, ccr);

    return BSP_OK;
}

bsp_status_t BSP_MotorDrive_SetCurrentRef(bsp_motor_id_t id, int32_t q16_amps)
{
    if (!s_drive_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (id >= BSP_MOTOR_COUNT) {
        return BSP_ERR_PARAM;
    }

    const motor_hw_cfg_t *cfg = &s_motor_cfg[id];
    motor_runtime_t *rt       = &s_motor_rt[id];

    int32_t clamped_amps = clamp_i32(q16_amps, cfg->min_current_q16, cfg->max_current_q16);

    /* Reversal Guard: reject direct sign reversal from non-zero current */
    if (((rt->q16_current_ref > 0) && (clamped_amps < 0)) ||
        ((rt->q16_current_ref < 0) && (clamped_amps > 0))) {
        rt->q16_current_ref = 0;
        (void)BSP_MotorDrive_SetDuty(id, 0);
        return BSP_ERR_INVALID_STATE;
    }

    rt->q16_current_ref = clamped_amps;
    int32_t duty_q16    = q16_mul_sat(clamped_amps, cfg->current_to_duty_q16);

    return BSP_MotorDrive_SetDuty(id, duty_q16);
}

bsp_status_t BSP_MotorDrive_Coast(bsp_motor_id_t id)
{
    if (!s_drive_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (id >= BSP_MOTOR_COUNT) {
        return BSP_ERR_PARAM;
    }

    s_motor_rt[id].q16_current_ref = 0;
    return BSP_MotorDrive_SetDuty(id, 0);
}

bsp_status_t BSP_MotorDrive_Brake(bsp_motor_id_t id)
{
    if (!s_drive_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (id >= BSP_MOTOR_COUNT) {
        return BSP_ERR_PARAM;
    }

    const motor_hw_cfg_t *cfg = &s_motor_cfg[id];
    motor_runtime_t *rt       = &s_motor_rt[id];

    rt->q16_current_ref = 0;
    rt->q16_duty        = 0;
    rt->pwm_ccr         = 0U;
    apply_bridge_pins(cfg, rt, BSP_MOTOR_DIR_BRAKE);
    __HAL_TIM_SET_COMPARE(&rt->tim_handle, cfg->tim_channel, 0U);

    return BSP_OK;
}

void BSP_MotorDrive_SetPowerSave(bool sleep_enable)
{
    if (!s_drive_ready) {
        return;
    }
    HAL_GPIO_WritePin(BSP_ROHM_PS_PORT,
                      BSP_ROHM_PS_PIN,
                      sleep_enable ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

bool BSP_MotorDrive_IsFaultActive(void)
{
    if (!s_drive_ready) {
        return false;
    }
    return (HAL_GPIO_ReadPin(BSP_ROHM_FAIL_PORT, BSP_ROHM_FAIL_PIN) == GPIO_PIN_RESET);
}

bsp_status_t BSP_MotorDrive_GetState(bsp_motor_id_t id, bsp_motor_state_t *out_state)
{
    if (!s_drive_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if ((id >= BSP_MOTOR_COUNT) || (out_state == NULL)) {
        return BSP_ERR_PARAM;
    }

    const motor_runtime_t *rt = &s_motor_rt[id];
    out_state->q16_current_ref = rt->q16_current_ref;
    out_state->q16_duty        = rt->q16_duty;
    out_state->pwm_ccr         = rt->pwm_ccr;
    out_state->pwm_period      = rt->pwm_period;
    out_state->dir             = rt->dir;
    out_state->fault_active    = BSP_MotorDrive_IsFaultActive();

    return BSP_OK;
}
