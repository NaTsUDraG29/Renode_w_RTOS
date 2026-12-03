/**
 * @file    bsp_motor_drive.h
 * @brief   Board Support Package motor driver interface (Vref 40 kHz PWM + H-bridge stage).
 *
 * Models the hardware driver stage (Rohm BD62220 / discrete chopper):
 *   - 40 kHz Vref PWM generation via STM32 hardware timer
 *   - Direction / brake / coast GPIO control with 200 us switching dead-time
 *   - Reversal guard preventing direct +/- current sign flips without stopping at 0
 *   - Deadband duty offset compensation and Q16.16 fixed-point interface
 *   - Shared ROHM_PS (power-save) and DIN_ROHM_FAIL (active-low fault) handling
 */

#ifndef BSP_MOTOR_DRIVE_H
#define BSP_MOTOR_DRIVE_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_MOTOR_PWM_FREQ_HZ       (40000U)
#define BSP_Q16_ONE                 (65536)

typedef enum {
    BSP_MOTOR_ONE = 0,
    BSP_MOTOR_COUNT
} bsp_motor_id_t;

typedef enum {
    BSP_MOTOR_DIR_COAST = 0,
    BSP_MOTOR_DIR_FWD,
    BSP_MOTOR_DIR_REV,
    BSP_MOTOR_DIR_BRAKE
} bsp_motor_dir_t;

typedef struct {
    int32_t         q16_current_ref;  /* Last accepted target current in Amps (Q16.16) */
    int32_t         q16_duty;         /* Last applied signed duty in [-1.0, +1.0] (Q16.16) */
    uint32_t        pwm_ccr;          /* Active timer compare register ticks */
    uint32_t        pwm_period;       /* Timer ARR period ticks (40 kHz) */
    bsp_motor_dir_t dir;              /* Current bridge direction state */
    bool            fault_active;     /* True if DIN_ROHM_FAIL is asserted LOW */
} bsp_motor_state_t;

/**
 * @brief  Initialize shared Rohm power-save/fault pins, axis GPIOs, and 40 kHz PWM timers.
 * @retval BSP_OK on success, BSP_ERR_HAL if timer initialization fails.
 */
bsp_status_t BSP_MotorDrive_Init(void);

/**
 * @brief  Command target motor current in Q16.16 Amps (e.g., +65536 = +1.0 A).
 * @note   Enforces configured min/max current bounds and the reversal guard:
 *         flipping sign while non-zero forces 0% duty and returns BSP_ERR_INVALID_STATE.
 */
bsp_status_t BSP_MotorDrive_SetCurrentRef(bsp_motor_id_t id, int32_t q16_amps);

/**
 * @brief  Command open-loop signed normalized duty cycle in Q16.16 ([-65536, +65536]).
 * @note   Applies non-zero deadband compensation, updates INA/INB with 200 us settling,
 *         and updates the 40 kHz Vref PWM capture/compare register.
 */
bsp_status_t BSP_MotorDrive_SetDuty(bsp_motor_id_t id, int32_t q16_duty);

/**
 * @brief  Put the motor bridge into coast/standby (INA=0, INB=0, PWM=0).
 */
bsp_status_t BSP_MotorDrive_Coast(bsp_motor_id_t id);

/**
 * @brief  Put the motor bridge into short-brake (INA=1, INB=1, PWM=0).
 */
bsp_status_t BSP_MotorDrive_Brake(bsp_motor_id_t id);

/**
 * @brief  Control the shared BD62220 power-save pin (ROHM_PS: LOW=sleep, HIGH=active).
 */
void BSP_MotorDrive_SetPowerSave(bool sleep_enable);

/**
 * @brief  Read shared DIN_ROHM_FAIL fault input (active LOW).
 * @retval true if a driver fault is currently asserted.
 */
bool BSP_MotorDrive_IsFaultActive(void);

/**
 * @brief  Copy current driver state snapshot for telemetry or diagnostics.
 */
bsp_status_t BSP_MotorDrive_GetState(bsp_motor_id_t id, bsp_motor_state_t *out_state);

#ifdef __cplusplus
}
#endif

#endif /* BSP_MOTOR_DRIVE_H */
