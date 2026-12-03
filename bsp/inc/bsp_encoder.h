/**
 * @file    bsp_encoder.h
 * @brief   Board Support Package quadrature encoder interface (TIM1 + TIM2 adaptive period).
 *
 * Counts 4x quadrature edges in hardware via TIM1, extends the counter to 32 bits
 * in software on Update IRQs, and measures 1 MHz TIM2 elapsed microseconds across
 * an adaptive number of edges N (4..64) to keep ISR frequency in 1-3 kHz while
 * preserving sub-microsecond speed resolution at low RPM.
 */

#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp.h"
#include "bsp_motor_drive.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_ENC_M1_CPR              (96U)
#define BSP_ENC_M1_EDGES_PER_REV    (BSP_ENC_M1_CPR * 4U) /* 384 edges/rev (4x quad) */

typedef struct {
    int32_t  count_raw;         /* Total signed 32-bit edge count */
    int32_t  pos_rad_q16;       /* Shaft angle in Q16.16 radians */
    int32_t  speed_rad_s_q16;   /* Angular velocity in Q16.16 rad/s */
    uint32_t edges_per_int;     /* Active adaptive ARR edge prescaler N */
    bool     edge_valid;        /* False after 100 ms with no encoder edges */
} bsp_encoder_data_t;

/**
 * @brief  Initialize TIM1 quadrature encoder inputs and UP/CC3 interrupts.
 */
bsp_status_t BSP_Encoder_Init(void);

/**
 * @brief  Reset accumulated encoder count and position to `pos_rad_q16`.
 */
bsp_status_t BSP_Encoder_ResetPosition(bsp_motor_id_t id, int32_t pos_rad_q16);

/**
 * @brief  Refresh position and speed estimates (call periodically on control tick).
 */
bsp_status_t BSP_Encoder_Update(bsp_motor_id_t id);

/**
 * @brief  Read latest encoder position/speed snapshot.
 */
bsp_status_t BSP_Encoder_GetData(bsp_motor_id_t id, bsp_encoder_data_t *out_data);

/**
 * @brief  Quick helper for stall supervisor (returns true if edges seen within 100 ms).
 */
bool BSP_Encoder_IsEdgeValid(bsp_motor_id_t id);

/* Interrupt handlers invoked from config/stm32f4xx_it.c */
void BSP_Encoder_UpIrqHandler(void);
void BSP_Encoder_CcIrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ENCODER_H */
