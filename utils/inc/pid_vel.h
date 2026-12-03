/**
 * @file    pid_vel.h
 * @brief   Incremental (velocity-form) discrete PID controller in Q16.16 fixed-point.
 *
 * Computes:
 *   u_raw[k] = u_prev + A*e[k] + B*e[k-1] + C*e[k-2]
 *   u[k]     = clamp(u_raw[k], out_min, out_max)
 */

#ifndef PID_VEL_H
#define PID_VEL_H

#include "q16_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    q16_t coeff_a;   /* Kp + Ki*Ts + Kd/Ts in Q16.16 */
    q16_t coeff_b;   /* -(Kp + 2*Kd/Ts)    in Q16.16 */
    q16_t coeff_c;   /* Kd/Ts              in Q16.16 */
    q16_t out_min;
    q16_t out_max;
    q16_t e1;        /* e[k-1] */
    q16_t e2;        /* e[k-2] */
    q16_t u1;        /* u_raw[k-1] */
    q16_t u;         /* Clamped output u[k] */
} pid_vel_t;

void PidVel_Init(pid_vel_t *pid, q16_t coeff_a, q16_t coeff_b, q16_t coeff_c,
                 q16_t out_min, q16_t out_max);

void PidVel_Reset(pid_vel_t *pid);

void PidVel_SetLimits(pid_vel_t *pid, q16_t out_min, q16_t out_max);

q16_t PidVel_Execute(pid_vel_t *pid, q16_t error);

#ifdef __cplusplus
}
#endif

#endif /* PID_VEL_H */
