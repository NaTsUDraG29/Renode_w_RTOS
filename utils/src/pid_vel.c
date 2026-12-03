/**
 * @file    pid_vel.c
 * @brief   Incremental (velocity-form) Q16.16 discrete PID implementation.
 */

#include "pid_vel.h"
#include <stddef.h>

void PidVel_Init(pid_vel_t *pid, q16_t coeff_a, q16_t coeff_b, q16_t coeff_c,
                 q16_t out_min, q16_t out_max)
{
    if (pid == NULL) {
        return;
    }
    pid->coeff_a = coeff_a;
    pid->coeff_b = coeff_b;
    pid->coeff_c = coeff_c;
    pid->out_min = out_min;
    pid->out_max = out_max;
    PidVel_Reset(pid);
}

void PidVel_Reset(pid_vel_t *pid)
{
    if (pid == NULL) {
        return;
    }
    pid->e1 = 0;
    pid->e2 = 0;
    pid->u1 = 0;
    pid->u  = 0;
}

void PidVel_SetLimits(pid_vel_t *pid, q16_t out_min, q16_t out_max)
{
    if (pid == NULL) {
        return;
    }
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->u       = q16_clamp(pid->u, out_min, out_max);
    pid->u1      = pid->u;
}

q16_t PidVel_Execute(pid_vel_t *pid, q16_t error)
{
    if (pid == NULL) {
        return 0;
    }

    q16_t term_a = q16_smul(pid->coeff_a, error);
    q16_t term_b = q16_smul(pid->coeff_b, pid->e1);
    q16_t term_c = q16_smul(pid->coeff_c, pid->e2);

    q16_t delta  = q16_sadd(term_a, q16_sadd(term_b, term_c));
    q16_t u_next = q16_sadd(pid->u1, delta);

    /* Clamp and store bounded u1 to prevent integrator windup */
    u_next  = q16_clamp(u_next, pid->out_min, pid->out_max);
    pid->e2 = pid->e1;
    pid->e1 = error;
    pid->u1 = u_next;
    pid->u  = u_next;

    return pid->u;
}
