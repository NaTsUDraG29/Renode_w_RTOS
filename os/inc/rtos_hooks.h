/**
 * @file    rtos_hooks.h
 * @brief   FreeRTOS safety hooks, static kernel memory providers, and assert trap.
 */

#ifndef RTOS_HOOKS_H
#define RTOS_HOOKS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Called by FreeRTOS configASSERT() on invariant failure.
 */
void rtos_assert_failed(const char *file, uint32_t line);

#ifdef __cplusplus
}
#endif

#endif /* RTOS_HOOKS_H */
