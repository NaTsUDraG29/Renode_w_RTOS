# FreeRTOS OS Layer (`os/`)

The **OS Layer (`os/`)** owns the FreeRTOS Kernel v10.3.1 integration, priority taxonomy, safety hooks, and OS-level shared services (such as mutex-guarded logging).

## Architecture & Timebase Split

A common pitfall when pairing **ST HAL** with **FreeRTOS** is sharing `SysTick` between `HAL_IncTick()` and `xPortSysTickHandler()`. This repository avoids that completely:

| Timer | Owner | Frequency | Priority | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| **Cortex-M SysTick** | FreeRTOS (`SysTick_Handler`) | `1000 Hz` (`1 ms`) | `15` (Lowest) | Task scheduling, `vTaskDelay`, `vTaskDelayUntil`, software timers |
| **Hardware `TIM6`** | ST HAL (`stm32f4xx_hal_timebase_tim.c`) | `1000 Hz` (`1 ms`) | `15` (Lowest) | `HAL_GetTick()` / `HAL_Delay()` timeouts inside HAL peripheral drivers |

> [!IMPORTANT]
> Never call `HAL_Delay()` inside FreeRTOS tasks once the scheduler is running unless blocking the CPU is explicitly intended (which wastes CPU cycles). Use `vTaskDelay()` or `vTaskDelayUntil()` inside tasks so other tasks can run.

> [!NOTE]
> **Renode Simulation Note:** In Renode's `IRQControllers.NVIC` model, the very first `SysTick` tick after `vTaskStartScheduler()` experiences a one-time `2^24` cycle initial counter wrap (~1048 ms at 16 MHz) before reloading `SysTick->LOAD`, after which `rtos_tick` and `TIM6` `hal_tick` advance in exact 1:1 lockstep (`1000 Hz`). On physical STM32F446 silicon this initial wrap does not occur.

## Interrupt Priority Rules (Cortex-M4F, 4-bit NVIC)

`stm32f4xx_hal_msp.c` configures `NVIC_PRIORITYGROUP_4` (16 preemption levels `0..15`, 0 subpriority bits):

- **Priorities `0..4`:** **Non-RTOS critical interrupts.** Never masked by FreeRTOS critical sections (`taskENTER_CRITICAL()`). **MUST NEVER** call any FreeRTOS `*FromISR()` API.
- **Priorities `5..15`:** **RTOS-aware interrupts** (`>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`). Safe to call `xQueueSendFromISR()`, `xSemaphoreGiveFromISR()`, `vTaskNotifyGiveFromISR()`, etc.
- **Priority `15`:** `PendSV`, `SysTick`, and `TIM6` HAL timebase.

## Task Priority Bands (`os/inc/rtos_app.h`)

| Enum | Level | Intended Use |
| :--- | :---: | :--- |
| `RTOS_PRIO_IDLE` | `0` | FreeRTOS Idle task (`__WFI()` sleep) |
| `RTOS_PRIO_LOW` | `1` | Background diagnostics / low-priority house-keeping |
| `RTOS_PRIO_NORMAL` | `2` | Heartbeat, CLI, telemetry formatting |
| `RTOS_PRIO_ABOVE_NORMAL` | `3` | Slow sensor polling (e.g., I2C temperature/pressure) |
| `RTOS_PRIO_HIGH` | `4` | High-rate acquisition (e.g., SPI IMU, ADC+DMA buffers) |
| `RTOS_PRIO_REALTIME` | `5` | Closed-loop PID / motor control tasks |
| `RTOS_PRIO_TIMER_DAEMON` | `6` | FreeRTOS software timer service task |

## Memory Model & Safety Hooks

- **Heap (`heap_4.c`):** `32 KB` coalescing heap (`configTOTAL_HEAP_SIZE`) for dynamic queues/tasks/timers.
- **Static Allocation Enabled (`configSUPPORT_STATIC_ALLOCATION = 1`):** Idle task, Timer daemon task, core mutexes, and critical control tasks use deterministic static buffers (zero heap fragmentation).
- **Safety Traps (`os/src/rtos_hooks.c`):**
  - `configCHECK_FOR_STACK_OVERFLOW == 2`: Canary pattern check on every context switch -> traps in `vApplicationStackOverflowHook`.
  - `configUSE_MALLOC_FAILED_HOOK == 1`: Traps in `vApplicationMallocFailedHook` if `pvPortMalloc` returns `NULL`.
  - `configASSERT(x)`: Logs file/line via `BSP_UART_Printf` and halts in `rtos_assert_failed`.

## How to Add a New FreeRTOS Task

1. Pick an appropriate priority band from `rtos_priority_t`.
2. Prefer `xTaskCreateStatic()` for permanent control/acquisition tasks (see `app/src/app_main.c` for the pattern).
3. Keep `BSP` calls thread-safe: either give each bus/sensor a dedicated owner task, or guard shared buses (e.g., `I2C1`, `SPI1`, `USART2`) with a FreeRTOS mutex or `RTOS_Log()`.
4. Use `vTaskDelayUntil()` for fixed-rate control/sampling loops (PID, ADC triggers) so jitter does not accumulate.
