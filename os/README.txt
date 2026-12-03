================================================================================
FREERTOS OS LAYER
Directory: os/ | Kernel: FreeRTOS v10.3.1 (ARM_CM4F + heap_4)
================================================================================


1. TIMEBASE SPLIT (WHY SYSTICK & TIM6 ARE SEPARATE)
-------------------------------------------------
  ST HAL drivers rely on HAL_GetTick() for timeouts, while FreeRTOS relies on
  SysTick for task scheduling. To avoid conflicts:

    - SysTick : Owned by FreeRTOS (1000 Hz, lowest priority 15).
                Drives vTaskDelay(), vTaskDelayUntil(), and software timers.

    - TIM6    : Owned by ST HAL (1000 Hz, lowest priority 15).
                Drives HAL_IncTick() in config/stm32f4xx_hal_timebase_tim.c.

  IMPORTANT: Never call HAL_Delay() inside FreeRTOS tasks (it busy-waits the
  CPU). Always use vTaskDelay() or vTaskDelayUntil() instead.

  RENODE NOTE: In Renode's NVIC model, the very first SysTick after starting
  the scheduler wraps 2^24 cycles (~1048 ms at 16 MHz) once before reloading
  SysTick->LOAD. After that first tick, rtos_tick and hal_tick run 1:1.


2. INTERRUPT PRIORITY RULES (CORTEX-M4F, 4-BIT NVIC)
----------------------------------------------------
  stm32f4xx_hal_msp.c configures NVIC_PRIORITYGROUP_4 (levels 0..15):

    - Priorities 0..4  : Non-RTOS interrupts. Never masked by FreeRTOS.
                         NEVER call any FreeRTOS *FromISR() API here.
    - Priorities 5..15 : RTOS-aware interrupts. Safe to call
                         xQueueSendFromISR(), vTaskNotifyGiveFromISR(), etc.
    - Priority 15      : PendSV, SysTick, and TIM6 HAL timebase.


3. TASK PRIORITY BANDS (os/inc/rtos_app.h)
------------------------------------------
  0  RTOS_PRIO_IDLE         : FreeRTOS Idle task (__WFI() sleep)
  1  RTOS_PRIO_LOW          : Background diagnostics / housekeeping
  2  RTOS_PRIO_NORMAL       : Heartbeat, CLI, telemetry formatting
  3  RTOS_PRIO_ABOVE_NORMAL : Slow polling (e.g., I2C temperature/pressure)
  4  RTOS_PRIO_HIGH         : High-rate acquisition (SPI / ADC+DMA)
  5  RTOS_PRIO_REALTIME     : Closed-loop PID / motor control tasks
  6  RTOS_PRIO_TIMER_DAEMON : FreeRTOS software timer service task


4. MEMORY & SAFETY HOOKS (os/src/rtos_hooks.c)
----------------------------------------------
  - Heap        : 32 KB heap_4 (dynamic) + static allocation enabled.
  - Overflow    : Method 2 canary check -> vApplicationStackOverflowHook().
  - Heap Empty  : vApplicationMallocFailedHook().
  - Asserts     : configASSERT() -> rtos_assert_failed() prints file & line.

  See docs/FREERTOS_CONFIG.txt for the full macro-by-macro reference.


5. ADDING A NEW TASK
--------------------
  1) Choose a priority band from rtos_priority_t.
  2) Prefer xTaskCreateStatic() for permanent sensor/control tasks.
  3) Protect shared BSP buses (UART, SPI, I2C) with a mutex or owner task
     (use RTOS_Log() for thread-safe UART output).
  4) Use vTaskDelayUntil() for fixed-period control loops to avoid drift.
================================================================================
