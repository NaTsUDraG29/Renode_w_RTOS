# Firmware Architecture

This repository uses a strict layered architecture designed for **STM32F446ZET6** (ARM Cortex-M4F) with **ST CMSIS + HAL**, an OS-agnostic **BSP**, **FreeRTOS v10.3.1**, and **Renode** simulation.

## Layer Stack & Dependency Rules

```
+-------------------------------------------------------------------+
|  Application Layer (app/)                                         |
|  - Minimal main.c (HAL_Init -> BSP_Init -> RTOS_Init -> Start)    |
|  - Domain tasks: sensor acquisition, PID motor/temp control, CLI  |
+---------------------------------+---------------------------------+
                                  | uses
                                  v
+---------------------------------+---------------------------------+
|  OS Layer (os/)                 |  Board Support Package (bsp/)   |
|  - FreeRTOS hooks & diagnostics |  - OS-agnostic hardware facade  |
|  - Mutex-safe logging, queues   |  - Pinout, Clock, LED, UART     |
|  - Priority taxonomy            |  - Planned: ADC, TIM, I2C, SPI  |
+----------------+----------------+----------------+----------------+
                 | wraps                           | uses
                 v                                 v
+----------------+----------------+----------------+----------------+
|  Middleware (middlewares/)      |  Vendor HAL + CMSIS (drivers/)  |
|  - FreeRTOS Kernel v10.3.1      |  - STM32F4xx_HAL_Driver         |
|  - ARM_CM4F port + heap_4       |  - CMSIS Core & STM32F446xx     |
+---------------------------------+---------------------------------+
```

### Hard Dependency Boundaries (Enforced by CMake)

1. **`drivers/` (`stm32f4_hal`)**: Knows only `config/stm32f4xx_hal_conf.h`.
2. **`bsp/` (`bsp`)**: Links only `stm32f4_hal`. **Cannot include FreeRTOS headers.**
3. **`os/` (`os_layer`)**: Links `freertos_kernel` and `bsp`. Provides OS primitives, hooks, and thread-safe services.
4. **`app/` (`firmware.elf`)**: Links `os_layer`, `bsp`, `freertos_kernel`, `stm32f4_hal`. All control algorithms and domain tasks live here.

## Boot Sequence

1. `Reset_Handler` (`startup/startup_stm32f446xx.s`): Initializes `.data`, zeroes `.bss`, calls `SystemInit()` (enables Cortex-M4 FPU `CP10/CP11` + `VTOR`), calls `main()`.
2. `HAL_Init()` (`app/src/main.c`): Configures Flash ART/prefetch, calls `HAL_MspInit()` (`NVIC_PRIORITYGROUP_4`), starts `TIM6` 1 ms HAL tick.
3. `BSP_Init()`: Configures RCC clocks (`16 MHz` HSI default, or `84 MHz` PLL), board LED (`PB0`), and `USART2` (`PA2/PA3`, `115200 8N1`).
4. `RTOS_Init()`: Creates OS synchronization primitives (UART mutex) and calls `APP_Init()` to create application tasks.
5. `RTOS_Start()`: Prints boot banner and launches `vTaskStartScheduler()` (hands `SysTick` + `PendSV` + `SVC` to FreeRTOS).
