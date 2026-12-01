# Board Support Package (BSP) Layer

The **BSP (`bsp/`)** encapsulates all board-specific hardware knowledge for the **STM32F446ZET6** platform: pin mappings, alternate functions, clock tree setup, peripheral buses, and external sensors/actuators.

## Architectural Rules

1. **OS-Agnostic by Design:** `bsp/` depends **only** on `stm32f4_hal` (ST HAL + CMSIS). It must **never** `#include "FreeRTOS.h"`, create tasks, or use RTOS primitives. Synchronization (mutexes, queues, DMA completion notifications) belongs in the **OS (`os/`)** or **Application (`app/`)** layers.
2. **Single Pinout Source of Truth:** Every pin, port, alternate function, peripheral instance, and IRQ macro lives in [`inc/bsp_board_pinout.h`](inc/bsp_board_pinout.h). Never hardcode `GPIOA`, `GPIO_PIN_x`, or `USARTx` inside `bsp/src/*.c` or `app/`.
3. **Uniform Error Propagation:** Every BSP init or I/O API returns `bsp_status_t` (`BSP_OK`, `BSP_ERR_PARAM`, `BSP_ERR_HAL`, `BSP_ERR_TIMEOUT`, `BSP_ERR_NOT_INIT`).
4. **Minimal `main.c` Footprint:** `main.c` calls only `BSP_Init()`, which orchestrates clock, GPIO, bus, and sensor bring-up in deterministic order.

## Current Hardware & Pinout Map

| Subsystem | Peripheral | Pin(s) | Mode / AF | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Status LED** | `GPIOB` | `PB0` | Output Push-Pull | Active High; wired to `led@0` in Renode |
| **Debug Console** | `USART2` | `PA2` (TX), `PA3` (RX) | `AF7_USART2` | 115200 8N1; Renode analyzer & `uart2_out.txt` |
| **HAL Timebase** | `TIM6` | Internal | 1 ms Update IRQ | Configured by `config/stm32f4xx_hal_timebase_tim.c` |

### Reserved Expansion Pins (`bsp_board_pinout.h`)

| Planned Module | Peripheral | Reserved Pin(s) | Purpose |
| :--- | :--- | :--- | :--- |
| **SPI Sensor/Flash** | `SPI1` (`AF5`) | `PA5` SCK, `PA6` MISO, `PA7` MOSI, `PA4` Flash CS, `PB1` IMU CS | MT25Q Flash & LSM6DSO IMU |
| **I2C Env Sensor** | `I2C1` (`AF4`) | `PB6`/`PB8` SCL, `PB7`/`PB9` SDA | BMP180 Temp/Pressure (`0x77`) |
| **Analog Sampling** | `ADC1` | `PA0` (`CH0`), `PA1` (`CH1`) | Thermistor / Current Sense |
| **Motor PWM** | `TIM4` / `TIM1` | `PD12..PD15` or `PE9, PE11, PE13, PE14` | H-Bridge / ESC PWM + PID |

## Clock Tree (`bsp_clock.c`)

- **Default Profile (`BSP_CLOCK_USE_PLL == 0`):** `16 MHz HSI`, `AHB = /1`, `APB1 = /1`, `APB2 = /1`, `0` Flash wait states. Matches Renode's `systickFrequency: 16000000` for exact 1:1 simulated timing.
- **PLL Profile (`BSP_CLOCK_USE_PLL == 1`):** `84 MHz` via `HSI / 16 * 168 / 2` (`APB1 = 42 MHz`, `APB2 = 84 MHz`, `FLASH_LATENCY_2`).

## How to Add a New BSP Driver (e.g., ADC, Timer PWM, I2C/SPI Sensor)

1. **Reserve pins** in [`bsp/inc/bsp_board_pinout.h`](inc/bsp_board_pinout.h) (verify no collision with existing allocations).
2. **Enable HAL module** in [`config/stm32f4xx_hal_conf.h`](../config/stm32f4xx_hal_conf.h) if not already active.
3. **Create header & source** (`bsp/inc/bsp_<module>.h`, `bsp/src/bsp_<module>.c`) returning `bsp_status_t`.
4. **Register initialization** inside `BSP_Init()` in [`bsp/src/bsp.c`](src/bsp.c).
5. **Add `.c` source** to the `bsp` target in [`CMakeLists.txt`](../CMakeLists.txt).
6. **Add ISR handler** (if interrupt/DMA driven) in `config/stm32f4xx_it.c` respecting `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (`5..15`) if signaling FreeRTOS tasks.
