# STM32F446ZET6 HAL + BSP + FreeRTOS Firmware Backbone

A production-structured embedded firmware repository for **STM32F446ZET6** (ARM Cortex-M4F, 512 KB Flash, 128 KB SRAM) combining **ST CMSIS**, **STM32F4xx HAL**, an OS-agnostic **Board Support Package (`bsp/`)**, **FreeRTOS v10.3.1 (`os/`)**, and **Renode** simulation.

## Key Features
- **Clean Layer Isolation (enforced by CMake):** `drivers/` (CMSIS + HAL) -> `bsp/` (OS-agnostic board/pin/sensor drivers) -> `os/` (FreeRTOS bootstrap, hooks, priorities) -> `app/` (minimal `main.c` + domain tasks).
- **Conflict-Free Dual Timebase:** Cortex-M `SysTick` is dedicated 100% to **FreeRTOS** (`1000 Hz`), while **ST HAL** uses hardware `TIM6` (`1000 Hz`) for `HAL_GetTick()` / `HAL_Delay()`.
- **Production Safety Hooks:** Stack overflow canary checking (`Method 2`), malloc-failure trap, `configASSERT` diagnostic output, and static allocation support (`Idle`, `Timer`, and core tasks).
- **Strict Compiler Discipline:** Project-owned code (`config/`, `bsp/`, `os/`, `app/`) compiles with `-Wall -Wextra -Werror -Wshadow -Wstrict-prototypes -Wundef`.

## Repository Layout & Documentation
- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — Layer rules, CMake boundaries, and boot flow
- [`bsp/README.md`](bsp/README.md) — BSP pinout table, clock tree, and guide to adding ADC/Timer/Sensor drivers
- [`os/README.md`](os/README.md) — FreeRTOS timebase split, NVIC interrupt rules, priority bands, and task creation guide
- `config/` — `FreeRTOSConfig.h`, `stm32f4xx_hal_conf.h`, `stm32f4xx_it.c`, `stm32f4xx_hal_timebase_tim.c`
- `drivers/` — Vendored ST CMSIS Core/Device + STM32F4xx HAL Driver
- `middlewares/FreeRTOS/` — Vendored FreeRTOS Kernel v10.3.1 (`ARM_CM4F` + `heap_4`)
- `sim/` — Renode `.repl` platform and `.resc` scripts

## Build & Run (CMake + Ninja + Renode)

```powershell
# Configure & build Debug firmware
cmake --preset debug
cmake --build --preset debug

# Run automated headless smoke test in Renode
& "C:\Program Files\Renode\bin\Renode.exe" --disable-gui --plain sim\smoke_test.resc
Get-Content build\debug\uart2_out.txt

# Or launch interactive Renode GUI with USART2 analyzer
& "C:\Program Files\Renode\bin\Renode.exe" sim\run.resc
```
