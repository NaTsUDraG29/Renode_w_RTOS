STM32F446ZET6 HAL + BSP + FreeRTOS Firmware Backbone
=====================================================

A layered embedded firmware repository for STM32F446ZET6 (ARM Cortex-M4F,
512 KB Flash, 128 KB SRAM) combining ST CMSIS, STM32F4xx HAL, an OS-agnostic
Board Support Package (bsp/), FreeRTOS v10.3.1 (os/), and Renode simulation.


KEY FEATURES
------------
  - Layer Isolation (enforced by CMake):
      drivers/ (CMSIS + HAL) -> bsp/ (OS-agnostic) -> os/ (FreeRTOS) -> app/
  - Conflict-Free Dual Timebase:
      SysTick is owned by FreeRTOS (1000 Hz); TIM6 is owned by ST HAL (1000 Hz).
  - Runtime Safety Hooks:
      Stack overflow Method 2 canary check, malloc-failed trap, configASSERT()
      diagnostic output, and static allocation for core kernel objects.
  - Strict Compiler Flags:
      Project code builds with -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes -Wundef.


DOCUMENTATION
-------------
  - docs/ARCHITECTURE.txt               : Layer rules, CMake boundaries, boot sequence
  - docs/FREERTOS_CONFIG.txt            : Active FreeRTOSConfig.h settings & ISR rules
  - docs/MOTOR_CONTROL_ARCHITECTURE.txt : Motor controller breakdown & porting plan
  - bsp/README.txt                      : Pinout table, clock tree, how to add drivers
  - os/README.txt                       : Priority bands, timebase split, task guide


BUILD & RUN (CMake + Ninja + Renode)
------------------------------------
  Configure & build Debug:
    cmake --preset debug
    cmake --build --preset debug

  Run headless Renode smoke test:
    & "C:\Program Files\Renode\bin\Renode.exe" --disable-gui --plain sim\smoke_test.resc
    Get-Content build\debug\uart2_out.txt

  Launch interactive Renode GUI:
    & "C:\Program Files\Renode\bin\Renode.exe" sim\run.resc
