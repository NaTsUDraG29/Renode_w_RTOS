cmake_minimum_required(VERSION 3.20)

set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi.cmake")

project(renode_hal_rtos C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/linker/stm32f446zetx_flash.ld")

# ------------------------------------------------------------------------------
# MCU & FPU Flags (STM32F446ZET6 - Cortex-M4F, Hard-Float)
# ------------------------------------------------------------------------------
set(MCU_FLAGS
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
)

set(MCU_DEFINES
    STM32F446xx
    USE_HAL_DRIVER
)

# Strict warning flags applied to all project-authored layers (config, bsp, os, app)
set(PROJECT_C_WARNINGS
    -Wall
    -Wextra
    -Werror
    -Wshadow
    -Wstrict-prototypes
    -Wundef
)

set(COMMON_C_FLAGS
    ${MCU_FLAGS}
    -ffunction-sections
    -fdata-sections
    -fno-common
    $<$<CONFIG:Debug>:-O0 -g3 -gdwarf-4>
    $<$<CONFIG:Release>:-O2 -g3>
)

# ------------------------------------------------------------------------------
# 1. Vendor Layer: CMSIS + STM32F4xx HAL Driver
# ------------------------------------------------------------------------------
file(GLOB HAL_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/drivers/STM32F4xx_HAL_Driver/Src/*.c"
)

add_library(stm32f4_hal STATIC
    ${HAL_SOURCES}
    drivers/CMSIS/Device/ST/STM32F4xx/Source/system_stm32f4xx.c
)

target_include_directories(stm32f4_hal PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/config
)
target_include_directories(stm32f4_hal SYSTEM PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/CMSIS/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/STM32F4xx_HAL_Driver/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/STM32F4xx_HAL_Driver/Inc/Legacy
)

target_compile_definitions(stm32f4_hal PUBLIC ${MCU_DEFINES})
target_compile_options(stm32f4_hal PRIVATE ${COMMON_C_FLAGS} -w)

# ------------------------------------------------------------------------------
# 2. Middleware Layer: FreeRTOS Kernel (ARM_CM4F + heap_4)
# ------------------------------------------------------------------------------
add_library(freertos_kernel STATIC
    middlewares/FreeRTOS/Source/croutine.c
    middlewares/FreeRTOS/Source/event_groups.c
    middlewares/FreeRTOS/Source/list.c
    middlewares/FreeRTOS/Source/queue.c
    middlewares/FreeRTOS/Source/stream_buffer.c
    middlewares/FreeRTOS/Source/tasks.c
    middlewares/FreeRTOS/Source/timers.c
    middlewares/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
    middlewares/FreeRTOS/Source/portable/MemMang/heap_4.c
)

target_include_directories(freertos_kernel PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/config
)
target_include_directories(freertos_kernel SYSTEM PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/middlewares/FreeRTOS/Source/include
    ${CMAKE_CURRENT_SOURCE_DIR}/middlewares/FreeRTOS/Source/portable/GCC/ARM_CM4F
)

target_link_libraries(freertos_kernel PUBLIC stm32f4_hal)
target_compile_options(freertos_kernel PRIVATE ${COMMON_C_FLAGS} -w)

# ------------------------------------------------------------------------------
# 2.5 Utils Layer: Fixed-Point Math & PID (OS-Agnostic)
# ------------------------------------------------------------------------------
add_library(utils STATIC
    utils/src/pid_vel.c
)

target_include_directories(utils PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/utils/inc
)

target_compile_options(utils PRIVATE ${COMMON_C_FLAGS} ${PROJECT_C_WARNINGS})

# ------------------------------------------------------------------------------
# 3. BSP Layer: Board Support Package (Hardware/Pin/Bus/Sensor Abstraction)
#    Strictly OS-agnostic: depends only on CMSIS + HAL.
# ------------------------------------------------------------------------------
add_library(bsp STATIC
    bsp/src/bsp.c
    bsp/src/bsp_clock.c
    bsp/src/bsp_encoder.c
    bsp/src/bsp_led.c
    bsp/src/bsp_loadcell.c
    bsp/src/bsp_motor_drive.c
    bsp/src/bsp_timebase.c
    bsp/src/bsp_uart.c
)

target_include_directories(bsp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/inc
)

target_link_libraries(bsp PUBLIC stm32f4_hal)
target_compile_options(bsp PRIVATE ${COMMON_C_FLAGS} ${PROJECT_C_WARNINGS})

# ------------------------------------------------------------------------------
# 4. OS Layer: FreeRTOS Bootstrap, Hooks, and RTOS Diagnostics
# ------------------------------------------------------------------------------
add_library(os_layer OBJECT
    os/src/rtos_app.c
    os/src/rtos_hooks.c
)

target_include_directories(os_layer PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/os/inc
)

target_link_libraries(os_layer PUBLIC freertos_kernel bsp)
target_compile_options(os_layer PRIVATE ${COMMON_C_FLAGS} ${PROJECT_C_WARNINGS})

# ------------------------------------------------------------------------------
# 5. Application Executable (app + config + startup)
# ------------------------------------------------------------------------------
add_executable(firmware.elf
    startup/startup_stm32f446xx.s
    config/stm32f4xx_it.c
    config/stm32f4xx_hal_msp.c
    config/stm32f4xx_hal_timebase_tim.c
    config/syscalls.c
    app/src/main.c
    app/src/app_main.c
    app/src/app_motor.c
    app/src/app_dispenser.c
)

target_include_directories(firmware.elf PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/config
    ${CMAKE_CURRENT_SOURCE_DIR}/app/inc
)

target_link_libraries(firmware.elf PRIVATE
    os_layer
    bsp
    utils
    freertos_kernel
    stm32f4_hal
)

target_compile_options(firmware.elf PRIVATE ${COMMON_C_FLAGS} ${PROJECT_C_WARNINGS})

target_link_options(firmware.elf PRIVATE
    ${MCU_FLAGS}
    -T${LINKER_SCRIPT}
    --specs=nano.specs
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/firmware.map
    -Wl,--print-memory-usage
    -Wl,--start-group
    -lc
    -lm
    -Wl,--end-group
)

set_target_properties(firmware.elf PROPERTIES
    LINK_DEPENDS ${LINKER_SCRIPT}
)

# Generate .bin, .hex, and print Berkeley size report
add_custom_command(TARGET firmware.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:firmware.elf> ${CMAKE_CURRENT_BINARY_DIR}/firmware.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:firmware.elf> ${CMAKE_CURRENT_BINARY_DIR}/firmware.hex
    COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:firmware.elf>
    COMMENT "Generating firmware.bin / firmware.hex and printing section sizes"
)
