================================================================================
BOARD SUPPORT PACKAGE (BSP) LAYER
Directory: bsp/ | Target: STM32F446ZET6
================================================================================


1. DESIGN RULES
---------------
  1) OS-Agnostic:
     bsp/ links ONLY stm32f4_hal (CMSIS + ST HAL). Never include FreeRTOS
     headers or create RTOS tasks/mutexes inside bsp/.

  2) Single Source of Truth for Pins:
     Every GPIO port, pin, alternate function, peripheral, and IRQ lives in
     bsp/inc/bsp_board_pinout.h. Never hardcode pins in .c files or app/.

  3) Uniform Error Codes:
     All BSP functions return bsp_status_t:
       BSP_OK, BSP_ERR_PARAM, BSP_ERR_HAL, BSP_ERR_TIMEOUT, BSP_ERR_NOT_INIT.

  4) Minimal main.c:
     main.c calls only BSP_Init(), which initializes clocks, LED, and UART in
     a clean sequence.


2. CURRENT PINOUT & HARDWARE MAP
--------------------------------
  Status LED    : GPIOB PB0            | Output Push-Pull (Active High)
  Debug Console : USART2 PA2(TX)/PA3(RX) | AF7, 115200 8N1
  HAL Timebase  : TIM6 (Internal)      | 1000 Hz (1 ms) Update IRQ
  US Timebase   : TIM2 (Internal)      | 1 MHz (1 us) 32-bit free-running counter
  Motor 1 (VT)  : BD62220              | INA=PC12, INB=PA11, Vref=TIM9_CH1 (PE5, 40 kHz)
  Encoder M1    : TIM1 4x Quad (96 CPR)| PA8 (CH1), PA9 (CH2) @ AF1_TIM1, UP+CC3 IRQs
  Rohm Shared   : Power-Save / Fault   | ROHM_PS=PB12 (Out), DIN_ROHM_FAIL=PD10 (In PU)
  Load Cell     : SPI2 24-bit Bridge   | SCK=PB13, MISO=PC2, MOSI=PC3, CS=PC4, DRDY=PC5

  Reserved Expansion Slots (see bsp/inc/bsp_board_pinout.h):
    - SPI1 (AF5) : PA5(SCK), PA6(MISO), PA7(MOSI), PA4(Flash CS), PB1(IMU CS)
    - I2C1 (AF4) : PB8(SCL), PB9(SDA) -> BMP180 @ 0x77
    - ADC1       : PA0(CH0), PA1(CH1) -> NTC 100k Thermistor / 24V monitor


3. CLOCK TREE (bsp/src/bsp_clock.c)
-----------------------------------
  - Default (BSP_CLOCK_USE_PLL == 0):
      16 MHz HSI, AHB = /1, APB1 = /1, APB2 = /1, Flash latency = 0.
      Matches Renode's default systickFrequency (16000000) for 1:1 timing.

  - PLL Profile (BSP_CLOCK_USE_PLL == 1):
      84 MHz via HSI / 16 * 168 / 2 (APB1 = 42 MHz, APB2 = 84 MHz, Latency 2).


4. HOW TO ADD A NEW BSP DRIVER
------------------------------
  1) Reserve pins in bsp/inc/bsp_board_pinout.h (check for conflicts).
  2) Verify the HAL module is enabled in config/stm32f4xx_hal_conf.h.
  3) Create bsp/inc/bsp_<name>.h and bsp/src/bsp_<name>.c using bsp_status_t.
  4) Call its init function inside BSP_Init() in bsp/src/bsp.c.
  5) Add the .c file to the bsp target in CMakeLists.txt.
  6) If interrupt-driven and waking a FreeRTOS task, set NVIC priority >= 5.
================================================================================
